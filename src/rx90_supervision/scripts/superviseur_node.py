#!/usr/bin/env python3
"""J8 : superviseur du tri. Le RX90 retire du tapis en mouvement les articles que la vision a declares defectueux.

1. La vision publie chaque article classe (/vision/detections) : classe, position (x, y) a l'instant t.
   Comme le tapis avance a vitesse connue, la position future de l'article est connue :
       y(t') = y + v.(t' - t)
2. Pour chaque article defectueux, le superviseur choisit l'instant de prise t_c, quand l'article est dans la
   zone atteignable (y entre y_min_prise et y_max_prise) et que le robot est libre.
3. Il calcule toute la trajectoire, envoyee d'un seul message a arm_controller et datee (header.stamp) :
     - approche (articulaire, profil cubique) au-dessus de l'endroit ou l'article SERA ;
     - descente, prise et remontee en SUIVANT l'article (un MGI tous les 50 ms : y suit le tapis) ;
     - transfert au-dessus du bac des rebuts, lacher, retour a la position d'attente.
4. La ventouse (/ventouse/commande) est activee a l'instant du contact et coupee au-dessus du bac.

Le MGI utilise est celui du J4 (rx90_kinematics/ik_node.py) : outil vertical vers le bas.

J11 : pour le tableau de bord, chaque prise publie aussi son rapport sur /supervision/mgi :
  - le MGI complet du point de contact : toutes les solutions, leur configuration, les butees, la solution retenue ;
  - la verification MGD(MGI(p)) = p de chaque point calcule (position et orientation) ;
  - la trajectoire articulaire planifiee et ses phases.
"""
import json
import math

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration, Time as TimeMsg
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from rx90_kinematics.ik_node import (BUTEES, NOMS, configuration, mgd, mgi, orientation_pince_vers_le_bas,
                                     ramener_dans_butees)

L = {'d2': 0.05, 'd3': 0.45, 'r3': 0.05, 'r4': 0.45, 'r7': 0.10}


def cubique(tau):
    return 3 * tau ** 2 - 2 * tau ** 3


def ecarts_mgd(q, T):
    """Verification : MGD(q) compare a la situation T demandee au MGI. Renvoie (mm, degres)."""
    H = mgd(q, L)
    pos = 1000 * float(np.linalg.norm(H[:3, 3] - T[:3, 3]))
    c = (np.trace(H[:3, :3].T @ T[:3, :3]) - 1) / 2
    return pos, math.degrees(math.acos(max(-1.0, min(1.0, c))))


class Superviseur(Node):
    def __init__(self):
        super().__init__('superviseur')
        defauts = {'attente': [0.60, -0.30, 0.86], 'bac_rebuts': [0.0, -0.68, 0.55],
                   'y_min_prise': -0.45, 'y_max_prise': 0.45, 'z_dessus_article': 0.712,
                   'hauteur_approche': 0.06, 'hauteur_degagement': 0.10, 'hauteur_lacher': 0.10,
                   't_approche': 1.4, 't_descente': 0.5, 't_prise': 0.3, 't_montee': 0.5,
                   't_transfert': 1.6, 't_lacher': 0.4, 't_retour': 1.6, 'marge': 0.3,
                   'vitesse_tapis': 0.08}
        for nom, val in defauts.items():
            self.declare_parameter(nom, val)
        self.p = {nom: self.get_parameter(nom).value for nom in defauts}
        self.vitesse = self.p['vitesse_tapis']

        self.q = None                  # angles mesures (Gazebo)
        self.origine_R0 = None         # position de R0 (link0) dans 'world'
        self.q_attente = None
        self.file = []                 # articles defectueux a retirer
        self.t_libre = 0.0             # instant ou le robot aura fini son mouvement en cours
        self.evenements = []           # (instant, etat de la ventouse)
        self.etat = 'initialisation'
        self.t_pret = None
        self.stats = {'prises_prevues': 0, 'manques': 0, 'echecs_mgi': 0}
        self.phases = []               # (instant de debut, nom) de la prise en cours, pour le tableau de bord
        self.derniere_prise = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(String, '/vision/detections', self.on_detection, 10)
        self.create_subscription(String, '/convoyeur/etat', self.on_convoyeur, 10)
        self.pub_traj = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.pub_ventouse = self.create_publisher(Bool, '/ventouse/commande', 10)
        self.pub_etat = self.create_publisher(String, '/supervision/etat', 10)
        # le dernier rapport reste disponible pour un tableau de bord lance apres coup
        self.pub_mgi = self.create_publisher(String, '/supervision/mgi',
                                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.verif = None              # verification MGD de la prise en cours de planification
        self.create_timer(0.02, self.cycle)
        self.create_timer(0.2, self.publier_etat)
        self.get_logger().info('Superviseur pret : attente du robot (joint_states, arm_controller, TF)')

    # ------------------------------------------------------------------ entrees
    def maintenant(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in NOMS):
            self.q = [pos[n] for n in NOMS]

    def on_convoyeur(self, msg):
        e = json.loads(msg.data)
        self.vitesse = e['vitesse'] if e['marche'] else 0.0

    def on_detection(self, msg):
        d = json.loads(msg.data)
        if not d['defaut']:
            return
        self.file.append(d)
        self.get_logger().info(f"Vision : article {d['id']} {d['classe']} a retirer (x = {d['x']:.3f} m)")

    # ------------------------------------------------------------------ geometrie
    def mgi_proche(self, p_monde, q_ref):
        """MGI 'pince vers le bas' pour un point du monde ; solution epaule avant / coude haut la plus proche."""
        p = np.asarray(p_monde, dtype=float) - self.origine_R0      # R0 a les memes axes que 'world'
        T = np.eye(4)
        T[:3, :3] = orientation_pince_vers_le_bas(p[0], p[1])
        T[:3, 3] = p
        sols = [s for s in (ramener_dans_butees(s, q_ref) for s in mgi(T, L)) if s is not None]
        preferees = [s for s in sols if configuration(s, L) == ('avant', 'haut')] or sols
        if not preferees:
            return None
        q = np.array(min(preferees, key=lambda s: sum(abs(a - b) for a, b in zip(s, q_ref))))
        if self.verif is not None:                       # J11 : on verifie chaque point par le MGD
            pos, ang = ecarts_mgd(q, T)
            self.verif['appels'] += 1
            self.verif['pos_max_mm'] = max(self.verif['pos_max_mm'], pos)
            self.verif['ang_max_deg'] = max(self.verif['ang_max_deg'], ang)
        return q

    def rapport_mgi(self, p_monde, q_ref, q_retenu):
        """Toutes les solutions du MGI pour un point (J11, tableau de bord)."""
        p = np.asarray(p_monde, dtype=float) - self.origine_R0
        T = np.eye(4)
        T[:3, :3] = orientation_pince_vers_le_bas(p[0], p[1])
        T[:3, 3] = p
        Pw = p - L['r7'] * T[:3, 2]
        solutions = []
        for s in mgi(T, L):
            epaule, coude = configuration(s, L)
            dans = ramener_dans_butees(s, q_ref)
            q_aff = dans if dans is not None else s
            pos, ang = ecarts_mgd(s, T)
            hors = [i + 1 for i, a in enumerate(s) if dans is None and not any(
                BUTEES[i][0] <= a + k * 2 * math.pi <= BUTEES[i][1] for k in (-1, 0, 1))]
            solutions.append({
                'epaule': epaule, 'coude': coude, 'poignet': 'positif' if math.sin(s[4]) >= 0 else 'négatif',
                'q_deg': [round(math.degrees(a), 1) for a in q_aff], 'dans_butees': dans is not None,
                'hors_butees': hors, 'erreur_mm': round(pos, 4), 'erreur_deg': round(ang, 4),
                'retenue': dans is not None and np.allclose(np.array(dans), q_retenu, atol=1e-6)})
        return {'p_monde': [round(a, 4) for a in p_monde], 'p_R0': [round(float(a), 4) for a in p],
                'poignet': [round(float(a), 4) for a in Pw],
                'approche': [round(float(a), 3) for a in T[:3, 2]], 'solutions': solutions}

    # ------------------------------------------------------------------ boucle principale (50 Hz)
    def cycle(self):
        t = self.maintenant()
        # 1. evenements de la ventouse programmes
        for ev in [e for e in self.evenements if e[0] <= t]:
            self.pub_ventouse.publish(Bool(data=ev[1]))
            self.evenements.remove(ev)
        # 2. initialisation : on attend les angles et la TF, puis on va en position d'attente
        if self.origine_R0 is None:
            # arm_controller cree son abonnement quand il est configure : avant, un message serait perdu
            if self.q is None or self.pub_traj.get_subscription_count() == 0:
                return
            if self.t_pret is None:
                self.t_pret = t
            if t - self.t_pret < 1.0:                          # 1 s de plus : le controleur est actif
                return
            try:
                tf = self.tf_buffer.lookup_transform('world', 'link0', Time())
            except Exception:
                return
            tr = tf.transform.translation
            self.origine_R0 = np.array([tr.x, tr.y, tr.z])
            self.q_attente = self.mgi_proche(self.p['attente'], self.q)
            debut = t + self.p['marge']
            pts = self.segment_articulaire([], np.array(self.q), self.q_attente, 0.0, 3.0)
            self.envoyer(debut, pts)
            self.t_libre = debut + 3.0
            self.etat = 'attente'
            self.get_logger().info(f'R0 a z = {self.origine_R0[2]:.3f} m ; le robot rejoint sa position d\'attente')
            return
        # 3. robot libre : prochaine prise
        if t < self.t_libre or not self.file:
            if t >= self.t_libre:
                self.etat = 'attente'
            return
        self.planifier(self.file.pop(0), t)

    # ------------------------------------------------------------------ planification d'une prise
    def planifier(self, d, t):
        p, v = self.p, self.vitesse
        if v <= 0.0:
            self.get_logger().warn('Tapis a l\'arret : prise reportee')
            self.file.insert(0, d)
            return

        def y_article(tt):
            return d['y'] + v * (tt - d['t'])

        T_avant_contact = p['t_approche'] + p['t_descente']
        t_s = t + p['marge']                                   # depart au plus tot
        t_c = t_s + T_avant_contact                            # contact au plus tot
        if y_article(t_c) < p['y_min_prise']:                  # trop tot : on attend qu'il entre dans la zone
            t_c = d['t'] + (p['y_min_prise'] - d['y']) / v
            t_s = t_c - T_avant_contact
        if y_article(t_c) > p['y_max_prise']:
            self.stats['manques'] += 1
            self.get_logger().warn(f"Article {d['id']} ({d['classe']}) hors d'atteinte : il passera sans etre retire")
            return

        x, z0 = d['x'], p['z_dessus_article']
        q0 = np.array(self.q_attente)
        self.verif = {'appels': 0, 'pos_max_mm': 0.0, 'ang_max_deg': 0.0}
        pts = []
        # a) approche articulaire au-dessus du point ou l'article sera a la fin de l'approche
        t_b = p['t_approche']
        q_b = self.mgi_proche((x, y_article(t_s + t_b), z0 + p['hauteur_approche']), q0)
        if q_b is None:
            return self.echec(d)
        self.segment_articulaire(pts, q0, q_b, 0.0, t_b)

        # b) descente, prise, montee : l'outil suit l'article (MGI tous les 50 ms)
        def z_suivi(r):                                        # r = temps relatif au debut de la trajectoire
            if r <= t_b + p['t_descente']:
                return z0 + p['hauteur_approche'] - (p['hauteur_approche'] + 0.001) * cubique((r - t_b) / p['t_descente'])
            if r <= t_b + p['t_descente'] + p['t_prise']:
                return z0 - 0.001                              # 1 mm d'appui sur l'article
            r2 = (r - t_b - p['t_descente'] - p['t_prise']) / p['t_montee']
            return z0 - 0.001 + (p['hauteur_degagement'] + 0.001) * cubique(min(r2, 1.0))
        t_fin_suivi = t_b + p['t_descente'] + p['t_prise'] + p['t_montee']
        q_prec = q_b
        r = t_b
        while r < t_fin_suivi - 1e-9:
            r = min(r + 0.05, t_fin_suivi)
            q = self.mgi_proche((x, y_article(t_s + r), z_suivi(r)), q_prec)
            if q is None:
                return self.echec(d)
            pts.append((r, q))
            q_prec = q
        # c) transfert au-dessus du bac, lacher, retour en attente
        bx, by, bz = p['bac_rebuts']
        q_bac = self.mgi_proche((bx, by, bz + p['hauteur_lacher']), q_prec)
        if q_bac is None:
            return self.echec(d)
        r_bac = t_fin_suivi + p['t_transfert']
        self.segment_articulaire(pts, q_prec, q_bac, t_fin_suivi, p['t_transfert'])
        pts.append((r_bac + p['t_lacher'], q_bac))
        r_fin = r_bac + p['t_lacher'] + p['t_retour']
        self.segment_articulaire(pts, q_bac, q0, r_bac + p['t_lacher'], p['t_retour'])

        self.envoyer(t_s, pts)
        t_contact = t_s + t_b + p['t_descente']
        self.phases = [(t_s, 'approche'), (t_s + t_b, 'descente en suivant le tapis'), (t_contact, 'prise par la ventouse'),
                       (t_contact + p['t_prise'], 'remontée'), (t_s + t_fin_suivi, 'transfert vers le bac'),
                       (t_s + r_bac, 'lâcher'), (t_s + r_bac + p['t_lacher'], 'retour en attente'),
                       (t_s + r_fin, 'attente')]
        self.derniere_prise = {'id': d['id'], 'classe': d['classe'], 'x': round(x, 3),
                               'y_prise': round(y_article(t_contact), 3), 't_contact': round(t_contact, 2),
                               'attente_s': round(t_s - t, 2), 'cycle_s': round(r_fin, 2)}
        self.evenements += [(t_contact + 0.05, True), (t_s + r_bac + 0.1, False)]
        self.publier_rapport(d, t, t_s, t_contact, (x, y_article(t_contact), z0 - 0.001), pts)
        self.t_libre = t_s + r_fin
        self.etat = 'prise'
        self.stats['prises_prevues'] += 1
        self.get_logger().info(
            f"Article {d['id']} ({d['classe']}) : prise en y = {y_article(t_contact):+.3f} m a t = {t_contact:.2f} s "
            f"(depart dans {t_s - t:.1f} s, cycle {r_fin:.1f} s)")

    def publier_rapport(self, d, t, t_s, t_contact, p_contact, pts):
        """J11 : rapport de la prise pour le tableau de bord (/supervision/mgi)."""
        verif, self.verif = self.verif, None
        q_contact = min(pts, key=lambda rq: abs(t_s + rq[0] - t_contact))[1]
        q_ref = min(pts, key=lambda rq: abs(t_s + rq[0] - t_contact + 0.05))[1]
        rapport = self.rapport_mgi(p_contact, q_ref, np.array(q_contact))
        # trajectoire planifiee, un point tous les 0,1 s : [instant (temps simule), q1..q6 en degres]
        traj, dernier = [], -1.0
        for r, q in [(0.0, self.q_attente)] + pts:
            if r - dernier >= 0.099 or r == pts[-1][0]:
                traj.append([round(t_s + r, 3)] + [round(math.degrees(a), 2) for a in q])
                dernier = r
        self.pub_mgi.publish(String(data=json.dumps({
            'id': d['id'], 'classe': d['classe'], 't_calcul': round(t, 3), 't_contact': round(t_contact, 3),
            'contact': rapport, 'verification': {k: round(v, 5) if isinstance(v, float) else v
                                                 for k, v in verif.items()},
            'trajectoire': traj, 'phases': [[round(a, 3), n] for a, n in self.phases],
            'points_envoyes': len(pts)})))

    def echec(self, d):
        self.verif = None
        self.stats['echecs_mgi'] += 1
        self.get_logger().error(f"Article {d['id']} : un point de la trajectoire est hors d'atteinte (MGI)")

    # ------------------------------------------------------------------ trajectoires
    @staticmethod
    def segment_articulaire(pts, qa, qb, r0, duree, n=None):
        """Profil cubique de qa a qb entre r0 et r0 + duree (temps relatifs), ajoute a pts."""
        n = n or max(10, int(duree / 0.05))
        for k in range(1, n + 1):
            tau = k / n
            pts.append((r0 + tau * duree, qa + cubique(tau) * (qb - qa)))
        return pts

    def envoyer(self, t_depart, pts):
        """Un seul message, date : arm_controller commence la trajectoire a l'instant t_depart (temps simule)."""
        msg = JointTrajectory()
        msg.header.stamp = TimeMsg(sec=int(t_depart), nanosec=int((t_depart - int(t_depart)) * 1e9))
        msg.joint_names = NOMS
        temps = np.array([r for r, _ in pts])
        Q = np.array([q for _, q in pts])
        vitesses = np.gradient(Q, temps, axis=0) if len(pts) > 2 else np.zeros_like(Q)
        vitesses[-1] = 0.0
        for r, q, qd in zip(temps, Q, vitesses):
            pt = JointTrajectoryPoint()
            pt.positions = [float(a) for a in q]
            pt.velocities = [float(a) for a in qd]
            pt.time_from_start = Duration(sec=int(r), nanosec=int((r - int(r)) * 1e9))
            msg.points.append(pt)
        self.pub_traj.publish(msg)

    def publier_etat(self):
        t = self.maintenant()
        phase = self.etat
        for debut, nom in self.phases:
            if t >= debut:
                phase = nom
        if self.phases and t < self.phases[0][0]:
            phase = "attente de l'article"
        self.pub_etat.publish(String(data=json.dumps({'etat': self.etat, 'phase': phase, 'file': len(self.file),
                                                      'derniere_prise': self.derniere_prise, **self.stats})))


def main():
    rclpy.init()
    noeud = Superviseur()
    try:
        rclpy.spin(noeud)
    except KeyboardInterrupt:
        pass
    noeud.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

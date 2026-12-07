#!/usr/bin/env python3
"""J13 : mission du robot mobile (AMR) : evacuer les rebuts du bac vers le broyeur.

Cycle :
  1. A sa borne, le robot attend que le bac des rebuts contienne 'seuil_bac' pieces (lu dans /convoyeur/etat).
  2. Il va se ranger a cote du bac (Nav2 : action navigate_to_pose ; carte + lidar + AMCL).
  3. Il attend que le RX90 soit libre (/supervision/etat : en attente, aucune prise prevue), puis le bac bascule
     et les pieces tombent dans sa benne.
  4. Il recule en ligne droite jusqu'au broyeur, dont la tremie de reception est juste derriere le bac, et
     bascule sa benne : les pieces glissent dans la
     tremie, montent par le convoyeur incline et tombent dans le broyeur. Le niveau des granules monte.
  5. Il retourne a sa borne (ou directement au bac s'il s'est de nouveau rempli).

Les deplacements du robot sont ceux de Nav2. Les pieces, elles, sont animees par ce noeud (comme l'ejection de
la presse) : leur pose est imposee dans Gazebo, gravite coupee, pendant le basculement du bac, le vol vers la benne,
le basculement de la benne et la montee sur le convoyeur. Dans la benne, pendant le trajet, elles sont libres
(physique Gazebo, gravite active) : elles roulent avec le robot.

Sorties : /amr/etat (JSON pour le tableau de bord), /amr/set_joint_trajectory (angle de la benne),
          /logistique/retirer_du_bac (les pieces emportees), poses imposees dans Gazebo.
Le noeud compare aussi la position estimee par AMCL (TF map -> amr_base_footprint) a la position vraie du robot
dans Gazebo (/get_entity_state) : c'est la precision de la localisation, affichee au tableau de bord.
"""
import json
import math
import random

import numpy as np
import rclpy
import yaml
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import DeleteEntity, GetEntityState, SetEntityState, SetLinkProperties
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

PIVOT_BENNE = (-0.30, 0.0, 0.32)        # axe de basculement de la benne dans amr_base_footprint (URDF)
FOND_BENNE = 0.006                      # epaisseur du fond de la benne
BAC = {'lx': 0.36, 'ly': 0.30, 'h': 0.22}   # memes cotes que cao/generer_monde.py
ANGLE_BAC = math.radians(-100.0)        # basculement du bac (vers le robot mobile)
ANGLE_BENNE = -0.95                     # basculement de la benne (rad)
MASSE_PIECE = 0.030                     # kg (model.sdf des articles)
EPAISSEUR = 0.012
DEFAUTS = ['sans_trou', 'ebrechee', 'brulure', 'hors_cote', 'ok']


# ------------------------------------------------------------------ outils geometriques
def cubique(u):
    u = min(max(u, 0.0), 1.0)
    return 3 * u * u - 2 * u ** 3


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def homogene(R=np.eye(3), t=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def quat_vers_mat(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def mat_vers_quat(R):
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = 2 * math.sqrt(tr + 1.0)
        return np.array([(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, s / 4])
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2 * math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
    q = np.zeros(4)
    q[i], q[j], q[k], q[3] = s / 4, (R[j, i] + R[i, j]) / s, (R[k, i] + R[i, k]) / s, (R[k, j] - R[j, k]) / s
    return q


def slerp(q0, q1, u):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    d = float(np.dot(q0, q1))
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + u * (q1 - q0)
        return q / np.linalg.norm(q)
    a = math.acos(d)
    return (math.sin((1 - u) * a) * q0 + math.sin(u * a) * q1) / math.sin(a)


def pose_vers_T(p):
    return homogene(quat_vers_mat(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w),
                    (p.position.x, p.position.y, p.position.z))


class Mission(Node):
    def __init__(self):
        super().__init__('mission_amr')
        self.declare_parameter('cellule', '')
        self.declare_parameter('seuil_bac', 5)
        with open(self.get_parameter('cellule').value) as fh:
            self.p = yaml.safe_load(fh)['convoyeur_node']['ros__parameters']
        self.seuil = int(self.get_parameter('seuil_bac').value)
        p = self.p
        bx, by, bz = p['bac_rebuts']
        xh, yh = p['broyeur']
        self.pivot_bac = np.array([bx - BAC['lx'] / 2, by, bz])
        self.tremie = {'xh': xh, 'yh': yh, 'bord': yh + 0.30}
        # destinations (repere map = monde) : x, y, lacet du robot
        self.destinations = {
            'bac': (bx - 0.62, by + 0.04, math.pi / 2),                       # benne a cote du bac
            # au broyeur : l'arriere a 12 cm de la tremie. Le robot y arrive depuis le bac en reculant tout droit
            # (la tremie est juste derriere lui) : pas de demi-tour a cote de la tremie
            'broyeur': (bx - 0.62, yh + 0.30 + 0.12 + 0.32, math.pi / 2),
            'borne': tuple(p['base_amr']),
        }
        # convoyeur incline du broyeur (memes cotes que generer_equipements.py)
        self.pied = np.array([xh - 0.15, yh, 0.16])
        self.tete = np.array([xh - 1.33, yh, 1.20])
        self.gorge = np.array([xh - 1.52, yh, 1.05])
        self.pente = math.atan2(self.tete[2] - self.pied[2], self.pied[0] - self.tete[0])
        self.z_tiroir = 0.09

        self.cli_nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cli_get = self.create_client(GetEntityState, '/get_entity_state')
        self.cli_set = self.create_client(SetEntityState, '/set_entity_state')
        self.cli_prop = self.create_client(SetLinkProperties, '/set_link_properties')
        self.cli_suppr = self.create_client(DeleteEntity, '/delete_entity')
        self.pub_benne = self.create_publisher(JointTrajectory, '/amr/set_joint_trajectory', 10)
        self.pub_vitesse = self.create_publisher(Twist, '/amr/cmd_vel', 10)
        self.pub_retirer = self.create_publisher(String, '/logistique/retirer_du_bac', 10)
        self.pub_etat = self.create_publisher(String, '/amr/etat', 10)
        self.create_subscription(String, '/convoyeur/etat', self.on_convoyeur, 10)
        self.create_subscription(String, '/supervision/etat', self.on_superviseur, 10)
        self.create_subscription(Odometry, '/amr/odom', self.on_odom, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.etat = 'demarrage'
        self.convoyeur = {}
        self.superviseur = {}
        self.t_libre = None                 # depuis quand le RX90 est libre
        self.charge = []                    # pieces dans la benne : {nom, type}
        self.reste_bac = []                 # pieces du bac dont Gazebo n'a pas donne la pose (reprises ensuite)
        self.anims = []                     # animations de pieces en cours
        self.anim_bac = None                # basculement du bac en cours
        self.anim_benne = None              # basculement de la benne en cours
        self.nav = None                     # navigation en cours
        self.essais = 0
        self.missions = 0
        self.broyees = {t: 0 for t in DEFAUTS}
        self.perdues = 0
        self.distance = 0.0
        self.odom_prec = None
        self.odom = None                    # (x, y, lacet) de l'odometrie des roues
        self.accostage = None               # marche arriere en cours : pose de depart
        self.recul = 0.0
        self.loc = None                     # derniere comparaison AMCL / Gazebo
        self.t_mission = None
        self.durees = []
        self.niveau = 0.0                   # granules dans le tiroir du broyeur (m)
        self.historique = []                # (t, etat) des changements d'etat

        self.create_timer(0.05, self.cycle)
        self.create_timer(1.0 / 25, self.animer)
        self.create_timer(0.5, self.verifier_localisation)
        self.create_timer(0.2, self.publier)
        self.get_logger().info(f'Robot mobile : il videra le bac des rebuts des {self.seuil} pieces')

    # ------------------------------------------------------------------ entrees
    def maintenant(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_convoyeur(self, msg):
        self.convoyeur = json.loads(msg.data)

    def on_superviseur(self, msg):
        self.superviseur = json.loads(msg.data)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.odom = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        if self.odom_prec is not None:
            d = math.hypot(p.x - self.odom_prec[0], p.y - self.odom_prec[1])
            if d < 0.5:                                  # (un saut = remise a zero de l'odometrie)
                self.distance += d
        self.odom_prec = (p.x, p.y)

    def passer(self, etat):
        if etat != self.etat:
            self.get_logger().info(f'Robot mobile : {etat}')
            self.etat = etat
            self.historique = (self.historique + [(round(self.maintenant(), 1), etat)])[-12:]

    # ------------------------------------------------------------------ machine a etats
    def services_prets(self):
        return all(c.service_is_ready() for c in (self.cli_get, self.cli_set, self.cli_prop, self.cli_suppr))

    def rx90_libre(self):
        """Le RX90 n'ira pas au bac pendant le vidage : il attend, sans prise prevue, rien dans la ventouse."""
        s, c = self.superviseur, self.convoyeur
        libre = (s.get('etat') == 'attente' and s.get('file', 1) == 0 and c.get('tenu') is None
                 and c.get('vers_bac', 1) == 0)
        t = self.maintenant()
        if not libre:
            self.t_libre = None
            return False
        if self.t_libre is None:
            self.t_libre = t
        return t - self.t_libre > 1.0

    def cycle(self):
        t = self.maintenant()
        dans_bac = len(self.convoyeur.get('bac', []))
        if self.etat == 'demarrage':
            if self.cli_nav.server_is_ready() and self.services_prets() and self.pose_amcl() is not None:
                self.passer('à la borne')
        elif self.etat == 'à la borne':
            if dans_bac >= self.seuil:
                self.t_mission = t
                self.aller('bac')
        elif self.etat.startswith('vers ') or self.etat == 'retour à la borne':
            self.suivre_navigation()
        elif self.etat == 'recul vers le broyeur':
            self.accoster()
        elif self.etat == 'attente du RX90':
            if self.rx90_libre():
                self.vider_bac()
        elif self.etat == 'vidage du bac':
            if self.anim_bac is None and not any(a['phase'] == 'bac' for a in self.anims):
                if self.charge:
                    self.accostage = self.odom
                    self.recul = self.destinations['bac'][1] - self.destinations['broyeur'][1]
                    self.passer('recul vers le broyeur')
                else:
                    self.aller('borne')
        elif self.etat == 'déchargement':
            if self.anim_benne is None:
                self.missions += 1
                if self.t_mission is not None:
                    self.durees = (self.durees + [t - self.t_mission])[-10:]
                if dans_bac >= self.seuil:
                    self.t_mission = t
                    self.aller('bac')
                else:
                    self.aller('borne')

    # ------------------------------------------------------------------ navigation (Nav2)
    def aller(self, ou):
        x, y, lacet = self.destinations[ou]
        but = NavigateToPose.Goal()
        but.pose = PoseStamped()
        but.pose.header.frame_id = 'map'
        but.pose.header.stamp = self.get_clock().now().to_msg()
        but.pose.pose.position.x, but.pose.pose.position.y = float(x), float(y)
        but.pose.pose.orientation.z, but.pose.pose.orientation.w = math.sin(lacet / 2), math.cos(lacet / 2)
        self.nav = {'destination': ou, 'resultat': None, 'distance_restante': None, 'temps': 0.0,
                    'recuperations': 0, 'debut': self.maintenant()}
        nav = self.nav
        futur = self.cli_nav.send_goal_async(but, feedback_callback=lambda f, n=nav: self.on_retour_nav(f, n))
        futur.add_done_callback(lambda f, n=nav: self.on_but_accepte(f, n))
        self.passer({'bac': 'vers le bac', 'broyeur': 'vers le broyeur', 'borne': 'retour à la borne'}[ou])

    def on_but_accepte(self, futur, nav):
        poignee = futur.result()
        if poignee is None or not poignee.accepted:
            nav['resultat'] = 'refuse'
            return
        poignee.get_result_async().add_done_callback(lambda f, n=nav: self.on_resultat_nav(f, n))

    def on_retour_nav(self, retour, nav):
        f = retour.feedback
        nav['distance_restante'] = round(f.distance_remaining, 2)
        nav['temps'] = round(f.navigation_time.sec + 1e-9 * f.navigation_time.nanosec, 1)
        nav['recuperations'] = f.number_of_recoveries

    def on_resultat_nav(self, futur, nav):
        r = futur.result()
        nav['resultat'] = 'ok' if r is not None and r.status == 4 else 'echec'     # 4 = SUCCEEDED

    def suivre_navigation(self):
        nav = self.nav
        if nav is None or nav['resultat'] is None:
            return
        ou = nav['destination']
        if nav['resultat'] != 'ok':
            self.essais += 1
            self.get_logger().warn(f'Robot mobile : navigation vers {ou} en echec (essai {self.essais})')
            if self.essais <= 3:
                self.aller(ou)
            else:
                self.essais = 0
                self.aller('borne' if ou != 'borne' else 'borne')
            return
        self.essais = 0
        if ou == 'bac':
            self.passer('attente du RX90')
        else:
            self.passer('à la borne')

    def accoster(self):
        """Marche arriere en ligne droite, du bac jusqu'a la tremie du broyeur, juste derriere : vitesse et cap
        regles sur l'odometrie des roues (comme un AMR qui se met a quai)."""
        if self.odom is None or self.accostage is None:
            return
        x0, y0, lacet0 = self.accostage
        x, y, lacet = self.odom
        fait = math.hypot(x - x0, y - y0)
        cmd = Twist()
        if fait < self.recul:
            cmd.linear.x = -max(0.05, min(0.15, 0.6 * (self.recul - fait)))
            cmd.angular.z = -1.5 * ((lacet - lacet0 + math.pi) % (2 * math.pi) - math.pi)
            self.pub_vitesse.publish(cmd)
            return
        self.pub_vitesse.publish(cmd)                       # arret
        self.accostage = None
        self.decharger()

    # ------------------------------------------------------------------ localisation
    def pose_amcl(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'amr_base_footprint', Time())
        except Exception:
            return None
        tr, q = tf.transform.translation, tf.transform.rotation
        return tr.x, tr.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def verifier_localisation(self):
        if not self.cli_get.service_is_ready():
            return
        futur = self.cli_get.call_async(GetEntityState.Request(name='amr', reference_frame='world'))
        estime = self.pose_amcl()

        def fini(f, est=estime):
            r = f.result()
            if r is None or not r.success or est is None:
                return
            p, q = r.state.pose.position, r.state.pose.orientation
            lacet = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            d_lacet = (est[2] - lacet + math.pi) % (2 * math.pi) - math.pi
            self.loc = {'vrai': [round(p.x, 3), round(p.y, 3), round(lacet, 3)],
                        'amcl': [round(est[0], 3), round(est[1], 3), round(est[2], 3)],
                        'ecart_cm': round(100 * math.hypot(est[0] - p.x, est[1] - p.y), 1),
                        'ecart_deg': round(math.degrees(d_lacet), 1)}
        futur.add_done_callback(fini)

    # ------------------------------------------------------------------ appels Gazebo
    def imposer(self, nom, T, v=(0, 0, 0)):
        req = SetEntityState.Request()
        req.state = EntityState(name=nom, reference_frame='world')
        req.state.pose.position.x, req.state.pose.position.y, req.state.pose.position.z = map(float, T[:3, 3])
        q = mat_vers_quat(T[:3, :3])
        o = req.state.pose.orientation
        o.x, o.y, o.z, o.w = map(float, q)
        req.state.twist.linear.x, req.state.twist.linear.y, req.state.twist.linear.z = map(float, v)
        self.cli_set.call_async(req)

    def gravite(self, nom, type_, active):
        m, h = MASSE_PIECE, EPAISSEUR
        r = 0.026 if type_ == 'hors_cote' else 0.030
        req = SetLinkProperties.Request(link_name=f'{nom}::corps', gravity_mode=active, mass=m,
                                        ixx=m * (3 * r * r + h * h) / 12, iyy=m * (3 * r * r + h * h) / 12,
                                        izz=m * r * r / 2, ixy=0.0, ixz=0.0, iyz=0.0)
        req.com.position.z = h / 2
        req.com.orientation.w = 1.0
        self.cli_prop.call_async(req)

    def lire_poses(self, noms, suite):
        """Demande a Gazebo la pose de chaque entite, puis appelle suite({nom: T}) quand tout est arrive."""
        poses, appel = {}, {'fait': False}
        if not noms:
            suite(poses)
            return

        def terminer():
            if not appel['fait']:
                appel['fait'] = True
                if 'minuterie' in appel:
                    self.destroy_timer(appel['minuterie'])
                suite(poses)

        def fini(f, nom):
            r = f.result()
            poses[nom] = pose_vers_T(r.state.pose) if r is not None and r.success else None
            if len(poses) == len(noms):
                terminer()
        for nom in noms:
            self.cli_get.call_async(GetEntityState.Request(name=nom, reference_frame='world')) \
                .add_done_callback(lambda f, n=nom: fini(f, n))
        # une reponse de Gazebo peut se perdre quand il est tres charge : on n'attend pas plus de 3 s
        appel['minuterie'] = self.create_timer(3.0, lambda: (self.get_logger().warn(
            f'Gazebo : {len(noms) - len(poses)} pose(s) sans reponse, on continue sans elles'), terminer()))

    def T_bac(self, angle):
        return homogene(rot_y(angle), self.pivot_bac)

    def T_benne(self, T_robot, angle):
        return T_robot @ homogene(rot_y(angle), PIVOT_BENNE)

    # ------------------------------------------------------------------ 1. vidage du bac dans la benne
    def vider_bac(self):
        contenu = list(self.convoyeur.get('bac', [])) + self.reste_bac
        self.reste_bac = []
        self.passer('vidage du bac')
        noms = [a['nom'] for a in contenu]
        self.pub_retirer.publish(String(data=json.dumps(noms)))
        types = {a['nom']: a['type'] for a in contenu}
        self.anim_bac = {'t0': None}                       # demarre quand les poses sont connues

        def suite(poses):
            def suite2(p_robot):
                T_robot = p_robot.get('amr')
                if T_robot is None:
                    self.anim_bac = None
                    return
                t0 = self.maintenant() + 0.1
                T_b0 = self.T_benne(T_robot, 0.0)
                n = 0
                for nom in noms:
                    T = poses.get(nom)
                    if T is None:                             # pas de reponse : il reste au bac, au prochain vidage
                        self.reste_bac.append({'nom': nom, 'type': types[nom]})
                        continue
                    self.gravite(nom, types[nom], False)
                    k = n
                    u, v = 0.10 + 0.10 * (k % 4), -0.12 + 0.12 * ((k // 4) % 3)
                    z = FOND_BENNE + 0.006 + EPAISSEUR * (k // 12)
                    cible = T_b0 @ homogene(rot_z(random.uniform(-math.pi, math.pi)), (u, v, z))
                    self.anims.append({'phase': 'bac', 'nom': nom, 'type': types[nom], 't0': t0,
                                       'T_rel': np.linalg.inv(self.T_bac(0.0)) @ T, 'depart': 0.75 + 0.12 * k,
                                       'cible': cible, 'T_dep': None})
                    n += 1
                self.anim_bac = {'t0': t0, 'fin_vol': 0.75 + 0.12 * n + 0.6}
            self.lire_poses(['amr'], suite2)
        self.lire_poses(noms, suite)

    # ------------------------------------------------------------------ 2. dechargement au broyeur
    def decharger(self):
        self.passer('déchargement')
        charge, self.charge = self.charge, []
        noms = [a['nom'] for a in charge]
        types = {a['nom']: a['type'] for a in charge}
        self.anim_benne = {'t0': None}

        def suite(poses):
            def suite2(p_robot):
                T_robot = p_robot.get('amr')
                if T_robot is None:
                    self.anim_benne = None
                    return
                t0 = self.maintenant() + 0.2
                T_b0 = self.T_benne(T_robot, 0.0)
                inv_b0 = np.linalg.inv(T_b0)
                n = 0
                for nom in noms:
                    T = poses.get(nom)
                    if T is None:                             # pas de reponse : elle reste dans la benne
                        self.charge.append({'nom': nom, 'type': types[nom]})
                        continue
                    rel = inv_b0 @ T
                    if not (-0.1 < rel[0, 3] < 0.6 and abs(rel[1, 3]) < 0.25 and -0.05 < rel[2, 3] < 0.25):
                        self.perdues += 1                     # tombee pendant le trajet : on la retire
                        self.cli_suppr.call_async(DeleteEntity.Request(name=nom))
                        continue
                    self.gravite(nom, types[nom], False)
                    k = n
                    h = np.array([self.tremie['xh'] + random.uniform(-0.18, 0.18),
                                  self.tremie['yh'] + random.uniform(-0.12, 0.12), 0.17])
                    self.anims.append({'phase': 'benne', 'nom': nom, 'type': types[nom], 't0': t0, 'T_rel': rel,
                                       'T_robot': T_robot, 'depart': 1.0 + 0.10 * k, 'tremie': h,
                                       'v': random.uniform(-0.09, 0.09), 'T_dep': None})
                    n += 1
                self.anim_benne = {'t0': t0, 'T_robot': T_robot, 'fin': 1.0 + 0.10 * n + 0.9}
            self.lire_poses(['amr'], suite2)
        self.lire_poses(noms, suite)

    def angle_benne(self, t):
        """Angle commande de la benne, t = temps depuis le debut du dechargement."""
        a = self.anim_benne
        if a is None or a.get('fin') is None:
            return 0.0
        if t < 1.4:
            return ANGLE_BENNE * cubique(t / 1.4)
        if t < a['fin']:
            return ANGLE_BENNE
        return ANGLE_BENNE * (1.0 - cubique((t - a['fin']) / 1.2))

    def envoyer_benne(self, angle):
        """Angle de la benne, envoye a chaque pas d'animation au plugin gazebo_ros_joint_pose_trajectory
        (un seul point, applique tout de suite ; la benne est cinematique : elle garde cet angle)."""
        msg = JointTrajectory()
        msg.header.frame_id = 'world'
        msg.joint_names = ['amr_benne_joint']
        msg.points = [JointTrajectoryPoint(positions=[float(angle)])]
        self.pub_benne.publish(msg)

    # ------------------------------------------------------------------ animations (25 Hz)
    def angle_bac(self, t):
        a = self.anim_bac
        if t < 1.2:
            return ANGLE_BAC * cubique(t / 1.2)
        if t < a['fin_vol']:
            return ANGLE_BAC
        return ANGLE_BAC * (1.0 - cubique((t - a['fin_vol']) / 1.0))

    def animer(self):
        if not self.services_prets():
            return
        t = self.maintenant()
        # basculement du bac
        a = self.anim_bac
        if a is not None and a['t0'] is not None and t >= a['t0']:
            tt = t - a['t0']
            self.imposer('bac_rebuts', self.T_bac(self.angle_bac(tt)))
            if tt > a['fin_vol'] + 1.05:
                self.imposer('bac_rebuts', self.T_bac(0.0))
                self.anim_bac = None
        b = self.anim_benne
        if b is not None and b.get('fin') is not None and t >= b['t0']:
            self.envoyer_benne(self.angle_benne(t - b['t0']))
            if t - b['t0'] > b['fin'] + 1.3:
                self.envoyer_benne(0.0)
                self.anim_benne = None
        for an in list(self.anims):
            if t < an['t0']:
                continue
            fini = self.animer_bac(an, t - an['t0']) if an['phase'] == 'bac' else self.animer_benne(an, t - an['t0'])
            if fini:
                self.anims.remove(an)

    def animer_bac(self, an, tt):
        """Piece du bac : solidaire du bac qui bascule, puis vol jusqu'a sa place dans la benne."""
        if tt < an['depart']:
            self.imposer(an['nom'], self.T_bac(self.angle_bac(tt)) @ an['T_rel'])
            return False
        if an['T_dep'] is None:
            an['T_dep'] = self.T_bac(self.angle_bac(an['depart'])) @ an['T_rel']
        u = (tt - an['depart']) / 0.55
        p0, p1 = an['T_dep'][:3, 3], an['cible'][:3, 3]
        if u >= 1.0:
            T = an['cible'].copy()
            T[2, 3] += 0.004
            self.imposer(an['nom'], T)
            self.gravite(an['nom'], an['type'], True)
            self.charge.append({'nom': an['nom'], 'type': an['type']})
            return True
        p = p0 + u * (p1 - p0)
        p[2] += 0.12 * math.sin(math.pi * u)
        q = slerp(mat_vers_quat(an['T_dep'][:3, :3]), mat_vers_quat(an['cible'][:3, :3]), u)
        v = (p1 - p0) / 0.55
        v[2] += 0.12 * math.pi / 0.55 * math.cos(math.pi * u)
        self.imposer(an['nom'], homogene(quat_vers_mat(*q), p), v)
        return False

    def animer_benne(self, an, tt):
        """Piece de la benne : solidaire de la benne qui bascule, glisse hors de la benne, tombe dans la tremie,
        monte par le convoyeur incline et tombe dans le broyeur (ou elle est supprimee : elle est broyee)."""
        T_robot = an['T_robot']
        ang = self.angle_benne(min(tt, an['depart']))
        if tt < an['depart']:
            self.imposer(an['nom'], self.T_benne(T_robot, ang) @ an['T_rel'])
            return False
        if an['T_dep'] is None:
            an['T_dep'] = self.T_benne(T_robot, ang) @ an['T_rel']
            bec = self.T_benne(T_robot, ANGLE_BENNE) @ homogene(t=(-0.07, an['T_rel'][1, 3] * 0.6, 0.02))
            an['bec'] = bec[:3, 3]
            an['R_tapis'] = rot_y(self.pente) @ rot_z(random.uniform(-math.pi, math.pi))   # a plat sur le tapis
        s = tt - an['depart']
        q_dep = mat_vers_quat(an['T_dep'][:3, :3])
        etapes = [('glisse', 0.30), ('chute', 0.40), ('tremie', 0.45)]
        L = np.linalg.norm(self.tete - self.pied)
        etapes += [('monte', L / 0.35), ('gorge', 0.35)]
        for nom_etape, duree in etapes:
            if s < duree:
                u = s / duree
                break
            s -= duree
        else:
            self.cli_suppr.call_async(DeleteEntity.Request(name=an['nom']))
            self.broyees[an['type'] if an['type'] in self.broyees else 'ok'] += 1
            self.niveau = min(0.48, self.niveau + 0.003)
            T = homogene(t=(0, 0, self.z_tiroir + self.niveau))
            self.imposer('broyeur_granules', T)
            return True
        depart_tapis = self.pied + np.array([0.0, an['v'], 0.0])
        if nom_etape == 'glisse':
            p = an['T_dep'][:3, 3] + u * u * (an['bec'] - an['T_dep'][:3, 3])
            R = an['T_dep'][:3, :3]
        elif nom_etape == 'chute':
            p = an['bec'] + u * (an['tremie'] - an['bec'])
            p[2] = an['bec'][2] + (an['tremie'][2] - an['bec'][2]) * u * u
            R = quat_vers_mat(*slerp(q_dep, mat_vers_quat(rot_z(1.0)), u))
        elif nom_etape == 'tremie':
            p = an['tremie'] + cubique(u) * (depart_tapis - an['tremie'])
            R = quat_vers_mat(*slerp(mat_vers_quat(rot_z(1.0)), mat_vers_quat(an['R_tapis']), u))
        elif nom_etape == 'monte':
            fin = self.tete + np.array([0.0, an['v'], 0.0])
            p = depart_tapis + u * (fin - depart_tapis)
            R = an['R_tapis']
        else:
            fin = self.tete + np.array([0.0, an['v'], 0.0])
            p = fin + u * (self.gorge + np.array([0.0, an['v'] * 0.5, 0.0]) - fin)
            p[2] = fin[2] + (self.gorge[2] - fin[2]) * u * u
            R = an['R_tapis']
        self.imposer(an['nom'], homogene(R, p))
        return False

    # ------------------------------------------------------------------ sortie pour le tableau de bord
    def publier(self):
        pose = self.pose_amcl()
        nav = None
        if self.nav is not None and self.etat in ('vers le bac', 'vers le broyeur', 'retour à la borne'):
            nav = {k: self.nav[k] for k in ('destination', 'distance_restante', 'temps', 'recuperations')}
        total = sum(self.broyees.values())
        self.pub_etat.publish(String(data=json.dumps({
            't': round(self.maintenant(), 2), 'etat': self.etat, 'missions': self.missions,
            'seuil': self.seuil, 'dans_bac': len(self.convoyeur.get('bac', [])), 'dans_benne': len(self.charge),
            'broyees': self.broyees, 'total_broye': total, 'masse_kg': round(total * MASSE_PIECE, 3),
            'perdues': self.perdues, 'distance_m': round(self.distance, 1),
            'pose': None if pose is None else [round(v, 3) for v in pose],
            'localisation': self.loc, 'navigation': nav,
            'duree_moyenne': round(sum(self.durees) / len(self.durees), 1) if self.durees else None,
            'destinations': {k: [round(v, 3) for v in d] for k, d in self.destinations.items()},
            'historique': self.historique,
            'niveau_granules': round(self.niveau / 0.48, 3)}, ensure_ascii=False)))


def main():
    rclpy.init()
    noeud = Mission()
    try:
        rclpy.spin(noeud)
    except KeyboardInterrupt:
        pass
    noeud.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

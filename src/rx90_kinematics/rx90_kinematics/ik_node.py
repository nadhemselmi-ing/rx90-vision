"""Noeud MGI du RX90 : on clique un point dans RViz, le robot calcule ses 6 angles
(methode de Paul + decouplage du poignet rotule) et y amene son outil, pince vers le bas.

Deux modes (parametre 'mode') :
  - 'rviz'   (J4) : pas de simulateur, ce noeud publie lui-meme /joint_states (il "est" le robot) ;
  - 'gazebo' (J5) : Gazebo publie les vrais angles sur /joint_states ; ce noeud les LIT et envoie
                    sa cible a ros2_control sous forme de trajectoire (/arm_controller/joint_trajectory)."""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformListener

NOMS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
# Butees articulaires (radians), identiques a celles de l'URDF.
# q2 et q3 : debattements du RX90 reel, recentres sur le zero du DS
# (q2 = -90 deg : bras vertical ; q3 = +90 deg : avant-bras dans le prolongement du bras).
BUTEES = [(-2.79, 2.79), (-3.97, 0.83), (-0.92, 4.06),
          (-4.71, 4.71), (-1.83, 2.09), (-4.71, 4.71)]


# ----------------------------------------------------------------------
#  Modele geometrique : fonctions pures (testables sans ROS)
# ----------------------------------------------------------------------
def dh(alpha, a, theta, d):
    """Matrice de passage DHM (Khalil)."""
    ca, sa = math.cos(alpha), math.sin(alpha)
    ct, st = math.cos(theta), math.sin(theta)
    return np.array([[ct, -st, 0.0, a],
                     [ca * st, ca * ct, -sa, -d * sa],
                     [sa * st, sa * ct, ca, d * ca],
                     [0.0, 0.0, 0.0, 1.0]])


def tableau_dhm(q, L):
    """Le tableau DHM du DS : (alpha_{i-1}, a_{i-1}, theta_i, d_i)."""
    return [(0.0, 0.0, q[0], 0.0),
            (-math.pi / 2, L['d2'], q[1], 0.0),
            (0.0, L['d3'], q[2], L['r3']),
            (math.pi / 2, 0.0, q[3], L['r4']),
            (-math.pi / 2, 0.0, q[4], 0.0),
            (math.pi / 2, 0.0, q[5], 0.0),
            (0.0, 0.0, 0.0, L['r7'])]


def mgd(q, L, jusqua=7):
    """Produit des matrices DHM : 0H_jusqua (7 = l'outil)."""
    H = np.eye(4)
    for ligne in tableau_dhm(q, L)[:jusqua]:
        H = H @ dh(*ligne)
    return H


def mgi(T, L):
    """MGI analytique. T = situation voulue de l'outil (4x4, dans R0).
    Renvoie la liste de toutes les solutions [q1..q6] (jusqu'a 8)."""
    R, P = T[:3, :3], T[:3, 3]
    a = R[:, 2]
    # 1. Centre du poignet : on recule de r7 le long de l'axe d'approche
    Pw = P - L['r7'] * a
    px, py, pz = Pw
    solutions = []

    rho2 = px ** 2 + py ** 2 - L['r3'] ** 2
    if rho2 < 0:
        return []                       # trop pres de l'axe 1 : inaccessible
    for e1 in (1.0, -1.0):              # epaule : 2 choix
        # 2. q1 par l'equation -s1.Px + c1.Py = r3 (type 2)
        q1 = math.atan2(py, px) - math.atan2(L['r3'], e1 * math.sqrt(rho2))
        U = math.cos(q1) * px + math.sin(q1) * py - L['d2']
        # 3. q3 par la somme des carres (type 8)
        s3 = (U ** 2 + pz ** 2 - L['d3'] ** 2 - L['r4'] ** 2) / (2 * L['d3'] * L['r4'])
        if abs(s3) > 1.0:
            continue                    # trop loin ou trop pres : inaccessible
        for e3 in (1.0, -1.0):          # coude : 2 choix
            q3 = math.atan2(s3, e3 * math.sqrt(1.0 - s3 ** 2))
            # 4. q2 par le systeme lineaire en s2, c2 (type 3)
            B1 = L['d3'] + L['r4'] * math.sin(q3)
            B2 = L['r4'] * math.cos(q3)
            q2 = math.atan2(B2 * U - B1 * pz, B1 * U + B2 * pz)
            # 5. Orientation : M = (0R3)^T . R  identifiee a 3R6
            R03 = mgd([q1, q2, q3, 0, 0, 0], L, jusqua=3)[:3, :3]
            M = R03.T @ R
            for k in (0, 1):            # poignet : 2 choix (q4 ou q4 + pi)
                q4 = math.atan2(M[2, 2], M[0, 2]) + k * math.pi
                s5 = math.cos(q4) * M[0, 2] + math.sin(q4) * M[2, 2]
                q5 = math.atan2(s5, -M[1, 2])
                if abs(s5) < 1e-9:      # singularite : seule q4 + q6 est definie
                    q4 = 0.0
                    q6 = math.atan2(M[2, 0], M[0, 0]) if M[1, 2] < 0 else math.atan2(M[2, 0], -M[0, 0])
                    solutions.append([q1, q2, q3, q4, q5, q6])
                    break
                q6 = math.atan2(-M[1, 1] / s5, M[1, 0] / s5)
                solutions.append([q1, q2, q3, q4, q5, q6])
    return solutions


def ramener_dans_butees(sol, q_actuel):
    """Pour chaque angle, choisit q, q+2pi ou q-2pi : dans les butees et le plus proche
    de la position actuelle. Renvoie None si un angle sort des butees."""
    resultat = []
    for i, q in enumerate(sol):
        bas, haut = BUTEES[i]
        candidats = [q + k * 2 * math.pi for k in (-1, 0, 1) if bas <= q + k * 2 * math.pi <= haut]
        if not candidats:
            return None
        resultat.append(min(candidats, key=lambda c: abs(c - q_actuel[i])))
    return resultat


def orientation_pince_vers_le_bas(px, py):
    """Outil vertical vers le bas (z7 = -z0), x7 horizontal et tourne vers la base du robot."""
    phi = math.atan2(py, px)
    x7 = [-math.cos(phi), -math.sin(phi), 0.0]
    y7 = [-math.sin(phi), math.cos(phi), 0.0]
    z7 = [0.0, 0.0, -1.0]
    return np.array([x7, y7, z7]).T          # colonnes = s, n, a


def configuration(q, L):
    """Configuration d'une solution, comme sur un robot industriel :
    epaule 'avant'/'arriere' et coude 'haut'/'bas'."""
    O2, O3, O4 = (mgd(q, L, jusqua=k)[:3, 3] for k in (2, 3, 4))
    epaule = 'avant' if math.cos(q[0] - math.atan2(O4[1], O4[0])) > 0 else 'arriere'
    bras = O4 - O2
    ecart = (O3 - O2) - bras * np.dot(O3 - O2, bras) / np.dot(bras, bras)
    coude = 'haut' if ecart[2] > 0 else 'bas'
    return epaule, coude


def quaternion_vers_matrice(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


# ----------------------------------------------------------------------
#  Le noeud ROS 2
# ----------------------------------------------------------------------
class IkNode(Node):
    def __init__(self):
        super().__init__('ik_node')
        for nom, val in [('d2', 0.05), ('d3', 0.45), ('r3', 0.05), ('r4', 0.45), ('r7', 0.10),
                         ('duree', 2.0),            # duree d'un mouvement (s)
                         ('epaule', 'avant'),       # configuration souhaitee : avant / arriere
                         ('coude', 'haut'),         # configuration souhaitee : haut / bas
                         ('hauteur_approche', 0.0),  # outil au-dessus du point clique (m)
                         ('mode', 'rviz')]:         # J5 : 'rviz' (J4) ou 'gazebo'
            self.declare_parameter(nom, val)

        self.mode = self.get_parameter('mode').value
        self.q = [0.0] * 6              # position actuelle (configuration initiale du DS)
        self.q_depart = list(self.q)
        self.q_cible = list(self.q)
        self.t_debut = None             # instant du debut du mouvement
        self.q_recu = False             # J5 : a-t-on deja recu les angles de Gazebo ?

        # Entrees / sorties communes aux deux modes
        self.create_subscription(PointStamped, 'clicked_point', self.on_clic, 10)
        self.pub_marker = self.create_publisher(Marker, 'ik/markers', 10)
        self.pub_ok = self.create_publisher(Bool, 'arm/reachable', 10)

        if self.mode == 'gazebo':
            # J5 : Gazebo est le robot. On LIT ses angles, on ENVOIE des trajectoires au controleur.
            self.create_subscription(JointState, 'joint_states', self.on_joints, 10)
            self.pub_traj = self.create_publisher(JointTrajectory, 'arm_controller/joint_trajectory', 10)
        else:
            # J4 : pas de simulateur, c'est nous qui publions les angles a 50 Hz
            self.pub_joints = self.create_publisher(JointState, 'joint_states', 10)
            self.create_timer(0.02, self.tick)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_timer(1.0, self.publier_table)  # la table, pour pouvoir cliquer dessus
        self.get_logger().info(f'Noeud MGI pret (mode {self.mode}) : outil "Publish Point" dans RViz, '
                               'puis clic sur la table')

    def L(self):
        return {n: self.get_parameter(n).value for n in ('d2', 'd3', 'r3', 'r4', 'r7')}

    # ---------- J5 : angles mesures par Gazebo ----------
    def on_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in NOMS):
            self.q = [pos[n] for n in NOMS]
            self.q_recu = True

    # ---------- 1. Reception d'un clic ----------
    def on_clic(self, msg):
        if self.mode == 'gazebo' and not self.q_recu:
            self.get_logger().warn('Pas encore d\'angles de Gazebo sur /joint_states : clic ignore')
            return
        # Le point est exprime dans le repere fixe de RViz : on le ramene dans R0 (link0)
        try:
            tf = self.tf_buffer.lookup_transform('link0', msg.header.frame_id, Time())
        except Exception as e:
            self.get_logger().error(f'Transformation impossible : {e}')
            return
        t, r = tf.transform.translation, tf.transform.rotation
        Rf = quaternion_vers_matrice(r.x, r.y, r.z, r.w)
        p = Rf @ np.array([msg.point.x, msg.point.y, msg.point.z]) + np.array([t.x, t.y, t.z])
        p[2] += self.get_parameter('hauteur_approche').value

        # Situation voulue de l'outil : position cliquee, pince vers le bas
        T = np.eye(4)
        T[:3, :3] = orientation_pince_vers_le_bas(p[0], p[1])
        T[:3, 3] = p

        L = self.L()
        toutes = mgi(T, L)
        valides = [s for s in (ramener_dans_butees(s, self.q) for s in toutes) if s is not None]

        if not valides:
            self.get_logger().warn(
                f'Cible ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}) INACCESSIBLE '
                f'({len(toutes)} solution(s) mathematique(s), aucune dans les butees) : le robot ne bouge pas')
            self.pub_ok.publish(Bool(data=False))
            self.publier_cible(p, accessible=False)
            return

        # 1. On garde la configuration demandee (epaule avant, coude haut par defaut)
        voulue = (self.get_parameter('epaule').value, self.get_parameter('coude').value)
        candidates = [s for s in valides if configuration(s, L) == voulue]
        if not candidates:
            self.get_logger().warn(f'Configuration {voulue} impossible ici : autre configuration utilisee')
            candidates = valides
        # 2. Parmi elles, celle qui demande le moins de mouvement
        choisie = min(candidates, key=lambda s: sum(abs(a - b) for a, b in zip(s, self.q)))
        ecart_mm = 1000 * np.linalg.norm(mgd(choisie, L)[:3, 3] - p)
        deg = ', '.join(f'{math.degrees(a):.1f}' for a in choisie)
        self.get_logger().info(
            f'Cible ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}) -> {len(valides)} solution(s) valide(s), '
            f'choisie {configuration(choisie, L)} : q = ({deg}) deg')
        self.get_logger().info(f'Verification MGD : ecart = {ecart_mm:.2e} mm')

        self.pub_ok.publish(Bool(data=True))
        self.publier_cible(p, accessible=True)
        # Lancement du mouvement
        if self.mode == 'gazebo':
            self.envoyer_trajectoire(choisie)
        else:
            self.q_depart = list(self.q)
            self.q_cible = choisie
            self.t_debut = self.get_clock().now()

    # ---------- 2a. Mouvement J4 : on publie nous-memes les angles (profil cubique) ----------
    def tick(self):
        if self.t_debut is not None:
            T = self.get_parameter('duree').value
            t = (self.get_clock().now() - self.t_debut).nanoseconds * 1e-9
            tau = min(t / T, 1.0)
            s = 3 * tau ** 2 - 2 * tau ** 3          # vitesse nulle au debut et a la fin
            self.q = [a + (b - a) * s for a, b in zip(self.q_depart, self.q_cible)]
            if tau >= 1.0:
                self.t_debut = None
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = NOMS
        msg.position = [float(a) for a in self.q]
        self.pub_joints.publish(msg)

    # ---------- 2b. Mouvement J5 : meme profil cubique, mais envoye d'un coup au controleur ----------
    def envoyer_trajectoire(self, q_cible, n=50):
        """Echantillonne q(t) = q_depart + s(t/T).(q_cible - q_depart) en n points (position + vitesse).
        Le JointTrajectoryController de ros2_control interpole entre ces points a 100 Hz."""
        T = self.get_parameter('duree').value
        qa, qb = np.array(self.q), np.array(q_cible)
        msg = JointTrajectory()
        msg.joint_names = NOMS
        for k in range(1, n + 1):
            tau = k / n
            s = 3 * tau ** 2 - 2 * tau ** 3          # position : profil cubique
            ds = 6 * tau * (1 - tau) / T             # vitesse : derivee de s par rapport au temps
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in qa + s * (qb - qa)]
            pt.velocities = [float(v) for v in ds * (qb - qa)]
            t = tau * T
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))
            msg.points.append(pt)
        self.pub_traj.publish(msg)
        self.get_logger().info(f'Trajectoire envoyee a arm_controller : {n} points sur {T:.1f} s')

    # ---------- 3. Affichage dans RViz ----------
    def publier_cible(self, p, accessible):
        m = Marker()
        m.header.frame_id = 'link0'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'cible', 0, Marker.SPHERE, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, p)
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.04
        m.color.r, m.color.g, m.color.b = (0.1, 0.9, 0.2) if accessible else (0.95, 0.1, 0.1)
        m.color.a = 0.8
        self.pub_marker.publish(m)

    def publier_table(self):
        """Une table devant le robot (plateau a 0,20 m du sol) : RViz a besoin d'une surface pour cliquer."""
        m = Marker()
        m.header.frame_id = 'link0'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'table', 1, Marker.CUBE, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = 0.60, 0.0, -0.24
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = 0.60, 1.00, 0.04
        m.color.r, m.color.g, m.color.b, m.color.a = 0.55, 0.45, 0.35, 1.0
        self.pub_marker.publish(m)


def main():
    rclpy.init()
    node = IkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()

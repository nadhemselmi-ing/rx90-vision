"""Noeud MGD : calcule la position de l'outil avec les matrices DHM du cours
et la compare a celle donnee par TF (calculee par ROS a partir de l'URDF)."""
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformListener


def dh(alpha, a, theta, d):
    """Matrice de passage DHM (Khalil) : Rot(x,alpha) Trans(x,a) Rot(z,theta) Trans(z,d)."""
    ca, sa = math.cos(alpha), math.sin(alpha)
    ct, st = math.cos(theta), math.sin(theta)
    return np.array([
        [ct,      -st,      0.0,  a],
        [ca * st,  ca * ct, -sa,  -d * sa],
        [sa * st,  sa * ct,  ca,   d * ca],
        [0.0,      0.0,      0.0,  1.0],
    ])


class FkNode(Node):
    def __init__(self):
        super().__init__('fk_node')

        # Dimensions du robot : memes valeurs que dans rx90.urdf.xacro
        self.declare_parameter('d2', 0.05)
        self.declare_parameter('d3', 0.45)
        self.declare_parameter('r3', 0.05)
        self.declare_parameter('r4', 0.45)
        self.declare_parameter('r7', 0.10)
        # -1.0 = modele correct ; +1.0 = erreur volontaire sur le signe de alpha1
        self.declare_parameter('signe_alpha1', -1.0)

        # Les 10 dernieres mesures (angles + instant), de la plus ancienne a la plus recente
        self.mesures = deque(maxlen=10)

        # 1. Abonnement : on recoit les angles du robot
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)

        # 2. TF : un "buffer" qui memorise tous les reperes publies par ROS
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 3. Publications : la sphere verte pour RViz et l'ecart pour rqt_plot
        self.pub_marker = self.create_publisher(Marker, 'fk/marker', 10)
        self.pub_erreur = self.create_publisher(Float64, 'fk/erreur_mm', 10)

        # 4. Calcul 10 fois par seconde
        self.create_timer(0.1, self.tick)
        self.get_logger().info('Noeud MGD demarre : comparaison MGD (DHM) / TF')

    def on_joints(self, msg):
        """Appelee a chaque message /joint_states : on range les angles dans l'ordre joint1..joint6."""
        positions = dict(zip(msg.name, msg.position))
        try:
            q = [positions[f'joint{i}'] for i in range(1, 7)]
        except KeyError:
            return  # message incomplet : on l'ignore
        self.mesures.append((q, msg.header.stamp))

    def mgd(self, q):
        """Produit des 7 matrices DHM : renvoie la matrice homogene 0H7."""
        p = lambda nom: self.get_parameter(nom).value
        d2, d3, r3, r4, r7 = p('d2'), p('d3'), p('r3'), p('r4'), p('r7')
        alpha1 = p('signe_alpha1') * math.pi / 2

        tableau = [  # (alpha_{i-1}, a_{i-1}, theta_i, d_i) : le tableau DHM du DS
            (0.0,          0.0, q[0], 0.0),   # ligne 1
            (alpha1,       d2,  q[1], 0.0),   # ligne 2
            (0.0,          d3,  q[2], r3),    # ligne 3
            (math.pi / 2,  0.0, q[3], r4),    # ligne 4
            (-math.pi / 2, 0.0, q[4], 0.0),   # ligne 5
            (math.pi / 2,  0.0, q[5], 0.0),   # ligne 6
            (0.0,          0.0, 0.0,  r7),    # ligne 7 : l'outil
        ]
        H = np.eye(4)
        for ligne in tableau:
            H = H @ dh(*ligne)
        return H

    def tick(self):
        if not self.mesures:
            return

        # robot_state_publisher publie TF quelques millisecondes APRES avoir recu les angles.
        # On prend donc la mesure la plus recente pour laquelle TF est deja disponible.
        for q, stamp in reversed(self.mesures):
            if self.tf_buffer.can_transform('link0', 'tool0', Time.from_msg(stamp)):
                break
        else:
            return  # aucun TF disponible pour l'instant (demarrage)

        # Position de l'outil selon NOS matrices DHM
        p_mgd = self.mgd(q)[:3, 3]
        self.publier_sphere(p_mgd, stamp)

        # Position de l'outil selon ROS (TF), au meme instant que les angles
        tf = self.tf_buffer.lookup_transform('link0', 'tool0', Time.from_msg(stamp))
        t = tf.transform.translation
        p_tf = np.array([t.x, t.y, t.z])

        # Ecart entre les deux, en millimetres
        erreur_mm = 1000.0 * float(np.linalg.norm(p_mgd - p_tf))
        self.pub_erreur.publish(Float64(data=erreur_mm))
        self.get_logger().info(
            f'MGD : ({p_mgd[0]: .4f}, {p_mgd[1]: .4f}, {p_mgd[2]: .4f}) | '
            f'TF : ({p_tf[0]: .4f}, {p_tf[1]: .4f}, {p_tf[2]: .4f}) | '
            f'ecart = {erreur_mm:.2e} mm',
            throttle_duration_sec=0.5)

    def publier_sphere(self, p, stamp):
        """Dessine une sphere verte dans RViz a la position calculee par le MGD."""
        m = Marker()
        m.header.frame_id = 'link0'
        m.header.stamp = stamp
        m.ns = 'mgd'
        m.id = 0
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, p)
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.05
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.9, 0.2, 0.7
        self.pub_marker.publish(m)


def main():
    rclpy.init()
    node = FkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass  # Ctrl+C : arret propre, sans message d'erreur
    node.destroy_node()
    rclpy.try_shutdown()

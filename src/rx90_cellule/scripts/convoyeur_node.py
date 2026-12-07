#!/usr/bin/env python3
"""Tapis roulant de la ligne de production (J6).

- Toutes les 'periode_apparition' secondes, la presse depose un article sur le tapis : conforme, ou
  avec un des 4 defauts (sans_trou, ebrechee, brulure, hors_cote) avec la probabilite 'proba_defaut'.
- Le tapis fait avancer les articles a la vitesse 'vitesse'. La bande n'a pas de frottement dans Gazebo :
  ce noeud impose la position et la vitesse de chaque article (service /set_entity_state, 2 fois par seconde).
- Au bout du tapis, l'article n'est plus guide : il tombe dans la caisse des conformes (physique Gazebo).
- Le noeud publie la verite terrain (/convoyeur/articles) : elle servira a mesurer la precision de la vision.
- J8, ventouse virtuelle : quand /ventouse/commande passe a True, l'article situe sous le bout de l'outil
  (a moins de 3 cm) est saisi et suit l'outil (pose imposee 50 fois par seconde a partir de la TF tool0) ;
  a False, il est lache et tombe (physique Gazebo). Le bilan du tri est publie dans /convoyeur/etat.

- J12, presse a injecter : a chaque cycle (periode_apparition), le moule s'ouvre (plateau mobile anime), la
  piece apparait sur le demi-moule mobile, est ejectee, tombe dans la goulotte et glisse jusqu'en tete de tapis.
  Pendant ce trajet, sa pose est imposee 30 fois par seconde (gravite coupee) ; elle devient un article du tapis
  quand elle s'y pose.

- J13, robot mobile : le contenu du bac des rebuts est publie dans /convoyeur/etat ('bac'). Quand le robot mobile
  vide le bac, mission_amr.py publie la liste des articles qu'il emporte sur /logistique/retirer_du_bac : ce noeud
  cesse alors de les suivre (mission_amr.py les deplace, puis les supprime dans le broyeur).

Entrees : /convoyeur/commande (std_msgs/String) : 'marche' ou 'arret' ; /ventouse/commande (std_msgs/Bool) ;
          /logistique/retirer_du_bac (JSON : liste de noms d'articles).
Sorties : /convoyeur/articles et /convoyeur/etat (JSON dans un std_msgs/String),
          /cellule/marqueurs (MarkerArray : la ligne et les articles dans RViz).
"""
import json
import math
import os
import random

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import DeleteEntity, SetEntityState, SetLinkProperties, SpawnEntity
from geometry_msgs.msg import Pose, Quaternion
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

DEFAUTS = ['sans_trou', 'ebrechee', 'brulure', 'hors_cote']
EPAISSEUR = 0.012


def cubique(u):
    u = min(max(u, 0.0), 1.0)
    return 3 * u * u - 2 * u ** 3


def quaternion_lacet(psi):
    return Quaternion(x=0.0, y=0.0, z=math.sin(psi / 2), w=math.cos(psi / 2))


def matrice(position, q):
    """Matrice homogene 4x4 a partir d'une position (x, y, z) et d'un quaternion (x, y, z, w)."""
    x, y, z, w = q
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = position
    return T


def vers_pose(T):
    """Matrice homogene -> geometry_msgs/Pose."""
    R = T[:3, :3]
    w = math.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1.0 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1.0 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    p = Pose()
    p.position.x, p.position.y, p.position.z = map(float, T[:3, 3])
    p.orientation = Quaternion(x=x, y=y, z=z, w=w)
    return p


class Convoyeur(Node):
    def __init__(self):
        super().__init__('convoyeur_node')
        defauts = {'vitesse': 0.08, 'periode_apparition': 4.0, 'proba_defaut': 0.35, 'graine': -1,
                   'x_ligne': 0.60, 'largeur_tapis': 0.30, 'z_tapis': 0.70, 'y_debut': -2.80,
                   'y_apparition': -2.70, 'y_fin': 1.50, 'decalage_max': 0.035, 'max_caisse': 12,
                   'camera_y': -1.60, 'camera_hauteur': 0.48, 'bac_rebuts': [0.0, -0.68, 0.55],
                   'grillage': False, 'max_bac': 15, 'course_moule': 0.20}
        for nom, val in defauts.items():
            self.declare_parameter(nom, val)
        self.p = {nom: self.get_parameter(nom).value for nom in defauts}
        graine = self.p['graine']
        self.hasard = random.Random(None if graine < 0 else graine)

        # Modeles SDF des articles : on remplace model:// par le chemin absolu des maillages
        modeles = os.path.join(get_package_share_directory('rx90_cellule'), 'models')
        self.sdf = {}
        for t in ['ok'] + DEFAUTS:
            with open(os.path.join(modeles, f'article_{t}', 'model.sdf')) as fh:
                self.sdf[t] = fh.read().replace('model://', 'file://' + modeles + '/')

        self.cli_spawn = self.create_client(SpawnEntity, '/spawn_entity')
        self.cli_etat = self.create_client(SetEntityState, '/set_entity_state')
        self.cli_suppr = self.create_client(DeleteEntity, '/delete_entity')
        self.cli_proprietes = self.create_client(SetLinkProperties, '/set_link_properties')

        self.articles = {}            # nom -> dict(type, x, y, lacet, etat, t)
        self.caisse = []              # articles tombes dans la caisse (du plus ancien au plus recent)
        self.compteurs = {t: 0 for t in ['ok'] + DEFAUTS}
        self.bac = []                 # articles tombes dans le bac des rebuts
        self.tenu = None              # article tenu par la ventouse
        self.bilan = {'defauts_retires': 0, 'conformes_retires': 0, 'defauts_livres': 0,
                      'conformes_livres': 0, 'tombes_au_sol': 0}
        self.n = 0
        self.en_marche = True
        self.t_prec = None
        self.t_cycle = None           # debut du cycle de moulage en cours
        self.ejecte = False
        self.dx_plateau = None
        # J12 : cotes de la presse (memes que cao/generer_equipements.py et generer_monde.py)
        P = self.p
        self.xj, self.yc, self.zc = P['x_ligne'], P['y_debut'] - 0.90, 1.25
        self.goulotte = (self.yc - 0.15, 1.014, P['y_debut'] + 0.05, P['z_tapis'] + 0.034)   # y0, z0, y1, z1

        self.create_subscription(String, '/convoyeur/commande', self.on_commande, 10)
        self.create_subscription(Bool, '/ventouse/commande', self.on_ventouse, 10)
        self.create_subscription(String, '/logistique/retirer_du_bac', self.on_retirer_du_bac, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub_articles = self.create_publisher(String, '/convoyeur/articles', 10)
        self.pub_etat = self.create_publisher(String, '/convoyeur/etat', 10)
        self.pub_marq = self.create_publisher(MarkerArray, '/cellule/marqueurs', 10)

        self.create_timer(0.05, self.avancer)          # integration de la position (20 Hz)
        self.create_timer(0.5, self.synchroniser)      # positions imposees dans Gazebo (2 Hz)
        self.create_timer(0.1, self.publier)           # verite terrain + marqueurs (10 Hz)
        self.create_timer(1.0 / 50, self.porter)       # article tenu par la ventouse (50 Hz)
        self.create_timer(1.0 / 30, self.animer)       # J12 : cycle de la presse et pieces ejectees (30 Hz)
        self.get_logger().info(
            f"Tapis pret : {self.p['vitesse']:.2f} m/s, un article toutes les {self.p['periode_apparition']:.1f} s, "
            f"{100 * self.p['proba_defaut']:.0f} % de defauts")

    # ------------------------------------------------------------------ commande
    def on_commande(self, msg):
        ordre = msg.data.strip().lower()
        if ordre in ('marche', 'arret'):
            self.en_marche = ordre == 'marche'
            self.get_logger().info(f'Tapis : {ordre}')
            self.synchroniser()

    # ------------------------------------------------------------------ cycle
    def on_retirer_du_bac(self, msg):
        """J13 : le robot mobile emporte ces articles : on ne les suit plus (ils ne sont pas supprimes ici)."""
        for nom in json.loads(msg.data):
            if nom in self.bac:
                self.bac.remove(nom)
                self.articles.pop(nom, None)

    def maintenant(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def avancer(self):
        t = self.maintenant()
        if self.t_prec is None or t <= 0.0:
            self.t_prec = t
            return
        dt, self.t_prec = t - self.t_prec, t
        if not self.cli_spawn.service_is_ready() or not self.cli_etat.service_is_ready():
            return
        if self.en_marche:
            for a in self.articles.values():
                if a['etat'] == 'tapis':
                    a['y'] += self.p['vitesse'] * dt
                    if a['y'] > self.p['y_fin']:
                        a['etat'], a['t'], a['dest'] = 'chute', t, 'caisse'   # plus guide : il tombe
        for nom, a in list(self.articles.items()):           # chute terminee : ou est-il tombe ?
            if a['etat'] == 'chute' and t - a['t'] > 3.0:
                defaut = a['type'] != 'ok'
                if a['dest'] == 'caisse':
                    a['etat'] = 'caisse'
                    self.caisse.append(nom)
                    self.bilan['defauts_livres' if defaut else 'conformes_livres'] += 1
                    if defaut:
                        self.get_logger().warn(f"{nom} ({a['type']}) est arrive dans la caisse des conformes")
                else:
                    bx, by, _ = self.p['bac_rebuts']
                    if abs(a['x'] - bx) < 0.17 and abs(a['y'] - by) < 0.14:
                        a['etat'] = 'bac'
                        self.bac.append(nom)
                        self.bilan['defauts_retires' if defaut else 'conformes_retires'] += 1
                        self.get_logger().info(f"{nom} ({a['type']}) est dans le bac des rebuts")
                    else:
                        self.bilan['tombes_au_sol'] += 1
                        self.get_logger().warn(f"{nom} ({a['type']}) lache hors du bac")
                        self.retirer(nom)
        while len(self.caisse) > self.p['max_caisse']:
            self.retirer(self.caisse.pop(0))
        while len(self.bac) > self.p['max_bac']:
            self.retirer(self.bac.pop(0))

    # ------------------------------------------------------------------ J12 : presse a injecter
    def animer(self):
        """Cycle de moulage : moule ferme (injection, refroidissement), ouverture, ejection, fermeture."""
        t = self.maintenant()
        if t <= 0.0 or not self.cli_spawn.service_is_ready() or not self.cli_etat.service_is_ready():
            return
        P, course = self.p['periode_apparition'], self.p['course_moule']
        if self.t_cycle is None:
            self.t_cycle = t
        if not self.en_marche:                       # ligne arretee : la presse attend, moule ferme
            self.t_cycle = t - min(t - self.t_cycle, P - 1.4)
        if t - self.t_cycle >= P:
            self.t_cycle += P * math.floor((t - self.t_cycle) / P)
            self.ejecte = False
        ph, a = t - self.t_cycle, max(P - 1.4, 0.1)
        if ph < a:
            dx = 0.0
        elif ph < a + 0.5:
            dx = course * cubique((ph - a) / 0.5)
        elif ph < a + 0.9:
            dx = course
            if not self.ejecte and self.en_marche:
                self.ejecte = True
                self.deposer_article()
        else:
            dx = course * (1.0 - cubique(min((ph - a - 0.9) / 0.5, 1.0)))
        if self.dx_plateau is None or abs(dx - self.dx_plateau) > 1e-4:
            self.dx_plateau = dx
            req = SetEntityState.Request()
            req.state = EntityState(name='presse_plateau_mobile', reference_frame='world')
            req.state.pose.position.x = dx
            req.state.pose.orientation.w = 1.0
            self.cli_etat.call_async(req)
        for nom, art in list(self.articles.items()):
            if art['etat'] == 'moulage':
                self.trajet_piece(nom, art, t)

    def z_goulotte(self, y):
        y0, z0, y1, z1 = self.goulotte
        return z0 + (z1 - z0) * (y - y0) / (y1 - y0)

    def trajet_piece(self, nom, a, t):
        """Piece moulee : ejection (0,25 s), chute dans la goulotte (0,3 s), glissade (0,8 s), pose sur le tapis (0,15 s).
        Repere de l'article : origine au centre de la face du dessous, axe z normal au disque."""
        s = t - a['t_ej']
        y0, z0, y1, z1 = self.goulotte
        pente = math.atan2(z1 - z0, y1 - y0)                   # rotation autour de x (negative : descend vers +y)
        r = 0.026 if a['type'] == 'hors_cote' else 0.030
        x_noyau = self.xj + self.p['course_moule']            # face du demi-moule mobile, moule ouvert
        x_ej = x_noyau - 0.075                                 # apres la course des ejecteurs
        lacet, pente_k, bascule = 0.0, 0.0, math.pi / 2       # bascule : pi/2 = disque vertical (face vers -x)
        if s < 0.25:                                           # ejection : la piece quitte le noyau
            u = cubique(s / 0.25)
            x, y, z = x_noyau - u * (x_noyau - x_ej), self.yc, self.zc
        elif s < 0.55:                                         # chute entre les plateaux (mouvement accelere)
            u = ((s - 0.25) / 0.30) ** 2
            x, y = x_ej, self.yc
            bascule = math.pi / 2 * (1 - 0.35 * u)
            z = self.zc + u * (self.z_goulotte(self.yc) + r * math.sin(math.pi / 2 * 0.65) - self.zc)
        elif s < 1.35:                                         # glissade dans la goulotte
            u = (s - 0.55) / 0.80
            y = self.yc + u * (y1 - 0.03 - self.yc)
            x = x_ej + cubique(u) * (a['x'] - x_ej)
            bascule = math.pi / 2 * 0.65 * max(0.0, 1 - u / 0.3)
            pente_k, lacet = pente * min(1.0, u / 0.3), a['lacet'] * u
            z = self.z_goulotte(y) + r * math.sin(bascule)
        elif s < 1.50:                                         # pose sur le tapis
            u = cubique((s - 1.35) / 0.15)
            y = (y1 - 0.03) + u * (self.p['y_apparition'] - (y1 - 0.03))
            x, lacet, pente_k = a['x'], a['lacet'], pente * (1 - u)
            z = self.z_goulotte(y1 - 0.03) + u * (self.p['z_tapis'] + 0.0005 - self.z_goulotte(y1 - 0.03))
        else:                                                  # sur le tapis : c'est un article comme les autres
            a['y'], a['etat'] = self.p['y_apparition'], 'tapis'
            self.gravite(nom, a, True)
            self.imposer(nom, a)
            return
        cz, sz, cx, sx = math.cos(lacet), math.sin(lacet), math.cos(pente_k), math.sin(pente_k)
        cy, sy = math.cos(-bascule), math.sin(-bascule)        # -pi/2 autour de y : la normale du disque vers -x
        Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
        Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
        Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
        T = np.eye(4)
        T[:3, :3] = Rz @ Rx @ Ry
        T[:3, 3] = (x, y, z)
        req = SetEntityState.Request()
        req.state = EntityState(name=nom, pose=vers_pose(T), reference_frame='world')
        self.cli_etat.call_async(req)

    def deposer_article(self):
        if self.hasard.random() < self.p['proba_defaut']:
            type_ = self.hasard.choice(DEFAUTS)
        else:
            type_ = 'ok'
        self.n += 1
        nom = f'article_{self.n:03d}'
        a = {'type': type_, 'x': self.p['x_ligne'] + self.hasard.uniform(-1, 1) * self.p['decalage_max'],
             'y': self.p['y_apparition'], 'lacet': self.hasard.uniform(-math.pi, math.pi), 'etat': 'moulage',
             't': 0.0, 't_ej': self.maintenant()}
        req = SpawnEntity.Request()
        req.name, req.xml, req.reference_frame = nom, self.sdf[type_], 'world'
        # la piece apparait dans le moule ouvert, contre le demi-moule mobile (disque vertical)
        req.initial_pose.position.x = self.xj + self.p['course_moule']
        req.initial_pose.position.y = self.yc
        req.initial_pose.position.z = self.zc
        req.initial_pose.orientation = Quaternion(x=0.0, y=-math.sin(math.pi / 4), z=0.0, w=math.cos(math.pi / 4))
        futur = self.cli_spawn.call_async(req)
        futur.add_done_callback(lambda f, nom=nom, a=a: self.apparu(f, nom, a))

    def apparu(self, futur, nom, a):
        rep = futur.result()
        if rep is not None and rep.success:
            self.articles[nom] = a
            self.compteurs[a['type']] += 1
            if a['etat'] == 'moulage':
                self.gravite(nom, a, False)              # trajet impose : la gravite ne le tire pas entre deux poses
            else:
                self.imposer(nom, a)
        else:
            self.get_logger().warn(f'Apparition de {nom} impossible')

    def pose(self, a):
        p = Pose()
        p.position.x, p.position.y, p.position.z = a['x'], a['y'], self.p['z_tapis'] + 0.0005
        p.orientation = quaternion_lacet(a['lacet'])
        return p

    def imposer(self, nom, a):
        req = SetEntityState.Request()
        req.state = EntityState(name=nom, pose=self.pose(a), reference_frame='world')
        req.state.twist.linear.y = self.p['vitesse'] if self.en_marche else 0.0
        self.cli_etat.call_async(req)

    def synchroniser(self):
        for nom, a in self.articles.items():
            if a['etat'] == 'tapis':
                self.imposer(nom, a)

    # ------------------------------------------------------------------ ventouse (J8)
    def pose_outil(self):
        try:
            tf = self.tf_buffer.lookup_transform('world', 'tool0', Time())
        except Exception:
            return None
        t, r = tf.transform.translation, tf.transform.rotation
        return matrice((t.x, t.y, t.z), (r.x, r.y, r.z, r.w))

    def outil_predit(self):
        """Pose de l'outil MAINTENANT et sa vitesse. La TF arrive avec un peu de retard : on prend la plus recente,
        on mesure la vitesse sur les 50 ms precedentes (historique de la TF), puis on extrapole jusqu'a maintenant."""
        try:
            tf1 = self.tf_buffer.lookup_transform('world', 'tool0', Time())
            t1 = Time.from_msg(tf1.header.stamp)
            tf0 = self.tf_buffer.lookup_transform('world', 'tool0', t1 - Duration(seconds=0.05))
        except Exception:
            return None, np.zeros(3)
        tr, r = tf1.transform.translation, tf1.transform.rotation
        T = matrice((tr.x, tr.y, tr.z), (r.x, r.y, r.z, r.w))
        p0 = tf0.transform.translation
        vitesse = (T[:3, 3] - np.array([p0.x, p0.y, p0.z])) / 0.05
        retard = min(max(self.maintenant() - t1.nanoseconds * 1e-9, 0.0), 0.1)
        T[:3, 3] += vitesse * retard
        return T, vitesse

    def on_ventouse(self, msg):
        T_outil, _ = self.outil_predit()
        if T_outil is None:
            self.get_logger().warn('Ventouse : position de l\'outil inconnue (TF tool0)')
            return
        bout = T_outil[:3, 3]
        if msg.data and self.tenu is None:
            z_dessus = self.p['z_tapis'] + EPAISSEUR
            candidats = [(math.hypot(a['x'] - bout[0], a['y'] - bout[1]), nom) for nom, a in self.articles.items()
                         if a['etat'] == 'tapis' and abs(bout[2] - z_dessus) < 0.02]
            proches = [c for c in candidats if c[0] < 0.03]
            if not proches:
                self.get_logger().warn(f'Ventouse : aucun article sous l\'outil en ({bout[0]:.3f}, {bout[1]:.3f}, '
                                       f'{bout[2]:.3f})')
                return
            ecart, nom = min(proches)
            a = self.articles[nom]
            T_art = matrice((a['x'], a['y'], self.p['z_tapis'] + 0.0005),
                            (0.0, 0.0, math.sin(a['lacet'] / 2), math.cos(a['lacet'] / 2)))
            a['T_rel'] = np.linalg.inv(T_outil) @ T_art          # l'article reste fixe par rapport a l'outil
            a['etat'] = 'saisi'
            a['gravite'] = True
            self.tenu = nom
            self.gravite(nom, a, False)       # tenu par la ventouse : la gravite ne le fait plus tomber entre deux poses
            self.get_logger().info(f"Ventouse : {nom} ({a['type']}) saisi, a {1000 * ecart:.1f} mm de l'axe de l'outil")
        elif not msg.data and self.tenu is not None:
            a = self.articles.get(self.tenu)
            if a is not None:
                T_art = T_outil @ a['T_rel']
                a['x'], a['y'] = float(T_art[0, 3]), float(T_art[1, 3])
                a['etat'], a['t'], a['dest'] = 'chute', self.maintenant(), 'bac'
                self.gravite(self.tenu, a, True)
                req = SetEntityState.Request()
                req.state = EntityState(name=self.tenu, pose=vers_pose(T_art), reference_frame='world')
                self.cli_etat.call_async(req)                    # vitesse nulle : il tombe a la verticale
                self.get_logger().info(f'Ventouse : {self.tenu} lache en ({a["x"]:.3f}, {a["y"]:.3f})')
            self.tenu = None

    def gravite(self, nom, a, active):
        """Active ou coupe la gravite de l'article (service /set_link_properties du plugin gazebo_ros_properties).
        Le service fixe aussi la masse et l'inertie : on renvoie celles du fichier model.sdf."""
        if not self.cli_proprietes.service_is_ready():
            return
        m, h = 0.030, EPAISSEUR
        r = 0.026 if a['type'] == 'hors_cote' else 0.030
        req = SetLinkProperties.Request(link_name=f'{nom}::corps', gravity_mode=active, mass=m,
                                        ixx=m * (3 * r * r + h * h) / 12, iyy=m * (3 * r * r + h * h) / 12,
                                        izz=m * r * r / 2, ixy=0.0, ixz=0.0, iyz=0.0)
        req.com.position.z = h / 2
        req.com.orientation.w = 1.0
        futur = self.cli_proprietes.call_async(req)
        futur.add_done_callback(lambda f: a.__setitem__('gravite', active) if f.result() and f.result().success else None)

    def porter(self):
        """Replace l'article tenu sous l'outil, 50 fois par seconde. Entre deux appels, Gazebo le deplace avec la
        vitesse imposee : on lui donne celle de l'outil (mesuree sur la TF), et sa gravite est coupee pendant la
        prise. Il suit donc l'outil en douceur, sans tomber puis etre remonte (sans cela, il tremblait).
        Si la gravite n'a pas pu etre coupee, on ajoute g.dt/2 vers le haut, qui compense la chute en moyenne."""
        if self.tenu is None or not self.cli_etat.service_is_ready():
            return
        a = self.articles.get(self.tenu)
        T_outil, vitesse = self.outil_predit()
        if a is None or T_outil is None:
            return
        T_art = T_outil @ a['T_rel']
        req = SetEntityState.Request()
        req.state = EntityState(name=self.tenu, pose=vers_pose(T_art), reference_frame='world')
        req.state.twist.linear.x = float(vitesse[0])
        req.state.twist.linear.y = float(vitesse[1])
        req.state.twist.linear.z = float(vitesse[2] + (9.81 * (1.0 / 50) / 2 if a.get('gravite', True) else 0.0))
        self.cli_etat.call_async(req)

    def retirer(self, nom):
        self.articles.pop(nom, None)
        self.cli_suppr.call_async(DeleteEntity.Request(name=nom))

    # ------------------------------------------------------------------ sorties
    def publier(self):
        t = self.t_prec if self.t_prec is not None else self.maintenant()
        sur_tapis = [{'nom': n, 'type': a['type'], 'defaut': a['type'] != 'ok', 'x': round(a['x'], 4),
                      'y': round(a['y'], 4), 'z': self.p['z_tapis'] + EPAISSEUR, 'lacet': round(a['lacet'], 4)}
                     for n, a in sorted(self.articles.items()) if a['etat'] == 'tapis']
        # 't' = instant (temps simule) ou ces positions sont exactes ; a l'instant t2 : y + vitesse * (t2 - t)
        self.pub_articles.publish(String(data=json.dumps(
            {'t': round(t, 3), 'vitesse': self.p['vitesse'] if self.en_marche else 0.0, 'articles': sur_tapis})))
        self.pub_etat.publish(String(data=json.dumps({
            'marche': self.en_marche, 'vitesse': self.p['vitesse'], 'sur_tapis': len(sur_tapis),
            'produits': self.compteurs, 'dans_caisse': len(self.caisse), 'tenu': self.tenu,
            'bilan_tri': self.bilan,
            'bac': [{'nom': n, 'type': self.articles[n]['type']} for n in self.bac if n in self.articles],
            'vers_bac': sum(1 for a in self.articles.values() if a['etat'] == 'chute' and a.get('dest') == 'bac')})))
        self.pub_marq.publish(self.marqueurs(sur_tapis))

    def marqueur(self, ns, i, type_, xyz, taille, rgba, lacet=0.0):
        m = Marker()
        m.header.frame_id = 'world'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, i, type_, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, xyz)
        m.pose.orientation = quaternion_lacet(lacet)
        m.scale.x, m.scale.y, m.scale.z = map(float, taille)
        m.color.r, m.color.g, m.color.b, m.color.a = map(float, rgba)
        return m

    def marqueurs(self, sur_tapis):
        p, ma = self.p, MarkerArray()
        x, w, zt = p['x_ligne'], p['largeur_tapis'], p['z_tapis']
        L = p['y_fin'] - p['y_debut']
        ma.markers.append(self.marqueur('ligne', 0, Marker.CUBE, (x, p['y_debut'] + L / 2, zt - 0.005),
                                        (w, L, 0.01), (0.12, 0.12, 0.13, 1.0)))
        ma.markers.append(self.marqueur('ligne', 1, Marker.CUBE, (x, p['camera_y'], zt + p['camera_hauteur'] / 2 + 0.04),
                                        (0.46, 0.60, p['camera_hauteur'] + 0.08), (0.3, 0.32, 0.35, 0.25)))
        bx, by, bz = p['bac_rebuts']
        ma.markers.append(self.marqueur('ligne', 2, Marker.CUBE, (bx, by, bz - 0.11), (0.36, 0.30, 0.22), (0.8, 0.1, 0.1, 0.6)))
        ma.markers.append(self.marqueur('ligne', 3, Marker.CUBE, (x, p['y_fin'] + 0.075, 0.30), (0.60, 0.55, 0.50),
                                        (0.1, 0.5, 0.25, 0.6)))
        ids = set()
        for a in sur_tapis:
            i = int(a['nom'].split('_')[1])
            ids.add(i)
            couleur = (0.95, 0.75, 0.1, 1.0) if not a['defaut'] else (0.9, 0.2, 0.1, 1.0)
            ma.markers.append(self.marqueur('articles', i, Marker.CYLINDER, (a['x'], a['y'], zt + EPAISSEUR / 2),
                                            (0.06, 0.06, EPAISSEUR), couleur, a['lacet']))
            t = self.marqueur('types', i, Marker.TEXT_VIEW_FACING, (a['x'], a['y'], zt + 0.06), (0, 0, 0.03),
                              (1, 1, 1, 1))
            t.text = a['type']
            ma.markers.append(t)
        for i in getattr(self, '_ids_prec', set()) - ids:    # articles sortis du tapis : on efface
            for ns in ('articles', 'types'):
                m = Marker()
                m.header.frame_id, m.ns, m.id, m.action = 'world', ns, i, Marker.DELETE
                ma.markers.append(m)
        self._ids_prec = ids
        return ma


def main():
    rclpy.init()
    noeud = Convoyeur()
    try:
        rclpy.spin(noeud)
    except KeyboardInterrupt:
        pass
    noeud.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

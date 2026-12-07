#!/usr/bin/env python3
"""Tableau de bord de la ligne (J10-J11), deux onglets :
  - Camera : ou est la camera d'inspection, et comment elle juge un article (J10) ;
  - Robot  : le MGI de chaque prise, la verification par le MGD, les trajectoires articulaires (J11) ;
  - Robot mobile : la carte de Nav2, le robot localise par AMCL, son lidar et son chemin, les missions vers
    le broyeur et le compte des pieces recyclees (J13).

    http://localhost:8080

Le noeud rassemble ce que publient les autres noeuds et le sert au navigateur, sans dependance en plus de ROS :
  /          la page (web/index.html)
  /etat      flux d'evenements (Server-Sent Events) : un instantane JSON 5 fois par seconde
  /vue       flux video MJPEG de la camera 'spectateur' (vue d'ensemble de la ligne, filmee dans Gazebo)
  /camera    flux video MJPEG de l'image annotee par la vision (ou de l'image brute si la vision ne tourne pas)
  /carte.png la carte d'occupation de Nav2 (/map), en PNG (J13)
  /polices/  polices de caracteres de la page (Barlow, licence OFL), livrees avec le paquet

Pour dessiner les reperes (camera, champ, distance jusqu'au robot) au bon endroit sur la vue d'ensemble,
le noeud envoie la matrice de projection P (3 x 4) de la camera spectateur : un point (X, Y, Z) du monde
tombe au pixel (u, v) = (p1 / p3, p2 / p3), avec (p1, p2, p3) = P . (X, Y, Z, 1).
"""
import json
import math
import os
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import CameraInfo, Image, JointState, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from rx90_kinematics.ik_node import NOMS, mgd

L_RX90 = {'d2': 0.05, 'd3': 0.45, 'r3': 0.05, 'r4': 0.45, 'r7': 0.10}   # longueurs DHM (m), comme le superviseur


def projection(K, pose):
    """Matrice P = K . [R | t] de la camera spectateur, posee en (x, y, z, tangage, lacet) dans le monde.

    Repere du capteur Gazebo : x vers l'avant, y a gauche, z en haut (R = Rz(lacet) . Ry(tangage)).
    Repere optique (celui de K) : x a droite, y en bas, z vers l'avant.
    """
    x, y, z, tangage, lacet = pose
    ct, st, cl, sl = math.cos(tangage), math.sin(tangage), math.cos(lacet), math.sin(lacet)
    R = np.array([[cl, -sl, 0], [sl, cl, 0], [0, 0, 1]]) @ np.array([[ct, 0, st], [0, 1, 0], [-st, 0, ct]])
    capteur_vers_optique = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])
    Rco = capteur_vers_optique @ R.T                    # monde -> optique
    C = np.array([x, y, z])
    return np.asarray(K) @ np.hstack([Rco, (-Rco @ C).reshape(3, 1)])


class Flux:
    """Derniere image JPEG d'un flux video, encodee seulement si un navigateur la regarde."""

    def __init__(self):
        self.jpeg, self.n, self.clients = None, 0, 0
        self.stamp = None                    # instant (temps simule) ou l'image a ete prise

    def recevoir(self, msg, verrou, une_sur=1):
        if self.clients == 0:
            return
        self.n += 1
        if self.n % une_sur:
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        if msg.encoding == 'rgb8':
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 78])
        if ok:
            with verrou:
                self.jpeg = jpg.tobytes()
                self.stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class TableauDeBord(Node):
    def __init__(self):
        super().__init__('tableau_de_bord')
        self.declare_parameter('port', 8080)
        self.port = self.get_parameter('port').value
        cellule = get_package_share_directory('rx90_cellule')
        supervision = get_package_share_directory('rx90_supervision')
        with open(os.path.join(cellule, 'config', 'cellule.yaml')) as fh:
            self.ligne = yaml.safe_load(fh)['convoyeur_node']['ros__parameters']
        self.dossier_web = os.path.join(supervision, 'web')

        self.verrou = threading.Lock()
        self.instantane = b'{}'
        self.flux = {'vue': Flux(), 'camera': Flux()}
        self.t_annotee = 0.0                 # derniere image annotee recue (temps reel)
        self.reel = None
        self.camera, self.vue = {}, None
        self.evaluation = {}
        self.derniere_detection = None
        self.classes_vues = {}               # nom de l'article -> classe decidee par la vision

        # J11 : robot
        self.q_historique = []               # [t, q1..q6 en degres], 15 s, 25 echantillons par seconde
        self.q_mesure = None
        self.rapport_mgi, self.superviseur = None, {}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 20)
        self.create_subscription(String, '/supervision/mgi', self.on_mgi,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/supervision/etat', self.on_superviseur, 10)
        self.create_subscription(String, '/convoyeur/articles', self.on_reel, 10)
        self.create_subscription(String, '/vision/detections', self.on_detection, 10)
        self.create_subscription(String, '/vision/evaluation', self.on_evaluation, 10)
        self.create_subscription(CameraInfo, '/camera_inspection/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera_vue/camera_info', self.on_info_vue, qos_profile_sensor_data)
        # images : on ne garde que la plus recente (si le PC est charge, pas de file d'images en retard)
        derniere = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/vision/image_annotee', lambda m: self.on_image(m, True), derniere)
        self.create_subscription(Image, '/camera_inspection/image_raw', lambda m: self.on_image(m, False), derniere)
        self.create_subscription(Image, '/camera_vue/image_raw',
                                 lambda m: self.flux['vue'].recevoir(m, self.verrou), derniere)
        # J13 : robot mobile
        self.amr, self.carte, self.carte_png, self.chemin, self.scan = None, None, None, [], []
        self.create_subscription(String, '/amr/etat', self.on_amr, 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_carte,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Path, '/plan', self.on_chemin, 10)
        self.create_subscription(LaserScan, '/amr/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.2, self.construire)

        serveur = ThreadingHTTPServer(('0.0.0.0', self.port), self.gestionnaire())
        serveur.daemon_threads = True
        threading.Thread(target=serveur.serve_forever, daemon=True).start()
        self.get_logger().info(f'Tableau de bord : http://localhost:{self.port}')
        if 'vue_spectateur' not in self.ligne:
            self.get_logger().warn("cellule.yaml n'a pas de 'vue_spectateur' : pas de vue d'ensemble (monde du J9 ?)")

    # ------------------------------------------------------------------ entrees ROS
    def maintenant(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_info(self, msg):
        if not self.camera:
            self.camera = {'largeur': msg.width, 'hauteur': msg.height, 'fx': msg.k[0], 'fy': msg.k[4]}

    def on_info_vue(self, msg):
        if self.vue is None and 'vue_spectateur' in self.ligne:
            P = projection(np.array(msg.k).reshape(3, 3), self.ligne['vue_spectateur'])
            self.vue = {'largeur': msg.width, 'hauteur': msg.height, 'P': np.round(P, 4).tolist()}

    def on_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if not all(n in pos for n in NOMS):
            return
        self.q_mesure = [pos[n] for n in NOMS]
        self.stamp_q = msg.header.stamp
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 or self.maintenant()
        if self.q_historique and t - self.q_historique[-1][0] < 0.039:
            return
        self.q_historique.append([round(t, 3)] + [round(math.degrees(a), 2) for a in self.q_mesure])
        while self.q_historique and t - self.q_historique[0][0] > 15.0:
            self.q_historique.pop(0)

    def on_mgi(self, msg):
        self.rapport_mgi = json.loads(msg.data)

    def on_superviseur(self, msg):
        self.superviseur = json.loads(msg.data)

    def verification_mgd(self):
        """MGD des angles mesures, compare a la position de l'outil donnee par Gazebo (TF)."""
        if self.q_mesure is None:
            return None
        q = self.q_mesure
        try:
            # TF au meme instant que les angles : la comparaison reste juste pendant les mouvements
            outil = self.tf_buffer.lookup_transform('link0', 'tool0', Time.from_msg(self.stamp_q)).transform.translation
        except Exception:
            return None
        H = mgd(q, L_RX90)
        calcul = H[:3, 3]                                   # dans R0
        gazebo = np.array([outil.x, outil.y, outil.z])
        return {'q_deg': [round(math.degrees(a), 2) for a in q],
                'calcul': [round(float(a), 4) for a in calcul], 'gazebo': [round(float(a), 4) for a in gazebo],
                'ecart_mm': round(1000 * float(np.linalg.norm(calcul - gazebo)), 2),
                'approche': [round(float(a), 3) for a in H[:3, 2]]}

    def on_reel(self, msg):
        self.reel = json.loads(msg.data)

    def on_evaluation(self, msg):
        self.evaluation = json.loads(msg.data)

    def on_detection(self, msg):
        d = json.loads(msg.data)
        self.derniere_detection = d
        # a quel article reel correspond cette detection ? (le plus proche, positions ramenees au meme instant)
        if self.reel:
            dt = d['t'] - self.reel['t']
            proches = [(math.hypot(a['x'] - d['x'], a['y'] + self.reel['vitesse'] * dt - d['y']), a['nom'])
                       for a in self.reel['articles']]
            if proches and min(proches)[0] < 0.03:
                self.classes_vues[min(proches)[1]] = d['classe']

    def on_image(self, msg, annotee):
        if annotee:
            self.t_annotee = time.time()
        elif time.time() - self.t_annotee < 1.0:
            return                            # la vision tourne : on montre son image annotee
        self.flux['camera'].recevoir(msg, self.verrou, une_sur=2)   # 7 a 8 images/s suffisent au navigateur

    # ------------------------------------------------------------------ J13 : robot mobile
    def on_amr(self, msg):
        self.amr = json.loads(msg.data)

    def on_carte(self, msg):
        """Carte de Nav2 -> PNG (libre clair, occupe fonce, inconnu gris), une fois pour toutes."""
        w, h = msg.info.width, msg.info.height
        d = np.array(msg.data, dtype=np.int16).reshape(h, w)
        img = np.full((h, w), 236, np.uint8)
        img[d < 0] = 200
        img[d >= 50] = 52
        ok, png = cv2.imencode('.png', np.flipud(img))
        o = msg.info.origin.position
        with self.verrou:
            self.carte_png = png.tobytes() if ok else None
            self.carte = {'x0': o.x, 'y0': o.y, 'resolution': msg.info.resolution, 'largeur': w, 'hauteur': h}

    def on_chemin(self, msg):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        pas = max(1, len(pts) // 80)
        self.chemin = [[round(x, 3), round(y, 3)] for (x, y) in pts[::pas]] + \
            ([[round(pts[-1][0], 3), round(pts[-1][1], 3)]] if pts else [])

    def on_scan(self, msg):
        """Points du lidar dans le repere de la carte (TF map -> amr_lidar au meme instant)."""
        try:
            tf = self.tf_buffer.lookup_transform('map', msg.header.frame_id, Time())
        except Exception:
            return
        tr, q = tf.transform.translation, tf.transform.rotation
        lacet = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        r = np.array(msg.ranges, dtype=float)
        a = msg.angle_min + msg.angle_increment * np.arange(len(r)) + lacet
        ok = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max)
        x, y = tr.x + r * np.cos(a), tr.y + r * np.sin(a)
        idx = np.nonzero(ok)[0][::3]
        self.scan = [[round(float(x[i]), 2), round(float(y[i]), 2)] for i in idx]

    # ------------------------------------------------------------------ instantane envoye au navigateur
    def construire(self):
        t = self.maintenant()
        L = self.ligne
        articles, vitesse = [], 0.0
        if self.reel:
            vitesse = self.reel['vitesse']
            dt = t - self.reel['t']
            for a in self.reel['articles']:
                articles.append({'x': a['x'], 'y': round(a['y'] + vitesse * dt, 4), 'z': a['z'],
                                 'vision': self.classes_vues.get(a['nom'])})
        cam = dict(self.camera)
        h = L['camera_hauteur']
        if cam:
            cam['mm_par_px'] = round(1000 * (h - 0.012) / cam['fx'], 3)     # sur le dessus des articles (12 mm)
            cam['champ_y'] = round(cam['largeur'] * h / cam['fx'], 3)       # le long du tapis
            cam['champ_x'] = round(cam['hauteur'] * h / cam['fy'], 3)       # en travers
            cam['angle_deg'] = round(math.degrees(2 * math.atan(cam['largeur'] / 2 / cam['fx'])), 1)
        # retard de l'image de la vue d'ensemble : la page dessine les articles la ou l'image les montre
        stamp = self.flux['vue'].stamp
        retard = min(max(t - stamp, 0.0), 1.0) if stamp else 0.0
        etat = {
            't': round(t, 3), 'vitesse': vitesse, 'articles': articles, 'retard_vue': round(retard, 3),
            'ligne': {k: L[k] for k in ('x_ligne', 'largeur_tapis', 'z_tapis', 'camera_y', 'camera_hauteur',
                                        'bac_rebuts')},
            'camera': cam, 'vue': self.vue,
            'detection': self.derniere_detection, 'evaluation': self.evaluation,
            # J11 : robot (la derniere seconde d'angles mesures ; la page garde l'historique)
            'robot': {'q': [e for e in self.q_historique if e[0] > t - 1.0], 'mgd': self.verification_mgd(),
                      'mgi': self.rapport_mgi, 'phase': self.superviseur.get('phase'),
                      'derniere_prise': self.superviseur.get('derniere_prise')},
            # J13 : robot mobile
            'amr': None if self.amr is None else dict(self.amr, chemin=self.chemin, scan=self.scan,
                                                       carte=self.carte),
        }
        donnees = json.dumps(etat).encode()
        with self.verrou:
            self.instantane = donnees

    # ------------------------------------------------------------------ serveur web
    def gestionnaire(self):
        noeud = self

        class Gestionnaire(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def page(self):
                # relue a chaque chargement : une modification de index.html se voit avec F5
                with open(os.path.join(noeud.dossier_web, 'index.html'), 'rb') as fh:
                    contenu = fh.read()
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Cache-Control', 'no-cache')
                self.end_headers()
                self.wfile.write(contenu)

            def police(self, nom):
                # polices de caracteres livrees avec le paquet (web/polices) : la page marche sans Internet
                chemin = os.path.join(noeud.dossier_web, 'polices', nom)
                if not re.fullmatch(r'[a-z0-9-]+\.woff2', nom) or not os.path.isfile(chemin):
                    self.send_error(404)
                    return
                with open(chemin, 'rb') as fh:
                    contenu = fh.read()
                self.send_response(200)
                self.send_header('Content-Type', 'font/woff2')
                self.send_header('Cache-Control', 'max-age=86400')
                self.end_headers()
                self.wfile.write(contenu)

            def image_carte(self):
                with noeud.verrou:
                    png = noeud.carte_png
                if png is None:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'image/png')
                self.send_header('Cache-Control', 'no-cache')
                self.end_headers()
                self.wfile.write(png)

            def evenements(self):
                self.send_response(200)
                self.send_header('Content-Type', 'text/event-stream')
                self.send_header('Cache-Control', 'no-cache')
                self.end_headers()
                while True:
                    with noeud.verrou:
                        donnees = noeud.instantane
                    self.wfile.write(b'data: ' + donnees + b'\n\n')
                    self.wfile.flush()
                    time.sleep(0.2)

            def video(self, flux):
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=image')
                self.send_header('Cache-Control', 'no-cache')
                self.end_headers()
                with noeud.verrou:
                    flux.clients += 1
                try:
                    vu = None
                    while True:
                        with noeud.verrou:
                            jpg = flux.jpeg
                        if jpg is not None and jpg is not vu:
                            vu = jpg
                            self.wfile.write(b'--image\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                             + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
                            self.wfile.flush()
                        time.sleep(0.04)
                finally:
                    with noeud.verrou:
                        flux.clients -= 1

            def do_GET(self):
                chemin = self.path.split('?')[0]
                try:
                    if chemin in ('/', '/index.html'):
                        self.page()
                    elif chemin == '/etat':
                        self.evenements()
                    elif chemin in ('/vue', '/camera'):
                        self.video(noeud.flux[chemin[1:]])
                    elif chemin == '/carte.png':
                        self.image_carte()
                    elif chemin.startswith('/polices/'):
                        self.police(chemin[len('/polices/'):])
                    else:
                        self.send_error(404)
                except (BrokenPipeError, ConnectionResetError):
                    pass                                  # navigateur ferme ou page rechargee

        return Gestionnaire


def main():
    rclpy.init()
    noeud = TableauDeBord()
    try:
        rclpy.spin(noeud)
    except KeyboardInterrupt:
        pass
    noeud.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

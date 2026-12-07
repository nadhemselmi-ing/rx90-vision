#!/usr/bin/env python3
"""Controle qualite par vision (J7) : camera fixe d'inspection, en amont du robot.

Pour chaque image de /camera_inspection/image_raw :
  1. segmentation de la matiere jaune (seuil HSV) -> contour exterieur de chaque article ;
  2. passage pixel -> monde : rayon optique (modele stenope, matrice K de camera_info), transforme
     dans le repere 'world' (TF statique de la camera), intersecte avec le plan du dessus des articles ;
  3. mesures en millimetres : diametre equivalent, trou central, matiere brulee, creux du contour ;
  4. classement de l'image : sans_trou, brulure, ebrechee, hors_cote ou ok.
Les detections successives d'un meme article (il avance de quelques mm par image) forment une piste.
Quand l'article sort du champ, la piste est conclue (vote majoritaire, position a l'instant t) et publiee :
le robot en aval dispose ainsi de la classe et de la position de l'article bien avant son arrivee.

Sorties : /vision/detections (JSON), /vision/image_annotee (Image), /vision/marqueurs (MarkerArray).
"""
import json
import math
import os
from collections import Counter

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

COULEURS = {'ok': (60, 200, 60), 'sans_trou': (40, 40, 230), 'ebrechee': (0, 140, 255),
            'brulure': (30, 30, 160), 'hors_cote': (220, 60, 220)}     # BGR, pour l'image annotee


def matrice_quaternion(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')
        defauts = {'z_plan': 0.712, 'jaune_min': [18, 90, 90], 'jaune_max': [40, 255, 255],
                   'diametre_nominal': 60.0, 'tolerance_diametre': 3.5, 'trou_aire_min': 40.0,
                   'trou_decentrage_max': 5.0, 'brulure_aire_min': 20.0, 'eclat_profondeur_min': 2.5,
                   'decalage_mesure_max': 0.10, 'images_min': 3, 'distance_association': 0.025,
                   'vitesse_tapis': 0.08, 'dossier_debug': ''}
        for nom, val in defauts.items():
            self.declare_parameter(nom, val)
        self.p = {nom: self.get_parameter(nom).value for nom in defauts}
        if self.p['dossier_debug'] in ('', 'aucun'):
            self.p['dossier_debug'] = ''
        self.vitesse = self.p['vitesse_tapis']
        if self.p['dossier_debug']:
            os.makedirs(self.p['dossier_debug'], exist_ok=True)

        self.K = None              # matrice intrinseque (camera_info)
        self.R = self.T = None     # pose de la camera dans 'world' (TF)
        self.pistes = []           # articles suivis dans le champ
        self.conclus = []          # articles classes, suivis ensuite le long du tapis (marqueurs)
        self.n_pistes = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(CameraInfo, '/camera_inspection/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera_inspection/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(String, '/convoyeur/etat', self.on_etat, 10)
        self.pub_det = self.create_publisher(String, '/vision/detections', 10)
        self.pub_img = self.create_publisher(Image, '/vision/image_annotee', 2)
        self.pub_marq = self.create_publisher(MarkerArray, '/vision/marqueurs', 10)
        self.create_timer(0.2, self.publier_marqueurs)
        self.get_logger().info('Vision prete : attente de la camera d\'inspection')

    # ------------------------------------------------------------------ entrees
    def on_info(self, msg):
        if self.K is None:
            self.K = np.array(msg.k).reshape(3, 3)
            self.get_logger().info(f'Camera : {msg.width} x {msg.height} px, fx = {self.K[0, 0]:.1f} px, '
                                   f'centre ({self.K[0, 2]:.1f} ; {self.K[1, 2]:.1f})')

    def on_etat(self, msg):
        e = json.loads(msg.data)
        self.vitesse = e['vitesse'] if e['marche'] else 0.0

    def pose_camera(self):
        if self.R is None:
            try:
                tf = self.tf_buffer.lookup_transform('world', 'camera_inspection_optical', Time())
            except Exception:
                return False
            q, t = tf.transform.rotation, tf.transform.translation
            self.R, self.T = matrice_quaternion(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])
            self.mm_par_px = 1000.0 * (self.T[2] - self.p['z_plan']) / self.K[0, 0]
            self.get_logger().info(f'Camera a {self.T[2] - self.p["z_plan"]:.3f} m des articles : '
                                   f'{self.mm_par_px:.3f} mm par pixel')
        return True

    # ------------------------------------------------------------------ geometrie
    def vers_monde(self, u, v):
        """Pixels (tableaux u, v) -> points (x, y) du plan z = z_plan, dans 'world' (m)."""
        Ki = np.linalg.inv(self.K)
        rayons = Ki @ np.vstack([u, v, np.ones_like(u, dtype=float)])     # repere optique
        d = self.R @ rayons                                               # repere monde
        s = (self.p['z_plan'] - self.T[2]) / d[2]
        return (self.T[:2, None] + s * d[:2]).T

    # ------------------------------------------------------------------ analyse d'une image
    def on_image(self, msg):
        if self.K is None or not self.pose_camera():
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        H, S, V = hsv[..., 0], hsv[..., 1], hsv[..., 2]
        jaune = cv2.inRange(hsv, tuple(self.p['jaune_min']), tuple(self.p['jaune_max']))
        jaune = cv2.morphologyEx(jaune, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(jaune, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)

        mm2 = self.mm_par_px ** 2
        hh, ww = jaune.shape
        detections = []
        for c in contours:
            if cv2.contourArea(c) * mm2 < 800.0:            # bruit, reflet : moins de 8 cm2
                continue
            x0, y0, bw, bh = cv2.boundingRect(c)
            complet = x0 > 2 and y0 > 2 and x0 + bw < ww - 3 and y0 + bh < hh - 3
            m = cv2.moments(c)
            cu, cv_ = m['m10'] / m['m00'], m['m01'] / m['m00']
            centre = self.vers_monde(np.array([cu]), np.array([cv_]))[0]
            det = {'x': float(centre[0]), 'y': float(centre[1]), 'complet': complet, 'contour': c,
                   'u': cu, 'v': cv_}
            if complet:
                det.update(self.mesurer(c, cu, cv_, jaune, H, S, V))
                det['classe'] = self.classer(det)
            detections.append(det)

        self.suivre(detections, t, bgr)
        if self.pub_img.get_subscription_count() > 0:
            self.annoter(bgr, detections, msg.header)

    def mesurer(self, c, cu, cv_, jaune, H, S, V):
        """Mesures d'un article entierement visible, en mm et mm2 sur le plan des articles."""
        pts = self.vers_monde(c[:, 0, 0].astype(float), c[:, 0, 1].astype(float)) * 1000.0
        aire = 0.5 * abs(np.dot(pts[:, 0], np.roll(pts[:, 1], 1)) - np.dot(pts[:, 1], np.roll(pts[:, 0], 1)))
        diametre = 2.0 * math.sqrt(aire / math.pi)
        piece = np.zeros(jaune.shape, np.uint8)
        cv2.drawContours(piece, [c], -1, 255, -1)
        interieur = (piece > 0) & (jaune == 0)                       # dans la piece mais pas jaune
        # Chaque zone non jaune de la piece est examinee separement :
        #  - celle qui est au centre est le trou (on y voit le tapis, clair ou dans l'ombre selon le rendu) ;
        #  - ailleurs, une zone brun sature ou tres sombre est de la matiere brulee
        #    (un reflet clair et peu sature, ou quelques pixels de bord, ne comptent pas).
        n, etiquettes, stats, centres = cv2.connectedComponentsWithStats(interieur.astype(np.uint8))
        aire_trou, aire_brulee = 0.0, 0.0
        for i in range(1, n):
            aire = stats[i, cv2.CC_STAT_AREA] * self.mm_par_px ** 2
            decentrage = math.hypot(centres[i][0] - cu, centres[i][1] - cv_) * self.mm_par_px
            if decentrage < self.p['trou_decentrage_max']:
                aire_trou = max(aire_trou, aire)
                continue
            zone = etiquettes == i
            h, s, v = float(np.median(H[zone])), float(np.median(S[zone])), float(np.median(V[zone]))
            if (s > 70 and h < 20) or v < 60:
                aire_brulee = max(aire_brulee, aire)        # une brulure = une tache d'un seul tenant
        # eclat : creux du contour par rapport a son enveloppe convexe
        creux = 0.0
        try:
            enveloppe = cv2.convexHull(c, returnPoints=False)
            defauts = cv2.convexityDefects(c, enveloppe)
            if defauts is not None:
                creux = defauts.reshape(-1, 4)[:, 3].max() / 256.0 * self.mm_par_px
        except cv2.error:            # contour non simple (rare) : on ne conclut pas sur l'eclat
            pass
        return {'diametre': diametre, 'aire_trou': aire_trou, 'aire_brulee': aire_brulee, 'creux': creux}

    def classer(self, d):
        p = self.p
        if d['aire_trou'] < p['trou_aire_min']:
            return 'sans_trou'
        if d['aire_brulee'] > p['brulure_aire_min']:
            return 'brulure'
        if d['creux'] > p['eclat_profondeur_min']:
            return 'ebrechee'
        if d['diametre'] < p['diametre_nominal'] - p['tolerance_diametre']:
            return 'hors_cote'
        return 'ok'

    # ------------------------------------------------------------------ suivi des articles
    def suivre(self, detections, t, bgr):
        """Associe les detections aux pistes (prediction : l'article avance de vitesse * dt selon y)."""
        libres = list(range(len(detections)))
        for piste in self.pistes:
            y_pred = piste['y'] + self.vitesse * (t - piste['t'])
            meilleur, dmin = None, self.p['distance_association']
            for i in libres:
                d = math.hypot(detections[i]['x'] - piste['x'], detections[i]['y'] - y_pred)
                if d < dmin:
                    meilleur, dmin = i, d
            if meilleur is not None:
                libres.remove(meilleur)
                self.ajouter(piste, detections[meilleur], t, bgr)
        for i in libres:
            self.n_pistes += 1
            piste = {'id': self.n_pistes, 'obs': [], 'x': 0.0, 'y': 0.0, 't': t}
            self.ajouter(piste, detections[i], t, bgr)
            self.pistes.append(piste)
        for piste in list(self.pistes):                    # piste non revue depuis 0,6 s : article sorti
            if t - piste['t'] > 0.6:
                self.pistes.remove(piste)
                self.conclure(piste)

    def ajouter(self, piste, det, t, bgr):
        piste['x'], piste['y'], piste['t'] = det['x'], det['y'], t
        det['piste'] = piste['id']
        if det['complet']:
            decalage = abs(det['y'] - self.T[1])
            piste['obs'].append({'t': t, 'x': det['x'], 'y': det['y'], 'classe': det['classe'],
                                 'diametre': det['diametre'], 'decalage': decalage,
                                 'mesures': {k: round(float(det[k]), 1) for k in ('aire_trou', 'aire_brulee', 'creux')}})
            if self.p['dossier_debug'] and decalage < piste.get('decalage', 1e9):
                # vignette de l'image ou l'article est le plus pres du centre (diagnostic)
                u, v = int(det['u']), int(det['v'])
                piste['decalage'] = decalage
                piste['vignette'] = (bgr[max(v - 110, 0):v + 110, max(u - 110, 0):u + 110].copy(),
                                     {k: det[k] for k in ('classe', 'diametre', 'aire_trou', 'aire_brulee', 'creux')})

    def conclure(self, piste):
        obs = piste['obs']
        if len(obs) < self.p['images_min']:
            return
        votes = Counter(o['classe'] for o in obs)
        classe, n = votes.most_common(1)[0]
        t_ref = obs[-1]['t']
        # position a l'instant t_ref : chaque image est ramenee a t_ref (avance du tapis), puis moyenne
        ys = [o['y'] + self.vitesse * (t_ref - o['t']) for o in obs]
        xs = [o['x'] for o in obs]
        proches = [o['diametre'] for o in obs if abs(o['y'] - self.T[1]) < self.p['decalage_mesure_max']]
        diametre = float(np.median(proches if proches else [o['diametre'] for o in obs]))
        det = {'id': piste['id'], 't': round(t_ref, 3), 'x': round(float(np.mean(xs)), 4),
               'y': round(float(np.mean(ys)), 4), 'z': self.p['z_plan'], 'classe': classe,
               'defaut': classe != 'ok', 'confiance': round(n / len(obs), 2), 'images': len(obs),
               'diametre_mm': round(diametre, 1),
               # mesures de l'image ou l'article etait le plus pres du centre (pour le tableau de bord)
               'mesures': min(obs, key=lambda o: o['decalage'])['mesures']}
        self.pub_det.publish(String(data=json.dumps(det)))
        if self.p['dossier_debug'] and 'vignette' in piste:
            img, m = piste['vignette']
            img = cv2.copyMakeBorder(img, 0, 70, 0, 0, cv2.BORDER_CONSTANT, value=(255, 255, 255))
            lignes = [f"#{piste['id']} {classe} ({det['confiance']:.2f})",
                      f"D {m['diametre']:.1f} mm  trou {m['aire_trou']:.0f} mm2",
                      f"brule {m['aire_brulee']:.0f} mm2  creux {m['creux']:.1f} mm"]
            for k, ligne in enumerate(lignes):
                cv2.putText(img, ligne, (4, img.shape[0] - 52 + 20 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
            cv2.imwrite(os.path.join(self.p['dossier_debug'], f"article_{piste['id']:03d}_{classe}.png"), img)
        self.conclus.append(dict(det))
        self.conclus = self.conclus[-20:]
        self.get_logger().info(
            f"Article {det['id']:3d} : {classe:9s} (confiance {det['confiance']:.2f}, {len(obs)} images, "
            f"diametre {diametre:.1f} mm) en x = {det['x']:.3f}, y = {det['y']:.3f} m a t = {t_ref:.2f} s")

    # ------------------------------------------------------------------ affichage
    def annoter(self, bgr, detections, entete):
        img = bgr.copy()
        for d in detections:
            couleur = COULEURS.get(d.get('classe'), (200, 200, 200))
            cv2.drawContours(img, [d['contour']], -1, couleur, 2)
            u, v = int(d['u']), int(d['v'])
            cv2.drawMarker(img, (u, v), couleur, cv2.MARKER_CROSS, 12, 2)
            if d['complet']:
                txt = f"#{d['piste']} {d['classe']}  {d['diametre']:.1f} mm"
                cv2.putText(img, txt, (u - 70, v - 60), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 3)
                cv2.putText(img, txt, (u - 70, v - 60), cv2.FONT_HERSHEY_SIMPLEX, 0.55, couleur, 1)
                cv2.putText(img, f"({1000 * d['x']:.0f} ; {1000 * d['y']:.0f}) mm", (u - 60, v + 70),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (240, 240, 240), 1)
        cv2.putText(img, f'pistes : {len(self.pistes)}   tapis : {self.vitesse:.2f} m/s', (10, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        msg = Image()
        msg.header = entete
        msg.height, msg.width = img.shape[:2]
        msg.encoding, msg.step = 'bgr8', img.shape[1] * 3
        msg.data = img.tobytes()
        self.pub_img.publish(msg)

    def publier_marqueurs(self):
        """Articles classes, suivis le long du tapis par extrapolation (ce que le robot saura en aval)."""
        maintenant = self.get_clock().now().nanoseconds * 1e-9
        ma = MarkerArray()
        for d in self.conclus:
            y = d['y'] + self.vitesse * (maintenant - d['t'])
            if y > 1.5:
                continue
            m = Marker()
            m.header.frame_id, m.ns, m.id, m.type = 'world', 'vision', d['id'], Marker.CYLINDER
            m.pose.position.x, m.pose.position.y, m.pose.position.z = d['x'], y, d['z'] + 0.012
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.075
            m.scale.z = 0.004
            m.color.r, m.color.g, m.color.b = (0.9, 0.1, 0.1) if d['defaut'] else (0.1, 0.8, 0.2)
            m.color.a = 0.7
            m.lifetime.nanosec = 300000000
            ma.markers.append(m)
            t = Marker()
            t.header.frame_id, t.ns, t.id, t.type = 'world', 'vision_texte', d['id'], Marker.TEXT_VIEW_FACING
            t.pose.position.x, t.pose.position.y, t.pose.position.z = d['x'] - 0.06, y, d['z'] + 0.09
            t.pose.orientation.w = 1.0
            t.scale.z = 0.03
            t.color.r, t.color.g, t.color.b, t.color.a = (1.0, 0.4, 0.3, 1.0) if d['defaut'] else (0.4, 1.0, 0.5, 1.0)
            t.text = f"vision : {d['classe']}"
            t.lifetime.nanosec = 300000000
            ma.markers.append(t)
        self.pub_marq.publish(ma)


def main():
    rclpy.init()
    noeud = VisionNode()
    try:
        rclpy.spin(noeud)
    except KeyboardInterrupt:
        pass
    noeud.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

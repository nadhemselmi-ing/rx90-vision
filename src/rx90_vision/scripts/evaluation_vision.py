#!/usr/bin/env python3
"""Evaluation de la vision (J7) : compare chaque detection a la verite terrain du tapis.

Pour chaque message de /vision/detections, on cherche l'article reel le plus proche a l'instant de la
detection (positions de /convoyeur/articles avancees de vitesse * dt), puis on cumule :
  - le taux de bonne classification et la matrice de confusion (type reel -> classe vue) ;
  - l'erreur de position en mm (x en travers du tapis, y le long du tapis).
Le bilan est publie sur /vision/evaluation (JSON) et affiche tous les 10 articles.
J11 : un article qui depasse la camera de plus de 0,40 m sans aucune detection est compte 'non vu',
et compte comme une erreur dans le taux de bonne classification.
Ce noeud sert uniquement a valider la vision : le robot, lui, n'utilise que /vision/detections.
"""
import json
import math

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

TYPES = ['ok', 'sans_trou', 'ebrechee', 'brulure', 'hors_cote']


class Evaluation(Node):
    def __init__(self):
        super().__init__('evaluation_vision')
        self.reel = None
        self.matrice = {t: {c: 0 for c in TYPES} for t in TYPES}
        self.erreurs = []         # (ex, ey) en mm
        self.non_associees = 0
        self.declare_parameter('camera_y', -1.60)
        self.declare_parameter('champ_y', 0.50)
        self.y_controle = self.get_parameter('camera_y').value + self.get_parameter('champ_y').value / 2 + 0.40
        self.vus, self.non_vus = set(), []      # noms des articles detectes / passes sans detection
        self.create_subscription(String, '/convoyeur/articles', self.on_reel, 10)
        self.create_subscription(String, '/vision/detections', self.on_detection, 10)
        self.pub = self.create_publisher(String, '/vision/evaluation', 10)

    def on_reel(self, msg):
        self.reel = json.loads(msg.data)
        for a in self.reel['articles']:
            if a['y'] > self.y_controle and a['nom'] not in self.vus and a['nom'] not in self.non_vus:
                self.non_vus.append(a['nom'])
                self.get_logger().warn(f"{a['nom']} ({a['type']}) est passe sous la camera sans etre detecte")
                self.publier()

    def on_detection(self, msg):
        d = json.loads(msg.data)
        if self.reel is None:
            return
        dt = d['t'] - self.reel['t']
        candidats = [(math.hypot(a['x'] - d['x'], a['y'] + self.reel['vitesse'] * dt - d['y']), a)
                     for a in self.reel['articles']]
        if not candidats or min(candidats, key=lambda c: c[0])[0] > 0.03:
            self.non_associees += 1
            self.get_logger().warn(f"Detection {d['id']} sans article reel a moins de 30 mm")
            return
        _, a = min(candidats, key=lambda c: c[0])
        self.vus.add(a['nom'])
        ex = 1000 * (d['x'] - a['x'])
        ey = 1000 * (d['y'] - (a['y'] + self.reel['vitesse'] * dt))
        self.erreurs.append((ex, ey))
        self.matrice[a['type']][d['classe']] += 1
        juste = a['type'] == d['classe']
        self.get_logger().info(
            f"{a['nom']} reel {a['type']:9s} -> vision {d['classe']:9s} {'OK ' if juste else 'FAUX'}  "
            f"erreur position ({ex:+.1f} ; {ey:+.1f}) mm  diametre mesure {d['diametre_mm']:.1f} mm")
        bilan = self.publier()
        if bilan['articles'] % 10 == 0:
            self.get_logger().info(
                f"BILAN {bilan['articles']} articles : {100 * bilan['taux']:.1f} % bien classes "
                f"({len(self.non_vus)} non vus), erreur de position "
                f"moyenne {bilan['erreur_moyenne_mm']:.1f} mm (max {bilan['erreur_max_mm']:.1f} mm)")

    def publier(self):
        n = len(self.erreurs) + len(self.non_vus)             # articles passes sous la camera
        if n == 0:
            return {'articles': 0}
        justes = sum(self.matrice[t][t] for t in TYPES)
        e = np.array(self.erreurs) if self.erreurs else np.zeros((1, 2))
        norme = np.hypot(e[:, 0], e[:, 1])
        bilan = {'articles': n, 'detectes': len(self.erreurs), 'non_vus': len(self.non_vus),
                 'bien_classes': justes, 'taux': round(justes / n, 3),
                 'erreur_moyenne_mm': round(float(norme.mean()), 2), 'erreur_max_mm': round(float(norme.max()), 2),
                 'biais_x_mm': round(float(e[:, 0].mean()), 2), 'biais_y_mm': round(float(e[:, 1].mean()), 2),
                 'non_associees': self.non_associees, 'matrice': self.matrice}
        self.pub.publish(String(data=json.dumps(bilan)))
        return bilan


def main():
    rclpy.init()
    noeud = Evaluation()
    try:
        rclpy.spin(noeud)
    except KeyboardInterrupt:
        pass
    noeud.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

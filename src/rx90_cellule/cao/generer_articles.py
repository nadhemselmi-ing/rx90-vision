#!/usr/bin/env python3
"""Articles produits sur la ligne : flasques injectees jaunes, une conforme et quatre defauts visibles.

    python3 generer_articles.py ../models     -> models/article_<type>/{model.config, model.sdf, meshes/*.dae}

Repere de chaque article : origine au centre de la face posee sur le tapis, z vers le haut (mm).
"""
import math
import os
import sys

import cadquery as cq

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cao_commun import Cyl, conge, ecrire_dae, lisser, tessellate  # noqa: E402

JAUNE = (0.96, 0.74, 0.10)       # polypropylene jaune
BRULE = (0.08, 0.04, 0.02)       # brulure (matiere degradee, presque noire)
EP = 12.0                        # epaisseur (mm)
D_NOMINAL, D_TROU = 60.0, 16.0   # diametres (mm)


def flasque(diametre=D_NOMINAL, trou=True):
    corps = conge(Cyl(diametre / 2, (0, 0, 0), (0, 0, EP)), 1.5, '>Z')
    if trou:
        corps = corps.cut(Cyl(D_TROU / 2, (0, 0, -1), (0, 0, EP + 1)))
    return corps


def tache_irreguliere(cx, cy):
    """Contour irregulier (rayon variable autour de 6 mm, entre le trou et le bord), extrude sur 0,6 mm au-dessus de la face."""
    pts = []
    for k in range(18):
        a = 2 * math.pi * k / 18
        r = 6.0 + 1.1 * math.sin(2 * a + 0.4) + 0.6 * math.cos(3 * a + 1.3) + 0.3 * math.sin(5 * a)
        pts.append((cx + 1.15 * r * math.cos(a), cy + 0.9 * r * math.sin(a)))
    return (cq.Workplane('XY').workplane(offset=EP - 0.4).spline(pts, periodic=True).close()
            .extrude(0.65).val())


def article(type_):
    """Liste de (forme, couleur) et diametre de collision (mm)."""
    if type_ == 'ok':
        return [(flasque(), JAUNE)], D_NOMINAL
    if type_ == 'sans_trou':                    # trou non debouche (moule mal rempli)
        return [(flasque(trou=False), JAUNE)], D_NOMINAL
    if type_ == 'ebrechee':                     # eclat de matiere sur le bord
        corps = flasque().cut(Cyl(8.5, (31, 0, -1), (31, 0, EP + 1)))
        return [(corps, JAUNE)], D_NOMINAL
    if type_ == 'brulure':                      # tache sombre sur la face visible
        tache = tache_irreguliere(cx=18.0, cy=6.0)
        return [(flasque(), JAUNE), (tache, BRULE)], D_NOMINAL
    if type_ == 'hors_cote':                    # retrait excessif : diametre 52 au lieu de 60
        return [(flasque(diametre=52.0), JAUNE)], 52.0
    raise ValueError(type_)


TYPES = ['ok', 'sans_trou', 'ebrechee', 'brulure', 'hors_cote']

SDF = '''<?xml version="1.0"?>
<sdf version="1.6">
  <model name="article_{t}">
    <link name="corps">
      <inertial>
        <pose>0 0 {zc:.4f} 0 0 0</pose>
        <mass>{m:.4f}</mass>
        <inertia><ixx>{ixx:.3e}</ixx><iyy>{ixx:.3e}</iyy><izz>{izz:.3e}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <collision name="collision">
        <pose>0 0 {zc:.4f} 0 0 0</pose>
        <geometry><cylinder><radius>{r:.4f}</radius><length>{h:.4f}</length></cylinder></geometry>
        <surface>
          <friction><ode><mu>0.6</mu><mu2>0.6</mu2></ode></friction>
          <contact><ode><max_vel>0.1</max_vel><min_depth>0.0005</min_depth></ode></contact>
        </surface>
      </collision>
      <visual name="visual">
        <geometry><mesh><uri>model://article_{t}/meshes/article_{t}.dae</uri></mesh></geometry>
      </visual>
    </link>
  </model>
</sdf>
'''

CONFIG = '''<?xml version="1.0"?>
<model>
  <name>article_{t}</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <description>Flasque injectee, type {t}</description>
</model>
'''


def construire(dossier):
    for t in TYPES:
        parties, d = article(t)
        rep = os.path.join(dossier, f'article_{t}')
        os.makedirs(os.path.join(rep, 'meshes'), exist_ok=True)
        maillage = []
        for forme, couleur in parties:
            v, f = tessellate(forme, tol=0.2, ang=0.3)
            v, f, n = lisser(v, f)
            maillage.append((v, f, n, couleur))
        ecrire_dae(os.path.join(rep, 'meshes', f'article_{t}.dae'), maillage)
        r, h, m = d / 2000.0, EP / 1000.0, 0.030
        with open(os.path.join(rep, 'model.sdf'), 'w') as fh:
            fh.write(SDF.format(t=t, zc=h / 2, m=m, r=r, h=h, ixx=m * (3 * r * r + h * h) / 12, izz=m * r * r / 2))
        with open(os.path.join(rep, 'model.config'), 'w') as fh:
            fh.write(CONFIG.format(t=t))
        print(f'article_{t:10s} {sum(len(p[1]) for p in maillage):5d} triangles')


if __name__ == '__main__':
    construire(sys.argv[1] if len(sys.argv) > 1 else '../models')

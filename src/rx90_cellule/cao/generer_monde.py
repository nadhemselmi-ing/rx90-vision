#!/usr/bin/env python3
"""Genere le monde Gazebo de la ligne de production du RX90 (J6).

    python3 generer_monde.py ../config/cellule.yaml ../worlds/cellule_rx90.world

Flux (sens +y) : presse d'injection -> tapis -> poste d'inspection (camera) -> cellule robotisee -> caisse.
J12 : la presse a injecter et le chassis du tapis sont des maillages CAO (cao/generer_equipements.py),
le rayonnage, les palettes et le transpalette sont des modeles de l'entrepot AWS RoboMaker (licence MIT-0).
Le reste est fait de formes simples (boites, cylindres).
Les cotes de la ligne viennent de config/cellule.yaml, comme pour convoyeur_node.

J13 (robot mobile) : le broyeur des rebuts, la borne de recharge du robot mobile, et le bac des rebuts devient un
modele a part (bac basculant, anime par mission_amr.py). Les equipements recoivent des collisions simples (boites)
pour que le lidar du robot mobile les voie, et la carte de navigation est tiree des memes boites :

    python3 generer_monde.py ../config/cellule.yaml ../worlds/cellule_rx90.world ../cartes/cellule_rx90

ecrit aussi cartes/cellule_rx90.pgm et cartes/cellule_rx90.yaml (carte d'occupation pour Nav2, 5 cm par pixel).
"""
import math
import sys

import yaml

# ------------------------------------------------------------------ couleurs (RGB)
SOL = (0.47, 0.50, 0.50)
EPOXY = (0.36, 0.44, 0.40)
MUR = (0.82, 0.82, 0.80)
SOUBASSEMENT = (0.35, 0.40, 0.46)
POTEAU = (0.30, 0.36, 0.45)
VITRE = (0.62, 0.76, 0.86)
JAUNE = (0.95, 0.76, 0.05)
NOIR = (0.06, 0.06, 0.07)
GRIS_FONCE = (0.20, 0.21, 0.23)
RAL7035 = (0.80, 0.81, 0.80)
ALU = (0.74, 0.76, 0.79)
BANDE = (0.10, 0.10, 0.11)
BLEU_MACHINE = (0.16, 0.36, 0.60)
ACIER = (0.60, 0.62, 0.65)
ROUGE = (0.80, 0.08, 0.06)
VERT = (0.12, 0.52, 0.25)
BOIS = (0.66, 0.50, 0.30)
CARTON = (0.72, 0.56, 0.36)
BLEU_RACK = (0.15, 0.30, 0.65)
ORANGE_RACK = (0.95, 0.45, 0.05)
BLANC = (0.95, 0.95, 0.95)


def f(v):
    return ' '.join(f'{x:.4f}' for x in v)


class Modele:
    """Un modele statique fait d'un seul lien qui porte tous les visuels (et quelques collisions)."""

    def __init__(self, nom):
        self.nom, self.elements, self.n = nom, [], 0

    def _geom(self, forme, dims):
        if forme == 'box':
            return f'<box><size>{f(dims)}</size></box>'
        if forme == 'cyl':
            return f'<cylinder><radius>{dims[0]:.4f}</radius><length>{dims[1]:.4f}</length></cylinder>'
        return f'<sphere><radius>{dims[0]:.4f}</radius></sphere>'

    def ajoute(self, forme, centre, dims, couleur, rot=(0, 0, 0), collision=False, emission=0.0,
               transparence=0.0, frottement=None):
        self.n += 1
        nom, pose, geom = f'e{self.n}', f'{f(centre)} {f(rot)}', self._geom(forme, dims)
        em = f'{f([c * emission for c in couleur])} 1'
        self.elements.append(
            f'<visual name="v_{nom}"><pose>{pose}</pose><geometry>{geom}</geometry>'
            f'<material><ambient>{f(couleur)} 1</ambient><diffuse>{f(couleur)} 1</diffuse>'
            f'<specular>0.1 0.1 0.1 1</specular><emissive>{em}</emissive></material>'
            + (f'<transparency>{transparence}</transparency>' if transparence else '')
            + '<cast_shadows>' + ('false' if transparence else 'true') + '</cast_shadows></visual>')
        if collision:
            surf = ''
            if frottement is not None:
                surf = (f'<surface><friction><ode><mu>{frottement}</mu><mu2>{frottement}</mu2></ode></friction>'
                        '<contact><ode><max_vel>0.1</max_vel><min_depth>0.0005</min_depth></ode></contact></surface>')
            self.elements.append(f'<collision name="c_{nom}"><pose>{pose}</pose><geometry>{geom}</geometry>{surf}</collision>')

    def boite(self, x0, x1, y0, y1, z0, z1, couleur, **k):
        self.ajoute('box', ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), (x1 - x0, y1 - y0, z1 - z0), couleur, **k)

    def cylindre(self, centre, r, L, couleur, axe='z', **k):
        rot = {'z': (0, 0, 0), 'x': (0, math.pi / 2, 0), 'y': (math.pi / 2, 0, 0)}[axe]
        self.ajoute('cyl', centre, (r, L), couleur, rot=rot, **k)

    def maillage(self, uri, pose=(0, 0, 0, 0, 0, 0)):
        """Visuel maille (COLLADA) ; uri en model:// (dossier models du paquet, exporte vers Gazebo)."""
        self.n += 1
        self.elements.append(f'<visual name="v_e{self.n}"><pose>{f(pose)}</pose>'
                             f'<geometry><mesh><uri>{uri}</uri></mesh></geometry></visual>')

    def obstacle(self, x0, x1, y0, y1, z0, z1):
        """J13 : collision seule (invisible) : le lidar du robot mobile la voit, la carte la reprend."""
        self.n += 1
        c, d = ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), (x1 - x0, y1 - y0, z1 - z0)
        self.elements.append(f'<collision name="c_e{self.n}"><pose>{f(c)} 0 0 0</pose>'
                             f'<geometry><box><size>{f(d)}</size></box></geometry></collision>')

    def xml(self, extra='', pose=None):
        p = f'<pose>{f(pose)}</pose>' if pose is not None else ''
        return (f'<model name="{self.nom}"><static>true</static>{p}<link name="lien">'
                + '\n'.join(self.elements) + extra + '</link></model>')


# ================================================================== elements de la scene
def batiment():
    m = Modele('batiment')
    m.boite(-4.5, 5.5, -6.5, 5.5, -0.10, 0.0, SOL, collision=True)
    m.boite(-0.95, 1.25, -1.10, 1.10, 0.0, 0.002, EPOXY)                 # sol epoxy de la cellule
    # murs (le cote x = +5,5 reste ouvert, c'est de la qu'on regarde)
    for (x0, x1, y0, y1) in [(-4.6, -4.5, -6.5, 5.5), (-4.5, 5.5, -6.6, -6.5), (-4.5, 5.5, 5.5, 5.6)]:
        m.boite(x0, x1, y0, y1, 0.0, 4.5, MUR, collision=True)
    m.boite(-4.5, -4.48, -6.5, 5.5, 0.0, 1.2, SOUBASSEMENT)
    m.boite(-4.5, 5.5, -6.5, -6.48, 0.0, 1.2, SOUBASSEMENT)
    m.boite(-4.5, 5.5, 5.48, 5.5, 0.0, 1.2, SOUBASSEMENT)
    for y in (-5.0, -2.0, 1.0, 4.0):                                     # baies vitrees hautes
        m.boite(-4.49, -4.47, y - 1.1, y + 1.1, 3.2, 4.1, VITRE, emission=0.35)
    for x in (-3.0, 0.0, 3.0):
        m.boite(x - 1.1, x + 1.1, -6.49, -6.47, 3.2, 4.1, VITRE, emission=0.35)
    for y in (-6.3, -3.5, -0.5, 2.5, 5.3):                               # poteaux acier
        m.boite(-4.48, -4.20, y - 0.14, y + 0.14, 0.0, 4.5, POTEAU, collision=True)
    m.boite(1.8, 4.8, 5.46, 5.48, 0.0, 3.6, (0.58, 0.60, 0.62))          # porte sectionnelle
    for z in (0.6, 1.2, 1.8, 2.4, 3.0):
        m.boite(1.8, 4.8, 5.455, 5.46, z - 0.01, z + 0.01, (0.45, 0.47, 0.50))
    # marquage au sol : perimetre de la cellule et allee pietonne
    x0, x1, y0, y1, e = -1.17, 1.47, -1.32, 1.32, 0.07
    for (a, b, c, d) in [(x0, x1, y0, y0 + e), (x0, x1, y1 - e, y1), (x0, x0 + e, y0, y1), (x1 - e, x1, y0, y1)]:
        m.boite(a, b, c, d, 0.0, 0.003, JAUNE)
    for x in (2.4, 3.6):
        m.boite(x - 0.04, x + 0.04, -6.4, 5.4, 0.0, 0.003, JAUNE)
    for k in range(10):                                                  # zone hachuree devant l'armoire
        y = -1.05 + 0.1 * k
        m.ajoute('box', (-2.05, y, 0.0015), (0.5, 0.04, 0.003), JAUNE if k % 2 == 0 else NOIR, rot=(0, 0, 0.6))
    m.cylindre((-4.40, -3.0, 0.85), 0.08, 0.50, ROUGE)                   # extincteur
    m.cylindre((-4.40, -3.0, 1.12), 0.03, 0.05, NOIR)
    m.boite(-4.47, -4.46, -3.12, -2.88, 1.35, 1.6, ROUGE)
    return m


def implantation_presse(p):
    """Cotes de la presse, identiques a cao/generer_equipements.py (Presse) : plan de joint au-dessus de l'axe du
    tapis, axe machine 0,90 m derriere la tete du tapis, hauteur d'axe 1,25 m."""
    return {'xj': p['x_ligne'], 'yc': p['y_debut'] - 0.90, 'zc': 1.25, 'z_bati': 0.85}


def presse(p):
    """J12 : presse a injecter horizontale (maillage CAO). Le plateau mobile est un modele a part, anime."""
    m = Modele('presse')
    m.maillage('model://presse_injection/meshes/presse_bati.dae')
    c = implantation_presse(p)
    xj, yc, zb = c['xj'], c['yc'], c['z_bati']
    x0, x1, z1 = xj - 0.33, 2.23, 1.85
    for ys in (yc + 0.5325, yc - 0.5325):                                # vitres des portes de la zone moule
        for (a, b) in ((x0 + 0.05, (x0 + x1) / 2 - 0.025), ((x0 + x1) / 2 + 0.025, x1 - 0.05)):
            m.boite(a, b, ys - 0.003, ys + 0.003, zb + 0.08, z1 - 0.06, (0.70, 0.82, 0.90), transparence=0.72)
    xe, ye = -0.35, yc + 0.56                                            # ecran du pupitre
    m.boite(xe - 0.22, xe + 0.22, ye + 0.044, ye + 0.047, 1.34, 1.64, (0.15, 0.40, 0.65), emission=0.7)
    m.boite(xe - 0.20, xe + 0.20, ye + 0.047, ye + 0.049, 1.58, 1.62, (0.2, 0.75, 0.35), emission=0.8)
    xs, ysig = x1 - 0.12, yc + 0.42                                      # colonne lumineuse
    for k, (coul, em) in enumerate((((0.1, 0.8, 0.2), 0.9), ((0.9, 0.55, 0.05), 0.1), ((0.8, 0.1, 0.1), 0.1))):
        m.cylindre((xs, ysig, z1 + 0.25 + 0.065 * k), 0.035, 0.06, coul, emission=em)
    for x in (-1.65, 2.45):                                              # potelets de protection
        m.cylindre((x, -2.75, 0.5), 0.06, 1.0, JAUNE, collision=True)
        for z in (0.35, 0.75):
            m.cylindre((x, -2.75, z), 0.061, 0.1, NOIR)
    return m


def plateau_mobile():
    """Plateau mobile et demi-moule mobile : convoyeur_node le deplace le long de x (ouverture du moule)."""
    m = Modele('presse_plateau_mobile')
    m.maillage('model://presse_injection/meshes/presse_plateau_mobile.dae')
    return m


def convoyeur(p):
    """J12 : chassis en maillage CAO ; la bande reste une boite, avec collision sans frottement
    (l'avance des articles est imposee par convoyeur_node)."""
    m = Modele('convoyeur')
    m.maillage('model://convoyeur_cao/meshes/convoyeur.dae')
    x, w, zt, y0, y1 = p['x_ligne'], p['largeur_tapis'], p['z_tapis'], p['y_debut'], p['y_fin']
    xg, xd = x - w / 2, x + w / 2
    m.boite(xg, xd, y0, y1, zt - 0.01, zt, BANDE, collision=True, frottement=0.0)
    m.boite(xg - 0.06, xg - 0.04, -0.37, -0.33, zt + 0.0, zt + 0.06, JAUNE)                 # cellule de presence
    m.boite(xd + 0.04, xd + 0.06, -0.37, -0.33, zt + 0.0, zt + 0.06, GRIS_FONCE)
    return m


def poste_inspection(p):
    """Tunnel eclaire + camera, en amont de la cellule robotisee."""
    m = Modele('poste_inspection')
    x, zt, yc, h = p['x_ligne'], p['z_tapis'], p['camera_y'], p['camera_hauteur']
    zc = zt + h
    ztoit = zc + 0.08
    for xs in (x - 0.22, x + 0.22):
        if xs > x:
            # J10 : cote allee (+x) vitre, pour voir la camera et le champ eclaire depuis la vue d'ensemble.
            cadre = (0.27, 0.29, 0.32)
            m.boite(xs - 0.01, xs + 0.01, yc - 0.30, yc + 0.30, zt - 0.06, zt + 0.04, cadre)
            m.boite(xs - 0.01, xs + 0.01, yc - 0.30, yc + 0.30, ztoit - 0.04, ztoit, cadre)
            for y0 in (yc - 0.30, yc + 0.26):
                m.boite(xs - 0.01, xs + 0.01, y0, y0 + 0.04, zt + 0.04, ztoit - 0.04, cadre)
            m.boite(xs - 0.003, xs + 0.003, yc - 0.26, yc + 0.26, zt + 0.04, ztoit - 0.04, (0.70, 0.82, 0.90),
                    transparence=0.75)
            # Une surface transparente ne fait pas d'ombre dans Gazebo : la casquette au-dessus de la vitre
            # arrete le soleil (qui vient du cote +x) : l'eclairage de la bande vue par la camera reste celui du J9
            # (verifie par lancer de rayons : 99,8 % du champ identique, le reste dans le coin d'entree).
            m.boite(xs + 0.01, xs + 0.20, yc - 0.32, yc + 0.31, ztoit - 0.02, ztoit, RAL7035)
        else:
            m.boite(xs - 0.01, xs + 0.01, yc - 0.30, yc + 0.30, zt - 0.06, ztoit, (0.27, 0.29, 0.32))
        for ys in (yc - 0.28, yc + 0.28):
            m.boite(xs - 0.02, xs + 0.02, ys - 0.02, ys + 0.02, 0.0, zt - 0.06, ALU, collision=True)
    m.boite(x - 0.24, x + 0.24, yc - 0.31, yc + 0.31, ztoit, ztoit + 0.02, RAL7035)
    m.boite(x - 0.10, x + 0.10, yc - 0.10, yc + 0.10, ztoit + 0.02, ztoit + 0.10, GRIS_FONCE)
    m.boite(x - 0.24, x + 0.24, yc + 0.305, yc + 0.315, ztoit - 0.12, ztoit, VERT)     # bandeau "controle"
    for xl in (x - 0.15, x + 0.15):                                      # barres LED
        m.boite(xl - 0.015, xl + 0.015, yc - 0.25, yc + 0.25, ztoit - 0.012, ztoit, BLANC, emission=1.0)
    m.boite(x - 0.025, x + 0.025, yc - 0.03, yc + 0.03, zc + 0.02, ztoit, NOIR)         # boitier camera
    m.cylindre((x, yc, zc + 0.01), 0.014, 0.02, NOIR)
    # capteur camera : regarde vers le bas ; largeur de l'image le long du tapis (flux de gauche a droite)
    capteur = f'''
      <sensor name="camera_inspection" type="camera">
        <pose>{x:.4f} {yc:.4f} {zc:.4f} 0 1.5708 3.14159</pose>
        <update_rate>15</update_rate>
        <camera>
          <horizontal_fov>0.96</horizontal_fov>
          <image><width>800</width><height>600</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>5.0</far></clip>
          <noise><type>gaussian</type><mean>0.0</mean><stddev>0.004</stddev></noise>
        </camera>
        <always_on>true</always_on>
        <visualize>false</visualize>
        <plugin name="camera_inspection_plugin" filename="libgazebo_ros_camera.so">
          <camera_name>camera_inspection</camera_name>
          <frame_name>camera_inspection_optical</frame_name>
        </plugin>
      </sensor>'''
    return m, capteur


def camera_vue(p):
    """J10 : camera 'spectateur', invisible, qui filme la ligne pour la vue d'ensemble du tableau de bord.

    Elle ne sert qu'a l'affichage : la vision n'utilise que camera_inspection.
    vue_spectateur = [x, y, z, tangage, lacet] dans cellule.yaml (tangage > 0 : regarde vers le bas).
    """
    x, y, z, tangage, lacet = p['vue_spectateur']
    capteur = f'''
      <sensor name="camera_vue" type="camera">
        <pose>{x:.4f} {y:.4f} {z:.4f} 0 {tangage:.4f} {lacet:.4f}</pose>
        <update_rate>8</update_rate>
        <camera>
          <horizontal_fov>1.05</horizontal_fov>
          <image><width>960</width><height>540</height><format>R8G8B8</format></image>
          <clip><near>0.1</near><far>30</far></clip>
        </camera>
        <always_on>true</always_on>
        <visualize>false</visualize>
        <plugin name="camera_vue_plugin" filename="libgazebo_ros_camera.so">
          <camera_name>camera_vue</camera_name>
          <frame_name>camera_vue_optical</frame_name>
        </plugin>
      </sensor>'''
    return Modele('camera_vue'), capteur


def panneau_grillage(m, a, b, axe, pos, z0=0.15, z1=2.0):
    """Panneau grillage entre a et b (le long de 'x' ou 'y'), a la position 'pos' sur l'autre axe."""
    e = 0.015
    if axe == 'y':
        m.boite(pos - 0.003, pos + 0.003, a, b, z0, z1, (0.12, 0.12, 0.13), transparence=0.55)
        for (u0, u1, v0, v1) in [(a, b, z0, z0 + e), (a, b, z1 - e, z1)]:
            m.boite(pos - 0.01, pos + 0.01, u0, u1, v0, v1, GRIS_FONCE)
    else:
        m.boite(a, b, pos - 0.003, pos + 0.003, z0, z1, (0.12, 0.12, 0.13), transparence=0.55)
        for (u0, u1, v0, v1) in [(a, b, z0, z0 + e), (a, b, z1 - e, z1)]:
            m.boite(u0, u1, pos - 0.01, pos + 0.01, v0, v1, GRIS_FONCE)


def poteau(m, x, y, h=2.0):
    m.boite(x - 0.03, x + 0.03, y - 0.03, y + 0.03, 0.0, h, JAUNE)
    m.boite(x - 0.06, x + 0.06, y - 0.06, y + 0.06, 0.0, 0.008, JAUNE)


def cellule(p):
    m = Modele('cellule_robotisee')
    X0, X1, Y0, Y1 = -0.95, 1.25, -1.10, 1.10
    xo0, xo1 = p['x_ligne'] - 0.25, p['x_ligne'] + 0.25                 # passage du tapis
    if p.get('grillage', True):                                          # J8 : grillage optionnel
        # cote arriere (porte) et cote avant
        panneau_grillage(m, Y0, 0.0, 'y', X0)
        panneau_grillage(m, 0.02, Y1, 'y', X0)                               # porte d'acces
        m.boite(X0 - 0.03, X0 - 0.01, 0.10, 0.16, 0.95, 1.10, JAUNE)        # poignee
        m.boite(X0 - 0.06, X0 - 0.01, 0.03, 0.09, 1.0, 1.12, ROUGE)         # interrupteur de securite
        panneau_grillage(m, Y0, 0.0, 'y', X1)
        panneau_grillage(m, 0.0, Y1, 'y', X1)
        # cotes amont et aval, ouverts pour le tapis
        for y in (Y0, Y1):
            panneau_grillage(m, X0, xo0, 'x', y)
            panneau_grillage(m, xo1, X1, 'x', y)
            panneau_grillage(m, xo0, xo1, 'x', y, z0=p['z_tapis'] + 0.35)
            for xb in (xo0 - 0.02, xo1 + 0.02):                              # barriere immaterielle
                m.boite(xb - 0.018, xb + 0.018, y - 0.018, y + 0.018, p['z_tapis'] - 0.1, p['z_tapis'] + 0.33, NOIR)
                m.boite(xb - 0.018, xb + 0.018, y - 0.018, y + 0.018, p['z_tapis'] + 0.33, p['z_tapis'] + 0.36, JAUNE)
                m.boite(xb - 0.004, xb + 0.004, y - 0.019, y + 0.019, p['z_tapis'] - 0.05, p['z_tapis'] + 0.30,
                        (0.9, 0.1, 0.1), emission=0.5)
        for x in (X0, X1):
            for y in (Y0, 0.0, Y1):
                poteau(m, x, y)
        for x in (xo0, xo1, -0.3):
            for y in (Y0, Y1):
                poteau(m, x, y)
        for y in (Y0, Y1):                                                   # panneaux de signalisation
            m.boite(-0.45, -0.15, y - 0.012, y + 0.012, 1.35, 1.65, JAUNE)
            m.boite(-0.42, -0.18, y - 0.013, y + 0.013, 1.38, 1.62, NOIR)
            m.boite(-0.40, -0.20, y - 0.014, y + 0.014, 1.40, 1.60, JAUNE)
    # armoire electrique + colonne lumineuse
    m.boite(-1.75, -1.35, -1.0, -0.2, 0.0, 0.1, NOIR)
    m.boite(-1.75, -1.35, -1.0, -0.2, 0.1, 2.1, RAL7035, collision=True)
    m.boite(-1.349, -1.346, -0.603, -0.597, 0.15, 2.05, GRIS_FONCE)
    for yh in (-0.66, -0.54):
        m.boite(-1.345, -1.33, yh - 0.01, yh + 0.01, 1.0, 1.2, NOIR)
    m.boite(-1.35, -1.33, -0.92, -0.70, 1.38, 1.56, NOIR)               # IHM
    m.boite(-1.33, -1.325, -0.905, -0.715, 1.395, 1.545, (0.15, 0.45, 0.75), emission=0.7)
    m.boite(-1.35, -1.34, -0.45, -0.31, 1.25, 1.39, JAUNE)              # sectionneur
    m.cylindre((-1.33, -0.38, 1.32), 0.03, 0.03, ROUGE, axe='x')
    for yv in (-0.9, -0.3):
        m.boite(-1.35, -1.345, yv - 0.08, yv + 0.08, 0.25, 0.4, GRIS_FONCE)   # grilles de ventilation
    m.cylindre((-1.45, -0.3, 2.16), 0.012, 0.12, GRIS_FONCE)
    for k, (c, e) in enumerate([((0.1, 0.8, 0.2), 0.9), ((0.9, 0.55, 0.05), 0.1), ((0.8, 0.1, 0.1), 0.1)]):
        m.cylindre((-1.45, -0.3, 2.25 + 0.07 * k), 0.04, 0.07, c, emission=e)
    m.cylindre((-1.45, -0.3, 2.47), 0.042, 0.02, NOIR)
    # baie de commande du robot + boitier de programmation
    m.boite(-1.75, -1.30, 0.05, 0.65, 0.0, 0.95, GRIS_FONCE, collision=True)
    for z in (0.3, 0.38, 0.46, 0.54):
        m.boite(-1.30, -1.295, 0.15, 0.55, z, z + 0.03, (0.32, 0.33, 0.36))
    m.boite(-1.30, -1.295, 0.52, 0.56, 0.82, 0.86, (0.1, 0.9, 0.2), emission=0.9)
    m.boite(-1.68, -1.42, 0.25, 0.40, 0.95, 0.99, (0.30, 0.31, 0.34))
    m.boite(-1.64, -1.46, 0.28, 0.37, 0.99, 0.995, (0.15, 0.35, 0.6), emission=0.6)
    # goulotte de cables au sol : baie -> embase du robot
    m.boite(-1.30, -0.26, 0.24, 0.36, 0.0, 0.035, JAUNE)
    for k in range(7):
        x = -1.22 + 0.15 * k
        m.boite(x, x + 0.05, 0.239, 0.361, 0.0, 0.036, NOIR)
    # (J12 : l'ancien pupitre operateur est retire : la presse a son propre ecran de commande)
    m.cylindre((1.62, -1.54, 1.06), 0.014, 0.02, NOIR)
    return m


# J13 : dimensions du bac des rebuts (reprises par mission_amr.py pour le basculement)
BAC = {'lx': 0.36, 'ly': 0.30, 'h': 0.22, 'e': 0.008}


def pivot_bac(p):
    """Axe de basculement du bac des rebuts : son arete superieure cote -x (le bac se vide vers le robot mobile)."""
    bx, by, bz = p['bac_rebuts']
    return (bx - BAC['lx'] / 2, by, bz)


def bac_rebuts(p):
    """J13 : bac basculant, modele a part dont l'origine est l'axe de basculement (anime par mission_amr.py)."""
    m = Modele('bac_rebuts')
    lx, ly, h, e = BAC['lx'], BAC['ly'], BAC['h'], BAC['e']
    m.boite(0, lx, -ly / 2, ly / 2, -h, -h + e, ROUGE, collision=True)
    for (a, b, c, d) in [(0, lx, -ly / 2, -ly / 2 + e), (0, lx, ly / 2 - e, ly / 2),
                         (0, e, -ly / 2, ly / 2), (lx - e, lx, -ly / 2, ly / 2)]:
        m.boite(a, b, c, d, -h, 0, ROUGE, collision=True)
    m.boite(lx, lx + 0.002, -0.08, 0.08, -0.12, -0.04, BLANC)
    for ys in (-ly / 2 - 0.012, ly / 2 + 0.002):                         # oreilles de l'axe
        m.boite(-0.012, 0.03, ys, ys + 0.01, -0.06, 0.0, GRIS_FONCE)
    return m


def bacs(p):
    m = Modele('bacs')
    # support du bac des rebuts (le bac lui-meme est le modele bac_rebuts) : pieds, axe de basculement, verin
    bx, by, bz = p['bac_rebuts']
    lx, ly, h = BAC['lx'], BAC['ly'], BAC['h']
    z0 = bz - h
    for sx in (-1, 1):
        for sy in (-1, 1):
            xa = bx + sx * lx / 2 - (0.035 if sx > 0 else 0.0)
            ya = by + sy * ly / 2 - (0.035 if sy > 0 else 0.0)
            m.boite(xa, xa + 0.035, ya, ya + 0.035, 0.0, z0 - 0.02, NOIR, collision=True)
    m.boite(bx - lx / 2, bx + lx / 2, by - ly / 2, by + ly / 2, z0 - 0.02, z0 - 0.005, NOIR)   # berceau
    xp, yp, zp = pivot_bac(p)
    for sy in (-1, 1):                                                   # montants de l'axe
        y = by + sy * (ly / 2 + 0.025)
        m.boite(xp - 0.02, xp + 0.02, y - 0.012, y + 0.012, z0 - 0.02, zp + 0.02, NOIR)
    m.cylindre((xp, by, zp), 0.010, ly + 0.08, ACIER, axe='y')
    m.cylindre((bx + 0.10, by - ly / 2 - 0.03, z0 - 0.02), 0.018, 0.10, JAUNE, axe='z')   # verin de basculement
    # caisse des conformes (verte), glissee sous le bout du tapis
    cx, cy, lx, ly, h, e = p['x_ligne'], p['y_fin'] + 0.075, 0.60, 0.55, 0.55, 0.015
    m.boite(cx - lx / 2, cx + lx / 2, cy - ly / 2, cy + ly / 2, 0.0, 0.05, GRIS_FONCE)
    m.boite(cx - lx / 2, cx + lx / 2, cy - ly / 2, cy + ly / 2, 0.05, 0.05 + e, VERT, collision=True)
    for (a, b, c, d) in [(cx - lx / 2, cx + lx / 2, cy - ly / 2, cy - ly / 2 + e),
                         (cx - lx / 2, cx + lx / 2, cy + ly / 2 - e, cy + ly / 2),
                         (cx - lx / 2, cx - lx / 2 + e, cy - ly / 2, cy + ly / 2),
                         (cx + lx / 2 - e, cx + lx / 2, cy - ly / 2, cy + ly / 2)]:
        m.boite(a, b, c, d, 0.05, h, VERT, collision=True)
    m.boite(cx + lx / 2, cx + lx / 2 + 0.002, cy - 0.12, cy + 0.12, h - 0.2, h - 0.08, BLANC)
    return m


AWS = 'model://aws_robomaker_warehouse_{0}_01/meshes/aws_robomaker_warehouse_{0}_01_visual.DAE'


def stockage():
    """J12 : rayonnages, palettes chargees, transpalette... modeles de l'entrepot AWS RoboMaker (MIT-0)."""
    m = Modele('stockage')
    for nom, pose in [('ShelfD', (-3.70, -1.0, 0, 0, 0, math.pi / 2)),
                      ('ShelfE', (-3.70, 3.0, 0, 0, 0, math.pi / 2)),
                      ('ClutteringA', (-1.2, 3.6, 0, 0, 0, 0)),
                      ('ClutteringD', (-3.3, -5.4, 0, 0, 0, math.pi / 2)),
                      ('PalletJackB', (0.4, 3.9, 0, 0, 0, 2.6)),
                      ('ClutteringC', (4.4, -5.3, 0, 0, 0, 0)),
                      ('TrashCanC', (-4.05, -3.9, 0, 0, 0, math.pi / 2)),
                      ('Bucket', (3.0, 3.6, 0, 0, 0, 0.4))]:
        m.maillage(AWS.format(nom), pose)
    # palette avec une caisse de conformes pleine, pres de la sortie du tapis
    for dy in (-0.5, 0.0, 0.5):
        m.boite(1.0, 1.6, 2.4 + dy - 0.05, 2.4 + dy + 0.05, 0.0, 0.1, BOIS)
    m.boite(1.0, 1.6, 1.8, 3.0, 0.1, 0.125, BOIS)
    m.boite(1.0, 1.6, 2.1, 2.7, 0.125, 0.675, VERT)
    m.obstacle(1.0, 1.6, 1.8, 3.0, 0.0, 0.7)
    return m


# ================================================================== J13 : robot mobile, broyeur, carte
def implantation_broyeur(p):
    """Cotes du broyeur (m), identiques a cao/generer_equipements.py (Broyeur)."""
    xh, yh = p['broyeur']
    return {'xh': xh, 'yh': yh, 'xa': xh - 1.95, 'xb': xh - 1.25, 'bord_tremie': yh + 0.30, 'z_tremie': 0.30,
            'tiroir': (xh - 1.91, xh - 1.29, yh - 0.22, yh + 0.30, 0.09, 0.60)}


def broyeur(p):
    """Broyeur des rebuts (maillage CAO) : vitre du tiroir des granules, collisions basses pour le lidar."""
    m = Modele('broyeur')
    m.maillage('model://broyeur/meshes/broyeur.dae')
    b = implantation_broyeur(p)
    xh, yh, xa, xb = b['xh'], b['yh'], b['xa'], b['xb']
    x0, x1, y0, y1, z0, z1 = b['tiroir']
    m.boite(xa + 0.04, xb - 0.04, yh + 0.297, yh + 0.300, 0.09, 0.60, (0.70, 0.82, 0.90), transparence=0.7)
    m.boite(xa + 0.04, xb - 0.04, yh - 0.222, yh - 0.220, 0.09, 0.60, GRIS_FONCE)        # fond du tiroir
    m.boite(xa + 0.04, xb - 0.04, yh - 0.22, yh + 0.297, 0.06, 0.09, GRIS_FONCE)            # plancher
    # signalisation au sol : zone de vidage du robot mobile devant la tremie
    yb = b['bord_tremie']
    for (u0, u1, v0, v1) in [(xh - 0.40, xh + 0.40, yb + 0.02, yb + 0.06), (xh - 0.40, xh + 0.40, yb + 0.86, yb + 0.90),
                             (xh - 0.40, xh - 0.36, yb + 0.02, yb + 0.90), (xh + 0.36, xh + 0.40, yb + 0.02, yb + 0.90)]:
        m.boite(u0, u1, v0, v1, 0.0, 0.003, JAUNE)
    # collisions (vues par le lidar) : tremie de reception, convoyeur, broyeur, moteur, armoire
    m.obstacle(xh - 0.35, xh + 0.35, yh - 0.30, yh + 0.30, 0.0, 0.22)
    m.obstacle(xh - 1.25, xh - 0.35, yh - 0.17, yh + 0.17, 0.0, 0.55)
    m.obstacle(xa, xb, yh - 0.30, yh + 0.30, 0.0, 0.06)
    for (u0, u1) in ((xa, xa + 0.04), (xb - 0.04, xb)):
        m.obstacle(u0, u1, yh - 0.30, yh + 0.30, 0.06, 0.70)
    m.obstacle(xa, xb, yh - 0.30, yh - 0.22, 0.06, 0.70)
    m.obstacle(xa + 0.20, xa + 0.50, yh - 0.70, yh - 0.30, 0.0, 0.70)
    m.obstacle(xa - 0.20, xa, yh - 0.15, yh + 0.15, 0.55, 1.10)
    return m


def granules(p):
    """Granules dans le tiroir du broyeur : boite dont le dessus est le niveau (mission_amr.py la remonte).
    Pose de depart : dessus au fond du tiroir (le reste est sous le sol)."""
    x0, x1, y0, y1, z0, z1 = implantation_broyeur(p)['tiroir']
    m = Modele('broyeur_granules')
    m.boite(x0, x1, y0, y1 - 0.01, -0.50, 0.0, (0.86, 0.70, 0.22))
    for k in range(40):                                                   # quelques grains plus fonces en surface
        u = x0 + 0.02 + (x1 - x0 - 0.04) * ((k * 0.618) % 1.0)
        v = y0 + 0.02 + (y1 - y0 - 0.06) * ((k * 0.382 + 0.1) % 1.0)
        m.boite(u - 0.006, u + 0.006, v - 0.006, v + 0.006, -0.004, 0.002, (0.62, 0.36, 0.10))
    return m, (0, 0, z0, 0, 0, 0)


def borne_recharge(p):
    """Borne de recharge du robot mobile, devant sa place de stationnement (base_amr = x, y, lacet)."""
    x, y, lacet = p['base_amr']
    m = Modele('borne_recharge')
    c, s_ = math.cos(lacet), math.sin(lacet)

    def boite_locale(u0, u1, v0, v1, z0, z1, coul, **k):            # u vers l'avant du robot, v a sa gauche
        cu, cv = (u0 + u1) / 2, (v0 + v1) / 2
        m.ajoute('box', (x + c * cu - s_ * cv, y + s_ * cu + c * cv, (z0 + z1) / 2), (u1 - u0, v1 - v0, z1 - z0),
                 coul, rot=(0, 0, lacet), **k)
    boite_locale(0.52, 0.67, -0.20, 0.20, 0.0, 0.48, RAL7035, collision=True)          # borne
    boite_locale(0.515, 0.52, -0.12, 0.12, 0.08, 0.16, ACIER)                          # contacts de charge
    boite_locale(0.515, 0.52, -0.10, 0.10, 0.30, 0.40, (0.12, 0.42, 0.70), emission=0.6)
    boite_locale(0.52, 0.67, -0.20, 0.20, 0.48, 0.50, VERT, emission=0.5)
    # place de stationnement au sol
    for (u0, u1, v0, v1) in [(-0.45, 0.50, -0.33, -0.29), (-0.45, 0.50, 0.29, 0.33), (-0.45, -0.41, -0.33, 0.33)]:
        boite_locale(u0, u1, v0, v1, 0.0, 0.003, JAUNE)
    return m


def obstacles_fixes(p):
    """Collisions invisibles des equipements dessines par des maillages (presse, tapis, stockage AWS, embase) :
    ce sont des boites simples a la hauteur du lidar, que la carte reprend."""
    m = Modele('obstacles')
    x, w = p['x_ligne'], p['largeur_tapis']
    m.obstacle(-2.0, 2.7, -4.2, -3.2, 0.0, 0.80)                          # bati de la presse
    m.obstacle(x - 0.18, x + 0.18, p['y_debut'] - 0.05, p['y_fin'] - 0.22, 0.0, 0.55)   # chassis du tapis
    m.obstacle(x + 0.15, x + 0.62, p['y_fin'] - 0.15, p['y_fin'] + 0.04, 0.45, 0.75)   # motoreducteur
    for (x0, x1, y0, y1, h) in [(-4.14, -3.26, -2.96, 0.96, 2.6), (-4.14, -3.26, 1.04, 4.96, 2.6),   # rayonnages
                                (-2.27, -0.13, 2.61, 4.59, 1.1), (-4.05, -2.55, -5.90, -4.90, 1.8),   # palettes
                                (-0.15, 0.95, 3.45, 4.35, 0.9), (3.52, 5.28, -6.32, -4.28, 1.8),    # transpalette
                                (-4.47, -3.62, -4.62, -3.18, 1.3), (2.50, 3.50, 3.10, 4.10, 1.4)]:  # poubelle, seau
        m.obstacle(x0, x1, y0, y1, 0.0, h)
    return m


def cases_occupees(p):
    """Rectangles (x0, x1, y0, y1) occupes au sol, pour la carte de navigation : toutes les collisions sous 0,60 m
    (le robot mobile mesure 0,47 m de haut), plus les zones a eviter (dessous du tapis, goulotte de cables)."""
    r = []
    for mo in (batiment(), presse(p), convoyeur(p), poste_inspection(p)[0], cellule(p), bacs(p), stockage(),
               obstacles_fixes(p), broyeur(p), borne_recharge(p)):
        for e in mo.elements:
            if not e.startswith('<collision'):
                continue
            r += _rectangles(e)
    x = p['x_ligne']
    r.append((x - 0.22, x + 0.62, p['y_debut'] - 0.05, p['y_fin'] + 0.05))   # tout le tapis et son moteur
    r.append((x - 0.30, x + 0.30, p['y_fin'], p['y_fin'] + 0.36))            # caisse des conformes
    bx, by, _ = p['bac_rebuts']
    r.append((bx - 0.19, bx + 0.19, by - 0.17, by + 0.17))                   # bac des rebuts (en l'air)
    r.append((-0.26, 0.26, -0.26, 0.26))                                     # embase du robot RX90
    r.append((-1.30, -0.26, 0.24, 0.36))                                     # goulotte de cables au sol
    b = implantation_broyeur(p)
    r.append((b['xa'] - 0.22, b['xh'] + 0.36, b['yh'] - 0.72, b['bord_tremie']))   # tout le broyeur
    return r


def _rectangles(e):
    """Emprise au sol d'un element <collision> (boite ou cylindre, eventuellement tourne autour de z)."""
    import re
    pose = [float(v) for v in re.search(r'<pose>([^<]*)</pose>', e).group(1).split()]
    cx, cy, cz, _, _, lacet = pose
    if '<box>' in e:
        sx, sy, sz = [float(v) for v in re.search(r'<size>([^<]*)</size>', e).group(1).split()]
    else:
        rr = float(re.search(r'<radius>([^<]*)</radius>', e).group(1))
        sz = float(re.search(r'<length>([^<]*)</length>', e).group(1))
        sx = sy = 2 * rr
    if cz - sz / 2 > 0.60 or cz + sz / 2 < 0.02:                           # au-dessus du robot ou au ras du sol
        return []
    c, s_ = abs(math.cos(lacet)), abs(math.sin(lacet))
    hx, hy = (c * sx + s_ * sy) / 2, (s_ * sx + c * sy) / 2
    return [(cx - hx, cx + hx, cy - hy, cy + hy)]


def ecrire_carte(p, base, resolution=0.05):
    """Carte d'occupation au format de map_server (PGM + YAML) : noir = occupe, blanc = libre."""
    import os
    x0, y0, x1, y1 = -4.75, -6.75, 5.75, 5.75
    nx, ny = int(round((x1 - x0) / resolution)), int(round((y1 - y0) / resolution))
    grille = [[254] * nx for _ in range(ny)]
    for (a, b, c, d) in cases_occupees(p):
        i0, i1 = max(0, int(math.floor((a - x0) / resolution))), min(nx - 1, int(math.ceil((b - x0) / resolution)) - 1)
        j0, j1 = max(0, int(math.floor((c - y0) / resolution))), min(ny - 1, int(math.ceil((d - y0) / resolution)) - 1)
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                grille[j][i] = 0
    os.makedirs(os.path.dirname(os.path.abspath(base)), exist_ok=True)
    with open(base + '.pgm', 'wb') as fh:
        fh.write(f'P5\n# carte de la ligne RX90 (generer_monde.py)\n{nx} {ny}\n255\n'.encode())
        for j in reversed(range(ny)):                                       # premiere ligne du PGM = haut (y max)
            fh.write(bytes(grille[j]))
    with open(base + '.yaml', 'w') as fh:
        fh.write(f'image: {os.path.basename(base)}.pgm\nmode: trinary\nresolution: {resolution}\n'
                 f'origin: [{x0}, {y0}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    return nx, ny


def monde(p):
    insp, capteur = poste_inspection(p)
    modeles = [batiment(), presse(p), plateau_mobile(), convoyeur(p), cellule(p), bacs(p), stockage(),
               obstacles_fixes(p)]
    corps = '\n'.join(mo.xml() for mo in modeles) + '\n' + insp.xml(capteur)
    corps += '\n' + bac_rebuts(p).xml(pose=pivot_bac(p) + (0, 0, 0))                # J13 : bac basculant
    if 'broyeur' in p:                                                    # J13 : robot mobile et broyeur
        gr, pose_gr = granules(p)
        corps += '\n' + broyeur(p).xml() + '\n' + gr.xml(pose=pose_gr) + '\n' + borne_recharge(p).xml()
    if 'vue_spectateur' in p:                                             # J10 : vue d'ensemble
        vue, capteur_vue = camera_vue(p)
        corps += '\n' + vue.xml(capteur_vue)
    xc, yc = p['x_ligne'], p['camera_y']
    zl = p['z_tapis'] + p['camera_hauteur'] + 0.06
    return f'''<?xml version="1.0"?>
<!-- Genere par cao/generer_monde.py a partir de config/cellule.yaml : ne pas modifier a la main -->
<sdf version="1.6">
  <world name="ligne_rx90">
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <scene>
      <ambient>0.45 0.45 0.45 1</ambient>
      <background>0.70 0.75 0.80 1</background>
      <shadows>true</shadows>
    </scene>
    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>4.0 2.6 2.9 0 0.408 -2.356</pose>
      </camera>
    </gui>
    <light type="directional" name="soleil">
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.75 0.75 0.72 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.35 0.25 -1</direction>
      <cast_shadows>true</cast_shadows>
    </light>
    <light type="point" name="plafonnier_1"><pose>0.5 -2.5 4.2 0 0 0</pose><diffuse>0.35 0.35 0.35 1</diffuse>
      <specular>0.05 0.05 0.05 1</specular><attenuation><range>14</range><constant>0.6</constant><linear>0.04</linear><quadratic>0.0</quadratic></attenuation>
      <cast_shadows>false</cast_shadows></light>
    <light type="point" name="plafonnier_2"><pose>0.5 2.0 4.2 0 0 0</pose><diffuse>0.35 0.35 0.35 1</diffuse>
      <specular>0.05 0.05 0.05 1</specular><attenuation><range>14</range><constant>0.6</constant><linear>0.04</linear><quadratic>0.0</quadratic></attenuation>
      <cast_shadows>false</cast_shadows></light>
    <light type="spot" name="eclairage_inspection">
      <pose>{xc:.3f} {yc:.3f} {zl:.3f} 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <attenuation><range>2.0</range><constant>0.5</constant><linear>0.1</linear><quadratic>0.05</quadratic></attenuation>
      <direction>0 0 -1</direction>
      <spot><inner_angle>0.9</inner_angle><outer_angle>1.4</outer_angle><falloff>1.0</falloff></spot>
      <cast_shadows>false</cast_shadows>
    </light>
{corps}
    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros><namespace>/</namespace></ros>
      <update_rate>1.0</update_rate>
    </plugin>
    <plugin name="gazebo_ros_properties" filename="libgazebo_ros_properties.so">
      <ros><namespace>/</namespace></ros>
    </plugin>
  </world>
</sdf>
'''


if __name__ == '__main__':
    with open(sys.argv[1]) as fh:
        p = yaml.safe_load(fh)['convoyeur_node']['ros__parameters']
    xml = monde(p)
    with open(sys.argv[2], 'w') as fh:
        fh.write(xml)
    print(f'{sys.argv[2]} : {xml.count("<visual")} visuels, {xml.count("<collision")} collisions')
    if len(sys.argv) > 3:                                                 # J13 : carte de navigation
        nx, ny = ecrire_carte(p, sys.argv[3])
        print(f'{sys.argv[3]}.pgm : {nx} x {ny} pixels de 5 cm')

#!/usr/bin/env python3
"""J12 : maillages CAO de la presse a injecter et du convoyeur (CadQuery -> COLLADA).

    python3 generer_equipements.py ../config/cellule.yaml ../models

Cree :
  models/presse_injection/meshes/presse_bati.dae            tout ce qui est fixe
  models/presse_injection/meshes/presse_plateau_mobile.dae  plateau mobile + demi-moule mobile (anime par convoyeur_node)
  models/convoyeur_cao/meshes/convoyeur.dae                 chassis du tapis (la bande reste une boite avec collision)

La presse est une presse a injecter horizontale classique, axe le long de x, plan de joint du moule au-dessus de
l'axe du tapis (x = x_ligne). La piece moulee tombe entre les plateaux dans une goulotte qui la depose en tete de tapis.
Unites de la CAO : mm (repere du monde) ; export en metres.
"""
import math
import os
import sys

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cao_commun import V, Box, Cone, Cyl, conge, ecrire_dae, lisser, tessellate  # noqa: E402

# ------------------------------------------------------------------ couleurs
BLEU = (0.16, 0.36, 0.60)          # bati et verins hydrauliques
BLEU_FONCE = (0.10, 0.22, 0.38)
GRIS_CLAIR = (0.84, 0.85, 0.85)    # carters
GRIS_PLATEAU = (0.40, 0.42, 0.45)
CHROME = (0.82, 0.84, 0.87)
ACIER = (0.62, 0.64, 0.67)
ACIER_FONCE = (0.30, 0.31, 0.33)
NOIR = (0.07, 0.07, 0.08)
INOX = (0.74, 0.76, 0.78)
ALU = (0.74, 0.76, 0.79)
JAUNE = (0.95, 0.76, 0.05)
ROUGE = (0.80, 0.08, 0.06)
BLEU_EAU = (0.10, 0.35, 0.85)
BANDE = (0.10, 0.10, 0.11)
BLANC = (0.93, 0.93, 0.92)
MOTEUR = (0.22, 0.27, 0.33)


# ================================================================== presse a injecter
class Presse:
    """Cotes principales (mm). Plan de joint en x = xj, axe de la machine en (y = yc, z = zc)."""

    def __init__(self, p):
        self.xj = 1000 * p['x_ligne']               # plan de joint au-dessus de l'axe du tapis
        self.yc = 1000 * p['y_debut'] - 900         # axe de la machine, 0,90 m derriere la tete du tapis
        self.zc = 1250                              # hauteur d'axe
        self.z_bati = 850
        self.course = 1000 * p.get('course_moule', 0.20)
        self.y_tapis = 1000 * p['y_debut']
        self.z_tapis = 1000 * p['z_tapis']

    # ---------------------------------------------------------------- parties fixes
    def bati(self):
        xj, yc, zb = self.xj, self.yc, self.z_bati
        P = []
        # bati en deux parties (cote injection / cote fermeture) : le dessous du moule reste ouvert
        for x0, x1 in ((-2000, xj - 90), (xj + 110, 2700)):
            caisson = conge(Box(x0, x1, yc - 480, yc + 480, 110, zb), 18, '|Z')
            P.append((caisson, BLEU))
            P.append((Box(x0 + 15, x1 - 15, yc - 470, yc + 470, 0, 110), ACIER_FONCE))   # socle
            for xa in (x0 + 120, x1 - 120):                                                # verins de calage
                for ya in (yc - 400, yc + 400):
                    P.append((Cyl(55, (xa, ya, 0), (xa, ya, 25)), ACIER_FONCE))
            # portes de visite cote operateur : rainures sombres
            n = max(1, round((x1 - x0) / 800))
            larg = (x1 - x0 - 80) / n
            for k in range(n):
                a = x0 + 40 + k * larg
                P.append((Box(a + 10, a + larg - 10, yc + 480, yc + 483, 180, zb - 80), BLEU_FONCE))
                P.append((Box(a + 20, a + larg - 20, yc + 483, yc + 485, 190, zb - 90), BLEU))
                P.append((Box(a + larg - 70, a + larg - 40, yc + 485, yc + 500, 480, 560), ACIER_FONCE))  # poignee
            P.append((Box(x0, x1, yc - 485, yc + 485, zb - 30, zb), ACIER_FONCE))         # plat superieur
        # longerons bas qui relient les deux parties sous le moule
        for ys in (yc - 470, yc + 470):
            P.append((Box(xj - 100, xj + 120, ys - 10, ys + 10, 0, 260), BLEU))
        # rails du chariot d'injection
        for ys in (yc - 200, yc + 200):
            P.append((Box(-1950, xj - 260, ys - 30, ys + 30, zb, zb + 35), ACIER))
        return P

    def injection(self):
        xj, yc, zc, zb = self.xj, self.yc, self.zc, self.z_bati
        xp = xj - 250                                  # face avant du plateau fixe
        P = []
        # groupe d'injection (moteur, verin d'injection)
        P.append((conge(Box(-1950, -1150, yc - 330, yc + 330, zb + 35, 1480), 30), BLEU))
        P.append((Box(-1960, -1140, yc - 280, yc + 280, 1480, 1500), ACIER_FONCE))
        P.append((Cyl(160, (-2300, yc, 1150), (-1950, yc, 1150)), MOTEUR))                 # moteur electrique
        for k in range(8):                                                                # ailettes
            x = -2280 + k * 40
            P.append((Cyl(172, (x, yc, 1150), (x + 12, yc, 1150)), MOTEUR))
        P.append((Box(-2200, -2060, yc + 150, yc + 260, 1250, 1350), ACIER_FONCE))         # boite a bornes
        # verins de deplacement du chariot
        for ys in (yc - 260, yc + 260):
            P.append((Cyl(28, (-1150, ys, 1080), (xp - 150, ys, 1080)), CHROME))
            P.append((Cyl(48, (-1150, ys, 1080), (-700, ys, 1080)), BLEU))
        # fourreau, colliers chauffants, buse
        xf0, xf1 = -1150, xp - 120
        P.append((Cyl(58, (xf0, yc, zc), (xf1, yc, zc)), ACIER))
        n = 6
        for k in range(n):
            x = -880 + k * (xf1 - 120 + 880) / n
            P.append((Cyl(80, (x, yc, zc), (x + 85, yc, zc)), ACIER_FONCE))
            P.append((Box(x + 30, x + 55, yc - 12, yc + 12, zc + 80, zc + 105), NOIR))        # bornier du collier
        P.append((Cone(58, 16, (xf1, yc, zc), (xp + 20, yc, zc)), ACIER))
        # carter de protection du fourreau (demi-coque)
        dessus = Cyl(135, (-950, yc, zc), (xf1 - 30, yc, zc)).cut(Cyl(129, (-960, yc, zc), (xf1 - 20, yc, zc)))
        dessus = dessus.cut(Box(-1000, xf1 + 10, yc - 200, yc + 200, zc - 200, zc + 15))
        P.append((dessus, GRIS_CLAIR))
        # alimentation : bloc d'entree, tremie, chargeur sous vide
        xt = -1050
        P.append((conge(Box(xt - 110, xt + 110, yc - 120, yc + 120, zc + 40, zc + 150), 10), BLEU))
        P.append((Cyl(60, (xt, yc, zc + 150), (xt, yc, zc + 230)), ACIER))
        P.append((Cone(60, 230, (xt, yc, zc + 230), (xt, yc, zc + 400)), INOX))
        P.append((Cyl(230, (xt, yc, zc + 400), (xt, yc, zc + 720)), INOX))
        P.append((Cyl(240, (xt, yc, zc + 720), (xt, yc, zc + 745)), ACIER_FONCE))
        P.append((Cyl(95, (xt, yc, zc + 745), (xt, yc, zc + 900)), BLANC))                  # chargeur
        P.append((Cone(95, 60, (xt, yc, zc + 900), (xt, yc, zc + 960)), BLANC))
        P.append((Cyl(28, (xt + 60, yc, zc + 820), (xt + 300, yc, zc + 820)), NOIR))       # tuyau matiere
        P.append((Cyl(28, (xt + 300, yc, zc + 820), (xt + 300, yc, zc + 1300)), NOIR))
        P.append((Box(xt - 6, xt + 6, yc + 225, yc + 245, zc + 430, zc + 690), (0.35, 0.45, 0.55)))  # voyant de niveau
        return P

    def fermeture(self):
        """Plateau fixe, colonnes, plateau arriere, verin de fermeture, moule fixe."""
        xj, yc, zc, zb = self.xj, self.yc, self.zc, self.z_bati
        P = []
        xf0, xf1 = xj - 250, xj - 100                        # plateau fixe
        xr0, xr1 = 2050, 2200                                # plateau arriere
        cote = 780
        for x0, x1 in ((xf0, xf1), (xr0, xr1)):
            plateau = conge(Box(x0, x1, yc - cote / 2, yc + cote / 2, zc - cote / 2, zc + cote / 2), 25, '|X')
            for ys in (yc - 300, yc + 300):
                for zs in (zc - 300, zc + 300):
                    plateau = plateau.cut(Cyl(41, (x0 - 1, ys, zs), (x1 + 1, ys, zs)))
            P.append((plateau, GRIS_PLATEAU))
            P.append((Box(x0 + 20, x1 - 20, yc - 300, yc + 300, zb, zc - cote / 2), GRIS_PLATEAU))   # pied
        # nervures du plateau fixe, cote injection
        for ys in (yc - 250, yc + 250):
            P.append((Box(xf0 - 70, xf0, ys - 20, ys + 20, zc - 360, zc + 360), GRIS_PLATEAU))
        P.append((Cyl(100, (xf1, yc, zc), (xf1 + 8, yc, zc)), ACIER_FONCE))               # bague de centrage
        # colonnes + ecrous
        for ys in (yc - 300, yc + 300):
            for zs in (zc - 300, zc + 300):
                P.append((Cyl(40, (xf0 - 40, ys, zs), (xr1 + 60, ys, zs)), CHROME))
                P.append((Cyl(62, (xf0 - 40, ys, zs), (xf0, ys, zs)), ACIER_FONCE))
                P.append((Cyl(62, (xr1, ys, zs), (xr1 + 60, ys, zs)), ACIER_FONCE))
        # verin de fermeture (la tige est sur le plateau mobile)
        P.append((Cyl(215, (xr1, yc, zc), (2700, yc, zc)), BLEU))
        P.append((Cyl(235, (2700, yc, zc), (2750, yc, zc)), ACIER_FONCE))
        P.append((Cyl(30, (2400, yc + 215, zc), (2400, yc + 215, zc + 300)), ACIER))      # flexible
        # demi-moule fixe : plaque de bridage + plaque empreinte, raccords d'eau
        P.append((Box(xf1, xf1 + 30, yc - 230, yc + 230, zc - 230, zc + 230), ACIER_FONCE))
        P.append((Box(xf1 + 30, xj, yc - 200, yc + 200, zc - 200, zc + 200), ACIER))
        for k, ys in enumerate((yc - 120, yc - 40, yc + 40, yc + 120)):
            couleur = BLEU_EAU if k % 2 == 0 else ROUGE
            P.append((Cyl(12, (xj - 50, ys, zc + 200), (xj - 50, ys, zc + 245)), couleur))
        return P

    def carters(self):
        """Carters de la zone moule (cadres ; les vitres sont des boites transparentes dans le monde)."""
        yc, zb = self.yc, self.z_bati
        x0, x1, z1 = self.xj - 330, 2230, 1850
        P = []
        for ys in (yc + 520, yc - 520):
            e = 1 if ys > yc else -1
            yi, ye = ys, ys + e * 25
            a, b = min(yi, ye), max(yi, ye)
            # traverse basse ouverte au-dessus de la goulotte (cote operateur)
            basses = [(x0, self.xj - 160, zb, zb + 80), (self.xj + 160, x1, zb, zb + 80)] if e > 0 else [(x0, x1, zb, zb + 80)]
            for (xa, xb, za, zbb) in basses + [(x0, x1, z1 - 60, z1),
                                               (x0, x0 + 50, zb, z1), (x1 - 50, x1, zb, z1),
                                               ((x0 + x1) / 2 - 25, (x0 + x1) / 2 + 25, zb, z1)]:
                P.append((Box(xa, xb, a, b, za, zbb), GRIS_CLAIR))
            P.append((Box((x0 + x1) / 2 - 90, (x0 + x1) / 2 - 60, a - (0 if e > 0 else 30), b + (30 if e > 0 else 0),
                          1250, 1450), ACIER_FONCE))                               # poignee de porte
        P.append((Box(x0, x1, yc - 545, yc + 545, z1, z1 + 20), GRIS_CLAIR))        # toit
        # carter bas cote injection (cache les verins, laisse voir le fourreau)
        P.append((Box(-1150, self.xj - 330, yc + 330, yc + 340, zb, zb + 230), GRIS_CLAIR))
        # colonne lumineuse
        xs, ysig = x1 - 120, yc + 420
        P.append((Cyl(14, (xs, ysig, z1 + 20), (xs, ysig, z1 + 220)), ACIER_FONCE))
        return P

    def pupitre(self):
        """Ecran de commande sur bras pivotant, cote operateur."""
        yc = self.yc
        x, y = -350, yc + 560
        P = [(Cyl(35, (x, yc + 480, 700), (x, y, 700)), ACIER_FONCE),
             (Cyl(30, (x, y, 700), (x, y, 1250)), ACIER_FONCE),
             (conge(Box(x - 260, x + 260, y - 30, y + 40, 1250, 1680), 15), GRIS_CLAIR),
             (Box(x - 230, x + 230, y + 40, y + 44, 1330, 1650), NOIR),                    # cadre de l'ecran
             (Box(x - 240, x + 240, y - 10, y + 140, 1205, 1240), ACIER_FONCE),            # tablette
             (Cyl(22, (x + 190, y + 40, 1280), (x + 190, y + 58, 1280)), ROUGE),           # arret d'urgence
             (Cyl(30, (x + 190, y + 40, 1280), (x + 190, y + 46, 1280)), JAUNE)]
        return P

    def goulotte(self):
        """Goulotte inox : sous le moule jusqu'en tete de tapis."""
        xj, yc = self.xj, self.yc
        y0, z0 = yc - 150, 1010
        y1, z1 = self.y_tapis + 50, self.z_tapis + 30
        L = math.hypot(y1 - y0, z1 - z0)
        P = []
        angle = math.degrees(math.atan2(z1 - z0, y1 - y0))            # tole inclinee d'un seul tenant

        def incline(forme):
            return forme.rotate(V(0, 0, 0), V(1, 0, 0), angle).translate(V(0, y0, z0))
        P.append((incline(Box(xj - 130, xj + 130, 0, L, -4, 4)), INOX))
        for xs in (xj - 135, xj + 130):
            P.append((incline(Box(xs, xs + 5, 0, L, 0, 70)), INOX))
        P.append((Box(xj - 140, xj + 140, y0 - 10, y0, z0, z0 + 220), INOX))                 # dosseret
        for ys in (yc + 300, self.y_tapis - 60):                                             # supports
            t = (ys - y0) / (y1 - y0)
            zs = z0 + (z1 - z0) * t
            P.append((Box(xj - 20, xj + 20, ys - 20, ys + 20, 0, zs - 4), ACIER_FONCE))
        return P

    def fixe(self):
        return self.bati() + self.injection() + self.fermeture() + self.carters() + self.pupitre() + self.goulotte()

    def mobile(self):
        """Plateau mobile + demi-moule mobile + tige du verin, position moule ferme."""
        xj, yc, zc = self.xj, self.yc, self.zc
        P = []
        P.append((Box(xj, xj + 70, yc - 200, yc + 200, zc - 200, zc + 200), ACIER))          # plaque noyau
        P.append((Box(xj + 70, xj + 100, yc - 230, yc + 230, zc - 230, zc + 230), ACIER_FONCE))
        for k, ys in enumerate((yc - 120, yc - 40, yc + 40, yc + 120)):
            couleur = BLEU_EAU if k % 2 == 0 else ROUGE
            P.append((Cyl(12, (xj + 40, ys, zc + 200), (xj + 40, ys, zc + 245)), couleur))
        x0, x1 = xj + 100, xj + 260
        plateau = conge(Box(x0, x1, yc - 390, yc + 390, zc - 390, zc + 390), 25, '|X')
        for ys in (yc - 300, yc + 300):
            for zs in (zc - 300, zc + 300):
                plateau = plateau.cut(Cyl(41, (x0 - 1, ys, zs), (x1 + 1, ys, zs)))
                P.append((Cyl(70, (x1, ys, zs), (x1 + 90, ys, zs)).cut(Cyl(41, (x1 - 1, ys, zs), (x1 + 91, ys, zs))),
                          GRIS_PLATEAU))                                                       # bagues de guidage
        P.append((plateau, GRIS_PLATEAU))
        P.append((Cyl(70, (x1, yc, zc), (x1 + 160, yc, zc)), BLEU))                            # ejecteur
        P.append((Cyl(95, (x1, yc, zc), (2400, yc, zc)), CHROME))                              # tige du verin
        return P


# ================================================================== J13 : broyeur des rebuts
class Broyeur:
    """Broyeur (granulateur) a cote de la presse, avec sa tremie de reception basse et son convoyeur incline.

    Le robot mobile recule contre la tremie de reception (bord superieur a 0,30 m) et y bascule sa benne. Les pieces
    montent par le convoyeur a tasseaux jusqu'a la goulotte du broyeur ; les granules tombent dans le tiroir du bas
    (fenetre transparente : on voit le niveau monter) et sont aspires vers le chargeur de la presse (tuyau noir).
    Cotes : broyeur = [x, y] du centre de la tremie de reception dans cellule.yaml ; le convoyeur monte vers -x.
    """

    def __init__(self, p):
        self.xh, self.yh = (1000 * v for v in p['broyeur'])
        self.yc_presse = 1000 * p['y_debut'] - 900

    def cotes(self):
        """Cotes utiles au monde, a la carte et au robot mobile (m)."""
        xh, yh = self.xh, self.yh
        return {'tremie': (xh / 1000, yh / 1000, 0.30), 'bord_tremie_y': (yh + 300) / 1000,
                'pied_convoyeur': ((xh - 150) / 1000, yh / 1000, 0.16), 'tete_convoyeur': ((xh - 1330) / 1000, yh / 1000, 1.20),
                'gorge': ((xh - 1520) / 1000, yh / 1000, 1.16), 'tiroir': ((xh - 1950) / 1000, (xh - 1250) / 1000,
                                                                        (yh - 200) / 1000, (yh + 200) / 1000, 0.09, 0.58),
                'emprise': ((xh - 2000) / 1000, (xh + 360) / 1000, (yh - 420) / 1000, (yh + 310) / 1000)}

    def tremie(self):
        xh, yh = self.xh, self.yh
        P = []
        h, e = 300, 6
        # caisson inferieur et parois evasees
        P.append((Box(xh - 200, xh + 200, yh - 160, yh + 160, 40, 140), ACIER_FONCE))
        import cadquery as cq
        for (dx, dy, ang, ax) in ((-1, 0, -25, 'y'), (1, 0, 25, 'y'), (0, -1, 25, 'x'), (0, 1, -25, 'x')):
            if ax == 'y':
                plaque = Box(-e / 2, e / 2, -205, 205, 0, 200)
                plaque = plaque.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), ang)
                plaque = plaque.translate(cq.Vector(xh + dx * 245, yh, 120))
            else:
                plaque = Box(-250, 250, -e / 2, e / 2, 0, 200)
                plaque = plaque.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), ang)
                plaque = plaque.translate(cq.Vector(xh, yh + dy * 200, 120))
            P.append((plaque, INOX))
        # cadre superieur, bande de signalisation, pieds
        for (a, b, c, d) in ((xh - 350, xh + 350, yh - 300, yh - 280), (xh - 350, xh + 350, yh + 280, yh + 300),
                             (xh - 350, xh - 330, yh - 300, yh + 300), (xh + 330, xh + 350, yh - 300, yh + 300)):
            P.append((Box(a, b, c, d, h - 25, h), ACIER_FONCE))
        for k in range(7):
            x = xh - 330 + k * 100
            P.append((Box(x, x + 50, yh + 300, yh + 302, h - 60, h - 30), JAUNE if k % 2 == 0 else NOIR))
        for sx in (-1, 1):
            for sy in (-1, 1):
                P.append((Box(xh + sx * 330 - 15, xh + sx * 330 + 15, yh + sy * 280 - 15, yh + sy * 280 + 15, 0, h - 25),
                          ACIER_FONCE))
        return P

    def convoyeur_incline(self):
        """Convoyeur a tasseaux : du fond de la tremie (x = xh - 150) jusqu'a la goulotte du broyeur."""
        import cadquery as cq
        xh, yh = self.xh, self.yh
        x0, z0 = xh - 150, 160
        x1, z1 = xh - 1330, 1200
        L = math.hypot(x1 - x0, z1 - z0)
        ang = math.degrees(math.atan2(z1 - z0, x0 - x1))             # inclinaison (vers -x)

        def incline(forme):
            return forme.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), ang).translate(cq.Vector(x0, yh, z0))
        P = [(incline(Box(-L, 0, -130, 130, -8, 0)), BANDE)]
        for k in range(int(L // 160)):                                  # tasseaux
            P.append((incline(Box(-60 - k * 160, -52 - k * 160, -125, 125, 0, 40)), BANDE))
        for s in (-1, 1):                                               # joues laterales
            P.append((incline(Box(-L, 60, s * 140 - 4, s * 140 + 4, -60, 90)), BLEU))
        P.append((incline(Box(-L - 40, -L + 40, -150, 150, -70, -10)), ACIER_FONCE))
        P.append((Cyl(60, (x1 - 40, yh - 220, z1 - 20), (x1 - 40, yh - 150, z1 - 20)), MOTEUR))   # motoreducteur
        P.append((Cyl(66, (x1 - 40, yh - 250, z1 - 20), (x1 - 40, yh - 220, z1 - 20)), MOTEUR))
        # pieds
        for t in (0.35, 0.8):
            xs, zs = x0 + (x1 - x0) * t, z0 + (z1 - z0) * t
            for s in (-1, 1):
                P.append((Box(xs - 20, xs + 20, yh + s * 150 - 20, yh + s * 150 + 20, 0, zs - 60), ACIER_FONCE))
        return P

    def broyeur(self):
        xh, yh = self.xh, self.yh
        xa, xb = xh - 1950, xh - 1250
        P = []
        # caisson inferieur (tiroir des granules derriere une fenetre)
        caisson = conge(Box(xa, xb, yh - 300, yh + 300, 60, 700), 12, '|Z')
        caisson = caisson.cut(Box(xa + 40, xb - 40, yh - 220, yh + 320, 90, 600))
        P.append((caisson, BLEU))
        P.append((Box(xa, xb, yh - 300, yh + 300, 0, 60), NOIR))
        P.append((Box(xa + 40, xb - 40, yh + 296, yh + 300, 585, 600), ACIER_FONCE))            # poignee du tiroir
        P.append((Box(xa + 250, xb - 250, yh + 300, yh + 325, 620, 645), ACIER_FONCE))
        # chambre de coupe, moteur et carter de courroie
        P.append((conge(Box(xa + 80, xb - 80, yh - 240, yh + 240, 700, 1050), 15), GRIS_CLAIR))
        P.append((Cyl(150, (xa + 350, yh - 240, 880), (xa + 350, yh - 270, 880)), ACIER_FONCE))  # palier du rotor
        P.append((Cyl(170, (xa + 150, yh - 560, 880), (xa + 560, yh - 560, 880)), MOTEUR))       # moteur
        for k in range(9):
            x = xa + 170 + k * 42
            P.append((Cyl(182, (x, yh - 560, 880), (x + 12, yh - 560, 880)), MOTEUR))
        P.append((Box(xa + 100, xa + 600, yh - 400, yh - 300, 640, 1120), BLEU))                # carter de courroie
        P.append((Box(xa + 200, xa + 500, yh - 700, yh - 420, 0, 700), BLEU_FONCE))              # support du moteur
        # goulotte d'alimentation insonorisee, ouverte vers le convoyeur
        hotte = conge(Box(xa + 150, xb - 30, yh - 230, yh + 230, 1050, 1400), 10, '|X')
        hotte = hotte.cut(Box(xa + 170, xb + 10, yh - 210, yh + 210, 1100, 1380))
        P.append((hotte, GRIS_CLAIR))
        P.append((Box(xa + 150, xb - 30, yh - 230, yh + 230, 1400, 1420), ACIER_FONCE))
        # armoire de commande et arret d'urgence
        P.append((Box(xa - 200, xa, yh - 150, yh + 150, 600, 1100), GRIS_CLAIR))
        P.append((Box(xa - 202, xa - 200, yh - 110, yh + 110, 900, 1060), (0.15, 0.40, 0.65)))
        P.append((Cyl(22, (xa - 200, yh + 100, 700), (xa - 215, yh + 100, 700)), ROUGE))
        P.append((Cyl(30, (xa - 200, yh + 100, 700), (xa - 206, yh + 100, 700)), JAUNE))
        # aspiration des granules vers le chargeur de la presse
        r, xp, yp = 28, xa + 120, yh - 200
        zt = 2700
        P.append((Cyl(r, (xp, yp, 500), (xp, yp, zt)), NOIR))
        P.append((Cyl(r, (xp, yp, zt), (xp, self.yc_presse, zt)), NOIR))
        P.append((Cyl(r, (xp, self.yc_presse, zt), (-750, self.yc_presse, zt)), NOIR))
        P.append((Cyl(r, (-750, self.yc_presse, zt), (-750, self.yc_presse, 2540)), NOIR))
        for (x, y) in ((xp, yp), (xp, self.yc_presse), (-750, self.yc_presse)):
            P.append((Cyl(r + 8, (x, y, zt - 40), (x, y, zt + 40)) if (x, y) != (xp, yp) else
                      Cyl(r + 8, (x, y, 480), (x, y, 520)), ACIER))
        P.append((Box(xp - 60, xp + 60, yp - 60, yp + 60, 690, 760), ACIER_FONCE))             # ventilateur d'aspiration
        return P

    def fixe(self):
        return self.tremie() + self.convoyeur_incline() + self.broyeur()


# ================================================================== convoyeur
def convoyeur(p):
    x, w, zt = 1000 * p['x_ligne'], 1000 * p['largeur_tapis'], 1000 * p['z_tapis']
    y0, y1 = 1000 * p['y_debut'], 1000 * p['y_fin']
    xg, xd = x - w / 2, x + w / 2
    P = []
    # longerons : profile alu 40 x 100 avec rainures en T
    for xa, sens in ((xg - 40, -1), (xd, 1)):
        prof = Box(xa, xa + 40, y0 - 20, y1 + 20, zt - 100, zt + 5)
        for zr in (zt - 75, zt - 30):
            xr = xa if sens < 0 else xa + 34
            prof = prof.cut(Box(xr - 1, xr + 7, y0 - 30, y1 + 30, zr - 4, zr + 4))
        P.append((prof, ALU))
    # bande : retour sous le chassis et enroulement autour des tambours
    P.append((Box(xg + 5, xd - 5, y0, y1, zt - 85, zt - 80), BANDE))
    for y in (y0, y1):
        tambour = Cyl(42, (xg + 5, y, zt - 42), (xd - 5, y, zt - 42))
        P.append((tambour, BANDE))
        P.append((Cyl(15, (xg - 60, y, zt - 42), (xd + 60, y, zt - 42)), ACIER))            # arbre
        for xs in (xg - 70, xd + 40):                                                      # paliers
            P.append((conge(Box(xs, xs + 30, y - 45, y + 45, zt - 90, zt + 5), 6), GRIS_PLATEAU))
    # rouleaux de retour
    nb = int((y1 - y0) / 900)
    for k in range(1, nb + 1):
        y = y0 + k * (y1 - y0) / (nb + 1)
        P.append((Cyl(20, (xg, y, zt - 108), (xd, y, zt - 108)), ACIER))
    # guides lateraux : profil alu + bande de glissement blanche, sur equerres
    for xs in (x - 125, x + 115):
        P.append((Box(xs, xs + 10, y0 + 150, y1 - 50, zt + 12, zt + 35), ALU))
        P.append((Box(xs + (10 if xs < x else -2), xs + (12 if xs < x else 0), y0 + 150, y1 - 50, zt + 14, zt + 33), BLANC))
    for y in [y0 + 250 + 800 * k for k in range(int((y1 - y0 - 300) / 800) + 1)]:
        for s in (-1, 1):
            xs = x + s * 145
            P.append((Box(xs - 4, xs + 4, y - 12, y + 12, zt - 20, zt + 35), ALU))
            P.append((Box(min(xs, x + s * 120), max(xs, x + s * 120), y - 12, y + 12, zt + 28, zt + 33), ALU))
    # pieds 40 x 40, traverses, verins de reglage
    pieds = [y0 + 250, -1250, 250, y1 - 250]
    for y in pieds:
        for xp in (xg - 20, xd + 20):
            P.append((Box(xp - 20, xp + 20, y - 20, y + 20, 70, zt - 100), ALU))
            P.append((Cyl(8, (xp, y, 20), (xp, y, 70)), ACIER))
            P.append((Cyl(35, (xp, y, 0), (xp, y, 20)), NOIR))
            P.append((Cyl(14, (xp, y, 55), (xp, y, 68)), ACIER_FONCE))                    # ecrou
        P.append((Box(xg - 20, xd + 20, y - 15, y + 15, 160, 190), ALU))
    for ya, yb in zip(pieds[:-1], pieds[1:]):                                              # lisses basses
        for xp in (xg - 20, xd + 20):
            P.append((Box(xp - 15, xp + 15, ya, yb, 160, 190), ALU))
    # motoreducteur en tete (y1), cote +x
    ym = y1 - 42
    P.append((conge(Box(xd + 45, xd + 175, ym - 70, ym + 70, zt - 140, zt + 40), 12), MOTEUR))
    P.append((Cyl(70, (xd + 175, ym, zt - 42), (xd + 430, ym, zt - 42)), MOTEUR))
    for k in range(10):
        xa = xd + 200 + k * 20
        P.append((Cyl(78, (xa, ym, zt - 42), (xa + 8, ym, zt - 42)), MOTEUR))
    P.append((Cyl(60, (xd + 430, ym, zt - 42), (xd + 470, ym, zt - 42)), NOIR))           # capot ventilateur
    P.append((Box(xd + 260, xd + 360, ym - 50, ym + 50, zt + 28, zt + 90), MOTEUR))         # boite a bornes
    # arret d'urgence a cable le long du tapis, cote +x
    P.append((Cyl(3, (xd + 70, y0 + 300, zt + 60), (xd + 70, y1 - 300, zt + 60)), JAUNE))
    for y in (y0 + 300, y1 - 300):
        P.append((Box(xd + 45, xd + 115, y - 50, y + 50, zt - 20, zt + 90), JAUNE))
        P.append((Cyl(18, (xd + 115, y, zt + 50), (xd + 125, y, zt + 50)), ROUGE))
    return P


# ================================================================== export
def exporter(chemin, parties, tol=0.6):
    maillage = []
    for forme, couleur in parties:
        v, f = tessellate(forme, tol, 0.3)
        if len(f):
            v, f, n = lisser(v, f)
            maillage.append((v, f, n, couleur))
    # une geometrie par couleur : moins d'objets a afficher
    import numpy as np
    regroupe = {}
    for v, f, n, c in maillage:
        regroupe.setdefault(c, []).append((v, f, n))
    final = []
    for c, morceaux in regroupe.items():
        vs, fs, ns, k = [], [], [], 0
        for v, f, n in morceaux:
            vs.append(v), fs.append(f + k), ns.append(n)
            k += len(v)
        final.append((np.vstack(vs), np.vstack(fs), np.vstack(ns), c))
    os.makedirs(os.path.dirname(chemin), exist_ok=True)
    ecrire_dae(chemin, final)
    print(f'{chemin} : {sum(len(f) for _, f, _, _ in final)} triangles')


def main():
    with open(sys.argv[1]) as fh:
        p = yaml.safe_load(fh)['convoyeur_node']['ros__parameters']
    dossier = sys.argv[2]
    presse = Presse(p)
    exporter(os.path.join(dossier, 'presse_injection', 'meshes', 'presse_bati.dae'), presse.fixe())
    exporter(os.path.join(dossier, 'presse_injection', 'meshes', 'presse_plateau_mobile.dae'), presse.mobile())
    exporter(os.path.join(dossier, 'convoyeur_cao', 'meshes', 'convoyeur.dae'), convoyeur(p))
    if 'broyeur' in p:                                                          # J13
        exporter(os.path.join(dossier, 'broyeur', 'meshes', 'broyeur.dae'), Broyeur(p).fixe())
    for nom in ('presse_injection', 'convoyeur_cao', 'broyeur'):
        with open(os.path.join(dossier, nom, 'model.config'), 'w') as fh:
            fh.write(f'<?xml version="1.0"?>\n<model><name>{nom}</name><version>1.0</version>'
                     f'<sdf version="1.6">model.sdf</sdf><description>Maillages du monde cellule_rx90 (J12)'
                     f'</description></model>\n')
        with open(os.path.join(dossier, nom, 'model.sdf'), 'w') as fh:
            fh.write(f'<?xml version="1.0"?>\n<sdf version="1.6"><model name="{nom}"><static>true</static>'
                     f'<link name="lien"/></model></sdf>\n')


if __name__ == '__main__':
    main()

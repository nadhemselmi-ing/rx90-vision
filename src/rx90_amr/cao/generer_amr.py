#!/usr/bin/env python3
"""J13 : CAO du robot mobile (AMR) qui evacue les rebuts vers le broyeur (CadQuery -> COLLADA).

    python3 generer_amr.py ../meshes

Robot differentiel de type AMR industriel :
  - chassis gris clair, jupe pare-chocs noire, bandeau lumineux d'etat, arret d'urgence ;
  - lidar 2D a l'avant, dans un bandeau noir (fenetre du capteur) ;
  - deux roues motrices au centre, quatre roulettes folles aux coins ;
  - benne basculante rouge (les rebuts) articulee a l'arriere : elle bascule vers l'arriere pour vider
    les pieces dans la tremie du broyeur.

Repere du robot (REP 105) : x vers l'avant, z vers le haut, origine au sol entre les roues motrices.
Chaque maillage est exprime dans le repere de son lien (voir urdf/amr.urdf.xacro) :
  amr_chassis.dae   lien amr_base_link (origine = base_footprint)
  amr_roue.dae      lien de roue (axe de rotation = y du lien)
  amr_benne.dae     lien amr_benne (origine = axe de basculement, arete arriere du fond)
Unites de la CAO : mm ; export en metres.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'rx90_cellule', 'cao'))
from cao_commun import Box, Cyl, conge  # noqa: E402

sys.path.insert(0, os.path.join(HERE, '..', '..', 'rx90_cellule', 'cao'))
from generer_equipements import exporter  # noqa: E402

GRIS = (0.80, 0.81, 0.80)        # RAL 7035
GRIS_FONCE = (0.22, 0.23, 0.25)
NOIR = (0.06, 0.06, 0.07)
CAOUTCHOUC = (0.10, 0.10, 0.11)
JAUNE = (0.95, 0.76, 0.05)
ROUGE = (0.78, 0.10, 0.07)
ROUGE_BENNE = (0.72, 0.12, 0.08)
ACIER = (0.62, 0.64, 0.67)
CYAN = (0.10, 0.80, 0.70)
BLANC = (0.93, 0.93, 0.92)

# Cotes principales (mm), reprises par l'URDF
L, W = 640, 460                  # longueur, largeur du chassis
Z0, Z1 = 40, 300                 # dessous et dessus du chassis
R_ROUE, E_ROUE, Y_ROUE = 75, 40, 195
PIVOT = (-300, 0, 320)           # axe de basculement de la benne (arete arriere du fond)
X_LIDAR, Z_LIDAR = 300, 180


def chassis():
    P = []
    corps = conge(Box(-L / 2, L / 2, -W / 2, W / 2, Z0 + 60, Z1), 40, '|Z')
    corps = conge(corps, 10, '>Z')
    # passages de roues
    for s in (-1, 1):
        y0, y1 = sorted((s * (Y_ROUE - E_ROUE / 2 - 12), s * W))
        corps = corps.cut(Box(-R_ROUE - 15, R_ROUE + 15, y0, y1, 0, 2 * R_ROUE + 12))
    # fenetre du lidar a l'avant
    corps = corps.cut(Box(L / 2 - 50, L / 2 + 10, -170, 170, Z_LIDAR - 45, Z_LIDAR + 45))
    P.append((corps, GRIS))
    # jupe pare-chocs noire (avec les passages de roues)
    jupe = conge(Box(-L / 2 - 6, L / 2 + 6, -W / 2 - 6, W / 2 + 6, Z0, Z0 + 62), 44, '|Z')
    jupe = jupe.cut(conge(Box(-L / 2 + 10, L / 2 - 10, -W / 2 + 10, W / 2 - 10, Z0 - 1, Z0 + 63), 30, '|Z'))
    for s in (-1, 1):
        y0, y1 = sorted((s * (Y_ROUE - E_ROUE / 2 - 12), s * (W / 2 + 20)))
        jupe = jupe.cut(Box(-R_ROUE - 15, R_ROUE + 15, y0, y1, Z0 - 1, Z0 + 63))
    P.append((jupe, CAOUTCHOUC))
    P.append((Box(-L / 2 + 15, L / 2 - 15, -W / 2 + 15, W / 2 - 15, Z0, Z0 + 4), NOIR))       # fond
    # bandeau noir de la fenetre du lidar et lidar
    P.append((Box(L / 2 - 46, L / 2 - 40, -168, 168, Z_LIDAR - 44, Z_LIDAR + 44), NOIR))
    P.append((Cyl(42, (X_LIDAR, 0, Z_LIDAR - 38), (X_LIDAR, 0, Z_LIDAR + 12)), GRIS_FONCE))
    P.append((Cyl(38, (X_LIDAR, 0, Z_LIDAR + 12), (X_LIDAR, 0, Z_LIDAR + 30)), (0.05, 0.12, 0.20)))
    P.append((Cyl(42, (X_LIDAR, 0, Z_LIDAR + 30), (X_LIDAR, 0, Z_LIDAR + 40)), GRIS_FONCE))
    # bandeau lumineux d'etat (cote et avant)
    for s in (-1, 1):
        P.append((Box(-L / 2 + 60, L / 2 - 60, s * W / 2 - 2, s * W / 2 + 2, Z1 - 40, Z1 - 28), CYAN))
    P.append((Box(L / 2 - 2, L / 2 + 2, -180, 180, Z1 - 40, Z1 - 28), CYAN))
    P.append((Box(-L / 2 - 2, -L / 2 + 2, -180, 180, Z1 - 40, Z1 - 28), (0.85, 0.15, 0.10)))   # feux arriere
    # roulettes folles aux coins
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = sx * 250, sy * 170
            P.append((Cyl(22, (x, y, Z0 + 4), (x, y, Z0 - 6)), ACIER))
            P.append((Box(x - 18, x + 18, y - 14, y + 14, 12, Z0 - 6), ACIER))
            P.append((Cyl(22, (x, y - 10, 25), (x, y + 10, 25)), NOIR))
    # cadre et charnieres de la benne, arret d'urgence, plaques
    P.append((Box(-L / 2 + 20, L / 2 - 70, -W / 2 + 30, -W / 2 + 50, Z1, Z1 + 12), GRIS_FONCE))
    P.append((Box(-L / 2 + 20, L / 2 - 70, W / 2 - 50, W / 2 - 30, Z1, Z1 + 12), GRIS_FONCE))
    for y in (-150, 150):
        P.append((Cyl(14, (PIVOT[0], y - 25, PIVOT[2]), (PIVOT[0], y + 25, PIVOT[2])), ACIER))
        P.append((Box(PIVOT[0] - 12, PIVOT[0] + 30, y - 22, y + 22, Z1, PIVOT[2]), GRIS_FONCE))
    xa, ya = L / 2 - 45, W / 2 - 45
    P.append((Box(xa - 28, xa + 28, ya - 28, ya + 28, Z1, Z1 + 25), JAUNE))
    P.append((Cyl(14, (xa, ya, Z1 + 25), (xa, ya, Z1 + 40)), NOIR))
    P.append((Cyl(24, (xa, ya, Z1 + 40), (xa, ya, Z1 + 58)), ROUGE))
    xa = L / 2 - 45
    P.append((Box(xa - 28, xa + 28, -ya - 28, -ya + 28, Z1, Z1 + 8), GRIS_FONCE))               # ecran d'etat
    P.append((Box(xa - 22, xa + 22, -ya - 22, -ya + 22, Z1 + 8, Z1 + 10), (0.12, 0.42, 0.70)))
    return P


def roue():
    P = [(Cyl(R_ROUE, (0, -E_ROUE / 2, 0), (0, E_ROUE / 2, 0)), CAOUTCHOUC),
         (Cyl(48, (0, -E_ROUE / 2 - 1, 0), (0, E_ROUE / 2 + 1, 0)), ACIER),
         (Cyl(18, (0, -E_ROUE / 2 - 3, 0), (0, E_ROUE / 2 + 3, 0)), GRIS_FONCE)]
    for k in range(5):                                                       # ecrous : on voit la roue tourner
        import math
        a = 2 * math.pi * k / 5
        x, z = 32 * math.cos(a), 32 * math.sin(a)
        P.append((Cyl(5, (x, -E_ROUE / 2 - 3, z), (x, E_ROUE / 2 + 3, z)), NOIR))
    return P


# Benne : fond de 520 x 400, hauteur 150 ; la paroi arriere est basse et inclinee (bec de deversement).
BX0, BX1, BY, BH, E = 0, 520, 200, 150, 6      # dans le repere du lien amr_benne (origine au pivot)


def benne():
    P = []
    fond = Box(BX0, BX1, -BY, BY, 0, E)
    av = Box(BX1 - E, BX1, -BY, BY, 0, BH)
    cotes = [Box(BX0, BX1, s * BY - (E if s > 0 else 0), s * BY + (0 if s > 0 else E), 0, BH) for s in (-1, 1)]
    # bec arriere : plaque inclinee vers l'exterieur, plus basse que les autres parois
    import cadquery as cq
    bec = Box(-E, 0, -BY, BY, 0, 95).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), -30)
    for f in [fond, av, bec] + cotes:
        P.append((f, ROUGE_BENNE))
    # renforts et rebord
    for x in (130, 260, 390):
        P.append((Box(x - 8, x + 8, BY, BY + 6, 10, BH - 10), (0.60, 0.10, 0.07)))
        P.append((Box(x - 8, x + 8, -BY - 6, -BY, 10, BH - 10), (0.60, 0.10, 0.07)))
    P.append((Box(BX0 + 20, BX1, -BY - 8, -BY, BH - 12, BH), (0.60, 0.10, 0.07)))
    P.append((Box(BX0 + 20, BX1, BY, BY + 8, BH - 12, BH), (0.60, 0.10, 0.07)))
    P.append((Box(BX1, BX1 + 8, -BY - 8, BY + 8, BH - 12, BH), (0.60, 0.10, 0.07)))
    # plaque "REBUTS" (blanche) a l'avant
    P.append((Box(BX1 + 8, BX1 + 10, -120, 120, 40, 105), BLANC))
    P.append((Box(BX1 + 10, BX1 + 11, -100, 100, 62, 82), (0.75, 0.10, 0.08)))
    # charnieres
    for y in (-150, 150):
        P.append((Box(-12, 40, y - 35, y - 25, -8, 30), GRIS_FONCE))
        P.append((Box(-12, 40, y + 25, y + 35, -8, 30), GRIS_FONCE))
    return P


def main():
    dossier = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, '..', 'meshes')
    exporter(os.path.join(dossier, 'amr_chassis.dae'), chassis(), tol=0.4)
    exporter(os.path.join(dossier, 'amr_roue.dae'), roue(), tol=0.3)
    exporter(os.path.join(dossier, 'amr_benne.dae'), benne(), tol=0.4)


if __name__ == '__main__':
    main()

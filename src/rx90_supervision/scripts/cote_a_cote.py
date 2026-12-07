#!/usr/bin/env python3
"""J11 : ouvre le tableau de bord et place les fenetres cote a cote, Gazebo a gauche, le tableau de bord a droite.

Lance par tri.launch.py. Etapes :
  1. attendre que le tableau de bord reponde (http://localhost:8080) ;
  2. l'ouvrir dans une NOUVELLE fenetre du navigateur (Firefox, sinon Chrome/Chromium, sinon xdg-open) ;
  3. attendre les fenetres 'Gazebo' et 'Tableau de bord RX90', puis les placer avec wmctrl,
     chacune sur une moitie de la zone utile de l'ecran (sans le dock ni la barre du haut).

Placer les fenetres d'un autre programme n'est possible que sous X11 et demande wmctrl :
    sudo apt install wmctrl
Sans wmctrl (ou sous Wayland), la page s'ouvre quand meme : Super + fleche gauche / droite pour les ranger.
"""
import os
import re
import shutil
import subprocess
import sys
import time
import urllib.request

ADRESSE = sys.argv[1] if len(sys.argv) > 1 else 'http://localhost:8080'
TITRE_PAGE = 'Tableau de bord RX90'           # <title> de web/index.html
TITRE_GAZEBO = 'Gazebo'
SILENCE = {'stdout': subprocess.DEVNULL, 'stderr': subprocess.DEVNULL}


def dire(texte):
    print(f'[cote_a_cote] {texte}', flush=True)


def attendre(condition, duree, pas=0.5):
    fin = time.time() + duree
    while time.time() < fin:
        resultat = condition()
        if resultat:
            return resultat
        time.sleep(pas)
    return None


def page_prete():
    try:
        with urllib.request.urlopen(ADRESSE, timeout=1) as r:
            return r.status == 200
    except Exception:
        return False


def ouvrir_navigateur():
    # start_new_session : le navigateur reste ouvert quand on arrete la simulation (Ctrl + C)
    for nav in ('firefox', 'google-chrome', 'chromium', 'chromium-browser'):
        if shutil.which(nav):
            subprocess.Popen([nav, '--new-window', ADRESSE], start_new_session=True, **SILENCE)
            return nav
    subprocess.Popen(['xdg-open', ADRESSE], start_new_session=True, **SILENCE)
    return 'xdg-open'


def wmctrl(*args):
    return subprocess.run(['wmctrl', *args], capture_output=True, text=True, timeout=5).stdout


def fenetres():
    """{titre: identifiant} des fenetres ouvertes."""
    resultat = {}
    for ligne in wmctrl('-l').splitlines():
        champs = ligne.split(None, 3)              # id, bureau, machine, titre
        if len(champs) == 4:
            resultat.setdefault(champs[3], champs[0])
    return resultat


def zone_utile():
    """x, y, largeur, hauteur de la zone utile du bureau actif (ligne 'WA:' de wmctrl -d)."""
    for ligne in wmctrl('-d').splitlines():
        if ' * ' in ligne:
            m = re.search(r'WA: (-?\d+),(-?\d+) (\d+)x(\d+)', ligne)
            if m:
                return tuple(int(v) for v in m.groups())
    return None


def placer(ident, x, y, l, h):
    # wmctrl -b n'accepte que deux proprietes a la fois
    wmctrl('-i', '-r', ident, '-b', 'remove,maximized_vert,maximized_horz')
    wmctrl('-i', '-r', ident, '-b', 'remove,fullscreen')
    time.sleep(0.3)
    wmctrl('-i', '-r', ident, '-e', f'0,{x},{y},{l},{h}')


def main():
    if not attendre(page_prete, 90):
        dire(f'le tableau de bord ne repond pas sur {ADRESSE} : rien a ouvrir')
        return
    dire(f'ouverture de {ADRESSE} ({ouvrir_navigateur()})')

    if os.environ.get('XDG_SESSION_TYPE', 'x11') != 'x11':
        dire('session Wayland : range les fenetres avec Super + fleche gauche (Gazebo) et Super + fleche droite')
        return
    if not shutil.which('wmctrl'):
        dire('pour placer les fenetres automatiquement : sudo apt install wmctrl '
             '(en attendant : Super + fleche gauche sur Gazebo, Super + fleche droite sur le navigateur)')
        return

    def les_deux():
        f = fenetres()
        gazebo = f.get(TITRE_GAZEBO)
        page = next((i for t, i in f.items() if TITRE_PAGE in t), None)
        return (gazebo, page) if gazebo and page else None

    trouvees = attendre(les_deux, 90)
    zone = zone_utile()
    if not trouvees or not zone:
        dire('fenetres de Gazebo ou du tableau de bord introuvables : Super + fleche gauche / droite')
        return
    time.sleep(1.0)                                # laisser les fenetres finir de s'afficher
    gazebo, page = trouvees
    x, y, l, h = zone
    moitie = l // 2
    placer(gazebo, x, y, moitie, h)
    placer(page, x + moitie, y, l - moitie, h)
    wmctrl('-i', '-a', page)
    wmctrl('-i', '-a', gazebo)
    dire('Gazebo a gauche, tableau de bord a droite')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass

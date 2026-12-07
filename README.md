# RX90-Vision

**Tri automatique de pièces défectueuses sur une ligne de production, par un bras Stäubli RX90 guidé par une caméra fixe.**
Simulation sous ROS 2 Humble et Gazebo 11.

Mini-projet « Systèmes Robotisés », 3ᵉ année Ingénieur Mécatronique, École Nationale d'Ingénieurs de Carthage (ENICarthage), 2026.

![La ligne de production dans Gazebo](docs/images/ligne.jpg)

Une presse à injecter moule des pièces et les dépose sur un tapis roulant. Une caméra fixe, placée 1,60 m en amont du robot, juge chaque pièce. Le RX90 retire ensuite les pièces défectueuses **sur le tapis en mouvement** et les dépose dans un bac de rebuts. Chaque mouvement du robot est calculé avec le modèle géométrique du cours : tableau de Denavit-Hartenberg modifié, MGD et MGI analytique.

Quand le bac est plein, un **robot mobile** (Nav2 + lidar) vient le vider et porte les rebuts au **broyeur** : les granulés repartent vers la presse.

## Fonctionnalités

| | |
|---|---|
| **Modèle du robot** | Tableau DHM (Khalil-Kleinfinger), URDF/Xacro généré à partir du tableau, maillages CAO de chaque corps (CadQuery) |
| **Cinématique** | MGD par produit des matrices DHM ; MGI analytique (méthode de Paul, découplage du poignet rotule), jusqu'à 8 solutions ; gestion des butées et de la singularité du poignet |
| **Commande** | `ros2_control` dans Gazebo (`JointTrajectoryController`), trajectoires datées et synchronisées avec le tapis |
| **Ligne de production** | Presse à injecter en CAO, avec ouverture du moule et éjection animées ; tapis de 4,30 m à 0,20 m/s ; tunnel d'inspection ; stockage (modèles AWS RoboMaker) |
| **Vision** | OpenCV : segmentation HSV, passage pixel → mm par le modèle sténopé, 5 classes (conforme, sans trou, ébréchée, brûlure, hors cote), suivi d'image en image et vote |
| **Tri** | Prédiction de la position de la pièce sur le tapis, trajectoire de prise qui suit le tapis (MGI tous les 50 ms), ventouse simulée |
| **Robot mobile** | AMR différentiel en CAO avec lidar 2D et benne basculante ; Nav2 : carte générée avec le monde, AMCL, NavFn (A\*), Regulated Pure Pursuit ; missions bac → broyeur → borne |
| **Recyclage** | Bac basculant, broyeur avec trémie basse et convoyeur à tasseaux, niveau des granulés animé |
| **Supervision** | Tableau de bord web servi par un nœud ROS 2, ouvert automatiquement à côté de Gazebo |

## Tableau de bord

| Onglet Caméra : où est la caméra, comment elle juge | Onglet Robot : MGI, vérification MGD, trajectoires |
|---|---|
| ![Onglet Caméra](docs/images/tableau_camera.jpg) | ![Onglet Robot](docs/images/tableau_robot.jpg) |

| Onglet Robot mobile : carte de Nav2, lidar, recyclage | Le robot mobile vide sa benne dans le broyeur |
|---|---|
| ![Onglet Robot mobile](docs/images/tableau_mobile.jpg) | ![Robot mobile au broyeur](docs/images/robot_mobile.jpg) |

- **Onglet Caméra** : la ligne filmée en direct dans Gazebo. La caméra d'inspection, son champ et la distance jusqu'au robot sont dessinés par projection (`P = K [R | t]`). L'onglet montre aussi l'image annotée par la vision et les 5 étapes du jugement d'une pièce.
- **Onglet Robot** : les 8 solutions du MGI de chaque prise (la solution retenue est surlignée). On y voit la vérification MGD(MGI(p)) = p, la comparaison en direct de notre MGD avec la position de l'outil donnée par Gazebo, et les courbes q1 à q6.
- **Onglet Robot mobile** : la carte de Nav2 avec le robot localisé par AMCL, sa position vraie dans Gazebo, les points du lidar et le chemin calculé ; l'étape de la mission ; les pièces broyées et la matière récupérée.

## Résultats

| Test | Résultat |
|---|---|
| URDF comparé au produit des matrices DHM (200 configurations) | écart maximal 2,2 × 10⁻¹⁶ |
| MGI → MGD (300 configurations, toutes les solutions) | écart maximal 1,5 × 10⁻¹⁴ |
| Localisation des pièces par la vision | 1,0 à 1,4 mm en moyenne |
| Classification des pièces vues | 100 % (séries de 19 à 78 pièces) |
| Tri à 0,20 m/s (banc d'essai) | 14 défauts retirés sur 14, aucune pièce conforme retirée |
| MGD des angles mesurés comparé à la TF de Gazebo | écart inférieur à 0,01 mm |

| Vision : image annotée | Une prise sur le tapis en mouvement |
|---|---|
| ![Vision](docs/images/vision.jpg) | ![Tri](docs/images/tri.jpg) |

## Architecture

```
Gazebo (monde, presse, tapis, caméras, RX90 + gazebo_ros2_control)
   │ /camera_inspection/image_raw                 ▲ services spawn / set_entity_state
   ▼                                              │
vision_node ──/vision/detections──► superviseur_node ──/arm_controller/joint_trajectory──► arm_controller
   │                                    │  /ventouse/commande ──► convoyeur_node (presse, tapis, ventouse)
   ▼                                    ▼
evaluation_vision ──────────────► tableau_de_bord ──HTTP (SSE, MJPEG)──► navigateur
                                        ▲
convoyeur_node ──/convoyeur/etat (bac)──► mission_amr ──navigate_to_pose──► Nav2 ──/amr/cmd_vel──► AMR (Gazebo)
                                          │ /amr/etat            map_server, AMCL ◄── /amr/scan (lidar)
```

| Paquet | Contenu |
|---|---|
| `rx90_description` | URDF/Xacro issu du tableau DHM, maillages CAO, `ros2_control`, launch RViz et Gazebo |
| `rx90_kinematics` | Nœuds MGD (`fk_node`) et MGI (`ik_node`) |
| `rx90_cellule` | Monde de la ligne (généré à partir de `config/cellule.yaml`), CAO de la presse et du convoyeur, nœud du tapis et de la presse |
| `rx90_vision` | Contrôle qualité OpenCV (`vision_node`) et évaluation par rapport à la vérité terrain |
| `rx90_amr` | Robot mobile : URDF et CAO, paramètres Nav2, mission de recyclage (`mission_amr.py`) |
| `rx90_supervision` | Superviseur du tri, tableau de bord web, launch de toute la ligne |

## Installation

Ubuntu 22.04, ROS 2 Humble et Gazebo 11 (Classic) :

```bash
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-controllers ros-humble-xacro ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher-gui ros-humble-navigation2 ros-humble-nav2-bringup \
  python3-opencv python3-yaml wmctrl

mkdir -p ~/rx90_ws && cd ~/rx90_ws
git clone https://github.com/nadhemselmi-ing/rx90-vision.git .
colcon build --symlink-install
source install/setup.bash
```

`wmctrl` est facultatif : il sert à placer automatiquement Gazebo et le tableau de bord côte à côte (session X11).

## Lancement

Toute la ligne (Gazebo, robot, presse, tapis, vision, superviseur, robot mobile et tableau de bord) :

```bash
ros2 launch rx90_supervision tri.launch.py
```

Le tableau de bord s'ouvre seul dans le navigateur, à droite de Gazebo : http://localhost:8080

| Option | Effet |
|---|---|
| `rviz:=true` | ouvre aussi RViz |
| `navigateur:=false` | n'ouvre pas le navigateur |
| `tableau_de_bord:=false` | sans tableau de bord |
| `amr:=false` | sans robot mobile |
| `seuil_bac:=3` | le robot mobile part dès 3 pièces dans le bac (5 par défaut) |

Autres lancements utiles :

```bash
ros2 launch rx90_cellule cellule.launch.py           # la ligne seule, sans tri
ros2 launch rx90_description gazebo.launch.py        # le robot seul dans Gazebo
```

Bilan du tri pendant la simulation :

```bash
ros2 topic echo /convoyeur/etat --once --full-length
```

Avant de relancer, arrêter toute simulation en cours (un ancien `gzserver` empêche le robot d'apparaître) :

```bash
pkill -9 gzserver; pkill -9 gzclient
```

## Paramètres

Toutes les cotes de la ligne sont dans `src/rx90_cellule/config/cellule.yaml` : vitesse du tapis, cadence, proportion de défauts, position de la caméra et du bac. Le monde Gazebo est généré à partir de ce fichier :

```bash
cd src/rx90_cellule/cao
python3 generer_monde.py ../config/cellule.yaml ../worlds/cellule_rx90.world ../cartes/cellule_rx90
```

Le troisième argument écrit aussi la carte de navigation du robot mobile, tirée des mêmes cotes.

Les maillages CAO se régénèrent avec CadQuery (`pip install cadquery trimesh`) :

```bash
python3 generer_equipements.py ../config/cellule.yaml ../models          # presse, convoyeur et broyeur
cd ../../rx90_description/cao && python3 rx90_meshes.py ../meshes       # bras RX90
cd ../../rx90_amr/cao && python3 generer_amr.py ../meshes                 # robot mobile
```

## Crédits

- Modèles de stockage (rayonnages, palettes, transpalette) : [AWS RoboMaker Small Warehouse World](https://github.com/aws-robotics/aws-robomaker-small-warehouse-world), licence MIT-0.
- Police du tableau de bord : Barlow, licence SIL Open Font License.

**Auteur** : Nadhem Selmi, ENICarthage.

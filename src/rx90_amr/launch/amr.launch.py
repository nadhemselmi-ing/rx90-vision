"""J13 : robot mobile de la ligne RX90 (a lancer quand Gazebo tourne deja avec le monde de la ligne).

- fait apparaitre l'AMR a sa borne de recharge (base_amr de cellule.yaml) ;
- Nav2 : map_server (carte generee avec le monde), AMCL (lidar), planificateur, suivi de trajectoire,
  recuperations, bt_navigator, et le gestionnaire de cycle de vie qui les demarre ;
- mission_amr.py : vide le bac des rebuts dans le broyeur quand il contient 'seuil_bac' pieces.
"""
import os
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    amr = get_package_share_directory('rx90_amr')
    cellule = get_package_share_directory('rx90_cellule')
    parametres_cellule = os.path.join(cellule, 'config', 'cellule.yaml')
    with open(parametres_cellule) as fh:
        p = yaml.safe_load(fh)['convoyeur_node']['ros__parameters']
    x, y, lacet = p['base_amr']

    # parametres Nav2 : carte et pose de depart completees ici
    with open(os.path.join(amr, 'config', 'nav2.yaml')) as fh:
        nav2 = yaml.safe_load(fh)
    nav2['map_server']['ros__parameters']['yaml_filename'] = os.path.join(cellule, 'cartes', 'cellule_rx90.yaml')
    nav2['amcl']['ros__parameters']['initial_pose'] = {'x': float(x), 'y': float(y), 'z': 0.0, 'yaw': float(lacet)}
    fichier_nav2 = os.path.join(tempfile.gettempdir(), 'rx90_amr_nav2.yaml')
    with open(fichier_nav2, 'w') as fh:
        yaml.safe_dump(nav2, fh)

    description = xacro.process_file(os.path.join(amr, 'urdf', 'amr.urdf.xacro')).toxml()
    sim = {'use_sim_time': True}

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', namespace='amr',
               parameters=[{'robot_description': description}, sim], output='log')
    apparition = Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                      arguments=['-topic', '/amr/robot_description', '-entity', 'amr',
                                 '-x', str(x), '-y', str(y), '-z', '0.01', '-Y', str(lacet)])
    # le monde de la simulation et la carte ont la meme origine
    carte_monde = Node(package='tf2_ros', executable='static_transform_publisher', output='log',
                       arguments=['--frame-id', 'map', '--child-frame-id', 'world'])

    def nav(paquet, executable, nom, remap=()):
        return Node(package=paquet, executable=executable, name=nom, output='log',
                    parameters=[fichier_nav2], remappings=list(remap))
    navigation = [
        nav('nav2_map_server', 'map_server', 'map_server'),
        nav('nav2_amcl', 'amcl', 'amcl'),
        nav('nav2_controller', 'controller_server', 'controller_server', [('cmd_vel', '/amr/cmd_vel')]),
        nav('nav2_planner', 'planner_server', 'planner_server'),
        nav('nav2_behaviors', 'behavior_server', 'behavior_server', [('cmd_vel', '/amr/cmd_vel')]),
        nav('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
        nav('nav2_lifecycle_manager', 'lifecycle_manager', 'lifecycle_manager_navigation'),
    ]
    mission = Node(package='rx90_amr', executable='mission_amr.py', output='screen',
                   parameters=[{'cellule': parametres_cellule, 'seuil_bac': LaunchConfiguration('seuil_bac')}, sim])

    return LaunchDescription([
        DeclareLaunchArgument('seuil_bac', default_value='5',
                              description='Nombre de pieces dans le bac qui declenche une evacuation'),
        rsp, apparition, carte_monde,
        # Nav2 demarre quand le robot est apparu (le lidar et l'odometrie existent)
        TimerAction(period=8.0, actions=navigation),
        TimerAction(period=10.0, actions=[mission]),
    ])

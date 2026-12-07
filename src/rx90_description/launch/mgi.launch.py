"""Lance tout le systeme MGI : affichage RViz + noeud MGI + verification MGD."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('rx90_description')

    # 1. On REUTILISE le launch d'affichage (sans les curseurs : c'est ik_node qui publie les angles)
    affichage = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'display.launch.py')),
        launch_arguments={'gui': 'false'}.items())

    return LaunchDescription([
        # Argument : verif_mgd:=false pour ne pas lancer la verification MGD
        DeclareLaunchArgument('verif_mgd', default_value='true',
                              description='Lancer fk_node (comparaison MGD / TF)'),

        affichage,

        # 2. Le MGI : recoit les clics, calcule les angles, fait bouger le robot
        Node(package='rx90_kinematics', executable='ik_node', output='screen'),

        # 3. La verification MGD (ses messages vont dans le fichier de log, pour ne pas
        #    noyer ceux du MGI ; l'ecart reste visible avec rqt_plot /fk/erreur_mm/data)
        Node(package='rx90_kinematics', executable='fk_node', output='screen',
             arguments=['--ros-args', '--log-level', 'warn'],
             condition=IfCondition(LaunchConfiguration('verif_mgd'))),
    ])

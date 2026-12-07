"""J6 : la ligne de production complete dans Gazebo (robot sur son embase, tapis, articles, camera)."""
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cellule = get_package_share_directory('rx90_cellule')
    description = get_package_share_directory('rx90_description')
    parametres = os.path.join(cellule, 'config', 'cellule.yaml')
    with open(parametres) as fh:
        p = yaml.safe_load(fh)['convoyeur_node']['ros__parameters']
    camera = (p['x_ligne'], p['camera_y'], p['z_tapis'] + p['camera_hauteur'])

    # Gazebo + robot + controleurs (launch du J5), avec le monde de la ligne
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(description, 'launch', 'gazebo.launch.py')),
        launch_arguments={'monde': os.path.join(cellule, 'worlds', 'cellule_rx90.world'),
                          'rviz': 'false'}.items())

    # Le tapis et ses articles
    convoyeur = Node(package='rx90_cellule', executable='convoyeur_node.py', output='screen',
                     parameters=[parametres, {'use_sim_time': True}])

    # Repere optique de la camera d'inspection (z vers le bas, x dans le sens du flux), pour la vision (J7)
    repere_camera = Node(package='tf2_ros', executable='static_transform_publisher',
                         arguments=['--x', str(camera[0]), '--y', str(camera[1]), '--z', str(camera[2]),
                                    '--qx', '0.70710678', '--qy', '0.70710678', '--qz', '0', '--qw', '0',
                                    '--frame-id', 'world', '--child-frame-id', 'camera_inspection_optical'])

    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                arguments=['-d', os.path.join(cellule, 'rviz', 'cellule.rviz')],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Ouvrir RViz (robot, ligne, image camera)'),
        simulation,
        convoyeur,
        repere_camera,
        rviz,
    ])

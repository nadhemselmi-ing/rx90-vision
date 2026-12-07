"""J7 : vision d'inspection + evaluation, a lancer pendant que la ligne tourne (cellule.launch.py)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    parametres = os.path.join(get_package_share_directory('rx90_vision'), 'config', 'vision.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('evaluation', default_value='true',
                              description='Comparer la vision a la verite terrain du tapis'),
        DeclareLaunchArgument('dossier_debug', default_value='aucun',
                              description="Dossier ou enregistrer une vignette de chaque article (aucun = rien)"),
        Node(package='rx90_vision', executable='vision_node.py', output='screen',
             parameters=[parametres, {'use_sim_time': True,
                                      'dossier_debug': LaunchConfiguration('dossier_debug')}]),
        Node(package='rx90_vision', executable='evaluation_vision.py', output='screen',
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('evaluation'))),
    ])

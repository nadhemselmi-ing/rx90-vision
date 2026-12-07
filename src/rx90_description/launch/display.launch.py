"""Affiche le RX90 dans RViz : robot_state_publisher + RViz (+ curseurs si gui:=true)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('rx90_description')

    # 1. Le MODELE du robot (fichier xacro)
    xacro_file = os.path.join(share, 'urdf', 'rx90.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    # 2. La CONFIGURATION RViz : la notre si elle existe, sinon celle de urdf_tutorial
    rviz_perso = os.path.join(share, 'rviz', 'display.rviz')
    if os.path.isfile(rviz_perso) and os.path.getsize(rviz_perso) > 0:
        rviz_config = rviz_perso
    else:
        rviz_config = os.path.join(get_package_share_directory('urdf_tutorial'), 'rviz', 'urdf.rviz')

    gui = LaunchConfiguration('gui')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false',
                              description='Lancer les curseurs joint_state_publisher_gui'),

        # Lit le modele et publie les reperes TF a partir de /joint_states
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),

        # Les curseurs, seulement si gui:=true
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(gui)),

        # RViz avec sa configuration
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config]),
    ])

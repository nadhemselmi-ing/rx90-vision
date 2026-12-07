"""J5 partie 2 : le MGI pilote le robot dans Gazebo.
Clic dans RViz (Publish Point) -> ik_node (MGI) -> /arm_controller/joint_trajectory -> Gazebo.

    ros2 launch rx90_description mgi_gazebo.launch.py
"""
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

    # 1. Gazebo + robot + controleurs + RViz (le launch de la partie 1)
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'gazebo.launch.py')),
        launch_arguments={'rviz': 'true'}.items())

    # 2. Le MGI, en mode Gazebo et a l'heure de la simulation
    mgi = Node(package='rx90_kinematics', executable='ik_node', output='screen',
               parameters=[{'mode': 'gazebo', 'use_sim_time': True}])

    # 3. Verification MGD / TF (optionnelle)
    verif = Node(package='rx90_kinematics', executable='fk_node', output='screen',
                 arguments=['--ros-args', '--log-level', 'warn'],
                 parameters=[{'use_sim_time': True}],
                 condition=IfCondition(LaunchConfiguration('verif_mgd')))

    return LaunchDescription([
        DeclareLaunchArgument('verif_mgd', default_value='true',
                              description='Lancer aussi fk_node (comparaison MGD / TF)'),
        simulation, mgi, verif,
    ])

"""J8-J11 : la ligne complete en une commande : Gazebo + robot + tapis + vision + superviseur + tableau de bord.

J11 : des que le tableau de bord repond, cote_a_cote.py l'ouvre dans une nouvelle fenetre du navigateur et place
Gazebo a gauche, le tableau de bord a droite (X11 + wmctrl : sudo apt install wmctrl).
RViz n'est plus ouvert par defaut (le tableau de bord montre les images de la camera) : rviz:=true pour le retrouver.
J13 : le robot mobile (Nav2) evacue les rebuts vers le broyeur ; amr:=false pour la ligne sans robot mobile.
"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

ADRESSE = 'http://localhost:8080'


def generate_launch_description():
    cellule = get_package_share_directory('rx90_cellule')
    vision = get_package_share_directory('rx90_vision')
    supervision = get_package_share_directory('rx90_supervision')
    amr = get_package_share_directory('rx90_amr')
    avec_tableau = IfCondition(LaunchConfiguration('tableau_de_bord'))
    ouvrir = IfCondition(PythonExpression(["'", LaunchConfiguration('tableau_de_bord'), "' == 'true' and '",
                                           LaunchConfiguration('navigateur'), "' == 'true'"]))
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false', description='Ouvrir RViz'),
        DeclareLaunchArgument('tableau_de_bord', default_value='true', description=f'Page web {ADRESSE}'),
        DeclareLaunchArgument('navigateur', default_value='true',
                              description='Ouvrir le tableau de bord a cote de Gazebo au lancement'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(cellule, 'launch', 'cellule.launch.py')),
                                 launch_arguments={'rviz': LaunchConfiguration('rviz')}.items()),
        DeclareLaunchArgument('amr', default_value='true', description='Robot mobile (Nav2) : rebuts -> broyeur'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(vision, 'launch', 'vision.launch.py'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(amr, 'launch', 'amr.launch.py')),
                                 condition=IfCondition(LaunchConfiguration('amr'))),
        Node(package='rx90_supervision', executable='superviseur_node.py', output='screen',
             parameters=[os.path.join(supervision, 'config', 'supervision.yaml'), {'use_sim_time': True}]),
        Node(package='rx90_supervision', executable='tableau_de_bord.py', output='screen',
             parameters=[{'use_sim_time': True}], condition=avec_tableau),
        LogInfo(msg=f'Tableau de bord : {ADRESSE}', condition=avec_tableau),
        ExecuteProcess(cmd=[os.path.join(get_package_prefix('rx90_supervision'), 'lib', 'rx90_supervision',
                                         'cote_a_cote.py'), ADRESSE], output='screen', condition=ouvrir),
    ])

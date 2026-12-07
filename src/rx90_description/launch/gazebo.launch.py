"""Simulation du RX90 dans Gazebo : monde + robot + controleurs ros2_control."""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def urdf_sans_commentaires(chemin):
    """Genere l'URDF avec xacro et retire les commentaires XML.
    gazebo_ros2_control relit robot_description comme une valeur YAML : un commentaire contenant
    ' : ' ou une apostrophe la rend illisible et les controleurs ne demarrent jamais."""
    doc = xacro.process_file(chemin)

    def nettoyer(noeud):
        for enfant in list(noeud.childNodes):
            if enfant.nodeType == enfant.COMMENT_NODE:
                noeud.removeChild(enfant)
            else:
                nettoyer(enfant)
    nettoyer(doc)
    return doc.toxml()


def spawner(nom):
    return Node(package='controller_manager', executable='spawner', arguments=[nom], output='screen')


def relancer_si_echec(nom, ensuite=()):
    """Appelee quand le spawner de 'nom' se termine.
    Le spawner abandonne si le controller_manager met plus de 10 s a repondre : il renvoie alors sa
    demande, recoit 'already loaded' et s'arrete en erreur, le controleur restant charge mais inactif.
    Dans ce cas on relance UN spawner : il voit que le controleur est deja charge, saute le chargement,
    puis le configure et l'active. 'ensuite' = actions a lancer apres (le spawner suivant)."""
    def action(evenement, contexte):
        if evenement.returncode != 0:
            return [LogInfo(msg=f'[rx90] spawner {nom} en echec : nouvelle tentative'), spawner(nom)] + list(ensuite)
        return list(ensuite)
    return action


def generate_launch_description():
    share = get_package_share_directory('rx90_description')
    xacro_file = os.path.join(share, 'urdf', 'rx90.urdf.xacro')
    robot_description = urdf_sans_commentaires(xacro_file)

       # 1. Gazebo, avec le monde choisi (par defaut : monde vide ; J6 : la ligne de production)
    monde_vide = os.path.join(get_package_share_directory('gazebo_ros'), 'worlds', 'empty.world')
    gazebo = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')),
            launch_arguments={'world': LaunchConfiguration('monde')}.items())

    # 2. Publie le modele et les reperes TF (temps de la simulation)
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
               output='screen')

    # 3. Fait apparaitre le robot dans Gazebo a partir de /robot_description
    spawn = Node(package='gazebo_ros', executable='spawn_entity.py',
                 arguments=['-topic', 'robot_description', '-entity', 'rx90'],
                 output='screen')

    # 4. Les controleurs, demarres l'un apres l'autre une fois le robot apparu
    #    (une seconde tentative est faite automatiquement si un spawner echoue)
    broadcaster = spawner('joint_state_broadcaster')
    arm = spawner('arm_controller')

    # 5. RViz (optionnel)
    rviz_perso = os.path.join(share, 'rviz', 'display.rviz')
    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                arguments=['-d', rviz_perso] if os.path.isfile(rviz_perso) else [],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false', description='Ouvrir RViz en plus de Gazebo'),
        DeclareLaunchArgument('monde', default_value=monde_vide, description='Fichier .world a charger'),
        gazebo,
        rsp,
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[broadcaster])),
        RegisterEventHandler(OnProcessExit(target_action=broadcaster,
                                           on_exit=relancer_si_echec('joint_state_broadcaster', ensuite=[arm]))),
        RegisterEventHandler(OnProcessExit(target_action=arm, on_exit=relancer_si_echec('arm_controller'))),
        rviz,
    ])
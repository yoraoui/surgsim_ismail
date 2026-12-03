"""Lancement complet du simulateur pédagogique.

    ros2 launch surgsim_bringup surgsim.launch.py                 # maître virtuel (GUI)
    ros2 launch surgsim_bringup surgsim.launch.py master:=demo    # geste expert automatique
    ros2 launch surgsim_bringup surgsim.launch.py master:=none    # brancher un vrai maître
    options : gui:=false (Gazebo sans fenêtre)  rviz:=true  trainee:=etudiant01
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    teleop_cfg = get_package_share_directory('surgsim_teleop')
    shared = os.path.join(teleop_cfg, 'config', 'task_targets.yaml')
    tuning = os.path.join(teleop_cfg, 'config', 'teleop.yaml')
    rviz_cfg = os.path.join(get_package_share_directory('surgsim_description'), 'rviz', 'surgsim.rviz')
    params = [shared, tuning]

    master = LaunchConfiguration('master')

    return LaunchDescription([
        DeclareLaunchArgument('master', default_value='virtual',
                              description='virtual | demo | none'),
        DeclareLaunchArgument('gui', default_value='true', description='Fenêtre Gazebo'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('world', default_value='palpation_training.world'),
        DeclareLaunchArgument('trainee', default_value='anonyme'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('surgsim_gazebo'), 'launch', 'sim.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui'),
                              'world': LaunchConfiguration('world')}.items()),

        Node(package='surgsim_teleop', executable='teleop', name='master_slave_teleop',
             parameters=params, output='screen'),
        Node(package='surgsim_teleop', executable='skill_assessment', name='skill_assessment',
             parameters=params + [{'trainee_id': LaunchConfiguration('trainee')}], output='screen'),

        Node(package='surgsim_teleop', executable='virtual_master', name='virtual_master',
             parameters=params, output='screen',
             condition=LaunchConfigurationEquals('master', 'virtual')),
        Node(package='surgsim_teleop', executable='demo_master', name='demo_master',
             parameters=params, output='screen',
             condition=LaunchConfigurationEquals('master', 'demo')),

        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])

"""Lance Gazebo avec le monde d'entraînement et fait apparaître le bras esclave.

    ros2 launch surgsim_gazebo sim.launch.py [gui:=true] [world:=palpation_training.world]
"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gz_pkg = get_package_share_directory('surgsim_gazebo')
    desc_pkg = get_package_share_directory('surgsim_description')
    gazebo_ros_pkg = get_package_share_directory('gazebo_ros')

    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    verbose = LaunchConfiguration('verbose')

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(desc_pkg, 'urdf', 'psm.urdf.xacro')]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='palpation_training.world',
                              description='Fichier monde dans surgsim_gazebo/worlds'),
        DeclareLaunchArgument('gui', default_value='true', description='Lancer gzclient'),
        DeclareLaunchArgument('verbose', default_value='false'),

        # Le plugin C++ est installé dans install/surgsim_gazebo/lib
        AppendEnvironmentVariable('GAZEBO_PLUGIN_PATH',
                                  os.path.join(get_package_prefix('surgsim_gazebo'), 'lib')),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros_pkg, 'launch', 'gazebo.launch.py')),
            launch_arguments={
                'world': PathJoinSubstitution([gz_pkg, 'worlds', world]),
                'gui': gui,
                'verbose': verbose,
                'pause': 'false',
                # /clock à 1 kHz (10 Hz par défaut !)
                'params_file': os.path.join(gz_pkg, 'config', 'gazebo_params.yaml'),
            }.items()),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
             remappings=[('joint_states', '/slave/joint_states')],
             output='screen'),

        Node(package='gazebo_ros', executable='spawn_entity.py',
             arguments=['-topic', 'robot_description', '-entity', 'surgsim_psm'],
             output='screen'),
    ])

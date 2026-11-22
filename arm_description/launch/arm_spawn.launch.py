import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Spawn ONLY the arm into an already running Gazebo
    (the environment's sim.launch.py already starts Gazebo)."""
    xacro_file = os.path.join(get_package_share_directory('arm_description'),
                              'urdf', 'arm_gazebo.urdf.xacro')
    args = [DeclareLaunchArgument('x', default_value='0.0'),
            DeclareLaunchArgument('y', default_value='0.0'),
            DeclareLaunchArgument('z', default_value='0.40')]  # table top
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': ParameterValue(
                   Command(['xacro ', xacro_file]), value_type=str),
                   'use_sim_time': True}])
    spawn = Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                 arguments=['-topic', 'robot_description', '-entity', 'sorting_arm',
                            '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                            '-z', LaunchConfiguration('z')])
    return LaunchDescription([*args, rsp, spawn])

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('arm_description')
    xacro_file = os.path.join(pkg, 'urdf', 'arm.urdf.xacro')
    rviz_cfg = os.path.join(pkg, 'rviz', 'arm.rviz')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)
    rviz_args = ['-d', rviz_cfg] if os.path.exists(rviz_cfg) else []

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='rviz2', executable='rviz2', arguments=rviz_args),
    ])

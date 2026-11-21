import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('arm_description')
    xacro_file = os.path.join(share, 'urdf', 'arm_gazebo.urdf.xacro')
    gazebo_ros = get_package_share_directory('gazebo_ros')

    args = [
        DeclareLaunchArgument('world', default_value=''),   # empty = Gazebo's empty world
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.0'),    # = table height in the world
    ]

    gz_args = {'gui': LaunchConfiguration('gui'), 'verbose': 'false'}
    # only pass a world if the user gave one
    from launch.conditions import IfCondition, UnlessCondition
    from launch.substitutions import PythonExpression
    has_world = PythonExpression(["'", LaunchConfiguration('world'), "' != ''"])
    gazebo_empty = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gazebo.launch.py')),
        launch_arguments=gz_args.items(), condition=UnlessCondition(has_world))
    gazebo_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gazebo.launch.py')),
        launch_arguments={**gz_args, 'world': LaunchConfiguration('world')}.items(),
        condition=IfCondition(has_world))

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': ParameterValue(Command(['xacro ', xacro_file]), value_type=str),
                     'use_sim_time': True}])

    spawn = Node(
        package='gazebo_ros', executable='spawn_entity.py', output='screen',
        arguments=['-topic', 'robot_description', '-entity', 'sorting_arm',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', LaunchConfiguration('z')])

    return LaunchDescription([SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'), *args,
                              gazebo_empty, gazebo_world, rsp, spawn])

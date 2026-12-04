import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    gazebo_share = get_package_share_directory('gazebo_ros')
    robot_share = get_package_share_directory('meu_robo_control')
    return LaunchDescription([
        DeclareLaunchArgument('teleop', default_value='false'),
        DeclareLaunchArgument('sensor_noise', default_value='true'),
        DeclareLaunchArgument('motion_noise', default_value='true'),
        DeclareLaunchArgument('caster_frictionless', default_value='false'),
        DeclareLaunchArgument('world', default_value=os.path.join(
            gazebo_share, 'worlds', 'empty.world')),
        DeclareLaunchArgument('gui', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_share, 'launch', 'gazebo.launch.py')),
            launch_arguments={'server_required': 'true', 'world': LaunchConfiguration('world'),
                              'gui': LaunchConfiguration('gui')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(robot_share, 'launch', 'spawn_robot.launch.py')),
            launch_arguments={'teleop': LaunchConfiguration('teleop'),
                              'sensor_noise': LaunchConfiguration('sensor_noise'),
                              'motion_noise': LaunchConfiguration('motion_noise'),
                              'caster_frictionless': LaunchConfiguration('caster_frictionless')}.items()),
    ])

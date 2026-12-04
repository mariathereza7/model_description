"""Start SLAM using the same wheel odometry source that publishes odom TF."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_slam(context):
    if LaunchConfiguration('odom_noise').perform(context).lower() in ('true', '1', 'yes'):
        raise RuntimeError('odom_noise:=true não é suportado: /odom_noisy não publica TF coerente. Use motion_noise:=true no spawn.')
    params = os.path.join(get_package_share_directory('meu_robo_control'), 'config', 'slam_toolbox.yaml')
    return [Node(package='slam_toolbox', executable='async_slam_toolbox_node',
                 name='slam_toolbox', parameters=[params], output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('odom_noise', default_value='false'),
        OpaqueFunction(function=start_slam),
    ])

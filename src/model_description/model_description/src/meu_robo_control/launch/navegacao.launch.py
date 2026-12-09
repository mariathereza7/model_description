"""Nav2 navigation servers; localization is started separately."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('meu_robo_control')
    params = os.path.join(share, 'config', 'nav2_params.yaml')
    tree = os.path.join(share, 'behavior_trees', 'navegar_sem_re.xml')
    trees = os.path.join(share, 'behavior_trees', 'navegar_multiplas_sem_re.xml')
    nodes = [
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             output='screen', parameters=[params], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[params]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=[params], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[params, {'default_nav_to_pose_bt_xml': tree,
                                                   'default_nav_through_poses_bt_xml': trees}]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
             output='screen', parameters=[params],
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
    ]
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='lifecycle_manager_navegacao', output='screen',
                      parameters=[{'use_sim_time': True, 'autostart': True,
                                   'node_names': ['controller_server', 'planner_server',
                                                  'behavior_server', 'bt_navigator',
                                                  'velocity_smoother']}]))
    return LaunchDescription(nodes)

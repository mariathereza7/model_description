import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, EmitEvent, LogInfo, OpaqueFunction
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def create_robot_actions(context, pkg_share):
    # The experiment changes only caster friction; keep the current sensor URDF.
    noisy = IfCondition(LaunchConfiguration('sensor_noise')).evaluate(context)
    frictionless = IfCondition(LaunchConfiguration('caster_frictionless')).evaluate(context)
    path = os.path.join(pkg_share, 'urdf', 'robot.urdf' if noisy else 'robot_no_noise.urdf')
    with open(path, encoding='utf-8') as infp:
        description = infp.read().replace('$(find meu_robo_control)', pkg_share)
    if frictionless:
        marker = '</robot>'
        if description.count(marker) != 1:
            raise RuntimeError('URDF inválido: não foi possível configurar o atrito da esfera')
        caster = ('<gazebo reference="caster_wheel">'
                  '<mu1>0.0</mu1><mu2>0.0</mu2></gazebo>\n')
        description = description.replace(marker, caster + marker)

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen', parameters=[{'robot_description': description, 'use_sim_time': True}])
    spawn_entity = Node(
        package='gazebo_ros', executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'meu_robo', '-x', '0.0', '-y', '0.0'],
        output='screen')

    # 4. Spawner do Joint State Broadcaster
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager-timeout", "60", "--service-call-timeout", "60"],
        output='screen',
    )

    # 5. Spawner do Diff Drive Controller
    diff_drive_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_base_controller", "--controller-manager-timeout", "60", "--service-call-timeout", "60"],
        output='screen',
    )

    # O controller_manager só existe depois que o robô é inserido no Gazebo.
    # Portanto, os spawners não devem ser iniciados em paralelo com spawn_entity.
    def start_controllers_on_success(event, context):
        if event.returncode != 0:
            return [LogInfo(msg='Falha ao inserir o robô; controladores não serão iniciados.'),
                    EmitEvent(event=Shutdown(reason='Falha ao inserir o robô'))]
        return [joint_state_broadcaster_spawner, diff_drive_spawner]

    controllers_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_entity,
            on_exit=start_controllers_on_success,
        )
    )
    return [robot_state_publisher, spawn_entity, controllers_after_spawn]


def generate_launch_description():
    pkg_share = get_package_share_directory('meu_robo_control')

    motion_noise = Node(
        package='meu_robo_control', executable='motion_noise_node', output='screen',
        parameters=[os.path.join(pkg_share, 'config', 'motion_noise.yaml'),
                    {'enabled': LaunchConfiguration('motion_noise'), 'use_sim_time': True}])

    # 6. Nó de controle por teclado (teleop_twist_keyboard)
    teleop_keyboard = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_keyboard',
        output='screen',
        prefix='xterm -e', # Abre em um novo terminal para aceitar entradas do teclado
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('teleop')),
        remappings=[]
    )

    return LaunchDescription([
        DeclareLaunchArgument('caster_frictionless', default_value='false',
                              description='Usa atrito zero na esfera de apoio'),
        DeclareLaunchArgument('motion_noise', default_value='true',
                              description='Perturba comandos antes do controlador físico'),
        DeclareLaunchArgument('teleop', default_value='false',
                              description='Inicia o teleop em um xterm'),
        DeclareLaunchArgument('sensor_noise', default_value='true',
                              description='Ativa o ruído dos sensores do URDF'),
        OpaqueFunction(function=create_robot_actions, args=[pkg_share]),
        motion_noise,
        teleop_keyboard
    ])

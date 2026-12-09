"""Publish an explicit AMCL initial pose in map using the simulation clock."""
import argparse
import math
import time
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
import yaml


def main():
    parser = argparse.ArgumentParser(description='Define a pose inicial do AMCL no frame map.')
    parser.add_argument('--home', action='store_true', help='usa HOME do mundo calibrado')
    parser.add_argument('x', type=float, nargs='?', help='posição x em metros no mapa')
    parser.add_argument('y', type=float, nargs='?', help='posição y em metros no mapa')
    parser.add_argument('yaw', type=float, nargs='?', help='orientação em radianos no mapa')
    args = parser.parse_args()
    if args.home:
        if any(v is not None for v in (args.x, args.y, args.yaw)):
            parser.error('--home não aceita coordenadas adicionais')
        path = Path(get_package_share_directory('meu_robo_control')) / 'config' / 'transformacao_world_map.yaml'
        with path.open(encoding='utf-8') as f:
            transform = yaml.safe_load(f)
        args.x, args.y, args.yaw = (float(transform['x_m']), float(transform['y_m']),
                                    float(transform['yaw_rad']))
        print('Usando HOME=(0, 0, 0) em world para o mapa calibrado '
              f"{transform['mapa']}; confira a pose real do robô.")
    elif any(v is None for v in (args.x, args.y, args.yaw)):
        parser.error('informe --home ou x y yaw no frame map')
    if not all(math.isfinite(v) for v in (args.x, args.y, args.yaw)):
        parser.error('x, y e yaw devem ser valores finitos')
    rclpy.init()
    node = Node('definir_pose_inicial', parameter_overrides=[Parameter('use_sim_time', value=True)])
    pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    try:
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if pub.get_subscription_count() and node.get_clock().now().nanoseconds > 0:
                break
        else:
            raise RuntimeError('AMCL ou relógio da simulação indisponível')
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.pose.pose.position.x = args.x
        pose.pose.pose.position.y = args.y
        pose.pose.pose.orientation.z = math.sin(args.yaw / 2.0)
        pose.pose.pose.orientation.w = math.cos(args.yaw / 2.0)
        pose.pose.covariance[0] = 0.04
        pose.pose.covariance[7] = 0.04
        pose.pose.covariance[35] = 0.03
        pub.publish(pose)
        time.sleep(0.5)
        print(f'Pose inicial publicada em map: x={args.x:.3f}, y={args.y:.3f}, yaw={args.yaw:.3f} rad')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

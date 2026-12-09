"""Fail closed if the scan, simulation clock or localization TF is stale."""
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def main():
    rclpy.init()
    node = Node('verificar_navegacao', parameter_overrides=[Parameter('use_sim_time', value=True)])
    tf = Buffer(node=node)
    listener = TransformListener(tf, node)
    scans = []
    node.create_subscription(LaserScan, '/lidar_plugin/out', lambda msg: scans.append(msg), qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = node.get_clock().now().nanoseconds * 1e-9
            if not scans or now <= 0:
                continue
            try:
                transform = tf.lookup_transform('map', 'base_link', Time())
            except TransformException:
                continue
            stamp = transform.header.stamp.sec + transform.header.stamp.nanosec * 1e-9
            scan = scans[-1]
            scan_stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
            if -0.6 <= now - stamp <= 2.0 and -0.6 <= now - scan_stamp <= 1.0:
                print('Relógio, LiDAR e TF map → base_link disponíveis e recentes.')
                return
        raise SystemExit('Sem relógio, LiDAR ou TF map → base_link recente; inicialize o AMCL e a pose.')
    finally:
        del listener
        node.destroy_node()
        rclpy.shutdown()

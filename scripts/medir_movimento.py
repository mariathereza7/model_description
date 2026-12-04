#!/usr/bin/env python3
"""Mede um avanço em tempo de simulação; executa com a arena já iniciada."""
import json
import math
import sys
import time
import rclpy
from geometry_msgs.msg import Twist
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def pose(p):
    return (p.position.x, p.position.y, yaw(p.orientation))


def displacement(a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    return {'forward_m': math.cos(a[2])*dx + math.sin(a[2])*dy,
            'lateral_m': -math.sin(a[2])*dx + math.cos(a[2])*dy,
            'distance_m': math.hypot(dx, dy),
            'yaw_rad': math.atan2(math.sin(b[2]-a[2]), math.cos(b[2]-a[2]))}


class Probe(Node):
    def __init__(self):
        super().__init__('medir_movimento_ensaio')
        self.real = self.odom = self.clock = self.joints = None
        self.commands = []
        self.create_subscription(ModelStates, '/gazebo/model_states', self.model, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/diff_drive_base_controller/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Twist, '/diff_drive_base_controller/cmd_vel_unstamped', self.on_command, 1)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 1)

    def model(self, msg):
        if 'meu_robo' in msg.name:
            self.real = pose(msg.pose[msg.name.index('meu_robo')])

    def on_odom(self, msg):
        self.odom = pose(msg.pose.pose)

    def on_clock(self, msg):
        self.clock = msg.clock.sec + msg.clock.nanosec*1e-9

    def on_joints(self, msg):
        if 'left_wheel_joint' in msg.name and 'right_wheel_joint' in msg.name:
            self.joints = tuple(msg.position[msg.name.index(name)]
                                for name in ('left_wheel_joint', 'right_wheel_joint'))

    def on_command(self, msg):
        self.commands.append((msg.linear.x, msg.angular.z))


def main():
    rclpy.init()
    node = Probe()
    try:
        limit = time.monotonic() + 30
        while time.monotonic() < limit and (node.real is None or node.odom is None or node.clock is None or node.joints is None):
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.real is None or node.odom is None or node.clock is None or node.joints is None:
            raise RuntimeError('Sem pose real, odometria, juntas ou relógio')
        # Aguardar acomodação e descoberta de assinantes.
        end = time.monotonic() + 2
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        if node.count_publishers('/cmd_vel') > 1:
            raise RuntimeError('Existe outro publicador de velocidade')
        real0, odom0, sim0, joints0 = node.real, node.odom, node.clock, node.joints
        next_pub, deadline = time.monotonic(), time.monotonic() + 30
        while node.clock - sim0 < 3.0 and time.monotonic() < deadline:
            if time.monotonic() >= next_pub:
                cmd = Twist(); cmd.linear.x = 0.2
                node.pub.publish(cmd)
                next_pub = time.monotonic() + 0.1
            rclpy.spin_once(node, timeout_sec=0.02)
        if node.clock - sim0 < 3.0:
            raise RuntimeError('Relógio de simulação não avançou o suficiente')
        command_duration = node.clock - sim0
        for _ in range(10):
            node.pub.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.05)
            time.sleep(0.05)
        stop = time.monotonic() + 1
        while time.monotonic() < stop:
            rclpy.spin_once(node, timeout_sec=0.05)
        nonzero = [(v,w) for v,w in node.commands if abs(v)>1e-6 or abs(w)>1e-6]
        result = {'condition': sys.argv[1], 'requested_v_m_s': 0.2,
                  'requested_duration_sim_s': 3.0, 'actual_command_sim_s': command_duration,
                  'initial_real': real0, 'initial_odom': odom0,
                  'real': displacement(real0, node.real), 'odom': displacement(odom0, node.odom),
                  'wheel_joint_delta_rad': [node.joints[i] - joints0[i] for i in range(2)],
                  'wheel_arc_mean_m': 0.1 * sum(node.joints[i] - joints0[i] for i in range(2)) / 2,
                  'observed_commands': len(nonzero),
                  'v_range': [min(v for v,w in nonzero), max(v for v,w in nonzero)] if nonzero else None,
                  'w_range': [min(w for v,w in nonzero), max(w for v,w in nonzero)] if nonzero else None}
        print(json.dumps(result, indent=2), flush=True)
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__ == '__main__':
    main()

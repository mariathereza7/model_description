"""Perturb velocity commands before they reach the physical wheel controller."""
import random
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.clock import Clock, ClockType


def only_nav2_publisher(endpoints):
    """Accept commands only when graph discovery reports the sole Nav2 source."""
    return (len(endpoints) == 1 and endpoints[0].node_name == 'velocity_smoother'
            and endpoints[0].node_namespace == '/'
            and endpoints[0].topic_type == 'geometry_msgs/msg/Twist')


class MotionNoiseNode(Node):
    def __init__(self):
        super().__init__('motion_noise_node')
        self.declare_parameter('enabled', True)
        self.declare_parameter('linear_gain_stddev', 0.20)
        self.declare_parameter('angular_gain_stddev', 0.20)
        self.declare_parameter('angular_drift_per_linear', 0.20)
        self.declare_parameter('seed', 7)
        self.declare_parameter('timeout_sec', 0.35)
        self.declare_parameter('nav2_exclusive_guard', False)
        self.rng = random.Random(self.get_parameter('seed').value)
        self.last = 0.0
        self.active = False
        self.pub = self.create_publisher(Twist, '/diff_drive_base_controller/cmd_vel_unstamped', 1)
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.command, 1)
        # The watchdog must also stop the robot while simulation time is paused.
        self.timer = self.create_timer(0.1, self.watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def command(self, msg):
        self.last = time.monotonic()
        if not self.command_source_allowed():
            self.pub.publish(Twist())
            self.active = False
            self.get_logger().warn('Comandos bloqueados: publicador de /cmd_vel ausente ou concorrente.',
                                   throttle_duration_sec=5.0)
            return
        out = Twist()
        if self.get_parameter('enabled').value:
            v = msg.linear.x
            w = msg.angular.z
            out.linear.x = v * max(0.0, self.rng.gauss(1.0, self.get_parameter('linear_gain_stddev').value))
            out.angular.z = (w * self.rng.gauss(1.0, self.get_parameter('angular_gain_stddev').value)
                             + abs(v) * self.rng.gauss(0.0, self.get_parameter('angular_drift_per_linear').value))
        else:
            out.linear.x, out.angular.z = msg.linear.x, msg.angular.z
        self.active = bool(out.linear.x or out.angular.z)
        self.pub.publish(out)

    def command_source_allowed(self):
        if not self.get_parameter('nav2_exclusive_guard').value:
            return True
        return only_nav2_publisher(self.get_publishers_info_by_topic('/cmd_vel'))

    def watchdog(self):
        if self.active and not self.command_source_allowed():
            self.pub.publish(Twist())
            self.active = False
            self.get_logger().warn('Comandos bloqueados: publicador de /cmd_vel ausente ou concorrente.',
                                   throttle_duration_sec=5.0)
            return
        if self.active and time.monotonic() - self.last > self.get_parameter('timeout_sec').value:
            self.pub.publish(Twist())
            self.active = False


def main(args=None):
    rclpy.init(args=args)
    node = MotionNoiseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

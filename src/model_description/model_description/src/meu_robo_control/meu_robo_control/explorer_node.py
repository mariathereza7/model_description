"""Exploração reativa com detecção de bloqueio por TF e scans."""
import math
import statistics
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def sector_distance(scan, low, high, min_valid_fraction=0.4):
    """Return (nearest, valid fraction); +inf is a valid no-return measurement."""
    values = []
    total = 0
    for i, value in enumerate(scan.ranges):
        angle = scan.angle_min + i * scan.angle_increment
        if low <= angle <= high:
            total += 1
            if math.isinf(value) and value > 0:
                values.append(scan.range_max)
            elif math.isfinite(value) and scan.range_min <= value <= scan.range_max:
                values.append(value)
    if not total or len(values) / total < min_valid_fraction:
        return None, len(values) / total if total else 0.0
    return min(values), len(values) / total


def scan_change(first, last):
    """Median change of valid paired ranges; None means insufficient evidence."""
    if first is None or len(first) != len(last.ranges):
        return None
    diffs = [abs(a - b) for a, b in zip(first, last.ranges)
             if math.isfinite(a) and math.isfinite(b) and
             last.range_min <= a <= last.range_max and last.range_min <= b <= last.range_max]
    return statistics.median(diffs) if len(diffs) >= 30 else None


class ExplorerNode(Node):
    def __init__(self):
        super().__init__('explorer_node')
        defaults = {
            'scan_topic': '/lidar_plugin/out', 'cmd_vel_topic': '/cmd_vel',
            'map_topic': '/map', 'linear_speed': 0.18, 'turn_speed': 0.65,
            'safe_distance': 0.65, 'critical_distance': 0.38,
            'turn_clearance': 0.30, 'turn_time': 1.4, 'control_rate': 10.0,
            'scan_timeout': 1.0, 'pose_timeout': 3.0, 'progress_window': 5.0,
            'min_progress': 0.08, 'stop_time': 0.5, 'max_recovery_attempts': 4,
            'revisit_radius': 0.5, 'revisit_min_path': 2.0,
            'revisit_cooldown': 30.0,
            'min_scan_change': 0.035, 'map_timeout': 5.0,
            'escape_speed': 0.04, 'escape_turn_speed': 0.25,
            'escape_duration': 1.0, 'escape_front_clearance': 0.60,
            'escape_side_clearance': 0.45,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.scan = None
        self.scan_received = None
        self.map_stamp = None
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.state = 'EXPLORE'
        self.state_since = 0.0
        self.turn_direction = 1.0
        self.turn_duration = self.p('turn_time')
        self.escape_direction = 0.0
        self.attempts = 0
        self.progress_start = None
        self.progress_pose = None
        self.progress_scan = None
        self.history = deque(maxlen=300)
        self.path_distance = 0.0
        self.last_history_pose = None
        self.last_revisit = -float('inf')
        self.revisit_hits = {}
        self.create_subscription(LaserScan, self.p('scan_topic'), self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, self.p('map_topic'), self.map_cb,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        self.pub = self.create_publisher(Twist, self.p('cmd_vel_topic'), 10)
        self.timer = self.create_timer(1.0 / self.p('control_rate'), self.control)

    def p(self, name):
        return self.get_parameter(name).value

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def scan_cb(self, msg):
        self.scan = msg
        self.scan_received = self.now()

    def map_cb(self, msg):
        self.map_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def position(self, now):
        if self.map_stamp is None or not -0.5 <= now - self.map_stamp <= self.p('map_timeout'):
            return None
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        stamp = transform.header.stamp.sec + transform.header.stamp.nanosec * 1e-9
        if stamp <= 0 or not -0.5 <= now - stamp <= self.p('pose_timeout'):
            return None
        p = transform.transform.translation
        if not math.isfinite(p.x) or not math.isfinite(p.y):
            return None
        return (p.x, p.y)

    def set_state(self, state, now, reason):
        if state != self.state:
            self.get_logger().info(f'{self.state} -> {state}: {reason}')
        self.state = state
        self.state_since = now
        self.progress_start = self.progress_pose = self.progress_scan = None

    def begin_recovery(self, now, reason, alternate=True):
        self.attempts += 1
        if self.attempts > self.p('max_recovery_attempts'):
            self.set_state('HALTED', now, 'limite de tentativas atingido')
            self.get_logger().error('Exploração interrompida; verifique o robô e reinicie o nó.')
            return
        # Choose the first direction from free space; alternate subsequent attempts.
        if self.attempts > 1 and alternate:
            self.turn_direction *= -1.0
        self.turn_duration = min(3.0, self.p('turn_time') + 0.4 * (self.attempts - 1))
        self.set_state('STOP', now, reason)

    def check_revisit(self, pos, now):
        if self.last_history_pose is None:
            self.last_history_pose = pos
            self.history.append((pos, self.path_distance))
            return False
        step = math.dist(pos, self.last_history_pose)
        if step < 0.15:
            return False
        # Ignore impossible localization jumps instead of treating them as movement.
        if step > 1.0:
            self.history.clear()
            self.last_history_pose = pos
            self.history.append((pos, self.path_distance))
            return False
        self.path_distance += step
        self.last_history_pose = pos
        repeated = (now - self.last_revisit >= self.p('revisit_cooldown') and any(
            self.path_distance - distance >= self.p('revisit_min_path') and
            math.dist(pos, old) < self.p('revisit_radius') for old, distance in self.history))
        self.history.append((pos, self.path_distance))
        if repeated:
            self.last_revisit = now
            cell = (round(pos[0] / self.p('revisit_radius')),
                    round(pos[1] / self.p('revisit_radius')))
            self.revisit_hits[cell] = self.revisit_hits.get(cell, 0) + 1
            return self.revisit_hits[cell] >= 2
        return False

    def control(self):
        now = self.now()
        cmd = Twist()
        if self.state == 'HALTED':
            self.pub.publish(cmd)
            return
        if (self.scan is None or self.scan_received is None or
                now - self.scan_received > self.p('scan_timeout') or now < self.scan_received):
            self.progress_start = self.progress_pose = None
            self.get_logger().warn('LiDAR sem dados recentes; robô parado.', throttle_duration_sec=5.0)
            self.pub.publish(cmd)
            return
        pos = self.position(now)
        if pos is None:
            self.progress_start = self.progress_pose = None
            self.get_logger().warn('Mapa ou TF ausente ou antiga; robô parado.', throttle_duration_sec=5.0)
            self.pub.publish(cmd)
            return
        ranges = [sector_distance(self.scan, a, b)[0] for a, b in (
            (-0.35, 0.35), (0.35, 1.15), (-1.15, -0.35),
            (1.15, 1.55), (-1.55, -1.15))]
        if any(value is None for value in ranges):
            self.progress_start = self.progress_pose = None
            self.get_logger().warn('Leituras inválidas em setor do LiDAR; robô parado.', throttle_duration_sec=5.0)
            self.pub.publish(cmd)
            return
        front, front_left, front_right, left, right = ranges
        safe, critical = self.p('safe_distance'), self.p('critical_distance')
        # O LiDAR frontal não observa a traseira durante um giro.
        pivot_clear = min(front, front_left, front_right, left, right) >= self.p('turn_clearance')
        if self.state == 'STOP':
            if now - self.state_since >= self.p('stop_time'):
                if not pivot_clear:
                    # A short forward arc can leave a side obstruction without
                    # reversing, but only if the front and the chosen side are clear.
                    left_open = min(front_left, left) >= self.p('escape_side_clearance')
                    right_open = min(front_right, right) >= self.p('escape_side_clearance')
                    if front >= self.p('escape_front_clearance') and (left_open or right_open):
                        self.escape_direction = (1.0 if left_open and
                                                 (not right_open or left >= right) else -1.0)
                        self.set_state('ESCAPE_FORWARD', now, 'giro bloqueado; avanço curto para o lado livre')
                    else:
                        self.set_state('HALTED', now, 'sem espaço observado para giro ou avanço')
                else:
                    self.set_state('TURN', now, 'iniciando giro de recuperação')
        elif self.state == 'ESCAPE_FORWARD':
            side = min(front_left, left) if self.escape_direction > 0 else min(front_right, right)
            if front < self.p('escape_front_clearance') or side < self.p('escape_side_clearance'):
                self.set_state('HALTED', now, 'espaço insuficiente durante o avanço de recuperação')
            elif now - self.state_since >= self.p('escape_duration'):
                self.begin_recovery(now, 'avanço curto concluído; reavaliando')
            else:
                cmd.linear.x = self.p('escape_speed')
                cmd.angular.z = self.escape_direction * self.p('escape_turn_speed')
        elif self.state == 'TURN':
            if not pivot_clear:
                self.set_state('HALTED', now, 'obstáculo próximo durante o giro')
            elif now - self.state_since >= self.turn_duration:
                self.set_state('EXPLORE', now, 'giro concluído; avaliando progresso')
            else:
                cmd.angular.z = self.turn_direction * self.p('turn_speed')
        elif self.state == 'EXPLORE':
            if self.check_revisit(pos, now):
                self.turn_direction = 1.0 if left >= right else -1.0
                self.begin_recovery(now, 'região revisitada repetidamente')
            elif front < safe or (front_left < critical and front_right < critical):
                # Reassess free space after each turn. Alternating blindly can
                # undo the previous turn and trap the robot in an oscillation.
                self.turn_direction = 1.0 if min(front_left, left) >= min(front_right, right) else -1.0
                self.begin_recovery(now, 'obstáculo na margem de segurança', alternate=False)
            else:
                cmd.linear.x = self.p('linear_speed')
                # Positive yaw turns left: steer toward the more open side.
                cmd.angular.z = max(-0.35, min(0.35, 0.18 * (left - right)))
                if self.progress_start is None:
                    self.progress_start, self.progress_pose = now, pos
                    self.progress_scan = tuple(self.scan.ranges)
                elif now - self.progress_start >= self.p('progress_window'):
                    change = scan_change(self.progress_scan, self.scan)
                    if change is None:
                        cmd = Twist()
                        self.set_state('HALTED', now, 'LiDAR sem referências suficientes para verificar progresso')
                    elif math.dist(pos, self.progress_pose) < self.p('min_progress') or change < self.p('min_scan_change'):
                        cmd = Twist()
                        if self.attempts == 0:
                            self.turn_direction = 1.0 if left >= right else -1.0
                        self.begin_recovery(now, 'sem progresso confirmado por TF e LiDAR')
                    else:
                        self.attempts = 0
                        self.progress_start, self.progress_pose = now, pos
                        self.progress_scan = tuple(self.scan.ranges)
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ExplorerNode()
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

import math

import pytest
from sensor_msgs.msg import LaserScan

from meu_robo_control.explorer_node import ExplorerNode, sector_distance, scan_change


def scan_with(value):
    scan = LaserScan()
    scan.angle_min = -math.pi / 2
    scan.angle_increment = math.pi / 720
    scan.range_min = 0.12
    scan.range_max = 12.0
    scan.ranges = [float(value)] * 721
    return scan


def test_invalid_sector_fails_closed_and_infinity_is_clear():
    assert sector_distance(scan_with(float('nan')), -0.35, 0.35)[0] is None
    assert sector_distance(scan_with(float('inf')), -0.35, 0.35)[0] == 12.0
    assert sector_distance(scan_with(float('-inf')), -0.35, 0.35)[0] is None


class Sink:
    def __init__(self): self.messages = []
    def publish(self, msg): self.messages.append(msg)


class Logger:
    def info(self, *a, **k): pass
    def warn(self, *a, **k): pass
    def error(self, *a, **k): pass


def make_explorer():
    from collections import deque
    obj = ExplorerNode.__new__(ExplorerNode)
    params = {'pose_timeout': 3.0, 'scan_timeout': 1.0, 'safe_distance': 0.65,
              'critical_distance': 0.38, 'turn_clearance': 0.30, 'turn_time': 1.4,
              'stop_time': 0.5, 'max_recovery_attempts': 2, 'revisit_radius': 0.5,
              'revisit_min_path': 2.0, 'revisit_cooldown': 30.0, 'linear_speed': 0.18,
              'turn_speed': 0.65, 'progress_window': 5.0, 'min_progress': 0.08,
              'min_scan_change': 0.035, 'escape_speed': 0.04,
              'escape_turn_speed': 0.25, 'escape_duration': 1.0,
              'escape_front_clearance': 0.60, 'escape_side_clearance': 0.45}
    obj.p = lambda name: params[name]
    obj.get_logger = lambda: Logger()
    obj.time = 10.0
    obj.now = lambda: obj.time
    obj.pub = Sink()
    obj.scan = scan_with(3.0)
    obj.scan_received = obj.time
    obj.position = lambda now: (0.0, 0.0)
    obj.state = 'EXPLORE'
    obj.state_since = 0.0
    obj.turn_direction = 1.0
    obj.turn_duration = 1.4
    obj.attempts = 0
    obj.progress_start = obj.progress_pose = obj.progress_scan = None
    obj.history = deque(maxlen=300)
    obj.path_distance = 0.0
    obj.last_history_pose = None
    obj.last_revisit = -float('inf')
    obj.revisit_hits = {}
    return obj


def advance(e, seconds):
    e.time += seconds
    e.scan_received = e.time
    e.control()


def test_no_progress_triggers_stop_then_turn_and_alternates():
    e = make_explorer()
    e.control()
    assert e.pub.messages[-1].linear.x > 0
    advance(e, 5.1)
    assert e.state == 'STOP' and e.pub.messages[-1].linear.x == 0
    advance(e, 0.6)
    assert e.state == 'TURN'
    advance(e, 0.1)
    assert e.pub.messages[-1].angular.z != 0
    first = e.turn_direction
    advance(e, 2.0)
    assert e.state == 'EXPLORE'
    advance(e, 0.1)
    advance(e, 5.1)
    assert e.state == 'STOP' and e.turn_direction == -first


def test_stale_pose_and_invalid_scan_stop():
    e = make_explorer()
    e.position = lambda now: None
    e.control()
    assert e.pub.messages[-1].linear.x == 0
    e.position = lambda now: (0.0, 0.0)
    e.scan = scan_with(float('nan'))
    e.control()
    assert e.pub.messages[-1].linear.x == 0


def test_turn_stops_if_obstacle_appears():
    e = make_explorer()
    e.state = 'TURN'
    e.state_since = e.time
    e.scan = scan_with(0.2)
    e.control()
    assert e.state == 'HALTED'
    assert e.pub.messages[-1].angular.z == 0


def test_front_obstacle_in_safe_margin_stops_before_turning():
    e = make_explorer()
    e.scan = scan_with(0.60)
    e.control()
    assert e.state == 'STOP'
    assert e.pub.messages[-1].linear.x == 0
    assert e.pub.messages[-1].angular.z == 0
    advance(e, 0.6)
    assert e.state == 'TURN'


def test_repeated_front_obstacle_turns_toward_observed_free_side():
    e = make_explorer()
    e.attempts = 1
    e.turn_direction = -1.0
    for i in range(len(e.scan.ranges)):
        angle = e.scan.angle_min + i * e.scan.angle_increment
        if abs(angle) <= 0.35:
            e.scan.ranges[i] = 0.52
        elif angle > 0.35:
            e.scan.ranges[i] = 0.35
    e.control()
    assert e.state == 'STOP'
    assert e.turn_direction == -1.0
    assert e.pub.messages[-1].linear.x == 0


@pytest.mark.parametrize(('blocked_side', 'expected_sign'), [('right', 1), ('left', -1)])
def test_exploration_steers_away_from_near_side(blocked_side, expected_sign):
    e = make_explorer()
    for i in range(len(e.scan.ranges)):
        angle = e.scan.angle_min + i * e.scan.angle_increment
        if (blocked_side == 'right' and -1.55 <= angle <= -1.15 or
                blocked_side == 'left' and 1.15 <= angle <= 1.55):
            e.scan.ranges[i] = 0.4
    e.control()
    assert e.state == 'EXPLORE'
    assert e.pub.messages[-1].linear.x > 0
    assert e.pub.messages[-1].angular.z * expected_sign > 0


def test_no_scan_evidence_does_not_prove_progress():
    assert scan_change(tuple([float('inf')] * 721), scan_with(float('inf'))) is None
    assert scan_change(tuple([1.0] * 721), scan_with(1.0)) == pytest.approx(0.0)


def test_repeated_return_does_not_block_first_loop():
    e = make_explorer()
    # Two previous, separated paths near the same location.
    e.history.append(((0.0, 0.0), 0.0))
    e.path_distance = 3.0
    e.last_history_pose = (-0.2, 0.0)
    assert not e.check_revisit((0.0, 0.0), 40.0)
    e.path_distance += 3.0
    e.last_history_pose = (-0.2, 0.0)
    assert e.check_revisit((0.0, 0.0), 71.0)



def test_recovery_halts_without_reversing_if_turn_is_blocked():
    e = make_explorer()
    e.state = 'STOP'
    e.state_since = e.time - 1
    e.scan = scan_with(0.2)
    e.control()
    assert e.state == 'HALTED'
    assert e.pub.messages[-1].linear.x == 0
    assert e.pub.messages[-1].angular.z == 0


def test_blocked_left_and_open_front_choose_forward_right():
    e = make_explorer()
    e.state = 'STOP'
    e.state_since = e.time - 1
    for i in range(len(e.scan.ranges)):
        angle = e.scan.angle_min + i * e.scan.angle_increment
        if 0.35 <= angle <= 1.55:
            e.scan.ranges[i] = 0.2
    e.control()
    assert e.state == 'ESCAPE_FORWARD'
    assert e.pub.messages[-1].linear.x == 0
    advance(e, 0.1)
    assert e.pub.messages[-1].linear.x > 0
    assert e.pub.messages[-1].angular.z < 0
    advance(e, 1.1)
    assert e.state == 'STOP' and e.pub.messages[-1].linear.x == 0


def test_forward_escape_stops_on_new_obstacle():
    e = make_explorer()
    e.state = 'ESCAPE_FORWARD'
    e.escape_direction = -1.0
    e.state_since = e.time
    e.scan = scan_with(0.2)
    e.control()
    assert e.state == 'HALTED'
    assert e.pub.messages[-1].linear.x == 0


def test_corner_front_065_left_017_right_free_chooses_forward_right():
    e = make_explorer()
    e.state = 'STOP'
    e.state_since = e.time - 1
    for i in range(len(e.scan.ranges)):
        angle = e.scan.angle_min + i * e.scan.angle_increment
        if abs(angle) <= 0.35:
            e.scan.ranges[i] = 0.657
        elif angle > 0.35:
            e.scan.ranges[i] = 0.18
    e.control()
    assert e.state == 'ESCAPE_FORWARD'
    advance(e, 0.1)
    assert e.pub.messages[-1].linear.x == pytest.approx(0.04)
    assert e.pub.messages[-1].angular.z < 0

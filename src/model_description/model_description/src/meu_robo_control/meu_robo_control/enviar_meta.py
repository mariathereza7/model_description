"""Send one explicit NavigateToPose goal in the map frame."""
import argparse
import math
import signal
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def main():
    parser = argparse.ArgumentParser(description='Envia uma meta Nav2 no frame map.')
    parser.add_argument('x', type=float)
    parser.add_argument('y', type=float)
    parser.add_argument('yaw', type=float, help='orientação em radianos')
    args = parser.parse_args()
    if not all(math.isfinite(v) for v in (args.x, args.y, args.yaw)):
        parser.error('coordenadas devem ser finitas')
    # Keep the ROS context alive on Ctrl+C long enough to request cancellation.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('enviar_meta', parameter_overrides=[Parameter('use_sim_time', value=True)])
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    tf = Buffer(node=node)
    listener = TransformListener(tf, node)
    handle = None
    future = None
    interrupted = False

    def on_interrupt(_signum, _frame):
        nonlocal interrupted
        interrupted = True

    previous_handler = signal.signal(signal.SIGINT, on_interrupt)
    try:
        if not client.wait_for_server(timeout_sec=10.0):
            raise SystemExit('Servidor /navigate_to_pose indisponível.')
        deadline = time.monotonic() + 5.0
        while node.get_clock().now().nanoseconds == 0 and time.monotonic() < deadline and not interrupted:
            rclpy.spin_once(node, timeout_sec=0.1)
        if interrupted:
            raise SystemExit(130)
        if node.get_clock().now().nanoseconds == 0:
            raise SystemExit('Relógio da simulação indisponível; meta não enviada.')
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = args.x
        goal.pose.pose.position.y = args.y
        goal.pose.pose.orientation.z = math.sin(args.yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(args.yaw / 2.0)
        future = client.send_goal_async(goal)
        while not future.done() and not interrupted:
            rclpy.spin_once(node, timeout_sec=0.1)
        if interrupted:
            deadline = time.monotonic() + 5.0
            while not future.done() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            if not future.done():
                raise SystemExit('Meta pendente; cancelamento não confirmado. Verifique o robô.')
        handle = future.result()
        if handle is None or not handle.accepted:
            raise SystemExit('Meta recusada pelo Nav2.')
        if not interrupted:
            print('Meta aceita; Ctrl+C solicita cancelamento.', flush=True)
        result = handle.get_result_async()
        while not result.done() and not interrupted:
            rclpy.spin_once(node, timeout_sec=0.1)
        if interrupted:
            print('Cancelando meta...', flush=True)
            cancel = handle.cancel_goal_async()
            deadline = time.monotonic() + 5.0
            while not cancel.done() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            if not cancel.done() or not cancel.result().goals_canceling:
                print('Cancelamento não confirmado; verifique o robô.', flush=True)
            else:
                print('Cancelamento aceito pelo Nav2.', flush=True)
            raise SystemExit(130)
        status = result.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            print(f'Meta finalizada: status={status}', flush=True)
            raise SystemExit(1)
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                transform = tf.lookup_transform('map', 'base_link', Time())
            except TransformException:
                continue
            stamp = transform.header.stamp.sec + transform.header.stamp.nanosec * 1e-9
            age = node.get_clock().now().nanoseconds * 1e-9 - stamp
            if not -0.6 <= age <= 2.0:
                continue
            p, q = transform.transform.translation, transform.transform.rotation
            actual_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                    1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            distance = math.hypot(args.x - p.x, args.y - p.y)
            delta = math.atan2(math.sin(args.yaw - actual_yaw), math.cos(args.yaw - actual_yaw))
            if distance <= 0.25 and abs(delta) <= 0.35:
                print(f'Meta confirmada pela TF: distância={distance:.3f} m, erro angular={delta:.3f} rad.')
                return
        raise SystemExit('Nav2 informou sucesso, mas a pose atual não confirmou a chegada. Verifique a localização e os logs.')
    finally:
        signal.signal(signal.SIGINT, previous_handler)
        del listener
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

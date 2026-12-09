"""Ensaios de falha com avaliador real e ação Nav2 controlada em domínio isolado."""
import json
import os
import threading
import time

import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import String

from teste_protocolo import Fake
from warehouse_task_challenge.evaluator import WarehouseEvaluator
from meu_robo_control.arvore_missao import ArvoreMissao

CASE = os.environ['CASO_ARVORE']


class InfraFalhas(Fake):
    def __init__(self):
        super().__init__()
        self.action.destroy()
        self.cancel_seen = False
        self.commands = []
        self.create_subscription(String, '/challenge04/commands',
                                 lambda msg: self.commands.append(json.loads(msg.data)), 50)
        self.bad_pub = self.create_publisher(String, '/challenge04/events', 10)
        self.action = ActionServer(self, NavigateToPose, '/navigate_to_pose',
                                   execute_callback=self.execute, goal_callback=self.accept_goal,
                                   cancel_callback=self.cancel,
                                   callback_group=ReentrantCallbackGroup())

    def accept_goal(self, request):
        if CASE == 'aceite_tardio': time.sleep(3)
        if CASE == 'meta_rejeitada': return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel(self, request):
        self.cancel_seen = True
        return CancelResponse.ACCEPT

    def execute(self, handle):
        if CASE == 'abortada':
            time.sleep(.3)
            handle.abort()
        elif CASE == 'sem_arrival':
            time.sleep(.3)
            handle.succeed()
        elif CASE == 'sem_confirmacao':
            return super().execute(handle)
        else:
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline and not handle.is_cancel_requested:
                time.sleep(.05)
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
        return NavigateToPose.Result()


def main():
    rclpy.init()
    if CASE == 'json_missao':
        old = WarehouseEvaluator.get_mission_cb
        def invalid(self, request, response):
            response.success = True
            response.message = '{invalid'
            return response
        WarehouseEvaluator.get_mission_cb = invalid
    ev = WarehouseEvaluator()
    if CASE == 'json_missao': WarehouseEvaluator.get_mission_cb = old
    if CASE == 'sem_confirmacao':
        ev.handle_complete = lambda task_id: None
    fake = InfraFalhas(); tree = ArvoreMissao()
    tree.set_parameters([Parameter('timeout_navegacao', value=2.0),
                         Parameter('timeout_confirmacao', value=2.0)])
    ex = MultiThreadedExecutor(num_threads=6)
    for node in (ev, fake, tree): ex.add_node(node)
    worker = threading.Thread(target=ex.spin, daemon=True); worker.start()
    deadline = time.monotonic() + 25
    injected = False
    while time.monotonic() < deadline and tree.state not in ('FAILED', 'DONE'):
        if tree.state == 'NAVIGATING' and not injected:
            if CASE == 'json_evento':
                msg = String(); msg.data = '{invalid'; fake.bad_pub.publish(msg); injected = True
            elif CASE == 'cancelamento':
                tree.fail('Interrupção solicitada no teste'); injected = True
        time.sleep(.05)
    time.sleep(3 if CASE == 'aceite_tardio' else 1)
    complete = [c for c in fake.commands if c.get('action') == 'complete']
    expected_cancel = CASE in ('timeout', 'cancelamento', 'json_evento', 'aceite_tardio')
    ok = (tree.state == 'FAILED' and not ev.completed and
          (len(complete) == 1 if CASE == 'sem_confirmacao' else not complete) and
          (not expected_cancel or fake.cancel_seen))
    report = {'cenario': CASE, 'estado': tree.state, 'tarefas_concluidas': sorted(ev.completed),
              'comandos_complete': complete, 'cancelamento_recebido': fake.cancel_seen,
              'passou': ok}
    print('REPORT ' + json.dumps(report, ensure_ascii=False), flush=True)
    ex.shutdown(); worker.join(timeout=5); fake.action.destroy()
    [n.destroy_node() for n in (tree, fake, ev)]
    if rclpy.ok(): rclpy.shutdown()
    if not ok: raise SystemExit(1)


if __name__ == '__main__': main()

"""Avaliador real, Nav2 simulado e mudança disparada em momentos controlados."""
import json
import os
import threading
import time
from pathlib import Path
import sys

import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'arvore_missao'))
from teste_protocolo import Fake
from warehouse_task_challenge.evaluator import WarehouseEvaluator
from meu_robo_control.arvore_missao import ArvoreMissao
from meu_robo_control.planejador_tarefas import map_to_world

CASE = os.environ['CASO_REPLANEJAMENTO']


class Infra(Fake):
    def __init__(self, evaluator):
        super().__init__(); self.ev = evaluator; self.tree = None
        self.action.destroy(); self.cancel_count = 0; self.triggered = False
        self.phase_commands = []; self.event_log = []
        self.create_subscription(String, '/challenge04/commands', self.command_cb, 50)
        self.action = ActionServer(self, NavigateToPose, '/navigate_to_pose',
            execute_callback=self.execute, goal_callback=self.accept,
            cancel_callback=self.cancel, callback_group=ReentrantCallbackGroup())
        self.create_timer(.025, self.inject)

    def command_cb(self, msg):
        self.phase_commands.append({'dynamic': self.ev.dynamic_sent, 'command': json.loads(msg.data)})

    def accept(self, request):
        if CASE == 'aceite_tardio' and self.tree and self.tree.current and self.tree.current['station'] == 'PACK_A':
            time.sleep(1.0)
        return GoalResponse.ACCEPT

    def cancel(self, request):
        self.cancel_count += 1
        return CancelResponse.REJECT if CASE == 'cancelamento_negado' else CancelResponse.ACCEPT

    def execute(self, handle):
        delay = 1.5 if self.tree and self.tree.current and self.tree.current['station'] == 'PACK_A' else .35
        end = time.monotonic() + delay
        while time.monotonic() < end:
            if handle.is_cancel_requested:
                handle.canceled(); return NavigateToPose.Result()
            time.sleep(.025)
        p = handle.request.pose.pose.position
        self.xy = map_to_world(p.x, p.y, 1.77046603, 2.45842647, -.15848016)
        time.sleep(.25)
        if handle.is_cancel_requested: handle.canceled()
        else: handle.succeed()
        return NavigateToPose.Result()

    def inject(self):
        if self.triggered or not self.ev.started or self.tree is None: return
        done = self.ev.completed
        cur = self.tree.current
        at_pack = cur and cur['station'] == 'PACK_A'
        if CASE == 'antes_entrega': ready = 'T1' in done and 'T2' not in done and self.tree.state == 'GET_TASK'
        elif CASE == 'apos_entrega': ready = 'T2' in done and 'T4' not in done
        elif CASE in ('pack_ativa', 'cancelamento_negado'): ready = at_pack and self.tree.state == 'NAVIGATING'
        elif CASE == 'aceite_tardio': ready = at_pack and self.tree.state == 'WAIT_GOAL'
        elif CASE == 'apos_iniciais': ready = len(done) == 5 and self.tree.state == 'WAIT_DYNAMIC'
        elif CASE == 'durante_conclusao': ready = self.tree.state == 'WAIT_COMPLETE' and len(done) == 0
        else: raise ValueError(CASE)
        if ready:
            self.triggered = True
            self.ev.trigger_dynamic_event()


def main():
    rclpy.init(); ev = WarehouseEvaluator()
    if CASE == 'durante_conclusao':
        original = ev.handle_complete
        def delayed_complete(task_id):
            time.sleep(1.0); original(task_id)
        ev.handle_complete = delayed_complete
    fake = Infra(ev); tree = ArvoreMissao(); fake.tree = tree
    ex = MultiThreadedExecutor(num_threads=6)
    for n in (ev, fake, tree): ex.add_node(n)
    worker = threading.Thread(target=ex.spin, daemon=True); worker.start()
    deadline = time.monotonic() + 40
    while time.monotonic() < deadline and tree.state not in ('DONE', 'FAILED'): time.sleep(.05)
    time.sleep(.5)
    commands = fake.phase_commands
    forbidden = [x for x in commands if x['dynamic'] and x['command'].get('action') == 'navigate' and x['command'].get('station') == 'PACK_A']
    plans = [x['command']['task_order'] for x in commands if x['dynamic'] and x['command'].get('action') == 'submit_plan']
    acks = [x for x in commands if x['dynamic'] and x['command'].get('action') == 'replan_ack']
    cancelled = CASE not in ('pack_ativa', 'aceite_tardio') or fake.cancel_count >= 1
    ok = (fake.triggered and tree.state == 'DONE' and len(ev.completed) == 7 and ev.dynamic_plan_valid
          and ev.replan_acknowledged and not ev.blocked_navigation_attempt and not forbidden and bool(plans)
          and 'T6' in plans[-1] and 'T7' in plans[-1] and plans[-1].index('T6') < plans[-1].index('T7')
          and bool(acks) and cancelled)
    if CASE == 'cancelamento_negado':
        ok = (fake.triggered and tree.state == 'FAILED' and fake.cancel_count >= 1
              and not plans and not acks and not forbidden)
    report = {'cenario': CASE, 'estado': tree.state, 'trigger': fake.triggered,
        'completadas': sorted(ev.completed), 'planos_dinamicos': plans, 'ack': ev.replan_acknowledged,
        'bloqueada_tentada': ev.blocked_navigation_attempt, 'navegacoes_bloqueadas': forbidden,
        'cancelamentos': fake.cancel_count, 'score': ev.calculate_score(), 'comandos': commands, 'passou': ok}
    print('REPORT ' + json.dumps(report, ensure_ascii=False), flush=True)
    ex.shutdown(); worker.join(timeout=5); fake.action.destroy()
    for n in (tree, fake, ev): n.destroy_node()
    if rclpy.ok(): rclpy.shutdown()
    if not ok: raise SystemExit(1)

if __name__ == '__main__': main()

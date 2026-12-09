"""Árvore reativa da missão com replanejamento e confirmação do avaliador."""
import json
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
import yaml

from .planejador_tarefas import planejar, world_to_map, map_to_world


class SequenciaComMemoria:
    """Controle de árvore: cada filho deve ter sucesso antes do próximo."""
    def __init__(self, children):
        self.children = children
        self.index = 0

    def tick(self):
        while self.index < len(self.children):
            status = self.children[self.index]()
            if status != 'SUCCESS':
                return status
            self.index += 1
        return 'SUCCESS'


class ArvoreMissao(Node):
    """Sequência com memória: prontidão → plano → (navegar, chegar, concluir)."""
    def __init__(self):
        super().__init__('arvore_missao')
        self.declare_parameter('timeout_navegacao', 180.0)
        self.declare_parameter('timeout_confirmacao', 10.0)
        path = get_package_share_directory('meu_robo_control') + '/config/transformacao_world_map.yaml'
        with open(path, encoding='utf-8') as f:
            transform = yaml.safe_load(f)
        self.tx, self.ty, self.yaw = (float(transform[k]) for k in ('x_m', 'y_m', 'yaw_rad'))
        self.pub = self.create_publisher(String, '/challenge04/commands', 10)
        self.create_subscription(String, '/challenge04/events', self.on_event, 50)
        latch = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/challenge04/score', self.on_score, latch)
        self.create_subscription(String, '/challenge04/mission', self.on_mission, latch)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latch)
        self.create_subscription(LaserScan, '/lidar_plugin/out', self.on_scan, qos_profile_sensor_data)
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.action = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.challenge_clients = {name: self.create_client(Trigger, '/challenge04/' + name)
                        for name in ('get_mission', 'get_task', 'start')}
        self.life = {name: self.create_client(GetState, '/' + name + '/get_state')
                     for name in ('map_server', 'amcl', 'bt_navigator')}
        self.guard = self.create_client(GetParameters, '/motion_noise_node/get_parameters')
        self.state = 'READY'; self.entered = time.monotonic(); self.future = None
        self.mission = None; self.order = []; self.current = None; self.goal = None
        self.arrived = False; self.nav_succeeded = False; self.map_received = False
        self.scan_stamp = None; self.dynamic = False; self.score = None
        self.completed_seen = set(); self.pending_goal = None; self.pending_result = None
        self.replan_from_complete = None
        self.shutdown_requested = False; self.cancel_future = None; self.late_goal_future = None
        self.tree = SequenciaComMemoria([self.prontidao, self.plano_inicial, self.executar_tarefas])
        self.create_timer(0.1, self.tick)
        self.get_logger().info('Árvore aguardando mapa, localização, Nav2 e avaliador.')

    def on_map(self, msg):
        self.map_received = msg.info.width > 0 and msg.info.height > 0 and msg.header.frame_id == 'map'

    def on_scan(self, msg):
        self.scan_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_mission(self, msg):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict) or data.get('phase') not in ('INITIAL', 'DYNAMIC'):
                raise ValueError('missão inválida')
        except (TypeError, ValueError):
            self.fail('Missão publicada contém JSON inválido'); return
        # No pré-voo, a consulta ao serviço reconhece uma prova já atualizada.
        if data['phase'] == 'DYNAMIC' and self.state not in ('READY', 'CHECK_LIFECYCLE', 'CHECK_GUARD'):
            self.begin_replan()

    def on_score(self, msg):
        try:
            score = json.loads(msg.data)
            if not isinstance(score, dict): raise ValueError('score não é objeto')
            self.score = score
        except (ValueError, TypeError):
            self.fail('Pontuação JSON inválida')

    def on_event(self, msg):
        try:
            event = json.loads(msg.data)
            if not isinstance(event, dict) or not isinstance(event.get('event'), str):
                raise ValueError('evento inválido')
        except (ValueError, TypeError):
            self.fail('Evento JSON inválido'); return
        kind = event['event']
        self.get_logger().info('Avaliador: ' + json.dumps(event, ensure_ascii=False))
        if kind == 'DYNAMIC_CHANGE':
            self.begin_replan()
        elif kind == 'FINISHED' and event.get('reason') == 'COMPLETED':
            score = event.get('score', {})
            if self.dynamic and not score.get('pending_tasks', ['desconhecido']) and set(score.get('completed_tasks', [])) >= self.completed_seen:
                self.transition('DONE'); self.shutdown_requested = True
            else:
                self.fail('Conclusão do avaliador sem confirmação coerente')
        elif kind in ('RESET', 'FINISHED') and self.state not in ('READY', 'DONE', 'FAILED'):
            self.fail('Avaliador informou ' + kind)
        elif kind == 'TASK_REJECTED' and self.state == 'REPLAN_WAIT_COMPLETE' and event.get('task_id') == self.replan_from_complete:
            self.get_logger().warn('Conclusão anterior à mudança rejeitada; consultando estado do avaliador.')
            self.transition('REPLAN_GET_MISSION')
        elif kind == 'TASK_COMPLETED' and self.state == 'REPLAN_WAIT_COMPLETE' and event.get('task_id') == self.replan_from_complete:
            self.completed_seen.add(event['task_id'])
            self.transition('REPLAN_GET_MISSION')
        elif kind in ('COMMAND_REJECTED', 'PLAN_REJECTED', 'PLAN_INVALID', 'NAVIGATION_REJECTED', 'TASK_REJECTED', 'REPLAN_ACK_REJECTED') and self.state not in ('READY', 'DONE', 'FAILED'):
            self.fail('Comando rejeitado: ' + json.dumps(event, ensure_ascii=False))
        elif kind == 'PLAN_ACCEPTED' and self.state == 'WAIT_PLAN' and event.get('phase') == 'INITIAL' and event.get('task_order') == self.order:
            self.transition('GET_TASK')
        elif kind == 'PLAN_ACCEPTED' and self.state == 'REPLAN_WAIT_PLAN' and event.get('phase') == 'DYNAMIC' and event.get('task_order') == self.order:
            self.command(action='replan_ack', reason='missão atualizada e plano pendente recalculado')
            self.transition('REPLAN_WAIT_ACK')
        elif kind == 'REPLAN_ACKNOWLEDGED' and self.state == 'REPLAN_WAIT_ACK':
            self.replan_from_complete = None
            self.transition('GET_TASK')
        elif kind == 'NAVIGATION_REQUESTED' and self.state == 'WAIT_NAV_ACK' and event.get('station') == self.current['station']:
            self.transition('SEND_GOAL')
        elif kind == 'ARRIVED' and self.current and event.get('station') == self.current['station'] and self.state in ('SEND_GOAL', 'WAIT_GOAL', 'NAVIGATING', 'WAIT_ARRIVAL'):
            self.arrived = True
        elif kind == 'TASK_COMPLETED' and self.state == 'WAIT_COMPLETE' and event.get('task_id') == self.current['id']:
            self.completed_seen.add(self.current['id'])
            self.order.pop(0); self.current = None; self.transition('GET_TASK')

    def begin_replan(self):
        if self.state in ('FAILED', 'DONE') or self.dynamic:
            return
        self.dynamic = True
        self.replan_from_complete = self.current['id'] if self.state == 'WAIT_COMPLETE' and self.current else None
        if self.state == 'WAIT_COMPLETE':
            self.transition('REPLAN_WAIT_COMPLETE')
        elif self.state == 'WAIT_GOAL':
            self.pending_goal = self.future
            self.transition('REPLAN_WAIT_GOAL')
        elif self.goal is not None:
            self.pending_result = self.future if self.state == 'NAVIGATING' else self.goal.get_result_async()
            self.request_cancel(self.goal)
            self.transition('REPLAN_WAIT_CANCEL')
        else:
            self.transition('REPLAN_GET_MISSION')

    def transition(self, state):
        self.state = state; self.entered = time.monotonic(); self.future = None
        self.get_logger().info('Árvore: ' + state)

    def fail(self, reason):
        if self.state in ('FAILED', 'DONE'): return
        self.get_logger().error(reason)
        if self.goal is not None:
            self.request_cancel(self.goal)
        elif self.state in ('WAIT_GOAL', 'REPLAN_WAIT_GOAL'):
            pending = self.pending_goal if self.state == 'REPLAN_WAIT_GOAL' else self.future
            if pending is not None:
                self.late_goal_future = pending
                pending.add_done_callback(self.cancel_late_goal)
        self.state = 'FAILED'; self.shutdown_requested = True

    def command(self, **kwargs):
        msg = String(); msg.data = json.dumps(kwargs); self.pub.publish(msg)

    def recent_pose(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if not self.map_received or not self.scan_stamp or now <= 0 or not -0.6 <= now-self.scan_stamp <= 1.0:
            return None
        try:
            tf = self.tf.lookup_transform('map', 'base_link', Time())
            stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
            if not -0.6 <= now-stamp <= 2.0: return None
            return tf.transform.translation.x, tf.transform.translation.y
        except TransformException:
            return None

    def call(self, client, req):
        if self.future is None:
            self.future = client.call_async(req); return None
        if not self.future.done(): return None
        result = self.future.result()
        if result is None: raise ValueError('Serviço falhou')
        return result

    def fase(self, states):
        if self.state == 'FAILED': return 'FAILURE'
        if self.state not in states: return 'SUCCESS'
        self.tick_tree()
        return 'FAILURE' if self.state == 'FAILED' else 'RUNNING'

    def prontidao(self):
        return self.fase({'READY', 'CHECK_LIFECYCLE', 'CHECK_GUARD'})

    def plano_inicial(self):
        return self.fase({'GET_MISSION', 'START', 'WAIT_PLAN'})

    def executar_tarefas(self):
        if self.state == 'DONE': return 'SUCCESS'
        return self.fase({'GET_TASK', 'WAIT_NAV_ACK', 'SEND_GOAL', 'WAIT_GOAL',
                          'NAVIGATING', 'WAIT_ARRIVAL', 'WAIT_COMPLETE', 'WAIT_DYNAMIC',
                          'REPLAN_WAIT_GOAL', 'REPLAN_WAIT_CANCEL', 'REPLAN_WAIT_COMPLETE', 'REPLAN_GET_MISSION',
                          'REPLAN_WAIT_PLAN', 'REPLAN_WAIT_ACK'})

    def tick(self):
        try:
            self.tree.tick()
        except Exception as e:
            self.fail('Falha na árvore: ' + str(e))

    def tick_tree(self):
        if self.state in ('FAILED', 'DONE'): return
        elapsed = time.monotonic() - self.entered
        if self.state not in ('READY', 'NAVIGATING', 'WAIT_GOAL', 'WAIT_DYNAMIC', 'REPLAN_WAIT_GOAL', 'REPLAN_WAIT_CANCEL') and elapsed > float(self.get_parameter('timeout_confirmacao').value):
            raise ValueError('Timeout no estado ' + self.state)
        if self.state == 'READY':
            if not self.recent_pose() or not self.action.server_is_ready() or not all(c.service_is_ready() for c in list(self.challenge_clients.values()) + list(self.life.values()) + [self.guard]) or self.pub.get_subscription_count() < 1:
                return
            self.lifecycle_names = iter(self.life); self.transition('CHECK_LIFECYCLE')
            self.check_name = next(self.lifecycle_names); return
        if self.state == 'CHECK_LIFECYCLE':
            result = self.call(self.life[self.check_name], GetState.Request())
            if result is None: return
            if result.current_state.label != 'active':
                self.get_logger().info(self.check_name + ' ainda não está ativo; aguardando.')
                self.transition('READY'); return
            self.check_name = next(self.lifecycle_names, None)
            if self.check_name is None: self.transition('CHECK_GUARD')
            else: self.future = None
            return
        if self.state == 'CHECK_GUARD':
            req = GetParameters.Request(); req.names = ['nav2_exclusive_guard']
            result = self.call(self.guard, req)
            if result is None: return
            if len(result.values) != 1 or not result.values[0].bool_value: raise ValueError('Proteção de comandos inativa')
            self.transition('GET_MISSION'); return
        if self.state == 'WAIT_DYNAMIC':
            return
        if self.state == 'REPLAN_WAIT_GOAL':
            if self.pending_goal.done():
                self.goal = self.pending_goal.result(); self.pending_goal = None
                if self.goal is None or not self.goal.accepted:
                    self.goal = None; self.transition('REPLAN_GET_MISSION'); return
                self.pending_result = self.goal.get_result_async()
                self.request_cancel(self.goal)
                self.transition('REPLAN_WAIT_CANCEL'); return
            if elapsed > float(self.get_parameter('timeout_confirmacao').value):
                raise ValueError('Timeout aguardando aceite de meta afetada')
            return
        if self.state == 'REPLAN_WAIT_CANCEL':
            if self.pending_result is not None and self.pending_result.done():
                result = self.pending_result.result()
                if result is None or result.status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED):
                    raise ValueError('Estado terminal da meta anterior não confirmado')
                self.goal = None; self.pending_result = None
                self.transition('REPLAN_GET_MISSION'); return
            if self.cancel_future is not None and self.cancel_future.done():
                response = self.cancel_future.result()
                if response is None or not response.goals_canceling:
                    raise ValueError('Nav2 rejeitou cancelamento da meta ativa')
            if elapsed > float(self.get_parameter('timeout_confirmacao').value):
                raise ValueError('Cancelamento da meta anterior não terminou')
            return
        if self.state == 'REPLAN_GET_MISSION':
            result = self.call(self.challenge_clients['get_mission'], Trigger.Request())
            if result is None: return
            if not result.success: raise ValueError('Não foi possível obter missão atualizada')
            data = json.loads(result.message)
            if data.get('phase') != 'DYNAMIC': raise ValueError('Missão atualizada ainda não disponível')
            if not self.completed_seen.issubset(set(data['completed_tasks'])):
                raise ValueError('Missão atualizada perdeu tarefas confirmadas')
            pose = self.recent_pose()
            if pose is None: raise ValueError('Localização indisponível para replanejar')
            self.order, cost = planejar(data, map_to_world(*pose, self.tx, self.ty, self.yaw))
            self.mission = data; self.current = None; self.arrived = False; self.nav_succeeded = False
            self.get_logger().info('Novo plano ótimo: %s; distância %.3f m' % (self.order, cost))
            self.command(action='submit_plan', task_order=self.order)
            self.transition('REPLAN_WAIT_PLAN'); return
        if self.state in ('GET_MISSION', 'GET_TASK'):
            name = 'get_mission' if self.state == 'GET_MISSION' else 'get_task'
            result = self.call(self.challenge_clients[name], Trigger.Request())
            if result is None: return
            if not result.success: raise ValueError(name + ': ' + result.message)
            data = json.loads(result.message)
            pose = self.recent_pose()
            if pose is None: raise ValueError('Mapa, TF ou LiDAR antigo')
            order, cost = planejar(data, map_to_world(*pose, self.tx, self.ty, self.yaw))
            if data.get('phase') == 'DYNAMIC' and not self.dynamic:
                self.begin_replan(); return
            if data.get('phase') != ('DYNAMIC' if self.dynamic else 'INITIAL'):
                raise ValueError('Versão da missão não corresponde ao plano')
            if self.state == 'GET_MISSION':
                self.mission, self.order = data, order
                self.completed_seen = set(data['completed_tasks'])
                self.get_logger().info('Plano ótimo: %s; distância %.3f m' % (order, cost))
                self.transition('START')
            else:
                self.mission = data
                if not self.order:
                    if order: raise ValueError('Plano não cobre tarefas pendentes')
                    if not self.dynamic:
                        self.transition('WAIT_DYNAMIC'); return
                    self.transition('DONE'); self.shutdown_requested = True; return
                if set(self.order) != set(order): raise ValueError('Missão mudou durante execução')
                if self.order[0] not in data['ready_tasks']: raise ValueError('Próxima tarefa não está pronta')
                self.current = next(t for t in data['tasks'] if t['id'] == self.order[0])
                if self.current['station'] in data['blocked_stations']:
                    raise ValueError('Estação da próxima tarefa está bloqueada')
                self.arrived = False; self.nav_succeeded = False
                self.command(action='navigate', station=self.current['station']); self.transition('WAIT_NAV_ACK')
            return
        if self.state == 'START':
            if self.recent_pose() is None: raise ValueError('Localização deixou de estar pronta')
            result = self.call(self.challenge_clients['start'], Trigger.Request())
            if result is None: return
            if not result.success: raise ValueError('Não iniciou: ' + result.message)
            self.command(action='submit_plan', task_order=self.order); self.transition('WAIT_PLAN'); return
        if self.state == 'SEND_GOAL':
            if self.recent_pose() is None: raise ValueError('Localização indisponível antes da meta')
            p = self.mission['stations'][self.current['station']]
            x, y = world_to_map(float(p['x']), float(p['y']), self.tx, self.ty, self.yaw)
            goal = NavigateToPose.Goal(); goal.pose = PoseStamped()
            goal.pose.header.frame_id = 'map'; goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = x; goal.pose.pose.position.y = y
            goal.pose.pose.orientation.w = 1.0
            self.future = self.action.send_goal_async(goal); self.state = 'WAIT_GOAL'; self.entered = time.monotonic(); return
        if self.state == 'WAIT_GOAL':
            if self.future.done():
                self.goal = self.future.result()
                if self.goal is None or not self.goal.accepted:
                    self.goal = None
                    raise ValueError('Meta Nav2 rejeitada')
                self.future = self.goal.get_result_async(); self.state = 'NAVIGATING'; self.entered = time.monotonic()
            elif elapsed > self.get_parameter('timeout_confirmacao').value:
                # A resposta tardia ainda pode aceitar a meta: cancelar quando ela chegar.
                raise ValueError('Timeout aguardando aceite da meta')
            return
        if self.state == 'NAVIGATING':
            if self.future.done():
                result = self.future.result()
                if result is None: raise ValueError('Resultado de navegação indisponível')
                if result.status != GoalStatus.STATUS_SUCCEEDED:
                    self.goal = None
                    raise ValueError('Navegação falhou ou foi cancelada')
                self.goal = None; self.nav_succeeded = True; self.transition('WAIT_ARRIVAL')
            elif elapsed > self.get_parameter('timeout_navegacao').value: raise ValueError('Timeout de navegação')
            return
        if self.state == 'WAIT_ARRIVAL' and self.arrived and self.nav_succeeded:
            self.command(action='complete', task_id=self.current['id']); self.transition('WAIT_COMPLETE'); return
        if elapsed > float(self.get_parameter('timeout_confirmacao').value):
            raise ValueError('Timeout no estado ' + self.state)

    def request_cancel(self, handle):
        self.cancel_future = handle.cancel_goal_async()
        self.cancel_future.add_done_callback(self.report_cancel)

    def report_cancel(self, future):
        try:
            result = future.result()
            if result and result.goals_canceling:
                self.get_logger().info('Nav2 confirmou a solicitação de cancelamento.')
            else:
                self.get_logger().error('Nav2 não confirmou cancelamento; confira a navegação imediatamente.')
        except Exception as e:
            self.get_logger().error('Falha no cancelamento Nav2: ' + str(e))

    def cancel_late_goal(self, future):
        try:
            handle = future.result()
            if handle and handle.accepted: self.request_cancel(handle)
        except Exception as e:
            self.get_logger().error('Não foi possível cancelar meta tardia: ' + str(e))


def aguardar_cancelamento(node):
    # Após timeout de aceite, o servidor ainda pode aceitar e executar a meta.
    # Manter o cliente vivo evita abandonar uma meta que apareça tardiamente.
    deadline = time.monotonic() + 8.0
    warned = False
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        late_pending = node.late_goal_future is not None and not node.late_goal_future.done()
        cancel_pending = node.cancel_future is not None and not node.cancel_future.done()
        if not late_pending and not cancel_pending:
            return
        if time.monotonic() >= deadline:
            if late_pending:
                if not warned:
                    node.get_logger().error('Nav2 ainda não respondeu à meta; mantendo o cliente ativo para cancelar um aceite tardio.')
                    warned = True
            else:
                node.get_logger().error('Nav2 não confirmou o cancelamento; confira e pare a navegação imediatamente.')
                return


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO); node = ArvoreMissao()
    try:
        while rclpy.ok() and not node.shutdown_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.state == 'FAILED':
            aguardar_cancelamento(node)
    except KeyboardInterrupt:
        node.fail('Interrompido pelo usuário')
        try:
            aguardar_cancelamento(node)
        except KeyboardInterrupt:
            node.get_logger().error('Encerramento forçado: confirme a parada do Nav2.')
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    if node.state == 'FAILED':
        raise SystemExit(1)

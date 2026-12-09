"""Integração ROS: avaliador real, Nav2 e sensores simulados, sem Gazebo."""
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Pose
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock
from lifecycle_msgs.srv import GetState
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterValue, ParameterType
from tf2_ros import TransformBroadcaster
from warehouse_task_challenge.evaluator import WarehouseEvaluator
from meu_robo_control.arvore_missao import ArvoreMissao
from meu_robo_control.planejador_tarefas import map_to_world, world_to_map


class Fake(Node):
    def __init__(self):
        super().__init__('infra_teste'); self.set_parameters([Parameter('use_sim_time', value=False)]); self.xy = (0., 0.); self.events=[]
        self.clock_pub=self.create_publisher(Clock,'/clock',10)
        self.model_pub=self.create_publisher(ModelStates,'/gazebo/model_states',10)
        self.scan_pub=self.create_publisher(LaserScan,'/lidar_plugin/out',10)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub=self.create_publisher(OccupancyGrid,'/map',qos)
        self.tf=TransformBroadcaster(self)
        for n in ('map_server','amcl','bt_navigator'):
            self.create_service(GetState,'/'+n+'/get_state',self.active)
        self.create_service(GetParameters,'/motion_noise_node/get_parameters',self.guard)
        self.action=ActionServer(self,NavigateToPose,'/navigate_to_pose',execute_callback=self.execute,callback_group=ReentrantCallbackGroup())
        from std_msgs.msg import String
        self.create_subscription(String,'/challenge04/events',self.record_event,50)
        self.create_timer(.05,self.publish)

    def record_event(self, msg):
        try: self.events.append(json.loads(msg.data))
        except ValueError: self.events.append({'invalid': msg.data})

    def active(self,req,res): res.current_state.label='active'; return res
    def guard(self,req,res): res.values=[ParameterValue(type=ParameterType.PARAMETER_BOOL,bool_value=True)]; return res
    def publish(self):
        t=time.time(); stamp=rclpy.time.Time(seconds=t).to_msg(); c=Clock(); c.clock=stamp; self.clock_pub.publish(c)
        m=ModelStates(); m.name=['meu_robo']; p=Pose(); p.position.x,p.position.y=self.xy; m.pose=[p]; self.model_pub.publish(m)
        scan=LaserScan(); scan.header.stamp=stamp; scan.header.frame_id='lidar_link'; self.scan_pub.publish(scan)
        grid=OccupancyGrid(); grid.header.frame_id='map'; grid.info.width=1; grid.info.height=1; grid.info.resolution=1.; grid.data=[0]; self.map_pub.publish(grid)
        tx,ty=world_to_map(*self.xy,1.77046603,2.45842647,-.15848016)
        tr=TransformStamped(); tr.header.stamp=stamp; tr.header.frame_id='map'; tr.child_frame_id='base_link'; tr.transform.translation.x=tx; tr.transform.translation.y=ty; tr.transform.rotation.w=1.; self.tf.sendTransform(tr)
    def execute(self,handle):
        p=handle.request.pose.pose.position
        self.xy=map_to_world(p.x,p.y,1.77046603,2.45842647,-.15848016)
        time.sleep(.4)
        handle.succeed(); return NavigateToPose.Result()


def main():
    rclpy.init(); root=Path(__file__).resolve().parents[2]
    # Evaluator declares these params; override through ROS command-line arguments.
    ev=WarehouseEvaluator(); fake=Fake(); tree=ArvoreMissao()
    ex=MultiThreadedExecutor(num_threads=5)
    for n in (ev,fake,tree): ex.add_node(n)
    import threading
    th=threading.Thread(target=ex.spin,daemon=True); th.start()
    deadline=time.monotonic()+30
    while time.monotonic()<deadline and tree.state not in ('WAIT_DYNAMIC','FAILED'): time.sleep(.1)
    time.sleep(.4)
    report={'state':tree.state,'completed':sorted(ev.completed),'events':fake.events,'initial_plan_valid':ev.initial_plan_valid,'initial_route_ratio':ev.initial_route_ratio}
    print('REPORT '+json.dumps(report,ensure_ascii=False))
    ok=tree.state=='WAIT_DYNAMIC' and len(ev.completed)==5 and ev.initial_plan_valid and (ev.initial_route_ratio or 0)>0.999
    ex.shutdown(); [n.destroy_node() for n in (tree,fake,ev)]; rclpy.shutdown()
    if not ok: raise SystemExit(1)

if __name__=='__main__': main()

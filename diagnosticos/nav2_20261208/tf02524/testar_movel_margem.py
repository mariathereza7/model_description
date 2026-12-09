import sys
import time,math,json,rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Pose,Twist
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
model=sys.argv[1]
rclpy.init();n=Node('teste_obstaculo_movel',parameter_overrides=[Parameter('use_sim_time',value=True)]);d={};samples=[]
def state(m):
 for name,key in [('meu_robo','robot'),(model,'cart')]:
  if name in m.name:d[key]=m.pose[m.name.index(name)]
n.create_subscription(ModelStates,'/gazebo/model_states',state,10)
n.create_subscription(LaserScan,'/lidar_plugin/out',lambda m:d.update(scan=m),qos_profile_sensor_data)
n.create_subscription(Twist,'/cmd_vel',lambda m:d.update(cmd=(m.linear.x,m.angular.z)),10)
svc=n.create_client(SetEntityState,'/gazebo/set_entity_state');ac=ActionClient(n,NavigateToPose,'/navigate_to_pose')
def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def pump(t):
 end=time.monotonic()+t
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
def send_pose(p):
 req=SetEntityState.Request();req.state.name=model;req.state.reference_frame='world';req.state.pose=p;future=svc.call_async(req);rclpy.spin_until_future_complete(n,future,timeout_sec=3)
 return future.done() and future.result() is not None and future.result().success
if not svc.wait_for_service(timeout_sec=8) or not ac.wait_for_server(timeout_sec=8):raise RuntimeError('Serviços indisponíveis')
pump(3)
if not all(k in d for k in ('robot','cart','scan')):raise RuntimeError('Sem dados')
r=d['robot'];original=d['cart'];start=(r.position.x,r.position.y);heading=yaw(r.orientation);cx=start[0]+1.45*math.cos(heading);cy=start[1]+1.45*math.sin(heading);obj=Pose();obj.position.x=cx;obj.position.y=cy;obj.position.z=.48 if model.endswith('drum_1') else .53;obj.orientation.w=1.;result={'status':'nao_iniciado','goal_result':None,'samples':samples,'cart_center_initial':[cx,cy]};handle=None
try:
 if not send_pose(obj):raise RuntimeError('Não foi possível posicionar carrinho')
 pump(4)
 # Goal 2.0 m ahead, converted from world using the experimentally calibrated relation.
 wx=start[0]+2.0*math.cos(heading);wy=start[1]+2.0*math.sin(heading);a=-.15848016;c=math.cos(a);s=math.sin(a);goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=n.get_clock().now().to_msg();goal.pose.pose.position.x=1.77046603+c*wx-s*wy;goal.pose.pose.position.y=2.45842647+s*wx+c*wy;goal.pose.pose.orientation.z=math.sin((heading+a)/2);goal.pose.pose.orientation.w=math.cos((heading+a)/2);result['goal_map']=[goal.pose.pose.position.x,goal.pose.pose.position.y,heading+a]
 f=ac.send_goal_async(goal);rclpy.spin_until_future_complete(n,f,timeout_sec=5);handle=f.result()
 if handle is None or not handle.accepted:raise RuntimeError('Meta recusada')
 rf=handle.get_result_async();start_wall=time.monotonic();nextmove=0;lastsample=0;result['status']='em_execucao';cancel_reason=None
 while time.monotonic()-start_wall<30 and not rf.done():
  rclpy.spin_once(n,timeout_sec=.05);now=time.monotonic();elapsed=now-start_wall
  if elapsed>=nextmove:
   # move transversely by at most 0.35 m at 0.15 m/s
   offset=.35*math.sin(elapsed*.43);obj.position.x=cx-offset*math.sin(heading);obj.position.y=cy+offset*math.cos(heading)
   if not send_pose(obj):cancel_reason='falha_movimento_obstaculo';break
   nextmove=elapsed+.45
  if all(k in d for k in ('robot','cart','scan')):
   rr=d['robot'].position;oo=d['cart'].position;separation=math.hypot(rr.x-oo.x,rr.y-oo.y);scan=d['scan'];front=[v for i,v in enumerate(scan.ranges) if abs(scan.angle_min+i*scan.angle_increment)<.4 and math.isfinite(v) and scan.range_min<=v<=scan.range_max];minfront=min(front) if front else None
   if elapsed-lastsample>.35:samples.append({'t':elapsed,'robot':[rr.x,rr.y],'cart':[oo.x,oo.y],'dist_centros':separation,'frente':minfront,'cmd':d.get('cmd')});lastsample=elapsed
   if separation<.90 or (minfront is not None and minfront<.30):cancel_reason='margem_seguranca';break
 if not rf.done():
  cf=handle.cancel_goal_async();rclpy.spin_until_future_complete(n,cf,timeout_sec=5);result['cancel_ack']=bool(cf.done() and cf.result() and cf.result().goals_canceling);rclpy.spin_until_future_complete(n,rf,timeout_sec=5);result['status']=cancel_reason or 'timeout_cancelado'
 else:result['status']='finalizado'
 if rf.done() and rf.result() is not None:result['goal_result']=rf.result().status
 pump(2)
finally:
 result['end_cmd']=d.get('cmd');send_pose(original);open('/tmp/nav2_movel_margem_'+model+'.json','w').write(json.dumps(result,indent=2));print('status',result['status'],'goal',result['goal_result'],'amostras',len(samples),'min_dist',min((v['dist_centros'] for v in samples),default=None),'min_frente',min((v['frente'] for v in samples if v['frente'] is not None),default=None),'cmd',result['end_cmd'],flush=True);n.destroy_node();rclpy.shutdown()

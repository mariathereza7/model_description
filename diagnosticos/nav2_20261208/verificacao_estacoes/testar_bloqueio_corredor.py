import json,time,math,rclpy
from pathlib import Path
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist,Pose,PoseWithCovarianceStamped
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
rclpy.init();n=Node('teste_espera_corredor',parameter_overrides=[Parameter('use_sim_time',value=True)]);ac=ActionClient(n,NavigateToPose,'/navigate_to_pose');svc=n.create_client(SetEntityState,'/gazebo/set_entity_state');init=n.create_publisher(PoseWithCovarianceStamped,'/initialpose',10);d={};samples=[]
def state(m):d['models']=m;d['modelwall']=time.monotonic()
n.create_subscription(ModelStates,'/gazebo/model_states',state,10);n.create_subscription(Twist,'/cmd_vel',lambda m:d.update(cmd=[m.linear.x,m.angular.z]),10);n.create_subscription(LaserScan,'/lidar_plugin/out',lambda m:d.update(scan=m,scanwall=time.monotonic()),qos_profile_sensor_data)
def now():return n.get_clock().now().nanoseconds*1e-9
def wait(s):
 end=time.monotonic()+s
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.03)
def model(name):m=d['models'];return m.pose[m.name.index(name)]
def setpose(name,p):
 r=SetEntityState.Request();r.state.name=name;r.state.reference_frame='world';r.state.pose=p;f=svc.call_async(r);rclpy.spin_until_future_complete(n,f,timeout_sec=3);return f.done() and f.result() is not None and f.result().success
def mon():
 valid=[]
 for p in (Path('/tmp/nav2_tambor_status1.json'),Path('/tmp/nav2_tambor_status2.json')):
  try:
   x=json.loads(p.read_text())
   if x['hits']>0:return x
   if time.time()-x['wall']<=6 and x['pairs']>0:valid.append(x)
  except (OSError,ValueError,KeyError):pass
 return valid[0] if valid else None
def trans(x,y):
 a=-.15848016;c,s=math.cos(a),math.sin(a);return (1.77046603+c*x-s*y,2.45842647+s*x+c*y)
if not svc.wait_for_service(timeout_sec=8) or not ac.wait_for_server(timeout_sec=8):raise RuntimeError('Serviços indisponíveis')
wait(3);names=['challenge04_dynamic_cart_1','challenge04_dynamic_cart_2'];orig={k:model(k) for k in names};result={'samples':samples};h=None;rf=None
try:
 robot=Pose();robot.position.x=3.8;robot.position.y=-2.;robot.position.z=.04;robot.orientation.z=math.sin(-math.pi/4);robot.orientation.w=math.cos(-math.pi/4)
 if not setpose('meu_robo',robot):raise RuntimeError('Falha pose robô')
 wait(2);mx,my=trans(3.8,-2.);ang=-math.pi/2-.15848016;p=PoseWithCovarianceStamped();p.header.frame_id='map';p.header.stamp=n.get_clock().now().to_msg();p.pose.pose.position.x=mx;p.pose.pose.position.y=my;p.pose.pose.orientation.z=math.sin(ang/2);p.pose.pose.orientation.w=math.cos(ang/2);p.pose.covariance[0]=p.pose.covariance[7]=.04;p.pose.covariance[35]=.03;init.publish(p);wait(3)
 obstacles=[]
 for name,x,z in [(names[0],3.26,.5),(names[1],4.23,.53)]:
  v=Pose();v.position.x=x;v.position.y=-3.5;v.position.z=z;v.orientation.w=1.
  if not setpose(name,v):raise RuntimeError('Falha posicionar obstáculo')
  obstacles.append(v)
 wait(3);m=mon()
 if m is None or m['hits']>0:raise RuntimeError('Monitor indisponível ou contato inicial')
 gx,gy=trans(3.8,-5.);g=NavigateToPose.Goal();g.pose.header.frame_id='map';g.pose.header.stamp=n.get_clock().now().to_msg();g.pose.pose.position.x=gx;g.pose.pose.position.y=gy;g.pose.pose.orientation.z=math.sin(ang/2);g.pose.pose.orientation.w=math.cos(ang/2);f=ac.send_goal_async(g);rclpy.spin_until_future_complete(n,f,timeout_sec=6);h=f.result() if f.done() else None
 if not h or not h.accepted:raise RuntimeError('Meta não aceita')
 rf=h.get_result_async();start=time.monotonic();sim=now();tick=0;move_tick=0;reason=None
 while not rf.done() and time.monotonic()-start<75:
  rclpy.spin_once(n,timeout_sec=.03);elapsed=time.monotonic()-start;se=max(0,now()-sim);m=mon()
  if m is None:reason='monitor_indisponivel';break
  if m['hits']>0:reason='contato_detectado';break
  if time.monotonic()-d.get('scanwall',0)>2:reason='scan_desatualizado';break
  if elapsed>=move_tick:
   # Obstacles hold the corridor for 10 simulation seconds, then advance away.
   dy=min(3.5,.35*max(0,se-10.))
   for name,v in zip(names,obstacles):
    v.position.y=-3.5-dy
    if not setpose(name,v):reason='falha_mover_obstaculo';break
   move_tick=elapsed+.3
   if reason:break
  robot=model('meu_robo');scan=d['scan'];front=[r for i,r in enumerate(scan.ranges) if abs(scan.angle_min+i*scan.angle_increment)<.4 and math.isfinite(r) and scan.range_min<=r<=scan.range_max]
  if elapsed>=tick:
   samples.append({'wall_s':elapsed,'sim_s':se,'world':[robot.position.x,robot.position.y],'cmd':d.get('cmd'),'front':min(front) if front else None,'obstacle_y':-3.5-min(3.5,.35*max(0,se-10.)),'contacts':m['hits']});tick=elapsed+.2
  if front and min(front)<.25:reason='proximidade_preventiva';break
 if not rf.done():
  cf=h.cancel_goal_async();rclpy.spin_until_future_complete(n,cf,timeout_sec=5);rclpy.spin_until_future_complete(n,rf,timeout_sec=5);result['cancel_ack']=bool(cf.done() and cf.result() and cf.result().goals_canceling);result['motivo']=reason or 'timeout'
 else:result['motivo']='acao_terminou'
 result['status']=rf.result().status if rf.done() and rf.result() else None;wait(2);r=model('meu_robo');result['erro_real_m']=math.hypot(r.position.x-3.8,r.position.y+5.);result['cmd_final']=d.get('cmd');result['contatos']=mon()
except Exception as e:
 result['motivo']='erro_teste';result['erro']=str(e)
 if h and rf and not rf.done():
  cf=h.cancel_goal_async();rclpy.spin_until_future_complete(n,cf,timeout_sec=5)
finally:
 for name,p in orig.items():setpose(name,p)
 Path('/tmp/nav2_espera_corredor.json').write_text(json.dumps(result,indent=2));print('RESULTADO',result.get('motivo'),'status',result.get('status'),'erro',result.get('erro_real_m'),'contato',result.get('contatos'),'amostras',len(samples),flush=True);n.destroy_node();rclpy.shutdown()

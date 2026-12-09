import json,time,math,rclpy
from pathlib import Path
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Twist
from gazebo_msgs.msg import ModelStates
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer,TransformListener
rclpy.init();n=Node('teste_estacoes_nav2',parameter_overrides=[Parameter('use_sim_time',value=True)]);ac=ActionClient(n,NavigateToPose,'/navigate_to_pose');tf=Buffer();listener=TransformListener(tf,n);d={};results=[];samples=[];contact=Path('/tmp/nav2_contact_status.json');out=Path('/tmp/nav2_estacoes_92.json')
def state(m):
 if 'meu_robo' in m.name:d['world']=m.pose[m.name.index('meu_robo')];d['world_wall']=time.monotonic()
n.create_subscription(ModelStates,'/gazebo/model_states',state,10);n.create_subscription(LaserScan,'/lidar_plugin/out',lambda m:d.update(scan=m,scan_wall=time.monotonic()),qos_profile_sensor_data);n.create_subscription(Twist,'/cmd_vel',lambda m:d.update(cmd=[m.linear.x,m.angular.z]),10)
converted=json.load(open('diagnosticos/localizacao_20261208/estacoes_convertidas.json'))['estacoes'];world=json.load(open('src/warehouse_task_challenge/config/stations.json'));tx,ty,angle=1.77046603,2.45842647,-.15848016;c=math.cos(angle);s=math.sin(angle)
def save():out.write_text(json.dumps({'resultados':results,'amostras':samples},indent=2))
def contact_state():
 try:
  a=json.loads(contact.read_text());return a if time.time()-a['wall']<3 and a['pairs']>0 else None
 except (OSError,ValueError,KeyError):return None
def safety():
 st=contact_state()
 if st is None:return 'monitor_contato_indisponivel'
 if st['hits']>0:return 'contato_detectado'
 if 'world' not in d or time.monotonic()-d.get('world_wall',0)>2:return 'sem_estado'
 if 'scan' not in d or time.monotonic()-d.get('scan_wall',0)>2:return 'scan_desatualizado'
 try:t=tf.lookup_transform('map','base_link',Time())
 except Exception:return 'sem_tf'
 now=n.get_clock().now().nanoseconds*1e-9;stamp=t.header.stamp.sec+t.header.stamp.nanosec/1e9
 if not -.6<=now-stamp<=2:return 'tf_antiga'
 p=d['world'].position;mx=tx+c*p.x-s*p.y;my=ty+s*p.x+c*p.y;err=math.hypot(t.transform.translation.x-mx,t.transform.translation.y-my)
 if err>.5:return 'erro_localizacao'
 sc=d['scan'];front=[r for i,r in enumerate(sc.ranges) if abs(sc.angle_min+i*sc.angle_increment)<.4 and math.isfinite(r) and sc.range_min<=r<=sc.range_max]
 if not front:return 'sem_scan_frontal'
 if min(front)<.24:return 'distancia_frontal_critica'
 return None
if not ac.wait_for_server(timeout_sec=8):raise RuntimeError('Nav2 indisponível')
end=time.monotonic()+4
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
if safety():raise RuntimeError('Pré-verificação: '+safety())
for name in ('AUDIT','RACK_B','RACK_C','RACK_D','PACK_B','PACK_A','RACK_A','HOME'):
 p=converted[name];g=NavigateToPose.Goal();g.pose.header.frame_id='map';g.pose.header.stamp=n.get_clock().now().to_msg();g.pose.pose.position.x=float(p['x']);g.pose.pose.position.y=float(p['y']);g.pose.pose.orientation.z=math.sin(angle/2);g.pose.pose.orientation.w=math.cos(angle/2)
 f=ac.send_goal_async(g);rclpy.spin_until_future_complete(n,f,timeout_sec=8)
 if not f.done() or f.result() is None or not f.result().accepted:
  results.append({'estacao':name,'status':'nao_aceita'});save();continue
 h=f.result();rf=h.get_result_async();start=time.monotonic();tick=0;reason=None;print('INICIO',name,flush=True)
 while not rf.done() and time.monotonic()-start<105:
  rclpy.spin_once(n,timeout_sec=.05);now=time.monotonic()
  if now>=tick:
   reason=safety()
   if reason:break
   q=d['world'].position;samples.append({'estacao':name,'t':now-start,'world':[q.x,q.y],'cmd':d.get('cmd'),'contato':contact_state()['hits']});tick=now+.5
 if not rf.done():
  cf=h.cancel_goal_async();rclpy.spin_until_future_complete(n,cf,timeout_sec=5);rclpy.spin_until_future_complete(n,rf,timeout_sec=5)
  if not reason:reason='timeout'
 end=time.monotonic()+2
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
 p0=d['world'].position;err=math.hypot(p0.x-world[name]['x'],p0.y-world[name]['y']);status=rf.result().status if rf.done() and rf.result() else None;result={'estacao':name,'status':status,'interrupcao':reason,'world_final':[p0.x,p0.y],'erro_real_m':err,'tempo_s':time.monotonic()-start};results.append(result);save();print('RESULTADO',json.dumps(result),flush=True)
 if reason and reason!='timeout':break
n.destroy_node();rclpy.shutdown()

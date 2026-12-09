import json,time,math,rclpy
from pathlib import Path
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist
from gazebo_msgs.msg import ModelStates
from nav2_msgs.action import NavigateToPose
rclpy.init();n=Node('publicador_concorrente_teste',parameter_overrides=[Parameter('use_sim_time',value=True)]);ac=ActionClient(n,NavigateToPose,'/navigate_to_pose');d={};samples=[]
def world(m):
 if 'meu_robo' in m.name:d['world']=m.pose[m.name.index('meu_robo')]
n.create_subscription(ModelStates,'/gazebo/model_states',world,10)
n.create_subscription(Twist,'/diff_drive_base_controller/cmd_vel_unstamped',lambda m:d.update(out=[m.linear.x,m.angular.z]),10)
if not ac.wait_for_server(timeout_sec=8):raise RuntimeError('Nav2 indisponível')
g=NavigateToPose.Goal();g.pose.header.frame_id='map';g.pose.pose.position.x=3.;g.pose.pose.position.y=2.26;g.pose.pose.orientation.z=math.sin(-.1585/2);g.pose.pose.orientation.w=math.cos(-.1585/2);f=ac.send_goal_async(g);rclpy.spin_until_future_complete(n,f,timeout_sec=5);h=f.result()
if not h or not h.accepted:raise RuntimeError('Meta recusada')
rf=h.get_result_async();start=time.monotonic();rogue=None;nextpub=0;lastsample=0;reason='terminado';contact=Path('/tmp/nav2_contact_status.json')
try:
 while time.monotonic()-start<9 and not rf.done():
  rclpy.spin_once(n,timeout_sec=.03);t=time.monotonic()-start
  if contact.exists():
   st=json.loads(contact.read_text());
   if time.time()-st['wall']>2 or st['hits']>0:reason='contato_ou_monitor_desatualizado';break
  else:reason='monitor_ausente';break
  if t>=3 and rogue is None:rogue=n.create_publisher(Twist,'/cmd_vel',10);print('Publicador concorrente iniciado',flush=True)
  if rogue and t>=nextpub:
   x=Twist();x.linear.x=.3;rogue.publish(x);nextpub=t+.1
  if t-lastsample>.15 and 'world' in d:
   p=d['world'].position;samples.append({'t':t,'world':[p.x,p.y],'out':d.get('out'),'conflito':rogue is not None});lastsample=t
finally:
 if h.accepted and not rf.done():
  cf=h.cancel_goal_async();rclpy.spin_until_future_complete(n,cf,timeout_sec=5);rclpy.spin_until_future_complete(n,rf,timeout_sec=5)
 if rogue:n.destroy_publisher(rogue)
 end=time.monotonic()+2
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
 result={'motivo':reason,'status_goal':rf.result().status if rf.done() and rf.result() else None,'samples':samples};open('/tmp/nav2_guard_92.json','w').write(json.dumps(result,indent=2));print('FIM',reason,'status',result['status_goal'],'amostras',len(samples));n.destroy_node();rclpy.shutdown()

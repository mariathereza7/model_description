import math,time,json,rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
rclpy.init();n=Node('teste_rota_invalida',parameter_overrides=[Parameter('use_sim_time',value=True)]);a=ActionClient(n,NavigateToPose,'/navigate_to_pose');cmd=[]
n.create_subscription(Twist,'/cmd_vel',lambda m:cmd.append([time.monotonic(),m.linear.x,m.angular.z]),10)
if not a.wait_for_server(timeout_sec=8):raise RuntimeError('Nav2 indisponível')
g=NavigateToPose.Goal();g.pose.header.frame_id='map';g.pose.pose.position.x=50.;g.pose.pose.position.y=50.;g.pose.pose.orientation.w=1.;f=a.send_goal_async(g);rclpy.spin_until_future_complete(n,f,timeout_sec=5);h=f.result()
if not h or not h.accepted:raise RuntimeError('Meta não aceita')
r=h.get_result_async();end=time.monotonic()+28
while not r.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
external_cancel=not r.done()
if external_cancel:
 cf=h.cancel_goal_async();rclpy.spin_until_future_complete(n,cf,timeout_sec=5);rclpy.spin_until_future_complete(n,r,timeout_sec=5)
end=time.monotonic()+3
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
result={'status':r.result().status if r.done() and r.result() else None,'cancelado_pelo_teste':external_cancel,'comandos_ultimos':cmd[-10:],'negativos':sum(1 for _,x,_ in cmd if x<-.001),'amostras':len(cmd)};print(json.dumps(result,indent=2));open('/tmp/nav2_rota_falha_93.json','w').write(json.dumps(result,indent=2));n.destroy_node();rclpy.shutdown()

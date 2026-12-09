import time,json,math,rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Twist
from gazebo_msgs.msg import ModelStates
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer,TransformListener
rclpy.init();n=Node('monitor_nav2_teste',parameter_overrides=[Parameter('use_sim_time',value=True)]);b=Buffer();l=TransformListener(b,n);d={};out=[]
def state(m):
 if 'meu_robo' in m.name:d['world']=m.pose[m.name.index('meu_robo')]
n.create_subscription(ModelStates,'/gazebo/model_states',state,10)
n.create_subscription(Twist,'/cmd_vel',lambda m:d.update(cmd=[m.linear.x,m.angular.z]),10)
n.create_subscription(Twist,'/diff_drive_base_controller/cmd_vel_unstamped',lambda m:d.update(cmd_noisy=[m.linear.x,m.angular.z]),10)
n.create_subscription(LaserScan,'/lidar_plugin/out',lambda m:d.update(scan=m),qos_profile_sensor_data)
start=time.monotonic();tick=0
while time.monotonic()-start<65:
 rclpy.spin_once(n,timeout_sec=.05)
 if time.monotonic()<tick or 'world' not in d:continue
 try:t=b.lookup_transform('map','base_link',Time())
 except Exception:continue
 p=d['world'];q=t.transform.rotation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));scan=d.get('scan');front=[]
 if scan:
  for i,r in enumerate(scan.ranges):
   a=scan.angle_min+i*scan.angle_increment
   if abs(a)<.4 and math.isfinite(r) and r>=scan.range_min:front.append(r)
 out.append({'t':round(time.monotonic()-start,2),'world':[p.position.x,p.position.y],'map':[t.transform.translation.x,t.transform.translation.y,yaw],'cmd':d.get('cmd'),'cmd_noisy':d.get('cmd_noisy'),'front_m':min(front) if front else None});tick=time.monotonic()+.5
open('/tmp/nav2_meta_curta.json','w').write(json.dumps(out,indent=2));n.destroy_node();rclpy.shutdown()

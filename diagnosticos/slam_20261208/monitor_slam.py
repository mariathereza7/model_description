import sys,time,collections,rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import OccupancyGrid
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer,TransformListener
rclpy.init();n=Node('monitor_experimento');d={};pending=collections.deque();counts=collections.Counter();b=Buffer();listener=TransformListener(b,n);ts=lambda t:t.sec+t.nanosec/1e9
n.create_subscription(Clock,'/clock',lambda m:d.update(clock=ts(m.clock)),qos_profile_sensor_data)
n.create_subscription(OccupancyGrid,'/map',lambda m:d.update(map=ts(m.header.stamp)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
def scan(m):d['lidar']=ts(m.header.stamp);pending.append((time.monotonic(),m.header.stamp))
n.create_subscription(LaserScan,'/lidar_plugin/out',scan,qos_profile_sensor_data)
def tf(m):
 for x in m.transforms:
  k=x.header.frame_id+'->'+x.child_frame_id
  if k in ('map->odom','odom->base_link'):d[k]=ts(x.header.stamp)
n.create_subscription(TFMessage,'/tf',tf,100)
start=time.monotonic();end=start+float(sys.argv[2]);nextout=start
with open(sys.argv[1],'w',buffering=1) as f:
 while time.monotonic()<end:
  rclpy.spin_once(n,timeout_sec=.05);now=time.monotonic()
  while pending and now-pending[0][0]>.5:
   _,stamp=pending.popleft();counts['tf_ok' if b.can_transform('odom','lidar_link',Time.from_msg(stamp)) else 'tf_fail']+=1
  if now>=nextout:
   ages={k:round(d['clock']-v,2) for k,v in d.items() if k!='clock'} if 'clock' in d else {}
   print('wall=',round(now-start,1),'clock=',d.get('clock'),'ages=',ages,'tf=',dict(counts),file=f);nextout=now+5
n.destroy_node();rclpy.shutdown()

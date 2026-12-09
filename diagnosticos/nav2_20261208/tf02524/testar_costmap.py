import sys
import time,math,json,rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Pose
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer,TransformListener
model=sys.argv[1]
rclpy.init();n=Node('testar_obstaculo_costmap');b=Buffer();l=TransformListener(b,n);d={}
def states(m):d['states']=m
n.create_subscription(ModelStates,'/gazebo/model_states',states,10)
n.create_subscription(LaserScan,'/lidar_plugin/out',lambda m:d.update(scan=m),qos_profile_sensor_data)
n.create_subscription(OccupancyGrid,'/local_costmap/costmap',lambda m:d.update(local=m),10)
n.create_subscription(OccupancyGrid,'/global_costmap/costmap',lambda m:d.update(globalmap=m),10)
c=n.create_client(SetEntityState,'/gazebo/set_entity_state')
def pump(secs):
 end=time.monotonic()+secs
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def front(s):
 return min((r,s.angle_min+i*s.angle_increment) for i,r in enumerate(s.ranges) if abs(s.angle_min+i*s.angle_increment)<.25 and math.isfinite(r) and s.range_min<=r<=s.range_max)
def setpose(pose):
 req=SetEntityState.Request();req.state.name=model;req.state.reference_frame='world';req.state.pose=pose;f=c.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=5)
 if f.result() is None or not f.result().success:raise RuntimeError('Falha ao mover obstáculo')
def point(frame,r,ang):
 t=b.lookup_transform(frame,'lidar_link',Time()).transform;th=yaw(t.rotation);return (t.translation.x+r*math.cos(th+ang),t.translation.y+r*math.sin(th+ang))
def cell(grid,xy):
 o=grid.info.origin;theta=yaw(o.orientation);dx=xy[0]-o.position.x;dy=xy[1]-o.position.y;x=math.floor((math.cos(theta)*dx+math.sin(theta)*dy)/grid.info.resolution);y=math.floor((-math.sin(theta)*dx+math.cos(theta)*dy)/grid.info.resolution);w=grid.info.width;h=grid.info.height
 if not (0<=x<w and 0<=y<h):return None
 return max(grid.data[j*w+i] for i in range(max(0,x-1),min(w,x+2)) for j in range(max(0,y-1),min(h,y+2)))
if not c.wait_for_service(timeout_sec=8):raise RuntimeError('Serviço indisponível')
pump(5)
if not all(k in d for k in ('states','scan','local','globalmap')):raise RuntimeError('Dados faltando '+str(d.keys()))
st=d['states'];robot=st.pose[st.name.index('meu_robo')];original=st.pose[st.name.index(model)];before_front=front(d['scan']);before_local=d['local'];before_global=d['globalmap'];print('frente antes',before_front,flush=True)
if before_front[0]<1.8:raise RuntimeError('Espaço insuficiente para o teste')
p=Pose();p.position.x=robot.position.x+1.5*math.cos(yaw(robot.orientation));p.position.y=robot.position.y+1.5*math.sin(yaw(robot.orientation));p.position.z=.48 if model.endswith('drum_1') else .53;p.orientation.w=1.
try:
 setpose(p);pump(7);detected=front(d['scan']);print('frente com obstáculo',detected,flush=True)
 if detected[0]>=before_front[0]-.25:raise RuntimeError('LiDAR não identificou obstáculo claramente')
 local_xy=point('odom',*detected);global_xy=point('map',*detected)
 result={'front_before':before_front[0],'front_obstacle':detected[0],'local_point':local_xy,'global_point':global_xy,'before':{'local':cell(before_local,local_xy),'global':cell(before_global,global_xy)},'marked':{'local':cell(d['local'],local_xy),'global':cell(d['globalmap'],global_xy)}};print('ocupação',result,flush=True)
finally:
 setpose(original);pump(7)
if 'result' in locals():
 result['front_after']=front(d['scan'])[0];result['cleared']={'local':cell(d['local'],local_xy),'global':cell(d['globalmap'],global_xy)};print('limpeza',result['cleared'],'frente',result['front_after'],flush=True);open('/tmp/nav2_costmap_'+model+'.json','w').write(json.dumps(result,indent=2))
n.destroy_node();rclpy.shutdown()

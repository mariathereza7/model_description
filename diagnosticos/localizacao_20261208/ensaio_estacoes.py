import time,math,json,numpy as np,rclpy
from PIL import Image
from scipy.ndimage import distance_transform_edt,map_coordinates
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import ModelStates
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_ros import Buffer,TransformListener
rclpy.init();n=Node('validar_estacoes_teste',parameter_overrides=[Parameter('use_sim_time',value=True)]);buf=Buffer();listener=TransformListener(buf,n);scan=[]
n.create_subscription(LaserScan,'/lidar_plugin/out',lambda m:scan.append(m),qos_profile_sensor_data)
world_pose=[]
def world_cb(m):
 if 'meu_robo' in m.name: world_pose[:] = [m.pose[m.name.index('meu_robo')]]
n.create_subscription(ModelStates,'/gazebo/model_states',world_cb,10)
pub=n.create_publisher(PoseWithCovarianceStamped,'/initialpose',10);svc=n.create_client(SetEntityState,'/gazebo/set_entity_state')
if not svc.wait_for_service(timeout_sec=8):raise RuntimeError('Sem set_entity_state')
im=np.asarray(Image.open('mapas/mapeamento_20261208_135821/mapa.pgm'));height,width=im.shape;dist=np.minimum(distance_transform_edt(~(im<60))*.05,1.5);st=json.load(open('src/warehouse_task_challenge/config/stations.json'));ang=-.15848016;c=math.cos(ang);s=math.sin(ang);out=[]
for name in ['HOME','RACK_A','RACK_B','PACK_A','AUDIT','PACK_B','RACK_C','RACK_D']:
 x,y=st[name]['x'],st[name]['y'];mx=1.77046603+c*x-s*y;my=2.45842647+s*x+c*y;col=int(round((mx+5.92)/.05));row=int(round(height-1-(my+8.82)/.05));val=int(im[row,col]) if 0<=col<width and 0<=row<height else -1
 if val !=254:
  result={'station':name,'world':[x,y],'map_predito':[mx,my,ang],'pixel':val,'status':'regiao_desconhecida_ou_ocupada'};out.append(result);print(json.dumps(result),flush=True);continue
 req=SetEntityState.Request();req.state.name='meu_robo';req.state.reference_frame='world';req.state.pose.position.x=x;req.state.pose.position.y=y;req.state.pose.position.z=.04;req.state.pose.orientation.w=1.
 f=svc.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=5)
 if f.result() is None or not f.result().success:raise RuntimeError('Falha reposicionamento '+name)
 until=time.monotonic()+1.5
 while time.monotonic()<until:rclpy.spin_once(n,timeout_sec=.05)
 p=PoseWithCovarianceStamped();p.header.frame_id='map';p.header.stamp=n.get_clock().now().to_msg();p.pose.pose.position.x=mx;p.pose.pose.position.y=my;p.pose.pose.orientation.z=math.sin(ang/2);p.pose.pose.orientation.w=math.cos(ang/2);p.pose.covariance[0]=.04;p.pose.covariance[7]=.04;p.pose.covariance[35]=.03;pub.publish(p)
 end=time.monotonic()+4;scan.clear()
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
 if not scan:out.append({'station':name,'status':'sem_scan'});continue
 try:t=buf.lookup_transform('map','base_link',Time()).transform
 except Exception as e:out.append({'station':name,'status':'sem_tf','error':str(e)});continue
 s0=scan[-1];r=np.array(s0.ranges); np.savez('/tmp/scan_ponto_'+name+'.npz',ranges=r,angle_min=s0.angle_min,angle_increment=s0.angle_increment,world_x=world_pose[0].position.x,world_y=world_pose[0].position.y,world_yaw=math.atan2(2*(world_pose[0].orientation.w*world_pose[0].orientation.z+world_pose[0].orientation.x*world_pose[0].orientation.y),1-2*(world_pose[0].orientation.y**2+world_pose[0].orientation.z**2))); a=s0.angle_min+np.arange(len(r))*s0.angle_increment;idx=np.flatnonzero(np.isfinite(r)&(r>=.12)&(r<=7))[::5];rx=.12+r[idx]*np.cos(a[idx]);ry=r[idx]*np.sin(a[idx]);q=t.rotation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));cc=math.cos(yaw);ss=math.sin(yaw);xx=t.translation.x+cc*rx-ss*ry;yy=t.translation.y+ss*rx+cc*ry;coords=[height-1-(yy+8.82)/.05,(xx+5.92)/.05];d=map_coordinates(dist,coords,order=1,mode='constant',cval=1.5)
 result={'station':name,'world':[x,y],'map_predito':[mx,my,ang],'map_amcl':[t.translation.x,t.translation.y,yaw],'fracao_20cm':float(np.mean(d<.2)),'media_m':float(np.mean(d)),'raios':len(d),'status':'medido'};out.append(result);print(json.dumps(result),flush=True)
open('/tmp/amcl_estacoes_calibradas_98.json','w').write(json.dumps(out,indent=2));n.destroy_node();rclpy.shutdown()

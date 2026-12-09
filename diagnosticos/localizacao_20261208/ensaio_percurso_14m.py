import math,time,json,rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from gazebo_msgs.msg import ModelStates
from tf2_ros import Buffer,TransformListener
from PIL import Image
from scipy.ndimage import distance_transform_edt,map_coordinates
import numpy as np

def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
rclpy.init();n=Node('percurso_amcl_teste',parameter_overrides=[Parameter('use_sim_time',value=True)]);b=Buffer();l=TransformListener(b,n);d={};pub=n.create_publisher(Twist,'/cmd_vel',10)
n.create_subscription(LaserScan,'/lidar_plugin/out',lambda m:d.update(scan=m,scan_wall=time.monotonic()),qos_profile_sensor_data)
def cb(m):
 if 'meu_robo' in m.name:d['world']=m.pose[m.name.index('meu_robo')];d['world_wall']=time.monotonic()
n.create_subscription(ModelStates,'/gazebo/model_states',cb,10)
im=np.asarray(Image.open('mapas/mapeamento_20261208_135821/mapa.pgm'));h,w=im.shape;dist=np.minimum(distance_transform_edt(~(im<60))*.05,1.5);tx,ty,a=1.77046603,2.45842647,-.15848016;c,s=math.cos(a),math.sin(a)
goals=[('RACK_A',-3.9,-.96),('AUDIT',.8,-.8),('PACK_A',0.,-3.),('HOME',0.,0.)];idx=0;out=[];start=time.monotonic();prev=None;travel=0.;last_record=0.;last_publish=0.;reason='timeout'
try:
 while time.monotonic()-start<180 and idx<len(goals):
  rclpy.spin_once(n,timeout_sec=.03);now=time.monotonic()
  if not all(k in d for k in ('scan','world','scan_wall','world_wall')) or now-d.get('scan_wall',0)>1.5 or now-d.get('world_wall',0)>1.5:
   pub.publish(Twist());continue
  try:t=b.lookup_transform('map','base_link',Time())
  except Exception:pub.publish(Twist());continue
  age=n.get_clock().now().nanoseconds*1e-9-(t.header.stamp.sec+t.header.stamp.nanosec*1e-9)
  if age>2.0:reason='tf_antiga';break
  p=d['world'];x,y=p.position.x,p.position.y;heading=yaw(p.orientation)
  if prev is not None:
   step=math.hypot(x-prev[0],y-prev[1]);travel+=min(step,.1)
  prev=(x,y);name,gx,gy=goals[idx];distance=math.hypot(gx-x,gy-y)
  if distance<.30:
   print('Ponto alcançado:',name,'distância percorrida',round(travel,2),flush=True);idx+=1;pub.publish(Twist());continue
  s0=d['scan'];rr=np.asarray(s0.ranges);angles=s0.angle_min+np.arange(len(rr))*s0.angle_increment;valid=np.isfinite(rr)&(rr>=s0.range_min)&(rr<=s0.range_max);front=rr[valid&(np.abs(angles)<.38)];allr=rr[valid];
  if not len(front) or not len(allr):reason='scan_invalido';break
  err=math.atan2(math.sin(math.atan2(gy-y,gx-x)-heading),math.cos(math.atan2(gy-y,gx-x)-heading));cmd=Twist()
  if abs(err)>.22:
   if np.min(allr)<.32:reason='giro_bloqueado';break
   cmd.angular.z=max(-.4,min(.4,1.1*err))
  else:
   if np.min(front)<.7:reason='frente_bloqueada';break
   cmd.linear.x=.14;cmd.angular.z=max(-.25,min(.25,.8*err))
  if now-last_publish>.1:pub.publish(cmd);last_publish=now
  if now-last_record>1.5:
   m=t.transform.translation;ma=yaw(t.transform.rotation);ex=tx+c*x-s*y;ey=ty+s*x+c*y;ei=math.hypot(m.x-ex,m.y-ey);eh=math.atan2(math.sin(ma-heading-a),math.cos(ma-heading-a));rayids=np.flatnonzero(valid&(rr<=7))[::6];rx=.12+rr[rayids]*np.cos(angles[rayids]);ry=rr[rayids]*np.sin(angles[rayids]);cm,sm=math.cos(ma),math.sin(ma);xx=m.x+cm*rx-sm*ry;yy=m.y+sm*rx+cm*ry;vv=map_coordinates(dist,[h-1-(yy+8.82)/.05,(xx+5.92)/.05],order=1,mode='constant',cval=1.5)
   out.append({'elapsed':now-start,'goal':name,'world':[x,y,heading],'amcl':[m.x,m.y,ma],'erro_pos_m':ei,'erro_yaw_rad':eh,'proporcao_20cm':float(np.mean(vv<.2)),'tf_idade':age,'distancia':travel});last_record=now
 if idx==len(goals):reason='concluido'
finally:
 pub.publish(Twist());result={'status':reason,'goals_completed':[g[0] for g in goals[:idx]],'distance_m':travel,'samples':out};open('/tmp/amcl_longo2_98.json','w').write(json.dumps(result,indent=2));print('STATUS',reason,'metas',idx,'distancia',round(travel,2),'amostras',len(out),flush=True);n.destroy_node();rclpy.shutdown()

import time, math, json, numpy as np, rclpy
from scipy.ndimage import distance_transform_edt,map_coordinates
from PIL import Image
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
from types import SimpleNamespace
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist,PoseWithCovarianceStamped
from gazebo_msgs.msg import ModelStates

def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
rclpy.init();n=Node('validar_amcl');d={};buffer=Buffer();listener=TransformListener(buffer,n);pub=n.create_publisher(Twist,'/cmd_vel',10)
n.create_subscription(LaserScan,'/lidar_plugin/out',lambda m:d.update(scan=m),qos_profile_sensor_data)
n.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',lambda m:d.update(amcl=m),10)
def states(m):
 if 'meu_robo' in m.name:d['world']=m.pose[m.name.index('meu_robo')]
n.create_subscription(ModelStates,'/gazebo/model_states',states,10)
im=np.asarray(Image.open('mapas/mapeamento_20261208_135821/mapa.pgm'));h,w=im.shape;dist=np.minimum(distance_transform_edt(~(im<60))*.05,1.5)
def pump(seconds,linear=0.,angular=0.):
 end=time.monotonic()+seconds;last=0.
 while time.monotonic()<end:
  rclpy.spin_once(n,timeout_sec=.05)
  if time.monotonic()-last>.1:
   cmd=Twist();s=d.get('scan')
   if linear and s:
    a=s.angle_min+np.arange(len(s.ranges))*s.angle_increment;r=np.array(s.ranges);v=r[(np.abs(a)<.4)&np.isfinite(r)&(r>=s.range_min)]
    if len(v) and min(v)<.8:raise RuntimeError('Frente próxima; ensaio interrompido')
   cmd.linear.x=linear;cmd.angular.z=angular;pub.publish(cmd);last=time.monotonic()
def snapshot(label):
 if not all(k in d for k in ('scan','world')):raise RuntimeError('dados incompletos: '+str(d.keys()))
 t=buffer.lookup_transform('map','base_link',Time()).transform;p=SimpleNamespace(position=t.translation,orientation=t.rotation);world=d['world'];s=d['scan'];r=np.array(s.ranges);a=s.angle_min+np.arange(len(r))*s.angle_increment;idx=np.flatnonzero(np.isfinite(r)&(r>=.12)&(r<=7))[::5];x=.12+r[idx]*np.cos(a[idx]);y=r[idx]*np.sin(a[idx]);ang=yaw(p.orientation);c,ss=math.cos(ang),math.sin(ang);mx=p.position.x+c*x-ss*y;my=p.position.y+ss*x+c*y;col=(mx+5.92)/.05;row=(h-1)-(my+8.82)/.05;v=map_coordinates(dist,[row,col],order=1,mode='constant',cval=1.5)
 return {'ponto':label,'world':[world.position.x,world.position.y,yaw(world.orientation)],'amcl':[p.position.x,p.position.y,ang], 'raios':len(v),'distancia_media_obstaculo_m':float(np.mean(v)),'fracao_ate_20cm':float(np.mean(v<.2))}
try:
 pump(4);out=[snapshot('HOME')]
 pump(4,.08);pump(2);out.append(snapshot('avanço'))
 pump(3,0.,.25);pump(2);out.append(snapshot('giro'))
 pump(4,.08);pump(2);out.append(snapshot('novo_avanco'))
 print(json.dumps(out,indent=2));open('/tmp/amcl_ensaio_97.json','w').write(json.dumps(out,indent=2))
finally:
 pub.publish(Twist());n.destroy_node();rclpy.shutdown()

"""Reconstrói vídeo acelerado de mapa, modelos e pontuação usando o rosbag."""
import bisect,json,math,sys
from pathlib import Path
import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import yaml

bag=sys.argv[1];out=Path(sys.argv[2]); map_dir=Path('mapas/mapeamento_20261208_135821')
config=yaml.safe_load((map_dir/'mapa.yaml').read_text()); image=cv2.imread(str(map_dir/config['image']),cv2.IMREAD_GRAYSCALE)
if image is None:raise SystemExit('Mapa indisponível')
height,width=image.shape; origin=config['origin'];res=float(config['resolution'])
side=720;scale=min(side/width,side/height);offset=((side-int(width*scale))//2,(side-int(height*scale))//2)
base=np.full((side,side,3),45,np.uint8); resized=cv2.resize(image,(int(width*scale),int(height*scale)),interpolation=cv2.INTER_NEAREST);resized=cv2.cvtColor(resized,cv2.COLOR_GRAY2BGR)
base[offset[1]:offset[1]+resized.shape[0],offset[0]:offset[0]+resized.shape[1]]=resized
trans=yaml.safe_load(Path('src/model_description/model_description/src/meu_robo_control/config/transformacao_world_map.yaml').read_text()); ang=trans['yaw_rad'];c=math.cos(ang);s=math.sin(ang)
def pixel(x,y):
 mx=trans['x_m']+c*x-s*y;my=trans['y_m']+s*x+c*y
 return int(offset[0]+(mx-origin[0])/res*scale),int(offset[1]+(height-1-(my-origin[1])/res)*scale)
stations=json.loads(Path('src/warehouse_task_challenge/config/stations.json').read_text())
reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=bag,storage_id='sqlite3'),rosbag2_py.ConverterOptions(input_serialization_format='cdr',output_serialization_format='cdr'))
reader.set_filter(rosbag2_py.StorageFilter(topics=['/gazebo/model_states','/challenge04/events','/challenge04/score']))
classes={t.name:get_message(t.type) for t in reader.get_all_topics_and_types()};samples=[];scores=[];events=[];last=0
while reader.has_next():
 topic,raw,t=reader.read_next();time_s=t/1e9
 if topic=='/gazebo/model_states':
  if time_s-last<.45:continue
  m=deserialize_message(raw,classes[topic]); models={}
  for name,pose in zip(m.name,m.pose):
   if name=='meu_robo' or name.startswith(('challenge04_dynamic_cart_', 'challenge04_dynamic_drum_')):
    q=pose.orientation; yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    models[name]=(pose.position.x,pose.position.y,yaw)
  if 'meu_robo' in models:samples.append((time_s,models));last=time_s
 else:
  try: obj=json.loads(deserialize_message(raw,classes[topic]).data)
  except (ValueError,AttributeError):continue
  (scores if topic.endswith('/score') else events).append((time_s,obj))
starts=[(t,e) for t,e in events if e.get('event')=='STARTED'];finishes=[(t,e) for t,e in events if e.get('event')=='FINISHED' and e.get('reason')=='COMPLETED']
if not starts or not finishes:raise SystemExit('Rosbag não contém início e conclusão bem-sucedida; vídeo não gerado.')
start=starts[0][0];end=finishes[-1][0];final=finishes[-1][1]['score'];samples=[samp for samp in samples if start<=samp[0]<=end]
if len(samples)<2:raise SystemExit('Amostras insuficientes')
score_times=[x[0] for x in scores];event_times=[x[0] for x in events];out.parent.mkdir(parents=True,exist_ok=True)
writer=cv2.VideoWriter(str(out),cv2.VideoWriter_fourcc(*'mp4v'),8,(1100,720))
if not writer.isOpened():raise SystemExit('Codec MP4 indisponível')
trail=[];last_points=0
for stamp,models in samples:
 frame=np.full((720,1100,3),30,np.uint8); canvas=base.copy()
 for name,st in stations.items():
  pt=pixel(st['x'],st['y']);cv2.circle(canvas,pt,4,(40,140,240),-1);cv2.putText(canvas,name,(pt[0]+5,pt[1]-4),cv2.FONT_HERSHEY_SIMPLEX,.34,(10,80,200),1,cv2.LINE_AA)
 x,y,yaw=models['meu_robo'];pt=pixel(x,y);trail.append(pt)
 if len(trail)>1:cv2.polylines(canvas,[np.array(trail,np.int32)],False,(255,120,30),2)
 for name,(ox,oy,_) in models.items():
  if name!='meu_robo':cv2.circle(canvas,pixel(ox,oy),7,(40,40,220),-1)
 cv2.circle(canvas,pt,7,(220,80,0),-1); heading=(pt[0]+int(15*math.cos(yaw+ang)),pt[1]-int(15*math.sin(yaw+ang)));cv2.line(canvas,pt,heading,(255,70,0),2)
 frame[:,:720]=canvas
 idx=bisect.bisect_right(score_times,stamp)-1;score=scores[idx][1] if idx>=0 else {}
 idx=bisect.bisect_right(event_times,stamp)-1;event=events[idx][1].get('event','') if idx>=0 else ''
 lines=['REPLAY DO ROSBAG','Mapa + poses Gazebo',f'Tempo: {stamp-start:6.1f} s',f'Pontos: {score.get("total",0):.2f} / 30',f'Tarefas: {len(score.get("completed_tasks",[]))} / 7',f'Evento: {event}', 'Azul: robo', 'Vermelho: obstaculos', 'Amarelo: estacoes','Video acelerado']
 for i,line in enumerate(lines):cv2.putText(frame,line,(735,45+i*42),cv2.FONT_HERSHEY_SIMPLEX,.58,(230,230,230),1,cv2.LINE_AA)
 writer.write(frame)
# Manter a pontuação final legível por 5 segundos.
cv2.rectangle(frame,(725,5),(1099,310),(30,30,30),-1)
for i,line in enumerate(['CONCLUIDO','Replay do rosbag',f'Tempo: {final["elapsed_sec"]:.2f} s',f'Pontos: {final["total"]:.2f} / 30',f'Tarefas: {len(final["completed_tasks"])} / 7']):cv2.putText(frame,line,(735,45+i*42),cv2.FONT_HERSHEY_SIMPLEX,.62,(230,230,230),1,cv2.LINE_AA)
for _ in range(40):writer.write(frame)
writer.release();print(json.dumps({'video':str(out),'quadros':len(samples)+40,'score_final':final,'velocidade_aproximada':8*.45},ensure_ascii=False))

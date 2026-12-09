import json,time,math,rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from nav2_msgs.action import ComputePathToPose
rclpy.init();n=Node('testar_planos_estacoes',parameter_overrides=[Parameter('use_sim_time',value=True)]);ac=ActionClient(n,ComputePathToPose,'/compute_path_to_pose');results=[];stations=json.load(open('diagnosticos/localizacao_20261208/estacoes_convertidas.json'))['estacoes']
if not ac.wait_for_server(timeout_sec=10):raise RuntimeError('planner indisponível')
for name in ('HOME','AUDIT','PACK_A','RACK_A','RACK_B','RACK_C','PACK_B','RACK_D'):
 p=stations[name];g=ComputePathToPose.Goal();g.goal.header.frame_id='map';g.goal.header.stamp=n.get_clock().now().to_msg();g.goal.pose.position.x=float(p['x']);g.goal.pose.position.y=float(p['y']);g.goal.pose.orientation.w=1.;g.planner_id='GridBased';g.use_start=False
 f=ac.send_goal_async(g);rclpy.spin_until_future_complete(n,f,timeout_sec=8);h=f.result() if f.done() else None
 if not h or not h.accepted:results.append({'estacao':name,'status':'nao_aceita'});continue
 rf=h.get_result_async();rclpy.spin_until_future_complete(n,rf,timeout_sec=15)
 if not rf.done():
  cf=h.cancel_goal_async();rclpy.spin_until_future_complete(n,cf,timeout_sec=3);results.append({'estacao':name,'status':'timeout'});continue
 r=rf.result();path=r.result.path.poses;length=sum(math.hypot(path[i].pose.position.x-path[i-1].pose.position.x,path[i].pose.position.y-path[i-1].pose.position.y) for i in range(1,len(path)));err=math.hypot(path[-1].pose.position.x-p['x'],path[-1].pose.position.y-p['y']) if path else None
 d={'estacao':name,'status':r.status,'pontos':len(path),'comprimento_m':length,'erro_fim_m':err};results.append(d);print(json.dumps(d),flush=True)
open('/tmp/planos_estacoes_93.json','w').write(json.dumps(results,indent=2));n.destroy_node();rclpy.shutdown()

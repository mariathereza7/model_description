"""Registra o evento FINISHED emitido pelo avaliador da prova em curso."""
import json,time
from pathlib import Path
import rclpy
from std_msgs.msg import String
rclpy.init();node=rclpy.create_node('registro_pontuacao_final');events=[]
def cb(msg):
 try:
  data=json.loads(msg.data)
  if data.get('event')=='FINISHED':events.append(data)
 except (ValueError,TypeError):pass
node.create_subscription(String,'/challenge04/events',cb,50)
deadline=time.monotonic()+180
while rclpy.ok() and not events and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.2)
if events:
 Path('diagnosticos/pontuacao_20261209/execucao_2/fim_avaliador.json').write_text(json.dumps(events[-1],indent=2,ensure_ascii=False));print(json.dumps(events[-1],ensure_ascii=False),flush=True)
else:print('Evento FINISHED não recebido no prazo.',flush=True)
node.destroy_node();rclpy.shutdown()

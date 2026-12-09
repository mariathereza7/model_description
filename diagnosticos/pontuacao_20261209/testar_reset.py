"""Compara a pose do modelo antes e depois do reset do avaliador."""
import json, time
from pathlib import Path
import rclpy
from gazebo_msgs.msg import ModelStates
from std_srvs.srv import Trigger

rclpy.init(); node=rclpy.create_node('verificar_reset_avaliador'); data={}
def cb(msg):
    if 'meu_robo' in msg.name:
        p=msg.pose[msg.name.index('meu_robo')]
        data.update(x=p.position.x,y=p.position.y,z=p.position.z,
                    q=[p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w], stamp=time.monotonic())
node.create_subscription(ModelStates,'/gazebo/model_states',cb,10)
client=node.create_client(Trigger,'/challenge04/reset')
end=time.monotonic()+15
while rclpy.ok() and time.monotonic()<end and (not data or not client.service_is_ready()):rclpy.spin_once(node,timeout_sec=.1)
if not data or not client.service_is_ready():raise SystemExit('Pose ou serviço indisponível; reset não realizado')
before=data.copy(); future=client.call_async(Trigger.Request())
rclpy.spin_until_future_complete(node,future,timeout_sec=10)
if not future.done() or not future.result().success:raise SystemExit('Reset falhou')
end=time.monotonic()+3
while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
after=data.copy(); d=((after['x']-before['x'])**2+(after['y']-before['y'])**2)**.5
result={'antes':before,'depois':after,'deslocamento_xy_m':d,'resposta':future.result().message}
Path('diagnosticos/pontuacao_20261209/reset_avaliador.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result),flush=True)
node.destroy_node();rclpy.shutdown()

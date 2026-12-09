"""Prepara uma repetição, reposicionando apenas o robô simulado em HOME."""
import rclpy
from gazebo_msgs.srv import SetEntityState
rclpy.init(); n=rclpy.create_node('preparar_home_ensaio')
c=n.create_client(SetEntityState,'/gazebo/set_entity_state')
if not c.wait_for_service(timeout_sec=10):raise SystemExit('Serviço Gazebo indisponível')
r=SetEntityState.Request();r.state.name='meu_robo';r.state.reference_frame='world';r.state.pose.position.z=.034225;r.state.pose.orientation.w=1.0
f=c.call_async(r);rclpy.spin_until_future_complete(n,f,timeout_sec=10)
if not f.done() or not f.result().success:raise SystemExit('Reposicionamento falhou')
print('Robô simulado reposicionado em HOME, com velocidade inicial zero.')
n.destroy_node();rclpy.shutdown()

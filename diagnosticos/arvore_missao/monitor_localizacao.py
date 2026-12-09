"""Observa pose do Gazebo e TF; interrompe o ensaio se o erro exceder 0,5 m."""
import json, math, os, signal, sys, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from gazebo_msgs.msg import ModelStates
from tf2_ros import Buffer, TransformListener, TransformException

rclpy.init(); node=Node('monitor_localizacao_ensaio', parameter_overrides=[Parameter('use_sim_time', value=True)])
tf=Buffer(node=node); listener=TransformListener(tf,node); state={}; task_group=int(sys.argv[1])
def cb(msg):
    if 'meu_robo' in msg.name:
        p=msg.pose[msg.name.index('meu_robo')].position
        state.update(x=p.x,y=p.y,wall=time.monotonic())
node.create_subscription(ModelStates,'/gazebo/model_states',cb,10)
start=time.monotonic(); last_log=0; last_good=start
out=open('diagnosticos/arvore_missao/localizacao_fisica.jsonl','w')
try:
    while rclpy.ok():
        rclpy.spin_once(node,timeout_sec=.1); now=time.monotonic()
        try:
            if now-state.get('wall',0)>3: raise ValueError('model_states antigo')
            t=tf.lookup_transform('map','base_link',Time())
            stamp=t.header.stamp.sec+t.header.stamp.nanosec*1e-9
            sim=node.get_clock().now().nanoseconds*1e-9
            if not -.6 <= sim-stamp <= 2: raise ValueError('TF antiga')
            a=-.15848016; c=math.cos(a); s=math.sin(a)
            mx=1.77046603+c*state['x']-s*state['y']; my=2.45842647+s*state['x']+c*state['y']
            error=math.hypot(t.transform.translation.x-mx,t.transform.translation.y-my)
            last_good=now
            if now-last_log>2:
                out.write(json.dumps({'wall':time.time(),'world':[state['x'],state['y']],'erro_m':error})+'\n');out.flush();last_log=now
            if error>.5:
                print('Erro de localização excedeu 0,5 m: %.3f m; cancelando.' % error,flush=True)
                os.killpg(task_group,signal.SIGINT); break
        except (TransformException, ValueError):
            if now-start>15 and now-last_good>8:
                print('Monitoração de localização indisponível; cancelando.',flush=True)
                os.killpg(task_group,signal.SIGINT); break
except (KeyboardInterrupt, ProcessLookupError): pass
finally:
    out.close();node.destroy_node()
    if rclpy.ok(): rclpy.shutdown()

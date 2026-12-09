"""Executa missão e encerra diante de contato ou perda de monitoração."""
import json,os,signal,subprocess,time
from pathlib import Path
out=Path('diagnosticos/pontuacao_20261209/execucao_2'); statuses=[Path('/tmp/pontuacao_status1.json'),Path('/tmp/pontuacao_status2.json')]
with (out/'missao.log').open('w') as log:
 p=subprocess.Popen(['./executar_tarefa.sh'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 start=time.monotonic();reason='missão terminou';reports=[]
 try:
  while p.poll() is None:
   time.sleep(.5);reports=[]
   for f in statuses:
    try:
     d=json.loads(f.read_text())
     if time.time()-d['wall']<8:reports.append(d)
    except (OSError,ValueError,KeyError):pass
   if any(d['hits']>0 for d in reports):reason='contato detectado'
   elif not reports and time.monotonic()-start>12:reason='monitores sem atualização'
   elif time.monotonic()-start>620:reason='tempo limite do ensaio'
   else:continue
   os.killpg(p.pid,signal.SIGINT);break
  try:code=p.wait(timeout=18)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);code=p.wait(timeout=5)
  result={'resultado':reason,'codigo':code,'duracao_s':round(time.monotonic()-start,1),'monitores':reports}
  (out/'supervisor.json').write_text(json.dumps(result,indent=2));print(json.dumps(result),flush=True)
 finally:
  if p.poll() is None:os.killpg(p.pid,signal.SIGINT)

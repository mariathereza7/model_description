"""Supervisiona até retomada após replanejamento; termina ao detectar contato."""
import json, os, signal, subprocess, time
from pathlib import Path
out=Path('diagnosticos/replanejamento_dinamico'); path=out/'ensaio_gazebo.log'
status=[Path('/tmp/replan_status1.json'),Path('/tmp/replan_status2.json')]
with path.open('w') as log:
    proc=subprocess.Popen(['./executar_tarefa.sh'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    start=time.monotonic(); reason='processo finalizado'; reports=[]
    try:
        while proc.poll() is None:
            time.sleep(.5); reports=[]
            for f in status:
                try:
                    d=json.loads(f.read_text())
                    if time.time()-d['wall']<8: reports.append(d)
                except (OSError,ValueError,KeyError): pass
            contents=path.read_text(errors='replace')
            if any(d['hits'] for d in reports): reason='contato detectado'
            elif not reports and time.monotonic()-start>12: reason='monitores sem atualização'
            elif 'REPLAN_ACKNOWLEDGED' in contents and 'NAVIGATION_REQUESTED' in contents.split('REPLAN_ACKNOWLEDGED',1)[1]: reason='retomada verificada'
            elif time.monotonic()-start>150: reason='tempo limite'
            else: continue
            os.killpg(proc.pid,signal.SIGINT); break
        try: code=proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGTERM); code=proc.wait(timeout=5)
        report={'resultado':reason,'codigo':code,'duracao_s':round(time.monotonic()-start,1),'monitores':reports}
        (out/'ensaio_gazebo_resultado.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report),flush=True)
    finally:
        if proc.poll() is None: os.killpg(proc.pid,signal.SIGINT)

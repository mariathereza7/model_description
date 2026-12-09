"""Ensaio inicial no Gazebo: interrompe a árvore em contato ou perda de monitoração."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time

out = Path('diagnosticos/arvore_missao')
status_files = [Path('/tmp/arvore_contact_status1.json'), Path('/tmp/arvore_contact_status2.json')]
log = (out / 'ensaio_inicial_fisico.log').open('w')
proc = subprocess.Popen(['./executar_tarefa.sh'], stdout=log, stderr=subprocess.STDOUT,
                        start_new_session=True)
start = time.monotonic(); outcome = 'em andamento'
try:
    while proc.poll() is None:
        time.sleep(.5)
        reports = []
        for path in status_files:
            try:
                data = json.loads(path.read_text())
                if time.time() - data['wall'] < 8: reports.append(data)
            except (OSError, ValueError, KeyError): pass
        if any(data['hits'] > 0 for data in reports): outcome = 'contato detectado'
        elif not reports and time.monotonic() - start > 12: outcome = 'monitores sem atualização'
        elif time.monotonic() - start > 530: outcome = 'tempo limite do ensaio'
        if outcome != 'em andamento':
            os.killpg(proc.pid, signal.SIGINT)
            break
    try: code = proc.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGTERM); code = proc.wait(timeout=5)
    if outcome == 'em andamento': outcome = 'processo finalizado'
    report = {'resultado': outcome, 'codigo': code, 'duracao_s': round(time.monotonic()-start, 1),
              'monitores': reports}
    (out / 'ensaio_inicial_fisico_resultado.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report), flush=True)
finally:
    if proc.poll() is None: os.killpg(proc.pid, signal.SIGINT)
    log.close()

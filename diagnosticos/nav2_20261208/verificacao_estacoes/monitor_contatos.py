import sys,time,json
from pathlib import Path
out=Path('/tmp/nav2_contact_status.json');events=Path('/tmp/nav2_contact_events.jsonl');pairs=0;hits=0;a='';last=0
for line in sys.stdin:
 if 'collision1:' in line:a=line.strip()
 elif 'collision2:' in line:
  pairs+=1;b=line.strip()
  if ('meu_robo::' in a or 'meu_robo::' in b) and not any(x in a or x in b for x in ('GroundB','ground_plane')):
   hits+=1
   if hits<=100:
    with events.open('a') as f:f.write(json.dumps({'wall':time.time(),'collision1':a,'collision2':b})+'\n')
 if time.monotonic()-last>=1:
  out.write_text(json.dumps({'wall':time.time(),'pairs':pairs,'hits':hits}));last=time.monotonic()

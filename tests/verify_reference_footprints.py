from pathlib import Path
from decimal import Decimal
import subprocess,json,hashlib,time
r=Path(__file__).resolve().parents[1]
exe=r/'build/local-msvc/Debug/paper_sss.exe'
records=[]
for scene in sorted((r.parent/'6DOF_Robot-main/Input').glob('*.json')):
 before=hashlib.sha256(scene.read_bytes()).hexdigest()
 for path in ('','T0,R0,R5,T3'):
  start=time.perf_counter();args=[str(exe),'--inspect-footprint',str(scene)]
  if path:args+=['--cell',path]
  run=subprocess.run(args,capture_output=True)
  record={'input':str(scene),'cell':path or 'root','exit_code':run.returncode,'seconds':round(time.perf_counter()-start,4),'input_sha256':before}
  if run.returncode==0:
   out=json.loads(run.stdout,parse_float=Decimal)
   assert not out['planner_available'] and not out['collision_available']
   assert out['raw_hulls_nested_assumed'] is False
   assert len(out['hull_balls'])==3
   record.update(robot_leg=out['robot_leg_exact'],single_ball=out['single_ball'])
  else:record['error']=run.stderr.decode('utf8',errors='replace')
  records.append(record)
 assert hashlib.sha256(scene.read_bytes()).hexdigest()==before
summary={'cases':len(records),'passed':sum(x['exit_code']==0 for x in records),'records':records}
(r/'logs/module4_reference_footprints.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf8')
print('Reference footprint checks:',summary['passed'],'/',summary['cases'])
assert summary['cases']==52 and summary['passed']==52

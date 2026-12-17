from pathlib import Path
import subprocess, json, hashlib, time
r=Path(__file__).resolve().parents[1]
exe=r/'build/local-msvc/Debug/paper_sss.exe'
records=[]
for p in sorted((r.parent/'6DOF_Robot-main/Input').glob('*.json')):
 before=hashlib.sha256(p.read_bytes()).hexdigest()
 t=time.perf_counter()
 run=subprocess.run([str(exe),'--inspect-rotation',str(p)],capture_output=True)
 record={'input':str(p),'input_sha256':before,'exit_code':run.returncode,'seconds':round(time.perf_counter()-t,4)}
 assert hashlib.sha256(p.read_bytes()).hexdigest()==before
 if run.returncode==0:
  report=json.loads(run.stdout)
  for endpoint in ('start','goal'):
   assert report[endpoint] is not None
   assert report[endpoint]['possible_charts']
  record['report']=report
 else:record['error']=run.stderr.decode('utf8',errors='replace')
 records.append(record)
summary={'cases':len(records),'passed':sum(x['exit_code']==0 for x in records),'records':records}
(r/'logs/module3_reference_rotations.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf8')
print('Reference rotation checks:',summary['passed'],'/',summary['cases'])
assert summary['passed']==summary['cases'] and summary['cases']==26

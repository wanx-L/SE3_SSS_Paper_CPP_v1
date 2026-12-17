from pathlib import Path
import subprocess,json,hashlib,time
r=Path(__file__).resolve().parents[1]
exe=r/'build/local-msvc/Debug/paper_sss.exe'
records=[]
for path in sorted((r.parent/'6DOF_Robot-main/Input').glob('*.json')):
 before=hashlib.sha256(path.read_bytes()).hexdigest();start=time.perf_counter()
 try:
  run=subprocess.run([str(exe),'--inspect-obstacles',str(path)],capture_output=True,timeout=30)
 except subprocess.TimeoutExpired:
  records.append({'input':str(path),'exit_code':'TIMEOUT','seconds':30})
  print(path.name,'TIMEOUT',flush=True)
  (r/'logs/module5_reference_obstacles.progress.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf8')
  continue
 record={'input':str(path),'input_sha256':before,'exit_code':run.returncode,'seconds':round(time.perf_counter()-start,4)}
 if run.returncode==0:
  report=json.loads(run.stdout);assert report['complete_collision_available'] is False;record['report']=report
 else:record['error']=run.stderr.decode('utf8',errors='replace')
 assert hashlib.sha256(path.read_bytes()).hexdigest()==before
 records.append(record)
 print(path.name,run.returncode,round(time.perf_counter()-start,2),flush=True)
 (r/'logs/module5_reference_obstacles.progress.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf8')
summary={'cases':len(records),'passed':sum(x['exit_code']==0 for x in records),'records':records}
(r/'logs/module5_reference_obstacles.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf8')
print('Reference obstacle geometry checks:',summary['passed'],'/',summary['cases'])
assert summary['cases']==26

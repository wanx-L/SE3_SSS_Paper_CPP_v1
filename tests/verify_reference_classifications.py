from pathlib import Path
import json,subprocess,time,hashlib
r=Path(__file__).resolve().parents[1]
exe=r/'build/local-msvc/Debug/paper_sss.exe'
records=[]
for path in sorted((r.parent/'6DOF_Robot-main/Input').glob('*.json')):
 start=time.perf_counter();before=hashlib.sha256(path.read_bytes()).hexdigest()
 try:
  run=subprocess.run([str(exe),'--classify-cell',str(path)],capture_output=True,timeout=60)
  record={'input':str(path),'exit_code':run.returncode,'seconds':round(time.perf_counter()-start,4),'source_sha256':before}
  if run.returncode in (0,3):
   report=json.loads(run.stdout);assert report['planner_available'] is False
   assert report['state'] in ('FREE','STUCK','MIXED','UNRESOLVED');record['report']=report
  else:record['error']=run.stderr.decode('utf8',errors='replace')
 except subprocess.TimeoutExpired:record={'input':str(path),'exit_code':'TIMEOUT','seconds':60}
 assert hashlib.sha256(path.read_bytes()).hexdigest()==before
 records.append(record);print(path.name,record.get('report',{}).get('state',record['exit_code']),round(time.perf_counter()-start,2),flush=True)
summary={'cases':len(records),'classified':sum(x['exit_code']==0 for x in records),'unresolved':sum(x['exit_code']==3 for x in records),'records':records}
(r/'logs/module5_reference_classifications.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf8')
print('Root classifications:',summary['classified'],'/',summary['cases'],'; unresolved:',summary['unresolved'])
assert summary['cases']==26 and summary['classified']==26

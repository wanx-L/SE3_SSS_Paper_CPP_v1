from pathlib import Path
import subprocess,json,decimal,time,hashlib
r=Path(__file__).resolve().parent.parent;inputs=r.parent/'6DOF_Robot-main'/'Input';exe=r/'build/local-msvc/Debug/paper_sss.exe';out=r/'logs/module2_inputs';out.mkdir(exist_ok=True);records=[]
for p in sorted(inputs.glob('*.json')):
 t=time.perf_counter();run=subprocess.run([str(exe),'--inspect-input',str(p)],capture_output=True);record={'input':str(p),'input_sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'exit_code':run.returncode,'seconds':round(time.perf_counter()-t,4)}
 if run.returncode==0:
  report=json.loads(run.stdout.decode('utf8'));raw=json.JSONDecoder(parse_float=decimal.Decimal).raw_decode(p.read_text(encoding='utf-8-sig').lstrip())[0]
  assert decimal.Decimal(report['epsilon_exact'])==decimal.Decimal(str(raw['epsilon']))
  assert report['max_boxes']==raw['ExpandLimit'];assert report['planner_available'] is False
  record.update(meshes=len(report['meshes']),source_files=len(report['sources']),warnings=report['warnings']);(out/(p.stem+'.report.json')).write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
 else:record['error']=run.stderr.decode('utf8',errors='replace')
 records.append(record)
summary={'cases':len(records),'passed':sum(x['exit_code']==0 for x in records),'failed':sum(x['exit_code']!=0 for x in records),'records':records}
(r/'logs/module2_reference_inputs.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf8');print('Reference input checks:',summary['passed'],'/',summary['cases'],'passed; details in logs/module2_reference_inputs.json')

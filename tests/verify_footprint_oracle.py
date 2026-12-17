"""Independent Fraction oracle; no production geometry calls or float acceptance tests."""
from pathlib import Path
from fractions import Fraction as F
from itertools import product
from decimal import Decimal
import subprocess,json,hashlib,time
r=Path(__file__).resolve().parents[1]
exe=r/'build/local-msvc/Debug/paper_sss.exe'
scene=r/'tests/fixtures/exact.json'

def number(text): return F(Decimal(text))
def ratio(x): return number(x['numerator'])/number(x['denominator'])
def point(p): return tuple(map(ratio,p))
def dist2(a,b): return sum((x-y)**2 for x,y in zip(a,b))
def columns(q):
 w,x,y,z=q; n=sum(t*t for t in q)
 return ((1-2*(y*y+z*z)/n,2*(x*y+w*z)/n,2*(x*z-w*y)/n),
         (2*(x*y-w*z)/n,1-2*(x*x+z*z)/n,2*(y*z+w*x)/n))
def expected(path,leg):
 tl=[F(-1)]*3;th=[F(1)]*3;rl=rh=None;c=None
 for step in path.split(',') if path else []:
  code=int(step[1])
  if step[0]=='R' and c is None:
   c=code;rl=[F(-1)]*4;rh=[F(1)]*4;rh[c]=F(-1)
  else:
   lo,hi,axes=(tl,th,range(3)) if step[0]=='T' else (rl,rh,[k for k in range(4) if k!=c])
   for bit,k in enumerate(axes):
    mid=(lo[k]+hi[k])/2
    if code>>bit&1:lo[k]=mid
    else:hi[k]=mid
 tc=tuple((a+b)/2 for a,b in zip(tl,th));rt2=sum(((b-a)/2)**2 for a,b in zip(tl,th))
 if c is None:return tc,rt2,None,None,leg*leg,None
 clusters=[[],[]]
 # Different corner order from C++; compare sets rather than shared child-code ordering.
 for bits in product((0,1),repeat=3):
  q=rl[:]
  for k,b in zip([k for k in range(4) if k!=c],bits):q[k]=rh[k] if b else rl[k]
  for j,p in enumerate(columns(q)):clusters[j].append(tuple(leg*x for x in p))
 means=[tuple(sum(p[k] for p in cluster)/8 for k in range(3)) for cluster in clusters]
 radii=[max(dist2(p,means[j]) for p in cluster) for j,cluster in enumerate(clusters)]
 return tc,rt2,clusters,means,max(radii),(rl,rh,c,radii)

paths=['']+['R'+str(c) for c in range(4)]
paths += ['T3,R'+str(c)+',R'+str((c+2)%8)+',T7' for c in range(4)]
paths += ['R'+str(c)+',R0,R6,R'+str(c+1)+',T1,T4' for c in range(4)]
paths += ['R2,'+','.join('R'+str(i%8) for i in range(12))]
records=[];unequal=False
before=hashlib.sha256(scene.read_bytes()).hexdigest()
for path in paths:
 t=time.perf_counter();args=[str(exe),'--inspect-footprint',str(scene)]
 if path:args+=['--cell',path]
 run=subprocess.run(args,capture_output=True,check=True);report=json.loads(run.stdout,parse_float=Decimal)
 leg=number(report['robot_leg_exact']);tc,rt2,clusters,means,d2,detail=expected(path,leg)
 assert report['planner_available'] is False and report['collision_available'] is False
 assert ratio(report['translation_radius_squared'])==rt2
 assert ratio(report['shared_rotation_radius_squared'])==d2
 assert point(report['hull_balls'][2]['center'])==tc
 assert ratio(report['hull_balls'][2]['radius']['first_squared'])==0
 for j in range(3):
  ball=report['hull_balls'][j];a=ratio(ball['radius']['first_squared']);b=ratio(ball['radius']['second_squared']);assert b==rt2
  if j<2:assert a==d2
  low,high=map(lambda x:F(x),ball['radius_bounds_32'])
  # Squaring twice compares sqrt(a)+sqrt(b) exactly without sqrt or tolerance.
  def below(value):
   if value<0:return True
   residual=value*value-a-b
   return residual<0 or residual*residual<=4*a*b
  assert below(low) and (not below(high) or (high*high-a-b>=0 and (high*high-a-b)**2==4*a*b))
 if clusters is not None:
  for j in range(2):
   assert set(map(point,report['clusters'][j]))==set(clusters[j])
   assert point(report['hull_balls'][j]['center'])==tuple(x+y for x,y in zip(tc,means[j]))
  lo,hi,c,radii=detail;unequal|=radii[0]!=radii[1]
  for coordinates in product((F(1,4),F(1,2),F(3,4)),repeat=3):
   q=lo[:]
   for k,s in zip([k for k in range(4) if k!=c],coordinates):q[k]=lo[k]+s*(hi[k]-lo[k])
   for j,p in enumerate(columns(q)):assert dist2(tuple(leg*x for x in p),means[j])<=d2
 records.append({'cell_path':path or 'root','seconds':round(time.perf_counter()-t,4),'independent_fraction_match':True,'interior_checks':0 if clusters is None else 54})
assert unequal,'oracle must cover differing A/B cluster radii'
assert before==hashlib.sha256(scene.read_bytes()).hexdigest()
summary={'cases':len(records),'passed':len(records),'source_sha256_unchanged':before,'interior_endpoint_checks':sum(x['interior_checks'] for x in records),'records':records}
(r/'logs/module4_independent_oracle.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf8')
print('Independent Fraction footprint checks:',len(records),'passed;',summary['interior_endpoint_checks'],'exact interior vertex checks')


from pathlib import Path
from fractions import Fraction as F
from itertools import combinations
import random
r=Path(__file__).resolve().parents[1]
# Reuse only the independent Fraction linear solver and elementary vector helpers.
namespace={'__file__':str(r/'tests/generate_icc_oracle.py')};code=(r/'tests/generate_icc_oracle.py').read_text(encoding='utf8');exec(code[:code.index('rng=random.Random')],namespace)
solve=namespace['solve'];dot=namespace['dot'];sub=namespace['sub'];subsets=namespace['subsets']
def intersects(feature,hull):
 best=None
 for aa in subsets(feature):
  for hh in subsets(hull):
   w=sub(aa[0],hh[0][0]);radius=hh[0][1];columns=[sub(p,aa[0]) for p in aa[1:]]+[sub(hh[0][0],p[0]) for p in hh[1:]];rr=[F(0)]*(len(aa)-1)+[p[1]-hh[0][1] for p in hh[1:]]
   h=[[dot(x,y)-rx*ry for y,ry in zip(columns,rr)] for x,rx in zip(columns,rr)];g=[dot(w,x)-radius*rx for x,rx in zip(columns,rr)];z=solve(h,[-x for x in g]);n=len(aa)-1
   if z is None or any(x<0 for x in z) or sum(z[:n])>1 or sum(z[n:])>1:continue
   delta=tuple(w[k]+sum(t*x[k] for t,x in zip(z,columns)) for k in range(3));rad=radius+sum(t*rx for t,rx in zip(z,rr));value=dot(delta,delta)-rad*rad;best=value if best is None else min(best,value)
 assert best is not None
 return best<=0
rng=random.Random(53331);lines=[]
for i in range(120):
 t=tuple(F(rng.randrange(-1,2)) for _ in range(3));a=tuple(F(rng.randrange(-3,4)) for _ in range(3));b=tuple(F(rng.randrange(-3,4)) for _ in range(3));d=F(i%3,2);rt=F(i%2,2)
 if i<20:a=(F(5),F(1),F(0));b=(F(6),F(1),F(0));d=F(3,2)
 feature=[tuple(F(rng.randrange(-5,9),2) for _ in range(3)) for j in range(1+i%3)];ac=tuple(x+y for x,y in zip(t,a));bc=tuple(x+y for x,y in zip(t,b));hit=intersects(feature,[(t,rt),(ac,d+rt),(bc,d+rt)])
 def dec(x):return str(float(x))
 lines.append(' '.join([str(len(feature)),*[dec(x) for p in (t,a,b) for x in p],dec(d*d),dec(rt*rt),*[dec(x) for p in feature for x in p],str(int(not hit))]))
(r/'tests/fixtures/footprint_collision_oracle.tsv').write_text('\n'.join(lines)+'\n',encoding='utf8')

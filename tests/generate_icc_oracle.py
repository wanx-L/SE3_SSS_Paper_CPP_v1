from pathlib import Path
from fractions import Fraction as F
from itertools import combinations
import random
r=Path(__file__).resolve().parents[1]
def solve(a,b):
 n=len(b);a=[list(row)+[value] for row,value in zip(a,b)]
 for j in range(n):
  pivot=next((i for i in range(j,n) if a[i][j]),None)
  if pivot is None:return None
  a[j],a[pivot]=a[pivot],a[j];scale=a[j][j];a[j]=[x/scale for x in a[j]]
  for i in range(n):
   if i!=j:
    factor=a[i][j];a[i]=[x-factor*y for x,y in zip(a[i],a[j])]
 return [row[-1] for row in a]
def dot(a,b):return sum(x*y for x,y in zip(a,b))
def sub(a,b):return tuple(x-y for x,y in zip(a,b))
def subsets(a):return [s for n in range(1,len(a)+1) for s in combinations(a,n)]
def intersects(feature,apex,center,radius,threshold):
 minimum=None
 for aa in subsets(feature):
  for hh in subsets([(apex,F(0)),(center,radius)]):
   w=sub(aa[0],hh[0][0]);base=threshold+hh[0][1]
   columns=[sub(p,aa[0]) for p in aa[1:]]+[sub(hh[0][0],p[0]) for p in hh[1:]]
   rr=[F(0)]*(len(aa)-1)+[p[1]-hh[0][1] for p in hh[1:]]
   h=[[dot(x,y)-rx*ry for y,ry in zip(columns,rr)] for x,rx in zip(columns,rr)]
   g=[dot(w,x)-base*rx for x,rx in zip(columns,rr)]
   z=solve(h,[-x for x in g]);na=len(aa)-1
   if z is None or any(x<0 for x in z) or sum(z[:na])>1 or sum(z[na:])>1:continue
   delta=tuple(w[k]+sum(t*column[k] for t,column in zip(z,columns)) for k in range(3));rad=base+sum(t*rx for t,rx in zip(z,rr))
   value=dot(delta,delta)-rad*rad;minimum=value if minimum is None else min(minimum,value)
 assert minimum is not None
 return minimum<=0
rng=random.Random(53132);lines=[]
for i in range(150):
 apex=tuple(F(rng.randrange(-2,3)) for k in range(3));center=tuple(apex[k]+F(rng.randrange(-5,6)) for k in range(3));radius=F((i%4));threshold=F(i%3,2)
 feature=[tuple(F(rng.randrange(-8,9),2) for k in range(3)) for j in range(1+i%3)]
 hit=intersects(feature,apex,center,radius,threshold)
 def finite(x):return str(int(x)) if x.denominator==1 else str(float(x))
 lines.append(' '.join([str(len(feature)),*[finite(x) for p in (apex,center) for x in p],finite(radius*radius),finite(threshold*threshold),*[finite(x) for p in feature for x in p],str(int(not hit))]))
(r/'tests/fixtures/icc_oracle.tsv').write_text('\n'.join(lines)+'\n',encoding='utf8')

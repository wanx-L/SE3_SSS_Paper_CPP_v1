from pathlib import Path
from fractions import Fraction as F
from itertools import combinations
import random
r=Path(__file__).resolve().parents[1]
# An independent face-enumeration least-squares oracle for rational simplex distances.
def solve(a,b):
 n=len(b);a=[list(row)+[value] for row,value in zip(a,b)]
 for j in range(n):
  pivot=next((i for i in range(j,n) if a[i][j]),None)
  if pivot is None:return None
  a[j],a[pivot]=a[pivot],a[j];t=a[j][j];a[j]=[v/t for v in a[j]]
  for i in range(n):
   if i!=j:
    t=a[i][j];a[i]=[x-t*y for x,y in zip(a[i],a[j])]
 return [row[-1] for row in a]
def dot(a,b):return sum(x*y for x,y in zip(a,b))
def sub(a,b):return tuple(x-y for x,y in zip(a,b))
def subsets(a):return [s for k in range(1,len(a)+1) for s in combinations(a,k)]
def oracle(a,b):
 best=None
 for aa in subsets(a):
  for bb in subsets(b):
   w=sub(aa[0],bb[0]);u=[sub(p,aa[0]) for p in aa[1:]]+[sub(bb[0],p) for p in bb[1:]]
   solution=solve([[dot(x,y) for y in u] for x in u],[-dot(x,w) for x in u])
   if solution is None:continue
   na=len(aa)-1
   if any(x<0 for x in solution) or sum(solution[:na])>1 or sum(solution[na:])>1:continue
   difference=tuple(w[k]+sum(x*v[k] for x,v in zip(solution,u)) for k in range(3));d=dot(difference,difference)
   best=d if best is None else min(best,d)
 assert best is not None
 return best
rng=random.Random(50891);lines=[]
for i in range(120):
 n,m=1+i%3,1+(i//3)%3
 a=[tuple(F(rng.randrange(-5,6)) for _ in range(3)) for _ in range(n)]
 b=[tuple(F(rng.randrange(-5,6)) for _ in range(3)) for _ in range(m)]
 d=oracle(a,b);lines.append(' '.join(map(str,[n,m,*[int(x) for p in a+b for x in p],d.numerator,d.denominator])))
(r/'tests/fixtures/distance_oracle.tsv').write_text('\n'.join(lines)+'\n',encoding='utf8')

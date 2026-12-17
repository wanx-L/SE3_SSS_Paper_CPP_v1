from pathlib import Path
from decimal import Decimal as D, localcontext
import random
r=Path(__file__).resolve().parents[1]
# Independent high precision fixture computation: direct scalar half-angle formula.
with localcontext() as c:
 c.prec=160
 pi=D('3.141592653589793238462643383279502884197169399375105820974944592307816406286208998628034825342117067982148086513282306647093844609550582231725359408128481117450284')
 def trig(deg):
  a=deg%360
  if a<0:a+=360
  if a>180:a-=360
  if a<-180:a+=360
  x=a*pi/360
  st=x;ct=D(1);s=st;co=ct
  for k in range(1,180):
   st=-st*x*x/D((2*k)*(2*k+1));ct=-ct*x*x/D((2*k-1)*(2*k));s+=st;co+=ct
  return co,s
 rng=random.Random(19237)
 cases=[('0','0','0'),('180','0','0'),('45','-135','180'),('90','0','0'),('89.99999999999999999999','0','0'),('90.00000000000000000001','0','0'),('123456789012345678901234567890.125','-360000000000000000000180','-271.25')]+[tuple(str(rng.randrange(-1000000,1000000)/1000) for _ in range(3)) for i in range(12)]
 lines=[]
 for angles in cases:
  cp,sp=trig(D(angles[0]));ct,st=trig(D(angles[1]));cx,sx=trig(D(angles[2]))
  q=[cp*(ct*cx-st*sx),cp*(st*cx+ct*sx),sp*(ct*sx-st*cx),sp*(ct*cx+st*sx)]
  lines.append(' '.join([*angles,*[('0' if x.is_zero() else str(x)) for x in q]]))
 (r/'tests/fixtures/rotation_oracle.txt').write_text('\n'.join(lines)+'\n')


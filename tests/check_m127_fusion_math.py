"""Design-level integer oracle checks; not MCU performance or C carry proof."""
import json
import random
from pathlib import Path

p=(1<<127)-1
rng=random.Random(20261105)
def fold(x):
    x=(x&p)+(x>>127)
    x=(x&p)+(x>>127)
    return x-p if x>=p else x
checked=0
for n in (2,6,10):
    for case in range(3003):
        a=[(0,p-1,1)[case] if case<3 else rng.randrange(p) for _ in range(n)]
        b=[p-1 if case<3 else rng.randrange(p) for _ in range(n)]
        base=p-1 if case<3 else rng.randrange(p)
        wide=base+sum(x*y for x,y in zip(a,b))
        assert wide < (1<<258)
        assert fold(wide)==wide%p
        checked+=1
for k in (16,111):
    for x in [0,1,p-1,*[rng.randrange(p) for _ in range(3000)]]:
        rotated=((x<<k)&p)|(x>>(127-k))
        assert rotated==(x*(1<<k))%p
        checked+=1
assert (6*(p-1)**2).bit_length()==257
assert (10*(p-1)**2).bit_length()==258
out=Path(__file__).resolve().parent/'Build/m127-fusion-math'
out.mkdir(parents=True,exist_ok=True)
result=dict(passed=True,checks=checked,six_product_bits=257,ten_product_bits=258,
    nine_32bit_limbs_sufficient=True,scope='Python exact integer math only; no MCU timing, no C limb implementation verified')
(out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))

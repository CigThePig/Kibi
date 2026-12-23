"""Exhaustive, illustrative design choice. Independent direct corner-to-line projections."""
from pathlib import Path
import math,csv,itertools,json
from cadquery import Solid
out=Path("out");out.mkdir(exist_ok=True)
arm=Solid.makeCylinder(7.5,70,(0,0,0),(0,0,-1)).rotate((0,0,0),(0,-1,0),120)
def gap(h,d,r):return math.sqrt(3)/2*h-0.5*d-r
def worst(h,d):
    return min(gap(h+e,d+f,7+g) for e,f,g in itertools.product([-1,1],[-1,1],[-.5,.5]))
rows=[]
for h,d in itertools.product(range(15,26),range(12,21)):
    corner=(d+1-96,-32,h-1)
    head=Solid.makeBox(96,64,80,corner)
    nominal=gap(h,d,7)
    g=worst(h,d)
    dist=head.distance(arm) # distance between surfaces, may be zero at intersection
    assert abs(dist-max(0,g))<1e-6
    rows.append([h,d,nominal,g,dist,g>=1])
with (out/'search.csv').open('w') as f:
    w=csv.writer(f);w.writerow(['height','overhang','nominal','worst','cad_distance','worst_at_least_1mm']);w.writerows(rows)
ok=[r for r in rows if r[-1]]
pareto=[r[:2] for r in ok if not any(t[0]<=r[0] and t[1]>=r[1] and t!=r for t in ok)]
result=dict(tested=len(rows),passed=len(ok),pareto=pareto)
print(result)
(out/'search.json').write_text(json.dumps(result))
# Regression: an earlier fixture rotated a cylinder around its own axis.
wrong=Solid.makeCylinder(7.5,70,(0,0,0),(0,-1,0)).rotate((0,0,0),(0,-1,0),120)
head=Solid.makeBox(96,64,80,(19-96,-32,21))
assert abs(head.distance(wrong)-13.5)<1e-6
assert abs(head.distance(arm)-worst(22,18))<1e-6

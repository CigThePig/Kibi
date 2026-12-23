"""Hollow shoulder packaging experiment. All CAD lengths mm, MuJoCo m."""
from pathlib import Path
import json, csv, math as m
import cadquery as cq
import mujoco as mj
import numpy as np
out=Path("out");out.mkdir(exist_ok=True)
def annulus(r,hole,L):
    return cq.Workplane('XY',origin=(0,0,-L/2)).circle(r).circle(hole).extrude(L).val()
ring=annulus(25,15,16.4)
inner=annulus(12.5,5.8,10.8).rotate((0,0,0),(0,1,0),90)
gap=ring.distance(inner)
analytic=15-m.hypot(12.5,5.4)
assert abs(gap-analytic)<1e-6 and ring.isValid() and inner.isValid()
assembly=cq.Compound.makeCompound([ring,inner])
assembly.exportStep(str(out/'bare_envelopes.step'))
re=cq.importers.importStep(str(out/'bare_envelopes.step')).val()
assert len(re.Solids())==2 and abs(assembly.Volume()-re.Volume())<1e-5
# Straight radial link through the ring mid-plane intentionally crosses the motor.
arm=cq.Solid.makeCylinder(3,35,(0,-12.5,0),(0,-1,0))
overlap=ring.intersect(arm).Volume()
assert overlap>1
ring.exportStl(str(out/'ring_mm.stl'),tolerance=.01,angularTolerance=.05)
def test(n):
    asset='';geoms=''
    if n==0:
        asset='<asset><mesh name="ring" file="ring_mm.stl" scale=".001 .001 .001"/></asset>'
        geoms='<geom type="mesh" mesh="ring"/>'
    else:
        R=(.015 if n>0 else .015*m.cos(m.pi/abs(n)))
        for i in range(abs(n)):
            a=i*2*m.pi/abs(n)
            geoms+=f'<geom type="box" size="{(.025-R)/2} {.025*m.tan(m.pi/abs(n))} .0082" pos="{(.025+R)/2*m.cos(a)} {(.025+R)/2*m.sin(a)} 0" euler="0 0 {a}"/>'
    path=out/f'ring_{n}.xml'
    path.write_text(f'<mujoco><compiler angle="radian"/>{asset}<worldbody>{geoms}<body><freejoint/><geom type="sphere" size=".002"/></body></worldbody></mujoco>')
    model=mj.MjModel.from_xml_path(str(path));d=mj.MjData(model)
    rows=[]
    for theta in np.arange(0,90,.5):
        a=m.radians(theta)
        for r in [0,5,12,12.9,13.025,13.05,13.1,13.25,13.5,14,16]:
            d.qpos[:3]=[.001*r*m.cos(a),.001*r*m.sin(a),0]
            mj.mj_forward(model,d)
            rows.append((n,theta,r,r>13,d.ncon>0))
    if abs(n)==64:
        # Off-grid challenge at face centre and between adjacent boxes.
        for degrees,r in [(180/64,13.010),(0,12.990)]:
            a=m.radians(degrees)
            d.qpos[:3]=[.001*r*m.cos(a),.001*r*m.sin(a),0]
            mj.mj_forward(model,d)
            challenge.append(dict(boxes=n,angle=degrees,r_mm=r,actual=r>13,sim=d.ncon>0))
    return rows
summary={};rows=[];challenge=[]
for n in (0,8,16,32,64,-64):
    data=test(n)
    rows.extend(data)
    summary[n]=dict(tests=len(data),false_positive=sum(1 for *_,actual,sim in data if sim and not actual),false_negative=sum(1 for *_,actual,sim in data if actual and not sim),miss_bound_mm=None if n<=0 else 13*(1/m.cos(m.pi/n)-1))
assert summary[0]['false_positive']>0 and summary[32]['false_negative']>0 and summary[64]['false_negative']==0
with (out/'contacts.csv').open('w') as f:
    w=csv.writer(f);w.writerow(['boxes_0_mesh_negative_inset','angle_deg','sphere_center_radius_mm','analytic_contact','mujoco_contact']);w.writerows(rows)
# independent solid checks, sphere at five radii
vol={}
for r in [0,12.9,13.025,13.1,16]:
    s=cq.Workplane('XY', origin=(r,0,0)).sphere(2).val()
    vol[r]=s.intersect(ring).Volume()
    assert (vol[r]>1e-8)==(r>13)
assert challenge[0]['sim']==False and challenge[2]['sim']==True and challenge[3]['sim']==True
res=dict(challenge=challenge,cadquery=cq.__version__,mujoco=mj.__version__,gap_mm=gap,calculated_mm=analytic,step_solids=len(re.Solids()),step_volume_delta_mm3=re.Volume()-assembly.Volume(),radial_arm_overlap_mm3=overlap,ball_overlap_mm3=vol,collision_summary=summary)
print(json.dumps(res,indent=2));(out/'ring_result.json').write_text(json.dumps(res,indent=2))

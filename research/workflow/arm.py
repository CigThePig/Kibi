"""Two complementary tests. Synthetic dimensions for a 250 mm design study."""
import cadquery as cq
import numpy as np
from pathlib import Path
import math as m,csv,json,mujoco as mj
out=Path("out");out.mkdir(exist_ok=True)
# Centred carrier, two perpendicular hinges. Masses on local negative Z. SI.
def make(arm,pay):
    return f"""<mujoco><option gravity="0 0 -9.81"/><worldbody>
    <body name="carrier"><joint axis="1 0 0"/><geom type="sphere" size=".003" mass=".003"/>
    <body name="link"><joint axis="0 -1 0"/>
    <geom type="capsule" size=".007" fromto="0 0 0 0 0 -.070" mass="{arm/1000}"/>
    <geom type="sphere" size=".006" pos="0 0 -.070" mass="{pay/1000}"/>
    </body></body></worldbody></mujoco>"""
err=0; peak={}; count=0
with (out/'static.csv').open('w') as f:
    w=csv.writer(f);w.writerow(['arm_g','payload_g','front_deg','side_deg','mujoco_1_Nm','mujoco_2_Nm','formula_1_Nm','formula_2_Nm'])
    for arm in [30,50,80]:
        for pay in [0,20,50]:
            xml=make(arm,pay)
            model=mj.MjModel.from_xml_string(xml);data=mj.MjData(model)
            if (arm,pay)==(50,20): (out/'two_hinges.xml').write_text(xml)
            M=9.81*(arm*35+pay*70)*1e-6
            peak[f'{arm}g_{pay}g']=M
            for a in range(-30,151,5):
                for b in range(0,151,5):
                    x,y=m.radians(a),m.radians(b)
                    data.qpos[:]=[x,y]
                    data.qvel[:]=0;data.qacc[:]=0
                    mj.mj_inverse(model,data)
                    expected=[M*m.sin(x)*m.cos(y),M*m.cos(x)*m.sin(y)]
                    err=max(err,max(abs(data.qfrc_inverse-expected)))
                    w.writerow([arm,pay,a,b,*data.qfrc_inverse,*expected]);count+=1
assert err<1e-10 and count==10323
# Front view. +X out, +Z up. Shoulder at (28,0). Head box to x=48, z>=15.
# z=15 is relative to shoulder, not floor. Compare analytic and CAD tests.
def angle(dx,h,r=7):
    return 90+m.degrees(m.atan2(h,dx)-m.asin(r/m.hypot(h,dx)))
def check(dx,h):
    boundary=angle(dx,h)
    head=cq.Solid.makeBox(96,64,80,(dx-96,-32,h))
    shaft=cq.Solid.makeCylinder(7,70,(0,0,0),(0,0,-1))
    rows=[]
    for deg in [0,90,boundary-.1,boundary+.1,120,135]:
        obj=shaft.rotate((0,0,0),(0,-1,0),deg)
        v=obj.intersect(head).Volume()
        assert (v>1e-6)==(deg>boundary)
        rows.append([deg,v])
    return dict(overhang=dx,height=h,first_contact_deg=boundary,CAD_angle_and_volume_mm3=rows)
summary=dict(samples=count,peak_error_Nm=float(err),horizontal_Nm=peak,head=[check(dx,h) for dx,h in [(20,15),(20,20),(15,15),(15,20)]])
(out/'arm_result.json').write_text(json.dumps(summary,indent=2))
print(count,err,peak,[r['first_contact_deg'] for r in summary['head']])

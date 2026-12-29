"""Where the load goes in the drawn rod legs, and how much of what each part can bear that is. Hand formulas on the real shapes, no finite elements.

    python engine/character/leg_loads.py            a table
    python engine/character/leg_loads.py --write    into design/legs/bench.json and the README

Two loads. landing: everything Kibi weighs on one leg, twice over, as after a small hop. blocked: a servo pushes with all that its limit allows while something holds the leg.
From the sole up the push goes through the shoe into the ankle roll servo and its bearing, the ankle, two ball bearings, the shin, two ball bearings, the thigh, two ball
bearings, the yoke, two ball bearings and the tongue of the pelvis, and four screws into the frame of the chest. The bearings of a joint take the whole push and everything that
wants to tip the leg sideways. Only the turning moment about the axis of the joint goes through crank and rod.

    bearing    push, half of the rod's force, and the tipping moment over the distance between the two bearings, against the static rating of the maker
    screw      bending of the 3 mm screw between tongue and bearing, against 640 MPa. The brass spacers around it help and are not counted
    lug        pull on what is left beside the bearing in one cheek
    section    the frame cut open every millimetre between its joints: push, plus bending both ways, at the worst corner. The rod next to it is added as a push
    rod        buckling between its ends, both ends free to turn
    pin        the 2 mm screw that carries a rod end, bent by its force
    rod end    a plastic ball link. Nobody states what it holds, so 60 N are allowed and 40 at the worst until one has been pulled apart

The gate of requirements.json, three times over and 1.5 at the worst, is for the landing. What falls short of it is in bold.
"""
import argparse
import json
import math
import sys

import manifold3d as m3
import numpy as np

import body                     # noqa: F401, E402  puts the other folders on the path
import host
import leg_tune
import robot as rb
import rods
from leg_moves import PACE, over_foot
from leg_study import GATES, HIGH, KIND, LOW, MID, RANGES, RULES, SERVOS, at_servo, put, ready
from bay import SPEC as DRAWING
from legplan import D
from rodleg import EARS, Leg

STEEL = 640.                    # MPa, class 8.8 at the start of bending for good
CORE = {2: 1.57, 3: 2.39}       # mm, inside of the thread
E_MODULUS = {"PETG": (1500., 2000.), "steel": (2e5, 2e5)}       # MPa, low and nominal
G = 9.80665e-3                  # N per g


def below(r, t, sway, depth):
    """Push and moment that each joint of the right leg passes on when it stands alone: N, N.mm about the middle of the joint, in the directions of the link above, and the torque at joint and servo in N.mm."""
    st, held = host.static_state(r, t, sway, depth), host.holding(r, t, sway, depth, share=1.)
    servo = at_servo(r, st["angles"], held)
    f, index, mass_g = st["frames"], {k: i for i, k in enumerate(r.links)}, st["masses"]
    chain = [j for j in r.joints if j.name in {f"right_{k}" for k in ("hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")}]
    push = np.array([st["com"][0], st["com"][1], 0.])
    out = {}
    for k, j in enumerate(chain):
        R, at = f[j.parent][0], f[j.child][1]
        force, moment = np.array([0, 0, mass_g.sum()*G]), np.cross(push-at, [0, 0, mass_g.sum()*G])
        for q in chain[k:]:
            i = index[q.child]
            force, moment = force-[0, 0, mass_g[i]*G], moment+np.cross(st["centres"][i]-at, [0, 0, -mass_g[i]*G])
        axis = np.array(j.axis, float)
        moment = R.T@moment
        out[KIND(j.name)] = dict(push=float(np.linalg.norm(force)), force=R.T@force, moment=moment, turning=float(abs(axis@moment)), tipping=float(np.linalg.norm(moment-axis*(axis@moment))),
                                 joint=abs(1e3*held[j.name]), servo=abs(1e3*float(servo[j.name])), axis=axis, angles=st["angles"])
    return out


def corners(section):
    """Area, middle and second moments of what a cut leaves, and its corners."""
    A = Sx = Sy = Ixx = Iyy = Ixy = 0.
    pts = []
    for loop in section.to_polygons():
        p = np.asarray(loop, float)
        q = np.roll(p, -1, axis=0)
        w = p[:, 0]*q[:, 1]-q[:, 0]*p[:, 1]
        A += w.sum()/2
        Sx += ((p[:, 0]+q[:, 0])*w).sum()/6
        Sy += ((p[:, 1]+q[:, 1])*w).sum()/6
        Iyy += ((p[:, 0]**2+p[:, 0]*q[:, 0]+q[:, 0]**2)*w).sum()/12
        Ixx += ((p[:, 1]**2+p[:, 1]*q[:, 1]+q[:, 1]**2)*w).sum()/12
        Ixy += ((p[:, 0]*q[:, 1]+2*p[:, 0]*p[:, 1]+2*q[:, 0]*q[:, 1]+q[:, 0]*p[:, 1])*w).sum()/24
        pts.append(p)
    if A <= 0:
        return None
    x, y = Sx/A, Sy/A
    return A, np.array([x, y]), Ixx-A*y*y, Iyy-A*x*x, Ixy-A*x*y, np.concatenate(pts)


def worst_cut(mesh, heights, load, rod_n):
    """Largest stress in MPa over the cuts through one printed frame, and where. load(z) gives push and both bending moments there."""
    solid = m3.Manifold(m3.Mesh(np.asarray(mesh[0], np.float32), np.asarray(mesh[1], np.uint32)))
    found = (0., None, None)
    for z in heights:
        got = corners(solid.slice(float(z)))
        if got is None:
            continue
        A, mid, Ixx, Iyy, Ixy, pts = got
        N, Mx, My = load(z)
        d = pts-mid
        k = Ixx*Iyy-Ixy**2
        bend = ((Mx*Iyy+My*Ixy)*d[:, 1]-(My*Ixx+Mx*Ixy)*d[:, 0])/k
        s = (N+rod_n)/A+np.abs(bend).max()
        if s > found[0]:
            found = float(s), float(z), float(A)
    return found


def main_table(times=2.):
    r, t = ready("poised")
    sway = over_foot(r, t, "right", PACE["inside_mm"], None, RULES["loads"]["landing"]["depth"])
    L, leg = below(r, t, sway, RULES["loads"]["landing"]["depth"]), Leg()
    parts = {p.name: p for p in body.solids(r)}
    b, piv, cheek = D["bearing"], D["pivot"], leg.cheek
    mpa, more = RANGES["print_strength_mpa"], RANGES["mass"][HIGH]
    out = []

    def add(kind, what, load, bears, low, unit):
        out.append(dict(kind=kind, part=what, load=round(load, 2), bears=round(bears, 1), unit=unit, nominal=round(bears/load, 2), worst=round(low/(load*more), 2)))
    apart = {**{k: 2*cheek[0]+b["wide"] for k in ("hip_pitch", "knee", "ankle_pitch")}, "hip_roll": EARS[0]-EARS[1]+2*D["joint"]["spacer"][1]-b["wide"]}
    tongue = D["joint"]["tongue"]/2
    rows = {}
    for k in ("hip_roll", "hip_pitch", "knee", "ankle_pitch"):
        v, row = L[k], r.dims["rods"][f"right_{k}"]
        rod = rods.Rod(row)
        q = np.radians([v["angles"][c[0]] for c in row["chain"]])
        sine = float(rod.shape(q)["crank_sine"])
        limit = r.dims["torque_limits"][f"right_{k}"]*SERVOS["STS3032"]["stall"]
        grid = np.radians(np.linspace(*r.joint(f"right_{k}").limits, 61))[:, None]
        rows[k] = dict(rod_n=times*v["servo"]/(row["radius"]*sine), blocked_n=float(np.max(limit/(row["radius"]*rod.shape(grid)["crank_sine"]))), length=rod.length, ball=D[k].get("end") != "pivot")
        name = k.replace("_", " ")
        on_bearing = times*(v["push"]/2+v["tipping"]/apart[k])+rows[k]["rod_n"]/2
        add("bearing", f"{name}, one MR85ZZ", on_bearing, b["static_n"], b["static_n"]*.8, "N")
        reach = (cheek[0]+b["wide"]/2-tongue) if k != "hip_roll" else D["joint"]["spacer"][1]-b["wide"]/2
        add("screw", f"{name}, M3 screw", on_bearing*reach/(math.pi*CORE[3]**3/32), STEEL, STEEL*.9, "MPa")
        rest = 2*(D["joint"]["round"]-b["outer"]-b["seat"])*D["joint"]["cheek"]
        add("lug", f"{name}, cheek beside a bearing", max(0.1, times*(v["tipping"]/apart[k]-v["push"]/2)+rows[k]["rod_n"]/2)/rest, mpa[MID], mpa[LOW], "MPa")
    half = leg.half
    for part, top, low, nearby in (("right thigh", "hip_pitch", "knee", "hip_pitch"), ("right shin", "knee", "ankle_pitch", "ankle_pitch")):
        a, c, long = L[top], L[low], half
        m0, m1 = np.abs(a["moment"][:2]), np.abs(c["moment"][:2])
        load = lambda z, long=long, m0=m0, m1=m1, a=a: (times*a["push"], *(times*(m0+(m1-m0)*min(1, max(0, -z/long)))))
        s, z, area = worst_cut(parts[part].mesh, np.arange(-7., -long+7., -1.), load, rows[nearby]["rod_n"])
        add("section", f"{part[6:]} frame, {-z:.0f} mm below its joint, {area:.0f} mm² left", s, mpa[MID], mpa[LOW], "MPa")
    for k, v in rows.items():
        name = k.replace("_", " ")
        if v["ball"]:
            free, i, (lo, mid) = v["length"]-2*(D["ball"]["eye"]+.7), math.pi*CORE[2]**4/64, E_MODULUS["steel"]
            free = max(free, v["length"])                       # the balls let it turn there
            add("rod end", f"{name}, plastic ball link pulled", v["rod_n"], RULES["gates"]["rod"]["force_n"], 40., "N")
        else:
            free, i, (lo, mid) = v["length"], piv["waist"]*(piv["wide"]+piv["lip"][1])**3/12, E_MODULUS["PETG"]
            add("bearing", f"{name}, MR63ZZ in the rod", v["rod_n"], piv["static_n"], piv["static_n"], "N")
        add("rod", f"{name}, rod of {v['length']:.0f} mm buckles", v["rod_n"], math.pi**2*mid*i/free**2, math.pi**2*lo*i/free**2, "N")
        add("rod, blocked", f"{name}, the same with the servo at its limit", v["blocked_n"], math.pi**2*mid*i/free**2, math.pi**2*lo*i/free**2, "N")
        stand = piv["wide"]/2+piv["washer"][1] if not v["ball"] else D["ball"]["stand"]-D["ball"]["base"]/2
        add("pin, blocked", f"{name}, M2 pin of a rod end at the limit", v["blocked_n"]*stand/(math.pi*CORE[2]**3/32), STEEL, STEEL*.9, "MPa")
    # The horn of the servo in the shoe carries the leg together with the bearing behind it.
    v, shared, front = L["ankle_roll"], DRAWING["joint"], D["foot"]["front"]
    rear = D["joint"]["neck"]+.7+shared["back"]+shared["boss"][1]+D["foot"]["behind"]+shared["seat"]+shared["idler_plate"]/2       # how far behind the leg the post in the shoe stands
    on_post = times*(v["push"]*front/(front+rear)+v["tipping"]/(front+rear))
    add("lug", "ankle roll, plain bearing in the post of the shoe", on_post/(2*shared["spacer"][0]*shared["idler_plate"]), mpa[MID], mpa[LOW], "MPa")
    add("lug", "ankle roll, that post beside its hole", on_post/(2*(6.4-shared["spacer_hole"])*shared["idler_plate"]), mpa[MID], mpa[LOW], "MPa")
    add("horn", "ankle roll, three M2 screws in the horn, sheared by the turning moment", times*v["joint"]/(3*6.), .6*STEEL*math.pi*CORE[2]**2/4, .5*STEEL*math.pi*CORE[2]**2/4, "N")
    pull = times*np.linalg.norm(L["hip_roll"]["moment"])/(2*26.5)+times*L["hip_roll"]["push"]/4
    add("screw in plastic", "pelvis on the chest frame, one of four M2.5", pull, RANGES["screw_pull_n"][MID]*1.25, RANGES["screw_pull_n"][LOW]*1.25, "N")
    return out, {k: {q: (round(x, 1) if isinstance(x, float) else x) for q, x in v.items()} for k, v in rows.items()}, {k: {q: round(float(v[q]), 1) for q in ("push", "turning", "tipping", "joint", "servo")} for k, v in L.items()}


def tables(rows, rod, load):
    need = GATES["strength"]
    t = ["| | Load | It bears | Times over | At its worst |", "| --- | --: | --: | --: | --: |"]
    for v in rows:
        flag = "**" if "blocked" not in v["kind"] and (v["nominal"] < need["nominal"] or v["worst"] < need["worst"]) else ""
        t.append(f"| {v['part'][0].upper()+v['part'][1:]} | {v['load']:.3g} {v['unit']} | {v['bears']:.3g} {v['unit']} | {flag}{v['nominal']:.1f}{flag} | {flag}{v['worst']:.1f}{flag} |")
    return "\n".join(t)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--write", action="store_true")
    a = p.parse_args(argv)
    rows, rod, load = main_table()
    print(tables(rows, rod, load))
    print("one leg alone, once the weight:", json.dumps(load))
    if a.write:
        leg_tune.keep(strength=dict(rows=rows, rods=rod, alone=load))
        put(dict(strength=tables(rows, rod, load)))


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

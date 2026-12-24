"""An extra, outside the ranking: can the ten-servo legs lift one foot, put it down further forward and stand on both again?

    python step.py OUT.json

The two-servo legs cannot do this at all, because one servo drives both thighs. This is a single slow step, not walking.
"""
import json
import math
from pathlib import Path
import sys

import numpy as np

import bench
import host
import kibi
import robot as rb
import trials

BUILD = dict(lower="L10", servos=None)
TIMES = dict(over=(.6, 1.8), up=(2.1, 2.7), down=(2.9, 3.5), back=(3.9, 5.1), end=7.)


def ease(t, a, b):
    s = np.clip((t-a)/(b-a), 0, 1)
    return 10*s**3-15*s**4+6*s**5


def path(robot, lift, stride, sway, t):
    """Requested leg angles in deg, with the right foot lifted and moved. Also the share of the weight on the right foot."""
    over = ease(t, *TIMES["over"])*(1-ease(t, *TIMES["back"]))
    high = ease(t, *TIMES["up"])*(1-ease(t, *TIMES["down"]))
    ahead, follow = ease(t, *TIMES["up"]), ease(t, *TIMES["back"])
    both = rb.leg_pose(robot, -sway*over, np.zeros(len(t)))
    raised = rb.leg_pose(robot, -sway*over, lift*high)
    d = robot.dims["d"]
    turn = lambda mm: np.degrees(np.arctan2(mm, d["hip_pitch_z"]-d["ankle_pitch_z"]))
    out = {k: (raised if k.startswith("right") else both)[k].copy() for k in both}
    # The hips follow by half the stride once both feet are down.
    for side, mm in (("right", stride*ahead-stride/2*follow), ("left", -stride/2*follow)):
        out[f"{side}_hip_pitch"] += turn(mm)
        out[f"{side}_ankle_pitch"] -= turn(mm)
    return out, .5*(1-over)


def plan(robot, table, lift, stride, sway):
    """The usual plan for the sway alone, corrected for the raised leg and for one foot carrying everything."""
    t = trials.grid(TIMES["end"])
    move = host.Motion("step", t, sway=-sway*ease(t, *TIMES["over"])*(1-ease(t, *TIMES["back"])), marks=dict(last=TIMES["back"][1]))
    p = host.Plan(robot, table, move)
    want, share = path(robot, lift, stride, sway, t)
    ticks = np.arange(0, len(t), 1000//host.RATE)
    look = np.minimum(ticks+20, len(t)-1)
    spec, base = robot.upper_spec, p.path.copy()
    old_share, old_state = host.static_share, host.static_state
    hold = p.hold.copy()
    legs = [n for n in p.names if n in want]
    coarse = np.arange(0, len(t), 40)
    found = []
    try:
        for i in coarse:
            host.static_share = lambda st, s=float(share[i]): s
            def state(*a, on=float(share[i]), **k):
                st = old_state(*a, **k)
                if on < .1:                                 # on one foot, the floor pushes right under the centre of mass
                    left = st["feet"][1].copy()
                    left[0] = st["com"][0]
                    st["feet"] = (st["feet"][0], left)
                return st
            host.static_state = state
            h = host.holding(robot, table, float(move.sway[i]), 0.)
            found.append([h[n] for n in legs])
    finally:
        host.static_share, host.static_state = old_share, old_state
    for m, n in enumerate(legs):
        c = p.names.index(n)
        p.path[:, c] = want[n]
        hold[:, c] = np.interp(t, t[coarse], np.array(found)[:, m])
        a = rb.actuator(spec, next(j.servo for j in robot.driven if j.name == n))
        electric, slope = (a["stall"]+a["coulomb"])*1e-3, a["stall"]*1e-3/(a["no_load_rpm"]*math.pi/30)
        rate = lambda q: np.gradient(np.radians(q), host.MS)
        lash = math.radians(a["lash_deg"])/2
        extra = np.radians(want[n]-base[:, c])+(slope*(rate(want[n])-rate(base[:, c]))+hold[:, c]-p.hold[:, c])/(spec["controller"]["duty_per_rad"]*electric)
        extra = extra+lash*(np.tanh(hold[:, c]/5e-3)-np.tanh(p.hold[:, c]/5e-3))
        p.command[:, c] += extra[look]
    p.hold = hold
    return p, move


def judge(rec, stride):
    t, load = rec["time"], rec["load"]
    feet = rec["feet"].astype(float)
    tilt = np.degrees(np.arccos(np.clip(rec["up"].astype(float)@rec["down"], -1, 1)))
    air = load[:, 0] < 1e-4
    middle = (t > TIMES["up"][1]) & (t < TIMES["down"][0])
    end = t > t[-1]-1
    share = load[:, 0]/np.maximum(load.sum(1), 1e-9)
    out = dict(largest_tilt_deg=float(tilt.max()), fell=bool(tilt.max() > 30), foot_off_the_floor=bool(air[middle].all()), time_in_air_s=float(air.sum()*(t[1]-t[0])),
               lowest_clearance_mm=float((feet[middle, 0, 2]-feet[0, 0, 2]).min()), moved_forward_mm=float(feet[end, 0, 1].mean()-feet[0, 0, 1]), other_foot_slid_mm=float(np.linalg.norm(feet[:, 1, :2]-feet[0, 1, :2], axis=1).max()),
               tilt_at_end_deg=float(tilt[end].mean()), share_right_at_end=float(share[end].mean()), rated_torque=float((rec["rms_torque"]/rec["rated"]).max()), stray=dict(rec["strays"]), complete=rec["ended"] == "complete")
    out["stepped"] = bool(out["complete"] and not out["fell"] and out["foot_off_the_floor"] and out["moved_forward_mm"] > .7*stride and out["tilt_at_end_deg"] < 3 and .35 < out["share_right_at_end"] < .65 and not out["stray"])
    return {k: round(v, 3) if isinstance(v, float) else v for k, v in out.items()}


def attempt(lift=5., stride=10., sway=None, case=None, control=None):
    robot, table = bench.ready(BUILD)
    sway = sway or host.sway_limit(robot)
    p, move = plan(robot, table, lift, stride, sway)
    if control:
        p.c.update(control)
    rec = trials.run(robot, table, move, case, plan=p)
    return dict(lift_mm=lift, stride_mm=stride, sway_mm=round(sway, 2), case=case or {}, **judge(rec, stride)), rec


def job(j):
    r, _ = attempt(**{k: v for k, v in j.items() if k != "name"})
    return dict(name=j["name"], **r)


def study(crew):
    """The step at its nominal size, under every declared hard condition, and at larger sizes."""
    exp = trials.experiment()
    hard = [dict(name=n, case=c) for n, c in exp["cases"].items()]
    size = [dict(name=f"{d:g} mm forward, {h:g} mm up", lift=float(h), stride=float(d)) for h, d in ((5, 15), (5, 20), (5, 25), (8, 10), (10, 20))]
    rows = list(crew.map(job, hard+size))
    n = len(hard)
    return dict(evidence="simulation only, tried after the designs were frozen and not part of the ranking", revision=kibi.revision(), build=BUILD, times_s=TIMES, conditions=rows[:n], sizes=rows[n:],
                passed=sum(r["stepped"] for r in rows[:n]), of=n, fell=[r["name"] for r in rows if r["fell"]])


if __name__ == "__main__":
    with bench.pool() as crew:
        found = study(crew)
    Path(sys.argv[1]).write_text(json.dumps(found, indent=1)+"\n")
    for r in found["conditions"]+found["sizes"]:
        print("steps" if r["stepped"] else "FALLS" if r["fell"] else "misses", r["name"], r["moved_forward_mm"], r["largest_tilt_deg"], r["tilt_at_end_deg"], r["share_right_at_end"], r["lowest_clearance_mm"], r["rated_torque"], r["stray"])
    print(found["passed"], "of", found["of"])

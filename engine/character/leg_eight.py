"""The other way to build the legs, for comparison: the rod legs without a knee servo. A rod from the hip to the shin bends the knee twice as far as the hip, the other way.

    python engine/character/leg_eight.py                sizes of the coupling, and what its servos have to hold
    python engine/character/leg_eight.py --trials       the 18 required trials and the 36 hard cases on it. About five minutes

Eight servos instead of ten. The body stays above its feet whatever the knees do, so this leg can stand, sway, dip and lift a foot, but it can not put a foot ahead of the hip
or lean the body from the hips. It is not drawn. It takes the drawn rod legs, takes the knee servo with its crank out and keeps the knee rod and its two pins as the
weight of the coupling. So it is a real body in the simulator, a little heavier than it would have to be, and its shin could be slimmer than the one it borrows.

The hip pitch servo now lifts the body alone, through hip and knee at once, so a spring at the knee has to help it. The spring is in the simulated body as well.
"""
import argparse
import copy
from dataclasses import replace
import math
import sys

import numpy as np

import body                     # noqa: F401, E402  puts the other folders on the path
import bench
import cad
import host
import mass
import robot as rb
import rods
from leg_command import DESIGN  # noqa: F401
from legplan import D

NAME, FROM = "eight", "poised"
RATIO = -2.                     # knee per hip pitch
GONE = ("knee servo", "knee tab screws", "knee horn", "knee crank", "knee crank pin")
SPRING = dict(zero=-30., rate=1.0)       # mN.m with the knee straight, and more for every degree. It pushes the knee straight, and so against a knee that counts down when it bends
LINK = dict(yoke=14.3, shin=7.6, yoke_deg=18.8, shin_deg=38.2)          # how far the two pins of the coupling are from hip and knee, and how high above straight ahead. The best of 30,000 by chance


def coupling():
    """The rod between a pin on the hip yoke and a pin on the shin, both across the thigh, solved like every other rod: the thigh holds the crank, which here is the shin."""
    half = body.build([FROM]).dims["half"]
    a, b = math.radians(LINK["yoke_deg"]), math.radians(LINK["shin_deg"])
    # Seen from the thigh, the yoke turns the other way when the hip turns.
    row = dict(kind="rod", centre=[0, 0, -half], axis=[1, 0, 0], zero=[0, math.cos(b), math.sin(b)], radius=LINK["shin"], ball=[0, LINK["yoke"]*math.cos(a), LINK["yoke"]*math.sin(a)],
               chain=[["hip_pitch", -1, [0, 0, 0], [1, 0, 0]]])
    return rods.Rod(row)


def ready():
    """The robot and its weights, put where bench.py looks for bodies it has drawn already."""
    key = f'{{"config": ["{NAME}"]}}'
    if key in bench._seen:
        return bench._seen[key]
    r, t = bench.ready(dict(config=[FROM]))
    r, t = copy.copy(r), dict(t, links=dict(t["links"]))
    high = -r.joint("right_knee").limits[0]/abs(RATIO)
    r.joints = [replace(j, servo=None, follows=(j.name.replace("knee", "hip_pitch"), RATIO)) if j.name.endswith("_knee") else replace(j, limits=(0., high)) if j.name.endswith("_hip_pitch") else j for j in r.joints]
    r.servos = {k: v for k, v in r.servos.items() if not k.endswith("_knee")}
    r.dims = dict(r.dims, id=NAME, rods={k: v for k, v in r.dims["rods"].items() if not k.endswith("_knee")}, springs={**r.dims["springs"], **{f"{s}_knee": dict(SPRING) for s, _ in rb.SIDES}})
    left = [p for p in mass.carried(bench.ready(dict(config=[FROM]))[0], cad.everything(bench.ready(dict(config=[FROM]))[0])) if not (p.link.endswith("_shin") and p.name.split(" ", 1)[-1] in GONE)]
    for s, _ in rb.SIDES:
        t["links"][f"{s}_shin"] = cad.sd.weigh([p for p in left if p.link == f"{s}_shin"])
    t["total_g"] = sum(v["mass_g"] for v in t["links"].values())
    t["id"] = NAME
    bench._seen[key] = r, t
    return r, t


def one(job):
    ready()
    return bench.one(job)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--trials", action="store_true")
    a = p.parse_args(argv)
    r, t = ready()
    print(f"{NAME}: {t['total_g']:.0f} g, {len(r.driven)} servos of which {sum('hip' in j.name or 'ankle' in j.name for j in r.driven)} in the legs")
    c, spots = coupling(), np.radians([0, 10, 20, 30, 40])
    turn, slope = c(spots[:, None])
    f = c.shape(spots[:, None])
    print("hip deg", np.degrees(spots).round().tolist(), "knee deg", (-np.degrees(turn)).round(1).tolist(), "sines", np.minimum(f["crank_sine"], f["lever_sine"][..., 0]).round(2).tolist(), f"rod {c.length:.1f} mm")
    train = rods.Train(r)
    for d in (0, 7, 14, 25):
        try:
            pose = rb.complete(r, {**rb.rest(r), **{k: float(v) for k, v in rb.leg_pose(r, 0, d).items()}})
            h = host.holding(r, t, 0, d)
            q = np.radians([pose[n] for n in train.names])
            s = train.torque(q, [h.get(n, 0.) for n in train.names])
            print(f"{d} mm down:", {n[6:]: (round(1e3*h[n]), round(1e3*float(s[i]))) for i, n in enumerate(train.names) if n.startswith("right_") and n in h}, "mN.m at the joint and at the servo")
        except ValueError as why:
            print(d, why)
    if a.trials:
        from leg_tune import hard, bad
        build, exp = dict(config=[NAME]), r.exp
        for control in (None, dict(ankle_p=.4, ankle_d=.04, ankle_i=1.5)):
            with bench.pool() as crew:
                jobs = [dict(j, control=control, gaps=False) for j in bench.required(build, exp=exp)], hard(build, exp, control)
                rows = list(crew.map(one, [*jobs[0], *jobs[1]]))
            need, more = rows[:len(jobs[0])], rows[len(jobs[0]):]
            print(control or "gains of articulate:", sum(not bad(v) for v in need), "of", len(need), "required,", sum(not bad(v) for v in more), "of", len(more), "hard,", sum("fall_tilt_deg" in bad(v) for v in more), "falls")
            for v in need:
                if bad(v):
                    print("  ", v["label"], bad(v))


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main())

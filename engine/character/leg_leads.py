"""The wires of a rod leg where they cross a joint: are they long enough in every pose, do they bend too sharply, and does anything hit them?

    python engine/character/leg_leads.py
    python engine/character/leg_leads.py --search hip          looks for a way, by chance, and prints the best ones for legs.json: leads

The questions and the curve are those of arm_leads.py. Three thin wires, two for power and one for the servo bus, go from servo to servo down the leg. They cross the hip once,
over both of its axes, then the knee, then both axes of the ankle. A loop shows that a way exists with room around it, not where a soft wire really lies.
"""
import argparse
import json
import math
import sys

import manifold3d as m3
import numpy as np

import body                     # noqa: F401, E402  puts the other folders on the path
import arm_leads
import fitting
import robot as rb
from legplan import D

SPEC = D.get("leads", {})
CROSSING = {"hip": dict(joints=("hip_roll", "hip_pitch"), steps=(5, 9), near=("torso", "right_hip", "right_thigh"), parts=("pelvis frame", "right thigh")),
            "knee": dict(joints=("knee",), steps=(18,), near=("right_thigh", "right_shin", "right_knee"), parts=("right thigh", "right shin")),
            "ankle": dict(joints=("ankle_pitch", "ankle_roll"), steps=(10, 5), near=("right_shin", "right_ankle", "right_foot", "right_knee"), parts=("right shin", "right foot"))}
BEND, SPARE = 3., 2.            # mm: the sharpest bend allowed, and what a wire has to be longer than the way


def poses(robot, name, steps=None):
    """Every pose of the joints that this crossing passes, from end to end."""
    c = CROSSING[name]
    grid = np.meshgrid(*[np.linspace(*robot.joint(f"right_{j}").limits, n) for j, n in zip(c["joints"], steps or c["steps"])], indexing="ij")
    rest = {f"right_{j}": 0. for j in ("hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")}
    return [{**rest, **{f"right_{j}": float(v) for j, v in zip(c["joints"], row)}} for row in np.stack([g.ravel() for g in grid], 1)]


def near(robot, name, rows=None):
    links = CROSSING[name]["near"]
    ours = lambda p: p.link.startswith(links) and (p.link != "torso" or p.name == "pelvis frame" or p.name.startswith("right hip roll"))
    return [r for r in (rows or fitting.parts(robot, ours)) if ours(r)]


def ends(k, frames):
    out = []
    for link, at, way in (k["from"], k["to"]):
        r, p = frames[link if link == "torso" else f"right_{link}"]
        out += [r@np.array(at, float)+p, r@(np.array(way, float)/np.linalg.norm(way))]
    return out


def curves(robot, angles):
    """The loop at each crossing in one pose, for a picture."""
    f = rb.frames(robot, rb.complete(robot, {**rb.rest(robot), **angles}))
    return [arm_leads.loop(*ends(SPEC[n], f), SPEC[n]["long"]) for n in CROSSING]


def check(robot, name, k=None, rows=None):
    """How long the way is at the least and at the most, how sharply the wire bends, and what it touches."""
    k, rows = k or SPEC[name], near(robot, name, rows)
    far, sharp, hits = [], [], {}
    asked = poses(robot, name)
    for q in asked:
        f = rb.frames(robot, rb.complete(robot, {**rb.rest(robot), **q}))
        a, da, b, db = ends(k, f)
        far.append(float(np.linalg.norm(b-a)))
        p = arm_leads.loop(a, da, b, db, k["long"])
        if p is None:
            hits.setdefault("too short", []).append((0., q))
            continue
        sharp.append(arm_leads.sharpest(p))
        wire, lo, hi = arm_leads.string(p, k["thick"]/2), p.min(0)-2, p.max(0)+2
        for part in rows:
            s, corners = part.placed(f[part.link])
            if (corners.min(0) < hi).all() and (corners.max(0) > lo).all():
                v = (s ^ wire).volume()
                if v > .02:
                    hits.setdefault(part.name, []).append((round(v, 2), q))
    return dict(crossing=name, wires=k["wires"], long_mm=k["long"], least_mm=round(min(far), 1), most_mm=round(max(far), 1), spare_mm=round(k["long"]-max(far), 1), bend_mm=round(min(sharp, default=0.), 1), poses=len(asked), touches=hits)


def wrong(r):
    return bool(r["touches"]) or r["spare_mm"] < SPARE or r["bend_mm"] < BEND


def search(robot, name, seconds, seed, wide=2.4, room=.4):
    """Holes on the faces of the two frames and a length. Starts by chance, then moves the holes about as long as less of the wire is inside something in the corners of the travel."""
    import time
    from scipy.spatial import cKDTree
    import trimesh
    rng, c, rows = np.random.default_rng(seed), CROSSING[name], near(robot, name)
    look = poses(robot, name, tuple(3 if len(c["joints"]) == 2 else 5 for _ in c["joints"]))
    frames = [rb.frames(robot, rb.complete(robot, {**rb.rest(robot), **q})) for q in look]
    whole = [m3.Manifold.batch_boolean([r.placed(f[r.link])[0] for r in rows], m3.OpType.Add) for f in frames]
    two = [next(r for r in rows if r.name == n) for n in c["parts"]]
    axis = [frames[0][f"right_{j}"][1] for j in (("hip", "thigh") if name == "hip" else ("shin",) if name == "knee" else ("ankle", "foot"))]
    spots = []
    for t in two:
        points, faces = trimesh.sample.sample_surface(t.mesh, 20000, seed=int(rng.integers(1 << 30)))
        r, p = frames[0][t.link]
        close = min(np.linalg.norm(points@np.asarray(r).T+p-a, axis=1) for a in axis) if len(axis) == 1 else np.min([np.linalg.norm(points@np.asarray(r).T+p-a, axis=1) for a in axis], axis=0)
        on = close < 40
        spots.append((points[on], t.mesh.face_normals[faces][on], cKDTree(points[on])))

    def cost(state):
        k = {e: [t.link.removeprefix("right_"), s[0][i].tolist(), (w/np.linalg.norm(w)).tolist()] for e, t, s, (i, w) in zip(("from", "to"), two, spots, state[0])}
        e = [ends(k, f) for f in frames]
        k |= dict(wires=3, thick=wide, long=round(float(max(np.linalg.norm(b-a) for a, _, b, _ in e)+state[1]), 1))
        worst = max(0., k["long"]-45)*2
        for v, w in zip(e, whole):
            p = arm_leads.loop(*v, k["long"])
            if p is None:
                return 1e9, k
            worst += 20*max(0., BEND+.5-arm_leads.sharpest(p))+(w ^ arm_leads.string(p, wide/2+room)).volume()
        return worst, k
    good, tried, until = [], 0, time.time()+seconds
    while time.time() < until:
        best = None
        for _ in range(12):                                     # the best of a few starts
            state = [(int(rng.integers(len(s[0]))), None) for s in spots], rng.uniform(3, 14)
            state = [(i, s[1][i]+rng.normal(0, .4, 3)) for (i, _), s in zip(state[0], spots)], state[1]
            v, k = cost(state)
            tried += 1
            if best is None or v < best[0]:
                best = v, state, k
        still = 0
        while best[0] > .02 and still < 60 and time.time() < until:
            (h0, h1), more = best[1]
            holes, size = [h0, h1], rng.choice((1., 3., 8.))
            for j in ((0,), (1,), (0, 1))[rng.integers(3)]:
                i, w = holes[j]
                other = spots[j][2].query_ball_point(spots[j][0][i], size)
                i = int(rng.choice(other))
                w = w/np.linalg.norm(w)+rng.normal(0, .3, 3)
                holes[j] = i, w if w@spots[j][1][i] > .1 else spots[j][1][i]+rng.normal(0, .2, 3)
            state = holes, float(np.clip(more+rng.normal(0, 2), SPARE+.5, 25))
            v, k = cost(state)
            tried, still = tried+1, still+1
            if v < best[0]-1e-6:
                best, still = (v, state, k), 0
        p = [arm_leads.loop(*ends(best[2], f), best[2]["long"]) for f in frames]
        good.append((round(best[0], 2), best[2]["long"], (min(float(v[:, 0].min()) for v in p if v is not None), max(float(v[:, 0].max()) for v in p if v is not None)) if all(v is not None for v in p) else (0., 0.), best[2]))
    return tried, sorted(good, key=lambda v: v[:2])[:4]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--search", choices=list(CROSSING))
    ap.add_argument("--seconds", type=float, default=50)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    robot = body.build(["poised"])
    if a.search:
        tried, good = search(robot, a.search, a.seconds, a.seed)
        print(f"{tried} tried")
        for left, long, wide, k in good:
            k = {**k, **{e: [k[e][0], *[[round(x, 2) for x in v] for v in k[e][1:]]] for e in ("from", "to")}}
            print(f"{left:g} mm3 inside something, {long:.1f} mm, x from {wide[0]:.1f} to {wide[1]:.1f}", json.dumps(k))
        return
    bad = False
    for name in CROSSING:
        r = check(robot, name)
        bad |= wrong(r)
        print(f"{name:6} {r['wires']} wires, {r['long_mm']:g} mm free. The holes are {r['least_mm']:g} to {r['most_mm']:g} mm apart in {r['poses']} poses. Sharpest bend {r['bend_mm']:g} mm. "
              +("TOUCHES "+", ".join(f"{k} in {len(v)}" for k, v in r["touches"].items()) if r["touches"] else "Touches nothing."))
    raise SystemExit(1 if bad else 0)


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

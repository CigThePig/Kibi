"""The wires of a geared arm where they cross a joint: are they long enough in every pose, do they bend too sharply, and does anything hit them?

    python engine/character/arm_leads.py

Each crossing is one free loop between two holes, one in the part before the joint and one in the part behind it (arms.json: leads). A loop is drawn as a smooth curve
that leaves both holes straight and is exactly as long as the wire. Where a soft wire really lies between two holes depends on how it was bent before, so this shows
that a way exists with room around it. It does not show the only way. The loop at the wrist is geared.lead(): a U that rolls between the turning hand and the forearm. The wire inside a groove needs no loop.
"""
import math
import sys

import manifold3d as m3
import numpy as np

import body                     # noqa: E402  puts the other folders on the path
import fitting
import geared
import robot as rb

SPEC = geared.SPEC["leads"]
STEP = 1.2                      # mm between the points of a curve


def bent(a, da, b, db, t, n=60):
    """A curve from a to b that leaves a along da and reaches b against db. t in mm says how far it keeps each direction."""
    s = np.linspace(0, 1, n)[:, None]
    return (1-s)**3*a+3*(1-s)**2*s*(a+da*t)+3*(1-s)*s**2*(b+db*t)+s**3*b


def length(p):
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())


def loop(a, da, b, db, long):
    """The curve of that length, or None if the holes are too far apart."""
    if np.linalg.norm(b-a) >= long:
        return None
    lo, hi = 0., 4*long
    for _ in range(40):
        mid = (lo+hi)/2
        lo, hi = (mid, hi) if length(bent(a, da, b, db, mid)) < long else (lo, mid)
    return bent(a, da, b, db, lo)


def sharpest(p):
    """The smallest radius of a curve in mm."""
    u, v = p[1:-1]-p[:-2], p[2:]-p[1:-1]
    a, b, c = np.linalg.norm(u, axis=1), np.linalg.norm(v, axis=1), np.linalg.norm(p[2:]-p[:-2], axis=1)
    return float((a*b*c/np.maximum(2*np.linalg.norm(np.cross(u, v), axis=1), 1e-9)).min())


def ends(robot, frames, name, side="right"):
    """Both holes of a crossing in this pose and the way out of each."""
    k, s = SPEC[name], 1 if side == "right" else -1
    out = []
    for link, at, way in (k["from"], k["to"]):
        r, p = frames["torso" if link == "torso" else f"{side}_{link}"]
        flip = np.array([s, 1, 1])
        out += [r@(np.array(at, float)*flip)+p, r@(np.array(way, float)*flip/np.linalg.norm(way))]
    return out


def curve(robot, frames, name, side="right"):
    a, da, b, db = ends(robot, frames, name, side)
    return loop(a, da, b, db, SPEC[name]["long"])


def string(points, r):
    """The room that a wire takes, as beads on its curve. The first and last 2 mm belong to the holes."""
    far = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    at = np.arange(2+r, far[-1]-2-r, STEP)
    if not len(at):
        return m3.Manifold()
    beads = np.stack([np.interp(at, far, points[:, i]) for i in range(3)], 1)
    ball = m3.Manifold.sphere(r, 10)
    return m3.Manifold.batch_boolean([ball.translate(tuple(map(float, b))) for b in beads], m3.OpType.Add)


def poses(robot, name):
    """Every pose of the joints that this crossing passes, from end to end."""
    lim = lambda j: robot.joint(f"right_{j}").limits
    others = np.linspace(*lim("side"), 4) if name == "front" else (30.,)
    return [{"right_side": float(b), f"right_{name}": float(v)} for v in np.linspace(*lim(name), 18) for b in others]


def check(robot, name, rows=None):
    """How long the way is at the least and at the most, how sharply the wire bends, and what it touches."""
    k = SPEC[name]
    near = {"front": ("torso", "carrier", "upper"), "side": ("carrier", "upper", "rollgear"), "elbow": ("upper", "forearm", "elbowgear", "hand")}[name]
    rows = rows or fitting.parts(robot, lambda p: not p.link.startswith("left") and p.link.split("_")[-1] in near)
    far, sharp, hits = [], [], {}
    for q in poses(robot, name):
        f = rb.frames(robot, rb.complete(robot, {**rb.rest(robot), **q}))
        a, _, b, _ = ends(robot, f, name)
        far.append(float(np.linalg.norm(b-a)))
        p = curve(robot, f, name)
        if p is None:
            hits.setdefault("too short", []).append(q)
            continue
        sharp.append((sharpest(p), q))
        wire = string(p, k["thick"]/2)
        lo, hi = p.min(0)-2, p.max(0)+2
        for part in rows:
            s, corners = part.placed(f[part.link])
            if (corners.min(0) < hi).all() and (corners.max(0) > lo).all():
                v = (s ^ wire).volume()
                if v > .02:
                    hits.setdefault(part.name, []).append((round(v, 2), q))
    least = min(sharp, key=lambda v: v[0]) if sharp else (0., None)
    return dict(crossing=name, wires=k["wires"], long_mm=k["long"], least_mm=round(min(far), 1), most_mm=round(max(far), 1), spare_mm=round(k["long"]-max(far), 1), bend_mm=round(least[0], 1), poses=len(far), touches=hits)


def at_wrist(robot, rows=None):
    """The same for the lead of the hand, from one stop of the wrist to the other. It ends in the plug, so the plug does not count."""
    rows = rows or fitting.parts(robot, lambda p: p.link in ("right_forearm", "right_hand", "right_wristgear"))
    end, joint = geared.W["stop_deg"], robot.joint("right_turn")
    turns, longs, sharp, hits = np.linspace(-end, end, 32), [], [], {}
    fixed = rb.frames(robot, rb.complete(robot, {**rb.rest(robot), "right_turn": 0.}))["right_hand"]        # the lead is drawn in the frame of a hand that is not turned
    for t in turns:
        f = rb.frames(robot, rb.complete(robot, {**rb.rest(robot), "right_turn": float(t), "right_wristgear": float(t)/geared.RATIO}))
        p = np.array(geared.lead(float(t)))
        longs.append(length(p))
        sharp.append(sharpest(p))
        wire = string(p, .75).transform(np.column_stack(fixed).astype(np.float32))
        for part in rows:
            if part.name not in ("right hand lead", "right hand plug"):
                v = (part.placed(f[part.link])[0] ^ wire).volume()
                if v > .02:
                    hits.setdefault(part.name, []).append((round(v, 2), dict(right_turn=round(float(t)))))
    return dict(crossing="wrist", wires=3, long_mm=round(max(longs), 1), least_mm=round(min(longs), 1), most_mm=round(max(longs), 1), spare_mm=round(min(longs)-max(longs), 1)+0., bend_mm=round(min(sharp), 2), poses=len(turns), touches=hits)


def everything(robot=None):
    robot = robot or body.build(["articulate"])
    return [*(check(robot, n) for n in ("front", "side", "elbow")), at_wrist(robot)]


def main():
    rows, bad = everything(), False
    for r in rows:
        wrong = r["touches"] or r["spare_mm"] < 0 or r["bend_mm"] < 3
        bad |= bool(wrong)
        print(f"{r['crossing']:9} {r['wires']} wires, {r['long_mm']:g} mm free. The holes are {r['least_mm']:g} to {r['most_mm']:g} mm apart in {r['poses']} poses. Sharpest bend {r['bend_mm']:g} mm. "+("TOUCHES "+", ".join(f"{k} in {len(v)} poses" for k, v in r["touches"].items()) if r["touches"] else "Touches nothing"))
    raise SystemExit(1 if bad else 0)


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

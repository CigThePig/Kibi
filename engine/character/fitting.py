"""Do the drawn parts fit? Overlaps at rest, how far each joint turns before something touches, and whether every print is printable.

    python engine/character/fitting.py [configuration [key=value ...]]

Parts are compared as closed meshes, 0.03 mm from the drawn surface. A real print is off by more than that, so gaps matter as much as overlaps.
Shapes only: nothing here says that a part is strong enough or that a screw holds.
"""
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
import os
from pathlib import Path
import sys
import time

import manifold3d as m3
import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"whole-body"))
import body
import host
import mass
import robot as rb
import trials

TOUCH = .6                                                      # mm3 of overlap that the meshes of two touching parts make
SKIN = .08                                                      # and its thickness in mm
STEP = 5.                                                       # deg between two poses of a sweep


def solid(t):
    return m3.Manifold(m3.Mesh(np.asarray(t.vertices, np.float32), np.asarray(t.faces, np.uint32)))


class Part:
    def __init__(self, s):
        self.name, self.link, self.kind, self.module, self.colour = s.name, s.link, s.kind, s.module, s.colour
        self.mesh = trimesh.Trimesh(*s.mesh, process=False)
        self.solid = solid(self.mesh)
        self.closed = self.solid.status() == m3.Error.NoError and self.mesh.is_watertight
        self.corners = trimesh.bounds.corners(self.mesh.bounds)

    def placed(self, frame):
        R, p = frame
        return self.solid.transform(np.column_stack([R, p]).astype(np.float32)), self.corners@R.T+p


def parts(robot):
    """Everything with a volume of its own. Paint on the face and the wiring allowance are left out."""
    return [Part(s) for s in body.solids(robot) if s.kind not in ("cosmetic", "provisional") and s.module != "stand"]


def overlap(a, b):
    """mm3 shared by two placed parts."""
    (sa, ca), (sb, cb) = a, b
    if (ca.min(0) > cb.max(0)-.01).any() or (cb.min(0) > ca.max(0)-.01).any():
        return 0.
    both = sa^sb
    v = both.volume()
    if v > TOUCH:
        box = both.bounding_box()
        if min(box[k+3]-box[k] for k in range(3)) < SKIN:
            return 0.
    return v


def touching(rows, frames, same_link=True):
    """Every pair of parts that shares space in one pose: [(mm3, name, name)]."""
    placed = [p.placed(frames[p.link]) for p in rows]
    lo, hi = np.array([c.min(0) for _, c in placed]), np.array([c.max(0) for _, c in placed])
    near = (lo[:, None] < hi[None]-.01).all(2)
    link = np.array([p.link for p in rows])
    if not same_link:
        near &= link[:, None] != link[None]
    found = [(round(v, 1), rows[i].name, rows[k].name) for i, k in np.argwhere(near & near.T) if i < k for v in [overlap(placed[i], placed[k])] if v > TOUCH]
    return sorted(found, reverse=True)


def at_rest(rows, robot):
    return touching(rows, rb.frames(robot, rb.rest(robot)))


def moved_by(robot, joint):
    """Links on the far side of a joint."""
    out = {robot.joint(joint).child}
    for j in robot.joints:
        if j.parent in out:
            out.add(j.child)
    return out


def sweep(rows, robot, joint, base=None, step=STEP, only=None):
    """Turn one joint each way until a part on one side meets a part on the other. Returns the free range in deg and what stops it.

    Both hips tilt sideways together, as they do whenever Kibi leans with its feet on the floor.
    """
    j = robot.joint(joint)
    base = dict(base or rb.rest(robot))
    far = moved_by(robot, joint)
    near_rows = [p for p in rows if p.link not in far and (only is None or only(p))]
    far_rows = [p for p in rows if p.link in far and (only is None or only(p))]
    fixed = rb.frames(robot, rb.complete(robot, base))
    pair = [f"{s}_hip_roll" for s in ("right", "left")] if joint.endswith("hip_roll") else []
    near = [p.placed(fixed[p.link]) for p in near_rows]

    def hits(angle):
        if pair:
            return touching([p for p in rows if only is None or only(p)], rb.frames(robot, rb.complete(robot, {**base, **dict.fromkeys(pair, angle)})), False)
        f = rb.frames(robot, rb.complete(robot, {**base, joint: angle}))
        out = []
        for p in far_rows:
            q = p.placed(f[p.link])
            for r, s in zip(near_rows, near):
                v = overlap(q, s)
                if v > TOUCH:
                    out.append((round(v, 1), r.name, p.name))
        return sorted(out, reverse=True)
    start = min(max(base.get(joint, 0.), j.limits[0]), j.limits[1])
    result = {}
    for way, end in ((-1, j.limits[0]), (1, j.limits[1])):
        free, stop, a = start, hits(start), start
        while not stop and a != end:
            a = max(a-step, end) if way < 0 else min(a+step, end)
            stop = hits(a)
            if not stop:
                free = a
        if stop and a != start:                                 # home in on the angle where they meet
            good, bad = free, a
            while abs(bad-good) > .5:
                m = (good+bad)/2
                h = hits(m)
                good, bad, stop = (m, bad, stop) if not h else (good, m, h)
            free = good
        result[way] = (round(free, 1), stop[:3])
    return dict(joint=joint, asked=j.limits, free=(result[-1][0], result[1][0]), stopped_by=(result[-1][1], result[1][1]))


def turning(robot):
    """Joints that need a look: those of the head and of the right side."""
    return [j.name for j in robot.joints if not j.fixed and not j.name.startswith("left_")]


def along(robot, trial, rows=None, step=4.):
    """The real parts on the path that a trial asks for, legs included. Returns what overlaps, how much at worst and when it starts."""
    table = mass.table(robot)
    try:
        move = trials.motion(robot, table, trial, None, robot.exp)
    except trials.OutOfReach as e:
        return dict(trial=trial, reached=False, why=str(e), overlaps=[])
    rows = rows or parts(robot)
    worst, last = {}, None
    for i in range(0, len(move.time), 20):
        angles = host.static_state(robot, table, move.sway[i], move.depth[i], move.upper[i])["angles"]
        if last and max(abs(angles[k]-last[k]) for k in angles) < step:
            continue                                            # nearly the pose of the last look
        last = angles
        for v, a, b in touching(rows, rb.frames(robot, angles), False):
            old = worst.setdefault((a, b), [v, round(float(move.time[i]), 2)])
            old[0] = max(old[0], v)
    return dict(trial=trial, reached=True, overlaps=sorted(((*v, *k) for k, v in worst.items()), reverse=True))


def one(task):
    """A sweep in a process of its own."""
    config, joint, pose = task
    robot = body.build(config)
    if one.rows is None:
        one.rows = parts(robot)
    base = {**rb.rest(robot), **pose}
    return dict(sweep(one.rows, robot, joint, base), pose=pose)


one.rows = None


def path(task):
    """The path of one trial in a process of its own."""
    config, trial = task
    robot = body.build(config)
    if one.rows is None:
        one.rows = parts(robot)
    return along(robot, trial, one.rows)


TRIALS = ("shift", "bend", "hello", "offer")


def everything(config):
    """Closed meshes, overlaps at rest, free travel of every joint and the paths of the trials."""
    robot = body.build(config)
    body.solids(robot)                                          # drawn before the processes start
    rows = parts(robot)
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1), mp_context=get_context("spawn")) as crew:
        paths = [crew.submit(path, (config, t)) for t in TRIALS]
        turns = [crew.submit(one, (config, j, {})) for j in turning(robot)]
        return dict(open=[p.name for p in rows if not p.closed], parts=len(rows), rest=at_rest(rows, robot), travel=[t.result() for t in turns], paths=[p.result() for p in paths])


def tell(found):
    """Prints it and says whether everything fits."""
    print(f"{found['parts']} parts. Not closed: {found['open']}")
    for v in found["rest"]:
        print("  overlap at rest", *v)
    for v in found["travel"]:
        print(f"{v['joint']:20} asked {v['asked'][0]:.0f} to {v['asked'][1]:.0f}, free {v['free'][0]} to {v['free'][1]}", v["stopped_by"])
    for v in found["paths"]:
        print(v["trial"], "path:", v.get("why") or f"{len(v['overlaps'])} overlaps", *(f"\n   {q}" for q in v["overlaps"][:6]))
    short = [v["joint"] for v in found["travel"] if v["free"][0] > v["asked"][0]+.5 or v["free"][1] < v["asked"][1]-.5]
    good = not (found["open"] or found["rest"] or short or any(v["overlaps"] or not v["reached"] for v in found["paths"]))
    print("Everything fits." if good else "Not everything fits."+(f" Less travel than asked: {', '.join(short)}" if short else ""))
    return good


if __name__ == "__main__":
    t = time.time()
    fine = tell(everything(sys.argv[1:] or ["character"]))
    print(f"{time.time()-t:.1f} s")
    raise SystemExit(not fine)

"""Do the parts fit? Overlaps inside the standing robot, and the smallest gap between moving parts over the working range."""
from concurrent.futures import ProcessPoolExecutor
import itertools
from multiprocessing import get_context
import os

import cadquery as cq
import numpy as np

import cad
import host
import mass
import robot as rb

V = cq.Vector
PARTS = 4
SEATED = 0.05           # mm3 of overlap that is only a rounding leftover
# Pairs that touch on purpose: a pin or boss in its bearing and a gear on its mate. (link, link), words in the part names.
RUNNING = (("block", "pelvis"), ("block", "foot"), ("block", "toe cap"), ("roll horn", "roll servo"), ("pitch horn", "pitch servo"), ("knee horn", "knee servo"),
           ("roll horn", "pelvis"), ("roll horn", "foot"), ("roll horn", "toe cap"),
           ("horn", "servo"), ("yoke", "pelvis"), ("yoke", "waist servo"), ("thighs", "pelvis"), ("thighs", "squat servo"), ("pin", ""), ("block", "servo"), ("plate", "thighs"), ("plate", "shin"), ("plate", "rod"),
           ("plate", "foot"), ("shin", "foot"), ("thighs", "shin"), ("rod", "foot"), ("rod", "pelvis"), ("block", "thigh"), ("block", "shin"), ("shin", "thigh"), ("shin", "knee servo"))


def location(frame):
    r, p = frame
    return cq.Location(cq.Plane(V(*p), V(*r[:, 0]), V(*r[:, 2])))


def posed(robot, rows, angles):
    f = rb.frames(robot, rb.complete(robot, angles))
    return [r.shape.moved(location(f[r.link])) for r in rows]


def bounds(shapes):
    b = [s.BoundingBox() for s in shapes]
    return np.array([[q.xmin, q.ymin, q.zmin] for q in b]), np.array([[q.xmax, q.ymax, q.zmax] for q in b])


def near(lo, hi, margin, pairs):
    for i, j in pairs:
        if (lo[i] < hi[j]+margin).all() and (lo[j] < hi[i]+margin).all():
            yield i, j


def overlaps(robot, rows, angles, pairs=None):
    """Volume shared by any two parts, including parts of one link. Every one is a part that cannot be there."""
    shapes = posed(robot, rows, angles)
    lo, hi = bounds(shapes)
    out = []
    for i, j in near(lo, hi, 0, pairs or itertools.combinations(range(len(rows)), 2)):
        v = shapes[i].intersect(shapes[j]).Volume()
        if v > SEATED:
            out.append((rows[i].name, rows[j].name, round(v, 3)))
    return sorted(out, key=lambda r: -r[2])


def neighbours(robot, a, b):
    """Two links joined by one joint."""
    return any({j.parent, j.child} == {a, b} for j in robot.joints)


def running(a, b):
    return any((p in a and q in b) or (p in b and q in a) for p, q in RUNNING)


MESH = (("thighs", "shin"), ("knee pins", "upper rod"), ("foot pins", "lower rod"), ("upper rod", "knee pins"), ("lower rod", "foot pins"),
        ("outer knee plate", "rod"), ("rod", "outer knee plate"), ("lower rod", "foot"), ("pelvis", "upper rod"), ("keeper", "upper rod"))     # gears at the pitch circle and pins that close a loop


def moving_pairs(robot, rows, lower_only=True):
    new = {j.child for j in robot.joints[5:]}
    out = []
    for i, j in itertools.combinations(range(len(rows)), 2):
        a, b = rows[i], rows[j]
        if a.link == b.link or (lower_only and not {a.link, b.link} & new):
            continue
        out.append((i, j))
    return out


def gap(robot, rows, angles, limit=1.5, pairs=None):
    """Smallest distance between parts of different links that are not meant to touch, up to limit mm."""
    shapes = posed(robot, rows, angles)
    lo, hi = bounds(shapes)
    best = (limit, None, None)
    for i, j in near(lo, hi, limit, pairs or moving_pairs(robot, rows)):
        a, b = rows[i], rows[j]
        if neighbours(robot, a.link, b.link) and running(a.name, b.name) or any(p in a.name and q in b.name for p, q in MESH):
            continue
        d = shapes[i].distance(shapes[j])
        if d < best[0]:
            best = (d, a.name, b.name)
    return dict(gap_mm=round(float(best[0]), 3), a=best[1], b=best[2])


def running_overlap(robot, rows, angles):
    """Parts that share a bearing or gear may touch but still must not pass through each other."""
    mesh = lambda a, b: any(p in a and q in b or p in b and q in a for p, q in MESH)
    pairs = [(i, j) for i, j in moving_pairs(robot, rows) if neighbours(robot, rows[i].link, rows[j].link) or mesh(rows[i].name, rows[j].name)]
    return overlaps(robot, rows, angles, pairs)


def working_poses(robot, table=None):
    """What the trials ask for, plus margin: full sway standing tall, greeting sway with a dip, and a full dip in the middle."""
    base = rb.rest(robot)
    table = table or mass.table(robot)
    wide, some = (host.sway_for_share(robot, table, s)+m for s, m in ((.75, .6), (.70, .4)))
    calls = [dict(sway=s*wide, depth=0) for s in (-1, 1)]+[dict(sway=s*some, depth=5.5) for s in (-1, 1)]+[dict(sway=0, depth=d) for d in (0, 5, 10.7)]
    if robot.lower == "L10":
        calls += [dict(sway=0, depth=5, pitch=p) for p in (-4, 5)]
    waving = dict(yaw=26., right_front=6., right_side=120., left_front=20., left_side=18.)      # the middle of the greeting
    calls.append(dict(sway=-some, depth=0, arms=waving))
    return [({k: "waving" if k == "arms" else round(v, 2) for k, v in c.items()}, {**base, **c.pop("arms", {}), **{k: float(v) for k, v in rb.leg_pose(robot, **c).items()}}) for c in calls]


_job = {}


def _start(build):
    """Every worker draws its own solids. OpenCASCADE's threads do not survive a fork."""
    robot = rb.build(*build)
    _job.update(robot=robot, rows=cad.everything(robot), poses=working_poses(robot))


def _one(k):
    robot, rows, poses = _job["robot"], _job["rows"], _job["poses"]
    if k < 0:
        pairs = list(itertools.combinations(range(len(rows)), 2))
        return overlaps(robot, rows, rb.rest(robot), pairs[-k-1::PARTS])
    call, pose = poses[k]
    return dict(pose=call, **gap(robot, rows, pose), passing_through=running_overlap(robot, rows, pose))


def report(lower, servos=None, changes=None, workers=None):
    robot = rb.build(lower, servos, changes)
    poses = working_poses(robot)
    jobs = [-1-k for k in range(PARTS)]+list(range(len(poses)))
    with ProcessPoolExecutor(workers or min(4, os.cpu_count() or 1), mp_context=get_context("spawn"), initializer=_start, initargs=((lower, servos, changes),)) as crew:
        out = list(crew.map(_one, jobs))
    still, moving = sorted(sum(out[:PARTS], []), key=lambda r: -r[2]), out[PARTS:]
    worst = min(moving, key=lambda m: m["gap_mm"])
    return dict(id=robot.id, rest_overlaps=still, poses=moving, smallest=worst)


if __name__ == "__main__":
    import json
    import sys
    for name in sys.argv[1:] or rb.LOWER:
        lower, _, servo = name.partition(":")
        r = report(lower, servo or None)
        print(r["id"], "overlaps", json.dumps(r["rest_overlaps"][:25]))
        for m in r["poses"]:
            print("  ", m["pose"], m["gap_mm"], m["a"], "|", m["b"], m["passing_through"][:4])

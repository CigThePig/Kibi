"""Do the parts fit? Overlaps inside the standing robot, and the smallest gap between moving parts over the working range."""
import itertools
import multiprocessing

import cadquery as cq
import numpy as np

import cad
import robot as rb

V = cq.Vector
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


MESH = (("thighs", "shin"),)     # gears that touch at the pitch circle


def moving_pairs(robot, rows, lower_only=True):
    new = {j.child for j in robot.joints[5:]}
    out = []
    for i, j in itertools.combinations(range(len(rows)), 2):
        a, b = rows[i], rows[j]
        if a.link == b.link or (lower_only and not {a.link, b.link} & new):
            continue
        out.append((i, j))
    return out


def gap(robot, rows, angles, limit=3., pairs=None):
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
    pairs = [(i, j) for i, j in moving_pairs(robot, rows) if neighbours(robot, rows[i].link, rows[j].link)]
    return overlaps(robot, rows, angles, pairs)


def working_poses(robot):
    """Corners of the range the trials use, plus the joint stops of the lower body."""
    base = rb.rest(robot)
    if robot.lower == "L10":
        calls = [dict(sway=s, depth=d, pitch=p) for s in (-11, 0, 11) for d in (0, 5, 11) for p in (0,)]+[dict(sway=0, depth=5, pitch=p) for p in (-4, 6)]
    else:
        calls = [dict(sway=s, depth=d) for s in (-11.5, 0, 11.5) for d in (0, 5, 11)]
    return [(c, {**base, **{k: float(v) for k, v in rb.leg_pose(robot, **c).items()}}) for c in calls]


_job = {}


def _one(k):
    robot, rows, poses = _job["robot"], _job["rows"], _job["poses"]
    if k < 0:
        pairs = list(itertools.combinations(range(len(rows)), 2))
        return overlaps(robot, rows, rb.rest(robot), pairs[-k-1::3])
    call, pose = poses[k]
    return dict(pose=call, **gap(robot, rows, pose), passing_through=running_overlap(robot, rows, pose))


def report(robot, rows=None, workers=None):
    rows = rows or cad.everything(robot)
    _job.update(robot=robot, rows=rows, poses=working_poses(robot))
    jobs = [-1, -2, -3]+list(range(len(_job["poses"])))
    with multiprocessing.get_context("fork").Pool(workers) as crew:
        out = crew.map(_one, jobs, chunksize=1)
    still, moving = sorted(sum(out[:3], []), key=lambda r: -r[2]), out[3:]
    worst = min(moving, key=lambda m: m["gap_mm"])
    return dict(id=robot.id, rest_overlaps=still, poses=moving, smallest=worst)


if __name__ == "__main__":
    import json
    import sys
    for name in sys.argv[1:] or rb.LOWER:
        lower, _, servo = name.partition(":")
        r = report(rb.build(lower, servo or None))
        print(r["id"], "overlaps", json.dumps(r["rest_overlaps"][:25]))
        for m in r["poses"]:
            print("  ", m["pose"], m["gap_mm"], m["a"], "|", m["b"], m["passing_through"][:4])

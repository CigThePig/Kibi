"""Does a straight screwdriver reach every screw of a geared arm, with the shells off, at some angle of its joints?

    python engine/character/arm_access.py

The driver is a rod of 3 mm that stands on the head of the screw and is 60 mm long. A screw that something always covers is named, together with what covers
it: that part has to go on later, and first-build.md says when.
"""
import itertools
import sys

import manifold3d as m3
import numpy as np

import body                     # noqa: E402  puts the other folders on the path
import digits
import fitting
import robot as rb

RADIUS, LONG = 1.5, 60.
ANGLES = dict(front=(0,), side=(9, 15, 60, 110), elbow=(0, 45, 90, 118), turn=(-90, 0, 90))
OFF = ("shell", "cover", "skin", "back")                        # taken off first


def axis_of(corners):
    """The middle of a screw, its direction from the tip to the head, and where the head ends. The thick end is the head."""
    p = corners-corners.mean(0)
    way = np.linalg.svd(p, full_matrices=False)[2][0]
    if np.ptp(p@way) < np.ptp(p@np.linalg.svd(p, full_matrices=False)[2][1]):
        way = np.linalg.svd(p, full_matrices=False)[2][1]
    s = p@way
    wide = lambda on: np.linalg.norm(p[on]-np.outer(s[on], way), axis=1).max()
    if wide(s > s.max()-.6) < wide(s < s.min()+.6):
        way, s = -way, -s
    return corners.mean(0), way, float(s.max())


def rod(at, way):
    x = np.cross(way, (1, 0, 0) if abs(way[0]) < .9 else (0, 1, 0))
    x /= np.linalg.norm(x)
    return m3.Manifold.cylinder(LONG, RADIUS, RADIUS, 24).transform(np.column_stack([x, np.cross(way, x), way, at]).astype(np.float32))


def everything(robot=None):
    """[(screw, free at some angle, what is in the way at the best one)]"""
    robot = robot or body.build(["articulate"])
    rows = fitting.parts(robot, lambda p: not p.link.startswith("left") and p.link.split("_")[-1] not in ("shin", "ankle", "foot"))
    ours = [r for r in rows if digits.carrier(r.link).startswith("right_") and digits.carrier(r.link).split("_")[1] in ("carrier", "upper", "forearm")]
    screws = [r for r in ours if "screw" in r.name or r.name.endswith("axle")]
    rows = [r for r in rows if not r.name.endswith(OFF)]
    tools = {}
    for s in screws:                                            # screws that belong together are one part
        for one in s.solid.decompose():
            middle, way, top = axis_of(np.asarray(one.to_mesh().vert_properties)[:, :3].astype(float))
            tools.setdefault(s.name, []).append(rod(middle+way*(top+.05), way))
    best = {s.name: None for s in screws}
    for q in itertools.product(*ANGLES.values()):
        left = [s for s in screws if best[s.name] != []]
        if not left:
            break
        f = rb.frames(robot, rb.complete(robot, {**rb.rest(robot), **{f"right_{j}": float(v) for j, v in zip(ANGLES, q)}}))
        boxes, placed = {r.name: r.corners@np.asarray(f[r.link][0]).T+f[r.link][1] for r in rows}, {}
        for s in left:
            hits = set()
            for tool in tools[s.name]:
                tool = tool.transform(np.column_stack(f[s.link]).astype(np.float32))
                box = np.array(tool.bounding_box()).reshape(2, 3)
                for r in rows:
                    c = boxes[r.name]
                    if r.name not in hits and (c.min(0) < box[1]).all() and (c.max(0) > box[0]).all():
                        if r.name not in placed:
                            placed[r.name] = r.placed(f[r.link])[0]
                        if (placed[r.name] ^ tool).volume() > .05:
                            hits.add(r.name)
            if best[s.name] is None or len(hits) < len(best[s.name]):
                best[s.name] = sorted(hits)
    return [(n, not v, v) for n, v in best.items()]


def main():
    rows = everything()
    for name, free, hits in rows:
        print(f"{name:34} "+("free" if free else "behind "+", ".join(hits)))


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

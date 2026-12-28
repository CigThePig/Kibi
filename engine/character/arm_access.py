"""Does a straight screwdriver reach every screw of a geared arm when its turn comes, and which screws need something else taken off first?

    python engine/character/arm_access.py

The driver is a rod of 3 mm that stands on the head of the screw and is 60 mm long. ORDER is the way to put an arm together. For every screw only the parts that
are on by then count, at the best angle of the joints. The second answer is for a finished arm with its shells off: a screw that something always covers there
is named with what covers it.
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
ANGLES = dict(front=(0,), side=(9, 60, 110), elbow=(0, 30, 75, 100, 118), turn=(-90, 0, 90))
ORDER = (("shoulder pitch horn", "shoulder pitch horn screws", "shoulder yoke"),                       # the yoke onto the servo in the chest
         ("shoulder roll servo", "shoulder roll horn", "shoulder roll pinion", "shoulder roll pinion screws", "elbow servo", "elbow horn", "elbow pinion", "elbow pinion screws"),         # both servos get their gears on the table
         ("upper arm inner half", "shoulder bearings", "shoulder spacer", "shoulder spring", "shoulder axle"),              # then they go into the arm, and the arm onto the yoke
         ("shoulder ring gear", "shoulder ring screws"),
         ("wrist bearings", "wrist rotor", "wrist gear", "wrist screw", "forearm frame"),              # the forearm on the table
         ("wrist servo", "wrist servo screws", "wrist horn", "wrist servo gear", "wrist horn screw"),
         ("elbow bearings", "elbow spacer", "elbow spring", "elbow axle"),                             # and onto the upper arm
         ("elbow ring gear", "elbow ring screws"),
         ("upper arm outer half", "upper arm screws"),
         ("forearm shell", "forearm shell screw"))
TABLE = {f"{j} pinion screws": ((f"{h} horn", f"{j} pinion"), (f"{h} horn", f"{j} pinion", f"{h} servo")) for j, h in (("shoulder roll", "shoulder roll"), ("elbow", "elbow"))}         # on the table: four headless screws from behind, then the servo and its own screw
OFF = ("shell", "cover", "skin", "back")                        # taken off first


def axis_of(corners):
    """The middle of a screw, its direction from the tip to the head, where the head ends, and whether it has a head at all. The thick end is the head."""
    p = corners-corners.mean(0)
    way = np.linalg.svd(p, full_matrices=False)[2][0]
    if np.ptp(p@way) < np.ptp(p@np.linalg.svd(p, full_matrices=False)[2][1]):
        way = np.linalg.svd(p, full_matrices=False)[2][1]
    s = p@way
    wide = lambda on: np.linalg.norm(p[on]-np.outer(s[on], way), axis=1).max()
    top, tip = wide(s > s.max()-.1), wide(s < s.min()+.1)
    if top < tip-.05:
        way, s = -way, -s
    return corners.mean(0), way, float(s.max()), bool(abs(top-tip) > .05)


def rod(at, way):
    x = np.cross(way, (1, 0, 0) if abs(way[0]) < .9 else (0, 1, 0))
    x /= np.linalg.norm(x)
    return m3.Manifold.cylinder(LONG, RADIUS, RADIUS, 24).transform(np.column_stack([x, np.cross(way, x), way, at]).astype(np.float32))


def turn_of(name):
    """When a part goes on. What is not in ORDER is there from the start, or is the hand, which comes last."""
    name = name.partition(" ")[2]
    return next((i for i, step in enumerate(ORDER) if name in step), len(ORDER) if name.startswith(("hand", "palm", "index", "fingers", "thumb", "spool")) else -1)


def everything(robot=None):
    """[(screws, what is in the way when their turn comes, what is in the way on a finished arm)], both at the best angle for each screw."""
    robot = robot or body.build(["articulate"])
    rows = fitting.parts(robot, lambda p: not p.link.startswith("left") and p.link.split("_")[-1] not in ("shin", "ankle", "foot"))
    ours = [r for r in rows if digits.carrier(r.link).startswith("right_") and digits.carrier(r.link).split("_")[1] in ("carrier", "upper", "forearm")]
    screws = {r.name: r for r in ours if (r.name.endswith(("screw", "screws")) or r.name.endswith("axle")) and turn_of(r.name) in range(len(ORDER))}
    tools, best = {}, {}
    for s in screws.values():                                   # screws that belong together are one part
        for i, one in enumerate(s.solid.decompose()):
            middle, way, top, headed = axis_of(np.asarray(one.to_mesh().vert_properties)[:, :3].astype(float))
            for turn in (1, -1)[:1 if headed else 2]:           # a headless screw takes the key from either end
                tools[s.name, i, turn] = rod(middle+turn*way*(top+.05), turn*way), TABLE.get(s.name.partition(" ")[2], (None, None))[headed]
            best[s.name, i] = [None, None]
    for q in itertools.product(*ANGLES.values()):
        f = rb.frames(robot, rb.complete(robot, {**rb.rest(robot), **{f"right_{j}": float(v) for j, v in zip(ANGLES, q)}}))
        boxes, placed = {r.name: r.corners@np.asarray(f[r.link][0]).T+f[r.link][1] for r in rows}, {}
        for (name, i, _), (tool, table) in tools.items():
            if best[name, i] == [[], []]:
                continue
            tool, hits = tool.transform(np.column_stack(f[screws[name].link]).astype(np.float32)), []
            box = np.array(tool.bounding_box()).reshape(2, 3)
            for r in rows:
                c = boxes[r.name]
                if (c.min(0) < box[1]).all() and (c.max(0) > box[0]).all():
                    if r.name not in placed:
                        placed[r.name] = r.placed(f[r.link])[0]
                    if (placed[r.name] ^ tool).volume() > .05:
                        hits.append(r.name)
            now = [h for h in hits if (h.partition(" ")[2] in table if table else turn_of(h) <= turn_of(name))], [h for h in hits if not h.endswith(OFF)]
            for k in (0, 1):
                if best[name, i][k] is None or len(now[k]) < len(best[name, i][k]):
                    best[name, i][k] = now[k]
    return [(n, *(sorted({h for (m, _), v in best.items() if m == n for h in v[k]}) for k in (0, 1))) for n in screws]


def main():
    rows = everything()
    for name, first, later in rows:
        print(f"{name:34} "+("goes in" if not first else "BLOCKED by "+", ".join(first))+", "+("free later too" if not later else "later behind "+", ".join(later)))
    raise SystemExit(1 if any(first for _, first, _ in rows) else 0)


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

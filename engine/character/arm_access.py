"""Does a straight screwdriver reach every screw of a geared arm when its turn comes, and which screws need something else taken off first?

    python engine/character/arm_access.py

The driver is a rod of 3 mm that stands on the head of the screw and is 60 mm long. ORDER is the way to put an arm together. For every screw only the parts that
are on by then count, at the best angle of the joints. The second answer is for a finished arm with its shells off: a screw that something always covers there
is named with what covers it.

And does every screw hold? Something has to surround its thread for a few turns, and its head has to rest on something.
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
LATE = ("hand", "palm", "index", "fingers", "thumb", "spool")
ARM = dict(body="articulate", order=ORDER, table=TABLE, angles=ANGLES, late=LATE, kinds=("screw", "screws", "axle"), off=OFF, whole=lambda p: not p.link.startswith("left") and p.link.split("_")[-1] not in ("shin", "ankle", "foot"),
           ours=lambda p: digits.carrier(p.link).startswith("right_") and digits.carrier(p.link).split("_")[1] in ("carrier", "upper", "forearm"),
           near=lambda p: p.link.startswith("right") and p.link.split("_")[1] in ("carrier", "upper", "rollgear", "elbowgear", "forearm", "wristgear", "hand"), also=("hand screw",))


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


def turn_of(name, plan=ARM):
    """When a part goes on. What is not in ORDER is there from the start, or is the hand, which comes last."""
    name = name.partition(" ")[2]
    return next((i for i, step in enumerate(plan["order"]) if name in step), len(plan["order"]) if name.startswith(plan["late"]) else -1)


def everything(robot=None, plan=ARM):
    """[(screws, what is in the way when their turn comes, what is in the way on a finished arm)], both at the best angle for each screw."""
    robot = robot or body.build([plan["body"]])
    rows = fitting.parts(robot, plan["whole"])
    ours = [r for r in rows if plan["ours"](r)]
    screws = {r.name: r for r in ours if r.name.endswith(plan["kinds"]) and turn_of(r.name, plan) in range(len(plan["order"]))}
    tools, best = {}, {}
    for s in screws.values():                                   # screws that belong together are one part
        for i, one in enumerate(s.solid.decompose()):
            middle, way, top, headed = axis_of(np.asarray(one.to_mesh().vert_properties)[:, :3].astype(float))
            for turn in (1, -1)[:1 if headed else 2]:           # a headless screw takes the key from either end
                tools[s.name, i, turn] = rod(middle+turn*way*(top+.05), turn*way), plan["table"].get(s.name.partition(" ")[2], (None, None))[headed]
            best[s.name, i] = [None, None]
    for q in itertools.product(*plan["angles"].values()):
        f = rb.frames(robot, rb.complete(robot, {**rb.rest(robot), **{f"right_{j}": float(v) for j, v in zip(plan["angles"], q)}}))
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
            now = [h for h in hits if (h.partition(" ")[2] in table if table else turn_of(h, plan) <= turn_of(name, plan))], [h for h in hits if not h.endswith(plan["off"])]
            for k in (0, 1):
                if best[name, i][k] is None or len(now[k]) < len(best[name, i][k]):
                    best[name, i][k] = now[k]
    return [(n, *(sorted({h for (m, _), v in best.items() if m == n for h in v[k]}) for k in (0, 1))) for n in screws]


BITE = {"designed": 2., "supplier": 1.}                         # mm of thread that have to sit in a printed part, or in the metal horn of a servo. 2 mm of M2 are five turns
REST = .5                                                       # share of the ring under a head or a nut that has to be backed


def holds(robot=None, rows=None, plan=ARM):
    """[(screws, the least mm of thread that one of them has in a part, the least share of a head that is backed, what is wrong)] with the arm as it hangs.

    Around the thread and under the head stand thin rings, and what counts is how much of each is filled. A slice of thread holds if three quarters of it do."""
    robot = robot or body.build([plan["body"]])
    rows = rows or fitting.parts(robot, plan["near"])
    f, out = rb.frames(robot, rb.complete(robot, rb.rest(robot))), []
    where = {r.name: r.placed(f[r.link])[0] for r in rows}
    boxes = {n: np.array(s.bounding_box()).reshape(2, 3) for n, s in where.items()}
    for s in rows:
        name = s.name.partition(" ")[2]
        if not name.endswith(("screw", "screws")) or (turn_of(s.name, plan) not in range(-1, len(plan["order"])) and name not in plan["also"]):
            continue
        most = []
        for one in where[s.name].decompose():
            p = np.asarray(one.to_mesh().vert_properties)[:, :3].astype(float)
            middle, way, top, headed = axis_of(p)
            along = (p-middle)@way
            wide = np.linalg.norm(p-middle-np.outer(along, way), axis=1)
            r = next(float(v.max()) for most_ in (1.3, 1.6) if len(v := wide[(along < 0) & (wide < most_)]))       # its thread, M2 or else M3. The tip may be pointed
            low, head = float(along[wide > r-.05].min()), float(wide[along > top-.1].max())
            neck = float(along[wide < r+.05].max()) if headed else top       # where the thread ends and the head begins
            x = np.cross(way, (1, 0, 0) if abs(way[0]) < .9 else (0, 1, 0))
            x /= np.linalg.norm(x)
            turn = np.column_stack([x, np.cross(way, x), way])
            ring = lambda a, b, r0, r1: (m3.Manifold.cylinder(b-a, r1, r1, 32)-m3.Manifold.cylinder(b-a+2, r0, r0, 32).translate((0, 0, -1))).transform(np.column_stack([turn, middle+a*way]).astype(np.float32))
            other = along[(along < 0) & (wide > r+.5)]
            nut = headed and len(other) > 0                     # a nut is part of its screw here. Then both ends have to be backed, and the thread needs no hold
            near = [r_ for r_ in rows if r_ is not s and (boxes[r_.name][0] < p.max(0)+1).all() and (boxes[r_.name][1] > p.min(0)-1).all()]
            step, bite = .25, {"designed": 0., "supplier": 0.}
            for a in np.arange(low, neck-step/2, step) if not nut else ():
                slice_ = ring(a+.02, a+step-.02, r+.05, r+.3)
                for r_ in near:
                    if (where[r_.name] ^ slice_).volume() > .75*slice_.volume():
                        bite[r_.kind] = bite.get(r_.kind, 0.)+step
            under = None
            if headed:
                ends = [ring(neck-.2, neck-.05, r+.35, max(head, r+.9)-.1)]
                if nut:
                    inner = float(other.max())                  # the side of the nut that presses
                    ends.append(ring(inner+.05, inner+.2, r+.35, float(wide[along < 0].max())-.3))
                under = min(sum((where[r_.name] ^ e).volume() for r_ in near)/e.volume() for e in ends)
            most.append((None if nut else bite, under))
        thread = min((max(b.values()) for b, _ in most if b), default=None)
        rest = min((u for _, u in most if u is not None), default=None)
        loose = [i for i, (b, _) in enumerate(most) if b and not any(b.get(k, 0.) >= v for k, v in BITE.items())]
        wrong = ([f"{len(loose)} of {len(most)} have nothing to hold on to"] if loose else [])+([f"a head rests on {rest:.0%} of its ring"] if rest is not None and rest < REST else [])
        out.append((s.name, None if thread is None else round(thread, 2), None if rest is None else round(rest, 2), wrong))
    return out


def main(plan=ARM):
    rows = everything(plan=plan)
    for name, first, later in rows:
        print(f"{name:34} "+("goes in" if not first else "BLOCKED by "+", ".join(first))+", "+("free later too" if not later else "later behind "+", ".join(later)))
    print()
    grip = holds(plan=plan)
    for name, thread, rest, wrong in grip:
        print(f"{name:34} "+(f"{thread:.1f} mm of thread or more" if thread is not None else "a nut")+(f", heads backed by {rest:.0%} or more" if rest is not None else "")+("" if not wrong else ". WRONG: "+", ".join(wrong)))
    raise SystemExit(1 if any(first for _, first, _ in rows) or any(w for *_, w in grip) else 0)


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

"""Do the drawn parts fit? Overlaps at rest, how far each joint turns before something touches, what the moves of Kibi do, and combinations of joints.

    python engine/character/fitting.py [configuration [key=value ...]]

Parts are compared as closed meshes, at most 0.015 mm from the drawn surface. All gaps are given less what two meshes can be off. The result says for each question what it rests on:

    proved      gaps at the looks are larger than what the parts travel between them, so nothing meets in between either (see moving.py)
    looked at   only single poses were compared. Something can be missed between them

A real print is off by more than the meshes, so gaps matter as much as overlaps. Shapes only: nothing here says that a part is strong enough or
that a screw holds, and cables are not drawn.
"""
from concurrent.futures import ProcessPoolExecutor
import json
import math
from multiprocessing import get_context
import os
from pathlib import Path
import sys
import time

import manifold3d as m3
import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"whole-body"))
import bench
import body
import digits
import geared
import host
import mass
import moving
import robot as rb
import score
import trials

HIPS = ("right_hip_roll", "left_hip_roll")
ALONE = moving.size.TRIALS["clearance"]["one_hip_alone_deg"]             # how far one leg has to swing out and in while the other stands still
TRIALS = ("shift", "bend", "hello", "offer")
POSES = 200                                                     # poses of the whole body with all joints anywhere
MAY_MEET = {(*sorted(pair), side) for side, rows in (("", "same"), ("other side", "other_side"))
            for listed in (moving.size.TRIALS["clearance"]["may_meet"], json.loads((Path(__file__).resolve().parents[2]/"design"/"legs"/"moves.json").read_text(encoding="utf-8"))["may_meet"]) for pair in listed[rows]}


def solid(t):
    return m3.Manifold(m3.Mesh(np.asarray(t.vertices, np.float32), np.asarray(t.faces, np.uint32)))


class Part:
    def __init__(self, s):
        self.name, self.link, self.kind, self.module, self.colour = s.name, s.link, s.kind, s.module, s.colour
        self.mesh = trimesh.Trimesh(*s.mesh, process=False)
        try:
            self.solid = solid(self.mesh)
            self.closed = self.solid.status() == m3.Error.NoError and self.mesh.is_watertight
        except m3.ManifoldError:                                # the CAD kernel sometimes leaves a hole in a shell
            self.solid, self.closed = m3.Manifold(), False
        self.corners = trimesh.bounds.corners(self.mesh.bounds)

    def placed(self, frame):
        R, p = frame
        return self.solid.transform(np.column_stack([R, p]).astype(np.float32)), self.corners@R.T+p


def parts(robot, only=None):
    """Everything with a volume of its own, or just the parts for which only(part) holds. Paint on the face and the wiring allowance are left out."""
    return [Part(s) for s in body.compared(robot) if s.kind not in ("cosmetic", "provisional") and s.module != "stand" and (only is None or only(s))]


def touching(rows, frames, which=None):
    """Every pair of parts that shares space in one pose, however little: [(depth in mm, name, name)]. Faces that only touch do not count. which(link, link) picks pairs of links."""
    placed = [p.placed(frames[p.link]) for p in rows]
    lo, hi = np.array([c.min(0) for _, c in placed]), np.array([c.max(0) for _, c in placed])
    near = (lo[:, None] < hi[None]-.01).all(2)
    near = [(i, k) for i, k in np.argwhere(near & near.T) if i < k and (which is None or which(rows[i].link, rows[k].link))]
    found = [(round(deep, 2), rows[i].name, rows[k].name) for i, k in near for deep, _ in [moving.shared(placed[i][0], placed[k][0])] if deep]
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


def linked(a, b):
    """The bent wire of a finger and what it runs in: its own finger and the palm. A wire lies in its holes, so these touch, as gears, ball bearings and ball links do. They still must not share space."""
    if geared.meant(a, b) or moving.ball_link(a, b) or a.endswith(" bearings") and b == a.replace("bearings", "spacers") or b.endswith(" bearings") and a == b.replace("bearings", "spacers"):
        return True
    a, b = sorted((a, b), key=lambda n: not n.endswith(" wire"))
    own = a.removesuffix("wire")
    return a.endswith((" index wire", " fingers wire")) and (b.startswith(own) or b == f"{a.split()[0]} hand palm")


def bought(a, b):
    """A servo and the horn and screws on its own shaft. They come as one unit and touch in every pose."""
    a, b = sorted((a, b), key=lambda n: not n.endswith(" servo"))
    if a.endswith(" hand servo"):
        return b in (a.replace("hand servo", "spool horn"), a.replace("hand servo", "spool screw"))
    return a.endswith(" servo") and b.startswith(a.removesuffix("servo")) and b.removeprefix(a.removesuffix("servo")) in ("horn", "horn screw", "horn screws", "fork screws", "pinion screws", "centre screw")


def summed(found, when=lambda t: t):
    """What moving.follow() found, in a form to print and to judge."""
    unsure = sorted(p for p in found["only_looked"] if not bought(*p) and not linked(*p))
    return dict(stopped_by=[(round(h[3], 2), h[1], h[2], when(h[0])) for h in found["hits"][:3]], close=[(round(g, 3), *p, when(t)) for p, (g, t) in sorted(found["close"].items(), key=lambda v: v[1]) if not linked(*p)],
                nearest={k: (round(v[0], 2), *v[2:]) for k, v in found["nearest"].items() if v[0] < moving.FAR}, unproved=unsure, looks=found["looks"])


def sweep(rows, robot, joint, base=None, only=None, with_other=False):
    """Turn one joint from rest to each end of its travel. Returns the free range in deg, what stops it, the smallest gaps and what is not proved.

    Gaps and proofs are about the travel that is asked for. Beyond that, one hip alone is only turned on to see where it stops.
    with_other turns both hips sideways together, as they do whenever Kibi leans with its feet on the floor.
    """
    j, scene = robot.joint(joint), moving.Scene(robot, rows)
    base = dict(base or rb.rest(robot))
    start = min(max(base.get(joint, 0.), j.limits[0]), j.limits[1])
    turned = HIPS if with_other else (joint,)
    out, inward = ALONE
    asked = j.limits if with_other or joint not in HIPS else (out, inward) if joint.startswith("right") else (-inward, -out)
    free, parts_ = [], []

    def turn(a, b):
        path = moving.Path(robot, [{**base, **dict.fromkeys(turned, float(v))} for v in (a, b)])
        return path, moving.follow(scene, path, only)
    for end, goal in zip(j.limits, asked):
        goal = min(max(goal, j.limits[0]), j.limits[1])
        path, found = turn(start, goal)
        part = summed(found, lambda t: round(path.angles(t)[joint], 1))
        if not found["hits"] and goal != end:
            path, found = turn(goal, end)
            part.update(stopped_by=summed(found, lambda t: round(path.angles(t)[joint], 1))["stopped_by"], looks=part["looks"]+found["looks"])
        at = path.angles(found["done"])[joint]
        free.append(round(at, 1) if not found["hits"] else round(max(start, math.floor(at*10)/10) if end > start else min(start, math.ceil(at*10)/10), 1))
        parts_.append(part)
    return dict(joint=" and ".join(turned), asked=asked, free=tuple(free), stopped_by=tuple(p["stopped_by"] for p in parts_), close=parts_[0]["close"]+parts_[1]["close"],
                nearest={k: min(p["nearest"][k] for p in parts_ if k in p["nearest"]) for k in ("moving", "running") if any(k in p["nearest"] for p in parts_)},
                unproved=sorted({*parts_[0]["unproved"], *parts_[1]["unproved"]}), looks=sum(p["looks"] for p in parts_))


def turning(robot):
    """What to turn, as (joint, with the other hip). Left and right are looked at on their own, since parts can be added to one side only. Gears turn along with their joint."""
    names = [j.name for j in robot.joints if not j.fixed and not j.follows]
    return [(n, False) for n in names]+[(HIPS[0], True)]*(HIPS[0] in names)


def through(robot, rows, path, neighbours=True):
    """All parts along a path of the whole body. Neighbours, which have one joint between them, are compared over the whole range that joint turns.
    That can be left out where sweep() has done it for the full travel."""
    scene = moving.Scene(robot, rows)
    ends = moving.Path(robot, [dict(zip(path.names, q)) for q in (path.q.min(0), path.q.max(0))])
    found = [summed(moving.follow(scene, path, stop=False, neighbours=False), lambda t: round(float(path.at(path.time, t)), 2))]
    found += [summed(moving.follow(scene, ends, stop=False, neighbours=True), lambda t: "")]*neighbours
    return dict(overlaps=[v for f in found for v in f["stopped_by"]], close=[v for f in found for v in f["close"]], nearest=min([f["nearest"]["moving"] for f in found if "moving" in f["nearest"]], default=None),
                unproved=sorted({v for f in found for v in f["unproved"]}), looks=sum(f["looks"] for f in found))


def along(robot, trial, rows=None, simulated=False, case=None, neighbours=True):
    """The real parts on the path of a trial: the angles it asks for, or those that the joints of the simulated body really take, with sag, play and overshoot."""
    config = robot.dims["config"]
    table = mass.table(robot)
    try:
        move = trials.motion(robot, table, trial, None, robot.exp)
    except trials.OutOfReach as e:
        return dict(trial=trial, reached=False, why=str(e), overlaps=[], close=[], unproved=[])
    if simulated:
        load = dict(hand_load_g=max(robot.exp["trials"]["hello"]["right_hand_g"])) if trial == "hello" else dict(cup_g=robot.exp["trials"]["offer"]["cup_g"]) if trial == "offer" else {}
        rec = trials.run(robot, table, move, {**load, **(case or {})})
        if not score.complete(rec):
            return dict(trial=f"{trial}, simulated", reached=False, why="the simulation broke off, so nothing is known about the way", overlaps=[], close=[], unproved=[])
        names = [j.name for j in robot.joints if not j.fixed]
        path = moving.Path.table(robot, names, np.degrees(rec["qpos"][:, [rec["joints"][n] for n in names]]), rec["time"])
    else:
        plan = host.Plan(robot, table, move, None)
        path = moving.Path.table(robot, plan.names, plan.path, np.arange(len(plan.path))*host.MS)
    return dict(trial=f"{trial}, simulated" if simulated else trial, reached=True, config=config["name"], **through(robot, rows or parts(robot), path, neighbours))


def poses(robot, count=POSES):
    """Poses of the whole body with every joint somewhere else, always the same ones. In every other pose each joint is at one of its stops or in the
    middle, since most things meet at the end of a travel. In half of all poses the hips tilt together."""
    joints = [j for j in robot.joints if not j.fixed and not j.follows]
    primes = [n for n in range(2, 200) if all(n % k for k in range(2, n))][:len(joints)]
    for n in range(20, 20+count):
        pose = {}
        for j, p in zip(joints, primes):
            f, x, k = 1., 0., n
            while k:
                f /= p
                x += f*(k % p)
                k //= p
            if n % 2:
                x = min(2, int(x*3))/2
            pose[j.name] = j.limits[0]+x*(j.limits[1]-j.limits[0])
        if n % 4 > 1 and HIPS[0] in pose:
            pose[HIPS[1]] = pose[HIPS[0]]
        yield pose


def plain(link):
    return link.removeprefix("right_").removeprefix("left_")


def kinds(a, b):
    """Two links without left and right, but with a word for whether they are on the same side."""
    both = {k.split("_")[0] for k in (a, b) if "_" in k}
    return (*sorted(plain(digits.carrier(k)) for k in (a, b)), "other side" if len(both) == 2 else "")


def combined(rows, robot, some):
    """Which links meet in some poses. Neighbours are left out: sweep() covers them over the whole range of the one joint between them, whatever the others do."""
    scene = moving.Scene(robot, rows)
    link, meet = {p.name: p.link for p in rows}, {}
    every = [*robot.links, *robot.hung]
    far = {(a, b) for a in every for b in every if len(sum(scene.between(a, b), [])) > 1}
    for pose in some:
        seen = {}
        for deep, a, b in touching(rows, rb.frames(robot, rb.complete(robot, pose)), lambda a, b: (a, b) in far):
            seen.setdefault(kinds(link[a], link[b]), (deep, a, b))
        for k, worst in seen.items():
            row = meet.setdefault(k, dict(poses=0, deep=worst, pose={n: round(v) for n, v in pose.items()}))
            row["poses"] += 1
            if worst > row["deep"]:
                row.update(deep=worst, pose={n: round(v) for n, v in pose.items()})
    return dict(poses=len(some), meet=meet)


# --- all of it, side by side ---------------------------------------------------

def gestured(rows, robot, side, name):
    """One hand on its own through all it can do, with the arm still. Also with one digit held back, as when a hand opens against something."""
    free = body.free_hands(robot)
    ways = dict(opens=(digits.CLOSED, digits.OPEN, {}), points=(digits.CLOSED, digits.POINT, {}), **{"opens with the index held": (digits.CLOSED, digits.OPEN, dict(index=digits.F["close_deg"])), "opens with the other three held": (digits.CLOSED, digits.OPEN, dict(group=digits.F["close_deg"]))})
    start, end, stuck = ways[name]
    steps = np.linspace(start, end, round(abs(end-start)/HAND_STEP)+1)
    path = moving.Path(free, [{**rb.rest(free), **{f"{side}_{k}": v for k, v in digits.angles(t, **stuck).items()}} for t in steps], steps)
    mine = [p for p in rows if p.link.startswith(f"{side}_") and digits.carrier(p.link) == f"{side}_forearm"]
    return dict(trial=f"{side} hand {name}", reached=True, **through(free, mine, path, neighbours="held" not in name))         # neighbours are compared over their whole range, so once is enough


HAND_STEP = 1.                                                  # deg of the spool between two poses of a hand on its way
GESTURED = ("opens", "points", "opens with the index held", "opens with the other three held")
HELD = {"open": digits.OPEN, "pointing": digits.POINT}          # what the arms are also swung with


def task(job):
    """One piece of the work in a process of its own."""
    config, what, args = job
    robot = body.build(config)
    if config != task.config:
        task.config, task.rows = config, parts(robot)
    return dict(sweep=lambda: sweep(task.rows, robot, args[0], with_other=args[1]), path=lambda: along(robot, args[0], task.rows, args[1], neighbours=False), poses=lambda: combined(task.rows, robot, list(poses(robot))[args[0]::8]),
                hand=lambda: gestured(task.rows, robot, *args), held=lambda: held(robot, *args))[what]()


def held(robot, how, what, name):
    """A sweep of a joint, or the path of a trial, with the hands in another pose than closed. Only what a hand can meet is looked at: the rest was, with closed hands."""
    other = body.hands_at(robot, HELD[how])
    if what == "sweep":
        r = sweep(task.rows, other, name)
        return dict(r, joint=f"{r['joint']}, hands {how}")
    r = along(other, name, task.rows, neighbours=False)
    return dict(r, trial=f"{name}, hands {how}")


def of_hands(robot):
    """What there is to look at because of fingers that move: (kind of work, arguments). Both hands are followed, although they are mirror images, because a part that somebody adds to one forearm is not."""
    mine = [side for side, _ in rb.SIDES if any(j.name == f"{side}_spool" for j in robot.joints)]
    if not mine:
        return []
    arms = [f"{side}_{j}" for side in mine for j in ("front", "side", "elbow")]
    return [("hand", (side, n)) for side in mine for n in GESTURED]+[("held", (how, "sweep", j)) for how in HELD for j in arms]+[("held", (how, "path", t)) for how in HELD for t in asked_of(robot) if t in ("hello", "offer")]


task.config = task.rows = None


def asked_of(robot):
    """The moves that this body has to do. On a stand it has no legs to shift its weight or to dip with."""
    return [t for t in TRIALS if robot.legs != "stand" or t not in ("shift", "bend")]


def everything(config):
    """Closed meshes, overlaps at rest, free travel of every joint, the paths of the trials, and random poses."""
    robot = body.build(config)
    rows = parts(robot)                                         # drawn before the processes start
    jobs = [(config, "path", (t, s)) for t in asked_of(robot) for s in (True, False)]+[(config, "poses", (k,)) for k in range(8)]+[(config, "sweep", j) for j in turning(robot)]+[(config, *w) for w in of_hands(robot)]
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1), mp_context=get_context("spawn")) as crew:
        found = list(crew.map(task, jobs))
    of = lambda what: [f for f, (_, w, _) in zip(found, jobs) if w == what]
    out = dict(open=[p.name for p in rows if not p.closed], parts=len(rows), rest=at_rest(rows, robot), travel=of("sweep")+[f for f in of("held") if "joint" in f], paths=of("path")+of("hand")+[f for f in of("held") if "trial" in f], poses=dict(poses=sum(f["poses"] for f in of("poses")), meet={}))
    for f in of("poses"):
        for k, v in f["meet"].items():
            old = out["poses"]["meet"].setdefault(k, dict(v, poses=0))
            old["poses"] += v["poses"]
            if v["deep"] > old["deep"]:
                old.update(deep=v["deep"], pose=v["pose"])
    out["wrong"] = wrong(out)
    return out


def wrong(found):
    """Everything that keeps this from being a body whose parts fit, in words."""
    out = [f"{n} is not a closed solid" for n in found["open"]]
    out += [f"at rest {a} is {d} mm inside {b}" for d, a, b in found["rest"]]
    for v in found["travel"]:
        for k, way in enumerate((-1, 1)):
            if way*v["free"][k] < way*v["asked"][k]-.05:
                out.append(f"{v['joint']} is asked to go to {v['asked'][k]:.1f} deg and is free to {v['free'][k]:.1f}: "+"; ".join(f"{a} meets {b}" for _, a, b, _ in v["stopped_by"][k][:1]))
    unproved = lambda v, name, hits: [f"{name}: the gap between {a} and {b} is too small to prove anything" for a, b in v["unproved"] if (a, b) not in {h[1:3] for h in hits}]
    for v in found["travel"]:
        out += [f"{v['joint']} at {t} deg: only {g} mm between {a} and {b}" for g, a, b, t in v["close"]]
        out += unproved(v, v["joint"], sum(v["stopped_by"], []))
    for v in found["paths"]:
        out += [f"{v['trial']}: {v.get('why')}"]*(not v["reached"])
        out += [f"{v['trial']}: {a} is {d} mm inside {b}"+f" at {t} s"*bool(t) for d, a, b, t in v["overlaps"]]
        out += [f"{v['trial']}: only {g} mm between {a} and {b}" for g, a, b, _ in v["close"]]
        out += unproved(v, v["trial"], v["overlaps"])
    out += [f"{v['deep'][1]} meets {v['deep'][2]} in {v['poses']} of {found['poses']['poses']} poses and is not on the list of what may meet, for example at {v['pose']}" for k, v in found["poses"]["meet"].items() if k not in MAY_MEET]
    return out


def tell(found):
    """Prints it and says whether everything fits."""
    print(f"{found['parts']} parts. At rest: {len(found['rest'])} overlaps deeper than {moving.SKIN} mm\n")
    keeps = f"{moving.MOVE:g} mm or more everywhere"                # a pair that is proved to keep this gap is not measured any further
    print(f"Each joint from rest to both ends, everything else at rest. Proved for the whole way, not only at the looks: {keeps}, or {moving.RUN:g} mm where parts run on each other. Named is the smallest gap that had to be measured:")
    for v in found["travel"]:
        near = v["nearest"].get("moving")
        print(f"  {v['joint']:32} asked {v['asked'][0]:.4g} to {v['asked'][1]:.4g}, free {v['free'][0]} to {v['free'][1]}, "+(f"{near[0]} mm from {near[1]} to {near[2]}" if near else keeps)+f" ({v['looks']} looks)")
        for k, stops in enumerate(v["stopped_by"]):
            if stops:
                print(f"      stops at {stops[0][3]} deg: {stops[0][1]} meets {stops[0][2]}")
    print("\nThe moves of the trials, as asked and as the simulated joints really went. Proved along the path:")
    for v in found["paths"]:
        print(f"  {v['trial']:18}", v.get("why") or (f"{len(v['overlaps'])} overlaps, "+(f"{v['nearest'][0]} mm from {v['nearest'][1]} to {v['nearest'][2]}" if v["nearest"] else keeps)+f" ({v['looks']} looks)"))
    print(f"\nAll joints anywhere at once, {found['poses']['poses']} poses. Only looked at, so this proves nothing for the poses in between. What meets here, a controller has to keep apart:")
    for (a, b, side), v in sorted(found["poses"]["meet"].items(), key=lambda v: -v[1]["poses"]):
        print(f"  {a} and {b}{side and ' of the '+side}: in {v['poses']}, at worst {v['deep'][1]} {v['deep'][0]} mm inside {v['deep'][2]}")
    if not found["poses"]["meet"]:
        print("  Nothing meets")
    for w in found["wrong"]:
        print("WRONG:", w)
    print("\nNothing meets in what was asked: every joint on its own, and the moves of the trials." if not found["wrong"] else f"\nNot everything fits: {len(found['wrong'])} faults.")
    return not found["wrong"]


if __name__ == "__main__":
    t = time.time()
    fine = tell(everything(sys.argv[1:] or ["character"]))
    print(f"{time.time()-t:.1f} s")
    raise SystemExit(not fine)

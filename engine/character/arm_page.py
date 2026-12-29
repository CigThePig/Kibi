"""One page that plays what the new arms did in simulation, failures included. It opens offline, also on a phone.

    python engine/character/arm_page.py                      runs/arms/Arm.html, in about two minutes
    node engine/character/arm_page_check.cjs runs/arms/Arm.html    opens it at phone and desktop size and checks what it shows

The scenes of the whole body come from arm_scenes.py, those with a loose thing in the hand from arm_bench.py. The page moves nothing by itself.
What is not simulated is said beside each scene: in the scenes of the whole body the fingers are only drawn where they are asked to be.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
from multiprocessing import get_context
import os
from pathlib import Path
import sys

import numpy as np

import body                     # noqa: E402  puts the other folders on the path
import arm_bench as bench
import arm_leads
import arm_scenes as scenes
import digits
import hand_command
import robot as rb
import score
import show

PAGE = Path(__file__).with_name("arm_page.html")
STEP_S = .04                    # s between two pictures
POINTS = 14                     # of every wire
WIRES = [(n, s) for s in ("right", "left") for n in ("front", "side", "elbow")]
KIBI, ARM = dict(at=[0, 0, 178], d=1080, az=-35, el=8), dict(at=[30, 30, 165], d=620, az=-48, el=16)
PHYSICS = "Arms, body and floor are simulated. The fingers are only drawn where they are asked to be."
LOOSE = "Everything you see is simulated: the arm, its play, every finger and string, and the loose thing in the hand."


def fingers(plan, times):
    """Angles of the finger joints for the hand part of a scene, one row for each time."""
    hand, todo, out = hand_command.Hand("one"), list(plan), []
    for t in times:
        while todo and todo[0][0] <= t:
            at, what, *how = todo.pop(0)
            hand.ask(what, *how, now=at)
        out.append(digits.angles(hand.at(t).spool_deg))
    return out


def whole(name, title, says, look=KIBI):
    """A scene on the whole body, from its record."""
    row, rec, _ = scenes.play(["articulate"], name, keep=True)
    s = scenes.scene(name)
    every = max(1, round(STEP_S/(rec["time"][1]-rec["time"][0])))
    k = np.arange(0, len(rec["time"]), every)
    t = rec["time"][k]
    drawn = fingers(s.get("hand", []), t)
    poses = []
    for i, f in zip(k, drawn):
        q = dict(zip(rec["names"], map(float, rec["q"][i])))
        q.update({f"{side}_{n}": v for side in s["who"] for n, v in f.items()})
        poses.append(q)
    base = [(rec["qpos"][i][:3].astype(float)*1e3, score.matrix(rec["qpos"][i][3:7].astype(float))) for i in k]
    return dict(title=title, says=says, ok=row["ok"], tag="works" if row["ok"] else "fails", kind=PHYSICS, look=look, step=float(t[1]-t[0]), poses=poses, base=base, prop=None, boxes=[], marks=[], bust=False)


FLOOR = 145.                    # mm: how high the clamped torso stands in the simulation of the bench


def held(kind, k, title, says, ok=None, marks=()):
    """A bench run with a loose thing in the hand."""
    g, row = getattr(bench, kind)(**k)
    rows = g.rows[::max(1, round(STEP_S/(bench.STEP*bench.EVERY)))]
    poses, prop = [], []
    for r in rows:
        q = dict(g.start, **{f"right_{j}": v for j, v in r["arm"].items()})
        q.update({f"right_{n}": v for (n, *_), v in zip(digits.joints("one"), r["hand"])})
        poses.append(q)
        prop.append((np.clip(np.array(r["world"])+[0, 0, FLOOR], -600, 600), r["wturn"]))
    boxes = [[[c[0], c[1], c[2]+FLOOR], h, math.degrees(a)] for c, h, a in row.get("posts", [])]
    ok = row["ok"] if ok is None else ok(row)
    return dict(title=title, says=says.format(**row, quick=row.get("fast", {}).get("slip_mm")), ok=bool(ok), tag="works" if ok else "fails", kind=LOOSE, look=ARM, step=STEP_S, poses=poses, base=[([0, 0, FLOOR], np.eye(3))]*len(poses),
                prop=(g.prop_spec, prop), boxes=boxes, marks=list(marks), bust=True)


def joints_only(b, title, says, ok, tag, marks=(), look=ARM):
    """A run of the joint bench."""
    a = np.array(b.rows)
    k = np.arange(0, len(a), max(1, round(STEP_S/(20*b.p.step_s))))
    names = list(b.at)
    poses = [dict(b.full, **{f"right_{j}": float(v) for j, v in zip(names, a[i, 1:1+len(names)])}) for i in k]
    return dict(title=title, says=says, ok=ok, tag=tag, kind="The arm is simulated on a clamped body. The fingers do not move.", look=look, step=STEP_S, poses=poses, base=[([0, 0, FLOOR], np.eye(3))]*len(k), prop=None, boxes=[], marks=list(marks), bust=True, wide=float(np.ptp(a[len(a)//4:, -3])))


def loose(springs):
    """A small push one way and the other, at a stretched arm."""
    robot = bench.ready(bench.OURS+bench.STANDS)[0]
    b = bench.Joints(bench.OURS, robot=bench.without(robot, springs=springs))
    b.begin(bench.POSES["level to the front"])
    b.rows.clear()
    for s in (1, -1)*4:
        b.push = np.array([s*bench.PUSH*2, 0., 0.])
        b.run(.5)
    wide = float(np.ptp(np.array(b.rows)[len(b.rows)//4:, -3]))
    if springs:
        return joints_only(b, "Pushed with 2 g, springs in", f"The arm is stretched to the front and pushed sideways with the weight of 2 g, one way and the other. The palm moves by {wide:.1f} mm, because the spring in the shoulder keeps the teeth together.", True, "works", look=dict(at=[45, 60, 200], d=420, az=0, el=70))
    return joints_only(b, "The same without springs", f"Now the teeth have room between them, and the palm swings by {wide:.1f} mm. This is what a broken spring feels like. The arm still works.", True, "harmless", look=dict(at=[45, 60, 200], d=420, az=0, el=70))


def blocked():
    b, out = bench.bad("blocked elbow", keep=True)
    return joints_only(b, "The forearm is held", f"Something holds the forearm at 60°. It runs into that at {out['knock_deg_s']}°/s, and then pushes with about {out['push_mNm']/50:.0f} N at the palm. After {out['after_s']:g} s the controller notices, and the elbow lets go.", out["noticed"], "harmless", [(0., "Asked to bend to 110°"), (out["after_s"], "Noticed: lets go")])


def dropped():
    b, out = bench.power_off(bench.OURS, keep=True)
    old = bench.power_off(bench.FORK)
    return joints_only(b, "The power goes", f"The arm drops to the body in {out['down_s']:g} s. Nothing brakes it but friction. The old arm takes {old['down_s']:g} s, and ours was not supposed to be faster.", False, "too fast", [(0., "No power any more")])


JOBS = [("whole", ("greet", "A greeting", "The palm faces the person all the time. The old arm can wave too, but its palm looks where the shoulder leaves it.")),
        ("whole", ("point", "Pointing", "The index goes to three places: low, middle and high.")),
        ("whole", ("present", "Palm up", "Only the wrist turns, up, down and back. The old arm cannot do this at all.")),
        ("whole", ("offer", "Offering a cup", "Both arms carry a cup of 20 g out and back. The cup is only weighed here, it is not drawn.")),
        ("held", ("fetch", dict(name="rod"), "Taking a rod out and laying it down", "The rod is loose from start to end. It lands {placed_mm:.0f} mm from its place, and the hand leaves without touching it.")),
        ("held", ("carry", dict(name="rod"), "Turning a rod", "The wrist turns a loose rod of 14 mm all the way round, in steps, and it slips {slip_mm:.1f} mm. At the end the wrist turns twice at full speed. Then it slips {quick:.1f} mm, and 4 mm are allowed.")),
        ("held", ("carry", dict(name="ball"), "Turning a foam ball", "The ball is too big for these fingers. Turned over, it falls out. A better wrist does not make a better grip.")),
        ("held", ("carry", dict(name="block", friction=.3), "Turning a smooth block", "The block slides out as soon as the palm looks down. The hand alone already had trouble with it.")),
        ("loose", (True,)), ("loose", (False,)), ("blocked", ()), ("dropped", ())]


def one(job):
    return globals()[job[0]](*job[1])


def resampled(p, n):
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    t = np.linspace(0, d[-1], n)
    return np.stack([np.interp(t, d, p[:, i]) for i in range(3)], 1)


def recorded(s, robot, free, columns):
    """One scene as whole numbers: joints in 1/100 deg, places in 1/50 mm, turns in 1/30000."""
    table, rest = [], rb.rest(free)
    for i, q in enumerate(s["poses"]):
        q = rb.complete(free, {**rest, **q})
        (p, r) = s["base"][i]
        line = [float(q[n])*100 for n in columns]+[v*50 for v in p]+[v*3e4 for v in np.ravel(r)]
        if s["prop"]:
            at, turn = s["prop"][1][i]
            line += [v*50 for v in at]+[v*3e4 for v in turn]
        f = rb.frames(free, q)
        for n, side in WIRES:
            way = arm_leads.curve(free, f, n, side)
            line += list((resampled(way, POINTS)@np.asarray(r).T+p).ravel()*50)
        table.append(line)
    return dict({k: s[k] for k in ("title", "says", "ok", "tag", "kind", "look", "step", "boxes", "marks", "bust")}, samples=len(table), columns=len(table[0]), data=show.pack16(np.array(table)), prop=s["prop"] and s["prop"][0])


WORDS = dict(title="Kibi's new arm at work", name="Kibi's new arm", covers="upper arm .* half|forearm shell$|shoulder yoke|torso shell|upper body shell", near=["right_upper", [4, 0, -34], 430], always=False)
TOLD = (("right_front", "Shoulder, forward"), ("right_side", "Shoulder, outward"), ("right_elbow", "Elbow"), ("right_turn", "Wrist, palm forward or up"))


def everything(out, crew=map):
    robot = body.build(["articulate"])
    bench.ready(bench.OURS+bench.STANDS)
    found = list(crew(one, JOBS))
    free = body.free_hands(robot)
    parts, mesh = show.geometry(robot, [r for r in body.solids(robot) if r.kind != "provisional"])
    columns = [j.name for j in free.joints if not j.fixed]
    joints = [dict(name=j.name, parent=j.parent, child=j.child, at=[float(v) for v in j.at], axis=list(map(float, j.axis)), column=columns.index(j.name) if j.name in columns else -1, hold=float(j.hold or 0.) if j.fixed else 0.) for j in free.joints]
    import cad
    data = dict(parts=[{k: p[k] for k in ("name", "link", "module", "mesh", "flip", "colour", "kind", "big")} for p in parts], joints=joints, columns=columns, colours=cad.sd.COLOURS, mesh=mesh, points=POINTS, wires=[f"{s} {n}" for n, s in WIRES],
                told=[[columns.index(n), w] for n, w in TOLD], words=WORDS, scenes=[recorded(s, robot, free, columns) for s in found])
    text = json.dumps(data, separators=(",", ":"), default=float).replace("<", "\\u003c")
    page = PAGE.read_text(encoding="utf-8")
    if page.count("/*DATA*/null") != 1:
        raise ValueError("arm_page.html has lost the place for its data")
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    (out/"Arm.html").write_text(page.replace("/*DATA*/null", text), encoding="utf-8")
    return out/"Arm.html", data


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--out", type=Path, default=body.ROOT/"runs"/"arms")
    a = p.parse_args(argv)
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1), mp_context=get_context("spawn")) as crew:
        path, data = everything(a.out, crew.map)
    print(f"{path}: {path.stat().st_size/1e6:.1f} MB")
    for s in data["scenes"]:
        print("ok  " if s["ok"] else "FAIL", s["title"], f"{(s['samples']-1)*s['step']:.1f} s.", s["says"])


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

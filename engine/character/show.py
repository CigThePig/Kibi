"""One page to look at the drawn body: take parts off, pull it apart, pose it, watch it move and see every servo test. Works on a phone and without a network.

    python engine/character/show.py character --out runs/character
"""
import argparse
import base64
from concurrent.futures import ProcessPoolExecutor
import gzip
import json
import math
from multiprocessing import get_context
import os
from pathlib import Path
import sys
import time

import mujoco
import numpy as np
from OCP.BRepTools import BRepTools
from scipy.spatial import cKDTree

import body                     # puts the other folders on the path
import bench
import cad
import digits
import files
import hand_command
import mass
import plant as pl
import robot as rb
import rods
import score
import servos
import trials
from bay import SPEC
from layout import MODULES, NEEDS
sys.path.append(str(body.HERE.parent/"shoulder"))
import view                     # noqa: E402

PAGE = body.HERE/"show.html"
STEP_S = .04
MOVES = (("hello, 20 g", "Greeting", "Shifts its weight, turns its head, dips and waves with 20 g in the hand."), ("offer", "Offer a cup", "Holds a 20 g cup close, turns to someone and holds it out with both hands."),
         ("shift", "Shift weight", "Leans over one foot, then over the other."), ("bend", "Dip", "Bends its knees and comes back up."))
FRAME = {"servos": "Servos and their horns, bearings and screws", "arm frame": "Shoulder blocks, upper arms and forearms", "leg frame": "Hips, thighs, shins, ankles and soles", "torso frame": "Chest and pelvis",
         "neck": "Cup that joins head and chest", "head frame": "Carries the eyes, the face and the hair", "added": "Your own parts", "stand": "Stand until there are legs"}
OPENS = {"hello, 20 g": ("hello, 0 g", "Greeting", "Shifts its weight, turns its head, dips and waves with an open hand.")}        # with fingers that move, it waves with an empty hand
NAMES = {"yaw": "Head turn", "front": "Shoulder, front", "side": "Shoulder, side", "elbow": "Elbow", "turn": "Wrist, turn", "hip_roll": "Hip, side", "hip_pitch": "Hip, front", "knee": "Knee", "ankle_pitch": "Ankle, front", "ankle_roll": "Ankle, side"}


def named(joint):
    side, _, rest = joint.partition("_")
    return NAMES[joint] if joint in NAMES else NAMES[rest], side if joint not in NAMES else ""


def under(paint, rows):
    """The part that paint sits on: the nearest one of its own module."""
    near = [r for r in rows if r.link == paint.link and r.module == paint.module and r.kind != "cosmetic"]
    return min(near, key=lambda r: np.median(cKDTree(r.mesh[0]).query(paint.mesh[0])[0])) if near else paint


def outline(r, side=1):
    """Numbers that tell one shape from another: size, surface, edges, middle, and how its volume is spread. side=-1 gives those of the mirror image."""
    m, s = files.solid_mesh(r), np.array([side, 1, 1])
    ends = np.sort(m.bounds*s, axis=0).ravel()
    return np.r_[np.cbrt(m.volume), np.sqrt(m.area), ends, m.center_mass*s, (m.moment_inertia*np.outer(s, s)/m.volume/m.extents.max()).ravel()]


def mirrored(a, b):
    """Whether b is the mirror image of a, so that the page can show one mesh twice."""
    if a.kind == "cosmetic":                                    # paint is a sheet without a volume
        return len(a.mesh[0]) == len(b.mesh[0]) and np.abs(np.sort(a.mesh[0]*[-1, 1, 1], axis=0)-np.sort(b.mesh[0], axis=0)).max() < .02
    return np.abs(outline(a, -1)-outline(b)).max() < .02


def geometry(robot, rows, props=()):
    """Every part once, with its mesh, its middle and the way it moves when the body is pulled apart. props are (name, colour, shape) of things between the palms that are no part of Kibi."""
    meshes, known, out = view.Meshes(), {}, []
    frames = rb.frames(robot, rb.rest(robot))
    middle = {}
    for r in rows:
        lo, hi = r.mesh[0].min(0), r.mesh[0].max(0)
        middle.setdefault(r.link, []).append(((lo+hi)/2, float(np.prod(hi-lo))**.5))
    middle = {k: np.average([c for c, _ in v], axis=0, weights=[w for _, w in v]) for k, v in middle.items()}
    core = np.array([0, 0, robot.dims["heights"]["hip"]*1.2-robot.dims["heights"]["shoulder"]])
    where = {f"{r.module}/{r.name}": f"{files.tidy(r.module)}/{files.tidy(r.name)}.stl" for r in files.printed(rows)}
    for r in rows:
        twin = known.get(r.name.replace("left ", "right ", 1)) if r.name.startswith("left ") else None
        if twin and mirrored(twin[1], r):
            index, flip = twin[0], -1
        else:
            BRepTools.Clean_s(r.shape.wrapped)
            smooth = r.colour in ("skin", "hair", "bow") or r.kind == "designed" and "shell" in r.module or r.module in ("ears", "hands")
            index, flip = meshes.add(r.shape, *((.05, .16) if smooth else (.12, .4))), 1
            known[r.name] = index, r
        q, p = frames[r.link]
        centre = files.solid_mesh(r).center_mass if r.kind != "cosmetic" else r.mesh[0].mean(0)
        moved = under(r, rows).mesh[0] if r.kind == "cosmetic" else r.mesh[0]
        box = (moved.min(0)+moved.max(0))/2
        size = np.ptp(r.mesh[0], axis=0)
        push = (q@middle[r.link]+p-core)*[.95, .55, .75]+q@((box-middle[r.link])*1.5)
        out.append(dict(name=r.name, link=r.link, module=r.module, mesh=index, flip=flip, kind=r.kind, colour=r.colour, grams=round(float(r.mass), 2), at=[round(float(v), 2) for v in centre], out=[round(float(v), 1) for v in q.T@push],
                        size=[round(float(v), 1) for v in size], made=SPEC["print"][r.material]["material"] if r.kind == "designed" and r.material else "", file=where.get(f"{r.module}/{r.name}", ""), note=r.note, big=bool(size.min() > 7)))
    for name, colour, shape in props:
        size = shape.BoundingBox()
        out.append(dict(name=name, link="between", module="prop", mesh=meshes.add(shape, .05, .16), flip=1, kind="prop", colour=colour, grams=0, at=[0, 0, 0], out=[0, 0, 0], size=[round(v, 1) for v in (size.xlen, size.ylen, size.zlen)], made="", file="", note="", big=True))
    v = np.concatenate(meshes.vertices)
    return out, dict(rows=meshes.rows, v=view.pack(v), i=view.pack(np.concatenate(meshes.indices)))


def recorded(task):
    """One trial as whole numbers every 40 ms: torso place and turn, all joints, all motor torques. Only the reason if this body cannot do it."""
    config, wanted, title, says = task
    build = dict(config=config)
    robot, _ = bench.ready(build)
    job = next(j for j in bench.required(build, exp=robot.exp) if j["label"] == wanted)
    r = bench.one(dict(job, keep=True))
    rec = r.get("record")
    if rec is None or not score.complete(rec):
        return dict(title=title, status="fail", why=r["metrics"].get("within_reach") or "the simulation broke off")
    return packed(robot, rec, digits.SPEC["with_moves"].get(job["trial"], {}), title=title, says=says, status=r["status"], events=robot.exp["trials"][job["trial"]].get("events", []),
                  lean=round(float(r["metrics"]["tilt_error_deg"]), 1), amps=round(float(r["metrics"]["supply_a"]), 1))


def packed(robot, rec, plans, **told):
    """A simulated record as the page plays it. plans says for each side when the fingers are asked for what, and told is what the page says about it."""
    k = slice(None, None, round(STEP_S/float(rec["time"][1]-rec["time"][0])))
    q = rec["qpos"][k]
    names = [j.name for j in robot.driven]
    joints = np.stack([np.degrees(q[:, rec["joints"][n]]) for n in names], 1)
    table = np.concatenate([q[:, :3]*1e3*20, q[:, 3:7]*30000, joints*100, rec["torque"][k]*1e3*10], 1)
    worst = np.sqrt((rec["torque"]**2).mean(0))*1e3
    return dict(told, samples=len(q), step=STEP_S, columns=table.shape[1], data=pack16(table), rms=[round(float(v), 1) for v in worst], fingers=fingers(robot.dims["config"], plans, len(q)))


def fingers(c, plans, samples):
    """Angle of the servo in every moving hand over a move, every 40 ms, as the command layer would send it."""
    out = {}
    for side, kind in moving(c).items():
        plan, hand = list(plans.get(side, [])), hand_command.Hand(kind, side)
        out[side] = []
        for i in range(samples):
            while plan and i*STEP_S >= plan[0][0]:
                _, what, *how = plan.pop(0)
                hand.ask(what, *how, now=i*STEP_S)
            out[side].append(round(hand.at(i*STEP_S).spool_deg, 1))
    return out


def moving(c):
    """{side: kind} of the hands whose fingers move."""
    return {} if "hands" in body.left_out(c) else {s: k for s, k in c["hands"].items() if digits.moves(k)}


def hands(robot):
    """For every moving hand: its joints, their angles over the travel of its one servo, and what it can be asked for."""
    free, steps = body.free_hands(robot), list(range(int(digits.POINT), int(digits.OPEN)+1))
    table = [digits.angles(t) for t in steps]
    row = lambda j: dict(name=j.name, parent=j.parent, child=j.child, at=[round(float(v), 4) for v in j.at], axis=list(map(float, j.axis)), limits=list(map(float, j.limits)))
    return {side: dict(kind=kind, first=steps[0], joints=[dict(row(j), over=[round(t[j.name.partition("_")[2]], 1) for t in table]) for j in free.joints if j.child.partition("_")[0] == side and j.child.partition("_")[2] in digits.LINKS],
                       gestures=[dict(name=k, **{n: v[n] for n in ("spool", "seconds", "says")}) for k, v in digits.GESTURES.items()]) for side, kind in moving(robot.dims["config"]).items()}


def pack16(table):
    v = np.clip(np.round(table), -32767, 32767).astype(np.int16)
    return base64.b64encode(gzip.compress(np.diff(v, axis=0, prepend=np.zeros((1, v.shape[1]), np.int16)).T.astype(np.int16).tobytes(), 9, mtime=0)).decode()


def poses(robot):
    """Poses to start from, taken from the moves this body really does."""
    rest = rb.rest(robot)
    table = mass.table(robot)

    def pick(trial, t):
        try:
            m = trials.motion(robot, table, trial, None, robot.exp)
        except trials.OutOfReach:                               # joints that turn less than the move needs
            return None
        return dict(zip(robot.channels, m.upper[round(t/(m.time[1]-m.time[0]))]))
    lim = {j.name: j.limits for j in robot.joints}
    wide = {f"{s}_side": 90. for s in ("right", "left")} | {f"{s}_elbow": 0. for s in ("right", "left")}
    out = dict(Rest={}, Wave=pick("hello", 3.8), Cup=pick("offer", 3.5), **{"Arms out": wide})
    if robot.legs != "stand":
        deep = {f"{s}_{k}": v for s in ("right", "left") for k, v in (("hip_pitch", 34.), ("knee", -68.), ("ankle_pitch", 34.))}
        out["Squat"] = deep
    return {k: {n: round(min(max(float(a), lim[n][0]), lim[n][1]), 1) for n, a in {**rest, **v}.items()} for k, v in out.items() if v is not None}


def linkages(robot):
    """For every crank and rod: where both are for each step of the joint they move, as turns and places seen from the link that carries them, and what the rod makes of the torque of its servo."""
    out = []
    for i, j in enumerate(robot.driven):
        row = (robot.dims.get("rods") or {}).get(j.name)
        if row:
            rod, n = rods.Rod(row), max(2, round((j.limits[1]-j.limits[0])/1.5)+1)
            at, both = np.linspace(*j.limits, n), dict(crank=[], rod=[])
            for v in at:
                for k, (R, p) in zip(("crank", "rod"), rods.hung(row, rod, [math.radians(v)])):
                    q = np.zeros(4)
                    mujoco.mju_mat2Quat(q, R.ravel())
                    both[k].append(q if not both[k] or q@both[k][-1][:4] >= 0 else -q)
                    both[k][-1] = np.r_[both[k][-1], p]
            out.append(dict(name=j.name, joint=i, host=row["host"], first=float(at[0]), step=float(at[1]-at[0]), slope=[round(abs(float(rod([math.radians(v)])[1][0])), 4) for v in at],
                            **{k: np.round(v, 5).tolist() for k, v in both.items()}))
    return out


def linked(robot, pose):
    """Where every crank and rod is in a pose, solved exactly and seen from the torso: nine numbers of its turn and its place in mm. For show_check.cjs, as the page only has tables."""
    f = rb.frames(robot, rb.complete(robot, pose))
    R, p = f["torso"]
    return {k: np.round([*(R.T@f[k][0]).ravel(), *(R.T@(f[k][1]-p))], 5).tolist() for k in robot.hung}


def second_opinion(robot, table, poses):
    """What each joint holds in a few poses according to the simulator, for show_check.cjs to compare with the sums the page makes itself."""
    p = pl.Plant(robot, table, {}, text=servos.clamped(robot, table, {}))
    out = {}
    for name, pose in poses.items():
        p.place(rb.complete(robot, pose))
        p.d.qpos[3:7] = 1, 0, 0, 0
        p.d.qvel[:] = 0
        mujoco.mj_forward(p.m, p.d)
        out[name] = {n: round(abs(float((p.d.qfrc_bias-p.d.qfrc_passive)[p.m.joint(n).dofadr[0]]))*1e3, 2) for n in p.names}
    return out


def everything(config, out):
    return write(gathered(config), Path(out)/"Character.html")


def gathered(config, jobs=None, props=()):
    """All that the page shows. jobs are other moves than the usual ones, as (function, arguments), and then the servos are not tested. props: see geometry."""
    robot = body.build(config)
    rows = body.solids(robot)
    table = mass.table(robot)
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1), mp_context=get_context("spawn")) as crew:
        todo = [m for m in MOVES if robot.legs != "stand" or m[0] not in ("shift", "bend")]
        if "right" in moving(robot.dims["config"]):
            todo = [OPENS.get(m[0], m) for m in todo]
        moves = [crew.submit(*j) for j in jobs or [(recorded, (config, *m)) for m in todo]]
        tests = [] if jobs else [crew.submit(servos.job, (config, j, {})) for j in servos.distinct(robot, table)]
        parts, mesh = geometry(robot, rows, props)
        moves, tests = [m.result() for m in moves], [t.result() for t in tests]
    c = robot.dims["config"]
    seen = list(dict.fromkeys(r.module for r in rows))
    order = [m for m in MODULES if m in seen]+[m for m in FRAME if m in seen and m not in MODULES]
    rated = lambda j: pl.servo_model(robot, j, pl.settings())["rated"]*1e3 if j.name in robot.dims["gears"] or j.name in (robot.dims.get("rods") or {}) else rb.actuator(robot.upper_spec, j.servo)["rated"]        # gears change what arrives at the joint, and the ends of a rod lose some of it
    driven = {j.name: rated(j) for j in robot.driven}
    joints = [dict(name=j.name, label=named(j.name)[0], side=named(j.name)[1], parent=j.parent, child=j.child, at=[round(float(v), 4) for v in j.at], axis=list(map(float, j.axis)), limits=list(map(float, j.limits)), servo=j.servo or "",
                   rated=driven.get(j.name, 0), **({"spring": [round(robot.dims["springs"][j.name][k], 5) for k in ("zero", "rate")]} if j.name in robot.dims["springs"] else {})) for j in robot.driven]
    own = hands(robot)
    turning = {j["name"] for h in own.values() for j in h["joints"]}
    fixed = [dict(parent=j.parent, child=j.child, at=[float(v) for v in j.at], **(dict(axis=list(map(float, j.axis)), held=j.hold) if j.hold else {})) for j in robot.joints if j.fixed and j.name not in turning]
    gears = [dict(name=j.name, parent=j.parent, child=j.child, at=[round(float(v), 4) for v in j.at], axis=list(map(float, j.axis)), limits=list(map(float, j.limits)), follows=j.follows[0], ratio=j.follows[1]) for j in robot.joints if j.follows]
    f = robot.dims["foot"]
    data = dict(name=c["name"], grams=round(table["total_g"]), tall=c["height_mm"], shoulder=robot.dims["heights"]["shoulder"], servo_count=len(robot.driven), colours=cad.sd.COLOURS,
                modules=[dict(name=m, says=MODULES.get(m) or FRAME.get(m, ""), leaves=m in MODULES or m == "added", needs=NEEDS.get(m, "")) for m in order], joints=joints, gears=gears, rods=linkages(robot), fixed=fixed, hands=own, tips={s: [robot.palm(s)[0], list(map(float, robot.palm(s)[1]))] for s in ("right", "left")},
                sole=dict(x=list(map(float, f["x"])), y=list(map(float, f["y"])), z=float(robot.dims["sole_z"])), parts=parts, mesh=mesh, poses=poses(robot), moves=[m for m in moves if "data" in m], cannot=[m for m in moves if "data" not in m], tests=tests)
    data["check"] = second_opinion(robot, table, data["poses"])
    data["links"] = {name: linked(robot, pose) for name, pose in data["poses"].items()} if robot.hung else {}
    return data


def write(data, path, page=None):
    """The data in its page, show.html unless another one is given."""
    text = json.dumps(data, separators=(",", ":"), default=float).replace("<", "\\u003c")
    path.parent.mkdir(parents=True, exist_ok=True)
    page = page or PAGE.read_text(encoding="utf-8")
    if page.count("/*DATA*/null") != 1:
        raise ValueError("show.html has lost the place for its data")
    path.write_text(page.replace("/*DATA*/null", text), encoding="utf-8")
    return dict(path=path, bytes=path.stat().st_size, triangles=sum(m[3] for m in data["mesh"]["rows"])//3, parts=len(data["parts"]), moves={m["title"]: m["status"] for m in data["moves"]+data["cannot"]}, cannot={m["title"]: m["why"] for m in data["cannot"]}, tests={t["joint"]: t["verdict"] for t in data["tests"]})


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("config", nargs="*", metavar="CONFIG")
    p.add_argument("--out", type=Path, default=body.HERE.parents[1]/"runs"/"character")
    a = p.parse_args(argv)
    t = time.time()
    r = everything(a.config or ["character"], a.out)
    print(f"{r['path']}: {r['parts']} parts, {r['triangles']} triangles, {r['bytes']/1e6:.1f} MB, {time.time()-t:.0f} s")
    print("moves", r["moves"], "\nservo tests", r["tests"])


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

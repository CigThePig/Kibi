"""The drawn Kibi as a Robot: the same links, joints and trials as every other body here, with real parts instead of blocks.

    build(config) gives the Robot. solids(robot) gives every part with its mass, name, module and colour.

A part belongs to a module. Leaving a module out in design/configs.json takes its parts away everywhere: in the drawing, in the
simulation and in the print files. Parts of your own go into the add list of a configuration.
"""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time

import cadquery as cq
import numpy as np
from scipy.spatial import HalfspaceIntersection

from bay import DATA, SPEC
from layout import FIELDS, GROUPS, Layout, draw
import blocks
import cad
import kit
from robot import Joint, Robot, SIDES

HERE = Path(__file__).resolve().parent
CACHE = HERE.parents[1]/"runs"/"cache"/"character"
SHARED = ("kit.py", "bay.py", "limbs.py", "layout.py")
KEEP = 60                                                       # drawn groups that stay on disk, and all that were used in the last hour
RECENT_S = 3600


def build(config):
    name, *changes = config
    c = blocks.size.load(name, changes)
    return drawn(c)


def drawn(c, shaped=True):
    L = Layout(c)
    size = blocks.size
    lim = {k: tuple(v) for k, v in c["limits"].items()}
    servo = lambda j: size.servo_of(c, j)
    z = lambda h: h-L.shoulder
    rows = [Joint("yaw", "torso", "head", (0, 0, z(L.chin)), (0, 0, 1), lim["neck"], servo("neck"))]
    channels, rest = ["yaw"], [0.]
    for side, s in SIDES:
        p = lambda k: f"{side}_{k}"
        rows += [Joint(p("front"), "torso", p("carrier"), (s*L.shoulder_x, 0, 0), (1, 0, 0), lim["shoulder_pitch"], servo("shoulder_pitch")),
                 Joint(p("side"), p("carrier"), p("upper"), (0, 0, 0), (0, -s, 0), lim["shoulder_roll"], servo("shoulder_roll")),
                 Joint(p("elbow"), p("upper"), p("forearm"), (0, 0, -L.arm), (1, 0, 0), lim["elbow"], servo("elbow"))]
        channels += [p("front"), p("side"), p("elbow")]
        rest += [0., float(c["hang_deg"]), 10.]
    _, sizes = size.body(c)
    heights = dict(crown=c["height_mm"], chin=L.chin, shoulder=L.shoulder, hip=L.hip_pitch, knee=(L.hip_pitch+L.ankle_pitch)/2, ankle=L.ankle_pitch, thigh=L.half)
    dims = dict(id=c["name"], config=c, heights=heights, sizes=sizes, span=2*L.shoulder_x, arm=(L.arm, L.arm), rest_upper=dict(zip(channels, rest)), front_gear_deg=0., imu_z=z(L.deck)+4, push_z=.3*z(L.hip_pitch),
                tip=("right_forearm", (0., 0., -L.arm)), half=L.half, flex=size.REST_BEND, sole_z=-L.ankle_roll, leg_x=L.hip_x, drawn=True)
    if c["legs"] == "stand":
        w, l = c["stand_mm"]
        rows += [Joint(f"{side}_stand", "torso", f"{side}_foot", (0, 0, -L.shoulder), (0, 1, 0), (0, 0), fixed=True) for side, _ in SIDES]
        dims.update(foot=dict(x=(0., w/2), y=(-l/2, l/2)), sole_z=0., foot_centre_x=w/4, d={})
    else:
        for side, s in SIDES:
            p = lambda k: f"{side}_{k}"
            rows += [Joint(p("hip_roll"), "torso", p("hip"), (s*L.hip_x, L.leg_y, z(L.hip_roll)), (0, 1, 0), lim["hip_roll"], servo("hip_roll")),
                     Joint(p("hip_pitch"), p("hip"), p("thigh"), (0, 0, -L.hip_drop), (1, 0, 0), lim["hip_pitch"], servo("hip_pitch")),
                     Joint(p("knee"), p("thigh"), p("shin"), (0, 0, -L.half), (1, 0, 0), (-lim["knee"][1], -lim["knee"][0]), servo("knee")),
                     Joint(p("ankle_pitch"), p("shin"), p("ankle"), (0, 0, -L.half), (1, 0, 0), lim["ankle_pitch"], servo("ankle_pitch")),
                     Joint(p("ankle_roll"), p("ankle"), p("foot"), (0, 0, -L.ankle_drop), (0, 1, 0), lim["ankle_roll"], servo("ankle_roll"))]
        dims["d"] = dict(hip_roll_z=L.hip_roll, hip_pitch_z=L.hip_pitch, ankle_pitch_z=L.ankle_pitch, ankle_roll_z=L.ankle_roll, limits=dict(hip_roll=lim["hip_roll"]))
        dims.update(foot=dict(x=tuple(map(float, L.foot_x)), y=tuple(map(float, L.foot_y)), corner=16.), foot_centre_x=L.hip_x+sum(L.foot_x)/2)
    used = {j.servo for j in rows if j.servo}
    actuators = {k: dict(size.SERVOS[k]["motor"], stall=v["stall"], rated=v["rated"], no_load_rpm=v["rpm"], mass=v["mass_g"], case=v["size_mm"]) for k, v in size.SERVOS.items() if k in used}
    r = Robot(c["legs"], {j.name: j.servo for j in rows if j.servo}, dict(imu=size.PARTS["imu"], control=blocks.control(c), config=c), dict(controller=size.PARTS["controller"], actuators=actuators, arm=dict(length=c["arm_mm"])),
              rows, {}, dims, channels=tuple(channels), volts=min(v["volts"] for v in actuators.values()), exp=blocks.trials_for(c))
    place = {"torso": np.zeros(3)}
    for j in rows:
        place[j.child] = place[j.parent]+np.array(j.at, float)
    r.origin = place
    r.shapes, r.clear_of = shapes(r) if shaped else ([], [])
    return r


# --- parts -------------------------------------------------------------------

def key(robot, group):
    """Changes whenever a drawing, a rule or a choice that shapes this group changes."""
    c = robot.dims["config"]
    keys = ("servos", "legs", "arm_mm", "hip_spacing_mm", "battery_g", "stand_mm", "stand_g")+("eyes",)*(group == "head")
    text = json.dumps([group, {k: c[k] for k in keys}], sort_keys=True).encode()
    for f in (*(HERE/n for n in SHARED+("trunk.py",)*(group == "torso")+("head.py", "smooth.py")*(group in ("head", "fringe", "hair"))), DATA, blocks.size.DESIGN/"parts.json", HERE.parent/"shoulder"/"solids.py"):
        text += f.read_bytes()
    return hashlib.sha256(text).hexdigest()


def fingerprint(robot):
    """One value for the whole drawn body, with what is left out and what is added."""
    c = robot.dims["config"]
    text = json.dumps([[key(robot, g) for g in GROUPS], sorted(c["without"]), c["add"]], sort_keys=True).encode()
    for extra in c["add"]:
        if extra.get("file"):
            text += (blocks.size.DESIGN/extra["file"]).read_bytes()
    return hashlib.sha256(text).hexdigest()


def drawn_groups(robot):
    """The folder of every group, drawn now if this is the first time."""
    folders = {g: CACHE/f"{g}-{key(robot, g)[:20]}" for g in GROUPS}
    for f in folders.values():
        try:
            os.utime(f)                                         # the date of a folder says when it was last used
        except OSError:
            pass
    missing = {g: f for g, f in folders.items() if not (f/"parts.json").exists()}
    if missing:
        store(robot, missing)
    return folders


def solids(robot):
    """Every part on the link that carries it. Drawn once and then read from runs/cache."""
    folders = drawn_groups(robot)
    without = Layout(robot.dims["config"]).without
    rows = []
    for folder in folders.values():
        with np.load(folder/"mesh.npz") as file:
            meshes = dict(file)
        for i, row in enumerate(json.loads((folder/"parts.json").read_text(encoding="utf-8"))):
            if row["module"] in without:
                continue
            s = cad.Solid(row["name"], row["link"], cq.Shape.importBrep(str(folder/f"{i}.brep")), row["kind"], row["colour"], row["mass"], row["note"])
            s.group, s.module, s.material, s.servo = row["group"], row["module"], row["material"], row["servo"]
            s.mesh = meshes[f"p{i}"], meshes[f"f{i}"]
            rows.append(s)
    more = draw(robot, "more")
    for s in more:
        s.mesh = kit.mesh(s.shape)
    return rows+more


def store(robot, folders):
    """Draw groups side by side, each in a folder of its own that moves to its place in one step, so a half-drawn group is never read."""
    CACHE.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=CACHE.parent) as work:
        crew = {}
        for g in folders:
            (Path(work)/g).mkdir()
            crew[g] = subprocess.Popen([sys.executable, str(HERE/"layout.py"), g, str(Path(work)/g), json.dumps(robot.dims["config"])], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
        wrong = {g: p.communicate()[1] for g, p in crew.items()}
        for g, p in crew.items():
            if p.returncode:
                raise ValueError(f"Could not draw the {g}: {(wrong[g].strip().splitlines() or ['no reason given'])[-1]}")
        for g, folder in folders.items():
            try:
                (Path(work)/g).rename(folder)
            except OSError:
                if not (folder/"parts.json").exists():          # not simply another process that was quicker
                    raise
    tidy_up()


def tidy_up():
    """Throw out the drawings that nobody used for longest. One that was used a moment ago may still be read by another process."""
    dates = {f: f.stat().st_mtime for f in CACHE.iterdir() if (f/"parts.json").exists()}
    for f in sorted(dates, key=dates.get, reverse=True)[KEEP:]:
        if time.time()-dates[f] > RECENT_S:
            shutil.rmtree(f, ignore_errors=True)


def density(part):
    return SPEC["print"][part.material]["density"]


def boards(robot):
    """What the body has to carry besides servos, by the names the parts have here."""
    c, L = robot.dims["config"], Layout(robot.dims["config"])
    out = ["battery"]*(bool(c["battery_g"]) and "battery" not in L.without)
    out += ["controller", "motion sensor", "regulator", "servo bus board"]*("electronics" not in L.without)
    out += ["left eye screen", "right eye screen"]*(L.eyes == "screens" and "eyes" not in L.without)
    return sorted(out)


# --- collision shapes --------------------------------------------------------

# Convex outlines around slices of a link, from one height to another in mm. Thin slices where arms pass close by.
# The upper arm starts at its joint: the round end above it always touches its neighbour closely and is left to fitting.py.
SLICES = {"head": [("head", 12, 999), ("head chin", 1.6, 12), ("head neck", -99, 1.6)],
          "torso": [("torso", -14, 999), ("torso waist", -26, -14), ("torso belly", -37, -26), ("torso hips", -99, -37)],
          "upper": [("upper arm", -25.8, 0), ("upper arm band", -36, -25.8), ("elbow drive", -99, -36)],
          "forearm": [("elbow bolt", -5, 99), ("forearm", -41, -5), ("hand", -99, -41)],
          "hip": [("hip fork", -12.6, 99), ("hip drive", -99, -12.6)], "thigh": [("thigh", -99, 99)], "shin": [("shin", -99, 99)], "ankle": [("ankle", -12, 99), ("ankle rim", -14, -12), ("ankle front", -15.6, -14), ("ankle horn", -99, -15.6)],
          "foot": [("shoe", -99, -3), ("toe shoe", -3, 99)]}
APART = {"ears": "head", "bow": "head bow"}                      # modules of the head that stick out get outlines of their own
UNDER = {"face": "head jaw", "hair front": "head lock", "hair back": "head hem"}     # so do the lowest bits of these parts, because raised shoulders pass between them
FLOOR = 1.5                                                     # a shoe's outline starts this far above the floor, which its sole points touch


def sliced(p, f, lo, hi):
    """Corners of the part of a mesh between two heights."""
    z = p[:, 2]
    out = [p[(z >= lo) & (z <= hi)]]
    edges = np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
    a, b = p[edges[:, 0]], p[edges[:, 1]]
    for h in (lo, hi):
        across = (a[:, 2]-h)*(b[:, 2]-h) < 0
        q, r = a[across], b[across]
        out.append(q+(r-q)*((h-q[:, 2])/(r[:, 2]-q[:, 2]))[:, None])
    return np.concatenate(out)


def directions(steps):
    """Even directions all around: the faces of an outline."""
    k = np.array([(x, y, z) for x in steps for y in steps for z in steps if np.gcd.reduce((x, y, z)) == 1], float)
    return k/np.linalg.norm(k, axis=1)[:, None]


FINER = directions((-2, -1, 0, 1, 2))
FACES = {**dict.fromkeys(["head", *(n for n, _, _ in SLICES["torso"]), *(f"{s} upper arm" for s in ("right", "left"))], FINER), "": directions((-1, 0, 1))}


def hull(points, normals):
    """The convex body with the given face directions that just holds all points, as (corners, edges, normals, offsets). It never cuts into a part."""
    offsets = (points@normals.T).max(0)
    q = HalfspaceIntersection(np.column_stack([normals, -offsets]), points.mean(0)).intersections
    q = q[np.unique(np.round(q, 6), axis=0, return_index=True)[1]]
    on = np.abs(q@normals.T-offsets) < 1e-6
    keep = on.sum(0) >= 3                                       # faces that only touch in a corner or an edge are not needed
    edges = [(i, k) for i in range(len(q)) for k in range(i) if (on[i]&on[k]&keep).sum() >= 2]
    return q, np.array(edges), normals[keep], offsets[keep]


def shapes(robot):
    """Collision shapes for the simulator, measured on the drawn parts, so what is left out or added counts. Then every pair that must never touch.

    Neighbours along one limb are left to fitting.py, which compares the real parts.
    """
    ground, found = robot.dims["sole_z"]+FLOOR, {}
    for part in outlines(robot):
        if part["kind"] in ("cosmetic", "provisional") or part["link"].endswith("_carrier"):
            continue
        side, _, piece = part["link"].rpartition("_")
        own = f"{side} " if side else ""
        if part["module"] == "added":
            region = {"head": "head", "torso": "torso"}.get(piece) or own+("arm" if piece in ("upper", "forearm") else "shoe" if piece == "foot" else "leg")
            rows = [(f"{region} {part['name']}", -999, 999)]
        elif part["module"] in APART:
            rows = [(f"{APART[part['module']]} {part['name']}" if part["module"] == "ears" else APART[part["module"]], -999, 999)]
        else:
            rows = [(own+n, lo, hi) for n, lo, hi in SLICES[piece]]
        for name, lo, hi in rows:
            lo = max(lo, ground) if piece == "foot" else lo
            q = sliced(*part["mesh"], lo, hi) if lo < hi else ()
            if name == "head neck" and part["name"] in UNDER and len(q):
                name = UNDER[part["name"]]
                if name == "head lock":
                    found.setdefault((part["link"], "head left lock"), []).append(q[q[:, 0] < 0])
                    name, q = "head right lock", q[q[:, 0] > 0]
            if len(q):
                found.setdefault((part["link"], name), []).append(q)
    out, where = [], {}
    for (link, name), rows in found.items():
        out.append((link, name, "hull", hull(np.concatenate(rows), FACES.get(name, FACES[""])), (0., 0., 0.)))
        where[name] = link
    arm = lambda n: where[n].endswith(("_upper", "_forearm"))
    leg = lambda n: "_" in where[n] and not arm(n)
    of = lambda n, side: where[n].startswith(side)
    pairs = [("floor", n) for n in where if not where[n].endswith("_foot")]
    pairs += [(a, b) for a in where for b in where if leg(a) and leg(b) and of(a, "right") and of(b, "left")]
    pairs += [(a, b) for a in where for b in where if arm(a) and not arm(b)]
    pairs += [(a, b) for a in where for b in where if arm(a) and arm(b) and of(a, "right") and of(b, "left")]
    return out, pairs


def outlines(robot):
    """Names and meshes of all parts, without the solids behind them."""
    out = []
    without = Layout(robot.dims["config"]).without
    for folder in drawn_groups(robot).values():
        with np.load(folder/"mesh.npz") as file:
            for i, row in enumerate(json.loads((folder/"parts.json").read_text(encoding="utf-8"))):
                if row["module"] not in without:
                    out.append(dict(row, mesh=(file[f"p{i}"], file[f"f{i}"])))
    return out+[dict({k: getattr(s, k) for k in FIELDS}, mesh=kit.mesh(s.shape)) for s in draw(robot, "more")]

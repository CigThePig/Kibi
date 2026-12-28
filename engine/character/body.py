"""The drawn Kibi as a Robot: the same links, joints and trials as every other body here, with real parts instead of blocks.

    build(config) gives the Robot. solids(robot) gives every part with its mass, name, module and colour.

A part belongs to a module. Leaving a module out in design/configs.json takes its parts away everywhere: in the drawing, in the
simulation and in the print files. Parts of your own go into the add list of a configuration.
"""
from concurrent.futures import ProcessPoolExecutor
import copy
from dataclasses import replace
import hashlib
import json
from multiprocessing import get_context
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import zipfile

import cadquery as cq
import numpy as np
from scipy.spatial import HalfspaceIntersection

HERE = Path(__file__).resolve().parent
for folder in ("whole-body", "sizing"):
    if str(HERE.parent/folder) not in sys.path:
        sys.path.append(str(HERE.parent/folder))
from bay import DATA, SPEC      # noqa: E402
import arm_command              # noqa: E402
import blocks                   # noqa: E402
import cad                      # noqa: E402
import digits                   # noqa: E402
import extras                   # noqa: E402
import geared                   # noqa: E402
import kit                      # noqa: E402
import layout                   # noqa: E402
from layout import FIELDS, GROUPS, PALM, Layout, drawer, hand_groups, inputs, left_out, replaced     # noqa: E402
import recipe                   # noqa: E402
import gaps                     # noqa: E402  from engine/shoulder, which kit puts on the path
import robot as rb              # noqa: E402
from robot import Joint, Robot, SIDES                           # noqa: E402

ROOT = HERE.parents[1]
CACHE = ROOT/"runs"/"cache"/"character"
KEEP = 60                                                       # drawn groups that stay on disk, and all that were used in the last hour
RECENT_S = 3600
FITTING = "fitting.npz"                                         # in the folder of a drawn group: the finer meshes that fitting.py compares


def build(config):
    name, *changes = config
    c = blocks.size.load(name, changes)
    return drawn(c)


def wanted(c, group=None):
    """What a configuration asks of the drawing, or of one group of it."""
    return inputs(c, blocks.size.servo_of, blocks.size.SERVOS, group)


def drawn(c):
    size = blocks.size
    L = Layout(wanted(c))
    lim = {k: tuple(v) for k, v in c["limits"].items()}
    servo = lambda j: size.servo_of(c, j)
    z = lambda h: h-L.shoulder
    rows = [Joint("yaw", "torso", "head", (0, 0, z(L.chin)), (0, 0, 1), lim["neck"], servo("neck"))]
    channels, rest, palms, reach, gears, springs, torque_limits = ["yaw"], [0.], {}, {}, {}, {}, {}
    for side, s in SIDES:
        p = lambda k: f"{side}_{k}"
        if c["arms"][side] == "geared":
            more = geared_arm(c, L, side, s, lim, servo)
            rows += more["rows"]
            channels += more["channels"]
            rest += more["rest"]
            palms[side], reach[side] = more["palm"], more["reach"]
            gears.update(more["gears"])
            springs.update(more["springs"])
            torque_limits.update({p(j): arm_command.permille(j)/1000 for j in ("front", "side", "elbow")})
            continue
        palms[side] = f"{side}_forearm", (0., 0., -L.fore)
        rows += [Joint(p("front"), "torso", p("carrier"), (s*L.shoulder_x, 0, 0), (1, 0, 0), lim["shoulder_pitch"], servo("shoulder_pitch")),
                 Joint(p("side"), p("carrier"), p("upper"), (0, 0, 0), (0, -s, 0), lim["shoulder_roll"], servo("shoulder_roll")),
                 Joint(p("elbow"), p("upper"), p("forearm"), (0, 0, -L.arm), (1, 0, 0), lim["elbow"], servo("elbow"))]
        channels += [p("front"), p("side"), p("elbow")]
        rest += [0., float(c["hang_deg"]), 10.]
    _, sizes = size.body(c)
    heights = dict(crown=c["height_mm"], chin=L.chin, shoulder=L.shoulder, hip=L.hip_pitch, knee=(L.hip_pitch+L.ankle_pitch)/2, ankle=L.ankle_pitch, thigh=L.half)
    dims = dict(id=c["name"], config=c, heights=heights, sizes=sizes, span=sum(abs(j.at[0]) for j in rows if j.name.endswith("_front")), arm=(L.arm, L.fore), rest_upper=dict(zip(channels, rest)), front_gear_deg=0., imu_z=z(L.deck)+4, push_z=.3*z(L.hip_pitch),
                tip=palms["right"], palms=palms, reach=reach, gears=gears, springs=springs, torque_limits=torque_limits, half=L.half, flex=size.REST_BEND, sole_z=-L.ankle_roll, leg_x=L.hip_x, drawn=True, inputs=wanted(c))
    if c["legs"] == "stand":
        l, w = c["stand_mm"]                                    # length and width, as for a foot and as sizing and blocks.py read it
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
        if L.legs:
            dims["rods"] = {**L.legs.rods("right"), **L.legs.rods("left")}
            for side, _ in SIDES:                               # those of the hip roll hang on the torso, which has its origin at the shoulders
                rod, at = dims["rods"][f"{side}_hip_roll"], next(j.at for j in rows if j.name == f"{side}_hip_roll")
                rod["centre"] = [a+b for a, b in zip(rod["centre"], at)]
                rod["chain"][0][2] = list(at)
            torque_limits.update({f"{side}_{j}": L.legs.d["torque_share"][j] for side, _ in SIDES for j in layout.LEG_JOINTS})
        dims["d"] = dict(hip_roll_z=L.hip_roll, hip_pitch_z=L.hip_pitch, ankle_pitch_z=L.ankle_pitch, ankle_roll_z=L.ankle_roll, limits=dict(hip_roll=lim["hip_roll"]))
        dims.update(foot=dict(x=tuple(map(float, L.foot_x)), y=tuple(map(float, L.foot_y)), corner=16.), foot_centre_x=L.hip_x+sum(L.foot_x)/2)
    for side, s in SIDES:                                       # fingers, held closed: no trial moves them, and their outlines hold every pose they can take
        for name, parent, child, at, axis, turns, closed in digits.joints(c["hands"][side] if f"{side} hand" in hand_groups(c) else "mitten"):
            if parent == "forearm":
                parent, at = ("hand", at) if side in reach else (parent, (at[0], at[1], at[2]+PALM-L.fore))
            at, axis = (at, axis) if s > 0 else digits.mirrored(at, axis)
            rows.append(Joint(f"{side}_{name}", f"{side}_{parent}", f"{side}_{child}", at, axis, turns, fixed=True, hold=closed))
    used = {j.servo for j in rows if j.servo}
    actuators = {k: dict(v["motor"], stall=v["stall"], rated=v["rated"], no_load_rpm=v["rpm"], mass=v["mass_g"], case=v["size_mm"]) for k, v in {**size.SERVOS, geared.WRIST_SERVO: geared.wrist_servo()}.items() if k in used}
    r = Robot(c["legs"], {j.name: j.servo for j in rows if j.servo}, dict(imu=size.PARTS["imu"], control=blocks.control(c), config=c), dict(controller=size.PARTS["controller"], actuators=actuators, arm=dict(length=c["arm_mm"])),
              rows, {}, dims, channels=tuple(channels), volts=min(v["volts"] for v in actuators.values()), exp=blocks.trials_for(c))
    place = {"torso": np.zeros(3)}
    for j in rows:
        place[j.child] = place[j.parent]+np.array(j.at, float)
    r.origin = place
    r.shapes, r.clear_of = shapes(r)
    return r


def geared_arm(c, L, side, s, lim, servo):
    """Joints of one geared arm, where its palm is, and what its gears and springs do to a servo. All of it from the lengths that geared.py draws with."""
    A, W, p = geared.Arm(horn_x=L.horn_x), geared.W, lambda k: f"{side}_{k}"
    (hx, hy, hz), (mx, my) = A.hand, W["motor"]
    wrist = c["wrists"][side]
    rows = [Joint(p("front"), "torso", p("carrier"), (s*A.shoulder_x, 0, 0), (1, 0, 0), lim["shoulder_pitch"], servo("shoulder_pitch")),
            Joint(p("side"), p("carrier"), p("upper"), (0, 0, 0), (0, -s, 0), lim["shoulder_roll"], servo("shoulder_roll")),
            Joint(p("rollgear"), p("upper"), p("rollgear"), (0, A.a, 0), (0, 0, s), lim["shoulder_roll"], None, (p("side"), 1.)),
            Joint(p("elbow"), p("upper"), p("forearm"), (s*A.elbow[0], *A.elbow[1:]), (1, 0, 0), lim["elbow"], servo("elbow")),
            Joint(p("elbowgear"), p("upper"), p("elbowgear"), (s*A.apart, *A.elbow[1:]), (0, 0, s), lim["elbow"], None, (p("elbow"), 1.))]
    channels, rest = [p("front"), p("side"), p("elbow")], [0., float(c["hang_deg"]), 10.]
    gears = {p("side"): geared.stage("shoulder"), p("elbow"): geared.stage("elbow")}
    if wrist == "turn":
        k = 1/geared.RATIO
        rows += [Joint(p("turn"), p("forearm"), p("hand"), (s*hx, hy, hz), (0, 0, -s), lim["wrist_turn"], geared.WRIST_SERVO),
                 Joint(p("wristgear"), p("forearm"), p("wristgear"), (s*(hx+mx), hy+my, hz), (0, 0, s), tuple(k*v for v in lim["wrist_turn"]), None, (p("turn"), k))]
        channels.append(p("turn"))
        rest.append(0.)
        gears[p("turn")] = geared.stage("wrist")
    else:
        rows.append(Joint(p("turn"), p("forearm"), p("hand"), (s*hx, hy, hz), (0, 0, -s), lim["wrist_turn"], fixed=True, hold=0. if wrist == "fixed" else float(wrist)))
    return dict(rows=rows, channels=channels, rest=rest, gears=gears, springs={p("side"): geared.spring("shoulder"), p("elbow"): geared.spring("elbow")}, palm=(p("hand"), A.tip), reach=dict(long=A.long, out=A.mid, front=A.a, below=-hz-A.tip[2], back=-hy, shoulder=A.shoulder_x))


# --- parts -------------------------------------------------------------------

def groups(robot):
    """The groups of parts that this body is drawn in: those of every body, and one for each geared arm and each hand that is not a mitten."""
    return [g for g in layout.groups(robot.dims["config"]) if g not in layout.GROUPS or g in GROUPS]


def sources(group, rods=False):
    """Every file that a group is drawn with: draw.py, what it imports, what that imports and so on, and the data. rods is for legs that are moved by cranks and rods."""
    file, rods = drawer(group, rods), rods and group in ("leg", "torso")
    data = [DATA]+[ROOT/"design"/"hands"/"hands.json", ROOT/"design"/"arms"/"arms.json"]*(file in ("hands", "geared"))+[ROOT/"design"/"legs"/"legs.json"]*rods
    folders = (HERE, HERE.parent/"shoulder", *[HERE.parent/"whole-body"]*rods)
    return sorted([*recipe.sources(HERE/"draw.py", HERE/f"{file}.py", *[HERE/"rodleg.py"]*rods, folders=folders), *(f.relative_to(ROOT).as_posix() for f in data)])


def with_rods(robot):
    return robot.dims["config"]["leg_drive"] == "rods"


def made_from(robot, group):
    """All that a group of parts depends on, as text. Bodies for which this is the same share one drawing."""
    return json.dumps(dict(group=group, inputs=wanted(robot.dims["config"], group), files=recipe.digests(sources(group, with_rods(robot))), tools=recipe.tools()), sort_keys=True)


def key(robot, group):
    """Changes whenever a drawing, a rule, a tool or a choice that shapes this group changes."""
    return hashlib.sha256(made_from(robot, group).encode()).hexdigest()


def fingerprint(robot):
    """One value for the whole drawn body, with what is left out and what is added."""
    c = robot.dims["config"]
    text = json.dumps([[key(robot, g) for g in groups(robot)], sorted(left_out(c)), c["add"], [c["stand_mm"], c["stand_g"]]*(c["legs"] == "stand")], sort_keys=True).encode()+(HERE/"extras.py").read_bytes()
    for extra in c["add"]:
        if extra.get("file"):
            text += (blocks.size.DESIGN/extra["file"]).read_bytes()
    return hashlib.sha256(text).hexdigest()


def sound(folder, text):
    """Is this the drawing that was made from exactly that, and is it all there?"""
    try:
        note = json.loads((folder/"parts.json").read_text(encoding="utf-8"))
        return note["made_from"] == text and all((folder/n).stat().st_size == s for n, s in note["files"].items())
    except (OSError, ValueError, KeyError, TypeError):
        return False


def drawn_groups(robot, cache=None):
    """The folder of every group, drawn now if this is the first time or if the saved one is damaged."""
    cache = cache or CACHE
    texts = {g: made_from(robot, g) for g in groups(robot)}
    folders = {g: cache/f"{g}-{hashlib.sha256(t.encode()).hexdigest()[:20]}" for g, t in texts.items()}
    for f in folders.values():
        try:
            os.utime(f)                                         # the date of a folder says when it was last used
        except OSError:
            pass
    missing = {g: f for g, f in folders.items() if not sound(f, texts[g])}
    if missing:
        store(robot, missing, texts, cache)
    return folders


def saved(robot, cache=None):
    """What the configuration keeps of every saved group: (folder, number, facts, mesh)."""
    c = robot.dims["config"]
    without = left_out(c)
    for group, folder in drawn_groups(robot, cache).items():
        rows = json.loads((folder/"parts.json").read_text(encoding="utf-8"))["parts"]
        with np.load(folder/"mesh.npz") as file:
            for i, row in enumerate(rows):
                if row["module"] not in without and not replaced(c, group, row["name"]):
                    yield folder, i, row, (file[f"p{i}"], file[f"f{i}"])


def solids(robot):
    """Every part on the link that carries it. Drawn once and then read from runs/cache."""
    rows = []
    for folder, i, row, mesh in saved(robot):
        s = cad.Solid(row["name"], row["link"], cq.Shape.importBrep(str(folder/f"{i}.brep")), row["kind"], row["colour"], row["mass"], row["note"])
        s.group, s.module, s.material, s.servo = row["group"], row["module"], row["material"], row["servo"]
        s.mesh = mesh
        rows.append(s)
    more = extras.draw(robot)
    for s in more:
        s.mesh = kit.mesh(s.shape)
    return rows+more


def compared(robot, cache=None):
    """The parts like solids(), but with meshes to compare them by, no more than kit.OFF from the drawn surface. They are made when first asked for and stay next to the drawing."""
    rows = solids(robot)
    fine, missing = {}, {}
    for folder in dict.fromkeys(f for f, _, _, _ in saved(robot, cache)):
        try:
            with np.load(folder/FITTING) as file:
                fine[folder] = {int(k[1:]): (file[k], file["f"+k[1:]]) for k in file.files if k[0] == "p"}
        except (OSError, ValueError, KeyError, zipfile.BadZipFile):
            missing[folder] = range(len(json.loads((folder/"parts.json").read_text(encoding="utf-8"))["parts"]))
    todo = [str(folder/f"{i}.brep") for folder, numbers in missing.items() for i in numbers]
    if todo:
        with ProcessPoolExecutor(min(4, os.cpu_count() or 1), mp_context=get_context("spawn")) as crew:
            made = dict(zip(todo, crew.map(finely, todo)))
        for folder, numbers in missing.items():
            fine[folder] = {i: made[str(folder/f"{i}.brep")] for i in numbers}
            with tempfile.NamedTemporaryFile(dir=folder, suffix=".part", delete=False) as file:
                np.savez(file, **{f"{k}{i}": v for i, both in fine[folder].items() for k, v in zip("pf", both)})
            os.replace(file.name, folder/FITTING)               # in one step, so nobody reads half of it
    meshes = [fine[folder][i] for folder, i, _, _ in saved(robot, cache)]
    meshes += [kit.mesh(s.shape, kit.FIT) for s in rows[len(meshes):]]
    for s, m in zip(rows, meshes):
        s.mesh = m
    return rows


def finely(path):
    points, faces = kit.mesh(cq.Shape.importBrep(path), kit.FIT)
    return points, faces.astype(np.int32)


def store(robot, folders, texts, cache):
    """Draw groups side by side, each in a folder of its own that moves to its place in one step, so a half-drawn group is never read."""
    cache.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=cache.parent) as work:
        crew = {}
        for g in folders:
            (Path(work)/g).mkdir()
            job = dict(group=g, inputs=wanted(robot.dims["config"], g), files=sources(g, with_rods(robot)), made_from=texts[g], folder=str(Path(work)/g))
            crew[g] = subprocess.Popen([sys.executable, str(HERE/"draw.py")], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True, encoding="utf-8")
            crew[g].stdin.write(json.dumps(job))
            crew[g].stdin.close()
            crew[g].stdin = None
        wrong = {g: p.communicate()[1] for g, p in crew.items()}
        trouble = [f"Could not draw the {g}: {(wrong[g].strip().splitlines() or ['no reason given'])[-1]}" for g, p in crew.items() if p.returncode]
        for g, p in crew.items():
            if not p.returncode and made_from(robot, g) != texts[g]:
                trouble.append(f"A file changed while the {g} was drawn. Run this again")
            elif not p.returncode:
                settle(Path(work)/g, folders[g], texts[g])
        if trouble:
            raise ValueError(". ".join(trouble))
    tidy_up(cache)


def settle(new, folder, text):
    """Move a finished drawing to its place. A sound one that another process put there first stays, a damaged one goes."""
    for _ in range(5):
        try:
            new.rename(folder)
            return
        except OSError:
            if sound(folder, text):
                return
            throw_out(folder)
    raise OSError(f"Could not save a drawing as {folder}")


def throw_out(folder):
    """Move first and delete then, so that nobody finds half a drawing under its name."""
    try:
        with tempfile.TemporaryDirectory(dir=folder.parent.parent, ignore_cleanup_errors=True) as bin_:
            folder.rename(Path(bin_)/folder.name)
    except OSError:
        pass                                                    # another process was quicker


def tidy_up(cache):
    """Throw out the drawings that nobody used for longest. One that was used a moment ago may still be read by another process."""
    dates = {}
    for f in cache.iterdir():
        try:
            dates[f] = f.stat().st_mtime
        except OSError:
            pass
    for f in sorted(dates, key=dates.get, reverse=True)[KEEP:]:
        if time.time()-dates[f] > RECENT_S:
            throw_out(f)


def density(part):
    return SPEC["print"][part.material]["density"]


def boards(robot):
    """What the body has to carry besides servos, by the names the parts have here."""
    c, without = robot.dims["config"], left_out(robot.dims["config"])
    out = ["battery"]*(bool(c["battery_g"]) and "battery" not in without)
    out += ["controller", "motion sensor", "regulator", "servo bus board"]*("electronics" not in without)
    out += ["left eye screen", "right eye screen"]*(c["eyes"] == "screens" and "eyes" not in without)
    return sorted(out)


# --- collision shapes --------------------------------------------------------

# Convex outlines around slices of a link, from one height to another in mm. Thin slices where arms pass close by.
# The upper arm starts at its joint: the round end above it always touches its neighbour closely and is left to fitting.py.
END = np.inf                                                    # the outermost slices have no end, however far a part reaches
SLICES = {"head": [("head", 12, END), ("head chin", 1.6, 12), ("head neck", -END, 1.6)],
          "torso": [("torso", -14, END), ("torso waist", -26, -14), ("torso belly", -37, -26), ("torso hips", -END, -37)],
          "upper": [("upper arm", -25.8, 0), ("upper arm band", -36, -25.8), ("elbow drive", -END, -36)],
          "forearm": [("elbow bolt", -5, END), ("forearm", -41, -5), ("hand", -END, -41)],
          "hip": [("hip fork", -12.6, END), ("hip drive", -END, -12.6)], "thigh": [("thigh", -END, END)], "shin": [("shin", -END, END)], "ankle": [("ankle", -12, END), ("ankle rim", -14, -12), ("ankle front", -15.6, -14), ("ankle horn", -END, -15.6)],
          "foot": [("shoe", -END, -3), ("toe shoe", -3, END)]}
GEARED = {"upper": [("upper arm", -17, 0), ("upper arm band", -43, -17), ("elbow drive", -END, -43)], "forearm": [("elbow bolt", -6, END), ("forearm", -END, -6)], "hand": [("hand", -END, 1)]}      # the same for a geared arm, whose hand is a link of its own. What turns inside it needs no outline
RODDED = {"hip": [("hip yoke", -END, END)], "thigh": [("thigh", -END, END)], "shin": [("shin", -END, END)], "ankle": [("ankle", -END, END)]}      # and for legs with rods. Cranks and rods belong to the link with their servo, in every pose they take
HALVES = 55., 55.                                               # upper arm and forearm in mm that these borders fit. The lowest one of each moves with the elbow and the hand
APART = {"ears": "head", "bow": "head bow"}                      # modules of the head that stick out get outlines of their own
UNDER = {"face": "head jaw", "hair front": "head lock", "hair back": "head hem"}     # so do the lowest bits of these parts, because raised shoulders pass between them
FLUSH = .3                                                      # an added part on a foot that ends this close above the sole counts as level with it: no contact of its own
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

    Neighbours along one limb are left to fitting.py, which compares the real parts. So is the hardware inside the shoulder joints, but not what somebody added there.
    An added part is kept from everything that at least two joints separate from it. The outlines are rounder than the parts, so where two of them
    share space at rest already, that pair is left to fitting.py as well.
    """
    ground, arm_mm, found, mine = robot.dims["sole_z"]+FLOOR, robot.dims["arm"], {}, {}
    turning = {j.child: j for j in robot.joints}
    slices = {**SLICES, **RODDED} if with_rods(robot) else SLICES
    ours = {*APART.values(), *UNDER.values(), "head left lock", "head right lock", *(f"{side} {digit}" for side, _ in SIDES for digit in digits.DIGITS), *(own+n for k, rows in slices.items() for own in ("", "right ", "left ") for n, _, _ in rows)}
    for part in swept(robot, outlines(robot)):
        if part["kind"] in ("cosmetic", "provisional") or part["link"].endswith("_carrier") and part["module"] != "added":
            continue
        side, _, piece = part["link"].rpartition("_")
        own = f"{side} " if side else ""
        slim = side in robot.dims["reach"]                      # a geared arm
        if slim and piece in geared.INSIDE and part["module"] != "added":
            continue
        palm = robot.dims["palms"][side][0] if side in robot.dims["palms"] else None
        if piece in digits.LINKS:                               # belongs to the outline of its digit, in every pose that this can take, or to that of the palm
            word = next((d for d, links in digits.DIGITS.items() if piece in links), "hand")
            for pose in digits.everywhere(word):
                q, link = part["mesh"][0], part["link"]
                while link != palm:
                    j = turning[link]
                    q, link = q@rb.rotation(j.axis, pose.get(j.name.removeprefix(own.strip()+"_"), j.hold)).T+np.array(j.at, float), j.parent
                found.setdefault((link, own+word), []).append(q)
            continue
        if part["module"] == "added":
            region = {"head": "head", "torso": "torso"}.get(piece) or own+("arm" if piece in ("carrier", "upper", "forearm", "hand", *geared.INSIDE) else "shoe" if piece == "foot" else "leg")
            name = f"{region} {part['name']}"
            name += " (added)"*(name in ours)
            rows, mine[name] = [(name, -END, END)], part["mesh"][0][:, 2].min()
        elif part["module"] in APART:
            rows = [(f"{APART[part['module']]} {part['name']}" if part["module"] == "ears" else APART[part["module"]], -END, END)]
        else:
            down = {"upper": arm_mm[0]-HALVES[0], "forearm": arm_mm[1]-HALVES[1]}.get(piece, 0.)*(not slim)
            rows = [(own+n, *(h-down*(h < -30) for h in (lo, hi))) for n, lo, hi in ({**slices, **GEARED} if slim else slices)[piece]]
        for name, lo, hi in rows:
            lo = max(lo, ground) if piece == "foot" and name not in mine else lo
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
    arm = lambda n: where[n].endswith(("_carrier", "_upper", "_forearm", "_hand", *(f"_{n}" for n in geared.INSIDE)))
    leg = lambda n: "_" in where[n] and not arm(n)
    of = lambda n, side: where[n].startswith(side)
    pairs = [("floor", n) for n in where if not where[n].endswith("_foot")]
    pairs += [(a, b) for a in where for b in where if leg(a) and leg(b) and of(a, "right") and of(b, "left")]
    pairs += [(a, b) for a in where for b in where if arm(a) and not arm(b) and not (where[a].endswith("_carrier") and where[b] == "torso")]     # those two are neighbours
    pairs += [(a, b) for a in where for b in where if arm(a) and arm(b) and of(a, "right") and of(b, "left")]
    pairs += [("floor", n) for n, low in mine.items() if where[n].endswith("_foot") and not -.05 <= low-robot.dims["sole_z"] <= FLUSH]
    known = {frozenset(p) for p in pairs}
    more = {frozenset((a, b)): (a, b) for a in mine for b in where if joints_between(robot, where[a], where[b]) > 1}
    more = [p for k, p in more.items() if k not in known]
    if more:
        shape, at_rest = {n: gaps.Shape(*s) for _, n, _, s, _ in out}, rb.frames(robot, rb.rest(robot))
        spot = lambda n: tuple(x[None] for x in at_rest[where[n]])
        pairs += [(a, b) for a, b in more if gaps.measure(shape[a], shape[b], *spot(a), *spot(b))[0] > 0]
    return out, pairs


def swept(robot, parts, looks=5):
    """The same parts, with every crank and rod where it is in several poses of its joint, on the link that carries its servo."""
    f = {}
    for n in dict.fromkeys(robot.hung.values()):
        for q in np.linspace(*robot.joint(n).limits, looks):
            at = rb.frames(robot, {n: q})
            R, p = at[robot.dims["rods"][n]["host"]]
            for link in (f"{n}_crank", f"{n}_rod"):
                f.setdefault(link, []).append((R.T@at[link][0], R.T@(at[link][1]-p)))
    for part in parts:
        v, faces = part["mesh"]
        for turn, at in f.get(part["link"], [(None, None)]):
            yield part if turn is None else dict(part, link=robot.host(part["link"]), mesh=(v@turn.T+at, faces))


def hands_at(robot, turn):
    """The same body with every moving hand bolted on in another pose: turn is the angle of its spool in deg."""
    now = digits.angles(turn)
    out = copy.copy(robot)
    out.joints = [replace(j, hold=now[j.name.partition("_")[2]]) if j.child.rpartition("_")[2] in digits.LINKS else j for j in robot.joints]
    return out


def free_hands(robot):
    """The same body with fingers that turn, for whatever follows them through a gesture. Every piece of a finger has an outline of its own here instead of one around all the digit can do, and is kept from the same things."""
    mine = {j.child for j in robot.joints if j.child.rpartition("_")[2] in digits.LINKS}
    if not mine:
        return robot
    out = copy.copy(robot)
    out.joints = [replace(j, fixed=False) if j.child in mine else j for j in robot.joints]
    held, rows = {f"{side} {digit}": [f"{side} {link}" for link in links] for side, _ in SIDES for digit, links in digits.DIGITS.items() if f"{side}_{links[0]}" in mine}, {}
    for part in outlines(robot):
        if part["link"] in mine and part["kind"] == "designed" and not part["link"].endswith(digits.INSIDE):
            rows.setdefault(part["link"], []).append(part["mesh"][0])
    out.shapes = [s for s in robot.shapes if s[1] not in held]+[(link, link.replace("_", " "), "hull", hull(np.concatenate(q), FACES[""]), (0., 0., 0.)) for link, q in rows.items()]
    shaped = {name for _, name, *_ in out.shapes}
    now = lambda name: [n for n in held[name] if n in shaped] if name in held else [name]          # what a digit must not touch, none of its pieces may
    out.clear_of = [(a, b) for p in robot.clear_of for a in now(p[0]) for b in now(p[1])]
    return out


def joints_between(robot, a, b):
    """How many joints turn between two links."""
    up = {j.child: j for j in robot.joints}

    def chain(link):
        out = set()
        while link in up:
            out |= {up[link].name}-{up[link].name if up[link].fixed else ""}
            link = up[link].parent
        return out
    return len(chain(a) ^ chain(b))


def outlines(robot):
    """Names and meshes of all parts, without the solids behind them."""
    return [dict(row, mesh=mesh) for _, _, row, mesh in saved(robot)]+[dict({k: getattr(s, k) for k in FIELDS}, mesh=kit.mesh(s.shape)) for s in extras.draw(robot)]

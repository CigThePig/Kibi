"""Pack solids and saved simulation states into one HTML file. The page draws saved numbers and computes no motion of its own.

    python replay.py RUN_FOLDER OUT.html      RUN_FOLDER holds record.json and traces/ of a 25 cm run

engine/workbench.py makes the same page for proposed bodies.
"""
import json
import math
from pathlib import Path
import sys
import warnings

import numpy as np
from scipy.spatial.transform import Rotation

import build_order
import cad
import plant as pl
import robot as rb
import rods
import score
import trials
from upper import judge
import view                     # engine/shoulder: triangles, pack and shared meshes

HERE = Path(__file__).resolve().parent
EVERY = 2                       # of the saved 100 Hz samples
MOMENTS = (.25, .4, .7)         # where in each run the page is compared with the trace
MISSING = -32768
SHELLS = view.SHELLS
SMALL = 1.5                     # mm3: anything thinner than an outline is drawn without one
TRIALS = {                      # what the page offers, in order: trace name -> title
    "required-hello-20-g": "Full greeting, 20 g in hand", "required-hello-0-g": "Full greeting, empty hand", "required-shift": "Shift weight to each foot", "required-bend": "Bend 10 mm and return",
    "required-stand-leaning-forward": "Placed leaning 2° forward", "required-wave-20-g": "PR 2 wave, 20 g", "required-greeting-20-g": "PR 2 wave and head turn, 20 g", "required-reach-20-g": "Reach forward, 20 g",
    "required-push-20-mn-s-toward-90-deg": "Light push forward", "required-push-20-mn-s-toward-0-deg": "Light push sideways", "adverse-worn": "Greeting with worn gears", "adverse-slow-link": "Greeting with a slow control link",
    "adverse-zeroed-badly": "Greeting with 1.5° zero errors", "adverse-worst-forward": "Greeting, everything against it, forward", "adverse-worst-sideways": "Greeting, everything against it, sideways", "adverse-worst-lively": "Greeting, light, slippery and springy"}
NAMES = {
    "fall_tilt_deg": ("Largest tilt", "°"), "stray_contact": ("Unwanted contacts", ""), "tilt_error_deg": ("Torso off its request", "°"), "rest_tilt_deg": ("Tilt at rest", "°"), "rest_speed_mm_s": ("Movement at rest", " mm/s"), "settle_s": ("Settling time", " s"),
    "slip_mm": ("Foot slip", " mm"), "saturated_share": ("Time at full motor drive", "%"), "rated_torque": ("Motor torque, share of rated", "%"), "supply_a": ("Peak supply current", " A"), "share_reached": ("Load on the favoured foot", "%"),
    "hello_share_reached": ("Load on the favoured foot", "%"), "share_home": ("Uneven load at the end", "%"), "depth_reached": ("Depth reached", "%"), "depth_home_mm": ("Height lost at the end", " mm"), "raise_shortfall_deg": ("Arm short of its peak", "°"),
    "joint_rms_error_deg": ("Arm and head tracking", "°"), "joint_settle_s": ("Arm settling time", " s"), "head_gap_mm": ("Arm to head gap", " mm"), "wave_stroke_deg": ("Smallest wave stroke", "°"), "head_turn_deg": ("Head turn reached", "°"),
    "body_gap_mm": ("Arm to body gap", " mm"), "cup_error_mm": ("Hands off the path of the cup", " mm"), "within_reach": ("Hands reach the cup", "")}
TITLES = {"hello": "Greeting", "offer": "Offer a cup", "shift": "Shift weight to each foot", "bend": "Dip and come back up", "stand": "Stand"}


def limit_of(name, exp):
    g = exp["gates"]
    if name == "supply_a" and not isinstance(g.get(name), dict):       # the 25 cm study describes this one in words
        return rb.read("components")["parts"]["regulator"]["amps"]
    if name == "rated_torque":
        return 1.
    if name == "depth_reached":
        return g["depth_reached_mm"]["value"]/10
    return g[name]["value"]


def shown(value, unit):
    if value is None:
        return "missing"
    if isinstance(value, str):
        return value
    if unit == "%":
        return f"{100*value:.0f}%"
    return f"{value:.0f}" if unit == "" else f"{value:.2f}{unit}" if abs(value) < 10 else f"{value:.1f}{unit}"


def gates(row, exp):
    import score
    out = []
    for name, state in row["states"].items():
        if name == "complete":
            continue
        label, unit = NAMES[name]
        out.append(dict(name=label, value=shown(row["metrics"].get(name), unit), limit=("≥ " if name in score.LEAST else "≤ ")+shown(limit_of(name, exp), unit), status=state))
    return out


def columns(block):
    return np.diff(block, axis=0, prepend=np.zeros((1, block.shape[1]), np.int16)).T.astype(np.int16)


def layout(robot):
    """Joints in drawing order, with the sideways play of a linked foot as a turn of its own."""
    out = []
    for j in robot.joints:
        out.append(dict(name=j.name, parent=j.parent, child=j.child, at=[float(v) for v in j.at], axis=list(j.axis), upper=j.name in robot.channels, **(dict(hold=float(j.hold)) if j.fixed and j.hold else {})))
        if j.play:
            out.append(dict(name=f"{j.child} roll play", parent=j.child, child=j.child, at=[0, 0, 0], axis=[0, 1, 0], play=True))
    for name in dict.fromkeys(robot.hung.values()):             # a crank and a rod turn with their joint by a rule of their own, which linkage() works out
        row = robot.dims["rods"][name]
        (crank, centre), (_, tip) = rods.hung(row, rods.Rod(row), [0.]*len(row["chain"]))
        for piece, parent, at in (("crank", row["host"], centre), ("rod", f"{name}_crank", crank.T@(tip-centre))):
            for k, axis in enumerate(TURNS[piece]):
                out.append(dict(name=f"{name} {piece} {k}", parent=parent if k == 0 else f"{name}_{piece}", child=f"{name}_{piece}", at=[float(v) for v in at] if k == 0 else [0, 0, 0],
                                axis=np.eye(3)["XYZ".index(axis)].tolist(), rod=[name, piece, k]))
    return out


TURNS = dict(crank="XYZZ", rod="XYZXYZ")        # the first three bring a piece to where it is with its joint at 0, the others move it


def linkage(robot, angles):
    """{joint: {piece: its turns in deg, a row for every sample}} for the cranks and rods, from the joint angles in deg, {joint: values}."""
    out = {}
    for name in dict.fromkeys(robot.hung.values()):
        row = robot.dims["rods"][name]
        solved = rods.Rod(row)
        def pieces(q):
            (crank, _), (rod, _) = rods.hung(row, solved, q)
            return dict(crank=crank, rod=crank.T@rod)
        q = np.radians(np.stack([np.asarray(angles[c[0]], float) for c in row["chain"]], 1))
        base, now, out[name] = pieces([0.]*len(row["chain"])), [pieces(v) for v in q], {}
        for k, still in base.items():
            with warnings.catch_warnings():             # where X and Z turn about one line, any split between the two will do
                warnings.simplefilter("ignore")
                first = Rotation.from_matrix(still).as_euler("XYZ")
            moved = Rotation.from_matrix([still.T@v[k] for v in now]).as_euler("XYZ")
            moved = moved[:, 2:] if k == "crank" else moved
            out[name][k] = np.degrees(np.c_[np.tile(first, (len(q), 1)), np.unwrap(moved, axis=0)])
    return out


def genuine(path, row, build):
    """A page may only show the trace its verdict was read from."""
    import kibi
    if kibi.digest(path) != row["trace_sha256"]:
        raise ValueError(f"{path.name} is not the trace that was scored")
    with np.load(path) as z:
        job = json.loads(str(z["meta"]))["job"]
    if job["build"] != build or job["label"] != row["label"]:
        raise ValueError(f"{path.name} belongs to {job['build']} {job['label']}, not to {build} {row['label']}")


def pack_run(robot, joints, path, table=None):
    """One trace as whole numbers, plus what the page needs to read it."""
    with np.load(path) as z:
        t = {k: z[k] for k in z.files}
    meta = json.loads(str(t["meta"]))
    if meta["ended"] != "complete" or not np.isfinite(t["qpos"]).all():
        raise ValueError(f"{path.name} is not a complete trace")
    k = slice(None, None, EVERY)
    n = len(t["time"][k])
    up = np.array(meta["down"])
    body = t["up"][k]/np.linalg.norm(t["up"][k], axis=1, keepdims=True)
    tilt = np.degrees(np.arccos(np.clip(body@up, -1, 1)))
    if robot.legs == "linked":
        import mass
        job = meta["job"]
        move = trials.motion(robot, table or mass.table(robot), job["trial"], job.get("variant"), None, job.get("stretch", 1.))
        lean = np.interp(t["time"][k], move.time, move.sway)
    else:
        lean = np.zeros(n)
    fields, blocks, at = {}, [], 0
    def put(name, values, scale):
        nonlocal at
        v = np.asarray(values, float).reshape(n, -1)
        whole = np.where(np.isfinite(v), np.round(np.clip(v*scale, -32767, 32767)), MISSING).astype(np.int16)
        fields[name] = [at, scale]
        blocks.append(whole)
        at += whole.shape[1]
    q = t["qpos"][k]
    base = np.c_[q[:, :3]*1e3*50, q[:, 3:7]*30000]
    put("base", base/50, 50)
    angle = {j["name"]: np.degrees(q[:, meta["joints"][j["name"]]]) if j["name"] in meta["joints"] else np.full(n, j.get("hold", 0.)) for j in joints if "rod" not in j}
    moved = linkage(robot, angle)
    put("joints", np.stack([moved[j["rod"][0]][j["rod"][1]][:, j["rod"][2]] if "rod" in j else angle[j["name"]] for j in joints], 1), 100)         # a fixed joint has no column, and its angle stands in the drawing
    put("asked", t["requested"][k], 100)
    put("torque", t["torque"][k]*1e3, 10)
    put("load", t["load"][k], 1000)
    put("cop", t["cop"][k].reshape(n, 4), 50)
    put("com", t["com"][k], 50)
    put("tilt", tilt, 100)
    put("lean", lean, 100)
    put("amps", t["amps"][k], 1000)
    return meta, fields, np.concatenate(blocks, 1), up, tilt, t["time"][k]


def story(meta, row, tilt, time, exp=None):
    """Plain sentences for the moments worth noticing."""
    out = [dict(t=float(s), text=f"{pair.replace('_', ' ').capitalize()} touched at {float(s):.2f} s") for pair, s in meta["strays"].items()]
    if (tilt > 30).any():
        t = float(time[np.flatnonzero(tilt > 30)[0]])
        out.append(dict(t=t, text=f"Kibi falls. The torso passed 30° at {t:.2f} s"))
    hello = row["trial"] == "hello"
    told = (exp or {}).get("trials", {}).get(row["trial"], {}).get("events")
    if told:
        out += [dict(t=t, text=text) for t, text in told]
    elif hello:
        s = row.get("stretch") or 1.
        out += [dict(t=round(a*s, 2), text=b) for a, b in ((0, "Standing and settling"), (.6, "Shifting weight to the left foot"), (1.2, "Turning the head to someone"), (1.6, "Dipping"), (2.2, "Raising the arm"), (2.95, "Waving"), (5.2, "Lowering the arm"), (6.4, "Coming back to centre"), (8.6, "Settling"))]
    push = row.get("push")
    if push:
        out.append(dict(t=push["at_s"], text=f"A push of {push['impulse_mNs']} mN·s toward {push['direction_deg']}°"))
    return sorted(out, key=lambda e: e["t"])


def mirror_image(a, b):
    """Whether b is the mirror image of a: as large, in the mirrored place, reaching as far to all sides, and with its volume spread the same way."""
    def told(shape, s):
        volume, centre, spread = cad.sd.properties(shape)
        box = shape.BoundingBox()
        ends = np.sort(np.array([[box.xmin, box.ymin, box.zmin], [box.xmax, box.ymax, box.zmax]])*s, axis=0)
        return np.r_[np.cbrt(volume), centre*s, ends.ravel(), (spread*np.outer(s, s)/volume/np.ptp(ends, axis=0).max()).ravel()]
    return np.abs(told(a, np.array([-1, 1, 1]))-told(b, np.ones(3))).max() < .05


def parts_of(robot, meshes):
    """Every solid once. A left part that mirrors a right one reuses its mesh."""
    rows = cad.everything(robot)
    known = {}
    out = []
    for r in rows:
        twin = known.get(r.name.replace("left ", "right ", 1)) if r.name.startswith("left ") and r.link.startswith("left_") else None
        if twin and mirror_image(twin[1], r.shape):
            index, flip = twin[0], -1
        else:
            index, flip = meshes.add(r.shape), 1
            known[r.name] = index, r.shape
        blocks = robot.shapes is not None
        shell = any(s in r.name for s in (SHELLS+("torso shell",) if blocks else SHELLS)) and r.group == "upper" and (blocks or r.kind != "provisional")
        b = r.shape.BoundingBox()
        big = min(b.xlen, b.ylen, b.zlen) > SMALL and not any(w in r.name for w in ("screw", "bolts", "bearing", " pin"))
        out.append(dict(name=r.name, link=r.link, out=(0., 0., 0.) if blocks else build_order.apart(robot, r), mesh=index, flip=flip, kind=r.kind, colour=r.colour, shell=shell, big=bool(big or "shell" in r.name), mass_g=round(r.mass, 2), note=r.note))
    return out


LABELS = {"L2": ["waist servo", "squat servo", "thighs", "right outer knee plate", "right upper rod", "right lower rod", "right shin", "right foot", "battery", "waist yoke"],
          "L10": ["right hip roll servo", "right hip pitch servo", "right knee servo", "right ankle pitch servo", "right ankle roll servo", "pelvis", "battery"]}


def drawing(robot, meshes):
    """What the page needs to draw one robot, whoever designed it."""
    d = robot.dims
    sole = {s: [[sg*x, y, d["sole_z"]] for x, y in pl.rounded(d["foot"]["x"], d["foot"]["y"], d["foot"].get("corner", 6.))] for s, sg in rb.SIDES}
    sole["centre"] = [sum(d["foot"]["x"])/2, sum(d["foot"]["y"])/2, d["sole_z"]]
    link, tip = robot.tip
    parts = parts_of(robot, meshes)
    labels = LABELS[robot.lower] if robot.shapes is None else [p["name"] for p in parts if p["colour"] in ("servo", "battery") and not p["name"].startswith("left ")]
    return dict(joints=layout(robot), driven=[j.name for j in robot.driven], rated=[rb.actuator(robot.upper_spec, j.servo)["rated"] for j in robot.driven], parts=parts, sole=sole, labels=labels, tip=[link, [float(v) for v in tip]],
                tall=robot.dims["config"]["height_mm"] if robot.shapes is not None else 250, lift=build_order.LIFT[robot.lower] if robot.shapes is None else 0)


def design_row(robot, meshes, c):
    need = c["required"]
    good = sum(r["status"] == "pass" for r in need)
    return dict(drawing(robot, meshes), title=c["label"], short=c["label"].split(",")[0] if robot.id.count("+") == 0 else c["label"].split(", ")[1], status=c["feasible"], status_note=f"{good} of {len(need)} required trials pass, and {round(c['robust_share']*len(c['adverse']))} of {len(c['adverse'])} hard cases.")


def say(value, form, scale=1.):
    """A number in words, or a plain statement that there is none."""
    return "no evidence" if value is None else form.format(value*scale)


def pushed(push, key, above="over {}", unit=""):
    """A push limit in mN.s. None means that no tested push reached it. Zero means that even the smallest was too much."""
    v = push[key]
    if v == "missing":
        return "no evidence"
    return (above.format(push["tested"][-1]) if v is None else f"under {push['tested'][0]}" if v == 0 else str(v))+unit


def comparison(record, late, ids):
    """One row per question a reader asks."""
    cs = [record["candidates"][i] for i in ids]
    rows = [("Motors below the waist", [c["dof"]["lower"] for c in cs]), ("Whole robot", [f"{c['mass_g']:.0f} g" for c in cs]), ("Foot, length × width", [f"{c['dims']['foot_mm'][0]:.0f} × {c['dims']['foot_mm'][1]:.0f} mm" for c in cs]),
            ("Centre of mass above the floor", [f"{c['dims']['com_height_mm']:.0f} mm" for c in cs]), ("Lower body, parts", [f"CA${c['cost']['lower'][1]:.0f}" for c in cs]),
            ("Complete robot with shipping and tax", [f"CA${c['cost']['landed'][0]:.0f} to {c['cost']['landed'][2]:.0f}" for c in cs]),
            ("Required trials passed", [f"{sum(r['status'] == 'pass' for r in c['required'])} of {len(c['required'])}" for c in cs]), ("Hard cases passed", [f"{round(c['robust_share']*len(c['adverse']))} of {len(c['adverse'])}" for c in cs])]
    if late:
        rows.append(("Fresh challenge cases passed", [f"{late['candidates'][i]['passed']} of {late['candidates'][i]['total']}" for i in ids]))
        rows.append(("Fresh cases still standing", [f"{late['candidates'][i]['stood']} of {late['candidates'][i]['total']}" for i in ids]))
    if all("push" in c for c in cs):
        push = lambda c, k: pushed(c["push"], k, "none up to {}", " mN·s")
        rows.append(("First push that knocks it over", [push(c, "first_fall_active") for c in cs]))
        rows.append(("Quiet again within 1 s after pushes up to", [push(c, "smallest_active") for c in cs]))
    hello = [next(r for r in c["required"] if r["label"] == "hello, 20 g")["metrics"] for c in cs]
    rows += [("Hand wobble during the wave", [say(c["hand_wobble_mm"], "{:.1f} mm") for c in cs]), ("Electrical power of the servos, greeting", [say(m.get("electric_j"), "{:.2f} W", 1/11) for m in hello]), ("Hardest worked lower motor, bending 10 mm", [say(next(r for r in c["required"] if r["label"] == "bend")["metrics"].get("rated_torque"), "{:.0f}% of rated", 100) for c in cs]),
             ("Lifts a foot", ["no" if c["build"]["lower"] == "L2" else "not tried" for c in cs])]
    return dict(ids=ids, rows=[[n, *v] for n, v in rows])


def run_row(robot, joints, folder, cid, key, title, r, exp, table=None):
    meta, fields, block, up, tilt, time = pack_run(robot, joints, folder/r["trace"], table)
    return dict(design=cid, key=key, title=title, status=verdict(r, key), note=why(r), step_s=.01*EVERY, samples=len(block), map=fields, data=view.pack(columns(block)), up=up.tolist(), push=r.get("push"), weight=meta["weight_n"],
                events=story(meta, r, tilt, time, exp), gates=gates(r, exp), trace=r["trace"], seed=r.get("seed", 0))


def proposed(record, folder, out):
    """The page for the bodies of a workbench record. Every trial that was simulated and kept is on it."""
    import bench
    folder, out = Path(folder), Path(out)
    meshes, designs, runs = view.Meshes(), {}, []
    for cid, c in record["bodies"].items():
        if "required" not in c:
            continue
        robot, table = bench.ready(c["build"])
        c_ = c["config"]
        need, hard = c["required"], c.get("cases", [])
        note = f"{sum(r['status'] == 'pass' for r in need)} of {len(need)} required trials pass"+(f", and {sum(r['status'] == 'pass' for r in hard)} of {len(hard)} hard cases." if hard else ". The hard cases were not run.")
        designs[cid] = dict(drawing(robot, meshes), title=f"{c_['height_mm']:g} mm, legs: {c_['legs']}", short=f"{c['mass_g']:.0f} g, {len(robot.driven)} servos", status=c["simulated"], status_note=note)
        for group in ("required", "cases", "edge"):
            for r in c.get(group, []):
                if not r.get("trace"):
                    continue
                genuine(folder/r["trace"], r, c["build"])
                title = titled(r, group)
                runs.append(run_row(robot, designs[cid]["joints"], folder, cid, Path(r["trace"]).stem, title, r, robot.exp, table))
    first = next(iter(designs))
    keys = [r["key"] for r in runs if r["design"] == first]
    start = next((k for k in ("required-offer", "required-hello-20-g") if k in keys), keys[0])
    info = dict(revision=record["revision"], banner="Bodies made of plain blocks. Passing here does not mean that real parts fit or that it works." if not all(record["bodies"][k]["config"].get("body") == "drawn" for k in designs) else "Drawn parts in a simulation. Nothing has been printed or built yet.", first=dict(design=first, trial=start), first_s=3.1, compare=record["compare"], answer=record["answer"])
    return save(designs, runs, meshes, info, out, record, folder)


def titled(row, group):
    if group == "cases":
        return f"{TITLES.get(row['trial'], row['trial'])}: {row['case']}"
    push = row.get("push")
    if push:
        return f"Push of {push['impulse_mNs']} mN·s toward {push['direction_deg']}°"
    first, _, rest = row["label"].partition(", ")
    return TITLES.get(first, first)+(f", {rest}" if rest else "")


def write(folder, out, ids=None, late=None, extra=()):
    folder, out = Path(folder), Path(out)
    record = json.loads((folder/("record.json" if (folder/"record.json").exists() else "quick.json")).read_text(encoding="utf-8"))
    if late is None and (folder/"challenge.json").exists():
        late = json.loads((folder/"challenge.json").read_text(encoding="utf-8"))
    exp = trials.experiment()
    ids = ids or list(record["candidates"])
    meshes, designs, runs = view.Meshes(), {}, []
    for cid in ids:
        c = record["candidates"][cid]
        robot = rb.build(**c["build"])
        designs[cid] = design_row(robot, meshes, c)
        rows = {Path(r["trace"]).stem: r for g in ("required", "adverse", "edge") for r in c.get(g, []) if r.get("trace")}
        rows.update({Path(r["trace"]).stem: r for r in c.get("reach", {}).get("rows", []) if r.get("trace")})
        wanted = dict(TRIALS)
        first = c.get("reach", {}).get("first")
        if first:
            wanted[f"reach-reach-with-{first['load_g']}-g"] = f"Reach with {first['load_g']} g: {first['limit']}"
        for r in c.get("edge", []):
            wanted[Path(r["trace"]).stem] = f"Push of {r['push']['impulse_mNs']} mN·s toward {r['push']['direction_deg']}°, "+("stays up" if r["states"]["fall_tilt_deg"] == "pass" else "falls")
        for key, title in wanted.items():
            if key not in rows:
                continue
            r = rows[key]
            genuine(folder/r["trace"], r, c["build"])
            runs.append(run_row(robot, designs[cid]["joints"], folder, cid, key, title, r, exp))
    best = opening(record, ids)
    info = dict(revision=record["revision"], banner="Quick run. Three hard cases per design, no fit check and no ranking." if record["mode"] == "quick" else "", first=dict(design=best, trial="required-hello-20-g"), first_s=3.1, compare=comparison(record, late, ids), answer=answer(record))
    return save(designs, runs, meshes, info, out, record, folder)


def save(designs, runs, meshes, info, out, record, folder):
    data = dict(info=info, designs=designs, meshes=meshes.rows, vertices=view.pack(np.concatenate(meshes.vertices)), indices=view.pack(np.concatenate(meshes.indices)), colours=cad.sd.COLOURS, base_scale=1/600., runs=runs)
    text = (HERE/"replay.html").read_text(encoding="utf-8")
    if text.count("/*DATA*/null") != 1:
        raise ValueError("The template needs exactly one place for the data")
    body = json.dumps(judge.plain(data), separators=(",", ":"), ensure_ascii=False).replace("</", "<\\/")
    out.write_text(text.replace("/*DATA*/null", body), encoding="utf-8")
    checks = [dict(design=r["design"], trial=r["key"], status=r["status"], moment=m, **checkpoint(record, folder, r, at)) for r in runs for m, at in enumerate(MOMENTS)]
    return dict(bytes=out.stat().st_size, runs=len(runs), checks=checks)


def verdict(row, key):
    """The word shown beside a run.

    A push outside the required list only asks whether Kibi recovers. The rising load in the hand skips the slow measurement
    of the gap at the head, so that ramp is judged on everything that was measured.
    """
    if row["trial"] == "push" and not key.startswith("required"):
        return "pass" if row["recovered"] else "fail"
    if key.startswith("reach-"):
        return score.overall([s for k, s in row["states"].items() if k != "head_gap_mm"])
    return row["status"]


def checkpoint(record, folder, run, at):
    """Where the hand and foot really are at one instant, worked out here so the page can be compared with it."""
    import bench
    robot = bench.ready((record.get("candidates") or record["bodies"])[run["design"]]["build"])[0]
    with np.load(Path(folder)/run["trace"]) as z:
        k = int(len(z["time"])*at)//EVERY*EVERY
        q, meta = z["qpos"][k].astype(float), json.loads(str(z["meta"]))
        load = z["load"][k].tolist()
    angles = {j.name: math.degrees(q[meta["joints"][j.name]]) if j.name in meta["joints"] else 0. for j in robot.joints}
    f = rb.frames(robot, angles, (score.matrix(q[3:7]), q[:3]*1e3))
    r, p = f[robot.tip[0]]
    up = np.array(meta["down"])
    # The page turns a leaning world upright.
    axis = np.array([up[1], -up[0], 0.])
    s = np.linalg.norm(axis)
    turn = np.eye(3) if s < 1e-6 else rb.rotation(axis/s, math.degrees(math.atan2(s, up[2])))
    hand = turn@(r@np.array(robot.tip[1])+p)
    return dict(sample=k//EVERY, time=round(k*.01, 3), load=load, right_hand=hand.tolist())


def why(row):
    """What failed, in words."""
    if row["states"].get("complete") == "missing":
        return "The simulation stopped early, so there is no evidence."
    bad = [k for k, s in row["states"].items() if s != "pass"]
    if not bad:
        return "Every limit holds."
    if row["metrics"].get("fall_at_s") is not None:
        return f"Kibi falls at {row['metrics']['fall_at_s']:.2f} s."
    never = {"settle_s": "Kibi never comes to rest", "joint_settle_s": "the arms never settle where they should"}
    say = lambda k: never[k] if k in never and row["metrics"].get(k) == "never" else f"{NAMES[k][0].lower()} {shown(row['metrics'].get(k), NAMES[k][1])}" if k in NAMES else k
    return "Outside its limit: "+", ".join(map(say, bad))+"."


def undecided(ranking):
    """What to say when no single design came first. Equal designs that pass are not the same as none that passes."""
    if ranking["tied"]:
        return f"{', '.join(ranking['tied'][:-1])} and {ranking['tied'][-1]} meet every requirement and are too close to separate."
    return "No design meets every requirement."


def opening(record, ids):
    """The design the page opens with: the recommended one if this page shows it."""
    return record["recommended"] if record.get("recommended") in ids else ids[0]


def answer(record):
    r = record.get("ranking")
    if not r:
        return "A quick run ranks nothing."
    if not r["winner"]:
        return undecided(r)
    last = r["steps"][-1]
    return f"{r['winner']} comes first in the declared order, decided by {last['measure'].replace('_', ' ')}. All numbers are simulated, and the prices mix dated listings with estimates."


if __name__ == "__main__":
    r = write(sys.argv[1], sys.argv[2], sys.argv[3].split(",") if len(sys.argv) > 3 else None)
    Path(sys.argv[2]).with_name("replay-check.json").write_text(json.dumps(judge.plain(r["checks"]), indent=1)+"\n", encoding="utf-8")
    print(r["runs"], "runs,", round(r["bytes"]/1e6, 2), "MB")

"""Files of the drawn body to take elsewhere. Every file is read back and checked.

    python engine/character/files.py character --out runs/character

    print/       one STL for each printed part, turned the way it should lie on the bed, sorted by module, with print.csv
    Kibi.step    the whole robot as named parts, to open or change in CAD
    parts.csv    every part once. shopping.csv: what to buy, with screws counted by size
    sim/         Kibi.xml for MuJoCo and Kibi.urdf for other simulators, with their meshes
"""
import argparse
from collections import Counter, OrderedDict
from concurrent.futures import ProcessPoolExecutor
import csv
import json
import math
from multiprocessing import get_context
from pathlib import Path
import re
import shutil
import sys
import time
from xml.sax.saxutils import quoteattr

import cadquery as cq
import mujoco
import numpy as np
import trimesh

import body                     # noqa: E402  puts the other folders on the path
import kit
import cad
import digits
import exports
import fitting
import mass
import plant as pl
import robot as rb
import rods
import tendons
from bay import SPEC
from extras import tidy

STEEP = math.cos(math.radians(135))+1e-3         # a face that looks further down than 45 deg needs support
TOUCHES = .05                   # mm from the bed that count as lying on it
SPOTS = 500                     # places where the thickness of a part is measured
THIN_SHARE = .02                # share of the surface that may be thinner than the limit


# --- printing ----------------------------------------------------------------

def solid_mesh(part):
    return trimesh.Trimesh(*part.mesh, process=False)


def outside(m):
    """The faces of a hollow part that look away from its middle. Support would leave marks where people look."""
    return ((m.triangles_center-m.bounds.mean(0))*m.face_normals).sum(1) > 0


def lying(m, shown=False):
    """Turn a mesh so that little hangs in the air and much lies on the bed. If its outside is shown, support there counts twice. A suggestion, the slicer has the last word."""
    n, area = m.face_normals, m.area_faces
    price = area*(1+outside(m)) if shown else area
    ways = [np.array(v, float) for v in ((0, 0, -1), (0, 0, 1), (0, -1, 0), (0, 1, 0), (-1, 0, 0), (1, 0, 0))]
    flat = Counter()
    for k, a in zip(map(tuple, np.round(n, 2)), area):
        flat[k] += a
    for k, a in flat.most_common(4):
        v = np.array(k)/np.linalg.norm(k)
        if all(v@w < .999 for w in ways):
            ways.append(v)
    best = None
    for down in ways:
        turn = trimesh.geometry.align_vectors(down, (0, 0, -1))[:3, :3]
        z = m.vertices@turn.T[:, 2]
        low = z.min()
        face = n@turn.T[:, 2]
        bed = (z[m.faces].max(1) < low+TOUCHES)
        hangs = float(area[(face < STEEP) & ~bed].sum())
        rests = float(area[bed].sum())
        height = float(z.max()-low)
        cost = float(price[(face < STEEP) & ~bed].sum())-.5*rests+4*height+(1e3 if rests < 15 else 0)
        if best is None or cost < best[0]-1e-6:
            best = cost, turn, hangs, rests
    out = m.copy()
    out.vertices = m.vertices@best[1].T
    lo, hi = out.bounds
    out.vertices -= [*(lo+hi)[:2]/2, lo[2]]
    return out, best[2]/100, best[3]/100


def thickness(m, spots=SPOTS):
    """Wall thickness in mm at places spread evenly over the surface: how far straight in the other side is. Rims, where the other side is not opposite, count as inf."""
    share = np.cumsum(m.area_faces)/m.area
    face = np.searchsorted(share, (np.arange(spots)+.5)/spots)
    a, b, c = (m.triangles[:, i] for i in range(3))
    start, way = (a[face]+b[face]+c[face])/3, -m.face_normals[face]
    e, f = b-a, c-a
    out = np.full(spots, np.inf)
    for i in range(spots):                                      # Moller and Trumbore, one ray against all faces
        h = np.cross(way[i], f)
        det = np.einsum("ij,ij->i", e, h)
        ok = np.abs(det) > 1e-12
        s = start[i]-a
        with np.errstate(all="ignore"):
            u = np.einsum("ij,ij->i", s, h)/det
            q = np.cross(s, e)
            v = q@way[i]/det
            t = np.einsum("ij,ij->i", f, q)/det
            hit = np.flatnonzero(ok & (u >= -1e-9) & (v >= -1e-9) & (u+v <= 1+1e-9) & (t > 1e-4))
        if len(hit):
            k = hit[np.argmin(t[hit])]
            if m.face_normals[k]@way[i] > .7:
                out[i] = t[k]
    return out, start


def print_one(task):
    """One STL with its checks."""
    name, module, material, colour, note, v, f, folder = task
    m = trimesh.Trimesh(v, f, process=False)
    p = SPEC["print"]
    flat, hangs, rests = lying(m, material == "shell")
    marks = float(flat.area_faces[(flat.face_normals[:, 2] < STEEP) & (flat.triangles[:, :, 2].max(1) >= TOUCHES) & outside(flat)].sum())/100
    path = Path(folder)/tidy(module)/f"{tidy(name)}.stl"
    exports.write_stl(path, flat.triangles)
    back = trimesh.load(path)                                   # joins the corners again, as a slicer does
    wall, _ = thickness(flat)
    size = flat.extents
    thin = float((wall < p["thinnest_mm"]-.02).mean())
    row = dict(file=f"{path.parent.name}/{path.name}", part=name, module=module, material=p[material]["material"], colour=colour, size_mm=[round(float(x), 1) for x in size], grams=round(m.volume*p[material]["density"]/1000, 1),
               bed_cm2=round(rests, 1), support_cm2=round(hangs, 1), marks_cm2=round(marks, 1), usual_wall_mm=round(float(np.median(wall[np.isfinite(wall)])), 1), thin_share=round(thin, 3), note=note)
    row["checks"] = dict(closed=bool(back.is_watertight and back.is_winding_consistent), one_piece=sum(b.volume > 0 for b in back.split(only_watertight=False)) == 1, same_volume=bool(abs(back.volume/m.volume-1) < .002),
                         fits_bed=bool((np.sort(size) <= np.sort(p["bed_mm"])).all()), walls=thin <= THIN_SHARE)
    row["ok"] = all(row["checks"].values())
    return row


def printed(rows):
    return [r for r in rows if r.kind == "designed"]


def prints(rows, folder, crew):
    folder = Path(folder)
    shutil.rmtree(folder, ignore_errors=True)
    todo = printed(rows)
    for m in {r.module for r in todo}:
        (folder/tidy(m)).mkdir(parents=True, exist_ok=True)
    out = list(crew.map(print_one, [(r.name, r.module, r.material or "shell", r.colour, r.note, *r.mesh, str(folder)) for r in todo], chunksize=2))
    with (folder/"print.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["file", "part", "module", "material", "colour", "grams", "size_mm", "area_on_bed_cm2", "area_that_needs_support_cm2", "of_that_on_the_outside_cm2", "usual_wall_mm", "checked", "note"])
        for r in out:
            w.writerow([r["file"], r["part"], r["module"], r["material"], r["colour"], r["grams"], " x ".join(map(str, r["size_mm"])), r["bed_cm2"], r["support_cm2"], r["marks_cm2"], r["usual_wall_mm"], "yes" if r["ok"] else "PROBLEM", r["note"]])
    return out


def step(rows, robot, path):
    """The whole robot as named parts, standing on the floor. Read back and compared part by part."""
    frames = rb.frames(robot, rb.rest(robot))
    up = cq.Location(cq.Vector(0, 0, robot.dims["heights"]["shoulder"]))
    a = cq.Assembly(name=robot.id)
    placed = {}
    for r in rows:
        q, p = frames[r.link]
        placed[r.name] = up*cq.Location(cq.Plane(tuple(map(float, p)), tuple(map(float, q[:, 0])), tuple(map(float, q[:, 2]))))
        a.add(r.shape.moved(placed[r.name]), name=r.name, color=cq.Color(*map(float, rgba(r.colour).split())))
    a.export(str(path), mode="default")
    back = cq.Assembly.importStep(str(path)).objects
    wrong, floor, crown = [], math.inf, -math.inf
    for r in rows:
        if r.name not in back:
            wrong.append(f"{r.name} is missing")
            continue
        one, two = coarse(r.shape.moved(placed[r.name]), .05, .2), coarse(back[r.name].toCompound(), .05, .2)
        if len(r.shape.Solids()) != len(back[r.name].toCompound().Solids()) or abs(two.volume/one.volume-1) > .01 or np.abs(one.bounds-two.bounds).max() > .1:
            wrong.append(f"{r.name} came back different")
        floor = min(floor, two.bounds[0][2])
        crown = max(crown, two.bounds[1][2] if r.module != "bow" else 0)
    tall = robot.dims["config"]["height_mm"]
    whole = not robot.dims["config"]["without"] and not robot.dims["config"]["add"]
    return dict(file=path.name, parts=len(rows), wrong=wrong, floor_mm=round(float(floor), 3), crown_mm=round(float(crown), 2), ok=bool(not wrong and (not whole or abs(floor) < .05 and abs(crown-tall) < .2)))


# --- lists -------------------------------------------------------------------

def shopping(rows):
    """What has to be bought, with screws counted by size."""
    out = OrderedDict()
    def more(what, count, note=""):
        out.setdefault(what, [0, note])[0] += count
    for r in rows:
        if r.kind != "supplier":
            continue
        screw = re.match(r"(?:(\d+) x )?(M[\d.]+ x \d+)(.*)", r.note)
        if r.servo:
            more(f"{r.note} servo", 1)
        elif r.name.endswith("wrist servo"):
            more(f"{r.note.split(',')[0]}, small servo for a wrist", 1, "Driven by pulses. Its horn and the screw for it come with it")
        elif r.colour == "servo":                               # of a hand: not on the bus of the others, so it is listed by itself
            more(f"{r.note.split(',')[0]}, small servo for a hand", 1, "Driven by pulses. Its horn and the screw for it come with it")
        elif screw:
            kind = "self-tapping" if "self-tapping" in screw[3] else "countersunk" if "countersunk" in screw[3] else "button head" if "button" in screw[3] else "machine screw"
            more(f"Screw {screw[2]}, {kind}", int(screw[1] or 1))
            if "thin M3 nut" in screw[3]:
                more("Washer M3", 1), more("Nut M3, thin", 1)
        elif r.module == "added":
            more(r.name, 1, r.note)
        else:
            more(r.note.split(". ")[0] if r.colour in ("gear", "metal") else r.name.replace("right ", "").replace("left ", ""), 1, r.note if r.colour not in ("gear", "metal") else "Comes with the servo" if "supplied" in r.note else "")
    return [dict(what=k, count=n, note=note) for k, (n, note) in sorted(out.items(), key=lambda v: (not v[0].endswith("servo"), v[0]))]


def lists(rows, folder):
    with (folder/"parts.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["part", "module", "link", "made", "grams", "note"])
        for r in rows:
            w.writerow([r.name, r.module, r.link, {"designed": f"printed in {SPEC['print'][r.material or 'shell']['material']}", "supplier": "bought"}.get(r.kind, r.kind), round(r.mass, 2), r.note])
    buy = shopping(rows)
    with (folder/"shopping.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["count", "what", "note"])
        w.writerows([b["count"], b["what"], b["note"]] for b in buy)
    return buy


# --- simulators --------------------------------------------------------------

def rgba(colour):
    h = cad.sd.COLOURS.get(colour, "#999999")
    return " ".join(f"{int(h[i:i+2], 16)/255:.3g}" for i in (1, 3, 5))+" 1"


def link_meshes(robot, rows, folder):
    """Two kinds of STL for every link, in metres: what it looks like, one per colour, and the convex outlines that touch things."""
    look, touch = {}, {}
    for r in rows:
        look.setdefault((r.link, r.colour), []).append(coarse(r.shape))
    out = {}
    for (link, colour), several in look.items():
        m = trimesh.util.concatenate(several)
        name = f"{link}_{colour}"
        m.apply_scale(.001)
        m.export(folder/f"{name}.stl")
        out.setdefault(link, []).append((name, colour))
    for link, name, kind, size, at in robot.shapes:
        m = trimesh.convex.convex_hull(np.asarray(size[0]))
        m.apply_scale(.001)
        file = f"touch_{tidy(name)}"
        while (folder/f"{file}.stl").exists():                  # two names can differ in a sign that no file name keeps
            file += "-2"
        m.export(folder/f"{file}.stl")
        touch.setdefault(link, []).append((file, name))
    return out, touch


def coarse(shape, tolerance=.2, angle=.6):
    return trimesh.Trimesh(*kit.triangles(shape, tolerance, angle), process=False)


def inertial(table, link):
    """Mass in kg, centre in m and inertia about the centre."""
    row = table["links"][link]
    m, p = row["mass_g"]*1e-3, np.array(row["centre_mm"])*1e-3
    i = np.array(row["inertia_kgm2"])-m*((p@p)*np.eye(3)-np.outer(p, p))
    return m, p, i


def fmt(v, k=1.):
    return " ".join(f"{float(x)*k:.6g}" for x in np.atleast_1d(v))


def soles(robot, link):
    """The eight points of a foot that carry the robot, as in the trials. Its outline ends a little higher."""
    s, f = 1 if link.startswith("right") else -1, robot.dims["foot"]
    return [(s*x, y, robot.dims["sole_z"]+.5) for x, y in pl.rounded(f["x"], f["y"], f.get("corner", 6.))]


def closed(robot, table, look, rest):
    """Cranks and rods as bodies of the simulator file: {link that carries them: lines}, where the ring closes, the motors, and the start as [(joint, numbers)].

    The servo turns its crank, the rod hangs on the ball of the crank, and its other end is tied to the ball of the lever. Nothing here follows a formula: the ring moves as the parts let it.
    """
    out, ties, motors, start = {}, [], {}, {}
    for name, row in (robot.dims.get("rods") or {}).items():
        rod, j = rods.Rod(row), robot.joint(name)
        s, q = pl.servo_model(robot, j, pl.settings()), [math.radians(rest[c[0]]) for c in row["chain"]]
        ends = sorted(float(rod([math.radians(v)])[0]) for v in j.limits)
        (R0, at), _ = rods.hung(row, rod, [0.]*len(q))          # a crank counts from where it is with the joint at 0
        (R, _), (Q, tip) = rods.hung(row, rod, q)
        tried = [math.radians(5.)]+[0.]*(len(q)-1)              # which way the crank goes when the joint goes up. The two sides differ, and so do roll and pitch
        axis, turned = R0.T@rod.axis, R0.T@rods.hung(row, rod, tried)[0][0]
        axis = axis*np.sign(float(rod(tried)[0])*(axis@[turned[2, 1]-turned[1, 2], turned[0, 2]-turned[2, 0], turned[1, 0]-turned[0, 1]]))
        lines = [f'<body name="{name}_crank" pos="{fmt(at, 1e-3)}" quat="{fmt(quaternion(R0))}">',
                 f'<joint name="{name}_servo" axis="{fmt(axis)}" range="{ends[0]:.6g} {ends[1]:.6g}" armature="{s["rotor"]:.6g}" damping="{s["slope"]:.6g}" frictionloss="{s["friction"]:.6g}"/>', *weighed(table, f"{name}_crank"), *looks(look, f"{name}_crank"),
                 f'<body name="{name}_rod" pos="{fmt(R.T@(tip-at), 1e-3)}">', f'<joint name="{name}_rod" type="ball" damping="1e-6" armature="1e-7"/>', *weighed(table, f"{name}_rod"), *looks(look, f"{name}_rod"),
                 f'<site name="{name}_rod" pos="0 0 {rod.length*1e-3:.9g}" size=".0005"/>', '</body>', '</body>']
        lever, off = (j.child, 0) if row["host"] == j.parent else (j.parent, np.array(j.at, float))         # the servo sits on one side of its joint and the lever on the other
        out.setdefault(lever, []).append(f'<site name="{name}_lever" pos="{fmt(np.array(row["ball"], float)+off, 1e-3)}" size=".0005"/>')
        out.setdefault(row["host"], []).extend(lines)
        ties.append(f'<connect name="{name}_rod" site1="{name}_rod" site2="{name}_lever" solref="0.002 1" solimp="0.999 0.9999 0.0001"/>')
        kp, most = s["electric"]*robot.upper_spec["controller"]["duty_per_rad"], s["electric"]*robot.dims["torque_limits"][name]
        turn = float(rod(q)[0])
        motors[name] = f'<position name="{name}" joint="{name}_servo" kp="{kp:.6g}" ctrlrange="{ends[0]:.6g} {ends[1]:.6g}" forcerange="{-most:.6g} {most:.6g}"/>', turn
        start.setdefault(row["host"], []).extend([turn, *quaternion(R.T@Q)])
    return out, ties, motors, start


def quaternion(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).ravel())
    return q


def weighed(table, name):
    m, p, i = inertial(table, name)
    return [f'<inertial pos="{fmt(p)}" mass="{m:.6g}" fullinertia="{i[0, 0]:.6g} {i[1, 1]:.6g} {i[2, 2]:.6g} {i[0, 1]:.6g} {i[0, 2]:.6g} {i[1, 2]:.6g}"/>']


def looks(look, name):
    return [f'<geom class="look" mesh="{n}" rgba="{rgba(c)}"/>' for n, c in look.get(name, [])]


def mjcf(robot, table, meshes):
    """A simple model to play with: position servos as strong and as quick as the real ones are said to be. The trials of this repository use a finer motor model."""
    look, touch = meshes
    table = mass.apart(robot, table)
    out = [f'<mujoco model={quoteattr(robot.id)}>', '<compiler angle="radian" meshdir="meshes" autolimits="true"/>', '<option timestep="0.001" integrator="implicitfast" cone="elliptic" impratio="10"/>',
           '<visual><headlight diffuse=".5 .5 .5" ambient=".4 .4 .4"/><global offwidth="1280" offheight="960"/></visual>',
           '<default><default class="look"><geom type="mesh" contype="0" conaffinity="0" group="2" density="0"/></default>'
           '<default class="touch"><geom type="mesh" contype="1" conaffinity="0" group="3" rgba=".3 .6 1 .3" density="0"/></default></default>', '<asset>',
           '<texture name="grid" type="2d" builtin="checker" rgb1=".93 .91 .87" rgb2=".88 .86 .82" width="256" height="256"/><material name="grid" texture="grid" texrepeat="40 40"/>']
    out += [f'<mesh name="{n}" file="{n}.stl"/>' for rows in look.values() for n, _ in rows]+[f'<mesh name="{n}" file="{n}.stl"/>' for rows in touch.values() for n, _ in rows]
    out += ['</asset>', '<worldbody>', '<light pos="0 1 2" dir="0 -.5 -1" directional="true"/>', '<geom name="floor" type="plane" size="2 2 .1" material="grid" contype="1" conaffinity="0" friction="0.8"/>']
    children = {}
    for j in robot.joints:
        children.setdefault(j.parent, []).append(j)
    case = pl.settings()
    motors, rest = [], rb.complete(robot, rb.rest(robot))
    order, asked, geared, rigs, turns = [], [], [], hand_rigs(robot), {j[0]: j[4] for j in digits.joints("one")}
    rings, ties, cranks, start = closed(robot, table, look, rest)

    def link(name):
        out.extend(weighed(table, name)+looks(look, name))
        out.extend(f'<geom class="touch" name="{n}" mesh="{n}"/>' for n, _ in touch.get(name, []))
        if name.endswith("_foot"):
            out.extend(f'<geom name="{name} {k}" type="sphere" size=".0005" pos="{fmt(p, 1e-3)}" density="0" contype="1" conaffinity="0" group="3"/>' for k, p in enumerate(soles(robot, name)))
        if name == "torso":
            out.append(f'<site name="imu" pos="0 0 {robot.dims["imu_z"]*1e-3:.6g}" size=".002"/>')
        side, _, piece = name.partition("_")
        if side in rigs:
            out.extend(rigs[side].sites("palm" if name == robot.palm(side)[0] else "" if piece == "forearm" else piece))
        out.extend(rings.get(name, []))
        order.extend(start.get(name, []))
        for j in children.get(name, []):
            out.append(f'<body name="{j.child}" pos="{fmt(j.at, 1e-3)}"{pl.held(j)}>')
            side, _, own = j.name.partition("_")
            if own in turns:                                    # part of a hand
                out.append(rigs[side].joint(own, turns[own], j.limits))
                order.append(math.radians(rest[j.name]))
            elif j.follows:                                     # a gear that another one turns
                k = j.follows[1]
                out.append(f'<joint name="{j.name}" axis="{fmt(j.axis)}" range="{math.radians(j.limits[0]):.6g} {math.radians(j.limits[1]):.6g}" armature="1e-7"/>')
                geared.append(f'<joint joint1="{j.name}" joint2="{j.follows[0]}" polycoef="0 {k:.9g} 0 0 0" solref="0.004 1"/>')
                order.append(math.radians(rest[j.name]))
            elif j.name in cranks:                              # turned by a rod
                out.append(f'<joint name="{j.name}" axis="{fmt(j.axis)}" range="{math.radians(j.limits[0]):.6g} {math.radians(j.limits[1]):.6g}" armature="1e-6" damping="1e-5"/>')
                motors.append(cranks[j.name][0])
                order.append(math.radians(rest[j.name]))
                asked.append(cranks[j.name][1])
            elif not j.fixed:
                s = pl.servo_model(robot, j, case)
                out.append(f'<joint name="{j.name}" axis="{fmt(j.axis)}" range="{math.radians(j.limits[0]):.6g} {math.radians(j.limits[1]):.6g}" armature="{s["rotor"]:.6g}" damping="{s["slope"]:.6g}" frictionloss="{s["friction"]:.6g}"{pl.sprung(robot, j)}/>')
                kp = s["electric"]*robot.upper_spec["controller"]["duty_per_rad"]
                motors.append(f'<position name="{j.name}" joint="{j.name}" kp="{kp:.6g}" ctrlrange="{math.radians(j.limits[0]):.6g} {math.radians(j.limits[1]):.6g}" forcerange="{-s["electric"]:.6g} {s["electric"]:.6g}"/>')
                order.append(math.radians(rest[j.name]))
                asked.append(order[-1])
            link(j.child)
            out.append('</body>')

    f = rb.frames(robot, rest)
    height = -min((q@np.array([0, 0, robot.dims["sole_z"]])+p)[2] for k, (q, p) in f.items() if k.endswith("_foot"))
    out.append(f'<body name="torso" pos="0 0 {height*1e-3:.6g}"><freejoint name="root"/>')
    link("torso")
    # Nothing of the robot or the floor meets by its class, only what is listed here, as in the trials. Something you put next to them, such as a cup, meets all of it.
    file, mu = {"floor": "floor", **{name: n for rows in touch.values() for n, name in rows}}, case["floor_friction"]
    stand = [f'<pair geom1="floor" geom2="{side}_foot {k}" condim="3" friction="{mu} {mu} 0.005 0.0001 0.0001"/>' for side, _ in rb.SIDES for k in range(8)]
    for r in rigs.values():                                     # a closed hand is at 0
        motors, asked = [*motors, r.servo_xml()], [*asked, 0.]
    springs = ['<tendon>', *(x for r in rigs.values() for x in r.tendons()), '</tendon>']*bool(rigs)+['<equality>', *geared, *ties, *(x for r in rigs.values() for x in r.wires()), '</equality>']*bool(rigs or geared or ties)
    out += ['</body>', '</worldbody>', *springs, '<contact>', *stand, *(f'<pair geom1="{file[a]}" geom2="{file[b]}" condim="3" friction="0.4 0.4 0.005 0.0001 0.0001"/>' for a, b in robot.clear_of), '</contact>', '<actuator>', *motors, '</actuator>', '<sensor><gyro name="gyro" site="imu"/><accelerometer name="accel" site="imu"/></sensor>',
            f'<keyframe><key name="rest" qpos="0 0 {height*1e-3:.6g} 1 0 0 0 {fmt(order)}" ctrl="{fmt(asked)}"/></keyframe>', '</mujoco>']
    return "\n".join(out)+"\n"


def hand_rigs(robot):
    """Strings, springs and servo of every hand whose fingers move, for the simulator file. Its finger joints are made a little lazier than they are, so that they stay calm at its longer step."""
    top = lambda side: robot.palm(side)[1][2]-digits.SPEC["interface"]["palm_z"]
    return {side: tendons.Rig(side, frame=top(side), added=1e-6) for side, _ in rb.SIDES if any(j.name == f"{side}_spool" for j in robot.joints)}


def tilted(j):
    """A joint that was set by hand stands at an angle for good."""
    if not j.fixed or not j.hold:
        return ""
    r = rb.rotation(j.axis, j.hold)
    return f' rpy="{fmt((math.atan2(r[2, 1], r[2, 2]), -math.asin(np.clip(r[2, 0], -1, 1)), math.atan2(r[1, 0], r[0, 0])))}"'


def urdf(robot, table, meshes):
    look, touch = meshes
    out = ['<?xml version="1.0"?>', f'<robot name={quoteattr(robot.id)}>', '<mujoco><compiler meshdir="meshes" discardvisual="false" balanceinertia="true"/></mujoco>']
    out += [f'<material name="{c}"><color rgba="{rgba(c)}"/></material>' for c in sorted({c for rows in look.values() for _, c in rows})]
    for name in robot.links:
        m, p, i = inertial(table, name)
        out.append(f'<link name="{name}"><inertial><origin xyz="{fmt(p)}"/><mass value="{m:.6g}"/><inertia ixx="{i[0, 0]:.6g}" iyy="{i[1, 1]:.6g}" izz="{i[2, 2]:.6g}" ixy="{i[0, 1]:.6g}" ixz="{i[0, 2]:.6g}" iyz="{i[1, 2]:.6g}"/></inertial>')
        out += [f'<visual><geometry><mesh filename="meshes/{n}.stl"/></geometry><material name="{c}"/></visual>' for n, c in look.get(name, [])]
        out += [f'<collision><geometry><mesh filename="meshes/{n}.stl"/></geometry></collision>' for n, _ in touch.get(name, [])]
        if name.endswith("_foot"):
            out += [f'<collision><origin xyz="{fmt(p, 1e-3)}"/><geometry><sphere radius="0.0005"/></geometry></collision>' for p in soles(robot, name)]
        out.append('</link>')
    frames = rb.frames(robot, rb.complete(robot, rb.rest(robot)))
    for name in robot.hung:                                     # URDF knows no closed rings. Cranks and rods stay where they are when Kibi stands, to be seen, and weigh as part of the link that carries them
        (R, p), (Q, o) = frames[name], frames[robot.host(name)]
        R, p = Q.T@R, Q.T@(p-o)
        out += [f'<link name="{name}">', *(f'<visual><geometry><mesh filename="meshes/{n}.stl"/></geometry><material name="{c}"/></visual>' for n, c in look.get(name, [])), '</link>',
                f'<joint name="{name}" type="fixed"><parent link="{robot.host(name)}"/><child link="{name}"/><origin xyz="{fmt(p, 1e-3)}" rpy="{fmt((math.atan2(R[2, 1], R[2, 2]), -math.asin(np.clip(R[2, 0], -1, 1)), math.atan2(R[1, 0], R[0, 0])))}"/></joint>']
    for j in robot.joints:
        out.append(f'<joint name="{j.name}" type="{"fixed" if j.fixed else "revolute"}"><parent link="{j.parent}"/><child link="{j.child}"/><origin xyz="{fmt(j.at, 1e-3)}"{tilted(j)}/>')
        side, _, own = j.name.partition("_")
        if own in {n[0] for n in digits.joints("one")}:         # a finger. URDF knows neither springs nor strings, so this is only its shape and its travel
            word, _, which = own.partition("_")
            out.append(f'<axis xyz="{fmt(j.axis)}"/><limit lower="{math.radians(j.limits[0]):.6g}" upper="{math.radians(j.limits[1]):.6g}" effort="0.02" velocity="10"/>')
            if which in ("middle", "wire"):                     # follows the knuckle, on the straight line between its two ends. The real one bends by up to 5 deg from that
                knuckle = robot.joint(f"{side}_{word}_knuckle").limits[1]
                out.append(f'<mimic joint="{side}_{word}_knuckle" multiplier="{j.limits[1]/knuckle:.6g}" offset="0"/>')
        elif j.follows:                                         # a gear that another one turns
            out.append(f'<axis xyz="{fmt(j.axis)}"/><limit lower="{math.radians(min(j.limits)):.6g}" upper="{math.radians(max(j.limits)):.6g}" effort="0.2" velocity="20"/><mimic joint="{j.follows[0]}" multiplier="{j.follows[1]:.9g}" offset="0"/>')
        elif not j.fixed:
            s = pl.servo_model(robot, j, pl.settings())
            if j.name in (robot.dims.get("rods") or {}):        # the strength and speed that the rod leaves in the pose at rest. They change along the travel, which this format cannot say
                n = abs(float(rods.Rod(robot.dims["rods"][j.name])([math.radians(rb.rest(robot)[j.name])])[1][0]))
                s = dict(s, stall=s["stall"]*n*robot.dims["torque_limits"][j.name], speed=s["speed"]/n, slope=s["slope"]*n**2, friction=s["friction"]*n)
            out.append(f'<axis xyz="{fmt(j.axis)}"/><limit lower="{math.radians(j.limits[0]):.6g}" upper="{math.radians(j.limits[1]):.6g}" effort="{s["stall"]:.6g}" velocity="{s["speed"]:.6g}"/><dynamics damping="{s["slope"]:.6g}" friction="{s["friction"]:.6g}"/>')
        out.append('</joint>')
    return "\n".join(out+['</robot>'])+"\n"


def simulators(robot, table, rows, folder):
    """Write both files, load them again, and let the MuJoCo one stand for 3 s."""
    folder, robot = Path(folder), body.free_hands(robot)        # here fingers turn, with outlines of their own
    shutil.rmtree(folder, ignore_errors=True)
    (folder/"meshes").mkdir(parents=True)
    meshes = link_meshes(robot, rows, folder/"meshes")
    (folder/"Kibi.xml").write_text(mjcf(robot, table, meshes), encoding="utf-8")
    (folder/"Kibi.urdf").write_text(urdf(robot, table, meshes), encoding="utf-8")
    m = mujoco.MjModel.from_xml_path(str(folder/"Kibi.xml"))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    start = d.qpos[:3].copy()
    for _ in range(3000):
        mujoco.mj_step(m, d)
    up = float(d.body("torso").xmat[8])
    weight = float(m.body_subtreemass[1])*1e3
    fingers = opened(m, d, robot)
    u = mujoco.MjModel.from_xml_path(str(folder/"Kibi.urdf"))
    moving, rings = sum(not j.fixed for j in robot.joints), len(robot.dims.get("rods") or {})
    gap = max([float(np.linalg.norm(d.efc_pos[(d.efc_id == k) & (d.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY)])) for k in range(m.neq) if m.eq_type[k] == mujoco.mjtEq.mjEQ_CONNECT and str(m.equality(k).name).endswith("_rod")], default=0.)*1e3
    return dict(**({"hands": fingers} if fingers else {}), mass_g=round(weight, 1), stands=bool(up > math.cos(math.radians(5))) if robot.legs != "stand" else None, lean_deg=round(math.degrees(math.acos(min(up, 1.))), 2), moved_mm=round(float(np.linalg.norm(d.qpos[:3]-start))*1e3, 2),
                ok=bool(abs(weight-table["total_g"]) < .01 and u.njnt == moving and m.njnt == moving+1+2*rings and gap < .1 and (up > math.cos(math.radians(5))) and all(v["ok"] for v in fingers.values())))


def opened(m, d, robot):
    """Ask every moving hand of the simulator file to open, and compare where its fingers go with what the drawing says: {side: result}."""
    out = {}
    for side in hand_rigs(robot):
        d.ctrl[m.actuator(f"{side}_spool").id] = math.radians(digits.OPEN)
    if any(j.name.endswith("_spool") for j in robot.joints):
        for _ in range(1200):
            mujoco.mj_step(m, d)
    for side in hand_rigs(robot):
        got = {n: math.degrees(float(d.joint(f"{side}_{n}").qpos[0])) for n, *_ in digits.joints("one")}
        want = digits.angles(got["spool"])
        off = max(abs(got[n]-want[n]) for n in got)
        out[side] = dict(spool_deg=round(got["spool"], 1), index_deg=round(got["index_knuckle"], 1), off_deg=round(off, 1), ok=bool(got["spool"] > digits.OPEN-3 and off < 4))
    return out


# --- all together --------------------------------------------------------------

def part_of_the_work(task):
    what, config, out = task
    robot = body.build(config)
    if what == "step":
        return step(body.solids(robot), robot, Path(out)/"Kibi.step")
    return simulators(robot, mass.table(robot), body.solids(robot), Path(out)/"sim")


def everything(config, out, cad_file=True):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    robot = body.build(config)
    rows = body.solids(robot)
    table = mass.table(robot)
    with ProcessPoolExecutor(4, mp_context=get_context("spawn")) as crew:
        more = {w: crew.submit(part_of_the_work, (w, config, str(out))) for w in ("sim", *["step"]*cad_file)}
        made = prints(rows, out/"print", crew)
        record = dict(schema="kibi-character-files-1", note="Nothing has been printed or built yet.", config=robot.dims["config"], mass_g=round(table["total_g"], 1), prints=made, shopping=lists(rows, out), **{k: v.result() for k, v in more.items()})
    record["overlaps"] = fitting.at_rest(fitting.parts(robot), robot)       # a swapped servo or an added part can end up inside another
    record["ok"] = bool(not record["overlaps"] and all(r["ok"] for r in made) and record["sim"]["ok"] and (not cad_file or record["step"]["ok"]))
    (out/"files.json").write_text(json.dumps(record, indent=1, default=float)+"\n", encoding="utf-8")
    return record


def tell(r, out):
    grams = Counter()
    for p in r["prints"]:
        grams[p["material"]] += p["grams"]
    print(f"{len(r['prints'])} printed parts, "+", ".join(f"{g:.0f} g {m}" for m, g in grams.items())+f", robot {r['mass_g']:.0f} g")
    for p in r["prints"]:
        if not p["ok"]:
            print("   PROBLEM", p["part"], [k for k, v in p["checks"].items() if not v], f"{p['thin_share']:.0%} thinner than {SPEC['print']['thinnest_mm']} mm")
    for v, a, b in r["overlaps"]:
        print(f"   PROBLEM {a} is {v} mm inside {b}")
    print("most support:", ", ".join(f"{p['part']} {p['support_cm2']} cm2 ({p['marks_cm2']} on the outside)" for p in sorted(r["prints"], key=lambda p: -p["support_cm2"])[:5]))
    if "step" in r:
        print("Kibi.step", "ok" if r["step"]["ok"] else "PROBLEM", r["step"])
    print("simulator files", "ok" if r["sim"]["ok"] else "PROBLEM", r["sim"])
    print(Path(out).resolve())


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("config", nargs="*", metavar="CONFIG")
    p.add_argument("--out", type=Path, default=body.HERE.parents[1]/"runs"/"character")
    p.add_argument("--no-step", action="store_true", help="leave out the STEP file, which takes longest")
    a = p.parse_args(argv)
    t = time.time()
    r = everything(a.config or ["character"], a.out, not a.no_step)
    tell(r, a.out)
    print(f"{time.time()-t:.0f} s")
    if not r["ok"]:
        raise SystemExit("Some files failed their checks. See files.json.")


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

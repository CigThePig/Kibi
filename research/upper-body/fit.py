"""Does it fit, and can it be put together? Every check runs on the solids, not on the collision shapes."""
import itertools
import math

import cadquery as cq
from OCP.BRepAdaptor import BRepAdaptor_Surface
import numpy as np

import design as dm
import gaps as g
import solids as sd

ZERO = (0., 0., 0., 0., 0.)
# Solids allowed to share space, with the largest volume in mm3 that the reason explains.
CONTACTS = {("horn screw", "shoulder servo"): (8., "The screw threads into the servo spline")}
SWAP = {"horn screw": "clamp screw"}        # design B with a split hub
# Poses where moving solids are compared directly, away from the head's limiting pose.
POSES = (ZERO, (0, 85, 4, 85, 4), (26, 6, 120, 20, 18), (-26, -8, 120, 80, 75), (0, -25, 60, 120, 60))
CONNECTOR = {"size": (7.4, 4.5), "source": "5264-3P housing. Width estimated from a 2.5 mm pitch, height provisional."}
SCREW = 1.6                     # driver shaft radius for M2, mm


def base(name):
    return name.split(" ", 1)[1] if name.split(" ")[0] in ("right", "left") else name


def _boxes_apart(a, b, slack=1e-6):
    return (a.xmin >= b.xmax-slack or b.xmin >= a.xmax-slack or a.ymin >= b.ymax-slack or b.ymin >= a.ymax-slack
            or a.zmin >= b.zmax-slack or b.zmin >= a.zmax-slack)


def common(a, b):
    return 0. if _boxes_apart(a.BoundingBox(), b.BoundingBox()) else a.intersect(b).Volume()


def overlaps(rows, spec, poses=POSES, frames=dm.frames, contacts=CONTACTS, floor=1e-3):
    """Undeclared shared volume. Pairs on one link are compared once, moving pairs at every pose."""
    pivot = spec["head"]["width"]/2-spec["head"]["overhang"]
    found = []
    for n, q in enumerate(poses):
        placed = sd.place(rows, frames(np.array([q], float), pivot))
        bounds = [p.BoundingBox() for p in placed]
        for i, j in itertools.combinations(range(len(rows)), 2):
            if (n and rows[i].link == rows[j].link) or _boxes_apart(bounds[i], bounds[j]):
                continue
            volume = placed[i].intersect(placed[j]).Volume()
            if volume <= floor:
                continue
            names = (rows[i].name, rows[j].name)
            allowed = contacts.get((base(names[0]), base(names[1])), contacts.get((base(names[1]), base(names[0])), (0, "")))[0]
            if volume > allowed:
                found.append(dict(parts=names, volume_mm3=round(volume, 3), pose=list(q)))
    return found


def surface(shape, tolerance=.05, angle=.15):
    v, f = shape.tessellate(tolerance, angle)
    v, f = np.array([p.toTuple() for p in v]), np.array(f)
    return np.vstack([v]+[(v[f[:, i]]+v[f[:, j]])/2 for i, j in ((0, 1), (1, 2), (2, 0))]+[v[f].mean(1)])


# Turning bodies that sit inside another part. They are round about their own joint, so turning them
# sweeps nothing new and the direct solid comparison above covers them.
INNER = {"yaw servo": "output inside the neck post", "side drive shaft": "round, inside the front tube",
         "front tube": "round, inside its bearing", "shaft bearing 1": "inside the front tube",
         "shaft bearing 2": "inside the front tube", "drive miter gear": "hub inside the front tube",
         "side axle": "round, between the lugs", "driven miter gear": "meshes with the drive gear",
         "servo lead in the shaft": "inside the front tube", "shoulder servo": "spline inside the yoke",
         "idler pin": "round, inside the yoke bearing", "horn screw": "inside the servo spline"}


def envelope(rows, design, tolerance=.02, sides=("right", None)):
    """How far each solid sticks out of the shapes used for clearance. Positive is a hole in the evidence."""
    dot, out = g.ball((0, 0, 0), 0.), []
    for r in rows:
        if r.link.startswith("left") or (r.link == "torso" and r.name.startswith("left")) or base(r.name) in INNER:
            continue
        p = surface(r.shape)
        n, eye = len(p), np.broadcast_to(np.eye(3), (len(p), 3, 3))
        best = np.full(n, np.inf)
        for part in design.parts:
            if part.link == r.link:
                best = np.minimum(best, g.measure(part.shape, dot, eye, np.zeros((n, 3)), eye, p))
        if best.max() > tolerance:
            out.append(dict(part=r.name, outside_mm=round(float(best.max()), 3), at=p[best.argmax()].round(2).tolist()))
    return out


def packaging(rows, spec, allowance):
    """Largest excess over the outer allowance shared by both designs, in mm."""
    s, arm, torso, pod = (allowance[k] for k in ("shoulder", "arm", "torso", "pod"))
    out = {}
    for r in rows:
        if r.name.startswith("left") or r.link.startswith("left") or r.link == "head":
            continue
        p = surface(r.shape)
        if r.link == "torso":
            if base(r.name) in INNER:
                continue
            over = np.max([abs(p[:, 0])-torso["half_width_mm"], abs(p[:, 1])-torso["half_depth_mm"],
                           p[:, 2]-torso["top_mm"], torso["bottom_mm"]-p[:, 2]], 0)
            if r.name == "cassette":            # its collar is the neck
                over = np.where(np.hypot(p[:, 0], p[:, 1]) <= spec["neck"]["radius"]+.01, np.minimum(over, 0), over)
        else:
            if base(r.name) in ("front tube", "drive miter gear", "shaft bearing 1", "shaft bearing 2"):
                continue
            cover = np.maximum(np.hypot(p[:, 0], p[:, 2])-s["radius_about_side_axis_mm"], abs(p[:, 1])-s["half_width_mm"])
            t = np.clip(-p[:, 2], 0, arm["length_mm"])
            limb = np.linalg.norm(p+np.stack([0*t, 0*t, t], 1), axis=1)-arm["radius_mm"]
            upper = np.max([abs(p[:, 0])-pod["half_depth_mm"], abs(p[:, 1])-pod["half_width_mm"], -p[:, 2]-pod["reach_mm"], p[:, 2]], 0)
            strict = np.minimum(cover, limb)
            over = np.minimum(strict, upper)
            out["strict"] = max(out.get("strict", (-np.inf,)), (float(strict.max()), r.name))
        out["amended"] = max(out.get("amended", (-np.inf,)), (float(over.max()), r.name))
    return {k: dict(excess_mm=round(v[0], 3), part=v[1]) for k, v in out.items()}


def cut_effect(spec):
    """What the chamfer costs inside the head."""
    h, c = spec["head"], copy_without_cut(spec)
    before, after = ({r.name: r.shape for r in sd.head_parts(s)} for s in (c, spec))
    k = h["chamfer_depth"]/h["chamfer_width"] if h["chamfer_width"] else 0
    wall = h["wall"]
    # Height above the head's lower edge of the inner face of the cut, at a distance x from the centre.
    floor = lambda x: max(wall, (x-(h["width"]/2-h["chamfer_width"]))*k+wall*math.sqrt(1+k*k)) if k else wall
    b, d = h["boss"], h["display"]
    boss = -max(0., floor(b["x"]+b["radius"])-wall)
    display = d["z"][0]-floor(d["half_width"])
    # Depth of cut, at the same proportions, that would first reach the foot of a boss.
    lean = wall*(math.sqrt(1+k*k)-1) if k else 0
    limit = k*(h["width"]/2-b["x"]-b["radius"]+(lean/k if k else 0)) if k else math.inf
    return dict(shell_wall_mm=wall, boss_foot_lost_mm=round(-boss, 3), display_room_mm=round(display, 2),
                boss_first_touched_at_depth_mm=round(limit, 2),
                shell_volume_change_mm3=round(after["hair shell"].Volume()-before["hair shell"].Volume(), 1),
                yaw_servo_overlap_mm3=round(common(after["yaw servo"], after["hair shell"]), 4))


def copy_without_cut(spec):
    import copy
    s = copy.deepcopy(spec)
    s["head"]["chamfer_depth"] = s["head"]["chamfer_width"] = 0
    return s


# Order of assembly, right side. Each step slides its parts through the listed offsets, in mm, to home.
# Steps without a path are bench work on an open part.
SEQUENCE = {
    "A": [
        ("Screw both front servos to the cassette", ["cassette"], None),
        ("Right front servo", ["right front servo"], [(40, 0, 0), (0, 0, 0)]),
        ("Left front servo", ["left front servo"], [(-40, 0, 0), (0, 0, 0)]),
        ("Right side servo", ["right side servo"], [(40, 0, 0), (0, 0, 0)]),
        ("Left side servo", ["left side servo"], [(-40, 0, 0), (0, 0, 0)]),
        ("Inner shaft bearings", ["right inner shaft bearing", "left inner shaft bearing"], None),
        ("Right side gears", ["right side shaft gear", "right side servo gear"], [(30, 0, 0), (0, 0, 0)]),
        ("Right pulleys and belt", ["right front tube pulley", "right front servo pulley", "right front belt"], [(30, 0, 0), (0, 0, 0)]),
        ("Close the right shell", ["torso right shell", "right outer bearing"], [(45, 0, 0), (0, 0, 0)]),
        ("Three shell screws", ["right shell screws"], [(30, 0, 0), (0, 0, 0)]),
        ("Push in the fork with its tube, drive shaft and gear", ["right fork", "right front tube", "right side drive shaft", "right drive miter gear", "right shaft bearing 1", "right shaft bearing 2", "right front axle bearing", "right rear axle bearing"], [(60, 0, 0), (0, 0, 0)]),
        ("Bring the arm up between the tines", ["right arm root", "right driven miter gear", "right upper arm shell"], [(0, 0, -45), (0, 0, 0)]),
        ("Push in the axle and pin it to the gear", ["right side axle"], [(0, 60, 0), (0, 0, 0)]),
        ("Snap on the shoulder caps", ["right front shoulder cap", "right rear shoulder cap"], None),
    ],
    "B": [
        ("Start with the cassette", ["cassette", "right inner bearing", "left inner bearing"], None),
        ("Right front servo", ["right front servo"], [(40, 0, 0), (0, 0, 0)]),
        ("Left front servo", ["left front servo"], [(-40, 0, 0), (0, 0, 0)]),
        ("Right front gears", ["right front tube gear", "right front servo gear"], [(30, 0, 0), (0, 0, 0)]),
        ("Close the right shell", ["torso right shell", "right outer bearing"], [(45, 0, 0), (0, 0, 0)]),
        ("Three shell screws", ["right shell screws"], [(30, 0, 0), (0, 0, 0)]),
        ("Feed the servo lead through the tube and push in the cradle", ["right cradle", "right front tube", "right servo lead", "right servo lead in the shaft"], [(60, 0, 0), (0, 0, 0)]),
        ("Lay the shoulder servo into its cradle", ["right shoulder servo"], [(40, 0, 0), (0, 0, 0)]),
        ("Slide the yoke over the servo from below", ["right yoke", "right idler bearing", "right upper arm shell"], [(0, 0, -60), (0, 0, 0)]),
        ("Push in the idler pin from the rear", ["right idler pin"], [(0, -40, 0), (0, 0, 0)]),
        ("Press the drive plate onto the spline", ["right drive plate"], [(0, 30, 0), (0, 0, 0)]),
        ("Two plate screws", ["right plate screws"], [(0, 30, 0), (0, 0, 0)]),
        ("Fix the plate to the spline", ["right horn screw"], [(0, 30, 0), (0, 0, 0)]),
        ("Snap on the shoulder caps", ["right front shoulder cap", "right rear shoulder cap"], None),
    ],
}
ARM_A = ["arm root", "driven miter gear", "upper arm shell", "elbow band", "forearm shell", "wrist band", "hand"]
ARM_B = ["yoke", "idler bearing", "upper arm shell", "elbow band", "forearm shell", "wrist band", "hand"]
FORK = ["fork", "front tube", "side drive shaft", "drive miter gear", "shaft bearing 1", "shaft bearing 2", "front axle bearing", "rear axle bearing"]
CAPS, SHELL = ["front shoulder cap", "rear shoulder cap"], ["shell screws", "torso right shell", "outer bearing"]
BELT = ["front tube pulley", "front servo pulley", "front belt"]
# What must come off, in groups, before a servo can leave. A text entry is work on parts that are not modelled.
SERVICE = {
    "A": {"side servo": [CAPS, ["side axle"], ARM_A, FORK, SHELL, BELT, ["side shaft gear", "side servo gear"], "two tab screws"],
          "front servo": [CAPS, ["side axle"], ARM_A, FORK, SHELL, BELT, "two tab screws"]},
    # The servo itself is free after the drive plate. Its lead ends inside the closed torso, and the cradle covers a shell screw.
    "B": {"side servo": [CAPS, ["plate screws", "horn screw"], ["drive plate"], "two tab screws", ["idler pin"], ARM_B,
                         ["cradle", "front tube", "servo lead", "servo lead in the shaft"], SHELL, "cut the plug off the lead and crimp a new one"],
          "front servo": [CAPS, ["plate screws", "horn screw"], ["drive plate"], ["idler pin"], ARM_B,
                          ["shoulder servo", "cradle", "front tube", "servo lead", "servo lead in the shaft"], SHELL,
                          ["front tube gear", "front servo gear"], "two tab screws"]},
}
SERVICE_WITH_PLUG = {"B": {"side servo": SERVICE["B"]["side servo"][:4]}}   # if a plug fitted inside the shoulder
OUT = [(0, 0, 0), (40, 0, 0)]
SERVO_NAME = {("A", "side servo"): "right side servo", ("B", "side servo"): "right shoulder servo"}
# Straight drivers: name, what is already off, axis, end nearest the screw, direction.
DRIVERS = {
    "A": [("pin through the arm root into the driven gear", "", "x", (5.2, 8.25, 0), 1, "arm"),
          ("shell screw at the neck", "", "x", (20.6, 0, 8.4), 1, "torso"),
          ("lower shell screws", "", "x", (20.6, 12, -58), 1, "torso")],
    "B": [("shell screw at the neck", "", "x", (20.6, 0, 9.0), 1, "torso"),
          ("lower shell screws", "", "x", (20.6, 12, -58), 1, "torso")],
}


def slide(moving, fixed, path, step=2., contacts=CONTACTS):
    """First collision while moving solids along offsets that end at home, or None."""
    for (a, b) in zip(path, path[1:]):
        a, b = np.array(a, float), np.array(b, float)
        count = max(1, int(np.ceil(np.linalg.norm(b-a)/step)))
        for i in range(count):
            at = a+(b-a)*i/count
            for name, s in moving:
                s = s.moved(cq.Location(sd.V(*at)))
                box = s.BoundingBox()
                for other, o in fixed:
                    limit = contacts.get((base(name), base(other)), (.05,))[0]
                    if not _boxes_apart(box, o.BoundingBox(), .02) and s.intersect(o).Volume() > limit:
                        return dict(part=name, against=other, offset=at.round(1).tolist())
    return None


def assemble(rows, key, spec, sequence=None):
    """Try the sequence. Steps without a path are bench work inside an open shell."""
    pivot = spec["head"]["width"]/2-spec["head"]["overhang"]
    placed = dict(zip([r.name for r in rows], sd.place(rows, dm.frames(np.array([ZERO]), pivot))))
    fitted, log = [], []
    fix = renamer(rows)
    for text, names, path in sequence or SEQUENCE[key]:
        wanted, names = names, [fix(n) for n in names]
        if names != wanted:         # a clamp screw goes in from the side
            path = [(30, 0, 0), (0, 0, 0)]
        missing = [n for n in names if n not in placed]
        if missing:
            raise ValueError(f"The assembly sequence names missing parts: {', '.join(missing)}")
        group = [(n, placed[n]) for n in names]
        hit = slide(group, fitted, path) if path else None
        log.append(dict(step=text, checked=path is not None, blocked=hit))
        fitted += group
    return log


def renamer(rows):
    names = {r.name for r in rows}
    def fix(name):
        for a, b in SWAP.items():
            if name.endswith(a) and name not in names:
                return name.replace(a, b)
        return name
    return fix


def at_home(rows, spec, q=ZERO):
    pivot = spec["head"]["width"]/2-spec["head"]["overhang"]
    return dict(zip([r.name for r in rows], sd.place(rows, dm.frames(np.array([q], float), pivot))))


def service(rows, key, spec, table=None):
    """Count what comes off to swap each servo, and check that the servo is trapped before and free after."""
    placed, out, fix = at_home(rows, spec), {}, renamer(rows)
    for name, groups in (table or SERVICE)[key].items():
        target = SERVO_NAME.get((key, name), f"right {name}")
        off = {n if n.startswith("torso") else fix(f"right {n}") for g_ in groups if not isinstance(g_, str) for n in g_}
        if off-set(placed):
            raise ValueError(f"The service list names missing parts: {', '.join(sorted(off-set(placed)))}")
        way = lambda gone: slide([(target, placed[target])], [(n, s) for n, s in placed.items() if n not in gone and n != target], OUT)
        out[name] = dict(operations=len(groups)+1, blocked=way(off), trapped_when_closed=way(set()) is not None,
                         groups=[g_ if isinstance(g_, str) else ", ".join(g_) for g_ in groups])
    return out


def drivers_for(rows, key, spec):
    """Driver lines follow the parts they turn."""
    listed = DRIVERS[key]
    if key == "B":
        by = {r.name: r.shape.BoundingBox() for r in rows}
        front = by["right drive plate"].ymax+.2
        fix = [("yoke plate screws", "caps", "y", (spec["B"]["plate_screws"][0], front, spec["B"]["plate_screws"][1]), 1, "arm")]
        if "right clamp screw" in by:
            b = by["right clamp screw"]
            fix.append(("hub clamp screw", "", "x", (by["right drive plate"].xmax+.2, b.center.y, b.center.z), 1, "arm"))
        else:
            fix.append(("horn screw", "caps", "y", (0, by["right horn screw"].ymax+.2, 0), 1, "arm"))
        listed = fix+[row for row in listed if row[5] == "torso"]
    return listed


def drivers(rows, key, spec, length=60.):
    """A straight driver must reach every screw that is turned after closing."""
    placed, out = at_home(rows, spec), []
    pivot = spec["head"]["width"]/2-spec["head"]["overhang"]
    for name, off, axis, tip, sign, frame in drivers_for(rows, key, spec):
        x, y, z = tip
        if frame == "arm":
            x += pivot
        start = dict(x=x, y=y, z=z)[axis]
        rest = {"x": (y, z), "y": (x, z)}[axis]
        lo, hi = sorted((start+sign*.2, start+sign*length))
        shaft = sd.cyl(axis, SCREW, lo, hi, rest)
        hit = [n for n, s in placed.items() if not (off == "caps" and "cap" in n) and common(shaft, s) > .05]
        # The arm may be swung aside for screws in the body.
        aside = None
        if hit and frame == "torso":
            other = at_home(rows, spec, (0, 90, 0, 0, 0))
            aside = [n for n, s in other.items() if common(shaft, s) > .05]
        out.append(dict(screw=name, blocked_by=hit, with_arm_forward=aside, reachable=not hit or aside == []))
    return out


def connector(key, spec):
    """Can the shoulder servo's plug pass the hollow shaft?"""
    if key == "A":
        return dict(needed=False, note="No lead crosses a moving joint")
    bore = 2*spec["B"]["bore_radius"]
    w, h = CONNECTOR["size"]
    return dict(needed=True, bore_mm=bore, plug_diagonal_mm=round(math.hypot(w, h), 2), passes=math.hypot(w, h) <= bore,
                note="The plug must come off and the lead be crimped again after threading", source=CONNECTOR["source"])


def interfaces(placed, key, spec, running_mm):
    """Positive evidence for torque paths, using the actual named solids at zero.

    Coincident cylindrical area measures engagement, so a touching end face
    or a gear that only covers part of its seat cannot pass. This tests the
    geometry, not bond strength, spline tolerances or bearing capacity.
    """
    areas, gaps, problems = {}, {}, []
    def engagement(label, a, b, radius, length, axis):
        def surfaces(name):
            for f in placed[name].Faces():
                if f.geomType() != "CYLINDER":
                    continue
                c = BRepAdaptor_Surface(f.wrapped).Cylinder()
                if abs(c.Radius()-radius) < 1e-5 and abs(c.Axis().Direction().Coord()[axis]) > .999999:
                    yield f
        area = sum(x.intersect(y).Area() for x in surfaces(a) for y in surfaces(b))
        needed = 2*math.pi*radius*length
        areas[label] = dict(contact_mm2=round(area, 5), minimum_mm2=round(needed, 5))
        if not area >= needed-1e-4:
            problems.append(f"{label} has insufficient cylindrical engagement")

    yaw = spec["actuators"]["STS3032"]
    # Require an actual support on each side of the yaw axis.
    shell, servo = placed["hair shell"], placed["yaw servo"]
    if len(shell.Solids()) != 1 or len(placed["cassette"].Solids()) != 1:
        problems.append("disconnected head or neck structure")
    plane = lambda s: cq.Compound.makeCompound([f for f in s.Faces() if f.geomType() == "PLANE"])
    pads = plane(shell).intersect(plane(servo)).Faces()
    for label, sign in (("front yaw tab", 1), ("rear yaw tab", -1)):
        area = sum(f.Area() for f in pads if f.Center().y*sign > 0 and abs(f.normalAt().z) > .999)
        areas[label] = dict(contact_mm2=round(area, 5), minimum_mm2=30.)
        if not area >= 30.:
            problems.append(f"{label} is unsupported")
    engagement("yaw socket", "yaw servo", "cassette", yaw["spline_radius"], 2.5, 2)
    d = spec[key]
    for side in ("right", "left"):
        prefix = side+" "
        gear = "front tube pulley" if key == "A" else "front tube gear"
        p0, p1 = d["front_plane"]
        engagement(prefix+gear, prefix+gear, prefix+"front tube", d["tube_radius"], p1-p0, 0)
        if key == "A":
            s0, s1 = d["side_plane"]
            engagement(prefix+"side shaft", prefix+"side drive shaft", prefix+"side shaft gear", d["axle_radius"], s1-s0, 0)
            continue
        if d["drive_fix"] != "clamp":
            continue
        # The screw and plate turn around Y. The fixed boss is a cylinder
        # coaxial with Y so the gaps to it are invariant through the sweep.
        # Exclude only the spline, which intentionally engages the plate.
        servo = placed[prefix+"shoulder servo"]
        motor = spec["actuators"][d["side_servo"]]
        # The spline ends in a plane perpendicular to Y. Its rim vertices
        # stay exact after the packaging scan tessellates the right servo.
        # The cached mesh expands BoundingBox().ymax by about 0.002 mm.
        face = max(v.Center().y for v in servo.Vertices())-motor["spline"]-motor["boss"]
        boss = servo.intersect(sd.box((-100, face, -50), (100, face+motor["boss"], 50)))
        if not boss.Volume() > 0:
            raise ValueError("Missing shoulder servo boss")
        for part in ("clamp screw", "drive plate"):
            name = prefix+part
            gap = placed[name].distance(boss)
            gaps[name+" to boss"] = round(gap, 6)
            if not gap >= running_mm-1e-6:
                problems.append(f"{name} to fixed boss {gap:.3f} mm below {running_mm:g} mm")
        engagement(prefix+"clamp on spline", prefix+"drive plate", prefix+"shoulder servo",
                   motor["spline_radius"], 1.8, 1)
    return dict(seats=areas, running_mm=gaps, problems=problems)

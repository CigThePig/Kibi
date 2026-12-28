"""Any configuration of design/configs.json as a body of plain blocks, for the same physics, trials and pages as the detailed robots.

    build(["linked", "height_mm=325"]) gives a Robot. solids(robot) gives its parts with their masses.

The heights, servos, masses and joint limits are the ones engine/sizing works with, so both tools talk about the same body.
What is not known yet is simple: shells are boxes, servos are boxes of their real size, and joint axes that a real leg
would stack a few mm apart meet in one point. A body that fails here has a problem. One that passes still has to be drawn.
"""
import copy
import json
import math
from pathlib import Path
import sys

import numpy as np

import robot as rb
from robot import Joint, Robot, SIDES

HERE = Path(__file__).resolve().parent
if str(HERE.parent/"sizing") not in sys.path:
    sys.path.append(str(HERE.parent/"sizing"))
import size     # noqa: E402

REST = sum(size.RANGE["rest"])/2        # the middle guess of what is neither servo nor battery
GEAR = 9.                               # between the two knee axes of a linked leg, as at 25 cm
PLAIN = 15.                             # width and depth of a leg part without a servo in it
SKIN = 2.                               # printed wall around a servo


def build(config):
    name, *changes = config
    c = size.load(name, changes)
    if c["body"] == "drawn":
        return character().drawn(c)
    if "waist_turn" in c["extras"]:
        raise ValueError("The simulator cannot turn the waist yet. Leave waist_turn out of extras")
    z, sizes = size.body(c)
    a = c["arm_mm"]/2
    lim = {k: tuple(v) for k, v in c["limits"].items()}
    servo = lambda j: size.servo_of(c, j)
    drop = lambda h: h-z["shoulder"]
    span, hx = c["shoulder_span_mm"]/2, c["hip_spacing_mm"]/2
    nod, twist, wrist = (k in c["extras"] for k in ("nod", "arm_twist", "wrist"))

    rows = [Joint("yaw", "torso", "neck" if nod else "head", (0, 0, z["chin"]-z["shoulder"]), (0, 0, 1), lim["neck"], servo("neck"))]
    channels, rest = ["yaw"], [0.]
    if nod:
        rows.append(Joint("nod", "neck", "head", (0, 0, 0), (1, 0, 0), lim["nod"], servo("nod")))
        channels.append("nod")
        rest.append(0.)
    for side, s in SIDES:
        p = lambda k: f"{side}_{k}"
        rows += [Joint(p("front"), "torso", p("carrier"), (s*span, 0, 0), (1, 0, 0), lim["shoulder_pitch"], servo("shoulder_pitch")),
                 Joint(p("side"), p("carrier"), p("upper"), (0, 0, 0), (0, -s, 0), lim["shoulder_roll"], servo("shoulder_roll"))]
        above, down = p("upper"), a
        if twist:
            rows.append(Joint(p("twist"), above, p("lower_upper"), (0, 0, -a/2), (0, 0, 1), lim["arm_twist"], servo("arm_twist")))
            above, down = p("lower_upper"), a/2
        rows.append(Joint(p("elbow"), above, p("forearm"), (0, 0, -down), (1, 0, 0), lim["elbow"], servo("elbow")))
        channels += [p("front"), p("side"), *([p("twist")] if twist else []), p("elbow")]
        rest += [0., float(c["hang_deg"]), *([0.] if twist else []), 10.]
        if wrist:
            rows.append(Joint(p("wrist"), p("forearm"), p("hand"), (0, 0, -(a-15)), (1, 0, 0), lim["wrist"], servo("wrist")))
            channels.append(p("wrist"))
            rest.append(0.)
    dims = dict(id=c["name"], config=c, heights=z, sizes=sizes, span=2*span, arm=(a, a), rest_upper=dict(zip(channels, rest)), front_gear_deg=0., imu_z=.5*drop(z["hip"]), push_z=.3*drop(z["hip"]),
                tip=("right_hand", (0., 0., -15.)) if wrist else ("right_forearm", (0., 0., -a)), half=z["thigh"], flex=size.REST_BEND, sole_z=-z["ankle"], leg_x=hx)

    length, width = c["foot_mm"]
    hip = drop(z["hip"])
    if c["legs"] == "stand":
        length, width = c["stand_mm"]
        rows += [Joint(f"{side}_stand", "torso", f"{side}_foot", (0, 0, -z["shoulder"]), (0, 1, 0), (0, 0), fixed=True) for side, _ in SIDES]
        dims.update(foot=dict(x=(0., width/2), y=(-length/2, length/2)), sole_z=0., foot_centre_x=width/4, d={})
    elif c["legs"] == "linked":
        top = z["knee"]+z["thigh"]*math.cos(math.radians(size.REST_BEND))+GEAR
        rows += [Joint("waist", "torso", "pelvis", (0, 0, hip), (0, 1, 0), lim["waist"], servo("waist")),
                 Joint("squat", "pelvis", "thighs", (0, 0, top-z["hip"]), (1, 0, 0), lim["squat"], servo("squat"))]
        most = lim["squat"][1]+5
        for side, s in SIDES:
            p = lambda k: f"{side}_{k}"
            rows += [Joint(p("knee_plate"), "thighs", p("plate"), (s*hx, 0, -z["thigh"]), (1, 0, 0), (-most, 5), None, ("squat", -1.)),
                     Joint(p("shin_hinge"), p("plate"), p("shin"), (0, 0, -GEAR), (1, 0, 0), (-most, 5), None, ("squat", -1.)),
                     Joint(p("foot_hinge"), p("shin"), p("foot"), (0, 0, -z["thigh"]), (1, 0, 0), (-5, most), None, ("squat", 1.), True)]
        dims["d"] = dict(waist_z=z["hip"], limits=dict(waist=lim["waist"]))
    else:
        for side, s in SIDES:
            p = lambda k: f"{side}_{k}"
            link, at = "torso", (s*hx, 0, hip)
            if c["legs"] == "twelve":
                rows.append(Joint(p("hip_yaw"), link, p("yoke"), at, (0, 0, 1), lim["hip_yaw"], servo("hip_yaw")))
                link, at = p("yoke"), (0, 0, 0)
            rows.append(Joint(p("hip_roll"), link, p("hip"), at, (0, 1, 0), lim["hip_roll"], servo("hip_roll")))
            if c["legs"] == "six":
                most = lim["bend"][1]
                rows += [Joint(p("bend"), p("hip"), p("thigh"), (0, 0, 0), (1, 0, 0), lim["bend"], servo("bend")),
                         Joint(p("knee"), p("thigh"), p("shin"), (0, 0, -z["thigh"]), (1, 0, 0), (-2*most-5, 5), None, (p("bend"), -2.)),
                         Joint(p("ankle_pitch"), p("shin"), p("ankle"), (0, 0, -z["thigh"]), (1, 0, 0), (-5, most+5), None, (p("bend"), 1.), True)]
            else:                                                           # a bent knee counts as negative here
                rows += [Joint(p("hip_pitch"), p("hip"), p("thigh"), (0, 0, 0), (1, 0, 0), lim["hip_pitch"], servo("hip_pitch")),
                         Joint(p("knee"), p("thigh"), p("shin"), (0, 0, -z["thigh"]), (1, 0, 0), (-lim["knee"][1], -lim["knee"][0]), servo("knee")),
                         Joint(p("ankle_pitch"), p("shin"), p("ankle"), (0, 0, -z["thigh"]), (1, 0, 0), lim["ankle_pitch"], servo("ankle_pitch"))]
            rows.append(Joint(p("ankle_roll"), p("ankle"), p("foot"), (0, 0, 0), (0, 1, 0), lim["ankle_roll"], servo("ankle_roll")))
        dims["d"] = dict(hip_roll_z=z["hip"], hip_pitch_z=z["hip"], ankle_pitch_z=z["ankle"], ankle_roll_z=z["ankle"], limits=dict(hip_roll=lim["hip_roll"]))
    if c["legs"] != "stand":
        dims.update(foot=dict(x=(-width/2, width/2), y=(-length/2, length/2)), foot_centre_x=hx)

    used = {j.servo for j in rows if j.servo}
    actuators = {k: dict(size.SERVOS[k]["motor"], stall=v["stall"], rated=v["rated"], no_load_rpm=v["rpm"], mass=v["mass_g"], case=v["size_mm"]) for k, v in size.SERVOS.items() if k in used}
    r = Robot(c["legs"], {j.name: j.servo for j in rows if j.servo}, dict(imu=size.PARTS["imu"], control=control(c), config=c), dict(controller=size.PARTS["controller"], actuators=actuators, arm=dict(length=c["arm_mm"])),
              rows, {}, dims, channels=tuple(channels), volts=min(v["volts"] for v in actuators.values()), exp=trials_for(c))
    place = {"torso": np.zeros(3)}
    for j in rows:
        place[j.child] = place[j.parent]+np.array(j.at, float)
    r.origin = place
    r.shapes, r.clear_of = shapes(r)
    return r


def character():
    """The module that draws a body with real parts."""
    folder = str(HERE.parent/"character")
    if folder not in sys.path:
        sys.path.append(folder)
    import body
    return body


def control(c):
    import host
    wrong = set(c["control"])-set(host.CONTROL)
    if wrong:
        raise ValueError(f"{c['name']}: no control setting called {', '.join(sorted(wrong))}")
    return dict(c["control"])


def trials_for(c):
    """design/trials.json with the lengths of this body filled in."""
    e = json.loads((size.DESIGN/"trials.json").read_text(encoding="utf-8"))
    for t in e["trials"].values():
        if "depth_share" in t:
            t["depth"] = [[a, b*c["height_mm"]] for a, b in t["depth_share"]]
    for t in e["trials"].values():                                          # the trials are written for arms that hang 10 deg out
        for side in ("right_side", "left_side"):
            if side in t:
                t[side] = [[a, c["hang_deg"] if b == 10 else b] for a, b in t[side]]
    e["trials"]["offer"]["between_palms_mm"] = c["moves"].get("palms_mm", e["trials"]["offer"]["between_palms_mm"][c["grip"]])
    out = c["moves"].get("wave_out_deg", 0)                                 # the same wave with the forearm further from the head
    wave = e["trials"]["hello"]["wave"]
    e["trials"]["hello"][wave["joint"]] = [[a, b-out if b >= wave["low"] else b] for a, b in e["trials"]["hello"][wave["joint"]]]
    wave["high"], wave["low"] = wave["high"]-out, wave["low"]-out
    if c["wrists"]["right"] == "turn" and c["moves"].get("wave_turn_deg"):  # the wrist turns the palm while the upper arm rises and lowers
        times = [a for a, _ in e["trials"]["hello"]["right_side"]]
        e["trials"]["hello"]["right_turn"] = [[a, b] for a, b in zip(times, (0, c["moves"]["wave_turn_deg"], c["moves"]["wave_turn_deg"], 0))]
    return e


def drive_box(s, axis, centre):
    """Half sizes and centre of a servo whose output points along x or y and whose long side hangs down."""
    w, l, d = (v/2 for v in s["size_mm"])
    return ((d, w, l) if axis == "x" else (w, d, l)), centre


def leg_width(c, joint):
    """Width and depth of a leg part, which has to wrap around the servo at one end."""
    if joint not in size.LEGS[c["legs"]]:
        return PLAIN, PLAIN
    w, _, d = size.SERVOS[size.servo_of(c, joint)]["size_mm"]
    return d+2*SKIN, w+2*SKIN


def layout(robot):
    """The big blocks once, for the drawing and for the collision shapes: name -> (link, half sizes, centre)."""
    c, z, sizes = robot.dims["config"], robot.dims["heights"], robot.dims["sizes"]
    s = lambda j: size.SERVOS[size.servo_of(c, j)]
    drop, a, r = z["hip"]-z["shoulder"], c["arm_mm"]/2, c["arm_radius_mm"]
    w, d, h = sizes["head"]
    top = min(9., z["chin"]-z["shoulder"]-2)
    half = c["shoulder_span_mm"]/2-max(r, s("elbow")["size_mm"][2]/2)-SKIN      # as wide as the hanging arms leave room for
    out = {"head": ("head", (w/2, d/2, h/2), (0, 0, h/2)), "torso": ("torso", (half, .08*c["height_mm"], (top-drop)/2), (0, 0, (top+drop)/2))}
    link = "lower_upper" if "arm_twist" in c["extras"] else "upper"
    end = a/2 if "arm_twist" in c["extras"] else a
    for side, _ in SIDES:
        e = s("elbow")
        out[f"{side} elbow drive"] = (f"{side}_{link}", *drive_box(e, "x", (0, 0, -end-6+e["size_mm"][1]/2)))
    if c["legs"] == "stand":
        return out
    ground = robot.dims["sole_z"]
    for side, _ in SIDES:
        f = robot.dims["foot"]
        out[f"{side} shoe"] = (f"{side}_foot", ((f["x"][1]-f["x"][0])/2, (f["y"][1]-f["y"][0])/2, (z["ankle"]-3)/2), (0, sum(f["y"])/2, ground+1.5+(z["ankle"]-3)/2))
    t = z["thigh"]
    if c["legs"] == "linked":
        waist, squat = s("waist")["size_mm"], s("squat")["size_mm"]
        tall = (waist[0]+squat[0])/2+2
        out["pelvis"] = ("pelvis", (max(waist[1], squat[2])/2+SKIN, max(waist[2], squat[1])/2+SKIN, tall/2+4), (0, 0, -tall/2+4))
        for side, sg in SIDES:
            out[f"{side} thigh"] = ("thighs", (4, PLAIN/2, t/2-3), (sg*robot.dims["leg_x"], 0, -t/2))
            out[f"{side} shin"] = (f"{side}_shin", (4, PLAIN/2, t/2-3), (0, 0, -t/2))
        return out
    for side, _ in SIDES:
        wide, deep = leg_width(c, "knee")
        out[f"{side} thigh"] = (f"{side}_thigh", (wide/2, deep/2, t/2-3), (0, 0, -t/2))
        out[f"{side} shin"] = (f"{side}_shin", (PLAIN/2, PLAIN/2, t/2-3), (0, 0, -t/2))
        hip = s("hip_pitch" if "hip_pitch" in size.LEGS[c["legs"]] else "bend")
        out[f"{side} hip drive"] = (f"{side}_hip", *drive_box(hip, "x", (0, 0, -hip["size_mm"][1]/2+6)))
    return out


def shapes(robot):
    """Collision shapes for plant.boxes and every pair of them that must never touch."""
    a, r, c = robot.dims["arm"], robot.dims["config"]["arm_radius_mm"], robot.dims["config"]
    out = [(link, name, "box", half, at) for name, (link, half, at) in layout(robot).items()]
    twist, wrist = ("arm_twist" in c["extras"]), ("wrist" in c["extras"])
    arms = []
    for side, _ in SIDES:
        rows = [(f"{side}_upper", f"{side} upper arm", "capsule", (r, 0., -(a[0]/2 if twist else a[0])), (0, 0, 0)),
                (f"{side}_forearm", f"{side} forearm", "capsule", (r, 0., -(a[1]-15 if wrist else a[1])), (0, 0, 0))]
        if twist:
            rows.append((f"{side}_lower_upper", f"{side} lower upper arm", "capsule", (r, 0., -a[0]/2), (0, 0, 0)))
        if wrist:
            rows.append((f"{side}_hand", f"{side} hand", "capsule", (r, 0., -15.), (0, 0, 0)))
        out += rows
        arms += [n for _, n, *_ in rows]+[f"{side} elbow drive"]
    names = [n for _, n, *_ in out]
    legs = [n for n in names if n.split()[-1] in ("thigh", "shin", "shoe") or n.endswith("hip drive")]
    own = lambda n: n.split()[0]
    pairs = [("floor", n) for n in names if "shoe" not in n]
    pairs += [(x, y) for x in legs for y in legs if own(x) == "right" and own(y) == "left" and not (robot.lower == "linked" and "thigh" in x and "thigh" in y)]
    pairs += [(x, y) for x in arms for y in ["head", "torso", *legs, *(["pelvis"] if "pelvis" in names else [])]]
    pairs += [(x, y) for x in arms for y in arms if own(x) == "right" and own(y) == "left"]
    return out, pairs


def solids(robot):
    """Every part as a solid with its mass, on the link that carries it."""
    if robot.dims.get("drawn"):
        return character().solids(robot)
    import cad
    import cadquery as cq
    sd = cad.sd
    c, z, sizes = robot.dims["config"], robot.dims["heights"], robot.dims["sizes"]
    s = lambda j: size.SERVOS[size.servo_of(c, j)]
    big = layout(robot)
    left = REST*(c["height_mm"]/1000)**2
    out = []

    def put(name, link, shape, mass, colour, kind="provisional", note="", group="lower"):
        row = cad.Solid(name, link, shape, kind, colour, mass, note)
        row.group = group
        out.append(row)

    def block(half, at, r=0.):
        b = cq.Workplane("XY").box(*(2*h for h in half))
        return (b.edges("|Z").fillet(min(r, .9*min(half[:2]))) if r else b).val().moved(cq.Location(cq.Vector(*map(float, at))))

    def hollow(half, at, wall, r=0.):
        return block(half, at, r).cut(block([h-wall for h in half], at, max(r-wall, 0)))

    def servo(name, joint, link, half, at):
        record = s(joint)
        put(f"{name} servo" if name else f"{joint} servo", link, block(half, at), record["mass_g"], "servo", "provisional" if record.get("concept") else "supplier", f"{size.servo_of(c, joint)} at its real size")

    # Head: half the weight in the shell and half in the screen and boards low down, which puts the middle at 0.4 of its height.
    w, d, h = sizes["head"]
    top = "neck" if "nod" in c["extras"] else "head"
    put("hair shell", "head", hollow((w/2, d/2, h/2), (0, 0, h/2), 2., .3*d), left*size.SPLIT["head"]/2, "hair", group="upper")
    put("screen and boards", "head", block((w*.33, 5, h*.2), (0, d/2-9, h*.3)), left*size.SPLIT["head"]/2, "board", group="upper")
    put("face", "head", block((w*.36, .4, h*.27), (0, d/2+.3, h*.33)), 0., "skin", "cosmetic", group="upper")
    for side, sg in SIDES:
        put(f"{side} eye", "head", block((h*.05, .4, h*.11), (sg*w*.19, d/2+.9, h*.38)), 0., "ink", "cosmetic", group="upper")
        put(f"{side} bow", "head", block((w*.15, 3, h*.08), (sg*w*.17, 0, h+h*.08)), 0., "bow", "cosmetic", group="upper")
    n = s("neck")["size_mm"]
    servo("neck", "neck", top, (n[0]/2, n[1]/2, n[2]/2), (0, -d*.1, (n[2]/2+2) if top == "head" else -n[2]/2))
    if top == "neck":
        servo("nod", "nod", "head", *drive_box(s("nod"), "x", (0, 0, s("nod")["size_mm"][1]/2)))

    # Torso.
    _, half, at = big["torso"]
    down = z["hip"]-z["shoulder"]
    put("torso shell", "torso", hollow(half, at, 2., 6.), left*size.SPLIT["torso"], "dark", group="upper")
    if c["battery_g"]:
        side_ = (c["battery_g"]/2.2*1000/2)**(1/3)              # 2.2 g per cm3, twice as wide as it is deep
        put("battery", "torso", block((side_, side_/2, side_/2), (0, -half[1]+side_/2+4, .4*down)), c["battery_g"], "battery", "supplier", "Size from its weight at 2.2 g/cm3", "electronics")
    for side, sg in SIDES:
        q = s("shoulder_pitch")["size_mm"]
        servo(f"{side} shoulder pitch", "shoulder_pitch", "torso", *drive_box(s("shoulder_pitch"), "x", (sg*(half[0]-q[2]/2), 8, -q[1]/2+6)))
        servo(f"{side} shoulder roll", "shoulder_roll", f"{side}_carrier", *drive_box(s("shoulder_roll"), "y", (0, 0, 0)))

        # Arms.
        a, r = c["arm_mm"]/2, c["arm_radius_mm"]
        arm = left*size.SPLIT["arms"]/2
        twist, wrist = "arm_twist" in c["extras"], "wrist" in c["extras"]
        if twist:
            put(f"{side} upper arm shell", f"{side}_upper", sd.capsule(r, 0, -a/2), .3*arm, "shell", group="upper")
            put(f"{side} lower upper arm shell", f"{side}_lower_upper", sd.capsule(r, 0, -a/2), .3*arm, "shell", group="upper")
            servo(f"{side} arm twist", "arm_twist", f"{side}_upper", [v/2 for v in s("arm_twist")["size_mm"]], (0, 0, -a/2))
        else:
            put(f"{side} upper arm shell", f"{side}_upper", sd.capsule(r, 0, -a), .6*arm, "shell", group="upper")
        servo(f"{side} elbow", "elbow", *big[f"{side} elbow drive"])
        put(f"{side} forearm", f"{side}_forearm", sd.capsule(r, 0, -(a-15 if wrist else a)), (.3 if wrist else .4)*arm, "shell", group="upper")
        if wrist:
            put(f"{side} hand", f"{side}_hand", sd.capsule(r, 0, -15), .1*arm, "shell", group="upper")
            servo(f"{side} wrist", "wrist", f"{side}_hand", *drive_box(s("wrist"), "x", (0, 0, 0)))

    if c["legs"] == "stand":
        f = robot.dims["foot"]
        for side, sg in SIDES:
            plate = block((f["x"][1]/2, (f["y"][1]-f["y"][0])/2, 4), (sg*f["x"][1]/2, sum(f["y"])/2, 4))
            put(f"{side} half of the stand", f"{side}_foot", sd.join(plate, block((4.5, 9, z["hip"]/2-4), (sg*4.5, sum(f["y"])/2, z["hip"]/2+4))), c["stand_g"]/2, "metal", note="Holds the bust until there are legs")
        return out

    # Legs.
    legs, share = left*size.SPLIT["legs"], size.LEG_SPLIT
    part = lambda name, link, half_, at_, mass, colour="printed", r=0.: put(name, link, block(half_, at_, r), mass, colour)
    linked = c["legs"] == "linked"
    if linked:
        waist, squat = s("waist")["size_mm"], s("squat")["size_mm"]
        servo("waist", "waist", "pelvis", (waist[1]/2, waist[2]/2, waist[0]/2), (0, 0, 0))
        servo("squat", "squat", "pelvis", (squat[2]/2, squat[1]/2, squat[0]/2), (0, 0, robot.joint("squat").at[2]))
        _, half, at = big["pelvis"]
        put("pelvis", "pelvis", hollow(half, at, SKIN), share["pelvis"]*legs, "printed")
        part("thighs", "thighs", (robot.dims["leg_x"], 3, 3), (0, 0, 0), .1*share["thigh"]*legs)
    else:
        part("pelvis", "torso", (robot.dims["leg_x"], 8, 4), (0, 0, down+2), share["pelvis"]*legs)
    for side, sg in SIDES:
        one = {k: v*legs/2 for k, v in share.items()}
        _, half, at = big[f"{side} thigh"]
        if linked:
            part(f"{side} thigh", "thighs", half, at, .8*one["thigh"])
            part(f"{side} knee plate", f"{side}_plate", (5, 5, GEAR/2+4), (0, 0, -GEAR/2), .1*one["thigh"])
        else:
            part(f"{side} thigh", f"{side}_thigh", half, at, one["thigh"])
            chain = [j for j in ("hip_yaw", "hip_roll", "hip_pitch", "bend") if j in size.LEGS[c["legs"]]]
            links = dict(hip_yaw="torso", hip_roll=f"{side}_yoke" if "hip_yaw" in chain else "torso", hip_pitch=f"{side}_hip", bend=f"{side}_hip")
            for j in chain:
                on = links[j]
                base = robot.origin[f"{side}_hip"]-robot.origin[on]
                q = s(j)["size_mm"]
                at_ = (0, 0, -q[1]/2+6) if j in ("hip_pitch", "bend") else (0, -q[2]/2, 6) if j == "hip_roll" else (0, 0, 14)
                servo(f"{side} {j.replace('_', ' ')}", j, on, *drive_box(s(j), "x" if j in ("hip_pitch", "bend") else "y", base+np.array(at_)))
            if "knee" in size.LEGS[c["legs"]]:
                q = s("knee")["size_mm"]
                servo(f"{side} knee", "knee", f"{side}_thigh", *drive_box(s("knee"), "x", (0, 0, -z["thigh"]+q[1]/2-6)))
            for j in ("ankle_pitch", "ankle_roll"):
                if j in size.LEGS[c["legs"]]:
                    q = s(j)["size_mm"]
                    servo(f"{side} {j.replace('_', ' ')}", j, f"{side}_ankle", *drive_box(s(j), "x" if j == "ankle_pitch" else "y", (0, 0 if j == "ankle_pitch" else -q[2]/2, q[1]/2-8)))
        _, half, at = big[f"{side} shin"]
        part(f"{side} shin", f"{side}_shin", half, at, one["shin"])
        _, half, at = big[f"{side} shoe"]
        part(f"{side} shoe", f"{side}_foot", (half[0], half[1], half[2]+.75), (at[0], at[1], at[2]-.75), one["foot"], "shoe", 6.)
    return out


def recentred(robot, table):
    """Feet or stand moved under the centre of mass at rest, which is what a builder would do. A drawn body stays as it is drawn."""
    if robot.dims.get("drawn"):
        return robot
    import mass
    r = copy.copy(robot)
    r.dims = dict(robot.dims)
    feet = sum(table["links"][f"{side}_foot"]["mass_g"] for side, _ in SIDES)
    y = float(mass.centre(robot, table, rb.rest(robot))[1])/(1-feet/table["total_g"])       # moving the feet moves the centre of mass a little too
    f = robot.dims["foot"]
    r.dims["foot"] = dict(f, y=(f["y"][0]+y, f["y"][1]+y))
    r.shapes, r.clear_of = shapes(r)
    return r

"""First-order numbers for any Kibi configuration, in a second, with no packages to install.

    python engine/sizing/size.py                                   every configuration in configs.json
    python engine/sizing/size.py linked ten                        just these
    python engine/sizing/size.py linked --try height_mm=325        a change next to the original
    python engine/sizing/size.py linked --try look=slim --try look=chibi servos.squat=SC09
                                                            two alternatives, the second with two changes
    python engine/sizing/size.py --draw kibi.svg                   also draw them to scale

It finds what cannot work before anyone draws or simulates it. It says nothing about motion, wobble, heat or fit in detail.
Lengths in mm, masses in g, torques in mN.m, angles in degrees.
"""
import argparse
import copy
import json
from math import acos, asin, atan, atan2, cos, degrees, hypot, radians, sin
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
DESIGN = HERE.parents[1]/"design"
PARTS = json.loads((DESIGN/"parts.json").read_text(encoding="utf-8"))
BOOK = json.loads((DESIGN/"configs.json").read_text(encoding="utf-8"))
SERVOS = PARTS["servos"]
G = 9.80665e-3                          # mN.m per g.mm

# Joints: name -> (servos in the whole robot, where they sit).
UPPER = {"neck": (1, "head"), "shoulder_pitch": (2, "torso"), "shoulder_roll": (2, "shoulder"), "elbow": (2, "elbow")}
EXTRAS = {"nod": (1, "head"), "arm_twist": (2, "elbow"), "wrist": (2, "hand"), "waist_turn": (1, "hip")}
# A joint without a servo of its own in configs.json uses this one. Every leg joint can fall back on "legs".
SAME_AS = {"shoulder_pitch": "shoulder", "shoulder_roll": "shoulder", "nod": "neck", "arm_twist": "elbow", "wrist": "elbow", "waist_turn": "shoulder"}
LEGS = {
    "stand": {},
    "linked": {"waist": (1, "hip"), "squat": (1, "hip")},
    "six": {"hip_roll": (2, "hip"), "bend": (2, "hip"), "ankle_roll": (2, "ankle")},
    "ten": {"hip_roll": (2, "hip"), "hip_pitch": (2, "hip"), "knee": (2, "knee"), "ankle_pitch": (2, "ankle"), "ankle_roll": (2, "ankle")},
}
LEGS["twelve"] = {"hip_yaw": (2, "hip"), **LEGS["ten"]}

# Everything except servos and battery (shell, frame, wiring, electronics) is taken to grow with the square of height.
# The 25 cm CAD gives 3.0 to 3.7 kg per square metre. Microban's published model gives about 4.2.
REST = (3000, 4300)
SPLIT = {"head": .37, "torso": .37, "arms": .09, "legs": .17}
ARM_SHELL = .18                         # g per mm of arm. 20 g on a 110 mm arm
REST_BEND = 12                          # thigh angle when standing
DIP = .04                               # a readable dip, as a share of height (10 mm at 250)
LOAD = 20                               # empty cup and cradle together
CUP = dict(near=55, far=90, down=35, direct=32, cradle=45)      # forward travel, height below shoulders, half the distance between palms
ELBOW = (10, 135)
# A lean of 5 deg is where a stance starts to look wrong and an ordinary table can slope 1.5 deg.
TIP_NEEDED = 6.5
# Dips and one-foot loads are short. Microban walks at 0.56 of stall by this same estimate, so 0.6 is allowed.
BRIEF = .6
RAISE_NEEDED = 90                       # upper arm level. The elbow does the rest of a wave. The old straight arm needed 120.


def merge(a, b):
    out = copy.deepcopy(a)
    for k, v in b.items():
        out[k] = {**out[k], **v} if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def load(name, changes=()):
    """One configuration as a full set of values. changes are texts like height_mm=325."""
    if name not in BOOK["configs"]:
        raise ValueError(f"No configuration called {name}. There are {', '.join(BOOK['configs'])}")
    c = merge(BOOK["base"], BOOK["configs"][name])
    for text in changes:
        key, sep, value = text.partition("=")
        if not sep:
            raise ValueError(f"Write a change as key=value, not {text}")
        try:
            value = json.loads(value)
        except ValueError:
            pass
        *path, last = key.split(".")
        if (path and path != ["servos"]) or (not path and last not in BOOK["base"]) or last == "servos":
            raise ValueError(f"Unknown setting {key}")
        (c["servos"] if path else c)[last] = value
    c["name"] = ", ".join([name, *changes])
    return check(c)


def check(c):
    """Refuse a configuration that does not make sense, so a typing mistake never turns into a number."""
    unknown = set(c)-set(BOOK["base"])-{"name", "why"}
    if unknown:
        raise ValueError(f"{c['name']}: unknown setting {', '.join(sorted(unknown))}")
    if c["legs"] not in LEGS:
        raise ValueError(f"{c['name']}: legs must be one of {', '.join(LEGS)}")
    look = BOOK["looks"].get(c["look"]) if isinstance(c["look"], str) else c["look"]
    if not isinstance(look, dict) or not all(isinstance(look.get(k), (int, float)) for k in ("head", "shoulder", "hip")):
        raise ValueError(f"{c['name']}: look must be one of {', '.join(BOOK['looks'])}, or give head, shoulder and hip as shares of height")
    if not 0 < look["hip"] < look["shoulder"] <= 1-look["head"] < 1:
        raise ValueError(f"{c['name']}: from the floor up, a look has hip, shoulder and then head")
    if not isinstance(c["extras"], list) or set(c["extras"])-set(EXTRAS):
        raise ValueError(f"{c['name']}: extras is a list with any of {', '.join(EXTRAS)}")
    joints = joints_of(c)
    wrong = set(c["servos"])-set(joints)-{"legs", "shoulder"}
    if wrong:
        raise ValueError(f"{c['name']}: no joint called {', '.join(sorted(wrong))} here")
    for j in joints:
        s = servo_of(c, j)
        if s not in SERVOS:
            raise ValueError(f"{c['name']}: {j} needs one of {', '.join(SERVOS)}, not {s}")
    for k in ("height_mm", "shoulder_span_mm", "hip_spacing_mm", "arm_mm", "arm_radius_mm", "battery_g"):
        if isinstance(c[k], bool) or not isinstance(c[k], (int, float)) or not 0 <= c[k] < 2000 or (c[k] == 0 and k != "battery_g"):
            raise ValueError(f"{c['name']}: {k} must be a positive number")
    if not (isinstance(c["foot_mm"], list) and len(c["foot_mm"]) == 2 and all(isinstance(v, (int, float)) and 0 < v < 2000 for v in c["foot_mm"])):
        raise ValueError(f"{c['name']}: foot_mm must be [length, width]")
    return c


def joints_of(c):
    return {**UPPER, **{j: EXTRAS[j] for j in c["extras"]}, **LEGS[c["legs"]]}


def servo_of(c, joint):
    """The servo named for a joint, or the one of its group."""
    return c["servos"].get(joint) or c["servos"].get("legs" if joint in LEGS[c["legs"]] else SAME_AS.get(joint))


def arm_pose(a, b, lateral, forward, down):
    """Shoulder pitch, outward roll and elbow bend that put the palm at a point, or None if it is out of reach."""
    k = (lateral**2+forward**2+down**2-a*a-b*b)/(2*a*b)
    if abs(k) > 1:
        return None
    bend = acos(k)
    along = a+b*cos(bend)
    if along <= 0 or abs(lateral) > along:
        return None
    out = asin(lateral/along)
    pitch = atan2(forward, down)-atan2(b*sin(bend), along*cos(out))
    return degrees(pitch), degrees(out), degrees(bend)


def reach(c):
    """Can the palms follow the cup, and how far must the shoulders turn inward for it?"""
    a = c["arm_mm"]/2
    half = c["shoulder_span_mm"]/2
    out = {}
    for grip in ("direct", "cradle"):
        poses = [arm_pose(a, a, CUP[grip]-half, y, CUP["down"]) for y in range(CUP["near"], CUP["far"]+1)]
        ok = all(p and ELBOW[0] <= p[2] <= ELBOW[1] for p in poses)
        out[grip] = dict(ok=ok, inward=max((-p[1] for p in poses if p), default=None))
    return out


def body(c):
    """Heights above the floor and the sizes the look implies."""
    h = c["height_mm"]
    look = c["look"] if isinstance(c["look"], dict) else BOOK["looks"][c["look"]]
    z = dict(crown=h, chin=h*(1-look["head"]), shoulder=h*look["shoulder"], hip=h*look["hip"], ankle=h*.045)
    top, lost = z["hip"], 0.
    if c["legs"] == "linked":           # the squat servo sits under the waist servo, and meshing knees use up 9 mm
        top -= (SERVOS[servo_of(c, "waist")]["size_mm"][0]+SERVOS[servo_of(c, "squat")]["size_mm"][0])/2+1.7
        lost = 9
    z["thigh"] = (top-z["ankle"]-lost)/2/cos(radians(REST_BEND))
    z["knee"] = z["ankle"]+z["thigh"]*cos(radians(REST_BEND))
    return z, dict(head=[1.2*h*look["head"], .8*h*look["head"], h*look["head"]])


def weigh(c, rest):
    """Total mass and height of its centre for one guess of everything that is not a servo or battery."""
    z, _ = body(c)
    r = rest*(c["height_mm"]/1000)**2
    at = dict(z, head=z["chin"]+.4*(z["crown"]-z["chin"]), torso=z["hip"]*.4+z["shoulder"]*.6, elbow=z["shoulder"]-c["arm_mm"]/2,
              hand=z["shoulder"]-c["arm_mm"], arms=z["shoulder"]-c["arm_mm"]/3, legs=z["hip"]*.45)
    rows = [(r*share, at[k]) for k, share in SPLIT.items() if k != "legs" or LEGS[c["legs"]]]
    rows += [(n*SERVOS[servo_of(c, j)]["mass_g"], at[place]) for j, (n, place) in joints_of(c).items()]+[(c["battery_g"], at["torso"])]
    total = sum(w for w, _ in rows)
    return total, sum(w*h for w, h in rows)/total


def arm_torque(length, elbow_g, shell_g, tip_g):
    """At the shoulder with the arm straight out: a weight at the elbow, an even shell and a weight in the hand."""
    return G*length*(elbow_g/2+shell_g/2+tip_g)


def knee_out(thigh, dip=0):
    """How far a bent knee sticks out in front of the hip. The weight pulls on this lever."""
    return thigh*sin(acos(max(0, cos(radians(REST_BEND))-dip/(2*thigh))))


def raise_angle(edge, over, radius, arm):
    """How high a straight arm lifts sideways before it meets the lower corner of the head. 0 is hanging down."""
    corner = hypot(edge, over)
    return 180. if over <= 0 or corner >= arm else 90+degrees(atan2(edge, over)-asin(min(1, radius/corner)))


def study(c):
    """Every number for one configuration, and in stops everything that rules it out."""
    z, sizes = body(c)
    light, heavy = (weigh(c, r) for r in REST)
    mass, com = heavy
    legs = LEGS[c["legs"]]
    r = dict(name=c["name"], config=c, heights=z, sizes=sizes, mass_g=(light[0], mass), com_mm=com, reach=reach(c), loads=[], stops=[])
    stop = r["stops"].append

    # Arms: straight out, holding the cup.
    a = c["arm_mm"]/2
    at = lambda place: sum(n/2*SERVOS[servo_of(c, j)]["mass_g"] for j, (n, where) in joints_of(c).items() if where == place)
    elbow_g, shell, tip_g = at("elbow"), ARM_SHELL*c["arm_mm"], at("hand")+LOAD

    def add(joint, pose, torque, brief=False):
        s = servo_of(c, joint)
        limit = SERVOS[s]["stall"]*BRIEF if brief else SERVOS[s]["rated"]
        r["loads"].append(dict(joint=joint, pose=pose, torque=torque, servo=s, brief=brief, limit=limit))
        if torque > limit:
            stop(f"{joint.replace('_', ' ')} needs {torque:.0f} mN·m {pose}. {s} should stay under {limit:.0f}")

    for joint in ("shoulder_pitch", "shoulder_roll"):
        add(joint, "with the arm straight out holding the cup", arm_torque(2*a, elbow_g, shell, tip_g))
    add("elbow", "with the forearm level holding the cup", arm_torque(a, 0, shell/2, tip_g))

    # Legs: the whole weight on bent knees, on two feet and then on one.
    thigh, spacing, dip = z["thigh"], c["hip_spacing_mm"], DIP*c["height_mm"]
    weight = G*mass
    if c["legs"] == "linked":               # one servo carries both legs, and each half of them turns with it
        add("squat", "standing", weight*2*knee_out(thigh))
        add("squat", f"in a {dip:.0f} mm dip", weight*2*knee_out(thigh, dip), True)
        add("waist", "with three quarters of the weight on one foot", weight*spacing/4)
    elif legs:
        joint, turns = ("bend", 2) if "bend" in legs else ("knee", 1)       # a linked leg turns hip and ankle with the knee
        add(joint, "standing", weight/2*turns*knee_out(thigh))
        add(joint, f"in a {dip:.0f} mm dip", weight/2*turns*knee_out(thigh, dip), True)
        add(joint, "on one foot", weight*turns*knee_out(thigh), True)
        add("hip_roll", "on one foot", weight*spacing/2, True)

    # Room for the servos.
    if legs and thigh < 15:
        stop(f"only {thigh:.0f} mm is left for each thigh")
    if legs and c["legs"] != "linked":
        long = max(SERVOS[servo_of(c, j)]["size_mm"][1] for j in legs)
        deep = max(SERVOS[servo_of(c, j)]["size_mm"][2] for j in legs)
        if thigh < long+6:
            stop(f"thigh is {thigh:.0f} mm and needs {long+6:.0f} mm to hold its servo")
        if spacing < deep+11:
            stop(f"legs collide: hips are {spacing:.0f} mm apart and need {deep+11:.0f} mm")
    if legs:
        wide = spacing+c["foot_mm"][1]
        if wide > sizes["head"][0]:
            stop(f"feet are {wide:.0f} mm wide together, wider than the {sizes['head'][0]:.0f} mm head")
        if c["foot_mm"][1] > spacing:
            stop("feet overlap")

    # Balance, with the feet centred under the body at rest.
    length = c["foot_mm"][0]
    pose = arm_pose(a, a, CUP["cradle"]-c["shoulder_span_mm"]/2, CUP["far"], CUP["down"])
    out = CUP["far"] if pose else c["arm_mm"]
    elbow_y = a*sin(radians(pose[0])) if pose else a
    # Two arms, and one cup between them. The shell's middle is near the elbow.
    forward = (2*(elbow_g*elbow_y+shell*(elbow_y+out/2)/2+at("hand")*out)+LOAD*out)/(mass+LOAD)
    if legs:
        r["tip_rest"] = degrees(atan(length/2/com))
        r["tip_offer"] = degrees(atan((length/2-forward)/com))
        if r["tip_offer"] < TIP_NEEDED:
            stop(f"tips forward at {r['tip_offer']:.1f}° while offering the cup. {TIP_NEEDED}° is wanted")

    # Arms around the head, and hands to the cup.
    edge, over = z["chin"]-z["shoulder"], sizes["head"][0]/2-c["shoulder_span_mm"]/2
    r["raise_deg"] = raise_angle(edge, over, c["arm_radius_mm"], c["arm_mm"])
    if r["raise_deg"] < RAISE_NEEDED:
        stop(f"arm meets the head at {r['raise_deg']:.0f}°, before it is level")
    if not r["reach"]["cradle"]["ok"]:
        stop("arms cannot hold the cup out, even in a cradle")

    count = {}
    for j, (n, _) in joints_of(c).items():
        count[servo_of(c, j)] = count.get(servo_of(c, j), 0)+n
    r["servos"], r["servo_count"] = count, sum(count.values())
    r["servo_cad"] = sum(n*SERVOS[s]["usd"] for s, n in count.items())*PARTS["usd_cad"]
    if len({SERVOS[s]["bus"] for s in count}) > 1:
        stop("mixes two kinds of servo bus, which need separate electronics")
    return r


def worst(r, joints):
    rows = [x for x in r["loads"] if x["joint"] in joints]
    return max(rows, key=lambda x: x["torque"]/x["limit"]) if rows else None


def table(results):
    head = "| | "+" | ".join(r["name"] for r in results)+" |"
    lines = [head, "| --- |"+" ---: |"*len(results)]
    row = lambda name, f: lines.append(f"| {name} | "+" | ".join(f(r) for r in results)+" |")

    def load_cell(joints):
        def cell(r):
            x = worst(r, joints)
            return "–" if x is None else f"{x['torque']:.0f} of {x['limit']:.0f} mN·m{' ✕' if x['torque'] > x['limit'] else ''}"
        return cell
    row("Height, look", lambda r: f"{r['config']['height_mm']:.0f} mm, {r['config']['look'] if isinstance(r['config']['look'], str) else 'own'}")
    row("Servos", lambda r: " + ".join(f"{n} {s}" for s, n in sorted(r["servos"].items())))
    row("Servos alone", lambda r: f"CA${r['servo_cad']:.0f}")
    row("Mass", lambda r: f"{r['mass_g'][0]/10:.0f}0 to {r['mass_g'][1]/10:.0f}0 g")
    row("Hardest arm load, of what its servo allows", load_cell(("shoulder_pitch", "shoulder_roll", "elbow")))
    row("Hardest knee load", load_cell(("squat", "bend", "knee")))
    row("Hardest sideways load", load_cell(("waist", "hip_roll")))
    row("Tips forward at rest / offering a cup", lambda r: f"{r['tip_rest']:.1f}° / {r['tip_offer']:.1f}°" if "tip_rest" in r else "on a stand")
    row("Arm raise before it meets the head", lambda r: f"{r['raise_deg']:.0f}°")
    row("Shoulder turn-in for a cup, direct / cradle", lambda r: " / ".join("out of reach" if not r["reach"][g]["ok"] else f"{max(0, r['reach'][g]['inward']):.0f}°" for g in ("direct", "cradle")))
    row("Verdict", lambda r: "nothing rules it out" if not r["stops"] else f"{len(r['stops'])} problem{'s' if len(r['stops']) > 1 else ''}")
    for r in results:
        if r["stops"]:
            lines += ["", f"**{r['name']}**"]+[f"- {s[0].upper()+s[1:]}." for s in r["stops"]]
    return "\n".join(lines)


def main(argv=None):
    p = argparse.ArgumentParser(description="First-order numbers for Kibi configurations")
    p.add_argument("names", nargs="*", help="configurations to show, all of them by default")
    p.add_argument("--try", dest="tries", action="append", nargs="+", default=[], metavar="KEY=VALUE", help="show each configuration again with these changes. Repeat for more alternatives")
    p.add_argument("--draw", type=Path, metavar="FILE.svg", help="also save a front view of each")
    a = p.parse_args(argv)
    try:
        names = a.names or list(BOOK["configs"])
        cases = [c for n in names for c in [load(n)]+[load(n, t) for t in a.tries]]
    except (ValueError, TypeError) as e:
        p.error(str(e))
    results = [study(c) for c in cases]
    print(table(results))
    if a.draw:
        import draw
        a.draw.write_text(draw.svg(results), encoding="utf-8")


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

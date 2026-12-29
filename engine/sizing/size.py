"""First-order numbers for any Kibi configuration, in a second, with no packages to install.

    python engine/sizing/size.py                                   every configuration in design/configs.json
    python engine/sizing/size.py linked ten                        just these
    python engine/sizing/size.py linked --try height_mm=325        a change next to the original
    python engine/sizing/size.py linked --try look=slim --try look=chibi servos.squat=SC09
                                                            two alternatives, the second with two changes
    python engine/sizing/size.py linked six --grid look=slim/middle height_mm=325/350/375
                                                            every combination, best first
    python engine/sizing/size.py linked --needs                    what a drive has to do at each joint
    python engine/sizing/size.py --draw kibi.svg                   also draw them to scale

Every number that is not known exactly is worked out over its whole range, and a verdict says how sure it is:

    ruled out       a requirement fails across the whole range
    in doubt        a requirement fails in part of the range
    not ruled out   no requirement here fails. It does not mean that the idea works

A list of what nobody has shown yet comes with each. Motion, wobble, heat, wear and the fit of real parts are not checked here.
Lengths in mm, masses in g, torques in mN.m, angles in degrees.
"""
import argparse
import copy
from dataclasses import dataclass
from itertools import product
import json
from math import acos, asin, atan, atan2, cos, degrees, hypot, radians, sin, tan
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
DESIGN = HERE.parents[1]/"design"
PARTS = json.loads((DESIGN/"parts.json").read_text(encoding="utf-8"))
BOOK = json.loads((DESIGN/"configs.json").read_text(encoding="utf-8"))
TRIALS = json.loads((DESIGN/"trials.json").read_text(encoding="utf-8"))
POWER = json.loads((DESIGN/"power.json").read_text(encoding="utf-8"))
HANDS = tuple(json.loads((DESIGN/"hands"/"hands.json").read_text(encoding="utf-8"))["kinds"])        # what a drawn arm can end in
RODS = json.loads((DESIGN/"legs"/"legs.json").read_text(encoding="utf-8"))                            # the legs of a drawn body that are moved by cranks and rods
ARMS = json.loads((DESIGN/"arms"/"arms.json").read_text(encoding="utf-8"))                            # the arms of a drawn body, their wrists and how far they turn
JOBS, GATES = TRIALS["trials"], TRIALS["gates"]         # the poses that every body has to take, and what counts as passing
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

# What we don't know, as the lowest and highest credible value. Every verdict is worked out for each combination.
RANGE = dict(
    # Shell, frame, wiring and electronics in g per square metre of height. The 25 cm CAD gives 3000 to 3700, Microban's published model about 4200.
    rest=(3000, 4300),
    # The height of the centre of mass, next to this tool's own answer. The three bodies drawn in CAD came out 0.95 to 1.05 of it.
    com=(.94, 1.06),
    # Arm shell in g per mm. The middle is 20 g on a 110 mm arm.
    shell=(.14, .22),
    # How far in mm the feet stand behind or in front of the hips to be under the centre of mass. The blocks need 2 mm.
    ahead=(-3, 3))
SPLIT = {"head": .37, "torso": .37, "arms": .09, "legs": .17}
LEG_SPLIT = {"pelvis": .15, "thigh": .30, "shin": .25, "foot": .30}
REST_BEND = 12                          # thigh angle when standing
DIP = max(v for _, v in JOBS["bend"]["depth_share"])            # a readable dip, as a share of height
LOAD = JOBS["offer"]["cup_g"]           # empty cup and cradle together
CUP = dict(near=JOBS["offer"]["near_mm"], far=JOBS["offer"]["far_mm"], down=JOBS["offer"]["down_mm"], **{k: v/2 for k, v in JOBS["offer"]["between_palms_mm"].items()})
HANG = max(JOBS["hello"]["right_side"][0][1], 0)                # how far the arms hang off the body in the written trials. Each body has its own hang_deg
STRAIGHT = 10                           # an elbow bent less than this has no room left to correct the hand
# A lean of 5 deg is where a stance starts to look wrong and an ordinary table can slope 1.5 deg.
TIP_NEEDED = 6.5
SHARE = JOBS["shift"]["sway_share"]     # weight on one foot when Kibi shifts over
# Dips and one-foot loads are short. Microban walks at 0.56 of stall by this same estimate, so 0.6 is allowed.
BRIEF = .6
HEAD_GAP = GATES["head_gap_mm"]["value"]
RAISE_NEEDED = max(v for _, v in JOBS["hello"]["right_side"])   # upper arm level. The elbow does the rest of a wave
SPARE = 2.                              # deg by which free play and zeroing can shift a joint away from the angle worked out here
LEVELS = ("ruled out", "in doubt", "not ruled out")


def merge(a, b):
    out = copy.deepcopy(a)
    for k, v in b.items():
        out[k] = {**out[k], **v} if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def load(name, changes=()):
    """One configuration as a full set of values. changes are texts like height_mm=325."""
    if name not in BOOK["configs"]:
        raise ValueError(f"No configuration called {name}. There are {', '.join(BOOK['configs'])}")
    own, seen = dict(BOOK["configs"][name]), [name]
    while "like" in own:                                        # one that is like another one only says what is different
        other = own.pop("like")
        if other not in BOOK["configs"]:
            raise ValueError(f"{seen[-1]} is like {other}, and there is no configuration called that")
        if other in seen:
            raise ValueError(f"{name} is like itself, by way of {', '.join(seen[1:]+[other])}")
        seen.append(other)
        own = merge(BOOK["configs"][other], own)
    c = merge(BOOK["base"], own)
    for text in changes:
        key, sep, value = text.partition("=")
        if not sep:
            raise ValueError(f"Write a change as key=value, not {text}")
        try:
            value = json.loads(value)
        except ValueError:
            pass
        if key == "without" and isinstance(value, str):
            value = [v.strip() for v in value.split(",") if v.strip()]
        *path, last = key.split(".")
        if (path and path not in (["servos"], ["limits"], ["control"], ["moves"], ["hands"], ["arms"], ["wrists"])) or (not path and last not in BOOK["base"]) or last in ("servos", "limits", "control", "moves"):
            raise ValueError(f"Unknown setting {key}")
        if key in ("hands", "arms", "wrists") and not isinstance(value, dict):
            value = dict.fromkeys(("right", "left"), value)     # one word for both sides
        (c[path[0]] if path else c)[last] = value
    c["name"] = ", ".join([name, *changes])
    return check(c)


MOVES = {"wave_out_deg": (0, 45), "palms_mm": (40, 200), "wave_turn_deg": (-90, 90)}       # how one body may do its moves: the wave leaning away from the head, the hands further apart, and the palm turned to the person while it waves


def own_move(c, joint, angle):
    """An angle of the written greeting as this body does it: with its own way of hanging the arms, and its own wave."""
    if joint == "shoulder_roll" and angle == HANG:
        return c["hang_deg"]
    return angle-c["moves"].get("wave_out_deg", 0) if joint == "elbow" and angle >= JOBS["hello"]["wave"]["low"] else angle


def palm_out(c, grip=None):
    """How far each palm is from the middle when the cup is held, in mm."""
    return CUP[grip] if grip else c["moves"]["palms_mm"]/2 if "palms_mm" in c["moves"] else CUP[c["grip"]]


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
    if c["body"] not in ("blocks", "drawn"):
        raise ValueError(f"{c['name']}: body is blocks or drawn")
    if not all(isinstance(c[k], list) for k in ("without", "add")) or not all(isinstance(v, dict) for v in c["add"]):
        raise ValueError(f"{c['name']}: without is a list of module names, and add is a list of parts")
    if c["body"] == "blocks" and (c["without"] or c["add"]):
        raise ValueError(f"{c['name']}: only a drawn body has modules to leave out or parts to add")
    if not isinstance(c["hands"], dict) or set(c["hands"]) != {"right", "left"}:
        raise ValueError(f"{c['name']}: hands is one word for both sides, or hands.right and hands.left")
    for side, kind in c["hands"].items():
        if kind not in HANDS:
            raise ValueError(f"{c['name']}: the {side} hand can be {', '.join(HANDS)}, not {kind}")
        if kind != "mitten" and c["body"] == "blocks":
            raise ValueError(f"{c['name']}: only a drawn body has hands to choose from")
    check_arms(c)
    check_legs(c)
    if isinstance(c["hang_deg"], bool) or not isinstance(c["hang_deg"], (int, float)) or not 0 <= c["hang_deg"] <= 45:
        raise ValueError(f"{c['name']}: hang_deg is how far the arms hang out, from 0 to 45")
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
    for k in ("height_mm", "shoulder_span_mm", "hip_spacing_mm", "arm_mm", "arm_radius_mm", "battery_g", "stand_g"):
        if isinstance(c[k], bool) or not isinstance(c[k], (int, float)) or not 0 <= c[k] < 2000 or (c[k] == 0 and k != "battery_g"):
            raise ValueError(f"{c['name']}: {k} must be a positive number")
    if c["supply"] is not None and c["supply"] not in POWER["supplies"]:
        raise ValueError(f"{c['name']}: supply must be null or one of {', '.join(POWER['supplies'])}, from design/power.json")
    if isinstance(c["battery_cells"], bool) or c["battery_cells"] not in (1, 2, 3, 4):
        raise ValueError(f"{c['name']}: battery_cells is 1 to 4 cells in a row")
    pair = lambda v: isinstance(v, list) and len(v) == 2 and all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in v)
    for k in ("foot_mm", "stand_mm"):
        if not pair(c[k]) or not all(0 < v < 2000 for v in c[k]):
            raise ValueError(f"{c['name']}: {k} must be [length, width]")
    if not isinstance(c["moves"], dict) or set(c["moves"])-set(MOVES) or not all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in c["moves"].values()):
        raise ValueError(f"{c['name']}: moves can hold {' and '.join(MOVES)}, each a number")
    if not all(MOVES[k][0] <= v <= MOVES[k][1] for k, v in c["moves"].items()):
        raise ValueError(f"{c['name']}: moves go from "+", ".join(f"{lo} to {hi} for {k}" for k, (lo, hi) in MOVES.items()))
    if c["moves"].get("wave_turn_deg") and c["wrists"]["right"] != "turn":
        raise ValueError(f"{c['name']}: moves.wave_turn_deg turns the palm to the person during the wave, and that takes wrists.right=turn. Set moves.wave_turn_deg=0 without it")
    if c["grip"] not in JOBS["offer"]["between_palms_mm"]:
        raise ValueError(f"{c['name']}: grip must be one of {', '.join(JOBS['offer']['between_palms_mm'])}")
    known = {"wrist_turn"} | set(UPPER) | set(EXTRAS) | {j for legs in LEGS.values() for j in legs}
    if not isinstance(c["limits"], dict) or set(c["limits"])-known:
        raise ValueError(f"{c['name']}: limits are given per joint, such as limits.shoulder_roll=[-16,126]")
    if not isinstance(c["control"], dict) or not all(isinstance(v, (int, float, bool)) for v in c["control"].values()):
        raise ValueError(f"{c['name']}: control holds settings of the balance controller, such as control.roll_p=0.3")
    for j, v in c["limits"].items():
        if not pair(v) or not -180 <= v[0] < v[1] <= 180:
            raise ValueError(f"{c['name']}: the limits of {j} must be [lowest, highest] in degrees")
    missing = set(joints)-set(c["limits"])
    if missing:
        raise ValueError(f"{c['name']}: no limits for {', '.join(sorted(missing))}")
    return c


def check_legs(c):
    """The way the servos of a drawn body move its legs. What does not go together says why."""
    bad = lambda text: ValueError(f"{c['name']}: {text}")
    if c["leg_drive"] not in ("direct", "rods"):
        raise bad(f"leg_drive is direct, with a servo on every joint, or rods, not {c['leg_drive']}")
    if c["leg_drive"] == "direct":
        return
    if c["body"] != "drawn" or c["legs"] != "ten":
        raise bad("only a drawn body with legs=ten can have leg_drive=rods")
    for j in LEGS["ten"]:
        if servo_of(c, j) != "STS3032":
            raise bad(f"the legs with rods are drawn around STS3032 servos, so {j} cannot have {servo_of(c, j)}")
        low, high = RODS["limits"][j]
        if c["limits"][j][0] < low or c["limits"][j][1] > high:
            raise bad(f"{j} of a leg with rods turns from {low:g} to {high:g} deg, so its limits cannot be {c['limits'][j][0]:g} to {c['limits'][j][1]:g}")
    if c["hip_spacing_mm"] != RODS["place"]["hip_spacing"]:
        raise bad(f"the rods of the hips pass the battery box where the hips are {RODS['place']['hip_spacing']:g} mm apart, not {c['hip_spacing_mm']:g}")
    if list(c["foot_mm"]) != RODS["foot"]["size"]:
        raise bad(f"the shoe of a leg with rods is {RODS['foot']['size'][0]:g} x {RODS['foot']['size'][1]:g} mm")


def check_arms(c):
    """The arms and wrists of a drawn body. What does not go together says why."""
    bad = lambda text: ValueError(f"{c['name']}: {text}")
    for key in ("arms", "wrists"):
        if not isinstance(c[key], dict) or set(c[key]) != {"right", "left"}:
            raise bad(f"{key} is one word for both sides, or {key}.right and {key}.left")
    for side in ("right", "left"):
        arm, wrist = c["arms"][side], c["wrists"][side]
        if arm not in ARMS["arms"]:
            raise bad(f"the {side} arm can be {', '.join(ARMS['arms'])}, not {arm}")
        angle = not isinstance(wrist, (bool, str)) and isinstance(wrist, (int, float))
        if not angle and wrist not in ARMS["wrists"]:
            raise bad(f"the {side} wrist can be {', '.join(ARMS['wrists'])} or an angle in deg at which it is set by hand, not {wrist}")
        if (arm, wrist) != ("fork", "fixed") and c["body"] == "blocks":
            raise bad("only a drawn body has arms and wrists to choose from. For blocks there is extras=[\"wrist\"], which bends across the forearm")
        if arm == "fork" and wrist != "fixed":
            raise bad(f"the fork arm keeps its hand where it is, because its elbow servo fills the forearm where a turning wrist has its bearings and its servo. Use arms.{side}=geared")
        if arm == "fork":
            continue
        step = 360/ARMS["wrist"]["teeth"][1]
        if angle and (wrist % step or abs(wrist) > ARMS["limits"]["wrist_turn"][1]):
            raise bad(f"a wrist that is set by hand clicks every {step:g} deg, up to {ARMS['limits']['wrist_turn'][1]:g} deg to both sides, so the {side} one cannot be at {wrist:g}")
        for j in ("shoulder_roll", "elbow"):
            if servo_of(c, j) != "STS3032":
                raise bad(f"the geared arm is drawn around two STS3032 side by side, so {j} cannot have {servo_of(c, j)} there")
        if c["arm_mm"] != 110:
            raise bad(f"the geared arm is drawn 110 mm long, not {c['arm_mm']:g}")
        for j, (low, high) in ARMS["limits"].items():
            if c["limits"][j][0] < low or c["limits"][j][1] > high:
                raise bad(f"{j} of a geared arm turns from {low:g} to {high:g} deg, so its limits cannot be {c['limits'][j][0]:g} to {c['limits'][j][1]:g}")


def joints_of(c):
    return {**UPPER, **{j: EXTRAS[j] for j in c["extras"]}, **LEGS[c["legs"]]}


def servo_of(c, joint):
    """The servo named for a joint, or the one of its group."""
    return c["servos"].get(joint) or c["servos"].get("legs" if joint in LEGS[c["legs"]] else SAME_AS.get(joint))


def arrives(c, joint):
    """How many times the torque of its servo a joint gets at least. A rod in between makes that more than one, less what its ends lose."""
    if c.get("leg_drive") != "rods" or RODS["leverage"].get(joint, 1.) == 1.:
        return 1.
    return RODS["leverage"][joint]*RODS[RODS[joint].get("end", "ball")]["efficiency"]


def share(c, joint):
    """The share of its stall torque that a servo is allowed to give. Rods set a limit."""
    return RODS["torque_share"].get(joint, 1.) if c.get("leg_drive") == "rods" else 1.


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


def reach(c, grip=None):
    """Can the palms follow the cup, and what range does each arm joint have to turn through for it?"""
    a = c["arm_mm"]/2
    poses = [arm_pose(a, a, palm_out(c, grip)-c["shoulder_span_mm"]/2, y, CUP["down"]) for y in range(CUP["near"], CUP["far"]+1)]
    if not all(poses):
        return dict(ok=False, why="out of reach")
    pitch, out, bend = ((min(v), max(v)) for v in zip(*poses))
    return dict(ok=bend[0] >= STRAIGHT, why="" if bend[0] >= STRAIGHT else "the elbow would be almost straight", shoulder_pitch=pitch, shoulder_roll=out, elbow=bend, inward=max(0., -out[0]))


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


def pieces(c, rest):
    """(g, height above the floor) of everything, for one guess of what is neither servo nor battery."""
    z, _ = body(c)
    r = rest*(c["height_mm"]/1000)**2
    at = dict(z, head=z["chin"]+.4*(z["crown"]-z["chin"]), torso=z["hip"]*.4+z["shoulder"]*.6, elbow=z["shoulder"]-c["arm_mm"]/2,
              hand=z["shoulder"]-c["arm_mm"], arms=z["shoulder"]-c["arm_mm"]/3, legs=z["hip"]*.45)
    rows = [(r*share, at[k]) for k, share in SPLIT.items() if k != "legs" or LEGS[c["legs"]]]
    return rows+[(n*SERVOS[servo_of(c, j)]["mass_g"], at[place]) for j, (n, place) in joints_of(c).items()]+[(c["battery_g"], at["torso"])]


def weigh(c, rest):
    """Total mass and height of its centre for one guess of everything that is not a servo or battery."""
    rows = pieces(c, rest)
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


def under_head(c, z, head):
    """The room in mm between a level upper arm and the head above it, and how much of it goes if the arm sits SPARE too high.
    The head reaches furthest over the arm when it is turned."""
    turn = radians(max(v for t in ("hello", "offer") for _, v in JOBS[t]["yaw"]))
    over = head[0]/2*cos(turn)+head[1]/2*sin(turn)-c["shoulder_span_mm"]/2
    return z["chin"]-z["shoulder"]-c["arm_radius_mm"], max(0., over)*sin(radians(SPARE))


@dataclass
class Need:
    """One requirement at one guess. say has {} where the value goes."""
    say: str
    value: float
    limit: float
    unit: str = ""
    least: bool = False             # the value must be at least the limit, not at most
    spare: float = 0.               # how far the value itself may be off, on top of the ranges
    joint: str = ""
    brief: bool = False
    digits: int = 0


def movement(c, z, guess):
    """The range in deg that every joint has to turn through for the greeting, the offer, a dip and shifting weight."""
    peak = lambda k, *trials: [v for t in trials for _, v in JOBS[t].get(k, [])]
    hand = reach(c)
    out = {"neck": (0., max(peak("yaw", "hello", "offer")))}
    for joint, track in (("shoulder_pitch", "right_front"), ("shoulder_roll", "right_side"), ("elbow", "right_elbow")):
        seen = [own_move(c, joint, v) for v in peak(track, "hello")]+(list(hand[joint]) if hand["ok"] else [])
        out[joint] = min(seen), max(seen)
    if not LEGS[c["legs"]]:
        return out
    bend = [degrees(acos(max(0, cos(radians(REST_BEND))-d*c["height_mm"]/(2*z["thigh"])))) for d in (0, DIP)]
    if c["legs"] == "linked":
        # The torso leans over the standing foot, until the whole weight has moved far enough.
        rows = pieces(c, guess["rest"])
        above = sum(w*(h*guess["com"]-z["hip"]) for w, h in rows if h > z["hip"])
        shift = (SHARE-.5)*c["hip_spacing_mm"]*sum(w for w, _ in rows)
        lean = degrees(asin(min(1., shift/above))) if above > 0 else 90.
        out.update(waist=(-lean, lean), squat=tuple(bend))
    else:
        one_foot = degrees(atan(c["hip_spacing_mm"]/2/(z["hip"]-z["ankle"])))
        out.update(hip_roll=(-one_foot, one_foot), ankle_roll=(-one_foot, one_foot))
        out.update({"bend": tuple(bend)} if c["legs"] == "six" else dict(hip_pitch=tuple(bend), knee=(2*bend[0], 2*bend[1]), ankle_pitch=tuple(bend)))
    return out


def demands(c, guess):
    """Every requirement for one guess of what we don't know. The list has the same order for every guess."""
    z, sizes = body(c)
    mass, com = weigh(c, guess["rest"])
    com *= guess["com"]
    legs, joints = LEGS[c["legs"]], joints_of(c)
    out = []

    # Joint limits.
    turns = movement(c, z, guess)
    for joint, (low, high) in turns.items():
        name, (lowest, highest) = joint.replace("_", " "), c["limits"][joint]
        if -low == high and -lowest == highest:
            out.append(Need(f"{name} has to turn {{}} to each side, and its limit is {highest:.0f}°", high, highest, "°", spare=SPARE, joint=joint))
            continue
        inward, outward = ("inward", "outward") if joint == "shoulder_roll" else ("back", "forward") if joint in ("shoulder_pitch", "hip_pitch", "ankle_pitch") else ("one way", "the other way")
        out += [Need(f"{name} has to turn {{}} {inward}, and its limit is {-lowest:.0f}°", -low, -lowest, "°", spare=SPARE, joint=joint),
                Need(f"{name} has to turn {{}} {outward}, and its limit is {highest:.0f}°", high, highest, "°", spare=SPARE, joint=joint)]

    # Arms: straight out, holding the cup.
    a = c["arm_mm"]/2
    at = lambda place: sum(n/2*SERVOS[servo_of(c, j)]["mass_g"] for j, (n, where) in joints.items() if where == place)
    elbow_g, shell, tip_g = at("elbow"), guess["shell"]*c["arm_mm"], at("hand")+LOAD

    def add(joint, pose, torque, brief=False):
        s = servo_of(c, joint)
        limit = arrives(c, joint)*(min(BRIEF, share(c, joint))*SERVOS[s]["stall"] if brief else SERVOS[s]["rated"])
        out.append(Need(f"{joint.replace('_', ' ')} needs {{}} {pose}, and {s} should stay under {limit:.0f}", torque, limit, " mN·m", joint=joint, brief=brief))

    for joint in ("shoulder_pitch", "shoulder_roll"):
        add(joint, "with the arm straight out holding the cup", arm_torque(2*a, elbow_g, shell, tip_g))
    for joint in ("elbow", "arm_twist"):
        if joint in joints:
            add(joint, "with the forearm level holding the cup", arm_torque(a, 0, shell/2, tip_g))
    if "wrist" in joints:
        add("wrist", "holding the cup 30 mm out", G*30*LOAD)
    if "nod" in joints:
        head = guess["rest"]*(c["height_mm"]/1000)**2*SPLIT["head"]+sum(n*SERVOS[servo_of(c, j)]["mass_g"] for j, (n, where) in joints.items() if where == "head")
        most = max(abs(v) for v in c["limits"]["nod"])
        add("nod", f"with the head tipped {most:.0f}°", G*head*.4*(z["crown"]-z["chin"])*sin(radians(most)))

    # Legs: the whole weight and the cup on bent knees, on two feet and then on one.
    thigh, spacing, dip = z["thigh"], c["hip_spacing_mm"], DIP*c["height_mm"]
    length, width = c["foot_mm"]
    weight = G*(mass+LOAD)
    frame = guess["rest"]*(c["height_mm"]/1000)**2*SPLIT["legs"]
    feet = frame*LEG_SPLIT["foot"]+sum(n*SERVOS[servo_of(c, j)]["mass_g"] for j, (n, where) in joints.items() if where == "ankle")
    shins, thighs = frame*LEG_SPLIT["shin"], frame*LEG_SPLIT["thigh"]
    # One leg that carries a share of the weight. Its own foot and shin rest on the floor, so they don't load the knee.
    # A linked leg turns hip, knee and ankle together, which moves the foot twice as far and keeps it level.
    linked_leg = lambda out, share: G*out*(2*share*(mass+LOAD)-feet-.75*shins-.25*thighs)
    free_knee = lambda out, share: weight*share*(out+guess["ahead"])-G*out*(feet/2+shins/4)
    if c["legs"] == "linked":               # one servo carries both legs
        add("squat", "standing", 2*linked_leg(knee_out(thigh), .5))
        add("squat", f"in a {dip:.0f} mm dip", 2*linked_leg(knee_out(thigh, dip), .5), True)
        add("waist", f"with {SHARE:.0%} of the weight on one foot", weight*(SHARE-.5)*spacing)
    elif legs:
        joint, carry = ("bend", linked_leg) if "bend" in legs else ("knee", free_knee)
        add(joint, "standing", carry(knee_out(thigh), .5))
        add(joint, f"in a {dip:.0f} mm dip", carry(knee_out(thigh, dip), .5), True)
        add(joint, "on one foot", carry(knee_out(thigh), 1.), True)
        add("hip_roll", "on one foot", weight*spacing/2, True)
        add("ankle_roll", "at the edge of one foot", weight*width/2, True)
        if "ankle_pitch" in legs:
            add("ankle_pitch", "pushing back from the toes", weight/2*length/2, True)

    # Room for the servos.
    if legs:
        out.append(Need("the thigh is {} long and has to be 15 mm", thigh, 15, " mm", True))
    if legs and c["legs"] != "linked":
        long, deep = (max(SERVOS[servo_of(c, j)]["size_mm"][k] for j in legs) for k in (1, 2))
        out += [Need(f"the thigh is {{}} long and needs {long+6:.0f} mm to hold its servo", thigh, long+6, " mm", True),
                Need(f"the legs collide, because the hips are {{}} apart and need {deep+11:.0f} mm", spacing, deep+11, " mm", True)]
    if legs:
        out += [Need(f"the feet are {{}} wide together, wider than the {sizes['head'][0]:.0f} mm head", spacing+width, sizes["head"][0], " mm"),
                Need(f"the feet overlap, because each is {{}} wide and the hips are {spacing:.0f} mm apart", width, spacing, " mm")]

    # Hanging hands beside the legs. Strong leg servos made the thighs so wide at 25 cm that the hands hit them.
    if legs and c["arm_mm"]*cos(radians(c["hang_deg"])) > z["shoulder"]-z["hip"]:
        turning = [servo_of(c, j) for j in ("hip_pitch", "bend") if j in legs]
        wide = max([15.]+[SERVOS[s]["size_mm"][2] for s in turning]+([SERVOS[servo_of(c, "knee")]["size_mm"][2]+4] if "knee" in legs else []))
        beside = c["shoulder_span_mm"]/2+(z["shoulder"]-z["hip"])*tan(radians(c["hang_deg"]))-c["arm_radius_mm"]-(spacing+(0 if c["legs"] == "linked" else wide))/2
        out.append(Need("the hanging hands pass the legs at {} and need 1 mm", beside, 1, " mm", True, digits=1))

    # Balance, with the feet or the stand centred under the body at rest. Two arms, and one cup between them.
    hand = reach(c)
    lean = arm_pose(a, a, palm_out(c)-c["shoulder_span_mm"]/2, CUP["far"], CUP["down"])
    ahead = CUP["far"] if lean else c["arm_mm"]
    elbow_y = a*sin(radians(lean[0])) if lean else a
    moved = 2*(elbow_g*elbow_y+shell*(elbow_y+ahead/2)/2+at("hand")*ahead)+LOAD*ahead
    if legs:
        wide, total = spacing+width, mass+LOAD
    else:                                   # the stand is a flat plate and part of what has to tip
        length, wide = c["stand_mm"]
        total = mass+LOAD+c["stand_g"]
        com = (com*(mass+LOAD)+4*c["stand_g"])/total
    angle = lambda half: degrees(atan(half/com))
    for way, when, value in (("forward", "while it offers the cup", angle(length/2-moved/total)), ("backward", "at rest", angle(length/2)), ("sideways", "at rest", angle(wide/2))):
        out.append(Need(f"it tips {way} at {{}} {when}, and {TIP_NEEDED}° is wanted", value, TIP_NEEDED, "°", True, digits=1))

    # Arms around the head, and hands to the cup.
    edge, over = z["chin"]-z["shoulder"], sizes["head"][0]/2-c["shoulder_span_mm"]/2
    room, lost = under_head(c, z, sizes["head"])
    out += [Need(f"a raised arm has {{}} of room under the head and needs {HEAD_GAP:.0f} mm", room, HEAD_GAP, " mm", True, spare=lost, digits=1),
            Need(f"an arm meets the head at {{}}, and {RAISE_NEEDED}° is needed to wave", raise_angle(edge, over, c["arm_radius_mm"], c["arm_mm"]), RAISE_NEEDED, "°", True, spare=SPARE),
            Need(f"the arms cannot hold the cup out in a {c['grip']} grip: {hand['why']}", float(hand["ok"]), 1., "", True)]
    return out


def judge(needs):
    """One requirement seen over every guess: its range, how sure the answer is, and a sentence."""
    n = needs[0]
    values = [v for x in needs for v in (x.value-x.spare, x.value+x.spare)]
    low, high = min(values), max(values)
    fails = (high < n.limit, low < n.limit) if n.least else (low > n.limit, high > n.limit)
    level = LEVELS[0] if fails[0] else LEVELS[1] if fails[1] else LEVELS[2]
    a, b = (f"{f(x.value for x in needs):.{n.digits}f}" for f in (min, max))
    text = n.say.format((a if a == b else f"{a} to {b}")+n.unit)
    if level == LEVELS[1] and a == b:
        text += f", with {n.spare:.{n.digits}f}{n.unit} either way for play"
    return dict(level=level, text=text[0].upper()+text[1:], low=min(x.value for x in needs), high=max(x.value for x in needs), limit=n.limit, joint=n.joint, brief=n.brief, unit=n.unit, say=n.say)


def study(c):
    """Every number for one configuration, with the verdict and what it rests on."""
    z, sizes = body(c)
    guesses = [dict(zip(RANGE, v)) for v in product(*RANGE.values())]
    found = [judge(list(n)) for n in zip(*(demands(c, g) for g in guesses), strict=True)]
    weights = [weigh(c, r) for r in RANGE["rest"]]
    turns = [movement(c, z, g) for g in guesses]
    r = dict(name=c["name"], config=c, heights=z, sizes=sizes, mass_g=tuple(w for w, _ in weights), com_mm=tuple(f(h*k for _, h in weights for k in RANGE["com"]) for f in (min, max)), found=found,
             reach={g: reach(c, g) for g in JOBS["offer"]["between_palms_mm"]}, turns={j: (min(t[j][0] for t in turns), max(t[j][1] for t in turns)) for j in turns[0]})
    r["loads"] = [f for f in found if f["unit"] == " mN·m"]
    r["tips"] = {k: (f["low"], f["high"]) for k in ("forward", "backward", "sideways") for f in found if f["say"].startswith(f"it tips {k}")}
    r["raise_deg"] = next(f["low"] for f in found if f["say"].startswith("an arm meets"))
    r["under_head_mm"] = next(f["low"] for f in found if f["say"].startswith("a raised arm"))
    r["fails"], r["doubts"] = ([f["text"] for f in found if f["level"] == level] for level in LEVELS[:2])
    r["verdict"] = LEVELS[0] if r["fails"] else LEVELS[1] if r["doubts"] else LEVELS[2]
    count = {}
    for j, (n, _) in joints_of(c).items():
        count[servo_of(c, j)] = count.get(servo_of(c, j), 0)+n
    r["servos"], r["servo_count"] = count, sum(count.values())
    r["servo_cad"] = sum(n*(SERVOS[s]["usd"] or 0) for s, n in count.items())*PARTS["usd_cad"]
    r["unpriced"] = sorted(s for s in count if SERVOS[s]["usd"] is None)
    r["unproven"] = unproven(r)
    return r


def unproven(r):
    """What has to be true for this configuration and that nobody has shown."""
    c, out, never = r["config"], [], []
    drawn = c["limits"] if c["body"] == "drawn" else BOOK["drawn"]      # a drawn body is checked over its whole travel by engine/character/fitting.py
    for joint, (low, high) in r["turns"].items():
        name, seen = joint.replace("_", " "), drawn.get(joint)
        if seen is None:
            never.append(name)
        elif low < seen[0]-.5 or high > seen[1]+.5:
            out.append(f"The {name} joint has to turn from {low:.0f}° to {high:.0f}°. The widest one drawn so far goes from {seen[0]}° to {seen[1]}°")
    never += [j.replace("_", " ") for j in [*c["extras"], *LEGS[c["legs"]]] if j not in r["turns"] and j not in drawn]
    if never:
        out.append(f"Nobody has drawn these joints yet: {', '.join(never)}")
    buses = sorted({SERVOS[s]["bus"] for s in r["servos"]})
    if len(buses) > 1:
        out.append(f"It mixes {len(buses)} kinds of drive electronics ({', '.join(buses)}). One controller has to run them all")
    for s in sorted(r["servos"]):
        if SERVOS[s].get("concept"):
            out.append(f"{s} does not exist. Its numbers are a guess at what we could build")
        elif "rated" in SERVOS[s].get("guess", ()):
            out.append(f"The {SERVOS[s]['rated']:.0f} mN·m that {s} may hold for long is our guess. The maker states none")
    hard = sorted({f["joint"].replace("_", " ") for f in r["loads"] if f["brief"] and f["high"] > arrives(c, f["joint"])*SERVOS[servo_of(c, f["joint"])]["rated"]})
    if hard:
        out.append(f"Above its rated torque for a moment: {', '.join(hard)}. No bench test has shown that this is safe")
    return out


def worst(r, joints):
    rows = [x for x in r["loads"] if x["joint"] in joints]
    return max(rows, key=lambda x: x["high"]/x["limit"]) if rows else None


def table(results):
    head = "| | "+" | ".join(r["name"] for r in results)+" |"
    lines = [head, "| --- |"+" ---: |"*len(results)]
    row = lambda name, f: lines.append(f"| {name} | "+" | ".join(f(r) for r in results)+" |")
    span = lambda v: f"{v[0]:.1f} to {v[1]:.1f}°"

    def load_cell(joints):
        def cell(r):
            x = worst(r, joints)
            return "–" if x is None else f"{x['high']:.0f} of {x['limit']:.0f} mN·m{' ✕' if x['high'] > x['limit'] else ''}"
        return cell

    def turn(grip):
        def cell(r):
            v = r["reach"][grip]
            return v["why"] if not v["ok"] else f"{v['inward']:.0f}° of {-r['config']['limits']['shoulder_roll'][0]:.0f}°"
        return cell
    row("**Verdict**", lambda r: f"**{r['verdict']}**")
    row("Height, look", lambda r: f"{r['config']['height_mm']:.0f} mm, {r['config']['look'] if isinstance(r['config']['look'], str) else 'own'}")
    row("Servos", lambda r: " + ".join(f"{n} {s}" for s, n in sorted(r["servos"].items())))
    row("Servos alone", lambda r: f"CA${r['servo_cad']:.0f}"+"".join(f" and {r['servos'][s]} {s} without a price" for s in r["unpriced"]))
    row("Mass", lambda r: f"{r['mass_g'][0]/10:.0f}0 to {r['mass_g'][1]/10:.0f}0 g")
    row("Hardest arm load, of what its servo allows", load_cell(("shoulder_pitch", "shoulder_roll", "elbow", "arm_twist", "wrist")))
    row("Hardest knee load", load_cell(("squat", "bend", "knee")))
    row("Hardest sideways load", load_cell(("waist", "hip_roll", "ankle_roll")))
    row(f"Tips forward with the cup held out, {TIP_NEEDED}° wanted", lambda r: span(r["tips"]["forward"]))
    row("Tips backward / sideways at rest", lambda r: " / ".join(span(r["tips"][k]) for k in ("backward", "sideways")))
    row("Arm raise before it meets the head / room under the head", lambda r: f"{r['raise_deg']:.0f}° / {r['under_head_mm']:.1f} mm")
    row("Shoulders turn inward, cup in a cradle", turn("cradle"))
    row("Shoulders turn inward, cup straight between the palms", turn("direct"))
    row("Elbow drive / arm, width", lambda r: f"{SERVOS[servo_of(r['config'], 'elbow')]['size_mm'][2]:.0f} / {2*r['config']['arm_radius_mm']:.0f} mm")
    for r in results:
        lines += ["", f"**{r['name']}: {r['verdict']}**"]
        for title, rows in (("Ruled out", r["fails"]), ("In doubt", r["doubts"]), ("Unproven", r["unproven"])):
            lines += [f"- *{title}.* {s}." for s in rows]
    lines += ["", "These are estimates. *Ruled out* fails over the whole range of what we don't know, *in doubt* fails over part of it, and *not ruled out* only means that nothing here failed. Nothing has been built."]
    return "\n".join(lines)


def needs_table(r):
    """What a drive has to do at each joint, whoever makes it. This is the order form for a drive of our own."""
    c = r["config"]
    lines = [f"**What each joint of {r['name']} asks of its drive**", "", "| Joint | Drives | Turns | Holds for long | For a moment | Now | Size | Mass | Price |", "| --- | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |"]
    for j, (n, _) in joints_of(c).items():
        s = SERVOS[servo_of(c, j)]
        load = lambda brief: max((f["high"] for f in r["loads"] if f["joint"] == j and f["brief"] == brief), default=None)
        say = lambda v: "–" if v is None else f"{v:.0f} mN·m"
        low, high = r["turns"].get(j, c["limits"][j])
        price = "unknown" if s["usd"] is None else f"US${s['usd']:.2f}"
        lines.append(f"| {j.replace('_', ' ')} | {n} | {low:.0f} to {high:.0f}° | {say(load(False))} | {say(load(True))} | {servo_of(c, j)} | {' × '.join(f'{v:g}' for v in s['size_mm'])} mm | {s['mass_g']:g} g | {price} |")
    lines += ["", "A different drive changes the mass, and with it these loads. Add it to design/parts.json and run the configuration again."]
    return "\n".join(lines)


def grid(c_names, axes):
    """Every combination of some settings, ruled out or not, with the cheapest survivors first."""
    keys = [a.partition("=")[0] for a in axes]
    options = [a.partition("=")[2].split("/") for a in axes]
    rows = []
    for name in c_names:
        for values in product(*options):
            changes = [f"{k}={v}" for k, v in zip(keys, values)]
            try:
                r = study(load(name, changes))
            except ValueError as e:
                if "no joint called" not in str(e):         # a servo choice for a joint that these legs don't have
                    raise
                continue
            rows.append((LEVELS[::-1].index(r["verdict"]), len(r["doubts"])+len(r["fails"]), r["servo_cad"], [name, *values], r))
    rows.sort(key=lambda v: v[:3])
    lines = ["| Verdict | Configuration | "+" | ".join(keys)+" | Mass | Servos alone | First problem |", "| --- | --- | "+" | ".join("---" for _ in keys)+" | ---: | ---: | --- |"]
    for _, _, cad, values, r in rows:
        lines.append(f"| {r['verdict']} | "+" | ".join(values)+f" | {r['mass_g'][0]:.0f} to {r['mass_g'][1]:.0f} g | CA${cad:.0f}{' + ?' if r['unpriced'] else ''} | {(r['fails']+r['doubts']+['–'])[0]} |")
    return "\n".join(lines)


def main(argv=None):
    p = argparse.ArgumentParser(description="First-order numbers for Kibi configurations")
    p.add_argument("names", nargs="*", help="configurations to show, all of them by default")
    p.add_argument("--try", dest="tries", action="append", nargs="+", default=[], metavar="KEY=VALUE", help="show each configuration again with these changes. Repeat for more alternatives")
    p.add_argument("--grid", nargs="+", metavar="KEY=A/B/C", help="try every combination of these values instead, best first")
    p.add_argument("--needs", action="store_true", help="show what a drive has to do at each joint")
    p.add_argument("--draw", type=Path, metavar="FILE.svg", help="also save a front view of each")
    a = p.parse_args(argv)
    try:
        names = a.names or list(BOOK["configs"])
        cases = [c for n in names for c in [load(n)]+[load(n, t) for t in a.tries]]
    except (ValueError, TypeError) as e:
        p.error(str(e))
    if a.grid:
        try:
            return print(grid(names, a.grid))
        except (ValueError, TypeError) as e:
            p.error(str(e))
    results = [study(c) for c in cases]
    print("\n\n".join(needs_table(r) for r in results) if a.needs else table(results))
    if a.draw:
        import draw
        a.draw.write_text(draw.svg(results), encoding="utf-8")


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

"""One description of the whole robot: links, joints, drives and poses. CAD, physics, viewer and prices all start here.

Frame: origin on the yaw axis at shoulder-pivot height, X to the robot's right, Y forward, Z up, in mm.
Every joint turns by the right-hand rule about +X or +Y, so both legs use the same signs. The floor is at the soles.
A straight leg is zero. Positive pitch swings a hanging link forward and positive roll swings it to the robot's left.
"""
import copy
from dataclasses import dataclass, field
import json
import math
from pathlib import Path

import numpy as np

import rods
import upper
from upper import DATA, dm

HERE = Path(__file__).resolve().parent
UPPER_JOINTS = dm.CHANNELS                      # yaw, right_front, right_side, left_front, left_side
SIDES = (("right", 1), ("left", -1))
LOWER = ("L10", "L2")
FAMILY = {"L10": "ten", "L2": "linked"}         # the 25 cm legs, by the names design/configs.json uses
HIP_ROLL = ("six", "ten", "twelve")             # legs that sway by turning both hips sideways. "linked" leans its waist


def read(name):
    return json.loads((DATA/f"{name}.json").read_text(encoding="utf-8"))


@dataclass
class Joint:
    name: str
    parent: str
    child: str
    at: tuple                   # in the parent link's frame, mm
    axis: tuple
    limits: tuple               # deg
    servo: str | None = None    # component record that drives it
    follows: tuple | None = None        # (driving joint, ratio) for a linked joint without its own motor
    play: bool = False          # pinned linkage play acts here
    fixed: bool = False         # bolted on, so it has no angle of its own
    hold: float = 0.            # deg at which a fixed part is bolted on, such as a finger that keeps still during a trial. Where a joint is when nobody says


@dataclass
class Robot:
    lower: str
    servos: dict                # joint -> actuator name
    design: dict
    upper_spec: dict
    joints: list
    origin: dict                # link -> position of its frame in the torso frame with every joint at zero
    dims: dict = field(default_factory=dict)
    channels: tuple = UPPER_JOINTS      # joints above the waist, in the order requested motions list them
    volts: float = 6.                   # supply that a case's supply_v of 6 stands for
    shapes: list | None = None          # collision shapes, when the builder supplies its own
    clear_of: list | None = None        # pairs of those shapes that must never touch
    exp: dict | None = None             # trials and limits. None means those of the 25 cm benchmark

    @property
    def id(self):
        return self.dims["id"]

    @property
    def legs(self):
        return FAMILY.get(self.lower, self.lower)

    @property
    def tip(self):
        """The link and point that count as the right palm."""
        return self.dims.get("tip") or ("right_arm", (0., 0., -self.upper_spec["arm"]["length"]))

    def palm(self, side):
        """The same for one side. Two different arms can end in different links."""
        palms = self.dims.get("palms")
        return palms[side] if palms else (self.tip[0].replace("right", side), self.tip[1])

    def below(self, joint):
        """Every link carried by a joint, however far down, always in the same order. The order of a set changes with every start of Python, and with it the last digit of a sum."""
        out = [self.joint(joint).child]
        for j in self.joints:
            if j.parent in out:
                out.append(j.child)
        return out

    @property
    def driven(self):
        return [j for j in self.joints if j.servo]

    def joint(self, name):
        return next(j for j in self.joints if j.name == name)

    @property
    def links(self):
        return ["torso"]+[j.child for j in self.joints]

    @property
    def hung(self):
        """Cranks and rods, as {link: the joint whose servo turns them}. They have shapes and a place in every pose, but no joint: the pose of the leg alone says where they are.
        Their few grams count on the link that carries their servo."""
        return {f"{n}_{k}": n for n, r in (self.dims.get("rods") or {}).items() if "host" in r for k in ("crank", "rod")}

    def host(self, link):
        """The link that carries another one's weight: itself, but for a crank or a rod."""
        return self.dims["rods"][self.hung[link]]["host"] if link in self.hung else link


def actuator(spec, name):
    """The servo record of engine/shoulder. There is one record per servo for the whole robot."""
    return spec["actuators"][name]


def stack(design, servo):
    """Positions along an output axis, measured from the back of the servo case toward its spline."""
    s = design["stack"]
    face = servo["case"][2]
    hub = face+servo["boss"]+s["hub_gap"]
    out = dict(idler_out=-s["cradle"]-s["idler_gap"]-s["idler_plate"], idler_in=-s["cradle"]-s["idler_gap"], cradle=-s["cradle"], face=face,
               hub_in=hub, hub_out=hub+s["hub_plate"])
    out["width"] = out["hub_out"]-out["idler_out"]
    out["middle"] = (out["hub_out"]+out["idler_out"])/2
    return out


def upper_joints(spec):
    """B2's five joints. Side is about -Y on the right and +Y on the left, front is about +X on both."""
    pivot = spec["head"]["width"]/2-spec["head"]["overhang"]
    lim = spec["limits"]
    rows = [Joint("yaw", "torso", "head", (0, 0, 0), (0, 0, 1), tuple(lim["yaw"]), "STS3032")]
    for side, s in SIDES:
        rows += [Joint(f"{side}_front", "torso", f"{side}_carrier", (s*pivot, 0, 0), (1, 0, 0), tuple(lim["front"]), spec["B"]["front_servo"]),
                 Joint(f"{side}_side", f"{side}_carrier", f"{side}_arm", (0, 0, 0), (0, -s, 0), tuple(lim["side"]), spec["B"]["side_servo"])]
    return rows


def build(lower=None, servos=None, changes=None, config=None):
    """A complete robot. config builds any configuration of design/configs.json from blocks.

    Otherwise it is one of the two 25 cm bodies, where servos overrides design.json, as one name or a dict per joint kind.
    """
    if config:
        import blocks
        return blocks.build(config)
    if lower not in LOWER:
        raise ValueError(f"Unknown lower body {lower}")
    design = read("design")
    for name, value in (changes or {}).items():
        node, *rest = name.split(".")
        if not rest:
            raise ValueError(f"Unknown parameter {name}")
        ref = design[node]
        for k in rest[:-1]:
            ref = ref[k]
        if rest[-1] not in ref:
            raise ValueError(f"Unknown parameter {name}")
        ref[rest[-1]] = value
    _, spec, _ = upper.spec_b2()
    make = ten if lower == "L10" else two
    picked = dict(design["legs"][lower])
    picked = {k: servos for k in picked} if isinstance(servos, str) else {**picked, **(servos or {})}
    r = make(design, spec, picked)
    r.joints = upper_joints(spec)+r.joints
    r.servos = {j.name: j.servo for j in r.driven}
    place = {"torso": np.zeros(3)}
    for j in r.joints:
        place[j.child] = place[j.parent]+np.array(j.at, float)
    r.origin = place
    names = sorted(set(picked.values()))
    r.dims["id"] = f"{lower}-{'+'.join({'SCS0009': 'SC09', 'STS3032': 'STS'}.get(n, n) for n in names)}"
    r.dims["picked"] = picked
    return r


def ten(design, spec, picked):
    d = copy.deepcopy(design["L10"])
    kinds = ("hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")
    kind = {k: picked.get(k, picked.get("servo")) for k in kinds}
    floor = -145.
    bottom = spec["torso"]["bottom"]
    wide = max((stack(design, actuator(spec, kind[k])) for k in ("hip_pitch", "knee", "ankle_pitch")), key=lambda s: s["width"])
    x = wide["width"]/2+d["leg_gap"]/2
    flex = design["rest_flex_deg"]["L10"]
    half = (d["hip_pitch_z"]-d["ankle_pitch_z"])/2/math.cos(math.radians(flex))
    y = d["pitch_y"]
    lim = d["limits"]
    rows = []
    for side, s in SIDES:
        p = lambda k: f"{side}_{k}"
        rows += [Joint(p("hip_roll"), "torso", p("hip"), (s*x, y, floor+d["hip_roll_z"]), (0, 1, 0), tuple(lim["hip_roll"]), kind["hip_roll"]),
                 Joint(p("hip_pitch"), p("hip"), p("thigh"), (0, 0, d["hip_pitch_z"]-d["hip_roll_z"]), (1, 0, 0), tuple(lim["hip_pitch"]), kind["hip_pitch"]),
                 Joint(p("knee"), p("thigh"), p("shin"), (0, 0, -half), (1, 0, 0), tuple(lim["knee"]), kind["knee"]),
                 Joint(p("ankle_pitch"), p("shin"), p("ankle"), (0, 0, -half), (1, 0, 0), tuple(lim["ankle_pitch"]), kind["ankle_pitch"]),
                 Joint(p("ankle_roll"), p("ankle"), p("foot"), (0, 0, d["ankle_roll_z"]-d["ankle_pitch_z"]), (0, 1, 0), tuple(lim["ankle_roll"]), kind["ankle_roll"])]
    roll = actuator(spec, kind["ankle_roll"])
    face = roll_face(d, roll, y)
    toe = face+roll["case"][2]+design["fit"]["pocket"]+d["wall"]
    dims = dict(leg_x=x, half=half, flex=flex, d=d, kind=kind, bottom=bottom, wide=wide, sole_z=-d["ankle_roll_z"], roll_face=face,
                foot=dict(x=(d["foot_inner"], d["foot_outer"]), y=(d["heel"]-y, toe-y)),       # about the ankle roll axis, right foot
                foot_centre_x=x+(d["foot_inner"]+d["foot_outer"])/2)
    return Robot("L10", {}, design, spec, rows, {}, dims)


def roll_face(d, servo, pitch_y):
    """Y of the case face of a roll servo, forward of the pitch servo it has to miss."""
    return pitch_y+d["roll_clear"]+d["roll_plate"]+d["ring"]+.3+servo["boss"]


def two(design, spec, picked):
    d = copy.deepcopy(design["L2"])
    floor, bottom = -145., spec["torso"]["bottom"]
    waist, squat = (actuator(spec, picked[k]) for k in ("waist", "squat"))
    flex = design["rest_flex_deg"]["L2"]
    hip_z = d["waist_z"]-waist["case"][0]/2-d["deck"]-.2-squat["case"][0]/2
    gear = d["gear_module"]*d["gear_teeth"]
    half = (hip_z-d["ankle_z"]-gear)/2/math.cos(math.radians(flex))
    s = stack(design, squat)
    leg_x = s["hub_out"]-s["middle"]-d["thigh"]/2          # middle of the thigh and shin layer
    rod_x = leg_x+d["thigh"]/2+2*d["gap"]+d["plate"]+d["rod"]/2
    y = d["hip_y"]
    lim, f = d["limits"], d["foot"]
    rows = [Joint("waist", "torso", "pelvis", (0, y, floor+d["waist_z"]), (0, 1, 0), tuple(lim["waist"]), picked["waist"]),
            Joint("squat", "pelvis", "thighs", (0, 0, hip_z-d["waist_z"]), (1, 0, 0), tuple(lim["squat"]), picked["squat"])]
    for side, sg in SIDES:
        p = lambda k: f"{side}_{k}"
        rows += [Joint(p("knee_plate"), "thighs", p("plate"), (sg*leg_x, 0, -half), (1, 0, 0), (-60, 5), None, ("squat", -1.)),
                 Joint(p("shin_hinge"), p("plate"), p("shin"), (0, 0, -gear), (1, 0, 0), (-60, 5), None, ("squat", -1.)),
                 Joint(p("foot_hinge"), p("shin"), p("foot"), (0, 0, -half), (1, 0, 0), (-5, 60), None, ("squat", 1.), True),
                 Joint(p("rod_upper"), "pelvis", p("upper_rod"), (sg*rod_x, -d["arm_offset"], hip_z-d["waist_z"]), (1, 0, 0), (-5, 60), None, ("squat", 1.)),
                 Joint(p("rod_lower"), p("plate"), p("lower_rod"), (sg*(rod_x-leg_x), -d["arm_offset"], -gear), (1, 0, 0), (-60, 5), None, ("squat", -1.))]
    dims = dict(leg_x=leg_x, half=half, flex=flex, d=d, kind=dict(picked), bottom=bottom, gear=gear, hip_z=hip_z, stack=s, rod_x=rod_x, sole_z=-d["ankle_z"],
                foot=dict(x=(f["inner"]-leg_x, f["outer"]-leg_x), y=(f["heel"]-y, f["toe"]-y)), foot_centre_x=(f["inner"]+f["outer"])/2)
    return Robot("L2", {}, design, spec, rows, {}, dims)


# --- poses -----------------------------------------------------------------

def foot_pose(robot, sway=0., depth=0., pitch=0., ahead=0., up=0.):
    """Joint angles of one leg of ten, in deg by the name of the joint alone, that put its sole level at a place of its own: ahead of where it stands at rest and up from the floor,
    in mm. sway, depth and pitch are those of the body. Arrays are allowed. A place the leg does not reach is refused."""
    sway, depth, pitch, ahead, up = np.broadcast_arrays(*(np.asarray(v, float) for v in (sway, depth, pitch, ahead, up)))
    d, half = robot.dims["d"], robot.dims["half"]
    drop = (d["hip_roll_z"]-d["hip_pitch_z"])+(d["ankle_pitch_z"]-d["ankle_roll_z"])         # the two pieces that stay in line with the leg seen from the front
    tall = d["hip_roll_z"]-d["ankle_roll_z"]-depth-up
    down = np.hypot(sway, tall)-drop
    far = np.hypot(down, ahead)
    if (far > 2*half).any() or (down <= 0).any():
        raise ValueError(f"The leg would have to be {far.max():.1f} mm from hip to ankle and is {2*half:.1f} mm long")
    bend, lead, roll = np.degrees(np.arccos(far/(2*half))), np.degrees(np.arctan2(ahead, down)), np.degrees(np.arctan2(sway, tall))
    return dict(hip_roll=roll, hip_pitch=bend+lead+pitch, knee=-2*bend, ankle_pitch=bend-lead, ankle_roll=-roll)


def leg_pose(robot, sway=0., depth=0., pitch=0., feet=None):
    """Joint angles in deg for a level stance. sway is mm of hip travel for L10 and deg of lean to the right for L2.

    Arrays are allowed. L2 has no joint that could lean the torso forward, so a pitch request is refused.
    feet moves the two feet on their own, only for legs of ten: {side: (mm ahead, mm up)}.
    """
    if feet:
        if robot.legs != "ten":
            raise ValueError("Only legs with ten servos can place each foot on its own")
        return {f"{side}_{k}": v for side, _ in SIDES for k, v in foot_pose(robot, sway, depth, pitch, *feet[side]).items()}
    sway, depth, pitch = np.broadcast_arrays(*(np.asarray(v, float) for v in (sway, depth, pitch)))
    d = robot.dims
    if robot.legs == "stand":
        if np.abs(sway).max() > 0 or np.abs(depth).max() > 0 or np.abs(pitch).max() > 0:
            raise ValueError("A body on a stand cannot sway, dip or lean")
        return {}
    if robot.legs == "six":
        if np.abs(pitch).max() > 0:
            raise ValueError("Linked knees keep the body level, so these legs cannot lean it forward")
        rest = d["d"]["hip_roll_z"]-d["d"]["ankle_roll_z"]
        bend = np.degrees(np.arccos(np.clip(np.hypot(sway, rest-depth)/(2*d["half"]), -1, 1)))
        roll = np.degrees(np.arctan2(sway, rest-depth))
        return {f"{side}_{k}": v for side, _ in SIDES for k, v in (("hip_roll", roll), ("bend", bend), ("ankle_roll", -roll))}
    if robot.legs in ("ten", "twelve"):
        fixed = (d["d"]["hip_roll_z"]-d["d"]["hip_pitch_z"])+(d["d"]["ankle_pitch_z"]-d["d"]["ankle_roll_z"])
        rest = d["d"]["hip_roll_z"]-d["d"]["ankle_roll_z"]
        reach = np.hypot(sway, rest-depth)
        bend = np.degrees(np.arccos(np.clip((reach-fixed)/(2*d["half"]), -1, 1)))
        roll = np.degrees(np.arctan2(sway, rest-depth))
        out = {}
        for side, _ in SIDES:
            out.update({f"{side}_hip_roll": roll, f"{side}_hip_pitch": bend+pitch, f"{side}_knee": -2*bend, f"{side}_ankle_pitch": bend+0*pitch, f"{side}_ankle_roll": -roll})
            if robot.legs == "twelve":
                out[f"{side}_hip_yaw"] = 0*roll
        return out
    if np.abs(pitch).max() > 0:
        raise ValueError("These legs cannot lean forward. It has no pitch joint at the hip or ankle")
    span = 2*d["half"]
    bend = np.degrees(np.arccos(np.clip(np.cos(np.radians(d["flex"]))-depth/span, -1, 1)))
    out = {"waist": -sway, "squat": bend}            # the pelvis turns under the torso, so leaning right is negative
    return out


def complete(robot, driven):
    """Fill in the linked joints from the driven ones."""
    out = dict(driven)
    for j in robot.joints:
        if j.follows:
            out[j.name] = j.follows[1]*np.asarray(out[j.follows[0]])
        elif not j.fixed and not j.servo:                       # a finger
            out.setdefault(j.name, j.hold)
    return out


def rotation(axis, deg):
    a = np.radians(deg)
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]], float)
    return np.eye(3)+math.sin(a)*k+(1-math.cos(a))*k@k


def frames(robot, angles, torso=(np.eye(3), np.zeros(3))):
    """Rotation and position of every link for one set of joint angles, worked out without the physics engine."""
    out = {"torso": (np.asarray(torso[0], float), np.asarray(torso[1], float))}
    for j in robot.joints:
        r, p = out[j.parent]
        out[j.child] = (r@rotation(j.axis, j.hold if j.fixed else float(angles.get(j.name, j.hold))), p+r@np.array(j.at, float))
    for name in dict.fromkeys(robot.hung.values()):
        row = robot.dims["rods"][name]
        r, p = out[row["host"]]
        for k, (turn, at) in zip(("crank", "rod"), rods.hung(row, rods.Rod(row), [math.radians(float(angles.get(c[0], 0.))) for c in row["chain"]])):
            out[f"{name}_{k}"] = r@turn, p+r@at
    return out


def rest_upper(robot=None):
    return dict(robot.dims["rest_upper"] if robot and "rest_upper" in robot.dims else upper.mv.REST)


def rest(robot):
    return complete(robot, {**rest_upper(robot), **{k: float(v) for k, v in leg_pose(robot).items()}})

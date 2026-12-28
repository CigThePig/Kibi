"""Layout of the drawn body, and the drawing of its parts one group at a time.

Nothing in here, in draw.py or in the files that draw parts may look anywhere but in the inputs it is given. A drawing is kept and
used again for every body with the same inputs, so whatever else it depended on would end up in the wrong body. draw.py watches over this.
"""
import importlib
import json
import math
from pathlib import Path

import kit
from bay import SPEC, Bay

# What can be left out. The rest is the frame, without which nothing holds together.
MODULES = {"bow": "Coral bow", "ears": "White discs over the ears", "hair": "Fringe with side locks, and the bob", "face": "Face mask", "eyes": "Two small screens or printed eyes",
           "torso shell": "Black body in two halves", "arm shells": "White parts of the arms", "hands": "Hands", "leg shells": "White parts of the legs and shoes",
           "battery": "Battery in the pelvis", "electronics": "Boards, their trays and the wiring allowance"}
NEEDS = {"bow": "hair", "ears": "hair"}                         # a module that has nothing to hold on to without another
KINDS = {"neck": "yaw", "shoulder_pitch": "front", "shoulder_roll": "side"}      # joints with another name in the simulator than in a configuration
JOINTS = ("neck", "shoulder_pitch", "shoulder_roll", "elbow")
LEG_JOINTS = ("hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")


def left_out(c):
    """The modules that a configuration leaves out, with what hangs on them."""
    wrong = set(c["without"])-set(MODULES)
    if wrong:
        raise ValueError(f"without can hold {', '.join(MODULES)}, not {', '.join(sorted(wrong))}")
    out = set(c["without"])
    for k, v in NEEDS.items():
        if v in out:
            out.add(k)
    return out


def inputs(c, servo_of, mass_of, group=None):
    """Everything about a configuration that shapes its printed and bought parts, or one group of them. Nothing else reaches a drawing."""
    if c["legs"] not in ("ten", "stand"):
        raise ValueError(f"The drawn body has legs ten or stand, not {c['legs']}")
    if c["extras"]:
        raise ValueError(f"Not drawn yet: {', '.join(c['extras'])}. Use body=blocks to try such joints")
    if c["height_mm"] != 350 or c["look"] != "concept":
        raise ValueError("The drawn body is 350 mm tall and has the look called concept. Use body=blocks for other proportions")
    if c["eyes"] not in ("screens", "printed"):
        raise ValueError("eyes has to be screens or printed")
    left_out(c)
    servos = {j: servo_of(c, j) for j in (*JOINTS, *LEG_JOINTS*(c["legs"] == "ten"))}
    rods = {"leg_drive": "rods"} if c["leg_drive"] == "rods" and group in (None, "torso", "leg") else {}         # only the pelvis and the legs know about rods, so every other group is shared with the bodies that have none
    out = dict(legs=c["legs"], **rods, servos=servos, servo_g={n: float(mass_of[n]["mass_g"]) for n in sorted(set(servos.values()))}, arm_mm=float(c["arm_mm"]), hip_spacing_mm=float(c["hip_spacing_mm"]), battery_g=float(c["battery_g"]))
    if group in (None, "head"):
        out["eyes"] = c["eyes"]
    if group in (None, "torso"):                                # the wires of a geared arm leave the chest through a hole of their own
        at, way = json.loads((Path(__file__).parents[2]/"design"/"arms"/"arms.json").read_text(encoding="utf-8"))["leads"]["front"]["from"][1:]
        out["lead_holes"] = [[[s*v[0], *v[1:]] for v in (at, way)] for side, s in (("right", 1), ("left", -1)) if c["arms"][side] == "geared"]
    for side in ("right", "left"):                              # a hand is a group of its own on each side, so swapping one leaves the other drawing as it is
        if group == f"{side} hand":
            out.update(hand=c["hands"][side], arm=c["arms"][side])
        if group == f"{side} arm":
            out.update(mitten=c["hands"][side] == "mitten", wrist=c["wrists"][side] == "turn")
    return out


def arm_groups(c):
    """The groups that draw a geared arm, one for each side that has one. The group called arm draws a pair of the plain ones."""
    return {f"{side} arm": "geared" for side in ("right", "left") if c["arms"][side] == "geared"}


def hand_groups(c):
    """The groups that draw other hands than the mitten, which belongs to the arm."""
    return {f"{side} hand": "hands" for side in ("right", "left") if c["hands"][side] != "mitten" and "hands" not in left_out(c)}


def groups(c):
    """All groups that a body is drawn in: those of every body, one for each geared arm and one for each hand that is not a mitten."""
    geared = arm_groups(c)
    return [*(g for g in GROUPS if g != "arm" or len(geared) < 2), *geared, *hand_groups(c)]


def replaced(c, group, name):
    """Is this a part of the plain arms that this body has something else for? Another hand brings the forearm shell along itself, because a screwdriver has to reach through it."""
    side, _, rest = name.partition(" ")
    return group == "arm" and (f"{side} arm" in arm_groups(c) or f"{side} hand" in hand_groups(c) and rest in ("hand", "hand screw", "forearm shell", "forearm shell screw"))


SOCKET = 17.                                                    # mm from the floor of the elbow servo's cradle to the lower end of the socket for the hand
PALM = 18.96                                                    # and from there to the middle of the palm, where a cup is held


class Layout:
    """Every length that more than one part has to agree on, from the result of inputs()."""

    def __init__(self, c):
        p, self.c = SPEC["place"], c
        self.bay = {j: Bay(s) for j, s in c["servos"].items()}
        if c["legs"] == "stand":
            self.bay["hip_roll"] = Bay("STS3032")               # the pelvis is the same print, with empty places for the legs
        self.shoulder, self.chin, self.neck_horn, self.shoulder_gap = p["shoulder"], p["chin"], p["neck_horn"], p["shoulder_gap"]
        self.arm, self.elbow_out = c["arm_mm"]/2, p["elbow_out"]
        E = self.bay["elbow"]
        short = round(E.far+E.j["pocket"]+E.j["wall"]+SOCKET+PALM, 6)       # with the hand right below the elbow servo
        self.fore = max(self.arm, short)                         # elbow to palm. Half of a short arm has no room for the servo and the hand
        self.socket = SOCKET+round(self.fore-short, 6)           # a longer arm gets a longer neck between servo and hand
        self.hub = 2.6
        P, R = self.bay["shoulder_pitch"], self.bay["shoulder_roll"]
        self.horn_x = self.shoulder_gap/2+P.face                 # face of the horn that carries an arm
        self.shoulder_x = self.horn_x+self.hub+R.j["pocket"]+R.half
        self.leg_y, self.hip_x = p["leg_y"], c["hip_spacing_mm"]/2
        H = self.bay.get("hip_pitch") or self.bay["hip_roll"]
        self.hip_drop = self.bay["hip_roll"].web_near+H.j["web"]+H.web_near
        self.hip_pitch, self.ankle_pitch, self.ankle_roll = p["hip_pitch"], p["ankle_pitch"], p["ankle_roll"]
        self.hip_roll = self.hip_pitch+self.hip_drop
        self.ankle_drop = self.ankle_pitch-self.ankle_roll
        self.half = (self.hip_pitch-self.ankle_pitch)/2/math.cos(math.radians(p["rest_bend_deg"]))
        roll_servo, self.legs = self.hip_roll, None              # height of its output
        if "leg_drive" in c:                                     # legs with cranks and rods bring their own lengths, and their hip roll servo stands above its joint
            G = self.legs = importlib.import_module("rodleg").Leg()
            self.hip_drop, self.hip_pitch, self.hip_roll, self.ankle_pitch, self.ankle_roll, self.ankle_drop, self.half = G.drop, G.hip_pitch, G.hip_roll, G.ankle_pitch, G.ankle_roll, G.ankle_drop, G.half
            roll_servo = self.hip_roll+G.servo_roll[1]
        self.deck = roll_servo+self.bay["hip_roll"].bottom+2.4
        self.leg_opening = roll_servo-6.
        self.neck_screw = P.near+P.j["pocket"]+P.j["wall"]+3+3.7
        self.foot_x, self.foot_y = (self.legs.d["foot"][k] for k in "xy") if self.legs else (p["foot_x"], p["foot_y"])
        self.battery_g = c["battery_g"]
        side = (max(self.battery_g, 1)/2.2*1000/2)**(1/3)        # 2.2 g per cm3
        self.battery = (min(1.05*side, 30.), 45., 0)
        self.battery = (*self.battery[:2], max(self.battery_g, 1)/2.2*1000/self.battery[0]/self.battery[1])
        self.bay_height = max(self.battery[2], 8.4)              # the pelvis is drawn around a bay of this height, also for a small pack or none
        self.back_lug = self.battery[1]/2-self.leg_y+.2          # the back shell screws onto a lug above the battery

    @property
    def eyes(self):
        return self.c["eyes"]                                   # only the drawing of the head is told about them

    @property
    def lead_holes(self):
        return self.c["lead_holes"]                             # and only that of the torso about these


# --- drawing -----------------------------------------------------------------

# Which file draws which group of parts. Groups are drawn side by side, one process each, and a process loads only the file it needs.
GROUPS = {"arm": "limbs", "leg": "limbs", "torso": "trunk", "head": "head", "fringe": "head", "hair": "head"}
FIELDS = ("name", "link", "kind", "colour", "mass", "note", "group", "module", "material", "servo")


def drawer(group, rods=False):
    """The file that draws a group."""
    return "hands" if group.endswith(" hand") else "geared" if group.endswith(" arm") else "rodleg" if group == "leg" and rods else GROUPS[group]


def draw(inputs, group):
    """One group of parts as solids, always complete. What a configuration leaves out is taken away later, by body.solids()."""
    L = Layout(inputs)
    out = []

    def put(name, link, shape, kind="designed", colour="dark", mass=None, density=None, module="", material="frame", note="", servo=None, group=None):
        if servo:
            which = servo.removeprefix("right_").removeprefix("left_")
            mass = inputs["servo_g"][inputs["servos"][{v: k for k, v in KINDS.items()}.get(which, which)]]
        out.append(part(name, link, shape, kind, colour, mass, density, module, material, note, servo, group))

    def limb(name, link, shape, *a, servo=None, **k):
        """Draw a right part and its mirror image."""
        joint = KINDS.get(servo, servo)
        for side, s in (("right", shape), ("left", kit.mirrored(shape))):
            put(f"{side} {name}", f"{side}_{link}", s, *a, servo=joint and f"{side}_{joint}", **k)

    def one(side):
        """The same for one side alone."""
        def add(name, link, shape, *a, servo=None, **k):
            put(f"{side} {name}", f"{side}_{link}", shape if side == "right" else kit.mirrored(shape), *a, servo=servo and f"{side}_{KINDS.get(servo, servo)}", **k)
        return add

    def middle(name, link, shape, *a, servo=None, **k):
        if inputs["legs"] == "ten" or "hip roll" not in name:
            put(name, link, shape, *a, servo=KINDS.get(servo, servo), **k)
    if group.endswith(" hand"):
        side = group.removesuffix(" hand")
        importlib.import_module("hands").draw(one(side), inputs["hand"], L, inputs["arm"])
        return out
    if group.endswith(" arm"):
        importlib.import_module("geared").draw(one(group.removesuffix(" arm")), inputs["wrist"], inputs["mitten"], L.horn_x)
        return out
    if group == "leg" and inputs["legs"] != "ten":
        return out
    file = importlib.import_module(drawer(group, L.legs is not None))
    {"arm": lambda: file.arm(limb, L), "leg": lambda: file.leg(limb, L), "torso": lambda: file.torso(middle, L), "head": lambda: file.head(middle, L), "fringe": lambda: file.front_piece(middle),
     "hair": lambda: file.hair(middle, L)}[group]()
    return out


def part(name, link, shape, kind="designed", colour="dark", mass=None, density=None, module="", material="frame", note="", servo=None, group=None):
    """A solid with everything the other tools want to know about it. Without a mass of its own it is weighed."""
    if mass is None:
        mass = kit.sd.properties(shape)[0]*(density or SPEC["print"][material]["density"])/1000
    s = kit.sd.Solid(name, link, shape, kind, colour, mass, note)
    s.module, s.material, s.servo = module, material if kind == "designed" else "", servo
    s.group = group or ("lower" if any(w in link for w in ("hip", "thigh", "shin", "ankle", "foot")) else "upper")
    return s


kit.sd.COLOURS.setdefault("added", "#7d5ba6")
kit.sd.COLOURS.update(hair="#403c39", skin="#f4ccaa", bow="#ee7a76", blush="#eda08c")       # as on the head sheet

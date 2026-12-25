"""Layout of the drawn body, and the drawing of its parts one group at a time."""
import json
import math
from pathlib import Path
import sys

import cadquery as cq
import numpy as np

import kit
from bay import SPEC, Bay
import limbs
import head
import trunk
import blocks
import cad
from robot import SIDES

# What can be left out. The rest is the frame, without which nothing holds together.
MODULES = {"bow": "Coral bow", "ears": "White discs over the ears", "hair": "Fringe with side locks, and the bob", "face": "Face mask", "eyes": "Two small screens or printed eyes",
           "torso shell": "Black body in two halves", "arm shells": "White parts of the arms", "hands": "Mittens", "leg shells": "White parts of the legs and shoes",
           "battery": "Battery in the pelvis", "electronics": "Boards, their trays and the wiring allowance"}
NEEDS = {"bow": "hair", "ears": "hair"}                         # a module that has nothing to hold on to without another
KINDS = {"neck": "neck", "shoulder_pitch": "front", "shoulder_roll": "side", "elbow": "elbow"}


class Layout:
    """Every length that more than one part has to agree on."""

    def __init__(self, c):
        size, p = blocks.size, SPEC["place"]
        self.c = c
        if c["legs"] not in ("ten", "stand"):
            raise ValueError(f"The drawn body has legs ten or stand, not {c['legs']}")
        if c["extras"]:
            raise ValueError(f"Not drawn yet: {', '.join(c['extras'])}. Use body=blocks to try such joints")
        if c["height_mm"] != 350 or c["look"] != "concept":
            raise ValueError("The drawn body is 350 mm tall and has the look called concept. Use body=blocks for other proportions")
        wrong = set(c["without"])-set(MODULES)
        if wrong:
            raise ValueError(f"without can hold {', '.join(MODULES)}, not {', '.join(sorted(wrong))}")
        self.without = set(c["without"])
        for k, v in NEEDS.items():
            if v in self.without:
                self.without.add(k)
        joints = ["neck", "shoulder_pitch", "shoulder_roll", "elbow"]+["hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll"]*(c["legs"] == "ten")
        self.bay = {j: Bay(size.servo_of(c, j)) for j in joints}
        if c["legs"] == "stand":
            self.bay["hip_roll"] = Bay("STS3032")               # the pelvis is the same print, with empty places for the legs
        self.eyes = c["eyes"]
        if self.eyes not in ("screens", "printed"):
            raise ValueError("eyes has to be screens or printed")
        self.shoulder, self.chin, self.neck_horn, self.shoulder_gap = p["shoulder"], p["chin"], p["neck_horn"], p["shoulder_gap"]
        self.arm, self.elbow_out = c["arm_mm"]/2, p["elbow_out"]
        self.hub = 2.6
        P, R = self.bay["shoulder_pitch"], self.bay["shoulder_roll"]
        self.shoulder_x = self.shoulder_gap/2+P.face+self.hub+R.j["pocket"]+R.half
        self.leg_y, self.hip_x = p["leg_y"], c["hip_spacing_mm"]/2
        H = self.bay.get("hip_pitch") or self.bay["hip_roll"]
        self.hip_drop = self.bay["hip_roll"].web_near+H.j["web"]+H.web_near
        self.hip_pitch, self.ankle_pitch, self.ankle_roll = p["hip_pitch"], p["ankle_pitch"], p["ankle_roll"]
        self.hip_roll = self.hip_pitch+self.hip_drop
        self.ankle_drop = self.ankle_pitch-self.ankle_roll
        self.half = (self.hip_pitch-self.ankle_pitch)/2/math.cos(math.radians(p["rest_bend_deg"]))
        self.deck = self.hip_roll+self.bay["hip_roll"].bottom+2.4
        self.leg_opening = self.hip_roll-6.
        self.neck_screw = P.near+P.j["pocket"]+P.j["wall"]+3+3.7
        self.foot_x, self.foot_y = p["foot_x"], p["foot_y"]
        self.battery_g = c["battery_g"]
        side = (max(self.battery_g, 1)/2.2*1000/2)**(1/3)        # 2.2 g per cm3
        self.battery = (min(1.05*side, 30.), 45., 0)
        self.battery = (*self.battery[:2], max(self.battery_g, 1)/2.2*1000/self.battery[0]/self.battery[1])
        self.back_lug = self.battery[1]/2-self.leg_y+.2          # the back shell screws onto a lug above the battery


# --- drawing -----------------------------------------------------------------

GROUPS = ("arm", "leg", "torso", "head", "fringe", "hair")                  # drawn side by side, one process each
FIELDS = ("name", "link", "kind", "colour", "mass", "note", "group", "module", "material", "servo")


def draw(robot, group):
    """One group of parts as solids."""
    c = robot.dims["config"]
    L = Layout(c)
    record = blocks.size.SERVOS
    out = []

    def put(name, link, shape, kind="designed", colour="dark", mass=None, density=None, module="", material="frame", note="", servo=None, group=None):
        if servo:
            mass = record[robot.joint(servo).servo]["mass_g"]
        if mass is None:
            mass = shape.Volume()*(density or SPEC["print"][material]["density"])/1000
        s = cad.Solid(name, link, shape, kind, colour, mass, note)
        s.module, s.material, s.servo = module, material if kind == "designed" else "", servo
        s.group = group or ("lower" if any(w in link for w in ("hip", "thigh", "shin", "ankle", "foot")) else "upper")
        out.append(s)

    def limb(name, link, shape, *a, servo=None, **k):
        """Draw a right part and its mirror image."""
        joint = KINDS.get(servo, servo)
        for side, s in (("right", shape), ("left", kit.mirrored(shape))):
            put(f"{side} {name}", f"{side}_{link}", s, *a, servo=joint and f"{side}_{joint}", **k)

    def middle(name, link, shape, *a, servo=None, **k):
        if c["legs"] == "ten" or "hip roll" not in name:
            put(name, link, shape, *a, servo="yaw" if servo == "neck" else servo, **k)
    if group == "arm":
        limbs.arm(limb, L)
    elif group == "leg" and c["legs"] == "ten":
        limbs.leg(limb, L)
    elif group == "torso":
        trunk.torso(middle, L)
    elif group == "head":
        head.head(middle, L)
    elif group == "fringe":
        head.front_piece(middle)
    elif group == "hair":
        head.hair(middle, L)
    elif group == "more":
        if c["legs"] == "stand":
            stand(put, robot, L)
        added(put, robot)
    return out


def stand(put, robot, L):
    """What a bust stands on: a plate with a post that fills the battery side of the pelvis from below."""
    c, f = robot.dims["config"], robot.dims["foot"]
    top = L.deck-2.5-L.battery[2]-.6-1.6-.1
    for side, s in SIDES:
        lo, hi = sorted((0, s*f["x"][1]))
        x0, x1 = sorted((0, s*12))
        body = kit.join(kit.box((lo, f["y"][0], 0), (hi, f["y"][1], 8)), kit.box((x0, L.leg_y-14, 7.9), (x1, L.leg_y+14, top)))
        put(f"{side} half of the stand", f"{side}_foot", body, "provisional", "metal", mass=c["stand_g"]/2, module="stand", note="Holds the bust until there are legs. Not a finished part.")


def added(put, robot):
    """Parts from the add list of a configuration: a box, a cylinder, a ball or a STEP file on any link."""
    for k, part in enumerate(robot.dims["config"]["add"]):
        name, link = part.get("name"), part.get("link")
        if not name or link not in robot.links:
            raise ValueError(f"add[{k}] needs a name and a link out of {', '.join(robot.links)}")
        shape = own_shape(part)
        shape = shape.rotate(kit.V(0, 0, 0), kit.V(0, 0, 1), part.get("turn_deg", 0)).moved(cq.Location(kit.V(*map(float, part.get("at", (0, 0, 0))))))
        put(name, link, shape, "designed" if part.get("print", False) else "supplier", part.get("colour", "added"), mass=part.get("mass_g"), module="added", note=part.get("note", "Added in the configuration"))


def own_shape(part):
    kinds = [k for k in ("box", "cylinder", "ball", "file") if k in part]
    if len(kinds) != 1:
        raise ValueError(f"{part['name']}: give one of box, cylinder, ball or file")
    v = part[kinds[0]]
    if kinds[0] == "box":
        return cq.Workplane("XY").box(*map(float, v)).val()
    if kinds[0] == "cylinder":
        return cq.Workplane("XY").cylinder(float(v[1]), float(v[0])/2).val()
    if kinds[0] == "ball":
        return cq.Workplane("XY").sphere(float(v)/2).val()
    path = (blocks.size.DESIGN/v).resolve()
    if blocks.size.DESIGN.resolve() not in path.parents:
        raise ValueError(f"{part['name']}: put the file inside the design folder")
    return cq.importers.importStep(str(path)).val()


def write(robot, group, folder):
    """Draw one group into a folder."""
    rows, meshes = [], {}
    for i, r in enumerate(draw(robot, group)):
        meshes[f"p{i}"], meshes[f"f{i}"] = kit.mesh(r.shape)
        r.shape.exportBrep(str(Path(folder)/f"{i}.brep"))
        rows.append({k: getattr(r, k) for k in FIELDS})
    np.savez(Path(folder)/"mesh.npz", **meshes)
    (Path(folder)/"parts.json").write_text(json.dumps(rows), encoding="utf-8")


cad.sd.COLOURS.setdefault("added", "#7d5ba6")
cad.sd.COLOURS.update(hair="#403c39", skin="#f4ccaa", bow="#ee7a76", blush="#eda08c")       # as on the head sheet

if __name__ == "__main__":                                      # one group, asked for by body.solids()
    import body
    write(body.drawn(json.loads(sys.argv[3]), shaped=False), sys.argv[1], sys.argv[2])

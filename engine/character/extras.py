"""What is drawn afresh for every body: the plate a bust stands on, and the parts from the add list of a configuration."""
import re

import cadquery as cq

import kit
import size
from layout import Layout, part

SIDES = (("right", 1), ("left", -1))


def draw(robot):
    out = []

    def put(*a, **k):
        out.append(part(*a, **k))
    if robot.legs == "stand":
        stand(put, robot, Layout(robot.dims["inputs"]))
    added(put, robot)
    return out


def stand(put, robot, L):
    """What a bust stands on: a plate with a post that fills the battery side of the pelvis from below."""
    c, f = robot.dims["config"], robot.dims["foot"]
    top = L.deck-2.5-L.bay_height-.6-1.6-.1
    for side, s in SIDES:
        lo, hi = sorted((0, s*f["x"][1]))
        x0, x1 = sorted((0, s*12))
        body = kit.join(kit.box((lo, f["y"][0], 0), (hi, f["y"][1], 8)), kit.box((x0, L.leg_y-14, 7.9), (x1, L.leg_y+14, top)))
        put(f"{side} half of the stand", f"{side}_foot", body, "provisional", "metal", mass=c["stand_g"]/2, module="stand", note="Holds the bust until there are legs. Not a finished part.")


KEYS = {"name", "link", "box", "cylinder", "ball", "file", "at", "turn_deg", "print", "colour", "mass_g", "power_w", "note"}


def tidy(name):
    """The name of a part as the name of its file."""
    return re.sub(r"[^A-Za-z0-9]+", "-", name).strip("-").lower()


def added(put, robot):
    """Parts from the add list of a configuration: a box, a cylinder, a ball or a STEP file on any link."""
    taken = {}
    for k, part in enumerate(robot.dims["config"]["add"]):
        name, link = part.get("name"), part.get("link")
        if not name or link not in robot.links:
            raise ValueError(f"add[{k}] needs a name and a link out of {', '.join(robot.links)}")
        if not isinstance(name, str) or not (name.isascii() and name.isprintable()) or not tidy(name):
            raise ValueError(f"add[{k}]: {name!r} cannot be a name. Use plain letters, digits and signs: CAD files garble all others, and the part's own file is named after it")
        if taken.setdefault(tidy(name), name) != name:
            raise ValueError(f"add[{k}]: {name!r} and {taken[tidy(name)]!r} would share the file {tidy(name)}.stl. Give one of them another name")
        odd = set(part)-KEYS
        if odd:                                                 # a typing mistake such as mass= would otherwise go unnoticed
            raise ValueError(f"add[{k}], {name}: unknown {', '.join(sorted(odd))}. Known are {', '.join(sorted(KEYS))}")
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
    path = (size.DESIGN/v).resolve()
    if size.DESIGN.resolve() not in path.parents:
        raise ValueError(f"{part['name']}: put the file inside the design folder")
    return from_file(part["name"], path)


def from_file(name, path):
    """All solids of a STEP file as one part. Some programs write them as several shapes side by side, others as one group."""
    if not path.is_file():
        raise ValueError(f"{name}: there is no {path.name} in the design folder")
    found = cq.importers.importStep(str(path)).vals()
    solids = [s for v in found for s in v.Solids()]
    faces = lambda shapes: {f.hashCode() for v in shapes for f in v.Faces()}
    if not solids or faces(found)-faces(solids):
        raise ValueError(f"{name}: {path.name} has surfaces that do not close to a solid, so they have no weight. Export it with solids only")
    return solids[0] if len(solids) == 1 else cq.Compound.makeCompound(solids)

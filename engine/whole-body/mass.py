"""Mass, centre and inertia of every link, read off the solids. Each part is counted once, on the link that carries it."""
import json
import os
from pathlib import Path

import numpy as np

import recipe
import robot as rb
from upper import dm

HERE = Path(__file__).resolve().parent
CACHE = HERE.parents[1]/"runs"/"cache"
FOLDERS = tuple(HERE.parent/n for n in ("whole-body", "sizing", "shoulder", "character"))


def fingerprint(robot):
    """Changes whenever anything that shapes or weighs a part changes: the body itself, the data, the code and the tools."""
    body = dict(links=robot.links, dims=robot.dims, design=robot.design, lower=robot.lower)
    if robot.dims.get("drawn"):
        import blocks
        body = dict(links=robot.links, drawn=blocks.character().fingerprint(robot))         # most settings leave its parts as they are
    elif robot.shapes is None:
        body["upper"] = robot.upper_spec
    data = rb.DATA/"design.json" if robot.shapes is None else recipe.ROOT/"design"/"parts.json"
    return dm.digest(dict(body, data=dm.digest(data), files=recipe.digests(recipe.sources(HERE/"mass.py", folders=FOLDERS)), tools=recipe.tools()))


def size(shape):
    b = shape.BoundingBox()
    return [round(v, 1) for v in (b.xlen, b.ylen, b.zlen)]


def table(robot, cache=True):
    """{link: mass_g, centre_mm, inertia_kgm2 about the link origin} plus the part list."""
    key = fingerprint(robot)
    path = CACHE/f"mass-{key[:20]}.json"
    if cache and path.exists():
        return dict(json.loads(path.read_text(encoding="utf-8")), id=robot.id)          # bodies with the same parts share a table, not a name
    import cad
    rows = cad.everything(robot)
    out = dict(fingerprint=key, links={}, parts=[dict(name=r.name, link=r.link, kind=r.kind, group=r.group, pieces=len(r.shape.Solids()), size_mm=size(r.shape), mass_g=round(r.mass, 4), note=r.note) for r in rows])
    names = [r.name for r in rows]
    if len(set(names)) != len(names):
        raise ValueError(f"Parts listed twice: {sorted({n for n in names if names.count(n) > 1})}")
    if {r.link for r in rows}-set(robot.links):
        raise ValueError("A part hangs on a link that does not exist")
    for link in robot.links:
        mine = [r for r in rows if r.link == link]
        if not mine:
            raise ValueError(f"The link {link} has no parts and no mass")
        out["links"][link] = cad.sd.weigh(mine)
    out["total_g"] = sum(v["mass_g"] for v in out["links"].values())
    if cache:
        CACHE.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(f".{os.getpid()}.tmp")
        tmp.write_text(json.dumps(out)+"\n", encoding="utf-8")
        tmp.replace(path)
    return dict(out, id=robot.id)


def centre(robot, table, angles):
    """Centre of mass in the torso frame for one pose, from the link table and plain rotations."""
    f = rb.frames(robot, rb.complete(robot, angles))
    m = np.array([table["links"][k]["mass_g"] for k in robot.links])
    c = np.array([f[k][0]@np.array(table["links"][k]["centre_mm"])+f[k][1] for k in robot.links])
    return m@c/m.sum()


if __name__ == "__main__":
    for lower in rb.LOWER:
        for servo in ("SCS0009", "STS3032"):
            r = rb.build(lower, servo)
            t = table(r)
            lowers = sum(v["mass_g"] for k, v in t["links"].items() if k not in ("torso", "head", "right_arm", "left_arm", "right_carrier", "left_carrier"))
            print(r.id, "total", round(t["total_g"], 1), "lower links", round(lowers, 1), "centre", np.round(centre(r, t, rb.rest(r)), 2), "foot y", np.round(np.array(r.dims["foot"]["y"])+(r.dims["d"].get("pitch_y") or 0), 1), "foot x", round(r.dims["foot_centre_x"], 1))

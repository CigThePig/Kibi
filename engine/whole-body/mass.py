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


def carried(robot, rows):
    """The same rows with every crank and rod laid where it is at rest, on the link that carries it."""
    if not robot.hung:
        return rows
    import cadquery as cq
    from upper import sd
    f, out = rb.frames(robot, rb.rest(robot)), []
    for r in rows:
        if r.link in robot.hung:
            (R, p), (Q, o) = f[r.link], f[robot.host(r.link)]
            R, p = Q.T@R, Q.T@(p-o)
            r = sd.Solid(r.name, robot.host(r.link), r.shape.moved(cq.Location(cq.Plane(tuple(map(float, p)), tuple(map(float, R[:, 0])), tuple(map(float, R[:, 2]))))), r.kind, r.colour, r.mass, r.note)
        out.append(r)
    return out


def table(robot, cache=True):
    """{link: mass_g, centre_mm, inertia_kgm2 about the link origin} plus the part list."""
    key = fingerprint(robot)
    path = CACHE/f"mass-{key[:20]}.json"
    if cache and path.exists():
        return dict(json.loads(path.read_text(encoding="utf-8")), id=robot.id)          # bodies with the same parts share a table, not a name
    import cad
    rows = cad.everything(robot)
    out = dict(fingerprint=key, links={}, parts=[dict(name=r.name, link=r.link, kind=r.kind, group=r.group, pieces=len(r.shape.Solids()), size_mm=size(r.shape), mass_g=round(r.mass, 4), note=r.note) for r in rows])
    names, rows = [r.name for r in rows], carried(robot, rows)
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


def apart(robot, table):
    """The table for a model in which cranks and rods are bodies of their own, each in its own frame, and the links that carry them weigh that much less."""
    if not robot.hung:
        return table
    import cad
    rows, out = cad.everything(robot), dict(table["links"])
    for link in {*robot.hung, *(robot.host(k) for k in robot.hung)}:
        out[link] = cad.sd.weigh([r for r in rows if r.link == link])
    return dict(table, links=out)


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

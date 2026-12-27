"""Pack solids, traces and gaps into one HTML file. The page draws saved numbers and computes no motion of its own."""
import base64
import gzip
import json

import cadquery as cq
import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

import design as dm
import gaps as g
import judge
import scan as sc
import solids as sd

STEP = 1e-3                     # s between stored samples, the same as the saved traces
ANGLE, LENGTH = 100, 100        # stored as whole 0.01 deg and 0.01 mm
FAR = 320.
SHELLS = ("hair shell", "face", "eye", "blush", "smile", "bow", " ear", "torso right shell", "torso left shell", "arm shell", "band", "forearm", "hand", "shoulder cap")


def pack(array):
    return base64.b64encode(gzip.compress(np.ascontiguousarray(array).tobytes(), 9, mtime=0)).decode()


def coarser(shape):
    """How many times 0.01 mm a stored step has to be, so that whole numbers of 16 bits reach every corner. It is 1 up to 327 mm from the joint."""
    box = Bnd_Box()
    BRepBndLib.Add_s(shape.wrapped, box)
    return max(1, int(np.ceil(np.abs(box.Get()).max()*LENGTH/32767)))


def triangles(shape, tolerance=.12, angle=.35, length=LENGTH, crease=35.):
    """Corners with a shading normal split at creases and a smooth one for the outline. length is the number of stored steps in a mm."""
    v, t = shape.tessellate(tolerance, angle)
    v = np.round(np.array([p.toTuple() for p in v]), 3)
    v, back = np.unique(v, axis=0, return_inverse=True)
    t = back.ravel()[np.array(t)]
    t = t[(t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])]
    cross = np.cross(v[t[:, 1]]-v[t[:, 0]], v[t[:, 2]]-v[t[:, 0]])
    size = np.linalg.norm(cross, axis=1)
    t, cross = t[size > 1e-9], cross[size > 1e-9]
    unit = cross/np.linalg.norm(cross, axis=1, keepdims=True)
    # Weighted by corner angle so a finely split face does not dominate.
    a, b = v[t[:, [1, 2, 0]]]-v[t], v[t[:, [2, 0, 1]]]-v[t]
    turn = np.arccos(np.clip((a*b).sum(2)/np.maximum(np.linalg.norm(a, axis=2)*np.linalg.norm(b, axis=2), 1e-12), -1, 1))
    order = np.argsort(t.ravel(), kind="stable")
    corner, face = t.ravel()[order], order//3
    weight = turn.ravel()[order]
    start = np.searchsorted(corner, np.arange(len(v)+1))
    shade, hull = np.zeros((len(t), 3, 3)), np.zeros((len(v), 3))
    limit = np.cos(np.radians(crease))
    for i in range(len(v)):
        s = slice(start[i], start[i+1])
        f, w = face[s], weight[s]
        n = unit[f]
        hull[i] = (n*w[:, None]).sum(0)
        near = (n@n.T) > limit
        for k, o in enumerate(order[s]):
            shade[o//3, o % 3] = (n[near[k]]*w[near[k], None]).sum(0)
    rows = np.concatenate([v[t], shade/np.maximum(np.linalg.norm(shade, axis=2, keepdims=True), 1e-9),
                           (hull/np.maximum(np.linalg.norm(hull, axis=1, keepdims=True), 1e-9))[t]], 2).reshape(-1, 9)
    out = np.concatenate([np.round(rows[:, :3]*length), np.round(rows[:, 3:]*32000)], 1).astype(np.int16)
    out, index = np.unique(out, axis=0, return_inverse=True)
    return out, index.ravel().astype(np.uint16 if len(out) < 65536 else np.uint32)


def placeholder(spec):
    """Legs that only hold the space and the silhouette. They stay inside the lower body envelope and never move."""
    l, top = spec["legs"], spec["torso"]["bottom"]
    w, floor = l["half_width"], l["floor"]
    out = []
    def add(name, shape, colour):
        out.append((name, shape, colour))
    add("hips", cq.Workplane("XY").box(30, 24, 10).edges("|Y").fillet(4.5).val().moved(cq.Location(cq.Vector(0, -1, top-4.8))), "dark")
    for s in (-1, 1):
        x = s*11.6
        leg = lambda r, z0, z1: cq.Workplane("XY").circle(r).workplane(offset=z1-z0).circle(r*.92).loft().val().moved(cq.Location(cq.Vector(x, 0, z0)))
        side = "right" if s > 0 else "left"
        add(f"{side} thigh", leg(9.4, top-34, top-10), "shell")
        add(f"{side} knee", sd.cyl("x", 6.2, x-7, x+7, (0, top-37)), "dark")
        add(f"{side} shin", leg(10., floor+13, top-40), "shell")
        foot = cq.Workplane("XY").box(20, 34, 13, centered=(True, True, False)).edges("|Z").fillet(5).edges(">Z").fillet(4).val()
        add(f"{side} foot", foot.moved(cq.Location(cq.Vector(x, 2.8, floor))), "shell")
    solid = [s for _, s, _ in out]
    b = cq.Compound.makeCompound(solid).BoundingBox()
    if b.xmax > w+.01 or b.ymax > l["half_depth"]+.01 or b.zmin < floor-.01:
        raise ValueError("The placeholder legs leave their envelope")
    return out


class Meshes:
    """Each distinct solid is stored once. The left shoulder is drawn as a mirror image.

    A row has the first corner, the number of corners, and the same for the indices. Only a part that reaches very far has a fifth number: the mm in one stored step.
    """
    def __init__(self):
        self.vertices, self.indices, self.rows, self.count, self.known = [], [], [], 0, {}

    def add(self, shape, tolerance=.12, angle=.35):
        k = coarser(shape)
        v, i = triangles(shape, tolerance, angle, LENGTH/k)
        key = dm.digest(v.tobytes()+i.tobytes()+bytes(str(k), "ascii")*(k > 1))
        if key not in self.known:
            self.known[key] = len(self.rows)
            self.rows.append([self.count, len(v), sum(len(x) for x in self.indices), len(i)]+[k/LENGTH]*(k > 1))
            self.vertices.append(v), self.indices.append(i.astype(np.uint32))
            self.count += len(v)
        return self.known[key]


def parts_of(key, spec, meshes):
    rows = sd.assembly(key, spec, sides=("right",))
    out = []
    for r in rows:
        name = r.name.removeprefix("right ") if r.link.startswith("right_") else r.name
        shell = any(n in name for n in SHELLS) and r.kind != "provisional"
        out.append(dict(name=name, link=r.link.replace("right_", ""), mesh=meshes.add(r.shape), kind=r.kind, colour=r.colour, shell=shell, mass_g=round(r.mass, 2), note=r.note))
    for name, s, colour in placeholder(spec):
        out.append(dict(name=name, link="torso", mesh=meshes.add(s), kind="placeholder", colour=colour, shell=False, mass_g=0, note="Space for a lower body. Not designed or simulated."))
    return out


def nearest(design, q, fore_aft=0., coarse=16, margin=1.5):
    """Closest pair at every stored instant, for the head and for the body, with both points.

    Pairs are picked on a 16 ms grid with a margin and then measured at every sample. The certified numbers
    come from scan.py. This series only feeds the display.
    """
    f = dm.frames(q, design.pivot, fore_aft)
    grid = np.unique(np.r_[np.arange(0, len(q), coarse), len(q)-1])
    cut = {l: (r[grid], p[grid]) for l, (r, p) in f.items()}
    chosen = sc.moving(design)
    groups = {"head": [], "body": []}
    for i, j in chosen:
        groups["head" if sc.kind(design.parts[i], design.parts[j]) == "head" else "body"].append((i, j))
    out = {}
    for name, pairs in groups.items():
        # Bounding balls come first. They rule out most pairs for almost nothing.
        ball = {}
        for x in {x for p in pairs for x in p}:
            part = design.parts[x]
            ball[x] = cut[part.link][0]@part.shape.centre+cut[part.link][1], part.shape.reach
        low = np.array([np.linalg.norm(ball[i][0]-ball[j][0], axis=1)-ball[i][1]-ball[j][1] for i, j in pairs])
        value = np.full(low.shape, np.inf)
        for k in np.argsort(low.min(1)):
            todo = low[k] < value.min(0)+margin
            if todo.any():
                a, b = (design.parts[x] for x in pairs[k])
                near = g.floor(a.shape, b.shape, *(x[todo] for x in cut[a.link]), *(x[todo] for x in cut[b.link])) < value.min(0)[todo]+margin
                todo[np.flatnonzero(todo)[~near]] = False
            if todo.any():
                value[k, todo] = g.measure(a.shape, b.shape, *(x[todo] for x in cut[a.link]), *(x[todo] for x in cut[b.link]))
        close = value < value.min(0)+margin
        gap, pair, points = np.full(len(q), np.inf), np.zeros(len(q), int), np.zeros((len(q), 6))
        spans = np.minimum(np.searchsorted(grid, np.arange(len(q)), side="right")-1, len(grid)-2)
        for k in np.flatnonzero(close.any(1)):
            a, b = (design.parts[x] for x in pairs[k])
            use = np.flatnonzero(close[k][spans] | close[k][spans+1])      # both intervals beside a grid sample that is close
            d, p, r = g.measure(a.shape, b.shape, *(x[use] for x in f[a.link]), *(x[use] for x in f[b.link]), witness=True)
            better = d < gap[use]
            gap[use[better]], pair[use[better]] = d[better], k
            points[use[better]] = np.c_[p, r][better]
        out[name] = dict(gap=gap, pair=[pairs[k] for k in pair], points=points)
    return out


def trace(job):
    """One playable run: requested and achieved angles, gaps and points as whole numbers."""
    key, spec, path, q, fore, dims, torque = job
    design = dm.build(key, dm.stressed(spec, **dims) if dims else spec)
    if dims:                    # placement errors move the head over the pivot, not the pivot in the torso
        body = dm.build(key, dm.stressed(spec, radius=dims["radius"]))
        a, b = nearest(design, q, fore), nearest(body, q, 0.)
        near = dict(head=a["head"], body=b["body"])
    else:
        near = nearest(design, q, fore)
    names = sorted({p for n in near.values() for p in n["pair"]})
    index = {p: i for i, p in enumerate(names)}
    whole = lambda v, k: np.round(np.clip(v, -FAR, FAR)*k).astype(np.int16)
    n = len(q)
    block = np.concatenate([whole(path, ANGLE), whole(q, ANGLE), whole(torque, 10)]
                           + [np.c_[whole(near[c]["gap"], LENGTH), np.array([index[p] for p in near[c]["pair"]], np.int16), whole(near[c]["points"], LENGTH)] for c in ("head", "body")], 1)
    assert block.shape == (n, 31)
    return block, [[design.parts[i].name, design.parts[j].name, design.parts[i].link, design.parts[j].link] for i, j in names]


def columns(block):
    """Differences along time, one column after another. Repeats then compress to almost nothing."""
    return np.diff(block, axis=0, prepend=np.zeros((1, block.shape[1]), np.int16)).T.astype(np.int16)


def write(path, template, designs, runs, info):
    """designs: id -> parts. runs: list of dicts with block and labels. info: everything the panels print."""
    meshes, listed = designs.pop("meshes"), designs
    data = dict(info=info, designs=listed, meshes=meshes.rows,
                vertices=pack(np.concatenate(meshes.vertices)), indices=pack(np.concatenate(meshes.indices)),
                colours=sd.COLOURS,
                runs=[{**{k: v for k, v in r.items() if k != "block"}, "samples": len(r["block"]), "data": pack(columns(r["block"]))} for r in runs])
    text = template.read_text(encoding="utf-8")
    body = json.dumps(judge.plain(data), separators=(",", ":"), ensure_ascii=False).replace("</", "<\\/")
    if text.count("/*DATA*/null") != 1:
        raise ValueError("The template needs exactly one place for the data")
    path.write_text(text.replace("/*DATA*/null", body), encoding="utf-8")
    return path.stat().st_size

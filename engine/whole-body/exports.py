"""Files for a workshop: STEP assemblies, printable STL parts, fixtures, the parts list and the assembly order. Each file is read back and checked.

    python exports.py OUT [L2-SC09 L10-SC09 ...]
"""
from concurrent.futures import ProcessPoolExecutor
import csv
import hashlib
import json
from multiprocessing import get_context
import os
from pathlib import Path
import struct
import sys

import cadquery as cq
from OCP.Bnd import Bnd_Box
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.GeomAbs import GeomAbs_Cylinder
import numpy as np

import build_order
import cad
import clearances
import costs
import first_test
import fixtures
import mass
import robot as rb
import sections

BED = [((1, 0, 0), 0), ((1, 0, 0), 180), ((1, 0, 0), 90), ((1, 0, 0), -90), ((0, 1, 0), 90), ((0, 1, 0), -90)]
# Pins and horns with the parts they must line up with, for the design to build first. (piece, partner, largest radial clearance in mm)
MATES = {
    "L2": [("waist idler pin", "waist yoke"), ("waist idler pin", "pelvis"), ("hip idler pin", "thighs"), ("hip idler pin", "pelvis"), ("pelvis rod pins", "squat servo keeper"), ("pelvis rod pins", "pelvis"), ("pelvis rod pins", "right upper rod"), ("pelvis rod pins", "left upper rod")]
          + [(f"{s} knee pins", f"{s} {p}") for s in ("right", "left") for p in ("inner knee plate", "outer knee plate", "shin", "upper rod", "lower rod")]+[(f"{s} knee pins", "thighs") for s in ("right", "left")]
          + [(f"{s} foot pins", f"{s} {p}") for s in ("right", "left") for p in ("foot", "shin", "lower rod")],
    "L10": [(f"{s} {a}", f"{s} {b}") for s in ("right", "left") for a, b in (("thigh idler pins", "thigh"), ("thigh idler pins", "hip block"), ("thigh idler pins", "shin"), ("shin idler pin", "shin"), ("shin idler pin", "ankle block"))],
}
LOOSE = .16


def cylinders(shape):
    """(point, direction, radius) of every cylindrical face."""
    out = []
    for f in shape.Faces():
        a = BRepAdaptor_Surface(f.wrapped)
        if a.GetType() == GeomAbs_Cylinder:
            c = a.Cylinder()
            p, d = c.Axis().Location(), c.Axis().Direction()
            out.append((np.array([p.X(), p.Y(), p.Z()]), np.array([d.X(), d.Y(), d.Z()]), c.Radius()))
    return out


def mating(named, lower):
    """Each pin must share its axis with a hole of its partner, no smaller than the pin and not loose."""
    seen = {n: cylinders(named[n]) for n in {x for m in MATES[lower] for x in m}}
    rows = []
    for a, b in MATES[lower]:
        best = None
        for p, d, r in seen[a]:
            for q, e, s in seen[b]:
                if abs(abs(d@e)-1) > 1e-6 or not r-1e-6 <= s <= r+LOOSE:
                    continue
                off = float(np.linalg.norm(np.cross(q-p, d)))
                if best is None or off < best[0]:
                    best = off, float(s-r)
        rows.append(dict(pin=a, part=b, off_axis_mm=None if best is None else round(best[0], 4), clearance_mm=None if best is None else round(best[1], 3), ok=best is not None and best[0] < .02))
    return rows


def step(robot, path):
    """Write one assembly, read it back and compare names, solids, places and mating parts with the design."""
    rows = cad.everything(robot)
    placed = clearances.posed(robot, rows, rb.rest(robot))
    # Place the floor at zero, as a person would measure it.
    blocks = robot.shapes is not None
    shoulder, tall = (robot.dims["heights"]["shoulder"], robot.dims["config"]["height_mm"]) if blocks else (145, 250)
    placed = [s.moved(cq.Location(cq.Vector(0, 0, shoulder))) for s in placed]
    a = cq.Assembly(name=robot.id)
    for r, s in zip(rows, placed):
        h = cad.sd.COLOURS[r.colour]
        a.add(s, name=r.name, color=cq.Color(*(int(h[i:i+2], 16)/255 for i in (1, 3, 5))))
    a.export(str(path), mode="default")
    loaded = cq.Assembly.importStep(str(path)).objects
    lost = [r.name for r in rows if r.name not in loaded]
    if lost:
        raise ValueError(f"{path.name} lost {lost[:5]}")
    named = {r.name: loaded[r.name].toCompound() for r in rows}
    shift = volume = 0.
    count = 0
    for r, s in zip(rows, placed):
        q = named[r.name]
        if len(q.Solids()) != len(s.Solids()):
            raise ValueError(f"{r.name} came back with {len(q.Solids())} solids instead of {len(s.Solids())}")
        count += len(q.Solids())
        shift = max(shift, (cq.Shape.centerOfMass(q)-cq.Shape.centerOfMass(s)).Length)
        volume = max(volume, abs(q.Volume()/s.Volume()-1))
    body = cq.Compound.makeCompound([named[r.name] for r in rows if "bow" not in r.name]).BoundingBox()
    mates = [] if blocks else mating(named, robot.lower)
    ok = shift < .01 and volume < 1e-3 and abs(body.zmin) < .01 and abs(body.zmax-tall) < .05 and all(m["ok"] for m in mates)
    return dict(file=path.name, solids=count, largest_shift_mm=round(shift, 5), largest_volume_change=round(volume, 7), height_mm=round(body.zmax-body.zmin, 3), floor_mm=round(body.zmin, 4), mates=mates, ok=bool(ok))


# --- STL -------------------------------------------------------------------

def lay(shape):
    """Turn a part so the largest flat patch lies on the printer's bed. Only a suggestion."""
    best = None
    for axis, deg in BED:
        s = shape.rotate(cq.Vector(0, 0, 0), cq.Vector(*axis), deg) if deg else shape
        z = s.BoundingBox().zmin
        area = sum(f.Area() for f in s.Faces() if f.geomType() == "PLANE" and abs(f.Center().z-z) < 1e-3)
        if best is None or area > best[0]+1e-6:
            best = area, s
    b = best[1].BoundingBox()
    return best[1].moved(cq.Location(cq.Vector(-(b.xmin+b.xmax)/2, -(b.ymin+b.ymax)/2, -b.zmin)))


def triangles(shape, tolerance=.02, angle=.12):
    v, t = shape.tessellate(tolerance, angle)
    return np.array([p.toTuple() for p in v])[np.array(t)]


def write_stl(path, tri):
    n = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    row = np.zeros(len(tri), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    row["n"], row["v"] = n, tri
    path.write_bytes(b"Kibi, millimetres".ljust(80)+struct.pack("<I", len(tri))+row.tobytes())


def read_stl(path):
    raw = path.read_bytes()
    n = struct.unpack("<I", raw[80:84])[0]
    if len(raw) != 84+50*n:
        raise ValueError(f"{path.name} is cut short")
    return np.frombuffer(raw[84:], dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])["v"].astype(float)


def mesh_facts(tri):
    """Closed surface, consistent winding, volume and size."""
    v, index = np.unique(np.round(tri.reshape(-1, 3), 4), axis=0, return_inverse=True)
    f = index.reshape(-1, 3)
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    edges = np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
    forward = {}
    for a, b in edges.tolist():
        forward[a, b] = forward.get((a, b), 0)+1
    open_ = sum(1 for (a, b), n in forward.items() if forward.get((b, a), 0) != n)
    volume = float(np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum()/6)
    return dict(triangles=len(f), open_edges=open_, volume_mm3=volume, size_mm=(tri.reshape(-1, 3).max(0)-tri.reshape(-1, 3).min(0)).round(3).tolist())


def extent(shape):
    """Size of the exact surface. The kernel's quick box can be 0.1 mm too large around rounded faces."""
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape.wrapped, b, False, False)
    x0, y0, z0, x1, y1, z1 = b.Get()
    return [x1-x0, y1-y0, z1-z0]


def stl(folder, name, shape, note=""):
    solid = lay(shape)
    path = folder/f"{name.replace(' ', '-')}.stl"
    write_stl(path, triangles(solid))
    m = mesh_facts(read_stl(path))
    size = extent(solid)
    good = m["open_edges"] == 0 and abs(m["volume_mm3"]/solid.Volume()-1) < .01 and max(abs(np.array(size)-m["size_mm"])) < .06 and len(solid.Solids()) == 1
    return dict(file=f"{folder.name}/{path.name}", part=name, pieces=len(solid.Solids()), triangles=m["triangles"], open_edges=m["open_edges"], volume_cm3=round(m["volume_mm3"]/1000, 3), size_mm=[round(v, 1) for v in size], note=note, ok=bool(good))


def prints(robot, folder, groups=("lower",)):
    folder.mkdir(parents=True, exist_ok=True)
    return [stl(folder, r.name, r.shape, r.note) for r in cad.everything(robot) if r.group in groups and r.kind in ("designed", "cosmetic") and "tube" not in r.name and "pin" not in r.name and "shaft" not in r.name]


# --- lists -----------------------------------------------------------------

def parts_list(path, robot, table):
    """Every solid of the robot once, with its mass, next to the priced rows."""
    with Path(path).open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["design", "group", "link", "part", "pieces", "kind", "size_mm", "mass_g", "note"])
        for p in table["parts"]:
            w.writerow([robot.id, p["group"], p["link"], p["name"], p["pieces"], p["kind"], " x ".join(str(v) for v in p["size_mm"]), round(p["mass_g"], 2), p["note"]])


def sums(folder):
    rows = [f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(folder)}" for p in sorted(folder.rglob("*")) if p.is_file() and p.name != "SHA256SUMS"]
    (folder/"SHA256SUMS").write_text("\n".join(rows)+"\n", encoding="utf-8")


def task(job):
    """One independent piece of work, run in its own process."""
    what, cid, out = job
    out = Path(out)
    c = rb.read("candidates")["candidates"][cid]
    r = rb.build(c["lower"], c["servos"])
    t = mass.table(r)
    if what == "assembly":
        parts_list(out/f"parts-{cid}.csv", r, t)
        return dict(steps=[step(r, out/f"Kibi-{cid}.step")], priced=costs.robot_cost(r, t))
    if what == "prints":
        return dict(prints=prints(r, out/f"print-{cid}"))
    if what == "upper":
        return dict(prints=prints(r, out/"print-B2-upper-body", ("upper",)))
    if what == "first":
        told = first_test.predict()
        first_test.save(out/"first-test.json", told)
        (out/"first-test.svg").write_text(first_test.chart(told), encoding="utf-8")
        return {}
    if what == "sections":
        (out/"sections.svg").write_text(sections.sheet(), encoding="utf-8")
        return {}
    if what == "order":
        (out/"assembly.md").write_text(build_order.guide(), encoding="utf-8")
        return dict(build_order=build_order.check(r), screws=build_order.tools(r))
    shapes, facts = fixtures.everything(r, t)
    folder = out/"print-fixtures"
    folder.mkdir(exist_ok=True)
    needed = [(n, s.Volume()/1000, 2 if n == "scale post" or n.startswith("dummy") else 1) for n, (s, _) in shapes.items() if "STS3032" not in n]
    first = costs.first_experiment(r, t, needed)
    costs.write(out/"first-experiment.csv", [dict(id="first experiment", rows=first["rows"])])
    return dict(fixtures=[stl(folder, n, s, note) for n, (s, note) in shapes.items()], fixture_facts=facts, first_experiment={k: v for k, v in first.items() if k != "rows"})


def main(out, ids=("L2-SC09", "L10-SC09")):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    best = rb.read("candidates")["recommended"]
    jobs = [(w, i, str(out)) for i in ids for w in ("assembly", "prints")]+([(w, best, str(out)) for w in ("upper", "order", "fixtures", "sections", "first")] if best in ids else [])
    report = dict(schema="kibi-full-body-workshop-1", note="Drawn parts. Nothing has been printed or assembled.", steps=[], prints=[], fixtures=[])
    priced = []
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1), mp_context=get_context("spawn")) as crew:
        for found in crew.map(task, jobs):
            for k, v in found.items():
                if k == "priced":
                    priced.append(v)
                elif isinstance(report.get(k), list):
                    report[k] += v
                else:
                    report[k] = v
    costs.write(out/"prices.csv", priced)
    report["ok"] = bool(all(s["ok"] for s in report["steps"]) and all(p["ok"] for p in report["prints"]+report["fixtures"]) and report.get("build_order", {"ok": True})["ok"] and all(not s["blocked_by"] for s in report.get("screws", [])))
    (out/"workshop.json").write_text(json.dumps(report, indent=1)+"\n", encoding="utf-8")
    sums(out)
    return report


def tell(r):
    """Say what was found. Files that fail their own checks end the command with an error, after everything is saved."""
    for s in r["steps"]:
        print(s["file"], "ok" if s["ok"] else "PROBLEM", {k: s[k] for k in ("solids", "largest_shift_mm", "largest_volume_change", "height_mm", "floor_mm")}, [m for m in s["mates"] if not m["ok"]])
    bad = [p for p in r["prints"]+r["fixtures"] if not p["ok"]]
    print(len(r["prints"])+len(r["fixtures"]), "STL files,", len(bad), "with problems")
    for p in bad:
        print("  ", p)
    print("build order", r.get("build_order", {}).get("ok"), "all", r["ok"])
    if not r["ok"]:
        raise SystemExit("The workshop files failed their checks. See workshop.json.")


if __name__ == "__main__":
    tell(main(sys.argv[1], sys.argv[2:] or ("L2-SC09", "L10-SC09")))

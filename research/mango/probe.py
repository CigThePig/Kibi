"""Optional comparison against Mango's kinematic engine. No robot connection."""
import hashlib
import json
import math
from pathlib import Path
import sys

import build123d as cad

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "shoulder"))
import sweep

# Mango revision 46da2b5dad82918612321c8335a8a0e42a31316b. Load only the two reviewed files.
SOURCES = {
    "plan": "8add4843821ea7d0d61050b34091faca14c1c00d8aa12b3dcb7132a9b0d7bb36",
    "simulate": "d9c30262404be12c930d0a365260350474f4084515c011970690f99cac473dbe",
}


def engine(root):
    scripts = root.resolve() / ".agents/skills/mango/scripts"
    for name, digest in SOURCES.items():
        data = (scripts / (name + ".py")).read_bytes().replace(b"\r\n", b"\n")
        if hashlib.sha256(data).hexdigest() != digest or name in sys.modules:
            raise ValueError(f"Expected a fresh process and pinned Mango {name}.py")
    sys.path.insert(0, str(scripts))
    import simulate
    return simulate


def run(sim, edge, angle, counts, *, reverse=False, obstruction=False):
    h, d, radius = sweep.stressed(edge, 18)
    # Shift the shoulder up so the full cylinder is above Mango's ground plane.
    z = 80
    block = {"min": [d-96, -32, z+h], "max": [d, 32, z+h+80]}
    if obstruction:
        # A small fixed obstacle through the arm at 90°, clear at both ends.
        block = {"min": [52, -3, z-2], "max": [56, 3, z+2]}
    parts = {
        "mount": cad.Box(4, 4, 4).moved(cad.Location((-12, 0, z))),
        "arm": cad.Cylinder(radius, sweep.LENGTH).moved(cad.Location((0, 0, z-sweep.LENGTH/2))),
    }
    motion = {
        "frame": {"forward": "+y", "origin": "80 mm below shoulder"},
        "joints": [{"id": "raise", "type": "revolute", "parent": "mount", "child": "arm",
                    "origin": [0, 0, z], "axis": [0, -1, 0]}],
        "actuators": [{"id": "drive", "part": "mount", "joint": "raise",
                       "counts_per_rev": 3600, "direction": -1 if reverse else 1}],
        "commands": [{"start_s": 0, "duration_s": 1, "counts": {"drive": counts}}],
        "rotation": {"joint": "raise", "degrees": angle, "duration_s": 1,
                     "tolerance_deg": 0.01, "requirement": "stroke"},
        "obstacles": [{"id": "zone", "box": block, "clearance": sweep.MIN_GAP,
                       "requirement": "margin"}],
    }
    spec = {"parameters": {}, "parts": [{"id": p} for p in parts],
            "requirements": [{"id": "stroke"}, {"id": "margin"}], "motion": motion}
    result = sim.simulate(spec, parts, timestep=1 if obstruction else 0.01)
    gap = result.metrics["motion_clear_zone"]
    checks = {r["id"]: r["status"] for r in result.rows}
    if checks["motion_rotation"] != ("fail" if reverse else "pass"):
        raise ValueError(checks)
    if not reverse:
        expected = 0 if obstruction else max(0, sweep.gap(edge, 18, angle-sweep.TARGET))
        if (not math.isclose(gap["mm"], expected, abs_tol=1e-5)
                or checks["motion_clear_zone"] != ("pass" if expected >= sweep.MIN_GAP else "fail")):
            raise ValueError((expected, gap))
        if obstruction and not 0 < gap["failed_at_s"] < 1:
            raise ValueError("Missed the between-sample obstacle")
        if not obstruction and expected < sweep.MIN_GAP:
            crossing = sweep.angle_at(edge, 18, sweep.MIN_GAP) / angle
            if not math.isclose(gap["failed_at_s"], crossing, abs_tol=0.0002):
                raise ValueError(("Unexpected crossing time", crossing, gap))
    return dict(min_mm=round(gap["mm"], 6), first_below_margin_s=gap["failed_at_s"], **checks)


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("Usage: python probe.py /path/to/mango")
    sim = engine(Path(sys.argv[1]))
    strokes = [(120, 1200), (121, 1210), (122, 1220), (123, 1230)]
    rows = {f"{edge}mm-{angle}deg": run(sim, edge, angle, counts)
            for edge in (22, 23) for angle, counts in strokes}
    rows["reversed"] = run(sim, 22, 120, 1200, reverse=True)
    rows["mid-stroke"] = run(sim, 22, 120, 1200, obstruction=True)
    print(json.dumps({"build123d": cad.__version__, "cases": rows}, indent=2))

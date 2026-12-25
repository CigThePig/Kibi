"""Screen Kibi's shoulder against the fixed head. Run from any directory."""
import argparse
import csv
import itertools
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
DATA = HERE.parents[1] / "reference/kibi-25cm"
RECORD = json.loads((DATA / "dimensions.json").read_text(encoding="utf-8"))
CASE = RECORD["case"]
INPUTS = RECORD["inputs"]
TARGET = CASE["side_deg"]
MIN_GAP = CASE["minimum_gap_mm"]
LENGTH = INPUTS["arm_length_mm"]["value"]
RADIUS = INPUTS["arm_radius_mm"]["value"]
EDGE = INPUTS["head_lower_edge_above_pivot_mm"]
OVERHANG = INPUTS["overhang_mm"]
TRIAL = (EDGE["value"], OVERHANG["value"])
RAISED = (TRIAL[0] + 1, TRIAL[1])
GRID = tuple(itertools.product(range(15, 26), range(12, 21)))
ERRORS = (0, 1, 2, 3)


def stressed(edge, overhang):
    """Extreme dimensions that reduce clearance for a lateral raise above 90°."""
    return (edge - EDGE["variation_mm"], overhang + OVERHANG["variation_mm"],
            RADIUS + INPUTS["arm_radius_mm"]["variation_mm"])


def gap(edge, overhang, error=0):
    """Signed normal projection in mm. Positive angle error raises the arm."""
    if CASE["front_deg"] != 0 or not 90 <= TARGET + error <= 150:
        raise ValueError("This model only covers lateral raises from 90° to 150°")
    h, d, radius = stressed(edge, overhang)
    angle = math.radians(TARGET + error)
    along = d * math.sin(angle) - h * math.cos(angle)
    if not 0 < along < LENGTH:
        raise ValueError("Corner falls outside the arm span")
    return h * math.sin(angle) + d * math.cos(angle) - radius


def angle_at(edge, overhang, clearance):
    """Absolute side angle in degrees at a requested gap on the descending curve."""
    h, d, radius = stressed(edge, overhang)
    angle = 90 + math.degrees(math.atan2(h, d) - math.asin(
        (radius + clearance) / math.hypot(h, d)))
    if not math.isclose(gap(edge, overhang, angle - TARGET), clearance, abs_tol=1e-9):
        raise ValueError("Could not locate a crossing on this arm")
    return angle


def summary():
    counts = [sum(gap(*pair, e) >= MIN_GAP for pair in GRID) for e in ERRORS]
    return {
        "evidence": "calculated, fixed head, illustrative variation",
        "target_deg": TARGET, "additional_raise_deg": ERRORS,
        "minimum_gap_mm": MIN_GAP, "grid_size": len(GRID), "counts": counts,
        "variants": [
            {"edge_mm": h, "overhang_mm": d,
             "gap_mm": [round(gap(h, d, e), 6) for e in ERRORS],
             "at_minimum_deg": round(angle_at(h, d, MIN_GAP), 6),
             "first_contact_deg": round(angle_at(h, d, 0), 6)}
            for h, d in (TRIAL, RAISED)
        ],
    }


def check_solids():
    """Compare independent finite solids with the analytic result at all grid poses."""
    from cadquery import Solid

    intersections = 0
    greatest_error = 0
    for (edge, overhang), error in itertools.product(GRID, ERRORS):
        h, d, radius = stressed(edge, overhang)
        head = Solid.makeBox(96, 64, 80, (d - 96, -32, h))
        arm = Solid.makeCylinder(radius, LENGTH, (0, 0, 0), (0, 0, -1))
        arm = arm.rotate((0, 0, 0), (0, -1, 0), TARGET + error)
        predicted = gap(edge, overhang, error)
        distance = head.distance(arm)
        difference = abs(distance - max(0, predicted))
        if not difference <= 1e-6:
            raise ValueError((edge, overhang, error, predicted, distance))
        greatest_error = max(greatest_error, difference)
        if predicted < 0:
            if not head.intersect(arm).Volume() > 0:
                raise ValueError(f"Expected overlap at {edge}/{overhang}, +{error}°")
            intersections += 1
    return {"poses": len(GRID) * len(ERRORS), "positive_volume_overlaps": intersections,
            "max_distance_difference_mm": greatest_error}


def write_grid(stream):
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(["edge_mm", "overhang_mm", *[f"gap_{TARGET+e}deg_mm" for e in ERRORS]])
    for pair in GRID:
        writer.writerow([*pair, *[f"{gap(*pair, e):.6f}" for e in ERRORS]])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cad", action="store_true", help="Check all poses with CadQuery")
    parser.add_argument("--csv", type=Path, help="Write the grid to a new CSV file")
    args = parser.parse_args()
    result = summary()
    if args.cad:
        result["solid_check"] = check_solids()
    if args.csv:
        with args.csv.open("x", newline="", encoding="utf-8") as stream:
            write_grid(stream)
    print(json.dumps(result, indent=2))

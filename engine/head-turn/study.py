"""Read and validate the one versioned input file. Existing dimensions stay in their records."""
from dataclasses import dataclass
import copy
import hashlib
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ENGINE = HERE.parent
ROOT = ENGINE.parent
DATA = ROOT/"reference"/"kibi-25cm"
if str(ENGINE/"calibration") not in sys.path:
    sys.path.append(str(ENGINE/"calibration"))

INPUTS = DATA/"head-turn"/"inputs.json"
# The 25 cm inputs are kept byte for byte, so the paths written in them still name the old folders.
MOVED = {"../workflow/proposed-record.json": DATA/"dimensions.json", "../wave/study.json": DATA/"head-turn"/"first-wave.json",
         "../shoulder/fixtures/calibration.csv": DATA/"calibration"/"calibration.csv", "../shoulder/fixtures/wave.csv": DATA/"calibration"/"wave.csv"}
# Overrides must be named, in these units, and stay near a 250 mm robot.
OVERRIDES = {
    "head_width_mm": (60, 160), "head_depth_mm": (30, 130), "head_height_mm": (40, 140),
    "arm_length_mm": (40, 150), "arm_radius_mm": (4, 12), "cover_radius_mm": (6, 20),
    "turn_deg": (5, 60), "turn_half_duration_s": (0.1, 0.6),
}


@dataclass(frozen=True)
class Study:
    spec: dict
    size: tuple
    length: float
    radius: float
    cover: float
    turn: float
    half: float
    variation: dict
    target: float
    paths: dict

    @property
    def minimum(self):
        return self.spec["limits"]["minimum_gap_mm"]

    @property
    def precision(self):
        return self.spec["limits"]["precision_mm"]


def digest(data):
    if isinstance(data, Path):
        data = data.read_bytes()
    return hashlib.sha256(data).hexdigest()


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


def number(value, low, high, name):
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{name} must be a number from {low} to {high}, got {value!r}")
    return value


def grid(spec, mode):
    raw = spec["grid" if mode == "full" else "quick_grid"]
    values = {}
    for key, (low, high) in dict(edge_mm=(12, 40), overhang_mm=(5, 35), relief_mm=(0, 15)).items():
        row = [number(v, low, high, key) for v in raw[key]]
        if not row or row != sorted(set(row)):
            raise ValueError(f"{key} needs distinct increasing values")
        values[key] = row
        if spec["reference"][key] not in row:
            raise ValueError(f"The reference {key} must stay in the grid")
    d = raw["delay_ms"]
    if any(type(v) is not int for v in d.values()) or d["step"] < 10 or d["step"] % 10 or d["from"] % 10:
        raise ValueError("Delays must be whole multiples of the 10 ms trace interval")
    delays = list(range(d["from"], d["to"]+1, d["step"]))
    if not delays or delays[0] != 0 or delays[-1] > 600:
        raise ValueError("Delays must start at 0 ms and end by 600 ms")
    values["delay_ms"] = delays
    return values


def load(path=INPUTS, overrides=None):
    spec = json.loads(Path(path).read_text(encoding="utf-8"))
    if spec.get("schema") != "kibi-optimizer-1":
        raise ValueError("Unknown input schema")
    if spec["units"] != {"length": "mm", "angle": "deg", "time": "s"}:
        raise ValueError("Inputs must use mm, degrees and seconds")
    spec = copy.deepcopy(spec)
    spec["overrides"] = {**spec["overrides"], **(overrides or {})}
    for key, value in spec["overrides"].items():
        if key not in OVERRIDES:
            raise ValueError(f"Unknown override {key}. Choose from {', '.join(OVERRIDES)}")
        number(value, *OVERRIDES[key], key)
    paths = {k: MOVED[p] if p in MOVED else (Path(path).parent/p).resolve() for k, p in spec["sources"].items()}
    record, study = (json.loads(paths[k].read_text(encoding="utf-8")) for k in ("record", "study"))
    inputs, case = record["inputs"], record["case"]
    if case["minimum_gap_mm"] != spec["limits"]["minimum_gap_mm"]:
        raise ValueError("The trial gap is fixed by the project record")
    if spec["limits"]["minimum_gap_mm"] != 1:
        raise ValueError("Keep the 1 mm trial gap")
    if spec["relief"]["profile"] != "chamfer" or spec["relief"]["frame"] != "head":
        raise ValueError("Only a chamfer fixed to the head is modelled")
    number(spec["relief"]["width_per_depth"], 0.5, 4, "width_per_depth")
    number(spec["limits"]["precision_mm"], 1e-4, 0.05, "precision_mm")
    s = spec["stress"]
    for key, top in dict(cut_shallow_mm=1, timing_error_s=.1, yaw_error_deg=5, overshoot_deg=5,
                         overshoot_half_width_s=.1).items():
        number(s[key], 0, top, key)
    get = spec["overrides"].get
    w, d, h = study["head_size_mm"]
    size = tuple(float(get(k, v)) for k, v in
                 (("head_width_mm", w), ("head_depth_mm", d), ("head_height_mm", h)))
    result = Study(
        spec, size, float(get("arm_length_mm", inputs["arm_length_mm"]["value"])),
        float(get("arm_radius_mm", inputs["arm_radius_mm"]["value"])),
        float(get("cover_radius_mm", study["cap_radius_mm"])),
        float(get("turn_deg", study["turn_deg"])),
        float(get("turn_half_duration_s", study["turn_half_duration_s"])),
        dict(edge=inputs["head_lower_edge_above_pivot_mm"]["variation_mm"],
             overhang=inputs["overhang_mm"]["variation_mm"], radius=inputs["arm_radius_mm"]["variation_mm"]),
        float(case["side_deg"]), paths)
    for mode in ("full", "quick"):
        for overhang in grid(spec, mode)["overhang_mm"]:
            if size[0]/2-overhang <= result.cover:
                raise ValueError("The two shoulder covers would meet at the body centre")
        for relief in grid(spec, mode)["relief_mm"]:
            if relief >= size[2]/2 or relief*spec["relief"]["width_per_depth"] >= size[0]/2:
                raise ValueError("The cut would reach the middle of the head")
    return result


def resolved(study):
    """Every value the calculation uses, for the saved record."""
    return dict(head_size_mm=study.size, arm_length_mm=study.length, arm_radius_mm=study.radius,
                cover_radius_mm=study.cover, turn_deg=study.turn, turn_half_duration_s=study.half,
                variation_mm=study.variation, target_deg=study.target, overrides=study.spec["overrides"])

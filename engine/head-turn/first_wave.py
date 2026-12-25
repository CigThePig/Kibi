"""Replay a two-joint Kibi gesture and export one offline engineering review."""
import argparse
from dataclasses import asdict
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import sys

from geometry import Assembly, Pose, scan
from bridges import mango_motion, mjcf, check_mujoco, verify_step

HERE = Path(__file__).resolve().parent
SHOULDER = HERE.parent / "calibration"
if str(SHOULDER) not in sys.path:
    sys.path.append(str(SHOULDER))
import calibrate
import sweep
import pinned

DATA = sweep.DATA
TRAIN = DATA / "calibration/calibration.csv"
WAVE = DATA / "calibration/wave.csv"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def assembly(cfg, edge):
    height, reach, radius = sweep.stressed(edge, sweep.TRIAL[1])
    return Assembly(tuple(cfg["head_size_mm"]), height, reach,
                    sweep.LENGTH, radius, cfg["cap_radius_mm"])


def settings(turn=None, extra_edge=None):
    cfg = json.loads((DATA / "head-turn/first-wave.json").read_text())
    if turn is not None:
        cfg["turn_deg"] = turn
    if extra_edge is not None:
        cfg["edges_mm"] = sorted(set(cfg["edges_mm"] + [extra_edge]))
    dims = cfg["head_size_mm"]
    if (len(dims) != 3 or not all(0 < d <= 200 for d in dims)
            or not 0 < cfg["cap_radius_mm"] <= 30 or not 0 <= cfg["turn_deg"] <= 60
            or not 0 < cfg["turn_half_duration_s"] <= 1
            or set(cfg["turn_peaks_s"]) != {"together", "later", "early"}
            or not cfg["edges_mm"]
            or not all(type(h) is int and 15 <= h <= 35 for h in cfg["edges_mm"])):
        raise ValueError("Invalid geometry or schedule in study inputs")
    return cfg


def demands(cfg, wave, peak):
    half = cfg["turn_half_duration_s"]
    if peak is not None:
        # Every break in the triangular motion must be an actual trace knot.
        for t in (peak-half, peak, peak+half):
            if not any(abs(s-t) < 1e-9 for s in wave.time):
                raise ValueError("Turn must start, peak and finish on the wave time grid")
    return [Pose(t, a, 0. if peak is None else round(cfg["turn_deg"]*max(0, 1-abs(t-peak)/half), 6))
            for t, a in zip(wave.time, wave.command, strict=True)]


def trajectories(cfg, wave, model, sim=None):
    tracks = {}
    body = assembly(cfg, cfg["edges_mm"][0])
    for key, peak in {"fixed": None, **cfg["turn_peaks_s"]}.items():
        reference = demands(cfg, wave, peak)
        # The yaw axis is the same vertical line at every edge height.
        resolved = mango_motion(sim, body, reference) if sim else reference
        response = model.predict([p.arm for p in resolved], wave.angle[0])
        tracks[key] = {
            name: [Pose(p.t, angle, p.yaw) for p, angle in zip(resolved, angles, strict=True)]
            for name, angles in [("prediction", response), ("synthetic", wave.angle)]
        }
    return tracks


def timing_window(body, cfg, tracks):
    """Enclose every triangular head turn between the two specified peak times.

    Arm traces are fixed here. Shifting the whole yaw pulse by half a grid step
    can move any box point by at most radius * angular speed * half a step.
    """
    low, high = (cfg["turn_peaks_s"][k] for k in ("early", "later"))
    pair = tracks["later"]
    grid = [p.t for p in pair["synthetic"] if low <= p.t <= high]
    if len(grid) < 2 or grid[0] != low or grid[-1] != high:
        raise ValueError("Expected an ordered timing window on the trace grid")
    half = cfg["turn_half_duration_s"]
    speed = cfg["turn_deg"]/half
    radius = math.hypot(*body.size[:2])/2
    half_step = max(b-a for a, b in zip(grid, grid[1:]))/2
    shift_bound = radius*math.radians(speed*half_step+1e-6)  # includes yaw rounding
    samples = []
    for peak in grid:
        for name, frames in pair.items():
            knots = [Pose(p.t, p.arm, round(max(0., cfg["turn_deg"]-speed*abs(p.t-peak)), 6))
                     for p in frames]
            result = scan(body, knots, sweep.MIN_GAP)
            samples.append(dict(peak_s=peak, source=name, gap_mm=result["gap_mm"],
                                lower_mm=result["lower_mm"]))
    floor = min(r["lower_mm"] for r in samples)-shift_bound
    worst = min(samples, key=lambda r: r["gap_mm"])
    status = ("clear" if floor >= sweep.MIN_GAP else
              "fail" if worst["gap_mm"] < sweep.MIN_GAP else "unresolved")
    return dict(status=status, lower_mm=floor, shift_bound_mm=shift_bound,
                worst_sample=worst, samples=samples)


def evaluate(cfg, out, mango=None, physics=False, cad=False):
    training, wave = map(calibrate.read_trace, (TRAIN, WAVE))
    calibration = calibrate.compare(training, wave)
    model = calibrate.Model(**calibration["model"])
    sim = pinned.engine(mango) if mango else None
    tracks = trajectories(cfg, wave, model, sim)
    if sim:
        # The joint sign is independent of the desired trajectory.
        try:
            mango_motion(sim, assembly(cfg, cfg["edges_mm"][0]),
                         demands(cfg, wave, None), direction=-1)
        except ValueError as exc:
            if "landmark mismatch" not in str(exc):
                raise
        else:
            raise ValueError("Reversed shoulder drive went undetected")
    engines = {
        "mango": {"sources": pinned.SOURCES, "reversal_detected": True, "schedules": len(tracks),
                  "poses_per_schedule": 2*len(wave.time)-1} if sim else None,
        "mujoco": {} if physics else None,
        "cadquery": {} if cad else None,
    }
    cases, bodies, windows = {}, {}, {}
    for edge in cfg["edges_mm"]:
        body = assembly(cfg, edge)
        bodies[str(edge)] = asdict(body)
        windows[str(edge)] = timing_window(body, cfg, tracks)
        xml = mjcf(body)
        (out / f"edge-{edge}.xml").write_text(xml, encoding="utf-8")
        verify = []
        for key, pair in tracks.items():
            name = f"{edge}-{key}"
            cases[name] = {}
            for source, poses in pair.items():
                result = scan(body, poses, sweep.MIN_GAP)
                result["markers"] = [[round(v, 4) for v in body.clearances(p)[1]] for p in poses]
                cases[name][source] = result
                verify.extend(poses)
                verify.append(result["worst"])
                if result["first_below"]:
                    verify.append(result["first_below"])
                if cad:
                    stem = f"{name}-{source}"
                    engines["cadquery"][stem] = verify_step(
                        body, result["worst"], out / (stem+".step"))
        if physics:
            engines["mujoco"][str(edge)] = check_mujoco(body, xml, verify)

    sources = [TRAIN, WAVE, DATA / "dimensions.json",
               SHOULDER / "calibrate.py", SHOULDER / "sweep.py", HERE / "pinned.py",
               DATA / "head-turn/first-wave.json", HERE / "first_wave.html", HERE / "geometry.py",
               HERE / "bridges.py", HERE / "first_wave.py"]
    hashes = {p.relative_to(HERE.parents[1]).as_posix(): digest(p) for p in sources}
    if sim:
        hashes.update(pinned.SOURCES)
    inputs = json.dumps([cfg, hashes], sort_keys=True).encode()
    return dict(schema=1, inputs_id=hashlib.sha256(inputs).hexdigest(), hashes=hashes,
                commit=os.getenv("GITHUB_SHA"), python=platform.python_version(),
                study=cfg, minimum_mm=sweep.MIN_GAP, bodies=bodies, engines=engines,
                evidence="synthetic wave and assumed head trajectory", physical_status="unknown",
                calibration=calibration, tracks=tracks, cases=cases, windows=windows,
                shortlist=[int(h) for h, row in windows.items() if row["status"] == "clear"])


def write_review(data, out):
    raw = json.dumps(data, separators=(",", ":"), allow_nan=False)
    (out / "wave.json").write_text(raw+"\n", encoding="utf-8")
    page = (HERE / "first_wave.html").read_text(encoding="utf-8")
    if page.count("__WAVE_DATA__") != 1:
        raise ValueError("Missing review template slot")
    page = page.replace("__WAVE_DATA__", raw.replace("<", "\\u003c"))
    (out / "Kibi-Wave.html").write_text(page, encoding="utf-8")
    lines = ["## Turning head · synthetic wave", "",
             "Minimum modelled gap in mm. The trial minimum is " + str(data["minimum_mm"]) + " mm.",
             "", "|Edge|Fixed|Together|Early|Later|", "|---:|---:|---:|---:|---:|"]
    for edge in data["study"]["edges_mm"]:
        gaps = [data["cases"][f"{edge}-{name}"]["synthetic"]["gap_mm"]
                for name in ("fixed", "together", "early", "later")]
        lines.append(f"|{edge} mm|" + "|".join(f"{gap:.3f}" for gap in gaps) + "|")
    engines = [k for k, v in data["engines"].items() if v is not None]
    lines += ["", "Edges clearing the full modelled timing window on both traces (mm)",
              "", ", ".join(map(str, data["shortlist"])) or "None", "",
              "External checks completed — " + (", ".join(engines) or "none"),
              "", "Physical clearance remains unknown.", ""]
    (out / "summary.md").write_text("\n".join(lines), encoding="utf-8")
    # Write this last so an interrupted or failed run has no completion manifest.
    manifest = "".join(f"{digest(p)}  {p.name}\n" for p in sorted(out.iterdir()))
    (out / "SHA256SUMS").write_text(manifest, encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="New directory for one run")
    parser.add_argument("--mango", type=Path, help="Pinned external checkout")
    parser.add_argument("--mujoco", action="store_true", help="Verify signed distances")
    parser.add_argument("--cad", action="store_true", help="Export and remeasure worst poses")
    parser.add_argument("--turn", type=float, help="Yaw amplitude in degrees, 0 to 60")
    parser.add_argument("--edge", type=int, help="Include an additional edge height, 15 to 35 mm")
    args = parser.parse_args()
    cfg = settings(args.turn, args.edge)
    args.output.mkdir(parents=True, exist_ok=False)
    study = evaluate(cfg, args.output, args.mango, args.mujoco, args.cad)
    write_review(study, args.output)
    print((args.output / "summary.md").read_text(encoding="utf-8"))

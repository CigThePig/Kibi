"""Search head geometry and turn timing for one Kibi gesture, then challenge the winners.

Quick: python engine/head-turn/optimize.py runs/quick --mode quick
Full:  python engine/head-turn/optimize.py runs/full --mode full --mango runs/mango --mujoco --cad
"""
import argparse
from importlib import metadata
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS"):
    os.environ.setdefault(name, "1")     # processes already use every core

import numpy as np

import certify as ce
import checks as ck
import model as km
import motion as mv
import report
import search as se
from study import ENGINE, HERE, INPUTS, ROOT, canonical, digest, grid, load, resolved

EXPECTED = {("25", "together"): -0.688, ("25", "later"): 2.333, ("24", "early"): 0.872}
CODE = ("study", "model", "motion", "search", "certify", "checks", "report", "optimize")


def regression():
    """The archived study must reproduce through its own code and through this kernel."""
    import first_wave as wave
    import sweep
    from calibrate import Model, compare, read_trace

    cfg = wave.settings()
    training, trace = map(read_trace, (wave.TRAIN, wave.WAVE))
    tracks = wave.trajectories(cfg, trace, Model(**compare(training, trace)["model"]))
    rows = []
    for (edge, schedule), expected in EXPECTED.items():
        body = wave.assembly(cfg, int(edge))
        poses = tracks[schedule]["synthetic"]
        archived = wave.scan(body, poses, sweep.MIN_GAP)["gap_mm"]
        shape = km.Shape(km.Head(tuple(map(float, body.size))), body.edge, body.overhang, body.length)
        arm, yaw = (np.array([[p[i] for p in poses]]) for i in (1, 2))
        ours = float(se.scan(shape, "head-arm", arm, yaw, None, .005)[0][0])-body.radius
        rows.append(dict(edge_mm=int(edge), peak_s=cfg["turn_peaks_s"][schedule], expected_mm=expected,
                         archived_code_mm=archived, optimizer_mm=ours))
        if max(abs(archived-expected), abs(ours-expected)) > 0.01:
            raise ValueError(f"Historical value changed: {rows[-1]}")
    window = wave.timing_window(wave.assembly(cfg, 25), cfg, tracks)
    if abs(window["lower_mm"]-1.317) > 0.01:
        raise ValueError("Historical timing window changed")
    return dict(cases=rows, window_610_to_710_ms_lower_mm=window["lower_mm"], tolerance_mm=0.01)


def save(path, value):
    path.write_text(json.dumps(value, indent=1, allow_nan=False, default=plain)+"\n", encoding="utf-8")


def plain(value):
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, tuple):
        return list(value)
    raise TypeError(type(value))


def shortlist(rows, found, study):
    """Roles plus the next best different design. Written and hashed before the reserved gesture."""
    names = study.spec["selection"]["recommendation"]
    best = found["recommendation"]
    design = best and best.rsplit("-d", 1)[0]
    second = se.pick([r for r in rows if r["status"] == "pass" and r["design"] != design], names)
    found = {**found, "runner_up": second and second["id"]}
    ids = list(dict.fromkeys(v for v in found.values() if v))
    return dict(roles=found, candidates=[{k: r[k] for k in (
        "id", "edge_mm", "overhang_mm", "relief_mm", "delay_ms", "gap_mm", "status")}
        for i in ids for r in rows if r["id"] == i])


def challenge(study, model, path, expected_hash, deadline=None, workers=None):
    """Score the reserved gesture for a frozen shortlist. This is its only entry point."""
    if digest(path) != expected_hash:
        raise ValueError("The shortlist changed after it was frozen")
    chosen = json.loads(path.read_text(encoding="utf-8"))["candidates"]
    delays = sorted({c["delay_ms"] for c in chosen})
    gesture = mv.holdout(study, model, max(delays))
    designs, position = [], {}
    for c in chosen:
        key = se.design_id(c)
        if key not in position:
            position[key] = len(designs)
            designs.append({k: c[k] for k in ("edge_mm", "overhang_mm", "relief_mm")})
    result = se.score(study, gesture, designs, delays, deadline, workers)
    rows = {}
    for c in chosen:
        i, j = position[se.design_id(c)], delays.index(c["delay_ms"])
        rows[c["id"]] = {name: se.scenario(result, study, i, j, name) for name in se.CONFIGS}
    return gesture, rows, result["counts"]


def replay_track(study, gesture, design, delay, worst):
    """One scenario as frames, plus an independent pass of the archived interval solver."""
    from geometry import Pose, scan as archived_scan

    dims = worst and se.dimension_cases(study)[worst["dimension_case"]]
    shape, size = se.shape_of(study, design, dims), se.radii(study, dims)
    how = {k: worst[k] for k in ("source", "timing", "yaw_error", "overshoot")}
    arm, yaw = mv.motion(gesture, study, delay, **how)

    class Body:
        def gaps(self, pose):
            return tuple(float(km.measure(shape, p, pose.arm, pose.yaw)[0])-size.of(p) for p in km.BARE)

        def movement(self, a, b):
            lift, turn = np.radians(km.travel_rates(shape, "head-arm"))
            return lift*abs(a.arm-b.arm)+turn*abs(a.yaw-b.yaw)

    poses = [Pose(float(t), float(a), float(y)) for t, a, y in zip(gesture.time, arm, yaw)]
    solved = archived_scan(Body(), poses, study.minimum)
    points = []
    values = [km.measure(shape, p, arm, yaw) for p in km.BARE]
    gaps = np.array([v[0]-size.of(p) for v, p in zip(values, km.BARE)])
    which = gaps.argmin(0)
    for k in (1, 2):
        chosen = np.where((which == 0)[:, None], values[0][k], values[1][k])
        points.append(km.to_shoulder(shape, yaw, chosen)-[shape.center[0], 0, 0])
    first = solved["first_below"]
    return dict(arm=arm, yaw=yaw, gap=gaps.min(0), pair=which, on_arm=points[0], on_head=points[1],
                edge=shape.edge, pivot=-shape.center[0], relief=shape.head.relief, cut=shape.head.cut_width,
                arm_radius=size.arm, minimum_mm=solved["gap_mm"], worst_time_s=solved["worst"].t,
                worst_arm_deg=solved["worst"].arm, worst_yaw_deg=solved["worst"].yaw, status=solved["status"],
                pair_name="head-"+{"arm": "arm", "cap": "cover"}[solved["pair"]],
                first_violation_s=first and first.t, first_possible_s=solved["first_possible_s"],
                errors={**how, "dimensions": dims["name"] if dims else "nominal"})


def finalist_tracks(study, gesture, row, result_row):
    """Nominal and own-worst replays on both arm traces."""
    tracks = {}
    design = {k: row[k] for k in ("edge_mm", "overhang_mm", "relief_mm")}
    one = se.score(study, gesture, [design], [row["delay_ms"]], workers=1)
    cases = one["cases"]
    for source in ("prediction", "synthetic"):
        only = np.array([[c["source"] == source for c in cases]]*len(one["dims"]))
        plain_case = dict(dimension_case=0, source=source, timing=0., yaw_error=0., overshoot=None)
        tracks[source] = {
            "nominal": replay_track(study, gesture, design, row["delay_ms"], plain_case),
            "worst": replay_track(study, gesture, design, row["delay_ms"], se.scenario(one, study, 0, 0, only=only))}
    found = min((t["worst"] for t in tracks.values()), key=lambda t: t["minimum_mm"])
    if abs(found["minimum_mm"]-result_row["gap_mm"]) > 2*study.precision:
        raise ValueError(f"Two interval solvers disagree on {row['id']}")
    return tracks


def alternatives(rows, study):
    """What the same rule picks when changes are priced differently. Reported, not used."""
    good = [r for r in rows if r["status"] == "pass"]
    ref = study.spec["reference"]
    price = {
        "every changed mm counts the same": lambda r: sum(abs(r[k]-ref[k]) for k in ("edge_mm", "overhang_mm", "relief_mm")),
        "no added height allowed": lambda r: r["change_steps"] if r["height_change_mm"] <= 0 else 1e9,
        "no cut allowed": lambda r: r["change_steps"] if r["relief_mm"] == 0 else 1e9,
        "least material removed": lambda r: r["removed_mm3"],
    }
    result = {}
    for name, cost in price.items():
        r = min((r for r in good if cost(r) < 1e9),
                key=lambda r: (r["delay_ms"], cost(r), r["change_steps"], r["changed"], -round(r["lower_mm"], 6), r["id"]), default=None)
        result[name] = r and dict(id=r["id"], gap_mm=r["gap_mm"])
    return result


def engine_checks(study, gestures, finalists, tracks, args, out):
    """Remeasure critical poses with external engines. A skipped engine is recorded as null."""
    evidence = {"mujoco": {} if args.mujoco else None, "cadquery": {} if args.cad else None, "mango": None}
    keep = se.keepouts(study)
    for row in finalists:
        for g in gestures:
            own = tracks[row["id"]][g.name]
            for source, pair in own.items():
                t = pair["worst"]
                dims = next(d for d in se.dimension_cases(study) if d["name"] == t["errors"]["dimensions"])
                shape, size = se.shape_of(study, row, dims), se.radii(study, dims)
                label = f"{row['id']}-{'wave' if g.name == 'wave' else 'reserved'}-{source}"
                pose = (t["worst_arm_deg"], t["worst_yaw_deg"])
                if args.mujoco:
                    poses = list(zip(t["arm"], t["yaw"]))+[pose]
                    evidence["mujoco"][label] = ck.mujoco(shape, size, poses, keep)
                if args.cad:
                    folder = out/"step"
                    folder.mkdir(exist_ok=True)
                    evidence["cadquery"][label] = ck.step(shape, size, *pose, folder/f"{label}.step", keep)
    if args.mango:
        import pinned
        sim = pinned.engine(args.mango)
        delays = sorted({r["delay_ms"] for r in finalists})
        evidence["mango"] = dict(sources=pinned.SOURCES, replays=[ck.mango(sim, study, g, delays) for g in gestures])
    return evidence


def verdicts(study, row, holdout, bounds, engines):
    """A finalist is supported only when every required piece of evidence exists and passes."""
    parts = dict(search=row["status"], reserved_gesture=holdout["bare"]["status"],
                 error_ranges=bounds[0]["status"], reserved_error_ranges=bounds[1]["status"])
    for name in ("mujoco", "cadquery"):
        found = engines[name]
        parts[name] = "not run" if found is None else "agrees" if any(k.startswith(row["id"]+"-") for k in found) else "not run"
    parts["mango"] = "agrees" if engines["mango"] else "not run"
    states = set(parts.values())
    overall = ("fails in this model" if "fail" in states else "unresolved" if "unresolved" in states else
               "incomplete evidence" if "not run" in states else "supported in this model")
    return dict(parts=parts, overall=overall)


def versions():
    found = {"python": platform.python_version(), "numpy": np.__version__}
    for name in ("mujoco", "cadquery", "cadquery-ocp"):
        try:
            found[name] = metadata.version(name)
        except metadata.PackageNotFoundError:
            found[name] = None
    return found


def source_hashes(study):
    paths = [INPUTS, *study.paths.values(), HERE/"review.html", *(HERE/f"{n}.py" for n in CODE),
             *(HERE/f"{n}.py" for n in ("first_wave", "geometry", "bridges", "pinned")),
             *(ENGINE/"calibration"/f"{n}.py" for n in ("sweep", "calibrate"))]
    return {(p.relative_to(ROOT) if p.is_relative_to(ROOT) else Path(p.name)).as_posix(): digest(p.read_bytes().replace(b"\r\n", b"\n")) for p in paths}


def commit():
    def git(*args):
        return subprocess.run(["git", "-C", str(HERE), *args], capture_output=True, text=True, check=True).stdout.strip()
    try:
        return dict(revision=git("rev-parse", "HEAD"), clean=not git("status", "--porcelain", "--", str(ENGINE), str(ROOT/"reference")))
    except (OSError, subprocess.CalledProcessError):
        return dict(revision=os.getenv("GITHUB_SHA"), clean=None)


def evaluate(study, args, out, mark):
    started = time.monotonic()
    deadline = started+args.max_seconds if args.max_seconds else None
    clock, last = {}, [started]

    def done(stage):
        now = time.monotonic()
        clock[stage] = round(now-last[0], 2)
        last[0] = now
        if deadline and now > deadline:
            raise se.Incomplete(f"Time cap reached after {stage}")
        mark(stage)

    history = regression()
    done("historical regression")
    values = grid(study.spec, args.mode)
    model = mv.predictor(study)
    wave = mv.original(study, model, values["delay_ms"][-1])
    result = se.score(study, wave, se.designs(values), values["delay_ms"], deadline, args.workers)
    rows = se.table(result, study)
    if len(rows) != result["counts"]["candidates"]:
        raise ValueError("Missing evidence. Some candidates have no result")
    by_id = {r["id"]: r for r in rows}
    passing = [r for r in rows if r["status"] == "pass"]
    front = se.pareto(passing)
    for r in rows:
        r["tradeoff"] = r["id"] in set(front)
    report.write_csv(out/"candidates.csv", rows)
    mechanical = se.design_summary(rows, values["delay_ms"])
    report.write_csv(out/"designs.csv", mechanical)
    done("search")

    frozen = shortlist(rows, se.roles(rows, study), study)
    save(out/"shortlist.json", frozen)
    frozen_hash = digest(out/"shortlist.json")
    (out/"shortlist.sha256").write_text(f"{frozen_hash}  shortlist.json\n", encoding="utf-8")
    done("shortlist frozen")

    reserved, fresh, fresh_counts = challenge(study, model, out/"shortlist.json", frozen_hash, deadline, args.workers)
    done("reserved gesture")

    finalists = [by_id[c["id"]] for c in frozen["candidates"]]
    roles = frozen["roles"]
    lead = roles["recommendation"] or roles["near_failure"]
    lead_row = by_id[lead]
    shape = lambda r: {k: r[k] for k in ("edge_mm", "overhang_mm", "relief_mm")}
    first = lead_row["delay_ms"]
    jobs = {}
    for r in finalists:
        i, at = r["id"], r["delay_ms"]
        for g, scored in ((wave, r), (reserved, fresh[i]["bare"])):
            jobs[i, g.name, "tracks"] = (finalist_tracks, study, g, r, scored)
            jobs[i, g.name, "bound"] = (ce.certificates, study, shape(r), g, at, at)
    for g in (wave, reserved):
        jobs[g.name, "interval"] = (ce.interval, study, shape(lead_row), g, values["delay_ms"], first)
        jobs[g.name, "limits"] = (ce.breakeven, study, g, shape(lead_row), first)
        jobs[g.name, "relief"] = (ce.smallest_relief, study, g, shape(study.spec["reference"]), 0)
    light = {k: result[k] for k in ("designs", "delays")}
    jobs["audit"] = (ce.audit, study, rows, wave)
    jobs["small_grid"] = (ce.small_grid, study, wave, light, rows)
    jobs["mixed"] = (ce.mixed, study, shape(lead_row), first, wave)
    with se.pool(args.workers) as pool:
        # Longest first keeps every core busy. Results are gathered by name, so order is fixed.
        waiting = {k: pool.submit(*jobs[k]) for k in sorted(jobs, key=lambda k: isinstance(k, tuple) and k[-1] in ("tracks", "bound"))}
        got = {k: v.result() for k, v in waiting.items()}
    tracks = {r["id"]: {g.name: got[r["id"], g.name, "tracks"] for g in (wave, reserved)} for r in finalists}
    details = {r["id"]: dict(
        row=r, reserved=fresh[r["id"]], peaks=mv.peaks(wave, study, r["delay_ms"]),
        reserved_peaks=mv.peaks(reserved, study, r["delay_ms"]),
        certificate=got[r["id"], wave.name, "bound"],
        reserved_certificate=got[r["id"], reserved.name, "bound"]) for r in finalists}
    timing, limits, needed = ({"wave": got[wave.name, k], "reserved": got[reserved.name, k]}
                              for k in ("interval", "limits", "relief"))
    sampled = {k: got[k] for k in ("audit", "small_grid", "mixed")}
    if any(v["wrong"] for v in sampled["audit"].values()) or sampled["small_grid"]["disagreements"]:
        raise ck.Disagreement(("The slow reference disagrees with the search", sampled))
    done("finalist bounds, limits and audit")
    engines = engine_checks(study, (wave, reserved), finalists, tracks, args, out)
    for i, v in details.items():
        v["verification"] = verdicts(study, v["row"], v["reserved"], (v["certificate"], v["reserved_certificate"]), engines)
    done("external engines")

    keepout_roles = {c: {**se.roles(rows, study, c), "passing": sum(
        r["status" if c == "bare" else f"{c}_status"] == "pass" for r in rows),
        "passing_at_zero_delay": sum(r["delay_ms"] == 0 and r["status" if c == "bare" else f"{c}_status"] == "pass"
                                     for r in rows)} for c in se.CONFIGS}
    states = {s: sum(r["status"] == s for r in rows) for s in ("pass", "fail", "unresolved")}
    record = dict(
        schema="kibi-optimizer-record-1", run_status="complete", mode=args.mode,
        evidence="simulation of synthetic motion and passive geometry", physical_status="unknown",
        inputs=study.spec, resolved=resolved(study), input_hashes=source_hashes(study),
        inputs_id=digest(canonical([study.spec, resolved(study), source_hashes(study)]).encode()),
        commit=commit(), versions=versions(), seeds={**study.spec["seeds"], "reserved_gesture": study.spec["holdout"]["seed"]},
        regression=history, predictor=vars(model), landmark_s=dict(wave=wave.landmark, reserved=reserved.landmark),
        counts=dict(search=result["counts"], reserved=fresh_counts, status=states,
                    hidden_between_frames=sum(r["frames_only_gap_mm"] >= study.minimum and r["status"] == "fail" for r in rows)),
        exclusions=dict(failed=states["fail"], unresolved=[r["id"] for r in rows if r["status"] == "unresolved"],
                        impossible=0, clipped=0, candidates_with_any_tail_replay=sum(r["any_case_uses_tail"] for r in rows),
                        candidates_whose_worst_case_uses_tail=sum(r["extrapolated"] for r in rows),
                        not_modelled=study.spec["limits"]["packaging_unknown"]),
        tradeoffs=front, zero_delay_tradeoffs=se.pareto([r for r in passing if r["delay_ms"] == 0]),
        shortlist=dict(sha256=frozen_hash, **frozen), keepouts=keepout_roles,
        other_prices=alternatives(rows, study), finalists=details, lead=lead,
        certified_timing=timing, breakeven=limits,
        smallest_relief_at_zero_delay_mm=needed, sampled_checks=sampled, engines=engines,
        mechanical_designs=dict(total=len(mechanical), passing_at_zero_delay=sum(m["zero_delay_status"] == "pass" for m in mechanical),
                                passing_at_some_delay=sum(m["shortest_delay_ms"] is not None for m in mechanical)))
    # Tracks go only into the review. The record can recreate them.
    clock["total"] = round(time.monotonic()-started, 2)
    record["runtime_s"] = clock
    report.publish(out, record, rows, mechanical, tracks, (wave, reserved), study)
    return record


def recalculate(path, candidate=None):
    """Rebuild one candidate from its saved inputs and compare every reported digit."""
    record = json.loads(path.read_text(encoding="utf-8"))
    if record.get("run_status") != "complete":
        raise ValueError("Incomplete run. Nothing to compare")
    name = candidate or record["lead"]
    saved = record["finalists"][name]["row"]
    with TemporaryDirectory() as folder:     # never write beside a saved record
        spec = Path(folder)/"inputs.json"
        spec.write_text(json.dumps(record["inputs"]), encoding="utf-8")
        study = load(spec)
    now = source_hashes(study)
    changed = [k for k, v in record["input_hashes"].items() if now.get(k) != v]
    wave = mv.original(study, mv.predictor(study), saved["delay_ms"])
    design = {k: saved[k] for k in ("edge_mm", "overhang_mm", "relief_mm")}
    result = se.score(study, wave, [design], [saved["delay_ms"]], workers=1)
    gap = se.scenario(result, study, 0, 0)
    same = abs(gap["gap_mm"]-saved["gap_mm"]) <= 2*study.precision and gap["pair"] == saved["pair"]
    return dict(id=name, saved_gap_mm=saved["gap_mm"], recalculated_gap_mm=gap["gap_mm"], matches=same,
                changed_sources=changed)


def parse(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("output", type=Path, nargs="?", help="New directory for this run")
    parser.add_argument("--mode", choices=("quick", "full"), default="quick")
    parser.add_argument("--inputs", type=Path, default=INPUTS)
    parser.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="Override one dimension")
    parser.add_argument("--mujoco", action="store_true", help="Remeasure finalists with MuJoCo")
    parser.add_argument("--cad", action="store_true", help="Export and remeasure STEP solids")
    parser.add_argument("--mango", type=Path, help="Pinned external Mango checkout")
    parser.add_argument("--max-seconds", type=float, default=0, help="Stop without a ranking after this long")
    parser.add_argument("--workers", type=int)
    parser.add_argument("--recalculate", type=Path, metavar="RECORD", help="Check a saved record instead")
    parser.add_argument("--candidate", help="Finalist to recalculate")
    return parser, parser.parse_args(argv)


def main(argv=None):
    parser, args = parse(argv)
    if args.recalculate:
        report_ = recalculate(args.recalculate, args.candidate)
        print(json.dumps(report_, indent=1))
        return 0 if report_["matches"] else 1
    if not args.output:
        parser.error("Name a new output directory")
    try:
        if not all("=" in item for item in args.set):
            raise ValueError("Write each override as NAME=VALUE")
        overrides = {k: float(v) for k, v in (item.split("=", 1) for item in args.set)}
        study = load(args.inputs, overrides)
        args.output.mkdir(parents=True, exist_ok=False)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    out = args.output
    state = dict(run_status="incomplete", mode=args.mode, last_stage="started", overrides=study.spec["overrides"])

    def mark(stage, **more):
        state.update(last_stage=stage, **more)
        save(out/"status.json", state)

    mark("started")
    try:
        record = evaluate(study, args, out, mark)
    except Exception as exc:
        mark(state["last_stage"], reason=f"{type(exc).__name__}: {exc}")
        (out/"summary.md").write_text(
            f"## Incomplete run\n\nStopped after **{state['last_stage']}**. {type(exc).__name__}: {exc}\n\n"
            "Any tables present are partial. There is no recommendation.\n", encoding="utf-8")
        if isinstance(exc, se.Incomplete):
            print((out/"summary.md").read_text(encoding="utf-8"))
            return 3
        raise
    mark("complete", run_status="complete", recommendation=record["shortlist"]["roles"]["recommendation"])
    files = sorted(p for p in out.rglob("*") if p.is_file())
    (out/"SHA256SUMS").write_text("".join(f"{digest(p)}  {p.relative_to(out).as_posix()}\n" for p in files), encoding="utf-8")
    print((out/"summary.md").read_text(encoding="utf-8"))
    return 0


if __name__ == "__main__":
    sys.exit(main())

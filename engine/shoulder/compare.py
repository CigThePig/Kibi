"""One command for the whole comparison.

    python compare.py quick OUT            two redesigns, four drive cases, about two minutes. Never a final pass.
    python compare.py full OUT             four designs, every case, the reserved gesture, CAD, STEP and second opinions
    python compare.py full OUT --set hand_load_g=40        one changed input, marked as a trial
    python compare.py freeze               hash the shortlist and predictions before the reserved gesture is opened
    python compare.py reserved             score the reserved gesture once and save the first result

The exit code says whether the calculation finished. The record says whether a design passed.
"""
import os
for _name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS"):      # one thread each, because the work is split over processes
    os.environ.setdefault(_name, "1")

import argparse
import gzip
import io
import json
import platform
import subprocess
import sys
import time
from importlib import metadata
from pathlib import Path

import numpy as np

import design as dm
import drawing
import drive
import explore
import fit
import judge
import legacy
import moves as mv
import nested
import parts
import scan as sc
import solids as sd
import verify
import view

HERE = Path(__file__).resolve().parent
SHORTLIST = ("A2", "B2")
# Everything that decides a score. The report, the viewer and the tests may change without touching a result.
DECIDES = ("design.json", "candidates.json", "experiment.json", "design.py", "gaps.py", "solids.py", "drive.py", "moves.py", "scan.py", "judge.py",
           "fit.py", "verify.py", "compare.py", "explore.py", "parts.py", "parts.json")
FROZEN, FIRST = dm.DATA/"frozen.json", dm.DATA/"results"/"reserved.json"
TITLES = {"A1": ("Torso drive, short fork", "torso, first"), "A2": ("Torso drive, short fork", "torso drive"),
          "B1": ("Servo at the shoulder", "servo, first"), "B2": ("Servo at the shoulder", "shoulder servo")}
GESTURES = {"greeting": "Greeting", "reach": "Reach forward", "point_and_present": "Point and present", "wave": "Wave from PR 1",
            "double_wave": "Double wave from PR 1", "loaded_look_back": "Replay of loaded look back"}
GATES = {"peak_error_deg": ("Largest joint error", "°", 1), "rms_error_deg": ("RMS joint error", "°", 2), "peak_shortfall_deg": ("Raise falls short by", "°", 1),
         "overshoot_deg": ("Overshoot", "°", 2), "settle_s": ("Settling time", " s", 2), "saturated_share": ("Time at full voltage", "", 3),
         "rated_torque": ("RMS torque", " mN·m", 0), "gear_torque": ("Peak gear torque", " mN·m", 0)}


def allowance(exp):
    return {**exp["packaging_allowance"], "pod": exp["amendments"][0]["pod"]}


def source_hashes():
    return {n: dm.digest((dm.DATA if n.endswith(".json") else HERE)/n) for n in DECIDES}


# ---- Independent jobs. Each one runs in its own process.

def fit_job(name, changes):
    key, spec, _ = dm.candidate(name, changes)
    exp = mv.experiment()
    rows, d = sd.assembly(key, spec), dm.build(key, spec)
    pack = fit.packaging(rows, spec, allowance(exp))
    out = dict(overlaps=fit.overlaps(rows, spec), outside_collision_shapes=fit.envelope(rows, d), packaging=pack,
               assembly=fit.assemble(rows, key, spec), service=fit.service(rows, key, spec), screws=fit.drivers(rows, key, spec),
               plug=fit.connector(key, spec), chamfer=fit.cut_effect(spec))
    if key == "B":
        out["service_if_a_plug_fitted"] = fit.service(rows, key, spec, fit.SERVICE_WITH_PLUG)
    blocked = [s["step"] for s in out["assembly"] if s["blocked"]]+[k for k, v in out["service"].items() if v["blocked"]]
    out["problems"] = [f"{len(out['overlaps'])} undeclared overlaps"]*bool(out["overlaps"])+[f"{len(out['outside_collision_shapes'])} solids outside their collision shape"]*bool(out["outside_collision_shapes"]) \
        + [f"outside the packaging allowance by {pack['amended']['excess_mm']} mm"]*(pack["amended"]["excess_mm"] > 0)+[f"blocked: {b}" for b in blocked]
    out["interfaces"] = fit.interfaces(fit.at_home(rows, spec), key, spec, exp["gates"]["running_gap_mm"]["value"])
    out["problems"].extend(out["interfaces"]["problems"])
    out["status"] = "fail" if out["problems"] else "pass"
    out["operations"] = max(v["operations"] for v in out["service"].values())
    table, cost, _ = parts.listing(key, spec)
    out["cost_cad"], out["parts"] = cost, table
    return out


def step_job(name, folder, changes):
    key, spec, _ = dm.candidate(name, changes)
    return verify.step_roundtrip(sd.assembly(key, spec), dm.build(key, spec), Path(folder)/f"Kibi-{name}.step")


def dynamics_job(name, changes, load):
    key, spec, how = dm.candidate(name, changes)
    body, moves = drive.bodies(key, spec), mv.known(waves_as=how)
    return dict(load_g=load, supply_v=drive.NOMINAL["supply"], static=verify.static_hold(key, spec, body, load),
                step_halving_deg=verify.step_halving(key, spec, body, moves["greeting"], ("nominal", "lively"), (load, 0)),
                second_method=[verify.second_method(key, spec, body, moves["greeting"], load),
                               verify.second_method(key, spec, body, moves["reach"], load, dict(lash=1., friction=.3, rotor=2.5))])


def engines_job(name, limiting, changes):
    """Distances again, at random poses and at this design's own limiting ones, in MuJoCo and in the CAD kernel."""
    key, spec, _ = dm.candidate(name, changes)
    err = judge.errors(mv.experiment())
    tight = dm.build(key, dm.stressed(spec, **err["dims"]))
    plain = dm.build(key, spec)
    out = dict(random=verify.engine_agreement(plain, extra=[l["pose"] for l in limiting]), limiting=[])
    rows = sd.assembly(key, spec)
    for l in limiting:
        ours = sc.witness(tight, l["pose"], l["pair"], l.get("fore_aft", 0.))[0]
        cad = verify.cad_gap(tight, l["pose"], l["pair"], l.get("fore_aft", 0.))
        mj = float(verify.mujoco_gaps(tight, [l["pose"]], [tuple(l["pair"])], l.get("fore_aft", 0.))[0, 0])
        out["limiting"].append(dict(gesture=l["gesture"], names=l["names"], pose=l["pose"], this_study_mm=ours, cad_mm=cad, mujoco_mm=mj,
                                    real_solids_nominal_size_mm=verify.real_gap(rows, plain, l["pose"], l["pair"], l.get("fore_aft", 0.))))
    differences = [abs(l["this_study_mm"]-l["cad_mm"]) for l in out["limiting"]]+[abs(l["this_study_mm"]-l["mujoco_mm"]) for l in out["limiting"] if np.isfinite(l["mujoco_mm"])]
    out["largest_mm"] = max([out["random"]["largest_mm"], out["random"]["largest_cad_mm"], *differences])
    return out


def study_job(what, name, overrides, exp):
    if what == "drift":
        return explore.drift(*dm.candidate(name, overrides)[:2], exp)
    how = dm.candidate(name, overrides)[2]
    moves = mv.known(exp, how)
    if what == "load":
        return explore.load_limit(name, exp, moves, judge.QUICK, [20, 30, 40, 50, 60, 70, 80, 90, 100], overrides=overrides)
    if what == "play":
        return explore.play_limit(name, exp, moves, judge.QUICK, [0., .03, .05, .06, .07, .08, .10], overrides=overrides)
    if what == "hub":
        return explore.hub_limit(name, exp, moves, judge.QUICK, [0., .5, 1., 1.5, 2., 2.5], overrides=overrides)
    if what == "ablation":
        return explore.ablation(name, exp, judge.QUICK, overrides=overrides)
    if what == "reference arm":
        return explore.reference_arm(name, exp, moves, judge.QUICK, overrides=overrides)
    if what == "held object":
        return explore.held_object(name, moves, overrides=overrides)
    if what == "error scale":
        return explore.error_scale(name, exp, moves, overrides=overrides)
    if what == "extra drift":
        return explore.extra_drift(name, exp, moves, overrides=overrides)
    if what == "hand error":
        return explore.hand_errors(name, exp, moves, overrides=overrides)
    if what == "hand error without gear play":
        return explore.hand_errors(name, exp, moves, True, overrides=overrides)
    raise ValueError(what)


def run_job(job):
    f, *args = job
    t = time.time()
    return globals()[f](*args) if f in globals() else explore.geometry_job(args[0]), time.time()-t


# ---- Scoring

def rank(results, order, bands):
    """Drop what is not feasible, then keep whatever ties with the best on each measure in turn."""
    left = [n for n, r in results.items() if r["feasible"]]
    steps, better = [], {"head_gap_mm": max}
    if not left:
        return dict(winner=None, decided_by=None, steps=[], text="No design is feasible.")
    for k in order[1:]:
        if len(left) < 2:
            break
        best = better.get(k, min)(results[n][k] for n in left)
        keep = [n for n in left if abs(results[n][k]-best) <= bands[k]+1e-9]
        steps.append(dict(measure=k, values={n: results[n][k] for n in left}, band=bands[k], kept=keep))
        left = keep
    done = len(left) == 1
    return dict(winner=left[0] if done else None, tied=None if done else left, decided_by=(steps[-1]["measure"] if steps else "feasible") if done else None, steps=steps)


def decision(record, exp):
    """Would changing the hand error, a whole-shoulder offset or hub slack affect the ranking? None means that no design passes.

    A trial that breaks a gate is out, whatever the baseline of that design was.
    """
    rules, limit = exp["scoring"], exp["gates"]["minimum_gap_mm"]["value"]
    d = {n: record["designs"][n] for n in SHORTLIST}
    passes = lambda n, r: d[n]["feasible"] and r["head_gap_mm"] >= limit and r.get("status", "pass") == "pass"
    order = lambda **new: (lambda r: r["winner"] or r.get("tied"))(rank({n: {**v, **{k: x[n] for k, x in new.items() if n in x}} for n, v in d.items()}, rules["order"], rules["tie_bands"]))
    s = record["studies"]
    return dict(by_drive_case={c: order(hand_error_mm={n: s["hand error"][n]["mm"][c] for n in SHORTLIST}) for c in s["hand error"][SHORTLIST[0]]["mm"]},
                by_extra_drift={n: {f"{r['fore_aft_mm']:g} mm": order(feasible={n: passes(n, r)}, head_gap_mm={n: r["head_gap_mm"]}) for r in s["extra drift"][n]["rows"]} for n in SHORTLIST},
                by_hub_slack={f"{r['hub_lash_deg']:g} deg": order(feasible={"B2": passes("B2", r)}, hand_error_mm={"B2": r["hand_error_mm"]}, head_gap_mm={"B2": r["head_gap_mm"]}) for r in s["hub"]["B2"]["rows"]})


def orders(record, new, rules):
    """The order on the reserved gesture alone, and with it added to the known ones."""
    d = record["designs"]
    keys = ("head_gap_mm", "hand_error_mm")
    alone = {n: {**d[n], **{k: v[k] for k in keys}, "feasible": d[n]["fit"]["status"] == v["status"] == "pass"} for n, v in new.items()}
    joined = {n: {**d[n], "head_gap_mm": min(d[n]["head_gap_mm"], v["head_gap_mm"]), "hand_error_mm": max(d[n]["hand_error_mm"], v["hand_error_mm"]), "feasible": d[n]["feasible"] and v["status"] == "pass"} for n, v in new.items()}
    return dict(order_on_this_gesture=rank(alone, rules["order"], rules["tie_bands"]), order_with_known_gestures=rank(joined, rules["order"], rules["tie_bands"]))


def with_inputs(exp, trial):
    """Set every loaded hand, including the historical gesture and sensitivity jobs."""
    if "hand_load_g" not in trial:
        return exp
    from copy import deepcopy
    exp = deepcopy(exp)
    for gesture in [*exp["gestures"].values(), exp["reserved_gesture"]]:
        gesture["loads_g"] = [[trial["hand_load_g"] if v else 0 for v in pair] for pair in gesture["loads_g"]]
    return exp


def set_supply(volts):
    """Move the nominal supply, and with it every drive case that names its own, so the worst cases stay worse."""
    step = volts-drive.NOMINAL["supply"]
    drive.NOMINAL["supply"] = volts
    for case in judge.CASES.values():
        if "supply" in case:
            case["supply"] += step


def score(name, exp, crew, cases, changes, moves=None, runs=False):
    key, spec, how = dm.candidate(name, changes)
    moves = moves or mv.known(exp, how)
    result, sims = judge.evaluate(key, spec, exp, moves, cases=cases, crew=crew, keep_runs=True)
    return result, sims, moves


def limiting(result, how_many=3):
    """The closest head poses of a design, over requested and simulated motion, for a second look."""
    rows = []
    for r in result["rows"]:
        for source in ("stressed", "requested_stressed"):
            h = r["gaps"][source]["head"]
            if not h["beyond"]:
                rows.append(dict(gesture=r["gesture"], load_g=r["load_g"], source=source, **{k: h[k] for k in ("gap", "lower", "pair", "names", "time", "pose", "fore_aft", "case")},
                                 drive_case=h.get("drive_case")))
    return sorted(rows, key=lambda r: r["lower"])[:how_many]


# ---- Files for people

def worst_run(name, spec, result, moves, sims, exp, gesture):
    """Rebuild the motion behind the smallest certified gap of one gesture, with its placement and schedule errors."""
    best = None
    for li, r in enumerate(x for x in result["rows"] if x["gesture"] == gesture):
        for source in ("stressed", "requested_stressed"):
            for c in ("head", "torso"):
                g = r["gaps"][source][c]
                if not g["beyond"] and (best is None or (c == "head", -g["gap"]) > (best[0] == "head", -best[3]["gap"])):
                    best = (c, source, li, g, r["load_g"])
    if best is None:
        return None
    _, source, li, g, load = best
    err, m = judge.errors(exp), moves[gesture]
    case = g.get("drive_case") if source == "stressed" else None
    base = sims[gesture, li, case]["q"] if case else m.path
    q, fore = judge.disturbed(base, err, g["case"]["signs"])
    torque = sims[gesture, li, case or "nominal"]["torque"]
    signs = g["case"]["signs"]
    said = [t for t, s in ((f"pivots {err['fore_aft']:g} mm {'forward' if signs[0] > 0 else 'back'}", signs[0]), (f"side zero {signs[1]*err['side']:+g}°", signs[1]),
                           (f"front zero {signs[2]*err['front']:+g}°", signs[2]), (f"head {err['timing']*1000:.0f} ms {'late' if signs[3] > 0 else 'early'}", signs[3]),
                           (f"turn {signs[4]*err['turn']:+g}°", signs[4])) if s]
    note = (f"{'Simulated motion, drive case “'+case+'”' if case else 'The requested path itself'}, {load[0]:g} g right and {load[1]:g} g left, with {', '.join(said)}. "
            f"Head 1 mm low, pivots 1 mm further in, arm 0.5 mm thicker, cut 0.3 mm shallow. Certified smallest gap {g['gap']:.2f} mm at {g['time']/1000:.3f} s. Parts are drawn at nominal size, the dots use the worst size.")
    return dict(q=q, fore=float(fore), torque=torque, note=note, title="Worst errors", choice="worst", load=load, pivot=spec["head"]["width"]/2-spec["head"]["overhang"]-err["dims"]["overhang"], dims=err["dims"])


def gate_rows(result, exp, gesture):
    """The table under the viewer, worst over loads and drive cases."""
    some = [r for r in result["rows"] if r["gesture"] == gesture]
    out = []
    for k, (label, unit, places) in GATES.items():
        found = [(r["worst"][k], r["load_g"]) for r in some if k in r["worst"]]
        if not found:
            continue
        num = lambda v: -np.inf if v is None else v
        w, load = min(found, key=lambda x: (judge.ORDER.index(x[0]["status"]), -num(x[0]["value"])))
        limit = w.get("limit", exp["gates"][k]["value"] if k in BARE else None)
        shown = "–" if w["value"] is None else "never" if not np.isfinite(w["value"]) else f"{w['value']:.{places}f}{unit}"
        out.append(dict(name=label, value=shown, limit=f"{limit:g}{unit}", status=w["status"], where=f"{w['joint'].replace('_', ' ')}, {w['case']}, {load[0]:g} g"))
    for c, label in (("head", "Gap at the head"), ("torso", "Gap at the torso"), ("arms", "Gap between the arms")):
        states = [(r["gap_status"][s][c], r["gaps"][s][c], s, r["load_g"]) for r in some for s in ("stressed", "requested_stressed")]
        st, g, s, load = min(states, key=lambda x: (judge.ORDER.index(x[0]), x[1]["lower"]))
        out.append(dict(name=label, value=f"over {sc.FAR:g} mm" if g["beyond"] else f"{g['gap']:.2f} mm", limit="1 mm", status=st,
                        where="" if g["beyond"] else f"{g['names'][0]} and {g['names'][1]}, {g['time']/1000:.2f} s, {'requested path' if s != 'stressed' else g['drive_case']}"))
    return out


BARE = judge.BANDS


def viewer(out, exp, scored, record, quick, trial):
    meshes, designs, jobs, tags, gates = view.Meshes(), {}, [], [], {}
    for name, (result, sims, moves, spec) in scored.items():
        key = result["key"]
        designs[name] = dict(key=key, parts=view.parts_of(key, spec, meshes))
        gates[name] = {}
        for gesture, m in moves.items():
            gates[name][gesture] = gate_rows(result, exp, gesture)
            for pair, gap in record["designs"][name]["fit"]["interfaces"]["running_mm"].items():
                target = exp["gates"]["running_gap_mm"]["value"]
                gates[name][gesture].append(dict(name=pair.capitalize(), value=f"{gap:.2f} mm", limit=f"{target:g} mm",
                                                where="CAD, constant about the side axis",
                                                status="pass" if gap >= target else "fail"))
            common = dict(design=name, gesture=gesture, reach=spec["arm"]["length"])
            for li in reversed(range(len(m.loads))):
                load, r = m.loads[li], sims[gesture, li, "nominal"]
                text = f"{load[0]:g} g {'each hand' if load[1] else 'right hand'}" if load[0] else "Empty hands"
                tags.append(dict(**common, choice="loaded" if load[0] else "empty", title=text, note="Nominal drives and sizes, no added errors.", load=list(load), fore=0., pivot=spec["head"]["width"]/2-spec["head"]["overhang"]))
                jobs.append((key, spec, m.path, r["q"], 0., None, r["torque"]))
            w = worst_run(name, spec, result, moves, sims, exp, gesture)
            if w:
                tags.append(dict(**common, **{k: w[k] for k in ("choice", "title", "note", "fore", "pivot")}, load=list(w["load"])))
                jobs.append((key, spec, m.path, w["q"], w["fore"], w["dims"], w["torque"]))
    return meshes, designs, jobs, tags, gates


def save_traces(folder, runs):
    folder.mkdir(parents=True, exist_ok=True)
    head = ["time_s"]+[f"requested_{c}_deg" for c in dm.CHANNELS]+[f"achieved_{c}_deg" for c in dm.CHANNELS]+[f"torque_{c}_mnm" for c in dm.CHANNELS]+["head_gap_mm", "body_gap_mm"]
    for r in runs:
        b = r["block"].astype(float)
        table = np.c_[np.arange(len(b))*1e-3, b[:, :10]/100, b[:, 10:15]/10, b[:, 15]/100, b[:, 23]/100]
        text = io.StringIO()
        np.savetxt(text, table, fmt=["%.3f"]+["%.2f"]*10+["%.1f"]*5+["%.2f"]*2, delimiter=",", header=",".join(head), comments="")
        (folder/f"{r['design']}_{r['gesture']}_{r['choice']}.csv.gz").write_bytes(gzip.compress(text.getvalue().encode(), 9, mtime=0))


def checkpoints(runs, scored):
    """Positions and gaps worked out here for the browser test to compare with what the page shows."""
    rng, out = np.random.default_rng(7), []
    for r in runs:
        spec = scored[r["design"]][3]
        d = dm.build(r["design"][0], spec)
        b = r["block"]
        worst = int(b[:, 15].argmin())
        for i in sorted({0, worst, int(rng.integers(len(b)))}):
            q = b[i, 5:10]/100.
            f = dm.frames(np.array([q]), r["pivot"], r["fore"])
            hand = lambda s: (f[f"{s}_arm"][0][0]@[0, 0, -r["reach"]]+f[f"{s}_arm"][1][0]).round(6).tolist()
            out.append(dict(design=r["design"], gesture=r["gesture"], choice=r["choice"], sample=i, achieved=q.tolist(), right_hand=hand("right"), left_hand=hand("left"),
                            head_mm=b[i, 15]/100, body_mm=b[i, 23]/100))
    return out


def number(v, places=2):
    return "–" if v is None else f"{v:.{places}f}"


def compare_table(record):
    ids = list(record["designs"])
    d = record["designs"]
    row = lambda label, f: [label, *[f(d[i]) for i in ids]]
    return dict(ids=ids, rows=[
        row("Result", lambda x: {"pass": "✓ pass", "fail": "✕ fail", "unresolved": "? open", "missing": "? missing"}[x["status"]]),
        row("Smallest head gap with worst errors, mm", lambda x: number(x["head_gap_mm"])), row("Hand error, RMS, mm", lambda x: number(x["hand_error_mm"])),
        row("Mass moved by the front axis, g", lambda x: number(x["lifted_mass_g"], 1)), row("Steps to swap a servo", lambda x: str(x["service_operations"])),
        row("Parts for both shoulders, CA$", lambda x: f"{x['cost_cad']:.0f}"), row("Beyond PR 1's shoulder width, mm", lambda x: number(max(0, x["strict_excess_mm"]), 1))])


def summary(record):
    """Markdown for the job page and the study."""
    t = compare_table(record)
    head = {"full": "Full comparison", "quick": "Quick check"}[record["mode"]]+(f", trial with {', '.join(f'{k} = {v:g}' for k, v in record['changed'].items())}" if record["changed"] else "")
    lines = [f"## Kibi upper body. {head}", "", record["answer"], "", "| | "+" | ".join(t["ids"])+" |", "| --- |"+" ---: |"*len(t["ids"])]
    lines += ["| "+" | ".join(r)+" |" for r in t["rows"]]
    for n, d in record["designs"].items():
        if d["failures"]:
            lines += ["", f"**{n} does not pass.** First of {len(d['failures'])} findings: "+"; ".join(d["failures"][:4])+"."]
    lines += ["", "Simulation only. A green job means the calculation finished and its checks agree. It does not mean a design passed.", ""]
    skipped = record["skipped"]
    if skipped:
        lines += ["Skipped: "+", ".join(skipped)+".", ""]
    return "\n".join(lines)


def answer(record):
    r, d = record["ranking"], record["designs"]
    if record["mode"] == "quick":
        broken = [n for n in d if d[n]["status"] == "fail"]
        return ("Quick check with four of fourteen drive cases. " + (f"{' and '.join(broken)} already fail{'s' if len(broken) == 1 else ''}." if broken else "Nothing failed, but no design can pass without the full run."))
    if record.get("skipped") or not record.get("reserved"):
        return "Incomplete evidence. No recommendation."
    if not r["winner"]:
        return "No design meets every gate." if not r.get("tied") else f"{' and '.join(r['tied'])} tie on every measure."
    names = {"head_gap_mm": "head gap", "hand_error_mm": "hand error", "service_operations": "service", "lifted_mass_g": "moving mass", "cost_cad": "cost", "feasible": "feasibility"}
    text = (f"{r['winner']} alone passes every gate on the known gestures." if r["decided_by"] == "feasible"
            else f"{r['winner']} comes first on the known gestures, decided by {names[r['decided_by']]}.")
    if record["reserved"]:
        failed = [n for n, v in record["reserved"]["designs"].items() if v["status"] != "pass"]
        text += " The historical gesture is an exploratory replay."
        text += f" {' and '.join(failed)} did not pass it." if failed else " Both redesigns pass it."
        alone = record["reserved"]["order_on_this_gesture"]
        if alone["winner"] and alone["winner"] != r["winner"]:
            text += f" Judged on that gesture alone, {alone['winner']} would come first on {names[alone['decided_by']]}."
    return text


def versions():
    out = dict(python=platform.python_version())
    for p in ("numpy", "mujoco", "cadquery", "cadquery-ocp"):
        try:
            out[p] = metadata.version(p)
        except metadata.PackageNotFoundError:
            out[p] = None
    return out


def commit():
    try:
        return subprocess.run(["git", "-C", str(HERE), "rev-parse", "HEAD"], capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


# ---- Frozen shortlist

PREDICTIONS = {
    "written": "Before loaded_look_back was simulated or inspected",
    "both_pass": True,
    "head_gap_mm": {"A2": [1.4, 2.8], "B2": [1.0, 2.2]},
    "closest_at_the_head": {"A2": "arm shell", "B2": "drive tine"},
    "hand_error_mm": {"A2": [0.8, 2.2], "B2": [0.4, 1.2]},
    "smaller_hand_error": "B2",
    "arms_stay_apart_mm": 6,
    "most_likely_failure": "B2 at the head, because its wide yoke rises beside the turned head while the front angle is near 24 deg",
}


def freeze(path=FROZEN):
    if path.exists():
        raise SystemExit(f"{path.name} exists. A frozen shortlist is not replaced.")
    body = dict(schema="kibi-upper-body-frozen-1", shortlist=list(SHORTLIST), files=source_hashes(),
                parameters={n: dm.digest(dm.candidate(n)[1]) for n in SHORTLIST}, predictions=PREDICTIONS,
                rule="Score loaded_look_back once with every drive case, the original gates and no retuning. A later change to any listed file makes a rerun exploratory.")
    path.write_text(json.dumps({**body, "digest": dm.digest(body)}, indent=2)+"\n", encoding="utf-8")
    return body


def frozen(path=FROZEN):
    f = json.loads(path.read_text(encoding="utf-8"))
    body = {k: v for k, v in f.items() if k != "digest"}
    if dm.digest(body) != f["digest"]:
        raise ValueError("frozen.json was edited after it was hashed")
    return f, [n for n, h in source_hashes().items() if f["files"].get(n) != h]


def reserved(crew, exp, path=FROZEN, changes=None):
    """Score the reserved gesture for the frozen shortlist."""
    f, changed = frozen(path)
    move = mv.reserved(exp, f["digest"])
    out, scored = {}, {}
    for name in f["shortlist"]:
        result, sims, moves = score(name, exp, crew, tuple(judge.CASES), changes, {move.name: move})
        out[name] = dict(status=result["status"], head_gap_mm=result["head_gap_mm"], hand_error_mm=result["hand_error_mm"], failures=judge.failures(result), limiting=limiting(result, 2), rows=result["rows"])
        scored[name] = (result, sims, moves)
    p = f["predictions"]
    inside = lambda v, r: r[0] <= v <= r[1]
    check = {f"{k} {n}": inside(out[n][k], p[k][n]) for k in ("head_gap_mm", "hand_error_mm") for n in out}
    check["both pass"] = all(v["status"] == "pass" for v in out.values()) == p["both_pass"]
    check["smaller hand error"] = min(out, key=lambda n: out[n]["hand_error_mm"]) == p["smaller_hand_error"]
    for n in out:
        if out[n]["limiting"]:
            check[f"closest part {n}"] = p["closest_at_the_head"][n] in " ".join(out[n]["limiting"][0]["names"])
    return dict(gesture=move.name, frozen=f["digest"], label="exploratory, files changed since the freeze: "+", ".join(changed) if changed else "confirmation of a frozen shortlist",
                predictions_held=check, designs=out), scored


# ---- The run

def main(argv=None):
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("mode", choices=("quick", "full", "freeze", "reserved"))
    a.add_argument("out", nargs="?", type=Path)
    a.add_argument("--set", dest="changes", action="append", default=[], metavar="NAME=VALUE", help=f"one of {', '.join(dm.INPUTS)}")
    o = a.parse_args(argv)
    begun, exp = time.time(), mv.experiment()
    if o.mode == "freeze":
        print("Frozen", freeze()["shortlist"])
        return 0
    if o.mode == "reserved":
        if FIRST.exists():
            raise SystemExit(f"{FIRST.name} already holds the first score. The full run repeats it for comparison.")
        with judge.pool() as crew:
            found, _ = reserved(crew, exp)
        FIRST.parent.mkdir(exist_ok=True)
        FIRST.write_text(json.dumps(judge.plain(dict(commit=commit(), **found)), indent=1)+"\n", encoding="utf-8")
        print(json.dumps(judge.plain({n: {k: v[k] for k in ("status", "head_gap_mm", "hand_error_mm", "failures")} for n, v in found["designs"].items()}), indent=1), json.dumps(found["predictions_held"]))
        return 0
    if o.out is None:
        a.error("name an output folder")
    if o.out.exists() and any(o.out.iterdir()):
        a.error(f"{o.out} is not empty")
    changes, trial = {}, {}
    for text in o.changes:
        n, _, v = text.partition("=")
        try:
            changes.update(dm.public_change(n, v))
            trial[n] = float(v)
        except ValueError as e:
            a.error(str(e))
    exp = with_inputs(exp, trial)
    supply = trial.get("supply_v", drive.VOLTS)
    load = trial.get("hand_load_g", 20.)
    set_supply(supply)
    out, quick = o.out, o.mode == "quick"
    out.mkdir(parents=True, exist_ok=True)
    dm.landmarks()
    names = SHORTLIST if quick else ("A2", "B2", "A1", "B1")
    cases = judge.QUICK if quick else tuple(judge.CASES)
    say = lambda t: print(f"{time.time()-begun:6.0f} s  {t}", flush=True)
    skipped = []
    old = legacy.reproduce()
    off = max(v["difference_mm"] for d in old.values() for v in d.values())
    drifted = [f"{d} {g}" for d, block in old.items() for g, v in block.items() if abs(v["pr1_code_sampled_mm"]-v["saved_mm"]) > .006]
    if off > exp["numerics"]["engine_agreement_mm"] or drifted:
        raise RuntimeError(f"PR 1 is not reproduced: {drifted or off}")
    say("PR 1 reproduced")
    ring = nested.check(dm.load(changes), exp)
    nested.section(out/"nested-section.svg", dm.load(changes), exp)
    (out/"views.svg").write_text(drawing.views(dm.load(changes)), encoding="utf-8")
    scored, record = {}, dict(schema="kibi-upper-body-record-1", mode=o.mode, changed=trial, legacy=old, nested=ring, designs={})
    with judge.pool(set_supply, (supply,)) as crew:
        fits = {n: crew.submit(run_job, ("fit_job", n, changes)) for n in names}
        for n in names:
            result, sims, moves = score(n, exp, crew, cases, changes)
            scored[n] = (result, sims, moves, dm.candidate(n, changes)[1])
            say(f"{n} scored: motion and clearance {result['status']}")
        for n in names:
            f, (result, *_), spec = fits[n].result()[0], scored[n], scored[n][3]
            status = judge.worst_of([result["status"], f["status"]])
            if quick and status == "pass":
                status = "unresolved"           # four cases are not the evidence the gates ask for
            record["designs"][n] = dict(
                status=status, feasible=status == "pass", failures=[f"fit: {p}" for p in f["problems"]]+judge.failures(result), head_gap_mm=result["head_gap_mm"], hand_error_mm=result["hand_error_mm"],
                service_operations=f["operations"], lifted_mass_g=result["lifted_mass_g"], arm_mass_g=result["arm_mass_g"], carrier_mass_g=result["carrier_mass_g"], cost_cad=round(2*f["cost_cad"]["per_shoulder"], 2),
                shared_cost_cad=f["cost_cad"]["shared"], strict_excess_mm=f["packaging"]["strict"]["excess_mm"], parameters=dm.digest(spec), limiting=limiting(result), sweeps=result["sweeps"],
                fit={k: v for k, v in f.items() if k != "parts"}, rows=result["rows"])
            record["designs"][n]["cases"] = list(cases)
        parts.write(out/"parts.csv", {n: fits[n].result()[0]["parts"] for n in names})
        record["reserved"] = None
        if quick:
            skipped += ["second opinions and STEP files", "sensitivity studies", "reserved gesture",
                        "ten of fourteen drive cases", "the first layouts A1 and B1"]
        else:
            jobs = {}
            for n in SHORTLIST:
                (out/"step").mkdir(exist_ok=True)
                jobs["step", n] = crew.submit(run_job, ("step_job", n, str(out/"step"), changes))
                jobs["dynamics", n] = crew.submit(run_job, ("dynamics_job", n, changes, load))
                jobs["engines", n] = crew.submit(run_job, ("engines_job", n, judge.plain(record["designs"][n]["limiting"]), changes))
                for what in ("drift", "load", "ablation", "reference arm", "held object", "error scale", "hand error", "extra drift"):
                    jobs[what, n] = crew.submit(run_job, ("study_job", what, n, changes, exp))
            jobs["play", "A2"] = crew.submit(run_job, ("study_job", "play", "A2", changes, exp))
            jobs["hub", "B2"] = crew.submit(run_job, ("study_job", "hub", "B2", changes, exp))
            jobs["hand error without gear play", "A2"] = crew.submit(run_job, ("study_job", "hand error without gear play", "A2", changes, exp))
            grid = [crew.submit(run_job, ("geometry", j)) for j in explore.geometry_jobs(exp, mv.known(exp), overrides=changes)]
            record["studies"], record["second_opinions"] = {}, {}
            for (what, n), f in jobs.items():
                record["second_opinions" if what in ("step", "dynamics", "engines") else "studies"].setdefault(what, {})[n] = f.result()[0]
            record["decision"] = decision(record, exp)
            record["studies"]["one change at a time"] = [f.result()[0] for f in grid]
            say("second opinions and sensitivity finished")
            check_opinions(record["second_opinions"], exp["numerics"], required=SHORTLIST)
            if FROZEN.exists():
                found, more = reserved(crew, exp, changes=changes)
                first = json.loads(FIRST.read_text(encoding="utf-8"))
                if first["frozen"] != found["frozen"]:
                    raise RuntimeError("The historical result is for a different shortlist")
                found["matches_first_score"] = all(first["designs"][n]["status"] == found["designs"][n]["status"] and
                    all(abs(first["designs"][n][k]-found["designs"][n][k]) < 1e-3 for k in ("head_gap_mm", "hand_error_mm"))
                    for n in found["designs"])
                record["reserved"] = found
                found.update(orders(record, found["designs"], exp["scoring"]))
                for n, (result, sims, moves) in more.items():
                    full = dict(scored[n][0])
                    full["rows"] = full["rows"]+result["rows"]
                    scored[n] = (full, {**scored[n][1], **sims}, {**scored[n][2], **moves}, scored[n][3])
                say("reserved gesture " + ", ".join(f"{n} {v['status']}" for n, v in found["designs"].items()))
            else:
                raise RuntimeError("A full comparison requires the original frozen shortlist")
        record["skipped"] = skipped
        record["ranking"] = rank(record["designs"], exp["scoring"]["order"], exp["scoring"]["tie_bands"])
        record["answer"] = answer(record)
        meshes, designs, jobs, tags, gates = viewer(out, exp, scored, record, quick, trial)
        runs = [{**t, "block": b, "pairs": p} for t, (b, p) in zip(tags, crew.map(view.trace, jobs))]
    save_traces(out/"traces", runs)
    (out/"viewer-check.json").write_text(json.dumps(judge.plain(checkpoints(runs, scored)), separators=(",", ":")), encoding="utf-8")
    notes = {"pass": "every declared limit, in simulation", "fail": "at least one limit", "unresolved": "not enough evidence", "missing": "evidence is incomplete"}
    banner = "Trial with "+", ".join(f"{k} = {v:g}" for k, v in trial.items())+". Not part of the study's result." if trial else ""
    if quick:
        banner = (banner+" Quick check with four of fourteen drive cases. No design can pass here.").strip()
    info = dict(step_s=view.STEP, limit_mm=exp["gates"]["minimum_gap_mm"]["value"], banner=banner, first=dict(design=record["ranking"]["winner"] or "B2", gesture="greeting", choice="loaded"), first_s=1.4,
                gestures=GESTURES, gates=gates, compare=compare_table(record), answer=record["answer"],
                gate_note=f"Worst value over both loads and {len(cases)} drive cases. Gaps include placement, timing, turn and size errors, and are bounded between samples.",
                designs={n: dict(title=TITLES[n][0], short=TITLES[n][1], status=d["status"], status_note=notes[d["status"]]) for n, d in record["designs"].items()})
    size = view.write(out/"Kibi-Upper-Body.html", HERE/"viewer.html", {**designs, "meshes": meshes}, runs, info)
    say(f"viewer written, {size/1e6:.1f} MB")
    record["files"] = source_hashes()
    record["experiment"] = dm.digest(exp)
    clean = judge.plain(record)
    clean["result_digest"] = dm.digest(clean)
    clean.update(commit=commit(), versions=versions(), runtime_s=round(time.time()-begun, 1))
    (out/"record.json").write_text(json.dumps(clean, indent=1, ensure_ascii=False)+"\n", encoding="utf-8")
    (out/"summary.md").write_text(summary(record), encoding="utf-8")
    listed = sorted(p for p in out.rglob("*") if p.is_file())
    (out/"SHA256SUMS").write_text("".join(f"{dm.digest(p.read_bytes())}  {p.relative_to(out)}\n" for p in listed), encoding="utf-8")
    print(summary(record))
    return 0


def check_opinions(o, limits, required=()):
    """A missing check or disagreement stops the run before any recommendation."""
    for n in required:
        for method in ("engines", "dynamics", "step"):
            if not o.get(method, {}).get(n):
                raise RuntimeError(f"Missing {method} verification for {n}")
        d = o["dynamics"][n]
        if len(d["second_method"]) < 2 or not {"nominal", "lively"} <= d["step_halving_deg"].keys():
            raise RuntimeError(f"Incomplete motion verification for {n}")
    bad = []
    for n, v in o["engines"].items():
        if not v["largest_mm"] <= limits["engine_agreement_mm"] or v["random"]["overlap_disagreements"]:
            bad.append(f"{n}: distance engines differ by {v['largest_mm']} mm")
    for n, v in o["dynamics"].items():
        if not v["static"]["relative"] <= limits["static_hold_relative"]:
            bad.append(f"{n}: static hold is off by {v['static']['relative']:.2%}")
        if not all(x <= limits["step_halving_peak_angle_deg"] for x in v["step_halving_deg"].values()):
            bad.append(f"{n}: the time step is too coarse")
        if not all(s[axis] <= limits["second_method_peak_angle_deg"] for s in v["second_method"] for axis in ("front_deg", "side_deg")):
            bad.append(f"{n}: MuJoCo moves differently")
    for n, v in o["step"].items():
        if not (v["largest_shift_mm"] <= limits["step_dimension_mm"] and
                all(abs(v[k]-v["expected"][k]) <= .02 for k in ("width_across_ears_mm", "arm_tip_z_mm"))):
            bad.append(f"{n}: the STEP file differs from the design")
    if bad:
        raise RuntimeError("Second opinions disagree. "+"; ".join(bad))


if __name__ == "__main__":
    sys.exit(main())

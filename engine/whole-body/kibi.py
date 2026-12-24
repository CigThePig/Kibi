"""Run the whole study: score every candidate, rank them, and score the frozen ones once on fresh cases.

    python kibi.py quick OUT [DESIGN ...]   the recommended design on every required trial, three hard cases and the numerics check (about a minute)
    python kibi.py full OUT       every candidate on every declared trial, case and push, plus the sensitivity sweeps
    python kibi.py freeze         write frozen.json from the current sources. Only before the challenge set is scored.
    python kibi.py challenge OUT  the 40 cases drawn from the hash of frozen.json
"""
import hashlib
import json
import math
from pathlib import Path
import platform
import subprocess
import sys
import time

import numpy as np

import audit
import bench
import costs
import host
import mass
import plant as pl
import robot as rb
import score
import screen
import sweeps
import trials
from upper import dm, judge

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
UPPER_DATA = dm.DATA
FROZEN = rb.DATA/"frozen.json"
FROZEN_UPPER = rb.DATA/"frozen-upper.json"      # kept apart because the checksum of frozen.json is the seed of the challenge
LEAST_GAP = .3          # mm, from the shoulder's first physical checks
SOURCES = ("experiment.json", "design.json", "candidates.json", "components.json", "robot.py", "cad.py", "mass.py", "plant.py", "host.py", "trials.py", "score.py", "bench.py", "upper.py", "clearances.py", "audit.py")
# Everything of PR 2 that decides a dimension, a servo, a gesture or a score here.
UPPER_SOURCES = ("design.json", "candidates.json", "experiment.json", "design.py", "drive.py", "gaps.py", "judge.py", "moves.py", "scan.py", "solids.py")
UNKNOWN = "no evidence, the run stopped early"
SWEEPS = {"link_play_deg": [.2, .8, 1.5, 2., 3., 4., 5.], "lash_deg": [0., .5, 1., 1.5, 2.5, 3.5], "servo_gain_factor": [.25, .35, .5, 1., 1.5], "mass_factor": [.9, 1., 1.2, 1.4, 1.6],
          "floor_friction": [.1, .15, .2, .3, .4, .7], "delay_ms": [10, 40, 60, 80, 120], "supply_v": [3.5, 4., 4.5, 5., 6.]}
SWEEP_WHY = "One setting at a time on the greeting with 20 g, everything else nominal. Values beyond the declared ranges look for the edge and do not count in any verdict."


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def revision():
    try:
        head = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.strip()
        dirty = subprocess.run(["git", "status", "--porcelain", "--", "engine", "reference"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.strip()
        return head+("+changes" if dirty else "")
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def candidates():
    book = rb.read("candidates")
    return book["recommended"], {k: v for k, v in book["candidates"].items()}


def build_of(c):
    return dict(lower=c["lower"], servos=c["servos"])


def scored(job):
    """One trial with its trace written beside the verdict."""
    folder, name = job.pop("folder", None), job.pop("trace", None)
    row = bench.one(dict(job, keep=bool(folder)))
    rec = row.pop("record", None)
    row.update({k: job[k] for k in ("variant", "push", "tilt", "joint_error", "seed", "stretch") if job.get(k)}, inputs=job.get("case") or {}, balance=(job.get("control") or {}).get("balance", True))
    if folder and rec is not None:
        path = Path(folder)/f"{name}.npz"
        path.parent.mkdir(parents=True, exist_ok=True)
        save(path, rec, job)
        row["trace"] = f"traces/{path.parent.name}/{path.name}"
        row["trace_sha256"] = digest(path)
    return row


def save(path, rec, job):
    """The trace at 100 Hz with everything needed to run it again."""
    few = slice(None, None, 5)
    keep = {k: rec[k][few].astype(np.float32) for k in ("q", "rotor", "command", "torque", "duty", "load", "cop", "com", "feet", "up", "torso", "volts", "amps", "qpos", "estimate")}
    asked = rec["path"][np.minimum(np.rint(rec["time"][few]*1e3).astype(int), len(rec["path"])-1)]
    meta = dict(job={k: v for k, v in job.items() if k != "keep"}, names=rec["names"], joints=rec["joints"], case=rec["case"], control=rec["control"], ended=rec["ended"], step=rec["step"], seed=rec["seed"], strays=rec["strays"], weight_n=rec["weight"], down=rec["down"].tolist())
    np.savez_compressed(path, time=rec["time"][few], requested=asked.astype(np.float32), stray=rec["stray"][few], meta=json.dumps(judge.plain(meta)), **keep)


def tidy(label):
    return "".join(ch if ch.isalnum() else "-" for ch in label).strip("-").replace("--", "-").lower()


def tagged(jobs, group, out, cid):
    return [dict(j, group=group, folder=str(out/"traces"/cid) if out else None, trace=f"{group}-{tidy(j['label'])}") for j in jobs]


def go(crew, jobs):
    """Rows by group, in order."""
    groups = [j["group"] for j in jobs]
    plain = [{k: v for k, v in j.items() if k != "group"} for j in jobs]
    rows = list(crew.map(scored, plain, chunksize=2))
    found = {}
    for g, r in zip(groups, rows):
        found.setdefault(g, []).append(r)
    return found


def ramp(build, control, exp):
    """Reach with more and more weight in the hand."""
    loads = [*exp["trials"]["reach"]["right_hand_g"], *exp["trials"]["reach"]["ramp_g"]]
    return [dict(build=build, control=control, trial="reach", label=f"reach with {g} g", case=dict(hand_load_g=g), gaps=False) for g in loads]


def limits(rows, gates):
    """Where each limit is first crossed on the reach ramp, and which one comes first.

    A load without numbers was not carried and crossed nothing either. The ramp ends there, because heavier loads say nothing about it.
    """
    most = lambda k: gates[k]["value"]
    checks = {"tips over": ("fall_tilt_deg", most("fall_tilt_deg")), "leans more than 5 deg": ("tilt_error_deg", most("tilt_error_deg")), "a foot slips": ("slip_mm", most("slip_mm")), "a motor saturates": ("saturated_share", most("saturated_share")),
              "a motor runs over its rated torque": ("rated_torque", 1), "the arm sags more than 4 deg": ("raise_shortfall_deg", most("raise_shortfall_deg"))}
    out, first = {}, None
    for r in rows:
        g, seen = r["inputs"]["hand_load_g"], {name: r["metrics"].get(k) for name, (k, _) in checks.items()}
        for name, v in seen.items():
            if name not in out and v is not None and v > checks[name][1]:
                out[name] = g
                first = first or dict(load_g=g, limit=name)
        if first is None and None in seen.values():
            first = dict(load_g=g, limit=UNKNOWN)
            break
    return dict(first=first, at_g=out, tested_g=[r["inputs"]["hand_load_g"] for r in rows])


def numerics(rows, exp):
    """How much the greeting changes with a finer step and with softer or harder contact. A run without numbers proves nothing."""
    lim = exp["numerics"]["step_change_limits"]
    base = rows[0]["metrics"]
    keys = dict(torso_deg="tilt_error_deg", share="hello_share_reached", depth_mm="depth_reached_mm")
    out = []
    for r in rows[1:]:
        pairs = {k: (r["metrics"].get(v), base.get(v)) for k, v in keys.items()}
        d = {k: None if None in p else abs(p[0]-p[1]) for k, p in pairs.items()}
        out.append(dict(label=r["label"], status=r["status"], change=d, inside={k: None if v is None else bool(v <= lim[k]) for k, v in d.items()}))
    return out


def compared(checks):
    """Did every numerical variant finish and give something to compare?"""
    return all(v is not None for n in checks for v in n["inside"].values())


def settled(checks):
    """Do the scores hold with a finer step and another contact, every change known and inside its declared limit?"""
    return all(v is True for n in checks for v in n["inside"].values())


def largest(values):
    """The maximum, or None when any value is missing."""
    values = list(values)
    return None if None in values else max(values)


def numeric_jobs(build, control, exp):
    base = dict(build=build, control=control, trial="hello", case=dict(hand_load_g=20), gaps=False)
    return [dict(base, label="0.5 ms steps"), dict(base, label="0.25 ms steps", step=exp["numerics"]["check_step_s"]), dict(base, label="softer contact", contact=exp["numerics"]["contact_variants"]["softer"]),
            dict(base, label="harder contact", contact=exp["numerics"]["contact_variants"]["harder"])]


def earliest(found):
    """The smallest of some impulses that knocked Kibi over, given as (impulse, verdict). None if none did.

    "missing" if a smaller push has no verdict, because the first fall could be there.
    """
    for i, status in sorted(found):
        if status != "pass":
            return i if status == "fail" else "missing"
    return None


def knocked(rows):
    """What earliest() says for each direction of the push ladder."""
    out = {}
    for r in rows:
        i, a = r["label"].split()[1], int(r["label"].split()[3])
        out.setdefault(a, []).append((int(i), r["states"].get("fall_tilt_deg", "missing")))
    return {a: earliest(v) for a, v in out.items()}


def first_fall(rows):
    """The smallest impulse that knocks Kibi over in any direction."""
    return earliest([(int(r["label"].split()[1]), r["states"].get("fall_tilt_deg", "missing")) for r in rows])


def score_one(crew, cid, c, exp, out, quick=False):
    """Everything declared for one candidate."""
    build, off = build_of(c), dict(balance=False)
    jobs = tagged(bench.required(build), "required", out, cid)
    hard = bench.adverse(build)
    if quick:
        hard = [j for j in hard if j["case_name"] in ("worn", "slow link", "worst sideways")]
    jobs += tagged(hard, "adverse", out, cid)+tagged(numeric_jobs(build, None, exp), "numerics", out, cid)
    if not quick:
        jobs += tagged(ramp(build, None, exp), "reach", out, cid)
        jobs += [dict(j, group="push", gaps=False) for j in bench.ladder(build, None, exp)]
        jobs += [dict(j, group="push off", gaps=False) for j in bench.ladder(build, off, exp)]
        jobs += [dict(j, group="hello off") for j in bench.adverse(build, off)]
    found = go(crew, jobs)
    r = rb.build(**build)
    t = mass.table(r)
    need, hard = found["required"], found["adverse"]
    held = found["numerics"]
    result = dict(id=r.id, label=c["label"], build=build, why=c.get("why", ""), dof=dict(lower=len(r.driven)-5, whole=len(r.driven)), dims=facts(r, t), mass_g=round(t["total_g"], 1), required=need, adverse=hard,
                  feasible=score.overall([x["status"] for x in need]), robust_share=sum(x["status"] == "pass" for x in hard)/len(hard), numerics=numerics(held, exp), cost={k: v for k, v in costs.robot_cost(r, t).items() if k != "rows"},
                  hand_wobble_mm=largest(x["metrics"].get("hand_wobble_mm") for x in need if x["trial"] == "hello"))
    result["trials_pass"] = result["feasible"]
    if not quick:
        result["fits"] = fits(build)
        result["feasible"] = score.overall([result["feasible"], "pass" if result["fits"]["ok"] else "fail"])
    result["audit"] = crew.submit(audit.job, build).result()
    if not result["audit"]["ok"] or not settled(result["numerics"]):
        result["feasible"] = "missing"                  # a model that contradicts itself, or whose numbers depend on the step or contact, proves nothing
    if not quick:
        best, bare = bench.pushes(found["push"]), bench.pushes(found["push off"])
        over, bare_over = knocked(found["push"]), knocked(found["push off"])
        # Two pushes toward the weakest side are kept as traces: the hardest one it stands and the first that knocks it over.
        steps = exp["trials"]["push"]["impulses_mNs"]
        fell = {a: v for a, v in over.items() if v not in (None, "missing")}
        weak = min(over, key=lambda a: (fell.get(a, 1e9), best[a]))
        last = fell.get(weak, steps[-1])
        chosen = sorted({max([i for i in steps if i < last] or [last]), last})
        edge = go(crew, tagged([dict(build=build, trial="push", label=f"push {i} toward {weak}", push=bench.nudge(exp, i, weak), gaps=False) for i in chosen], "edge", out, cid))["edge"]
        result.update(edge=edge, push=dict(active=best, passive=bare, smallest_active=min(best.values()), smallest_passive=min(bare.values()), falls_active=over, falls_passive=bare_over, first_fall_active=first_fall(found["push"]), first_fall_passive=first_fall(found["push off"]), tested=exp["trials"]["push"]["impulses_mNs"]),
                      reach=dict(rows=found["reach"], **limits(found["reach"], exp["gates"])), without_balance=dict(passed=sum(x["status"] == "pass" for x in found["hello off"]), total=len(found["hello off"]), rows=found["hello off"]))
    return result


def fits(build):
    """Do the drawn parts fit, standing, in the working poses and with the smallest allowed gap all the way between them?"""
    r = sweeps.report(LEAST_GAP, **build)
    through = [dict(pose=m["pose"], parts=m["passing_through"]) for m in r["poses"] if m["passing_through"]]
    swept_clear = all(b["ok"] for b in r["between"])
    return dict(ok=not r["rest_overlaps"] and not through and swept_clear and r["smallest"]["gap_mm"] >= LEAST_GAP, between=r["between"], least_mm=LEAST_GAP, looked_up_to_mm=1.5, rest_overlaps=r["rest_overlaps"], passing_through=through, smallest={k: r["smallest"][k] for k in ("pose", "gap_mm", "a", "b")},
                poses=[{k: m[k] for k in ("pose", "gap_mm", "a", "b")} for m in r["poses"]])


def facts(robot, table):
    st = host.static_state(robot, table, 0., 0.)
    f = robot.dims["foot"]
    w, l = f["x"][1]-f["x"][0], f["y"][1]-f["y"][0]
    z = st["com"][2]-robot.dims["sole_z"]
    front, back = f["y"][1]-st["com"][1], st["com"][1]-f["y"][0]
    side = robot.dims["foot_centre_x"]+w/2
    return dict(height_mm=250, lower_body_mm=83, foot_mm=[round(l, 1), round(w, 1)], stance_width_mm=round(2*side, 1), com_height_mm=round(z, 1), static_tip_deg=dict(forward=round(math.degrees(math.atan(front/z)), 1), back=round(math.degrees(math.atan(back/z)), 1), side=round(math.degrees(math.atan(side/z)), 1)))


def rank(rows, exp):
    """The declared order with its bands. A difference inside a band counts as equal and the next measure decides."""
    order, band = exp["ranking"]["order"], exp["ranking"]["tie_bands"]
    value = dict(feasible=lambda r: r["feasible"] == "pass", robust_share=lambda r: r["robust_share"], lower_body_cad=lambda r: -r["cost"]["lower"][1], smallest_push_mNs=lambda r: r["push"]["smallest_active"], hand_wobble_mm=lambda r: -r["hand_wobble_mm"])
    left, steps = list(rows), []
    for k in order:
        if len(left) < 2 and steps:
            break
        v = {r["id"]: value[k](r) for r in left}
        top = max(v.values())
        stay = [r for r in left if (v[r["id"]] if k == "feasible" else v[r["id"]] >= top-band[k]-1e-9)] if not (k == "feasible" and not top) else []
        steps.append(dict(measure=k, values={i: (bool(x) if k == "feasible" else round(abs(x), 3)) for i, x in v.items()}, stay=[r["id"] for r in stay]))
        left = stay
        if not left:
            break
    winner = left[0]["id"] if len(left) == 1 else None
    return dict(winner=winner, tied=[r["id"] for r in left] if len(left) > 1 else [], steps=steps)


def swept(crew, build):
    """The greeting against one setting at a time, to find what a bench test must rule out."""
    jobs = [dict(build=build, trial="hello", label=f"{k} {v}", case=dict({k: v}, hand_load_g=20), gaps=False, group=k) for k, vs in SWEEPS.items() for v in vs]
    found = go(crew, jobs)
    return {k: [dict(value=v, status=score.overall([s for g, s in r["states"].items() if g != "head_gap_mm"]), failing=[g for g, s in r["states"].items() if s != "pass" and g != "head_gap_mm"], tilt_error_deg=r["metrics"].get("tilt_error_deg"), rest_tilt_deg=r["metrics"].get("rest_tilt_deg"), wobble_mm=r["metrics"].get("hand_wobble_mm")) for v, r in zip(vs, found[k])] for k, vs in SWEEPS.items()}


def header(mode, exp):
    import mujoco
    return dict(schema="kibi-full-body-record-1", mode=mode, evidence="simulation only, nothing here was measured on hardware", revision=revision(), amendments=len(exp["amendments"]), sources={n: digest(where(n)) for n in SOURCES}, upper_sources=upper_digests(), code_changed_since_freeze=rewritten(),
                tools=dict(python=platform.python_version(), mujoco=mujoco.__version__, numpy=np.__version__))


def upper_digests():
    return {n: digest(where(n, upper=True)) for n in UPPER_SOURCES}


def where(name, upper=False):
    """Inputs live with the 25 cm benchmark and code lives in the engine."""
    if name.endswith(".json"):
        return (UPPER_DATA if upper else rb.DATA)/name
    return (HERE.parent/"shoulder" if upper else HERE)/name


def warm(crew, cs):
    """Solids are drawn once and cached before the trials start."""
    list(crew.map(prepare, [build_of(c) for c in cs]))


def prepare(build):
    return bench.ready(build)[1]["total_g"]


def full(out, quick=False, ids=()):
    exp = trials.experiment()
    best, cs = candidates()
    if quick:
        cs = {i: cs[i] for i in ids or [best]}
    out.mkdir(parents=True, exist_ok=True)
    record = header("quick" if quick else "full", exp)
    t = time.time()
    with bench.pool() as crew:
        warm(crew, cs.values())
        record["candidates"] = {}
        for cid, c in cs.items():
            row = record["candidates"][cid] = score_one(crew, cid, c, exp, out, quick)
            if row["id"] != cid:
                raise ValueError(f"{cid} builds {row['id']}")
            say = [r["label"] for r in row["required"] if r["status"] != "pass"]
            print(f"{cid}: required {sum(r['status'] == 'pass' for r in row['required'])}/{len(row['required'])}, cases {row['robust_share']:.0%}, parts {'not checked' if 'fits' not in row else 'fit' if row['fits']['ok'] else 'DO NOT FIT'}, {time.time()-t:.0f} s", say, flush=True)
        if not quick:
            shown = {}
            for cid, c in cs.items():
                if c["lower"] not in shown:
                    shown[c["lower"]] = cid
            record["sweeps"] = dict(note=SWEEP_WHY, **{cid: swept(crew, build_of(cs[cid])) for cid in shown.values()})
            print("sweeps", round(time.time()-t), "s", flush=True)
    record["recommended"] = best
    if not quick:
        record["ranking"] = rank(list(record["candidates"].values()), exp)
        write(out/"screen.json", screen.everything())
    write(out/("quick.json" if quick else "record.json"), record)
    return record


def write(path, data):
    path.write_text(json.dumps(judge.plain(data), indent=1, allow_nan=False)+"\n", encoding="utf-8")


# --- the frozen set --------------------------------------------------------

def freeze():
    if (rb.DATA/"results"/"challenge.json").exists():
        raise SystemExit("The challenge set was already scored. A tuned design needs a new study, not a new freeze.")
    best, cs = candidates()
    body = dict(schema="kibi-full-body-frozen-1", note="Written after the last tuning change and before any challenge case was drawn. The seed of the challenge set is the first 8 hex digits of this file's SHA-256.", recommended=best, candidates=list(cs), sources={n: digest(where(n)) for n in SOURCES})
    FROZEN.write_text(json.dumps(body, indent=1)+"\n", encoding="utf-8")
    print(digest(FROZEN)[:8])


def moved():
    """Every frozen source whose content is no longer the one that was scored."""
    f = json.loads(FROZEN.read_text(encoding="utf-8"))
    upper, now = json.loads(FROZEN_UPPER.read_text(encoding="utf-8"))["sources"], upper_digests()
    return [n for n, h in f["sources"].items() if digest(where(n)) != h]+[f"shoulder/{n}" for n in sorted({*upper, *now}) if upper.get(n) != now.get(n)]


def unfrozen():
    """Frozen inputs that no longer match. The benchmark is meaningless with any of these changed."""
    return [n for n in moved() if n.endswith(".json")]


def rewritten():
    """Frozen code that has been changed since. Allowed, because the engine goes on being used, but every record says so
    and benchmark.py has to show that the published numbers still come out."""
    return [n for n in moved() if not n.endswith(".json")]


def draws(exp, seed=None):
    """The fresh cases. Anyone with frozen.json gets the same list."""
    seed = int(digest(FROZEN)[:8], 16) if seed is None else seed
    rng = np.random.default_rng(seed)
    u = exp["uncertainty"]
    out = []
    for i in range(exp["challenge"]["count"]):
        between = lambda k: float(rng.uniform(*u[k]["range"]))
        case = {k: round(between(k), 4) for k in ("floor_friction", "mass_factor", "hand_load_g", "lash_deg", "link_play_deg", "servo_gain_factor", "friction_factor", "rotor_factor", "supply_v", "source_ohm", "delay_ms", "zero_error_deg")}
        case["com_shift_mm"] = [round(between("com_shift_mm"), 3), round(between("com_shift_mm"), 3)]
        case["floor_slope_deg"], case["slope_toward_deg"] = round(abs(between("floor_slope_deg")), 4), round(float(rng.uniform(0, 360)), 2)
        push = dict(at_s=round(float(rng.uniform(.5, 9.)), 3), duration_s=exp["trials"]["push"]["duration_s"], impulse_mNs=round(float(rng.uniform(0, 20)), 2), direction_deg=round(float(rng.uniform(0, 360)), 1))
        out.append(dict(label=f"draw {i+1}", case=case, push=push, stretch=round(float(rng.uniform(.9, 1.2)), 4), seed=int(rng.integers(1 << 31))))
    return seed, out


def challenge(out):
    exp = trials.experiment()
    changed = unfrozen()
    if changed:
        raise SystemExit(f"These files changed after the freeze: {', '.join(changed)}")
    seed, cases = draws(exp)
    _, cs = candidates()
    record = dict(header("challenge", exp), frozen_sha256=digest(FROZEN), seed=seed, cases=cases, candidates={})
    out.mkdir(parents=True, exist_ok=True)
    with bench.pool() as crew:
        warm(crew, cs.values())
        for cid, c in cs.items():
            jobs = tagged([dict(d, build=build_of(c), trial="hello", case_name=d["label"]) for d in cases], "challenge", out, cid)
            rows = go(crew, jobs)["challenge"]
            record["candidates"][cid] = dict(passed=sum(r["status"] == "pass" for r in rows), stood=sum(score.overall([r["states"][k] for k in ("complete", "fall_tilt_deg")]) == "pass" for r in rows), total=len(rows), rows=rows)
            print(cid, record["candidates"][cid]["passed"], "of", len(rows), "stood", record["candidates"][cid]["stood"], flush=True)
    write(out/"challenge.json", record)
    return record


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else ""
    if what == "freeze":
        freeze()
    elif what in ("quick", "full", "challenge") and (len(sys.argv) == 3 or what == "quick" and len(sys.argv) > 3):
        folder = Path(sys.argv[2]).resolve()
        challenge(folder) if what == "challenge" else full(folder, what == "quick", sys.argv[3:])
    else:
        raise SystemExit(__doc__)

"""Turn simulated and requested motion into the gates and the score that experiment.json fixes in advance."""
from concurrent.futures import ProcessPoolExecutor
import itertools
from multiprocessing import get_context
import os

import numpy as np

import design as dm
import drive
import moves as mv
import scan as sc

ANGLE_BAND = 0.05               # deg, from the step-halving check
CASES = {                       # drive uncertainty, one at a time and then together
    "nominal": {}, "no play": dict(lash=0.), "full play": dict(lash=1.),
    "half stiffness": dict(stiffness=.5), "double stiffness": dict(stiffness=2.),
    "light rotor": dict(rotor=.5), "heavy rotor": dict(rotor=2.5),
    "low friction": dict(friction=.3), "high friction": dict(friction=2.),
    "5 V supply": dict(supply=5.), "light arm": dict(mass=.85), "heavy arm": dict(mass=1.25),
    "sluggish": dict(lash=1., stiffness=.5, rotor=2.5, friction=2., supply=5., mass=1.25),
    "lively": dict(lash=1., stiffness=.5, rotor=2.5, friction=.3, supply=6., mass=.85),
}
QUICK = ("nominal", "full play", "sluggish", "lively")
SIGNS = list(itertools.product((1, -1), repeat=5))      # fore/aft, side zero, front zero, timing, turn


def workers():
    return min(4, os.cpu_count() or 1)


def pool(initializer=None, initargs=()):
    return ProcessPoolExecutor(workers(), mp_context=get_context("spawn"), initializer=initializer, initargs=initargs)


def errors(exp):
    a, s, g = (exp["uncertainty"][k] for k in ("assembly", "schedule", "geometry"))
    return dict(fore_aft=a["fore_aft_mm"], side=a["side_zero_deg"], front=a["front_zero_deg"], timing=s["timing_s"],
                turn=s["turn_deg"], dims=dict(edge=-g["edge_mm"], overhang=g["overhang_mm"], radius=g["arm_radius_mm"], shallow=g["cut_shallow_mm"]))


def disturbed(q, err, signs, full_turn=26., step=mv.MS):
    """Errors the controller cannot see, added to a finished trace. Returns the trace and the fore/aft shift."""
    fore, side, front, timing, turn = signs
    q = q.copy()
    shift = int(round(timing*err["timing"]/step))
    if shift:                   # a positive shift delays the head
        rolled = np.roll(q[:, 0], shift)
        rolled[:shift] = q[0, 0] if shift > 0 else rolled[:shift]
        if shift < 0:
            rolled[shift:] = q[-1, 0]
        q[:, 0] = rolled
    q[:, 0] *= 1+turn*err["turn"]/full_turn
    q[:, [2, 4]] += side*err["side"]
    q[:, [1, 3]] += front*err["front"]
    return q, fore*err["fore_aft"]


def smallest(key, spec, q, bend, err, stressed=True, classes=sc.CLASSES, cutoff=None, signs=SIGNS):
    """Worst gap per class, over every combination of placement and schedule error when stressed."""
    if not stressed:
        return sc.scan(dm.build(key, spec), q, bend, classes=classes, cutoff=cutoff)
    # The overhang error is where the head sits over the pivot. It does not move the pivot in the torso.
    tight = {"head": dm.build(key, dm.stressed(spec, **err["dims"])), "torso": dm.build(key, dm.stressed(spec, radius=err["dims"]["radius"]))}
    bend = bend*(1+err["turn"]/26.)             # the turn factor also scales the recorded bend of the head
    best = {}
    # Fore/aft, schedule and turn only move the head against the arms. The body sees the zero errors alone.
    for names, some in ((("head",), signs), (("torso", "arms"), [(0, a, b, 0, 0) for a in (1, -1) for b in (1, -1)])):
        names = tuple(c for c in names if c in classes)
        if not names:
            continue
        rows = [disturbed(q, err, s) for s in some]
        found = sc.scan(tight[names[0]] if names[0] == "head" else tight["torso"], np.concatenate([p for p, _ in rows]), bend, fore_aft=[f for _, f in rows], classes=names,
                        cutoff={c: v for c, v in (cutoff or {}).items() if c in names}, length=len(q))
        for c, v in found.items():
            best[c] = v if v["beyond"] else {**v, "case": dict(signs=list(some[v["motion"]]), dims=err["dims"])}
    return best


def every_dimension(key, spec, q, bend, err, worst):
    """All eight size combinations at the worst placement and schedule error."""
    p, fore = disturbed(q, err, worst["case"]["signs"])
    d, out = err["dims"], []
    for e, o, r in itertools.product((1, -1), repeat=3):
        dims = dict(edge=e*d["edge"], overhang=o*d["overhang"], radius=r*d["radius"], shallow=d["shallow"])
        g = sc.scan(dm.build(key, dm.stressed(spec, **dims)), p, bend*1.1, fore_aft=fore, classes=("head",), cutoff=dict(head=30.))["head"]
        out.append(dict(dims=dims, gap=g["gap"]))
    return out


def plateaus(points, smooth):
    """Windows in which a raise, or a turn to either side, has to arrive."""
    if not smooth:
        return [(t-.03, t+.12, a, 1) for t, a in points]
    out = []
    for sign in (1, -1):
        v = [(t, sign*a) for t, a in points]
        for i in range(1, len(v)):
            t, a = v[i]
            after = v[i+1][1] if i+1 < len(v) else a-9
            if a > v[i-1][1]+5 and a >= after and sign*points[i][1] > 0:
                end = v[i+1][0] if i+1 < len(v) and after == a else t
                out.append((t-.02, end+.12, points[i][1], sign))
    return out


def response(move, channel, q, path):
    """How well one joint followed. Angles in degrees."""
    e = q-path
    t = move.time
    knots = move.knots.get(channel, [])
    short = []
    for t0, t1, want, sign in plateaus(knots, move.smooth):
        inside = (t >= t0) & (t <= t1)
        short.append(sign*want-(sign*q[inside]).max())
    # Replayed waves have only peak landmarks, not a final knot. Use
    # the actual end of each requested stroke, including eased/slowed waves.
    changed = np.flatnonzero(np.abs(path-path[-1]) > 1e-8)
    last = knots[-1][0] if move.smooth else t[changed[-1]+1] if len(changed) else t[0]
    bad = np.flatnonzero((abs(e) > 1.5) & (t >= last))
    settle = None
    if t[-1]-last >= .4-1e-9:
        settle = 0. if not len(bad) else (np.inf if bad[-1] >= len(t)-2 else float(t[bad[-1]+1]-last))
    return dict(peak_error_deg=float(abs(e).max()), peak_error_at=float(t[abs(e).argmax()]), rms_error_deg=float(np.sqrt((e**2).mean())),
                peak_shortfall_deg=float(max(short, default=0.)), overshoot_deg=float(max(q.max()-path.max(), path.min()-q.min(), 0.)),
                settle_s=settle)


def tips(design, q):
    return {s: dm.tip(q, design, s) for s in ("right", "left")}


def simulate(key, spec, body, moves, cases):
    """Every gesture, load and drive case in one batch. Returns {(gesture, load index, case): run}."""
    batch, index = drive.Batch(), {}
    for name, m in moves.items():
        for li, load in enumerate(m.loads):
            for case in cases:
                rows = []
                for i in (0, 1):
                    rows.append(batch.add(key, spec, body, "arm", m.path[:, 1+2*i:3+2*i], m.rate[:, 1+2*i:3+2*i], load[i], CASES[case]))
                own = (name, 0, case)
                rows.append(index[own][2] if li else batch.add(key, spec, body, "yaw", np.stack([m.path[:, 0], 0*m.path[:, 0]], 1),
                                                               np.stack([m.rate[:, 0], 0*m.path[:, 0]], 1), 0., CASES[case]))
                index[name, li, case] = rows
    r = batch.run()
    out = {}
    for (name, li, case), (a, b, y) in index.items():
        m = moves[name]
        n = len(m.time)
        q = np.degrees(np.concatenate([r["q"][:n, y, :1], r["q"][:n, a], r["q"][:n, b]], 1)).astype(float)
        bend = np.degrees(np.concatenate([r["bend"][:n-1, y, :1], r["bend"][:n-1, a], r["bend"][:n-1, b]], 1)).astype(float)
        pick = lambda v: np.concatenate([v[y, :1], v[a], v[b]])
        mean = lambda v: np.sqrt(np.concatenate([v[1:n, y, :1], v[1:n, a], v[1:n, b]], 1).mean(0))
        out[name, li, case] = dict(q=q, bend=bend, saturated=pick(r["saturated"]), peak_torque=pick(r["peak_torque"])*1e3,
                                   rms_torque=mean(r["square"])*1e3, peak_speed=np.degrees(pick(r["peak_speed"])),
                                   power=r["power"][:n, [y, a, b]].sum(1),
                                   torque=np.concatenate([r["torque"][:n, y, :1], r["torque"][:n, a], r["torque"][:n, b]], 1)*1e3,
                                   duty=np.concatenate([r["duty"][:n, y, :1], r["duty"][:n, a], r["duty"][:n, b]], 1))
    return out


def ratings(key, spec):
    """Published limits per joint, in mN.m."""
    names = ["yaw"]+["front", "side"]*2
    rated = [spec["actuators"]["STS3032" if n == "yaw" else spec[key][f"{n}_servo"]]["rated"] for n in names]
    gear = [None]*5
    if key == "A":
        gear = [None if n != "side" else spec["gears"][spec["A"]["miter"]]["allowable"] for n in names]
    return rated, gear


def measure(key, spec, move, run, exp):
    """Numbers for the angle, torque and speed gates of one run."""
    rows = [response(move, c, run["q"][:, i], move.path[:, i]) for i, c in enumerate(dm.CHANNELS)]
    rated, gear = ratings(key, spec)
    d = dm.build(key, spec)
    hand = {s: np.linalg.norm(a-b, axis=1) for (s, a), b in zip(tips(d, run["q"]).items(), tips(d, move.path).values())}
    worst = lambda k: max(range(5), key=lambda i: -np.inf if rows[i][k] is None else rows[i][k])
    out = {}
    for k in ("peak_error_deg", "rms_error_deg", "peak_shortfall_deg", "overshoot_deg", "settle_s"):
        i = next((j for j, row in enumerate(rows) if row[k] is None), worst(k))
        out[k] = dict(value=rows[i][k], joint=dm.CHANNELS[i], **({"time_s": rows[i]["peak_error_at"]} if k == "peak_error_deg" else {}))
    i = int(np.argmax(run["saturated"]))
    out["saturated_share"] = dict(value=float(run["saturated"][i]), joint=dm.CHANNELS[i])
    i = int(np.argmax(run["rms_torque"]/rated))
    out["rated_torque"] = dict(value=float(run["rms_torque"][i]), limit=rated[i], joint=dm.CHANNELS[i])
    loaded = [i for i in range(5) if gear[i]]
    if loaded:
        i = max(loaded, key=lambda i: run["peak_torque"][i])
        out["gear_torque"] = dict(value=float(run["peak_torque"][i]), limit=gear[i], joint=dm.CHANNELS[i])
    out["info"] = dict(hand_rms_mm=float(max(np.sqrt((h**2).mean()) for h in hand.values())), hand_peak_mm=float(max(h.max() for h in hand.values())),
                       peak_power_w=float(run["power"].max()), mean_power_w=float(run["power"].mean()),
                       peak_speed_dps=run["peak_speed"].round(1).tolist(), peak_torque_mnm=run["peak_torque"].round(1).tolist(),
                       rms_torque_mnm=run["rms_torque"].round(2).tolist())
    return out


def verdict(value, limit, band):
    """At most the limit. Missing is never a pass, and a value inside its band is unresolved."""
    if value is None or limit is None or np.isnan(value):
        return "missing"
    if value <= limit-band:
        return "pass"
    return "fail" if value > limit+band else "unresolved"


def gap_verdict(gap, lower, limit):
    if gap is None or lower is None or not np.isfinite(gap) or not np.isfinite(lower) or lower > gap:
        return "missing"
    if gap < limit:
        return "fail"
    return "pass" if lower >= limit else "unresolved"


BANDS = dict(peak_error_deg=ANGLE_BAND, rms_error_deg=ANGLE_BAND, peak_shortfall_deg=ANGLE_BAND, overshoot_deg=ANGLE_BAND,
             settle_s=.002, saturated_share=.0005)
ORDER = ("missing", "fail", "unresolved", "pass")


def grade(found, gates):
    """Status per gate for one run."""
    out = {}
    for k, band in BANDS.items():
        v = found[k]["value"]
        out[k] = verdict(v, gates[k]["value"], band)
    out["rated_torque"] = verdict(found["rated_torque"]["value"], found["rated_torque"]["limit"], .1)
    if "gear_torque" in found:
        out["gear_torque"] = verdict(found["gear_torque"]["value"], found["gear_torque"]["limit"], .5)
    return out


def worst_of(states):
    states = list(states)
    return min(states, key=ORDER.index) if states else "missing"


def _gaps(job):
    """One gesture and load: the requested path and every simulated case, nominal and stressed."""
    key, spec, path, runs, err, stressed = job
    ask = sc.bend_of(path)
    out = dict(requested=smallest(key, spec, path, ask, err, False), nominal={}, stressed=None)
    out["nominal"] = {c: smallest(key, spec, q, b, err, False) for c, (q, b) in runs.items() if c == "nominal"}
    if stressed:
        out["requested_stressed"] = smallest(key, spec, path, ask, err)
        rows, cutoff = {}, {}
        for case, (q, b) in runs.items():
            rows[case] = smallest(key, spec, q, b, err, cutoff=cutoff)
            cutoff = {c: min(cutoff.get(c, np.inf), v["gap"]) for c, v in rows[case].items()}
        worst = {}
        for c in sc.CLASSES:
            hit = [k for k in rows if not rows[k][c]["beyond"]]
            case = min(hit, key=lambda k: rows[k][c]["gap"]) if hit else None
            low = min(r[c]["lower"] for r in rows.values())
            worst[c] = {**rows[case][c], "lower": low, "drive_case": case} if case else dict(gap=sc.FAR, lower=low, beyond=True, drive_case=None)
        out["stressed"] = worst
    return out


def plain(v):
    if isinstance(v, dict):
        return {k: plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [plain(x) for x in v]
    if isinstance(v, np.ndarray):
        return plain(v.tolist())
    if isinstance(v, (np.floating, float)):
        return float(v) if np.isfinite(v) else ("never" if v > 0 else "missing")
    if isinstance(v, (np.integer, int)) and not isinstance(v, bool):
        return int(v)
    return v


def evaluate(key, spec, exp, moves, body=None, cases=tuple(CASES), stressed=True, crew=None, keep_runs=False):
    """All gates for one design on the given gestures."""
    body = body or drive.bodies(key, spec)
    err, gates = errors(exp), exp["gates"]
    runs = simulate(key, spec, body, moves, cases)
    jobs, names = [], []
    for name, m in moves.items():
        for li, load in enumerate(m.loads):
            names.append((name, li, load))
            jobs.append((key, spec, m.path, {c: (runs[name, li, c]["q"], runs[name, li, c]["bend"]) for c in cases}, err, stressed))
    found = list((crew.map if crew else map)(_gaps, jobs))
    limit = gates["minimum_gap_mm"]["value"]
    rows = []
    for (name, li, load), g in zip(names, found):
        table = {c: measure(key, spec, moves[name], runs[name, li, c], exp) for c in cases}
        status = {c: grade(t, gates) for c, t in table.items()}
        row = dict(gesture=name, load_g=list(load), metrics=table["nominal"], status=status["nominal"], worst={}, gaps=g)
        for k in status["nominal"]:
            case = min(cases, key=lambda c: (ORDER.index(status[c][k]), -(np.inf if table[c][k]["value"] is None else table[c][k]["value"])))
            row["worst"][k] = dict(table[case][k], case=case, status=status[case][k])
        sets = [("nominal", g["nominal"]["nominal"]), ("requested", g["requested"])]
        if stressed:
            sets += [("stressed", g["stressed"]), ("requested_stressed", g["requested_stressed"])]
        row["gap_status"] = {s: {c: gap_verdict(v["gap"], v["lower"], limit) for c, v in block.items()} for s, block in sets}
        rows.append(row)
    sweeps = sc.sweeps(dm.build(key, dm.stressed(spec, radius=err["dims"]["radius"]) if stressed else spec))
    inside = dict(running=gap_verdict(sweeps["running"]["gap"], sweeps["running"]["lower"], gates["running_gap_mm"]["value"]),
                  support=gap_verdict(sweeps["support"]["gap"], sweeps["support"]["lower"], limit))
    nominal = worst_of([s for r in rows for s in r["status"].values()]+[s for r in rows for k in ("nominal", "requested") for s in r["gap_status"][k].values()]+list(inside.values()))
    full = worst_of([nominal]+[w["status"] for r in rows for w in r["worst"].values()]+[s for r in rows for b in r["gap_status"].values() for s in b.values()]) if stressed else "missing"
    result = dict(key=key, id=spec[key]["id"], rows=rows, sweeps=sweeps, sweep_status=inside, status_nominal=nominal, status=full,
                  lifted_mass_g=body["arm"]["mass_g"]+body["carrier"]["mass_g"], arm_mass_g=body["arm"]["mass_g"], carrier_mass_g=body["carrier"]["mass_g"],
                  hand_error_mm=max(r["metrics"]["info"]["hand_rms_mm"] for r in rows),
                  head_gap_mm=min(r["gaps"]["nominal"]["nominal"]["head"]["lower"] for r in rows))
    if stressed:                # the gap that counts is the smaller of the requested and the simulated one
        result["head_gap_mm"] = min(r["gaps"][s]["head"]["lower"] for r in rows for s in ("stressed", "requested_stressed"))
    return (result, runs) if keep_runs else result


def failures(result, stressed=True):
    """Readable list of what did not pass."""
    out = []
    for r in result["rows"]:
        tag = f"{r['gesture']} {r['load_g'][0]:g}/{r['load_g'][1]:g} g"
        for k, w in (r["worst"] if stressed else {k: dict(r["metrics"][k], status=s, case="nominal") for k, s in r["status"].items()}).items():
            if w["status"] != "pass":
                v = w["value"]
                shown = "missing" if v is None else "never" if not np.isfinite(v) else round(v, 2)
                out.append(f"{tag} {k} {shown} ({w.get('joint')}, {w['case']}) {w['status']}")
        for s, block in r["gap_status"].items():
            if stressed or s in ("nominal", "requested"):
                for c, state in block.items():
                    if state != "pass":
                        src = r["gaps"]["nominal"]["nominal"] if s == "nominal" else r["gaps"][s]
                        out.append(f"{tag}: {s} {c} gap {src[c]['gap']:.2f} {src[c].get('names')} {state}")
    out += [f"{k}: {s}" for k, s in result["sweep_status"].items() if s != "pass"]
    return out

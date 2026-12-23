"""Challenge the answer: drift, elevation, play, load, head depth, and the design variables that could move the result."""
import copy

import numpy as np

import design as dm
import drive
import gaps as g
import judge
import moves as mv
import scan as sc

ANGLES = tuple(judge.BANDS)


def head_gap(design, side, yaw, front=0., fore_aft=0.):
    """Smallest head gap of the right shoulder at given poses. Arguments broadcast together."""
    side, yaw, front, fore = np.broadcast_arrays(*(np.asarray(v, float) for v in (side, yaw, front, fore_aft)))
    q = np.zeros((side.size, 5))
    q[:, 0], q[:, 1], q[:, 2] = yaw.ravel(), front.ravel(), side.ravel()
    f = dm.frames(q, design.pivot, fore.ravel())
    best = np.full(side.size, np.inf)
    for i, j in sc.moving(design):
        a, b = design.parts[i], design.parts[j]
        if {a.link, b.link} in ({"head", "right_arm"}, {"head", "right_carrier"}):
            best = np.minimum(best, g.measure(a.shape, b.shape, *f[a.link], *f[b.link], below=float(best.max()) if np.isfinite(best.max()) else 1e9))
    return best.reshape(side.shape)


def crossing(f, low, high, target=1., steps=40):
    """First value from low towards high where f drops below the target. None if it never does on a fine grid."""
    x = np.linspace(low, high, 121)
    y = f(x)
    bad = np.flatnonzero(y < target)
    if not len(bad):
        return None
    if bad[0] == 0:
        return float(low)
    a, b = x[bad[0]-1], x[bad[0]]
    for _ in range(steps):
        m = (a+b)/2
        a, b = (m, b) if f(np.array([m]))[0] >= target else (a, m)
    return float(a)


def drift(key, spec, exp):
    """How far a pose may be wrong before 1 mm is gone. Both head turns, both drift directions."""
    err = judge.errors(exp)
    plain_, worst = dm.build(key, spec), dm.build(key, dm.stressed(spec, **err["dims"]))
    out = {}
    # The last row is PR 1's own limiting pose, 3 deg above the request with the head turned 1.5 deg too far.
    for label, d, top, turn in (("nominal size at 120 deg", plain_, 120., 26.), ("worst size at 120 deg", worst, 120., 26.),
                                ("worst size at PR 1's limiting pose", worst, 123.03, 27.5)):
        both = lambda side, front, fore: np.minimum(head_gap(d, side, turn, front, fore), head_gap(d, side, -turn, front, fore))
        out[label] = dict(gap_mm=float(both(np.array([top]), 0., 0.)[0]), highest_elevation_deg=crossing(lambda s: both(s, 0., 0.), top, 135.),
                          forward_drift_mm=crossing(lambda y: both(top, 0., y), 0., 12.), backward_drift_mm=crossing(lambda y: both(top, 0., -y), 0., 12.),
                          front_angle_forward_deg=crossing(lambda f: both(top, f, 0.), 0., 40.), front_angle_backward_deg=crossing(lambda f: both(top, -f, 0.), 0., 24.))
    side, fore = np.arange(114, 130.1, 1.), np.arange(-6, 6.1, .5)
    s, y = np.meshgrid(side, fore, indexing="ij")
    out["map"] = dict(side_deg=side.tolist(), fore_aft_mm=fore.tolist(),
                      gap_mm=np.minimum(head_gap(worst, s, 27.5, 0., y), head_gap(worst, s, -27.5, 0., y)).round(3).tolist(), pose="worst size, 27.5 deg turn, front angle 0")
    return out


def worst_angles(key, spec, body, moves, cases, exp):
    """Worst value of every angle, torque and rating gate, from simulation alone."""
    runs = judge.simulate(key, spec, body, moves, cases)
    out = {}
    for (name, li, case), run in runs.items():
        found = judge.measure(key, spec, moves[name], run, exp)
        state = judge.grade(found, exp["gates"])
        for k, s in state.items():
            v = found[k]["value"]
            v = np.inf if v is None else v
            if k not in out or v > out[k]["value"]:
                out[k] = dict(value=float(v), gesture=name, load_g=list(moves[name].loads[li]), case=case, joint=found[k]["joint"], status=s)
        for tag, v in (("hand_error_mm", found["info"]["hand_rms_mm"]),):
            if case == "nominal" and v > out.get(tag, dict(value=0))["value"]:
                out[tag] = dict(value=v, gesture=name)
    return out


def status_of(worst):
    return judge.worst_of(v["status"] for v in worst.values() if "status" in v)


def with_load(moves, grams):
    """The same gestures with one load in the hand or hands that already carry something."""
    out = {}
    for k, m in moves.items():
        m = copy.copy(m)
        both = any(l[1] for l in m.loads)
        m.loads = [(grams, grams if both else 0.)]
        out[k] = m
    return out


def boundary(key, spec, exp, moves, cases, change, values):
    """Try rising values until a gate fails. Returns the last value that passes and what stops the next one."""
    last, rows = None, []
    for v in values:
        s, m = change(v)
        w = worst_angles(key, s, drive.bodies(key, s) if s is not spec else change.body, m, cases, exp)
        state = status_of(w)
        broke = [k for k, x in w.items() if x.get("status") not in (None, "pass")]
        rows.append(dict(value=v, status=state, broken=broke, worst={k: w[k] for k in broke}))
        if state != "pass":
            break
        last = v
    return dict(last_passing=last, first_failing=rows[-1]["value"] if rows[-1]["status"] != "pass" else None, rows=rows)


def load_limit(name, exp, moves, cases, grams, *, overrides=None):
    key, spec, _ = dm.candidate(name, overrides)
    change = lambda v: (spec, with_load(moves, v))
    change.body = drive.bodies(key, spec)
    return boundary(key, spec, exp, moves, cases, change, grams)


def play_limit(name, exp, moves, cases, values, *, overrides=None):
    """A's own weak point: backlash in the miter pair, in mm at the pitch circle."""
    key, spec, _ = dm.candidate(name, overrides)
    body = drive.bodies(key, spec)
    def change(v):
        s = copy.deepcopy(spec)
        s["gears"]["DM05"]["lash_mm"] = [0, v]
        change.body = body
        return s, moves
    last, rows = None, []
    for v in values:
        s, m = change(v)
        w = worst_angles(key, s, body, m, cases, exp)
        t = drive.train(key, s, "side")
        gears = t["play"]-np.radians(t["servo"]["lash_deg"])
        rows.append(dict(miter_lash_mm=v, status=status_of(w), broken={k: x for k, x in w.items() if x.get("status") not in (None, "pass")},
                         side_play_deg=float(np.degrees(t["play"])), gear_play_deg=float(np.degrees(gears)),
                         gear_play_at_tip_mm=float(gears*spec["arm"]["length"]), hand_error_mm=w["hand_error_mm"]["value"]))
        if rows[-1]["status"] == "pass":
            last = rows[-1]
        else:
            break
    return dict(last_passing=last, first_failing=rows[-1] if rows[-1]["status"] != "pass" else None, rows=rows)


def hub_limit(name, exp, moves, cases, values, *, overrides=None):
    """B's own weak point: slack between the servo spline and the yoke's hub. The design assumes a clamp with none."""
    key, spec, _ = dm.candidate(name, overrides)
    body, rows = drive.bodies(key, spec), []
    greeting = {"greeting": copy.copy(moves["greeting"])}
    greeting["greeting"].loads = [(0., 0.)]
    for v in values:
        s = copy.deepcopy(spec)
        s["B"]["hub_lash_deg"] = v
        w = worst_angles(key, s, body, moves, cases, exp)
        rows.append(dict(hub_lash_deg=v, at_tip_mm=float(np.radians(v)*(spec["arm"]["length"]+spec["arm"]["radius"])), status=status_of(w), hand_error_mm=w["hand_error_mm"]["value"],
                         head_gap_mm=judge.evaluate(key, s, exp, greeting, body, cases=("nominal", "lively"))["head_gap_mm"],
                         broken=[k for k, x in w.items() if x.get("status") not in (None, "pass")]))
    return dict(rows=rows)


def extra_drift(name, exp, moves, values=(1., 1.2, 1.3, 1.5, 2., 3.), *, overrides=None):
    """Shift the whole shoulder relative to the head. Hand flex alone is a different disturbance."""
    key, spec, _ = dm.candidate(name, overrides)
    body, rows = drive.bodies(key, spec), []
    m = copy.copy(moves["greeting"])
    m.loads = [(0., 0.)]            # the empty hand leaves the smallest gap for both designs
    for v in values:
        e = copy.deepcopy(exp)
        e["uncertainty"]["assembly"]["fore_aft_mm"] = v
        rows.append(dict(fore_aft_mm=v, head_gap_mm=judge.evaluate(key, spec, e, {"greeting": m}, body, cases=("nominal", "lively"))["head_gap_mm"]))
    return dict(design=name, rows=rows)


def ablation(name, exp, cases, *, overrides=None):
    """What each part of a redesign buys, from simulation alone. Each row adds one change to the row above."""
    listed = dm.candidates()
    row = listed["designs"][name]
    key = row["key"]
    plain = mv.known(exp)
    host = listed["host"]["changes"]
    own = {k: v for k, v in row["changes"].items()}
    steps = [("First layout", {}, None), ("+ planned host lead", host, None), ("+ parts of the redesign", {**host, **own}, None),
             ("+ waves eased", {**host, **own}, dict(eased=True))]
    if row["waves"]["slower"] != 1:
        steps.append((f"+ waves {round(100*(row['waves']['slower']-1))}% slower", {**host, **own}, row["waves"]))
    out = []
    for label, changes, how in steps:
        spec = dm.load({**changes, **(overrides or {})})
        w = worst_angles(key, spec, drive.bodies(key, spec), plain if how is None else mv.known(exp, how), cases, exp)
        out.append(dict(step=label, status=status_of(w), broken={k: dict(x) for k, x in w.items() if x.get("status") not in (None, "pass")},
                        hand_error_mm=w["hand_error_mm"]["value"]))
    return out


def geometry_job(job):
    """Head gap of the requested gestures for one changed dimension. No simulation is needed for this."""
    name, changes, extra, exp, moves = job
    key, spec, _ = dm.candidate(name, changes)
    err = judge.errors(exp)
    worst = None
    for m in moves:
        q = m.path.copy()
        lead = extra.get("head_later_s", 0.)
        if lead:
            q[:, 0] = np.interp(m.time-lead, m.time, m.path[:, 0])
        b = sc.bend_of(q)
        v = judge.smallest(key, spec, q, b, err, classes=("head",), cutoff=None if worst is None else dict(head=worst["gap"]))["head"]
        if worst is None or v["gap"] < worst["gap"]:
            worst = {**v, "gesture": m.name}
    return dict(design=name, changes=changes, **extra, gap_mm=worst["gap"], lower_mm=worst["lower"], gesture=worst["gesture"], beyond=worst["beyond"],
                pair=worst.get("names"))


def geometry_jobs(exp, moves, names=("A2", "B2"), quick=False, *, overrides=None):
    """One variable at a time around each redesign, then the pairs most likely to interact."""
    some = [moves[k] for k in ("greeting", "point_and_present", "double_wave")]
    grid = [("base", {}, {})]
    grid += [("overhang", {"head.overhang": v}, {}) for v in (14, 16, 20, 22)]
    grid += [("chamfer", {"head.chamfer_depth": v, "head.chamfer_width": 2*v}, {}) for v in (0, 2, 3, 5)]
    grid += [("edge", {"head.edge": v}, {}) for v in (23, 24, 26)]
    grid += [("head depth", {"head.depth": v}, {}) for v in (76, 90, 105)]
    grid += [("head later", {}, dict(head_later_s=v)) for v in (.1, .2)]
    out = []
    for name in names:
        own = [("fork spacing", {"A.tine_inner": v, "A.lug_inner": v-3}, {}) for v in (9., 11.5)] if name == "A2" else \
              [("yoke half width", {"B.tine_half": v}, {}) for v in (3.5, 5.)]
        pairs = [("overhang and chamfer", {"head.overhang": 16, "head.chamfer_depth": 3, "head.chamfer_width": 6}, {})]
        for label, c, e in (grid+own+pairs if not quick else grid[:1]+own[:1]):
            out.append((name, {**(overrides or {}), **c}, {"variable": label, **e}, exp, some))
    return out


def reference_arm(name, exp, moves, cases, grams=50., *, overrides=None):
    """The earlier 50 g arm with the selected hand load, as a uniform rod in place of the designed arm."""
    key, spec, _ = dm.candidate(name, overrides)
    body = copy.deepcopy(drive.bodies(key, spec))
    own, length, r = body["arm"]["mass_g"], spec["arm"]["length"], spec["arm"]["radius"]
    across = grams*(3*r*r+length**2)/12+grams*(length/2)**2
    body["arm"] = dict(mass_g=grams, centre_mm=[0., 0., -length/2], inertia_kgm2=(np.diag([across, across, grams*r*r/2])*1e-9).tolist())
    w = worst_angles(key, spec, body, moves, cases, exp)
    hand = max(load[0] for m in moves.values() for load in m.loads)
    hold = 9.80665e-3*(grams*length/2+hand*length)
    return dict(design=name, designed_arm_g=own, reference_arm_g=grams, static_moment_mnm=hold, status=status_of(w),
                broken={k: v for k, v in w.items() if v.get("status") not in (None, "pass")}, hand_error_mm=w["hand_error_mm"]["value"])


def held_object(name, moves, radius=8.5, *, overrides=None):
    """The load is a point in the dynamics. This asks whether a 20 g steel ball of real size would touch the head or body."""
    key, spec, _ = dm.candidate(name, overrides)
    d = dm.build(key, spec)
    ball = g.ball((0, 0, -spec["arm"]["length"]), radius)
    best = {}
    for m in moves.values():
        f = dm.frames(m.path[::4], d.pivot)
        for side in ("right", "left"):
            for p in d.parts:
                if p.link.startswith(side):
                    continue
                v = float(g.measure(ball, p.shape, *f[f"{side}_arm"], *f[p.link]).min())
                kind = "head" if p.link == "head" else "body"
                if v < best.get(kind, (np.inf,))[0]:
                    best[kind] = (v, m.name, p.name)
    return dict(design=name, radius_mm=radius, sampled_every_ms=4, **{k: dict(gap_mm=v[0], gesture=v[1], other=v[2]) for k, v in best.items()})


def error_scale(name, exp, moves, factors=(1., 1.1, 1.2, 1.3, 1.4, 1.6, 1.8, 2.), *, overrides=None):
    """All placement, schedule and size errors grow together, on the requested path. When is 1 mm gone?"""
    key, spec, how = dm.candidate(name, overrides)
    rows, last = [], None
    for f in factors:
        err = {k: ({a: b*f for a, b in v.items()} if isinstance(v, dict) else v*f) for k, v in judge.errors(exp).items()}
        worst = min((judge.smallest(key, spec, m.path, sc.bend_of(m.path), err, classes=("head",))["head"]["lower"], m.name)
                    for m in (moves["greeting"], moves["point_and_present"], moves["double_wave"]))
        rows.append(dict(factor=f, lower_mm=worst[0], gesture=worst[1]))
        if worst[0] < 1:
            break
        last = f
    return dict(design=name, last_passing=last, first_failing=rows[-1]["factor"] if rows[-1]["lower_mm"] < 1 else None, rows=rows)


def hand_errors(name, exp, moves, zero_gear_play=False, *, overrides=None):
    """Hand error in every drive case, because it decides the order when the head gaps tie."""
    key, spec, _ = dm.candidate(name, overrides)
    spec = copy.deepcopy(spec)
    if zero_gear_play:
        for gear in ("DM05", "spur26"):
            spec["gears"][gear]["lash_mm"] = [0, 0]
    runs = judge.simulate(key, spec, drive.bodies(key, spec), moves, tuple(judge.CASES))
    out = {}
    for (gesture, _, case), run in runs.items():
        v = judge.measure(key, spec, moves[gesture], run, exp)["info"]["hand_rms_mm"]
        if v > out.get(case, (0,))[0]:
            out[case] = (v, gesture)
    return dict(design=name, zero_gear_play=zero_gear_play, mm={k: v[0] for k, v in out.items()}, gesture={k: v[1] for k, v in out.items()})

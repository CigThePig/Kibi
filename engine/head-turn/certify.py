"""Challenge a few finalists. Continuous error bounds, a separate reference and break-even limits."""
from dataclasses import replace

import numpy as np

import model as km
import motion as mv
import search as se


def unit_range(gesture, half, low, high):
    """Extremes of the unit head motion over each interval of schedule-relative time."""
    knots = sorted({round(after+d, 9) for after, _ in gesture.pulses for d in (-half, 0, half)})
    def value(u):
        return sum(s*np.maximum(0, 1-abs(u-after)/half) for after, s in gesture.pulses)
    points = [value(low), value(high)]
    for k in knots:
        inside = (low < k) & (k < high)
        points.append(np.where(inside, value(np.float64(k)), points[0]))
    return np.min(points, 0), np.max(points, 0)


def tube(study, design, gesture, source, first_ms, last_ms, pairs=km.BARE, substeps=4):
    """Lower bound over every combination inside the declared error ranges, not just the corners.

    Time, delay and head tracking form a band of yaw angles. Overshoot up to the declared size
    may occur at any time in the prediction. Head translation follows from convexity. Distance
    between convex parts grows at least linearly along the contact normal, so one evaluation
    bounds the whole edge and overhang range. Thicker arms and shallower cuts only lose space,
    so their extremes are exact.
    """
    s, v = study.spec["stress"], study.variation
    dims = dict(edge=-v["edge"], overhang=v["overhang"], radius=v["radius"], shallow=s["cut_shallow_mm"])
    shape, size = se.shape_of(study, design, dims), se.radii(study, dims)
    t = gesture.time
    arm = gesture.tracks[source]
    cuts = np.arange(substeps+1)/substeps
    fine = (arm[:-1, None]+(arm[1:]-arm[:-1])[:, None]*cuts)
    clock = t[:-1, None]+0.01*cuts
    a0, a1 = np.minimum(fine[:, :-1], fine[:, 1:]).ravel(), np.maximum(fine[:, :-1], fine[:, 1:]).ravel()
    if source in s["overshoot_applies_to"]:
        a1 = a1+s["overshoot_deg"]
    late, early = last_ms/1000+s["timing_error_s"], first_ms/1000-s["timing_error_s"]
    low, high = unit_range(gesture, study.half, clock[:, :-1].ravel()-gesture.landmark-late,
                           clock[:, 1:].ravel()-gesture.landmark-early)
    ends = study.turn+np.array([-1, 1])*s["yaw_error_deg"]
    y0 = np.minimum(low*ends[0], low*ends[1])
    y1 = np.maximum(high*ends[0], high*ends[1])
    keep = se.keepouts(study)
    results = {}
    for pair in pairs:
        if pair.startswith("cable"):
            raise ValueError("The cable anchor does not translate rigidly, so this bound does not cover it")
        r = size.of(pair)
        lift, turn = np.radians(km.travel_rates(shape, pair, keep))
        cells = np.unique(np.round(np.stack([a0, a1, y0, y1], 1), 12), axis=0)
        if pair.endswith("cover"):
            cells[:, :2] = 0
            cells = np.unique(cells, axis=0)
        best, floor, count, witness = np.inf, np.inf, 0, None
        while len(cells):
            am, ym = cells[:, :2].mean(1), cells[:, 2:].mean(1)
            d, p, q = km.measure(shape, pair, am, ym, keep)
            count += len(d)
            n = np.divide(q-p, d[:, None], out=np.zeros_like(p), where=d[:, None] > 0)
            c, k = np.cos(np.radians(ym)), np.sin(np.radians(ym))
            nx, nz = c*n[:, 0]-k*n[:, 1], n[:, 2]
            other = np.minimum(0, -2*v["overhang"]*nx)+np.minimum(0, 2*v["edge"]*nz)
            i = int(d.argmin())
            if d[i]-r < best:
                best, witness = float(d[i]-r), dict(arm_deg=float(am[i]), yaw_deg=float(ym[i]))
            width = np.stack([cells[:, 1]-cells[:, 0], cells[:, 3]-cells[:, 2]], 1)*[lift, turn]
            lower = d-r+other-width.sum(1)/2
            finest = width.max(1) < study.precision/4
            open_ = (lower < best-study.precision) & ~finest
            # Everything not split again contributes its own bound.
            floor = min(floor, float(lower[~open_].min(initial=np.inf)))
            cells, width = cells[open_], width[open_]
            along = width[:, 0] >= width[:, 1]
            left, right = cells.copy(), cells.copy()
            am, ym = cells[:, :2].mean(1), cells[:, 2:].mean(1)
            left[along, 1], right[along, 0] = am[along], am[along]
            left[~along, 3], right[~along, 2] = ym[~along], ym[~along]
            cells = np.concatenate([left, right])
        floor -= se.ROUNDING
        results[pair] = dict(lower_mm=floor, closest_found_mm=best, witness=witness, evaluations=count)
    worst = min(results, key=lambda k: results[k]["lower_mm"])
    lower = results[worst]["lower_mm"]
    found = min(v["closest_found_mm"] for v in results.values())
    return dict(source=source, delays_ms=[first_ms, last_ms], lower_mm=lower, pair=worst, pairs=results,
                closest_found_mm=found,
                status="pass" if lower >= study.minimum else "fail" if found < study.minimum else "unresolved")


def certificates(study, design, gesture, first_ms, last_ms, pairs=km.BARE):
    parts = [tube(study, design, gesture, s, first_ms, last_ms, pairs) for s in ("prediction", "synthetic")]
    worst = min(parts, key=lambda r: r["lower_mm"])
    state = ("fail" if any(p["status"] == "fail" for p in parts) else
             "pass" if all(p["status"] == "pass" for p in parts) else "unresolved")
    return dict(delays_ms=[first_ms, last_ms], lower_mm=worst["lower_mm"], status=state, parts=parts)


def interval(study, design, gesture, delays, need):
    """The longest certified run of delays around the chosen one."""
    i = delays.index(need)
    bound = lambda a, b: certificates(study, design, gesture, delays[a], delays[b])
    # Neighbouring grid delays are joined only when the bound covers everything between them.
    if bound(i, i)["status"] != "pass":
        return None
    a = b = i
    while a and bound(a-1, a)["status"] == "pass":
        a -= 1
    while b+1 < len(delays) and bound(b, b+1)["status"] == "pass":
        b += 1
    parts = [bound(k, min(b, k+1)) for k in range(a, max(b, a+1))]
    return dict(from_ms=delays[a], to_ms=delays[b], lower_mm=min(p["lower_mm"] for p in parts))


def slow_axis_distance(shape, arm, yaw, steps=48):
    """A separate reference. Golden-section search along the arm against the head's own planes.

    Uses signed plane distances and corner cases of a wedge, none of the kernel's edge pairing.
    """
    a, y = np.radians(np.asarray(arm, float)), np.radians(np.asarray(yaw, float))
    hx, hy, hz = np.array(shape.head.size)/2
    x0, z0 = shape.overhang-hx, shape.edge+hz
    cut, wide = shape.head.relief, shape.head.cut_width
    def outside(s):
        px, pz = s*np.sin(a)-x0, -s*np.cos(a)-z0
        py = -shape.forward
        u, w = np.cos(y)*px+np.sin(y)*py, np.cos(y)*py-np.sin(y)*px
        # Folding x is exact because the section is symmetric.
        u = abs(u)
        dx, dz = np.maximum(u-hx, 0), np.maximum(abs(pz)-hz, 0)
        flat = np.hypot(dx, dz)
        if cut:
            along = np.hypot(cut, wide)
            # Local coordinates of the sloped face: e runs from the bottom corner to the side corner.
            ex, ez = u-(hx-wide), pz+hz
            e = (ex*wide+ez*cut)/along
            out = (ex*cut-ez*wide)/along
            slope = np.hypot(np.maximum(0, abs(e-along/2)-along/2), out)
            region = (out > 0) & (ex >= 0) & (pz <= -hz+cut)
            # Below the side corner and outboard of the bottom corner, the nearest point of the
            # neighbouring faces is an end of the sloped face, so the slope alone is exact.
            flat = np.where(region, slope, flat)
        return np.hypot(flat, np.maximum(abs(w)-hy, 0))
    g = (np.sqrt(5)-1)/2
    lo, hi = np.zeros_like(a), np.full_like(a, shape.length)
    m, n = hi-g*(hi-lo), lo+g*(hi-lo)
    fm, fn = outside(m), outside(n)
    for _ in range(steps):
        left = fm <= fn
        lo, hi = np.where(left, lo, m), np.where(left, n, hi)
        m, n = hi-g*(hi-lo), lo+g*(hi-lo)
        fm, fn = outside(m), outside(n)
    return np.minimum(np.minimum(fm, fn), np.minimum(outside(0*a), outside(0*a+shape.length)))


def slow_gap(study, design, dims, arm, yaw, pair="head-arm"):
    """One pair by the slow reference. The cover is an arm of zero length."""
    shape = se.shape_of(study, design, dims)
    shape = shape if pair == "head-arm" else replace(shape, length=0.)
    return slow_axis_distance(shape, arm, yaw)-se.radii(study, dims).of(pair)


def replay(study, gesture, design, delay, row, dense=10):
    """Re-create one scenario on a 1 ms grid, and at the row's own instant, and measure it the slow way."""
    dims = next(d for d in se.dimension_cases(study) if d["name"] == row["dimensions"])
    arm, yaw = mv.motion(gesture, study, delay, row["source"], row["timing"], row["yaw_error"], row["overshoot"])
    x = np.r_[np.arange((len(arm)-1)*dense+1)/dense, row["time_s"]*100]
    i = np.arange(len(arm))
    gap = slow_gap(study, design, dims, np.interp(x, i, arm), np.interp(x, i, yaw), row["pair"])
    k = int(gap[:-1].argmin())
    return dict(sampled_mm=float(gap[k]), time_s=float(x[k])/100, witness_mm=float(gap[-1]))


def contradiction(study, row, sampled, witness):
    """Why the slow reference refutes a saved row, or None.

    Sampling can only overestimate a minimum. A clear sample therefore never refutes a failure or an
    unresolved result. Reproducing the saved gap at its own instant settles those instead.
    """
    if row["status"] != se.status(row["gap_mm"], study):
        return "the status does not follow from the gap"
    if sampled < row["gap_mm"]-study.precision-se.ROUNDING:
        return "a sample lies below the claimed lower bound"
    if abs(witness-row["gap_mm"]) > 1e-6:
        return "the claimed gap is not there at the claimed moment"
    return None


def audit(study, rows, gesture):
    """A seeded sample of rejections and passes, plus unresolved rows, against the slow reference."""
    rng = np.random.default_rng(study.spec["seeds"]["audit"])
    want, report = study.spec["audit"], {}
    for name, state, most in (("rejected", "fail", want["rejected"]), ("accepted", "pass", want["accepted"]),
                              ("unresolved", "unresolved", want["accepted"])):
        pool = [r for r in rows if r["status"] == state]
        chosen = rng.choice(len(pool), min(most, len(pool)), replace=False) if pool else []
        wrong, error = [], 0.
        for i in sorted(chosen):
            r = pool[i]
            got = replay(study, gesture, r, r["delay_ms"], r)
            error = max(error, abs(got["witness_mm"]-r["gap_mm"]))
            reason = contradiction(study, r, got["sampled_mm"], got["witness_mm"])
            if reason:
                wrong.append(dict(id=r["id"], status=state, search_mm=r["gap_mm"], reason=reason, **got))
        report[name] = dict(checked=len(chosen), available=len(pool), wrong=wrong, max_difference_mm=error)
    return report


def small_grid(study, gesture, result, rows):
    """Every scenario of a small grid by dense direct sampling. No bounds, pruning or caching rules."""
    ref = study.spec["reference"]
    edges = sorted({d["edge_mm"] for d in result["designs"]}, key=lambda e: (abs(e-ref["edge_mm"]), e))[:2]
    reliefs = sorted({d["relief_mm"] for d in result["designs"]})[:3]
    n = len(result["delays"])
    delays = [result["delays"][i] for i in sorted({0, n//2, n-1})]
    chosen = [d for d in result["designs"] if d["edge_mm"] in edges and d["relief_mm"] in reliefs
              and d["overhang_mm"] == ref["overhang_mm"]]
    by_id = {r["id"]: r for r in rows}
    cases, index, arms, yaws = se.motion_table(gesture, study, delays)
    frames = arms.shape[1]
    x = np.arange((frames-1)*2+1)/2
    dense = [np.array([np.interp(x, np.arange(frames), v) for v in m]) for m in (arms, yaws)]
    pose, back = np.unique(dense[0]+1j*dense[1], return_inverse=True)
    known, wrong, error = {}, [], 0.
    unresolved = []
    for d in chosen:
        for v in se.dimension_cases(study):
            for pair in km.BARE:
                key = se.shape_of(study, d, v), se.radii(study, v).of(pair), pair
                if key not in known:
                    known[key] = slow_gap(study, d, v, pose.real, pose.imag, pair)[back].reshape(dense[0].shape).min(1)
        for i, delay in enumerate(delays):
            gap = min(float(known[se.shape_of(study, d, v), se.radii(study, v).of(pair), pair][index[i]].min())
                      for v in se.dimension_cases(study) for pair in km.BARE)
            row = by_id[f"{se.design_id(d)}-d{delay}"]
            witness = replay(study, gesture, row, delay, row)["witness_mm"]
            error = max(error, abs(witness-row["gap_mm"]))
            reason = contradiction(study, row, gap, witness)
            if reason:
                wrong.append(dict(id=row["id"], status=row["status"], search_mm=row["gap_mm"], sampled_mm=gap,
                                  witness_mm=witness, reason=reason))
            elif row["status"] == "unresolved":
                unresolved.append(row["id"])
    return dict(candidates=len(chosen)*len(delays), scenarios=len(chosen)*len(delays)*len(cases)*10,
                disagreements=wrong, missed_passes=sum(w["status"] != "pass" for w in wrong), unresolved=unresolved,
                max_difference_mm=error)


def mixed(study, design, delay, gesture):
    """Seeded interior samples. They test whether the fixed corner cases really are the worst."""
    rng = np.random.default_rng(study.spec["seeds"]["mixed"])
    s, v = study.spec["stress"], study.variation
    count = study.spec["audit"]["mixed_samples"]
    lowest, worst = np.inf, None
    t = gesture.time
    for _ in range(count):
        u = rng.uniform(-1, 1, 5)
        dims = dict(edge=u[0]*v["edge"], overhang=u[1]*v["overhang"], radius=u[2]*v["radius"],
                    shallow=rng.uniform(0, s["cut_shallow_mm"]))
        source = ("prediction", "synthetic")[int(rng.integers(2))]
        peak = gesture.landmark+delay/1000+u[3]*s["timing_error_s"]
        base = sum(k*np.maximum(0, 1-abs(t-peak-after)/study.half) for after, k in gesture.pulses)
        arm = gesture.tracks[source]
        if source in s["overshoot_applies_to"]:
            arm = arm+mv.bump(gesture, [rng.uniform(0, t[-1])], rng.uniform(0, s["overshoot_deg"]),
                              s["overshoot_half_width_s"])
        shape, r = se.shape_of(study, design, dims), se.radii(study, dims)
        yaw = (study.turn+u[4]*s["yaw_error_deg"])*base
        for pair in km.BARE:
            gap = float(km.measure(shape, pair, arm, yaw)[0].min())-r.of(pair)
            if gap < lowest:
                lowest, worst = gap, dict(source=source, pair=pair, **{k: float(x) for k, x in dims.items()})
    return dict(samples=count, smallest_gap_mm=lowest, worst=worst)


def gate(study, gesture, design, delay, arm_offset=0., turn_extra=0., forward=0.):
    """Worst gap of one candidate, with an optional extra error on top of every scenario."""
    dims = se.dimension_cases(study)
    lowest = np.inf
    cases, _, arms, yaws = se.motion_table(gesture, study, [delay])
    arms = arms+arm_offset
    yaws = yaws*(1+turn_extra/study.turn)
    for v in dims:
        shape = replace(se.shape_of(study, design, v), forward=forward)
        r = se.radii(study, v).arm
        lowest = min(lowest, float(se.scan(shape, "head-arm", arms, yaws, None, study.precision)[0].min())-r)
    return lowest


def bisect(good, bad, passes, tolerance):
    """The passing end of the smallest bracket. None if the assumed ends do not straddle."""
    if not passes(good) or passes(bad):
        return None
    while abs(bad-good) > tolerance:
        mid = (good+bad)/2
        good, bad = (mid, bad) if passes(mid) else (good, mid)
    return good


def breakeven(study, gesture, design, delay):
    """How much more of each error this candidate survives, one at a time, beyond all stresses."""
    ok = lambda **k: gate(study, gesture, design, delay, **k)-study.precision >= study.minimum
    base = gate(study, gesture, design, delay)
    lower = {}
    for key, unit in (("edge_mm", -1), ("overhang_mm", 1)):
        trial = dict(design, **{key: design[key]+unit})
        lower[key] = gate(study, gesture, trial, delay)-base
    result = dict(worst_gap_mm=base,
                  gap_change_mm=dict(head_1mm_lower=lower["edge_mm"], pivot_1mm_inboard=lower["overhang_mm"],
                                     arm_1deg_higher=gate(study, gesture, design, delay, arm_offset=1)-base,
                                     turn_1deg_wider=gate(study, gesture, design, delay, turn_extra=1)-base))
    result["extra_arm_deg"] = bisect(0., 10., lambda x: ok(arm_offset=x), 0.04)
    result["extra_turn_deg"] = bisect(0., 30., lambda x: ok(turn_extra=x), 0.2)
    result["extra_head_drop_mm"] = bisect(0., 8., lambda x: gate(
        study, gesture, dict(design, edge_mm=design["edge_mm"]-x), delay)-study.precision >= study.minimum, 0.05)
    # The study keeps the arm in the plane of the head axis. This asks what that is worth.
    side = lambda x: ok(forward=x) and ok(forward=-x)
    result["arm_plane_offset"] = dict(
        gap_change_mm={f"{x:+d} mm": gate(study, gesture, design, delay, forward=-float(x))-base for x in (-2, 2)},
        allowed_mm=first_failure(side, 1., 8., 0.1), searched_to_mm=8)
    peak = max(float(a.max()) for a in gesture.tracks.values())
    result["highest_arm_deg"] = peak
    result["arm_limit_deg"] = None if result["extra_arm_deg"] is None else peak+result["extra_arm_deg"]
    return result


def first_failure(passes, step, limit, tolerance):
    """Walk outward before bisecting. Clearance can return beyond a collision, so ends alone mislead."""
    if not passes(0.):
        return None
    good = 0.
    while good < limit:
        if not passes(good+step):
            return bisect(good, good+step, passes, tolerance)
        good += step
    return limit


def smallest_relief(study, gesture, design, delay, limit=12.):
    """Between grid steps, how deep must the cut be? Uses the same gate and geometry."""
    ok = lambda x: gate(study, gesture, dict(design, relief_mm=x), delay)-study.precision >= study.minimum
    limit = min(limit, study.size[2]/2-.01, study.size[0]/2/study.spec["relief"]["width_per_depth"]-.01)
    if ok(0.):
        return 0.
    return bisect(limit, 0., ok, 0.01)

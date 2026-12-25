"""Score every geometry and delay, bound the space between frames, then rank by a fixed rule."""
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from itertools import product
from multiprocessing import get_context
import os
import time

import numpy as np

import model as km
import motion as mv
from study import canonical

ROUNDING = 1e-9     # allowance for floating point, far above observed error
CONFIGS = {"bare": km.BARE, "ear": km.PAIRS[:4], "cable": km.BARE+km.PAIRS[4:], "both": km.PAIRS}


class Incomplete(RuntimeError):
    """The time cap was reached. No ranking exists."""


def scan(shape, pair, arm, yaw, keep, precision):
    """Minimum centreline distance of many piecewise linear motions.

    Points move at most lift*|d arm| + turn*|d yaw|. Every pose in an interval is within half
    of that of one endpoint. Intervals are halved until none can beat the best pose found by
    more than the precision, so best - precision is a lower bound for all time.
    """
    lift, turn = np.radians(km.travel_rates(shape, pair, keep))
    # Most frames repeat across motions, so measure each distinct pose once.
    poses, back = np.unique(arm+1j*yaw, return_inverse=True)
    value = km.measure(shape, pair, poses.real, poses.imag, keep)[0][back].reshape(arm.shape)
    at = value.argmin(1)
    rows = np.arange(len(arm))
    sampled = value[rows, at]
    best, when = sampled.copy(), at.astype(float)
    count = len(poses)
    case, i = np.meshgrid(rows, np.arange(arm.shape[1]-1), indexing="ij")
    case, i = case.ravel(), i.ravel()
    # Interval state: motion, start fraction in frames, endpoint angles and distances.
    state = [case, i.astype(float), np.ones(len(i))]
    ends = [arm[case, i], yaw[case, i], arm[case, i+1], yaw[case, i+1], value[case, i], value[case, i+1]]
    while len(case):
        a0, y0, a1, y1, g0, g1 = ends
        travel = lift*abs(a1-a0)+turn*abs(y1-y0)
        # Lipschitz cone from both ends is tighter than half the travel off the smaller end.
        low = (g0+g1-travel)/2
        keep_going = low < best[case]-precision
        case, start, width = (v[keep_going] for v in state)
        a0, y0, a1, y1, g0, g1 = (v[keep_going] for v in ends)
        if not len(case):
            break
        am, ym, half = (a0+a1)/2, (y0+y1)/2, width/2
        gm = km.measure(shape, pair, am, ym, keep)[0]
        count += len(gm)
        order = np.argsort(gm, kind="stable")[::-1]
        better = order[gm[order] < best[case[order]]]
        when[case[better]] = (start+half)[better]    # last write is the smallest
        np.minimum.at(best, case, gm)
        case = np.concatenate([case, case])
        state = [case, np.concatenate([start, start+half]), np.concatenate([half, half])]
        ends = [np.concatenate(v) for v in ((a0, am), (y0, ym), (am, a1), (ym, y1), (g0, gm), (gm, g1))]
    return best, sampled, when, count


def scan_cover(shape, pair, yaw, keep, precision):
    """The cover does not lift, so its distance depends on yaw alone.

    A continuous turn visits exactly the angles between its extremes. One sweep per distinct
    range therefore bounds every motion that shares it.
    """
    yaws, back = np.unique(yaw, return_inverse=True)
    sampled = km.measure(shape, pair, 0., yaws, keep)[0][back].reshape(yaw.shape).min(1)
    ranges, which = np.unique(np.stack([yaw.min(1), yaw.max(1)], 1), axis=0, return_inverse=True)
    which = which.ravel()
    best, _, at, count = scan(shape, pair, np.zeros_like(ranges), ranges, keep, precision)
    goal = (ranges[:, 0]+at*(ranges[:, 1]-ranges[:, 0]))[which]
    # Report the first time the motion reaches the closest angle.
    a, b = yaw[:, :-1]-goal[:, None], yaw[:, 1:]-goal[:, None]
    i = ((a*b <= 0) | (abs(a) < 1e-9)).argmax(1)
    rows = np.arange(len(yaw))
    step = b[rows, i]-a[rows, i]
    when = i+np.clip(np.where(step != 0, -a[rows, i]/np.where(step != 0, step, 1), 0), 0, 1)
    # A sampled frame can only be a plain witness, never closer than the true minimum.
    return np.minimum(best[which], sampled), sampled, when, count+len(yaws)


def dimension_cases(study):
    """Nominal, the existing stress, then all eight sign combinations with a shallow cut."""
    v, shallow = study.variation, study.spec["stress"]["cut_shallow_mm"]
    cases = [dict(name="nominal", edge=0, overhang=0, radius=0, shallow=0),
             dict(name="existing stress", edge=-v["edge"], overhang=v["overhang"], radius=v["radius"], shallow=0)]
    for e, o, r in product((-1, 1), (1, -1), (1, -1)):
        name = f"edge {e*v['edge']:+g}, overhang {o*v['overhang']:+g}, arm radius {r*v['radius']:+g}, cut -{shallow:g}"
        cases.append(dict(name=name, edge=e*v["edge"], overhang=o*v["overhang"], radius=r*v["radius"],
                          shallow=shallow))
    return cases


def design_id(d):
    return f"e{d['edge_mm']:g}-o{d['overhang_mm']:g}-r{d['relief_mm']:g}"


def designs(grid):
    return [dict(edge_mm=e, overhang_mm=o, relief_mm=r)
            for e, o, r in product(grid["edge_mm"], grid["overhang_mm"], grid["relief_mm"])]


def shape_of(study, design, dims=None):
    dims = dims or dict(edge=0, overhang=0, shallow=0)
    relief = max(0, design["relief_mm"]-dims["shallow"])
    head = km.Head(study.size, round(relief, 9), study.spec["relief"]["width_per_depth"])
    return km.Shape(head, round(design["edge_mm"]+dims["edge"], 9),
                    round(design["overhang_mm"]+dims["overhang"], 9), study.length)


def radii(study, dims=None):
    k = study.spec["keepouts"]
    return km.Radii(study.radius+(dims["radius"] if dims else 0), study.cover,
                    k["ear"]["radius_mm"], k["cable"]["radius_mm"])


def keepouts(study):
    return km.keepouts(canonical(study.spec["keepouts"]), study.size[0])


def motion_table(gesture, study, delays):
    """Unique replays and an index [delay, case]. Shifts that coincide are computed once."""
    cases, seen, arms, yaws = mv.motion_cases(study), {}, [], []
    index = np.zeros((len(delays), len(cases)), int)
    for i, delay in enumerate(delays):
        for j, c in enumerate(cases):
            shift = delay+round(1000*c["timing"])
            key = (c["source"], shift, c["yaw_error"], c["overshoot"], delay if c["overshoot"] == "head" else None)
            if key not in seen:
                seen[key] = len(arms)
                arm, yaw = mv.motion(gesture, study, delay, **c)
                arms.append(arm)
                yaws.append(yaw)
            index[i, j] = seen[key]
    return cases, index, np.array(arms), np.array(yaws)


def pool(workers=None):
    """Fresh worker processes. Forking after another library starts threads can deadlock."""
    return ProcessPoolExecutor(workers or min(4, os.cpu_count() or 1), mp_context=get_context("spawn"))


def _scan_shape(args):
    shape, arms, yaws, keep, precision = args
    return [scan_cover(shape, pair, yaws, keep, precision) if pair.endswith("cover") else
            scan(shape, pair, arms, yaws, keep, precision) for pair in km.PAIRS]


def score(study, gesture, design_list, delays, deadline=None, workers=None):
    """Gap arrays [design, delay, dimension case, motion case, pair]."""
    dims = dimension_cases(study)
    cases, index, arms, yaws = motion_table(gesture, study, delays)
    keep = keepouts(study)
    shapes = {}
    for d in design_list:
        for v in dims:
            shapes.setdefault(shape_of(study, d, v), len(shapes))
    for s in shapes:
        km.landmarks(s)
    jobs = [(s, arms, yaws, keep, study.precision) for s in shapes]
    axis = np.empty((len(shapes), len(km.PAIRS), len(arms)))
    sampled, when = axis.copy(), axis.copy()
    evaluations = 0
    workers = workers or min(4, os.cpu_count() or 1)
    with (pool(workers) if workers > 1 else nullcontext()) as crew:
        for i, rows in enumerate(crew.map(_scan_shape, jobs) if crew else map(_scan_shape, jobs)):
            for j, (b, s, w, n) in enumerate(rows):
                axis[i, j], sampled[i, j], when[i, j] = b, s, w
                evaluations += n
            if deadline and time.monotonic() > deadline:
                if crew:
                    crew.shutdown(cancel_futures=True)
                raise Incomplete(f"Time cap reached after {i+1} of {len(jobs)} geometries")
    if not np.isfinite(axis).all():
        raise ValueError("Missing evidence. A distance was not computed")
    size = (len(design_list), len(delays), len(dims), len(cases), len(km.PAIRS))
    gaps, frames, at = np.empty(size), np.empty(size), np.empty(size)
    for i, d in enumerate(design_list):
        for k, v in enumerate(dims):
            s = shapes[shape_of(study, d, v)]
            r = np.array([radii(study, v).of(p) for p in km.PAIRS])
            for out, table in ((gaps, axis[s]-r[:, None]), (frames, sampled[s]-r[:, None]), (at, when[s])):
                out[i, :, k] = np.moveaxis(table[:, index], 0, -1)
    counts = dict(designs=len(design_list), delays=len(delays), candidates=len(design_list)*len(delays),
                  dimension_cases=len(dims), motion_cases=len(cases),
                  scenarios_per_candidate=len(dims)*len(cases),
                  stress_replays=len(design_list)*len(delays)*(len(dims)*len(cases)-2),
                  nominal_replays=len(design_list)*len(delays)*2,
                  distinct_geometries=len(shapes), distinct_motions=len(arms),
                  distance_evaluations=int(evaluations))
    return dict(designs=design_list, delays=delays, dims=dims, cases=cases, gaps=gaps, frames=frames,
                at=at, counts=counts, gesture=gesture)


def status(gap, study):
    """Only a lower bound can pass. A value inside the numerical band stays unresolved."""
    if not np.isfinite(gap):
        raise ValueError("Missing evidence cannot be ranked")
    if gap < study.minimum:
        return "fail"
    return "pass" if gap-study.precision-ROUNDING >= study.minimum else "unresolved"


def scenario(result, study, i, j, config="bare", only=None):
    """Worst scenario of one candidate. `only` limits which [dimension, motion] cases count."""
    pairs = [km.PAIRS.index(p) for p in CONFIGS[config]]
    block = result["gaps"][i, j][..., pairs]
    if only is not None:
        block = np.where(only[..., None], block, np.inf)
    d, c, p = np.unravel_index(block.argmin(), block.shape)
    gap = float(block[d, c, p])
    case, g = result["cases"][c], result["gesture"]
    return dict(gap_mm=gap, lower_mm=gap-study.precision-ROUNDING, status=status(gap, study),
                pair=CONFIGS[config][p], time_s=float(result["at"][i, j, d, c, pairs[p]])/100,
                dimensions=result["dims"][d]["name"], dimension_case=int(d), motion_case=int(c), **case,
                extrapolated=mv.extrapolated(g, study, result["delays"][j], case["timing"]))


def steps(design, study):
    ref, size = study.spec["reference"], study.spec["selection"]["change_step_mm"]
    return sum(abs(design[k]-ref[k])/size[k] for k in size)


def table(result, study):
    """One row per candidate. No row is dropped, whatever its status."""
    ref = study.spec["reference"]
    rows = []
    nominal = np.zeros((len(result["dims"]), len(result["cases"])), bool)
    base = [i for i, c in enumerate(result["cases"])
            if not (c["timing"] or c["yaw_error"] or c["overshoot"])]
    nominal[0, base] = True
    existing = np.zeros_like(nominal)
    existing[1, base] = True
    apart = [mv.peaks(result["gesture"], study, d) for d in result["delays"]]
    for i, d in enumerate(result["designs"]):
        head = shape_of(study, d).head
        body = km.body_frame(study.size, d["edge_mm"], d["overhang_mm"], study.length, study.radius,
                             study.target, ref)
        for j, delay in enumerate(result["delays"]):
            worst = scenario(result, study, i, j)
            pairs = [km.PAIRS.index(p) for p in km.BARE]
            row = dict(id=f"{design_id(d)}-d{delay}", design=design_id(d), **d, delay_ms=delay,
                       head_after_arm_prediction_ms=apart[j]["prediction"]["separation_ms"],
                       head_after_arm_synthetic_ms=apart[j]["synthetic"]["separation_ms"],
                       change_steps=steps(d, study),
                       changed=sum(d[k] != ref[k] for k in study.spec["selection"]["change_step_mm"]),
                       removed_mm3=head.removed_mm3, **body,
                       nominal_gap_mm=scenario(result, study, i, j, only=nominal)["gap_mm"],
                       existing_stress_gap_mm=scenario(result, study, i, j, only=existing)["gap_mm"],
                       frames_only_gap_mm=float(result["frames"][i, j][..., pairs].min()),
                       **{k: worst[k] for k in ("gap_mm", "lower_mm", "status", "pair", "time_s", "dimensions",
                                                "source", "timing", "yaw_error", "overshoot", "extrapolated")},
                       any_case_uses_tail=any(mv.extrapolated(result["gesture"], study, delay, c["timing"])
                                              for c in result["cases"]))
            for name in ("ear", "cable", "both"):
                extra = scenario(result, study, i, j, name)
                row.update({f"{name}_gap_mm": extra["gap_mm"], f"{name}_pair": extra["pair"],
                            f"{name}_status": extra["status"]})
            rows.append(row)
    return rows


def lower_of(row, config="bare"):
    return row["lower_mm"] if config == "bare" else row[f"{config}_gap_mm"]


def rule(row, config="bare"):
    """Sort keys named in inputs.json. The id makes every order total."""
    return {"least delay": row["delay_ms"], "fewest change steps from the reference": row["change_steps"],
            "fewest change steps": row["change_steps"], "fewest changed dimensions": row["changed"],
            "least added height": max(0, row["height_change_mm"]), "least volume removed": row["removed_mm3"],
            "largest lower bound": -round(lower_of(row, config), 6),
            "largest lower bound rounded to 0.001 mm": -round(lower_of(row, config), 3), "lowest id": row["id"]}


def pick(rows, names, config="bare"):
    return min(rows, key=lambda r: tuple(rule(r, config)[n] for n in names), default=None)


def pareto(rows):
    """Candidates no other passing candidate matches or beats on every axis."""
    if not rows:
        return []
    axes = np.array([[r["delay_ms"], abs(r["height_change_mm"]), abs(r["span_change_mm"]), r["relief_mm"],
                      -round(r["lower_mm"], 6)] for r in rows])
    return [r["id"] for r, a in zip(rows, axes)
            if not ((axes <= a).all(1) & (axes < a).any(1)).any()]


def roles(rows, study, config="bare"):
    """Apply the selection rule written in the inputs."""
    sel, ref = study.spec["selection"], study.spec["reference"]
    key = "status" if config == "bare" else f"{config}_status"
    gap = "gap_mm" if config == "bare" else f"{config}_gap_mm"
    good = [r for r in rows if r[key] == "pass"]
    reference = design_id(ref)
    own = [r for r in rows if r["design"] == reference]
    top = lambda some: max(some, key=lambda r: (round(r[gap], 6), r["id"]), default=None)
    timing = pick([r for r in own if r[key] == "pass"], ["least delay"], config) or top(own)
    zero = [r for r in rows if r["delay_ms"] == 0]
    best = pick(good, sel["recommendation"], config)
    bad = [r for r in rows if r[key] != "pass"]
    if best:
        near = top([r for r in bad if r["delay_ms"] == best["delay_ms"] and r["change_steps"] < best["change_steps"]])
    else:
        near = None
    found = dict(
        baseline=next(r for r in own if r["delay_ms"] == 0),
        timing_alone=timing,
        mechanical_alone=pick([r for r in zero if r[key] == "pass"], sel["least_modified"], config) or top(zero),
        recommendation=best,
        least_modified=pick(good, sel["least_modified"], config),
        fastest=best,
        largest_margin=pick(good, sel["largest_margin"], config),
        near_failure=near or top(bad),
    )
    return {k: v and v["id"] for k, v in found.items()}


def design_summary(rows, delays):
    """The mechanical designs on their own, apart from their timing options."""
    result = []
    keep = ("design", "edge_mm", "overhang_mm", "relief_mm", "change_steps", "changed", "removed_mm3",
            "pivot_from_centre_mm", "shoulder_span_mm", "span_change_mm", "side_reach_from_centre_mm",
            "peak_reach_from_centre_mm", "height_change_mm")
    for i in range(0, len(rows), len(delays)):
        mine = rows[i:i+len(delays)]
        good = [r["delay_ms"] for r in mine if r["status"] == "pass"]
        # The shortest delay from which every longer tested delay also passes.
        settled = next((d for d in delays if all(r["status"] == "pass" for r in mine if r["delay_ms"] >= d)), None)
        result.append({**{k: mine[0][k] for k in keep}, "delays_passing": len(good),
                       "shortest_delay_ms": min(good, default=None), "all_later_from_ms": settled,
                       "zero_delay_gap_mm": mine[0]["gap_mm"], "zero_delay_status": mine[0]["status"],
                       "worst_delay_gap_mm": min(r["gap_mm"] for r in mine)})
    return result

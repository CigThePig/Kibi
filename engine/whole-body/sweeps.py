"""Prove the smallest allowed gap along the whole way between poses, not only at the poses.

clearances.py is part of the frozen set and its sweep only proves that nothing touches. This one demands a distance.
"""
from concurrent.futures import ProcessPoolExecutor
import itertools
from multiprocessing import get_context
import os

import numpy as np

import clearances as cl
import robot as rb

# Stretches of legs_through_greeting whose mirror image is already covered are left out.
WAY = (0, 1, 4, 7)


def candidates(robot, rows, pairs=None):
    """Pairs that have to keep a distance: different links, and not a bearing, a gear or a pin that touches on purpose."""
    out = []
    for i, j in pairs or cl.moving_pairs(robot, rows):
        a, b = rows[i], rows[j]
        meant = cl.neighbours(robot, a.link, b.link) and cl.running(a.name, b.name) or any(p in a.name and q in b.name for p, q in cl.MESH)
        if not meant:
            out.append((i, j))
    return out


def gaps(robot, rows, angles, pairs, limit):
    """Distance of each pair in mm, up to limit. Boxes that are further apart than the limit settle most of them."""
    used = sorted({k for p in pairs for k in p})
    shapes = dict(zip(used, cl.posed(robot, [rows[k] for k in used], angles)))
    lo, hi = cl.bounds([shapes[k] for k in used])
    lo, hi = dict(zip(used, lo)), dict(zip(used, hi))
    out = {}
    for i, j in pairs:
        apart = np.maximum(np.maximum(lo[i]-hi[j], lo[j]-hi[i]), 0)
        out[i, j] = limit if np.linalg.norm(apart) >= limit else min(limit, float(shapes[i].distance(shapes[j])))
    return out


def moved(fa, fb, corners, a, b):
    """How far part b travels between two poses, seen from part a, in mm. No point inside a box moves further than its corners."""
    seen = []
    for f in (fa, fb):
        (ra, pa), (rb_, pb) = f[a], f[b]
        seen.append(((corners@rb_.T+pb)-pa)@ra)
    return float(np.linalg.norm(seen[0]-seen[1], axis=1).max())


def between(robot, rows, a, b, need, pairs=None, limit=1.5, start=8, budget=400):
    """Does every unrelated pair stay at least need mm apart all the way from pose a to pose b?

    Between two samples a gap cannot shrink by more than one part travels as seen from the other. Where that leaves a pair
    less than need, the stretch is halved for that pair. One that cannot be settled within the budget is not proven, so it fails.
    """
    lo, hi = cl.bounds([r.shape for r in rows])
    corners = [np.array(list(itertools.product(*zip(p, q)))) for p, q in zip(lo, hi)]
    at = lambda u: {k: a[k]+(b[k]-a[k])*u for k in a}
    known, frames = {}, {}
    least = dict(gap_mm=limit, a=None, b=None)

    def look(u, wanted):
        seen = known.setdefault(u, {})
        frames.setdefault(u, rb.frames(robot, rb.complete(robot, at(u))))
        fresh = [p for p in wanted if p not in seen]
        if fresh:
            seen.update(gaps(robot, rows, at(u), fresh, limit))
            i, j = min(fresh, key=seen.get)
            if seen[i, j] < least["gap_mm"]:
                least.update(gap_mm=seen[i, j], a=rows[i].name, b=rows[j].name)
        return seen

    def result(ok, proven, why=None):
        return dict(ok=ok, need_mm=need, gap_mm=round(least["gap_mm"], 3), proven_mm=proven, a=least["a"], b=least["b"], samples=len(known), why=why)

    pairs = candidates(robot, rows, pairs)
    todo, proven = [(k/start, (k+1)/start, pairs) for k in range(start)], limit
    while todo:
        u, v, live = todo.pop()
        x, y = look(u, live), look(v, live)
        if least["gap_mm"] < need:
            return result(False, None, "too close")
        open_ = []
        for p in live:
            i, j = p
            far = moved(frames[u], frames[v], corners[i], rows[j].link, rows[i].link)
            far = min(far, moved(frames[u], frames[v], corners[j], rows[i].link, rows[j].link))
            bound = min(x[p], y[p])-1.05*far                          # 5 percent for the arc between the ends
            if bound >= need:
                proven = min(proven, bound)
            else:
                open_.append(p)
        if open_ and len(known) >= budget:
            return result(False, None, "not proven")
        if open_:
            todo += [(u, (u+v)/2, open_), ((u+v)/2, v, open_)]
    return result(True, float(int(proven*1000)/1000))


def _one(job):
    k, need = job
    if need is None:
        return cl._one(k)
    robot, rows = cl._job["robot"], cl._job["rows"]
    if "way" not in cl._job:
        cl._job["way"] = cl.legs_through_greeting(robot)
    way = cl._job["way"]
    return between(robot, rows, way[k], way[k+1], need)


def report(need, lower, servos=None):
    """clearances.report with sweeps that prove the needed gap."""
    robot = rb.build(lower, servos)
    n = len(cl.working_poses(robot))
    jobs = [(-1-k, None) for k in range(cl.PARTS)]+[(k, None) for k in range(n)]+[(k, need) for k in WAY]
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1), mp_context=get_context("spawn"), initializer=cl._start, initargs=((lower, servos, None),)) as crew:
        out = list(crew.map(_one, jobs))
    still, moving = sorted(sum(out[:cl.PARTS], []), key=lambda r: -r[2]), out[cl.PARTS:cl.PARTS+n]
    return dict(id=robot.id, rest_overlaps=still, poses=moving, smallest=min(moving, key=lambda m: m["gap_mm"]), between=out[cl.PARTS+n:])

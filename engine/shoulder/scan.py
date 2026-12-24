"""Smallest gap over a whole motion, with a bound that also covers the time between saved samples.

Between two saved samples each joint stays within a recorded distance of the straight line joining them.
A point cannot move further than its distance from a joint times the angle turned. Intervals are split
until none can hide a gap smaller than the best one found, less the stated precision.
"""
import numpy as np

import design as dm
import gaps as g

PRECISION = 0.005
FAR = 6.                        # gaps beyond this are reported as more than 6 mm
COARSE = 64
NEAR = 0.5                      # poses proven this much worse than the best keep a cheap lower bound
LIMIT, LOOSE = 1., 0.02         # precision relaxes to 2 percent of the distance from the 1 mm gate
CLASSES = ("head", "torso", "arms")


def kind(a, b):
    links = {a.link, b.link}
    if "head" in links:
        return "head"
    return "torso" if "torso" in links else "arms"


def levers(part):
    """Largest travel per degree of each joint, in mm. Order of design.CHANNELS."""
    v, r = part.shape.v, part.shape.r
    out = np.zeros(5)
    if part.link == "head":
        out[0] = np.hypot(v[:, 0], v[:, 1]).max()+r
    elif part.link != "torso":
        side, link = part.link.split("_")
        i = 1 if side == "right" else 3
        if link == "arm":
            out[i], out[i+1] = np.linalg.norm(v, axis=1).max()+r, np.hypot(v[:, 0], v[:, 2]).max()+r
        else:
            out[i] = np.hypot(v[:, 1], v[:, 2]).max()+r
    return np.radians(out)


def bend_of(q):
    """Allowance for a smooth curve sampled at even steps. A quarter more than the second difference gives."""
    second = abs(np.diff(q, 2, axis=0))
    second = np.concatenate([second[:1], second, second[-1:]])
    return np.maximum(second[:-1], second[1:])/8*1.25


def _pose(design, q, a, b, fore_aft):
    f = dm.frames(q, design.pivot, fore_aft, (a.link, b.link))
    return *f[a.link], *f[b.link]


def moving(design):
    """Pairs whose gap depends on the gesture. A fork or cradle against the torso depends on one joint, see sweeps()."""
    out = []
    for i, j, k in design.pairs:
        links = {design.parts[i].link, design.parts[j].link}
        if k == "moving" and not ("torso" in links and any(l.endswith("carrier") for l in links)):
            out.append((i, j))
    return out


def scan(design, q, bend, pairs=None, fore_aft=0., cutoff=None, precision=PRECISION, classes=CLASSES, coarse=COARSE,
         length=None):
    """Best gap per class of pair. cutoff is a gap per class already known, used only to skip work.

    With length, q holds several motions of that many samples one after another and fore_aft one value for each.
    """
    q, bend = np.asarray(q, float), np.asarray(bend, float)
    pairs = moving(design) if pairs is None else pairs
    n = len(q)
    length = length or n
    if n % length or length < 2:
        raise ValueError("Every motion in one scan needs the same number of samples")
    one = np.unique(np.append(np.arange(0, length-1, coarse), length-1))
    knots = (np.arange(0, n, length)[:, None]+one).ravel()
    fore = np.broadcast_to(np.asarray(fore_aft, float).reshape(-1, 1), (n//length, length)).ravel()
    joined = np.arange(len(knots)-1) % len(one) != len(one)-1        # False between two motions
    frames = dm.frames(q[knots], design.pivot, fore[knots])
    # Bounding balls first.
    centre, reach, arm = {}, {}, {}
    for i in {i for p in pairs for i in p}:
        part = design.parts[i]
        r, p = frames[part.link]
        centre[i], reach[i], arm[i] = r@part.shape.centre+p, part.shape.reach, levers(part)
    if len(bend) != n-1:
        bend = np.concatenate([bend, bend[-1:]])
        bend = np.tile(bend, (n//length, 1))[:-1]
    travel = np.vstack([np.zeros(5), np.cumsum(abs(np.diff(q, axis=0))+2*bend, 0)])
    steps = np.diff(travel[knots], axis=0)
    todo = []
    for i, j in pairs:
        name = kind(design.parts[i], design.parts[j])
        if name in classes:
            d = np.linalg.norm(centre[i]-centre[j], axis=1)-reach[i]-reach[j]
            low = np.where(joined, (d[:-1]+d[1:]-steps@(arm[i]+arm[j]))/2, np.inf)
            todo.append((low.min(), i, j, name, low))
    todo.sort(key=lambda row: row[:3])
    cutoff = {c: FAR for c in classes} | (cutoff or {})
    best = {c: dict(gap=cutoff[c], lower=cutoff[c], pair=None, beyond=True) for c in classes}
    for ball, i, j, name, low in todo:
        top = best[name]
        if ball >= top["gap"]:
            continue
        a, b = design.parts[i], design.parts[j]
        lever = arm[i]+arm[j]

        def gap(at, pose):
            f = fore[np.floor(at).astype(int)]
            v = g.measure(a.shape, b.shape, *_pose(design, pose, a, b, f), below=top["gap"]+NEAR)
            k = int(v.argmin())
            if v[k] < top["gap"]:
                top.update(gap=float(v[k]), time=float(at[k] % length), motion=int(at[k]//length), fore_aft=float(f[k]),
                           pose=pose[k].copy(), pair=(i, j), beyond=False)
            return v

        near = np.flatnonzero(low < top["gap"])
        ends = np.unique(np.concatenate([near, near+1]))
        value = np.zeros(len(knots))
        value[ends] = gap(knots[ends].astype(float), q[knots[ends]])
        # Whole-sample intervals, then fractions of one sample along the straight line.
        lo, hi, g0, g1 = knots[near].astype(float), knots[near+1].astype(float), value[near], value[near+1]
        slack = 0.
        for _ in range(60):
            whole = hi-lo > 1+1e-9
            first = np.minimum(np.floor(lo+1e-9).astype(int), n-2)
            moved = np.where(whole[:, None], travel[np.minimum(np.rint(hi).astype(int), n-1)]-travel[np.rint(lo).astype(int)],
                             (hi-lo)[:, None]*abs(q[first+1]-q[first]))
            off = np.where(whole, 0., bend[first]@lever)
            low = (g0+g1-moved@lever)/2-off
            # The recorded bend cannot be split away, so it widens the bound instead.
            fine = max(precision, LOOSE*abs(top["gap"]-LIMIT))
            keep = (low+off < top["gap"]-fine) & (hi-lo > 1e-4)
            if (~keep).any():
                slack = max(slack, float((top["gap"]-low[~keep]).max()))
            if not keep.any():
                break
            lo, hi, g0, g1, whole = lo[keep], hi[keep], g0[keep], g1[keep], whole[keep]
            mid = np.where(whole, np.floor((lo+hi)/2), (lo+hi)/2)
            i0 = np.minimum(np.floor(mid).astype(int), n-2)
            part = (mid-i0)[:, None]
            gm = gap(mid, q[i0]*(1-part)+q[i0+1]*part)
            lo, hi, g0, g1 = (np.concatenate(v) for v in ((lo, mid), (mid, hi), (g0, gm), (gm, g1)))
        else:
            raise RuntimeError("The clearance bound did not converge")
        top["lower"] = min(top["lower"], top["gap"]-max(precision, slack))
    for t in best.values():
        t["lower"] = min(t["lower"], t["gap"])
        if not t["beyond"]:
            i, j = t["pair"]
            t["names"] = (design.parts[i].name, design.parts[j].name)
    return best


def witness(design, pose, pair, fore_aft=0.):
    a, b = (design.parts[i] for i in pair)
    gap, p, r = g.measure(a.shape, b.shape, *_pose(design, np.atleast_2d(pose), a, b, fore_aft), witness=True)
    return float(gap[0]), p[0], r[0]


def sweeps(design, step=.25):
    """Gaps that depend on a single joint, over its whole range, so one sweep covers every gesture."""
    out = {}
    lim = design.spec["limits"]
    right = lambda k, want: [(i, j) for i, j, kd in design.pairs if kd == k
                             and {design.parts[i].link, design.parts[j].link} == want]
    for name, axis, channel, pairs in (("running", "side", 2, right("running", {"right_arm", "right_carrier"})),
                                       ("support", "front", 1, right("moving", {"torso", "right_carrier"}))):
        low, high = lim[axis]
        s = np.arange(low, high+step/2, step)
        q = np.zeros((len(s), 5))
        q[:, channel] = s
        found = [v for v in scan(design, q, np.zeros((len(s)-1, 5)), pairs).values() if not v["beyond"]]
        if not found:
            raise ValueError(f"No {name} pair was measured")
        best = min(found, key=lambda v: v["lower"])
        out[name] = dict(gap=best["gap"], lower=best["lower"], names=best["names"], angle_deg=float(best["pose"][channel]))
    return out

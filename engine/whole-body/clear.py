"""The smallest distance between an arm and everything around it, on the path that a simulated body really took.

Distances come from engine/shoulder/gaps.py, which measures convex parts exactly. MuJoCo's own mj_geomDistance is not used:
in version 3.3.7 it sometimes returns 0 for two boxes that are 59 mm apart. Between two saved instants a joint can only have
moved by what it turned, so half of that travel is taken off. The result is a floor for the true gap, not an estimate.
"""
import math

import numpy as np

import robot as rb
import upper            # noqa: F401  puts engine/shoulder on the path
import gaps as g



def shape(kind, half, at):
    at = np.asarray(at, float)
    if kind == "capsule":
        return g.capsule((0, 0, half[1]), (0, 0, half[2]), half[0]).moved(at)
    return g.box(at-half, at+half)


def frames(robot, q):
    """rb.frames for many poses at once. q maps a joint to its angles in rad."""
    n = len(next(iter(q.values())))
    out = {"torso": (np.broadcast_to(np.eye(3), (n, 3, 3)), np.zeros((n, 3)))}
    for j in robot.joints:
        r, p = out[j.parent]
        a = np.zeros(n) if j.fixed else q[j.name]
        x, y, z = j.axis
        k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]], float)
        turn = np.eye(3)+np.sin(a)[:, None, None]*k+(1-np.cos(a))[:, None, None]*(k@k)
        out[j.child] = r@turn, p+r@np.array(j.at, float)
    return out


def reach_of(robot, joint):
    """The furthest that anything carried by a joint can be from its axis, in mm."""
    links, start = robot.below(joint), robot.origin[robot.joint(joint).child]
    return max([0.]+[float(np.linalg.norm(robot.origin[link]-start+s.centre))+s.reach for link, _, kind, half, at in robot.shapes if link in links for s in [shape(kind, half, at)]])


def arms(robot, rec):
    """{"head" or "body": floor for the gap and the gap itself in mm, with the pair and the time}."""
    names = [j.name for j in robot.joints if not j.fixed]
    q = np.stack([rec["qpos"][:, rec["joints"][n]].astype(float) for n in names], 1)
    travel = np.abs(np.diff(q, axis=0))@np.array([reach_of(robot, n) for n in names])/2
    slack = np.maximum(np.r_[travel, 0.], np.r_[0., travel])
    f = frames(robot, dict(zip(names, q.T)))
    parts = {name: (link, shape(kind, half, at)) for link, name, kind, half, at in robot.shapes}
    out = {}
    for group in ("head", "body"):
        pairs = [(a, b) for a, b in robot.clear_of if a in parts and any(w in a for w in ("arm", "elbow", "hand")) and (b == "head") == (group == "head")]
        low = np.stack([g.floor(parts[a][1], parts[b][1], *f[parts[a][0]], *f[parts[b][0]]) for a, b in pairs])
        best = (math.inf, 0., "", 0.)
        for k in np.argsort(low.min(1)):
            todo = np.flatnonzero(low[k]-slack < best[0])
            if not len(todo):
                continue
            (la, a), (lb, b) = (parts[n] for n in pairs[k])
            gap = g.measure(a, b, *(x[todo] for x in f[la]), *(x[todo] for x in f[lb]))
            i = int(np.argmin(gap-slack[todo]))
            best = min(best, (float(gap[i]-slack[todo][i]), float(gap[i]), " and ".join(pairs[k]), float(rec["time"][todo[i]])))
        out[group] = dict(zip(("lower", "gap", "pair", "at_s"), best))
    return out

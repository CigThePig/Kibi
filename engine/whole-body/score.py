"""Turn a recorded trial into the numbers and verdicts that experiment.json fixed in advance. Missing evidence never passes."""
import math

import numpy as np

import host
import robot as rb
import trials
from upper import judge

ORDER = ("missing", "fail", "pass")
COMMON = ("complete", "fall_tilt_deg", "stray_contact", "tilt_error_deg", "rest_tilt_deg", "rest_speed_mm_s", "settle_s", "slip_mm", "saturated_share", "rated_torque", "supply_a")
ARMS = ("raise_shortfall_deg", "joint_rms_error_deg", "joint_settle_s", "head_gap_mm")
GATES = {"stand": COMMON, "push": COMMON, "shift": COMMON+("share_reached", "share_home"), "bend": COMMON+("depth_reached", "depth_home_mm"),
         "wave": COMMON+ARMS, "reach": COMMON+ARMS,
         "hello": COMMON+ARMS+("hello_share_reached", "share_home", "depth_reached", "depth_home_mm", "wave_stroke_deg", "head_turn_deg"),
         "offer": COMMON+("joint_rms_error_deg", "joint_settle_s", "head_gap_mm", "body_gap_mm", "cup_error_mm", "head_turn_deg")}
LEGS_ONLY = ("hello_share_reached", "share_home", "depth_reached", "depth_home_mm")
WAVE = dict(joint="right_side", high=120, low=98, during_s=(2.9, 5.2))        # the greeting of the 25 cm benchmark
WRIST = .5                      # a degree at a wrist that turns the hand counts as half a degree at the shoulder, because it hardly moves the hand. design/arms/requirements.json allows it 6 where an arm joint has 3
LEAST = ("share_reached", "hello_share_reached", "depth_reached", "wave_stroke_deg", "head_turn_deg", "head_gap_mm", "body_gap_mm")      # at least the limit


def verdict(value, limit, least=False):
    if value is None or limit is None or isinstance(value, str) and value not in ("never",):
        return "missing"
    if value == "never":
        return "fail"
    value = float(value)
    if math.isnan(value) or not math.isfinite(limit):
        return "missing"
    return "pass" if (value >= limit if least else value <= limit) else "fail"


def held(value, dt, hold=.3):
    """The highest level kept without interruption for the hold time."""
    n = max(1, round(hold/dt))
    if len(value) < n:
        return None
    w = np.lib.stride_tricks.sliding_window_view(value, n)
    return float(w.min(1).max())


def complete(rec):
    """A record counts only when it runs to its declared end and holds nothing but finite numbers."""
    t = rec["time"]
    if rec["ended"] != "complete" or len(t) != rec["declared"] or len(t) < 2 or not np.allclose(np.diff(t), t[1]-t[0]):
        return False
    for k in ("q", "torque", "load", "com", "up", "torso", "feet", "volts", "amps", "qpos"):
        if len(rec[k]) != len(t) or not np.isfinite(rec[k]).all():
            return False
    return all(np.isfinite(rec[k]).all() for k in ("rms_torque", "peak_torque", "saturated", "peak_amps_50ms", "electric_j"))


def measure(rec, move, trial, robot, table, exp, gaps=True):
    """Every number a verdict needs, plus the ones only shown. None means the evidence is missing."""
    e = exp["trials"][trial]
    out = dict(complete=0. if complete(rec) else None)
    if out["complete"] is None:
        return out
    t, dt = rec["time"], rec["time"][1]-rec["time"][0]
    up = rec["up"].astype(float)
    up /= np.linalg.norm(up, axis=1, keepdims=True)
    vertical = rec["down"]
    angle = lambda a, b: np.degrees(np.arccos(np.clip((a*b).sum(-1), -1, 1)))
    at = np.minimum(np.rint(t/host.MS).astype(int), len(move.time)-1)
    lean = np.radians(rec["plan_roll"][at])
    asked = np.stack([np.sin(lean), np.zeros(len(t)), np.cos(lean)], 1)
    asked = asked+(vertical-np.array([0, 0, 1]))
    asked /= np.linalg.norm(asked, axis=1, keepdims=True)
    tilt, error = angle(up, vertical), angle(up, asked)
    last = t >= t[-1]-e["observe_last_s"]+1e-9
    com = rec["com"].astype(float)
    speed = np.linalg.norm(np.gradient(com, dt, axis=0), axis=1)
    k = max(1, round(.02/dt))
    smooth = np.convolve(speed, np.ones(k)/k, "same")
    end = com[last].mean(0)
    push = rec["push"]
    begin = max(move.marks.get("last", 0.), push["at_s"]+push["duration_s"] if push else 0.)
    off = (np.linalg.norm(com-end, axis=1) > 1.) | (smooth > 5.)
    late = np.flatnonzero(off & (t >= begin))
    settle = 0. if not len(late) else "never" if t[late[-1]] > t[-1]-.2 else float(t[late[-1]]-begin+dt)
    load = rec["load"].astype(float)
    whole = load.sum(1)
    share = np.where(whole > .05*rec["weight"], load[:, 0]/np.maximum(whole, 1e-9), np.nan)
    walk = np.linalg.norm(rec["feet"][:, :, :2]-rec["feet"][:1, :, :2], axis=2)
    w = int(np.argmax(rec["rms_torque"]/rec["rated"]))
    s = int(np.argmax(rec["saturated"]))
    first = lambda cond: float(t[np.flatnonzero(cond)[0]]) if cond.any() else None
    out.update(fall_tilt_deg=float(tilt.max()), fall_at_s=first(tilt > exp["gates"]["fall_tilt_deg"]["value"]), stray_contact=len(rec["strays"]), stray=dict(rec["strays"]),
               tilt_error_deg=float(error.max()), tilt_error_at_s=float(t[error.argmax()]), rest_tilt_deg=float(angle(up[last].mean(0)/np.linalg.norm(up[last].mean(0)), vertical)),
               rest_speed_mm_s=float(np.sqrt((speed[last]**2).mean())), settle_s=settle, slip_mm=float(walk.max()),
               saturated_share=float(rec["saturated"][s]), saturated_joint=rec["names"][s], rated_torque=float(rec["rms_torque"][w]/rec["rated"][w]), rated_joint=rec["names"][w],
               supply_a=float(rec["peak_amps_50ms"]), mean_amps=float(rec["mean_amps"]), electric_j=float(rec["electric_j"]), mechanical_j=float(rec["mechanical_j"]), lowest_v=float(rec["volts"].min()),
               peak_torque_mNm=float(rec["peak_torque"][w]*1e3), load_error=float(abs(whole[last].mean()/rec["weight"]-1)), foot_lift_deg=float(rec["foot_tilt"].max()),
               peak_speed_dps=float(np.degrees(rec["peak_speed"]).max()))
    out["share_home"] = float(abs(np.nanmean(share[last])-.5)) if np.isfinite(share[last]).any() else None
    if trial == "shift":
        r, l = held(np.nan_to_num(share, nan=0.), dt), held(np.nan_to_num(1-share, nan=0.), dt)
        out.update(share_right=r, share_left=l, share_reached=min(r, l))
    if trial == "hello":
        out["hello_share_reached"] = held(np.nan_to_num(1-share, nan=0.), dt)
    if trial in ("bend", "hello") and robot.legs != "stand":
        height = rec["torso"][:, 2].astype(float)
        before = height[(t > .3) & (t <= .5)].mean()
        drop = before-height
        # The greeting's dip is short, so it only has to be reached there.
        out["depth_reached_mm"] = held(drop, dt, .3 if trial == "bend" else .05)
        out["depth_reached"] = out["depth_reached_mm"]/move.marks["depth"]
        out["depth_home_mm"] = float(abs(drop[last].mean()))
    if trial in ("wave", "reach", "hello", "offer"):
        arms(out, rec, move, trial, robot, table, exp, gaps)
    return out


def arms(out, rec, move, trial, robot, table, exp, gaps):
    """PR 2's own measures of the joints above the waist, on achieved link angles."""
    m = move.move
    names = rec["names"]
    q = np.stack([np.interp(m.time, rec["time"], rec["q"][:, names.index(c)].astype(float)) for c in robot.channels], 1)
    weight = [WRIST if c.endswith("_turn") else 1. for c in robot.channels]
    rows = [judge.response(m, c, m.path[:, i]+w*(q[:, i]-m.path[:, i]) if w != 1 else q[:, i], m.path[:, i]) for i, (c, w) in enumerate(zip(robot.channels, weight))]
    if min(weight) < 1:
        out["wrist_rms_error_deg"] = max(r["rms_error_deg"]/w for r, w in zip(rows, weight) if w < 1)
    out["raise_shortfall_deg"] = max(r["peak_shortfall_deg"] for r in rows)
    out["joint_rms_error_deg"] = max(r["rms_error_deg"] for r in rows)
    settles = [r["settle_s"] for r in rows]
    out["joint_settle_s"] = None if None in settles else "never" if not np.isfinite(settles).all() else float(max(settles))
    if trial == "hello":
        w = {**WAVE, **exp["trials"]["hello"].get("wave", {})}
        side, points = q[:, robot.channels.index(w["joint"])], m.knots[w["joint"]]
        turns = [(t, a) for i, (t, a) in enumerate(points) if a in (w["high"], w["low"]) and points[max(i-1, 0)][1] != a]
        near = lambda t: side[(m.time >= t-.03) & (m.time <= t+.14)]
        level = [near(t).max() if a == w["high"] else near(t).min() for t, a in turns]
        out["wave_stroke_deg"] = float(min(abs(a-b) for a, b in zip(level, level[1:])))
        hold = (m.time >= m.knots["yaw"][1][0]+.15) & (m.time <= m.knots["yaw"][2][0])
        out["head_turn_deg"] = float(q[hold, 0].mean())
        out["hand_wobble_mm"] = wobble(rec, move, robot, table, w["during_s"])
    if trial == "offer":
        hold = (m.time >= m.knots["yaw"][1][0]+.15) & (m.time <= m.knots["yaw"][2][0])
        out["head_turn_deg"] = float(q[hold, 0].mean())
        out["cup_error_mm"] = palms_off(robot, q, m)
        out["hand_wobble_mm"] = wobble(rec, move, robot, table, move.marks["hold"])
    out["head_gap_mm"] = None
    if gaps and robot.shapes is not None:
        import clear
        found = clear.arms(robot, rec)
        out["head_gap_mm"], out["body_gap_mm"] = found["head"]["lower"], found["body"]["lower"]
        out["closest"] = {k: v["pair"] for k, v in found.items()}
    elif gaps:
        spec = robot.upper_spec
        found = judge.smallest("B", spec, q, judge.sc.bend_of(q), None, False)
        out["head_gap_mm"] = float(found["head"]["lower"]) if not found["head"]["beyond"] else 6.
        out["arm_body_gap_mm"] = float(found["torso"]["lower"])


def palms_off(robot, q, m):
    """Largest distance of either palm from where the request puts it, seen from the torso, in mm."""
    most = 0.
    for i in range(0, len(m.time), 20):
        a, b = (rb.frames(robot, dict(zip(robot.channels, v))) for v in (q[i], m.path[i]))
        for s, _ in rb.SIDES:
            k, tip = robot.palm(s)
            most = max(most, float(np.linalg.norm((a[k][0]-b[k][0])@np.array(tip)+a[k][1]-b[k][1])))
    return most


def wobble(rec, move, robot, table, during=(2.9, 5.2)):
    """How far the right hand strays from where the plan puts it, both seen from the floor. RMS over that time, mm."""
    keep = np.flatnonzero((rec["time"] > during[0]) & (rec["time"] < during[1]))[::20]
    hand, tip = robot.tip[0], np.array(robot.tip[1])
    names, gone = rec["names"], []
    for k in keep:
        i = min(round(rec["time"][k]/host.MS), len(move.time)-1)
        st = host.static_state(robot, table, move.sway[i], move.depth[i], move.upper[i])
        r, p = st["frames"][hand]
        want = r@tip+p-(st["feet"][0]+st["feet"][1])/2
        q = {n: float(rec["q"][k, j]) for j, n in enumerate(names)}
        x, y, z, *quat = rec["qpos"][k][:7].astype(float)
        f = rb.frames(robot, rb.complete(robot, q), (matrix(quat), np.array([x, y, z])*1e3))
        r, p = f[hand]
        gone.append(r@tip+p-rec["feet"][k].mean(0)-want)
    return float(np.sqrt((np.array(gone)**2).sum(1).mean()))


def matrix(q):
    w, x, y, z = np.array(q)/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)], [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)], [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def grade(found, trial, exp, supply_a, legs=True):
    """Verdict per gate."""
    g = exp["gates"]
    out = {}
    for k in GATES[trial]:
        if not legs and k in LEGS_ONLY:
            continue
        if k == "complete":
            out[k] = "pass" if found.get(k) == 0. else "missing"
            continue
        limit = {"rated_torque": 1., "supply_a": supply_a, "depth_reached": g["depth_reached_mm"]["value"]/10}.get(k)
        limit = g[k]["value"] if limit is None else limit
        out[k] = verdict(found.get(k), limit, k in LEAST)
    return out


def overall(states):
    states = list(states.values() if isinstance(states, dict) else states)
    return min(states, key=ORDER.index) if states else "missing"


def recovered(states):
    """For the push ladder: still standing and quiet again, whatever the lean on the way."""
    return overall([states[k] for k in ("complete", "fall_tilt_deg", "stray_contact", "rest_tilt_deg", "rest_speed_mm_s", "settle_s")]) == "pass"

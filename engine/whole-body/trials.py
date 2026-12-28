"""Run one declared trial from its initial state to its end, without touching the state in between, and record it."""
import json
import math
from pathlib import Path

import mujoco
import numpy as np

import host
import plant as pl
import robot as rb
from upper import mv

HERE = Path(__file__).resolve().parent
EVERY = 4                       # physics steps between records at 0.5 ms, so 2 ms
MS = host.MS


def experiment():
    e = json.loads((rb.DATA/"experiment.json").read_text(encoding="utf-8"))
    if e["schema"] != "kibi-full-body-experiment-1":
        raise ValueError("Unknown experiment schema")
    return e


_gestures = {}


def gestures():
    """PR 2's gestures exactly as B2 plays them."""
    if not _gestures:
        _, _, waves = __import__("upper").spec_b2()
        _gestures.update(mv.known(mv.experiment(), waves))
    return _gestures


def grid(end):
    return np.arange(round(end/MS)+1)*MS


class OutOfReach(ValueError):
    """The body cannot take a pose the trial asks for. That is a result, not a crash."""


def palm(a, b, lateral, forward, down):
    """Shoulder front and side angles and elbow bend, in deg, that put the palm at a point. Arrays are allowed.

    The point is given from the shoulder: outward, forward and down, in mm. The upper arm hangs on the near branch.
    """
    lateral, forward, down = np.broadcast_arrays(*(np.asarray(v, float) for v in (lateral, forward, down)))
    k = (lateral**2+forward**2+down**2-a*a-b*b)/(2*a*b)
    if np.abs(k).max() > 1:
        raise OutOfReach(f"the palm would have to be {np.sqrt(lateral**2+forward**2+down**2).max():.0f} mm from the shoulder and the arm is {a+b:.0f} mm long")
    bend = np.arccos(k)
    along = a+b*np.cos(bend)
    if along.min() <= 0 or (np.abs(lateral) > along).any():
        raise OutOfReach("the palm would have to be too close to the shoulder")
    side = np.arcsin(lateral/along)
    front = np.arctan2(forward, down)-np.arctan2(b*np.sin(bend), along*np.cos(side))
    return np.degrees(front), np.degrees(side), np.degrees(bend)


def palm_bent(arm, lateral, forward, down):
    """The same for a geared arm, whose elbow and wrist do not lie on one line with the shoulder. arm is what body.py says about its reach.

    The elbow is out and front of the line that hangs straight down from the shoulder, and the palm is back from the elbow. The sums still have an exact answer."""
    lateral, forward, down = np.broadcast_arrays(*(np.asarray(v, float) for v in (lateral, forward, down)))
    out, front, back, long, below = (arm[k] for k in ("out", "front", "back", "long", "below"))
    a, b = math.hypot(front, long), math.hypot(back, below)
    k = (lateral**2+forward**2+down**2-out**2-a*a-b*b)/(2*a*b)
    if np.abs(k).max() > 1:
        raise OutOfReach(f"the palm would have to be {np.sqrt(lateral**2+forward**2+down**2).max():.0f} mm from the shoulder and the arm is {math.hypot(a+b, out):.0f} mm long")
    bend = np.arccos(k)+math.atan2(front, long)+math.atan2(back, below)         # the arm is longest when it is bent this far, because of both offsets. Less than that is not used here
    fore = front-back*np.cos(bend)+below*np.sin(bend)          # palm in the frame of the upper arm
    hangs = long+back*np.sin(bend)+below*np.cos(bend)
    wide = np.hypot(out, hangs)
    if hangs.min() <= 0 or (np.abs(lateral) > wide).any():
        raise OutOfReach("the palm would have to be too close to the shoulder")
    side = np.arcsin(lateral/wide)-np.arctan2(out, hangs)
    deep = hangs*np.cos(side)-out*np.sin(side)
    turn = np.arctan2(forward, down)-np.arctan2(fore, deep)
    return np.degrees(turn), np.degrees(side), np.degrees(bend)


def put(robot, side, lateral, forward, down):
    """Joint angles that put the palm of one arm at a point, seen from its own shoulder."""
    reach = robot.dims.get("reach", {}).get(side)
    return palm_bent(reach, lateral, forward, down) if reach else palm(*robot.dims["arm"], lateral, forward, down)


def shoulder(robot, side):
    """How far out a shoulder joint is."""
    return abs(robot.joint(f"{side}_front").at[0]) if robot.dims.get("reach") else robot.dims["span"]/2


def offering(robot, e):
    """Both palms carry the cup out and back, and the head turns to the person first."""
    t = grid(e["end_s"])
    rest = rb.rest_upper(robot)
    out, speed = mv.minimum_jerk(e["reach"], t)
    path = {c: np.full(len(t), float(rest[c])) for c in robot.channels}
    path["yaw"] = mv.minimum_jerk(e["yaw"], t)[0]
    for s, _ in rb.SIDES:
        front, side, bend = put(robot, s, e["between_palms_mm"]/2-shoulder(robot, s), e["near_mm"]+out*(e["far_mm"]-e["near_mm"]), e["down_mm"])
        path.update({f"{s}_front": front, f"{s}_side": side, f"{s}_elbow": bend})
    for j in robot.joints:                                  # a command beyond a stop would only be clipped later
        if j.name in path and (path[j.name].min() < j.limits[0]-1e-9 or path[j.name].max() > j.limits[1]+1e-9):
            raise OutOfReach(f"the {j.name.replace('_', ' ')} joint would have to go from {path[j.name].min():.0f} to {path[j.name].max():.0f} deg and turns from {j.limits[0]:.0f} to {j.limits[1]:.0f}")
    upper = np.stack([path[c] for c in robot.channels], 1)
    # Where each joint should be at the start and end of every stroke, for the same follow-up measures as the greeting.
    knots = {c: [(w, float(path[c][round(w/MS)])) for w, _ in e["reach"]] for c in robot.channels if c != "yaw"}
    move = mv.Move("offer", t, upper, np.gradient(upper, MS, axis=0), {"yaw": [tuple(p) for p in e["yaw"]], **knots}, [(0, 0)])
    return host.Motion("offer", t, upper=upper, move=move, marks=dict(last=max(e["yaw"][-1][0], e["reach"][-1][0]), hold=e["hold_s"]))


def motion(robot, table, trial, variant=None, exp=None, stretch=1.):
    """Turn a declared trial into a requested motion for this robot."""
    e = (exp or robot.exp or experiment())["trials"]
    rest = rb.rest_upper(robot)
    if trial in ("stand", "push"):
        return host.Motion(trial, grid(e[trial]["end_s"]), rest=rest)
    if trial == "offer":
        return offering(robot, e["offer"])
    if trial == "shift":
        s = e["shift"]
        t, w = grid(s["end_s"]), s["times_s"]
        a = host.sway_for_share(robot, table, s["sway_share"])
        points = [(w["to_right"][0], 0), (w["to_right"][1], a), (w["to_left"][0], a), (w["to_left"][1], -a), (w["home"][0], -a), (w["home"][1], 0)]
        return host.Motion(trial, t, rest=rest, sway=mv.minimum_jerk(points, t)[0], marks=dict(last=w["home"][1], sway=a))
    if trial == "bend":
        t = grid(e["bend"]["end_s"])
        return host.Motion(trial, t, rest=rest, depth=mv.minimum_jerk(e["bend"]["depth"], t)[0], marks=dict(last=e["bend"]["depth"][-1][0], depth=max(p[1] for p in e["bend"]["depth"])))
    if trial in ("wave", "reach"):
        m = gestures()[variant or "reach"]
        extra = 1.4                                     # PR 2's traces end soon after the arm stops
        t = grid(m.time[-1]+extra)
        path = np.concatenate([m.path, np.repeat(m.path[-1:], len(t)-len(m.path), 0)])
        moved = np.flatnonzero(np.abs(path-path[-1]).max(1) > 1e-8)
        return host.Motion(f"{trial} {m.name}", t, upper=path, move=m, marks=dict(last=float(t[min(moved[-1]+1, len(t)-1)]), own_end=float(m.time[-1])))
    if trial == "hello":
        s = dict(e["hello"])
        for c in robot.channels:                        # a joint the story does not mention stays where it rests
            s.setdefault(c, [(0., rest[c])])
        if robot.legs == "stand":                       # nothing below the waist to take part
            s.update(sway_share=.5, sway_fraction=[(0., 0.)], depth=[(0., 0.)])
        pts = lambda k: [(a*stretch, b) for a, b in s[k]]
        t = grid(round(s["end_s"]*stretch, 3))
        a = host.sway_for_share(robot, table, s["sway_share"])
        upper = np.stack([mv.minimum_jerk(pts(c), t)[0] for c in robot.channels], 1)
        rate = np.stack([mv.minimum_jerk(pts(c), t)[1] for c in robot.channels], 1)
        move = mv.Move("hello", t, upper, rate, {c: pts(c) for c in robot.channels}, [(0, 0)])
        last = max(pts(k)[-1][0] for k in ("sway_fraction", "depth", *robot.channels))
        return host.Motion("hello", t, upper=upper, sway=a*mv.minimum_jerk(pts("sway_fraction"), t)[0], depth=mv.minimum_jerk(pts("depth"), t)[0], move=move,
                           marks=dict(last=last, sway=-a, depth=max(p[1] for p in s["depth"])))
    raise ValueError(f"Unknown trial {trial}")


def run(robot, table, move, case=None, control=None, push=None, tilt=(0., 0.), joint_error=0., seed=0, step=pl.STEP, contact=1., text=None, plan=None, sabotage=None):
    """Returns the full record. push is dict(at_s, duration_s, impulse_mNs, direction_deg).

    sabotage(plant, i) exists for fault-injection tests only and is recorded when used.
    """
    p = pl.Plant(robot, table, case, step, contact, text)
    plan = plan or host.Plan(robot, table, move, control)
    start = {n: float(plan.path[0, i]) for i, n in enumerate(plan.names)}
    p.place(start, tilt, joint_error)
    placed = np.concatenate([p.d.qpos, p.d.qvel])
    imu = robot.design["imu"]
    brain = host.Balance(plan, imu, seed)
    per_tick = round(1/host.RATE/step)
    late = round(p.case["delay_ms"]*MS/step)
    steps = round(move.end/step)
    every = round(EVERY*pl.STEP/step)
    saves = steps//every+1
    n = len(p.names)
    f32 = lambda *s: np.zeros((saves, *s), np.float32)
    rec = dict(q=f32(n), rotor=f32(n), command=f32(n), torque=f32(n), duty=f32(n), load=f32(2), cop=f32(2, 2), com=f32(3), feet=f32(2, 3), foot_tilt=f32(2),
               up=f32(3), torso=f32(3), volts=f32(), amps=f32(), stray=np.zeros(saves, bool), qpos=f32(p.m.nq), estimate=f32(2))
    strays, square, peak, fast, sat = {}, np.zeros(n), np.zeros(n), np.zeros(n), np.zeros(n)
    electric = mechanical = 0.
    amps_fine, whole = np.zeros(steps, np.float32), np.zeros(steps, np.float32)
    commands = [plan.command[0].copy()]
    point = np.array([0, 0, robot.dims.get("push_z", -25.)*1e-3])
    com = p.d.subtree_com

    def save(k, out, duty, amps, cmd):
        d = p.d
        load, cop, stray = p.feet()
        for s in stray:
            strays.setdefault(" and ".join(s), k*every*step)
        rec["q"][k], rec["rotor"][k], rec["command"][k] = np.degrees(d.qpos[p.lq]), np.degrees(d.qpos[p.rq]), np.degrees(cmd)
        rec["torque"][k], rec["duty"][k] = out, duty
        rec["load"][k], rec["cop"][k], rec["com"][k] = load, cop*1e3, com[p.torso]*1e3
        rec["feet"][k] = d.site_xpos[p.sites]*1e3
        rec["foot_tilt"][k] = [math.degrees(math.acos(min(1., d.xmat[b][8]))) for b in p.foot_bodies]
        rec["up"][k], rec["torso"][k] = d.xmat[p.torso][[2, 5, 8]], d.xpos[p.torso]*1e3
        rec["volts"][k], rec["amps"][k], rec["stray"][k], rec["qpos"][k] = p.volts, amps, bool(stray), d.qpos
        rec["estimate"][k] = np.degrees(brain.tilt) if brain.tilt is not None else 0

    save(0, np.zeros(n), np.zeros(n), 0., commands[0])
    down = -p.m.opt.gravity/np.linalg.norm(p.m.opt.gravity)
    ended = "complete"
    for i in range(steps):
        if i % per_tick == 0:
            k = i//per_tick
            s = p.d.sensordata
            fix = brain.update(k, s[:3], s[3:6] if i else p.d.xmat[p.torso].reshape(3, 3).T@(down*pl.G), p.encoders())
            commands.append(np.clip(plan.command[min(k, len(plan.command)-1)]+fix, plan.low, plan.high))
        cmd = commands[max(0, min(len(commands)-1, (i-late)//per_tick+1))]
        if push:
            t = i*step-push["at_s"]
            if 0 <= t < push["duration_s"]:
                size = push["impulse_mNs"]*1e-3*math.pi/(2*push["duration_s"])*math.sin(math.pi*t/push["duration_s"])
                a = math.radians(push["direction_deg"])
                p.push(np.array([math.cos(a), math.sin(a), 0])*size, point)
            else:
                p.d.xfrc_applied[p.torso] = 0
        if sabotage:
            sabotage(p, i)
        want, duty, out, amps, w = p.advance(cmd)
        if p.d.ncon and (p.sole[p.d.contact.geom].max(1) < 0).any():        # every step, so a touch between two saved samples counts
            for s in p.feet()[2]:
                strays.setdefault(" and ".join(s), (i+1)*step)
        square += out*out
        peak = np.maximum(peak, abs(out))
        fast = np.maximum(fast, abs(w))
        sat += abs(want) >= p.cap
        amps_fine[i], whole[i] = amps, amps+float(p.lost@np.abs(w))
        electric += amps*p.volts*step
        mechanical += float(np.maximum(out*w, 0).sum())*step
        if (i+1) % every == 0:
            save((i+1)//every, out, duty, amps, cmd)
            if not np.isfinite(rec["qpos"][(i+1)//every]).all():
                ended = "not finite"
                saves = (i+1)//every+1
                break
    if ended == "complete" and abs(p.d.time-steps*step) > step/2:
        ended = "the simulator's clock jumped"
    rec = {k: v[:saves] for k, v in rec.items()}
    window = max(1, round(.05/step))
    run_mean = np.convolve(amps_fine, np.ones(window)/window, "valid")
    summed = np.concatenate([[0.], np.cumsum(whole, dtype=float)])
    most = lambda s: float((lambda n: (summed[n:]-summed[:-n]).max()/n)(max(1, min(steps, round(s/step)))))
    rec.update(time=np.arange(saves)*every*step, names=p.names, ended=ended, declared=steps//every+1, down=down, strays=strays, rms_torque=np.sqrt(square/steps), peak_torque=peak, peak_speed=fast,
               saturated=sat/steps, electric_j=electric, mechanical_j=mechanical, peak_amps_50ms=float(run_mean.max()), mean_amps=float(amps_fine.mean()), whole_amps=dict(peak=most(.05), busy=most(2.), mean=float(whole.mean()), surge=float(whole.max())), case=p.case, weight=p.mass*pl.G,
               joints={**p.all_q, **{f"{j.child} roll play": int(p.m.jnt_qposadr[p.m.joint(f'{j.child} roll play').id]) for j in robot.joints if j.play}},
               rated=np.array([s["rated"] for s in p.servos]), placed=placed, push=push, tilt=list(tilt), joint_error=joint_error, seed=seed, step=step, contact=contact, sabotaged=sabotage is not None,
               path=plan.path, control=plan.c, plan_roll=np.degrees(plan.lean), plan_pitch=np.degrees(plan.nod))
    return rec

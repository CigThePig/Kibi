"""The new tasks for the legs from design/legs/requirements.json, on a whole simulated Kibi. An addition to the trials of design/trials.json, which stay as they are.

    python engine/character/leg_moves.py poised articulate            every task, new legs and old
    python engine/character/leg_moves.py poised --only step           one of them. Also --worn, --case '{"floor_friction": .5}'
    python engine/character/leg_report.py --held-out                  the conditions that were drawn before anything was tuned

    squat       down by 25 mm and up again                    balance     lift one foot and stand on the other for a second
    bow         lean the body forward from the hips           step        the same, and put the foot down 15 mm further forward
    far_shift   nine tenths of the weight on each foot        talk        point ahead while standing on one foot more than the other

Every motion is planned as places of body and feet and goes through leg_command.py, which refuses what the legs cannot do. The controller is that of the trials: it
sees the encoders and a noisy tilt sensor, and nothing of the simulator. It does not know where the floor is or whether a foot touches it. It lifts the foot because
the plan says that the weight is off it by now. Both feet stand on their own; nothing holds, places or catches Kibi.
Standing on one foot is quasi-static: the weight goes over the foot first and slowly. This is no walking.
"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

import body                     # noqa: F401, E402  puts the other folders on the path
import bench
import host
import plant as pl
import robot as rb
import score
import trials
from leg_command import ASKS, DESIGN, SIDES, Legs, Refused
from upper import mv

RULES = json.loads((DESIGN/"requirements.json").read_text(encoding="utf-8"))
MOVES, HELD = RULES["moves"], RULES["held_out"]
TASKS = ("squat", "bow", "far_shift", "talk", "balance", "step")
PACE = ASKS["pace"]                 # seconds and mm of the tasks on one foot, part of the design and not of the requirements
WORN = dict(lash_deg=1.5, link_play_deg=2.)


def smooth(points, t):
    return mv.minimum_jerk([tuple(p) for p in points], t)[0]


def over_foot(robot, table, side, inside, feet=None, depth=0.):
    """How far the body has to go sideways, in mm, until the weight of everything stands over the ankle of one foot, or inside mm nearer to the other. Bisection on the plan's own model."""
    s = 1 if side == "right" else -1
    def left(sway):
        st = host.static_state(robot, table, s*sway, depth, feet=feet)
        at = st["frames"][f"{side}_foot"][1][0]
        return s*(st["com"][0]-at)+inside
    low, high = 0., host.sway_limit(robot)
    if left(high) < 0:
        raise Refused(f"The hips do not turn far enough to bring the weight within {inside:g} mm of the {side} ankle. {-left(high):.1f} mm are missing")
    for _ in range(40):
        mid = (low+high)/2
        low, high = (mid, high) if left(mid) < 0 else (low, mid)
    return s*high


def back_for(robot, table, pitch):
    """How far the feet have to be ahead of the hips, in mm, so that the weight stays where it is while the body bows."""
    y = lambda ahead, p: (lambda st: st["com"][1]-sum(f[1] for f in st["feet"])/2)(host.static_state(robot, table, 0., 0., pitch=p, feet={s: (ahead, 0.) for s in SIDES}))
    want, low, high = y(0., 0.), -5., 40.
    for _ in range(30):
        mid = (low+high)/2
        low, high = (mid, high) if y(mid, pitch) > want else (low, mid)
    return high


def motion(robot, table, name, side="right", talk=None):
    """The planned motion of one task. side is the foot that carries the weight, or carries it first."""
    s, rest, sign = MOVES[name], rb.rest_upper(robot), 1 if side == "right" else -1
    if name == "squat":
        a, b, c, d = s["times_s"]
        t = trials.grid(s["end_s"])
        return host.Motion(name, t, rest=rest, depth=smooth([(a, 0), (b, s["depth_mm"]), (c, s["depth_mm"]), (d, 0)], t), marks=dict(last=d, depth=s["depth_mm"]))
    if name == "bow":
        a, b, c, d = s["times_s"]
        t = trials.grid(s["end_s"])
        lean = smooth([(a, 0), (b, 1), (c, 1), (d, 0)], t)
        some = np.linspace(0, 1, 11)                            # the hips go back while the head goes forward, as people do it
        ahead = np.interp(lean, some, [back_for(robot, table, s["pitch_deg"]*v) for v in some])
        ahead = ahead-back_for(robot, table, 0.)
        return host.Motion(name, t, rest=rest, pitch=s["pitch_deg"]*lean, feet={k: (ahead, 0*ahead) for k in SIDES}, marks=dict(last=d))
    if name == "far_shift":
        e = robot.exp["trials"]["shift"]
        w, t = e["times_s"], trials.grid(e["end_s"]+1.)
        a = sign*host.sway_for_share(robot, table, s["share"])
        pts = [(w["to_right"][0], 0), (w["to_right"][1], 1), (w["to_left"][0]+.4, 1), (w["to_left"][1]+.8, -1), (w["home"][0]+.8, -1), (w["home"][1]+1., 0)]
        way, light = smooth(pts, t), PACE["ease_mm"]            # two stiff legs share the weight as they like, so the light foot is asked to go up a little
        first, other = (side, "left" if side == "right" else "right")
        return host.Motion(name, t, rest=rest, sway=a*way, feet={other: (0*t, light*np.clip((way-.6)/.4, 0, 1)), first: (0*t, light*np.clip((-way-.6)/.4, 0, 1))}, marks=dict(last=pts[-1][0], sway=a))
    if name == "talk":
        import arm_scenes
        move, _ = arm_scenes.planned(robot, talk or "point")
        t, a = move.time, sign*host.sway_for_share(robot, table, s["share"])
        last = move.marks["last"]
        move.name, move.sway = name, smooth([(.2, 0), (1.3, a), (last-1.1, a), (last, 0)], t)
        move.marks["sway"] = a
        return move
    # On one foot. The other one goes up, and for a step also ahead, while the weight stands over this one.
    p = PACE
    other = "left" if side == "right" else "right"
    forward = s.get("forward_mm", 0.)
    b = p["wait_s"]+p["over_s"]
    up, down = (b+p["steady_s"], b+p["steady_s"]+p["lift_s"]), None
    hold = s.get("hold_s", p["swing_s"])
    down = up[1]+hold, up[1]+hold+p["lower_s"]
    back = down[1]+p["land_s"], down[1]+p["land_s"]+p["over_s"]
    t = trials.grid(back[1]+2.)
    high = p["lift_mm"]
    lifted = {side: (0., 0.), other: (0., high)}
    a = over_foot(robot, table, side, p["inside_mm"], lifted)
    rise = smooth([(up[0], 0), (up[1], high), (down[0], high), (down[1], -p["press_mm"]), (back[0], -p["press_mm"]), (back[1], 0)], t)
    swing = forward*smooth([(up[0]+.5*p["lift_s"], 0), (down[0]+.5*p["lower_s"], 1)], t)
    # Halfway back the body also goes ahead by half the step, so that it ends between the feet.
    home = forward/2*smooth([(back[0], 0), (back[1], 1)], t)
    feet = {other: (swing-home, rise), side: (-home, 0*t)}
    sway = a*smooth([(p["wait_s"], 0), (b, 1), (back[0], 1), (back[1], 0)], t)
    return host.Motion(name, t, rest=rest, sway=sway, depth=p["dip_mm"]*smooth([(p["wait_s"], 0), (b, 1), (back[0], 1), (back[1], 0)], t), feet=feet,
                       marks=dict(last=back[1], sway=a, stands=side, lifts=other, alone=(up[0], down[1]), up=up, down=down, forward=forward))


def measured(rec, move, robot, table, exp, name):
    """What a task is scored on, all of it from what the simulated body really did."""
    out = dict(complete=0. if score.complete(rec) else None)
    if out["complete"] is None:
        return out
    base = {"squat": "stand", "bow": "stand", "far_shift": "shift", "talk": "stand"}.get(name, "stand")
    out.update({k: v for k, v in score.measure(rec, move, base, robot, table, exp, False).items() if k not in ("share_reached",) or name == "far_shift"})
    t, load, whole = rec["time"], rec["load"].astype(float), rec["weight"]
    dt = t[1]-t[0]
    if name in ("squat",):
        drop = rec["torso"][:, 2].astype(float)
        drop = drop[(t > .3) & (t <= .5)].mean()-drop
        out["depth_reached"] = score.held(drop, dt, .3)/move.marks["depth"]
        out["depth_home_mm"] = float(abs(drop[t >= t[-1]-.3].mean()))
    share = load/np.maximum(load.sum(1, keepdims=True), 1e-9)
    if name == "talk":
        out["share_reached"] = score.held(share[:, 0 if move.marks["sway"] > 0 else 1], dt)
    if name == "bow":                                           # how far the body leaned forward, against the vertical
        up, down = rec["up"].astype(float), rec["down"]
        out["bow_reached_deg"] = float(np.degrees(np.arcsin(np.clip(score.held(up[:, 1]-down[1], dt), -1, 1))))
        ask = np.interp(t, move.time, move.pitch)
        fore, side = np.degrees(np.arcsin(np.clip(up[:, 1]-down[1], -1, 1))), np.degrees(np.arcsin(np.clip(up[:, 0]-down[0], -1, 1)))
        out["tilt_error_deg"] = float(np.hypot(fore-ask, side).max())
    if name in ("balance", "step"):
        k, m = move.marks, {"right": 0, "left": 1}
        lift, stand = m[k["lifts"]], m[k["stands"]]
        feet = rec["feet"].astype(float)
        off = load[:, lift] < .01*whole                         # the floor carries nothing of it
        on = load > .05*whole
        # The longest stretch in which one foot alone carried Kibi.
        runs, n = [], 0
        for v in np.r_[off & (load[:, stand] > .5*whole), False]:
            if v:
                n += 1
            else:
                runs.append(n)
                n = 0
        out["alone_s"] = float(max(runs)*dt)
        floor = np.median(feet[(t > .3) & (t < k["alone"][0]), lift, 2])
        out["clear_mm"] = float((feet[off, lift, 2]-floor).max()) if off.any() else 0.
        slip = 0.
        for i in (0, 1):                                        # a foot may only move while it is in the air
            carried = np.flatnonzero(on[:, i])
            for part in np.split(carried, np.flatnonzero(np.diff(carried) > 1)+1) if len(carried) else []:
                if len(part) > .1/dt:
                    slip = max(slip, float(np.linalg.norm(feet[part, i, :2]-feet[part[0], i, :2], axis=1).max()))
        out["slip_mm"] = slip
        last = t >= t[-1]-.3
        first = (t > .3) & (t <= .5)
        moved = feet[last, lift, 1].mean()-feet[first, lift, 1].mean()
        out["forward_mm"] = float(moved)
        if name == "step":
            out["forward_reached"] = float(moved/k["forward"])
        r = rec["qpos"][:, 3:7].astype(float)
        yaw = np.degrees(np.unwrap(np.arctan2(2*(r[:, 0]*r[:, 3]+r[:, 1]*r[:, 2]), 1-2*(r[:, 2]**2+r[:, 3]**2))))
        out["turned_deg"] = float(yaw[last].mean()-yaw[first].mean())
        cop = rec["cop"].astype(float)[off, stand]              # how much of the sole was left between the weight and its edge
        if len(cop):
            d = robot.dims["foot"]
            out["edge_mm"] = edge(cop, feet[off, stand], d, stand, rec, off)
    return out


def edge(cop, foot, d, side, rec, when):
    """The least distance in mm from the middle of the pressure to the outline of the sole, while one foot carried Kibi. Seen along the axes of the world, as the feet do not turn."""
    s = 1 if side == 0 else -1
    (x0, x1), (y0, y1) = d["x"], d["y"]
    x, y = s*(cop[:, 0]-foot[:, 0]), cop[:, 1]-foot[:, 1]
    half, long = (x1-x0)/2, (y1-y0)/2                           # the marks of the feet are in the middle of the soles
    keep = np.isfinite(x) & np.isfinite(y)
    return float(np.minimum(half-np.abs(x[keep]), long-np.abs(y[keep])).min()) if keep.any() else None


LEAST = ("share_reached", "depth_reached", "clear_mm", "alone_s", "forward_reached")
SHARED = ("fall_tilt_deg", "stray_contact", "slip_mm", "supply_a", "rated_torque", "saturated_share")


def graded(found, name, exp, supply_a):
    """Verdict per gate: those of the task itself, and what design/trials.json asks of everything."""
    general = {k: exp["gates"][k]["value"] for k in SHARED if isinstance(exp["gates"].get(k), dict)}
    general.update(supply_a=supply_a, rated_torque=1.)
    out = dict(complete="pass" if found.get("complete") == 0. else "missing")
    for k, limit in {**general, **MOVES[name]["gates"]}.items():
        out[k] = score.verdict(found.get(k), limit, k in LEAST)
    return out


def play(job):
    """job: build, task, and any of side, case, control, seed, step, contact, keep, tilt."""
    robot, table = bench.ready(job["build"])
    row = dict(body=job.get("body"), task=job["task"], side=job.get("side", "right"), label=job.get("label", "nominal"))
    try:
        move = motion(robot, table, job["task"], job.get("side", "right"))
        row["asked"] = Legs(robot).admit(move, None)            # without weights, so it looks at angles and speed only. With them it would refuse the old legs every move on one foot, and the
                                                                # study wants to see what these do then
    except (Refused, trials.OutOfReach) as why:
        return dict(row, status="refused", why=str(why), states={}, metrics={})
    rec = trials.run(robot, table, move, job.get("case"), job.get("control"), None, job.get("tilt", (0., 0.)), 0., job.get("seed", 0), job.get("step", pl.STEP), job.get("contact", 1.))
    found = measured(rec, move, robot, table, robot.exp, job["task"])
    states = graded(found, job["task"], robot.exp, bench.regulator_a(robot))
    row.update(status=score.overall(states), states=states, metrics=bench.judge.plain(found))
    if job.get("keep"):
        row["record"], row["move"] = rec, move
    return row


def drawn():
    """The held-out conditions: one value from every slice of every range, put together by chance with the seed that was written down."""
    d = HELD["draw"]
    rng, n = np.random.default_rng(d["seed"]), d["count"]
    cols = {k: lo+(hi-lo)*(rng.permutation(n)+rng.random(n))/n for k, (lo, hi) in d["over"].items()}
    out = []
    for i in range(n):
        c = {k: float(v[i]) for k, v in cols.items()}
        c["com_shift_mm"] = [c.pop("com_x_mm"), c.pop("com_y_mm")]
        out.append(c)
    return out


def say(row):
    if row["status"] == "refused":
        return f"{row['task']:10} {row['side']:5} {row['label']:9} refused   {row['why']}"
    m, bad = row["metrics"], [k for k, v in row["states"].items() if v != "pass"]
    tell = [f"{k.rsplit('_', 1)[0].replace('_', ' ')} {m[k]:.2f}" for k in ("share_reached", "depth_reached", "bow_reached_deg", "alone_s", "clear_mm", "forward_mm", "slip_mm", "edge_mm", "tilt_error_deg", "rated_torque", "turned_deg") if m.get(k) is not None]
    return f"{row['task']:10} {row['side']:5} {row['label']:9} {row['status']:7} {', '.join(tell)}"+(f"   NOT MET: {', '.join(bad)}" if bad else "")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bodies", nargs="*", default=["poised"])
    p.add_argument("--only", nargs="+", choices=TASKS, default=TASKS)
    p.add_argument("--worn", action="store_true")
    p.add_argument("--case", type=json.loads)
    p.add_argument("--control", type=json.loads)
    p.add_argument("--out", type=Path)
    a = p.parse_args(argv)
    jobs = [dict(build=dict(config=[b]), body=b, task=k, side=s, case=a.case or (WORN if a.worn else None), control=a.control, label="worn" if a.worn else "own case" if a.case else "nominal")
            for b in a.bodies for k in a.only for s in SIDES if s == "right" or k not in ("squat", "bow")]
    with bench.pool() as crew:
        rows = list(crew.map(play, jobs))
    for b in a.bodies:
        print(b)
        for r in rows:
            if r["body"] == b:
                print("  "+say(r))
    if a.out:
        a.out.write_text(json.dumps(rows, indent=1, default=float), encoding="utf-8")
    return 0


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main())

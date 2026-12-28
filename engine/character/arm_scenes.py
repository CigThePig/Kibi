"""Plays the scenes of design/arms/scenes.json on a whole simulated Kibi and scores where joints and palms really were.

    python engine/character/arm_scenes.py articulate                    every scene, on both feet
    python engine/character/arm_scenes.py articulate legs=stand         the bust
    python engine/character/arm_scenes.py expressive                    the fork arm. Where a scene needs a wrist it says so, and plays the rest of it to compare
    python engine/character/arm_scenes.py articulate --held-out         the gesture that nothing was tuned on

Every angle goes through the command layer (arm_command.py) and from there to the motors of the walking trials, with their play, friction, delay and
supply. Nothing is put where it should be. The fingers do not move here, they are weighed with the hand: hand_bench.py and arm_bench.py show them.
The gates are those of design/arms/requirements.json and were written before any of this was drawn.
"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

import body                     # noqa: E402  puts the other folders on the path
import bench
import clear
import host
from upper import mv
import robot as rb
import score
import trials
from arm_command import DESIGN, JOINTS, SCENES, Arms, Unsupported, tracks

RULES = json.loads((DESIGN/"requirements.json").read_text(encoding="utf-8"))
GATES, HELD_OUT = {k: v for k, v in RULES["scenes"]["gates"].items()}, RULES["scenes"]["held_out"]
CLOSE = {"turn": 3.}                                            # deg around the goal that count as arrived. 1.5 for every other joint, as in the trials


def beckon():
    """The held-out gesture, in the form of the other scenes. It comes straight from requirements.json."""
    h = HELD_OUT
    (low, high), (up, down), beats = h["elbow"], h["wrist"], []
    t = 1.8
    for _ in range(h["beats"]):
        beats += [[t, low], [t+.45, high], [t+.9, low]]
        t += 1.1
    turns = [[a, up if b == low else down] for a, b in beats]
    return dict(says=h["says"], end_s=round(t+2.2, 2), who=["right"], hand=[[1.4, "open"], [1.8, "to", 1.], [2.25, "to", .2], [2.7, "to", 1.], [3.35, "to", .2], [3.8, "to", 1.], [4.4, "relax"]],
                arm=dict(front=[[.4, 0], [1.5, h["front"]], [t+.1, h["front"]], [t+1.2, 0]], side=[[.4, "hang"], [1.5, h["side"]], [t+.1, h["side"]], [t+1.2, "hang"]],
                         elbow=[[.4, 10], [1.5, low], *beats, [t+.1, low], [t+1.2, 10]], turn=[[.4, 0], [1.5, up], *turns, [t+.1, up], [t+1.2, 0]]))


def scene(name):
    return beckon() if name == "beckon" else SCENES["scenes"][name]


def planned(robot, name):
    """The motion of a scene for this body, and what its arm cannot do of it."""
    s, c, lacks = scene(name), robot.dims["config"], None
    if s.get("trial"):
        return trials.motion(robot, None, s["trial"], exp=robot.exp), None
    arms, t = Arms.of(robot), trials.grid(s["end_s"])
    rest = rb.rest_upper(robot)
    upper = {k: np.full(len(t), float(rest[k])) for k in robot.channels}
    if "yaw" in s:
        upper["yaw"] = mv.minimum_jerk(s["yaw"], t)[0]
    if name == "beckon":
        SCENES["scenes"].setdefault("beckon", s)                # so that tracks() finds it
    for side in s["who"]:
        arm = arms[side]
        arm.wake({j: rest[f"{side}_{j}"] for j in arm.joints if j != "turn"})
        try:
            way = tracks(name, arm, miss=180.)                  # how far beside its target an arm points is what the scene scores
        except Unsupported as why:
            lacks = str(why)
            way = {j: [[a, min(max(arm.hang if v == "hang" else float(v), arm.limits[j][0]), arm.limits[j][1])] for a, v in p] for j, p in s["arm"].items() if j in arm.joints}
        arm.follow(way)
        for j in arm.joints:
            upper[f"{side}_{j}"] = np.array([arm.deg(j, a) for a in t])
    upper = np.stack([upper[k] for k in robot.channels], 1)
    last = max(p[-1][0] for p in way.values())
    move = mv.Move(name, t, upper, np.gradient(upper, host.MS, axis=0), {}, [(0, 0)])
    return host.Motion(name, t, upper=upper, move=move, marks=dict(last=last)), lacks


def hand_frames(robot, q, names, side):
    """Middle of the palm, where the palm faces and where the fingers point, seen from the torso: one row for each pose."""
    f = clear.frames(robot, {**{j.name: np.zeros(len(q)) for j in robot.joints if not j.fixed}, **{n: np.radians(q[:, i]) for i, n in enumerate(names)}})
    link, tip = robot.palm(side)
    r, p = f[link]
    s = 1 if side == "right" else -1
    return r@np.array(tip, float)+p, r@np.array([-s, 0., 0.]), r@np.array([0., 0., -1.])


def angle(a, b):
    b = np.asarray(b, float)
    return np.degrees(np.arccos(np.clip((a*(b/np.linalg.norm(b, axis=-1, keepdims=True))).sum(-1), -1, 1)))


def measured(robot, name, move, rec):
    """What a scene is scored on, from achieved angles."""
    s, out = scene(name), {}
    t, q = rec["time"], rec["q"].astype(float)
    want = np.stack([np.interp(t, move.time, move.upper[:, i]) for i in range(len(robot.channels))], 1)
    at = {c: rec["names"].index(c) for c in robot.channels}
    off = {c: q[:, at[c]]-want[:, i] for i, c in enumerate(robot.channels)}
    arm = {c: v for c, v in off.items() if c != "yaw"}
    rms = {c: float(np.sqrt((v**2).mean())) for c, v in arm.items()}
    wrist = [c for c in rms if c.endswith("_turn")]
    out["joint_rms_deg"] = max(v for c, v in rms.items() if c not in wrist)
    if wrist and any(np.ptp(want[:, robot.channels.index(c)]) > 1 for c in wrist):
        out["wrist_rms_deg"] = max(rms[c] for c in wrist)
    end, late = move.marks.get("last", 0.), 0.
    for c, v in arm.items():
        gone = np.flatnonzero((abs(v) > CLOSE.get(c.split("_", 1)[-1], 1.5)) & (t >= end))
        if len(gone):
            late = max(late, math.inf if t[gone[-1]] > t[-1]-.1 else float(t[gone[-1]]-end))
    out["settle_s"] = late
    gaps = clear.arms(robot, rec)
    out["head_gap_mm"], out["body_gap_mm"] = gaps["head"]["lower"], gaps["body"]["lower"]
    out["closest"] = {k: " and ".join(v["pair"]) if not isinstance(v["pair"], str) else v["pair"] for k, v in gaps.items()}
    out["touched"] = sorted(rec["strays"])
    out["lean_deg"] = float(np.degrees(np.arccos(np.clip(rec["up"].astype(float)@rec["down"], -1, 1))).max())
    out["supply_a"] = float(rec["peak_amps_50ms"])
    w = int(np.argmax(rec["rms_torque"]/rec["rated"]))
    out["rated_torque"], out["rated_joint"] = float((rec["rms_torque"]/rec["rated"])[w]), rec["names"][w]
    names, held = rec["names"], s.get("held", {})
    reach = [hand_frames(robot, v, names if v is q else robot.channels, side) for side in s["who"] for v in (q, want)]
    out["palm_off_mm"] = max(float(np.linalg.norm(a[0]-b[0], axis=1).max()) for a, b in zip(reach[::2], reach[1::2]))
    if held.get("palm"):
        a, b = held["from_to"][0]
        k = math.radians(held.get("person_deg", 0))
        to = (0, 0, 1) if held["palm"] == "up" else (-math.sin(k), math.cos(k), 0)
        out["palm_turn_deg"] = float(angle(reach[0][1][(t >= a) & (t <= b)], to).max())
    if held.get("still"):
        a, b = held["still"]
        part = [q[(t >= a) & (t <= b), at[c]] for c in arm if c.startswith(s["who"][0]) and not c.endswith("_turn")]
        out["other_joint_deg"] = max(float(np.abs(v-v[0]).max()) for v in part)
    if held.get("aim"):
        shoulder = np.array(robot.joint("right_front").at, float)
        most = 0.
        for (_, there, leave), target in zip(s["at_s"], s["targets_mm"]):
            on = (t >= there+.2) & (t <= leave)
            most = max(most, float(angle(reach[0][2][on], shoulder+np.array(target, float)-reach[0][0][on]).max()))
        out["aim_deg"] = most
    if name == "rest":
        out["hang_deg"] = float(max(q[-1, at[f"{side}_side"]] for side in s["who"]))
    return out


LIMITS = dict(hang_deg=RULES["gates"]["hang_deg"]["max"], aim_deg=RULES["scenes"]["point"]["aim_deg"], joint_rms_deg=GATES["joint_rms_deg"], wrist_rms_deg=GATES["wrist_rms_deg"], palm_off_mm=GATES["palm_off_mm"], settle_s=GATES["settle_s"],
              head_gap_mm=GATES["head_gap_mm"], body_gap_mm=GATES["body_gap_mm"], other_joint_deg=GATES["other_joint_deg"])


def judged(name, m, legs, lacks=None):
    """{measure: ok} of what requirements.json scores in this scene, and of the gates that every trial has."""
    rules = HELD_OUT if name == "beckon" else RULES["scenes"][name]
    out = {}
    for k in rules["score"]:
        if k in ("kept", "released", "placed_mm", "slip_mm"):   # of the loose rod: arm_bench.py
            continue
        limit = rules["palm"]["off_deg"] if k == "palm_turn_deg" else LIMITS[k]
        v = m.get(k)
        out[k] = None if v is None else v >= limit if k.endswith("gap_mm") else v <= limit
    out.update(nothing_touched=not m["touched"], rated_torque=m["rated_torque"] <= 1., **(dict(stands=m["lean_deg"] < 5.) if legs else {}))
    if lacks:
        out["can"] = False
    return {k: v if v is None else bool(v) for k, v in out.items()}


def play(config, name, case=None, keep=False):
    """One scene on one body. keep=True also returns the record."""
    robot, table = bench.ready(dict(config=list(config)))
    move, lacks = planned(robot, name)
    case = dict(case or {}, **({"cup_g": robot.exp["trials"]["offer"]["cup_g"]} if scene(name).get("trial") == "offer" else {}))
    rec = trials.run(robot, table, move, case)
    if not score.complete(rec):
        raise ValueError(f"The scene {name} broke off, so it says nothing")
    m = measured(robot, name, move, rec)
    gates = judged(name, m, robot.legs != "stand", lacks)
    row = dict(scene=name, config=list(config), ok=all(v is not False and v is not None for v in gates.values()), gates=gates, numbers={k: round(v, 3) if isinstance(v, float) else v for k, v in m.items()}, **({"lacks": lacks} if lacks else {}))
    return (row, rec, move) if keep else row


def names(held_out=False):
    return ["beckon"] if held_out else list(SCENES["scenes"])


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("config", nargs="+")
    p.add_argument("--only")
    p.add_argument("--held-out", action="store_true")
    a = p.parse_args(argv)
    todo = [a.only] if a.only else names(a.held_out)
    with bench.pool() as crew:
        rows = list(crew.map(play, [a.config]*len(todo), todo))
    for r in rows:
        print(f"{r['scene']:8} {'pass' if r['ok'] else 'FAIL: '+', '.join(k for k, v in r['gates'].items() if not v)}")
        print("        ", {k: v for k, v in r["numbers"].items() if k != "closest"})
        if "lacks" in r:
            print("        ", r["lacks"])
    raise SystemExit(0 if all(r["ok"] for r in rows) else 1)


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

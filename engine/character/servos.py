"""A test bench for every servo of a body: the torso is clamped, the legs hang free, and one joint at a time does the same four tests.

    python engine/character/servos.py character                        all joints
    python engine/character/servos.py character servos.elbow=SC09      the same with another servo at the elbow
    python engine/character/servos.py character --load 40 --joint elbow

    sweep    slowly from stop to stop and back. Shows how hard the servo works against the weight of the limb and against its own friction
    step     10 deg at once, or less if the joint turns less. Shows how quick and how well damped the answer is
    dash     from stop to stop as fast as it goes. Shows the top speed and the current
    hold     the heaviest pose of the sweep, held for 3 s. Must stay below the rated torque

The motor model is the one of the walking trials: voltage, current, friction, gear play and encoder steps from the data sheets. Nothing here was measured on a real servo.
Loads while standing on the legs are larger than on this bench. They come from the trials: engine/workbench.py.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
from multiprocessing import get_context
import os
from pathlib import Path
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
for folder in ("whole-body", "sizing"):
    if str(HERE.parent/folder) not in sys.path:
        sys.path.append(str(HERE.parent/folder))
import mass                     # noqa: E402
import plant as pl              # noqa: E402
import robot as rb              # noqa: E402
import rods                     # noqa: E402

SLOW = 40.                      # deg/s in the sweep
KEEP_OFF = 1.                   # deg between a test and the stop of the joint
STEP_DEG = 10.
EVERY = 20                      # physics steps between two saved samples, so 10 ms
SHARE = dict(good=.6, limit=1.)         # of the rated torque
FOLLOW = 5.                     # deg that a joint may lag in the slow sweep. 5 is also where a stance starts to look wrong
SETTLED = 1.5                   # deg around the target that count as arrived, as in the trials
PLAIN = {"front": "swings forward and back", "side": "lifts out to the side", "elbow": "bends the forearm", "turn": "turns the hand", "yaw": "turns the head", "hip_roll": "swings the leg sideways", "hip_pitch": "swings the leg forward and back",
         "knee": "bends the knee", "ankle_pitch": "tips the foot forward and back", "ankle_roll": "tips the foot sideways"}


def clamped(robot, table, case):
    """The free model with the torso held where it starts and no floor under it."""
    text = pl.xml(robot, table, case)
    a, b = text.index("<contact>"), text.index("</contact>")
    text = text[:a]+text[b+len("</contact>"):]
    weld = '<weld body1="torso" solref="0.002 1" solimp="0.99 0.999 0.0001"/>'
    if "<equality>" in text:
        return text.replace("<equality>", "<equality>"+weld, 1)
    return text.replace("<actuator>", f"<equality>{weld}</equality><actuator>", 1)


def twins(robot, joint):
    """The joints that move together in a test. Both hips swing sideways at once, or one leg would hit the other."""
    return [j.name for j in robot.driven if joint.endswith("hip_roll") and j.name.endswith("hip_roll")] or [joint]


def bases(robot, joint):
    """The pose of all other joints. Arms and legs hang as at rest, with the elbow straight while a shoulder is tested, which is the heavier way."""
    out = rb.rest_upper(robot)
    for side in ("right", "left"):
        if joint in (f"{side}_front", f"{side}_side"):
            out[f"{side}_elbow"] = 0.
    return out


class Bench:
    """One body on the bench. path(t) gives the wanted angle of the tested joint in deg."""

    def __init__(self, robot, table, case=None):
        self.robot, self.case = robot, dict(case or {})
        self.plant = pl.Plant(robot, table, self.case, text=clamped(robot, table, self.case))
        self.delay = max(1, round(self.plant.case["delay_ms"]/1e3/self.plant.step_s))

    def run(self, joint, start, path, seconds):
        """Returns time, asked and reached angle in deg, torque in mN.m, current in A and speed in deg/s, every 10 ms."""
        p, robot = self.plant, self.robot
        move = [p.names.index(n) for n in twins(robot, joint)]
        base = {**rb.rest(robot), **bases(robot, joint), **{n: start for n in twins(robot, joint)}}
        full = rb.complete(robot, base)
        p.place(full)
        p.d.qpos[:3] = 0, 0, .145                               # back to where the clamp holds it
        p.d.qvel[:] = 0
        p.volts = p.supply
        target = np.radians([full[n] for n in p.names])
        k, rows = p.names.index(joint), []
        n = round(seconds/p.step_s)
        waiting = [target.copy()]*self.delay
        torque = amps = 0.
        for i in range(-round(.4/p.step_s), n):                 # it hangs still for 0.4 s first
            t = i*p.step_s
            want = target.copy()
            want[move] = math.radians(path(max(t, 0.)))
            waiting.append(want)
            told = waiting.pop(0)
            _, duty, out, current, w = p.advance(p.train.turn(told) if p.train else told)       # the angle of the servo behind a rod is not that of the joint
            torque, amps = torque+out[k], max(amps, current)
            if i >= 0 and i % EVERY == EVERY-1:
                rows.append((t, math.degrees(want[k]), math.degrees(p.d.qpos[p.lq[k]]), torque/EVERY*1e3, amps, math.degrees(p.d.qvel[p.rv[k]])))
            if i % EVERY == EVERY-1:
                torque = amps = 0.
        rows = np.array(rows)
        if not np.isfinite(rows).all() or abs(p.d.time-(n+round(.4/p.step_s))*p.step_s) > p.step_s/2:          # MuJoCo starts over when it blows up
            raise ValueError(f"The test of {joint} broke off, so it says nothing")
        return rows


def judged(value, good, limit):
    return "good" if value <= good else "close" if value <= limit else "too much"


def test(robot, table, joint, case=None):
    """All four tests of one joint, with the numbers that matter and the traces to draw."""
    b = Bench(robot, table, case)
    j = robot.joint(joint)
    s = b.plant.servos[b.plant.names.index(joint)]
    rated, stall = s["rated"]*1e3, s["stall"]*1e3
    off = min(KEEP_OFF, (j.limits[1]-j.limits[0])/6)
    lo, hi = j.limits[0]+off, j.limits[1]-off
    turn = min(STEP_DEG, hi-lo)                                 # a joint that hardly turns gets a smaller step
    tells = turn > 2*SETTLED                                    # or none at all, if it has arrived before it has left
    rest = rb.complete(robot, rb.rest(robot))[joint]
    middle = min(max(rest, lo+STEP_DEG+2), hi-turn-min(2., (hi-lo-turn)/2))
    long = max((hi-lo)/SLOW, .5)
    slow = (hi-lo)/long
    sweep = b.run(joint, lo, lambda t: lo+slow*t if t < long else hi if t < long+.5 else max(lo, hi-slow*(t-long-.5)), 2*long+.8)
    step = b.run(joint, middle, lambda t: middle+turn if t >= .1 else middle, 1.1)
    dash = b.run(joint, lo, lambda t: hi if t >= .1 else lo, .1+long*.6+.6)
    # The heaviest pose is where the servo works hardest without moving: the middle of the way up and down cancels friction.
    n = round(long/(EVERY*b.plant.step_s))
    going, back = sweep[:n], sweep[-n-30:][::-1]
    load = np.interp(going[:, 2], *(back[np.argsort(back[:, 2])][:, c] for c in (2, 3)))/2+going[:, 3]/2
    heavy = float(np.clip(going[int(np.argmax(np.abs(load[5:-5])))+5, 1], lo, hi))
    hold = b.run(joint, heavy, lambda t: heavy, 3.)
    out = dict(joint=joint, servo=j.servo, does=next(v for k, v in PLAIN.items() if joint.endswith(k)), rated_mNm=round(rated, 1), stall_mNm=round(stall, 1), **({"leverage": [round(leverage(robot, joint, v), 2) for v in (lo, rest, hi)]} if (robot.dims.get("rods") or {}).get(joint) else {}), limits=list(j.limits), rest=round(rest, 1))
    late = np.abs(sweep[:, 1]-sweep[:, 2])
    out["sweep"] = dict(deg_s=round(slow, 1), rms_mNm=rms(sweep), peak_mNm=peak(sweep), lag_deg=round(float(late.max()), 2), share=round(rms(sweep)/rated, 3), ok=bool(rms(sweep) < rated and late.max() < FOLLOW))
    gone = step[:, 2]-step[0, 2]
    inside = np.abs(step[:, 2]-(middle+turn)) < SETTLED
    first = next((float(t) for t, g in zip(step[:, 0], gone) if g > .9*turn), None)
    settled = None if not inside[-1] else float(step[np.flatnonzero(~inside)[-1]+1, 0]) if (~inside).any() else 0.
    out["step"] = dict(deg=round(turn, 1), rise_ms=None if first is None else round(1e3*(first-.1)), overshoot_deg=round(max(0., float(gone.max())-turn), 2), settle_ms=None if settled is None else round(1e3*(settled-.1)),
                       left_over_deg=round(float(abs(step[-20:, 2].mean()-middle-turn)), 2), ok=bool(settled is not None and settled-.1 < .4))
    there = next((float(t) for t, a in zip(dash[:, 0], dash[:, 2]) if abs(a-hi) < SETTLED), None)
    out["dash"] = dict(from_to=[lo, hi], seconds=None if there is None else round(there-.1, 2), top_deg_s=round(float(np.abs(dash[:, 5]).max())), amps=round(float(dash[:, 4].max()), 2), ok=there is not None)
    if not tells:
        out["step"].update(rise_ms=None, settle_ms=None, ok=None)
        out["dash"].update(seconds=None, ok=None)
    held = float(np.abs(hold[100:, 3]).mean())
    out["hold"] = dict(at_deg=round(heavy, 1), torque_mNm=round(held, 1), share=round(held/rated, 3), sag_deg=round(float(np.abs(hold[100:, 2]-heavy).max()), 2), ok=held < rated)
    out["spare"] = spare(robot, table, joint, heavy, *(v*leverage(robot, joint, heavy) for v in (held, rated)))
    out["verdict"] = "too much" if any(out[k]["ok"] is False for k in ("sweep", "step", "dash", "hold")) else judged(held/rated, SHARE["good"], SHARE["limit"])
    out["traces"] = {k: np.round(v[:, 1:5], 2)[::2].T.tolist() for k, v in (("sweep", sweep), ("step", step), ("dash", dash), ("hold", hold))}      # asked, reached, torque, current every 20 ms
    return out


def rms(rows):
    return round(float(np.sqrt((rows[:, 3]**2).mean())), 1)


def peak(rows):
    return round(float(np.abs(rows[:, 3]).max()), 1)


def spare(robot, table, joint, angle, held, rated):
    """How many grams more the far end of the limb could carry in the heaviest pose before the rated torque is reached. None where a gram adds nothing."""
    pose = rb.complete(robot, {**rb.rest(robot), **bases(robot, joint), **{n: angle for n in twins(robot, joint)}})
    f = rb.frames(robot, pose)
    j = robot.joint(joint)
    r, p = f[j.child]
    side = joint.split("_")[0]
    if joint == "yaw" or joint.endswith("ankle_roll"):
        return None
    end, at_ = (f"{side}_foot", (0., 0., robot.dims["sole_z"])) if f"{side}_foot" in robot.below(joint) else robot.palm(side if side in ("right", "left") else "right")
    q, o = f[end]
    lever = o+q@np.array(at_, float)-p
    axis = r@np.array(j.axis, float)
    arm = abs(float(np.cross(lever, (0, 0, -1.))@axis))
    return dict(grams=max(0, round((rated-held)/(pl.G*arm)*1e3)), lever_mm=round(arm, 1), at="foot" if end.endswith("foot") else "hand") if arm > 5 else None


def leverage(robot, joint, angle):
    """How many times the torque of a servo arrives at its joint."""
    row = (robot.dims.get("rods") or {}).get(joint)
    return abs(float(rods.Rod(row)([math.radians(angle)])[1][0])) if row else 1.


def job(task):
    config, joint, case = task
    r = rb.build(config=config)
    return test(r, mass.table(r), joint, case)


def alike(robot, table, joint):
    """Does a left joint carry the mirror image of what the right one carries? Parts can be added to one side only."""
    flip = np.diag([-1., 1, 1])
    for link in robot.below(joint):
        a, b = (table["links"][k] for k in (link, link.replace("left_", "right_", 1)))
        if abs(a["mass_g"]-b["mass_g"]) > 1e-6 or not np.allclose(a["centre_mm"], flip@b["centre_mm"], atol=1e-6) or not np.allclose(a["inertia_kgm2"], flip@b["inertia_kgm2"]@flip, rtol=1e-6, atol=1e-12):
            return False
    return True


def distinct(robot, table):
    """The joints worth a test: one of each pair, and both where left and right carry different things."""
    return [j.name for j in robot.driven if not j.name.startswith("left_") or not alike(robot, table, j.name)]


def named(config, joints):
    """The joints that somebody means with words such as elbow, knee or left_elbow."""
    robot = rb.build(config=config)
    different = distinct(robot, mass.table(robot))
    names = [j.name for j in robot.driven]
    return [n for j in joints for n in ([j] if j in names else [n for n in different if n.split("_", 1)[-1] == j] or [j])]


def everything(config, joints=None, case=None):
    robot = rb.build(config=config)
    table = mass.table(robot)                                   # drawn and weighed before the processes start
    todo = joints or distinct(robot, table)
    wrong = set(todo)-{j.name for j in robot.driven}
    if wrong:
        raise ValueError(f"No joint called {', '.join(sorted(wrong))}. There is {', '.join(j.name for j in robot.driven)}")
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1), mp_context=get_context("spawn")) as crew:
        rows = list(crew.map(job, [(config, j, case or {}) for j in todo]))
    return dict(schema="kibi-servo-bench-1", evidence="simulated from data sheets, nothing was measured", name=robot.dims["config"]["name"], mass_g=round(table["total_g"], 1), case=case or {}, joints=rows)


def table_of(found):
    lines = ["| Joint | Servo | Sweep, of rated | Heaviest pose | Held there | Step of 10° | Stop to stop | Could carry | Verdict |", "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |"]
    both = any(r["joint"].startswith("left_") for r in found["joints"])
    for r in found["joints"]:
        s = r["spare"]
        lines.append(f"| {(r['joint'] if both else r['joint'].removeprefix('right_')).replace('_', ' ')} | {r['servo']} | {r['sweep']['share']:.0%} | {r['hold']['at_deg']:.0f}° | {r['hold']['torque_mNm']:.0f} of {r['rated_mNm']:.0f} mN·m | "
                     f"{'–' if r['step']['rise_ms'] is None else str(r['step']['rise_ms'])+' ms'+(f" for {r['step']['deg']:g}°" if r['step']['deg'] < STEP_DEG else '')} | {'–' if r['dash']['seconds'] is None else format(r['dash']['seconds'], '.2f')+' s'} | "
                     f"{'–' if s is None else str(s['grams'])+' g at the '+s['at']} | {r['verdict']} |")
    few = [r["joint"].replace("_", " ") for r in found["joints"] if r["step"]["ok"] is None]
    if few:
        lines += ["", f"Too little travel for a step or a run from stop to stop: {', '.join(few)}. The verdict comes from the slow sweep and the hold."]
    return "\n".join(lines)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("config", nargs="*", default=["character"], metavar="CONFIG")
    p.add_argument("--joint", action="append", help="only this joint, such as elbow or knee. Can be given more than once")
    p.add_argument("--load", type=float, default=0., help="grams in the right hand")
    p.add_argument("--volts", type=float, help="supply voltage, 6 by default")
    p.add_argument("--out", type=Path, help="also write servos.json here")
    a = p.parse_args(argv)
    config = a.config or ["character"]
    t = time.time()
    try:
        found = everything(config, named(config, a.joint) if a.joint else None, {**({"hand_load_g": a.load} if a.load else {}), **({"supply_v": a.volts} if a.volts else {})})
    except ValueError as e:
        p.error(str(e))
    print(table_of(found))
    print(f"\n{found['name']}, {found['mass_g']:.0f} g. {found['evidence'].capitalize()}. {time.time()-t:.0f} s")
    if a.out:
        a.out.mkdir(parents=True, exist_ok=True)
        (a.out/"servos.json").write_text(json.dumps(found), encoding="utf-8")
    return found


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

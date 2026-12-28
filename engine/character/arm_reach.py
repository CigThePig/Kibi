"""Where the right palm can be, and which way it can face there, for every arm by the same rules.

    python engine/character/arm_reach.py                compare with design/arms/bench.json
    python engine/character/arm_reach.py --write        keep the numbers there

Pure geometry: no motors, no weight. Every joint goes through its whole travel in small steps. A pose counts only if the shapes of the clearance check
(clear.py) keep the arm at least the gap of the scenes away from head, body, legs and the other arm, which hangs at rest. The space is cut into cubes, and
a cube is reached if the palm gets into it. For each cube we ask which way the palm can face there.

It also turns each joint of the new arm on past its limits until two real parts meet, with everything else at rest. That says what guards the end of each
travel: a stop, the shells, or only the limit in the servo.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import dataclasses
import itertools
import json
import math
from multiprocessing import get_context
import os

import numpy as np

import body                     # noqa: E402  puts the other folders on the path
import clear
import fitting
import robot as rb
from arm_command import DESIGN
from arm_scenes import GATES, hand_frames
from hand_study import same

KEPT = DESIGN/"bench.json"
BODIES = ("character", "expressive", "articulate")
STEP, TURN = 7.5, 15.                                           # deg between two poses, for the three joints of the arm and for the wrist
CUBE = 20.                                                      # mm
CLOSE = 15.                                                     # deg around a direction that count as facing it
PAST = dict(front=(-150., 150.), side=(-20., 150.), elbow=(-30., 145.), turn=(-125., 125.))        # deg, how far each joint is turned on to look for its end
WAYS = dict(up=(0, 0, 1), down=(0, 0, -1), person=(0, 1, 0), middle=(-1, 0, 0))


def steps(low, high, by):
    return np.linspace(low, high, round((high-low)/by)+1)


def free(robot, frames, count):
    """Which poses keep the gaps of the scenes, by a floor for every gap first and the exact gap where that says too little."""
    parts = {name: (link, clear.shape(kind, half, at)) for link, name, kind, half, at in robot.shapes}
    ok = np.ones(count, bool)
    for a, b in robot.clear_of:
        if a not in parts or not parts[a][0].startswith("right") or not parts[a][0].endswith(clear.ARM+("_hand",)):
            continue
        gap = GATES["head_gap_mm" if b.split()[0] == "head" else "body_gap_mm"]
        (la, sa), (lb, sb) = parts[a], parts[b]
        at = np.flatnonzero(ok)
        middle = [frames[k][1][at]+frames[k][0][at]@s.centre for k, s in ((la, sa), (lb, sb))]
        at = at[np.linalg.norm(middle[0]-middle[1], axis=1)-sa.reach-sb.reach < gap]
        if not len(at):
            continue
        at = at[clear.g.floor(sa, sb, *(x[at] for x in frames[la]), *(x[at] for x in frames[lb])) < gap]
        for some in np.array_split(at, math.ceil(len(at)/clear.AT_ONCE)) if len(at) else []:
            ok[some] = clear.g.measure(sa, sb, *(x[some] for x in frames[la]), *(x[some] for x in frames[lb])) >= gap
    return ok


def sphere(n=200):
    """Directions spread evenly over a ball."""
    k = np.arange(n)+.5
    z, a = 1-2*k/n, math.pi*(1+5**.5)*k
    return np.column_stack([np.sqrt(1-z*z)*np.cos(a), np.sqrt(1-z*z)*np.sin(a), z])


def reach(name):
    robot = body.build([name])
    joints = [j for j in robot.joints if not j.fixed]
    mine = [j for j in ("right_front", "right_side", "right_elbow", "right_turn") if j in robot.channels]
    span = {j: robot.joint(j).limits for j in mine}
    grid = np.array(list(itertools.product(*(steps(*span[j], TURN if j.endswith("turn") else STEP) for j in mine))))
    q = {j.name: np.zeros(len(grid)) for j in joints}
    for n, v in rb.rest(robot).items():
        if n in q:
            q[n][:] = math.radians(v)
    for i, j in enumerate(mine):
        q[j] = np.radians(grid[:, i])
    for j in joints:                                            # shafts of servos that follow their joint
        if j.follows:
            q[j.name] = j.follows[1]*q[j.follows[0]]
    ok = free(robot, clear.frames(robot, q), len(grid))
    palm, faces, _ = hand_frames(robot, grid[ok], mine, "right")
    palm = palm-np.array(robot.joint("right_front").at, float)  # from the shoulder, so that a narrower chest does not count as reach
    cube, at = np.unique(np.floor(palm/CUBE).astype(int), axis=0, return_inverse=True)
    at = at.ravel()
    can = {k: np.zeros(len(cube), bool) for k in WAYS}
    for k, way in WAYS.items():
        can[k][at[faces@np.array(way, float) >= math.cos(math.radians(CLOSE))]] = True
    ball = sphere()
    seen = np.zeros((len(cube), len(ball)), bool)
    for some in np.array_split(np.arange(len(at)), max(1, len(at)//5000)):
        i, k = np.nonzero(faces[some]@ball.T >= math.cos(math.radians(CLOSE)))
        seen[at[some][i], k] = True
    front = (cube[:, 1]+.5)*CUBE > 30.                          # in front of the chest, where a person is
    share = lambda v: round(100*float(v.mean()), 1)
    return dict(config=name, poses=len(grid), free_share=share(ok), litres=round(len(cube)*(CUBE/1000)**3*1000, 2), front_litres=round(int(front.sum())*(CUBE/1000)**3*1000, 2),
                faces={k: share(v) for k, v in can.items()}, faces_in_front={k: share(v[front]) for k, v in can.items()}, all_four=share(np.all(list(can.values()), 0)), ways=share(seen), ways_in_front=share(seen[front]))


def end(joint):
    """How far one joint of the new arm turns before two parts meet, and which."""
    robot = body.build(["articulate"])
    name = f"right_{joint}"
    wide = dataclasses.replace(robot, joints=[dataclasses.replace(j, limits=PAST[joint]) if j.name == name else j for j in robot.joints])
    r = fitting.sweep(fitting.parts(robot), wide, name)
    return dict(joint=joint, asked=list(robot.joint(name).limits), free=list(r["free"]), meets=[sorted(v[0][1:3]) if v else None for v in r["stopped_by"]])


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--write", action="store_true")
    a = p.parse_args(argv)
    for b in BODIES:                                            # drawn once, not by three at the same time
        body.build([b])
    with ProcessPoolExecutor(min(3, os.cpu_count() or 1), mp_context=get_context("spawn")) as crew:
        rows = crew.map(reach, BODIES)
        ends = json.loads(json.dumps(list(crew.map(end, PAST))))
        rows = json.loads(json.dumps(list(rows)))
    for r in ends+rows:
        print(r)
    kept = json.loads(KEPT.read_text(encoding="utf-8")) if KEPT.exists() else {}
    if a.write:
        KEPT.write_text(json.dumps(dict(kept, reach=rows, ends=ends), indent=1)+"\n", encoding="utf-8")
    elif "reach" in kept:
        odd = same(kept["reach"], rows)+same(kept.get("ends"), ends)
        print("bench.json still fits." if not odd else "bench.json is out of date:\n"+"\n".join(odd[:20]))
        raise SystemExit(1 if odd else 0)


if __name__ == "__main__":
    main()

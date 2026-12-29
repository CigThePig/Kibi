"""Two sums on paper beside the simulations: how hard a push may be before feet that stay where they are cannot catch it, and how warm the servos get.

    python engine/character/leg_paper.py              the tables. Compares nothing and needs a few seconds
    python engine/character/leg_paper.py --write      into design/legs/bench.json and the README

A push. All the weight sits at one point on a stick without weight, and the floor can only push up between the edges of the shoes. After a push of J the point moves
with v = J/m, and a pendulum of that height comes to rest only if it can still get the pressure ahead of it: v times the root of height over gravity must be less than
the way to the edge. No controller can do better without a step or swinging arms. The simulated body must not come out much better than that, or something holds it up.

Warmth. The current goes with the torque, and the winding turns current squared times resistance into heat, all the time a joint is held. Case to air counts as
10 W per m2 and kelvin for all sides of the case, and the shells around it halve that. Both are guesses, so the last column is there to compare bodies, not to trust.
"""
import argparse
import json
import math
import sys

import numpy as np

import body                     # noqa: F401  puts the other folders on the path
import bench
import leg_tune
import mass
import robot as rb

BODIES = {"articulate": "Old legs", "poised": "New legs"}
WAYS = {"to the right": (1, 0), "forward": (0, 1), "back": (0, -1)}
AIR, SHELL = 10., .5                                        # W/(m2 K), and what the shells leave of it
SERVO = json.loads((body.ROOT/"design"/"parts.json").read_text(encoding="utf-8"))["servos"]["STS3032"]
POSES = {"rest": "Standing", "shifted": "80% on one foot", "single": "On one foot", "deep": "25 mm down"}


def pushed(name):
    """How far the weight is from the edge of the soles, and the hardest push that can still be caught there."""
    r, t = bench.ready(dict(config=[name]))
    pose = rb.rest(r)
    at, f, d = mass.centre(r, t, pose), rb.frames(r, rb.complete(r, pose)), r.dims["foot"]
    corners = np.array([f[f"{s}_foot"][0]@np.array([sg*x, y, r.dims["sole_z"]])+f[f"{s}_foot"][1] for s, sg in rb.SIDES for x in d["x"] for y in d["y"]])
    high = at[2]-corners[:, 2].min()
    root = math.sqrt(9.81/(high*1e-3))
    room = {w: float((corners[:, :2]@np.array(v)).max()-at[:2]@np.array(v)) for w, v in WAYS.items()}
    return dict(body=name, mass_g=round(t["total_g"], 1), high_mm=round(float(high), 1), falls_apart_s=round(1/root, 3), room_mm={k: round(v, 1) for k, v in room.items()},
                most_mNs={k: round(v*1e-3*root*t["total_g"]) for k, v in room.items()})


def warm(loads):
    """W and kelvin of the hardest worked leg servo, when a pose is held for good."""
    m, out = SERVO["motor"], {}
    ohm, (a, b, c) = m["volts"]/m["stall_a"], (v*1e-3 for v in SERVO["size_mm"])
    air = AIR*2*(a*b+b*c+a*c)
    for pose, joints in loads.items():
        amps = {k: abs(v["servo"])/SERVO["stall"]*m["stall_a"] for k, v in joints.items()}
        k = max(amps, key=amps.get)
        watt = amps[k]**2*ohm
        out[pose] = dict(joint=k.replace("right_", ""), amps=round(amps[k], 3), watt=round(watt, 2), warmer_k=round(watt/air), in_shell_k=round(watt/air/SHELL), all_watt=round(sum(v*v for v in amps.values())*ohm, 2))
    return out


def tables(kept):
    t = ["| | Weight sits up | From there to the edge: side, front, back | Falls apart by a factor e in | On paper no push may be more than | Simulated, still again within a second after |", "| --- | --: | --: | --: | --: | --: |"]
    for r in kept["pushes"]:
        t.append(f"| {BODIES[r['body']]} | {r['high_mm']:.0f} mm | {', '.join(f'{v:.0f}' for v in r['room_mm'].values())} mm | {r['falls_apart_s']:.2f} s | {', '.join(str(v) for v in r['most_mNs'].values())} mN·s | {r.get('simulated', '–')} |")
    h = ["| Held for good | Old legs: hottest | heat there | warmer by | New legs: hottest | heat there | warmer by |", "| --- | --- | --: | --: | --- | --: | --: |"]
    word = dict(hip_roll="hip, sideways", hip_pitch="hip, forward", knee="knee", ankle_pitch="ankle, forward", ankle_roll="ankle, sideways")
    for p, says in POSES.items():
        cells = [f"{word[v['joint']]} | {v['watt']:.2f} W | {v['in_shell_k']} K" for v in (kept["warm"][b][p] for b in BODIES)]
        h.append(f"| {says} | "+" | ".join(cells)+" |")
    return dict(paper="\n".join(t), warm="\n".join(h))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--write", action="store_true")
    a = p.parse_args(argv)
    book = {c["name"]: c for c in json.loads((leg_tune.KEPT.parent/"study.json").read_text(encoding="utf-8"))["candidates"]}
    kept = dict(pushes=[pushed(b) for b in BODIES], warm={b: warm({k: v for k, v in book[n]["loads"].items() if k in POSES}) for b, n in zip(BODIES, ("forks", "rods"))})
    ran = json.loads(leg_tune.KEPT.read_text(encoding="utf-8")).get("trials", {})
    for r in kept["pushes"]:
        if r["body"] in ran and "push" in ran[r["body"]]:
            v = ran[r["body"]]["push"]
            r["simulated"] = f"{v['0']}, {v['90']}, {v['270']} mN·s"
    shown = tables(kept)
    if a.write:
        from leg_study import put
        leg_tune.keep(paper=kept)
        put(shown)
    print("\n\n".join(shown.values()))


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

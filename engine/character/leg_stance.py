"""What do wider hips and bigger shoes bring, each for itself? The rod legs with one number changed at a time, played like every other body.

    python engine/character/leg_stance.py                 the table as it is kept in design/legs/bench.json
    python engine/character/leg_stance.py --write         18 required trials and 36 hard cases for each of the seven. About 20 minutes on four cores

Only the simulated body changes: the joints of the hips move apart, or the edges of the soles move. Weights stay as drawn, and nothing here is a drawing. The hips
of the drawn body stand 53 mm apart, because the battery is between them, and the shoes are 50 x 80 mm like those of the old legs.
"""
import argparse
import copy
from dataclasses import replace
import json
import sys

import body                     # noqa: F401, E402  puts the other folders on the path
import bench
import leg_tune

NAME = "poised"
WAYS = {"as drawn": {}, "hips 3 mm closer": dict(hips=-3.), "hips 3 mm further apart": dict(hips=3.), "shoes 6 mm narrower": dict(wide=-6.), "shoes 6 mm wider": dict(wide=6.),
        "shoes 10 mm shorter": dict(long=-10.), "shoes 10 mm longer": dict(long=10.)}


def build(way):
    return dict(config=[NAME], stance=way) if WAYS[way] else dict(config=[NAME])


def ready(way):
    """The robot with one number changed, put where bench.py looks for bodies it has drawn already."""
    key = json.dumps(build(way), sort_keys=True)
    if key in bench._seen:
        return bench._seen[key]
    r, t = bench.ready(dict(config=[NAME]))
    if not WAYS[way]:
        return r, t
    r, d = copy.copy(r), {**dict(hips=0., wide=0., long=0.), **WAYS[way]}
    move = lambda at, sign: (at[0]+sign*d["hips"]/2, *at[1:])
    r.joints = [replace(j, at=move(j.at, 1 if j.name.startswith("right") else -1)) if j.name.endswith("_hip_roll") else j for j in r.joints]
    f, rows = r.dims["foot"], copy.deepcopy(r.dims["rods"])
    for side, sign in (("right", 1), ("left", -1)):             # the servo of the hip moves along with its joint
        row = rows[f"{side}_hip_roll"]
        row["centre"] = list(move(row["centre"], sign))
        row["chain"] = [[n, k, list(move(at, sign)), axis] for n, k, at, axis in row["chain"]]
    foot = dict(f, x=(f["x"][0]-d["wide"]/2, f["x"][1]+d["wide"]/2), y=(f["y"][0]-d["long"]/2, f["y"][1]+d["long"]/2))
    r.dims = dict(r.dims, rods=rows, foot=foot, leg_x=r.dims["leg_x"]+d["hips"]/2, foot_centre_x=r.dims["foot_centre_x"]+d["hips"]/2)
    bench._seen[key] = r, t
    return r, t


def one(job):
    ready(job["build"].get("stance", "as drawn"))
    return bench.one(job)


def play(crew, say=print):
    control = leg_tune.chosen(NAME)
    exp, out = bench.ready(dict(config=[NAME]))[0].exp, {}
    for way in WAYS:
        r, _ = ready(way)
        first = [dict(j, control=control, gaps=False) for j in bench.required(build(way), exp=exp)]
        rows = list(crew.map(one, [*first, *leg_tune.hard(build(way), exp, control)]))
        slip = max((v["metrics"].get("slip_mm", 0.), v["label"]) for v in rows[:len(first)])
        out[way] = dict(required=leg_tune.summed(rows[:len(first)]), hard=leg_tune.summed(rows[len(first):]), slip_mm=slip[0], slip_in=slip[1])
        say(way, out[way]["required"]["passed"], "of 18 required,", out[way]["hard"]["passed"], "of 36 hard,", out[way]["hard"]["falls"], "falls,", out[way]["hard"]["lean_deg"], "deg, slip", round(slip[0], 2), slip[1], flush=True)
    leg_tune.keep(stance=out)


def table(kept):
    t = ["| One number changed | Required | Hard cases | Falls | Mean lean in them | Longest way of a sole (3 mm allowed) |", "| --- | --: | --: | --: | --: | --: |"]
    for way, r in kept.items():
        t.append(f"| {way[0].upper()+way[1:]} | {r['required']['passed']} | {r['hard']['passed']} | {r['hard']['falls']} | {r['hard']['lean_deg']:.1f}° | {r['slip_mm']:.2f} mm |")
    return "\n".join(t)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--write", action="store_true")
    a = p.parse_args(argv)
    if a.write:
        bench.ready(dict(config=[NAME]))
        with bench.pool() as crew:
            play(crew)
    from leg_study import put
    shown = dict(stance=table(json.loads(leg_tune.KEPT.read_text(encoding="utf-8"))["stance"]))
    if a.write:
        put(shown)
    print(shown["stance"])


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

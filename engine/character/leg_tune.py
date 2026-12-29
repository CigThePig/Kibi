"""The same small search over the balance settings for old and new legs, so that a better mechanism is not mistaken for better settings.

    python engine/character/leg_tune.py                         does the README still say what bench.json says? Nothing is simulated
    python engine/character/leg_tune.py --write articulate poised      play every hard case with every setting on both bodies. About 25 minutes each on four cores

The grid was fixed before it was run: three strengths each for how the ankles answer a lean and for how fast they learn a lasting one, then two for the hips at the
best of those. The winner passes the most hard cases among those that also pass every required trial. Within one case of each other, the one that leans less wins.

    python engine/character/leg_tune.py --round-two articulate poised  a firmer answer to a sideways lean, with standing on a nearly empty battery as well. The same time again

The second round came after the first had shown that its winner for the new legs stands badly on a nearly empty battery. A look at the standing trials alone, on the new
legs, said that the hips should answer firmer. Both bodies then got the same eight settings. Its winner first has to pass every required trial, then most of the 15 standing
trials on that battery, and then the rule of the first round decides. Winners of the first round take part.
"""
import argparse
import itertools
import json
import sys

import body                     # noqa: F401, E402  puts the other folders on the path
import bench
from arm_command import DESIGN

KEPT = DESIGN.parent/"legs"/"bench.json"
ANKLE = [dict(ankle_p=p, ankle_d=d) for p, d in ((.8, .07), (.4, .04), (.2, .03))]
SLOW = [dict(ankle_i=i) for i in (3., 1.5, .75)]
HIPS = [dict(roll_p=.4, roll_d=.03, sway_d=.08), dict(roll_p=.2, roll_d=.015, sway_d=.04)]
FIRM = [dict(roll_p=.6, roll_d=.05, sway_d=.1), dict(roll_p=.8, roll_d=.07, sway_d=.12)]
TWO = [dict(ankle_p=.8, ankle_d=.07, ankle_i=3.), dict(ankle_p=.4, ankle_d=.04, ankle_i=1.5), dict(ankle_p=.3, ankle_d=.035, ankle_i=1.5), dict(ankle_p=.2, ankle_d=.03, ankle_i=1.5)]
EMPTY, WEIGHTS = dict(supply_v=5.741, source_ohm=.1, limit_a=5.22), (1., .99, 1.01)        # what D36V50F6 gives with three nearly empty cells, as leg_report.py --supply found it
GAPS = ("head_gap_mm", "body_gap_mm")


def hard(build, exp, control=None):
    """The 36 hard cases of design/trials.json as engine/workbench.py --full plays them. Gaps between parts are left out, as in every search here."""
    hand, cup = max(exp["trials"]["hello"]["right_hand_g"]), exp["trials"]["offer"]["cup_g"]
    return [dict(build=build, trial=t, label=f"{t}, {n}", case_name=n, control=control, gaps=False, case=dict(c, **load))
            for n, c in exp["cases"].items() if n != "nominal" for t, load in (("hello", dict(hand_load_g=hand)), ("offer", dict(cup_g=cup)))]


def bad(row):
    return [k for k, v in row["states"].items() if v != "pass" and k not in GAPS]


def summed(rows):
    """What a set of trials comes to. A fall counts as 20 deg of lean, so that one does not drown the rest."""
    lean = [min(20., r["metrics"].get("tilt_error_deg", 20.)) for r in rows]
    return dict(passed=sum(not bad(r) for r in rows), of=len(rows), falls=sum("fall_tilt_deg" in bad(r) for r in rows), lean_deg=round(sum(lean)/len(lean), 3),
                speed_mm_s=round(sum(min(60., r["metrics"].get("rest_speed_mm_s") or 60.) for r in rows)/len(rows), 2), failed={r["label"]: bad(r) for r in rows if bad(r)})


def best(found):
    good = [f for f in found if f["required"]["passed"] == f["required"]["of"]] or found
    most = max(f["hard"]["passed"] for f in good)
    return min((f for f in good if f["hard"]["passed"] >= most-1), key=lambda f: f["hard"]["lean_deg"])


def search(name, crew, say=print):
    build = dict(config=[name])
    exp = bench.ready(build)[0].exp

    def tried(settings):
        jobs = [(hard(build, exp, c), [dict(j, control=c, gaps=False) for j in bench.required(build, exp=exp)]) for c in settings]
        rows = iter(crew.map(bench.one, [j for pair in jobs for part in pair for j in part]))
        out = []
        for c, (a, b) in zip(settings, jobs):
            out.append(dict(control=c, hard=summed([next(rows) for _ in a]), required=summed([next(rows) for _ in b])))
            say(name, json.dumps(c), out[-1]["hard"]["passed"], "of", out[-1]["hard"]["of"], out[-1]["hard"]["falls"], "falls", out[-1]["hard"]["lean_deg"], "deg", out[-1]["required"]["passed"], "of", out[-1]["required"]["of"], flush=True)
        return out

    found = tried([dict(a, **i, **HIPS[0]) for a, i in itertools.product(ANKLE, SLOW)])
    top = best(found)
    found += tried([dict(top["control"], **h) for h in HIPS[1:]])
    return dict(tried=found, best=best(found))


def empty(build, exp, control):
    """The five standing trials on a nearly empty battery, as drawn and 1% lighter and heavier."""
    return [dict(j, control=control, gaps=False, label=f"{j['label']}, {f:g} weight", case={**(j.get("case") or {}), **EMPTY, "mass_factor": f})
            for f in WEIGHTS for j in bench.required(build, exp=exp) if j["trial"] == "stand"]


def second(name, crew, first, say=print):
    """The eight settings of round two, and the settings of round one that passed every required trial."""
    build = dict(config=[name])
    exp = bench.ready(build)[0].exp
    out = [f for f in first if f["required"]["passed"] == f["required"]["of"]]
    fresh = [dict(a, **h) for h in FIRM for a in TWO]
    jobs = [[*[dict(j, control=c, gaps=False) for j in bench.required(build, exp=exp)], *hard(build, exp, c)] for c in fresh]
    low = [empty(build, exp, c) for c in [*[f["control"] for f in out], *fresh]]
    rows = iter(crew.map(bench.one, [j for part in [*low, *jobs] for j in part]))
    low = [summed([next(rows) for _ in part]) for part in low]
    out = [dict(f, empty=v) for f, v in zip(out, low)]
    for c, v, part in zip(fresh, low[len(out):], jobs):
        got = [next(rows) for _ in part]
        out.append(dict(control=c, required=summed(got[:-36]), hard=summed(got[-36:]), empty=v))
    for f in out:
        say(name, json.dumps(f["control"]), f["hard"]["passed"], "of", f["hard"]["of"], f["hard"]["falls"], "falls", f["hard"]["lean_deg"], "deg", f["required"]["passed"], "of 18,", f["empty"]["passed"], "of 15 on an empty battery", flush=True)
    good = [f for f in out if f["required"]["passed"] == f["required"]["of"]]
    most = max(f["empty"]["passed"] for f in good)
    return dict(tried=out, best=best([f for f in good if f["empty"]["passed"] == most]))


def chosen(name):
    """The settings the two rounds end with."""
    kept = json.loads(KEPT.read_text(encoding="utf-8"))
    return (kept.get("second", {}).get(name) or kept["tuning"][name])["best"]["control"]


def keep(**new):
    """Put results into bench.json next to what is there."""
    kept = json.loads(KEPT.read_text(encoding="utf-8")) if KEPT.exists() else {}
    for k, v in new.items():
        kept[k] = {**kept[k], **v} if isinstance(v, dict) and isinstance(kept.get(k), dict) else v
    KEPT.write_text(json.dumps(json.loads(json.dumps(kept, default=float)), indent=1, ensure_ascii=False)+"\n", encoding="utf-8")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bodies", nargs="*", default=["articulate", "poised"])
    p.add_argument("--write", action="store_true")
    p.add_argument("--round-two", action="store_true")
    a = p.parse_args(argv)
    if not a.write and not a.round_two:
        for r in ("tuning", "second"):
            for n, f in json.loads(KEPT.read_text(encoding="utf-8")).get(r, {}).items():
                print("round one" if r == "tuning" else "round two", n, json.dumps(f["best"]["control"]), f["best"]["hard"]["passed"], "of", f["best"]["hard"]["of"])
        return
    for n in a.bodies:
        bench.ready(dict(config=[n]))
    with bench.pool() as crew:
        for n in a.bodies:
            if a.write:
                keep(tuning={n: search(n, crew)})
            if a.round_two:
                keep(second={n: second(n, crew, json.loads(KEPT.read_text(encoding="utf-8"))["tuning"][n]["tried"])})


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

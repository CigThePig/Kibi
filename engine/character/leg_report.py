"""Keeps the results of the leg benches in design/legs/bench.json and writes the tables in design/legs/README.md from that file.

    python engine/character/leg_report.py                  do the tables in the README still say what bench.json says? Quick, nothing is simulated
    python engine/character/leg_report.py --tasks          the six new tasks on old and new legs: as drawn, worn, and in nine other cases. Both feet
    python engine/character/leg_report.py --held-out       the conditions and the gesture that were fixed before anything was tuned
    python engine/character/leg_report.py --faults         the power goes, a servo dies, a rod comes off, the floor is not where it was
    python engine/character/leg_report.py --numbers        the same step, balance and hard cases with half the time step and with a harder and a softer floor
    python engine/character/leg_report.py --supply         the 18 required trials on the example supply with a nearly empty battery, at five weights
    python engine/character/leg_report.py --trials FILE... take over record.json files of engine/workbench.py --full

Three rows wherever that is possible: the old legs with their own settings, the old legs with the best settings of the search in leg_tune.py, and the new legs with the
best of the same search. So better legs and better settings are not mixed up.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

import body                     # noqa: F401, E402  puts the other folders on the path
import bench
import leg_moves
import leg_tune
import plant as pl
import robot as rb
import trials
from leg_moves import HELD, TASKS, WORN
from leg_study import READ, put
from leg_tune import KEPT, bad, keep, summed

OLD, NEW = "articulate", "poised"
CASES = {"nominal": None, "worn": WORN, "slippery": dict(floor_friction=.4), "sloped forward": dict(floor_slope_deg=1.5, slope_toward_deg=90), "sloped sideways": dict(floor_slope_deg=1.5, slope_toward_deg=0),
         "heavy": dict(mass_factor=1.2), "contents forward": dict(com_shift_mm=[0, 4]), "contents back": dict(com_shift_mm=[0, -4]), "soft servo": dict(servo_gain_factor=.5), "sticky": dict(friction_factor=2., rotor_factor=2.5),
         "slow link": dict(delay_ms=40)}


def sides():
    """The three rows of every table: {label: (configuration, settings)}."""
    return {"old legs": (OLD, None), "old legs, tuned": (OLD, leg_tune.chosen(OLD)), "new legs": (NEW, leg_tune.chosen(NEW))}


def warm():
    for n in (OLD, NEW):                                        # drawn once, not by four at the same time
        bench.ready(dict(config=[n]))


# --- the new tasks ---------------------------------------------------------------

def tasks(crew):
    jobs = [dict(build=dict(config=[b]), body=label, task=k, side=s, control=c, case=case, label=name) for label, (b, c) in sides().items() if label != "old legs, tuned"
            for name, case in CASES.items() for k in TASKS for s in ("right", "left") if s == "right" or k not in ("squat", "bow")]
    rows = list(crew.map(leg_moves.play, jobs))
    keep(tasks=[{k: r.get(k) for k in ("body", "task", "side", "label", "status", "why", "metrics")}|dict(missed=[k for k, v in r["states"].items() if v != "pass"]) for r in rows])


# --- what nobody tuned on ----------------------------------------------------------

def held_out(crew):
    """Greeting with 20 g, the offer, and standing after a push of 2 deg back, in twelve conditions drawn by chance, and with a computer on the back. And the gesture on one foot more than the other."""
    exp = bench.ready(dict(config=[OLD]))[0].exp
    back = {k: v for k, v in HELD["backpack"].items() if k != "says"}
    conditions = [(f"drawn {i+1}", c) for i, c in enumerate(leg_moves.drawn())]+[("backpack", back)]
    jobs, marks = [], []
    for label, (b, c) in sides().items():
        for name, case in conditions:
            base = dict(build=dict(config=[b]), control=c, gaps=False, case_name=name)
            jobs += [dict(base, trial="hello", label=f"hello, {name}", case=dict(case, hand_load_g=20.)), dict(base, trial="offer", label=f"offer, {name}", case=dict(case, cup_g=exp["trials"]["offer"]["cup_g"])),
                     dict(base, trial="stand", label=f"stand, {name}", tilt=(2., 0.), case=dict(case))]
            marks += [label]*3
    rows = list(crew.map(bench.one, jobs))
    talk = [dict(build=dict(config=[b]), body=label, task=HELD["scene"], side=s, control=c, label="talk") for label, (b, c) in sides().items() for s in ("right", "left")]
    said = list(crew.map(leg_moves.play, talk))
    out = {}
    for label in sides():
        mine = [r for r, m in zip(rows, marks) if m == label]
        out[label] = dict(all=summed(mine), **{k: summed([r for r in mine if r["trial"] == k]) for k in ("hello", "offer", "stand")},
                          talk=[dict(side=r["side"], status=r["status"], missed=[k for k, v in r["states"].items() if v != "pass"], share=r["metrics"].get("share_reached"), tilt=r["metrics"].get("tilt_error_deg"), rated=r["metrics"].get("rated_torque")) for r in said if r["body"] == label])
    keep(held_out=dict(conditions=dict(conditions), results=out))


# --- faults ------------------------------------------------------------------------

def broken(job, keep=False):
    """One body with something wrong from the first second on: what happens in the next eight. With keep it gives the whole record."""
    label, name, control, fault = job
    r, t = bench.ready(dict(config=[name]))
    move = trials.host.Motion("fault", trials.grid(9.), rest=rb.rest_upper(r))

    def off(p, i):
        if i*p.step_s < 1.:
            return
        which = np.ones(len(p.names), bool) if fault == "power" else np.isin(p.names, [f"right_{fault}"])
        p.kp = np.where(which, 0., p.kp)
        p.m.dof_damping[p.rv[which]] = 0.                       # nor does it brake
    rec = trials.run(r, t, move, None, control, sabotage=off)
    if keep:
        return rec
    when, drop = rec["time"], rec["torso"][:, 2].astype(float)
    drop = drop[(when > .5) & (when < 1.)].mean()-drop
    tilt = np.degrees(np.arccos(np.clip((rec["up"].astype(float)*rec["down"]).sum(1), -1, 1)))
    first = lambda what: float(when[np.argmax(what)]-1.) if what.any() else None
    speed = np.gradient(rec["torso"][:, 2].astype(float), when)
    late = when > 1.
    return dict(body=label, fault=fault, down_10_s=first(late & (drop > 10)), tipped_20_s=first(late & (tilt > 20)), fastest_down_mm_s=float(-speed[late].min()), fastest_up_mm_s=float(speed[late].max()), ends_down_mm=float(drop[-1]), ends_tilt_deg=float(tilt[-1]))


def faults(crew):
    jobs = [(label, b, c, f) for label, (b, c) in sides().items() if label != "old legs, tuned" for f in ("power", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")]
    keep(faults=list(crew.map(broken, jobs)))


# --- is it the simulator? --------------------------------------------------------------

def numbers(crew):
    ways = {"as always": {}, "half the time step": dict(step=pl.STEP/2), "floor twice as stiff": dict(contact=2.), "floor half as stiff": dict(contact=.5)}
    b, c = sides()["new legs"]
    build = dict(config=[b])
    exp = bench.ready(build)[0].exp
    chosen = ("hello, soft servo", "hello, stiff servo", "hello, worst lively", "offer, worst sideways", "hello, worst forward", "hello, sloped forward")
    jobs = [("task", dict(build=build, body=b, task=k, side="right", control=c, label=w, **more)) for w, more in ways.items() for k in ("balance", "step")]
    jobs += [("trial", dict(j, label=f"{j['label']}|{w}", **more)) for w, more in ways.items() for j in leg_tune.hard(build, exp, c) if j["label"] in chosen]
    rows = list(crew.map(either, jobs))
    out = []
    for (kind, j), r in zip(jobs, rows):
        what, way = (j["task"], j["label"]) if kind == "task" else j["label"].split("|")
        out.append(dict(what=what, way=way, ok=r["status"] == "pass" if kind == "task" else not bad(r), lean_deg=r["metrics"].get("tilt_error_deg"), alone_s=r["metrics"].get("alone_s"), forward_mm=r["metrics"].get("forward_mm"), missed=[k for k, v in r["states"].items() if v != "pass"] if kind == "task" else bad(r)))
    keep(numbers=out)


def either(job):
    kind, j = job
    return leg_moves.play(j) if kind == "task" else bench.one(j)


# --- supply and the published trials -----------------------------------------------------

def supplied(crew, name="D36V50F6", cells=3):
    import power
    import size
    kept = json.loads(KEPT.read_text(encoding="utf-8"))["trials"]
    out = {}
    for b in (OLD, NEW):
        exp = bench.ready(dict(config=[b]))[0].exp
        on = power.as_case(size.load(b, [f"battery_cells={cells}", f"supply={name}"]), kept[b]["power"]["need"], name)
        factors = [1., *exp["nearby"]["mass_factor"]]
        todo = [(f, dict(j, gaps=False, case={**(j.get("case") or {}), **on, "mass_factor": f})) for f in factors for j in bench.required(dict(config=[b]), exp=exp)]
        rows = list(crew.map(bench.one, [j for _, j in todo]))
        out[b] = dict(supply=name, cells=cells, case=on, factors=factors, passed=[sum(not bad(r) for (f, _), r in zip(todo, rows) if f == g) for g in factors], of=len(rows)//len(factors),
                      failed=[dict(trial=r["label"], weight=f, over={k: r["metrics"].get(k) for k in bad(r)}) for (f, _), r in zip(todo, rows) if bad(r)])
    keep(supply=out)


def around(crew):
    """The five standing trials at nine weights from 2% lighter to 2% heavier, on a full and on a nearly empty battery. One trial hangs on chance here, ninety do not."""
    out = {}
    for label, (b, c) in sides().items():
        exp = bench.ready(dict(config=[b]))[0].exp
        todo = [dict(j, control=c, gaps=False, case={**(j.get("case") or {}), **low, "mass_factor": float(f)}) for low in ({}, leg_tune.EMPTY) for f in np.linspace(.98, 1.02, 9)
                for j in bench.required(dict(config=[b]), exp=exp) if j["trial"] == "stand"]
        rows = list(crew.map(bench.one, todo))
        quiet = [r["metrics"]["settle_s"] if isinstance(r["metrics"].get("settle_s"), float) else 9. for r in rows]
        out[label] = dict(passed=sum(not bad(r) for r in rows), of=len(rows), late=sum(q > 1. for q in quiet), usually_s=float(np.median(quiet)), nine_of_ten_s=float(np.quantile(quiet, .9)), latest_s=max(quiet))
    keep(around=out)


def take(files):
    import arm_report
    said = arm_report.trials(files)
    for f in files:                                             # there the weakest way of a push is enough, here every way counts
        for name, b in json.loads(Path(f).read_text(encoding="utf-8"))["bodies"].items():
            said[name]["push"] = b["push"]["quiet_after"]
            said[name]["standing_a"] = next(t for t in b["required"] if t["label"] == "stand, as placed")["metrics"]["mean_amps"]
    keep(trials=said)


def other_uppers(file):
    """The older upper bodies on the rod legs, from a full run of the workbench. guide: the command is in design/legs/README.md."""
    import arm_report
    said = arm_report.trials([file])
    keep(uppers={name.split(",")[0]: dict(r, falls=sum(c["fell"] for c in r["failed_cases"]), body=name) for name, r in said.items()})


# --- tables --------------------------------------------------------------------------------

F = lambda v, d=1, unit="": "–" if v is None else f"{v:.{d}f}{unit}"


def tables(k):
    out = {}
    if "tuning" in k:
        t = ["| Ankles answer a lean with | learn it with | Old legs: hard cases | falls | mean lean | required | New legs: hard cases | falls | mean lean | required |", "| --: | --: | --: | --: | --: | --: | --: | --: | --: | --: |"]
        for a, b in zip(k["tuning"][OLD]["tried"], k["tuning"][NEW]["tried"]):
            c = a["control"]
            same = c == {**b["control"]}
            cells = lambda f, top: " | ".join(f"**{v}**" if f["control"] == top else str(v) for v in (f["hard"]["passed"], f["hard"]["falls"], F(f["hard"]["lean_deg"], 1, "°"), f["required"]["passed"]))
            says = f"| {c['ankle_p']:g} | {c['ankle_i']:g}" if same else "| best, hips at half | |"[:-2]
            t.append(f"{says} | {cells(a, k['tuning'][OLD]['best']['control'])} | {cells(b, k['tuning'][NEW]['best']['control'])} |")
        out["tuning"] = "\n".join(t)
    if len(k.get("second", {})) == 2:
        a, b = ({json.dumps(f["control"]): f for f in k["second"][n]["tried"]} for n in (OLD, NEW))
        t = ["| Ankles answer a lean with | learn it with | Hips answer with | Old legs: required | empty battery | hard cases | falls | mean lean | New legs: required | empty battery | hard cases | falls | mean lean |", "| --: "*13+"|"]
        for c in dict.fromkeys([*a, *b]):
            q, cells = json.loads(c), []
            for n, of in ((OLD, a), (NEW, b)):
                f = of.get(c)
                said = ("–",)*5 if f is None else (f["required"]["passed"], f["empty"]["passed"], f["hard"]["passed"], f["hard"]["falls"], F(f["hard"]["lean_deg"], 1, "°"))
                cells += [f"**{v}**" if f and f["control"] == k["second"][n]["best"]["control"] else str(v) for v in said]
            t.append(f"| {q['ankle_p']:g} | {q['ankle_i']:g} | {q['roll_p']:g} | "+" | ".join(cells)+" |")
        out["second"] = "\n".join(t)
    if "tasks" in k:
        t = ["| Task | New legs | Old legs | New legs in 10 other cases | Old legs there |", "| --- | --- | --- | --: | --: |"]
        words = dict(squat="Down by 25 mm and up", bow="Bow by 10°", far_shift="Nine tenths of the weight on each foot", talk="Point ahead, standing on one foot more", balance="Lift one foot for a second", step="One small step ahead")

        def cell(rows):
            if any(r["status"] == "refused" for r in rows):
                return "refused: "+rows[0]["why"].replace("_", " ")
            m = [r["metrics"] for r in rows]
            least, most = (lambda q: min(x[q] for x in m)), (lambda q: max(x[q] for x in m))
            key = rows[0]["task"]
            says = dict(squat=lambda: f"{100*least('depth_reached'):.0f}% of the way", bow=lambda: f"{least('bow_reached_deg'):.1f}°", far_shift=lambda: f"{100*least('share_reached'):.0f}% reached", talk=lambda: f"{100*least('share_reached'):.0f}% on that foot",
                        balance=lambda: f"alone for {least('alone_s'):.1f} s, {least('clear_mm'):.1f} mm up", step=lambda: f"{least('forward_mm'):.1f} mm ahead, alone for {least('alone_s'):.1f} s")[key]()
            missed = sorted({v for r in rows for v in r["missed"]})
            return f"{'pass' if not missed else '**fails** on '+', '.join(v.replace('_', ' ') for v in missed)}. {says}, servo at {100*most('rated_torque'):.0f}% of rated"
        for task in TASKS:
            of = lambda body, plain: [r for r in k["tasks"] if r["task"] == task and r["body"] == body and (r["label"] == "nominal") == plain]
            count = lambda rows: f"{sum(r['status'] == 'pass' for r in rows)} of {len(rows)}"
            t.append(f"| {words[task]} | {cell(of('new legs', True))} | {cell(of('old legs', True))} | {count(of('new legs', False))} | {count(of('old legs', False))} |")
        out["tasks"] = "\n".join(t)
    if "held_out" in k:
        t = ["| Conditions nobody tuned on | Greeting | Offer | Set down leaning back | All | Falls | Mean lean | Pointing on one foot more |", "| --- | --: | --: | --: | --: | --: | --: | --- |"]
        for label, r in k["held_out"]["results"].items():
            cells = " | ".join(f"{r[q]['passed']} of {r[q]['of']}" for q in ("hello", "offer", "stand", "all"))
            t.append(f"| {label[0].upper()+label[1:]} | {cells} | {r['all']['falls']} | {F(r['all']['lean_deg'], 2, '°')} | {', '.join(v['side']+' '+(v['status'] if v['status'] != 'fail' else 'fails on '+', '.join(v['missed']).replace('_', ' ')) for v in r['talk'])} |")
        out["heldout"] = "\n".join(t)
    if "faults" in k:
        words = dict(power="All power goes", hip_roll="Hip servo, sideways", hip_pitch="Hip servo, forward", knee="Knee servo", ankle_pitch="Ankle servo, forward", ankle_roll="Ankle servo, sideways")
        t = ["| What stops, on the right | New legs | Old legs |", "| --- | --- | --- |"]

        def tell(r):
            if r["tipped_20_s"] is not None:
                return f"tips over, past 20° after {r['tipped_20_s']:.2f} s"
            return f"stays up, {r['ends_tilt_deg']:.1f}° off and {max(0, r['ends_down_mm']):.0f} mm lower" if r["ends_down_mm"] < 25 else f"sinks by {r['ends_down_mm']:.0f} mm and stays upright within {r['ends_tilt_deg']:.0f}°"
        for f, w in words.items():
            of = {r["body"]: r for r in k["faults"] if r["fault"] == f}
            t.append(f"| {w} | {tell(of['new legs'])} | {tell(of['old legs'])} |")
        out["faults"] = "\n".join(t)
    if "numbers" in k:
        ways = list(dict.fromkeys(r["way"] for r in k["numbers"]))
        t = ["| New legs | "+" | ".join(w[0].upper()+w[1:] for w in ways)+" |", "| --- |"+" --- |"*len(ways)]
        for what in dict.fromkeys(r["what"] for r in k["numbers"]):
            of = {r["way"]: r for r in k["numbers"] if r["what"] == what}
            cell = lambda r: ("pass" if r["ok"] else "fails")+(f", {r['forward_mm']:.1f} mm, {r['alone_s']:.2f} s alone" if what == "step" else f", {r['alone_s']:.2f} s alone" if what == "balance" else f", {r['lean_deg']:.2f}°")
            t.append(f"| {what[0].upper()+what[1:]} | "+" | ".join(cell(of[w]) for w in ways)+" |")
        out["numbers"] = "\n".join(t)
    if "around" in k:
        t = ["| 90 times put down with a small lean | Pass | Still again after, usually | nine times out of ten | at the latest |", "| --- | --: | --: | --: | --: |"]
        for label, r in k["around"].items():
            t.append(f"| {label[0].upper()+label[1:]} | {r['passed']} of {r['of']} | {r['usually_s']:.1f} s | {r['nine_of_ten_s']:.1f} s | {r['latest_s']:.1f} s |")
        out["around"] = "\n".join(t)
    if "supply" in k:
        t = ["| On D36V50F6 with 3 nearly empty cells | As drawn | "+" | ".join(f"{100*f:.1f}% weight" for f in k["supply"][NEW]["factors"][1:])+" | What failed |", "| --- |"+" --: |"*len(k["supply"][NEW]["factors"])+" --- |"]
        for b, label in ((NEW, "New legs"), (OLD, "Old legs")):
            r = k["supply"][b]
            t.append(f"| {label} | "+" | ".join(f"{v} of {r['of']}" for v in r["passed"])+f" | {'; '.join(sorted({v['trial']+': '+', '.join(v['over']).replace('_', ' ') for v in r['failed']})) or 'nothing'} |")
        out["supply"] = "\n".join(t)
    if "uppers" in k and "trials" in k:
        t = ["| Upper body | Legs | Required | A little lighter or heavier | Hard cases | Falls | Push it stands without a step |", "| --- | --- | --: | --: | --: | --: | --: |"]
        for b in ("character", "expressive", OLD):
            for legs, r in (("old", k["trials"][b]), ("**new**", k["uppers"][b] if b in k["uppers"] else k["trials"][NEW])):
                t.append(f"| `{b}` | {legs} | {r['required'][0]} of {r['required'][1]} | {r['nearby'][0]} of {r['nearby'][1]} | {r['cases'][0]} of {r['cases'][1]} | {sum(c['fell'] for c in r['failed_cases'])} | {r['quiet_mNs']:g} mN·s |")
        out["uppers"] = "\n".join(t)
    if "trials" in k:
        t = ["| | Required | A little lighter or heavier | Hard cases | Falls | Push it stands without a step | Servos draw while it stands |", "| --- | --: | --: | --: | --: | --: | --: |"]
        for b, r in k["trials"].items():
            t.append(f"| `{b}` | {r['required'][0]} of {r['required'][1]} | {r['nearby'][0]} of {r['nearby'][1]} | {r['cases'][0]} of {r['cases'][1]} | {sum(c['fell'] for c in r['failed_cases'])} | {r['quiet_mNs']:g} mN·s | {r['standing_a']:.2f} A |")
        out["trials"] = "\n".join(t)
    return out


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ("--tasks", "--held-out", "--faults", "--numbers", "--supply", "--around"):
        p.add_argument(name, action="store_true")
    p.add_argument("--trials", nargs="+", type=Path)
    p.add_argument("--uppers", type=Path)
    a = p.parse_args(argv)
    if a.trials:
        take(a.trials)
    if a.uppers:
        other_uppers(a.uppers)
    todo = [f for f, on in ((tasks, a.tasks), (held_out, a.held_out), (faults, a.faults), (numbers, a.numbers), (supplied, a.supply), (around, a.around)) if on]
    if todo:
        warm()
        with bench.pool() as crew:
            for f in todo:
                f(crew)
    shown = tables(json.loads(KEPT.read_text(encoding="utf-8")))
    if todo or a.trials or a.uppers:
        put(shown)
    print("\n\n".join(shown.values()))
    if READ.exists():
        text = READ.read_text(encoding="utf-8")
        old = [n for n, v in shown.items() if f"<!-- {n}: begin -->" in text and v not in text]
        if old:
            raise SystemExit("The README does not say what bench.json says: "+", ".join(old))
    return 0


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main())

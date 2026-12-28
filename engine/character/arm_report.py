"""Keeps the results of the scenes and trials in design/arms/bench.json and writes the tables in design/arms/README.md from that file.

    python engine/character/arm_report.py                       do the tables in the README still say what bench.json says? Quick, nothing is simulated
    python engine/character/arm_report.py --scenes              play every scene again on every body, keep the results, write the tables
    python engine/character/arm_report.py --held-out            the same for the gesture that nothing was tuned on
    python engine/character/arm_report.py --trials FILE...      take the standing, greeting and pushing trials from record.json files of engine/workbench.py --full
    python engine/character/arm_report.py --supply              the required trials on the example supply with a nearly empty battery, at five weights. 5 minutes, after --trials
    python engine/character/arm_report.py --spread              run the hard cases again a little lighter and heavier, because one count can hang on hundredths of a gram. 15 to 25 minutes

arm_bench.py --write keeps the grip, play and faults in the same file, arm_reach.py --write the reach. Run this one after them.
"""
import argparse
import json
from pathlib import Path
import re
import sys

import body                     # noqa: E402  puts the other folders on the path
import arm_scenes
import bench
from arm_command import DESIGN, SCENES

KEPT, READ = DESIGN/"bench.json", DESIGN/"README.md"
BODIES = ("character", "expressive", "articulate")
UNITS = dict(hang_deg=("hangs at", "°"), body_gap_mm=("gap to the body", " mm"), head_gap_mm=("gap to the head", " mm"), settle_s=("quiet after", " s"), joint_rms_deg=("joints off", "°"), wrist_rms_deg=("wrist off", "°"),
             palm_turn_deg=("palm off", "°"), palm_off_mm=("palm away", " mm"), aim_deg=("aim off", "°"), other_joint_deg=("other joints move", "°"), rated_torque=("servo load", ""))


def scenes(which):
    todo = [([b], n) for b in BODIES for n in which]+[(["articulate", "legs=stand"], n) for n in which]
    for b in BODIES:
        bench.ready(dict(config=[b]))                           # drawn once, not by four at the same time
    bench.ready(dict(config=["articulate", "legs=stand"]))
    with bench.pool() as crew:
        return json.loads(json.dumps(list(crew.map(arm_scenes.play, *zip(*todo))), default=float))


def trials(files):
    """What the README says about the trials of every Kibi, from the records of the workbench."""
    out = {}
    for f in files:
        for name, b in json.loads(Path(f).read_text(encoding="utf-8"))["bodies"].items():
            bad = [dict(trial=r["trial"], case=r["case"], fell="fall_tilt_deg" in [k for k, v in r["states"].items() if v != "pass"], why=[k for k, v in r["states"].items() if v != "pass"]) for r in b["cases"] if r["status"] != "pass"]
            out[name] = dict(mass_g=round(b["mass_g"], 1), required=[b["passed"], len(b["required"])], failed_required=[r["label"] for r in b["required"] if r["status"] != "pass"], cases=[b["cases_passed"], len(b["cases"])], failed_cases=bad,
                             nearby=[b["nearby"]["trials"]-len(b["nearby"]["failing"]), b["nearby"]["trials"]], failed_nearby=[r["label"] for r in b["nearby"]["failing"]],
                             quiet_mNs=min(v for v in b["push"]["quiet_after"].values()) if isinstance(b["push"]["quiet_after"], dict) else b["push"]["quiet_after"], falls_mNs=b["push"]["falls_at"], power=b["power"])
    return out


def spread():
    """How many hard cases every body passes at each of the nearby weights of design/trials.json. Gaps are left out, as in the other runs at nearby weights."""
    exp = bench.ready(dict(config=[BODIES[0]]))[0].exp
    hand, cup, factors = max(exp["trials"]["hello"]["right_hand_g"]), exp["trials"]["offer"]["cup_g"], exp["nearby"]["mass_factor"]
    for b in BODIES[1:]:
        bench.ready(dict(config=[b]))
    todo = [(b, f, dict(build=dict(config=[b]), trial=t, label=f"{t}, {n}", case_name=n, gaps=False, case=dict(c, mass_factor=f*c.get("mass_factor", 1.), **load)))
            for b in BODIES for f in factors for n, c in exp["cases"].items() if n != "nominal" for t, load in (("hello", dict(hand_load_g=hand)), ("offer", dict(cup_g=cup)))]
    with bench.pool() as crew:
        rows = bench.run([j for *_, j in todo], crew)
    good = [all(v == "pass" for k, v in r["states"].items() if k not in ("head_gap_mm", "body_gap_mm")) for r in rows]
    return {b: dict(factors=factors, passed=[sum(g for g, (b_, f_, _) in zip(good, todo) if (b_, f_) == (b, f)) for f in factors], of=sum(1 for b_, f_, _ in todo if (b_, f_) == (b, factors[0]))) for b in BODIES}


def supplied(kept, name="D36V50F6", cells=3):
    """How many required trials every body passes on a real supply behind a nearly empty battery, as engine/whole-body/power.py --try runs them, also a little lighter and heavier."""
    import power
    import size
    exp = [bench.ready(dict(config=[b]))[0].exp for b in BODIES][0]
    factors, on = [1., *exp["nearby"]["mass_factor"]], {b: power.as_case(size.load(b, [f"battery_cells={cells}", f"supply={name}"]), kept["trials"][b]["power"]["need"], name) for b in BODIES}
    todo = [(b, f, dict(j, gaps=False, case={**(j.get("case") or {}), **on[b], "mass_factor": f})) for b in BODIES for f in factors for j in bench.required(dict(config=[b]), exp=exp)]
    with bench.pool() as crew:
        rows = bench.run([j for *_, j in todo], crew)
    out = {b: dict(supply=name, cells=cells, case=on[b], factors=factors, passed=[0]*len(factors), of=[0]*len(factors), failed=[]) for b in BODIES}
    for (b, f, _), r in zip(todo, rows):
        bad, i = {k: r["metrics"].get(k) for k, v in r["states"].items() if v != "pass" and k not in ("head_gap_mm", "body_gap_mm")}, factors.index(f)
        out[b]["of"][i] += 1
        out[b]["passed"][i] += not bad
        out[b]["failed"] += [dict(trial=r["label"], weight=f, over=bad)]*bool(bad)
    return json.loads(json.dumps(out, default=float))


def says(r, limits=arm_scenes.LIMITS):
    """The scored numbers of one scene for a cell of a table, the ones over their limit in bold."""
    rules, out = arm_scenes.HELD_OUT if r["scene"] == "beckon" else arm_scenes.RULES["scenes"][r["scene"]], []
    for k in rules["score"]:
        if k in UNITS and k in r["numbers"]:
            v, limit = r["numbers"][k], rules["palm"]["off_deg"] if k == "palm_turn_deg" else limits[k]
            word = f"{UNITS[k][0]} "+("never" if v is None or v == float("inf") else f"{v:.1f}{UNITS[k][1]} ({limit:g})")
            out.append(word if r["gates"].get(k) else f"**{word}**")
    out += ["**touches "+" and ".join(v if isinstance(v, str) else str(v) for v in r["numbers"]["touched"])[:60]+"**"]*bool(r["numbers"]["touched"])
    return ", ".join(out)


def scene_table(rows):
    def why(r):
        """What an old arm fails on, in numbers, or that it has no wrist for it."""
        rules, out = arm_scenes.HELD_OUT if r["scene"] == "beckon" else arm_scenes.RULES["scenes"][r["scene"]], []
        for k, v in r["gates"].items():
            if v is not True and k in UNITS and r["numbers"].get(k) is not None:
                limit = rules["palm"]["off_deg"] if k == "palm_turn_deg" else arm_scenes.LIMITS[k]
                out.append(f"{UNITS[k][0]} {r['numbers'][k]:z.1f}{UNITS[k][1]} ({limit:g})")
        out += ["touches "+" and ".join(str(v) for v in r["numbers"]["touched"])]*bool(r["numbers"]["touched"])
        return "**fails**: "+", ".join(out+["has no wrist"]*("can" in r["gates"] and r["gates"]["can"] is not True))

    of = {(*r["config"], r["scene"]): r for r in rows}
    name = lambda n: "Beckon" if n == "beckon" else n.capitalize()
    out = ["| Scene | New arm, simulated (limit) | On the stand | `expressive` | `character` |", "| --- | --- | --- | --- | --- |"]
    word = lambda r: "pass" if r["ok"] else why(r)
    for n in dict.fromkeys(r["scene"] for r in rows):
        a = of["articulate", n]
        kept = says(a) or f"palm away {a['numbers']['palm_off_mm']:.1f} mm ({arm_scenes.LIMITS['palm_off_mm']:g}), touches nothing"
        out.append(f"| {name(n)} | {word(a)}: {kept} | {word(of['articulate', 'legs=stand', n])} | {word(of['expressive', n])} | {word(of['character', n])} |")
    return "\n".join(out)


def grip_table(rows):
    out = ["| In the hand | What the arm does | Slips | Tilts | Result |", "| --- | --- | --: | --: | --- |"]
    for r in rows:
        if r["test"] not in ("carry", "fetch"):
            continue
        what = r["prop"].replace("_", " ")+(f", friction only {r['friction']:g}" if r["friction"] else "")
        if r["test"] == "carry":
            out.append(f"| {what} | turns 180° in steps | "+(f"{r['slip_mm']:.1f} mm | {r['tilt_deg']:.0f}° | kept |" if r["kept"] else "| | **falls out** |"))
            if r["kept"]:
                out.append(f"| | the same at full speed | {r['fast']['slip_mm']:.1f} mm | {r['fast']['tilt_deg']:.0f}° | {'kept' if r['fast']['kept'] else '**slips too far**'} |")
        else:
            out.append(f"| {what} | takes it out and puts it on two posts | {r['slip_mm']:.1f} mm | {r['tilt_deg']:.0f}° | {'lands '+format(r['placed_mm'], '.0f')+' mm beside the goal' if r['ok'] else '**fails**'} |")
    return "\n".join(out)


def reach_table(rows):
    out = ["| | Space the palm gets to | Of that in front | Palm can face up | down | a person | the middle | Ways it can face, in front |", "| --- | --: | --: | --: | --: | --: | --: | --: |"]
    for r in rows:
        f = r["faces_in_front"]
        out.append(f"| `{r['config']}` | {r['litres']:.2f} l | {r['front_litres']:.2f} l | {f['up']:.0f}% | {f['down']:.0f}% | {f['person']:.0f}% | {f['middle']:.0f}% | {r['ways_in_front']:.0f}% |")
    return "\n".join(out)


def trial_table(rows, near, real):
    rows = {k: rows[k] for k in [*BODIES, *(k for k in rows if k not in BODIES)] if k in rows}
    line = lambda what, f: f"| {what} | "+" | ".join(str(f(r)) for r in rows.values())+" |"
    return "\n".join(["| | "+" | ".join(f"`{k}`" for k in rows)+" |", "| --- |"+" --: |"*len(rows), line("Weight", lambda r: f"{r['mass_g']:.0f} g"), line("Required trials", lambda r: "{} of {}".format(*r["required"])),
                      line("The same, 0.5 and 1% lighter and heavier", lambda r: "{} of {}".format(*r["nearby"])), line("Hard cases", lambda r: "{} of {}".format(*r["cases"])),
                      "| The same, 0.5 and 1% lighter and heavier | "+" | ".join(f"{min(near[k]['passed'])} to {max(near[k]['passed'])}" if k in near else "–" for k in rows)+" |", line("Of the failed ones, it falls in", lambda r: sum(c["fell"] for c in r["failed_cases"])),
                      f"| Required trials on the supply {next(iter(real.values()))['supply']}, battery nearly empty | "+" | ".join(f"{real[k]['passed'][0]} of {real[k]['of'][0]}" if k in real else "–" for k in rows)+" |",
                      "| The same, 0.5 and 1% lighter and heavier | "+" | ".join(f"{sum(real[k]['passed'][1:])} of {sum(real[k]['of'][1:])}" if k in real else "–" for k in rows)+" |",
                      line("Quiet again after a push up to, in its weakest direction", lambda r: f"{r['quiet_mNs']} mN·s"),
                      line("First push that knocks it over", lambda r: next((f"{v} mN·s" for v in sorted(v for v in r["falls_mNs"].values() if v)), "none up to 300"))])


ARM_OF = dict(character="character", expressive="expressive", articulate="geared, turning wrist")          # their names in study.json


def overview(kept):
    """The two present bodies and the new one on one page: size, weight, price, range, trials and current."""
    study = json.loads((DESIGN/"study.json").read_text(encoding="utf-8"))["arms"]
    n = {k: study[v]["numbers"] for k, v in ARM_OF.items()}
    t, reach, done = kept["trials"], {r["config"]: r for r in kept["reach"]}, lambda k: [r for r in kept["scenes"] if r["config"] == [k]]
    rows = [("Shoulder, front to back", lambda k: f"{n[k]['shoulder_deep_mm']:.0f} mm"), ("Elbow, width", lambda k: f"{n[k]['elbow_wide_mm']:.0f} mm"), ("Forearm", lambda k: " × ".join(f"{v:.0f}" for v in n[k]["forearm_mm"])+" mm"),
            ("Arm hangs out by", lambda k: f"{n[k]['hang_deg']:.0f}°"), ("Joints that move, each arm", lambda k: "4, with the wrist" if k == "articulate" else "3"), ("Weight of one arm with its hand", lambda k: f"{n[k]['arm_g']:.0f} g"),
            ("Whole Kibi", lambda k: f"{t[k]['mass_g']:.0f} g"), ("Parts for one arm, without the hand", lambda k: f"CA${n[k]['cad_one']:.0f}"), ("Parts for both arms", lambda k: f"CA${n[k]['cad_pair']:.0f}"),
            ("Shoulder holds the arm level with, of rated (worst mix)", lambda k: f"{n[k]['hold_share']:.0%} ({n[k]['hold_share_worst']:.0%})"), ("Space the palm gets to", lambda k: f"{reach[k]['litres']:.1f} l"),
            ("Ways the palm can face there", lambda k: f"{reach[k]['ways']:.0f}%"), ("Scenes passed", lambda k: f"{sum(r['ok'] for r in done(k))} of {len(done(k))}"), ("Required trials", lambda k: "{} of {}".format(*t[k]["required"])),
            ("Hard cases", lambda k: "{} of {}".format(*t[k]["cases"])), ("Current for seconds / at most, with reserve", lambda k: f"{t[k]['power']['need']['long_a']:.1f} / {t[k]['power']['need']['peak_a']:.1f} A"), ("Everything blocked at once", lambda k: f"{t[k]['power']['need']['stalled_a']:.0f} A")]
    return "\n".join(["| | "+" | ".join(f"`{k}`" for k in BODIES)+" |", "| --- |"+" --: |"*len(BODIES), *(f"| {what} | "+" | ".join(f(k) for k in BODIES)+" |" for what, f in rows)])


def joint_table(rows):
    """One arm on a post, the present one beside the new one: loads against paper, sag, repeating, a circle and its play."""
    find = lambda who, test, **want: [r for r in rows if r["test"] == test and r.get("config") == [who] and all(r.get(k) == v for k, v in want.items())]
    old, new = "expressive", "articulate"
    joints = lambda who: ("front", "side", "elbow")
    hold = lambda who: next(r for r in find(who, "hold", pose="level to the side", load_g=20))["joints"]["side"]
    step = lambda who, s, k: max(v[k] for j, v in next(iter(find(who, "steps", seconds=s)))["joints"].items() if j in joints(who))
    circle = lambda who, case=None: next(iter(find(who, "circle", change={}, case=case)))["off_mm"]
    play = lambda who, change: max(r["gives"][j]["deg"] for r in find(who, "play", change=change) for j in ("side", "elbow") if j in r["gives"])
    lines = [("Holds itself and 20 g level to the side, simulated / on paper", lambda w: f"{hold(w)['simulated']:.0f} / {hold(w)['on_paper']:.0f} mN·m"), ("Furthest that the two are apart, in 4 poses with 0 and 20 g", lambda w: f"{max(r['most_apart_mNm'] for r in find(w, 'hold')):.1f} mN·m"),
             ("Sags there by", lambda w: f"{abs(hold(w)['off_deg']):.1f}°"), ("Its fastest step of 55 to 75° takes", lambda w: f"{step(w, .3, 'takes_s'):.2f} s"), ("Swings past the end", lambda w: f"{max(step(w, s, 'over_deg') for s in (.3, .6, 1.2)):.1f}°"),
             ("Comes from above and from below to places that differ by", lambda w: f"{max(step(w, s, 'there_and_back_differ_deg') for s in (.3, .6, 1.2)):.1f}°"), ("Palm off a circle with all joints moving", lambda w: f"{circle(w):.1f} mm"),
             ("The same with a weak supply / worn / soft servos", lambda w: " / ".join(f"{circle(w, c):.1f}" for c in ("weak supply", "worn", "soft servo"))+" mm"), ("2 g move the shoulder outward or the elbow by, in the worst of 4 poses", lambda w: f"{play(w, {}):.1f}°"),
             ("The same with broken springs", lambda w: f"{play(w, {'springs': False}):.1f}°" if w == new else "has none"),
             ("Wrist off / palm from level while the hand opens, points and relaxes", lambda w: "no wrist" if w == old else "{:.1f}° / {:.1f}°".format(*next((r["turn_off_deg"], r["palm_from_up_deg"]) for r in rows if r["test"] == "gesture")))]
    return "\n".join([f"| | present arm (`{old}`) | new arm (`{new}`) |", "| --- | --: | --: |", *(f"| {what} | {f(old)} | {f(new)} |" for what, f in lines)])


def fault_table(rows):
    out = ["| What goes wrong | What happens |", "| --- | --- |"]
    for r in rows:
        if r["test"] == "power off":
            who = "present arm" if r["config"][0] != "articulate" else "new arm, springs broken" if r["change"] else "new arm"
            out.append(f"| Power goes with the arm out level, {who} | Falls to its side in {r['down_s']:.2f} s, palm at most {r['top_mm_s']/1000:.2f} m/s |")
        elif r["test"] == "fault":
            knock = f"{r.get('knock_deg_s', 0):.0f}°/s"
            did = "Refuses to start: "+r["says"] if r["fault"] == "wrong zero" else (f"Hits {'its end' if r['fault'] == 'servo runs backward' else 'it'} at {knock}, then pushes with {r['push_mNm']:.0f} mN·m. " if r["knock_deg_s"] and not r["knock_when_off"] else "")+f"Noticed after {r['after_s']:.2f} s, lets go"+(
                f". Then it runs on without a brake and hits its end at {knock}" if r["knock_when_off"] else "" if r["knock_deg_s"] else f". Pushes with {r['push_mNm']:.0f} mN·m until then") if r["noticed"] else "**Not noticed**"
            out.append(f"| {r['fault'].capitalize()} | {did} |")
    return "\n".join(out)


def end_table(rows):
    """How far each joint is asked to turn, how far it could, and what would meet there."""
    names = dict(front="Shoulder, forward", side="Shoulder, outward", elbow="Elbow", turn="Wrist")
    deg = lambda v: f"{v:g}".replace("-", "−")
    meet = lambda v: " and ".join(n.removeprefix("right ") for n in v) if v else "nothing"
    return "\n".join(["| Joint | Asked for | Free in the CAD | What would meet first, and last |", "| --- | --- | --- | --- |",
                      *(f"| {names[r['joint']]} | {deg(r['asked'][0])} to {deg(r['asked'][1])}° | {deg(r['free'][0])} to {deg(r['free'][1])}° | "+"; ".join(dict.fromkeys(meet(v) for v in r["meets"]))+" |" for r in rows)])


def tables(kept):
    out = {}
    if "ends" in kept:
        out["ends"] = end_table(kept["ends"])
    if "scenes" in kept:
        out["scenes"] = scene_table(kept["scenes"])
    if "held_out" in kept:
        out["held"] = scene_table(kept["held_out"])
    if "joints" in kept:
        out.update(grip=grip_table(kept["joints"]), faults=fault_table(kept["joints"]), bench=joint_table(kept["joints"]))
    if "reach" in kept:
        out["reach"] = reach_table(kept["reach"])
    if "trials" in kept:
        out["trials"] = trial_table(kept["trials"], kept.get("spread", {}), kept["supplied"])
        if {"reach", "scenes"} <= set(kept) and set(BODIES) <= set(kept["trials"]):
            out["overview"] = overview(kept)
    return out


def filled(text, shown):
    for k, t in shown.items():
        text = re.sub(f"(<!-- {k}: begin -->\n).*?(<!-- {k}: end -->)", lambda m: m[1]+t+"\n"+m[2], text, flags=re.S)
    return text


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--scenes", action="store_true")
    p.add_argument("--held-out", action="store_true")
    p.add_argument("--supply", action="store_true")
    p.add_argument("--spread", action="store_true")
    p.add_argument("--trials", nargs="+", metavar="FILE")
    a = p.parse_args(argv)
    kept = json.loads(KEPT.read_text(encoding="utf-8"))
    if a.scenes:
        kept["scenes"] = scenes([n for n in SCENES["scenes"] if n != "beckon"])
    if a.held_out:
        kept["held_out"] = scenes(["beckon"])
    if a.spread:
        kept["spread"] = spread()
    if a.trials:
        kept["trials"] = {**kept.get("trials", {}), **trials(a.trials)}
    if a.supply:
        kept["supplied"] = supplied(kept)
    text, missing = READ.read_text(encoding="utf-8"), []
    shown = tables(kept)
    if a.scenes or a.held_out or a.spread or a.supply or a.trials:
        KEPT.write_text(json.dumps(kept, indent=1)+"\n", encoding="utf-8")
        READ.write_text(filled(text, shown), encoding="utf-8")
        for t in shown.values():
            print(t+"\n")
        return
    missing = [k for k in ("overview", "bench", "scenes", "held", "grip", "faults", "reach", "ends", "trials") if k not in shown or f"<!-- {k}: begin -->" not in text]
    if missing or filled(text, shown) != text:
        raise SystemExit("The tables in design/arms/README.md do not say what bench.json says"+(f". Missing: {', '.join(missing)}" if missing else ". Run this again with --trials or --scenes, or see what changed"))
    print("The tables in the README say what bench.json says.")


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

"""Take one or more ideas for Kibi all the way through: size it, model it, simulate it, compare it, and say what is still unproven.

    python engine/workbench.py linked                          one configuration of design/configs.json, about a minute
    python engine/workbench.py linked "linked look=slim height_mm=325"
                                                               the same next to a changed one
    python engine/workbench.py linked six --full               also every hard case, a ladder of pushes: about 3 minutes for each body
    python engine/workbench.py linked --size                   only the sizing, in a second and without any packages
    python engine/workbench.py twelve --step                   also STEP files to open in CAD
    python engine/workbench.py six "six control.ankle_p=0.5"   another setting of the balance controller

Each idea is a name from design/configs.json with any changes behind it, as KEY=VALUE. A new servo goes into design/parts.json.
What it has to do is in design/trials.json. Everything is written to runs/workbench:

    report.md      what failed, what is only an estimate and what nobody has checked
    Kibi.html      every simulated trial to look at, also on a phone and without a network
    record.json    all numbers, with the inputs they came from

An idea that sizing rules out is not simulated. Add --anyway to see it fail.
"""
import argparse
import json
from pathlib import Path
import re
import sys
import time

ENGINE = Path(__file__).resolve().parent
DESIGN = ENGINE.parent/"design"
sys.path[:0] = [str(ENGINE/"whole-body"), str(ENGINE/"sizing")]
import size                     # noqa: E402  needs no packages, so a wrong name is refused before anything slow starts

QUICK_CASES = ("worn", "worst forward", "worst sideways")       # in a short run
BLIND = "Not looked at by any step here: whether real parts fit around each other (for a drawn body, python engine/character.py fit does), strength, heat over many minutes, wear, noise, cables and falls"


def words_of(text):
    """A configuration and its changes. A value may hold spaces, such as without=torso shell,arm shells, so a change ends where the next KEY= starts."""
    name, *rest = text.split(None, 1)
    return [name, *(w for r in rest for w in re.split(r"\s+(?=[\w.]+=)", r.strip()))]


def parse(ideas):
    """["linked look=slim"] -> {"linked, look=slim": ["linked", "look=slim"]}, checked by the sizing tool.

    An idea can also be a JSON list of its words. That is how other programs hand one over, because nothing in it can be mistaken for the start of something else.
    """
    out = {}
    for text in ideas:
        if text.lstrip().startswith("["):
            found = [json.loads(text)]
            if not found[0] or not all(isinstance(w, str) for w in found[0]):
                raise ValueError(f"A list has to hold a configuration and its changes as text, not {text}")
        else:
            found = [words_of(part) for part in text.replace("\n", ";").split(";") if part.strip()]
        for words in found:
            out[size.load(words[0], words[1:])["name"]] = words
    if not out:
        raise ValueError("Name at least one configuration")
    return out


def sized(words):
    r = size.study(size.load(words[0], words[1:]))
    return dict(verdict=r["verdict"], fails=r["fails"], doubts=r["doubts"], unproven=r["unproven"], mass_g=r["mass_g"], servos=r["servos"], servo_cad=r["servo_cad"], unpriced=r["unpriced"], tips=r["tips"]), r


UNSEEN = ("head_gap_mm", "body_gap_mm")                         # not measured in the repeats, because that takes long and the weight hardly moves them


def jobs_for(build, exp, legs, full):
    """Everything to simulate for one body."""
    import bench
    import kibi
    tag = lambda rows, group: [dict(j, group=group) for j in rows]
    out = tag(bench.required(build, exp=exp), "required")
    cases = {k: v for k, v in exp["cases"].items() if k != "nominal" and (full or k in QUICK_CASES)}
    for name, case in cases.items():
        out += tag([dict(build=build, trial="hello", label=f"hello, {name}", case_name=name, case=dict(case, hand_load_g=max(exp["trials"]["hello"]["right_hand_g"]))),
                    dict(build=build, trial="offer", label=f"offer, {name}", case_name=name, case=dict(case, cup_g=exp["trials"]["offer"]["cup_g"]))], "cases")
    if legs:
        out += tag(kibi.numeric_jobs(build, None, exp), "numerics")
        if full:
            out += [dict(j, group="push", gaps=False) for j in bench.ladder(build, None, exp)]
    if full:
        out += [dict(j, group="nearby", gaps=False, label=f"{j['label']}, {100*(f-1):+g}% weight", case=dict(j["case"] or {}, mass_factor=f)) for f in exp["nearby"]["mass_factor"] for j in bench.required(build, exp=exp)]
    return out


def simulate(crew, words, out, full):
    """Model one body, check the model against itself and against sizing, and run its trials."""
    import audit
    import bench
    import kibi
    import score
    build = dict(config=words)
    robot, table = bench.ready(build)
    checked = crew.submit(audit.job, build)                     # after the body has been drawn, or both would draw it
    legs, folder = robot.legs != "stand", kibi.tidy(robot.id)
    jobs = jobs_for(build, robot.exp, legs, full)
    keep = [dict(j, folder=str(out/"traces"/folder) if j["group"] in ("required", "cases") else None, trace=f"{j['group']}-{kibi.tidy(j['label'])}") for j in jobs]
    found = kibi.go(crew, keep)
    row = dict(build=build, mass_g=table["total_g"], drives=len(robot.driven), facts=kibi.facts(robot, table) if legs else None, audit=checked.result(), required=found["required"], cases=found["cases"])
    row["passed"], row["cases_passed"] = (sum(r["status"] == "pass" for r in found[g]) for g in ("required", "cases"))
    row["simulated"] = score.overall([r["status"] for r in found["required"]])
    if legs:
        row["numerics"] = kibi.numerics(found["numerics"], robot.exp)
        if not kibi.settled(row["numerics"]):
            row["simulated"] = "missing"
        if full:
            best = bench.pushes(found["push"])
            row["push"] = dict(quiet_after=best, falls_at=kibi.knocked(found["push"]), tested=robot.exp["trials"]["push"]["impulses_mNs"])
    if full:
        row["nearby"] = dict(trials=len(found["nearby"]), failing=[dict(label=r["label"], states={k: v for k, v in r["states"].items() if v != "pass"}, metrics={k: r["metrics"].get(k) for k, v in r["states"].items() if v != "pass"})
                                                                   for r in found["nearby"] if any(v != "pass" for k, v in r["states"].items() if k not in UNSEEN)])
    row["power"] = __import__("power").study(robot.dims["config"], found["required"]+found["cases"])
    if not row["audit"]["ok"]:
        row["simulated"] = "missing"        # a model that contradicts itself proves nothing, whatever its trials say
    return row


WORD = {"pass": "passes the required trials", "fail": "fails a required trial", "missing": "no verdict"}


def failing(rows):
    """What went wrong, in words, once per kind of trial."""
    import replay
    out = []
    for r in rows:
        bad = [k for k, s in r["states"].items() if s != "pass"]
        if bad:
            out.append(f"{replay.titled(r, 'required') if r['case'] == 'nominal' else r['label']}: {replay.why(r).removeprefix('Outside its limit: ')}")
    return out


def worst(rows, key, pick=max):
    """The least favourable value of one measure over some trials, or None."""
    values = [r["metrics"].get(key) for r in rows if isinstance(r["metrics"].get(key), (int, float))]
    return pick(values) if values else None


def rows_of(record):
    """The comparison as (question, one answer per body)."""
    import power
    bodies = list(record["bodies"].values())
    number = lambda v, form="{:.1f}": "–" if v is None else form.format(v)
    ran = lambda f: [f(b) if "required" in b else "not simulated" for b in bodies]
    lean = lambda b: [r for r in b["required"] if r["trial"] == "stand"]
    rows = [("Sizing", [b["sizing"]["verdict"] for b in bodies]),
            ("Simulation", ran(lambda b: WORD[b["simulated"]])),
            ("Required trials passed", ran(lambda b: f"{b['passed']} of {len(b['required'])}")),
            ("The same with up to 1% less or more weight", ran(lambda b: f"{b['nearby']['trials']-len(b['nearby']['failing'])} of {b['nearby']['trials']}" if "nearby" in b else "–")),
            ("Hard cases passed", ran(lambda b: f"{b['cases_passed']} of {len(b['cases'])}")),
            ("Mass", [f"{b['mass_g']:.0f} g" if "mass_g" in b else f"{b['sizing']['mass_g'][0]:.0f} to {b['sizing']['mass_g'][1]:.0f} g" for b in bodies]),
            ("Servos", [" + ".join(f"{n} {s}" for s, n in sorted(b["sizing"]["servos"].items())) for b in bodies]),
            ("Servos alone", [f"CA${b['sizing']['servo_cad']:.0f}"+(" and some without a price" if b["sizing"]["unpriced"] else "") for b in bodies]),
            ("Quiet again after a 2° lean or 1° zero error, within", ran(lambda b: number(worst(lean(b), "settle_s"), "{:.2f} s") if b["facts"] else "–")),
            ("Largest lean away from the plan", ran(lambda b: number(worst(b["required"], "tilt_error_deg"), "{:.1f}°"))),
            ("Hand wobble while waving", ran(lambda b: number(worst([r for r in b["required"] if r["trial"] == "hello"], "hand_wobble_mm"), "{:.1f} mm"))),
            ("Hands off the path of the cup", ran(lambda b: number(worst(b["required"], "cup_error_mm"), "{:.1f} mm"))),
            ("Smallest gap at the head / at the body", ran(lambda b: f"{number(worst(b['required'], 'head_gap_mm', min))} / {number(worst(b['required'], 'body_gap_mm', min))} mm")),
            ("Hardest worked servo, of its rated torque", ran(lambda b: number(worst(b["required"], "rated_torque"), "{:.0%}"))),
            ("Highest current of the servos, all trials / those without a fall", ran(lambda b: f"{b['power']['need']['servos']['peak']:.1f} / {b['power']['need']['servos']['upright']:.1f} A" if b["power"]["need"] else "no evidence")),
            ("The supply has to give, with a reserve", ran(lambda b: power.headline(b["power"])))]
    if any("push" in b for b in bodies):
        def weakest(b, key):
            values = b["push"][key].values() if "push" in b else ()
            if "missing" in values:
                return "no evidence"
            known = [v for v in values if v is not None]
            return "–" if not values else f"none up to {b['push']['tested'][-1]} mN·s" if not known else f"{min(known)} mN·s"
        rows += [("Quiet again within 1 s after pushes up to", ran(lambda b: weakest(b, "quiet_after"))), ("First push that knocks it over", ran(lambda b: weakest(b, "falls_at")))]
    return rows


def short_of(record):
    """What keeps each body from passing, one line for each."""
    import power
    out = []
    for name, b in record["bodies"].items():
        if "required" not in b:
            out.append(f"{name}: was not simulated")
        elif b["simulated"] != "pass":
            out.append(f"{name}: {WORD[b['simulated']]}. {'; '.join(failing(b['required']))}")
        elif b["power"]["ok"] not in (None, True):
            out.append(f"{name}: {power.says(b['power'])}")
    return out


def answer(record):
    done = {k: b for k, b in record["bodies"].items() if "required" in b}
    good = [k for k, b in done.items() if b["simulated"] == "pass"]
    said = f"{len(good)} of {len(done)} simulated bodies pass every required trial"+(f": {'; '.join(good)}." if good else ".")
    drawn = [k for k, b in done.items() if b["config"].get("body") == "drawn"]
    if len(drawn) == len(done):
        return said+" The parts are drawn, but nothing has been printed, built or measured."
    return said+(f" {'; '.join(drawn)} has drawn parts, the rest is plain blocks." if drawn else " These are plain blocks.")+" So the comparison says what to draw next and not which Kibi is best."


def report(record):
    names = list(record["bodies"])
    lines = ["# Workbench report", "", f"{'Full' if record['full'] else 'Short'} run at revision `{record['revision'][:20]}`, MuJoCo {record['tools'].get('mujoco', 'not used')}. Simulation and estimates only. Nothing here was built or measured.", "",
             "| | "+" | ".join(names)+" |", "| --- |"+" ---: |"*len(names)]
    lines += [f"| {q} | "+" | ".join(v)+" |" for q, v in rows_of(record)]
    lines += ["", record["answer"]]
    for name, b in record["bodies"].items():
        s = b["sizing"]
        shown = [f"By calculation: {t}" for t in s["fails"]]
        unsure = [f"By calculation, for part of the range: {t}" for t in s["doubts"]]
        if "required" in b:
            (shown if b["simulated"] != "missing" else unsure).extend(f"In simulation, everything as assumed: {t}" for t in failing(b["required"]))
            near = b.get("nearby", dict(failing=[]))["failing"]
            if near:
                unsure.append(f"In simulation, with up to 1% less or more weight, {len(near)} of {b['nearby']['trials']} trials fail: {'; '.join(n['label'] for n in near[:6])}"+(f" and {len(near)-6} more" if len(near) > 6 else ""))
            bad = failing(b["cases"])
            unsure += [f"In simulation, hard case: {t}" for t in bad[:8]]+([f"and {len(bad)-8} more hard cases, all in record.json"] if len(bad) > 8 else [])
            if not b["audit"]["ok"]:
                shown.append("The model contradicts itself, so no trial counts: "+", ".join(k for k, v in b["audit"]["checks"].items() if not v["ok"]))
            if "numerics" in b and not all(v is True for n in b["numerics"] for v in n["inside"].values()):
                shown.append("The result depends on the time step or on the stiffness of the floor contact, so no trial counts")
        else:
            unsure.append("Not simulated, because sizing already rules it out")
        lines += ["", f"## {name}", ""]
        for title, rows in (("Shown to fail", shown), ("In doubt", unsure), ("Not verified", [*s["unproven"], BLIND])):
            lines += [f"**{title}**", "", *([f"- {t.rstrip('.')}." for t in rows] or ["- Nothing."]), ""]
        lines.pop()
    return "\n".join(lines)+"\n"


def only_size(ideas, out):
    """The sizing table and what each joint asks of its drive. Needs nothing but Python."""
    import draw
    studies = [size.study(size.load(w[0], w[1:])) for w in parse(ideas).values()]
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    (out/"sizes.svg").write_text(draw.svg(studies), encoding="utf-8")
    text = "\n\n".join(["# Sizing", size.table(studies)]+[size.needs_table(r) for r in studies])+"\n"
    (out/"report.md").write_text(text, encoding="utf-8")
    print(text)


def run(ideas, out, full=False, step=False, anyway=False):
    chosen = parse(ideas)
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    began = time.time()
    record = dict(schema="kibi-workbench-1", evidence="estimates and simulation only, nothing here was measured on hardware", full=full, bodies={}, inputs={}, tools={})
    studies = []
    for name, words in chosen.items():
        numbers, r = sized(words)
        studies.append(r)
        record["bodies"][name] = dict(sizing=numbers, config=r["config"])
        print(f"{name}: {numbers['verdict']} by sizing", *numbers["fails"], sep="\n    ", flush=True)
    import draw
    (out/"sizes.svg").write_text(draw.svg(studies), encoding="utf-8")
    todo = {k: w for k, w in chosen.items() if anyway or record["bodies"][k]["sizing"]["verdict"] != size.LEVELS[0]}

    import bench
    import kibi
    import mujoco
    record.update(revision=kibi.revision(), inputs={f: kibi.digest(DESIGN/f) for f in ("configs.json", "parts.json", "trials.json")}, tools=dict(mujoco=mujoco.__version__, python=sys.version.split()[0]))
    with bench.pool() as crew:
        for name, words in todo.items():
            row = simulate(crew, words, out, full)
            record["bodies"][name].update(row)
            print(f"{name}: {WORD[row['simulated']]}, {row['passed']} of {len(row['required'])} required and {row['cases_passed']} of {len(row['cases'])} hard cases, {time.time()-began:.0f} s", *failing(row["required"]), sep="\n    ", flush=True)
            if step:
                import exports
                made = exports.step(bench.ready(row["build"])[0], out/f"{kibi.tidy(name)}.step")
                record["bodies"][name]["step"] = made
                if not made["ok"]:
                    raise ValueError(f"{made['file']} does not match the model")
    record["answer"] = answer(record)
    record["compare"] = dict(ids=list(record["bodies"]), rows=[[q, *v] for q, v in rows_of(record)])
    record = json.loads(json.dumps(kibi.judge.plain(record), allow_nan=False))
    kibi.write(out/"record.json", record)
    (out/"report.md").write_text(report(record), encoding="utf-8")
    if todo:
        import replay
        made = replay.proposed(record, out, out/"Kibi.html")
        kibi.write(out/"replay-check.json", made["checks"])
        print(f"Kibi.html: {made['runs']} trials, {made['bytes']/1e6:.1f} MB")
    print(f"{out/'report.md'}, {time.time()-began:.0f} s")
    return record


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("ideas", nargs="+", metavar="IDEA", help='a configuration with changes, such as "linked look=slim". Several can also be separated by ;')
    p.add_argument("--full", action="store_true", help="every hard case and the ladder of pushes")
    p.add_argument("--size", action="store_true", help="stop after sizing, and show what each joint asks of its drive")
    p.add_argument("--step", action="store_true", help="also write STEP files")
    p.add_argument("--anyway", action="store_true", help="simulate even what sizing rules out")
    p.add_argument("--must-pass", action="store_true", help="end with an error unless every body passes all required trials and its supply is enough")
    p.add_argument("--out", type=Path, default=ENGINE.parent/"runs"/"workbench", help="folder for the results")
    a = p.parse_args(argv)
    try:
        parse(a.ideas)
    except (ValueError, TypeError) as e:
        p.error(str(e))
    if a.size:
        return only_size(a.ideas, a.out)
    record = run(a.ideas, a.out, a.full, a.step, a.anyway)
    wrong = short_of(record) if a.must_pass else []
    if wrong:
        raise SystemExit("\n".join(wrong))


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

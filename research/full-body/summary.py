"""Turn a finished run into one readable page and seal the folder with checksums.

    python summary.py RUN_FOLDER
"""
import hashlib
import json
from pathlib import Path
import sys

import kibi
import replay

MARK = {"pass": "✓", "fail": "✗", "missing": "?"}
WEAK = {"link_play_deg": ("Play in the two-servo feet, total", "°"), "lash_deg": ("Gear play in every servo, total", "°"), "servo_gain_factor": ("Servo stiffness", " × nominal"), "mass_factor": ("Mass of everything", " × nominal"),
        "floor_friction": ("Floor friction", ""), "delay_ms": ("Command delay", " ms"), "supply_v": ("Supply", " V")}


def table(head, rows, words=False):
    return ["| "+" | ".join(head)+" |", "|"+"|".join("---" if i == 0 or words else "---:" for i in range(len(head)))+"|"]+["| "+" | ".join(str(v) for v in r)+" |" for r in rows]+[""]


def passed(rows):
    return f"{sum(r['status'] == 'pass' for r in rows)}/{len(rows)}"


def what(row):
    """The gates a trial missed, with the parts that touched or the value reached."""
    if row["states"].get("complete") == "missing":
        return kibi.UNKNOWN
    out = []
    for k, s in row["states"].items():
        if s == "pass":
            continue
        if k == "stray_contact" and row["metrics"].get("stray") and row["metrics"]["fall_at_s"] is None:
            out.append("contact between "+", ".join(sorted(row["metrics"]["stray"])))
        else:
            out.append(f"{replay.NAMES[k][0].lower()} {replay.shown(row['metrics'].get(k), replay.NAMES[k][1])}" if k in replay.NAMES else k)
    fell = row["metrics"].get("fall_at_s")
    return f"falls at {fell:.1f} s" if fell is not None else "; ".join(out)


def grouped(cid, rows):
    """Failures of one design, with trials that miss the same limits for the same reason on one line."""
    seen = {}
    for r in rows:
        if r["status"] != "pass":
            seen.setdefault(what(r), []).append(r)
    return [(cid, ", ".join(r["label"] for r in g) if len(g) < 4 else f"{len(g)} of them, first {g[0]['label']}", text, f"`{g[0]['trace']}`") for text, g in seen.items()]


def edge(rows, better):
    """The last value that passes before the first that fails, walking away from nominal."""
    of = lambda status: [r["value"] for r in rows if r["status"] == status]
    good, bad, every = of("pass"), of("fail"), [r["value"] for r in rows]
    if not good:
        return "never passes" if len(bad) == len(rows) else "no evidence of a pass"
    said = lambda v: f"fails at {v:g}" if v in bad else f"no evidence at {v:g}"
    beyond = [v for v in every if v not in good and (v > min(good) if better == "low" else v < max(good))]
    if not beyond:
        text = f"passes at every value from {min(good):g} to {max(good):g}"
    elif better == "low":
        text = f"passes to {max(g for g in good if g < min(beyond)):g}, {said(min(beyond))}"
    else:
        text = f"passes down to {min(g for g in good if g > max(beyond)):g}, {said(max(beyond))}"
    return "; ".join([text]+[said(v) for v in every if v not in good and v not in beyond])


def write(folder):
    folder = Path(folder)
    full = (folder/"record.json").exists()
    record = json.loads((folder/("record.json" if full else "quick.json")).read_text(encoding="utf-8"))
    late = json.loads((folder/"challenge.json").read_text(encoding="utf-8")) if (folder/"challenge.json").exists() else None
    cs = record["candidates"]
    ids = list(cs)
    out = ["# Which legs for Kibi?", ""]
    if full:
        w = record["ranking"]["winner"]
        out += [f"**{w or 'No design'} comes first in the declared order.** {cs[w]['label']}." if w else f"**{replay.undecided(record['ranking'])}**", ""]
    else:
        out += ["A quick run. It repeats every required trial and three hard cases. It checks no clearances and ranks nothing.", ""]
    out += [f"Simulation only. Code {record['revision'][:12]}, MuJoCo {record['tools']['mujoco']}, {record['amendments']} dated changes to the experiment since it was written.", ""]
    best = record["recommended"]
    unsure = [i for i in ids if not cs[i]["audit"]["ok"]]
    if unsure:
        out += [f"**The model of {', '.join(unsure)} contradicts its own cross-checks. Ignore its trials.**", ""]
    shaky = [i for i in ids if not kibi.settled(cs[i]["numerics"])]
    if shaky:
        out += [f"**No verdict on {', '.join(shaky)}. The greeting changes too much with a finer step or another contact, or was never compared.**", ""]
    push = lambda a, b: lambda c: " / ".join(replay.pushed(c["push"], k) for k in (a, b)) if "push" in c else "not run"
    hello = lambda c: next(r for r in c["required"] if r["label"] == "hello, 20 g")["metrics"]
    fit = lambda c: ("fits" if c["fits"]["ok"] else "does not fit") if "fits" in c else "not checked"
    rows = [("Verdict", lambda c: {"pass": "feasible", "fail": "out", "missing": "no verdict"}[c["feasible"]] if full else "trials only"), ("Motors, legs / whole", lambda c: f"{c['dof']['lower']} / {c['dof']['whole']}"), ("Mass", lambda c: f"{c['mass_g']:.0f} g"), ("Foot", lambda c: f"{c['dims']['foot_mm'][0]:.0f} × {c['dims']['foot_mm'][1]:.0f} mm"),
            ("Centre of mass height", lambda c: f"{c['dims']['com_height_mm']:.0f} mm"), ("Legs, parts", lambda c: f"CA${c['cost']['lower'][1]:.0f}"), ("Whole robot, landed", lambda c: "CA${:.0f} ({:.0f}–{:.0f})".format(c["cost"]["landed"][1], c["cost"]["landed"][0], c["cost"]["landed"][2])),
            ("Drawn parts", fit), ("Required trials", lambda c: passed(c["required"])), ("Hard cases", lambda c: passed(c["adverse"]))]
    if late:
        rows += [("Fresh cases passed", lambda c: f"{late['candidates'][c['id']]['passed']}/{late['candidates'][c['id']]['total']}"), ("Fresh cases standing", lambda c: f"{late['candidates'][c['id']]['stood']}/{late['candidates'][c['id']]['total']}")]
    rows += [("First push that knocks it over, corrected / not", push("first_fall_active", "first_fall_passive")), ("Quiet within 1 s after pushes up to, corrected / not", push("smallest_active", "smallest_passive")), ("Electrical input, servos only, greeting", lambda c: replay.say(hello(c).get("electric_j"), "{:.2f} W", 1/11)), ("Mechanical output of the servos, greeting", lambda c: replay.say(hello(c).get("mechanical_j"), "{:.3f} W", 1/11)), ("Peak supply current", lambda c: replay.say(hello(c).get("supply_a"), "{:.2f} A")),
             ("Hand wobble while waving", lambda c: replay.say(c["hand_wobble_mm"], "{:.1f} mm")), ("Hardest worked motor, 10 mm bend", lambda c: replay.say(next(r for r in c["required"] if r["label"] == "bend")["metrics"].get("rated_torque"), "{:.0f}% of rated", 100))]
    out += ["## Side by side", ""]+table(["", *ids], [(n, *(f(cs[i]) for i in ids)) for n, f in rows])
    out += ["Pushes are in mN·s, in the weakest of eight directions, with and without the balance correction. Landed means parts, shipping and tax, expected with low and high. A nominal pass uses assumed play and friction.", ""]
    out += ["## What fails", ""]
    fails = [row for i in ids for g in ("required", "adverse") for row in grouped(i, cs[i][g])]
    for i in ids:
        if "fits" in cs[i] and not cs[i]["fits"]["ok"]:
            f = cs[i]["fits"]
            text = "; ".join(f"{a} and {b} overlap by {v:.1f} mm³" for a, b, v in f["rest_overlaps"][:2]) or f"{f['smallest']['a']} and {f['smallest']['b']} come within {f['smallest']['gap_mm']:.2f} mm"
            fails.append((i, "drawn parts", text, ""))
    out += table(["Design", "Trial or case", "What went wrong", "Trace"], fails, True) if fails else ["Nothing in this run.", ""]
    if late:
        out += ["## Fresh random cases", "", f"{len(late['cases'])} greetings with every uncertainty, the hand load and a push of up to 20 mN·s drawn at random. The seed is the checksum of frozen.json ({late['seed']}), so nobody could choose the cases.", ""]
        rows = []
        for i in ids:
            c, missed = late["candidates"][i], {}
            for r in c["rows"]:
                if r["states"]["complete"] != "pass":
                    missed[kibi.UNKNOWN] = missed.get(kibi.UNKNOWN, 0)+1
                    continue
                for k, v in r["states"].items():
                    if v != "pass" and r["metrics"].get("fall_at_s") is None:
                        missed[k] = missed.get(k, 0)+1
            rows.append((i, f"{c['passed']}/{c['total']}", f"{c['stood']}/{c['total']}", "; ".join(f"{replay.NAMES[k][0].lower()} {v}×" if k in replay.NAMES else f"{k} {v}×" for k, v in sorted(missed.items(), key=lambda x: -x[1])) or "nothing"))
        out += table(["Design", "Passed", "Stayed up", "Limits missed while standing"], rows, True)
    if full:
        out += ["## Where the greeting stops working", "", record["sweeps"]["note"], ""]
        shown = [i for i in record["sweeps"] if i != "note"]
        low = ("link_play_deg", "lash_deg", "mass_factor", "delay_ms")
        out += table(["One change at a time", *shown], [(WEAK[k][0]+(f" ({WEAK[k][1].strip()})" if WEAK[k][1] else ""), *("no such joint" if k == "link_play_deg" and cs[i]["build"]["lower"] != "L2" else edge(record["sweeps"][i][k], "low" if k in low else "high") for i in shown)) for k in WEAK], True)
        out += ["## Balance correction off", ""]+table(["", *ids], [("Hard cases passed with correction", *(passed(cs[i]["adverse"]) for i in ids)), ("Hard cases passed without", *(f"{cs[i]['without_balance']['passed']}/{cs[i]['without_balance']['total']}" for i in ids))])
        out += ["## Reaching forward with a weight", "", "The first limit met as the weight in the raised hand grows.", ""]
        out += table(["Design", "First limit", "At"], [(i, cs[i]["reach"]["first"]["limit"] if cs[i]["reach"]["first"] else "none up to the heaviest weight", f"{cs[i]['reach']['first']['load_g']} g" if cs[i]["reach"]["first"] else "") for i in ids], True)
    out += ["## Does the simulation itself hold up?", ""]
    rows = []
    for i in ids:
        a = cs[i]["audit"]["checks"]
        rows.append((i, f"{a['weight_on_floor']['floor_n']:.3f} / {a['weight_on_floor']['weight_n']:.3f} N", f"{a['centre']['apart_mm']:.3f} mm", f"{a['holding_torque']['apart_mNm']:.2f} mN·m", replay.say(kibi.largest(n["change"]["torso_deg"] for n in cs[i]["numerics"]), "{:.2f}°"), "no evidence" if not kibi.compared(cs[i]["numerics"]) else "yes" if all(all(n["inside"].values()) for n in cs[i]["numerics"]) else "no"))
    out += table(["Design", "Floor force / weight", "Centre of mass, CAD against physics", "Holding torque, hand calculation against physics", "Tilt change, finer steps or other contact", "Within the declared change"], rows)
    (folder/"summary.md").write_text("\n".join(out), encoding="utf-8")
    seal(folder)
    return "\n".join(out)


def seal(folder):
    folder = Path(folder)
    rows = [f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(folder)}" for p in sorted(folder.rglob("*")) if p.is_file() and p.name != "SHA256SUMS" and "shots" not in p.parts]
    (folder/"SHA256SUMS").write_text("\n".join(rows)+"\n", encoding="utf-8")


if __name__ == "__main__":
    print(write(sys.argv[1]))

"""What a body draws from its supply, and whether the supply it names can give that.

    python engine/whole-body/power.py character                       what it needs, and which known supplies could give it
    python engine/whole-body/power.py character supply=D36V50F6       check it against one supply. Ends with an error if that is too small
    python engine/whole-body/power.py character supply=D36V50F6 battery_cells=3 --try      and run the required trials on that supply

Every figure says where it comes from:

    simulated    the servo currents, from the trials and the hard cases. The motor model uses data sheet values and guessed friction
    maker        stated by the maker, in design/power.json or design/parts.json
    guess        ours
    calculated   worked out from the others
    measured     read off real hardware and entered under measured in design/power.json. There is none yet
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import json
from multiprocessing import get_context
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE.parent/"sizing") not in sys.path:
    sys.path.append(str(HERE.parent/"sizing"))
import size                     # noqa: E402

BOOK = size.POWER
QUICK = ("worn", "soft servo", "sticky", "heavy", "weak supply", "worst forward", "worst sideways", "worst lively")          # the hard cases that a short run looks at


def known(item, field):
    """(value, where it comes from). A measured value wins over the maker's and over our guess."""
    if field in item.get("measured", {}):
        return item["measured"][field], "measured"
    return item[field], "guess" if field in item.get("guess", ()) else "maker"


def curve(item, field, at):
    rows, how = known(item, field)
    return float(np.interp(at, *zip(*rows))), how


def left_out(c):
    """The modules that a drawn body leaves out, by the rule of the drawing itself."""
    import blocks
    return blocks.character().left_out(c) if c["body"] == "drawn" else set()


def pack_g(c):
    return 0. if "battery" in left_out(c) else c["battery_g"]


def loads(c):
    """Everything on the body that is not a servo, as (name, typical current, highest current, where from), in A on the line of the servos."""
    out, gone = [], left_out(c)
    for name, item in BOOK["loads"].items():
        if item["module"] in gone or name == "screens" and c["eyes"] != "screens":
            continue
        (typical, a), (peak, b) = known(item, "typical_a"), known(item, "peak_a")
        out.append((name, typical*item["count"], peak*item["count"], a if a == b else f"{a}, {b}"))
    n, a = hands(c)
    if n:
        out.append((f"{n} servo{'s'*(n > 1)} in the hands: open, and blocked", n*a["holding"], n*a["jammed"], "calculated, maker"))
    volts = rail(c)
    for part in c["add"]:
        watt = part.get("power_w", 0)
        if watt:
            out.append((part["name"], watt/volts, watt/volts, "configuration"))
    r = BOOK["reserve"]
    k = known(r, "converter")[0]*volts
    out.append((r["name"], known(r, "typical_w")[0]/k, known(r, "peak_w")[0]/k, "guess"))
    return out


def hands(c):
    """How many hands have a servo of their own, and what one of those takes in A."""
    if c["body"] != "drawn" or "hands" in left_out(c):
        return 0, {}
    import blocks
    blocks.character()                                          # makes the drawing's own modules known
    import digits
    return sum(map(digits.moves, c["hands"].values())), digits.currents()


def wrists(c):
    """How many wrists have a servo of their own. The trials turn them, so their current is among that of the servos."""
    return list(c["wrists"].values()).count("turn") if c["body"] == "drawn" else 0


def servos(c):
    return Counter({s: n for s, n in Counter(size.servo_of(c, j) for j, (n, _) in size.joints_of(c).items() for _ in range(n)).items()})


def small_stall():
    """What a blocked servo of a hand or a wrist takes in A."""
    import geared
    return geared.wrist_servo()["motor"]["stall_a"]


def rail(c):
    """The voltage that every servo of a body is rated at. They share one line."""
    return min(size.SERVOS[s]["motor"]["volts"] for s in servos(c))


def whole(run):
    """Did this trial run to its end, with a number for every current? One that broke off has currents too, but only up to there."""
    return run["states"].get("complete") == "pass" and isinstance(run.get("amps"), dict) and bool(np.isfinite(list(run["amps"].values())).all())


def needs(c, runs):
    """What the supply has to give, from the simulated trials of this body."""
    if not runs or not all(map(whole, runs)):
        raise ValueError(f"{c['name']}: no simulated trial to take the servo currents from, or one that broke off")
    top = lambda k: max(runs, key=lambda r: r["amps"][k])
    drawn = lambda k: float(top(k)["amps"][k])
    label = lambda r: r["label"]+", where it falls"*(r["states"].get("fall_tilt_deg") == "fail")
    upright = [r["amps"]["peak"] for r in runs if r["states"].get("fall_tilt_deg") != "fail"]
    spare, other = BOOK["servo_spare"]["value"], loads(c)
    typical, peak = sum(v[1] for v in other), sum(v[2] for v in other)
    burst = BOOK["burst_ms"]
    return dict(trials=len(runs), servos=dict(mean=float(np.mean([r["amps"]["mean"] for r in runs])), busy=drawn("busy"), peak=drawn("peak"), surge=drawn("surge"), busy_in=label(top("busy")), peak_in=label(top("peak")), upright=float(max(upright, default=0.))),
                loads=other, long_a=drawn("busy")*spare+typical, peak_a=drawn("peak")*spare+peak,
                stalled_a=sum(n*size.SERVOS[s]["motor"]["stall_a"] for s, n in servos(c).items())+hands(c)[0]*hands(c)[1].get("jammed", 0)+(wrists(c)*small_stall() if wrists(c) else 0),
                buffer_uF=1e6*max(0., drawn("surge")-drawn("peak"))*burst["value"]*1e-3/burst["dip_v"], volts=rail(c))


def battery(c, amps):
    """(voltage left at the supply's input when the pack is nearly empty, its full voltage) while the pack gives this current."""
    b = BOOK["battery"]
    ohm = known(b, "cell_ohm")[0]*c["battery_cells"]+known(b, "leads_ohm")[0]
    return c["battery_cells"]*known(b, "lowest_v")[0]-ohm*amps, c["battery_cells"]*known(b, "full_v")[0]


def given(c, s, amps):
    """What one supply does at this current with a nearly empty battery: its input, its output and the voltage that reaches the servos."""
    import plant
    volts, k = known(s, "volts")[0], known(s, "efficiency")[0]
    low = battery(c, 0)[0]
    for _ in range(20):                                         # the pack sags with its own current, which rises as it sags
        low = battery(c, amps*volts/k/max(low, 1.))[0]
    out = min(volts, low-curve(s, "dropout_v", amps)[0])
    return low, out, out-plant.CASE["source_ohm"]*amps


def fits(c, need, name):
    """One supply held against what a body needs: a list of (question, has, needs, ok)."""
    s = BOOK["supplies"][name]
    low, _, at_servos = given(c, s, need["peak_a"])
    full = battery(c, 0)[1]
    holds, how = curve(s, "holds_a", low)
    chest = BOOK["closed_chest"]["value"]
    v_in, volts = known(s, "input_v")[0], known(s, "volts")[0]
    limits = [size.SERVOS[n].get("input_v") or [0, size.SERVOS[n]["motor"]["volts"]] for n in servos(c)]
    return [("current for seconds, in a closed chest", f"{holds*chest:.1f} A ({how}, less our {1-chest:.0%} for the heat)", f"{need['long_a']:.1f} A", holds*chest >= need["long_a"]),
            ("highest current over 50 ms", f"{holds:.1f} A ({how})", f"{need['peak_a']:.1f} A", holds >= need["peak_a"]),
            ("voltage at the servos then, battery nearly empty", f"{at_servos:.1f} V (calculated)", f"{BOOK['lowest_v']['value']:.1f} V", at_servos >= BOOK["lowest_v"]["value"]),
            ("battery inside its input range", f"{v_in[0]:g} to {v_in[1]:g} V", f"{low:.1f} to {full:.1f} V", v_in[0] <= low and full <= v_in[1]),
            ("voltage the servos accept", f"{volts:g} V", f"{max(v[0] for v in limits):g} to {min(v[1] for v in limits):g} V", max(v[0] for v in limits) <= volts <= min(v[1] for v in limits))]


def heat(c, need, name):
    """W that a supply turns into heat, and the minutes a battery lasts, both at the average load of the trials."""
    s, b = BOOK["supplies"][name], BOOK["battery"]
    out = (need["servos"]["mean"]+sum(v[1] for v in need["loads"]))*known(s, "volts")[0]
    k = known(s, "efficiency")[0]
    return out*(1/k-1), 60*pack_g(c)*known(b, "wh_per_g")[0]*known(b, "usable")[0]*k/out


def study(c, runs):
    """All of it for one body, as plain data for reports. ok is None without a named supply, and "missing" if a trial that broke off leaves it open."""
    good = [r for r in runs if whole(r)]
    out = dict(need=needs(c, good) if good else None, supplies={}, named=c["supply"], enough=[], missing=[r["label"] for r in runs if not whole(r)])
    if not good:
        return dict(out, ok="missing")
    need = out["need"]
    amp_hours = pack_g(c)*known(BOOK["battery"], "wh_per_g")[0]/(c["battery_cells"]*known(BOOK["battery"], "middle_v")[0])
    for name, s in BOOK["supplies"].items():
        rows = fits(c, need, name)
        watt, minutes = heat(c, need, name)
        low = given(c, s, need["peak_a"])[0]
        pack = need["peak_a"]*known(s, "volts")[0]/known(s, "efficiency")[0]/low
        rows.append(("discharge of the battery", f"{known(BOOK['battery'], 'discharge_c')[0]:.0f} C (guess)", f"{pack/amp_hours:.0f} C, {pack:.1f} A from {amp_hours*1e3:.0f} mAh" if amp_hours else "no battery", not amp_hours or pack/amp_hours <= known(BOOK["battery"], "discharge_c")[0]))
        out["supplies"][name] = dict(rows=rows, ok=all(r[3] for r in rows), heat_w=round(watt, 2), minutes=round(minutes))
    out["enough"] = [n for n, r in out["supplies"].items() if r["ok"]]
    out["ok"] = None if c["supply"] is None else out["supplies"][c["supply"]]["ok"]
    if out["missing"] and out["ok"] is not False:
        out["ok"] = "missing"
    return out


def as_case(c, need, name):
    """The supply as a case for the simulator: nearly empty battery, dropout, wires, and a current limit less what everything else takes."""
    s = BOOK["supplies"][name]
    other = sum(v[2] for v in need["loads"])
    low, _, one = given(c, s, need["peak_a"])
    _, _, none = given(c, s, other)
    holds = curve(s, "holds_a", low)[0]
    ohm = max((none-one)/max(need["peak_a"]-other, .1), .01)
    return dict(supply_v=round(none*6./need["volts"], 3), source_ohm=round(ohm, 3), limit_a=round(max(holds-other, .1), 2))


def headline(found):
    """One line for the comparison of several bodies."""
    n = found["need"]
    if not n:
        return "unknown, no trial ran to its end"
    text = f"{n['long_a']:.1f} A for long, {n['peak_a']:.1f} A at most"
    if found["ok"] == "missing":
        return f"{text}, but {len(found['missing'])} trials broke off, so it may be more"
    if found["named"]:
        return f"{text}. {found['named']} {'is enough' if found['ok'] else 'is TOO SMALL'}"
    return f"{text}. No supply chosen, enough: {', '.join(found['enough']) or 'none of those known'}"


def says(found):
    """The last line of the report."""
    if found["ok"] is None:
        return "No supply is chosen in design/configs.json (supply)."
    if found["ok"] == "missing":
        return f"No verdict, because trials broke off: {', '.join(found['missing'])}."
    return found["named"]+(" is enough." if found["ok"] else " is not enough.")


def tell(c, found):
    if not found["need"]:
        return print(f"{c['name']}: {says(found)}")
    n, s = found["need"], found["need"]["servos"]
    print(f"{c['name']}: {sum(servos(c).values())} servos ({', '.join(f'{k} {v}' for v, k in servos(c).items())}){f' and {wrists(c)} small ones in the wrists' if wrists(c) else ''} on one {n['volts']:g} V line, {c['battery_cells']} cells in a row, {pack_g(c):g} g\n")
    print(f"{'':46} {'for seconds':>12} {'at most':>9}   where from")
    print(f"{'servos, in ' + str(n['trials']) + ' trials':46} {s['busy']:10.2f} A {s['peak']:7.2f} A   simulated: {s['busy_in']}; {s['peak_in']}")
    spare = BOOK["servo_spare"]["value"]-1
    print(f"{f'   and {spare:.0%} until a servo has been measured':46} {s['busy']*spare:10.2f} A {s['peak']*spare:7.2f} A   guess")
    for name, typical, peak, how in n["loads"]:
        print(f"{name:46} {typical:10.2f} A {peak:7.2f} A   {how}")
    print(f"{'the supply has to give':46} {n['long_a']:10.2f} A {n['peak_a']:7.2f} A   calculated\n")
    print(f"The most the servos take in a trial without a fall: {s['upright']:.2f} A (simulated).")
    print(f"Average over a trial {s['mean']:.1f} A for the servos. Shortest spike {s['surge']:.1f} A, which takes about {n['buffer_uF']:.0f} uF next to the servos (simulated, calculated).")
    print(f"All servos stalled at once: {n['stalled_a']:.0f} A (maker). No supply here gives that, so it has to limit its current, and a fuse protects the wires.")
    for name, r in found["supplies"].items():
        print(f"\n{BOOK['supplies'][name]['name']}: {'enough' if r['ok'] else 'TOO SMALL OR UNSUITABLE'}. Turns {r['heat_w']:.1f} W into heat, and a charge lasts about {r['minutes']} minutes of trials (calculated)")
        for what, has, want, ok in r["rows"]:
            print(f"   {'ok   ' if ok else 'WRONG'} {what}: {has}, needs {want}")
    print(f"\n{says(found)} Nothing here was measured.")


def main(argv=None):
    import bench
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("config", nargs="+", metavar="CONFIG")
    p.add_argument("--full", action="store_true", help="look at every hard case")
    p.add_argument("--try", dest="run", action="store_true", help="also run the required trials on the named supply")
    p.add_argument("--json", type=Path, help="save what was found")
    a = p.parse_args(argv)
    c = size.load(a.config[0], a.config[1:])
    if a.run and not c["supply"]:
        p.error("--try needs supply=NAME")
    build = dict(config=a.config)
    robot, _ = bench.ready(build)
    exp = robot.exp
    cases = {k: v for k, v in exp["cases"].items() if k != "nominal" and (a.full or k in QUICK)}
    hello, offer = max(exp["trials"]["hello"]["right_hand_g"]), exp["trials"]["offer"]["cup_g"]
    jobs = bench.required(build, exp=exp)+[dict(build=build, trial=t, label=f"{t}, {n}", case_name=n, case={**v, **more}) for n, v in cases.items() for t, more in (("hello", dict(hand_load_g=hello)), ("offer", dict(cup_g=offer)))]
    with ProcessPoolExecutor(bench.workers(), mp_context=get_context("spawn")) as crew:
        found = study(c, bench.run([dict(j, gaps=False) for j in jobs], crew))
        tell(c, found)
        good = found["ok"] in (None, True)
        if a.run and found["need"]:
            case = as_case(c, found["need"], c["supply"])
            rows = bench.run([dict(j, gaps=False, case={**(j.get("case") or {}), **case}) for j in bench.required(build, exp=exp)], crew)
            limited = {"pass": 0, "not": []}
            for r in rows:
                bad = [k for k, v in r["states"].items() if v != "pass" and k not in ("head_gap_mm", "body_gap_mm")]
                limited["pass"] += not bad
                limited["not"] += [f"{r['label']} ({', '.join(bad)})"]*bool(bad)
            found["tried"] = dict(case=case, passed=limited["pass"], of=len(rows), failing=limited["not"], lowest_v=min((r["metrics"]["lowest_v"] for r in rows if whole(r)), default=0.))
            print(f"\nThe required trials on {c['supply']}, {case['supply_v']} V behind {case['source_ohm']} ohm and at most {case['limit_a']} A for the servos (simulated): {limited['pass']} of {len(rows)} pass, lowest voltage {found['tried']['lowest_v']:.1f} V")
            for text in limited["not"]:
                print("   fails:", text)
            good &= not limited["not"]
    if a.json:
        a.json.parent.mkdir(parents=True, exist_ok=True)
        a.json.write_text(json.dumps(found, indent=1, default=float)+"\n", encoding="utf-8")
    if not good:
        raise SystemExit(f"{c['name']}: {c['supply']} does not fit this body." if found["ok"] is False else f"{c['name']}: {says(found)}" if found["ok"] == "missing" else f"{c['name']}: a required trial fails on {c['supply']}.")


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

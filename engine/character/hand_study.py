"""Compares every hand of design/hands/candidates.json by the same rules, and writes design/hands/study.json and the table in design/hands/README.md.

    python engine/character/hand_study.py             work everything out and say whether the files still fit
    python engine/character/hand_study.py --write     write them

First the gates of requirements.json, then, among those that pass, who is better at anything without being worse at something else.
Sizes and weights of drawn hands are measured on the drawing. For the others there are only sums or lower bounds, and the table says so.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
from multiprocessing import get_context
import os
from pathlib import Path
import sys

import numpy as np

import body                     # noqa: E402  puts the other folders on the path
import digits
from mechanism import NOMINAL, PARTS, RANGES, RULES, Hand, corners

DESIGN = Path(__file__).resolve().parents[2]/"design"
BOOK = json.loads((DESIGN/"hands"/"candidates.json").read_text(encoding="utf-8"))
CAD = json.loads((DESIGN/"parts.json").read_text(encoding="utf-8"))["usd_cad"]
GATES, BOUND = {k: v for k, v in RULES["gates"].items()}, BOOK["bounds"]
OUT, READ = DESIGN/"hands"/"study.json", DESIGN/"hands"/"README.md"
MARKS = "<!-- table: begin -->", "<!-- table: end -->"


def measured(kind):
    """Weight and size of one right hand on the drawing, in g and mm. Without the forearm shell, which belongs to the arm."""
    import robot as rb
    import trimesh
    robot = body.build(["character", f"hands={kind}"])
    rows = [r for r in body.solids(robot) if r.module == "hands" and digits.carrier(r.link) == "right_forearm" and r.kind != "cosmetic"]
    out = dict(mass_g=sum(r.mass for r in rows), printed=sum(r.kind == "designed" for r in rows), parts=len(rows), printed_g=sum(r.mass for r in rows if r.kind == "designed"))
    span = {}
    for name, turn in (("closed", digits.CLOSED), ("open", digits.OPEN)) if digits.moves(kind) else (("closed", None),):
        body_ = robot if turn is None else body.hands_at(robot, turn)
        f = rb.frames(body_, rb.rest(body_))
        R, p = f["right_forearm"]
        top = p+R@np.array([0, 0, body_.dims["tip"][1][2]-digits.SPEC["interface"]["palm_z"]])
        meshes = []
        for r in rows:
            q, o = f[r.link]
            meshes.append(trimesh.Trimesh((np.asarray(r.mesh[0])@q.T+o-top)@R, r.mesh[1], process=False))
        span[name] = meshes
    whole = trimesh.util.concatenate(span["closed"])
    straight = trimesh.util.concatenate(span.get("open", span["closed"]))
    below = whole.vertices[whole.vertices[:, 2] < digits.SPEC["interface"]["shell_end"]]
    # Palm to back: along lines through the middle of the palm. The middle one of them, so that a curled finger or the thumb in front of one does not count.
    thick = []
    for y in (-8., -4., 0., 4., 8.):
        hit = through(straight.triangles, y, -19.)
        if len(hit):
            thick.append(float(np.ptp(hit)))
    return dict(out, thickness_mm=float(np.median(thick)), deepest_mm=float(np.ptp(below[:, 0])), width_mm=float(np.ptp(below[:, 1])), visible_length_mm=float(digits.SPEC["interface"]["shell_end"]-straight.vertices[:, 2].min()))


def through(triangles, y, z):
    """Every x at which a line along x passes through a triangle."""
    a, u, v = triangles[:, 0], triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0]
    d = u[:, 1]*v[:, 2]-u[:, 2]*v[:, 1]
    flat = np.abs(d) < 1e-12
    d = np.where(flat, 1., d)
    p, q = ((y-a[:, 1])*v[:, 2]-(z-a[:, 2])*v[:, 1])/d, (u[:, 1]*(z-a[:, 2])-u[:, 2]*(y-a[:, 1]))/d
    on = ~flat & (p >= 0) & (q >= 0) & (p+q <= 1)
    return a[on, 0]+p[on]*u[on, 0]+q[on]*v[on, 0]


def retention(job):
    """Friction that is there over friction that is needed, for the rod and one set of assumptions."""
    servo, a = job
    rod = RULES["props"]["rod"]
    a = dict(a)
    mu = a.pop("prop_friction", NOMINAL["prop_friction"])
    return mu/Hand(servo=servo, **a).needed_friction(rod["size"][0], rod["mass_g"], steps=12)[0]


def flexure(inputs, which):
    """Torque in N mm that one bending joint of TPU takes, for each deg it is bent."""
    e, (b, t, l) = inputs["modulus_mpa"][which], inputs["strip_mm"]
    return e*b*t**3/12/l*math.pi/180


def forces(c, crew=None):
    """What the servo and the springs do, nominal and over every mix of the uncertainties."""
    servo = PARTS["servos"][c["servo"]]
    base, mixes = Hand(servo=c["servo"]), [Hand(servo=c["servo"], **a) for a in corners()]
    hold, worst, pull = base.share(), max(h.share() for h in mixes), max(h.share(1) for h in mixes)
    spare = servo["travel_deg"]/2-max(digits.OPEN, -digits.POINT)
    tip = [float(np.linalg.norm(base.points(0)[2]-base.points(base.close)[2]))][0]
    out = dict(tip_travel_mm=tip, travel_spare_deg=spare)
    if c["closes"] == "servo":
        # The servo closes against springs that open, and presses with all it has until something tells it to stop. Nothing does.
        up = c["inputs"]["opening_torque"]
        arm, drum = base.arm["index"], base.drum
        need = lambda t, a: (2*t/arm*drum*(1+a["tendon_friction"]*2)+2*2.45/arm*drum)/servo["rated"]/a["servo_torque"]       # the same grip as the springs of the drawn hand give
        stall = servo["stall"]/drum*arm/18.                     # N at one fingertip, with every other finger at its stop
        return dict(out, hold_share=need(up[1], NOMINAL), hold_worst=need(up[2], dict(NOMINAL, tendon_friction=RANGES["tendon_friction"][2], servo_torque=.8)), pull_worst=None, retain=None, retain_worst=None, touch_n=stall, open_by_hand_n=None, close_s=servo_time(servo, digits.OPEN),
                    one_failure="a servo or controller that hangs keeps squeezing, and may keep hold of somebody", holds_without_power="no: opens, or stays wherever the gears stop it")
    if c["joints"] == "flexures":
        # Springs now also have to bend the joints shut, and the servo has to beat springs that much stronger.
        f = digits.F
        bend = [flexure(c["inputs"], i)*(f["close_deg"]+float(np.degrees(base.outer(base.close)))*1.3) for i in range(3)]
        strong = [(float(base.closing(base.close, "index"))+b)/float(base.closing(base.close, "index")) for b in bend]
        out.update(hold_share=hold*strong[1], hold_worst=worst*strong[2], pull_worst=pull*strong[2])
    else:
        out.update(hold_share=hold, hold_worst=worst, pull_worst=pull)
    jobs = [(c["servo"], a) for a in corners(["prop_friction", "tendon_friction", "hinge_friction", "spring_rate", "spring_preload_mm", "print_mm"])]
    kept = list((crew.map if crew else map)(retention, [(c["servo"], {}), *jobs]))
    grip = float(base.closing(base.close, "index"))
    tips = [h.touch(0.01+k*base.close) for h in mixes for k in (0., .5, 1.)]
    return dict(out, retain=kept[0], retain_worst=min(kept[1:]), touch_n=max(tips), open_by_hand_n=max(h.closing(q, "index")*(1+h.a["hinge_friction"])/18. for h in mixes for q in (0., base.close/2, base.close))*1.6, close_s=servo_time(servo, digits.OPEN), spring_mNm=grip,
                one_failure="harmless: a finger falls shut or stays shut with the push of its spring", holds_without_power="yes, with the springs")


def servo_time(servo, deg):
    """The least time a servo needs for a way, without a load: the springs drive the hand shut, so the servo only has to keep out of the way."""
    return deg/(servo["rpm"]*6)


def cost(c, kind, drawn):
    """CA$ for one hand: whole packs, as somebody has to buy them for the first hand, and only what goes into it."""
    small, springs = {k: v for k, v in PARTS["small"].items() if k != "note"}, PARTS["springs"]
    if not c["servos"]:
        pack = part = .6+(1. if kind == "cradle" else 0.)       # plastic, and two screws
        return dict(first_cad=round(pack*CAD, 1), parts_cad=round(part*CAD, 1))
    servo = PARTS["servos"][c["servo"]]["usd"]
    pack = c["servos"]*(servo+PARTS["electronics"]["power"]["usd"]/2)+sum(v["usd"] for v in small.values())+springs["soft"]["usd"]+springs["thumb"]["usd"]
    part = c["servos"]*(servo+1)+2.5+springs["soft"]["usd"]*2/springs["soft"]["pack"]+springs["thumb"]["usd"]/springs["thumb"]["pack"]
    return dict(first_cad=round(pack*CAD, 1), parts_cad=round(part*CAD, 1))


def judge(name, c, m):
    """Every gate as (has, wants, ok). None means that nobody can say yet."""
    g, rows = GATES, {}

    def row(key, has, ok, wants):
        rows[key] = dict(has=has if has is None or isinstance(has, str) else round(float(has), 3), wants=wants, ok=None if has is None else bool(ok))
    row("socket", "changed" if c.get("beside_socket") else "unchanged", not c.get("beside_socket"), "unchanged")
    row("added_mass_g", m["added_mass_g"], m["added_mass_g"] <= g["added_mass_g"]["max"], f"at most {g['added_mass_g']['max']}")
    for k in ("thickness_mm", "width_mm", "visible_length_mm"):
        row(k, m.get(k), m.get(k) is not None and m[k] <= g[k]["max"]+1e-6, f"at most {g[k]['max']}")
    row("tip_travel_mm", m.get("tip_travel_mm", 0.), m.get("tip_travel_mm", 0.) >= g["tip_travel_mm"]["min"], f"at least {g['tip_travel_mm']['min']}")
    if c["servos"]:
        row("hold_share", m["hold_share"], m["hold_share"] <= g["hold_share"]["max"], f"at most {g['hold_share']['max']}")
        row("hold_share, worst mix", m["hold_worst"], m["hold_worst"] <= g["hold_share"]["worst"], f"at most {g['hold_share']['worst']}")
        row("travel_spare_deg", m["travel_spare_deg"], m["travel_spare_deg"] >= g["travel_spare_deg"]["min"]-1e-9, f"at least {g['travel_spare_deg']['min']}")
        row("retain_safety", m["retain"], m["retain"] is not None and m["retain"] >= g["retain_safety"]["min"], f"at least {g['retain_safety']['min']}")
        row("retain_safety, worst mix", m["retain_worst"], m["retain_worst"] is not None and m["retain_worst"] >= g["retain_safety"]["worst"], f"at least {g['retain_safety']['worst']}")
        row("touch_force_n", m["touch_n"], m["touch_n"] <= g["touch_force_n"]["max"], f"at most {g['touch_force_n']['max']}")
        row("manual_open_n", m["open_by_hand_n"], m["open_by_hand_n"] is not None and m["open_by_hand_n"] <= g["manual_open_n"]["max"], f"at most {g['manual_open_n']['max']}")
        row("close_time_s", m["close_s"], m["close_s"] <= g["close_time_s"]["max"], f"at most {g['close_time_s']['max']}")
        row("one_failure", m["one_failure"], m["one_failure"].startswith("harmless"), "harmless")
    return rows


def worked_out(name, c, drawn, crew):
    """All figures of one candidate."""
    kind = name if c["how"] == "drawn" else "one"
    d, z = drawn[kind], drawn["mitten"]["mass_g"]
    m = {k: d[k] for k in ("mass_g", "printed", "parts", "thickness_mm", "deepest_mm", "width_mm", "visible_length_mm")}
    if c["servos"]:
        s, one = PARTS["servos"][c["servo"]], PARTS["servos"]["FS0307"]
        m.update(forces(c, crew))
        if c["how"] != "drawn":
            m["mass_g"] = d["mass_g"]+s["mass_g"]-one["mass_g"]+(c["servos"]-1)*(s["mass_g"]+BOUND["drive_g"])
            if not c.get("beside_socket"):
                side = min(s["size_mm"])
                m["thickness_mm"] = max(d["thickness_mm"]+side-min(one["size_mm"]), min(c["servos"], 2)*side+BOUND["around_servos_mm"])         # more than two do not even fit beside each other
        if c.get("beside_socket"):
            m["misfit"] = f"the servo is {min(s['size_mm']):g} mm thick and the forearm has {BOUND['forearm_room_mm'][0]:g} to {BOUND['forearm_room_mm'][1]:g} mm beside the socket"
        if c["servos"] > 2:
            volume = c["servos"]*np.prod(s["size_mm"])/1e3
            palm = np.prod([np.ptp(digits.SPEC["palm"]["x"]), np.ptp(digits.SPEC["palm"]["y"]), digits.SPEC["palm"]["top"]-digits.SPEC["palm"]["low"]])/1e3
            m["misfit"] = f"the servos alone fill {volume:.0f} cm3, and the whole palm has {palm:.0f}"
        m.update(amps_blocked=c["servos"]*s["motor"]["stall_a"], amps_holding=c["servos"]*digits.currents()["holding"] if c["servo"] == "FS0307" else None)
    else:
        m.update(tip_travel_mm=0., amps_blocked=0., amps_holding=0.)
    w = BOOK["work"]
    m["added_mass_g"] = m["mass_g"]-z
    m["hours"] = w[name] if name in w else w["servo_hand"]+(c["servos"]-1)*w["each_further_servo"]
    m.update(cost(c, name, d))
    gates = judge(name, c, m)
    failed = [k for k, v in gates.items() if v["ok"] is False]+(["does not fit"] if "misfit" in m else [])
    clean = {k: round(v, 3) if isinstance(v, float) else v for k, v in m.items()}
    return dict(family=c["family"], how=c["how"], says=c["says"], gestures=c["gestures"], numbers=clean, gates=gates, failed=failed, open=[k for k, v in gates.items() if v["ok"] is None])


def better(a, b):
    """Is a at least as good as b in everything that is weighed, and better in something?"""
    key = lambda r: (len(r["gestures"]) if r["numbers"]["tip_travel_mm"] else 0, r["numbers"].get("retain") or 0, -r["numbers"]["added_mass_g"], -r["numbers"]["parts_cad"], -r["numbers"]["hours"], -r["numbers"]["amps_blocked"])
    x, y = key(a), key(b)
    return all(p >= q for p, q in zip(x, y)) and x != y


def study():
    kinds = [n for n, c in BOOK["candidates"].items() if c["how"] == "drawn"]
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1), mp_context=get_context("spawn")) as crew:
        drawn = dict(zip(kinds, crew.map(measured, kinds)))
        found = {n: worked_out(n, c, drawn, crew) for n, c in BOOK["candidates"].items()}
    # A hand without a motor cannot pass the gate on movement. It is judged on the others, because it is what one gives up movement for.
    still = lambda r: [k for k in r["failed"] if k != "tip_travel_mm"]
    moving = {n: r for n, r in found.items() if r["numbers"]["tip_travel_mm"] and not r["failed"]}
    fixed = {n: r for n, r in found.items() if not r["numbers"]["tip_travel_mm"] and not still(r)}
    for n, r in found.items():
        among = moving if n in moving else fixed if n in fixed else {}
        r["best_of_its_kind"] = n in among and not any(better(o, r) for k, o in among.items() if k != n)
        r["verdict"] = "the hand to compare with: cannot move" if n == "mitten" else ("ruled out by "+", ".join(r["failed"])) if n not in moving and n not in fixed else ("moves and passes every gate" if n in moving else "cannot move, passes every other gate")
    return dict(note="Written by engine/character/hand_study.py. Do not edit.", usd_cad=CAD, uncertainty=RANGES, candidates=found)


WORDS = {"socket": "needs another socket", "added_mass_g": "too heavy", "thickness_mm": "too thick", "width_mm": "too wide", "visible_length_mm": "too long", "tip_travel_mm": "does not move", "hold_share": "servo too weak", "hold_share, worst mix": "servo too weak in the worst mix",
         "travel_spare_deg": "no travel left", "retain_safety": "lets go", "retain_safety, worst mix": "lets go in the worst mix", "touch_force_n": "pushes too hard", "manual_open_n": "cannot be opened by hand", "close_time_s": "too slow", "one_failure": "one fault makes it hold on", "does not fit": "does not fit"}


def table(s):
    """The same as a table for people."""
    def verdict(r):
        if not r["verdict"].startswith("ruled out"):
            return {"moves and passes every gate": "**moves, passes every limit**", "cannot move, passes every other gate": "cannot move, passes the rest"}.get(r["verdict"], r["verdict"])
        bad = [k for k in r["failed"] if not (k == "hold_share, worst mix" and "hold_share" in r["failed"])]
        return "fails: "+", ".join(WORDS[k] for k in bad)
    say = lambda v, f="{:.1f}": "–" if v is None else f.format(v)
    lines = ["| Hand | Known from | More than the mitten | Palm to back | Servo holds with, of rated (worst mix) | Keeps a 14 mm rod with (worst mix) | Blocked | Parts, first hand | Verdict |", "|---|---|--:|--:|--:|--:|--:|--:|---|"]
    last = None
    for n, r in s["candidates"].items():
        m = r["numbers"]
        if r["family"] != last:
            last = r["family"]
            lines.append(f"| **{last}** | | | | | | | | |")
        share = f"{m['hold_share']:.0%} ({m['hold_worst']:.0%})" if "hold_share" in m else "–"
        kept = f"{m['retain']:.1f}× ({m['retain_worst']:.1f}×)" if m.get("retain") else "–"
        lines.append(f"| {n} | {dict(drawn='CAD', sums='sums', bound='lower bound')[r['how']]} | {m['added_mass_g']:+.1f} g | {say(m['thickness_mm'])} mm | {share} | {kept} | {m['amps_blocked']:.1f} A | CA${m['parts_cad']:.0f}, CA${m['first_cad']:.0f} | {verdict(r)}{'. ' + m['misfit'][0].upper()+m['misfit'][1:] if 'misfit' in m else ''} |")
    return "\n".join(lines)


def same(a, b, path=""):
    """Where two results differ by more than rounding does."""
    if isinstance(a, dict) and isinstance(b, dict):
        return [x for k in sorted(set(a) | set(b)) for x in (same(a[k], b[k], f"{path}/{k}") if k in a and k in b else [f"{path}/{k}"])]
    if isinstance(a, (int, float)) and isinstance(b, (int, float)) and not isinstance(a, bool):
        return [] if abs(a-b) <= .02*max(1., abs(a)) else [f"{path}: {a} and {b}"]
    if isinstance(a, list) and isinstance(b, list) and len(a) == len(b):
        return [x for i, (p, q) in enumerate(zip(a, b)) for x in same(p, q, f"{path}/{i}")]
    return [] if a == b else [f"{path}: {a} and {b}"]


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--write", action="store_true")
    a = p.parse_args(argv)
    s = json.loads(json.dumps(study(), default=float))
    print(table(s))
    if a.write:
        OUT.write_text(json.dumps(s, indent=1)+"\n", encoding="utf-8")
        if READ.exists():
            text = READ.read_text(encoding="utf-8")
            head, rest = text.split(MARKS[0])
            READ.write_text(head+MARKS[0]+"\n"+table(s)+"\n"+MARKS[1]+rest.split(MARKS[1])[1], encoding="utf-8")
        return
    odd = same(json.loads(OUT.read_text(encoding="utf-8")), s) if OUT.exists() else ["there is no study.json yet"]
    if odd:
        raise SystemExit("study.json is out of date. Run again with --write.\n"+"\n".join(odd[:20]))
    print("study.json still fits.")


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

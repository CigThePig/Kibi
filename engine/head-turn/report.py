"""Turn one finished run into tables, a summary, a figure and the offline review."""
import csv
import json
from html import escape

import numpy as np

import search as se

NAMES = dict(recommendation="Recommended", baseline="Baseline", near_failure="Nearest failure",
             timing_alone="Timing alone", mechanical_alone="Shape alone, no delay", least_modified="Least modified",
             fastest="Fastest", largest_margin="Largest margin", runner_up="Runner-up")
PARTS = {"head-arm": "head and arm", "head-cover": "head and shoulder cover", "ear-arm": "ear and arm",
         "ear-cover": "ear and shoulder cover", "cable-arm": "cable and arm", "cable-cover": "cable and shoulder cover"}


def write_csv(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, list(rows[0]), lineterminator="\n")
        writer.writeheader()
        for row in rows:
            writer.writerow({k: f"{v:.6f}" if isinstance(v, (float, np.floating)) else v for k, v in row.items()})


def mm(value, digits=2):
    return f"{value:.{digits}f}".replace("-", "−")


def change(row, spec, short=False):
    """Say what is different from the reference, in the order a person would build it."""
    ref, parts = spec["reference"], []
    r = row["relief_mm"]
    if r:
        wide = r*spec["relief"]["width_per_depth"]
        parts.append(f"{r:g} mm cut" if short else f"a cut {r:g} mm deep and {wide:g} mm wide under each side of the head")
    d = row["edge_mm"]-ref["edge_mm"]
    if d:
        parts.append(f"head {abs(d):g} mm {'higher' if d > 0 else 'lower'}")
    d = ref["overhang_mm"]-row["overhang_mm"]
    if d:
        parts.append(f"shoulders {abs(d):g} mm {'further out' if d > 0 else 'further in'} each side")
    return ", ".join(parts) or ("no shape change" if short else "no shape change")


def roles_of(record, name):
    roles = record["shortlist"]["roles"]
    return [label for k, label in NAMES.items() if roles.get(k) == name]


RESULT = {"pass": "passes", "fail": "fails", "unresolved": "stays unresolved"}
SUPPORTED = "supported in this model"
CHECKS = dict(search="the first search", reserved_gesture="the unseen gesture", error_ranges="the full error ranges",
              reserved_error_ranges="the full error ranges on the unseen gesture", mujoco="MuJoCo", cadquery="CadQuery", mango="Mango")


def listed(items):
    return " and ".join([", ".join(items[:-1]), items[-1]] if len(items) > 1 else items)


def answer(record):
    """Only a finalist whose every check passed earns an affirmative headline."""
    spec, best = record["inputs"], record["shortlist"]["roles"]["recommendation"]
    target = spec["limits"]["minimum_gap_mm"]
    if not best:
        row = record["finalists"][record["lead"]]["row"]
        close = f"The closest candidate is {record['lead']}, with a worst gap of {mm(row['gap_mm'])} mm. "
        if row["status"] == "unresolved":
            return "No tested design is shown to clear the target.", close+(
                "That is too close to the target for the numerical precision, so it stays unresolved.")
        return "No tested design clears the target.", close+f"It would need {mm(target-row['gap_mm'])} mm more."
    f = record["finalists"][best]
    row, state, parts = f["row"], f["verification"]["overall"], f["verification"]["parts"]
    found = lambda value: listed([CHECKS[k] for k, v in parts.items() if v == value])
    shape = f"{change(row, spec, True)} at {row['delay_ms']} ms"
    if state in ("fails in this model", "unresolved"):
        left = min((v["row"] for v in record["finalists"].values() if v["verification"]["overall"] == SUPPORTED),
                   key=lambda r: (r["delay_ms"], r["change_steps"], r["id"]), default=None)
        held = f["reserved"]["bare"]
        first = f"The rule chose {shape} before the unseen gesture was scored. "
        if state == "unresolved":
            first += f"These checks came too close to the target to decide: {found('unresolved')}. "
        elif held["status"] == "fail":
            first += f"It then {'overlapped by' if held['gap_mm'] < 0 else 'kept only'} {mm(abs(held['gap_mm']))} mm there. "
        else:
            first += f"It then failed {found('fail')}. "
        rest = (f"Of the saved shortlist, {change(left, spec, True)} at {left['delay_ms']} ms passes every check."
                if left else "No design on the saved shortlist has passed every check.")
        return ("Not proven. The leading design failed a later check." if state != "unresolved" else
                "Not proven. A later check of the leading design is unresolved."), first+rest
    least = min(row["lower_mm"], f["reserved"]["bare"]["lower_mm"])
    keeps = f"keeps at least {mm(np.floor(least*100)/100)} mm between the {PARTS[row['pair']]} in every tested error case"
    if state == "incomplete evidence":
        return "Not fully checked. This run skipped some checks.", (
            f"The leading design so far is {shape}. It {keeps}, but still needs {found('not run')}. "
            "It counts as supported only when every check has run and passed.")
    if state != SUPPORTED:
        raise ValueError(f"No headline exists for the state {state!r}")
    if row["delay_ms"] == 0:
        lead = "Yes, in this model Kibi can turn and wave together."
    else:
        lead = f"Not together. The shortest supported delay is {row['delay_ms']} ms."
    text = change(row, spec)
    text = text[0].upper()+text[1:]
    return lead, f"{text}{',' if ', ' in text else ''} {keeps}, on the original wave and an unseen one. The target is {target} mm."


def story(record):
    """Reasons, costs and open failures, taken from the saved results."""
    spec, r = record["inputs"], record["shortlist"]["roles"]
    get = lambda role: record["finalists"][r[role]] if r.get(role) else None
    lead = record["finalists"][record["lead"]]
    row, base, near = lead["row"], get("baseline"), get("near_failure")
    why, cost, fails = [], [], []
    b = base["row"]
    why.append(f"Without a change, the {PARTS[b['pair']]} {'overlap by '+mm(-b['gap_mm']) if b['gap_mm'] < 0 else 'come within '+mm(b['gap_mm'])}"
               f" mm at {b['time_s']:.2f} s when both peak together.")
    if r["recommendation"]:
        t = get("timing_alone")["row"]
        if t["status"] == "pass":
            held = get("timing_alone")["reserved"]["bare"]
            why.append(f"Timing alone needs a {t['delay_ms']} ms delay under the same checks. On the unseen gesture it keeps "
                       f"{mm(held['gap_mm'])} mm and {RESULT[held['status']]}.")
        m = record["mechanical_designs"]
        why.append(f"{m['passing_at_zero_delay'] or 'None'} of {m['total']} shapes pass{'' if m['passing_at_zero_delay'] != 1 else 'es'} the original wave with no delay. "
                   f"This one uses {row['change_steps']:g} grid step{'s' if row['change_steps'] != 1 else ''} of change.")
    span, height, cut = row["span_change_mm"], row["height_change_mm"], row["removed_mm3"]
    cost.append(f"{cut:.0f} mm³ leaves the underside of the head, half on each side. What sits behind it is unknown."
                if cut else "No material leaves the head.")
    cost.append(f"Height changes by {mm(height, 0)} mm and shoulder span by {mm(span, 0)} mm." if span or height
                else "Height, shoulder span, reach, turn angle and gesture speed stay the same.")
    if near and near["row"]["status"] != "pass":
        n = near["row"]
        fails.append(f"{change(n, spec, True).capitalize()} at {n['delay_ms']} ms {'overlaps by' if n['gap_mm'] < 0 else 'leaves'} {mm(abs(n['gap_mm']))} mm. "
                     +(f"It misses the target by {mm(spec['limits']['minimum_gap_mm']-n['gap_mm'])} mm." if n["status"] == "fail"
                       else "That is too close to the target to decide."))
    need = record["smallest_relief_at_zero_delay_mm"]
    if need["wave"]:
        fails.append(f"With nothing else changed, the cut must be about {need['wave']:.1f} mm deep to pass the first wave with no delay"
                     +(f" and {need['reserved']:.1f} mm for the unseen gesture." if need["reserved"] else "."))
    spare = [v["extra_arm_deg"] for v in record["breakeven"].values()]
    if None not in spare:
        few = np.floor(min(spare)*10)/10
        fails.append(f"An arm {f'{few:.1f}°' if few else 'less than 0.1°'} higher than every tested case would use up the remaining margin. That is a peak near {min(v['arm_limit_deg'] for v in record['breakeven'].values()):.0f}°.")
    drift = [v["arm_plane_offset"]["allowed_mm"] for v in record["breakeven"].values()]
    if None not in drift:
        fails.append(f"The model never lets the arm drift forward or back. About {np.floor(min(drift)*10)/10:.1f} mm of drift would also use it up."
                     if min(drift) < 8 else "Moving the arm 8 mm forward or back does not break the target.")
    held = lead["reserved"]["bare"]
    fails.append(f"On the unseen gesture this design keeps {mm(held['gap_mm'])} mm and "
                 f"{RESULT[held['status']]}.")
    return dict(why=why, cost=cost, limits=fails)


def summary(record):
    spec, (lead, text) = record["inputs"], answer(record)
    lines = [f"## {lead}", "", text, "",
             "Smallest gap in mm across every error case. Negative values are overlap.", "",
             "|Role|Shape|Delay|Nominal|Worst|Lower bound|Unseen gesture|Evidence|", "|---|---|---:|---:|---:|---:|---:|---|"]
    order = ("baseline", "recommendation", "near_failure", "timing_alone", "largest_margin", "runner_up")
    seen = set()
    for role in order:
        name = record["shortlist"]["roles"].get(role)
        if not name or name in seen:
            continue
        seen.add(name)
        f = record["finalists"][name]
        r = f["row"]
        lines.append(f"|{' / '.join(roles_of(record, name))}|{change(r, spec, True)}|{r['delay_ms']} ms|{mm(r['nominal_gap_mm'])}|"
                     f"{mm(r['gap_mm'])}|{mm(np.floor(r['lower_mm']*1000)/1000, 3)}|{mm(f['reserved']['bare']['gap_mm'])}|{f['verification']['overall']}|")
    apart = record["finalists"][record["lead"]]["peaks"]
    lines += ["", f"The schedule puts the leading head peak {apart['synthetic']['separation_ms']:+d} ms from the arm peak on the synthetic replay and "
              f"{apart['prediction']['separation_ms']:+d} ms on the prediction, where the arm stays within 0.5° of its peak from "
              f"{apart['prediction']['arm_within_half_deg_s'][0]:.2f} to {apart['prediction']['arm_within_half_deg_s'][1]:.2f} s.".replace("-", "−")]
    c, s = record["counts"], story(record)
    done = [k for k, v in record["engines"].items() if v]
    lines += ["", *(f"- {x}" for x in s["why"]+s["cost"]+s["limits"]), "",
              f"**{record['mode'].capitalize()} run.** {c['search']['candidates']} candidates, {c['status']['pass']} pass, {c['status']['fail']} fail, "
              f"{c['status']['unresolved']} unresolved. {c['search']['stress_replays']:,} stress replays counted separately from "
              f"{c['search']['nominal_replays']:,} nominal replays. {record['runtime_s']['total']:.0f} s.", "",
              f"External engines: {', '.join(done) or 'not run, so no finalist is marked supported'}.", ""]
    for name, t in record["certified_timing"].items():
        if t:
            when = f"every delay from {t['from_ms']} to {t['to_ms']} ms stays" if t["to_ms"] > t["from_ms"] else f"a {t['from_ms']} ms delay stays"
            lines += [f"On the {'original wave' if name == 'wave' else 'unseen gesture'}, {when} above "
                      f"{mm(np.floor(t['lower_mm']*100)/100)} mm with the declared errors included.", ""]
    lines += ["Synthetic motion and passive geometry only. Physical clearance is unknown.", ""]
    return "\n".join(lines)


def outline(track, size, yaw):
    """Front projection of the head at one yaw, as an x-z polygon in body coordinates."""
    from model import Head
    h = Head(tuple(size), track["relief"], track["cut"]/track["relief"] if track["relief"] else 2)
    v = h.vertices
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    points = sorted(set(zip(np.round(c*v[:, 0]-s*v[:, 1], 4).tolist(), np.round(v[:, 2]+track["edge"]+size[2]/2, 4).tolist())))
    def half(p):
        out = []
        for q in p:
            while len(out) > 1 and (out[-1][0]-out[-2][0])*(q[1]-out[-2][1])-(out[-1][1]-out[-2][1])*(q[0]-out[-2][0]) <= 0:
                out.pop()
            out.append(q)
        return out
    return half(points)[:-1]+half(points[::-1])[:-1]


def figure(record, rows, tracks, study):
    """Three close-ups at one scale and the effect of delay. Static, so it also serves as fallback."""
    spec, roles = record["inputs"], record["shortlist"]["roles"]
    ink, soft, teal, burn, grey = "#173632", "#506461", "#0a7568", "#b8481c", "#8b9995"
    # Drawn 380 wide so that 13 px type stays readable on a 360 px phone.
    out = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 380 438" role="img" font-family="system-ui,sans-serif">',
           "<title>Closest moment of three designs, and worst gap against head delay</title>",
           '<rect width="380" height="438" fill="#fffefa"/>']
    shown = [("baseline", "Baseline"), ("near_failure", "Near failure"), ("recommendation", "Recommended")]
    for k, (role, title) in enumerate(x for x in shown if roles[x[0]]):
        name = roles[role]
        f = record["finalists"][name]
        t = min((v["worst"] for v in tracks[name]["wave"].values()), key=lambda t: t["minimum_mm"])
        x0, scale = 6+k*125, 4.6
        a, yaw = np.radians(t["worst_arm_deg"]), t["worst_yaw_deg"]
        cx, cz = t["pivot"]+26, t["edge"]-3
        X, Z = (lambda x: x0+59+(x-cx)*scale), (lambda z: 104-(z-cz)*scale)
        color = teal if f["row"]["status"] == "pass" else burn
        points = " ".join(f"{X(x):.1f},{Z(z):.1f}" for x, z in outline(t, study.size, yaw))
        row = f["row"]
        plain = f"{row['relief_mm']:g} mm cut" if row["relief_mm"] else "No cut"
        out += [f'<clipPath id="c{k}"><rect x="{x0}" y="42" width="118" height="118" rx="9"/></clipPath>',
                f'<text x="{x0+1}" y="18" font-size="14.5" font-weight="700" fill="{ink}">{title}</text>',
                f'<text x="{x0+1}" y="35" font-size="13" fill="{soft}">{plain}, {row["delay_ms"]} ms</text>',
                f'<g clip-path="url(#c{k})"><rect x="{x0}" y="42" width="118" height="118" fill="#e9efeb"/>',
                f'<line x1="{X(t["pivot"]):.1f}" y1="{Z(0):.1f}" x2="{X(t["pivot"]+study.length*np.sin(a)):.1f}" y2="{Z(-study.length*np.cos(a)):.1f}" '
                f'stroke="#e8873c" stroke-width="{2*t["arm_radius"]*scale:.1f}" stroke-linecap="round"/>',
                f'<polygon points="{points}" fill="#17675c" fill-opacity=".82" stroke="{ink}" stroke-width="1.5"/></g>',
                f'<text x="{x0+1}" y="181" font-size="16" font-weight="750" fill="{color}">{mm(row["gap_mm"])} mm</text>']
    ref = spec["reference"]
    lines = {}
    for r in rows:
        if r["edge_mm"] == ref["edge_mm"] and r["overhang_mm"] == ref["overhang_mm"]:
            lines.setdefault(r["relief_mm"], []).append((r["delay_ms"], r["gap_mm"]))
    values = [g for v in lines.values() for _, g in v]
    low, high = min(-1.5, np.floor(min(values))), np.ceil(max(values))
    last = max(d for v in lines.values() for d, _ in v) or 1
    X, Y = (lambda d: 28+d/last*272), (lambda g: 406-(g-low)/(high-low)*146)
    out += [f'<text x="7" y="199" font-size="13" fill="{soft}">Outlines from behind. Depth is hidden, so lines can cross.</text>',
            f'<text x="7" y="230" font-size="14.5" font-weight="700" fill="{ink}">Worst gap when the head peaks later</text>',
            f'<text x="7" y="247" font-size="13" fill="{soft}">Gap in mm against delay in ms, shoulders unmoved</text>',
            f'<rect x="28" y="{Y(0):.1f}" width="272" height="{Y(low)-Y(0):.1f}" fill="#f8e2d9"/>']
    for g in range(int(np.ceil(low)), int(high)+1, 2 if high-low > 7 else 1):
        out.append(f'<line x1="28" x2="300" y1="{Y(g):.1f}" y2="{Y(g):.1f}" stroke="#e3e8e3"/><text x="22" y="{Y(g)+4:.1f}" font-size="13" text-anchor="end" fill="{soft}">{mm(g, 0)}</text>')
    for d in sorted({0, last, *(round(last*q/3/10)*10 for q in (1, 2))}):
        out.append(f'<text x="{X(d):.1f}" y="426" font-size="13" text-anchor="middle" fill="{soft}">{d}</text>')
    goal = spec["limits"]["minimum_gap_mm"]
    out.append(f'<line x1="28" x2="300" y1="{Y(goal):.1f}" y2="{Y(goal):.1f}" stroke="{ink}" stroke-width="1.5" stroke-dasharray="5 4"/>'
               f'<text x="298" y="{Y(goal)+15:.1f}" font-size="13" text-anchor="end" fill="{ink}">{goal} mm target</text>')
    best = roles["recommendation"] and record["finalists"][roles["recommendation"]]["row"]
    above = None
    for relief, points in sorted(lines.items(), reverse=True):
        lead = best and best["relief_mm"] == relief and best["edge_mm"] == ref["edge_mm"] and best["overhang_mm"] == ref["overhang_mm"]
        color = burn if relief == 0 else teal if lead else grey
        path = " ".join(f"{X(d):.1f},{Y(g):.1f}" for d, g in points)
        at = Y(points[-1][1])+4 if above is None else max(Y(points[-1][1])+4, above+15)
        above = at
        out.append(f'<polyline points="{path}" fill="none" stroke="{color}" stroke-width="{3 if color != grey else 2}" stroke-linejoin="round"/>'
                   f'<text x="306" y="{at:.1f}" font-size="13" font-weight="{700 if color != grey else 500}" fill="{ink}">'
                   f'{"No cut" if not relief else f"{relief:g} mm cut"}</text>')
    return "\n".join(out+["</svg>"])+"\n"


def pack(track):
    """Frames for the review, rounded far below the 0.005 mm bound."""
    out = {k: np.round(track[k], n).tolist() for k, n in (("arm", 3), ("yaw", 3), ("gap", 4), ("on_arm", 2), ("on_head", 2))}
    keep = ("edge", "pivot", "relief", "cut", "arm_radius", "minimum_mm", "worst_time_s", "status", "pair_name",
            "first_violation_s", "errors")
    return {**out, "pair": track["pair"].tolist(), **{k: track[k] for k in keep}}


def table_html(record):
    spec, body, seen = record["inputs"], [], set()
    for role in ("baseline", "recommendation", "near_failure", "timing_alone", "largest_margin", "runner_up"):
        name = record["shortlist"]["roles"].get(role)
        if not name or name in seen:
            continue
        seen.add(name)
        f = record["finalists"][name]
        r, h = f["row"], f["reserved"]["bare"]
        cell = lambda v, s: f'<td class="{s}">{mm(v)} mm</td>'
        body.append(f"<tr><td><b>{escape(' / '.join(roles_of(record, name)))}</b></td><td>{escape(change(r, spec, True).capitalize())}</td><td class=nw>{r['delay_ms']} ms</td>"
                    f"{cell(r['gap_mm'], r['status'])}{cell(h['gap_mm'], h['status'])}<td>{escape(f['verification']['overall'].capitalize())}</td></tr>")
    return ("<table class=stack><thead><tr><th>Role</th><th>Shape</th><th>Delay</th><th>Worst gap</th><th>Unseen gesture</th><th>Evidence</th></tr></thead><tbody>"
            +"".join(body)+"</tbody></table>")


def publish(out, record, rows, mechanical, tracks, gestures, study):
    from optimize import save, plain
    save(out/"record.json", record)
    (out/"summary.md").write_text(summary(record), encoding="utf-8")
    svg = figure(record, rows, tracks, study)
    (out/"comparison.svg").write_text(svg, encoding="utf-8")
    lead, text = answer(record)
    k, c = record["keepouts"], record["counts"]
    order = ("baseline", "recommendation", "near_failure", "timing_alone", "largest_margin", "runner_up")
    options = [dict(id=i, label=roles_of(record, i)[0], shape=change(record["finalists"][i]["row"], record["inputs"], True).capitalize(),
                    delay_ms=record["finalists"][i]["row"]["delay_ms"], verdict=record["finalists"][i]["verification"]["overall"],
                    apart={g.name: {s: v["separation_ms"] for s, v in record["finalists"][i][k].items()}
                           for g, k in zip(gestures, ("peaks", "reserved_peaks"))})
               for i in dict.fromkeys(record["shortlist"]["roles"].get(o) for o in order) if i]
    data = dict(size=study.size, length=study.length, cover=study.cover, goal=study.minimum, lead=record["lead"],
                baseline=record["shortlist"]["roles"]["baseline"], options=options,
                gestures=[dict(name=g.name, label="Wave" if g.name == "wave" else "Unseen double wave", time=g.time.tolist(),
                               recorded_s=g.recorded_s) for g in gestures],
                tracks={i: {g: {s: {m: pack(v) for m, v in modes.items()} for s, modes in sources.items()} for g, sources in v.items()}
                        for i, v in tracks.items()})
    raw = json.dumps(data, separators=(",", ":"), allow_nan=False, default=plain).replace("<", "\\u003c")
    parts = story(record)
    bullets = lambda items: "".join(f"<li>{escape(x)}</li>" for x in items)
    by_id = {r["id"]: r for r in rows}
    def told(name):
        return escape(f"{change(by_id[name], record['inputs'], True).capitalize()}, {by_id[name]['delay_ms']} ms") if name else "None"
    def keep(name, label):
        v = k[name]
        best, wide = v["recommendation"], v["largest_margin"]
        return (f"<tr><td><b>{label}</b></td><td>{v['passing_at_zero_delay']} of {record['mechanical_designs']['total']}</td>"
                f"<td>{v['passing']} of {c['search']['candidates']}</td><td>{told(best)}</td><td>{told(wide)}</td></tr>")
    keepouts = ("<table class=stack><thead><tr><th>Included parts</th><th>Shapes passing at 0 ms</th><th>All passing</th><th>Recommended</th><th>Largest margin</th></tr></thead><tbody>"
                +keep("bare", "Head, arm, cover")+keep("ear", "Plus ear")+keep("cable", "Plus cable")+keep("both", "Plus both")+"</tbody></table>")
    engines = ", ".join(dict(mujoco="MuJoCo", cadquery="CadQuery", mango="Mango")[n] for n, v in record["engines"].items() if v) or "none"
    page = (study_template()).replace("__STATIC__", svg.replace("<svg ", '<svg id="figure" ', 1))
    slots = {"__TITLE__": escape(lead), "__TEXT__": escape(text), "__TABLE__": table_html(record), "__WHY__": bullets(parts["why"]),
             "__COST__": bullets(parts["cost"]), "__LIMITS__": bullets(parts["limits"]), "__KEEPOUTS__": keepouts,
             "__CHECKS__": escape(f"{c['search']['candidates']:,} candidates and {c['search']['stress_replays']:,} stress replays in a {record['mode']} run. External engines: {engines}."),
             "__ID__": record["inputs_id"], "__DATA__": raw}
    for key, value in slots.items():
        if page.count(key) != 1:
            raise ValueError(f"Review template needs one {key}")
        page = page.replace(key, value)
    (out/"Kibi-Turn.html").write_text(page, encoding="utf-8")


def study_template():
    from study import HERE
    return (HERE/"review.html").read_text(encoding="utf-8")

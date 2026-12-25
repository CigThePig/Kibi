"""Parts list from the solids: quantity, size, mass and an indicative price, split into shared and per shoulder."""
import csv
import json
from pathlib import Path

import design as dm
import fit
import solids as sd

HERE = Path(__file__).resolve().parent


def group(r):
    """The price row that covers a solid, or None when it is only a reserved volume."""
    n, note = fit.base(r.name), r.note
    for word in ("STS3032", "SCS0009", "DM0.5-20"):
        if word in note:
            return word
    if "miter gear" in n:
        return "DM0.5-20"
    if "bearing" in n:
        return "bearing "+next((b for b in ("MR128", "6700") if b in note), "MR63")
    for word, row in (("pulley", "pulley"), ("belt", "belt"), ("gear", "spur gear"), ("screw", "screws"), ("lead", "lead"), ("tube", "tube"),
                      ("axle", "shaft"), ("pin", "shaft"), ("drive shaft", "shaft")):
        if word in n:
            return row
    if r.kind == "provisional":
        return None
    return "printed"


def listing(key, spec, path=dm.DATA/"parts.json"):
    """One row per kind of part. The right shoulder stands for both. Torso parts named right belong to a shoulder."""
    book = json.loads(Path(path).read_text(encoding="utf-8"))
    prices = {p[0]: p[1:] for p in book["prices"]}
    rows, total = {}, dict(shared=0., per_shoulder=0.)
    for r in sd.assembly(key, spec, sides=("right",)):
        if r.link == "torso" and r.name.startswith("left") and "shell" not in r.name:
            continue                            # counted with its right-hand twin
        name, where = r.name, "shared"
        if r.link.startswith("right_") or (r.link == "torso" and r.name.startswith("right") and "shell" not in r.name):
            name, where = fit.base(r.name), "per_shoulder"
        g = group(r)
        if any(w in name for w in ("eye", "blush", "smile")):
            continue                            # painted on the face
        if name.startswith("head boss"):
            name, g = "head boss", "boss"
        b = r.shape.BoundingBox()
        size = " x ".join(f"{v:.1f}" for v in (b.xlen, b.ylen, b.zlen))
        pay = 0. if g is None else round(prices[g][0]*r.mass+1.5, 2) if g == "printed" else 0. if g == "boss" else prices[g][0]
        total[where] += pay
        k = (where, name, size)
        if k in rows:
            rows[k]["per_robot"] += 1
            continue
        rows[k] = dict(where=where, part=name, per_robot=2 if where == "per_shoulder" else 1, kind=r.kind, item="moulded into the hair shell" if g == "boss" else prices[g][2] if g and g != "printed" else ("PA12 print" if g else "reserved volume"),
                       size_mm=size, mass_g=round(r.mass, 2), cad_each=pay if g else "", confidence=prices[g][1] if g in prices else "open", date=book["date"], note=r.note)
    return list(rows.values()), {k: round(v, 2) for k, v in total.items()}, book


def write(path, tables):
    with Path(path).open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, ["design", *next(iter(tables.values()))[0]], lineterminator="\n")
        w.writeheader()
        for name, rows in tables.items():
            w.writerows(dict(design=name, **r) for r in rows)

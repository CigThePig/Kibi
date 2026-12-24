"""What one robot costs in Canada, counted from the same solids the physics weighs.

Three figures per row: low, expected and high. Unknown stays unknown: a row without a price is listed and never added as zero.
"""
import csv
import io
import json
import re
from pathlib import Path

import robot as rb
from upper import dm

HERE = Path(__file__).resolve().parent
MERGED = dm.DATA/"results"/"parts.csv"


def book():
    return rb.read("components")


def cad(b, row):
    """(low, expected, high) in CA$ for one record."""
    k = b["exchange"]["usd_cad"]
    mid = row["cad"] if "cad" in row else row["usd"]*k
    low = row.get("low_cad", row.get("low_usd", 0)*k or mid)
    high = row.get("high_cad", row.get("high_usd", 0)*k or mid)
    return low, mid, high


def merged(design="B2"):
    """The merged parts list of PR 2, added up again from its rows."""
    rows = [r for r in csv.DictReader(io.StringIO(MERGED.read_text(encoding="utf-8"))) if r["design"] == design]
    if not rows:
        raise ValueError(f"{design} is not in the merged parts list")
    total = lambda pick: round(sum(float(r["cad_each"])*int(r["per_robot"]) for r in rows if r["cad_each"] and pick(r)), 2)
    servo = [r for r in rows if "STS3032" in r["item"]]
    return dict(shoulders=total(lambda r: r["where"] == "per_shoulder"), shared=total(lambda r: r["where"] == "shared"), all=total(lambda r: True),
                servos=sum(int(r["per_robot"]) for r in servo), servo_cad=total(lambda r: r in servo), unpriced=[r["part"] for r in rows if not r["cad_each"]],
                mass_g=round(sum(float(r["mass_g"])*int(r["per_robot"]) for r in rows), 2))


def servo_price(b, name):
    a = b["actuators"][name]
    now, old = a["price"]["usd"]*b["exchange"]["usd_cad"], a.get("merged_price_cad")
    prices = [now]+([old] if old else [])
    return min(prices), now, max(prices)


def lower_rows(robot, table):
    """Every bought or printed piece of the new lower body, counted from the solids."""
    b = book()
    hw = b["hardware"]
    out = []
    def add(item, count, price, kind, group, source="", note=""):
        out.append(dict(section="lower body", item=item, count=count, low=round(price[0], 2), expected=round(price[1], 2), high=round(price[2], 2), kind=kind, group=group, source=source, note=note))
    names = [j.servo for j in robot.driven if j.name not in rb.UPPER_JOINTS]
    for n in sorted(set(names)):
        a = b["actuators"][n]
        add(f"{a['maker'].split(',')[0]} {n} servo", names.count(n), servo_price(b, n), a["price"]["kind"], "servos", a["price"]["url"], a["price"]["note"])
        if not a["horn_included"]:
            add(f"Arm horn for {n}", names.count(n), (1.5, 3., 5.), "estimate", "hardware")
    mine = [p for p in table["parts"] if p["group"] == "lower"]
    for p in mine:
        if p["kind"] in ("designed", "cosmetic"):
            each = hw["printed"]["per_gram_cad"]*p["mass_g"]+hw["printed"]["per_part_cad"]
            add(p["name"], 1, (each*.2, each, each*1.6), "estimate", "prints", note=f"PA12, {p['mass_g']:.1f} g. The low figure is home printing.")
    count = lambda word: sum(p["pieces"] for p in mine if p["kind"] == "supplier" and re.search(word, p["name"]))
    for word, key in ((r"idler pin", "pin 3"), (r"rod pin|knee pin|foot pin", "pin 2"), (r"screw|bolt", "screw"), (r"bolt", "nut")):
        n = count(word)
        if n:
            c = hw[key]["cad"]
            add(hw[key]["item"], n, (c*.5, c, c*4 if key.startswith("pin") else c*2), "estimate", "hardware", note=hw[key].get("note", ""))
    return out


def shared_rows(b=None):
    """Electronics both designs need. PR 2 only reserved space for them."""
    b = b or book()
    out = []
    for key in ("controller", "bus", "imu", "display", "regulator", "battery", "harness"):
        p = b["parts"][key]
        low, mid, high = cad(b, p)
        out.append(dict(section="electronics", item=p["item"], count=1, low=round(low if p["kind"] == "listed" or "low_cad" in p else mid*.6, 2), expected=round(mid, 2), high=round(high if p["kind"] == "listed" else mid*1.6, 2), kind=p["kind"], group=key, source=p.get("url", ""), note=p.get("note", "")))
    return out


def upper_rows(b=None, front="STS3032"):
    """B2 from the merged list, with its five servos priced again."""
    b = b or book()
    m = merged()
    rest = round(m["all"]-m["servo_cad"], 2)
    out = [dict(section="upper body", item="B2 prints, bearings, gears, shafts, screws and leads", count=1, low=round(rest*.6, 2), expected=rest, high=round(rest*1.5, 2), kind="estimate", group="upper parts", source="research/upper-body/results/parts.csv", note="All estimates of PR 2")]
    counts = {"STS3032": 5} if front == "STS3032" else {"STS3032": 3, front: 2}
    for n, k in counts.items():
        low, mid, high = servo_price(b, n)
        out.append(dict(section="upper body", item=f"{n} servo", count=k, low=round(low, 2), expected=round(mid, 2), high=round(high, 2), kind=b["actuators"][n]["price"]["kind"], group="servos", source=b["actuators"][n]["price"]["url"], note=b["actuators"][n]["price"]["note"]))
    return out


def total(rows):
    return tuple(round(sum(r[k]*r["count"] for r in rows), 2) for k in ("low", "expected", "high"))


def suppliers(rows):
    """Orders to different places: servos and boards, regulator, IMU, prints, small hardware and battery."""
    n = 5
    return n+(1 if any("STS3032" in r["item"] for r in rows) else 0)


def robot_cost(robot, table, front="STS3032"):
    """Parts, shipping and tax for one complete robot, plus tools bought once."""
    b = book()
    lower, shared, up = lower_rows(robot, table), shared_rows(b), upper_rows(b, front)
    rows = up+shared+lower
    parts = total(rows)
    n = suppliers(rows)
    ship = [n*b["shipping"]["per_supplier_cad"][0], n*sum(b["shipping"]["per_supplier_cad"])/2, n*b["shipping"]["per_supplier_cad"][1]]
    tax = [b["tax"]["range"][0], sum(b["tax"]["range"])/2, b["tax"]["range"][1]]
    whole = tuple(round((p+s)*(1+t), 2) for p, s, t in zip(parts, ship, tax))
    once = [dict(section="bought once", item=b["parts"][k]["item"], count=1, low=round(cad(b, b["parts"][k])[0], 2), expected=round(cad(b, b["parts"][k])[1], 2), high=round(cad(b, b["parts"][k])[2]*1.5, 2), kind=b["parts"][k]["kind"], group=k, source=b["parts"][k].get("url", ""), note="Not part of a robot") for k in ("bench_adapter", "charger")]
    return dict(id=robot.id, rows=rows+once, lower=total(lower), electronics=total(shared), upper=total(up), parts=parts, orders=n, shipping=ship, tax=tax, landed=whole, once=total(once),
                unknown=["duties and brokerage", "failed prints and spares", "paint and finishing", "a real quote for any printed part"])


def first_experiment(robot, table, fixture_cm3):
    """Printed legs with stand-in servos on the load stand, the check that needs no motor. Coins and the ruler are borrowed."""
    b = book()
    rows = [r for r in lower_rows(robot, table) if r["group"] != "servos" and "horn" not in r["item"]]
    p = b["hardware"]["printed"]
    for name, cm3, count in fixture_cm3:
        each = p["per_gram_cad"]*cm3*1.01+p["per_part_cad"]
        rows.append(dict(section="fixtures", item=name, count=count, low=round(cm3*1.24*.03, 2), expected=round(cm3*1.24*.03+1.5, 2), high=round(each, 2), kind="estimate", group="prints", source="", note="PLA on a home or library printer, about CA$30 a kilogram. High is a PA12 service."))
    parts = total(rows)
    ship = b["shipping"]["per_supplier_cad"]
    prints = sum(r["expected"]*r["count"] for r in rows if r["section"] == "lower body" and r["group"] == "prints")
    short = max(0., b["printing"]["minimum_order_cad"]-prints)               # a print service rarely takes a smaller order
    orders = (1, 2, 3)                                                       # small hardware alone, then a print service, then two
    freight = (ship[0], ship[0]+sum(ship)/2, 3*ship[1])
    tax = (b["tax"]["range"][0], sum(b["tax"]["range"])/2, b["tax"]["range"][1])
    return dict(rows=rows, parts=parts, orders=orders, shipping=freight, landed=tuple(round((q+e+f)*(1+t), 2) for q, e, f, t in zip(parts, (0., short, short), freight, tax)))


def write(path, costs):
    with Path(path).open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, ["design", "section", "item", "count", "low", "expected", "high", "kind", "group", "source", "note"], lineterminator="\n")
        w.writeheader()
        for c in costs:
            w.writerows(dict(design=c["id"], **r) for r in c["rows"])


if __name__ == "__main__":
    import mass
    print(json.dumps(merged(), indent=1))
    for lower, servos in (("L2", None), ("L2", "STS3032"), ("L10", None), ("L10", "STS3032")):
        r = rb.build(lower, servos)
        c = robot_cost(r, mass.table(r))
        print(c["id"], "lower", c["lower"], "electronics", c["electronics"], "upper", c["upper"], "parts", c["parts"], "landed", c["landed"], "once", c["once"])

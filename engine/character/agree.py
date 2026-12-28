"""Do the finished files tell the same story? Reads what a build wrote and nothing else, and compares it part by part and link by link.

    python engine/character/agree.py runs/character

    parts.csv, shopping.csv, files.json    what the build says there is
    print/*.stl, print/print.csv           what gets printed
    Kibi.step                              what opens in CAD
    sim/Kibi.xml, sim/Kibi.urdf            what other simulators load
    Character.html                         what the page shows
    the body of the walking trials         built again from the configuration in files.json

Every list has to name the same parts, and every link has to weigh the same and balance at the same point. The build runs this at its end.
"""
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path
import sys
from xml.etree import ElementTree

import cadquery as cq
import mujoco
import numpy as np
import trimesh

import body                     # noqa: E402  puts the other folders on the path
import digits
import mass
import plant as pl
from bay import SPEC

GRAMS = .02                     # every list rounds to 0.01 g
APART = .15                     # mm between two centres of mass
SHARE = .01                     # between the volume of a mesh and that of the part it was made from


def table(path):
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def page(path):
    text = path.read_text(encoding="utf-8")
    return json.JSONDecoder().raw_decode(text, text.index('{"name":'))[0]


def links_of_urdf(path):
    root = ElementTree.parse(path).getroot()
    links = {e.get("name"): (float(e.find("inertial/mass").get("value"))*1e3, np.array(list(map(float, e.find("inertial/origin").get("xyz").split())))*1e3) for e in root.iter("link") if e.find("inertial") is not None}
    joints = {e.get("name"): tuple(math.degrees(float(e.find("limit").get(k))) for k in ("lower", "upper")) for e in root.findall("joint") if e.get("type") == "revolute"}
    return links, joints


def links_of_mujoco(m):
    links = {m.body(i).name: (float(m.body_mass[i])*1e3, m.body_ipos[i]*1e3) for i in range(1, m.nbody) if not m.body(i).name.endswith(" rotor")}
    joints = {m.joint(i).name: tuple(np.degrees(m.jnt_range[i])) for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE and not m.joint(i).name.endswith((" rotor", " play"))}
    return links, joints


def compare(folder, cad_file=True):
    """What disagrees, in words. An empty list is good."""
    folder, out = Path(folder), []
    say = out.append
    record = json.loads((folder/"files.json").read_text(encoding="utf-8"))
    parts = {r["part"]: r for r in table(folder/"parts.csv")}
    if len(parts) != len(table(folder/"parts.csv")):
        say("parts.csv names a part twice")

    def same(name, one, two, what="parts.csv"):
        for k in sorted(set(two)-set(one)):
            say(f"{k} is in {what} but not in {name}")
        for k in sorted(set(one)-set(two)):
            say(f"{k} is in {name} but not in {what}")

    # The parts against the configuration.
    c, size = record["config"], body.blocks.size
    asked = Counter(size.servo_of(c, j) for j, (n, _) in size.joints_of(c).items() for _ in range(n))
    if asked != Counter(r["note"] for r in parts.values() if r["module"] == "servos" and r["part"].endswith(" servo") and not r["part"].endswith(" wrist servo")):
        say(f"the configuration asks for {dict(asked)}, and parts.csv has other servos")
    if asked != Counter({r["what"].removesuffix(" servo"): int(r["count"]) for r in table(folder/"shopping.csv") if r["what"].endswith(" servo")}):
        say("shopping.csv buys other servos than the configuration asks for")
    small = sum(digits.moves(k) for k in c["hands"].values())*("hands" not in body.left_out(c))
    if small != sum(int(r["count"]) for r in table(folder/"shopping.csv") if r["what"].endswith("small servo for a hand")) or small != sum(r["part"].endswith(" hand servo") for r in parts.values()):
        say(f"the configuration asks for {small} hands with a servo, and parts.csv or shopping.csv has another number")
    wrists = list(c["wrists"].values()).count("turn")
    if wrists != sum(int(r["count"]) for r in table(folder/"shopping.csv") if r["what"].endswith("small servo for a wrist")) or wrists != sum(r["part"].endswith(" wrist servo") for r in parts.values()):
        say(f"the configuration asks for {wrists} wrists with a servo, and parts.csv or shopping.csv has another number")
    for m in c["without"]:
        if any(r["module"] == m for r in parts.values()):
            say(f"{m} was left out and is still in parts.csv")
    same("parts.csv", {r["part"] for r in parts.values() if r["module"] == "added"}, {p["name"] for p in c["add"]}, "the add list")

    # What is printed.
    made = {r["part"]: r for r in table(folder/"print"/"print.csv")}
    same("print.csv", made, {k for k, r in parts.items() if r["made"].startswith("printed")})
    files = {str(p.relative_to(folder/"print")) for p in (folder/"print").rglob("*.stl")}
    same("the print folder", files, {r["file"] for r in made.values()}, "print.csv")
    volume = {}
    density = {v["material"]: v["density"] for v in SPEC["print"].values() if isinstance(v, dict)}
    given = {p["name"]: float(p["mass_g"]) for p in c["add"] if p.get("mass_g") is not None}      # printed with little infill, for example
    for name in sorted(set(given) & set(parts)):
        if abs(float(parts[name]["grams"])-given[name]) > GRAMS:
            say(f"{name} was given {given[name]:g} g, and parts.csv says {parts[name]['grams']}")
    for name, r in made.items():
        if r["file"] in files:
            m = trimesh.load(folder/"print"/r["file"])
            volume[name] = m.volume
            if not m.is_watertight or not m.is_winding_consistent or m.volume <= 0:
                say(f"{r['file']} is not a closed solid")
            if name in parts and name not in given and abs(m.volume*density[r["material"]]/1e3/float(parts[name]["grams"])-1) > SHARE+GRAMS/float(parts[name]["grams"]):
                say(f"{r['file']} holds {m.volume*density[r['material']]/1e3:.2f} g of {r['material']}, and parts.csv says {parts[name]['grams']}")

    # What opens in CAD.
    if cad_file:
        back = {k: v for k, v in cq.Assembly.importStep(str(folder/"Kibi.step")).objects.items() if v.obj is not None or v.shapes}
        same("Kibi.step", {k for k in back if k in parts or not back[k].children}, parts)
        for name in set(back) & set(volume):
            v = body.cad.sd.properties(back[name].toCompound())[0]
            if abs(volume[name]/v-1) > SHARE:
                say(f"{name}: {v:.0f} mm3 in Kibi.step and {volume[name]:.0f} in its print file")

    # The page.
    data, robot = page(folder/"Character.html"), body.drawn(c)
    shown = {p["name"]: p for p in data["parts"]}
    same("the page", shown, parts)
    for name in set(shown) & set(parts):
        if abs(shown[name]["grams"]-float(parts[name]["grams"])) > GRAMS or shown[name]["link"] != parts[name]["link"]:
            say(f"{name}: {shown[name]['grams']} g on {shown[name]['link']} on the page, and {parts[name]['grams']} g on {parts[name]['link']} in parts.csv")
        if name in made and shown[name]["file"] != made[name]["file"]:
            say(f"{name}: the page points to {shown[name]['file']} and print.csv to {made[name]['file']}")

    # Weights and balance of every link, from the parts and from three simulated bodies.
    link = defaultdict(float)
    for r in parts.values():
        link[r["link"]] += float(r["grams"])
    count = Counter(r["link"] for r in parts.values())
    gears = data.get("gears", [])
    same("the gears on the page", {g["name"] for g in gears}, {j.name for j in robot.joints if j.follows}, "the drawing")
    same("the rods on the page", {r["name"] for r in data.get("rods", [])}, set(robot.hung.values()), "the drawing")
    for g in gears:                                             # a gear on the page and in the drawing follows the same joint at the same ratio
        j = robot.joint(g["name"])
        if j.follows != (g["follows"], g["ratio"]):
            say(f"{g['name']} follows {g['follows']} at {g['ratio']:g} on the page, and {j.follows} in the drawing")
    centre = {k: np.average([p["at"] for p in shown.values() if p["link"] == k], axis=0, weights=[p["grams"]+1e-9 for p in shown.values() if p["link"] == k]) for k in link if any(p["link"] == k for p in shown.values())}
    trial = pl.Plant(robot, mass.table(robot)).m
    joints = {j["name"]: tuple(j["limits"]) for j in [*data["joints"], *gears]}
    fingers = {j["name"]: tuple(j["limits"]) for h in data.get("hands", {}).values() for j in h["joints"]}
    everything = {**joints, **fingers}
    for name, (links, turns) in {"Kibi.xml": links_of_mujoco(mujoco.MjModel.from_xml_path(str(folder/"sim"/"Kibi.xml"))), "Kibi.urdf": links_of_urdf(folder/"sim"/"Kibi.urdf"), "the body of the trials": links_of_mujoco(trial)}.items():
        listed, parts_on, together = dict(link), count, set()
        if name != "Kibi.xml" and robot.hung:                   # there a crank and a rod weigh on the link that carries their servo
            together = {robot.host(k) for k in robot.hung}
            listed, parts_on = defaultdict(float), Counter()
            for k, v in link.items():
                listed[robot.host(k)] += v
                parts_on[robot.host(k)] += count[k]
        same(name, links, listed, "the links of parts.csv")
        for k in sorted(set(links) & set(listed)):
            if abs(links[k][0]-listed[k]) > .006*parts_on[k]+GRAMS:
                say(f"{k} weighs {links[k][0]:.2f} g in {name} and {listed[k]:.2f} g in parts.csv")
            if k in centre and k not in together and np.linalg.norm(links[k][1]-centre[k]) > APART:
                say(f"{k} balances {np.linalg.norm(links[k][1]-centre[k]):.2f} mm away in {name} from where it does on the page")
        turning = joints if name == "the body of the trials" else everything          # no trial moves a finger, so there they are bolted on
        if name == "Kibi.xml":                                  # the cranks turn there as well. They have no stop of their own
            cranks = {f"{n}_servo" for n in robot.hung.values()}
            same(name, cranks & set(turns), cranks, "the rods of the drawing")
            turns = {k: v for k, v in turns.items() if k not in cranks}
        same(name, turns, turning, "the joints of the page")
        for k in sorted(set(turns) & set(turning)):
            spare = 17.2 if k in fingers and k.endswith("_wire") and name == "Kibi.xml" else .01            # there a wire is held by its two ends and not by a stop
            if np.abs(np.subtract(turns[k], turning[k])).max() > spare:
                say(f"{k} turns {turns[k][0]:.1f} to {turns[k][1]:.1f} deg in {name} and {turning[k][0]:g} to {turning[k][1]:g} on the page")
    if abs(sum(link.values())-record["mass_g"]) > .006*len(parts)+.05:
        say(f"parts.csv adds up to {sum(link.values()):.1f} g and files.json says {record['mass_g']}")
    return out


def tell(wrong):
    for w in wrong:
        print("DISAGREES:", w)
    print("CAD, print files, simulators, trials and page "+("disagree." if wrong else "list the same parts, and every link weighs and balances the same in all of them."))
    return not wrong


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    if not tell(compare(sys.argv[1], (Path(sys.argv[1])/"Kibi.step").exists())):
        raise SystemExit(1)

"""One page to show Kibi to friends: it says hello, offers a cup, stands on one foot, takes a push and comes apart. Works on a phone and without a network.

    python engine/character/demo.py                     runs/demo/Kibi.html, in under a minute once Kibi is drawn

Nothing here is new. It is the 3D page of show.py with buttons for guests from demo.html, and it plays moves that the project already had: the trials of design/trials.json, the scenes of
design/arms/scenes.json and the tasks of design/legs/requirements.json. Each is simulated again whenever the page is made. One that no longer passes is not shown, and the command says so.
The cup and its tray are drawn in for the page. In the simulation they are 20 g in the hands.
"""
import argparse
import base64
import math
from pathlib import Path
import re
import sys

import cadquery as cq

import body                     # puts the other folders on the path
import arm_scenes
import bench
import leg_moves
import leg_page
import score
import show

BODY = ["poised"]               # the one with moving hands, turning wrists and legs that can take a step
FRAGMENT, PICTURE = body.HERE/"demo.html", body.ROOT/"design"/"concept-and-model.jpg"
# How to look at it: degrees around and above, distance, and the height of what is in the middle, in mm. Kibi greets and serves somebody at its left front, so that is where the guest stands.
GUEST, NEAR, FEET, SIDE = dict(az=-24, el=8, d=1080, z=172), dict(az=-20, el=12, d=960, z=185), dict(az=22, el=3, d=1010, z=168), dict(az=80, el=6, d=1120, z=168)
# Where it comes from, its name there, the button, what a guest reads, the look, and more: what flashes up at some moment, and whether the cup is drawn.
MOVES = [("trial", "hello, 0 g", "Say hello", "Kibi shifts its weight, turns its head to you, dips a little and waves.", GUEST, {}),
         ("trial", "offer", "Offer a cup", "Kibi looks at you first, and then holds the cup out. Cup and tray are drawn in here, and weigh {cup_g:.0f} g in its hands.", NEAR, dict(prop=True)),
         ("scene", "point", "Point", "One small motor stretches the index finger, and springs keep the others closed. It points low, level and high.", dict(GUEST, az=64), {}),
         ("scene", "present", "Open a palm", "Only the wrist turns: palm up, palm down, and back.", dict(NEAR, az=48), {}),
         ("task", "bow", "Bow", "It leans forward from the hips by 10°, and the hips go back to keep the balance.", SIDE, {}),
         ("task", "balance", "Stand on one foot", "The weight goes over one foot, and the other leaves the floor for {alone_s:.1f} seconds.", FEET, {}),
         ("task", "step", "Take a step", "One slow step of {forward_mm:.0f} mm, planned in advance. Kibi can't walk yet.", FEET, {}),
         ("push", 270, "Give it a push", "As hard as a tennis ball thrown gently, {speed:.1f} m/s. The ankles catch it without a step.", SIDE, dict(flash=[1.5, "Push!"]))]
BALL_G = 58.                    # a tennis ball


def cup():
    """An empty cup of 50 mm on a tray that reaches from palm to palm, as (name, colour, shape), around the middle between the palms."""
    robot = body.build(BODY)
    wide = robot.exp["trials"]["offer"]["between_palms_mm"]
    tray = cq.Workplane("XY").box(wide, 56, 4).edges("|Z").fillet(12).translate((0, 0, -4))
    mug = cq.Workplane("XZ").polyline([(0, -2), (19, -2), (25, 42), (23, 42), (17.2, 0), (0, 0)]).close().revolve(360, (0, 0), (0, 1))
    return [("tray", "shell", tray.val()), ("cup", "bow", mug.val())]


def one(kind, what, title, says, look, more):
    """One move, simulated on the whole Kibi, as the page plays it. Only the reason if it does not pass."""
    build = dict(config=BODY)
    robot, _ = bench.ready(build)
    plans, told = {}, dict(cup_g=robot.exp["trials"]["offer"]["cup_g"], speed=leg_page.PUSH/BALL_G)
    if kind == "trial":
        row = show.recorded((BODY, what, title, says.format(**told)))
        return dict(row, look=look, **more) if row["status"] == "pass" else dict(title=title, status="fail", why=row.get("why", "it misses a limit"))
    if kind == "scene":
        row, rec, _ = arm_scenes.play(BODY, what, keep=True)
        ok, found, lean = row["ok"], row["numbers"], row["numbers"]["lean_deg"]
        s = arm_scenes.scene(what)
        plans = {side: s["hand"] for side in s["who"]}
    elif kind == "task":
        row = leg_moves.play(dict(build=build, task=what, keep=True))
        ok, found = row["status"] == "pass", row["metrics"]
        rec, lean = row.get("record"), found.get("tilt_error_deg", 0.)
    else:
        row = bench.one(dict(build=build, trial="push", push=bench.nudge(robot.exp, leg_page.PUSH, what), keep=True, gaps=False))
        rec, ok, found = row["record"], row["recovered"], row["metrics"]
        lean = found["tilt_error_deg"]
    if not ok or rec is None or not score.complete(rec):
        return dict(title=title, status="fail", why="it misses a limit")
    numbers = {k: v for k, v in found.items() if isinstance(v, float) and math.isfinite(v)}
    return show.packed(robot, rec, plans, title=title, says=says.format(**{**told, **numbers}), status="pass", events=[], lean=round(float(lean), 1), amps=round(float(found["supply_a"]), 1), look=look, **more)


def page():
    """The 3D page with another name and the buttons for guests at its end."""
    text, add = show.PAGE.read_text(encoding="utf-8"), FRAGMENT.read_text(encoding="utf-8")
    head, add = add.split("<!-- end of head -->")
    text, n = re.subn(r"<title>.*?</title>\n<meta name=\"claude:search\".*?>\n", lambda _: head, text, flags=re.S)
    if n != 1 or text.count("</body>") != 1:
        raise ValueError("show.html has lost the place for its name or its end")
    picture = "data:image/jpeg;base64,"+base64.b64encode(PICTURE.read_bytes()).decode()
    return text.replace("</body>", add.replace("PICTURE", picture)+"</body>")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--out", type=Path, default=body.ROOT/"runs"/"demo")
    a = p.parse_args(argv)
    text = page()
    r = show.write(show.gathered(BODY, [(one, *m) for m in MOVES], cup()), a.out/"Kibi.html", text)
    for title, status in r["moves"].items():
        print(f"{status:5} {title}"+(f", left out: {r['cannot'][title]}" if title in r["cannot"] else ""))
    print(f"Open {r['path']} in a browser, also on a phone. {r['bytes']/1e6:.1f} MB, needs no network")
    raise SystemExit(bool(r["cannot"]))


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

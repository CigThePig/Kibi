"""One page that plays what the new legs did in simulation, failures included. It opens offline, also on a phone.

    python engine/character/leg_page.py                      runs/legs/Legs.html, in about a minute
    node engine/character/arm_page_check.cjs runs/legs/Legs.html    opens it at phone and desktop size and checks what it shows

It is the page of the arm with other scenes. The tasks come from leg_moves.py, the trials are those of design/trials.json. The page moves nothing by itself.
The red line under each foot shows what the floor pushes back with: 40 mm long for the whole weight of Kibi, and at the place where the push goes through the sole.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from multiprocessing import get_context
import os
from pathlib import Path
import sys

import numpy as np

import body                     # noqa: F401, E402  puts the other folders on the path
import arm_page
import bench
import leg_moves
import leg_report
import leg_tune
import robot as rb
import score
import show

NEW = "poised"
STEP_S = .04                    # s between two pictures
LINE = 40.                      # mm of red for the whole weight
FRONT, SIDE = dict(at=[0, 0, 165], d=1120, az=-30, el=8), dict(at=[0, 0, 165], d=1120, az=78, el=6)
KIND = "Body, legs, servos and floor are simulated, with friction, play and delay. Nothing holds Kibi but the floor."
FLOOR = [[0., 5., -3.], [140., 130., 3.], 0.]
WORDS = dict(title="Kibi's new legs at work", name="Kibi's new legs", covers="(thigh|shin) shell|toe cap|heel cup|torso shell|upper body shell", near=["right_shin", [0, 0, 0], 480], always=True)
TOLD = (("right_hip_roll", "Hip, sideways"), ("right_hip_pitch", "Hip, forward"), ("right_knee", "Knee"), ("right_ankle_pitch", "Ankle, forward"), ("right_ankle_roll", "Ankle, sideways"))
JOBS = [("task", "step", "One small step", "The weight goes over the left foot, the right one leaves the floor, comes down {forward_mm:.0f} mm further ahead, and Kibi stands on both again. It is slow and planned in advance. This is no walking.", FRONT),
        ("task", "balance", "On one foot", "{alone_s:.1f} s with one foot in the air. The old legs can lift the foot too, but their hip servo then holds more than twice its rated torque and gets hot. Here it has torque to spare.", FRONT),
        ("task", "squat", "Down and up", "25 mm down and up again, on flat feet.", SIDE), ("task", "bow", "A bow", "Forward by 10° from the hips.", SIDE),
        ("task", "far_shift", "Weight from foot to foot", "Nine tenths of the weight go onto each foot, and neither leaves the floor.", FRONT),
        ("task", "talk", "Pointing on one foot more than the other", "Nobody tuned anything on this one.", FRONT),
        ("trial", "hello, worst forward", "Everything against it", "Soft servos, a heavy body, its weight 4 mm too far forward and much play, while it greets. It falls, and the old legs fall here too.", SIDE),
        ("trial", "hello, zeroed badly", "Every zero 2° off", "It stays up, but the weight never gets as far over the foot as it was told. The old legs miss the same goal.", FRONT),
        ("fault", "knee", "The right knee servo dies", "After one second it holds nothing and brakes nothing. Kibi stands still, and the friction in the servo is enough. That friction is a guess, and nobody has tried it while Kibi moves.", FRONT), ("fault", "power", "All power goes", "It folds and falls over. No leg here stands up without power, the old ones do not either.", SIDE)]


def one(job):
    kind, what, title, says, look = job
    _, control = leg_report.sides()["new legs"]
    robot, table = bench.ready(dict(config=[NEW]))
    if kind == "task":
        row = leg_moves.play(dict(build=dict(config=[NEW]), body=NEW, task=what, control=control, keep=True))
        rec, ok, m = row["record"], row["status"] == "pass", row["metrics"]
    elif kind == "trial":
        row = bench.one(dict(next(r for r in leg_tune.hard(dict(config=[NEW]), robot.exp, control) if r["label"] == what), keep=True))
        rec, ok, m = row["record"], not leg_tune.bad(row), row["metrics"]
    else:
        rec, m = leg_report.broken((None, NEW, control, what), keep=True), {}
        ok = bool(((rec["up"].astype(float)*rec["down"]).sum(1) > np.cos(np.radians(20))).all())       # never further than 20 deg from upright
    k = np.arange(0, len(rec["time"]), max(1, round(STEP_S/float(rec["time"][1]-rec["time"][0]))))
    q, load = rec["q"][k].astype(float), rec["load"][k].astype(float)
    whole = table["total_g"]*1e-3*9.81
    base = [(np.clip(p[:3]*1e3, -600, 600), score.matrix(p[3:7])) for p in rec["qpos"][k][:, :7].astype(float)]
    feet = []
    for i in range(len(k)):
        line = []
        for s in range(2):
            x, y = np.clip(np.nan_to_num(rec["cop"][k[i], s].astype(float)), -500, 500)
            line.append([[x, y, 0.], [x, y, -LINE*float(load[i, s])/whole]])
        feet.append(line)
    print(title, "ok" if ok else "fails", {a: round(b, 2) for a, b in m.items() if isinstance(b, float)} if kind == "task" else "")
    return dict(title=title, says=says.format(**m), ok=bool(ok), tag=("stays up" if ok else "falls") if kind == "fault" else "works" if ok else "fails", kind=KIND, look=look, step=float(rec["time"][k[1]]-rec["time"][k[0]]), poses=[dict(zip(rec["names"], map(float, v))) for v in q], base=base, prop=None,
                boxes=[FLOOR], marks=[], bust=False, feet=feet)


def everything(out, crew=map):
    import cad
    import replay
    robot = body.build([NEW])
    bench.ready(dict(config=[NEW]))
    found = list(crew(one, JOBS))
    free = body.free_hands(robot)
    parts, mesh = show.geometry(robot, [r for r in body.solids(robot) if r.kind != "provisional"])
    turning = [j.name for j in free.joints if not j.fixed]
    pieces = [j for j in replay.layout(robot) if "rod" in j]
    columns = turning+[j["name"] for j in pieces]
    joints = [dict(name=j.name, parent=j.parent, child=j.child, at=[float(v) for v in j.at], axis=list(map(float, j.axis)), column=columns.index(j.name) if j.name in columns else -1, hold=float((j.hold or 0.) if j.fixed else 0.)) for j in free.joints]
    joints += [dict(name=j["name"], parent=j["parent"], child=j["child"], at=j["at"], axis=[float(v) for v in j["axis"]], column=columns.index(j["name"]), hold=0.) for j in pieces]
    rest, scenes = rb.rest(free), []
    for s in found:
        poses = [rb.complete(free, {**rest, **q}) for q in s["poses"]]
        moved = replay.linkage(robot, {j.name: np.array([q.get(j.name, 0.) for q in poses]) for j in robot.joints})
        table = []
        for i, q in enumerate(poses):
            p, r = s["base"][i]
            table.append([q[n]*100 for n in turning]+[float((moved[j["rod"][0]][j["rod"][1]][i, j["rod"][2]]+180) % 360-180)*100 for j in pieces]+[v*50 for v in p]+[v*3e4 for v in np.ravel(r)]+[v*50 for v in np.ravel(s["feet"][i])])
        scenes.append(dict({k: s[k] for k in ("title", "says", "ok", "tag", "kind", "look", "step", "boxes", "marks", "bust")}, samples=len(table), columns=len(table[0]), data=show.pack16(np.array(table)), prop=None))
    data = dict(parts=[{k: p[k] for k in ("name", "link", "module", "mesh", "flip", "colour", "kind", "big")} for p in parts], joints=joints, columns=columns, colours=cad.sd.COLOURS, mesh=mesh, points=2, wires=[0, 1],
                told=[[columns.index(n), w] for n, w in TOLD], words=WORDS, scenes=scenes)
    text = json.dumps(data, separators=(",", ":"), default=float).replace("<", "\\u003c")
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    (out/"Legs.html").write_text(arm_page.PAGE.read_text(encoding="utf-8").replace("/*DATA*/null", text), encoding="utf-8")
    return out/"Legs.html", data


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--out", type=Path, default=body.ROOT/"runs"/"legs")
    a = p.parse_args(argv)
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1), mp_context=get_context("spawn")) as crew:
        path, data = everything(a.out, crew.map)
    print(f"{path}: {path.stat().st_size/1e6:.1f} MB")
    for s in data["scenes"]:
        print("ok  " if s["ok"] else "FAIL", s["title"], f"{(s['samples']-1)*s['step']:.1f} s.", s["says"])


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()

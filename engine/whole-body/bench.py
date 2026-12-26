"""Run many trials in parallel and collect their verdicts."""
from concurrent.futures import ProcessPoolExecutor
import itertools
import json
from multiprocessing import get_context
import os

import numpy as np

import host
import mass
import plant as pl
import robot as rb
import score
import trials
from upper import judge

_seen = {}


def workers():
    return min(4, os.cpu_count() or 1)


def pool():
    return ProcessPoolExecutor(workers(), mp_context=get_context("spawn"))


def ready(build):
    """Robot and mass table, drawn once per process."""
    key = json.dumps(build, sort_keys=True)
    if key not in _seen:
        r = rb.build(**build)
        t = mass.table(r)
        if r.shapes is not None:
            r = __import__("blocks").recentred(r, t)
            t = mass.table(r)               # the shoes or the stand moved a little
        _seen[key] = r, t
    return _seen[key]


def regulator_a(robot):
    if robot.exp:
        return robot.exp["gates"]["supply_a"]["value"]
    return rb.read("components")["parts"]["regulator"]["amps"]


def one(job):
    """job: build, trial, variant, case, control, push, tilt, joint_error, seed, step, contact, stretch, keep, gaps."""
    robot, table = ready(job["build"])
    exp = robot.exp or trials.experiment()
    try:
        move = trials.motion(robot, table, job["trial"], job.get("variant"), exp, job.get("stretch", 1.))
    except trials.OutOfReach as e:
        return dict(label=job.get("label", ""), trial=job["trial"], case=job.get("case_name", "nominal"), status="fail", states=dict(within_reach="fail"), metrics=dict(within_reach=str(e)), recovered=False)
    rec = trials.run(robot, table, move, job.get("case"), job.get("control"), job.get("push"), job.get("tilt", (0., 0.)), job.get("joint_error", 0.), job.get("seed", 0),
                     job.get("step", pl.STEP), job.get("contact", 1.))
    found = score.measure(rec, move, job["trial"], robot, table, exp, job.get("gaps", True))
    states = score.grade(found, job["trial"], exp, regulator_a(robot), robot.legs != "stand")
    row = dict(label=job.get("label", ""), trial=job["trial"], case=job.get("case_name", "nominal"), status=score.overall(states), states=states, metrics=judge.plain(found),
               recovered=score.recovered(states))
    if "config" in job["build"] and "whole_amps" in rec:        # for power.py. Not a metric: no gate looks at it, and the published records have none
        row["amps"] = rec["whole_amps"]
    if job.get("keep"):
        row["record"] = rec
    return row


def run(jobs, crew=None):
    jobs = list(jobs)
    if crew is None:
        return [one(j) for j in jobs]
    return list(crew.map(one, jobs, chunksize=max(1, len(jobs)//(workers()*8))))


def required(build, control=None, case=None, exp=None, **more):
    """Every trial that decides whether a candidate is feasible."""
    exp = exp or trials.experiment()
    base = dict(build=build, control=control, case=case, **more)
    if "config" in build:
        return asked(base, exp, ready(build)[0].legs != "stand")
    out = []
    for v in exp["trials"]["stand"]["variants"]:
        out.append(dict(base, trial="stand", label=f"stand, {v['name']}", tilt=(v.get("tilt_pitch_deg", 0)*-1., v.get("tilt_roll_deg", 0)*1.), joint_error=v.get("joint_error_deg", 0.)))
    out += [dict(base, trial="shift", label="shift"), dict(base, trial="bend", label="bend")]
    for g, load in itertools.product(exp["trials"]["wave"]["gestures"], exp["trials"]["wave"]["right_hand_g"]):
        out.append(dict(base, trial="wave", variant=g, label=f"{g}, {load} g", case=dict(case or {}, hand_load_g=load)))
    for load in exp["trials"]["hello"]["right_hand_g"]:
        out.append(dict(base, trial="hello", label=f"hello, {load} g", case=dict(case or {}, hand_load_g=load)))
    for load in exp["trials"]["reach"]["right_hand_g"]:
        out.append(dict(base, trial="reach", label=f"reach, {load} g", case=dict(case or {}, hand_load_g=load)))
    p = exp["trials"]["push"]
    for a in p["directions_deg"]:
        out.append(dict(base, trial="push", label=f"push {p['required_mNs']} mN.s toward {a} deg", push=nudge(exp, p["required_mNs"], a)))
    return out


def asked(base, exp, legs):
    """The trials of design/trials.json. A body on a stand has no weight to shift, no knees to bend and is not pushed."""
    t, case = exp["trials"], base["case"] or {}
    out = [dict(base, trial="stand", label=f"stand, {v['name']}", tilt=(-v.get("tilt_pitch_deg", 0.), v.get("tilt_roll_deg", 0.)), joint_error=v.get("joint_error_deg", 0.)) for v in t["stand"]["variants"] if legs or v["name"] == "as placed"]
    if legs:
        out += [dict(base, trial="shift", label="shift"), dict(base, trial="bend", label="bend")]
    out += [dict(base, trial="hello", label=f"hello, {g} g", case=dict(case, hand_load_g=g)) for g in t["hello"]["right_hand_g"]]
    out.append(dict(base, trial="offer", label="offer", case=dict(case, cup_g=t["offer"]["cup_g"])))
    if legs:
        out += [dict(base, trial="push", label=f"push {t['push']['required_mNs']} mN.s toward {a} deg", push=nudge(exp, t["push"]["required_mNs"], a)) for a in t["push"]["directions_deg"]]
    return out


def nudge(exp, impulse, direction):
    p = exp["trials"]["push"]
    return dict(at_s=p["at_s"], duration_s=p["duration_s"], impulse_mNs=impulse, direction_deg=direction)


def ladder(build, control=None, exp=None, case=None):
    exp = exp or trials.experiment()
    p = exp["trials"]["push"]
    return [dict(build=build, control=control, case=case, trial="push", label=f"push {i} toward {a}", push=nudge(exp, i, a)) for a in p["directions_deg"] for i in p["impulses_mNs"]]


def pushes(rows):
    """Largest impulse recovered in each direction, counting only an unbroken run from the smallest."""
    out = {}
    for r in rows:
        i, a = r["label"].split()[1], r["label"].split()[3]
        out.setdefault(int(a), []).append((int(i), r["recovered"], r["status"] == "pass"))
    best = {}
    for a, v in out.items():
        v.sort()
        n = 0
        for i, ok, _ in v:
            if not ok:
                break
            n = i
        best[a] = n
    return best


def adverse(build, control=None, exp=None, load=20):
    exp = exp or trials.experiment()
    return [dict(build=build, control=control, trial="hello", label=name, case_name=name, case=dict(c, hand_load_g=load)) for name, c in exp["cases"].items()]


def summary(rows):
    bad = [r for r in rows if r["status"] != "pass"]
    return dict(passed=len(rows)-len(bad), total=len(rows), failing=[f"{r['label']}: "+", ".join(f"{k} {show(r['metrics'].get(k))}" for k, s in r["states"].items() if s != "pass") for r in bad])


def show(v):
    return f"{v:.2f}" if isinstance(v, float) else str(v)


if __name__ == "__main__":
    import sys
    import time
    lower, servo = (sys.argv[1].split(":")+[None])[:2]
    build = dict(lower=lower, servos=json.loads(servo) if servo and servo.startswith("{") else servo)
    control = json.loads(sys.argv[2]) if len(sys.argv) > 2 else None
    ready(build)
    with pool() as crew:
        t = time.time()
        s = summary(run(required(build, control), crew))
        print(sys.argv[1], "required", s["passed"], "of", s["total"], round(time.time()-t), "s")
        for f in s["failing"]:
            print("   ", f)
        s = summary(run(adverse(build, control), crew))
        print("  adverse", s["passed"], "of", s["total"], round(time.time()-t), "s")
        for f in s["failing"]:
            print("   ", f)
        if "quick" not in sys.argv:
            print("  pushes", pushes(run(ladder(build, control), crew)), round(time.time()-t), "s")

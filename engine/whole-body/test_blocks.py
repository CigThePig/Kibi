"""Bodies proposed in design/configs.json: does the simulated body match the numbers it was made from, and are faults noticed?"""
import copy
import itertools
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import audit
import bench
import blocks
import clear
import mass
import plant as pl
import robot as rb
import score
import trials
import workbench

size = blocks.size
NAMES = list(size.BOOK["configs"])
DRAWN = [n for n in NAMES if size.BOOK["configs"][n].get("body") == "drawn"]


def ready(*words):
    return bench.ready(dict(config=list(words)))


def short(robot, seconds=2.):
    """The robot with every trial cut down, for tests that only ask whether something runs."""
    r = copy.copy(robot)
    r.exp = copy.deepcopy(robot.exp)
    r.exp["trials"]["stand"].update(end_s=seconds, observe_last_s=.5)
    return r


def still(robot, seconds=.1, **angles):
    """A record in which every joint keeps one angle, or moves evenly between two."""
    names = [j.name for j in robot.joints if not j.fixed]
    pose = {**rb.complete(robot, rb.rest(robot)), **angles}
    n = 3
    track = lambda v: np.linspace(*(v if isinstance(v, tuple) else (v, v)), n)
    return dict(time=np.linspace(0, seconds, n), joints={k: i for i, k in enumerate(names)}, qpos=np.radians(np.stack([track(pose[k]) for k in names], 1)))


class Bodies(unittest.TestCase):
    def test_every_configuration_agrees_with_sizing_and_with_itself(self):
        for name in NAMES:
            found = audit.check(*ready(name))
            self.assertTrue(found["ok"], (name, {k: v for k, v in found["checks"].items() if not v["ok"]}))
            self.assertEqual("sizing" in found["checks"], name not in DRAWN)       # sizing only guesses the parts that a drawing weighs

    def test_extra_joints_and_drives_that_do_not_exist_yet_run_too(self):
        for words in (["linked", 'extras=["nod","arm_twist","wrist"]'], ["six", "servos.elbow=STRAIN5", "servos.shoulder=STRAIN5"]):
            robot, table = ready(*words)
            self.assertTrue(audit.check(robot, table)["ok"], words)
            row = bench.one(dict(build=dict(config=words), trial="offer", case=dict(cup_g=20)))
            self.assertEqual(row["states"]["cup_error_mm"], "pass", (words, row["metrics"]))
            self.assertIsNot(row["states"]["complete"], "missing")

    def test_what_the_simulator_cannot_do_is_refused(self):
        for words, why in ((["linked", 'extras=["waist_turn"]'], "waist"), (["linked", "control.magic=1"], "magic")):
            with self.assertRaisesRegex(ValueError, why):
                blocks.build(words)

    def test_the_feet_stand_under_the_weight(self):
        for name in NAMES:
            robot, table = ready(name)
            foot = rb.frames(robot, rb.complete(robot, rb.rest(robot)))["right_foot"][1][1]+sum(robot.dims["foot"]["y"])/2
            weight = mass.centre(robot, table, rb.rest(robot))[1]
            if name in DRAWN:                                   # its feet reach further forward, as in the art, so the weight only has to be well inside
                self.assertLess(abs(foot-weight), .15*np.ptp(robot.dims["foot"]["y"]), name)
            else:
                self.assertAlmostEqual(foot, weight, places=2, msg=name)

    def test_a_changed_setting_never_reuses_an_old_mass(self):
        prints = {mass.fingerprint(ready(*w)[0]) for w in (["six"], ["six", "height_mm=340"], ["six", "battery_g=80"], ["six", "foot_mm=[70,40]"])}
        self.assertEqual(len(prints), 4)


class Faults(unittest.TestCase):
    """Mistakes put in on purpose. Each one has to be caught by the check that is meant for it."""

    def test_reversed_and_moved_joints(self):
        robot, table = ready("twelve")
        text = pl.xml(robot, table)
        for joint in ("left_knee", "right_hip_roll", "left_hip_yaw", "right_elbow"):
            line = re.search(rf'<joint name="{joint}"[^>]*>', text).group()
            axis = re.search(r'axis="([^"]*)"', line).group(1)
            turned = " ".join(f"{-float(v):g}" for v in axis.split())
            wrong = pl.Plant(robot, table, text=text.replace(line, line.replace(f'axis="{axis}"', f'axis="{turned}"')))
            self.assertFalse(audit.frames(robot, wrong)["ok"], joint)

    def test_a_mass_that_drifts_from_sizing(self):
        robot, table = ready("linked")
        import cad
        rows = cad.everything(robot)
        rows[0].mass += 5
        self.assertFalse(audit.masses(robot, table, rows, pl.Plant(robot, table))["ok"])

    def test_a_load_formula_that_is_wrong(self):
        robot, table = ready("ten")
        held = audit.standing(robot, table)[1]["torque_mNm"]
        self.assertTrue(audit.sizing(robot, table, held)["ok"])
        real = size.arm_torque
        with mock.patch.object(size, "arm_torque", lambda *a: 1.3*real(*a)):
            self.assertEqual(set(audit.sizing(robot, table, held)["bad"]), {"shoulder_mNm", "elbow_mNm"})
        out = size.knee_out
        with mock.patch.object(size, "knee_out", lambda *a: 2*out(*a)):
            self.assertIn("standing_mNm", audit.sizing(robot, table, held)["bad"])

    def test_weak_arms_drop_the_cup(self):
        robot, table = ready("bust")
        weak = copy.deepcopy(robot)
        for a in weak.upper_spec["actuators"].values():
            a["stall"], a["stall_a"] = a["stall"]*.04, a["stall_a"]*.04
        move = trials.motion(weak, table, "offer")
        rec = trials.run(weak, table, move, dict(cup_g=20))
        states = score.grade(score.measure(rec, move, "offer", weak, table, weak.exp), "offer", weak.exp, 5, False)
        self.assertIn("fail", (states["cup_error_mm"], states["joint_rms_error_deg"], states["saturated_share"]))

    def test_hands_that_stay_where_they_are_offer_nothing(self):
        robot, table = ready("bust")
        move = trials.motion(robot, table, "offer")
        rec = trials.run(robot, table, move, dict(cup_g=20))
        names = rec["names"]
        rec["q"][:] = rec["q"][0]
        found = score.measure(rec, move, "offer", robot, table, robot.exp)
        states = score.grade(found, "offer", robot.exp, 5, False)
        self.assertEqual((states["cup_error_mm"], states["head_turn_deg"]), ("fail", "fail"), names)


class Reach(unittest.TestCase):
    def test_a_cup_out_of_reach_fails_and_says_which_joint(self):
        for words, why in ((["bust", "shoulder_span_mm=120"], "right side joint"), (["bust", "arm_mm=60"], "60 mm long")):
            row = bench.one(dict(build=dict(config=words), trial="offer", label="offer", case=dict(cup_g=20)))
            self.assertEqual((row["status"], row["states"]), ("fail", dict(within_reach="fail")), words)
            self.assertIn(why, row["metrics"]["within_reach"])

    def test_both_tools_ask_the_shoulder_for_the_same_angle(self):
        for grip, name in itertools.product(("cradle", "direct"), ("bust", "ten")):
            changes = [f"grip={grip}", "limits.shoulder_roll=[-30,126]"]
            c = size.load(name, changes)
            robot, table = ready(name, *changes)
            path = trials.motion(robot, table, "offer").upper
            for joint, channel in (("shoulder_roll", "right_side"), ("shoulder_pitch", "right_front"), ("elbow", "right_elbow")):
                seen = path[1000:6001, robot.channels.index(channel)]
                np.testing.assert_allclose((seen.min(), seen.max()), size.reach(c)[joint], atol=.05, err_msg=f"{grip} {name} {joint}")

    def test_both_tools_see_how_close_a_raised_arm_comes_to_the_head(self):
        for change in ("look=slim", "look=middle"):
            c = size.load("bust", [change])
            z, sizes = size.body(c)
            room, lost = size.under_head(c, z, sizes["head"])
            robot, table = ready("bust", change)
            rec = trials.run(robot, table, trials.motion(robot, table, "hello"))
            seen = clear.arms(robot, rec)["head"]["lower"]
            self.assertLess(seen, room+.1, change)                      # the arm never has more room than sizing says
            if change == "look=slim":
                self.assertAlmostEqual(seen, room-lost, delta=.6)


class Gaps(unittest.TestCase):
    def test_a_hanging_arm_beside_the_torso(self):
        robot = ready("bust")[0]
        parts = {name: (half, at) for _, name, kind, half, at in robot.shapes if kind == "box"}
        found = clear.arms(robot, still(robot, **{f"{s}_{k}": 0. for s in ("right", "left") for k in ("side", "elbow")}))
        want = robot.dims["span"]/2-parts["right elbow drive"][0][0]-parts["torso"][0][0]
        self.assertAlmostEqual(found["body"]["gap"], want, places=6)
        self.assertAlmostEqual(found["body"]["lower"], want, places=6)

    def test_an_arm_through_the_torso_is_a_hit(self):
        robot = ready("bust")[0]
        self.assertLessEqual(clear.arms(robot, still(robot, right_side=-16., right_elbow=0.))["body"]["gap"], 0)
        self.assertLessEqual(clear.arms(robot, still(robot, right_side=170., right_elbow=0.))["head"]["gap"], 0)

    def test_a_jump_between_two_samples_widens_the_bound(self):
        robot = ready("bust")[0]
        quiet, quick = (clear.arms(robot, still(robot, right_front=v))["head"] for v in ((0., 0.), (0., 40.)))
        self.assertAlmostEqual(quiet["gap"], quiet["lower"], places=6)
        self.assertLess(quick["lower"], quick["gap"]-10)

    def test_far_boxes_are_never_reported_as_touching(self):
        """MuJoCo 3.3.7 returned 0 for the elbow drive and a head 59 mm away at this pose. The engine's own code must not."""
        robot = ready("bust")[0]
        pose = dict(right_front=3.85, right_side=2.96, right_elbow=107.25)
        found = clear.arms(robot, still(robot, **pose, left_front=0., left_side=10., left_elbow=10.))
        self.assertGreater(found["head"]["gap"], 5)
        f = clear.frames(robot, {j.name: np.radians([pose.get(j.name, 0.)]) for j in robot.joints if not j.fixed})
        one = {k: v[0] for k, v in f["right_upper"] and dict(r=f["right_upper"][0], p=f["right_upper"][1]).items()}
        want = rb.frames(robot, rb.complete(robot, {**rb.rest(robot), "yaw": 0., **pose}))["right_upper"]
        np.testing.assert_allclose(one["r"], want[0], atol=1e-12)
        np.testing.assert_allclose(one["p"], want[1], atol=1e-9)

    def test_every_pair_that_could_meet_is_watched(self):
        for name in NAMES:
            robot = ready(name)[0]
            seen = {frozenset(p) for p in robot.clear_of}
            for part in ("right forearm", "right upper arm", "right elbow drive"):
                for other in ("head", "torso", "left forearm"):
                    self.assertIn(frozenset((part, other)), seen, name)
            if robot.legs != "stand":
                self.assertIn(frozenset(("right forearm", "right thigh")), seen, name)


class Repeats(unittest.TestCase):
    def test_a_trial_is_the_same_to_the_last_digit_in_every_process(self):
        """Weights were summed in the order of a set, which Python shuffles at every start. The last digit moved, and with it the verdict of trials that hang on it."""
        script = ("import hashlib, numpy as np, bench, host, robot as rb, trials; r, t = bench.ready(dict(config=['ten'])); some = np.random.default_rng(1); "
                  "held = [host.carrying(r, t, dict(rb.rest(r), **{n: some.uniform(*r.joint(n).limits) for n in r.channels})) for _ in range(300)]; "
                  "m = trials.motion(r, t, 'hello', None, r.exp); p = host.Plan(r, t, m); print(hashlib.sha256(repr(held).encode()+p.command.tobytes()).hexdigest())")
        bench.ready(dict(config=["ten"]))
        runs = [subprocess.Popen([sys.executable, "-c", script], cwd=Path(__file__).parent, env=dict(os.environ, PYTHONHASHSEED=str(k)), stdout=subprocess.PIPE, text=True) for k in range(1, 5)]
        found = [p.communicate()[0].strip() for p in runs]
        self.assertEqual(len(found[0]), 64)
        self.assertEqual(len(set(found)), 1, found)


class Workbench(unittest.TestCase):
    def test_ideas_are_read_and_mistakes_refused(self):
        self.assertEqual(workbench.parse(["linked; six look=slim", "bust"]), {"linked": ["linked"], "six, look=slim": ["six", "look=slim"], "bust": ["bust"]})
        for wrong in (["linkd"], ["linked hight_mm=3"], ["  "]):
            with self.assertRaises(ValueError):
                workbench.parse(wrong)

    def test_a_value_may_hold_spaces(self):
        """without=torso shell,arm shells was cut in two at the space."""
        text = 'add=[{"name": "my box; a=b", "link": "torso", "box": [5, 5, 5], "at": [0, 30, 0], "mass_g": 3}]'
        for words in (["character", "without=torso shell,arm shells", "eyes=printed"], ["character", text, "without=bow"]):
            with self.subTest(words[1]):
                self.assertEqual(list(workbench.parse([json.dumps(words)]).values()), [words])
        self.assertEqual(list(workbench.parse(["linked;  character without=torso shell, arm shells  servos.neck=SC09 "]).values()), [["linked"], ["character", "without=torso shell, arm shells", "servos.neck=SC09"]])
        for wrong in ("character torso shell", '["character", 3]', '["character"', "[]"):
            with self.subTest(wrong), self.assertRaises(ValueError):
                workbench.parse([wrong])

    def test_from_an_idea_to_a_report_and_a_page(self):
        with tempfile.TemporaryDirectory() as folder, mock.patch.object(workbench, "QUICK_CASES", ("worn",)), mock.patch("builtins.print"):
            out = Path(folder)
            record = workbench.run(["bust", "bust shoulder_span_mm=120"], out)
            text = (out/"report.md").read_text(encoding="utf-8")
            self.assertEqual([("required" in b) for b in record["bodies"].values()], [True, False])
            self.assertEqual(record["bodies"]["bust"]["simulated"], "pass")
            self.assertIn("Not simulated, because sizing already rules it out", text)
            self.assertIn("By calculation: Shoulder roll has to turn 22° inward", text)
            for heading in ("Shown to fail", "In doubt", "Not verified"):
                self.assertEqual(text.count(f"**{heading}**"), 2)
            page = (out/"Kibi.html").read_text(encoding="utf-8")
            self.assertNotIn("/*DATA*/null", page)
            data = json.loads(page.split("const D=", 1)[1].split(";\n", 1)[0].replace("<\\/", "</"))
            self.assertEqual({r["key"] for r in data["runs"]}, {"required-stand-as-placed", "required-hello-0-g", "required-hello-20-g", "required-offer", "cases-hello-worn", "cases-offer-worn"})
            self.assertEqual(record["inputs"]["trials.json"], __import__("kibi").digest(workbench.DESIGN/"trials.json"))

    def test_a_model_that_contradicts_itself_gets_no_verdict(self):
        class Now:
            """Runs a job at once, in place of the pool."""
            def submit(self, f, *a):
                return mock.Mock(result=lambda: dict(ok=False, checks=dict(frames=dict(ok=False))))

            def map(self, f, jobs, chunksize=1):
                return [dict(label=j["label"], trial=j["trial"], case="nominal", status="pass", states=dict(complete="pass"), metrics=dict(complete=0.), inputs={}) for j in jobs]
        row = workbench.simulate(Now(), ["bust"], Path("unused"), False)
        self.assertEqual(row["simulated"], "missing")
        body = dict(row, sizing=workbench.sized(["bust"])[0])
        text = workbench.report(dict(full=False, revision="x", tools={}, answer="", bodies=dict(bust=body)))
        self.assertIn("The model contradicts itself, so no trial counts: frames", text)
        self.assertIn("unknown, no trial ran to its end", text)

    def test_a_pass_that_hangs_on_half_a_percent_of_weight_is_named(self):
        """The character passed 18 of 18, and with 0.5% less weight it needed longer than allowed to settle after a push. Nothing said so."""
        class Now:
            def submit(self, f, *a):
                return mock.Mock(result=lambda: dict(ok=True, checks={}))

            def map(self, f, jobs, chunksize=1):
                light = [abs((j.get("case") or {}).get("mass_factor", 1)-.995) < 1e-9 and "20 g" in j["label"] for j in jobs]
                return [dict(label=j["label"], trial=j["trial"], case="nominal", status="missing" if j.get("gaps") is False else "pass", inputs={}, metrics=dict(settle_s=1.2 if bad else .5, head_gap_mm=None if j.get("gaps") is False else 1.),
                             states=dict(settle_s="fail" if bad else "pass", head_gap_mm="missing" if j.get("gaps") is False else "pass")) for j, bad in zip(jobs, light)]
        row = workbench.simulate(Now(), ["bust"], Path("unused"), True)
        self.assertEqual((row["simulated"], row["passed"]), ("pass", len(row["required"])))
        self.assertEqual(row["nearby"]["trials"], 4*len(row["required"]))
        self.assertEqual([n["label"] for n in row["nearby"]["failing"]], ["hello, 20 g, -0.5% weight"])
        text = workbench.report(dict(full=True, revision="x", tools={}, answer="", bodies=dict(bust=dict(row, sizing=workbench.sized(["bust"])[0]))))
        self.assertIn("with up to 1% less or more weight, 1 of 16 trials fail: hello, 20 g, -0.5% weight", text)

    def test_a_failing_body_reaches_the_exit_code(self):
        """The workbench used to end with 0 whatever it found, and so did character.py sim. A check that runs it by itself would never have turned red."""
        trial = lambda status: [dict(label="hello, 0 g", trial="hello", case="nominal", status=status, states=dict(fall_tilt_deg=status), metrics=dict(fall_tilt_deg=60.))]
        body = lambda status, supply=None: dict(simulated=status, required=trial(status), power=dict(ok=supply, named="D30V30F6", missing=["hello, worn"]))
        for bodies, said in ((dict(a=body("pass")), []), (dict(a=body("pass", True)), []), (dict(a=body("pass"), b=body("fail")), ["b: "]), (dict(a=body("missing")), ["a: "]),
                             (dict(a=body("pass", False)), ["a: D30V30F6 is not enough"]), (dict(a=body("pass", "missing")), ["a: No verdict, because trials broke off: hello, worn"]), (dict(a=dict(sizing={})), ["a: was not simulated"])):
            for asked in (["--must-pass"], []):
                with self.subTest(said=said, asked=asked), mock.patch.object(workbench, "run", return_value=dict(bodies=bodies)):
                    if not said or not asked:
                        workbench.main(["bust", *asked])
                        continue
                    with self.assertRaises(SystemExit) as e:
                        workbench.main(["bust", *asked])
                    self.assertTrue(str(e.exception.code).startswith(said[0]), e.exception.code)


if __name__ == "__main__":
    unittest.main()

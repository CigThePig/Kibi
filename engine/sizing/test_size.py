"""Checks the quick numbers against the detailed 25 cm model, other robots and hand calculations.

The 25 cm figures come from the CAD masses and full-body physics in engine/whole-body.
"""
import io
from contextlib import redirect_stderr, redirect_stdout
from math import cos, radians, sin
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest import mock
import xml.etree.ElementTree as ET

import size


def old(legs, servo, spacing):
    """The 25 cm Kibi as closely as this tool can say it. It had no elbows, so this one is 26 g heavier."""
    return size.check(size.merge(size.BOOK["base"], dict(name="old", height_mm=250, look="chibi", shoulder_span_mm=60, hip_spacing_mm=spacing, arm_mm=70, arm_radius_mm=7,
                      foot_mm=[48, 24], battery_g=14.9, legs=legs, servos={"legs": servo})))


class AgainstTheOldModel(unittest.TestCase):
    def test_what_is_neither_servo_nor_battery(self):
        weights = {"L2-SC09": (334.4-5*20.6-2*13.2-14.9, .25), "L10-SC09": (472.6-5*20.6-10*13.2-14.9, .25), "L10-STS": (552.0-15*20.6-14.9, .25),
                   "Microban": (819-19*18-95, .30)}                 # two 18650 cells, assumed to be 95 g together
        for name, (grams, metres) in weights.items():
            with self.subTest(name):
                low, high = size.RANGE["rest"]
                self.assertLess(low*.98, grams/metres**2)
                self.assertLess(grams/metres**2, high)

    def test_centre_of_mass(self):
        low, high = size.RANGE["com"]
        for legs, servo, height in (("linked", "SC09", 136.2), ("ten", "SC09", 107.0), ("ten", "STS3032", 97.7)):
            with self.subTest(legs=legs, servo=servo):
                _, com = size.weigh(old(legs, servo, 37), 3300)
                self.assertTrue(low < height/com < high, height/com)            # so the range that every verdict uses covers the real error

    def test_squat_torque(self):
        thigh = size.body(old("linked", "SC09", 30))[0]["thigh"]
        self.assertAlmostEqual(thigh, 19.53, delta=.8)
        for dip, torque in ((0, 25.8), (10, 85.8)):
            self.assertAlmostEqual(size.G*334.4*2*size.knee_out(19.53, dip), torque, delta=.05*torque)

    def test_hip_roll_is_the_known_lever(self):
        # 78 percent of 472.6 g on the right foot, hip axis 12 mm outside its middle, gave 35.9 mN.m after the leg's own weight.
        self.assertAlmostEqual(size.G*472.6*.78*(15.4-(21.82-18.38)), 35.9, delta=8)

    def test_static_tip(self):
        r = size.study(old("linked", "SC09", 30))
        low, high = r["tips"]["backward"]
        # The old body tipped at 9.42 deg because its feet sat 1.4 mm off centre. Centred ones would have given 10.0.
        self.assertTrue(low < size.degrees(size.atan(24/136.2)) < high, r["tips"])

    def test_the_old_choice_still_works_at_its_own_size(self):
        c = old("linked", "SC09", 34)
        self.assertEqual([s for s in size.study(c)["fails"] if "quat" in s or "aist" in s], [])

    def test_arm_and_head(self):
        self.assertAlmostEqual(size.arm_torque(70, 0, 50, 20), 30.9, places=1)
        self.assertAlmostEqual(size.arm_torque(110, 0, 40, 20), 43.2, delta=.1)
        for edge, over, angle in ((15, 20, 110.6), (20, 20, 120.7), (22, 18, 126.5)):
            self.assertAlmostEqual(size.raise_angle(edge, over, 7, 70), angle, places=1)

    def test_cup(self):
        upper = .5107*110                                       # the split measured from the Hina photo
        half = 350*221/900/2                                    # and the shoulder width
        self.assertAlmostEqual(size.arm_pose(upper, 110-upper, 32-half, 90, 35)[1], -7.30, places=1)
        self.assertGreater(size.arm_pose(upper, 110-upper, 45-half, 90, 35)[1], 0)
        far = size.hypot(90, 35, 45-43)                         # straight line from shoulder to grip at full reach
        for arm, ok in ((far-1, False), (far+1, True), (110, True)):
            self.assertEqual(size.reach(size.load("bust", [f"arm_mm={arm}"]), "cradle")["ok"], ok)
        self.assertAlmostEqual(size.reach(size.load("bust"), "direct")["inward"], 16.1, places=1)


class Geometry(unittest.TestCase):
    def test_pose_reaches_its_target(self):
        for target in ((10, 90, 35), (-11, 55, 35), (0, 75, 45)):
            pitch, out, bend = map(radians, size.arm_pose(55, 55, *target))
            along, ahead = 55+55*cos(bend), 55*sin(bend)
            x, y, z = along*sin(out), ahead, along*cos(out)     # before the shoulder pitches
            hand = (x, y*cos(pitch)+z*sin(pitch), z*cos(pitch)-y*sin(pitch))
            for got, want in zip(hand, target):
                self.assertAlmostEqual(got, want, places=6)
        self.assertIsNone(size.arm_pose(55, 55, 0, 120, 0))

    def test_microban_sets_the_allowance_for_one_foot(self):
        self.assertAlmostEqual(size.G*819*72/2/size.SERVOS["XL330"]["stall"], .56, places=2)
        self.assertLess(.56, size.BRIEF)

    def test_knees_never_get_easier_by_bending(self):
        levers = [size.knee_out(40, d) for d in range(0, 90, 5)]
        self.assertEqual(levers, sorted(levers))


class Configurations(unittest.TestCase):
    def test_every_published_configuration_runs(self):
        for name in size.BOOK["configs"]:
            r = size.study(size.load(name))
            self.assertLess(r["mass_g"][0], r["mass_g"][1])
            self.assertEqual(set(r["tips"]), {"forward", "backward", "sideways"})
            self.assertNotEqual(r["verdict"], "ruled out")
            self.assertTrue(r["unproven"], "nothing has been built, so something always rests on trust")

    def test_planted_faults_are_caught(self):
        faults = [("linked", "servos.squat=SC09", "Squat needs"), ("ten", "servos.legs=SC09", "Hip roll needs"), ("ten", "look=chibi", "thigh is"), ("ten", "hip_spacing_mm=40", "legs collide"),
                  ("linked", "limits.waist=[-6,6]", "Waist has to turn"), ("bust", "stand_mm=[30,120]", "tips forward"), ("twelve", "hip_spacing_mm=72", "hanging hands"), ("ten", "shoulder_span_mm=80", "hanging hands"), ("linked", "hip_spacing_mm=20", "feet overlap"),
                  ("linked", 'look={"head":0.28,"shoulder":0.71,"hip":0.385}', "arm meets the head"), ("linked", "arm_mm=70", "cannot hold the cup out"), ("linked", "arm_mm=96.7", "almost straight"), ("linked", "foot_mm=[30,40]", "tips forward"),
                  ("ten", "foot_mm=[70,60]", "feet overlap")]
        for name, change, words in faults:
            with self.subTest(change=change):
                before, after = (" ".join(size.study(size.load(name, x))["fails"]) for x in ([], [change]))
                self.assertNotIn(words, before)
                self.assertIn(words, after)

    def test_extras_count_and_weigh(self):
        plain, more = (size.study(size.load("bust", x)) for x in ([], ['extras=["nod","wrist"]']))
        self.assertEqual(more["servo_count"], plain["servo_count"]+3)
        self.assertGreater(more["mass_g"][0], plain["mass_g"][0])
        self.assertGreater(more["loads"][0]["high"], plain["loads"][0]["high"])
        self.assertIn("nod", {f["joint"] for f in more["loads"]})

    def test_typing_mistakes_are_refused(self):
        for bad in ("height=350", "height_mm", "height_mm=tall", "height_mm=-1", "height_mm=true", "servos.kneee=SC09", "servos.squat=XL430", "look=cute", 'extras=["tail"]', "legs=eight",
                    "servos=1", "foot_mm=70", "base.legs=ten", "limits=1", "limits.shoulder_roll=16", "limits.shoulder_roll=[16,-16]", "limits.tail=[0,1]", "grip=teeth", "stand_mm=[0,5]", 'look={"head":0.3}', 'look={"head":0.3,"shoulder":0.8,"hip":0.4}'):
            with self.subTest(bad), self.assertRaises(ValueError):
                size.load("linked", [bad])
        with self.assertRaises(ValueError):
            size.load("missing")
        with mock.patch.dict(size.BOOK["configs"], {"odd": {"like": "charakter"}}), self.assertRaisesRegex(ValueError, "charakter"):
            size.load("odd")

    def test_a_change_leaves_the_original_alone(self):
        before = size.study(size.load("ten"))
        size.load("ten", ["servos.legs=SC09", "look=slim"])
        self.assertEqual(before, size.study(size.load("ten")))


class Certainty(unittest.TestCase):
    """The two faults found in review, and the same kind of fault anywhere else."""

    def test_wide_shoulders_need_more_turn_than_the_limit(self):
        # Shoulders 120 mm apart need 22 deg inward for the cradle. The target is 16 and the B2 shoulder reached 3.
        wide = "shoulder_span_mm=120"
        r = size.study(size.load("linked", [wide]))
        self.assertAlmostEqual(r["reach"]["cradle"]["inward"], 22, delta=.5)
        self.assertEqual(r["verdict"], "ruled out")
        self.assertIn("Shoulder roll has to turn 22° inward, and its limit is 16°", r["fails"])
        for limit, level in ((21, "doubts"), (23, "doubts"), (30, "unproven")):
            with self.subTest(limit=limit):
                r = size.study(size.load("linked", [wide, f"limits.shoulder_roll=[-{limit},126]"]))
                self.assertEqual([k for k in ("fails", "doubts", "unproven") if any(s.lower().startswith(("shoulder roll", "the shoulder roll")) for s in r[k])], sorted({level, "unproven"}))
                self.assertIn("from -3° to 126°", " ".join(r["unproven"]))

    def test_the_lighter_body_can_be_the_one_that_tips(self):
        c = size.load("linked", ["foot_mm=[56,40]"])
        tip = lambda rest, com=1.: next(n.value for n in size.demands(c, dict(rest=rest, com=com, shell=.18, ahead=0)) if n.say.startswith("it tips forward"))
        self.assertAlmostEqual(tip(4300), 6.53, delta=.05)
        self.assertAlmostEqual(tip(3000), 6.21, delta=.05)
        self.assertLess(tip(3000), size.TIP_NEEDED)
        r = size.study(c)
        self.assertEqual(r["verdict"], "in doubt")
        self.assertIn("tips forward", " ".join(r["doubts"]))
        self.assertLess(r["tips"]["forward"][0], 6.21)
        self.assertGreater(r["tips"]["forward"][1], 6.53)
        self.assertIn("tips forward", " ".join(size.study(size.load("linked", ["foot_mm=[46,40]"]))["fails"]))

    def test_a_low_head_leaves_no_room_for_a_raised_arm(self):
        # The raise alone looked fine at 92 deg, and in simulation the slim Kibi hit its head.
        r = size.study(size.load("bust", ["look=slim"]))
        self.assertGreater(r["raise_deg"], size.RAISE_NEEDED)
        self.assertEqual(r["verdict"], "in doubt")
        self.assertIn("room under the head", r["doubts"][0])
        self.assertIn("room under the head", size.study(size.load("bust", ["look=slim", "arm_radius_mm=12"]))["fails"][0])
        self.assertEqual(size.study(size.load("bust", ["look=slim", "arm_radius_mm=8"]))["doubts"], [])

    def test_no_guess_that_fails_is_left_out_of_a_verdict(self):
        tries = [[], ["foot_mm=[56,40]"], ["height_mm=325", "look=slim"], ["servos.elbow=STS3215"], ["arm_mm=125"], ["grip=direct"]]
        for name in size.BOOK["configs"]:
            for change in tries:
                try:
                    c = size.load(name, change)
                except ValueError as e:                         # an arm that is drawn around one servo and one length says so, and so does a shoe drawn around its servo
                    if size.load(name)["leg_drive"] == "rods" and any(x.startswith("foot_mm") for x in change):
                        self.assertIn("the shoe of a leg with rods is 80 x 50 mm", str(e))
                        continue
                    self.assertIn("geared", size.load(name)["arms"].values())
                    self.assertIn("geared arm is drawn", str(e))
                    continue
                r = size.study(c)
                for rest in (3000, 3400, 3900, 4300):
                    for com in (.94, 1, 1.06):
                        for n in size.demands(c, dict(rest=rest, com=com, shell=.18, ahead=0)):
                            if n.value < n.limit if n.least else n.value > n.limit:
                                self.assertNotEqual(r["verdict"], "not ruled out", (name, change, n.say))

    def test_every_joint_is_held_to_its_limit(self):
        for name in size.BOOK["configs"]:
            for joint, (low, high) in size.study(size.load(name))["turns"].items():
                if max(-low, high) > 6:
                    with self.subTest(name, joint=joint):
                        least = max(-1, size.load(name)["limits"][joint][0]) if "geared" in size.load(name)["arms"].values() else -1        # that arm may not be told to go further than it is drawn for
                        r = size.study(size.load(name, [f"limits.{joint}=[{least:g},{max(1, least+1):g}]"]))
                        self.assertTrue(any(s.lower().startswith(joint.replace("_", " ")+" has to turn") for s in r["fails"]), r["fails"])

    def test_a_passing_verdict_never_claims_success(self):
        text = size.table([size.study(size.load("ten"))])
        self.assertIn("**not ruled out**", text)
        self.assertIn("Nothing has been built", text)
        for word in ("feasible", "works.", "nothing rules it out"):
            self.assertNotIn(word, text)

    def test_an_idea_for_a_drive_stays_an_idea(self):
        r = size.study(size.load("bust", ["servos.shoulder=STRAIN5"]))
        self.assertIn("STRAIN5 does not exist", " ".join(r["unproven"]))
        self.assertIn("2 kinds of drive electronics", " ".join(r["unproven"]))
        self.assertIn("4 STRAIN5 without a price", size.table([r]))
        self.assertIn("our guess", " ".join(size.study(size.load("twelve"))["unproven"]))


class Output(unittest.TestCase):
    def test_the_workbench_can_stop_after_sizing_without_any_packages(self):
        with tempfile.TemporaryDirectory() as folder:
            command = [sys.executable, "-S", str(size.HERE.parent/"workbench.py"), "--size", "--out", folder, "--"]
            done = subprocess.run(command+["linked; linked look=slim"], capture_output=True, text=True, encoding="utf-8")
            self.assertEqual(done.returncode, 0, done.stderr)
            text = (Path(folder)/"report.md").read_text(encoding="utf-8")
            self.assertIn("linked, look=slim: in doubt", text)
            self.assertEqual(text.count("asks of its drive"), 2)
            self.assertTrue((Path(folder)/"sizes.svg").exists())
            self.assertNotEqual(subprocess.run(command+["linkd"], capture_output=True).returncode, 0)

    def test_command_line_and_drawing(self):
        with tempfile.TemporaryDirectory() as folder:
            path, text = Path(folder)/"kibi.svg", io.StringIO()
            with redirect_stdout(text):
                size.main(["linked", "--try", "look=slim", "height_mm=325", "--try", "servos.squat=SC09", "--draw", str(path)])
            self.assertIn("| | linked | linked, look=slim, height_mm=325 | linked, servos.squat=SC09 |", text.getvalue())
            self.assertEqual(ET.parse(path).getroot().tag, "{http://www.w3.org/2000/svg}svg")
        with redirect_stdout(io.StringIO()) as text:
            size.main(["twelve", "--needs"])
            size.main(["linked", "twelve", "--grid", "look=slim/middle", "servos.squat=SC09/STS3215"])
        rows = [r for r in text.getvalue().splitlines() if r.endswith("|") and "| linked |" in r]
        self.assertEqual(len(rows), 4)
        self.assertTrue(rows[0].startswith("| not ruled out") and rows[-1].startswith("| ruled out"), rows)
        self.assertRegex(text.getvalue(), r"\| hip roll \| 2 \| -14 to 14° \| – \| 289 mN·m \| XL330")
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            size.main(["linked", "--try", "nonsense=1"])


if __name__ == "__main__":
    unittest.main()

"""Does the power budget notice a supply that is too small, and does the simulated supply behave like one?"""
import contextlib
import copy
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import bench
import plant as pl
import power
import robot as rb
import trials

size = power.size


def ran(peak, busy=None, mean=.3, falls=False, label="hello"):
    """One simulated trial, as far as the budget looks at it."""
    return dict(label=label, states=dict(complete="pass", fall_tilt_deg="fail" if falls else "pass"), amps=dict(peak=peak, busy=busy or peak/2, mean=mean, surge=peak*1.2))


def body(*changes, **more):
    c = size.load("character", list(changes))
    c.update(more)
    return size.check(c)


class Budget(unittest.TestCase):
    def test_the_old_supply_is_reported_too_small_for_the_simulated_peak(self):
        """3.6 A of servos on a supply sold as 3.3 A went unnoticed, because nothing compared the two."""
        old = power.study(body("supply=D30V30F6"), [ran(3.6)])
        self.assertIs(old["ok"], False)
        self.assertIn("TOO SMALL", power.headline(old))
        wrong = [r[0] for r in old["supplies"]["D30V30F6"]["rows"] if not r[3]]
        self.assertIn("highest current over 50 ms", wrong)
        good = power.study(body("supply=D36V50F6", "battery_cells=3"), [ran(3.6)])
        self.assertIs(good["ok"], True)
        self.assertIs(power.study(body("supply=D36V50F6", "battery_cells=3"), [ran(9.)])["ok"], False)
        self.assertIsNone(power.study(body(), [ran(3.6)])["ok"])

    def test_a_trial_that_broke_off_leaves_the_verdict_open(self):
        broken = dict(label="offer", states=dict(complete="fail"), metrics=dict(complete=0.))
        for change, verdict in (("supply=D36V50F6", "missing"), ("supply=null", "missing"), ("supply=D30V30F6", False)):
            with self.subTest(change):
                found = power.study(body(change, "battery_cells=3"), [ran(4.), broken])
                self.assertEqual((found["ok"], found["missing"]), (verdict, ["offer"]))
        nothing = power.study(body("supply=D36V50F6", "battery_cells=3"), [broken])
        self.assertEqual((nothing["ok"], nothing["need"]), ("missing", None))
        with contextlib.redirect_stdout(io.StringIO()) as said:
            power.tell(body("supply=D36V50F6"), nothing)
        self.assertIn("No verdict", said.getvalue())
        self.assertIn("unknown", power.headline(nothing))

    def test_a_trial_that_broke_off_counts_as_missing_even_with_currents(self):
        """The simulator gives a sum of the currents up to the moment it breaks off. That was taken for the current of the whole trial."""
        real = trials.run

        def upset(p, i):
            if i == 3000:
                p.d.qpos[-3:] = np.nan
        with tempfile.TemporaryDirectory() as folder, contextlib.chdir(folder), mock.patch.object(trials, "run", lambda *a, **k: real(*a, **k, sabotage=upset)):     # MuJoCo writes its warnings into a file
            broken = bench.one(dict(build=dict(config=["bust"]), trial="hello", label="hello, broken"))
        self.assertEqual((set(broken["amps"]), broken["states"]["complete"]), ({"peak", "busy", "mean", "surge"}, "missing"))
        c = body("supply=D36V50F6", "battery_cells=3")
        endless = dict(ran(4., label="endless"), amps=dict(peak=float("nan"), busy=1., mean=1., surge=1.))
        for row in (broken, dict(ran(1., label="reset"), states=dict(complete="missing")), endless):
            with self.subTest(row["label"]):
                found = power.study(c, [ran(3.6), row])
                self.assertEqual((found["ok"], found["missing"], found["need"]["trials"]), ("missing", [row["label"]], 1))
                self.assertIsNone(power.study(c, [row])["need"])
                with self.assertRaisesRegex(ValueError, "broke off"):
                    power.needs(c, [ran(3.6), row])

    def test_what_is_left_out_of_the_body_takes_no_current(self):
        names = lambda *changes: {v[0] for v in power.loads(body(*changes))}
        whole = names()
        gone = {"without=eyes": {"screens"}, "without=electronics": {"controller", "motion sensor", "servo bus board"}, "without=bow,ears": set(), "eyes=printed": {"screens"}}
        for change, less in gone.items():
            with self.subTest(change):
                self.assertEqual(whole-names(change), less)
        self.assertEqual({v[0] for v in power.loads(size.load("bust"))}, whole, "a body made of blocks has no modules to leave out")
        import blocks
        modules = set(sys.modules[blocks.character().left_out.__module__].MODULES)
        self.assertLessEqual({v["module"] for v in power.BOOK["loads"].values()}, modules)
        found = power.study(body("without=battery", "supply=D36V50F6", "battery_cells=3"), [ran(3.6)])
        self.assertIn("no battery", {r[2] for r in found["supplies"]["D36V50F6"]["rows"]})

    def test_every_kind_of_limit_can_be_the_one_that_fails(self):
        c, runs = body("supply=D36V50F6", "battery_cells=3"), [ran(3.6)]
        failing = lambda c, runs: {r[0].split(",")[0] for r in power.study(c, runs)["supplies"]["D36V50F6"]["rows"] if not r[3]}
        self.assertEqual(failing(c, runs), set())
        self.assertEqual(failing(c, [ran(3.6, busy=5.5)]), {"current for seconds"})
        self.assertIn("voltage at the servos then", failing(dict(c, battery_cells=2), runs))
        self.assertIn("battery inside its input range", failing(dict(c, battery_cells=1), runs))
        self.assertIn("discharge of the battery", failing(dict(c, battery_g=5), runs))
        supply = copy.deepcopy(power.BOOK["supplies"]["D36V50F6"])
        with mock.patch.dict(power.BOOK["supplies"], D36V50F6=dict(supply, volts=8.4)):
            self.assertIn("voltage the servos accept", failing(c, runs))

    def test_everything_that_is_on_the_robot_is_counted(self):
        base = power.needs(body(), [ran(2.)])
        self.assertAlmostEqual(base["peak_a"], 2*1.25+sum(v[2] for v in base["loads"]))
        self.assertLess(power.needs(body("eyes=printed"), [ran(2.)])["peak_a"], base["peak_a"])
        pack = dict(name="backpack", link="torso", box=[40, 20, 50], mass_g=60, power_w=6)
        self.assertAlmostEqual(power.needs(body(add=[pack]), [ran(2.)])["peak_a"]-base["peak_a"], 1.)
        self.assertGreater(power.needs(body(), [ran(2.), ran(3., falls=True, label="offer")])["peak_a"], base["peak_a"])
        found = power.needs(body(), [ran(2.), ran(3., falls=True, label="offer")])["servos"]
        self.assertEqual((found["upright"], found["peak_in"]), (2., "offer, where it falls"))
        with self.assertRaisesRegex(ValueError, "no simulated trial"):
            power.needs(body(), [dict(label="x", states={}, metrics={})])

    def test_a_measured_value_replaces_a_guess_and_says_so(self):
        c = body()
        guess = {v[0]: v for v in power.loads(c)}["controller"]
        with mock.patch.dict(power.BOOK["loads"]["controller"], measured=dict(typical_a=.2, peak_a=.45)):
            real = {v[0]: v for v in power.loads(c)}["controller"]
        self.assertEqual((guess[3], real[3]), ("guess, maker", "measured"))
        self.assertEqual(real[1:3], (.2, .45))
        for group in (*power.BOOK["loads"].values(), *power.BOOK["supplies"].values(), power.BOOK["reserve"], power.BOOK["battery"]):
            self.assertLessEqual(set(group["guess"]) | set(group["measured"]), set(group), "names a field that does not exist")

    def test_a_supply_nobody_knows_is_refused(self):
        for change, word in (("supply=BIG", "supply must be"), ("battery_cells=0", "battery_cells"), ("battery_cells=true", "battery_cells")):
            with self.subTest(change), self.assertRaisesRegex(ValueError, word):
                body(change)

    def test_the_command_ends_with_an_error_when_the_named_supply_is_too_small(self):
        class Crew:
            def __init__(self, *a, **k): pass
            def __enter__(self): return self
            def __exit__(self, *a): pass
        for supply, fails in (("D30V30F6", True), ("D36V50F6", False)):
            with self.subTest(supply), mock.patch.object(power, "ProcessPoolExecutor", Crew), mock.patch.object(bench, "run", lambda *a: [ran(3.6)]), contextlib.redirect_stdout(io.StringIO()) as said:
                run = lambda: power.main(["bust", f"supply={supply}", "battery_cells=3"])
                if fails:
                    self.assertRaisesRegex(SystemExit, "does not fit", run)
                else:
                    run()
            self.assertIn("Nothing here was measured", said.getvalue())


class Line(unittest.TestCase):
    """The simulated supply: a voltage behind a resistance, with a limit to its current."""

    @classmethod
    def setUpClass(cls):
        cls.robot, cls.table = bench.ready(dict(config=["bust"]))

    def pull(self, steps=40, **case):
        """Every servo is asked for a position far away at once. Returns the whole current, the voltage, and the part of the current that makes torque."""
        p = pl.Plant(self.robot, self.table, case)
        p.place({**rb.rest(self.robot), **rb.rest_upper(self.robot)})
        rows = [p.advance(p.encoders()+1.)[3:]+(p.volts,) for _ in range(steps)]
        return np.array([(amps+float(p.lost@np.abs(w)), volts, amps) for amps, w, volts in rows])[5:]

    def test_a_limit_holds_the_current_and_lets_the_voltage_go(self):
        free, tight = self.pull(), self.pull(limit_a=2.)
        self.assertGreater(free[:, 0].max(), 4)
        self.assertLess(tight[-10:, 0].max(), 2.2)
        self.assertLess(tight[-10:, 1].max(), .7*free[-10:, 1].min())
        # Far from its limit a supply is only pulled down a little further, by what turning servos lose.
        wide = self.pull(limit_a=50.)
        lower = free[:, 1]-wide[:, 1]
        self.assertTrue((lower >= -1e-9).all() and lower.max() <= .1*(wide[:, 0]-wide[:, 2]).max()+1e-9, lower.max())
        self.assertTrue(np.allclose(wide[:, 0], free[:, 0], rtol=.02))

    def test_the_limit_counts_what_turning_servos_lose(self):
        """The limit held only the current that makes torque. What a turning servo takes on top came for free, and the supply gave more than it can."""
        free = self.pull(400)
        self.assertGreater((free[:, 0]-free[:, 2]).max(), .2, "nothing turns here, so this shows nothing")
        for limit in (1., 2.):
            tight = self.pull(400, limit_a=limit)
            with self.subTest(limit=limit):                     # over 10 ms, since the voltage follows within a few
                self.assertLess(np.convolve(tight[20:, 0], np.ones(20)/20, "valid").max(), 1.08*limit)
        # Without a limit there is no supply to look at, and the published trials of the 25 cm study have to come out as they did.
        self.assertTrue(np.array_equal(self.pull(400, limit_a=0.), free))

    def test_a_turning_servo_takes_what_its_data_sheet_says(self):
        p = pl.Plant(self.robot, self.table)
        s = p.servos[0]
        friction = 15/(s["stall"]*1e3+15)*s["amps"]
        self.assertAlmostEqual(s["lost"]+friction, size.SERVOS[s["name"]]["motor"]["no_load_a"], places=6)
        move = trials.motion(self.robot, self.table, "hello", None, self.robot.exp)
        rec = trials.run(self.robot, self.table, move)
        whole = rec["whole_amps"]
        self.assertGreater(whole["peak"], rec["peak_amps_50ms"])
        self.assertTrue(whole["mean"] < whole["busy"] <= whole["peak"] <= whole["surge"])


if __name__ == "__main__":
    unittest.main()

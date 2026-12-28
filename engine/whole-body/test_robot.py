"""Physics, evidence and prices. Every defect found while building the study is put back here on purpose and must be caught."""
import copy
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np

import audit
import bench
import costs
import host
import kibi
import mass
import plant as pl
import replay
import robot as rb
import score
import step
import summary
import trials

HERE = Path(__file__).resolve().parent
sys.path.append(str(HERE.parent))
import benchmark        # noqa: E402

L2 = dict(lower="L2", servos=None)
L10 = dict(lower="L10", servos=None)


def robot(build=L2):
    return bench.ready(build)


def play(build=L2, trial="stand", **more):
    """One trial with its record, move and verdict."""
    r, t = robot(build)
    exp = trials.experiment()
    move = trials.motion(r, t, trial, more.pop("variant", None), exp)
    rec = trials.run(r, t, move, **more)
    found = score.measure(rec, move, trial, r, t, exp, False)
    return rec, move, found, score.grade(found, trial, exp, bench.regulator_a(r))


_kept = {}


def kept(name, **job):
    if name not in _kept:
        _kept[name] = play(**job)
    return _kept[name]


def hello():
    return kept("hello", trial="hello", case=dict(hand_load_g=20))


class Prices(unittest.TestCase):
    def test_merged_list_adds_up_to_the_published_totals(self):
        m = costs.merged()
        self.assertEqual((m["shoulders"], m["shared"], m["all"]), (243.62, 97.66, 341.28))
        self.assertEqual((m["servos"], m["servo_cad"]), (5, 190.))
        self.assertEqual(m["shoulders"]+m["shared"], m["all"])
        self.assertEqual(len(m["unpriced"]), 3)         # face, controller and power connector were reserved space without a price

    def test_every_servo_and_part_is_priced_once(self):
        for build in (L2, L10):
            r, t = robot(build)
            c = costs.robot_cost(r, t)
            servos = sum(x["count"] for x in c["rows"] if "servo" in x["item"] and x["section"] in ("upper body", "lower body") and x["group"] == "servos")
            self.assertEqual(servos, len(r.driven))
            prints = [x["item"] for x in c["rows"] if x["group"] == "prints"]
            self.assertEqual(sorted(prints), sorted(p["name"] for p in t["parts"] if p["group"] == "lower" and p["kind"] in ("designed", "cosmetic")))
            for x in c["rows"]:
                self.assertTrue(0 < x["low"] <= x["expected"] <= x["high"], x)
            again = [round(sum(x[k]*x["count"] for x in c["rows"] if x["section"] != "bought once"), 2) for k in ("low", "expected", "high")]
            np.testing.assert_allclose(again, c["parts"], atol=.02)
            self.assertTrue(c["unknown"])


class SecondOpinion(unittest.TestCase):
    """audit.py must agree with an intact robot and object to each planted fault."""

    @classmethod
    def setUpClass(cls):
        import cad
        cls.robot, cls.table = robot()
        cls.rows = cad.everything(cls.robot)
        cls.text = pl.xml(cls.robot, cls.table)

    def plant(self, text=None, table=None):
        return pl.Plant(self.robot, table or self.table, text=text)

    def test_intact_robot(self):
        r = audit.check(self.robot, self.table, self.rows)
        self.assertTrue(r["ok"], {k: v for k, v in r["checks"].items() if not v["ok"]})

    def test_missing_and_doubled_mass(self):
        for factor in (0, 2):
            t = copy.deepcopy(self.table)
            servo = next(p for p in t["parts"] if p["name"] == "squat servo")["mass_g"]
            t["links"]["pelvis"]["mass_g"] += (factor-1)*servo
            self.assertFalse(audit.masses(self.robot, t, self.rows, self.plant(table=t))["ok"])
        battery = [r for r in self.rows if r.name == "battery"]
        self.assertFalse(audit.pieces(self.robot, self.rows+battery)["ok"])
        self.assertFalse(audit.pieces(self.robot, [r for r in self.rows if r.name != "waist servo"])["ok"])

    def test_misplaced_mass(self):
        t = copy.deepcopy(self.table)
        t["links"]["pelvis"]["centre_mm"][1] += 2
        self.assertFalse(audit.centres(self.robot, self.rows, self.plant(table=t))["ok"])

    def test_reversed_joints(self):
        for name in ("waist", "right_side", "right_foot_hinge"):
            a = self.text.index(f'<joint name="{name}"')
            line = self.text[a:self.text.index("/>", a)]
            axis = line.split('axis="')[1].split('"')[0]
            flipped = " ".join(f"{-float(v):g}" for v in axis.split())
            self.assertTrue(audit.frames(self.robot, self.plant())["ok"])
            self.assertFalse(audit.frames(self.robot, self.plant(self.text.replace(line, line.replace(f'axis="{axis}"', f'axis="{flipped}"'))))["ok"], name)

    def test_hidden_supports(self):
        tie = '<equality><weld body1="torso" solref="0.02 1"/></equality>'
        post = '<geom name="post" type="box" size=".01 .01 .05" pos="0 -.03 .05"/><body name="torso"'
        faults = {"welded to the world": self.text.replace("</mujoco>", tie+"</mujoco>"), "pinned foot": self.text.replace("</mujoco>", '<equality><connect body1="right_foot" anchor="0 0 0"/></equality></mujoco>'),
                  "extra post": self.text.replace('<body name="torso"', post), "no free joint": self.text.replace('<freejoint name="root"/>', '<joint name="root" type="slide" axis="0 0 1"/>'),
                  "weak gravity": self.text.replace("-9.80665", "-4.9"), "thick air": self.text.replace("<option ", '<option viscosity="0.5" '), "carried torso": self.text.replace('<body name="torso"', '<body name="torso" gravcomp="0.5"')}
        self.assertTrue(audit.free(self.plant())["ok"])
        for name, text in faults.items():
            self.assertNotEqual(text, self.text, name)
            self.assertFalse(audit.free(self.plant(text))["ok"], name)

    def test_extra_floor_force_is_noticed(self):
        heavier = self.text.replace('<body name="payload"', '<body name="payload"').replace('<body name="right_foot"', '<body name="ballast"><inertial pos="0 0 0" mass="0.05" diaginertia="1e-6 1e-6 1e-6"/></body><body name="right_foot"')
        self.assertFalse(audit.standing(self.robot, self.table, heavier)[0]["ok"])


class Physics(unittest.TestCase):
    def test_nothing_but_servos_and_floor_moves_kibi(self):
        """No outside force at any step of a greeting, and only the start is ever written."""
        r, t = robot()
        move = trials.motion(r, t, "hello")
        seen = []
        def watch(p, i):
            seen.append(max(abs(p.d.xfrc_applied).max(), abs(p.d.qfrc_applied).max()))
        short = host.Motion("hello", move.time[:3001], move.upper[:3001], move.sway[:3001], move.depth[:3001], None, None, dict(last=3.))
        rec = trials.run(r, t, short, sabotage=watch)
        self.assertEqual(max(seen), 0.)
        self.assertTrue(rec["sabotaged"])
        step = np.abs(np.diff(rec["qpos"], axis=0)).max()
        self.assertLess(step, .05)                      # 2 ms apart: a reset would jump

    def test_push_ends_when_declared(self):
        p = dict(at_s=.4, duration_s=.05, impulse_mNs=20, direction_deg=90)
        forces = []
        play(trial="push", push=p, sabotage=lambda q, i: forces.append(np.linalg.norm(q.d.xfrc_applied[q.torso, :3])))
        f = np.array(forces)
        self.assertAlmostEqual(f.sum()*pl.STEP*1e3, 20, delta=.1)
        self.assertEqual(f[round(.451/pl.STEP):].max(), 0)

    def test_asked_and_achieved_stay_separate(self):
        rec, move, found, states = hello()
        i = rec["names"].index("right_side")
        asked = rec["path"][np.minimum(np.rint(rec["time"]*1e3).astype(int), len(rec["path"])-1)][:, i]
        apart = np.abs(asked-rec["q"][:, i])
        self.assertGreater(apart.max(), .5)
        self.assertLess(np.sqrt((apart**2).mean()), 4)

    def test_same_seed_same_result(self):
        a, b = (play(trial="bend", seed=7)[0]["qpos"] for _ in range(2))
        np.testing.assert_array_equal(a, b)

    def test_electric_input_exceeds_mechanical_output(self):
        found = hello()[2]
        self.assertGreater(found["electric_j"], found["mechanical_j"])
        self.assertGreater(found["mechanical_j"], 0)

    def test_unstable_robot_falls_forward_for_the_predicted_reason(self):
        """Torso mass is moved forward until the whole centre is 4 mm ahead of the toes. Statics says it must tip forward, and it does."""
        r, t = robot()
        toes, com = r.dims["foot"]["y"][1], host.static_state(r, t, 0., 0.)["com"][1]
        move = (toes+4-com)*t["total_g"]/t["links"]["torso"]["mass_g"]
        rec, _, found, states = play(trial="stand", case=dict(com_shift_mm=(0, move)))
        self.assertEqual(states["fall_tilt_deg"], "fail")
        k = np.argmax(np.degrees(np.arccos(np.clip(rec["up"][:, 2], -1, 1))) > 30)
        self.assertGreater(rec["up"][k, 1], .4)
        self.assertLess(abs(rec["up"][k, 0]), .15)

    def test_weak_motors_fail(self):
        def weaken(p, i):
            if i == 0:
                p.electric = p.electric*.12
        _, _, _, states = play(trial="hello", case=dict(hand_load_g=20), sabotage=weaken)
        self.assertNotEqual(score.overall([v for k, v in states.items() if k != "head_gap_mm"]), "pass")

    def test_ice_lets_the_feet_slip(self):
        found = play(trial="push", case=dict(floor_friction=.02), push=dict(at_s=.4, duration_s=.05, impulse_mNs=40, direction_deg=90))[2]
        self.assertGreater(found["slip_mm"], 1)

    def test_short_touch_between_saved_samples_counts(self):
        """The arm is thrown into the hip for one physics step that no saved sample covers."""
        r, t = robot()
        def touch(p, i):
            if i == 1001:
                a = p.all_q["right_side"]
                touch.was = p.d.qpos[a]
                p.d.qpos[a] = math.radians(-20)
            if i == 1002:
                p.d.qpos[p.all_q["right_side"]] = touch.was
        rec = trials.run(r, t, host.Motion("audit", trials.grid(.7)), sabotage=touch)
        self.assertTrue(any("right arm" in k for k in rec["strays"]), rec["strays"])

    def test_a_design_that_cannot_reach_a_share_fails_instead_of_stopping(self):
        r, t = robot(L10)
        s = host.sway_for_share(r, t, .98)
        self.assertEqual(s, host.sway_limit(r))
        self.assertLess(host.static_share(host.static_state(r, t, s, 0.)), .98)

    def test_two_servo_legs_refuse_a_forward_lean(self):
        with self.assertRaises(ValueError):
            rb.leg_pose(robot()[0], pitch=2.)


class Evidence(unittest.TestCase):
    """Broken evidence never passes."""

    def again(self, change, trial="hello"):
        rec, move, _, _ = hello()
        bad = dict(rec)
        change(bad)
        r, t = robot()
        exp = trials.experiment()
        return score.grade(score.measure(bad, move, trial, r, t, exp, False), trial, exp, 2.5)

    def test_whole_record_is_complete(self):
        self.assertEqual(hello()[3]["complete"], "pass")
        self.assertEqual(hello()[3]["head_gap_mm"], "missing")      # no gap was computed here, and that is not a pass
        self.assertEqual(score.overall(hello()[3]), "missing")

    def test_cut_short(self):
        def cut(rec):
            for k in ("time", "q", "torque", "load", "com", "up", "torso", "feet", "volts", "amps", "qpos"):
                rec[k] = rec[k][:-400]
        self.assertEqual(score.overall(self.again(cut)), "missing")

    def test_missing_sample_and_uneven_time(self):
        def drop(rec):
            rec["load"] = rec["load"][:-1]
        def jump(rec):
            rec["time"] = np.r_[rec["time"][:-1], rec["time"][-1]+.01]
        for f in (drop, jump):
            self.assertEqual(score.overall(self.again(f)), "missing")

    def test_not_finite(self):
        def spoil(rec):
            rec["com"] = rec["com"].copy()
            rec["com"][777, 1] = np.nan
        self.assertEqual(score.overall(self.again(spoil)), "missing")

    def test_simulation_that_blows_up_is_reported(self):
        def burst(p, i):
            if i == 500:
                p.d.qvel[:] = np.nan
        import mujoco
        mujoco.set_mju_user_warning(lambda text: None)          # the warnings are the point here, so keep them out of the log
        try:
            rec, _, _, states = play(trial="stand", sabotage=burst)
        finally:
            mujoco.set_mju_user_warning(None)
        self.assertNotEqual(rec["ended"], "complete")
        self.assertEqual(score.overall(states), "missing")

    def test_restart_inside_a_trial_is_reported(self):
        """MuJoCo can put a failed run back to its start and carry on. That must not read as a whole trial."""
        import mujoco
        def restart(p, i):
            if i == 500:
                q = p.d.qpos.copy()
                mujoco.mj_resetData(p.m, p.d)
                p.d.qpos[:] = q
        rec, _, _, states = play(trial="stand", sabotage=restart)
        self.assertNotEqual(rec["ended"], "complete")
        self.assertEqual(score.overall(states), "missing")

    def test_no_number_is_missing(self):
        self.assertEqual([score.verdict(v, 1.) for v in (None, float("nan"), "never", "fine", 1., 1.1)], ["missing", "missing", "fail", "missing", "pass", "fail"])
        self.assertEqual(score.overall([]), "missing")

    def test_motion_until_the_last_sample_has_not_settled(self):
        """A trace that stops while Kibi still moves may not count as settled."""
        def sway(rec):
            rec["com"] = rec["com"].astype(float)+np.outer(3*np.sin(2*np.pi*rec["time"]), [1, 0, 0])
        self.assertEqual(self.again(sway)["settle_s"], "fail")


class Ranking(unittest.TestCase):
    def row(self, name, feasible="pass", robust=.85, cad=70, push=40, wobble=2.):
        return dict(id=name, feasible=feasible, robust_share=robust, cost=dict(lower=[0, cad, 0]), push=dict(smallest_active=push), hand_wobble_mm=wobble)

    def test_declared_order_and_bands(self):
        exp = trials.experiment()
        cheap, dear = self.row("cheap", robust=.8), self.row("dear", robust=.9, cad=200)
        self.assertEqual(kibi.rank([dear, cheap], exp)["winner"], "cheap")             # inside the band price decides
        self.assertEqual(kibi.rank([self.row("dear", robust=.95, cad=200), cheap], exp)["winner"], "dear")
        self.assertIsNone(kibi.rank([self.row("a", "fail"), self.row("b", "missing")], exp)["winner"])
        self.assertEqual(kibi.rank([self.row("a", "fail"), dear], exp)["winner"], "dear")
        self.assertEqual(kibi.rank([self.row("a"), self.row("b")], exp)["tied"], ["a", "b"])

    def test_push_ladder_needs_an_unbroken_run(self):
        rows = [dict(label=f"push {i} toward 0", recovered=ok, status="pass") for i, ok in ((20, True), (40, False), (60, True))]
        self.assertEqual(bench.pushes(rows), {0: 20})

    def test_a_changed_upper_body_breaks_the_freeze(self):
        self.assertEqual(kibi.unfrozen(), [])
        real = kibi.upper_digests
        with mock.patch.object(kibi, "upper_digests", lambda: dict(real(), **{"design.json": "changed"})):
            self.assertEqual(kibi.unfrozen(), ["shoulder/design.json"])
            with self.assertRaisesRegex(SystemExit, "design.json"):
                kibi.challenge(Path("never-written"))
        # Code may change, but never without the record saying so.
        with mock.patch.object(kibi, "upper_digests", lambda: dict(real(), **{"scan.py": "changed"})):
            self.assertEqual(kibi.unfrozen(), [])
            self.assertIn("shoulder/scan.py", kibi.header("quick", trials.experiment())["code_changed_since_freeze"])
        # Every shoulder module the trials load has to be listed.
        folder = HERE.parent/"shoulder"
        code = "import sys, kibi; print(*[m.__file__ for m in list(sys.modules.values()) if getattr(m, '__file__', None)], sep=chr(10))"
        loaded = {p.name for p in map(Path, subprocess.run([sys.executable, "-c", code], cwd=HERE, capture_output=True, text=True, check=True).stdout.split()) if p.parent == folder}
        self.assertIn("design.py", loaded)
        self.assertEqual(loaded-set(kibi.UPPER_SOURCES), set())

    def test_an_aborted_numerical_run_is_missing_evidence(self):
        exp = trials.experiment()
        good = dict(tilt_error_deg=1., hello_share_reached=.7, depth_reached_mm=5.)
        rows = [dict(label="a", status="pass", metrics=good), dict(label="b", status="missing", metrics=dict(complete=None)), dict(label="c", status="pass", metrics=good)]
        checks = kibi.numerics(rows, exp)
        self.assertEqual(checks[0]["inside"], dict(torso_deg=None, share=None, depth_mm=None))
        self.assertTrue(all(checks[1]["inside"].values()))
        self.assertFalse(kibi.compared(checks))
        self.assertTrue(kibi.compared(kibi.numerics([rows[0], rows[2]], exp)))
        self.assertFalse(kibi.compared(kibi.numerics([rows[1], rows[0]], exp)))         # the baseline itself can be the one that failed
        self.assertIsNone(kibi.largest([1., None]))
        self.assertEqual(replay.say(None, "{:.1f} mm"), "no evidence")

    def test_a_design_whose_numbers_depend_on_the_step_gets_no_verdict(self):
        exp = trials.experiment()
        row = lambda tilt: dict(label="run", status="pass", metrics=dict(tilt_error_deg=tilt, hello_share_reached=.7, depth_reached_mm=5.))
        off = kibi.numerics([row(1.), row(10.)], exp)
        self.assertTrue(kibi.compared(off))
        self.assertFalse(kibi.settled(off))
        self.assertFalse(kibi.settled(kibi.numerics([row(1.), dict(row(1.), metrics={})], exp)))
        self.assertTrue(kibi.settled(kibi.numerics([row(1.), row(1.1)], exp)))
        # The whole scoring of a design, with stand-in trials that all pass.
        good = dict(row(1.), metrics=dict(row(1.)["metrics"], hand_wobble_mm=1.), trial="hello")
        crew = mock.Mock()
        crew.submit.return_value.result.return_value = dict(ok=True)
        for tilt, verdict in ((1.1, "pass"), (10., "missing")):
            found = dict(required=[good], adverse=[good], numerics=[good, row(tilt)])
            with mock.patch.object(kibi, "go", lambda *_: found):
                self.assertEqual(kibi.score_one(crew, "L2-SC09", kibi.candidates()[1]["L2-SC09"], exp, Path("unused"), quick=True)["feasible"], verdict)

    def test_a_tie_is_not_reported_as_no_feasible_design(self):
        exp = trials.experiment()
        tie, none = kibi.rank([self.row("a"), self.row("b")], exp), kibi.rank([self.row("a", "fail"), self.row("b", "fail")], exp)
        self.assertEqual(replay.answer(dict(ranking=tie)), "a and b meet every requirement and are too close to separate.")
        self.assertEqual(replay.answer(dict(ranking=none)), "No design meets every requirement.")
        # The written report says the same.
        record = json.loads((rb.DATA/"results"/"record.json").read_text(encoding="utf-8"))
        ids = ["L2-SC09", "L2-STS"]
        for tied, start in ((ids, "**L2-SC09 and L2-STS meet every requirement"), ([], "**No design meets every requirement.**")):
            with tempfile.TemporaryDirectory() as folder:
                record["ranking"].update(winner=None, tied=tied)
                (Path(folder)/"record.json").write_text(json.dumps(record), encoding="utf-8")
                self.assertEqual(summary.write(folder).splitlines()[2][:len(start)], start)

    def test_a_design_that_recovers_from_no_push_is_not_shown_as_the_best(self):
        push = dict(smallest_active=0, smallest_passive=40, first_fall_active=None, tested=[10, 20, 150])
        self.assertEqual([replay.pushed(push, k) for k in ("smallest_active", "smallest_passive", "first_fall_active")], ["under 10", "40", "over 150"])
        record = json.loads((rb.DATA/"results"/"record.json").read_text(encoding="utf-8"))
        record["candidates"]["L2-SC09"]["push"]["smallest_active"] = 0
        rows = {r[0]: r[1] for r in replay.comparison(record, None, ["L2-SC09"])["rows"]}
        self.assertEqual(rows["Quiet again within 1 s after pushes up to"], "under 10 mN·s")
        with tempfile.TemporaryDirectory() as folder:
            (Path(folder)/"record.json").write_text(json.dumps(record), encoding="utf-8")
            self.assertIn("corrected / not | under 10 / 60 |", summary.write(folder))

    def test_first_push_that_knocks_kibi_over(self):
        row = lambda i, a, ok: dict(label=f"push {i} toward {a}", states=dict(fall_tilt_deg="pass" if ok else "fail"))
        rows = [row(20, 0, True), row(40, 0, False), row(60, 0, True), row(20, 90, True)]
        self.assertEqual(kibi.knocked(rows), {0: 40, 90: None})
        self.assertEqual(kibi.first_fall(rows), 40)

    def test_an_aborted_run_is_neither_a_pass_nor_a_failure(self):
        """Every table that reads a whole ladder of runs has to keep the gap where one of them stopped early."""
        gates = trials.experiment()["gates"]
        fine = dict(fall_tilt_deg=1., tilt_error_deg=1., slip_mm=0., saturated_share=0., rated_torque=.5, raise_shortfall_deg=1.)
        load = lambda g, m: dict(inputs=dict(hand_load_g=g), metrics=m)
        gone, over = dict(complete=None), dict(fine, slip_mm=99.)
        self.assertIsNone(kibi.limits([load(20, fine), load(50, fine)], gates)["first"])
        self.assertEqual(kibi.limits([load(20, fine), load(50, gone), load(100, gone)], gates)["first"], dict(load_g=50, limit=kibi.UNKNOWN))
        after = kibi.limits([load(20, fine), load(50, gone), load(100, over)], gates)
        self.assertEqual((after["first"]["load_g"], after["at_g"]), (50, {}))
        self.assertEqual(kibi.limits([load(20, fine), load(50, over), load(100, gone)], gates)["first"], dict(load_g=50, limit="a foot slips"))

        push = lambda i, a, s: dict(label=f"push {i} toward {a}", states=dict(fall_tilt_deg=s))
        rows = [push(20, 0, "pass"), push(40, 0, "missing"), push(60, 0, "fail"), push(20, 90, "fail"), push(40, 90, "missing")]
        self.assertEqual(kibi.knocked(rows), {0: "missing", 90: 20})
        self.assertEqual(kibi.first_fall(rows), 20)
        self.assertEqual(kibi.first_fall(rows[:3]), "missing")
        self.assertEqual(replay.pushed(dict(first_fall_active="missing", tested=[10, 150]), "first_fall_active", unit=" mN·s"), "no evidence")

        value = lambda v, s: dict(value=v, status=s)
        self.assertEqual(summary.edge([value(0, "pass"), value(1, "pass"), value(2, "missing"), value(3, "fail")], "low"), "passes to 1, no evidence at 2")
        self.assertEqual(summary.edge([value(1, "fail"), value(2, "pass"), value(3, "pass")], "high"), "passes down to 2, fails at 1")
        self.assertEqual(summary.edge([value(0, "fail"), value(1, "pass"), value(2, "pass")], "low"), "passes at every value from 1 to 2; fails at 0")
        self.assertEqual(summary.edge([value(0, "missing"), value(1, "fail")], "low"), "no evidence of a pass")
        lost = dict(states=dict(complete="missing", fall_tilt_deg="missing"), metrics=gone)
        self.assertEqual(summary.what(lost), kibi.UNKNOWN)
        self.assertIn("no evidence", replay.why(lost))

    def test_fresh_cases_follow_from_the_frozen_file(self):
        exp = trials.experiment()
        a, b, c = (kibi.draws(exp, s)[1] for s in (1, 1, 2))
        self.assertEqual(a, b)
        self.assertNotEqual(a, c)
        self.assertEqual(len(a), exp["challenge"]["count"])
        for d in a:
            for k, v in d["case"].items():
                if k in exp["uncertainty"] and k not in ("com_shift_mm", "floor_slope_deg"):
                    lo, hi = exp["uncertainty"][k]["range"]
                    self.assertTrue(lo <= v <= hi, (k, v))


class Page(unittest.TestCase):
    """The replay may only show the trace that was scored."""

    def test_swapped_and_edited_traces_are_refused(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            rows = {}
            for name, tilt in (("a", (1., 0.)), ("b", (0., 1.))):
                rows[name] = kibi.scored(dict(build=L2, trial="stand", label=f"stand {name}", tilt=tilt, folder=str(folder/"traces"/"L2"), trace=name))
            path = lambda n: folder/rows[n]["trace"]
            replay.genuine(path("a"), rows["a"], L2)
            with self.assertRaises(ValueError):
                replay.genuine(path("b"), rows["a"], L2)
            with self.assertRaises(ValueError):
                replay.genuine(path("b"), dict(rows["a"], trace_sha256=kibi.digest(path("b"))), L2)
            with self.assertRaises(ValueError):
                replay.genuine(path("a"), rows["a"], L10)
            joints = [*replay.layout(robot()[0]), dict(name="a wrist set by hand", hold=30.)]       # a joint that no motor turns is not in the trace, and the page still has to show its angle
            _, fields, block, *_ = replay.pack_run(robot()[0], joints, path("a"))
            self.assertTrue((block[:, fields["joints"][0]+len(joints)-1] == 30*fields["joints"][1]).all())
            z = dict(np.load(path("a")))
            z["qpos"][10] = np.nan
            np.savez(folder/"bad.npz", **z)
            with self.assertRaises(ValueError):
                replay.pack_run(robot()[0], replay.layout(robot()[0]), folder/"bad.npz")

    def test_the_page_opens_with_a_design_it_contains(self):
        self.assertEqual(replay.opening(dict(recommended="L2-SC09"), ["L10-SC09", "L2-SC09"]), "L2-SC09")
        self.assertEqual(replay.opening(dict(recommended="L2-SC09"), ["L10-SC09"]), "L10-SC09")

    def test_every_limit_on_the_page_is_a_number(self):
        ours = json.loads((HERE.parents[1]/"design"/"trials.json").read_text(encoding="utf-8"))
        for exp, amps in ((trials.experiment(), 3.3), (ours, 5)):
            names = [k for k in replay.NAMES if k in exp["gates"]]
            self.assertGreater(len(names), 15)
            for k in names:
                self.assertIsInstance(replay.limit_of(k, exp), (int, float), k)
            self.assertEqual(replay.limit_of("supply_a", exp), amps)

    def test_a_fall_is_shown_as_a_failure(self):
        row = dict(trial="reach", status="missing", recovered=False, states=dict(fall_tilt_deg="fail", head_gap_mm="missing"))
        self.assertEqual(replay.verdict(row, "reach-reach-with-150-g"), "fail")
        self.assertEqual(replay.verdict(row, "required-reach"), "missing")             # a required trial still needs every number
        row["states"] = dict(fall_tilt_deg="missing", head_gap_mm="pass")
        self.assertEqual(replay.verdict(row, "reach-reach-with-150-g"), "missing")


class SingleStep(unittest.TestCase):
    """The extra outside the ranking: the ten-servo legs lift a foot, the two-servo legs cannot."""

    def test_a_foot_leaves_the_floor_and_lands_ahead(self):
        found, _ = step.attempt()
        self.assertTrue(found["stepped"], found)
        self.assertGreater(found["lowest_clearance_mm"], 3)
        self.assertLess(found["other_foot_slid_mm"], .5)

    def test_a_shuffle_is_not_a_step(self):
        found, _ = step.attempt(lift=0.)
        self.assertFalse(found["stepped"], found)

    def test_two_servo_legs_have_one_joint_for_both_thighs(self):
        self.assertEqual({j.name for j in robot()[0].driven} & {"squat", "right_hip_pitch", "left_hip_pitch"}, {"squat"})


class Published(unittest.TestCase):
    """What the repository claims must still follow from what it stores."""

    def setUp(self):
        self.path = rb.DATA/"results"/"record.json"
        if not self.path.exists():
            self.fail("results/record.json is missing")
        self.record = json.loads(self.path.read_text(encoding="utf-8"))

    def test_sources_match_the_frozen_design(self):
        self.assertEqual(kibi.unfrozen(), [])
        frozen = json.loads(kibi.FROZEN.read_text(encoding="utf-8"))["sources"]
        self.assertEqual(self.record["sources"], frozen)
        self.assertEqual(self.record["upper_sources"], json.loads(kibi.FROZEN_UPPER.read_text(encoding="utf-8"))["sources"])
        late = json.loads((rb.DATA/"results"/"challenge.json").read_text(encoding="utf-8"))
        self.assertEqual(late["frozen_sha256"], kibi.digest(kibi.FROZEN))
        self.assertEqual(late["cases"], json.loads(json.dumps(kibi.draws(trials.experiment())[1])))

    def test_published_files_are_as_they_were(self):
        self.assertEqual(benchmark.altered(), [])
        with mock.patch.object(benchmark, "REFERENCE", rb.DATA.parent/"shoulder"), mock.patch.object(Path, "read_bytes", lambda path: b"edited"):
            self.assertIn("results/record.json", benchmark.altered())

    def test_the_benchmark_tells_rounding_from_a_real_change(self):
        # On another processor "worst lively" passed and one runner-up scored 18 of 20 instead of 17. The model was the same.
        def moved(row, share):
            return dict(row, status="pass" if share > .6 else "fail", states=dict(row["states"], hello_share_reached="pass" if share > .6 else "fail"), metrics=dict(row["metrics"], hello_share_reached=share))
        plain = lambda: json.loads(json.dumps(self.record))
        new = plain()
        c = new["candidates"]["L2-STS"]
        i = next(i for i, r in enumerate(c["adverse"]) if r["label"] == "worst lively")
        was = c["adverse"][i]
        c["adverse"][i] = moved(was, .6645)
        c["robust_share"] = .9
        new["ranking"] = json.loads(json.dumps(kibi.rank(list(new["candidates"].values()), trials.experiment())))
        self.assertNotEqual(new["ranking"], self.record["ranking"])
        changed = json.dumps(new)
        with mock.patch.object(benchmark, "nudged", lambda row, folder: [moved(was, s) for s in (.43, .49, .67)]):
            out, count, close = benchmark.compare(json.loads(changed), plain(), Path("."))
        self.assertEqual((out, count), ([], 288))
        self.assertEqual(len(close), 2)
        # The same differences count when tiny changes do not cause them, or when nothing can run again.
        with mock.patch.object(benchmark, "nudged", lambda row, folder: [row, row]):
            self.assertEqual(len(benchmark.compare(json.loads(changed), plain(), Path("."))[0]), 4)
        self.assertEqual(len(benchmark.compare(json.loads(changed), plain())[0]), 4)
        self.assertEqual(benchmark.compare(plain(), plain(), Path(".")), ([], 288, []))

    def test_verdicts_follow_from_the_stored_numbers(self):
        exp = trials.experiment()
        for cid, c in self.record["candidates"].items():
            r = rb.build(**c["build"])
            self.assertEqual(len(c["required"]), len(bench.required(c["build"])))
            self.assertEqual(len(c["adverse"]), 20)
            for x in c["required"]+c["adverse"]:
                again = score.grade(x["metrics"], x["trial"], exp, bench.regulator_a(r))
                self.assertEqual(again, x["states"], (cid, x["label"]))
                self.assertEqual(score.overall(again), x["status"])
            trials_ok = all(x["status"] == "pass" for x in c["required"])
            self.assertEqual(c["feasible"] == "pass", trials_ok and c["fits"]["ok"] and c["audit"]["ok"] and kibi.settled(c["numerics"]))
            self.assertTrue(not c["fits"]["ok"] or all(b["proven_mm"] >= kibi.LEAST_GAP for b in c["fits"]["between"]))
        again = kibi.rank(list(self.record["candidates"].values()), exp)
        self.assertEqual(again["winner"], self.record["ranking"]["winner"])


if __name__ == "__main__":
    unittest.main()

"""Geometry, motion, ranking and external engines. Each named fault once passed unnoticed or could have."""
from dataclasses import replace
import copy
from importlib.util import find_spec
import json
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

import certify as ce
import checks as ck
import model as km
import motion as mv
import search as se
import study as st
from geometry import Assembly, Pose

STUDY = st.load()
MODEL = mv.predictor(STUDY)
WAVE = mv.original(STUDY, MODEL, 270)
REFERENCE = dict(edge_mm=25, overhang_mm=18, relief_mm=0)
CUT = dict(REFERENCE, relief_mm=4)


def altered(**sections):
    spec = copy.deepcopy(STUDY.spec)
    for name, change in sections.items():
        spec[name].update(change)
    return replace(STUDY, spec=spec)


def load_spec(change, **kw):
    spec = json.loads(st.INPUTS.read_text())
    change(spec)
    with TemporaryDirectory() as folder:
        path = Path(folder)/"inputs.json"
        path.write_text(json.dumps(spec))
        return st.load(path, **kw)


class Geometry(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(5)
        self.arm, self.yaw = rng.uniform(0, 180, 3000), rng.uniform(-60, 60, 3000)

    def test_zero_relief_is_the_original_box(self):
        shape = km.Shape(km.Head((96., 64., 80.), 0.), 24, 19, 70)
        box = Assembly((96, 64, 80), 24, 19, 70, 7.5, 12)
        want = np.array([box.gaps(Pose(0, a, y)) for a, y in zip(self.arm, self.yaw)])
        for i, pair in enumerate(km.BARE):
            got = km.measure(shape, pair, self.arm, self.yaw)[0]-(7.5, 12)[i]
            np.testing.assert_allclose(got, want[:, i], atol=1e-9)
        self.assertEqual(shape.head.removed_mm3, 0)

    def test_cut_matches_a_separate_solver(self):
        for relief in (0.3, 2, 3.7, 6):
            shape = km.Shape(km.Head((96., 64., 80.), relief), 24, 19, 70, forward=relief-2)
            np.testing.assert_allclose(km.measure(shape, "head-arm", self.arm, self.yaw)[0],
                                       ce.slow_axis_distance(shape, self.arm, self.yaw), atol=1e-8)

    def test_cut_never_reduces_space_and_reports_volume(self):
        last = None
        for relief in (0, 2, 4, 6):
            head = km.Head((96., 64., 80.), relief)
            gap = km.measure(km.Shape(head, 24, 19, 70), "head-arm", self.arm, self.yaw)[0]
            if last is not None:
                self.assertGreaterEqual((gap-last).min(), -1e-9)
            last = gap
            self.assertAlmostEqual(head.removed_mm3, relief*2*relief/2*64*2)

    def test_cut_in_the_wrong_frame_changes_the_answer(self):
        # A cut left behind when the head turns would sit at its unrotated position.
        shape = se.shape_of(STUDY, CUT)
        corner = np.array([[48-8, -32, -40.]])
        x, y, _ = km.to_shoulder(shape, np.array([26.]), corner)[0]-shape.center
        self.assertAlmostEqual(x, 40*np.cos(np.radians(26))+32*np.sin(np.radians(26)))
        self.assertAlmostEqual(y, 40*np.sin(np.radians(26))-32*np.cos(np.radians(26)))
        self.assertGreater(abs(x-40), 5)

    def test_reversed_axis_is_caught(self):
        shape = se.shape_of(STUDY, CUT)
        km.landmarks(shape)
        with self.assertRaisesRegex(ValueError, "reversed"):
            km.landmarks(shape, lambda s, a, y: km.lines(s, -a, y))
        with self.assertRaisesRegex(ValueError, "reversed"):
            km.landmarks(shape, lambda s, a, y: km.lines(s, a, -y))

    def test_body_frame_costs(self):
        got = km.body_frame(STUDY.size, 26, 17, 70, 7, 120, REFERENCE)
        self.assertEqual((got["height_change_mm"], got["span_change_mm"], got["shoulder_span_mm"]), (1, 2, 62))
        self.assertEqual(got["side_reach_from_centre_mm"], 31+77)

    def test_added_feature_sets_its_own_travel_rate(self):
        keep = se.keepouts(STUDY)
        long_ear = replace(keep, ear=((90, 0, 0), (90, 0, 30)))
        shape = se.shape_of(STUDY, REFERENCE)
        self.assertEqual(km.travel_rates(shape, "ear-arm", long_ear)[1], 90)
        self.assertGreater(90, km.travel_rates(shape, "head-arm")[1])


class ContinuousBounds(unittest.TestCase):
    def test_collision_hidden_between_clear_ends(self):
        shape = se.shape_of(STUDY, dict(edge_mm=22, overhang_mm=18, relief_mm=0), se.dimension_cases(STUDY)[1])
        arm, yaw = np.array([[120., 120.]]), np.array([[0., 90.]])
        best, frames, when, _ = se.scan(shape, "head-arm", arm, yaw, None, .005)
        self.assertGreater(frames[0]-7.5, 1)
        self.assertLess(best[0]-7.5, 0)
        self.assertTrue(0 < when[0] < 1)

    def test_bound_holds_for_random_motion(self):
        rng = np.random.default_rng(8)
        keep = se.keepouts(STUDY)
        for relief in (0, 4):
            shape = se.shape_of(STUDY, dict(REFERENCE, relief_mm=relief))
            arm, yaw = rng.uniform(90, 124, (12, 5)), rng.uniform(-55, 55, (12, 5))
            x = np.linspace(0, 4, 4001)
            fine = [np.array([np.interp(x, np.arange(5), r) for r in v]) for v in (arm, yaw)]
            for pair in km.PAIRS:
                run = (se.scan_cover(shape, pair, yaw, keep, .005) if pair.endswith("cover")
                       else se.scan(shape, pair, arm, yaw, keep, .005))
                dense = km.measure(shape, pair, *fine, keep)[0].min(1)
                self.assertTrue((dense >= run[0]-.005-1e-9).all(), pair)
                self.assertTrue((run[0] <= dense+.005).all(), pair)

    def test_near_threshold_is_unresolved(self):
        self.assertEqual(se.status(1.0049, STUDY), "unresolved")
        self.assertEqual(se.status(1.0051, STUDY), "pass")
        self.assertEqual(se.status(0.99999, STUDY), "fail")

    def test_missing_distance_is_not_a_pass(self):
        with self.assertRaisesRegex(ValueError, "Missing evidence"):
            se.status(float("nan"), STUDY)

    def test_error_tube_encloses_corners_and_interior(self):
        bound = ce.certificates(STUDY, CUT, WAVE, 0, 0)
        self.assertEqual(bound["status"], "pass")
        self.assertLessEqual(bound["lower_mm"], ce.gate(STUDY, WAVE, CUT, 0)+1e-9)
        few = altered(audit={"mixed_samples": 300})
        self.assertGreaterEqual(ce.mixed(few, CUT, 0, WAVE)["smallest_gap_mm"], bound["lower_mm"])
        whole = ce.certificates(STUDY, CUT, WAVE, 0, 270)
        self.assertLessEqual(whole["lower_mm"], bound["lower_mm"]+.005)
        self.assertEqual(ce.certificates(STUDY, REFERENCE, WAVE, 0, 0)["status"], "fail")


    def test_break_even_search_finds_the_first_failure(self):
        # Passing at both ends once hid the failing band between them.
        self.assertAlmostEqual(ce.first_failure(lambda x: x < 2.4 or x > 9, 1., 16., .01), 2.4, delta=.02)
        self.assertEqual(ce.first_failure(lambda x: True, 1., 4., .01), 4)
        self.assertIsNone(ce.first_failure(lambda x: False, 1., 4., .01))

    def test_arm_behind_the_limiting_corner_loses_space(self):
        base = ce.gate(STUDY, WAVE, CUT, 0)
        self.assertLess(ce.gate(STUDY, WAVE, CUT, 0, forward=2.), base-.4)
        self.assertGreater(ce.gate(STUDY, WAVE, CUT, 0, forward=-2.), base+.4)


class SlowReference(unittest.TestCase):
    """The reference must catch wrong rows without calling a valid near-threshold result wrong."""
    @classmethod
    def setUpClass(cls):
        cls.study = st.load(overrides=dict(arm_radius_mm=7.91))
        cls.wave = mv.original(cls.study, mv.predictor(cls.study), 180)
        designs = [dict(REFERENCE, relief_mm=r) for r in (0, 2, 4)]
        cls.result = se.score(cls.study, cls.wave, designs, [0, 180], workers=1)
        cls.rows = se.table(cls.result, cls.study)
        cls.light = {k: cls.result[k] for k in ("designs", "delays")}

    def check(self, rows):
        grid, sample = ce.small_grid(self.study, self.wave, self.light, rows), ce.audit(self.study, rows, self.wave)
        return grid, {w["id"] for w in grid["disagreements"]}, {w["id"] for v in sample.values() for w in v["wrong"]}

    def test_near_threshold_result_is_not_a_disagreement(self):
        # A sample just above 1 mm was once read as proof of a missed pass, which aborted the run.
        by_status = {s: [r["id"] for r in self.rows if r["status"] == s] for s in ("pass", "fail", "unresolved")}
        self.assertTrue(by_status["pass"] and by_status["fail"])
        self.assertEqual(by_status["unresolved"], ["e25-o18-r4-d0"])
        grid, *wrong = self.check(self.rows)
        self.assertEqual(wrong, [set(), set()])
        self.assertEqual(grid["unresolved"], ["e25-o18-r4-d0"])
        self.assertEqual(grid["missed_passes"], 0)

    def test_sampling_above_a_failure_does_not_refute_it(self):
        row = dict(status="fail", gap_mm=.9999)
        self.assertIsNone(ce.contradiction(self.study, row, 1.0002, .9999))
        self.assertIsNotNone(ce.contradiction(self.study, row, 1.0002, 1.0002))

    def test_wrong_rows_are_still_caught(self):
        for status, gap in (("fail", .9), ("unresolved", 1.002), ("pass", 9.)):
            with self.subTest(claimed=status):
                changed = {r["id"] for r in self.rows if r["status"] != status}
                rows = [dict(r, status=status, gap_mm=gap) if r["id"] in changed else r for r in self.rows]
                self.assertEqual(self.check(rows)[1:], (changed, changed))
        rows = [dict(self.rows[0], status="pass"), *self.rows[1:]]
        self.assertEqual(self.check(rows)[1], {self.rows[0]["id"]})

    def test_cover_limited_rows_are_measured_against_the_cover(self):
        study = st.load(overrides=dict(arm_radius_mm=4, cover_radius_mm=20))
        wave = mv.original(study, mv.predictor(study), 0)
        result = se.score(study, wave, [REFERENCE, CUT], [0], workers=1)
        rows = se.table(result, study)
        self.assertIn("head-cover", {r["pair"] for r in rows})
        for r in rows:
            got = ce.replay(study, wave, r, 0, r)
            self.assertAlmostEqual(got["witness_mm"], r["gap_mm"], places=6)
        self.assertEqual(ce.small_grid(study, wave, result, rows)["disagreements"], [])


class Motion(unittest.TestCase):
    def test_truncated_or_reduced_turn_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "clipped"):
            mv.base_yaw(WAVE, STUDY.half, 0.5)
        with self.assertRaisesRegex(ValueError, "clipped"):
            mv.base_yaw(WAVE, STUDY.half, -0.2)
        yaw = STUDY.turn*mv.base_yaw(WAVE, STUDY.half, 0)
        mv.require_full_turn(WAVE, yaw, STUDY.turn)
        for bad in (yaw*.9, np.where(WAVE.time > .6, yaw[60], yaw)):
            with self.assertRaisesRegex(ValueError, "Truncated"):
                mv.require_full_turn(WAVE, bad, STUDY.turn)

    def test_tail_is_flagged_and_keeps_the_whole_pulse(self):
        self.assertEqual(WAVE.recorded_s, 1.05)
        self.assertGreaterEqual(WAVE.time[-1], .44+.27+.02+.34-1e-9)
        self.assertFalse(mv.extrapolated(WAVE, STUDY, 270))
        self.assertTrue(mv.extrapolated(WAVE, STUDY, 270, .02))

    def test_synthetic_disturbance_is_counted_once(self):
        with self.assertRaisesRegex(ValueError, "twice"):
            mv.motion(WAVE, STUDY, 0, "synthetic", overshoot="arm")
        self.assertFalse(any(c["source"] == "synthetic" and c["overshoot"] for c in mv.motion_cases(STUDY)))

    def test_predictor_cannot_see_evaluation_angles(self):
        trace = mv.calibrate.read_trace(STUDY.paths["wave_trace"])
        fake = replace(trace, angle=trace.angle[:1]+(91.,)*(len(trace.angle)-1))
        got = mv.build("wave", fake, MODEL, STUDY, STUDY.spec["wave_pulses"], .27)
        np.testing.assert_array_equal(got.tracks["prediction"], WAVE.tracks["prediction"])
        self.assertEqual(got.arm_peaks, WAVE.arm_peaks)
        self.assertFalse(np.array_equal(got.tracks["synthetic"], WAVE.tracks["synthetic"]))

    def test_actual_peak_separation(self):
        got = mv.peaks(WAVE, STUDY, 90)
        self.assertEqual((got["prediction"]["separation_ms"], got["synthetic"]["separation_ms"]), (0, 90))

    def test_reserved_gesture_is_reproducible_and_different(self):
        a, b = (mv.holdout(STUDY, MODEL, 270) for _ in range(2))
        np.testing.assert_array_equal(a.tracks["synthetic"], b.tracks["synthetic"])
        self.assertEqual([s for _, s in a.pulses], [1, -1])
        yaw = mv.motion(a, STUDY, 0, "synthetic")[1]
        self.assertAlmostEqual(yaw.max(), 26)
        self.assertAlmostEqual(yaw.min(), -26)
        self.assertEqual(max(a.command), 120)

    def test_modules_import_on_their_own(self):
        # motion.py once worked only when another module had already set the search path.
        for name in ("motion", "search", "certify", "report"):
            subprocess.run([sys.executable, "-c", f"import {name}"], cwd=st.HERE, check=True)


class Inputs(unittest.TestCase):
    def test_wrong_units_are_rejected(self):
        for units in ({"length": "m"}, {"angle": "rad"}, {"time": "ms"}):
            with self.assertRaisesRegex(ValueError, "mm, degrees"):
                load_spec(lambda s: s["units"].update(units))
        for bad in ({"arm_radius_mm": .007}, {"head_width_mm": .096}, {"turn_deg": .45}, {"turn_deg": 90},
                    {"arm_radius_mm": float("nan")}, {"wrist_mm": 3.}):
            with self.assertRaises(ValueError):
                st.load(overrides=bad)

    def test_goalposts_and_reference_are_fixed(self):
        with self.assertRaisesRegex(ValueError, "trial gap"):
            load_spec(lambda s: s["limits"].update(minimum_gap_mm=.5))
        with self.assertRaisesRegex(ValueError, "reference"):
            load_spec(lambda s: s["grid"].update(edge_mm=[26]))
        with self.assertRaisesRegex(ValueError, "chamfer"):
            load_spec(lambda s: s["relief"].update(frame="body"))
        with self.assertRaisesRegex(ValueError, "covers"):
            st.load(overrides={"head_width_mm": 62.})

    def test_override_is_recorded_and_used(self):
        got = st.load(overrides={"arm_radius_mm": 7.5})
        self.assertEqual(got.radius, 7.5)
        self.assertEqual(st.resolved(got)["overrides"], {"arm_radius_mm": 7.5})

    def test_full_grid_has_2800_candidates(self):
        g = st.grid(STUDY.spec, "full")
        self.assertEqual((len(se.designs(g)), len(g["delay_ms"])), (100, 28))


class Ranking(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.designs = [dict(REFERENCE, relief_mm=r) for r in (0, 2, 4)]
        cls.result = se.score(STUDY, WAVE, cls.designs, [0, 200], workers=1)
        cls.rows = se.table(cls.result, STUDY)

    def test_worker_count_and_order_do_not_change_results(self):
        again = se.score(STUDY, WAVE, self.designs[::-1], [0, 200], workers=2)
        rows = se.table(again, STUDY)
        self.assertEqual(sorted(json.dumps(r, sort_keys=True) for r in rows),
                         sorted(json.dumps(r, sort_keys=True) for r in self.rows))
        self.assertEqual(se.roles(rows, STUDY), se.roles(self.rows, STUDY))

    def test_tail_use_is_counted_even_when_it_is_not_the_worst_case(self):
        late = se.table(se.score(STUDY, WAVE, [CUT], [0, 270], workers=1), STUDY)
        self.assertEqual([r["any_case_uses_tail"] for r in late], [False, True])

    def test_roles_follow_the_written_rule(self):
        got = se.roles(self.rows, STUDY)
        self.assertEqual(got["recommendation"], "e25-o18-r4-d0")
        self.assertEqual(got["near_failure"], "e25-o18-r2-d0")
        self.assertEqual(got["timing_alone"], "e25-o18-r0-d200")

    def test_empty_feasible_set_names_a_failure_only(self):
        bad = [dict(r, status="fail") for r in self.rows]
        got = se.roles(bad, STUDY)
        self.assertTrue(all(got[k] is None for k in ("recommendation", "fastest", "least_modified", "largest_margin")))
        self.assertIsNotNone(got["near_failure"])
        self.assertEqual(se.pareto([]), [])

    def test_new_limiting_pair_is_reported(self):
        i = self.designs.index(CUT)
        self.assertEqual(se.scenario(self.result, STUDY, i, 0)["pair"], "head-arm")
        self.assertEqual(se.scenario(self.result, STUDY, i, 0, "cable")["pair"], "cable-cover")
        low = altered(keepouts={"ear": dict(STUDY.spec["keepouts"]["ear"], axis_from_mm=0, radius_mm=9)})
        other = se.score(low, WAVE, [CUT], [0], workers=1)
        self.assertEqual(se.scenario(other, low, 0, 0, "ear")["pair"], "ear-arm")

    def test_dominated_candidates_leave_the_tradeoff(self):
        good = [r for r in self.rows if r["status"] == "pass"]
        worse = dict(good[0], id="worse", delay_ms=good[0]["delay_ms"]+10, lower_mm=good[0]["lower_mm"]-.1)
        self.assertNotIn("worse", se.pareto(good+[worse]))
        self.assertIn(good[0]["id"], se.pareto(good+[worse]))


@unittest.skipUnless(find_spec("mujoco"), "MuJoCo is optional")
class MuJoCo(unittest.TestCase):
    def test_all_pairs_and_the_moving_cable(self):
        # The cable once stayed at the origin, and a tighter solver setting returned false zeros.
        rng = np.random.default_rng(3)
        poses = np.stack([rng.uniform(60, 125, 60), rng.uniform(-28, 28, 60)], 1)
        for relief in (0, 4):
            shape = replace(se.shape_of(STUDY, dict(REFERENCE, relief_mm=relief)), forward=relief-2.)
            got = ck.mujoco(shape, se.radii(STUDY), poses, se.keepouts(STUDY))
            self.assertLess(got["max_difference_mm"], 1e-5)

    def test_faults_are_detected(self):
        shape, size = se.shape_of(STUDY, CUT), se.radii(STUDY)
        good = ck.mjcf(shape, size)
        poses = [(118, 26), (118, 12)]
        for bad in (good.replace('axis="0 -1 0"', 'axis="0 1 0"'), ck.mjcf(se.shape_of(STUDY, REFERENCE), size)):
            with self.assertRaises(ck.Disagreement):
                ck.mujoco(shape, size, poses, xml=bad)
        # The head is symmetric, so its own distances cannot reveal a reversed turn. The ear can.
        reverse = lambda xml: xml.replace('axis="0 0 1"', 'axis="0 0 -1"')
        ck.mujoco(shape, size, poses, xml=reverse(good))
        keep = se.keepouts(STUDY)
        with self.assertRaises(ck.Disagreement):
            ck.mujoco(shape, size, poses, keep, xml=reverse(ck.mjcf(shape, size, keep)))


@unittest.skipUnless(find_spec("cadquery"), "CadQuery is optional")
class CadQuery(unittest.TestCase):
    def test_step_reimport_and_cut_surfaces(self):
        with TemporaryDirectory() as folder:
            for design in (REFERENCE, CUT):
                shape = replace(se.shape_of(STUDY, design), forward=3.)
                size = se.radii(STUDY, se.dimension_cases(STUDY)[1])
                got = ck.step(shape, size, 122.6, 26, Path(folder)/"pose.step", se.keepouts(STUDY))
                self.assertLess(got["max_difference_mm"], 1e-6)
                self.assertEqual(got["surfaces"]["faces"], 2 if design["relief_mm"] else 0)

    def test_cut_made_after_the_turn_is_detected(self):
        def wrong(shape, yaw):
            box = ck.cad_head(replace(shape, head=replace(shape.head, relief=0.)), yaw)
            still = ck.cad_head(replace(shape, head=replace(shape.head, relief=0.)), 0)
            wedges = still.cut(ck.cad_head(shape, 0))
            return box.cut(*wedges.Solids())
        shape, size = se.shape_of(STUDY, CUT), se.radii(STUDY)
        with TemporaryDirectory() as folder, self.assertRaises(ck.Disagreement):
            ck.step(shape, size, 120, 26, Path(folder)/"pose.step", build=wrong)


if __name__ == "__main__":
    unittest.main()

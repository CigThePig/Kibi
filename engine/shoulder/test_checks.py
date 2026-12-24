"""Motion, clearance, scoring and record handling. Each injected fault must be caught for the stated reason."""
import copy
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

import compare
import design as dm
import drive
import explore
import gaps as g
import judge
import legacy
import moves as mv
import scan as sc
import verify
import view

EXP = mv.experiment()
CASE = {n: dm.candidate(n) for n in ("A2", "B2")}
# Bodies without CAD: close enough for tests that only look at how a check reacts.
BODY = dict(carrier=dict(mass_g=10., centre_mm=[0., 0., -5.], inertia_kgm2=(np.eye(3)*1e-6).tolist()),
            arm=dict(mass_g=7., centre_mm=[0., 0., -35.], inertia_kgm2=(np.eye(3)*1.2e-5).tolist()),
            head=dict(inertia_kgm2=(np.eye(3)*1e-4).tolist()))


class Joints(unittest.TestCase):
    def test_landmarks_hold(self):
        dm.landmarks()

    def test_miter_pitch_velocities_match_for_both_rotation_directions(self):
        # Evaluate the velocity at the pitch point independently of the
        # transmission formula. Reversing the side coefficient fails this.
        for sign in (-1, 1):
            key, spec, _ = dm.candidate("A2", {"A.gear_side": sign})
            d = dm.build(key, spec)
            b = drive.Batch()
            q = np.zeros((2, 2))
            b.add(key, spec, BODY, "arm", q, q)
            point = np.array([-5., sign*5., 0.])
            for matrix in (d.transmission, b.rows[0]["T"]):
                for front, side in ((0, 1), (.75, -.5), (1, 0)):
                    shaft = (matrix @ [front, side])[1]
                    np.testing.assert_allclose(np.cross([shaft-front, 0., 0.], point),
                                               np.cross([0., -side, 0.], point), atol=1e-10)

    def test_swapped_joint_is_caught(self):
        swap = lambda q, p: dm.frames(np.asarray(q)[:, [0, 2, 1, 4, 3]], p)
        with self.assertRaisesRegex(ValueError, "reversed, swapped or mislabelled"):
            dm.landmarks(swap)

    def test_each_reversed_joint_is_caught(self):
        for i in range(5):
            sign = np.ones(5)
            sign[i] = -1
            with self.subTest(dm.CHANNELS[i]), self.assertRaisesRegex(ValueError, "Joint landmark mismatch"):
                dm.landmarks(lambda q, p: dm.frames(q*sign, p))

    def test_left_is_the_mirror_of_right(self):
        d = dm.build("A", CASE["A2"][1])
        q = np.array([[0, 33, 77, 33, 77]], float)
        np.testing.assert_allclose(dm.tip(q, d, "right")*[-1, 1, 1], dm.tip(q, d, "left"), atol=1e-12)


class Exclusions(unittest.TestCase):
    def test_every_uncompared_pair_is_declared(self):
        for key, spec, _ in CASE.values():
            d = dm.build(key, spec)
            seen = {(i, j) for i, j, _ in d.pairs}
            for j, b in enumerate(d.parts):
                for i, a in enumerate(d.parts[:j]):
                    if a.link == b.link or (i, j) in seen:
                        continue
                    neck = {a.link, b.link} == {"head", "torso"} and "neck" in (a.group, b.group)
                    bearing = "torso" in (a.link, b.link) and {"gear", "front tube"} & {a.group, b.group}
                    self.assertTrue(neck or bearing, (a.name, b.name))

    def test_carrier_pairs_left_out_of_the_scan_are_in_the_sweep(self):
        for key, spec, _ in CASE.values():
            d = dm.build(key, spec)
            left = {(i, j) for i, j, k in d.pairs if k == "moving"}-set(sc.moving(d))
            for i, j in left:
                links = {d.parts[i].link, d.parts[j].link}
                self.assertTrue("torso" in links and any(l.endswith("carrier") for l in links))
            self.assertGreater(sc.sweeps(d, step=5.)["support"]["lower"], 1.)


class BetweenSamples(unittest.TestCase):
    def test_collision_between_two_clear_samples(self):
        """The head turns past the raised arm between two saved instants. Both saved poses are clear."""
        d = dm.build("A", dm.load({"head.chamfer_depth": 0, "head.chamfer_width": 0}))
        q = np.array([[0, 0, 125, 0, 10], [45, 0, 125, 0, 10]], float)
        a, b = d.parts[d.index("head shell")], d.parts[d.index("right arm shell")]
        f = dm.frames(q, d.pivot)
        self.assertGreater(g.measure(a.shape, b.shape, *f[a.link], *f[b.link]).min(), 0)
        found = sc.scan(d, q, np.zeros((1, 5)), classes=("head",))["head"]
        self.assertLess(found["gap"], -1)
        self.assertEqual(found["names"], ("head shell", "right arm shell"))
        self.assertTrue(0 < found["time"] < 1)
        self.assertEqual(judge.gap_verdict(found["gap"], found["lower"], 1.), "fail")

    def test_bound_is_never_above_a_dense_search(self):
        key, spec, how = CASE["B2"]
        path = mv.known(EXP, how)["point_and_present"].path[400:1300:4]
        d = dm.build(key, spec)
        found = sc.scan(d, path, sc.bend_of(path), classes=("head",))["head"]
        t = np.linspace(0, len(path)-1, 4001)
        q = np.stack([np.interp(t, np.arange(len(path)), path[:, i]) for i in range(5)], 1)
        near = view.nearest(d, q)["head"]["gap"].min()
        self.assertLessEqual(found["lower"], near+1e-9)
        self.assertLess(found["lower"], found["gap"]+1e-12)

    def test_overhang_error_moves_the_head_and_not_the_torso(self):
        """Regression. The first version also pushed the pivot into the torso that holds its bearing."""
        key, spec, how = CASE["B2"]
        m = mv.known(EXP, how)["greeting"]
        path, err = m.path[1200:1400:8], judge.errors(EXP)
        a = judge.smallest(key, spec, path, sc.bend_of(path), err, classes=("torso",))["torso"]["gap"]
        err["dims"] = {**err["dims"], "overhang": 3}
        self.assertEqual(a, judge.smallest(key, spec, path, sc.bend_of(path), err, classes=("torso",))["torso"]["gap"])


class Drives(unittest.TestCase):
    def setUp(self):
        self.key, self.spec, how = CASE["B2"]
        self.move = mv.known(EXP, how)["greeting"]

    def judged(self, spec, case="nominal"):
        run = judge.simulate(self.key, spec, BODY, {"greeting": self.move}, (case,))["greeting", 1, case]
        found = judge.measure(self.key, spec, self.move, run, EXP)
        return found, judge.grade(found, EXP["gates"])

    def test_undersized_drive_fails_the_gesture(self):
        spec = copy.deepcopy(self.spec)
        self.assertEqual(self.judged(spec)[1]["peak_shortfall_deg"], "pass")
        spec["actuators"]["STS3032"]["stall"] = 14.      # below the 15 mN.m needed to hold the arm out
        spec["actuators"]["STS3032"]["coulomb"] = 2.
        found, state = self.judged(spec)
        self.assertEqual(found["peak_shortfall_deg"]["joint"], "right_side")
        self.assertEqual((state["peak_shortfall_deg"], state["peak_error_deg"]), ("fail", "fail"))
        self.assertGreater(found["peak_shortfall_deg"]["value"], 20)

    def test_overloaded_rating_is_reported(self):
        spec = copy.deepcopy(self.spec)
        spec["actuators"]["STS3032"]["rated"] = 5.
        self.assertEqual(self.judged(spec)[1]["rated_torque"], "fail")

    def test_state_is_set_once(self):
        """Targets never overwrite positions, so with commands frozen the arm stays where it started."""
        b = drive.Batch()
        path = np.tile([0., 90.], (400, 1))
        path[0] = 0
        b.add(self.key, self.spec, BODY, "arm", path, 0*path, 20.)
        q = np.degrees(b.run()["q"][:, 0, 1])
        self.assertLess(abs(q[1]), 1)
        self.assertLess(abs(np.diff(q)).max(), 1.)        # 666 deg/s at most
        self.assertGreater(q[-1], 60)

    def test_carried_servo_is_not_counted_in_the_arm(self):
        import solids as sd
        rows = sd.side_b(self.spec)
        servo = [r for r in rows if "servo" in r.name and r.kind == "supplier"]
        self.assertEqual([(r.link, r.mass) for r in servo], [("carrier", self.spec["actuators"]["STS3032"]["mass"])])

    def test_hub_slack_reaches_the_side_joint_only(self):
        """Regression. A's gears had their slack and B's hub had no way to have any."""
        spec = copy.deepcopy(self.spec)
        play = lambda axis: drive.train("B", spec, axis)["play"]
        before = play("side"), play("front")
        spec["B"]["hub_lash_deg"] = 1.
        self.assertAlmostEqual(play("side")-before[0], math.radians(1))
        self.assertEqual(play("front"), before[1])

    def test_static_hold_and_mujoco_agree(self):
        for key, spec, how in CASE.values():
            self.assertLess(verify.static_hold(key, spec, BODY)["relative"], 1e-3)
            v = verify.second_method(key, spec, BODY, mv.known(EXP, how)["reach"], 20., dict(lash=1.))
            self.assertLess(max(v["front_deg"], v["side_deg"]), .25)


class Engines(unittest.TestCase):
    def test_three_distance_methods_agree(self):
        for name, (key, spec, _) in CASE.items():
            v = verify.engine_agreement(dm.build(key, spec), count=12, cad=6)
            self.assertLess(max(v["largest_mm"], v["largest_cad_mm"]), .01, name)
            self.assertEqual(v["overlap_disagreements"], 0)
            self.assertGreater(v["compared"], 200)

    def test_silent_mujoco_answers_are_not_contacts(self):
        """Regression. For some mesh pairs its routine returns exactly zero although they are far apart."""
        key, spec, _ = CASE["A2"]
        d = dm.build(key, spec)
        q = np.array([[-18.56226871924426, 74.31424733758551, 22.364943900311854, 80.54177999862792, 108.19933632221739]])
        pair = (d.index("head shell"), d.index("right arm bridge"))
        self.assertTrue(np.isnan(verify.mujoco_gaps(d, q, [pair], reach=300)[0, 0]))
        self.assertAlmostEqual(verify.cad_gap(d, q[0], pair), sc.witness(d, q, pair)[0], places=6)

    def test_pr1_is_reproduced(self):
        for design, block in legacy.reproduce().items():
            for gesture, v in block.items():
                self.assertAlmostEqual(v["pr1_code_sampled_mm"], v["saved_mm"], delta=.006, msg=(design, gesture))
                self.assertLess(v["difference_mm"], 1e-9)


class Verdicts(unittest.TestCase):
    def test_missing_evidence_never_passes(self):
        self.assertEqual(judge.verdict(None, 8, .05), "missing")
        self.assertEqual(judge.verdict(1., None, .05), "missing")
        self.assertEqual(judge.verdict(math.nan, 8, .05), "missing")
        self.assertEqual(judge.gap_verdict(None, None, 1.), "missing")
        self.assertEqual(judge.gap_verdict(3., math.nan, 1.), "missing")
        self.assertEqual(judge.gap_verdict(3., 4., 1.), "missing")      # a bound above its own sample is broken
        self.assertEqual(judge.worst_of([]), "missing")
        self.assertEqual(judge.worst_of(["pass", "missing", "fail"]), "missing")

    def test_near_the_limit_is_unresolved(self):
        self.assertEqual([judge.verdict(v, 2.5, .05) for v in (2.44, 2.46, 2.54, 2.56)], ["pass", "unresolved", "unresolved", "fail"])
        self.assertEqual(judge.gap_verdict(1.003, .998, 1.), "unresolved")
        self.assertEqual(judge.gap_verdict(.999, .994, 1.), "fail")

    def test_a_run_without_stress_cases_cannot_pass(self):
        key, spec, how = CASE["A2"]
        m = {"wave": mv.known(EXP, how)["wave"]}
        r = judge.evaluate(key, spec, EXP, m, BODY, cases=("nominal",), stressed=False)
        self.assertEqual(r["status"], "missing")
        self.assertIsNone(r["rows"][0]["gaps"]["stressed"])

    def test_never_settling_is_a_failure_and_survives_the_record(self):
        self.assertEqual(judge.verdict(math.inf, .4, .002), "fail")
        self.assertEqual(json.loads(json.dumps(judge.plain(dict(a=math.inf, b=np.float64("nan"))))), dict(a="never", b="missing"))

    def test_ranking(self):
        bands = EXP["scoring"]["tie_bands"]
        base = dict(feasible=True, head_gap_mm=1.8, hand_error_mm=1.7, service_operations=9, lifted_mass_g=11, cost_cad=290)
        rank = lambda **c: compare.rank(dict(A={**base}, B={**base, **c}), EXP["scoring"]["order"], bands)
        self.assertEqual((rank(head_gap_mm=1.3)["winner"], rank(head_gap_mm=1.3)["decided_by"]), ("A", "head_gap_mm"))
        close = rank(head_gap_mm=1.62, hand_error_mm=.8, lifted_mass_g=31)
        self.assertEqual((close["winner"], close["decided_by"]), ("B", "hand_error_mm"))
        self.assertEqual(rank(feasible=False, head_gap_mm=9)["winner"], "A")
        self.assertEqual(rank()["tied"], ["A", "B"])
        self.assertIsNone(compare.rank(dict(A={**base, "feasible": False}), EXP["scoring"]["order"], bands)["winner"])

    def test_the_order_is_rechecked_where_it_is_weak(self):
        base = dict(feasible=True, service_operations=9, cost_cad=290)
        r = dict(designs=dict(A2={**base, "head_gap_mm": 1.8, "hand_error_mm": 1.7, "lifted_mass_g": 11}, B2={**base, "head_gap_mm": 1.62, "hand_error_mm": .78, "lifted_mass_g": 31}),
                 studies={"hand error": {n: dict(mm=dict(nominal=a, close=b)) for n, a, b in (("A2", 1.7, .99), ("B2", .78, .6))},
                          "extra drift": {n: dict(rows=[dict(fore_aft_mm=1.3, head_gap_mm=v)]) for n, v in (("A2", 1.72), ("B2", 1.546))},
                          "hub": dict(B2=dict(rows=[dict(hub_lash_deg=1., status="pass", hand_error_mm=.95, head_gap_mm=1.8)]))})
        found = compare.decision(r, EXP)
        self.assertEqual(found["by_drive_case"], dict(nominal="B2", close="A2"))
        self.assertEqual(found["by_extra_drift"], dict(A2={"1.3 mm": "B2"}, B2={"1.3 mm": "A2"}))
        self.assertEqual(found["by_hub_slack"], {"1 deg": "B2"})

    def test_a_trial_that_breaks_a_gate_cannot_win(self):
        """The hub study once named B2 the winner at slacks where B2 itself failed to settle."""
        base = dict(service_operations=9, cost_cad=290, hand_error_mm=.8, lifted_mass_g=11, head_gap_mm=1.7)
        hub = [dict(hub_lash_deg=v, status=s, hand_error_mm=.9, head_gap_mm=1.8) for v, s in ((1., "pass"), (1.5, "fail"), (2., "unresolved"))]
        drift = {"A2": dict(rows=[dict(fore_aft_mm=3., head_gap_mm=1.4)]), "B2": dict(rows=[dict(fore_aft_mm=3., head_gap_mm=.99)])}
        error = {n: dict(mm=dict(nominal=.8)) for n in ("A2", "B2")}
        for other, want in ((False, None), (True, "A2")):
            with self.subTest(a2_feasible=other):
                r = dict(designs=dict(A2={**base, "feasible": other}, B2={**base, "feasible": True}), studies={"hand error": error, "extra drift": drift, "hub": dict(B2=dict(rows=hub))})
                found = compare.decision(r, EXP)
                self.assertEqual((found["by_hub_slack"]["1.5 deg"], found["by_hub_slack"]["2 deg"], found["by_extra_drift"]["B2"]["3 mm"]), (want,)*3)
                if not other:
                    self.assertEqual(found["by_hub_slack"]["1 deg"], "B2")

    def test_disagreeing_second_opinion_stops_the_run(self):
        good = dict(engines={"A2": dict(largest_mm=1e-6, random=dict(overlap_disagreements=0))},
                    dynamics={"A2": dict(static=dict(relative=1e-6), step_halving_deg=dict(nominal=.01), second_method=[dict(front_deg=0., side_deg=0.)])},
                    step={"A2": dict(largest_shift_mm=0., width_across_ears_mm=109., arm_tip_z_mm=-77., expected=dict(width_across_ears_mm=109., arm_tip_z_mm=-77.))})
        compare.check_opinions(good, EXP["numerics"])
        for path, value, reason in ((("engines", "A2", "largest_mm"), math.nan, "distance engines"), (("dynamics", "A2", "static", "relative"), .01, "static hold"),
                                    (("step", "A2", "arm_tip_z_mm"), -76., "STEP file"), (("dynamics", "A2", "step_halving_deg", "nominal"), 1., "time step")):
            bad = copy.deepcopy(good)
            node = bad
            for k in path[:-1]:
                node = node[k]
            node[path[-1]] = value
            with self.subTest(reason), self.assertRaisesRegex(RuntimeError, reason):
                compare.check_opinions(bad, EXP["numerics"])


    def test_missing_settling_time_is_not_a_pass(self):
        found = {name: {"value": 0.} for name in judge.BANDS}
        found["rated_torque"] = dict(value=1., limit=147.)
        found["settle_s"]["value"] = None
        self.assertEqual(judge.grade(found, EXP["gates"])["settle_s"], "missing")

    def test_wave_settling_after_final_stroke_and_late_relapse(self):
        for name in ("A2", "B2"):
            for wave in ("wave", "double_wave"):
                m = mv.known(EXP, CASE[name][2])[wave]
                path = m.path[:, 2]
                def settle(q):
                    return judge.response(m, "right_side", q, path)["settle_s"]
                self.assertEqual(settle(path), 0.)
                last = np.flatnonzero(abs(path-path[-1]) > 1e-8)[-1]+1
                q = path.copy()
                q[last:last+20] += 2.
                q[last+89] -= 2.
                self.assertAlmostEqual(settle(q), .09)
                q[-1] += 2.
                self.assertEqual(settle(q), math.inf)
                short = copy.copy(m)
                short.time = m.time[:last+101]
                self.assertIsNone(judge.response(short, "right_side", q[:last+101], path[:last+101])["settle_s"])

    def test_partial_full_run_never_recommends_a_design(self):
        mock_record = dict(mode="full", changed={"hand_load_g": 20}, designs={},
                           skipped=["STEP"], ranking={"winner": "B2"}, reserved=None)
        self.assertIn("No recommendation", compare.answer(mock_record))
        with self.assertRaisesRegex(RuntimeError, "Missing engines"):
            compare.check_opinions({}, EXP["numerics"], required=compare.SHORTLIST)


class Inputs(unittest.TestCase):
    def test_changed_arm_length_reaches_every_output(self):
        import drawing
        import solids as sd
        for name in CASE:
            key, spec, _ = dm.candidate(name, dm.public_change("arm_length_mm", 76))
            d = dm.build(key, spec)
            self.assertAlmostEqual(d.parts[d.index("right arm shell")].shape.v[:, 2].min(), -76)
            self.assertAlmostEqual(-dm.tip(np.zeros((1, 5)), d)[0, 2], 76)
            rows = sd.arm_parts(spec, spec[key]["shell_from"])
            self.assertAlmostEqual(min(r.shape.BoundingBox().zmin for r in rows), -83, delta=.02)      # the CAD box of a sphere is 0.01 mm small
            old, new = (verify.static_hold(key, s, BODY)["hand_calculation_mnm"] for s in (CASE[name][1], spec))
            self.assertAlmostEqual(new-old, 9.80665e-3*20*6, places=1)
            self.assertIn("76 arm", drawing.views(spec))

    def test_inputs_are_bounded_and_named(self):
        for bad in (("hand_load_g", 500), ("arm_length_mm", "nan"), ("shoulder", 3)):
            with self.assertRaises(ValueError):
                dm.public_change(*bad)
        with self.assertRaisesRegex(ValueError, "Unknown parameter"):
            dm.load({"gears.DM05.lash": 1})

    def test_hand_load_changes_only_loaded_cases(self):
        moves = mv.known(EXP)
        trial = compare.with_inputs(EXP, {"hand_load_g": 35.})
        out = mv.known(trial)
        self.assertEqual(trial["reserved_gesture"]["loads_g"], [[35., 35.]])
        self.assertEqual(EXP["reserved_gesture"]["loads_g"], [[20, 20]])
        self.assertEqual(out["wave"].loads, [(0., 0.), (35., 0.)])
        self.assertEqual(out["point_and_present"].loads[1], (35., 35.))
        self.assertEqual(moves["wave"].loads[1], (20, 0))

    def test_full_trial_reaches_verification_even_with_explicit_default_load(self):
        # Exercise the real CLI control flow without redoing 10 minutes of CAD.
        # Stop at the first STEP request. The previous shortcut would write a
        # verdict and build the viewer without ever calling this job.
        from unittest.mock import patch, MagicMock
        class StepRequested(Exception):
            pass

        def submit(fn, job):
            if job[0] == "step_job":
                self.assertEqual(job[1], "A2")
                self.assertEqual(job[-1], {"arm.length": 76.})
                raise StepRequested
            self.assertEqual(job[0], "fit_job")
            future = MagicMock()
            future.result.return_value = (dict(status="pass", problems=[], parts=[], operations=1,
                cost_cad=dict(per_shoulder=1., shared=1.), packaging={"strict": {"excess_mm": 0.}}), 0.)
            return future

        mock_result = dict(rows=[], status="pass", sweep_status={}, head_gap_mm=2., hand_error_mm=1.,
                           lifted_mass_g=1., arm_mass_g=1., carrier_mass_g=0., sweeps={})
        with (TemporaryDirectory() as td, patch.object(judge, "pool") as pool,
              patch.object(compare, "score", return_value=(mock_result, {}, {})),
              patch.object(compare.parts, "write"), patch.object(compare, "viewer") as viewer,
              patch.object(compare.legacy, "reproduce", return_value={"a":{"b":{
                  "difference_mm":0, "pr1_code_sampled_mm":1, "saved_mm":1}}})):
            pool.return_value.__enter__.return_value.submit.side_effect = submit
            with self.assertRaises(StepRequested):
                compare.main(["full", td, "--set", "hand_load_g=20", "--set", "arm_length_mm=76"])
            viewer.assert_not_called()
            self.assertFalse((Path(td)/"record.json").exists())

    def test_sensitivity_and_second_methods_use_trial_parameters(self):
        from unittest.mock import patch
        overrides = {"arm.length": 76.}
        exp = compare.with_inputs(EXP, {"hand_load_g": 35.})
        grid = explore.geometry_jobs(exp, mv.known(exp), overrides=overrides)
        self.assertTrue(all(row[1]["arm.length"] == 76. for row in grid))
        with (patch.object(drive, "bodies", return_value=BODY), patch.object(verify, "static_hold") as hold,
              patch.object(verify, "step_halving") as step, patch.object(verify, "second_method") as second):
            compare.dynamics_job("B2", overrides, 35.)
            self.assertEqual(hold.call_args.args[1]["arm"]["length"], 76.)
            self.assertEqual(hold.call_args.args[3], 35.)
            self.assertEqual(step.call_args.args[-1], (35., 0))
            self.assertEqual([c.args[4] for c in second.call_args_list], [35., 35.])

    def test_supply_reaches_every_drive_case(self):
        """Regression. A lower supply once changed the nominal case and left the worst cases at 5 and 6 V."""
        volts = lambda: {n: c.get("supply", drive.NOMINAL["supply"]) for n, c in judge.CASES.items()}
        before = volts()
        compare.set_supply(4.8)
        try:
            after = volts()
        finally:
            compare.set_supply(6.)
        for n in before:
            self.assertAlmostEqual(before[n]-after[n], 1.2, msg=n)
        self.assertEqual({n: round(v, 9) for n, v in volts().items()}, before)

    def test_eased_and_slower_waves_keep_their_size(self):
        a, b = mv.known(EXP)["double_wave"], mv.known(EXP, dict(eased=True, slower=1.1))["double_wave"]
        self.assertAlmostEqual(a.path[:, 2].max(), b.path[:, 2].max(), places=2)
        self.assertAlmostEqual(len(b.time)/len(a.time), 1.1, places=2)
        self.assertLess(abs(b.rate).max(), .75*abs(a.rate).max())


class Reserve(unittest.TestCase):
    def test_reserved_gesture_needs_a_frozen_shortlist(self):
        with self.assertRaises(PermissionError):
            mv.reserved(EXP, None)
        self.assertNotIn(EXP["reserved_gesture"]["name"], mv.known(EXP))

    def test_frozen_file_cannot_be_edited_or_replaced(self):
        with TemporaryDirectory() as t:
            p = Path(t)/"frozen.json"
            compare.freeze(p)
            self.assertEqual(compare.frozen(p)[1], [])
            with self.assertRaises(SystemExit):
                compare.freeze(p)
            f = json.loads(p.read_text())
            f["predictions"]["both_pass"] = False
            p.write_text(json.dumps(f))
            with self.assertRaisesRegex(ValueError, "edited"):
                compare.frozen(p)


class Published(unittest.TestCase):
    """The committed result must belong to the committed sources."""

    def test_loaded_wave_result_matches_the_final_hold(self):
        # Re-run the motor model and read the actual angle samples, independently
        # of the landmarks and of the code that calculated the published score.
        record = json.loads((dm.DATA/"results"/"record.json").read_text(encoding="utf-8"))
        for name, (key, spec, how) in CASE.items():
            with self.subTest(name=name):
                wave = mv.known(EXP, how)["wave"]
                row = next(r for r in record["designs"][name]["rows"]
                           if r["gesture"] == "wave" and r["load_g"] == [20, 0])
                gate = row["worst"]["settle_s"]
                case = gate["case"]
                run = judge.simulate(key, spec, drive.bodies(key, spec), {"wave": wave}, (case,))
                q = run["wave", wave.loads.index((20, 0)), case]["q"]
                # The final 400 ms must be a hold. A late excursion on any joint
                # invalidates an earlier crossing into the acceptance band.
                hold = wave.time >= wave.time[-1] - .4 - 1e-10
                np.testing.assert_allclose(wave.path[hold], np.broadcast_to(wave.path[-1], q[hold].shape), atol=1e-7)
                error = np.abs(q[hold] - wave.path[-1])
                if np.any(error[-1] > 1.5):
                    self.assertEqual((gate["value"], gate["status"]), ("never", "fail"))
                    self.assertFalse(record["designs"][name]["feasible"])
                else:
                    self.assertIsInstance(gate["value"], (int, float))
                    outside = np.flatnonzero(error.max(axis=1) > 1.5)
                    if len(outside):
                        # A2 stretches the original wave and its hold together.
                        start = wave.time[-1] - .4 * how.get("slower", 1.)
                        expected = wave.time[hold][outside[-1]+1] - start
                        self.assertAlmostEqual(gate["value"], expected, delta=.001)
                    self.assertEqual(gate["status"], judge.verdict(gate["value"],
                        EXP["gates"]["settle_s"]["value"], judge.BANDS["settle_s"]))

    def test_record_and_freeze_match_the_sources(self):
        record = json.loads((dm.DATA/"results"/"record.json").read_text(encoding="utf-8"))
        # Inputs must be the ones that were scored. Code goes on being used, so a change there only has to be on record.
        now = compare.source_hashes()
        self.assertEqual({n: h for n, h in record["files"].items() if n.endswith(".json")}, {n: h for n, h in now.items() if n.endswith(".json")})
        self.assertEqual(set(record["files"]), set(now))
        self.assertEqual(record["experiment"], dm.digest(EXP))
        self.assertEqual((record["mode"], record["changed"], record["skipped"]), ("full", {}, []))
        f, changed = compare.frozen()
        self.assertTrue(changed)
        self.assertTrue(record["reserved"]["label"].startswith("exploratory"))
        first = json.loads(compare.FIRST.read_text(encoding="utf-8"))
        self.assertEqual({first["frozen"], record["reserved"]["frozen"]}, {f["digest"]})
        self.assertEqual(f["digest"], "b6f98d54c2d8030f7ed0fdda174ee49bd549791772546dd3e1d672ad9a5c8325")
        self.assertEqual(dm.digest(compare.FIRST), "78958c6c6ba49457e1d7a5f2158ee04d182c5954d69f6ccd9184659d138bf549")
        compare.check_opinions(record["second_opinions"], EXP["numerics"], required=compare.SHORTLIST)
        for name in compare.SHORTLIST:
            d = record["designs"][name]
            self.assertEqual(d["fit"]["interfaces"], record["second_opinions"]["step"][name]["interfaces"])
            self.assertFalse(d["fit"]["interfaces"]["problems"])
            for row in d["rows"]:
                self.assertIsNotNone(row["worst"]["settle_s"]["value"])
                self.assertIsNotNone(row["metrics"]["settle_s"]["value"])
        body = {k: v for k, v in record.items() if k not in ("result_digest", "commit", "versions", "runtime_s")}
        self.assertEqual(dm.digest(body), record["result_digest"])


class Display(unittest.TestCase):
    def test_stored_samples_survive_packing(self):
        import base64
        import gzip
        rng = np.random.default_rng(3)
        b = rng.integers(-32000, 32000, (50, 31)).astype(np.int16)
        d = np.frombuffer(gzip.decompress(base64.b64decode(view.pack(view.columns(b)))), np.int16).reshape(31, 50)
        self.assertTrue((np.cumsum(d, axis=1, dtype=np.int16).T == b).all())

    def test_shown_gap_matches_every_pair(self):
        key, spec, how = CASE["B2"]
        path = mv.known(EXP, how)["reach"].path[300:1500:12]
        d = dm.build(key, spec)
        shown, f = view.nearest(d, path), dm.frames(path, d.pivot)
        for name in shown:
            best = np.full(len(path), np.inf)
            for i, j in sc.moving(d):
                a, b = d.parts[i], d.parts[j]
                if (sc.kind(a, b) == "head") == (name == "head"):
                    best = np.minimum(best, g.measure(a.shape, b.shape, *f[a.link], *f[b.link]))
            np.testing.assert_allclose(shown[name]["gap"], best, atol=1e-9)
            p = shown[name]["points"]
            np.testing.assert_allclose(np.linalg.norm(p[:, :3]-p[:, 3:], axis=1), best, atol=1e-9)


class Sensitivity(unittest.TestCase):
    def test_pr1_margins_return(self):
        d = explore.drift(*CASE["A2"][:2], EXP)["worst size at PR 1's limiting pose"]
        self.assertAlmostEqual(d["gap_mm"], 1.67, places=2)
        self.assertAlmostEqual(d["highest_elevation_deg"], 124.1, places=1)
        self.assertAlmostEqual(d["forward_drift_mm"], 2.46, places=1)
        self.assertAlmostEqual(d["backward_drift_mm"], 2.46, places=1)


if __name__ == "__main__":
    unittest.main()

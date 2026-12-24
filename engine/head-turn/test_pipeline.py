"""One small complete run, then tampering, interruption and recalculation."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import contextlib
import copy
import io
import unittest

import optimize as op
import report
import study as st
import motion as mv


def small(change=None):
    spec = json.loads(st.INPUTS.read_text())
    spec["quick_grid"] = dict(edge_mm=[25], overhang_mm=[18], relief_mm=[0, 2, 4], delay_ms={"from": 0, "to": 200, "step": 200})
    spec["audit"] = dict(rejected=4, accepted=4, mixed_samples=50)
    if change:
        change(spec)
    return spec


def launch(folder, spec, *extra):
    inputs = folder/"inputs.json"
    inputs.write_text(json.dumps(spec))
    with contextlib.redirect_stdout(io.StringIO()):
        return op.main([str(folder/"run"), "--mode", "quick", "--inputs", str(inputs), *extra])


class CompleteRun(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = TemporaryDirectory()
        cls.folder = Path(cls.temp.name)
        assert launch(cls.folder, small()) == 0
        cls.out = cls.folder/"run"
        cls.record = json.loads((cls.out/"record.json").read_text())

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_historical_values(self):
        for row in self.record["regression"]["cases"]:
            self.assertAlmostEqual(row["archived_code_mm"], row["expected_mm"], delta=.01)
            self.assertAlmostEqual(row["optimizer_mm"], row["expected_mm"], delta=.01)
        self.assertAlmostEqual(self.record["regression"]["window_610_to_710_ms_lower_mm"], 1.317, delta=.01)

    def test_skipped_engines_never_become_support(self):
        self.assertTrue(all(v is None for v in self.record["engines"].values()))
        for f in self.record["finalists"].values():
            self.assertNotEqual(f["verification"]["overall"], "supported in this model")
            self.assertEqual(f["verification"]["parts"]["mujoco"], "not run")

    def test_shortlist_is_hashed_and_cannot_change(self):
        path = self.out/"shortlist.json"
        frozen = self.record["shortlist"]["sha256"]
        self.assertEqual(op.digest(path), frozen)
        study = st.load(self.folder/"inputs.json")
        copy_ = self.folder/"tampered.json"
        copy_.write_text(path.read_text().replace('"relief_mm": 4', '"relief_mm": 6'))
        with self.assertRaisesRegex(ValueError, "changed after"):
            op.challenge(study, mv.predictor(study), copy_, frozen)

    def test_margins_cover_both_gestures(self):
        # The first version quoted spare arm angle from the original wave alone.
        spare = min(v["extra_arm_deg"] for v in self.record["breakeven"].values())
        self.assertLess(spare, self.record["breakeven"]["wave"]["extra_arm_deg"])
        text = " ".join(report.story(self.record)["limits"])
        self.assertIn(f"An arm {int(spare*10)/10:.1f}°", text)
        lower = min(self.record["finalists"][self.record["lead"]]["row"]["lower_mm"],
                    self.record["finalists"][self.record["lead"]]["reserved"]["bare"]["lower_mm"])
        self.assertIn(f"{int(lower*100)/100:.2f} mm", report.answer(self.record)[1])

    def test_failed_later_check_changes_the_headline(self):
        record = copy.deepcopy(self.record)
        record["finalists"][record["lead"]]["verification"]["overall"] = "fails in this model"
        for v in record["finalists"].values():
            v["verification"]["overall"] = "fails in this model"
        title, text = report.answer(record)
        self.assertIn("Not proven", title)
        self.assertIn("No design on the saved shortlist", text)
        self.assertNotIn("keeps at least", text)
        # A surviving finalist is named, but never promoted to recommendation.
        other = next(i for i in record["finalists"] if i != record["lead"])
        record["finalists"][other]["verification"]["overall"] = "supported in this model"
        self.assertIn(report.change(record["finalists"][other]["row"], record["inputs"], True), report.answer(record)[1])

    def test_recalculation_matches(self):
        got = op.recalculate(self.out/"record.json")
        self.assertTrue(got["matches"])
        self.assertEqual(got["changed_sources"], [])
        self.assertAlmostEqual(got["saved_gap_mm"], got["recalculated_gap_mm"], places=9)

    def test_outputs_and_manifest(self):
        for line in (self.out/"SHA256SUMS").read_text().splitlines():
            digest, name = line.split("  ")
            self.assertEqual(op.digest(self.out/name), digest)
        page = (self.out/"Kibi-Turn.html").read_text(encoding="utf-8")
        self.assertNotRegex(page, r"__[A-Z]+__")
        self.assertNotRegex(page.replace("http://www.w3.org/2000/svg", ""), r"https?://")
        self.assertIn(self.record["inputs_id"], page)
        self.assertEqual(len((self.out/"candidates.csv").read_text().splitlines()), 7)

    def test_slow_reference_found_no_missed_pass(self):
        checks = self.record["sampled_checks"]
        self.assertEqual(checks["small_grid"]["disagreements"], [])
        self.assertEqual([v["wrong"] for v in checks["audit"].values()], [[], [], []])

    def headline(self, state, **parts):
        record = copy.deepcopy(self.record)
        found = record["finalists"][record["shortlist"]["roles"]["recommendation"]]["verification"]
        found["parts"] = {**dict.fromkeys(found["parts"], "agrees"), **parts}
        found["overall"] = state
        return report.answer(record)

    def test_only_full_support_earns_an_affirmative_headline(self):
        # Unresolved and incomplete runs once announced "Yes" above a table that said otherwise.
        claims = r"^Yes|shortest supported|can turn and wave"
        self.assertRegex(self.headline(report.SUPPORTED)[0], claims)
        for state, parts, named in (
                ("incomplete evidence", dict(mango="not run", mujoco="not run"), "MuJoCo and Mango"),
                ("unresolved", dict(reserved_gesture="unresolved"), "the unseen gesture"),
                ("unresolved", dict(error_ranges="unresolved"), "the full error ranges"),
                ("fails in this model", dict(error_ranges="fail"), "the full error ranges")):
            with self.subTest(state=state, parts=parts):
                title, text = self.headline(state, **parts)
                self.assertNotRegex(title, claims)
                self.assertIn(named, text)
        with self.assertRaisesRegex(ValueError, "No headline"):
            self.headline("a state added later")

    def test_run_without_engines_does_not_announce_success(self):
        title = report.answer(self.record)[0]
        self.assertIn("Not fully checked", title)
        for name in ("summary.md", "Kibi-Turn.html"):
            text = (self.out/name).read_text(encoding="utf-8")
            self.assertIn(title, text)
            self.assertNotIn("Yes, in this model", text)


class OtherRuns(unittest.TestCase):
    def test_published_result_still_reproduces(self):
        saved = st.DATA/"head-turn/results/record.json"
        record = json.loads(saved.read_text(encoding="utf-8"))
        for name in ("recommendation", "near_failure"):
            got = op.recalculate(saved, record["shortlist"]["roles"][name])
            self.assertTrue(got["matches"])
            self.assertAlmostEqual(got["saved_gap_mm"], got["recalculated_gap_mm"], places=9)
        self.assertEqual(op.digest(saved.with_name("shortlist.json")), record["shortlist"]["sha256"])
        told = saved.with_name("summary.md").read_text(encoding="utf-8")
        for name, title in (("baseline", "Baseline"), ("recommendation", "Recommended"), ("near_failure", "Nearest failure"),
                            ("timing_alone", "Timing alone"), ("runner_up", "Runner-up"), ("largest_margin", "Largest margin")):
            f = record["finalists"][record["shortlist"]["roles"][name]]
            line = next(x for x in told.splitlines() if x.startswith(f"|{title}"))
            for value in (f["row"]["nominal_gap_mm"], f["row"]["gap_mm"], f["reserved"]["bare"]["gap_mm"]):
                self.assertIn(report.mm(value), line)

    def test_reserved_gesture_cannot_influence_the_shortlist(self):
        hashes, scores = [], []
        for seed in (1, 2):
            with TemporaryDirectory() as folder:
                spec = small(lambda s: s["holdout"].update(seed=seed))
                study_file = Path(folder)/"inputs.json"
                study_file.write_text(json.dumps(spec))
                study = st.load(study_file)
                model = mv.predictor(study)
                values = st.grid(study.spec, "quick")
                wave = mv.original(study, model, 200)
                rows = op.se.table(op.se.score(study, wave, op.se.designs(values), values["delay_ms"], workers=1), study)
                path = Path(folder)/"shortlist.json"
                op.save(path, op.shortlist(rows, op.se.roles(rows, study), study))
                hashes.append(op.digest(path))
                scores.append(op.challenge(study, model, path, hashes[-1], workers=1)[1]["e25-o18-r4-d0"]["bare"]["gap_mm"])
        self.assertEqual(hashes[0], hashes[1])
        self.assertNotEqual(scores[0], scores[1])

    def test_time_cap_leaves_an_incomplete_record(self):
        with TemporaryDirectory() as folder:
            folder = Path(folder)
            self.assertEqual(launch(folder, small(), "--max-seconds", "0.01"), 3)
            state = json.loads((folder/"run/status.json").read_text())
            self.assertEqual(state["run_status"], "incomplete")
            self.assertIn("Time cap", state["reason"])
            self.assertFalse((folder/"run/record.json").exists())
            self.assertFalse((folder/"run/SHA256SUMS").exists())
            self.assertIn("no recommendation", (folder/"run/summary.md").read_text())

    def test_near_threshold_run_finishes_and_stays_unresolved(self):
        def only(spec):
            spec["quick_grid"].update(relief_mm=[0, 4], delay_ms={"from": 0, "to": 0, "step": 10})
        with TemporaryDirectory() as folder:
            folder = Path(folder)
            self.assertEqual(launch(folder, small(only), "--set", "arm_radius_mm=7.91"), 0)
            record = json.loads((folder/"run/record.json").read_text())
            self.assertEqual(record["counts"]["status"]["unresolved"], 1)
            self.assertIsNone(record["shortlist"]["roles"]["recommendation"])
            text = (folder/"run/summary.md").read_text(encoding="utf-8")
            self.assertIn("No tested design is shown to clear the target", text)
            self.assertIn("stays unresolved", text)
            self.assertNotRegex(text, "−0.00")

    def test_nothing_passes(self):
        def tight(spec):
            spec["reference"].update(edge_mm=22, overhang_mm=20)
            spec["grid"].update(edge_mm=[22], overhang_mm=[20])
            spec["quick_grid"].update(edge_mm=[22], overhang_mm=[20], relief_mm=[0], delay_ms={"from": 0, "to": 0, "step": 10})
        with TemporaryDirectory() as folder:
            folder = Path(folder)
            self.assertEqual(launch(folder, small(tight)), 0)
            record = json.loads((folder/"run/record.json").read_text())
            self.assertIsNone(record["shortlist"]["roles"]["recommendation"])
            self.assertEqual(record["lead"], "e22-o20-r0-d0")
            text = (folder/"run/summary.md").read_text()
            self.assertIn("No tested design clears the target", text)
            self.assertIn("mm more", text)


if __name__ == "__main__":
    unittest.main()

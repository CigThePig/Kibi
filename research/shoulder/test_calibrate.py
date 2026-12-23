from dataclasses import replace
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from calibrate import Trace, compare, fit, margins, read_trace

DATA = Path(__file__).parent / "fixtures"


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.train = read_trace(DATA / "calibration.csv")
        self.test = read_trace(DATA / "wave.csv")

    def test_recovers_hidden_parameters_with_noise(self):
        model = fit(self.train)
        self.assertEqual(model.delay_samples, 3)
        self.assertAlmostEqual(model.response_fraction, 0.35, delta=0.001)
        self.assertAlmostEqual(model.zero_offset_deg, 0.6, delta=0.002)
        self.assertAlmostEqual(model.direction_term_deg, -0.25, delta=0.002)

    def test_holdout_cannot_change_prediction(self):
        actual = compare(self.train, self.test)
        altered = replace(self.test, angle=(self.test.angle[0],)+(92,)*(len(self.test.time)-1))
        changed = compare(self.train, altered)
        for key in ("model", "predicted"):
            self.assertEqual(actual[key], changed[key])
        self.assertNotEqual(actual["held_out_rmse_deg"], changed["held_out_rmse_deg"])

    def test_holdout_spike_is_visible_despite_low_average_error(self):
        result = compare(self.train, self.test)
        self.assertLess(result["held_out_rmse_deg"], 0.34)
        self.assertGreater(result["worst_error_deg"], 2.29)
        self.assertEqual(result["worst_at_s"], 0.44)
        self.assertGreater(result["predicted"]["edge_22_mm"]["gap_at_peak_mm"], 1)
        actual = result["observed_input"]
        self.assertLess(actual["edge_22_mm"]["gap_at_peak_mm"], 0)
        self.assertEqual(actual["edge_22_mm"]["first_sample_below_margin_s"], 0.42)
        self.assertEqual(actual["edge_23_mm"]["first_sample_below_margin_s"], 0.44)
        self.assertEqual(result["physical_clearance"], "unknown")

    def test_requires_separate_motion_and_consistent_clocks(self):
        with self.assertRaises(ValueError):
            compare(self.train, self.train)
        with self.assertRaises(ValueError):
            compare(self.train, replace(self.test, time=tuple(2*t for t in self.test.time)))
        with self.assertRaises(ValueError):
            replace(self.train, time=self.train.time[:-1]+(2.0,))
        with self.assertRaises(ValueError):
            replace(self.test, angle=self.test.angle[:-1]+(math.nan,))

    def test_insufficient_identification_data(self):
        for commands in [(100,)*104, tuple(range(104))]:
            with self.assertRaises(ValueError):
                fit(replace(self.train, command=commands))
        with self.assertRaises(ValueError):
            fit(self.train, max_delay=100)

    def test_declines_geometry_outside_model(self):
        for peak in (75, 155):
            self.assertEqual(margins(self.test, [peak]*106)["geometry"], "unknown")

    def test_rejects_incomplete_or_mislabeled_csv(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "capture.csv"
            for text in ("time,command,angle\n", "time_s,command_deg,observed_deg\n0,0\n"):
                path.write_text(text)
                with self.assertRaises(ValueError):
                    read_trace(path)

    def test_figure_matches_inputs(self):
        from fixtures.plot import chart
        self.assertEqual(chart(), (DATA / "wave.svg").read_text(encoding="utf-8"))

    def test_simple_one_sample_delay(self):
        # Command changes at sample 1, applied over interval [2,3].
        from calibrate import Model
        model = Model(1, 0.5, 0, 0)
        self.assertEqual(model.predict([90, 100, 100, 100, 100], 90), [90, 90, 90, 95, 97.5])

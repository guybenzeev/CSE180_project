"""Regression checks for the offline radial-bias diagnostics."""

import tempfile
import unittest
from pathlib import Path

from analyze_systematic_localization import recorded_phases
from audit_radial_bias import comparison, point_errors, repeat_runs
from evaluate_probabilistic import with_full_region_median


class RadialDiagnostics(unittest.TestCase):
    def test_outward_shift_increases_positive_radial_error(self):
        raw = (5., 0., .8, .9, 100., 110., 20., 40., 40, 40, 5.02, .03,
               36, .02, 5., 0., 0., 0., .45, 1.5)
        errors = point_errors(raw, (5.14, 0.), (4., 0.))
        self.assertAlmostEqual(errors["raw_radial_m"], 1.)
        self.assertAlmostEqual(errors["corrected_radial_m"], 1.14)
        self.assertAlmostEqual(errors["median_radial_m"], 1.02)
        self.assertEqual(errors["raw_transverse_m"], 0.)

    def test_unchanged_summaries_can_span_multiple_motion_phases(self):
        pose1 = tuple([0.] * 15 + [1., 1.])
        pose2 = tuple([0.] * 15 + [1., 1.03])
        frames = {10: [pose1], 20: [pose1], 30: [pose2]}
        phases = recorded_phases("acquisition_phase 10 20 Spin\n"
                                 "acquisition_phase 20 40 observe\n", frames)
        self.assertEqual(phases, {10: "Spin", 20: "observe", 30: "observe"})
        runs = repeat_runs({stamp: [("same",)] for stamp in frames}, frames, phases)
        self.assertEqual(runs[0]["phases"], {"Spin": 1, "observe": 2})
        self.assertFalse(runs[0]["identical_map_rows"])
        self.assertAlmostEqual(runs[0]["camera_span_m"], .03)

    def test_common_translation_retains_pair_baseline(self):
        fit = comparison((2., 4.), (4., 4.), (1., 2.), (3., 2.))
        self.assertEqual(fit["common_shift_xy_m"], [1., 2.])
        self.assertEqual(fit["post_translation_residual_m"], 0.)
        self.assertEqual(fit["baseline_yaw_difference_deg"], 0.)

    def test_full_median_ablation_rescales_point_size_and_jacobian(self):
        raw = (5., 0., .8, .9, 100., 110., 20., 40., 40, 40, 6., .03,
               36, .02, 5., 0., 0., 0., .45, 1.5, 320, 240, .03, 0., 1., .02, 0., 0.)
        with tempfile.TemporaryDirectory() as directory:
            capture = Path(directory) / "recording.observations"
            output = Path(directory) / "counterfactual.observations"
            capture.write_text("# warehouse-observations-v1 test\nobs 1 " +
                               " ".join(map(str, raw)) + "\n")
            with_full_region_median(capture, output)
            values = list(map(float, output.read_text().splitlines()[1].split()[2:]))
        self.assertAlmostEqual(values[0], 6.)
        self.assertAlmostEqual(values[18], .54)
        self.assertAlmostEqual(values[22], .036)
        self.assertAlmostEqual(values[25], .024)
        self.assertEqual(values[12:15], [40., .03, 6.])
        self.assertEqual(values[24], 1.)


if __name__ == "__main__":
    unittest.main()

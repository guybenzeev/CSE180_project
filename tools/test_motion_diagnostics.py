"""Regression checks for offline pairing and motion measurements."""

from types import SimpleNamespace
import unittest

import numpy as np

from analyze_motion_diagnostics import errors, kinematics, match_by_bearing, repeated_payloads


class MotionDiagnostics(unittest.TestCase):
    def test_matching_is_one_to_one_and_does_not_use_measured_depth(self):
        batch = SimpleNamespace(detections=[
            SimpleNamespace(bbox=SimpleNamespace(size_x=15, size_y=42,
                                                center=SimpleNamespace(position=SimpleNamespace(
                                                    x=x, y=101))))
            for x in (110, 150, 280)])
        projected = {"person_a": (112, 100, 11), "person_b": (148, 100, 11)}
        self.assertEqual(match_by_bearing(projected, batch, {0: 55., 1: 1., 2: 8.}),
                         {"person_a": 0, "person_b": 1})
        self.assertEqual(len(match_by_bearing(
            {"person_a": (112, 100, 11), "person_b": (114, 100, 11)}, batch, {0: 12.})), 1)

    def test_native_poses_distinguish_rotation_and_translation(self):
        times = [880_000_000, 1_120_000_000]
        still, rotation = np.array([0., 0., 0., 1.]), np.array([0., 0., .09983, .995004])
        zero = np.zeros(3)
        poses = {times[0]: (zero, still), times[1]: (zero, rotation)}
        speed, turn_rate, phase = kinematics(poses, times, 1_000_000_000)
        self.assertEqual(phase, "rotation")
        self.assertAlmostEqual(speed, 0.)
        self.assertGreater(turn_rate, .8)
        poses[times[1]] = (np.array([.12, 0., 0.]), rotation)
        speed, _, phase = kinematics(poses, times, 1_000_000_000)
        self.assertEqual(phase, "translation")
        self.assertAlmostEqual(speed, .5)

    def test_common_ray_measures_outward_and_transverse_error(self):
        result = errors([6., -.2, .8], np.array([5., 0.]), np.array([1., 0.]))
        self.assertAlmostEqual(result["radial_m"], 1.)
        self.assertAlmostEqual(result["transverse_m"], -.2)

    def test_payload_repeats_exclude_long_frame_gaps(self):
        rows = [dict(stamp=t, motion=phase, rgb_hash="a", depth_hash=d) for t, phase, d in (
            (0, "stationary", "b"), (300_000_000, "stationary", "b"),
            (600_000_000, "rotation", "c"), (2_000_000_000, "translation", "c"))]
        result = repeated_payloads(rows)
        self.assertEqual(result["stationary_or_unknown"]["identical_depth"], 1)
        self.assertEqual(result["moving"], {"pairs": 1, "identical_rgb": 1, "identical_depth": 0})


if __name__ == "__main__":
    unittest.main()

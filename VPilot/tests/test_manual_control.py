import math
import unittest

from manual_control_probe import (
    ProbeSample,
    assess_probe,
    control_feedback,
    main,
    parse_args,
)


def sample(phase, x, speed, throttle=0.0, brake=0.0, steering=0.0):
    return ProbeSample(
        phase=phase,
        elapsed_seconds=float(x),
        position=(float(x), 0.0, 0.0),
        speed_mps=float(speed),
        throttle_feedback=throttle,
        brake_feedback=brake,
        steering_feedback=steering,
        yaw_rate=0.0,
    )


class ManualControlProbeTests(unittest.TestCase):
    def test_live_entry_point_is_safety_locked(self):
        self.assertEqual(main([]), 3)

    def test_longitudinal_passes_with_motion_feedback_and_stop(self):
        assessment = assess_probe(
            [
                sample("settle", 0.0, 0.0, brake=1.0),
                sample("pulse", 0.4, 0.7, throttle=0.15),
                sample("pulse", 1.2, 1.1, throttle=0.18),
                sample("brake", 1.5, 0.2, brake=1.0),
            ],
            mode="longitudinal",
            minimum_movement_m=0.5,
            minimum_peak_speed_mps=0.5,
            stopped_speed_mps=0.35,
            minimum_feedback=0.03,
        )
        self.assertTrue(assessment.passed)
        self.assertAlmostEqual(assessment.distance_m, 1.5)

    def test_steering_requires_steering_feedback(self):
        assessment = assess_probe(
            [
                sample("settle", 0.0, 0.0, brake=1.0),
                sample("pulse", 1.0, 1.0, throttle=0.12, steering=0.0),
                sample("brake", 1.2, 0.1, brake=1.0),
            ],
            mode="steering-left",
            minimum_movement_m=0.5,
            minimum_peak_speed_mps=0.5,
            stopped_speed_mps=0.35,
            minimum_feedback=0.03,
        )
        self.assertFalse(assessment.passed)
        self.assertIn("steering actuator feedback was not observed", assessment.reasons)

    def test_longitudinal_uses_vehicle_motion_when_native_offsets_are_invalid(self):
        assessment = assess_probe(
            [
                sample("settle", 0.0, 0.0, throttle=None, brake=None),
                sample("pulse", 0.8, 0.8, throttle=None, brake=None),
                sample("brake", 1.0, 0.1, throttle=None, brake=None),
            ],
            mode="longitudinal",
            minimum_movement_m=0.5,
            minimum_peak_speed_mps=0.5,
            stopped_speed_mps=0.35,
            minimum_feedback=0.03,
        )
        self.assertTrue(assessment.passed)

    def test_empty_samples_fail(self):
        assessment = assess_probe([], "longitudinal", 0.5, 0.5, 0.35, 0.03)
        self.assertFalse(assessment.passed)
        self.assertTrue(math.isinf(assessment.final_speed_mps))

    def test_out_of_range_native_feedback_is_rejected(self):
        self.assertIsNone(control_feedback(3.0))
        self.assertIsNone(control_feedback(-0.1))
        self.assertIsNone(control_feedback(1.1, signed=True))
        self.assertEqual(control_feedback(-0.5, signed=True), -0.5)

    def test_cli_rejects_values_above_hard_limits(self):
        with self.assertRaises(SystemExit):
            parse_args(["--throttle", "0.5"])
        with self.assertRaises(SystemExit):
            parse_args(["--steering", "0.5"])
        with self.assertRaises(SystemExit):
            parse_args(["--pulse-seconds", "5"])


if __name__ == "__main__":
    unittest.main()

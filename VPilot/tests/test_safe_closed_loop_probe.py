import unittest

from safe_closed_loop_probe import (
    ClosedLoopSample,
    assess_closed_loop,
    parse_args,
    parse_closed_loop_sample,
)


def sample(
    elapsed: float,
    x: float,
    speed: float,
    signed_speed: float,
    commanded_throttle: float = 0.0,
    active: bool = True,
    clamped: bool = False,
) -> ClosedLoopSample:
    return ClosedLoopSample(
        phase="observe",
        elapsed_seconds=elapsed,
        position=(x, 0.0, 0.0),
        speed_mps=speed,
        signed_longitudinal_mps=signed_speed,
        commanded_throttle=commanded_throttle,
        controller_target_speed_mps=1.0,
        controller_throttle_cap=0.5,
        controller_active=active,
        safety_clamped=clamped,
    )


class SafeClosedLoopProbeTests(unittest.TestCase):
    def test_safe_target_response_passes(self):
        samples = [
            sample(0.2, 0.05, 0.25, 0.25, 0.50),
            sample(0.8, 0.45, 0.80, 0.80, 0.34),
            sample(1.4, 0.90, 1.02, 1.02, 0.00),
            sample(3.7, 1.20, 0.00, 0.00, 0.00, active=False, clamped=True),
        ]
        passed, reasons, metrics = assess_closed_loop(samples, (0.0, 0.0, 0.0))
        self.assertTrue(passed, reasons)
        self.assertEqual(metrics["target_band_samples"], 2)
        self.assertAlmostEqual(metrics["maximum_displacement_m"], 1.20)

    def test_low_response_is_a_threshold_failure_not_a_timeout(self):
        samples = [
            sample(0.2, 0.01, 0.10, 0.10, 0.48),
            sample(1.0, 0.20, 0.20, 0.20, 0.46),
            sample(3.7, 0.25, 0.00, 0.00, 0.00, active=False, clamped=True),
        ]
        passed, reasons, metrics = assess_closed_loop(samples, (0.0, 0.0, 0.0))
        self.assertFalse(passed)
        self.assertEqual(metrics["final_speed_mps"], 0.0)
        self.assertTrue(any("too low" in reason for reason in reasons))

    def test_reverse_and_overspeed_fail(self):
        samples = [
            sample(0.2, 0.10, 0.30, -0.20, 0.50),
            sample(0.5, 0.50, 1.60, 1.60, 0.30),
            sample(1.0, 0.60, 0.00, 0.00, 0.00, active=False, clamped=True),
        ]
        passed, reasons, _ = assess_closed_loop(samples, (0.0, 0.0, 0.0))
        self.assertFalse(passed)
        self.assertTrue(any("reverse" in reason for reason in reasons))
        self.assertTrue(any("speed limit" in reason for reason in reasons))

    def test_native_controller_telemetry_is_required(self):
        with self.assertRaises(RuntimeError):
            parse_closed_loop_sample(
                {"location": [1, 2, 3], "speed": 0.2}, "observe", 0.0
            )
        parsed = parse_closed_loop_sample(
            {
                "location": [1, 2, 3],
                "speed": 0.2,
                "signedLongitudinalSpeed": 0.2,
                "manualControlThrottleCommand": 0.4,
                "manualControlTargetSpeed": 1.0,
                "manualControlThrottleCap": 0.5,
                "manualControlActive": True,
                "manualControlSafetyClamped": False,
            },
            "observe",
            0.0,
        )
        self.assertEqual(parsed.commanded_throttle, 0.4)
        self.assertTrue(parsed.controller_active)

    def test_invalid_native_throttle_command_is_rejected(self):
        with self.assertRaises(RuntimeError):
            parse_closed_loop_sample(
                {
                    "location": [1, 2, 3],
                    "speed": 0.2,
                    "signedLongitudinalSpeed": 0.2,
                    "manualControlThrottleCommand": 3.0,
                    "manualControlTargetSpeed": 1.0,
                    "manualControlThrottleCap": 0.5,
                    "manualControlActive": True,
                    "manualControlSafetyClamped": False,
                },
                "observe",
                0.0,
            )

    def test_arm_flag_and_hash_are_required(self):
        with self.assertRaises(SystemExit):
            parse_args([])
        with self.assertRaises(SystemExit):
            parse_args(["--expected-native-sha256", "0" * 64])

    def test_default_timeouts_cover_scenario_setup_and_control_window(self):
        args = parse_args(
            [
                "--expected-native-sha256",
                "0" * 64,
                "--arm-safe-closed-loop-probe",
            ]
        )
        self.assertEqual(args.recv_timeout_ms, 10_000)
        self.assertEqual(args.overall_timeout_seconds, 15.0)


if __name__ == "__main__":
    unittest.main()

import unittest

from safe_closed_loop_probe import ClosedLoopSample
from visual_closed_loop_demo import assess_visual_demo, parse_args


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
        controller_target_speed_mps=2.0,
        controller_throttle_cap=0.5,
        controller_active=active,
        safety_clamped=clamped,
    )


class VisualClosedLoopDemoTests(unittest.TestCase):
    def test_visible_forward_motion_and_stop_pass(self):
        samples = [
            sample(0.2, 0.1, 0.4, 0.4, 0.5),
            sample(1.5, 1.4, 1.3, 1.3, 0.44),
            sample(4.5, 5.2, 1.8, 1.8, 0.34),
            sample(6.0, 6.0, 0.0, 0.0, active=False, clamped=True),
        ]
        passed, reasons, metrics = assess_visual_demo(samples, (0.0, 0.0, 0.0))
        self.assertTrue(passed, reasons)
        self.assertAlmostEqual(metrics["maximum_displacement_m"], 6.0)

    def test_reverse_overspeed_and_excess_distance_fail(self):
        samples = [
            sample(0.2, 0.1, 0.4, -0.2, 0.5),
            sample(2.0, 8.4, 2.6, 2.6, 0.3),
            sample(6.0, 8.4, 0.0, 0.0, active=False, clamped=True),
        ]
        passed, reasons, _ = assess_visual_demo(samples, (0.0, 0.0, 0.0))
        self.assertFalse(passed)
        self.assertTrue(any("reverse" in reason for reason in reasons))
        self.assertTrue(any("speed limit" in reason for reason in reasons))
        self.assertTrue(any("displacement limit" in reason for reason in reasons))

    def test_arm_flag_hash_and_countdown_bounds_are_required(self):
        with self.assertRaises(SystemExit):
            parse_args([])
        with self.assertRaises(SystemExit):
            parse_args(
                [
                    "--expected-native-sha256",
                    "0" * 64,
                    "--arm-visual-demo",
                    "--countdown-seconds",
                    "2",
                ]
            )
        args = parse_args(
            [
                "--expected-native-sha256",
                "0" * 64,
                "--arm-visual-demo",
            ]
        )
        self.assertEqual(args.countdown_seconds, 5.0)


if __name__ == "__main__":
    unittest.main()

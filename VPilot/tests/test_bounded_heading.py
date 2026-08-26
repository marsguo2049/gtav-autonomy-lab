import math
import unittest

from bounded_heading import (
    HeadingSafetySnapshot,
    bounded_control_step,
    heading_from_forward_vector,
    normalize_heading_360,
    normalize_heading_error,
    safety_stop_reason,
    steering_command,
)
from bounded_heading_probe import HeadingSample, assess_heading_run, parse_args, parse_heading_sample


def snapshot(**overrides):
    values = {
        "elapsed_seconds": 1.0,
        "speed_mps": 0.8,
        "signed_longitudinal_mps": 0.8,
        "displacement_m": 1.0,
        "heading_error_degrees": 10.0,
    }
    values.update(overrides)
    return HeadingSafetySnapshot(**values)


def sample(
    *,
    elapsed=0.5,
    x=0.1,
    speed=0.5,
    signed_speed=0.5,
    current_heading=350.0,
    error=20.0,
    throttle=0.4,
    steering=0.25,
    active=True,
    clamped=False,
    reached=False,
    state="active",
    reason="none",
    throttle_calls=10,
    steering_calls=10,
):
    return HeadingSample(
        phase="observe",
        elapsed_seconds=elapsed,
        position=(x, 0.0, 0.0),
        speed_mps=speed,
        signed_longitudinal_mps=signed_speed,
        commanded_throttle=throttle,
        commanded_steering=steering,
        throttle_cap=0.5,
        steering_cap=0.25,
        start_heading_degrees=350.0,
        target_heading_degrees=10.0,
        current_heading_degrees=current_heading,
        heading_error_degrees=error,
        native_displacement_m=x,
        controller_active=active,
        safety_clamped=clamped,
        heading_target_reached=reached,
        controller_state=state,
        stop_reason=reason,
        throttle_injection_calls=throttle_calls,
        throttle_injection_accepted=throttle_calls,
        throttle_injection_rejected=0,
        steering_injection_calls=steering_calls,
        steering_injection_accepted=steering_calls,
        steering_injection_rejected=0,
    )


class HeadingMathTests(unittest.TestCase):
    def test_wrap_normalization(self):
        self.assertEqual(normalize_heading_360(360.0), 0.0)
        self.assertEqual(normalize_heading_360(-1.0), 359.0)
        self.assertEqual(normalize_heading_error(1.0 - 359.0), 2.0)
        self.assertEqual(normalize_heading_error(359.0 - 1.0), -2.0)
        self.assertEqual(normalize_heading_error(180.0), -180.0)

    def test_forward_vector_heading_convention(self):
        self.assertAlmostEqual(heading_from_forward_vector(0.0, 1.0), 0.0)
        self.assertAlmostEqual(heading_from_forward_vector(-1.0, 0.0), 90.0)
        self.assertAlmostEqual(heading_from_forward_vector(0.0, -1.0), 180.0)
        self.assertAlmostEqual(heading_from_forward_vector(1.0, 0.0), 270.0)

    def test_steering_sign_and_limit(self):
        self.assertEqual(steering_command(20.0), 0.25)
        self.assertEqual(steering_command(-20.0), -0.25)
        self.assertAlmostEqual(steering_command(5.0), 0.10)
        self.assertLessEqual(abs(steering_command(179.0)), 0.25)


class HeadingSafetyTests(unittest.TestCase):
    def test_timeout_stops_independently(self):
        decision = bounded_control_step(snapshot(elapsed_seconds=5.0))
        self.assertTrue(decision.safety_clamped)
        self.assertEqual(decision.stop_reason, "heading_control_timeout")
        self.assertEqual((decision.throttle, decision.steering), (0.0, 0.0))

    def test_overspeed_overdistance_and_reverse_stop(self):
        cases = (
            (snapshot(speed_mps=1.5), "hard_speed_limit"),
            (snapshot(displacement_m=3.0), "hard_displacement_limit"),
            (snapshot(signed_longitudinal_mps=-0.15), "unexpected_reverse_motion"),
        )
        for state, expected in cases:
            with self.subTest(expected=expected):
                self.assertEqual(safety_stop_reason(state), expected)
                decision = bounded_control_step(state)
                self.assertEqual((decision.throttle, decision.steering), (0.0, 0.0))

    def test_tolerance_and_abnormal_heading_stop(self):
        self.assertEqual(safety_stop_reason(snapshot(heading_error_degrees=3.0)), "heading_tolerance_reached")
        self.assertEqual(safety_stop_reason(snapshot(heading_error_degrees=35.1)), "heading_error_diverged")
        self.assertEqual(
            safety_stop_reason(snapshot(heading_error_degrees=math.nan)),
            "invalid_heading_telemetry",
        )

    def test_normal_step_is_bounded_and_uses_both_feedback_axes(self):
        decision = bounded_control_step(snapshot(heading_error_degrees=8.0))
        self.assertFalse(decision.safety_clamped)
        self.assertGreater(decision.throttle, 0.0)
        self.assertLessEqual(decision.throttle, 0.5)
        self.assertAlmostEqual(decision.steering, 0.16)


class BoundedHeadingProbeTests(unittest.TestCase):
    def test_declared_left_turn_passes(self):
        samples = [
            sample(elapsed=0.2, x=0.05, current_heading=350.0, error=20.0),
            sample(elapsed=1.0, x=0.55, speed=0.9, signed_speed=0.9, current_heading=358.0, error=12.0, steering=0.24),
            sample(elapsed=2.0, x=1.0, speed=0.8, signed_speed=0.8, current_heading=7.5, error=2.5, steering=0.0, active=False, clamped=True, reached=True, state="clamped", reason="heading_tolerance_reached", throttle=0.0),
            sample(elapsed=2.2, x=1.05, speed=0.0, signed_speed=0.0, current_heading=8.0, error=2.0, steering=0.0, active=False, clamped=True, reached=True, state="clamped", reason="heading_tolerance_reached", throttle=0.0),
        ]
        passed, reasons, metrics = assess_heading_run(samples, (0.0, 0.0, 0.0))
        self.assertTrue(passed, reasons)
        self.assertGreaterEqual(metrics["signed_heading_change_degrees"], 15.0)

    def test_wrong_steering_direction_fails(self):
        samples = [
            sample(steering=-0.25),
            sample(x=0.8, current_heading=345.0, error=25.0, steering=-0.25),
            sample(x=1.0, speed=0.0, signed_speed=0.0, current_heading=345.0, error=25.0, steering=0.0, active=False, clamped=True, state="clamped", reason="heading_error_diverged", throttle=0.0),
        ]
        passed, reasons, _ = assess_heading_run(samples, (0.0, 0.0, 0.0))
        self.assertFalse(passed)
        self.assertTrue(any("steering sign" in reason for reason in reasons))

    def test_required_telemetry_and_command_limits(self):
        message = {
            "location": [1.0, 2.0, 3.0],
            "speed": 0.5,
            "signedLongitudinalSpeed": 0.5,
            "manualControlThrottleCommand": 0.4,
            "manualControlSteeringCommand": 0.2,
            "manualControlThrottleCap": 0.5,
            "manualControlSteeringCap": 0.25,
            "manualControlStartHeadingDegrees": 350.0,
            "manualControlTargetHeadingDegrees": 10.0,
            "manualControlCurrentHeadingDegrees": 355.0,
            "manualControlHeadingErrorDegrees": 15.0,
            "manualControlDisplacementMeters": 0.5,
            "manualControlActive": True,
            "manualControlSafetyClamped": False,
            "manualControlHeadingTargetReached": False,
            "manualControlState": "active",
            "manualControlStopReason": "none",
            "manualControlThrottleInjectionCalls": 2,
            "manualControlThrottleInjectionAccepted": 2,
            "manualControlThrottleInjectionRejected": 0,
            "manualControlSteeringInjectionCalls": 2,
            "manualControlSteeringInjectionAccepted": 2,
            "manualControlSteeringInjectionRejected": 0,
        }
        parsed = parse_heading_sample(message, "observe", 0.0)
        self.assertEqual(parsed.heading_error_degrees, 15.0)
        message["manualControlSteeringCommand"] = 0.3
        with self.assertRaises(RuntimeError):
            parse_heading_sample(message, "observe", 0.0)

    def test_hash_and_arm_flag_are_required(self):
        with self.assertRaises(SystemExit):
            parse_args([])
        with self.assertRaises(SystemExit):
            parse_args(["--expected-native-sha256", "0" * 64])


if __name__ == "__main__":
    unittest.main()

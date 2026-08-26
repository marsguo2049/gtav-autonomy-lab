import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
SCENARIO = (ROOT / "DeepGTAV-PreSIL" / "Scenario.cpp").read_text(encoding="utf-8")
DATA_EXPORT = (ROOT / "DeepGTAV-PreSIL" / "DataExport.cpp").read_text(encoding="utf-8")
PROBE = (ROOT / "VPilot" / "safe_closed_loop_probe.py").read_text(encoding="utf-8")


class NativeManualSafetySourceTests(unittest.TestCase):
    def test_control_72_is_never_injected(self):
        self.assertNotIn("_SET_CONTROL_NORMAL(0, 72", SCENARIO)
        self.assertIn('"control_72_rejected"', SCENARIO)

    def test_native_candidate_has_independent_stop(self):
        self.assertIn("SET_VEHICLE_FORWARD_SPEED(m_ownVehicle, 0.0f)", SCENARIO)
        self.assertIn("SET_VEHICLE_HANDBRAKE(m_ownVehicle, TRUE)", SCENARIO)
        self.assertIn("MANUAL_CONTROL_SECONDS = 3.00", SCENARIO)
        self.assertIn("MANUAL_TARGET_SPEED_MPS = 1.00f", SCENARIO)
        self.assertIn("MANUAL_MAX_THROTTLE = 0.50f", SCENARIO)
        self.assertIn("MANUAL_HARD_SPEED_LIMIT_MPS = 1.50f", SCENARIO)
        self.assertIn("MANUAL_HARD_DISPLACEMENT_LIMIT_M = 1.50f", SCENARIO)

    def test_visual_demo_is_a_separate_bounded_profile(self):
        self.assertIn("visualDemoProfile = _drivingMode == -2", SCENARIO)
        self.assertIn("MANUAL_DEMO_CONTROL_SECONDS = 5.00", SCENARIO)
        self.assertIn("MANUAL_DEMO_TARGET_SPEED_MPS = 2.00f", SCENARIO)
        self.assertIn("MANUAL_DEMO_HARD_SPEED_LIMIT_MPS = 2.50f", SCENARIO)
        self.assertIn("MANUAL_DEMO_HARD_DISPLACEMENT_LIMIT_M = 8.00f", SCENARIO)
        self.assertIn('visualDemoProfile ? "visual_demo" : "validation"', SCENARIO)

    def test_simulated_accelerator_is_only_emitted_when_controller_requests_it(self):
        self.assertIn("!manualSafetyClamped && currentThrottle > 0.0f", SCENARIO)
        self.assertEqual(SCENARIO.count("_SET_CONTROL_NORMAL(0, 71, currentThrottle)"), 1)
        self.assertIn("manualControlInjectionCalls", SCENARIO)
        self.assertIn("GET_CONTROL_NORMAL(0, 71)", SCENARIO)

    def test_controller_uses_speed_feedback_and_a_bounded_lifetime(self):
        self.assertIn(
            "const float speedError = manualTargetSpeed - signedSpeed", SCENARIO
        )
        self.assertIn("MANUAL_THROTTLE_FEEDFORWARD = 0.30f", SCENARIO)
        self.assertIn("MANUAL_THROTTLE_PROPORTIONAL_GAIN = 0.20f", SCENARIO)
        self.assertIn(
            "MANUAL_THROTTLE_PROPORTIONAL_GAIN * speedError", SCENARIO
        )
        self.assertIn(
            "controlAgeSeconds >= controlSeconds + coastSeconds",
            SCENARIO,
        )
        self.assertIn('engageManualSafetyClamp("control_window_complete")', SCENARIO)

    def test_client_timeout_cannot_cancel_the_bounded_controller_mid_run(self):
        self.assertIn("const bool commandStale = !manualControlStarted &&", SCENARIO)
        self.assertIn("one_controller_per_scenario_limit", SCENARIO)

    def test_scenario_does_not_add_a_second_per_frame_yield(self):
        self.assertNotIn("scriptWait(0);", SCENARIO)
        script_main = (ROOT / "DeepGTAV-PreSIL" / "script.cpp").read_text(
            encoding="utf-8"
        )
        self.assertIn("scriptWait(0);", script_main)

    def test_manual_vehicle_is_prearmed_before_the_pulse(self):
        self.assertIn('"manual_control.vehicle"', SCENARIO)
        self.assertIn('"prearmed"', SCENARIO)
        self.assertIn("const BOOL engineWasOn", SCENARIO)
        self.assertIn('<< ",engine_was_on=" << engineWasOn', SCENARIO)

    def test_manual_mode_does_not_start_with_reverse_control(self):
        self.assertNotIn("currentBrake = _drivingMode < 0 ? 1.0f", SCENARIO)
        self.assertIn("currentBrake = 0.0f", SCENARIO)

    def test_signed_longitudinal_speed_is_exported(self):
        self.assertIn('d.AddMember("signedLongitudinalSpeed"', DATA_EXPORT)
        self.assertIn('d["signedLongitudinalSpeed"]', DATA_EXPORT)

    def test_native_controller_state_is_exported_directly(self):
        for field in (
            "manualControlThrottleCommand",
            "manualControlTargetSpeed",
            "manualControlThrottleCap",
            "manualControlActive",
            "manualControlSafetyClamped",
        ):
            self.assertIn(f'"{field}"', DATA_EXPORT)
        self.assertNotIn('message.get("throttle")', PROBE)

    def test_python_probe_has_one_fixed_non_neutral_command(self):
        self.assertEqual(PROBE.count("Commands("), 1)
        self.assertIn("throttle=THROTTLE_CAP, brake=0.0, steering=0.0", PROBE)
        self.assertNotIn("brake=1.0", PROBE)


if __name__ == "__main__":
    unittest.main()

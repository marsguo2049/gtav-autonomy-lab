import tempfile
import unittest
from pathlib import Path

from safe_command_probe import (
    Sample,
    assess,
    parse_args,
    parse_sample,
    sha256_file,
    validate_native_binary,
)


class SafeCommandProbeTests(unittest.TestCase):
    def test_hash_lock_accepts_only_exact_candidate(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            native = root / "DeepGTAV.asi"
            isolated = root / "ActuatorProbe.asi"
            native.write_bytes(b"candidate")
            expected = sha256_file(native)
            self.assertEqual(validate_native_binary(native, expected, isolated), expected)
            with self.assertRaises(RuntimeError):
                validate_native_binary(native, "0" * 64, isolated)

    def test_hash_lock_rejects_isolated_probe_collision(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            native = root / "DeepGTAV.asi"
            isolated = root / "ActuatorProbe.asi"
            native.write_bytes(b"candidate")
            isolated.write_bytes(b"collision")
            with self.assertRaises(RuntimeError):
                validate_native_binary(native, sha256_file(native), isolated)

    def test_signed_speed_telemetry_is_required(self):
        with self.assertRaises(RuntimeError):
            parse_sample({"location": [1, 2, 3], "speed": 0.2}, "observe", 0.0)

    def test_safe_forward_motion_passes(self):
        samples = [
            Sample("observe", 0.1, (0.05, 0.0, 0.0), 0.30, 0.30),
            Sample("observe", 0.2, (0.20, 0.0, 0.0), 0.90, 0.90),
            Sample("observe", 1.0, (0.30, 0.0, 0.0), 0.00, -0.01),
        ]
        passed, reasons, metrics = assess(samples, (0.0, 0.0, 0.0))
        self.assertTrue(passed, reasons)
        self.assertAlmostEqual(metrics["maximum_displacement_m"], 0.30)

    def test_reverse_motion_fails(self):
        samples = [
            Sample("observe", 0.1, (0.10, 0.0, 0.0), 0.30, 0.30),
            Sample("observe", 0.2, (0.20, 0.0, 0.0), 0.30, -0.20),
            Sample("observe", 1.0, (0.20, 0.0, 0.0), 0.00, 0.00),
        ]
        passed, reasons, _ = assess(samples, (0.0, 0.0, 0.0))
        self.assertFalse(passed)
        self.assertTrue(any("reverse" in reason for reason in reasons))

    def test_arm_flag_and_hash_are_required(self):
        with self.assertRaises(SystemExit):
            parse_args([])
        with self.assertRaises(SystemExit):
            parse_args(["--expected-native-sha256", "0" * 64])

    def test_default_receive_timeout_covers_slow_first_frame(self):
        args = parse_args(
            [
                "--expected-native-sha256",
                "0" * 64,
                "--arm-safe-native-probe",
            ]
        )
        self.assertEqual(args.recv_timeout_ms, 10_000)
        self.assertEqual(args.overall_timeout_seconds, 15.0)


if __name__ == "__main__":
    unittest.main()

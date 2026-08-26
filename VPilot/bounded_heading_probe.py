#!/usr/bin/env python3
"""Archived hash-locked heading probe; requires explicit low-level unfreezing.

Steering validation was not executed because the final startup gate failed.
Keeping this probe in source control does not imply GTA runtime validation.
"""

from __future__ import annotations

import argparse
import sys
import time
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

import zmq

from bounded_heading import (
    HARD_DISPLACEMENT_LIMIT_M,
    HARD_SPEED_LIMIT_MPS,
    HEADING_DELTA_DEGREES,
    HEADING_TOLERANCE_DEGREES,
    MAX_ABS_STEERING,
    MAX_CONTROL_SECONDS,
    MAX_THROTTLE,
    TARGET_SPEED_MPS,
    UNEXPECTED_REVERSE_MPS,
    normalize_heading_error,
)
from deepgtav.client import Client
from deepgtav.messages import Commands, Dataset, Scenario, Start, Stop
from safe_command_probe import (
    GTA_ROOT,
    ISOLATED_PROBE_ASI,
    JsonlLog,
    displacement,
    finite_float,
    port_listening,
    position_from,
    validate_native_binary,
)


NATIVE_ASI = GTA_ROOT / "DeepGTAV.asi"
START_LOCATION = (-1190.5048, 251.7492, 67.5434, 0.0)
INITIAL_SPEED_LIMIT_MPS = 0.08
MIN_FORWARD_SPEED_MPS = 0.50
MIN_DISPLACEMENT_M = 0.50
STOPPED_SPEED_MPS = 0.05


@dataclass(frozen=True)
class HeadingSample:
    phase: str
    elapsed_seconds: float
    position: tuple[float, float, float]
    speed_mps: float
    signed_longitudinal_mps: float
    commanded_throttle: float
    commanded_steering: float
    throttle_cap: float
    steering_cap: float
    start_heading_degrees: float
    target_heading_degrees: float
    current_heading_degrees: float
    heading_error_degrees: float
    native_displacement_m: float
    controller_active: bool
    safety_clamped: bool
    heading_target_reached: bool
    controller_state: str
    stop_reason: str
    throttle_injection_calls: int
    throttle_injection_accepted: int
    throttle_injection_rejected: int
    steering_injection_calls: int
    steering_injection_accepted: int
    steering_injection_rejected: int


def _finite_int(value: Any, name: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise RuntimeError(f"invalid native {name}: {value!r}")
    return value


def parse_heading_sample(
    message: dict[str, Any], phase: str, started_at: float
) -> HeadingSample:
    position = position_from(message)
    float_fields = {
        "speed_mps": finite_float(message.get("speed")),
        "signed_longitudinal_mps": finite_float(message.get("signedLongitudinalSpeed")),
        "commanded_throttle": finite_float(message.get("manualControlThrottleCommand")),
        "commanded_steering": finite_float(message.get("manualControlSteeringCommand")),
        "throttle_cap": finite_float(message.get("manualControlThrottleCap")),
        "steering_cap": finite_float(message.get("manualControlSteeringCap")),
        "start_heading_degrees": finite_float(message.get("manualControlStartHeadingDegrees")),
        "target_heading_degrees": finite_float(message.get("manualControlTargetHeadingDegrees")),
        "current_heading_degrees": finite_float(message.get("manualControlCurrentHeadingDegrees")),
        "heading_error_degrees": finite_float(message.get("manualControlHeadingErrorDegrees")),
        "native_displacement_m": finite_float(message.get("manualControlDisplacementMeters")),
    }
    bool_fields = {
        "controller_active": message.get("manualControlActive"),
        "safety_clamped": message.get("manualControlSafetyClamped"),
        "heading_target_reached": message.get("manualControlHeadingTargetReached"),
    }
    controller_state = message.get("manualControlState")
    stop_reason = message.get("manualControlStopReason")
    if (
        position is None
        or any(value is None for value in float_fields.values())
        or any(not isinstance(value, bool) for value in bool_fields.values())
        or not isinstance(controller_state, str)
        or not isinstance(stop_reason, str)
    ):
        raise RuntimeError("candidate telemetry is missing required bounded-heading fields")
    if not 0.0 <= float_fields["commanded_throttle"] <= MAX_THROTTLE + 1e-6:
        raise RuntimeError("native throttle command exceeded its cap")
    if abs(float_fields["commanded_steering"]) > MAX_ABS_STEERING + 1e-6:
        raise RuntimeError("native steering command exceeded its cap")
    if not 0.0 <= float_fields["throttle_cap"] <= MAX_THROTTLE + 1e-6:
        raise RuntimeError("invalid native throttle cap")
    if not 0.0 <= float_fields["steering_cap"] <= MAX_ABS_STEERING + 1e-6:
        raise RuntimeError("invalid native steering cap")
    if not -180.0 <= float_fields["heading_error_degrees"] < 180.0:
        raise RuntimeError("native heading error is not normalized")
    counters = {
        "throttle_injection_calls": _finite_int(message.get("manualControlThrottleInjectionCalls"), "throttle call count"),
        "throttle_injection_accepted": _finite_int(message.get("manualControlThrottleInjectionAccepted"), "throttle accepted count"),
        "throttle_injection_rejected": _finite_int(message.get("manualControlThrottleInjectionRejected"), "throttle rejected count"),
        "steering_injection_calls": _finite_int(message.get("manualControlSteeringInjectionCalls"), "steering call count"),
        "steering_injection_accepted": _finite_int(message.get("manualControlSteeringInjectionAccepted"), "steering accepted count"),
        "steering_injection_rejected": _finite_int(message.get("manualControlSteeringInjectionRejected"), "steering rejected count"),
    }
    return HeadingSample(
        phase=phase,
        elapsed_seconds=round(time.monotonic() - started_at, 3),
        position=position,
        controller_state=controller_state,
        stop_reason=stop_reason,
        **float_fields,
        **bool_fields,
        **counters,
    )


def assess_heading_run(
    samples: list[HeadingSample], origin: tuple[float, float, float]
) -> tuple[bool, list[str], dict[str, float | int | str]]:
    if not samples:
        return False, ["no telemetry samples"], {}
    active = [sample for sample in samples if sample.controller_active]
    if not active:
        return False, ["native heading controller never became active"], {}
    first = active[0]
    final = samples[-1]
    peak_speed = max(sample.speed_mps for sample in samples)
    peak_forward = max(sample.signed_longitudinal_mps for sample in samples)
    peak_reverse = min(sample.signed_longitudinal_mps for sample in samples)
    python_displacement = max(displacement(origin, sample.position) for sample in samples)
    native_displacement = max(sample.native_displacement_m for sample in samples)
    initial_abs_error = abs(first.heading_error_degrees)
    final_abs_error = abs(final.heading_error_degrees)
    minimum_abs_error = min(abs(sample.heading_error_degrees) for sample in samples)
    signed_heading_change = normalize_heading_error(
        final.current_heading_degrees - first.start_heading_degrees
    )
    left_steering_samples = sum(sample.commanded_steering > 0.02 for sample in active)
    right_steering_samples = sum(sample.commanded_steering < -0.02 for sample in active)
    reasons: list[str] = []
    if not 15.0 <= initial_abs_error <= 30.0:
        reasons.append(f"initial heading error {initial_abs_error:.2f} degrees is outside the declared small-angle range")
    if signed_heading_change < 15.0:
        reasons.append(f"leftward heading change {signed_heading_change:.2f} degrees is too small")
    if final_abs_error > HEADING_TOLERANCE_DEGREES + 0.1:
        reasons.append(f"final heading error {final_abs_error:.2f} degrees exceeds tolerance")
    if initial_abs_error - minimum_abs_error < 12.0:
        reasons.append("heading error did not decrease materially")
    if left_steering_samples < 1 or right_steering_samples:
        reasons.append("steering sign was not consistently left/positive for vehicle bias")
    if peak_forward < MIN_FORWARD_SPEED_MPS:
        reasons.append(f"peak forward speed {peak_forward:.3f} m/s is too low")
    if peak_speed > HARD_SPEED_LIMIT_MPS + 0.05:
        reasons.append(f"hard speed limit exceeded: {peak_speed:.3f} m/s")
    if peak_reverse <= UNEXPECTED_REVERSE_MPS:
        reasons.append(f"unexpected reverse motion: {peak_reverse:.3f} m/s")
    if python_displacement < MIN_DISPLACEMENT_M:
        reasons.append(f"displacement {python_displacement:.3f} m is too small to observe")
    if python_displacement > HARD_DISPLACEMENT_LIMIT_M + 0.05:
        reasons.append(f"hard displacement limit exceeded: {python_displacement:.3f} m")
    if abs(python_displacement - native_displacement) > 0.15:
        reasons.append("Python/native displacement disagreement exceeds 0.15 m")
    if final.speed_mps > STOPPED_SPEED_MPS:
        reasons.append(f"vehicle did not finish stopped: {final.speed_mps:.3f} m/s")
    if not final.safety_clamped or not final.heading_target_reached:
        reasons.append("native target-reached safety clamp was not observed")
    if final.controller_state != "clamped" or final.stop_reason != "heading_tolerance_reached":
        reasons.append(f"unexpected final native state/reason: {final.controller_state}/{final.stop_reason}")
    if final.throttle_injection_calls < 1 or final.throttle_injection_rejected:
        reasons.append("native throttle injection counts are invalid")
    if final.throttle_injection_accepted != final.throttle_injection_calls:
        reasons.append("not all native throttle injections were accepted")
    if final.steering_injection_calls < 1 or final.steering_injection_rejected:
        reasons.append("native steering injection counts are invalid")
    if final.steering_injection_accepted != final.steering_injection_calls:
        reasons.append("not all native steering injections were accepted")
    metrics: dict[str, float | int | str] = {
        "target_heading_delta_degrees": HEADING_DELTA_DEGREES,
        "initial_abs_heading_error_degrees": initial_abs_error,
        "minimum_abs_heading_error_degrees": minimum_abs_error,
        "final_abs_heading_error_degrees": final_abs_error,
        "signed_heading_change_degrees": signed_heading_change,
        "peak_speed_mps": peak_speed,
        "peak_forward_mps": peak_forward,
        "peak_reverse_mps": peak_reverse,
        "python_displacement_m": python_displacement,
        "native_displacement_m": native_displacement,
        "final_speed_mps": final.speed_mps,
        "left_positive_steering_samples": left_steering_samples,
        "right_negative_steering_samples": right_steering_samples,
        "throttle_injection_calls": final.throttle_injection_calls,
        "steering_injection_calls": final.steering_injection_calls,
        "stop_reason": final.stop_reason,
    }
    return not reasons, reasons, metrics


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--expected-native-sha256", required=True)
    parser.add_argument("--arm-bounded-heading-probe", action="store_true", required=True)
    parser.add_argument("--native-path", type=Path, default=NATIVE_ASI)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--recv-timeout-ms", type=int, default=10_000)
    parser.add_argument("--overall-timeout-seconds", type=float, default=18.0)
    parser.add_argument("--log-dir", type=Path, default=Path(__file__).with_name("logs") / "heading_control")
    args = parser.parse_args(argv)
    if not 0 < args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if args.recv_timeout_ms <= 0 or args.overall_timeout_seconds <= MAX_CONTROL_SECONDS + 5.0:
        parser.error("timeouts must cover scenario setup plus the native control window")
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    log_path = args.log_dir / f"bounded_heading_probe_{datetime.now():%Y%m%d_%H%M%S}.jsonl"
    log = JsonlLog(log_path)
    client: Client | None = None
    start_sent = False
    try:
        native_hash = validate_native_binary(args.native_path, args.expected_native_sha256, ISOLATED_PROBE_ASI)
        if not port_listening(args.host, args.port):
            raise ConnectionError(f"DeepGTAV is not listening on {args.host}:{args.port}")
        log.event(
            "preflight_passed",
            native_path=str(args.native_path),
            native_sha256=native_hash,
            controller="gta_truth_bounded_heading",
            sensor_driven_control=False,
            target_heading_delta_degrees=HEADING_DELTA_DEGREES,
            heading_tolerance_degrees=HEADING_TOLERANCE_DEGREES,
            target_speed_mps=TARGET_SPEED_MPS,
            maximum_throttle=MAX_THROTTLE,
            maximum_abs_steering=MAX_ABS_STEERING,
            maximum_speed_mps=HARD_SPEED_LIMIT_MPS,
            maximum_displacement_m=HARD_DISPLACEMENT_LIMIT_M,
            maximum_control_seconds=MAX_CONTROL_SECONDS,
            unexpected_reverse_mps=UNEXPECTED_REVERSE_MPS,
            control_72_used=False,
            one_live_run_stop_condition=True,
        )

        client = Client(ip=args.host, port=args.port)
        client.socket.setsockopt(zmq.RCVTIMEO, args.recv_timeout_ms)
        client.socket.setsockopt(zmq.SNDTIMEO, 2000)
        client.socket.setsockopt(zmq.LINGER, 0)
        scenario = Scenario(location=list(START_LOCATION), drivingMode=[-3, 0.0])
        dataset = Dataset(rate=10.0, location=True, speed=True, frame=[1920, 1080])
        client.sendMessage(Start(scenario=scenario, dataset=dataset))
        start_sent = True
        started_at = time.monotonic()
        deadline = started_at + args.overall_timeout_seconds

        settled: list[HeadingSample] = []
        while len(settled) < 3:
            if time.monotonic() >= deadline:
                raise TimeoutError("vehicle did not settle before the overall deadline")
            sample = parse_heading_sample(client.recvMessage(), "settle", started_at)
            log.event("sample", **asdict(sample))
            if sample.speed_mps <= INITIAL_SPEED_LIMIT_MPS and abs(sample.signed_longitudinal_mps) <= INITIAL_SPEED_LIMIT_MPS:
                settled.append(sample)
            else:
                settled.clear()
        origin = settled[-1].position

        # Exactly one non-neutral message arms the native throttle/heading loop.
        client.sendMessage(Commands(throttle=MAX_THROTTLE, brake=0.0, steering=MAX_ABS_STEERING))
        log.event(
            "heading_loop_armed",
            origin_position=origin,
            throttle_cap=MAX_THROTTLE,
            steering_cap=MAX_ABS_STEERING,
            brake=0.0,
        )

        samples: list[HeadingSample] = []
        stopped_after_clamp = 0
        while time.monotonic() < deadline:
            sample = parse_heading_sample(client.recvMessage(), "observe", started_at)
            samples.append(sample)
            log.event("sample", origin_position=origin, **asdict(sample))
            if sample.safety_clamped and sample.speed_mps <= STOPPED_SPEED_MPS:
                stopped_after_clamp += 1
            else:
                stopped_after_clamp = 0
            if stopped_after_clamp >= 3:
                break
        else:
            raise TimeoutError("native heading controller did not finish with three stopped clamp samples")

        passed, reasons, metrics = assess_heading_run(samples, origin)
        log.event("run_result", status="PASS" if passed else "FAIL", reasons=reasons, **metrics)
        return 0 if passed else 2
    except KeyboardInterrupt:
        log.event("run_error", error="interrupted")
        return 130
    except Exception as exc:
        log.event("run_error", error=f"{type(exc).__name__}: {exc}")
        return 1
    finally:
        if client is not None and start_sent:
            try:
                client.sendMessage(Stop())
                log.event("scenario_stop_sent")
            except Exception as exc:
                log.event("stop_error", error=f"{type(exc).__name__}: {exc}")
        if client is not None:
            client.close()
        log.close()


if __name__ == "__main__":
    sys.exit(main())

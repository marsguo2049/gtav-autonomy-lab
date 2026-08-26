#!/usr/bin/env python3
"""Hash-locked validation of the bounded native low-speed controller.

The Python side sends exactly one positive accelerator-cap command and never
sends control 72 (brake/reverse) or steering. The matching native candidate
owns the per-frame speed feedback, the three-second control window, and the
independent speed-zero plus handbrake stop.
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
THROTTLE_CAP = 0.50
TARGET_SPEED_MPS = 1.00
INITIAL_SPEED_LIMIT_MPS = 0.08
MIN_FORWARD_SPEED_MPS = 0.70
MIN_DISPLACEMENT_M = 0.50
HARD_SPEED_LIMIT_MPS = 1.50
UNEXPECTED_REVERSE_MPS = -0.15
MOTION_SEEN_MPS = 0.05
STOPPED_SPEED_MPS = 0.05


@dataclass(frozen=True)
class ClosedLoopSample:
    phase: str
    elapsed_seconds: float
    position: tuple[float, float, float]
    speed_mps: float
    signed_longitudinal_mps: float
    commanded_throttle: float
    controller_target_speed_mps: float
    controller_throttle_cap: float
    controller_active: bool
    safety_clamped: bool


def parse_closed_loop_sample(
    message: dict[str, Any], phase: str, started_at: float
) -> ClosedLoopSample:
    position = position_from(message)
    speed = finite_float(message.get("speed"))
    signed_speed = finite_float(message.get("signedLongitudinalSpeed"))
    commanded_throttle = finite_float(message.get("manualControlThrottleCommand"))
    target_speed = finite_float(message.get("manualControlTargetSpeed"))
    throttle_cap = finite_float(message.get("manualControlThrottleCap"))
    controller_active = message.get("manualControlActive")
    safety_clamped = message.get("manualControlSafetyClamped")
    if (
        position is None
        or speed is None
        or signed_speed is None
        or commanded_throttle is None
        or target_speed is None
        or throttle_cap is None
        or not isinstance(controller_active, bool)
        or not isinstance(safety_clamped, bool)
    ):
        raise RuntimeError(
            "candidate telemetry is missing required motion or native-controller fields"
        )
    if not 0.0 <= commanded_throttle <= THROTTLE_CAP:
        raise RuntimeError(f"invalid native throttle command: {commanded_throttle}")
    if not 0.0 <= throttle_cap <= THROTTLE_CAP:
        raise RuntimeError(f"invalid native throttle cap: {throttle_cap}")
    return ClosedLoopSample(
        phase=phase,
        elapsed_seconds=round(time.monotonic() - started_at, 3),
        position=position,
        speed_mps=speed,
        signed_longitudinal_mps=signed_speed,
        commanded_throttle=commanded_throttle,
        controller_target_speed_mps=target_speed,
        controller_throttle_cap=throttle_cap,
        controller_active=controller_active,
        safety_clamped=safety_clamped,
    )


def assess_closed_loop(
    samples: list[ClosedLoopSample], origin: tuple[float, float, float]
) -> tuple[bool, list[str], dict[str, float | int]]:
    if not samples:
        return False, ["no telemetry samples"], {}
    peak_speed = max(sample.speed_mps for sample in samples)
    peak_forward = max(sample.signed_longitudinal_mps for sample in samples)
    peak_reverse = min(sample.signed_longitudinal_mps for sample in samples)
    maximum_displacement = max(displacement(origin, sample.position) for sample in samples)
    final_speed = samples[-1].speed_mps
    peak_commanded_throttle = max(sample.commanded_throttle for sample in samples)
    active_samples = sum(sample.controller_active for sample in samples)
    reduced_throttle_samples = sum(
        sample.controller_active
        and 0.0 < sample.commanded_throttle < THROTTLE_CAP - 0.01
        for sample in samples
    )
    safety_clamp_samples = sum(sample.safety_clamped for sample in samples)
    in_target_band = sum(
        0.70 * TARGET_SPEED_MPS
        <= sample.signed_longitudinal_mps
        <= 1.20 * TARGET_SPEED_MPS
        for sample in samples
    )
    reasons: list[str] = []
    if peak_forward < MIN_FORWARD_SPEED_MPS:
        reasons.append(f"peak forward speed {peak_forward:.3f} m/s is too low")
    if maximum_displacement < MIN_DISPLACEMENT_M:
        reasons.append(f"displacement {maximum_displacement:.3f} m is too low")
    if in_target_band < 1:
        reasons.append("no telemetry sample entered the target-speed band")
    if peak_speed > HARD_SPEED_LIMIT_MPS + 0.05:
        reasons.append(f"hard speed limit exceeded: {peak_speed:.3f} m/s")
    if peak_reverse <= UNEXPECTED_REVERSE_MPS:
        reasons.append(f"unexpected reverse motion: {peak_reverse:.3f} m/s")
    if final_speed > STOPPED_SPEED_MPS:
        reasons.append(f"vehicle did not finish stopped: {final_speed:.3f} m/s")
    if active_samples < 1:
        reasons.append("native controller never reported an active sample")
    if reduced_throttle_samples < 1:
        reasons.append("native controller never reported feedback-reduced throttle")
    if safety_clamp_samples < 1:
        reasons.append("native controller never reported its independent safety clamp")
    metrics: dict[str, float | int] = {
        "target_speed_mps": TARGET_SPEED_MPS,
        "peak_speed_mps": peak_speed,
        "peak_forward_mps": peak_forward,
        "peak_reverse_mps": peak_reverse,
        "maximum_displacement_m": maximum_displacement,
        "target_band_samples": in_target_band,
        "final_speed_mps": final_speed,
        "peak_commanded_throttle": peak_commanded_throttle,
        "controller_active_samples": active_samples,
        "feedback_reduced_throttle_samples": reduced_throttle_samples,
        "safety_clamp_samples": safety_clamp_samples,
    }
    return not reasons, reasons, metrics


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--expected-native-sha256", required=True)
    parser.add_argument("--arm-safe-closed-loop-probe", action="store_true", required=True)
    parser.add_argument("--native-path", type=Path, default=NATIVE_ASI)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--recv-timeout-ms", type=int, default=10_000)
    parser.add_argument("--overall-timeout-seconds", type=float, default=15.0)
    parser.add_argument(
        "--log-dir",
        type=Path,
        default=Path(__file__).with_name("logs") / "manual_control",
    )
    args = parser.parse_args(argv)
    if not 0 < args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if args.recv_timeout_ms <= 0 or args.overall_timeout_seconds <= 5.0:
        parser.error("timeouts must be positive and the overall timeout must exceed 5 seconds")
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    log_path = args.log_dir / f"safe_closed_loop_probe_{datetime.now():%Y%m%d_%H%M%S}.jsonl"
    log = JsonlLog(log_path)
    client: Client | None = None
    start_sent = False
    try:
        native_hash = validate_native_binary(
            args.native_path, args.expected_native_sha256, ISOLATED_PROBE_ASI
        )
        if not port_listening(args.host, args.port):
            raise ConnectionError(f"DeepGTAV is not listening on {args.host}:{args.port}")
        log.event(
            "preflight_passed",
            native_path=str(args.native_path),
            native_sha256=native_hash,
            target_speed_mps=TARGET_SPEED_MPS,
            throttle_cap=THROTTLE_CAP,
            brake_control_used=False,
            steering_control_used=False,
        )

        client = Client(ip=args.host, port=args.port)
        client.socket.setsockopt(zmq.RCVTIMEO, args.recv_timeout_ms)
        client.socket.setsockopt(zmq.SNDTIMEO, 2000)
        client.socket.setsockopt(zmq.LINGER, 0)
        scenario = Scenario(location=list(START_LOCATION), drivingMode=[-1, 0.0])
        dataset = Dataset(
            rate=10.0,
            location=True,
            speed=True,
            frame=[1920, 1080],
        )
        client.sendMessage(Start(scenario=scenario, dataset=dataset))
        start_sent = True
        started_at = time.monotonic()
        deadline = started_at + args.overall_timeout_seconds

        settled: list[ClosedLoopSample] = []
        while len(settled) < 3:
            if time.monotonic() >= deadline:
                raise TimeoutError("vehicle did not settle before the overall deadline")
            sample = parse_closed_loop_sample(client.recvMessage(), "settle", started_at)
            log.event("sample", **asdict(sample))
            if (
                sample.speed_mps <= INITIAL_SPEED_LIMIT_MPS
                and abs(sample.signed_longitudinal_mps) <= INITIAL_SPEED_LIMIT_MPS
            ):
                settled.append(sample)
            else:
                settled.clear()
        origin = settled[-1].position

        # Exactly one non-neutral command arms the native controller. Python
        # never streams actuation, brake/reverse, or steering in this probe.
        client.sendMessage(
            Commands(throttle=THROTTLE_CAP, brake=0.0, steering=0.0)
        )
        log.event(
            "closed_loop_armed",
            target_speed_mps=TARGET_SPEED_MPS,
            throttle_cap=THROTTLE_CAP,
            brake=0.0,
            steering=0.0,
        )

        samples: list[ClosedLoopSample] = []
        motion_seen = False
        stopped_after_motion = 0
        while time.monotonic() < deadline:
            sample = parse_closed_loop_sample(client.recvMessage(), "observe", started_at)
            samples.append(sample)
            log.event("sample", **asdict(sample))
            motion_seen = motion_seen or (
                sample.signed_longitudinal_mps >= MOTION_SEEN_MPS
                or displacement(origin, sample.position) >= 0.03
            )
            if motion_seen and sample.speed_mps <= STOPPED_SPEED_MPS:
                stopped_after_motion += 1
            else:
                stopped_after_motion = 0
            if stopped_after_motion >= 3:
                break
        else:
            raise TimeoutError("bounded native controller did not finish with three stopped samples")

        passed, reasons, metrics = assess_closed_loop(samples, origin)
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

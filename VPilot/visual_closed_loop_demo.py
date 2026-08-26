#!/usr/bin/env python3
"""Attended, hash-locked visual demonstration of bounded longitudinal control.

This is deliberately separate from the 1 m/s validation probe. It requests
DeepGTAV driving mode -2, drains telemetry during a visible countdown, sends
one accelerator-cap command, and waits for the native independent stop.
It never sends brake/reverse control 72 or steering.
"""

from __future__ import annotations

import argparse
import sys
import time
from dataclasses import asdict
from datetime import datetime
from pathlib import Path

import zmq

from deepgtav.client import Client
from deepgtav.messages import Commands, Dataset, Scenario, Start, Stop
from safe_closed_loop_probe import (
    ClosedLoopSample,
    INITIAL_SPEED_LIMIT_MPS,
    MOTION_SEEN_MPS,
    NATIVE_ASI,
    START_LOCATION,
    STOPPED_SPEED_MPS,
    parse_closed_loop_sample,
)
from safe_command_probe import (
    ISOLATED_PROBE_ASI,
    JsonlLog,
    displacement,
    port_listening,
    validate_native_binary,
)


THROTTLE_CAP = 0.50
TARGET_SPEED_MPS = 2.00
MIN_FORWARD_SPEED_MPS = 1.20
MIN_DISPLACEMENT_M = 3.00
HARD_SPEED_LIMIT_MPS = 2.50
HARD_DISPLACEMENT_LIMIT_M = 8.00
UNEXPECTED_REVERSE_MPS = -0.15


def assess_visual_demo(
    samples: list[ClosedLoopSample], origin: tuple[float, float, float]
) -> tuple[bool, list[str], dict[str, float | int]]:
    if not samples:
        return False, ["no telemetry samples"], {}
    peak_speed = max(sample.speed_mps for sample in samples)
    peak_forward = max(sample.signed_longitudinal_mps for sample in samples)
    peak_reverse = min(sample.signed_longitudinal_mps for sample in samples)
    maximum_displacement = max(displacement(origin, sample.position) for sample in samples)
    final_speed = samples[-1].speed_mps
    active_samples = sum(sample.controller_active for sample in samples)
    reduced_throttle_samples = sum(
        sample.controller_active
        and 0.0 < sample.commanded_throttle < THROTTLE_CAP - 0.01
        for sample in samples
    )
    safety_clamp_samples = sum(sample.safety_clamped for sample in samples)
    reasons: list[str] = []
    if peak_forward < MIN_FORWARD_SPEED_MPS:
        reasons.append(f"peak forward speed {peak_forward:.3f} m/s is too low")
    if maximum_displacement < MIN_DISPLACEMENT_M:
        reasons.append(f"displacement {maximum_displacement:.3f} m is too low")
    if peak_speed > HARD_SPEED_LIMIT_MPS + 0.05:
        reasons.append(f"hard speed limit exceeded: {peak_speed:.3f} m/s")
    if maximum_displacement > HARD_DISPLACEMENT_LIMIT_M + 0.25:
        reasons.append(f"hard displacement limit exceeded: {maximum_displacement:.3f} m")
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
    return not reasons, reasons, {
        "target_speed_mps": TARGET_SPEED_MPS,
        "peak_speed_mps": peak_speed,
        "peak_forward_mps": peak_forward,
        "peak_reverse_mps": peak_reverse,
        "maximum_displacement_m": maximum_displacement,
        "final_speed_mps": final_speed,
        "controller_active_samples": active_samples,
        "feedback_reduced_throttle_samples": reduced_throttle_samples,
        "safety_clamp_samples": safety_clamp_samples,
    }


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--expected-native-sha256", required=True)
    parser.add_argument("--arm-visual-demo", action="store_true", required=True)
    parser.add_argument("--native-path", type=Path, default=NATIVE_ASI)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--recv-timeout-ms", type=int, default=10_000)
    parser.add_argument("--overall-timeout-seconds", type=float, default=25.0)
    parser.add_argument("--countdown-seconds", type=float, default=5.0)
    parser.add_argument(
        "--log-dir",
        type=Path,
        default=Path(__file__).with_name("logs") / "manual_control",
    )
    args = parser.parse_args(argv)
    if not 0 < args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if args.recv_timeout_ms <= 0 or args.overall_timeout_seconds <= 12.0:
        parser.error("timeouts must cover scenario setup, countdown, control and stop")
    if not 3.0 <= args.countdown_seconds <= 10.0:
        parser.error("--countdown-seconds must be between 3 and 10")
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    log_path = args.log_dir / f"visual_closed_loop_demo_{datetime.now():%Y%m%d_%H%M%S}.jsonl"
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
            profile="visual_demo",
            target_speed_mps=TARGET_SPEED_MPS,
            hard_speed_limit_mps=HARD_SPEED_LIMIT_MPS,
            hard_displacement_limit_m=HARD_DISPLACEMENT_LIMIT_M,
            countdown_seconds=args.countdown_seconds,
            brake_control_used=False,
            steering_control_used=False,
        )

        client = Client(ip=args.host, port=args.port)
        client.socket.setsockopt(zmq.RCVTIMEO, args.recv_timeout_ms)
        client.socket.setsockopt(zmq.SNDTIMEO, 2000)
        client.socket.setsockopt(zmq.LINGER, 0)
        scenario = Scenario(location=list(START_LOCATION), drivingMode=[-2, 0.0])
        dataset = Dataset(rate=10.0, location=True, speed=True, frame=[1920, 1080])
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

        countdown_end = time.monotonic() + args.countdown_seconds
        log.event("visual_countdown_started", seconds=args.countdown_seconds)
        while time.monotonic() < countdown_end:
            sample = parse_closed_loop_sample(client.recvMessage(), "countdown", started_at)
            log.event("sample", **asdict(sample))
            if (
                sample.speed_mps > INITIAL_SPEED_LIMIT_MPS
                or abs(sample.signed_longitudinal_mps) > INITIAL_SPEED_LIMIT_MPS
            ):
                raise RuntimeError("vehicle moved during the visual countdown")

        client.sendMessage(Commands(throttle=THROTTLE_CAP, brake=0.0, steering=0.0))
        log.event(
            "visual_demo_armed",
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
            raise TimeoutError("visual demo did not finish with three stopped samples")

        passed, reasons, metrics = assess_visual_demo(samples, origin)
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

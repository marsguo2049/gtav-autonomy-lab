#!/usr/bin/env python3
"""Historical external-control probe, safety-locked after live validation.

Do not treat GTA's INPUT_VEH_BRAKE control as a state-independent brake. Live
testing on GTA V Legacy 1.0.3586 showed that value 1.0 accelerates the vehicle
in reverse from a standstill. The old automatic-stop and exception paths were
therefore unsafe. ``main`` refuses live execution until a direction-aware stop
primitive and signed longitudinal-speed telemetry are implemented.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
import uuid
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

import zmq
import psutil

from deepgtav.client import Client
from deepgtav.messages import Commands, Dataset, Scenario, Start, Stop


DEFAULT_START = (-1190.5048, 251.7492, 67.5434)
HARD_MAX_THROTTLE = 0.25
HARD_MAX_STEERING = 0.25
HARD_MAX_PULSE_SECONDS = 3.0
SAFETY_LOCK_REASON = (
    "live actuator probe disabled: GTA control 72 acts as reverse drive at "
    "a standstill; implement direction-aware stopping before re-enabling"
)


def timestamp() -> str:
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


def finite_float(value: Any) -> float | None:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


def control_feedback(value: Any, *, signed: bool = False) -> float | None:
    result = finite_float(value)
    lower = -1.0 if signed else 0.0
    if result is None or not lower <= result <= 1.0:
        return None
    return result


def position_from(message: dict[str, Any]) -> tuple[float, float, float] | None:
    location = message.get("location")
    if not isinstance(location, (list, tuple)) or len(location) < 3:
        return None
    values = tuple(finite_float(item) for item in location[:3])
    if any(item is None for item in values):
        return None
    return values  # type: ignore[return-value]


def distance(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.dist(a, b)


@dataclass(frozen=True)
class ProbeSample:
    phase: str
    elapsed_seconds: float
    position: tuple[float, float, float]
    speed_mps: float
    throttle_feedback: float | None
    brake_feedback: float | None
    steering_feedback: float | None
    yaw_rate: float | None


@dataclass(frozen=True)
class ProbeAssessment:
    passed: bool
    reasons: tuple[str, ...]
    samples: int
    distance_m: float
    peak_speed_mps: float
    final_speed_mps: float
    peak_abs_throttle_feedback: float | None
    peak_abs_brake_feedback: float | None
    peak_abs_steering_feedback: float | None


def assess_probe(
    samples: list[ProbeSample],
    mode: str,
    minimum_movement_m: float,
    minimum_peak_speed_mps: float,
    stopped_speed_mps: float,
    minimum_feedback: float,
) -> ProbeAssessment:
    reasons: list[str] = []
    if not samples:
        return ProbeAssessment(
            passed=False,
            reasons=("no telemetry samples",),
            samples=0,
            distance_m=0.0,
            peak_speed_mps=0.0,
            final_speed_mps=math.inf,
            peak_abs_throttle_feedback=None,
            peak_abs_brake_feedback=None,
            peak_abs_steering_feedback=None,
        )

    travelled = sum(
        distance(previous.position, current.position)
        for previous, current in zip(samples, samples[1:])
    )
    peak_speed = max(sample.speed_mps for sample in samples)
    final_speed = samples[-1].speed_mps

    def peak_feedback(field: str) -> float | None:
        values = [
            abs(value)
            for sample in samples
            if (value := getattr(sample, field)) is not None
        ]
        return max(values) if values else None

    peak_throttle = peak_feedback("throttle_feedback")
    peak_brake = peak_feedback("brake_feedback")
    peak_steering = peak_feedback("steering_feedback")

    if travelled < minimum_movement_m:
        reasons.append(
            f"movement {travelled:.3f} m is below {minimum_movement_m:.3f} m"
        )
    if peak_speed < minimum_peak_speed_mps:
        reasons.append(
            f"peak speed {peak_speed:.3f} m/s is below "
            f"{minimum_peak_speed_mps:.3f} m/s"
        )
    if final_speed > stopped_speed_mps:
        reasons.append(
            f"final speed {final_speed:.3f} m/s exceeds "
            f"{stopped_speed_mps:.3f} m/s"
        )
    if mode.startswith("steering") and (
        peak_steering is None or peak_steering < minimum_feedback
    ):
        reasons.append("steering actuator feedback was not observed")

    return ProbeAssessment(
        passed=not reasons,
        reasons=tuple(reasons),
        samples=len(samples),
        distance_m=travelled,
        peak_speed_mps=peak_speed,
        final_speed_mps=final_speed,
        peak_abs_throttle_feedback=peak_throttle,
        peak_abs_brake_feedback=peak_brake,
        peak_abs_steering_feedback=peak_steering,
    )


class JsonlLog:
    def __init__(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path = path
        self._handle = path.open("x", encoding="utf-8", buffering=1)

    def event(self, name: str, **fields: Any) -> None:
        record = {"event": name, "timestamp": timestamp(), **fields}
        line = json.dumps(record, ensure_ascii=False, separators=(",", ":"))
        self._handle.write(line + "\n")
        print(line, flush=True)

    def close(self) -> None:
        self._handle.close()


def port_listening(host: str, port: int) -> bool:
    expected_hosts = {host}
    if host == "localhost":
        expected_hosts.update({"127.0.0.1", "::1"})
    for connection in psutil.net_connections(kind="tcp"):
        if connection.status != psutil.CONN_LISTEN or not connection.laddr:
            continue
        if connection.laddr.port != port:
            continue
        if connection.laddr.ip in expected_hosts or connection.laddr.ip in {
            "0.0.0.0",
            "::",
        }:
            return True
    return False


def send_control(client: Client, throttle: float, brake: float, steering: float) -> None:
    client.sendMessage(
        Commands(
            throttle=float(throttle),
            brake=float(brake),
            steering=float(steering),
        )
    )


def receive_sample(
    client: Client,
    phase: str,
    started_at: float,
) -> ProbeSample:
    message = client.recvMessage()
    position = position_from(message)
    speed = finite_float(message.get("speed"))
    if position is None or speed is None:
        raise RuntimeError("telemetry is missing a valid location or speed")
    return ProbeSample(
        phase=phase,
        elapsed_seconds=round(time.monotonic() - started_at, 3),
        position=position,
        speed_mps=speed,
        throttle_feedback=control_feedback(message.get("throttle")),
        brake_feedback=control_feedback(message.get("brake")),
        steering_feedback=control_feedback(message.get("steering"), signed=True),
        yaw_rate=finite_float(message.get("yawRate")),
    )


def run_phase(
    client: Client,
    log: JsonlLog,
    samples: list[ProbeSample],
    phase: str,
    duration_seconds: float,
    command: tuple[float, float, float],
    run_started_at: float,
    overall_deadline: float,
) -> None:
    phase_deadline = time.monotonic() + duration_seconds
    log.event(
        "phase_started",
        phase=phase,
        duration_seconds=duration_seconds,
        command={"throttle": command[0], "brake": command[1], "steering": command[2]},
    )
    while time.monotonic() < phase_deadline:
        if time.monotonic() >= overall_deadline:
            raise TimeoutError("overall probe deadline exceeded")
        send_control(client, *command)
        sample = receive_sample(client, phase, run_started_at)
        samples.append(sample)
        log.event("sample", **asdict(sample))


def brake_to_stop(
    client: Client,
    log: JsonlLog,
    samples: list[ProbeSample],
    run_started_at: float,
    timeout_seconds: float,
    stopped_speed_mps: float,
    overall_deadline: float,
) -> None:
    deadline = time.monotonic() + timeout_seconds
    consecutive_stopped = 0
    log.event(
        "phase_started",
        phase="brake",
        duration_seconds=timeout_seconds,
        command={"throttle": 0.0, "brake": 1.0, "steering": 0.0},
    )
    while time.monotonic() < deadline:
        if time.monotonic() >= overall_deadline:
            raise TimeoutError("overall probe deadline exceeded while braking")
        send_control(client, 0.0, 1.0, 0.0)
        sample = receive_sample(client, "brake", run_started_at)
        samples.append(sample)
        log.event("sample", **asdict(sample))
        consecutive_stopped = (
            consecutive_stopped + 1
            if sample.speed_mps <= stopped_speed_mps
            else 0
        )
        if consecutive_stopped >= 3:
            return
    raise TimeoutError(
        f"vehicle did not stop below {stopped_speed_mps:.2f} m/s within "
        f"{timeout_seconds:.1f} s"
    )


def best_effort_brake(client: Client | None) -> None:
    if client is None:
        return
    for _ in range(8):
        try:
            send_control(client, 0.0, 1.0, 0.0)
        except Exception:
            break
        time.sleep(0.05)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Low-speed external actuator probe. It validates DeepGTAV Commands; "
            "it is not a sensor-driven autonomous-driving policy."
        )
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument(
        "--mode",
        choices=("longitudinal", "steering-left", "steering-right"),
        default="longitudinal",
    )
    parser.add_argument("--start-x", type=float, default=DEFAULT_START[0])
    parser.add_argument("--start-y", type=float, default=DEFAULT_START[1])
    parser.add_argument("--start-z", type=float, default=DEFAULT_START[2])
    parser.add_argument("--rate", type=float, default=5.0)
    parser.add_argument("--throttle", type=float, default=0.18)
    parser.add_argument("--steering", type=float, default=0.15)
    parser.add_argument("--settle-seconds", type=float, default=1.5)
    parser.add_argument(
        "--neutral-settle",
        action="store_true",
        help=(
            "Diagnostic only: settle with zero brake instead of full brake. "
            "The final stop phase still applies full braking."
        ),
    )
    parser.add_argument("--pulse-seconds", type=float, default=1.5)
    parser.add_argument("--brake-timeout-seconds", type=float, default=6.0)
    parser.add_argument("--overall-timeout-seconds", type=float, default=20.0)
    parser.add_argument("--stopped-speed", type=float, default=0.35)
    parser.add_argument("--minimum-movement", type=float, default=0.5)
    parser.add_argument("--minimum-peak-speed", type=float, default=0.5)
    parser.add_argument("--minimum-feedback", type=float, default=0.03)
    parser.add_argument("--recv-timeout-ms", type=int, default=5_000)
    parser.add_argument("--send-timeout-ms", type=int, default=2_000)
    parser.add_argument(
        "--log-dir",
        type=Path,
        default=Path(__file__).with_name("logs") / "manual_control",
    )
    args = parser.parse_args(argv)

    if not (0 < args.port <= 65535):
        parser.error("--port must be between 1 and 65535")
    if not (0 < args.rate <= 10.0):
        parser.error("--rate must be in (0, 10]")
    if not (0 < args.throttle <= HARD_MAX_THROTTLE):
        parser.error(f"--throttle must be in (0, {HARD_MAX_THROTTLE}]")
    if not (0 < args.steering <= HARD_MAX_STEERING):
        parser.error(f"--steering must be in (0, {HARD_MAX_STEERING}]")
    if not (0 < args.pulse_seconds <= HARD_MAX_PULSE_SECONDS):
        parser.error(
            f"--pulse-seconds must be in (0, {HARD_MAX_PULSE_SECONDS}]"
        )
    for name in (
        "settle_seconds",
        "brake_timeout_seconds",
        "overall_timeout_seconds",
        "stopped_speed",
        "minimum_movement",
        "minimum_peak_speed",
        "minimum_feedback",
    ):
        if getattr(args, name) <= 0:
            parser.error(f"--{name.replace('_', '-')} must be positive")
    if args.overall_timeout_seconds <= (
        args.settle_seconds + args.pulse_seconds
    ):
        parser.error("--overall-timeout-seconds is too short for the phases")
    if args.recv_timeout_ms <= 0 or args.send_timeout_ms <= 0:
        parser.error("socket timeouts must be positive")
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    print(f"SAFETY LOCK: {SAFETY_LOCK_REASON}", file=sys.stderr)
    return 3

    # Retained temporarily as evidence of the pre-lock experiment. This code
    # is unreachable until the stop primitive is redesigned and reviewed.
    suffix = uuid.uuid4().hex[:8]
    log_path = args.log_dir / (
        f"manual_control_{datetime.now():%Y%m%d_%H%M%S}_{os.getpid()}_{suffix}.jsonl"
    )
    log = JsonlLog(log_path)
    client: Client | None = None
    start_sent = False
    samples: list[ProbeSample] = []
    exit_code = 1

    steering = 0.0
    if args.mode == "steering-left":
        steering = -args.steering
    elif args.mode == "steering-right":
        steering = args.steering
    pulse_throttle = args.throttle if args.mode == "longitudinal" else min(
        args.throttle, 0.12
    )

    log.event(
        "run_config",
        mode=args.mode,
        control="external_commands",
        sensor_driven_control=False,
        start_position=[args.start_x, args.start_y, args.start_z],
        rate=args.rate,
        pulse={
            "throttle": pulse_throttle,
            "brake": 0.0,
            "steering": steering,
            "seconds": args.pulse_seconds,
        },
        settle_brake=0.0 if args.neutral_settle else 1.0,
        hard_limits={
            "maximum_throttle": HARD_MAX_THROTTLE,
            "maximum_abs_steering": HARD_MAX_STEERING,
            "maximum_pulse_seconds": HARD_MAX_PULSE_SECONDS,
        },
        native_command_watchdog="external_binary_dependent",
        log_path=str(log_path),
    )

    try:
        if not port_listening(args.host, args.port):
            raise ConnectionError(f"DeepGTAV is not listening on {args.host}:{args.port}")

        client = Client(ip=args.host, port=args.port)
        client.socket.setsockopt(zmq.RCVTIMEO, args.recv_timeout_ms)
        client.socket.setsockopt(zmq.SNDTIMEO, args.send_timeout_ms)
        client.socket.setsockopt(zmq.LINGER, 0)

        dataset = Dataset(
            rate=args.rate,
            frame=[1920, 1080],
            screenResolution=[1920, 1080],
            location=True,
            time=True,
            speed=True,
            yawRate=True,
            throttle=True,
            brake=True,
            steering=True,
        )
        scenario = Scenario(
            location=[args.start_x, args.start_y, args.start_z, 0.0],
            drivingMode=[-1, 0.0],
        )
        client.sendMessage(Start(scenario=scenario, dataset=dataset))
        start_sent = True
        run_started_at = time.monotonic()
        overall_deadline = run_started_at + args.overall_timeout_seconds
        log.event("scenario_started", driving_mode=-1)

        run_phase(
            client,
            log,
            samples,
            "settle",
            args.settle_seconds,
            (0.0, 0.0 if args.neutral_settle else 1.0, 0.0),
            run_started_at,
            overall_deadline,
        )
        run_phase(
            client,
            log,
            samples,
            "pulse",
            args.pulse_seconds,
            (pulse_throttle, 0.0, steering),
            run_started_at,
            overall_deadline,
        )
        brake_to_stop(
            client,
            log,
            samples,
            run_started_at,
            args.brake_timeout_seconds,
            args.stopped_speed,
            overall_deadline,
        )
        assessment = assess_probe(
            samples,
            args.mode,
            args.minimum_movement,
            args.minimum_peak_speed,
            args.stopped_speed,
            args.minimum_feedback,
        )
        log.event("run_result", status="PASS" if assessment.passed else "FAIL", **asdict(assessment))
        exit_code = 0 if assessment.passed else 2
    except KeyboardInterrupt:
        log.event("run_error", error="interrupted")
        exit_code = 130
    except Exception as exc:
        log.event("run_error", error=f"{type(exc).__name__}: {exc}")
        exit_code = 1
    finally:
        best_effort_brake(client)
        if client is not None and start_sent:
            try:
                client.sendMessage(Stop())
                log.event("scenario_stopped")
            except Exception as exc:
                log.event("stop_error", error=f"{type(exc).__name__}: {exc}")
        if client is not None:
            client.close()
        log.close()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""One-shot, hash-locked test of Python -> ZeroMQ -> DeepGTAV actuation.

This diagnostic is deliberately narrower than a driving controller. It sends
one 0.50 throttle command and never sends brake/reverse or steering. The
matching native candidate limits the pulse to 300 ms and then stops the
vehicle with an independent speed clamp plus handbrake.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
import time
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

import psutil
import zmq

from deepgtav.client import Client
from deepgtav.messages import Commands, Dataset, Scenario, Start, Stop


GTA_ROOT = Path(
    os.environ.get(
        "GTAV_INSTALL_DIR",
        r"C:\Program Files (x86)\Steam\steamapps\common\Grand Theft Auto V",
    )
)
NATIVE_ASI = GTA_ROOT / "DeepGTAV.asi"
ISOLATED_PROBE_ASI = GTA_ROOT / "ActuatorProbe.asi"
START_LOCATION = (-1190.5048, 251.7492, 67.5434, 0.0)
THROTTLE = 0.50
INITIAL_SPEED_LIMIT_MPS = 0.08
HARD_SPEED_LIMIT_MPS = 1.50
UNEXPECTED_REVERSE_MPS = -0.15
MIN_FORWARD_SPEED_MPS = 0.25
MIN_DISPLACEMENT_M = 0.08
STOPPED_SPEED_MPS = 0.05


def finite_float(value: Any) -> float | None:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


def position_from(message: dict[str, Any]) -> tuple[float, float, float] | None:
    value = message.get("location")
    if not isinstance(value, (list, tuple)) or len(value) < 3:
        return None
    result = tuple(finite_float(item) for item in value[:3])
    if any(item is None for item in result):
        return None
    return result  # type: ignore[return-value]


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest().upper()


def validate_native_binary(
    native_path: Path,
    expected_sha256: str,
    isolated_probe_path: Path = ISOLATED_PROBE_ASI,
) -> str:
    expected = expected_sha256.strip().upper()
    if len(expected) != 64 or any(ch not in "0123456789ABCDEF" for ch in expected):
        raise ValueError("expected native SHA256 must contain exactly 64 hex characters")
    if isolated_probe_path.exists():
        raise RuntimeError(f"isolated actuator probe is still installed: {isolated_probe_path}")
    if not native_path.is_file():
        raise FileNotFoundError(f"DeepGTAV candidate not found: {native_path}")
    actual = sha256_file(native_path)
    if actual != expected:
        raise RuntimeError(
            f"DeepGTAV.asi hash mismatch: expected {expected}, found {actual}"
        )
    return actual


def port_listening(host: str, port: int) -> bool:
    expected_hosts = {host, "0.0.0.0", "::"}
    if host == "localhost":
        expected_hosts.update({"127.0.0.1", "::1"})
    for connection in psutil.net_connections(kind="tcp"):
        if connection.status != psutil.CONN_LISTEN or not connection.laddr:
            continue
        if connection.laddr.port == port and connection.laddr.ip in expected_hosts:
            return True
    return False


@dataclass(frozen=True)
class Sample:
    phase: str
    elapsed_seconds: float
    position: tuple[float, float, float]
    speed_mps: float
    signed_longitudinal_mps: float


def parse_sample(message: dict[str, Any], phase: str, started_at: float) -> Sample:
    position = position_from(message)
    speed = finite_float(message.get("speed"))
    signed_speed = finite_float(message.get("signedLongitudinalSpeed"))
    if position is None or speed is None or signed_speed is None:
        raise RuntimeError(
            "candidate telemetry is missing location, speed, or signedLongitudinalSpeed"
        )
    return Sample(
        phase=phase,
        elapsed_seconds=round(time.monotonic() - started_at, 3),
        position=position,
        speed_mps=speed,
        signed_longitudinal_mps=signed_speed,
    )


def displacement(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.dist(a, b)


def assess(samples: list[Sample], origin: tuple[float, float, float]) -> tuple[bool, list[str], dict[str, float]]:
    if not samples:
        return False, ["no telemetry samples"], {}
    peak_speed = max(sample.speed_mps for sample in samples)
    peak_forward = max(sample.signed_longitudinal_mps for sample in samples)
    peak_reverse = min(sample.signed_longitudinal_mps for sample in samples)
    maximum_displacement = max(displacement(origin, sample.position) for sample in samples)
    final_speed = samples[-1].speed_mps
    reasons: list[str] = []
    if peak_forward < MIN_FORWARD_SPEED_MPS:
        reasons.append(f"peak forward speed {peak_forward:.3f} m/s is too low")
    if maximum_displacement < MIN_DISPLACEMENT_M:
        reasons.append(f"displacement {maximum_displacement:.3f} m is too low")
    if peak_speed > HARD_SPEED_LIMIT_MPS + 0.05:
        reasons.append(f"hard speed limit exceeded: {peak_speed:.3f} m/s")
    if peak_reverse <= UNEXPECTED_REVERSE_MPS:
        reasons.append(f"unexpected reverse motion: {peak_reverse:.3f} m/s")
    if final_speed > STOPPED_SPEED_MPS:
        reasons.append(f"vehicle did not finish stopped: {final_speed:.3f} m/s")
    metrics = {
        "peak_speed_mps": peak_speed,
        "peak_forward_mps": peak_forward,
        "peak_reverse_mps": peak_reverse,
        "maximum_displacement_m": maximum_displacement,
        "final_speed_mps": final_speed,
    }
    return not reasons, reasons, metrics


class JsonlLog:
    def __init__(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path = path
        self.handle = path.open("x", encoding="utf-8", buffering=1)

    def event(self, event: str, **fields: Any) -> None:
        record = {
            "timestamp": datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "event": event,
            **fields,
        }
        line = json.dumps(record, ensure_ascii=False, separators=(",", ":"))
        self.handle.write(line + "\n")
        print(line, flush=True)

    def close(self) -> None:
        self.handle.close()


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--expected-native-sha256", required=True)
    parser.add_argument("--arm-safe-native-probe", action="store_true", required=True)
    parser.add_argument("--native-path", type=Path, default=NATIVE_ASI)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    # First-frame scenario setup can exceed three seconds while the native
    # object-detection and RGB buffers initialize. Keep the socket bounded,
    # but do not abandon the PAIR connection just before its first send.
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
    if args.recv_timeout_ms <= 0 or args.overall_timeout_seconds <= 2.0:
        parser.error("timeouts must be positive and the overall timeout must exceed 2 seconds")
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    log_path = args.log_dir / f"safe_command_probe_{datetime.now():%Y%m%d_%H%M%S}.jsonl"
    log = JsonlLog(log_path)
    client: Client | None = None
    start_sent = False
    try:
        native_hash = validate_native_binary(args.native_path, args.expected_native_sha256)
        if not port_listening(args.host, args.port):
            raise ConnectionError(f"DeepGTAV is not listening on {args.host}:{args.port}")
        log.event(
            "preflight_passed",
            native_path=str(args.native_path),
            native_sha256=native_hash,
            throttle=THROTTLE,
            brake_control_used=False,
            steering_control_used=False,
        )

        client = Client(ip=args.host, port=args.port)
        client.socket.setsockopt(zmq.RCVTIMEO, args.recv_timeout_ms)
        client.socket.setsockopt(zmq.SNDTIMEO, 2000)
        client.socket.setsockopt(zmq.LINGER, 0)
        scenario = Scenario(location=list(START_LOCATION), drivingMode=[-1, 0.0])
        dataset = Dataset(rate=10.0, location=True, speed=True, frame=[1920, 1080])
        client.sendMessage(Start(scenario=scenario, dataset=dataset))
        start_sent = True
        started_at = time.monotonic()
        deadline = started_at + args.overall_timeout_seconds

        settled: list[Sample] = []
        while len(settled) < 3:
            if time.monotonic() >= deadline:
                raise TimeoutError("vehicle did not settle before the overall deadline")
            sample = parse_sample(client.recvMessage(), "settle", started_at)
            log.event("sample", **asdict(sample))
            if (
                sample.speed_mps <= INITIAL_SPEED_LIMIT_MPS
                and abs(sample.signed_longitudinal_mps) <= INITIAL_SPEED_LIMIT_MPS
            ):
                settled.append(sample)
            else:
                settled.clear()
        origin = settled[-1].position

        # Exactly one non-neutral command is sent by this process. The native
        # candidate owns pulse timing and the independent stop.
        client.sendMessage(Commands(throttle=THROTTLE, brake=0.0, steering=0.0))
        log.event("single_pulse_sent", throttle=THROTTLE, brake=0.0, steering=0.0)

        samples: list[Sample] = []
        stopped_after_motion = 0
        while time.monotonic() < deadline:
            sample = parse_sample(client.recvMessage(), "observe", started_at)
            samples.append(sample)
            log.event("sample", **asdict(sample))
            motion_seen = any(item.signed_longitudinal_mps >= MIN_FORWARD_SPEED_MPS for item in samples)
            if motion_seen and sample.speed_mps <= STOPPED_SPEED_MPS:
                stopped_after_motion += 1
            else:
                stopped_after_motion = 0
            if stopped_after_motion >= 3:
                break
        else:
            raise TimeoutError("native safety clamp did not produce three stopped samples")

        passed, reasons, metrics = assess(samples, origin)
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

"""Frozen offline math/safety model; native steering was not runtime-validated."""

from __future__ import annotations

import math
from dataclasses import dataclass


TARGET_SPEED_MPS = 1.00
MAX_THROTTLE = 0.50
THROTTLE_FEEDFORWARD = 0.30
THROTTLE_PROPORTIONAL_GAIN = 0.20
HEADING_DELTA_DEGREES = 20.0
HEADING_TOLERANCE_DEGREES = 3.0
HEADING_MAX_ERROR_DEGREES = 35.0
STEERING_GAIN = 0.02
MAX_ABS_STEERING = 0.25
MAX_CONTROL_SECONDS = 5.0
HARD_SPEED_LIMIT_MPS = 1.50
HARD_DISPLACEMENT_LIMIT_M = 3.00
UNEXPECTED_REVERSE_MPS = -0.15


def _finite(value: float, name: str) -> float:
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def normalize_heading_360(degrees: float) -> float:
    """Normalize a heading to [0, 360)."""

    return _finite(degrees, "heading") % 360.0


def normalize_heading_error(degrees: float) -> float:
    """Normalize a signed target-minus-current error to [-180, 180)."""

    return (_finite(degrees, "heading error") + 180.0) % 360.0 - 180.0


def heading_from_forward_vector(forward_x: float, forward_y: float) -> float:
    """Return GTA heading: 0 along +Y, positive toward -X (vehicle-left)."""

    x = _finite(forward_x, "forward_x")
    y = _finite(forward_y, "forward_y")
    if x * x + y * y < 0.25:
        raise ValueError("horizontal forward vector is too small")
    return normalize_heading_360(math.degrees(math.atan2(-x, y)))


def steering_command(
    heading_error_degrees: float,
    *,
    steering_cap: float = MAX_ABS_STEERING,
    gain: float = STEERING_GAIN,
) -> float:
    """Map positive (leftward) heading error to positive vehicle steer bias."""

    error = _finite(heading_error_degrees, "heading error")
    cap = abs(_finite(steering_cap, "steering cap"))
    proportional_gain = abs(_finite(gain, "steering gain"))
    return max(-cap, min(proportional_gain * error, cap))


@dataclass(frozen=True)
class HeadingSafetySnapshot:
    elapsed_seconds: float
    speed_mps: float
    signed_longitudinal_mps: float
    displacement_m: float
    heading_error_degrees: float


def safety_stop_reason(snapshot: HeadingSafetySnapshot) -> str | None:
    """Mirror the native hard-limit ordering for deterministic offline tests."""

    values = (
        snapshot.elapsed_seconds,
        snapshot.speed_mps,
        snapshot.signed_longitudinal_mps,
        snapshot.displacement_m,
        snapshot.heading_error_degrees,
    )
    if not all(math.isfinite(float(value)) for value in values):
        return "invalid_heading_telemetry"
    if snapshot.speed_mps >= HARD_SPEED_LIMIT_MPS:
        return "hard_speed_limit"
    if snapshot.displacement_m >= HARD_DISPLACEMENT_LIMIT_M:
        return "hard_displacement_limit"
    if snapshot.signed_longitudinal_mps <= UNEXPECTED_REVERSE_MPS:
        return "unexpected_reverse_motion"
    if abs(snapshot.heading_error_degrees) > HEADING_MAX_ERROR_DEGREES:
        return "heading_error_diverged"
    if abs(snapshot.heading_error_degrees) <= HEADING_TOLERANCE_DEGREES:
        return "heading_tolerance_reached"
    if snapshot.elapsed_seconds >= MAX_CONTROL_SECONDS:
        return "heading_control_timeout"
    return None


@dataclass(frozen=True)
class HeadingControlDecision:
    throttle: float
    steering: float
    safety_clamped: bool
    stop_reason: str


def bounded_control_step(
    snapshot: HeadingSafetySnapshot,
    *,
    throttle_cap: float = MAX_THROTTLE,
    steering_cap: float = MAX_ABS_STEERING,
) -> HeadingControlDecision:
    """Return one modeled step; every stop path independently zeros controls."""

    reason = safety_stop_reason(snapshot)
    if reason is not None:
        return HeadingControlDecision(0.0, 0.0, True, reason)
    speed_error = TARGET_SPEED_MPS - snapshot.signed_longitudinal_mps
    throttle = 0.0 if speed_error <= 0.03 else min(
        abs(throttle_cap),
        max(0.0, THROTTLE_FEEDFORWARD + THROTTLE_PROPORTIONAL_GAIN * speed_error),
    )
    return HeadingControlDecision(
        throttle=throttle,
        steering=steering_command(snapshot.heading_error_degrees, steering_cap=steering_cap),
        safety_clamped=False,
        stop_reason="none",
    )

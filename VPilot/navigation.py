#!/usr/bin/env python3
"""Pure navigation task models, target providers, and terminal-state checks."""

from __future__ import annotations

import json
import math
import random
from collections import deque
from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import Protocol, Sequence


Position = tuple[float, float, float]


def coerce_position(value: object) -> Position | None:
    """Return a finite GTA XYZ tuple, or ``None`` for invalid telemetry."""

    if not isinstance(value, (list, tuple)) or len(value) < 3:
        return None
    try:
        position = (float(value[0]), float(value[1]), float(value[2]))
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(coordinate) for coordinate in position):
        return None
    return position


def distance_3d(first: Position, second: Position) -> float:
    return math.dist(first, second)


@dataclass(frozen=True)
class NavigationTarget:
    """A named GTA world-coordinate target with provenance."""

    name: str
    x: float
    y: float
    z: float
    source: str = "unspecified"
    notes: str = ""

    def __post_init__(self) -> None:
        if not self.name.strip():
            raise ValueError("target name cannot be empty")
        if not all(math.isfinite(value) for value in self.position):
            raise ValueError(f"target {self.name!r} has non-finite coordinates")

    @property
    def position(self) -> Position:
        return (float(self.x), float(self.y), float(self.z))

    def as_dict(self) -> dict[str, object]:
        return {
            "name": self.name,
            "position": list(self.position),
            "source": self.source,
            "notes": self.notes,
        }


def load_road_targets(path: str | Path) -> tuple[NavigationTarget, ...]:
    """Load reviewed road points without inventing arbitrary GTA coordinates."""

    path = Path(path)
    payload = json.loads(path.read_text(encoding="utf-8"))
    raw_points = payload.get("points")
    if not isinstance(raw_points, list) or not raw_points:
        raise ValueError(f"{path} must contain a non-empty 'points' list")

    targets = []
    names = set()
    for raw_point in raw_points:
        if not isinstance(raw_point, dict):
            raise ValueError(f"invalid road point in {path}: {raw_point!r}")
        name = str(raw_point.get("id", "")).strip()
        coordinates = raw_point.get("position")
        position = coerce_position(coordinates)
        if not name or position is None:
            raise ValueError(f"invalid road point in {path}: {raw_point!r}")
        if name in names:
            raise ValueError(f"duplicate road point id in {path}: {name}")
        names.add(name)
        targets.append(
            NavigationTarget(
                name=name,
                x=position[0],
                y=position[1],
                z=position[2],
                source=str(raw_point.get("source", path.name)),
                notes=str(raw_point.get("notes", "")),
            )
        )
    return tuple(targets)


def target_by_name(
    targets: Sequence[NavigationTarget], name: str
) -> NavigationTarget:
    for target in targets:
        if target.name == name:
            return target
    available = ", ".join(target.name for target in targets)
    raise ValueError(f"unknown target {name!r}; available targets: {available}")


class TargetProvider(Protocol):
    """Common target source used by fixed, random-road, and future map inputs."""

    @property
    def source_name(self) -> str: ...

    def next_target(
        self,
        current_position: Position | None,
        completed_targets: Sequence[NavigationTarget],
    ) -> NavigationTarget | None: ...


class FixedTargetProvider:
    def __init__(self, target: NavigationTarget) -> None:
        self._target = target
        self._used = False

    @property
    def source_name(self) -> str:
        return "fixed"

    def next_target(
        self,
        current_position: Position | None,
        completed_targets: Sequence[NavigationTarget],
    ) -> NavigationTarget | None:
        del current_position, completed_targets
        if self._used:
            return None
        self._used = True
        return self._target


class RandomRoadTargetProvider:
    """Select only from a reviewed point list, with deterministic seeding."""

    def __init__(
        self,
        targets: Sequence[NavigationTarget],
        *,
        seed: int | None = None,
        minimum_distance: float = 50.0,
    ) -> None:
        if not targets:
            raise ValueError("random road provider requires at least one target")
        if not math.isfinite(minimum_distance) or minimum_distance < 0:
            raise ValueError("minimum_distance must be finite and non-negative")
        self._targets = tuple(targets)
        self._random = random.Random(seed)
        self._minimum_distance = minimum_distance

    @property
    def source_name(self) -> str:
        return "verified_random"

    def next_target(
        self,
        current_position: Position | None,
        completed_targets: Sequence[NavigationTarget],
    ) -> NavigationTarget | None:
        candidates = list(self._targets)
        if current_position is not None:
            candidates = [
                target
                for target in candidates
                if distance_3d(current_position, target.position)
                >= self._minimum_distance
            ]
        if not candidates:
            return None

        if completed_targets:
            alternatives = [
                target
                for target in candidates
                if target.name != completed_targets[-1].name
            ]
            if alternatives:
                candidates = alternatives
        return self._random.choice(candidates)


class QueuedTargetProvider:
    """Queue adapter intended for a future map-click or scheduler producer."""

    def __init__(self, targets: Sequence[NavigationTarget] = ()) -> None:
        self._targets = deque(targets)

    @property
    def source_name(self) -> str:
        return "queue"

    def add_target(self, target: NavigationTarget) -> None:
        self._targets.append(target)

    def next_target(
        self,
        current_position: Position | None,
        completed_targets: Sequence[NavigationTarget],
    ) -> NavigationTarget | None:
        del current_position, completed_targets
        return self._targets.popleft() if self._targets else None


class TaskState(str, Enum):
    RUNNING = "running"
    REACHED = "reached"
    TIMEOUT = "timeout"
    STUCK = "stuck"
    INVALID_TELEMETRY = "invalid_telemetry"


@dataclass(frozen=True)
class NavigationMonitorConfig:
    arrival_radius: float = 15.0
    timeout_seconds: float = 240.0
    stuck_grace_seconds: float = 20.0
    stuck_window_seconds: float = 30.0
    stuck_min_movement: float = 3.0
    stuck_max_speed: float = 0.5
    max_missing_updates: int = 3

    def __post_init__(self) -> None:
        positive_values = {
            "arrival_radius": self.arrival_radius,
            "timeout_seconds": self.timeout_seconds,
            "stuck_window_seconds": self.stuck_window_seconds,
            "stuck_min_movement": self.stuck_min_movement,
        }
        for name, value in positive_values.items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if (
            not math.isfinite(self.stuck_grace_seconds)
            or self.stuck_grace_seconds < 0
        ):
            raise ValueError("stuck_grace_seconds must be finite and non-negative")
        if not math.isfinite(self.stuck_max_speed) or self.stuck_max_speed < 0:
            raise ValueError("stuck_max_speed must be finite and non-negative")
        if self.max_missing_updates <= 0:
            raise ValueError("max_missing_updates must be positive")


@dataclass(frozen=True)
class MonitorUpdate:
    state: TaskState
    elapsed_seconds: float
    position: Position | None
    distance_to_target: float | None
    speed: float | None
    movement_in_window: float | None = None
    window_seconds: float | None = None
    missing_updates: int = 0


class NavigationMonitor:
    """Evaluate arrival, timeout, invalid telemetry, and stationary-vehicle stalls."""

    def __init__(
        self,
        target: NavigationTarget,
        config: NavigationMonitorConfig,
        *,
        started_at: float,
    ) -> None:
        self.target = target
        self.config = config
        self.started_at = started_at
        self._samples: deque[tuple[float, Position, float | None]] = deque()
        self._missing_updates = 0
        self._terminal_state: TaskState | None = None

    def update(
        self,
        location: object,
        speed: object,
        *,
        now: float,
    ) -> MonitorUpdate:
        if self._terminal_state is not None:
            raise RuntimeError("cannot update a terminal navigation monitor")
        if now < self.started_at:
            raise ValueError("now cannot be earlier than started_at")

        elapsed = now - self.started_at
        position = coerce_position(location)
        parsed_speed = self._coerce_speed(speed)

        if position is None:
            self._missing_updates += 1
            if elapsed >= self.config.timeout_seconds:
                return self._terminal(TaskState.TIMEOUT, elapsed, None, None, parsed_speed)
            if self._missing_updates >= self.config.max_missing_updates:
                return self._terminal(
                    TaskState.INVALID_TELEMETRY,
                    elapsed,
                    None,
                    None,
                    parsed_speed,
                )
            return MonitorUpdate(
                state=TaskState.RUNNING,
                elapsed_seconds=elapsed,
                position=None,
                distance_to_target=None,
                speed=parsed_speed,
                missing_updates=self._missing_updates,
            )

        self._missing_updates = 0
        distance = distance_3d(position, self.target.position)
        if distance <= self.config.arrival_radius:
            return self._terminal(
                TaskState.REACHED, elapsed, position, distance, parsed_speed
            )
        if elapsed >= self.config.timeout_seconds:
            return self._terminal(
                TaskState.TIMEOUT, elapsed, position, distance, parsed_speed
            )

        self._samples.append((now, position, parsed_speed))
        cutoff = now - self.config.stuck_window_seconds
        while len(self._samples) >= 2 and self._samples[1][0] <= cutoff:
            self._samples.popleft()

        movement = sum(
            distance_3d(previous[1], current[1])
            for previous, current in zip(self._samples, list(self._samples)[1:])
        )
        window_seconds = (
            self._samples[-1][0] - self._samples[0][0]
            if len(self._samples) >= 2
            else 0.0
        )
        speeds = [sample[2] for sample in self._samples if sample[2] is not None]
        speed_is_low = not speeds or max(speeds) <= self.config.stuck_max_speed
        grace_elapsed = elapsed >= self.config.stuck_grace_seconds
        full_window = window_seconds >= self.config.stuck_window_seconds
        if (
            grace_elapsed
            and full_window
            and movement < self.config.stuck_min_movement
            and speed_is_low
        ):
            return self._terminal(
                TaskState.STUCK,
                elapsed,
                position,
                distance,
                parsed_speed,
                movement,
                window_seconds,
            )

        return MonitorUpdate(
            state=TaskState.RUNNING,
            elapsed_seconds=elapsed,
            position=position,
            distance_to_target=distance,
            speed=parsed_speed,
            movement_in_window=movement,
            window_seconds=window_seconds,
        )

    @staticmethod
    def _coerce_speed(value: object) -> float | None:
        try:
            speed = float(value)
        except (TypeError, ValueError):
            return None
        return speed if math.isfinite(speed) and speed >= 0 else None

    def _terminal(
        self,
        state: TaskState,
        elapsed: float,
        position: Position | None,
        distance: float | None,
        speed: float | None,
        movement: float | None = None,
        window_seconds: float | None = None,
    ) -> MonitorUpdate:
        self._terminal_state = state
        return MonitorUpdate(
            state=state,
            elapsed_seconds=elapsed,
            position=position,
            distance_to_target=distance,
            speed=speed,
            movement_in_window=movement,
            window_seconds=window_seconds,
            missing_updates=self._missing_updates,
        )

#!/usr/bin/env python3
"""Bounded point-to-point tasks using GTA's built-in driving AI baseline."""

from __future__ import annotations

import argparse
import json
import math
import os
import time
import uuid
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
from typing import Callable

import psutil
import zmq

from deepgtav.client import Client
from deepgtav.messages import Dataset, GoToLocation, Scenario, Start, Stop
from navigation import (
    FixedTargetProvider,
    NavigationMonitor,
    NavigationMonitorConfig,
    NavigationTarget,
    Position,
    RandomRoadTargetProvider,
    TargetProvider,
    TaskState,
    coerce_position,
    load_road_targets,
    target_by_name,
)


DEFAULT_POINTS_PATH = Path(__file__).with_name("verified_road_points.json")
DEFAULT_START_ID = "validated_route_start_20260824"
DEFAULT_TARGET_ID = "validated_route_target_20260824"


def timestamp() -> str:
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


class JsonlEventLogger:
    """Write every event to JSONL while keeping high-volume updates off stdout."""

    def __init__(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path = path
        self._stream = path.open("x", encoding="utf-8", newline="\n")

    def emit(self, event: str, *, console: bool = True, **fields: object) -> None:
        record = {"event": event, "timestamp": timestamp(), **fields}
        line = json.dumps(record, ensure_ascii=False, separators=(",", ":"))
        self._stream.write(line + "\n")
        self._stream.flush()
        if console:
            print(line, flush=True)

    def close(self) -> None:
        self._stream.close()


def make_log_path(log_dir: Path) -> Path:
    stamp = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S")
    suffix = uuid.uuid4().hex[:8]
    return log_dir / f"navigation_{stamp}_{os.getpid()}_{suffix}.jsonl"


def find_single_gta_process() -> psutil.Process:
    matches = []
    for process in psutil.process_iter(("pid", "name")):
        try:
            if (process.info["name"] or "").lower() == "gta5.exe":
                matches.append(process)
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            continue
    if len(matches) != 1:
        raise RuntimeError(f"expected exactly one GTA5.exe process, found {len(matches)}")
    return matches[0]


def process_snapshot(process: psutil.Process) -> dict[str, object]:
    try:
        with process.oneshot():
            cpu_times = process.cpu_times()
            memory = process.memory_info()
            return {
                "pid": process.pid,
                "status": process.status(),
                "cpu_percent": round(process.cpu_percent(interval=None), 2),
                "cpu_seconds": round(cpu_times.user + cpu_times.system, 3),
                "working_set_bytes": memory.rss,
                "private_bytes": getattr(memory, "private", None),
                "threads": process.num_threads(),
            }
    except (psutil.NoSuchProcess, psutil.AccessDenied) as error:
        return {"pid": process.pid, "error": type(error).__name__}


def endpoint(address: object) -> str | None:
    if not address:
        return None
    return f"{address.ip}:{address.port}"


def tcp_snapshot(port: int) -> dict[str, object]:
    rows = []
    try:
        connections = psutil.net_connections(kind="tcp")
    except (psutil.AccessDenied, OSError) as error:
        return {"error": type(error).__name__, "connections": rows}

    for connection in connections:
        local_port = connection.laddr.port if connection.laddr else None
        remote_port = connection.raddr.port if connection.raddr else None
        if local_port == port or remote_port == port:
            rows.append(
                {
                    "local": endpoint(connection.laddr),
                    "remote": endpoint(connection.raddr),
                    "status": connection.status,
                    "pid": connection.pid,
                }
            )
    rows.sort(key=lambda row: (row["local"] or "", row["remote"] or ""))
    return {"connections": rows}


def resolve_gta_root(process: psutil.Process, override: str | None) -> Path | None:
    if override:
        return Path(override).expanduser().resolve()
    try:
        return Path(process.exe()).resolve().parent
    except (psutil.NoSuchProcess, psutil.AccessDenied, OSError):
        return None


def log_snapshot(
    gta_root: Path | None,
    baseline_sizes: dict[str, int] | None = None,
) -> list[dict[str, object]]:
    if gta_root is None:
        return [{"error": "gta_root_unavailable"}]
    rows = []
    for name in ("asiloader.log", "GTANativePlugin.log", "ScriptHookV.log"):
        path = gta_root / name
        try:
            stat = path.stat()
            rows.append(
                {
                    "name": name,
                    "bytes": stat.st_size,
                    "bytes_delta": (
                        stat.st_size - baseline_sizes.get(name, stat.st_size)
                        if baseline_sizes is not None
                        else 0
                    ),
                    "modified": datetime.fromtimestamp(stat.st_mtime)
                    .astimezone()
                    .isoformat(timespec="seconds"),
                }
            )
        except OSError as error:
            rows.append({"name": name, "error": type(error).__name__})
    return rows


def baseline_log_sizes(gta_root: Path | None) -> dict[str, int]:
    return {
        str(row["name"]): int(row["bytes"])
        for row in log_snapshot(gta_root)
        if "name" in row and "bytes" in row
    }


def diagnostic_snapshot(
    gta_process: psutil.Process,
    python_process: psutil.Process,
    gta_root: Path | None,
    baseline_sizes: dict[str, int],
    port: int,
) -> dict[str, object]:
    return {
        "gta": process_snapshot(gta_process),
        "python": process_snapshot(python_process),
        "tcp": tcp_snapshot(port),
        "logs": log_snapshot(gta_root, baseline_sizes),
    }


def gta_is_running(process: psutil.Process) -> bool:
    try:
        return process.is_running() and process.status() != psutil.STATUS_ZOMBIE
    except (psutil.NoSuchProcess, psutil.AccessDenied):
        return False


def port_is_listening(snapshot: dict[str, object], port: int) -> bool | None:
    if "error" in snapshot:
        return None
    suffix = f":{port}"
    return any(
        str(row.get("local", "")).endswith(suffix)
        and row.get("status") == psutil.CONN_LISTEN
        for row in snapshot.get("connections", [])
    )


def established_connections(snapshot: dict[str, object]) -> list[dict[str, object]]:
    if "error" in snapshot:
        return []
    return [
        row
        for row in snapshot.get("connections", [])
        if row.get("status") == psutil.CONN_ESTABLISHED
    ]


def make_dataset(args: argparse.Namespace) -> Dataset:
    # Keep sensor truth disabled: this task validates orchestration and GTA AI,
    # not the already-passed full-sensor stability matrix.
    return Dataset(
        rate=args.rate,
        location=True,
        time=True,
        speed=True,
        exportBBox2D=False,
        exportBBox2DUnprocessed=False,
        occlusionImage=False,
        unusedStencilIPixelmage=False,
        segmentationImage=False,
        instanceSegmentationImage=False,
        instanceSegmentationImageColor=False,
        exportLiDAR=False,
        exportLiDARRaycast=False,
        export2DPointmap=False,
        exportSome2DPointmapText=False,
        exportLiDARDepthStats=False,
        exportStencliBuffer=False,
        exportStencilImage=False,
        exportIndividualStencilImages=False,
        exportDepthBuffer=False,
        frame=[args.frame_width, args.frame_height],
        screenResolution=[1920, 1080],
    )


@dataclass(frozen=True)
class NavigationRunResult:
    status: str
    exit_reason: str
    tasks_requested: int
    tasks_completed: int
    updates: int
    final_position: Position | None
    task_results: tuple[dict[str, object], ...]


class CommandFailure(RuntimeError):
    pass


class ReceiveFailure(RuntimeError):
    def __init__(self, reason: str, detail: str) -> None:
        super().__init__(detail)
        self.reason = reason


class NavigationTaskRunner:
    """Transport-independent task loop; a fake client can exercise it offline."""

    def __init__(
        self,
        *,
        client: object,
        provider: TargetProvider,
        args: argparse.Namespace,
        logger: JsonlEventLogger,
        diagnostics: Callable[[], dict[str, object]],
        health_check: Callable[[], bool],
        clock: Callable[[], float] = time.monotonic,
        sleeper: Callable[[float], None] = time.sleep,
    ) -> None:
        self.client = client
        self.provider = provider
        self.args = args
        self.logger = logger
        self.diagnostics = diagnostics
        self.health_check = health_check
        self.clock = clock
        self.sleeper = sleeper
        self.start_sent = False
        self.total_updates = 0

    def run(self, scenario: Scenario, dataset: Dataset) -> NavigationRunResult:
        run_started_at = self.clock()
        completed_targets: list[NavigationTarget] = []
        task_results: list[dict[str, object]] = []
        current_position: Position | None = None

        try:
            self._send(Start(scenario=scenario, dataset=dataset), "start")
            self.start_sent = True
            self.logger.emit("scenario_started", diagnostics=self.diagnostics())
            self.sleeper(self.args.startup_settle_seconds)

            current_position = self._receive_initial_position(run_started_at)
            if current_position is None:
                return self._result(
                    "FAIL",
                    "initial_location_missing",
                    completed_targets,
                    current_position,
                    task_results,
                )

            for task_number in range(1, self.args.task_count + 1):
                if self._overall_timed_out(run_started_at):
                    return self._result(
                        "FAIL",
                        "overall_timeout",
                        completed_targets,
                        current_position,
                        task_results,
                    )
                if not self.health_check():
                    return self._result(
                        "FAIL",
                        "gta_process_unavailable",
                        completed_targets,
                        current_position,
                        task_results,
                    )

                target = self.provider.next_target(current_position, completed_targets)
                if target is None:
                    return self._result(
                        "FAIL",
                        "target_unavailable",
                        completed_targets,
                        current_position,
                        task_results,
                    )

                task_id = f"task-{task_number:03d}"
                task_start_position = current_position
                task_started_at = self.clock()
                self.logger.emit(
                    "task_selected",
                    task_id=task_id,
                    provider=self.provider.source_name,
                    start_position=list(current_position),
                    target=target.as_dict(),
                    diagnostics=self.diagnostics(),
                )
                self._send(
                    GoToLocation(*target.position, speed=self.args.target_speed),
                    "go_to_location",
                )
                self.logger.emit(
                    "command_sent",
                    task_id=task_id,
                    command="GoToLocation",
                    target=target.as_dict(),
                    speed=self.args.target_speed,
                )

                monitor = NavigationMonitor(
                    target,
                    NavigationMonitorConfig(
                        arrival_radius=self.args.arrival_radius,
                        timeout_seconds=self.args.task_timeout_seconds,
                        stuck_grace_seconds=self.args.stuck_grace_seconds,
                        stuck_window_seconds=self.args.stuck_window_seconds,
                        stuck_min_movement=self.args.stuck_min_movement,
                        stuck_max_speed=self.args.stuck_max_speed,
                        max_missing_updates=self.args.max_missing_location_updates,
                    ),
                    started_at=task_started_at,
                )
                task_updates = 0

                while True:
                    if self._overall_timed_out(run_started_at):
                        return self._result(
                            "FAIL",
                            "overall_timeout",
                            completed_targets,
                            current_position,
                            task_results,
                        )
                    if not self.health_check():
                        return self._result(
                            "FAIL",
                            "gta_process_unavailable",
                            completed_targets,
                            current_position,
                            task_results,
                        )

                    message = self._receive("task_update")
                    received_at = self.clock()
                    self.total_updates += 1
                    task_updates += 1
                    update = monitor.update(
                        message.get("location"),
                        message.get("speed"),
                        now=received_at,
                    )
                    if update.position is not None:
                        current_position = update.position

                    update_fields = {
                        "task_id": task_id,
                        "task_update": task_updates,
                        "run_update": self.total_updates,
                        "state": update.state.value,
                        "position": (
                            list(update.position) if update.position is not None else None
                        ),
                        "raw_location": message.get("location"),
                        "speed_mps": update.speed,
                        "distance_to_target": update.distance_to_target,
                        "elapsed_seconds": round(update.elapsed_seconds, 3),
                        "movement_in_window": update.movement_in_window,
                        "window_seconds": update.window_seconds,
                        "missing_updates": update.missing_updates,
                        "game_time": message.get("time"),
                    }
                    self.logger.emit("position_update", console=False, **update_fields)

                    should_report = (
                        task_updates == 1
                        or task_updates % self.args.report_every_updates == 0
                        or update.state is not TaskState.RUNNING
                    )
                    if should_report:
                        self.logger.emit(
                            "progress",
                            **update_fields,
                            diagnostics=self.diagnostics(),
                        )

                    if update.state is TaskState.RUNNING:
                        continue

                    task_result = {
                        "task_id": task_id,
                        "status": update.state.value,
                        "start_position": list(task_start_position),
                        "target": target.as_dict(),
                        "final_position": (
                            list(update.position) if update.position is not None else None
                        ),
                        "remaining_distance": update.distance_to_target,
                        "elapsed_seconds": round(update.elapsed_seconds, 3),
                        "updates": task_updates,
                        "movement_in_window": update.movement_in_window,
                    }
                    task_results.append(task_result)
                    self.logger.emit(
                        "task_result",
                        **task_result,
                        diagnostics=self.diagnostics(),
                    )

                    if update.state is not TaskState.REACHED:
                        return self._result(
                            "FAIL",
                            update.state.value,
                            completed_targets,
                            current_position,
                            task_results,
                        )
                    completed_targets.append(target)
                    break

            return self._result(
                "PASS",
                "all_targets_reached",
                completed_targets,
                current_position,
                task_results,
            )
        except CommandFailure as error:
            self.logger.emit("command_failure", detail=str(error))
            return self._result(
                "FAIL",
                "command_failed",
                completed_targets,
                current_position,
                task_results,
            )
        except ReceiveFailure as error:
            self.logger.emit("receive_failure", detail=str(error))
            return self._result(
                "FAIL",
                error.reason,
                completed_targets,
                current_position,
                task_results,
            )
        finally:
            if self.start_sent:
                try:
                    self._send(Stop(), "stop")
                    self.sleeper(0.2)
                    self.logger.emit("scenario_stopped")
                except CommandFailure as error:
                    self.logger.emit("cleanup_warning", detail=str(error))

    def _receive_initial_position(self, run_started_at: float) -> Position | None:
        for attempt in range(1, self.args.max_missing_location_updates + 1):
            if self._overall_timed_out(run_started_at):
                return None
            message = self._receive("initial_state")
            self.total_updates += 1
            position = coerce_position(message.get("location"))
            self.logger.emit(
                "initial_state",
                attempt=attempt,
                position=list(position) if position is not None else None,
                raw_location=message.get("location"),
                speed_mps=message.get("speed"),
                game_time=message.get("time"),
            )
            if position is not None:
                return position
        return None

    def _send(self, message: object, phase: str) -> None:
        try:
            self.client.sendMessage(message)
        except Exception as error:
            raise CommandFailure(
                f"phase={phase} type={type(error).__name__} detail={error}"
            ) from error

    def _receive(self, phase: str) -> dict[str, object]:
        try:
            message = self.client.recvMessage()
        except Exception as error:
            reason = (
                "receive_timeout"
                if isinstance(error, zmq.error.Again)
                else "receive_failed"
            )
            raise ReceiveFailure(
                reason,
                f"phase={phase} type={type(error).__name__} detail={error}",
            ) from error
        if not isinstance(message, dict):
            raise ReceiveFailure(
                "receive_failed",
                f"phase={phase} type=InvalidMessage detail=expected object",
            )
        return message

    def _overall_timed_out(self, run_started_at: float) -> bool:
        return self.clock() - run_started_at >= self.args.overall_timeout_seconds

    def _result(
        self,
        status: str,
        exit_reason: str,
        completed_targets: list[NavigationTarget],
        final_position: Position | None,
        task_results: list[dict[str, object]],
    ) -> NavigationRunResult:
        return NavigationRunResult(
            status=status,
            exit_reason=exit_reason,
            tasks_requested=self.args.task_count,
            tasks_completed=len(completed_targets),
            updates=self.total_updates,
            final_position=final_position,
            task_results=tuple(task_results),
        )


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Bounded target tasks using GTA's built-in driving AI. This is a "
            "task-orchestration baseline, not sensor-driven vehicle control."
        )
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument(
        "--provider", choices=("fixed", "verified-random"), default="fixed"
    )
    parser.add_argument("--task-count", type=int, default=1)
    parser.add_argument("--road-points-file", type=Path, default=DEFAULT_POINTS_PATH)
    parser.add_argument("--fixed-target-id", default=DEFAULT_TARGET_ID)
    parser.add_argument("--target-x", type=float)
    parser.add_argument("--target-y", type=float)
    parser.add_argument("--target-z", type=float)
    parser.add_argument("--start-point-id", default=DEFAULT_START_ID)
    parser.add_argument("--start-x", type=float)
    parser.add_argument("--start-y", type=float)
    parser.add_argument("--start-z", type=float)
    parser.add_argument("--random-seed", type=int, default=2049)
    parser.add_argument("--random-min-distance", type=float, default=50.0)
    parser.add_argument("--target-speed", type=float, default=15.0)
    parser.add_argument("--arrival-radius", type=float, default=15.0)
    parser.add_argument("--task-timeout-seconds", type=float, default=240.0)
    parser.add_argument("--overall-timeout-seconds", type=float, default=900.0)
    parser.add_argument("--stuck-grace-seconds", type=float, default=20.0)
    parser.add_argument("--stuck-window-seconds", type=float, default=30.0)
    parser.add_argument("--stuck-min-movement", type=float, default=3.0)
    parser.add_argument("--stuck-max-speed", type=float, default=0.5)
    parser.add_argument("--max-missing-location-updates", type=int, default=3)
    parser.add_argument("--rate", type=float, default=2.0)
    parser.add_argument("--frame-width", type=int, default=1920)
    parser.add_argument("--frame-height", type=int, default=1080)
    parser.add_argument("--recv-timeout-ms", type=int, default=15_000)
    parser.add_argument("--send-timeout-ms", type=int, default=5_000)
    parser.add_argument("--startup-settle-seconds", type=float, default=1.0)
    parser.add_argument("--report-every-updates", type=int, default=10)
    parser.add_argument(
        "--log-dir", type=Path, default=Path(__file__).with_name("logs") / "navigation"
    )
    parser.add_argument(
        "--gta-root",
        default=os.environ.get("GTAV_INSTALL_DIR"),
        help="Optional GTA Legacy root; defaults to the running GTA5.exe directory.",
    )
    args = parser.parse_args(argv)

    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if args.task_count <= 0:
        parser.error("--task-count must be positive")
    if args.provider == "fixed" and args.task_count != 1:
        parser.error("fixed provider supports exactly one task")
    if not math.isfinite(args.random_min_distance) or args.random_min_distance < 0:
        parser.error("--random-min-distance must be finite and non-negative")
    positive_fields = (
        "target_speed",
        "arrival_radius",
        "task_timeout_seconds",
        "overall_timeout_seconds",
        "stuck_window_seconds",
        "stuck_min_movement",
        "rate",
        "frame_width",
        "frame_height",
        "recv_timeout_ms",
        "send_timeout_ms",
        "max_missing_location_updates",
        "report_every_updates",
    )
    for field in positive_fields:
        value = getattr(args, field)
        if isinstance(value, float) and not math.isfinite(value):
            parser.error(f"--{field.replace('_', '-')} must be finite")
        if value <= 0:
            parser.error(f"--{field.replace('_', '-')} must be positive")
    for field in ("stuck_grace_seconds", "stuck_max_speed", "startup_settle_seconds"):
        value = getattr(args, field)
        if not math.isfinite(value) or value < 0:
            parser.error(
                f"--{field.replace('_', '-')} must be finite and non-negative"
            )

    target_values = (args.target_x, args.target_y, args.target_z)
    if any(value is not None for value in target_values) and not all(
        value is not None for value in target_values
    ):
        parser.error("--target-x, --target-y, and --target-z must be used together")
    if args.provider != "fixed" and any(
        value is not None for value in target_values
    ):
        parser.error("explicit target coordinates require --provider fixed")

    start_values = (args.start_x, args.start_y, args.start_z)
    if any(value is not None for value in start_values) and not all(
        value is not None for value in start_values
    ):
        parser.error("--start-x, --start-y, and --start-z must be used together")
    return args


def make_provider(
    args: argparse.Namespace, road_targets: tuple[NavigationTarget, ...]
) -> TargetProvider:
    if args.provider == "verified-random":
        return RandomRoadTargetProvider(
            road_targets,
            seed=args.random_seed,
            minimum_distance=args.random_min_distance,
        )
    if args.target_x is not None:
        target = NavigationTarget(
            name="cli_fixed_target",
            x=args.target_x,
            y=args.target_y,
            z=args.target_z,
            source="command_line",
        )
    else:
        target = target_by_name(road_targets, args.fixed_target_id)
    return FixedTargetProvider(target)


def make_start_position(
    args: argparse.Namespace, road_targets: tuple[NavigationTarget, ...]
) -> Position:
    if args.start_x is not None:
        return (args.start_x, args.start_y, args.start_z)
    return target_by_name(road_targets, args.start_point_id).position


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    logger = JsonlEventLogger(make_log_path(args.log_dir))
    client = None
    try:
        try:
            road_targets = load_road_targets(args.road_points_file)
            provider = make_provider(args, road_targets)
            start_position = make_start_position(args, road_targets)
        except (OSError, ValueError, json.JSONDecodeError) as error:
            logger.emit("configuration_error", detail=str(error))
            return 2

        logger.emit(
            "run_config",
            control="gta_builtin_ai",
            sensor_driven_control=False,
            provider=provider.source_name,
            task_count=args.task_count,
            start_position=list(start_position),
            target_speed=args.target_speed,
            arrival_radius=args.arrival_radius,
            task_timeout_seconds=args.task_timeout_seconds,
            overall_timeout_seconds=args.overall_timeout_seconds,
            stuck_detection={
                "grace_seconds": args.stuck_grace_seconds,
                "window_seconds": args.stuck_window_seconds,
                "minimum_movement": args.stuck_min_movement,
                "maximum_speed": args.stuck_max_speed,
            },
            dataset="RGB + location/time/speed metadata only",
            visual_truth_enabled=False,
            log_path=str(logger.path.resolve()),
        )

        try:
            gta_process = find_single_gta_process()
        except RuntimeError as error:
            logger.emit("preflight_error", detail=str(error))
            return 4

        python_process = psutil.Process()
        gta_process.cpu_percent(interval=None)
        python_process.cpu_percent(interval=None)
        gta_root = resolve_gta_root(gta_process, args.gta_root)
        log_baseline = baseline_log_sizes(gta_root)
        tcp_before = tcp_snapshot(args.port)
        listening = port_is_listening(tcp_before, args.port)
        existing_connections = established_connections(tcp_before)
        logger.emit(
            "preflight",
            gta_root=str(gta_root) if gta_root is not None else None,
            port_listening=listening,
            gta=process_snapshot(gta_process),
            python=process_snapshot(python_process),
            tcp=tcp_before,
            existing_connections=existing_connections,
            logs=log_snapshot(gta_root, log_baseline),
        )
        if listening is False:
            logger.emit(
                "preflight_error",
                detail=f"no TCP listener found on {args.host}:{args.port}",
            )
            return 4
        if existing_connections:
            logger.emit(
                "preflight_error",
                detail=(
                    "DeepGTAV already has an established TCP client; close the old "
                    "Python process or restart GTA before connecting a new PAIR client"
                ),
                connections=existing_connections,
            )
            return 4

        client = Client(ip=args.host, port=args.port)
        client.socket.setsockopt(zmq.RCVTIMEO, args.recv_timeout_ms)
        client.socket.setsockopt(zmq.SNDTIMEO, args.send_timeout_ms)
        client.socket.setsockopt(zmq.LINGER, 0)

        diagnostics = lambda: diagnostic_snapshot(
            gta_process,
            python_process,
            gta_root,
            log_baseline,
            args.port,
        )
        runner = NavigationTaskRunner(
            client=client,
            provider=provider,
            args=args,
            logger=logger,
            diagnostics=diagnostics,
            health_check=lambda: gta_is_running(gta_process),
        )
        result = runner.run(
            Scenario(
                drivingMode=[786603, args.target_speed],
                location=list(start_position),
            ),
            make_dataset(args),
        )
        logger.emit("run_result", **asdict(result), diagnostics=diagnostics())
        return 0 if result.status == "PASS" else 3
    except KeyboardInterrupt:
        logger.emit("run_result", status="STOPPED", exit_reason="keyboard_interrupt")
        return 130
    except Exception as error:
        logger.emit(
            "run_result",
            status="FAIL",
            exit_reason="unexpected_error",
            error_type=type(error).__name__,
            detail=str(error),
        )
        return 5
    finally:
        if client is not None:
            client.close()
            client.context.term()
        logger.close()


if __name__ == "__main__":
    raise SystemExit(main())

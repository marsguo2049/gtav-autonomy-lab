#!/usr/bin/env python3

import argparse
import json
import os
import time
from datetime import datetime
from pathlib import Path

import psutil
import zmq

from deepgtav.client import Client
from deepgtav.messages import Dataset, Scenario, Start, Stop


GTA_ROOT = Path(
    os.environ.get(
        "GTAV_INSTALL_DIR",
        r"C:\Program Files (x86)\Steam\steamapps\common\Grand Theft Auto V",
    )
)
LOG_PATHS = (
    GTA_ROOT / "asiloader.log",
    GTA_ROOT / "GTANativePlugin.log",
    GTA_ROOT / "ScriptHookV.log",
)
SENSOR_KEYS = (
    "bbox2d",
    "bbox2dUnprocessed",
    "occlusionImage",
    "unusedStencilIPixelmage",
    "segmentationImage",
    "instanceSegmentationImage",
    "instanceSegmentationImageColor",
    "LiDAR",
    "LiDARRaycast",
    "2DPointmap",
    "Some2DPointmapText",
    "LiDARDepthStats",
    "StencilBuffer",
    "StencilImage",
    "IndividualStencilImage",
    "DepthBuffer",
)


def timestamp():
    return datetime.now().astimezone().isoformat(timespec="seconds")


def emit(event, **fields):
    print(
        json.dumps(
            {"event": event, "timestamp": timestamp(), **fields},
            ensure_ascii=False,
            separators=(",", ":"),
        ),
        flush=True,
    )


def payload_length(value):
    if value is None:
        return 0
    if isinstance(value, bytes):
        return len(value)
    if isinstance(value, bytearray):
        return len(value)
    if isinstance(value, str):
        return len(value.encode("utf-8"))
    return len(
        json.dumps(value, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
    )


def find_single_gta_process():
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


def process_snapshot(process):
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


def endpoint(address):
    if not address:
        return None
    return f"{address.ip}:{address.port}"


def tcp_snapshot():
    rows = []
    try:
        connections = psutil.net_connections(kind="tcp")
    except (psutil.AccessDenied, OSError) as error:
        return {"error": type(error).__name__, "connections": rows}

    for connection in connections:
        local_port = connection.laddr.port if connection.laddr else None
        remote_port = connection.raddr.port if connection.raddr else None
        if local_port == 8000 or remote_port == 8000:
            rows.append(
                {
                    "local": endpoint(connection.laddr),
                    "remote": endpoint(connection.raddr),
                    "status": connection.status,
                    "pid": connection.pid,
                }
            )
    rows.sort(key=lambda row: (row["local"] or "", row["remote"] or "", row["pid"] or -1))
    return {"connections": rows}


def log_snapshot(baseline_sizes=None):
    rows = []
    for path in LOG_PATHS:
        try:
            stat = path.stat()
            size = stat.st_size
            rows.append(
                {
                    "name": path.name,
                    "bytes": size,
                    "bytes_delta": (
                        size - baseline_sizes.get(path.name, size)
                        if baseline_sizes is not None
                        else 0
                    ),
                    "modified": datetime.fromtimestamp(stat.st_mtime)
                    .astimezone()
                    .isoformat(timespec="seconds"),
                }
            )
        except OSError as error:
            rows.append({"name": path.name, "error": type(error).__name__})
    return rows


def baseline_log_sizes():
    return {
        row["name"]: row["bytes"]
        for row in log_snapshot()
        if "bytes" in row
    }


def diagnostic_snapshot(gta_process, python_process, baseline_sizes):
    return {
        "gta": process_snapshot(gta_process),
        "python": process_snapshot(python_process),
        "tcp": tcp_snapshot(),
        "logs": log_snapshot(baseline_sizes),
    }


def make_dataset(args):
    # Keep every visual-truth switch explicit so Test A cannot inherit stale
    # bbox/segmentation/LiDAR settings. RGB is always the first ZMQ message part.
    return Dataset(
        location=True,
        time=True,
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


def receive_message(client):
    phase = "frame"
    try:
        frame = client.socket.recv()
        phase = "metadata"
        metadata_raw = client.socket.recv()
    except zmq.error.Again as error:
        error.receive_phase = phase
        raise
    return frame, metadata_raw, json.loads(metadata_raw.decode("utf-8"))


def parse_args():
    parser = argparse.ArgumentParser(
        description="Stability matrix Test A: RGB + metadata only, never Recording."
    )
    parser.add_argument("--frame-width", type=int, default=1920)
    parser.add_argument("--frame-height", type=int, default=1080)
    parser.add_argument("--samples", type=int, default=600)
    parser.add_argument("--recv-timeout-ms", type=int, default=15_000)
    parser.add_argument("--send-timeout-ms", type=int, default=5_000)
    parser.add_argument("--max-runtime-seconds", type=float, default=180.0)
    parser.add_argument("--report-every", type=int, default=25)
    args = parser.parse_args()
    if args.samples <= 0:
        parser.error("--samples must be positive")
    if args.report_every <= 0:
        parser.error("--report-every must be positive")
    if args.recv_timeout_ms <= 0 or args.send_timeout_ms <= 0:
        parser.error("socket timeouts must be positive")
    if args.max_runtime_seconds <= 0:
        parser.error("--max-runtime-seconds must be positive")
    return args


def main():
    args = parse_args()
    try:
        gta_process = find_single_gta_process()
    except RuntimeError as error:
        emit("preflight_error", error=str(error))
        return 4

    python_process = psutil.Process()
    # Prime psutil's interval CPU counters before the first diagnostic sample.
    gta_process.cpu_percent(interval=None)
    python_process.cpu_percent(interval=None)
    baseline_sizes = baseline_log_sizes()

    dataset = make_dataset(args)
    scenario = Scenario(drivingMode=[786603, 15.0])
    client = Client(ip="127.0.0.1", port=8000)
    client.socket.setsockopt(zmq.RCVTIMEO, args.recv_timeout_ms)
    client.socket.setsockopt(zmq.SNDTIMEO, args.send_timeout_ms)
    client.socket.setsockopt(zmq.LINGER, 0)

    start_sent = False
    last_successful_frame = 0
    frame_lengths = []
    metadata_lengths = []
    max_interarrival_seconds = 0.0
    unexpected_sensor_keys = set()
    failure = None
    started_at = time.monotonic()
    previous_received_at = None

    emit(
        "config",
        test="A",
        dataset="RGB + location/time metadata only",
        samples=args.samples,
        recording_policy="never",
        visual_truth_enabled=False,
        frame=[args.frame_width, args.frame_height],
        screen_resolution=[1920, 1080],
        recv_timeout_ms=args.recv_timeout_ms,
        send_timeout_ms=args.send_timeout_ms,
        max_runtime_seconds=args.max_runtime_seconds,
        no_gui=True,
        writes_files=False,
        gta_pid=gta_process.pid,
    )
    emit(
        "preflight",
        **diagnostic_snapshot(gta_process, python_process, baseline_sizes),
    )

    try:
        # Test A intentionally never sends StartRecording or StopRecording.
        client.sendMessage(Start(scenario=scenario, dataset=dataset))
        start_sent = True
        time.sleep(1)

        for index in range(1, args.samples + 1):
            elapsed_before_recv = time.monotonic() - started_at
            if elapsed_before_recv >= args.max_runtime_seconds:
                failure = {
                    "type": "overall_timeout",
                    "elapsed_seconds": round(elapsed_before_recv, 3),
                }
                break

            try:
                frame, metadata_raw, message = receive_message(client)
            except zmq.error.Again as error:
                failure = {
                    "type": "receive_timeout",
                    "phase": getattr(error, "receive_phase", "unknown"),
                    "timeout_ms": args.recv_timeout_ms,
                }
                break

            received_at = time.monotonic()
            if previous_received_at is not None:
                max_interarrival_seconds = max(
                    max_interarrival_seconds, received_at - previous_received_at
                )
            previous_received_at = received_at

            frame_length = len(frame)
            metadata_length = len(metadata_raw)
            frame_lengths.append(frame_length)
            metadata_lengths.append(metadata_length)
            last_successful_frame = index

            present_sensor_keys = {key for key in SENSOR_KEYS if key in message}
            unexpected_sensor_keys.update(present_sensor_keys)
            if present_sensor_keys:
                failure = {
                    "type": "test_a_sensor_payload_present",
                    "sensor_keys": sorted(present_sensor_keys),
                }
                break
            missing_metadata = [key for key in ("location", "time") if key not in message]
            if missing_metadata:
                failure = {
                    "type": "test_a_metadata_missing",
                    "keys": missing_metadata,
                }
                break
            if frame_length == 0:
                failure = {"type": "empty_rgb_frame"}
                break

            should_report = index == 1 or index % args.report_every == 0 or index == args.samples
            if should_report:
                emit(
                    "sample",
                    sample=index,
                    elapsed_seconds=round(received_at - started_at, 3),
                    rgb_bytes=frame_length,
                    metadata_bytes=metadata_length,
                    location=message.get("location"),
                    location_bytes=payload_length(message.get("location")),
                    time_bytes=payload_length(message.get("time")),
                    metadata_keys=sorted(message.keys()),
                    sensor_keys=sorted(present_sensor_keys),
                    **diagnostic_snapshot(gta_process, python_process, baseline_sizes),
                )

        elapsed_seconds = time.monotonic() - started_at
        if failure is None and last_successful_frame != args.samples:
            failure = {
                "type": "incomplete",
                "expected": args.samples,
                "received": last_successful_frame,
            }

        emit(
            "result",
            status="PASS" if failure is None else "FAIL",
            test="A",
            expected_frames=args.samples,
            last_successful_frame=last_successful_frame,
            elapsed_seconds=round(elapsed_seconds, 3),
            effective_hz=(
                round(last_successful_frame / elapsed_seconds, 3)
                if elapsed_seconds > 0
                else None
            ),
            rgb_bytes_min=min(frame_lengths) if frame_lengths else 0,
            rgb_bytes_max=max(frame_lengths) if frame_lengths else 0,
            metadata_bytes_min=min(metadata_lengths) if metadata_lengths else 0,
            metadata_bytes_max=max(metadata_lengths) if metadata_lengths else 0,
            max_interarrival_seconds=round(max_interarrival_seconds, 3),
            unexpected_sensor_keys=sorted(unexpected_sensor_keys),
            failure=failure,
            **diagnostic_snapshot(gta_process, python_process, baseline_sizes),
        )
        return 0 if failure is None else 3
    except (zmq.ZMQError, json.JSONDecodeError, UnicodeDecodeError) as error:
        emit(
            "error",
            error_type=type(error).__name__,
            error=str(error),
            last_successful_frame=last_successful_frame,
            **diagnostic_snapshot(gta_process, python_process, baseline_sizes),
        )
        return 3
    finally:
        if start_sent:
            try:
                client.sendMessage(Stop())
            except Exception as error:
                emit(
                    "cleanup_warning",
                    error_type=type(error).__name__,
                    error=str(error),
                )
        client.close()
        client.context.term()


if __name__ == "__main__":
    raise SystemExit(main())

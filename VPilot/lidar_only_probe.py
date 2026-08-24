#!/usr/bin/env python3

import argparse
import json
import time

import psutil
import zmq

from deepgtav.client import Client
from deepgtav.messages import (
    Dataset,
    Scenario,
    Start,
    StartRecording,
    Stop,
    StopRecording,
)
from rgb_metadata_probe import (
    baseline_log_sizes,
    diagnostic_snapshot,
    emit,
    find_single_gta_process,
    payload_length,
    receive_message,
)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Stability matrix Test C: LiDAR only, continuous Recording."
    )
    parser.add_argument("--frame-width", type=int, default=1920)
    parser.add_argument("--frame-height", type=int, default=1080)
    parser.add_argument("--samples", type=int, default=150)
    parser.add_argument("--max-lidar-distance", type=float, default=120.0)
    parser.add_argument("--recv-timeout-ms", type=int, default=15_000)
    parser.add_argument("--send-timeout-ms", type=int, default=5_000)
    parser.add_argument("--max-runtime-seconds", type=float, default=600.0)
    parser.add_argument("--report-every", type=int, default=25)
    parser.add_argument(
        "--sensor-start-deadline",
        type=int,
        default=10,
        help="Fail if LiDAR has not become non-empty by this message.",
    )
    args = parser.parse_args()
    if args.samples <= 0:
        parser.error("--samples must be positive")
    if args.max_lidar_distance <= 0:
        parser.error("--max-lidar-distance must be positive")
    if args.report_every <= 0:
        parser.error("--report-every must be positive")
    if args.recv_timeout_ms <= 0 or args.send_timeout_ms <= 0:
        parser.error("socket timeouts must be positive")
    if args.max_runtime_seconds <= 0:
        parser.error("--max-runtime-seconds must be positive")
    if not 1 <= args.sensor_start_deadline <= args.samples:
        parser.error("--sensor-start-deadline must be between 1 and --samples")
    return args


def make_dataset(args):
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
        exportLiDAR=True,
        exportLiDARRaycast=False,
        maxLidarDist=args.max_lidar_distance,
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


def sensor_payload_length(value):
    if value is None or value == "":
        return 0
    if isinstance(value, (list, tuple, dict)) and not value:
        return 0
    return payload_length(value)


def main():
    args = parse_args()
    try:
        gta_process = find_single_gta_process()
    except RuntimeError as error:
        emit("preflight_error", test="C", error=str(error))
        return 4

    python_process = psutil.Process()
    gta_process.cpu_percent(interval=None)
    python_process.cpu_percent(interval=None)
    baseline_sizes = baseline_log_sizes()

    client = Client(ip="127.0.0.1", port=8000)
    client.socket.setsockopt(zmq.RCVTIMEO, args.recv_timeout_ms)
    client.socket.setsockopt(zmq.SNDTIMEO, args.send_timeout_ms)
    client.socket.setsockopt(zmq.LINGER, 0)

    scenario = Scenario(drivingMode=[786603, 15.0])
    dataset = make_dataset(args)
    start_sent = False
    recording_started = False
    last_successful_frame = 0
    first_lidar_frame = None
    lidar_samples = 0
    frame_lengths = []
    metadata_lengths = []
    lidar_lengths = []
    unexpected_sensor_keys = set()
    max_interarrival_seconds = 0.0
    max_interarrival_from_frame = None
    max_interarrival_to_frame = None
    previous_received_at = None
    failure = None
    started_at = time.monotonic()

    emit(
        "config",
        test="C",
        dataset="RGB + metadata + LiDAR only",
        samples=args.samples,
        recording_policy="continuous",
        bbox_enabled=False,
        segmentation_enabled=False,
        lidar_enabled=True,
        max_lidar_distance=args.max_lidar_distance,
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
        test="C",
        **diagnostic_snapshot(gta_process, python_process, baseline_sizes),
    )

    try:
        client.sendMessage(Start(scenario=scenario, dataset=dataset))
        start_sent = True
        time.sleep(1)
        client.sendMessage(StartRecording())
        recording_started = True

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
                interarrival_seconds = received_at - previous_received_at
                if interarrival_seconds > max_interarrival_seconds:
                    max_interarrival_seconds = interarrival_seconds
                    max_interarrival_from_frame = index - 1
                    max_interarrival_to_frame = index
            previous_received_at = received_at

            frame_length = len(frame)
            metadata_length = len(metadata_raw)
            lidar_length = sensor_payload_length(message.get("LiDAR"))
            frame_lengths.append(frame_length)
            metadata_lengths.append(metadata_length)
            lidar_lengths.append(lidar_length)
            last_successful_frame = index

            if lidar_length > 0:
                lidar_samples += 1
                if first_lidar_frame is None:
                    first_lidar_frame = index

            for key in (
                "bbox2d",
                "bbox2dUnprocessed",
                "segmentationImage",
                "instanceSegmentationImage",
                "instanceSegmentationImageColor",
                "LiDARRaycast",
                "LiDARDepthStats",
            ):
                if key in message and sensor_payload_length(message.get(key)) > 0:
                    unexpected_sensor_keys.add(key)

            if unexpected_sensor_keys:
                failure = {
                    "type": "test_c_unexpected_sensor_payload",
                    "keys": sorted(unexpected_sensor_keys),
                }
                break
            if frame_length == 0:
                failure = {"type": "empty_rgb_frame"}
                break
            if index == args.sensor_start_deadline and first_lidar_frame is None:
                failure = {
                    "type": "lidar_never_started",
                    "deadline_frame": args.sensor_start_deadline,
                }
                break

            should_report = (
                index == 1 or index % args.report_every == 0 or index == args.samples
            )
            if should_report:
                emit(
                    "sample",
                    test="C",
                    sample=index,
                    elapsed_seconds=round(received_at - started_at, 3),
                    rgb_bytes=frame_length,
                    metadata_bytes=metadata_length,
                    lidar_bytes=lidar_length,
                    unexpected_sensor_keys=sorted(unexpected_sensor_keys),
                    first_lidar_frame=first_lidar_frame,
                    **diagnostic_snapshot(
                        gta_process, python_process, baseline_sizes
                    ),
                )

        elapsed_seconds = time.monotonic() - started_at
        if failure is None and last_successful_frame != args.samples:
            failure = {
                "type": "incomplete",
                "expected": args.samples,
                "received": last_successful_frame,
            }
        if failure is None and first_lidar_frame is None:
            failure = {"type": "lidar_never_started"}

        emit(
            "result",
            status="PASS" if failure is None else "FAIL",
            test="C",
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
            lidar_bytes_min=min(lidar_lengths) if lidar_lengths else 0,
            lidar_bytes_max=max(lidar_lengths) if lidar_lengths else 0,
            lidar_samples=lidar_samples,
            first_lidar_frame=first_lidar_frame,
            unexpected_sensor_keys=sorted(unexpected_sensor_keys),
            max_interarrival_seconds=round(max_interarrival_seconds, 3),
            max_interarrival_from_frame=max_interarrival_from_frame,
            max_interarrival_to_frame=max_interarrival_to_frame,
            failure=failure,
            **diagnostic_snapshot(gta_process, python_process, baseline_sizes),
        )
        return 0 if failure is None else 3
    except (zmq.ZMQError, json.JSONDecodeError, UnicodeDecodeError) as error:
        emit(
            "error",
            test="C",
            error_type=type(error).__name__,
            error=str(error),
            last_successful_frame=last_successful_frame,
            **diagnostic_snapshot(gta_process, python_process, baseline_sizes),
        )
        return 3
    finally:
        if start_sent:
            try:
                # The server consumes one command per game loop.  Stop output
                # first so it cannot start another blocking send before it
                # reaches StopRecording.
                client.sendMessage(Stop())
                if recording_started:
                    client.sendMessage(StopRecording())
                time.sleep(0.5)
            except Exception as error:
                emit(
                    "cleanup_warning",
                    test="C",
                    error_type=type(error).__name__,
                    error=str(error),
                )
        client.close()
        client.context.term()


if __name__ == "__main__":
    raise SystemExit(main())

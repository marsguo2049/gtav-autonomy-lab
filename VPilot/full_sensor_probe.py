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
        description=(
            "Stability matrix Test D/E: bbox + segmentation + LiDAR at a "
            "configured low rate, with continuous or pulsed Recording."
        )
    )
    parser.add_argument("--frame-width", type=int, default=1920)
    parser.add_argument("--frame-height", type=int, default=1080)
    parser.add_argument("--samples", type=int, default=150)
    parser.add_argument("--rate", type=float, default=2.0)
    parser.add_argument("--max-lidar-distance", type=float, default=120.0)
    parser.add_argument("--recv-timeout-ms", type=int, default=15_000)
    parser.add_argument("--send-timeout-ms", type=int, default=5_000)
    parser.add_argument("--max-runtime-seconds", type=float, default=600.0)
    parser.add_argument("--report-every", type=int, default=25)
    parser.add_argument(
        "--record-every",
        type=int,
        default=0,
        help=(
            "Pulse Recording for one message every N messages; "
            "0 records continuously."
        ),
    )
    parser.add_argument(
        "--toggle-after",
        type=int,
        default=50,
        help="Start Recording pulses only after this many baseline messages.",
    )
    parser.add_argument(
        "--sensor-start-deadline",
        type=int,
        default=20,
        help="Fail if all requested sensor payload types have not appeared by this message.",
    )
    args = parser.parse_args()
    if args.samples <= 0:
        parser.error("--samples must be positive")
    if args.rate <= 0:
        parser.error("--rate must be positive")
    if args.max_lidar_distance <= 0:
        parser.error("--max-lidar-distance must be positive")
    if args.recv_timeout_ms <= 0 or args.send_timeout_ms <= 0:
        parser.error("socket timeouts must be positive")
    if args.max_runtime_seconds <= 0:
        parser.error("--max-runtime-seconds must be positive")
    if args.report_every <= 0:
        parser.error("--report-every must be positive")
    if args.record_every < 0:
        parser.error("--record-every cannot be negative")
    if args.record_every == 1:
        parser.error("--record-every must be 0 or at least 2")
    if args.toggle_after < 0 or args.toggle_after >= args.samples:
        parser.error("--toggle-after must be non-negative and below --samples")
    if not 1 <= args.sensor_start_deadline <= args.samples:
        parser.error("--sensor-start-deadline must be between 1 and --samples")
    return args


def make_dataset(args):
    return Dataset(
        rate=args.rate,
        location=True,
        time=True,
        exportBBox2D=True,
        exportBBox2DUnprocessed=False,
        occlusionImage=False,
        unusedStencilIPixelmage=False,
        segmentationImage=True,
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
    test_id = "E" if args.record_every > 0 else "D"
    try:
        gta_process = find_single_gta_process()
    except RuntimeError as error:
        emit("preflight_error", test=test_id, error=str(error))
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
    recording_active = False
    recording_ever_started = False
    recording_commands = 0
    last_successful_frame = 0
    first_frames = {"bbox2d": None, "segmentationImage": None, "LiDAR": None}
    nonempty_samples = {"bbox2d": 0, "segmentationImage": 0, "LiDAR": 0}
    lengths = {
        "rgb": [],
        "metadata": [],
        "bbox2d": [],
        "segmentationImage": [],
        "LiDAR": [],
    }
    previous_received_at = None
    max_interarrival_seconds = 0.0
    max_interarrival_from_frame = None
    max_interarrival_to_frame = None
    failure = None
    started_at = time.monotonic()

    emit(
        "config",
        test=test_id,
        dataset="RGB + metadata + bbox2d + segmentationImage + LiDAR",
        samples=args.samples,
        configured_rate_hz=args.rate,
        recording_policy=(
            "continuous"
            if args.record_every == 0
            else (
                f"pulse_one_message_every_{args.record_every}"
                f"_after_{args.toggle_after}"
            )
        ),
        record_every=args.record_every,
        toggle_after=args.toggle_after,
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
        test=test_id,
        **diagnostic_snapshot(gta_process, python_process, baseline_sizes),
    )

    try:
        client.sendMessage(Start(scenario=scenario, dataset=dataset))
        start_sent = True
        time.sleep(1)
        if args.record_every == 0:
            client.sendMessage(StartRecording())
            recording_active = True
            recording_ever_started = True
            recording_commands += 1

        for index in range(1, args.samples + 1):
            elapsed_before_recv = time.monotonic() - started_at
            if elapsed_before_recv >= args.max_runtime_seconds:
                failure = {
                    "type": "overall_timeout",
                    "elapsed_seconds": round(elapsed_before_recv, 3),
                }
                break

            if args.record_every > 0 and index > args.toggle_after:
                if index % args.record_every == 0:
                    client.sendMessage(StartRecording())
                    recording_active = True
                    recording_ever_started = True
                    recording_commands += 1
                    emit(
                        "recording_command",
                        test=test_id,
                        sample=index,
                        command="StartRecording",
                        command_count=recording_commands,
                    )
                elif index % args.record_every == 1:
                    client.sendMessage(StopRecording())
                    recording_active = False
                    recording_commands += 1
                    emit(
                        "recording_command",
                        test=test_id,
                        sample=index,
                        command="StopRecording",
                        command_count=recording_commands,
                    )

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
                gap = received_at - previous_received_at
                if gap > max_interarrival_seconds:
                    max_interarrival_seconds = gap
                    max_interarrival_from_frame = index - 1
                    max_interarrival_to_frame = index
            previous_received_at = received_at

            current_lengths = {
                "rgb": len(frame),
                "metadata": len(metadata_raw),
                "bbox2d": sensor_payload_length(message.get("bbox2d")),
                "segmentationImage": sensor_payload_length(
                    message.get("segmentationImage")
                ),
                "LiDAR": sensor_payload_length(message.get("LiDAR")),
            }
            for key, value in current_lengths.items():
                lengths[key].append(value)
            last_successful_frame = index

            for key in first_frames:
                if current_lengths[key] > 0:
                    nonempty_samples[key] += 1
                    if first_frames[key] is None:
                        first_frames[key] = index

            if current_lengths["rgb"] == 0:
                failure = {"type": "empty_rgb_frame"}
                break
            if args.record_every == 0 and index == args.sensor_start_deadline:
                missing = [key for key, value in first_frames.items() if value is None]
                if missing:
                    failure = {
                        "type": "requested_sensor_never_started",
                        "deadline_frame": args.sensor_start_deadline,
                        "missing": missing,
                    }
                    break

            should_report = (
                index == 1 or index % args.report_every == 0 or index == args.samples
            )
            if should_report:
                emit(
                    "sample",
                    test=test_id,
                    sample=index,
                    recording_active=recording_active,
                    elapsed_seconds=round(received_at - started_at, 3),
                    rgb_bytes=current_lengths["rgb"],
                    metadata_bytes=current_lengths["metadata"],
                    bbox2d_bytes=current_lengths["bbox2d"],
                    segmentation_bytes=current_lengths["segmentationImage"],
                    lidar_bytes=current_lengths["LiDAR"],
                    first_frames=first_frames,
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
        if failure is None:
            missing = [key for key, value in first_frames.items() if value is None]
            if missing:
                failure = {"type": "requested_sensor_never_started", "missing": missing}

        result_lengths = {}
        for key, values in lengths.items():
            result_lengths[f"{key}_bytes_min"] = min(values) if values else 0
            result_lengths[f"{key}_bytes_max"] = max(values) if values else 0

        emit(
            "result",
            status="PASS" if failure is None else "FAIL",
            test=test_id,
            expected_frames=args.samples,
            last_successful_frame=last_successful_frame,
            elapsed_seconds=round(elapsed_seconds, 3),
            effective_hz=(
                round(last_successful_frame / elapsed_seconds, 3)
                if elapsed_seconds > 0
                else None
            ),
            configured_rate_hz=args.rate,
            record_every=args.record_every,
            toggle_after=args.toggle_after,
            recording_commands=recording_commands,
            first_frames=first_frames,
            nonempty_samples=nonempty_samples,
            max_interarrival_seconds=round(max_interarrival_seconds, 3),
            max_interarrival_from_frame=max_interarrival_from_frame,
            max_interarrival_to_frame=max_interarrival_to_frame,
            failure=failure,
            **result_lengths,
            **diagnostic_snapshot(gta_process, python_process, baseline_sizes),
        )
        return 0 if failure is None else 3
    except (zmq.ZMQError, json.JSONDecodeError, UnicodeDecodeError) as error:
        emit(
            "error",
            test=test_id,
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
                if recording_ever_started:
                    client.sendMessage(StopRecording())
                time.sleep(0.5)
            except Exception as error:
                emit(
                    "cleanup_warning",
                    test=test_id,
                    error_type=type(error).__name__,
                    error=str(error),
                )
        client.close()
        client.context.term()


if __name__ == "__main__":
    raise SystemExit(main())

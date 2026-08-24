#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import base64
import os
import time
from math import sqrt

import cv2
import matplotlib
import numpy as np
import zmq

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from deepgtav.client import Client
from deepgtav.messages import (
    Dataset,
    GoToLocation,
    Scenario,
    SetCameraPositionAndRotation,
    Start,
    StartRecording,
    Stop,
    StopRecording,
    frame2numpy,
)
from utils.BoundingBoxes import (
    add_bboxes,
    parseBBox_YoloFormatStringToImage,
    parseBBoxesVisDroneStyle,
)
from utils.utils import getRunCount, save_image_and_bbox, save_meta_data


WINDOW_SEGMENTATION = "SegmentationBBox"
WINDOW_LIDAR = "LiDAR"


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Bounded DeepGTAV driving and sensor presentation. The vehicle is "
            "controlled by GTA's built-in driving AI unless a later external "
            "controller sends manual Commands."
        )
    )
    parser.add_argument("-l", "--host", default="127.0.0.1")
    parser.add_argument("-p", "--port", type=int, default=8000)
    parser.add_argument(
        "-s",
        "--save-dir",
        default=os.path.join(os.path.dirname(__file__), "output"),
    )
    parser.add_argument("--frame-width", type=int, default=1920)
    parser.add_argument("--frame-height", type=int, default=1080)
    parser.add_argument("--rate", type=float, default=2.0)
    parser.add_argument("--max-frames", type=int, default=120)
    parser.add_argument("--max-runtime-seconds", type=float, default=240.0)
    parser.add_argument("--recv-timeout-ms", type=int, default=15_000)
    parser.add_argument("--send-timeout-ms", type=int, default=5_000)
    parser.add_argument("--report-every", type=int, default=10)
    parser.add_argument(
        "--record-every",
        type=int,
        default=0,
        help=(
            "0 keeps Recording active continuously; N pulses Recording for "
            "one message every N messages after --toggle-after."
        ),
    )
    parser.add_argument("--toggle-after", type=int, default=50)
    parser.add_argument(
        "--save-data",
        action="store_true",
        help="Write images, labels, metadata, and previews to --save-dir.",
    )
    parser.add_argument("--no-preview", action="store_true")
    parser.add_argument("--preview-width", type=int, default=800)
    parser.add_argument("--preview-height", type=int, default=440)
    parser.add_argument(
        "--preview-left",
        type=int,
        default=10,
        help="Desktop x coordinate for the first preview window.",
    )
    parser.add_argument(
        "--preview-top",
        type=int,
        default=1100,
        help=(
            "Desktop y coordinate for both previews. Keep this at or below "
            "the 1920x1080 capture rectangle to avoid recursive RGB capture."
        ),
    )
    parser.add_argument("--preview-gap", type=int, default=20)
    parser.add_argument(
        "--lidar-preview-points",
        type=int,
        default=50_000,
        help="Maximum points rendered in the preview only; payload stays complete.",
    )
    parser.add_argument("--target-x", type=float)
    parser.add_argument("--target-y", type=float)
    parser.add_argument("--target-z", type=float)
    parser.add_argument("--start-x", type=float)
    parser.add_argument("--start-y", type=float)
    parser.add_argument("--start-z", type=float)
    parser.add_argument("--target-speed", type=float, default=15.0)
    parser.add_argument("--target-radius", type=float, default=10.0)
    args = parser.parse_args()

    if args.port <= 0:
        parser.error("--port must be positive")
    if args.frame_width <= 0 or args.frame_height <= 0:
        parser.error("frame dimensions must be positive")
    if args.rate <= 0:
        parser.error("--rate must be positive")
    if args.max_frames <= 0:
        parser.error("--max-frames must be positive")
    if args.max_runtime_seconds <= 0:
        parser.error("--max-runtime-seconds must be positive")
    if args.recv_timeout_ms <= 0 or args.send_timeout_ms <= 0:
        parser.error("socket timeouts must be positive")
    if args.report_every <= 0:
        parser.error("--report-every must be positive")
    if args.record_every < 0 or args.record_every == 1:
        parser.error("--record-every must be 0 or at least 2")
    if args.toggle_after < 0:
        parser.error("--toggle-after cannot be negative")
    if args.preview_width <= 0 or args.preview_height <= 0:
        parser.error("preview dimensions must be positive")
    if args.preview_left < 0 or args.preview_top < 0 or args.preview_gap < 0:
        parser.error("preview position and gap cannot be negative")
    if args.lidar_preview_points <= 0:
        parser.error("--lidar-preview-points must be positive")
    if args.target_speed <= 0 or args.target_radius <= 0:
        parser.error("target speed and radius must be positive")

    target_values = (args.target_x, args.target_y, args.target_z)
    if any(value is not None for value in target_values) and not all(
        value is not None for value in target_values
    ):
        parser.error("--target-x, --target-y, and --target-z must be used together")
    start_values = (args.start_x, args.start_y, args.start_z)
    if any(value is not None for value in start_values) and not all(
        value is not None for value in start_values
    ):
        parser.error("--start-x, --start-y, and --start-z must be used together")
    args.save_dir = os.path.normpath(args.save_dir)
    return args


def make_dataset(args):
    return Dataset(
        rate=args.rate,
        location=True,
        time=True,
        exportBBox2D=True,
        exportBBox2DUnprocessed=False,
        occlusionImage=False,
        segmentationImage=True,
        instanceSegmentationImage=False,
        instanceSegmentationImageColor=False,
        exportLiDAR=True,
        exportLiDARRaycast=False,
        maxLidarDist=120,
        export2DPointmap=False,
        exportDepthBuffer=False,
        frame=[args.frame_width, args.frame_height],
        screenResolution=[1920, 1080],
    )


def prepare_output(args):
    if not args.save_data:
        return None
    for directory in (
        "images",
        "labels",
        "meta_data",
        "image",
        "SegmentationAndBBox",
        "LiDAR",
    ):
        os.makedirs(os.path.join(args.save_dir, directory), exist_ok=True)
    return getRunCount(args.save_dir)


def prepare_windows(args):
    if args.no_preview:
        return
    cv2.namedWindow(WINDOW_SEGMENTATION, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW_SEGMENTATION, args.preview_width, args.preview_height)
    cv2.moveWindow(
        WINDOW_SEGMENTATION,
        args.preview_left,
        args.preview_top,
    )
    cv2.namedWindow(WINDOW_LIDAR, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW_LIDAR, args.preview_width, args.preview_height)
    cv2.moveWindow(
        WINDOW_LIDAR,
        args.preview_left + args.preview_width + args.preview_gap,
        args.preview_top,
    )


def decode_segmentation(encoded):
    payload = np.frombuffer(base64.b64decode(encoded), np.uint8)
    image = cv2.imdecode(payload, cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError("segmentationImage could not be decoded")
    return image


def make_lidar_preview(encoded, args):
    point_data = np.frombuffer(base64.b64decode(encoded), np.float32)
    if point_data.size == 0 or point_data.size % 4 != 0:
        raise ValueError(f"invalid LiDAR float count: {point_data.size}")
    point_data = point_data.reshape((-1, 4))

    if point_data.shape[0] > args.lidar_preview_points:
        step = int(np.ceil(point_data.shape[0] / args.lidar_preview_points))
        preview_data = point_data[::step]
    else:
        preview_data = point_data

    points3d = preview_data[:, :3]
    _, colors = np.unique(preview_data[:, 3], return_inverse=True)

    fig = plt.figure(
        figsize=(args.preview_width / 100, args.preview_height / 100),
        dpi=100,
    )
    try:
        axis = fig.add_subplot(111, projection="3d")
        axis.set_xlim([-5, 100])
        axis.set_ylim([-40, 40])
        axis.set_zlim([-2, 20])
        axis.view_init(elev=15, azim=180)
        axis.set_title(
            f"LiDAR preview: {preview_data.shape[0]:,}/"
            f"{point_data.shape[0]:,} points"
        )
        axis.scatter(
            points3d[:, 0],
            points3d[:, 1],
            points3d[:, 2],
            c=colors,
            s=1,
        )
        fig.tight_layout()
        fig.canvas.draw()
        rgba = np.asarray(fig.canvas.buffer_rgba())
        return cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR)
    finally:
        plt.close(fig)


def location_distance(location, target):
    if not isinstance(location, (list, tuple)) or len(location) < 3:
        return None
    return sqrt(
        (float(location[0]) - target[0]) ** 2
        + (float(location[1]) - target[1]) ** 2
        + (float(location[2]) - target[2]) ** 2
    )


def main():
    args = parse_args()
    run_count = prepare_output(args)
    prepare_windows(args)

    client = Client(ip=args.host, port=args.port)
    client.socket.setsockopt(zmq.RCVTIMEO, args.recv_timeout_ms)
    client.socket.setsockopt(zmq.SNDTIMEO, args.send_timeout_ms)
    client.socket.setsockopt(zmq.LINGER, 0)

    scenario_location = (
        [args.start_x, args.start_y, args.start_z]
        if args.start_x is not None
        else None
    )
    scenario = Scenario(
        drivingMode=[786603, args.target_speed],
        location=scenario_location,
    )
    dataset = make_dataset(args)
    target = None
    if args.target_x is not None:
        target = (args.target_x, args.target_y, args.target_z)

    start_sent = False
    recording_active = False
    recording_ever_started = False
    count = 0
    sensor_frames = 0
    started_at = time.monotonic()
    exit_reason = "max_frames"

    print(
        "CONFIG "
        f"max_frames={args.max_frames} rate={args.rate} "
        f"record_every={args.record_every} preview={not args.no_preview} "
        f"save_data={args.save_data} "
        f"fixed_start={scenario_location is not None} "
        "control="
        f"{'gtav_ai_goto' if target else 'gtav_ai_wander'}",
        flush=True,
    )

    try:
        client.sendMessage(Start(scenario=scenario, dataset=dataset))
        start_sent = True
        time.sleep(1)
        client.sendMessage(SetCameraPositionAndRotation(z=1.065))

        if target is not None:
            client.sendMessage(
                GoToLocation(
                    target[0],
                    target[1],
                    target[2],
                    speed=args.target_speed,
                )
            )
            print(f"TARGET x={target[0]} y={target[1]} z={target[2]}", flush=True)
        if args.record_every == 0:
            client.sendMessage(StartRecording())
            recording_active = True
            recording_ever_started = True

        for count in range(1, args.max_frames + 1):
            elapsed = time.monotonic() - started_at
            if elapsed >= args.max_runtime_seconds:
                exit_reason = "overall_timeout"
                raise TimeoutError(
                    f"presentation exceeded {args.max_runtime_seconds:.1f} seconds"
                )

            if args.record_every > 0 and count > args.toggle_after:
                if count % args.record_every == 0:
                    client.sendMessage(StartRecording())
                    recording_active = True
                    recording_ever_started = True
                elif count % args.record_every == 1:
                    client.sendMessage(StopRecording())
                    recording_active = False

            message = client.recvMessage()
            if message is None:
                continue

            encoded_segmentation = message.get("segmentationImage")
            encoded_lidar = message.get("LiDAR")
            has_segmentation = bool(encoded_segmentation)
            has_lidar = bool(encoded_lidar)
            if has_segmentation or has_lidar:
                sensor_frames += 1

            filename = (
                f"{run_count:04}_{count:010}.png"
                if run_count is not None
                else None
            )

            if has_segmentation:
                bboxes = parseBBoxesVisDroneStyle(message.get("bbox2d", ""))
                rgb_image = frame2numpy(
                    message["frame"],
                    (args.frame_width, args.frame_height),
                )
                bbox_image = add_bboxes(
                    rgb_image,
                    parseBBox_YoloFormatStringToImage(bboxes),
                )
                segmentation = decode_segmentation(encoded_segmentation)
                if segmentation.shape[:2] != bbox_image.shape[:2]:
                    segmentation = cv2.resize(
                        segmentation,
                        (bbox_image.shape[1], bbox_image.shape[0]),
                    )
                combined = cv2.addWeighted(
                    bbox_image,
                    0.5,
                    segmentation,
                    0.5,
                    0.0,
                )

                if not args.no_preview:
                    cv2.imshow(WINDOW_SEGMENTATION, combined)

                if args.save_data:
                    stem = filename[:-4]
                    save_image_and_bbox(args.save_dir, stem, rgb_image, bboxes)
                    save_meta_data(
                        args.save_dir,
                        stem,
                        message.get("location"),
                        message.get("HeightAboveGround"),
                        message.get("CameraPosition"),
                        message.get("CameraAngle"),
                        message.get("time"),
                        "CLEAR",
                    )
                    cv2.imwrite(
                        os.path.join(args.save_dir, "image", filename),
                        bbox_image,
                    )
                    cv2.imwrite(
                        os.path.join(
                            args.save_dir,
                            "SegmentationAndBBox",
                            filename,
                        ),
                        combined,
                    )

            if has_lidar:
                lidar_preview = make_lidar_preview(encoded_lidar, args)
                if not args.no_preview:
                    cv2.imshow(WINDOW_LIDAR, lidar_preview)
                if args.save_data:
                    cv2.imwrite(
                        os.path.join(args.save_dir, "LiDAR", filename),
                        lidar_preview,
                    )

            distance = (
                location_distance(message.get("location"), target)
                if target is not None
                else None
            )
            if count == 1 or count % args.report_every == 0:
                distance_text = (
                    f" distance_to_target={distance:.1f}"
                    if distance is not None
                    else ""
                )
                print(
                    "FRAME "
                    f"count={count} recording={recording_active} "
                    f"segmentation={has_segmentation} lidar={has_lidar}"
                    f"{distance_text}",
                    flush=True,
                )

            if distance is not None and distance <= args.target_radius:
                exit_reason = "target_reached"
                break

            if not args.no_preview:
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    exit_reason = "user_requested"
                    break

        print(
            "RESULT "
            f"status=PASS frames={count} sensor_frames={sensor_frames} "
            f"exit_reason={exit_reason}",
            flush=True,
        )
        return 0
    except zmq.error.Again:
        exit_reason = "receive_timeout"
        print(
            "RESULT "
            f"status=FAIL frames={count} sensor_frames={sensor_frames} "
            f"exit_reason={exit_reason} timeout_ms={args.recv_timeout_ms}",
            flush=True,
        )
        return 3
    except (KeyboardInterrupt, TimeoutError) as error:
        if isinstance(error, KeyboardInterrupt):
            exit_reason = "keyboard_interrupt"
            status = "PASS"
            return_code = 0
        else:
            status = "FAIL"
            return_code = 3
        print(
            "RESULT "
            f"status={status} frames={count} sensor_frames={sensor_frames} "
            f"exit_reason={exit_reason} detail={error}",
            flush=True,
        )
        return return_code
    finally:
        if start_sent:
            try:
                client.sendMessage(Stop())
                if recording_ever_started:
                    client.sendMessage(StopRecording())
                time.sleep(0.5)
            except Exception as error:
                print(
                    f"CLEANUP_WARNING type={type(error).__name__} detail={error}",
                    flush=True,
                )
        client.close()
        client.context.term()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    raise SystemExit(main())

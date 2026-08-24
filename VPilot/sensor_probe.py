#!/usr/bin/env python3

import argparse
import sys
import time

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


def payload_length(value):
    if value is None:
        return 0
    if isinstance(value, (bytes, bytearray, str, list, tuple, dict)):
        return len(value)
    return -1


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--frame-width", type=int, default=1920)
    parser.add_argument("--frame-height", type=int, default=1080)
    parser.add_argument("--samples", type=int, default=10)
    parser.add_argument(
        "--record-every",
        type=int,
        default=0,
        help="Toggle sensor recording every N messages; 0 records continuously.",
    )
    args = parser.parse_args()

    client = Client(ip="127.0.0.1", port=8000)
    client.socket.setsockopt(zmq.RCVTIMEO, 15_000)
    client.socket.setsockopt(zmq.SNDTIMEO, 5_000)
    client.socket.setsockopt(zmq.LINGER, 0)
    scenario = Scenario(drivingMode=[786603, 15.0])
    dataset = Dataset(
        location=True,
        time=True,
        exportBBox2D=True,
        segmentationImage=True,
        exportLiDAR=True,
        maxLidarDist=120,
        frame=[args.frame_width, args.frame_height],
        screenResolution=[1920, 1080],
    )

    try:
        client.sendMessage(Start(scenario=scenario, dataset=dataset))
        time.sleep(1)
        if args.record_every == 0:
            client.sendMessage(StartRecording())

        any_bbox = False
        any_segmentation = False
        any_lidar = False

        sensor_samples = 0
        for index in range(1, args.samples + 1):
            if args.record_every > 0 and index > 50:
                if index % args.record_every == 0:
                    client.sendMessage(StartRecording())
                elif index % args.record_every == 1:
                    client.sendMessage(StopRecording())

            message = client.recvMessage()
            bbox_length = payload_length(message.get("bbox2d"))
            segmentation_length = payload_length(message.get("segmentationImage"))
            lidar_length = payload_length(message.get("LiDAR"))
            frame_length = payload_length(message.get("frame"))

            any_bbox |= bbox_length > 0
            any_segmentation |= segmentation_length > 0
            any_lidar |= lidar_length > 0
            if segmentation_length > 0 or lidar_length > 0:
                sensor_samples += 1

            if (
                args.samples <= 25
                or index % 25 == 0
                or segmentation_length > 0
                or lidar_length > 0
            ):
                print(
                    f"sample={index:04d} frame={frame_length} bbox2d={bbox_length} "
                    f"segmentationImage={segmentation_length} LiDAR={lidar_length}",
                    flush=True,
                )

        print(
            "RESULT "
            f"bbox2d={any_bbox} segmentationImage={any_segmentation} "
            f"LiDAR={any_lidar} sensor_samples={sensor_samples}/{args.samples}",
            flush=True,
        )
        return 0 if any_segmentation and any_lidar else 2
    except zmq.error.Again:
        print("ERROR timed out waiting for DeepGTAV data", file=sys.stderr)
        return 3
    finally:
        try:
            client.sendMessage(Stop())
            client.sendMessage(StopRecording())
            time.sleep(0.5)
        except Exception as error:
            print(f"WARNING could not send Stop messages: {error}", file=sys.stderr)
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Drive the detector with saved warehouse RGB frames in an isolated ROS domain."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import cv2
from diagnostic_msgs.msg import DiagnosticArray
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def case(node, args, publisher, images, samples, size, threads, cap, worker, rate):
    samples.clear()
    parameters = {"model": args.weights.resolve(), "cpu_threads": threads, "input_size": size,
                  "max_inference_hz": float(cap), "use_sim_time": "false",
                  "image_topic": "/bench/image", "metrics_topic": "/bench/metrics",
                  "inference_worker": str(worker).lower()}
    command = [sys.executable, "-c", "from detector.person_detector import main; main()", "--ros-args"]
    for key, value in parameters.items():
        command += ["-p", f"{key}:={value}"]
    with subprocess.Popen(command, stdout=subprocess.DEVNULL) as detector:
        try:
            deadline = time.monotonic() + 15
            while not publisher.get_subscription_count():
                if detector.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError("detector failed to start")
                rclpy.spin_once(node, timeout_sec=.05)
            start = time.monotonic()
            index = 0
            while time.monotonic() - start < args.seconds:
                if time.monotonic() >= start + index / rate:
                    height, width, data = images[index % len(images)]
                    image = Image(height=height, width=width, encoding="bgr8", step=width * 3, data=data)
                    image.header.stamp = node.get_clock().now().to_msg()
                    image.header.frame_id = "replayed_optical"
                    publisher.publish(image)
                    index += 1
                rclpy.spin_once(node, timeout_sec=.005)
            elapsed = time.monotonic() - start
        finally:
            if detector.poll() is None:
                detector.terminate()
                detector.wait(timeout=8)
    if not samples:
        raise RuntimeError("received no detector metrics")
    result = {"size": size, "threads": threads, "cap_hz": cap, "worker": worker,
              "source_hz": rate, "published_frames": index, "completed_frames": len(samples),
              "completed_hz": len(samples) / elapsed,
              "callback_frames": int(samples[-1]["received"]),
              "overwritten": int(samples[-1]["overwritten"])}
    for field in ("inference_ms", "processing_ms", "queue_ms", "acquisition_to_publish_ms"):
        values = [float(sample[field]) for sample in samples]
        result[f"median_{field}"] = float(np.median(values))
        result[f"p95_{field}"] = float(np.percentile(values, 95))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("weights", type=Path)
    parser.add_argument("images", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=float, default=8.)
    parser.add_argument("--paired", action="store_true", help="repeat alternating 640/5 Hz A/B runs")
    args = parser.parse_args()
    if int(os.environ.get("ROS_DOMAIN_ID", "0")) == 0 or args.seconds <= 0:
        parser.error("use an isolated nonzero ROS domain and a positive duration")
    images = []
    for path in sorted(args.images.glob("*.png"))[::7][:24]:
        image = cv2.imread(str(path))
        if image is not None:
            images.append((*image.shape[:2], image.tobytes()))
    if not images:
        parser.error("no readable frames")
    samples, results = [], []
    rclpy.init()
    node = rclpy.create_node("runtime_detector_load")
    publisher = node.create_publisher(Image, "/bench/image", qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray, "/bench/metrics",
        lambda message: samples.append({item.key: item.value for item in message.status[0].values}), 10)
    try:
        matrix = (
            (640, 2, 3, False, 10), (640, 2, 5, False, 10), (640, 2, 8, False, 10),
            (640, 2, 3, True, 10), (640, 2, 5, True, 10), (640, 2, 8, True, 10),
            (480, 2, 5, True, 10), (640, 2, 5, True, 20),
        )
        if args.paired:
            matrix = tuple((640, 2, 5, worker, 10) for worker in (False, True, True, False))
        for size, threads, cap, worker, rate in matrix:
            result = case(node, args, publisher, images, samples, size, threads, cap, worker, rate)
            results.append(result)
            print(result, flush=True)
        with args.output.open("x") as output:
            json.dump(results, output, indent=2)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

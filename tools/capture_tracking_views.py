#!/usr/bin/env python3
"""Capture matched live RGB-D, detector boxes and exact optical TF at listed views."""

import argparse
from collections import OrderedDict
from pathlib import Path
import time

import cv2
from detector.messages import image_to_bgr
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray

from benchmark_search_runtime import stage_start


def stamp(message):
    value = message.header.stamp
    return value.sec * 1_000_000_000 + value.nanosec


def annotated_image(image, detections):
    raster = image_to_bgr(image).copy()
    for item in detections.detections:
        box = item.bbox
        x, y = box.center.position.x, box.center.position.y
        left, right = int(x - box.size_x / 2), int(x + box.size_x / 2)
        top, bottom = int(y - box.size_y / 2), int(y + box.size_y / 2)
        cv2.rectangle(raster, (left, top), (right, bottom), (30, 255, 30), 1)
        confidence = max((r.hypothesis.score for r in item.results), default=0.)
        cv2.putText(raster, f"{confidence:.2f}", (max(0, left), max(9, top - 3)),
                    cv2.FONT_HERSHEY_SIMPLEX, .35, (30, 255, 30), 1)
    return raster


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--view", nargs=4, action="append", default=[], metavar=("TAG", "X", "Y", "YAW"))
    parser.add_argument("--at-current", help="first capture at the robot's already-stationary pose")
    parser.add_argument("--approach-timeout", type=float, default=150.)
    parser.add_argument("--skip-unreachable", action="store_true")
    parser.add_argument("--return-to", nargs=3, type=float, metavar=("X", "Y", "YAW"))
    parser.add_argument("--seconds", type=float, default=6.)
    parser.add_argument("--pose-comparison", action="store_true",
                        help="require acquisition-stamped calibration and save base-to-optical TF")
    args = parser.parse_args()
    if not (args.at_current or args.view or args.return_to) or min(args.seconds, args.approach_timeout) <= 0:
        parser.error("specify a capture or return pose and positive time limits")
    args.directory.mkdir(parents=True)
    rclpy.init()
    node = rclpy.create_node("tracking_view_recorder")
    node.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
    tf = Buffer(node=node)
    listener = TransformListener(tf, node, spin_thread=False)
    messages = {key: OrderedDict() for key in ("rgb", "depth", "detections")}
    if args.pose_comparison:
        messages["calibration"] = OrderedDict()
    info = None

    def cache(key, message):
        queue = messages[key]
        queue[stamp(message)] = message
        while len(queue) > 120:
            queue.popitem(last=False)

    def camera_info(message):
        nonlocal info
        info = message
        if args.pose_comparison:
            cache("calibration", message)

    for key, topic, msg, qos in (
        ("rgb", "/rgbd_camera/image", Image, qos_profile_sensor_data),
        ("depth", "/rgbd_camera/depth_image", Image, qos_profile_sensor_data),
        ("detections", "/person_detections", Detection2DArray, 10),
    ):
        node.create_subscription(msg, topic, lambda item, key=key: cache(key, item), qos)
    node.create_subscription(CameraInfo, "/rgbd_camera/camera_info", camera_info, qos_profile_sensor_data)
    try:
        views = ([[args.at_current]] if args.at_current else []) + args.view
        for tag, *coordinates in views:
            if not tag.isidentifier():
                parser.error("view tags must be identifiers")
            if coordinates:
                try:
                    stage_start(node, tuple(map(float, coordinates)), timeout=args.approach_timeout)
                except RuntimeError as error:
                    if not args.skip_unreachable:
                        raise
                    print(f"{tag} skipped: {error}", flush=True)
                    continue
            directory = args.directory / tag
            directory.mkdir()
            start = node.get_clock().now().nanoseconds
            saved = set()
            annotated = 0
            deadline = time.monotonic() + args.seconds
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.05)
                stamps = sorted(set.intersection(*(set(queue) for queue in messages.values())) - saved)
                for value in stamps:
                    if value < start or info is None:
                        continue
                    batch = messages["detections"][value]
                    try:
                        pose = tf.lookup_transform("map", batch.header.frame_id,
                                                   Time.from_msg(batch.header.stamp))
                        if args.pose_comparison:
                            base_to_camera = tf.lookup_transform(
                                "base_link", batch.header.frame_id, Time.from_msg(batch.header.stamp))
                    except TransformException:
                        continue
                    rgb = messages["rgb"][value]
                    packed = {key: messages[key][value] for key in ("rgb", "depth", "detections")}
                    packed.update(camera=info, transform=pose)
                    if args.pose_comparison:
                        packed.update(camera=messages["calibration"][value],
                                      base_to_camera=base_to_camera)
                    pending = directory / f".{value}.part"
                    try:
                        with pending.open("xb") as stream:
                            np.savez_compressed(stream, **{
                                key: np.frombuffer(serialize_message(item), dtype=np.uint8)
                                for key, item in packed.items()})
                        pending.replace(directory / f"{value}.npz")
                    finally:
                        pending.unlink(missing_ok=True)
                    if len(saved) == 0:
                        cv2.imwrite(str(directory / f"{value}-context.png"), image_to_bgr(rgb))
                    if batch.detections and annotated < 3:
                        cv2.imwrite(str(directory / f"{value}.png"), annotated_image(rgb, batch))
                        annotated += 1
                    saved.add(value)
            print(f"{tag} recorded {len(saved)} exact frames, {annotated} annotated", flush=True)
        if args.return_to:
            stage_start(node, args.return_to, timeout=150.)
            print("Returned to the requested staging pose", flush=True)
    except (KeyboardInterrupt, ExternalShutdownException):
        print("Stopped synchronized capture", flush=True)
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

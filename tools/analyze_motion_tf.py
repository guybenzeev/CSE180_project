#!/usr/bin/env python3
"""Decompose the recorded map/odometry transform against Gazebo for a motion trial."""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from analyze_motion_diagnostics import serialize_csv, yaw
from compare_rgbd_gazebo import apply, interpolate, read_poses, ros_pose, synchronized_frame


def read_tf(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/tf", "/tf_static"]))
    buffer = Buffer(cache_time=Duration(seconds=1800))
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        message = deserialize_message(raw, TFMessage)
        set_transform = buffer.set_transform_static if topic == "/tf_static" else buffer.set_transform
        for transform in message.transforms:
            set_transform(transform, "recorded_bag")
    return buffer


def rotate_xy(point, theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.array([point[0] * c - point[1] * s, point[0] * s + point[1] * c])


def row_at(buffer, row, poses, stamps, camera_extrinsic):
    stamp = int(row["stamp"])
    time = Time(nanoseconds=stamp)
    try:
        map_odom = ros_pose(buffer.lookup_transform("map", "odom", time))
        odom_base = ros_pose(buffer.lookup_transform("odom", "base_link", time))
    except TransformException:
        return None
    world_base = interpolate(poses, stamps, stamp, .10e9)
    if world_base is None:
        return None
    odom_yaw = yaw(odom_base[1])
    world_correction_yaw = math.remainder(yaw(world_base[1]) - odom_yaw, 2 * math.pi)
    world_correction_xy = world_base[0][:2] - rotate_xy(odom_base[0][:2], world_correction_yaw)
    map_correction_yaw = yaw(map_odom[1])
    camera_bag = apply(map_odom, apply(odom_base, camera_extrinsic[0]))
    camera_world = apply(world_base, camera_extrinsic[0])
    camera_delta = np.asarray([float(row[k]) for k in ("camera_dx_m", "camera_dy_m", "camera_dz_m")])
    return dict(stamp=stamp, time_s=float(row["time_s"]), phase=row["phase"], label=row["label"],
                map_odom_x_m=float(map_odom[0][0]), map_odom_y_m=float(map_odom[0][1]),
                map_odom_yaw_rad=map_correction_yaw,
                independent_odom_x_m=float(world_correction_xy[0]),
                independent_odom_y_m=float(world_correction_xy[1]),
                independent_odom_yaw_rad=world_correction_yaw,
                correction_yaw_error_deg=math.degrees(math.remainder(
                    map_correction_yaw - world_correction_yaw, 2 * math.pi)),
                camera_xy_bag_vs_capture_m=float(np.linalg.norm(
                    (camera_bag - camera_world - camera_delta)[:2])))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path)
    parser.add_argument("analysis", type=Path)
    parser.add_argument("--model", default="turtlebot4")
    args = parser.parse_args()
    poses = read_poses(args.trial / "gazebo.jsonl", args.model)
    stamps = sorted(poses)
    buffer = read_tf(args.trial / "motion_bag")
    _, frame = synchronized_frame(next(iter(sorted(args.trial.glob("views/*/*.npz")))))
    camera_extrinsic = ros_pose(frame["base_to_camera"])
    with (args.analysis / "frames.csv").open() as stream:
        inputs = list(csv.DictReader(stream))
    rows = []
    for row in inputs:
        result = row_at(buffer, row, poses, stamps, camera_extrinsic)
        if result is not None:
            rows.append(result)
    serialize_csv(args.analysis / "tf-chain.csv", rows)
    if not rows:
        raise ValueError("no timestamp-matched map and odom transforms")
    closure = [r["camera_xy_bag_vs_capture_m"] for r in rows]
    summary = dict(rows=len(rows), missing=len(inputs) - len(rows),
                   median_capture_closure_m=float(np.median(closure)),
                   p95_capture_closure_m=float(np.quantile(closure, .95)),
                   max_capture_closure_m=max(closure),
                   peak_odometry_correction_yaw_error_deg=max(
                       abs(r["correction_yaw_error_deg"]) for r in rows))
    (args.analysis / "tf-chain-summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(f"{len(rows)}/{len(inputs)} matched TF chains; p95 bag-camera closure "
          f"{summary['p95_capture_closure_m']:.3f} m")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Project the same recorded RGB-D observations with TF and independent Gazebo poses."""

import argparse
from bisect import bisect_left
import hashlib
import json
from pathlib import Path

import numpy as np
from geometry_msgs.msg import TransformStamped
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import Detection2DArray

from probe_foreground_center import central_crop, depth_pixels, foreground_band


def read_poses(path, model):
    poses = {}
    with path.open() as stream:
        for line in stream:
            if not line.strip():
                continue
            packet = json.loads(line)
            header = packet["header"]["stamp"]
            stamp = int(header.get("sec", 0)) * 1_000_000_000 + int(header.get("nsec", 0))
            for pose in packet.get("pose", []):
                if pose.get("name") == model:
                    xyz = [pose["position"].get(key, 0.) for key in "xyz"]
                    quaternion = [pose["orientation"].get(key, 0.) for key in "xyzw"]
                    poses[stamp] = (np.asarray(xyz), np.asarray(quaternion))
                    break
    return poses


def interpolate(poses, stamps, query, max_gap_ns):
    end = bisect_left(stamps, query)
    if end < len(stamps) and stamps[end] == query:
        position, orientation = poses[query]
        return position, orientation / np.linalg.norm(orientation)
    if end == 0 or end == len(stamps):
        return None
    before, after = stamps[end - 1], stamps[end]
    if after - before > max_gap_ns:
        return None
    fraction = (query - before) / (after - before)
    p0, q0 = poses[before]
    p1, q1 = poses[after]
    if np.dot(q0, q1) < 0.:
        q1 = -q1
    orientation = q0 + fraction * (q1 - q0)
    return p0 + fraction * (p1 - p0), orientation / np.linalg.norm(orientation)


def ros_pose(stamped):
    t = stamped.transform.translation
    q = stamped.transform.rotation
    return np.array([t.x, t.y, t.z]), np.array([q.x, q.y, q.z, q.w])


def apply(pose, point):
    translation, quaternion = pose
    axis, w = quaternion[:3], quaternion[3]
    return translation + point + 2 * np.cross(axis, np.cross(axis, point) + w * point)


def acquisition(msg):
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def synchronized_frame(path):
    with np.load(path) as frame:
        output = {key: deserialize_message(frame[key].tobytes(), cls) for key, cls in
                  (("rgb", Image), ("depth", Image), ("camera", CameraInfo),
                   ("detections", Detection2DArray), ("transform", TransformStamped),
                   ("base_to_camera", TransformStamped))}
    stamp = acquisition(output["rgb"])
    header = output["rgb"].header
    if any(output[key].header != header for key in ("depth", "camera", "detections")):
        raise ValueError(f"mismatched calibration or image acquisition in {path}")
    return stamp, output


def compare_frame(frame, model_pose):
    calibration = frame["camera"]
    depth = frame["depth"]
    pixels = depth_pixels(depth)
    logged_camera = ros_pose(frame["transform"])
    base_camera = ros_pose(frame["base_to_camera"])
    result = dict(
        rgb_sha256=hashlib.sha256(bytes(frame["rgb"].data)).hexdigest(),
        depth_sha256=hashlib.sha256(bytes(depth.data)).hexdigest(),
        camera_delta_xyz_m=None, optical_axis_angle_deg=None, camera_rotation_deg=None,
        boxes=[])
    if model_pose is not None:
        world_camera_origin = apply(model_pose, base_camera[0])
        basis = np.eye(3)
        logged_axes = apply(logged_camera, basis) - logged_camera[0]
        world_axes = apply(model_pose, apply(base_camera, basis)) - world_camera_origin
        result["camera_delta_xyz_m"] = (logged_camera[0] - world_camera_origin).tolist()
        result["optical_axis_angle_deg"] = float(np.degrees(np.arccos(np.clip(
            np.dot(logged_axes[2], world_axes[2]), -1., 1.))))
        rotation_trace = np.sum(logged_axes * world_axes)
        result["camera_rotation_deg"] = float(np.degrees(np.arccos(np.clip(
            (rotation_trace - 1.) / 2., -1., 1.))))
    for index, item in enumerate(frame["detections"].detections):
        if not any(entry.hypothesis.class_id == "person" for entry in item.results):
            continue
        crop = central_crop(item.bbox, pixels)
        if crop is None:
            continue
        region, left, top = crop
        mask = foreground_band(region)
        if mask is None:
            continue
        height, width = region.shape
        u, v = left + (width - 1) / 2, top + (height - 1) / 2
        z = float(np.median(region[mask]))
        fx, fy, cx, cy = calibration.k[0], calibration.k[4], calibration.k[2], calibration.k[5]
        optical = np.array([(u - cx) * z / fx, (v - cy) * z / fy, z])
        row, col = np.nonzero(mask)
        tf_point = apply(logged_camera, optical)
        box = dict(
            ordinal=index, sample_uv=[u, v], optical_xyz_m=optical.tolist(),
            tf_xyz_m=tf_point.tolist(), gazebo_xyz_m=None, projection_delta_xyz_m=None,
            selected_uvd=np.column_stack((col + left, row + top, region[mask])).tolist())
        if model_pose is not None:
            gazebo_point = apply(model_pose, apply(base_camera, optical))
            box["gazebo_xyz_m"] = gazebo_point.tolist()
            box["projection_delta_xyz_m"] = (tf_point - gazebo_point).tolist()
        result["boxes"].append(box)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshots", type=Path)
    parser.add_argument("gazebo_jsonl", type=Path)
    parser.add_argument("--model", default="turtlebot4")
    parser.add_argument("--max-pose-gap", type=float, default=.10)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.max_pose_gap <= 0.:
        parser.error("--max-pose-gap must be positive")
    poses = read_poses(args.gazebo_jsonl, args.model)
    if not poses:
        parser.error(f"no stamped Gazebo poses for {args.model}")
    stamps = sorted(poses)
    rows, missing = [], []
    for path in sorted(args.snapshots.glob("*.npz")):
        stamp, frame = synchronized_frame(path)
        pose = interpolate(poses, stamps, stamp, args.max_pose_gap * 1e9)
        if pose is None:
            missing.append(stamp)
        rows.append(dict(stamp=stamp, **compare_frame(frame, pose)))
    with args.output.open("x") as output:
        json.dump(dict(frames=rows, missing_pose=missing), output)
        output.write("\n")
    print(f"{len(rows) - len(missing)} matched frames, {len(missing)} without a bracketing Gazebo pose, "
          f"{sum(len(row['boxes']) for row in rows)} measured boxes")


if __name__ == "__main__":
    main()

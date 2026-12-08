#!/usr/bin/env python3
"""Compare box-center and foreground XYZ estimates in existing synchronized captures."""

import argparse
import json
import math
from pathlib import Path

import numpy as np
from geometry_msgs.msg import TransformStamped
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import Detection2DArray


def foreground_band(depth):
    """Match the C++ foreground selection for the existing practice recordings."""
    valid = np.isfinite(depth) & (depth >= .3) & (depth <= 100.)
    values = np.sort(depth[valid])
    required = max(20, math.ceil(.25 * depth.size))
    if len(values) < required:
        return None
    inset_y, inset_x = (dimension // 4 for dimension in depth.shape)
    core = depth[inset_y:depth.shape[0] - inset_y, inset_x:depth.shape[1] - inset_x]
    core = core[np.isfinite(core) & (core >= .3) & (core <= 100.)]
    support = max(required, math.ceil(.30 * len(values)))
    start = 0
    while start < len(values):
        end = start + 1
        while (end < len(values) and values[end] - values[end - 1] <= np.float32(.25)
               and values[end] - values[start] <= np.float32(.65)):
            end += 1
        lower, upper = values[start], values[end - 1]
        central = np.count_nonzero((core >= lower) & (core <= upper))
        if end - start >= support and central and 4 * central >= core.size:
            return valid & (depth >= lower) & (depth <= upper)
        start = end
    return valid


def depth_pixels(depth):
    if depth.encoding != "32FC1":
        raise ValueError(f"expected 32FC1 depth, received {depth.encoding}")
    return np.ndarray((depth.height, depth.width), dtype=">f4" if depth.is_bigendian else "<f4",
                      buffer=bytes(depth.data), strides=(depth.step, 4))


def central_crop(box, pixels):
    u, v = box.center.position.x, box.center.position.y
    height, width = pixels.shape
    l, r = max(0., u - box.size_x/2), min(width, u + box.size_x/2)
    t, b = max(0., v - box.size_y/2), min(height, v + box.size_y/2)
    if r <= l or b <= t:
        return None
    trim_x, trim_y = (r - l)/4, (b - t)/4
    left, right = math.floor(l + trim_x), math.ceil(r - trim_x)
    top, bottom = math.floor(t + trim_y), math.ceil(b - trim_y)
    return pixels[top:bottom, left:right], left, top


def estimates(path):
    with np.load(path) as capture:
        camera, depth, detections, pose = (
            deserialize_message(capture[key].tobytes(), message) for key, message in
            (("camera", CameraInfo), ("depth", Image), ("detections", Detection2DArray),
             ("transform", TransformStamped)))
    pixels = depth_pixels(depth)
    t = pose.transform.translation
    camera_origin = np.array([t.x, t.y, t.z])
    quaternion = pose.transform.rotation
    axis = np.array([quaternion.x, quaternion.y, quaternion.z])

    def map_point(p):
        rotated = p + 2 * np.cross(axis, np.cross(axis, p) + quaternion.w * p)
        return rotated + camera_origin

    def project(u, v, distance):
        return np.array([(u - camera.k[2]) * distance / camera.k[0],
                         (v - camera.k[5]) * distance / camera.k[4], distance])

    for item in detections.detections:
        if not any(result.hypothesis.class_id == "person" for result in item.results):
            continue
        box = item.bbox
        crop = central_crop(box, pixels)
        if crop is None:
            continue
        region, left, top = crop
        height, width = region.shape
        mask = foreground_band(region)
        if mask is None:
            continue
        distances = region[mask]
        median = float(np.median(distances))
        row, column = np.nonzero(mask)
        sample_u, sample_v = left + (width - 1)/2, top + (height - 1)/2
        center = map_point(project(sample_u, sample_v, median))
        cloud = project(column + left, row + top, distances)
        cloud_center = map_point(np.median(cloud, axis=1))
        correction = .31 * min(1., box.size_x * median / camera.k[0])
        output = {}
        for name, point in (("box", center), ("foreground", cloud_center)):
            direction = point[:2] - camera_origin[:2]
            output[f"{name}_raw"] = point[:2]
            output[f"{name}_corrected"] = point[:2] + correction * direction / np.linalg.norm(direction)
        yield output, float(np.median(column + left) - sample_u)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", type=Path, nargs="+")
    parser.add_argument("--truth", type=float, nargs=2, metavar=("X", "Y"), required=True)
    args = parser.parse_args()
    truth = np.asarray(args.truth)
    results = {}
    for directory in args.directories:
        frames = [row for path in sorted(directory.glob("*.npz")) for row in estimates(path)]
        if not frames:
            results[directory.name] = {"localized": 0, "errors": {},
                                       "median_foreground_u_shift_px": None}
            continue
        errors = {}
        for name in frames[0][0]:
            distances = np.array([np.linalg.norm(points[name] - truth) for points, _ in frames])
            errors[name] = {"rmse_m": float(np.sqrt(np.mean(distances**2))),
                            "mean_m": float(np.mean(distances))}
        results[directory.name] = {"localized": len(frames), "errors": errors,
                                   "median_foreground_u_shift_px": float(np.median([u for _, u in frames]))}
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()

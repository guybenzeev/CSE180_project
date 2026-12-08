#!/usr/bin/env python3
"""Fit the fixed distortion of the warehouse map from a recorded survey.

The SLAM map drifts by up to about 0.25 m from the Gazebo world. This offline
tool aligns recorded scans to the map, compares the aligned robot pose with the
Gazebo robot pose, and fits a smooth quadratic pose offset. No person position
is used. The result is valid only for the map it was fitted on.

Record a bag with /scan /map /tf, and Gazebo poses with
  gz topic -e --json-output -t /world/warehouse/dynamic_pose/info > gazebo.jsonl
"""

import argparse
import json
import math

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message

LASER = (-0.04, 0.0, math.pi / 2)  # base_link to rplidar_link


def yaw(x, y, z, w):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/scan', '/map']))
    scans, grid = [], None
    while reader.has_next():
        topic, data, _ = reader.read_next()
        message = deserialize_message(data, types[topic])
        if topic == '/map':
            grid = message
        else:
            scans.append(message)
    return scans, grid


def read_poses(path, model):
    poses = []
    for line in open(path, encoding='utf-8'):
        try:
            message = json.loads(line)
        except json.JSONDecodeError:
            continue  # Interrupted final line.
        stamp = message['header']['stamp']
        for pose in message['pose']:
            if pose.get('name') == model:
                p, q = pose['position'], pose['orientation']
                poses.append((int(stamp.get('sec', 0)) + stamp.get('nsec', 0) * 1e-9,
                              p.get('x', 0.), p.get('y', 0.),
                              yaw(*(q.get(axis, 0.) for axis in 'xyzw'))))
    poses = np.array(sorted(set(poses)))
    poses[:, 3] = np.unwrap(poses[:, 3])
    return poses


def basis(x, y):
    """Match calibrate_pose in scan_localizer.cpp."""
    return np.stack([np.ones_like(x), x, y, x * x, x * y, y * y], axis=-1)


class Matcher:
    def __init__(self, grid):
        info = grid.info
        self.resolution = info.resolution
        self.origin = np.array([info.origin.position.x, info.origin.position.y])
        occupied = np.array(grid.data, np.int8).reshape(info.height, info.width) >= 65
        distance = cv2.distanceTransform((~occupied).astype(np.uint8), cv2.DIST_L2, 5)
        self.distance = (distance * self.resolution).astype(np.float32)
        self.dy, self.dx = (a.astype(np.float32) for a in np.gradient(
            cv2.GaussianBlur(self.distance, (0, 0), 1), self.resolution))

    def sample(self, field, points):
        uv = ((points - self.origin) / self.resolution - .5).astype(np.float32)
        return cv2.remap(field, uv[:, 0], uv[:, 1], cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=2.)[:, 0]

    def align(self, seed, points):
        pose = np.array(seed, float)
        prior = np.diag(1 / np.array([.5, .5, .1]) ** 2)
        information = min(1., 60 / len(points)) / .05 ** 2
        for iteration in range(25):
            width = max(.08, .4 * .8 ** iteration)
            c, s = math.cos(pose[2]), math.sin(pose[2])
            arm = points @ np.array([[c, s], [-s, c]])
            world = arm + pose[:2]
            distance = self.sample(self.distance, world)
            gx, gy = self.sample(self.dx, world), self.sample(self.dy, world)
            weight = information / (1 + (distance / width) ** 2) ** 2
            jacobian = np.c_[gx, gy, arm[:, 0] * gy - arm[:, 1] * gx]
            weighted = (jacobian * weight[:, None]).T
            pose += np.clip(np.linalg.solve(
                weighted @ jacobian + prior, -weighted @ distance - prior @ (pose - seed)), -.2, .2)
        return pose


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bag')
    parser.add_argument('gazebo_jsonl')
    parser.add_argument('output', help='ROS parameter YAML to write')
    parser.add_argument('--model', default='turtlebot4', help='Gazebo robot model name')
    parser.add_argument('--stride', type=int, default=10, help='use every Nth scan')
    args = parser.parse_args()
    cv2.setNumThreads(1)
    scans, grid = read_bag(args.bag)
    truth = read_poses(args.gazebo_jsonl, args.model)
    matcher = Matcher(grid)
    aligned, errors = [], []
    for scan in scans[::args.stride]:
        stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        if not truth[0, 0] <= stamp <= truth[-1, 0]:
            continue
        ranges = np.array(scan.ranges)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment + LASER[2]
        valid = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < scan.range_max)
        if valid.sum() < 50:
            continue
        points = np.c_[LASER[0] + ranges[valid] * np.cos(angles[valid]),
                       LASER[1] + ranges[valid] * np.sin(angles[valid])]
        actual = np.array([np.interp(stamp, truth[:, 0], truth[:, i]) for i in (1, 2, 3)])
        pose = matcher.align(actual, points)
        aligned.append(pose[:2])
        errors.append(pose - actual)
    aligned, errors = np.array(aligned), np.array(errors)
    terms = basis(aligned[:, 0], aligned[:, 1])
    coefficients = np.linalg.lstsq(terms, errors, rcond=None)[0]
    left = errors - terms @ coefficients
    for label, value in (('before', errors), ('after', left)):
        xy = np.hypot(value[:, 0], value[:, 1])
        print(f'{label}: scans={len(value)} xy median={np.median(xy):.3f} '
              f'p95={np.percentile(xy, 95):.3f} m, '
              f'yaw p95={math.degrees(np.percentile(abs(value[:, 2]), 95)):.2f} deg')
    with open(args.output, 'w', encoding='utf-8', newline='\n') as output:
        output.write(
            '# Generated by tools/fit_map_calibration.py. Valid only for the nav2_bringup\n'
            '# warehouse map. Rows: x (m), y (m), yaw (rad) offset of the map from Gazebo.\n'
            '# Columns: 1, x, y, x^2, x*y, y^2 in map metres.\n'
            '/**:\n  ros__parameters:\n    map_calibration: [\n')
        output.write(',\n'.join('      ' + ', '.join(f'{v:.6e}' for v in row)
                                for row in coefficients.T))
        output.write(']\n')


if __name__ == '__main__':
    main()

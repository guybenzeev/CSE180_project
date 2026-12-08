#!/usr/bin/env python3
"""Record a short live detector trial with exact-stamp image, TF and timing joins.

Source ROS Jazzy first and launch the detector with its metrics topic enabled.
This tool only subscribes. A separate teleop session controls the simulator.
"""

import argparse
from collections import OrderedDict
import json
import math
from pathlib import Path
import time

from diagnostic_msgs.msg import DiagnosticArray
import numpy as np
from PIL import Image as PILImage
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray


def stamp(header):
    """Use a tuple to match both image acquisition time and optical frame."""
    return header.stamp.sec * 10**9 + header.stamp.nanosec, header.frame_id


def camera_geometry(transform, target):
    """Return camera origin, target horizontal range, bearing and optical Z."""
    t = transform.translation
    q = transform.rotation
    forward = np.array([2 * (q.x*q.z + q.y*q.w), 2 * (q.y*q.z - q.x*q.w),
                        1 - 2 * (q.x*q.x + q.y*q.y)])
    origin = np.array([t.x, t.y, t.z])
    values = {'camera_map_xyz': origin.tolist(),
              'camera_yaw_rad': math.atan2(forward[1], forward[0])}
    if target is not None:
        delta = np.array(target) - origin
        values['horizontal_range_m'] = math.hypot(*delta[:2])
        values['optical_z_to_origin_m'] = float(forward @ delta)
        values['bearing_deg'] = math.degrees(math.remainder(
            math.atan2(delta[1], delta[0]) - values['camera_yaw_rad'], math.tau))
    return values


def gazebo_camera_geometry(base_pose, target):
    """Use a stationary Gazebo XYZ/RPY reading and the measured camera mount."""
    x, y, z, roll, pitch, yaw = base_pose
    cr, cp, cy = map(math.cos, (roll, pitch, yaw))
    sr, sp, sy = map(math.sin, (roll, pitch, yaw))
    rotation = np.array([
        [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
        [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
        [-sp, cp*sr, cp*cr],
    ])
    camera = np.array([x, y, z]) + rotation @ [-.0596, 0., .24353]
    delta = np.asarray(target) - camera
    return {'base_world_xyz_rpy': base_pose, 'camera_world_xyz': camera.tolist(),
            'horizontal_range_m': math.hypot(*delta[:2]),
            'optical_z_to_origin_m': float(rotation[:, 0] @ delta),
            'bearing_deg': math.degrees(math.remainder(math.atan2(delta[1], delta[0]) - yaw,
                                                       math.tau))}


class Capture(Node):
    """Bounded, read-only diagnostic consumer for a single experiment."""

    def __init__(self, args):
        """Subscribe to the camera, detection output and timing channel."""
        super().__init__('detector_trial_capture')
        self.args = args
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.rgb = OrderedDict()
        self.detections = OrderedDict()
        self.metrics = OrderedDict()
        self.frames = []
        self.images = []
        self.camera_count = 0
        camera_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, args.image_topic, self.on_image, camera_qos)
        self.create_subscription(Detection2DArray, args.detection_topic, self.on_detection, 20)
        self.create_subscription(DiagnosticArray, args.metrics_topic, self.on_metrics, 20)

    @staticmethod
    def store(cache, key, value):
        """Limit unmatched message storage to the most recent 64 entries."""
        cache[key] = value
        while len(cache) > 64:
            cache.popitem(last=False)

    def on_image(self, image):
        """Hold enough recent source frames for an exact-stamp match."""
        self.camera_count += 1
        self.store(self.rgb, stamp(image.header), image)

    def on_detection(self, message):
        """Timestamp receipt in wall time to measure output frequency."""
        key = stamp(message.header)
        receipt_sim_ns = self.get_clock().now().nanoseconds
        receipt_age_ms = (receipt_sim_ns - key[0]) / 10**6
        self.store(self.detections, key, (message, time.monotonic(), receipt_age_ms))

    def on_metrics(self, message):
        """Remember processing timing keyed by the originating exposure."""
        if message.status:
            self.store(self.metrics, stamp(message.header),
                       {field.key: float(field.value) for field in message.status[0].values})

    def collect(self):
        """Join messages only when their original image and TF are available."""
        for key in list(self.detections):
            if len(self.frames) >= self.args.frames:
                return
            if key not in self.metrics or key not in self.rgb:
                continue
            message, wall_time, receipt_age_ms = self.detections[key]
            try:
                transform = self.tf.lookup_transform(
                    'map', key[1], Time.from_msg(message.header.stamp)).transform
            except TransformException:
                continue
            image = self.rgb.pop(key)
            self.detections.pop(key)
            fields = self.metrics.pop(key)
            boxes = []
            for item in message.detections:
                box = item.bbox
                x, y = box.center.position.x, box.center.position.y
                w, h = box.size_x / 2, box.size_y / 2
                boxes.append({
                    'xyxy': [round(v, 4) for v in (x-w, y-h, x+w, y+h)],
                    'class': item.results[0].hypothesis.class_id,
                    'score': item.results[0].hypothesis.score,
                    'header_matches': stamp(item.header) == key,
                })
            self.frames.append({
                'stamp_ns': key[0], 'frame_id': key[1],
                'wall_receive_s': wall_time,
                'receive_age_sim_ms': receipt_age_ms,
                'source_wh': [image.width, image.height], 'encoding': image.encoding,
                'camera_frames_received': self.camera_count,
                'detections': boxes, **fields, **camera_geometry(transform, self.args.xyz),
            })
            if self.args.snapshots:
                rgb = np.ndarray((image.height, image.width, 3), dtype=np.uint8,
                                 buffer=image.data, strides=(image.step, 3, 1))
                self.images.append(PILImage.fromarray(rgb.copy()))


def main():
    """Collect a fixed count of processed frames or fail after a wall timeout."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--snapshots', type=Path, help='Optional directory for sample RGB PNGs')
    parser.add_argument('--frames', type=int, default=30)
    parser.add_argument('--timeout', type=float, default=25)
    parser.add_argument('--target', default='none')
    parser.add_argument('--xyz', type=float, nargs=3, help='Ground-truth model origin in map (m)')
    parser.add_argument('--gazebo-base-pose', type=float, nargs=6,
                        help='Stationary Gazebo base pose (x y z roll pitch yaw)')
    parser.add_argument('--view', default='stationary')
    parser.add_argument('--image-topic', default='/rgbd_camera/image')
    parser.add_argument('--detection-topic', default='/person_detections')
    parser.add_argument('--metrics-topic', default='/person_detector/frame_metrics')
    args, ros_args = parser.parse_known_args()
    if not 2 <= args.frames <= 300 or args.timeout <= 0:
        parser.error('Use 2–300 frames and a positive timeout')
    if args.gazebo_base_pose is not None and args.xyz is None:
        parser.error('--gazebo-base-pose also requires --xyz')
    rclpy.init(args=ros_args)
    node = Capture(args)
    try:
        deadline = time.monotonic() + args.timeout
        while len(node.frames) < args.frames and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            node.collect()
        if len(node.frames) != args.frames:
            raise RuntimeError(f'Only captured {len(node.frames)}/{args.frames} joined frames')
        start = node.frames[0]['wall_receive_s']
        for row in node.frames:
            row['wall_receive_s'] = round(row['wall_receive_s'] - start, 6)
        data = {'trial': args.output.stem, 'target': args.target, 'target_xyz_m': args.xyz,
                'view': args.view, 'frames': node.frames}
        if args.gazebo_base_pose is not None:
            data['gazebo_reference'] = gazebo_camera_geometry(args.gazebo_base_pose, args.xyz)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(data, separators=(',', ':')) + '\n')
        if args.snapshots:
            args.snapshots.mkdir(parents=True, exist_ok=True)
            indices = range(len(node.images)) if args.view == 'rotating' else (
                0, len(node.images)//2, len(node.images)-1)
            for index in indices:
                node.images[index].save(args.snapshots / f'{args.output.stem}_{index:03}.png')
        print(f'{args.output.stem}: {len(node.frames)} frames in '
              f'{node.frames[-1]["wall_receive_s"]:.2f} wall seconds')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Run short search variants against an already healthy, idle warehouse."""

import argparse
import json
import math
from pathlib import Path
import re
import signal
import subprocess
import time

import cv2
from detector.messages import image_to_bgr
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from sensor_msgs.msg import Image


CASES = {
    "fixed-2": ("stationary", 2., 0),
    "fixed-1": ("stationary", 1., 0),
    "fixed-075": ("stationary", .75, 0),
    "fixed-05": ("stationary", .5, 0),
    "adaptive-2": ("stationary", 2., 2),
    "adaptive-3": ("stationary", 2., 3),
    "adaptive-4": ("stationary", 2., 4),
    "adaptive-safe": ("stationary", 2., 2),
    "adaptive-people": ("stationary", 2., 2),
    "partial-3": ("partial", 2., 3),
    "full-3": ("full", 2., 3),
    "partial-safe": ("partial", 2., 2),
}


def run_case(node, args, name, velocities):
    scan, dwell, fresh = CASES[name]
    log_path = args.output / f"{name}.log"
    command = [str(args.search_node), "--ros-args", "-r",
               "warehouse_search:__node:=warehouse_runtime_bench"]
    options = {
        "autonomous": "true", "use_sim_time": "true", "waypoint_limit": args.waypoints,
        "marker_topic": "/runtime_bench/found_people", "scan_mode": scan,
        "observation_dwell_sec": dwell, "fresh_observation_frames": fresh,
        "maximum_dwell_sec": 2.5 if name.endswith(("-safe", "-people")) else 1.5,
        "person_dwell_sec": 2. if name == "adaptive-people" else 0.,
        "observation_log": str((args.output / f"{name}.observations").resolve()),
    }
    for key, value in options.items():
        command += ["-p", f"{key}:={value}"]
    start = time.monotonic()
    velocities.clear()
    with log_path.open("x") as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        finished = None
        try:
            while time.monotonic() - start < args.timeout:
                rclpy.spin_once(node, timeout_sec=.15)
                if process.poll() is not None:
                    raise RuntimeError(f"Search exited before finishing. See {log_path}")
                if finished is None and "Search finished:" in log_path.read_text():
                    finished = time.monotonic()
                if finished is not None and time.monotonic() - finished > .5:
                    break
            else:
                raise TimeoutError(f"Search did not finish. See {log_path}")
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=12)
    for line in log_path.read_text().splitlines():
        if re.search(r"Search finished:|Timing |Scan evidence:|Return offset", line):
            print(name, line.split("[warehouse_runtime_bench]: ")[-1], flush=True)
    if velocities:
        summary = {"samples": len(velocities), "peak_linear_m_s": max(v[1] for v in velocities),
                   "peak_angular_rad_s": max(v[2] for v in velocities),
                   "translation_s": 0., "rotation_s": 0., "overlap_s": 0.}
        for (stamp, linear, angular), (next_stamp, _, _) in zip(velocities, velocities[1:]):
            duration = next_stamp - stamp
            if not 0 < duration < .25:
                continue
            translating, turning = linear >= .03, angular >= .10
            summary["translation_s"] += duration if translating else 0.
            summary["rotation_s"] += duration if turning else 0.
            summary["overlap_s"] += duration if translating and turning else 0.
        (args.output / f"{name}-odom.json").write_text(json.dumps(summary, indent=2) + "\n")
        print(name, summary, flush=True)


def stage_start(node, anchor, timeout=40.):
    client = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    try:
        if not client.wait_for_server(timeout_sec=6.):
            raise RuntimeError("Cannot stage benchmark start: navigation server unavailable")
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y, yaw = anchor
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=10.)
        if not sent.done() or not sent.result().accepted:
            raise RuntimeError("Navigation did not accept the start staging goal")
        handle = sent.result()
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result, timeout_sec=timeout)
        if not result.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=8.)
            rclpy.spin_until_future_complete(node, result, timeout_sec=8.)
            raise RuntimeError("Start staging goal timed out and was sent a cancel request")
        if result.result().status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError("Navigation did not reach the common benchmark start")
    finally:
        client.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("search_node", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("cases", choices=CASES, nargs="+")
    parser.add_argument("--waypoints", type=int, choices=[1, 2, 3], default=1)
    parser.add_argument("--timeout", type=float, default=100.)
    parser.add_argument("--capture-interval", type=float, default=.65)
    parser.add_argument("--anchor", nargs=3, type=float, metavar=("X", "Y", "YAW"),
                        help="stage each run at this fixed start using Nav2")
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    frame_dir = args.output / "images"
    frame_dir.mkdir()
    previous = None
    rclpy.init()
    node = rclpy.create_node("runtime_bench_capture")
    velocities = []

    def capture(image):
        nonlocal previous
        stamp = image.header.stamp.sec + image.header.stamp.nanosec / 1e9
        if previous is None or stamp - previous >= args.capture_interval:
            previous = stamp
            cv2.imwrite(str(frame_dir / f"{stamp:012.3f}.png"), image_to_bgr(image))

    node.create_subscription(Image, "/rgbd_camera/image", capture, qos_profile_sensor_data)
    def odometry(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        velocities.append((stamp, abs(msg.twist.twist.linear.x), abs(msg.twist.twist.angular.z)))

    node.create_subscription(Odometry, "/odom", odometry, qos_profile_sensor_data)
    try:
        for case in args.cases:
            if args.anchor:
                stage_start(node, args.anchor)
            run_case(node, args, case, velocities)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Run a short, collision-aware localization experiment in the existing simulator."""

import argparse
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import AssistedTeleop, DriveOnHeading, NavigateToPose, Spin
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray


REFERENCE_A = (2.09, -20.76, 1.34)
REFERENCE_B = (2.09, -20.76, 1.62)
REFERENCE_C = (4.72, -23.07, 2.28)
POSE_TOPIC = "/world/warehouse/dynamic_pose/info"
TOOLS = Path(__file__).resolve().parent


def yaw(quat):
    return math.atan2(2 * (quat.w * quat.z + quat.x * quat.y),
                      1 - 2 * (quat.y * quat.y + quat.z * quat.z))


def angle_error(target, origin):
    return math.remainder(target - origin, 2 * math.pi)


def stop_process(proc):
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGINT)
        except ProcessLookupError:
            return
        try:
            proc.wait(timeout=7)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=5)


def subprocess_to(stack, argv, path):
    log = stack.enter_context(path.open("x"))
    child = subprocess.Popen(argv, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    stack.callback(stop_process, child)
    return child


class Runner:
    def __init__(self, node, events, recorders):
        self.node = node
        self.events = events
        self.recorders = recorders
        self.tf = Buffer(node=node)
        self.listener = TransformListener(self.tf, node, spin_thread=False)
        self.clients = {cls: ActionClient(node, cls, name) for cls, name in
                        ((NavigateToPose, "/navigate_to_pose"), (Spin, "/spin"),
                         (DriveOnHeading, "/drive_on_heading"), (AssistedTeleop, "/assisted_teleop"))}
        self.teleop = node.create_publisher(Twist, "/cmd_vel_teleop", 10)
        self.active = None
        self.active_result = None
        self.detections = None
        node.create_subscription(Detection2DArray, "/person_detections", self.on_detections, 10)

    def on_detections(self, message):
        stamp = message.header.stamp
        boxes = [item for item in message.detections
                 if any(result.hypothesis.class_id == "person" for result in item.results)]
        self.detections = stamp.sec * 10**9 + stamp.nanosec, len(boxes)

    def clock(self):
        return self.node.get_clock().now().nanoseconds

    def spin_once(self):
        rclpy.spin_once(self.node, timeout_sec=.03)

    def wait(self, predicate, seconds, context):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            if predicate():
                return
            self.spin_once()
        raise RuntimeError(f"timeout waiting for {context}")

    def pose(self):
        try:
            transform = self.tf.lookup_transform("map", "base_link", Time()).transform
        except TransformException:
            return None
        return (transform.translation.x, transform.translation.y, yaw(transform.rotation))

    def event(self, label, phase, operation, **fields):
        if any(process.poll() is not None for process in self.recorders):
            raise RuntimeError(f"recording stopped before {label}")
        begin, before = self.clock(), self.pose()
        result = "failed"
        try:
            result = operation()
            return result
        finally:
            record = dict(label=label, phase=phase, begin_ns=begin, end_ns=self.clock(),
                          tf_start=before, tf_end=self.pose(), result=result, **fields)
            self.events.write(json.dumps(record) + "\n")
            self.events.flush()
            print(f"{label} {result} tf={record['tf_end']}", flush=True)

    def send(self, cls, goal):
        client = self.clients[cls]
        if not client.wait_for_server(timeout_sec=4.):
            raise RuntimeError(f"{cls.__name__} server unavailable")
        accepted = client.send_goal_async(goal)
        self.wait(accepted.done, 8., f"{cls.__name__} goal response")
        self.active = accepted.result()
        if not self.active.accepted:
            self.active = None
            raise RuntimeError(f"{cls.__name__} goal rejected")
        self.active_result = self.active.get_result_async()

    def cancel(self):
        if self.active is None:
            return
        if not self.active_result.done():
            request = self.active.cancel_goal_async()
            self.wait(request.done, 5., "goal cancellation")
            self.wait(self.active_result.done, 8., "controller stop after cancellation")
        self.active = self.active_result = None

    def action(self, cls, goal, timeout):
        self.send(cls, goal)
        try:
            self.wait(self.active_result.done, timeout, cls.__name__)
            response = self.active_result.result()
            if response.status == GoalStatus.STATUS_SUCCEEDED:
                return "succeeded"
            return f"status_{response.status}: {response.result.error_code} {response.result.error_msg}"
        finally:
            self.cancel()

    def navigate(self, label, target, phase="staging"):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y, heading = target
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = (
            math.sin(heading / 2), math.cos(heading / 2))
        return self.event(label, phase, lambda: self.action(NavigateToPose, goal, 85.),
                          target=target)

    def turn(self, label, target, phase="alignment"):
        before = self.pose()
        error = angle_error(target, before[2])
        if abs(error) < .018:
            return self.event(label, phase, lambda: "already_aligned", target_yaw=target)
        goal = Spin.Goal(target_yaw=error)
        goal.time_allowance.sec = 14
        return self.event(label, phase, lambda: self.action(Spin, goal, 24.), target_yaw=target)

    def slow_turn(self, label, target, phase="slow_rotation"):
        def operation():
            goal = AssistedTeleop.Goal()
            goal.time_allowance.sec = 14
            self.send(AssistedTeleop, goal)
            try:
                deadline = time.monotonic() + 17
                direction = math.copysign(1., angle_error(target, self.pose()[2]))
                while time.monotonic() < deadline and not self.active_result.done():
                    pose = self.pose()
                    if pose is None:
                        return "tf_unavailable"
                    remaining = direction * angle_error(target, pose[2])
                    if remaining < .024:
                        return "heading_reached"
                    command = Twist()
                    command.angular.z = direction * .15
                    self.teleop.publish(command)
                    self.spin_once()
                return "assisted_action_ended_early"
            finally:
                self.teleop.publish(Twist())
                self.cancel()
        return self.event(label, phase, operation, target_yaw=target, command_rad_s=.15)

    def translate(self, label, distance=.6):
        goal = DriveOnHeading.Goal(speed=.12)
        goal.target.x = distance
        goal.time_allowance.sec = 14
        return self.event(label, "slow_translation", lambda: self.action(DriveOnHeading, goal, 24.),
                          distance_m=distance, command_m_s=.12)

    def hold(self, label, seconds, target=None):
        def operation():
            end = self.clock() + int(seconds * 10**9)
            self.wait(lambda: self.clock() >= end, seconds * 4 + 3, label)
            return "captured"
        return self.event(label, "stationary", operation, target=target)

    def visible(self, minimum=2, earliest=0):
        return self.detections is not None and self.detections[1] >= minimum and (
            self.detections[0] >= earliest and
            0 <= self.clock() - self.detections[0] <= 1_500_000_000)

    def confirm_view(self, label):
        try:
            settled = self.clock() + 500_000_000
            self.wait(lambda: self.visible(earliest=settled), 4., label + " visibility")
            print(f"{label} has two fresh detections", flush=True)
            return True
        except RuntimeError:
            print(f"{label} lacks two fresh detections; retaining this visibility check", flush=True)
            return False

    def stage(self, label, target):
        pose = self.pose()
        if math.hypot(pose[0] - target[0], pose[1] - target[1]) > .12:
            if self.navigate(label, target) != "succeeded":
                raise RuntimeError(f"{label} navigation failed")
        self.turn(label + "_heading", target[2])

    def reference_heading(self, label, target):
        self.hold(label + "_settle", 1.0)
        for attempt in range(2):
            error = angle_error(target, self.pose()[2])
            if abs(error) <= .035:
                break
            self.slow_turn(f"{label}_refine_{attempt + 1}", target, "alignment")
            self.hold(f"{label}_settle_{attempt + 1}", 1.0)

    def references(self):
        self.stage("reference_A_stage", REFERENCE_A)
        self.reference_heading("reference_A", REFERENCE_A[2])
        visible = self.confirm_view("reference A")
        self.hold("reference_A" if visible else "reference_A_visibility_probe", 5, REFERENCE_A)
        self.turn("reference_B_explicit_turn", REFERENCE_B[2])
        self.reference_heading("reference_B", REFERENCE_B[2])
        visible = self.confirm_view("reference B")
        self.hold("reference_B" if visible else "reference_B_visibility_probe", 5, REFERENCE_B)
        self.stage("reference_C_stage", REFERENCE_C)
        self.reference_heading("reference_C", REFERENCE_C[2])
        visible = self.confirm_view("reference C")
        self.hold("reference_C" if visible else "reference_C_visibility_probe", 5, REFERENCE_C)
        if not visible:
            for heading in (2.10, 1.88, 2.47):
                self.turn(f"reference_C_turn_{heading}", heading, "visibility_scan")
                self.reference_heading(f"reference_C_{heading}", heading)
                if self.confirm_view(f"reference C alternative yaw {heading}"):
                    self.hold(f"reference_C_alternative_{heading}", 5)
                    break

    def suite(self, repeats):
        self.stage("stage_A", REFERENCE_A)
        self.confirm_view("reference A")
        self.hold("reference_A", 5, REFERENCE_A)
        self.turn("set_B", REFERENCE_B[2])
        self.confirm_view("reference B")
        self.hold("reference_B", 5, REFERENCE_B)
        for index in range(1, repeats + 1):
            self.slow_turn(f"slow_ccw_{index}", 2.02)
            self.hold(f"slow_ccw_rest_{index}", 1.6)
            self.slow_turn(f"slow_cw_{index}", 1.31)
            self.hold(f"slow_cw_rest_{index}", 1.6)
            self.turn(f"normal_ccw_{index}", 2.08, "normal_rotation")
            self.hold(f"normal_ccw_rest_{index}", 1.6)
            self.turn(f"normal_cw_{index}", 1.30, "normal_rotation")
            self.hold(f"normal_cw_rest_{index}", 1.6)
            self.turn(f"translation_heading_{index}", 1.72)
            self.confirm_view(f"translation {index}")
            self.hold(f"translation_before_{index}", 1.6)
            self.translate(f"slow_forward_{index}")
            self.hold(f"translation_after_{index}", 2)
            self.stage(f"reset_A_{index}", REFERENCE_B)
            self.hold(f"return_before_{index}", 2)
            result = self.navigate(f"return_{index}", REFERENCE_C, "return_navigation")
            if result == "succeeded":
                self.turn(f"return_heading_{index}", REFERENCE_C[2])
                self.confirm_view(f"reference C {index}")
                self.hold(f"reference_C_{index}", 5, REFERENCE_C)
                if not self.visible():
                    for heading in (2.55, 2.08):
                        self.turn(f"return_bearing_{index}_{heading}", heading, "visibility_scan")
                        self.hold(f"return_view_{index}_{heading}", 2.5)
                        if self.visible():
                            break
            if index < repeats:
                self.stage(f"repeat_stage_A_{index}", REFERENCE_B)


def capture(args):
    args.output.mkdir(parents=True)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("warehouse_motion_diagnostics")
    node.set_parameters([Parameter("use_sim_time", value=True)])
    try:
        with ExitStack() as stack:
            pose_log = stack.enter_context((args.output / "gazebo.jsonl").open("x"))
            gz = subprocess.Popen(["gz", "topic", "-e", "--json-output", "-t", args.pose_topic],
                                  stdout=pose_log, start_new_session=True)
            stack.callback(stop_process, gz)
            bag = subprocess_to(stack, ["ros2", "bag", "record", "-s", "mcap", "-o",
                                        str(args.output / "motion_bag"), "--topics", "/odom",
                                        "/amcl_pose", "/tf", "/tf_static", "/clock", "/cmd_vel",
                                        "/cmd_vel_teleop"], args.output / "bag.log")
            camera = subprocess_to(stack, [sys.executable, str(TOOLS / "capture_tracking_views.py"),
                                          str(args.output / "views"), "--at-current", "experiment",
                                          "--pose-comparison", "--seconds", str(args.capture_seconds)],
                                   args.output / "capture.log")
            events = stack.enter_context((args.output / "phases.jsonl").open("x"))
            runner = Runner(node, events, (gz, bag, camera))
            try:
                snapshots = args.output / "views" / "experiment"
                runner.wait(lambda: runner.pose() is not None and
                            len(list(snapshots.glob("*.npz"))) >= 3, 25., "capture and map TF")
                if camera.poll() is not None or gz.poll() is not None:
                    raise RuntimeError("a recording process stopped before motion")
                runner.hold("initial_baseline", 2)
                if args.references_only:
                    runner.references()
                else:
                    runner.suite(args.repeats)
                runner.hold("final_drain", 2.5)
            finally:
                runner.cancel()
                runner.listener.unregister()
    except (KeyboardInterrupt, ExternalShutdownException):
        print("Stopped diagnostic trial", flush=True)
        return False
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--repeats", type=int, choices=range(1, 5), default=3)
    parser.add_argument("--pose-topic", default=POSE_TOPIC)
    parser.add_argument("--references-only", action="store_true",
                        help="repeat just the reference holds with post-settle heading refinement")
    parser.add_argument("--capture-seconds", type=float, default=720.)
    parser.add_argument("--manifest", type=Path, help="offline ground truth, used after motion ends")
    parser.add_argument("--target", action="append", default=[], help="offline model name (repeatable)")
    args = parser.parse_args()
    if args.capture_seconds <= 0:
        parser.error("--capture-seconds must be positive")
    if bool(args.manifest) != bool(args.target):
        parser.error("--manifest and --target are required together for offline analysis")
    if capture(args) and args.manifest:
        analysis = args.output / "analysis"
        targets = [option for name in args.target for option in ("--target", name)]
        subprocess.run([sys.executable, str(TOOLS / "analyze_motion_diagnostics.py"),
                        str(args.output), str(analysis), "--manifest", str(args.manifest), *targets],
                       check=True)
        subprocess.run([sys.executable, str(TOOLS / "analyze_motion_tf.py"),
                        str(args.output), str(analysis)], check=True)


if __name__ == "__main__":
    main()

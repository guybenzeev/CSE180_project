#!/usr/bin/env python3
"""Run controlled RGB-D/TF inputs through the C++ search node on a test ROS domain."""

import argparse
from array import array
import json
import os
from pathlib import Path
import re
import subprocess
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from evaluate_run import evaluate, truth_from_file


WIDTH, HEIGHT, FOCAL, CX, CY = 360, 160, 220., 179.5, 79.5
# Pixel center, optical depth, image count, and fixture label.
TARGETS = (
    (40, 5.5, 10, "near"),
    (95, 6.2, 7, "mid"),
    (150, 7.4, 5, "far"),
    (205, 4.0, 3, "foreground"),
    (260, 9.4, 10, None),
    (315, 5.2, 2, None),
)
TRUTH = [{"name": label, "xy_m": [depth, -(u - .5 - CX) * depth / FOCAL]}
         for u, depth, _, label in TARGETS if label]
TRACK = re.compile(r"Confirmed person (\d+): \(([^,]+), ([^,]+), ([^)]+)\), observations=(\d+)")


def frame(index):
    image = Image(height=HEIGHT, width=WIDTH, encoding="32FC1", step=WIDTH * 4)
    image.header.stamp.sec = 100 + index
    image.header.frame_id = "benchmark_optical"
    camera = CameraInfo(header=image.header, height=HEIGHT, width=WIDTH,
                        k=[FOCAL, 0., CX, 0., FOCAL, CY, 0., 0., 1.])
    detections = Detection2DArray(header=image.header)
    pixels = array("f", [15.] * (WIDTH * HEIGHT))
    for u, depth, count, label in TARGETS:
        if index >= count:
            continue
        detection = Detection2D(header=image.header)
        detection.bbox.center.position.x = float(u)
        detection.bbox.center.position.y = 80.
        detection.bbox.size_x = detection.bbox.size_y = 40.
        result = ObjectHypothesisWithPose()
        result.hypothesis.class_id = "person"
        result.hypothesis.score = .9 if label else .66
        detection.results.append(result)
        detections.detections.append(detection)
        for y in range(70, 90):
            for x in range(u - 10, u + 10):
                off_center = abs(x + .5 - u) > 6 or abs(y + .5 - 80) > 6
                value = 10. if label == "foreground" and off_center else depth
                pixels[y * WIDTH + x] = value + .02 * ((x + y) % 3 - 1)
        if label == "foreground":
            pixels[70 * WIDTH + u - 10] = 1.
    image.data = pixels.tobytes()
    return camera, image, detections


def wait_until(node, predicate, seconds, description):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
        if predicate():
            return
    raise RuntimeError(f"Timed out waiting for {description}")


def capture(node, publishers, transform, static, binary, directory, method, limit, frames,
            recorded_transforms=None):
    stem = directory / f"{method}-{limit:g}"
    diagnostics = stem.with_suffix(stem.suffix + ".observations")
    if diagnostics.exists():
        raise FileExistsError(f"Use a fresh output directory: {diagnostics}")
    arguments = [str(binary), "--ros-args", "-p", "autonomous:=false",
                 "-p", f"max_depth_m:={float(limit)}", "-p", f"depth_method:={method}",
                 "-p", f"observation_log:={diagnostics}"]
    with stem.with_suffix(stem.suffix + ".node.log").open("x") as log:
        with subprocess.Popen(arguments, stdout=log, stderr=subprocess.STDOUT) as child:
            try:
                wait_until(node, lambda: all(p.get_subscription_count() for p in publishers),
                           8., "the search node subscriptions")
                if recorded_transforms is None:
                    static.sendTransform(transform)
                time.sleep(.5)
                for index, messages in enumerate(frames):
                    if recorded_transforms is not None:
                        static.sendTransform(recorded_transforms[index])
                    for publisher, message in zip(publishers, messages):
                        publisher.publish(message)
                    time.sleep(.16)

                expected = sum(len(batch.detections) for _, _, batch in frames)

                def captured():
                    if child.poll() is not None:
                        raise RuntimeError(f"Search node exited with {child.returncode}. See {log.name}")
                    return diagnostics.exists() and sum(
                        line.startswith("depth ") for line in diagnostics.read_text().splitlines()
                    ) == expected

                wait_until(node, captured, 7., "all depth diagnostics")
                for line in diagnostics.read_text().splitlines():
                    fields = line.split()
                    if fields and fields[0] == "depth" and fields[1] != fields[12]:
                        raise RuntimeError(f"Non-exact depth stamp in {diagnostics}: {line}")
            finally:
                if child.poll() is None:
                    child.terminate()
                    try:
                        child.wait(timeout=4)
                    except subprocess.TimeoutExpired:
                        child.kill()
                        child.wait()
    return diagnostics


def score(replay, path, mode="frame", count=2, weighting="uniform", views=1, truth=TRUTH):
    text = subprocess.check_output(
        [str(replay), str(path), mode, str(count), weighting, str(views)], text=True)
    tracks = [{"id": int(i), "xyz_m": [float(x), float(y), float(z)], "observations": int(n)}
              for i, x, y, z, n in TRACK.findall(text)]
    metrics = evaluate({"confirmed_tracks": tracks, "tentative_tracks": None}, truth, .5)
    return {
        "confirmed": metrics["confirmed_track_count"],
        "tp": metrics["true_positives"],
        "fp": metrics["false_positives"],
        "misses": metrics["missed_people_count"],
        "rmse_m": metrics["localization_error_m"]["rmse"],
    }


def tracking_fixture(replay, directory):
    """Replay converging fragments and independent boxes, with biased far samples."""
    path = directory / "tracking-geometry.observations"
    with path.open("x") as log:
        log.write("# warehouse-observations-v1 synthetic_tracking_fixture\n")
        near = [0., -.02, .01, .01, .28, .28, .28, .28]
        far = [.78, .74, .65]
        # Far samples have higher confidence despite their larger spatial bias.
        points = [(x, 3., .65, .02) for x in near[:4]]
        points += [(x, 8.2, .99, .15) for x in far]
        points += [(x, 3., .65, .02) for x in near[4:]]
        for stamp, (x, depth, confidence, mad) in enumerate(points, start=1):
            for position, pixel, distance, score_value, dispersion in (
                (x, 40, depth, confidence, mad),
                (3., 130, 5., .9, .02),
                (3.35, 195, 5., .9, .02),
            ):
                log.write(f"obs {stamp} {position} 0 1 {score_value} {pixel} 80 40 40 "
                          f"400 400 {distance} {dispersion} 400 {dispersion} {distance} "
                          f"{position - distance} 0 1.2\n")
    truth = [{"name": label, "xy_m": [x, 0.]} for label, x in (
        ("fragmented", 0.), ("nearby-a", 3.), ("nearby-b", 3.35))]
    scores = {"baseline/uniform": score(replay, path, mode="baseline", truth=truth)}
    for weighting in ("uniform", "depth_quality", "depth_confidence"):
        scores[f"frame/{weighting}"] = score(replay, path, weighting=weighting, truth=truth)
    return scores


def evidence_fixture(replay, directory):
    path = directory / "evidence-geometry.observations"
    with path.open("x") as log:
        log.write("# warehouse-observations-v1 synthetic_evidence_fixture\n")
        for stamp in range(1, 13):
            for x, z, count, confidence, depth, height, pixel, mad in (
                (1., .90, 2, .92, 3., 1.65, 35, .035),
                (3., .91, 3, .82, 4., .55, 95, .042),
                (5., .82, 6, .66, 8.6, 1.62, 155, .09),
                (7., .40, 12, .94, 4., .71, 215, .025),
            ):
                if stamp > count:
                    continue
                shift = .04 * (stamp % 2)
                camera_y = 1.6 if x >= 5 and stamp % 2 else 0.
                log.write(f"obs {stamp} {x+shift} 0 {z} {confidence} {pixel} 80 35 40 "
                          f"400 400 {depth} {mad} 300 {mad} {depth} "
                          f"{x-depth} {camera_y} .25 .46 {height}\n")
    truth = [{"name": label, "xy_m": [x, 0.]} for label, x in (
        ("brief", 1.), ("occluded", 3.), ("distant", 5.))]
    profiles = {f"count-{n}": score(replay, path, count=n, truth=truth) for n in (2, 5, 10)}
    profiles["evidence"] = score(replay, path, mode="evidence", count=5, views=2,
                                 weighting="uniform", truth=truth)
    return profiles


def recorded_benchmark(node, publishers, binary, replay, output, views, truth, injected):
    records, groups = [], {}
    types = (("camera", CameraInfo), ("depth", Image), ("detections", Detection2DArray))
    for view in views:
        for path in sorted(view.glob("*.npz")):
            with np.load(path, allow_pickle=False) as record:
                messages = tuple(deserialize_message(record[key].tobytes(), msg_type)
                                 for key, msg_type in types)
                batch = messages[-1]
                for left, top, right, bottom in injected.get(view.name, []):
                    item = Detection2D(header=batch.header)
                    item.bbox.center.position.x = (left + right) / 2
                    item.bbox.center.position.y = (top + bottom) / 2
                    item.bbox.size_x, item.bbox.size_y = float(right - left), float(bottom - top)
                    hypothesis = ObjectHypothesisWithPose()
                    hypothesis.hypothesis.class_id = "person"
                    hypothesis.hypothesis.score = .9
                    item.results.append(hypothesis)
                    batch.detections.append(item)
                pose = deserialize_message(record["transform"].tobytes(), TransformStamped)
                stamp = pose.header.stamp.sec * 1_000_000_000 + pose.header.stamp.nanosec
                records.append((stamp, messages, pose))
                groups[stamp] = view.name
    if not records:
        raise ValueError("no recorded RGB-D frames")
    _, frames, transforms = zip(*sorted(records, key=lambda row: row[0]))
    broadcaster = TransformBroadcaster(node)
    report = {}
    for method, limit in (("median", 100.), ("foreground", 8.), ("foreground", 100.)):
        record = capture(node, publishers, None, broadcaster, binary, output, method, limit,
                         frames, recorded_transforms=transforms)
        methods = {}
        for mode, minimum, weighting, view_count in (
            ("frame", 2, "uniform", 1), ("frame", 5, "uniform", 1),
            ("guarded", 2, "depth_quality", 1), ("evidence", 5, "depth_quality", 2),
            ("evidence", 5, "uniform", 2),
        ):
            key = f"{mode}-{minimum}-{weighting}"
            methods[key] = score(replay, record, mode, minimum, weighting, view_count, truth)
            text = subprocess.check_output(
                [str(replay), str(record), mode, str(minimum), weighting, str(view_count), "--explain"],
                text=True)
            (output / f"{method}-{limit:g}-{key}.log").write_text(text)
        by_view = {}
        for line in record.read_text().splitlines():
            fields = line.split()
            if fields and fields[0] == "obs":
                group = groups[int(fields[1])]
                by_view.setdefault(group, []).append({
                    "xyz": list(map(float, fields[2:5])), "confidence": float(fields[5]),
                    "depth": float(fields[16]), "projected_height": float(fields[21]),
                })
        report[f"{method}/{limit:g}"] = {"tracks": methods, "views": by_view}
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bin_dir", type=Path, help="directory containing search_node and search_replay")
    parser.add_argument("output", type=Path, help="new directory for captures and results.json")
    parser.add_argument("--recorded-view", type=Path, action="append",
                        help="replay a camera-view directory instead of the synthetic input")
    parser.add_argument("--recorded-truth", type=Path, help="optional offline scoring labels")
    parser.add_argument("--inject-boxes", type=Path,
                        help="offline stress test with manual boxes {view: [[left, top, right, bottom]]}")
    args = parser.parse_args()
    if int(os.environ.get("ROS_DOMAIN_ID", "0")) == 0:
        parser.error("choose an unused nonzero ROS_DOMAIN_ID for this test")
    args.output.mkdir(parents=True)
    frames = [frame(index) for index in range(10)]
    results = {"depth": {}, "confirmation": {}, "weighting": {}}
    rclpy.init()
    node = rclpy.create_node("tracking_fixture")
    try:
        publishers = (
            node.create_publisher(CameraInfo, "/rgbd_camera/camera_info", qos_profile_sensor_data),
            node.create_publisher(Image, "/rgbd_camera/depth_image", qos_profile_sensor_data),
            node.create_publisher(Detection2DArray, "/person_detections", 10),
        )
        static = StaticTransformBroadcaster(node)
        transform = TransformStamped()
        transform.header.frame_id = "map"
        transform.child_frame_id = "benchmark_optical"
        transform.transform.translation.z = 1.2
        rotation = transform.transform.rotation
        rotation.x, rotation.y, rotation.z, rotation.w = -.5, .5, -.5, .5
        replay = args.bin_dir / "search_replay"
        if args.recorded_view:
            truth = truth_from_file(args.recorded_truth) if args.recorded_truth else []
            injected = json.loads(args.inject_boxes.read_text()) if args.inject_boxes else {}
            results = recorded_benchmark(node, publishers, args.bin_dir / "search_node", replay,
                                         args.output, args.recorded_view, truth, injected)
            (args.output / "results.json").write_text(json.dumps(results, indent=2) + "\n")
            return
        results["tracking"] = tracking_fixture(replay, args.output)
        results["evidence"] = evidence_fixture(replay, args.output)
        print("Tracking fixture", results["tracking"], flush=True)
        for method in ("median", "foreground"):
            for limit in (5.8, 6.5, 8., 100.):
                path = capture(node, publishers, transform, static,
                               args.bin_dir / "search_node", args.output, method, limit, frames)
                label = f"{method}/{limit:g}"
                results["depth"][label] = score(replay, path)
                print(label, results["depth"][label], flush=True)
                if method == "foreground" and limit == 8.:
                    for count in (2, 3, 5, 10):
                        results["confirmation"][str(count)] = score(replay, path, count=count)
                    results["confirmation"]["2 / 2 views"] = score(replay, path, views=2)
                    for weighting in ("uniform", "depth_quality", "depth_confidence"):
                        results["weighting"][weighting] = score(replay, path, weighting=weighting)
        (args.output / "results.json").write_text(json.dumps(results, indent=2) + "\n")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

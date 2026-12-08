#!/usr/bin/env python3
"""Score RGB-D motion diagnostics by image-plane identity, independent of measured depth."""

import argparse
from bisect import bisect_right
from collections import defaultdict, Counter
import csv
import gzip
import itertools
import json
import math
from pathlib import Path
from zipfile import BadZipFile
import zlib

import numpy as np

from compare_rgbd_gazebo import apply, compare_frame, interpolate, read_poses, ros_pose, synchronized_frame


def yaw(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def inverse_point(pose, point):
    origin, q = pose
    return apply((np.zeros(3), q * [-1, -1, -1, 1]), np.asarray(point) - origin)


def kinematics(poses, stamps, stamp):
    offset = 120_000_000
    before = interpolate(poses, stamps, stamp - offset, .15e9)
    after = interpolate(poses, stamps, stamp + offset, .15e9)
    if before is None or after is None:
        return None, None, "unknown"
    linear = float(np.linalg.norm(after[0][:2] - before[0][:2])) / .24
    angular = math.remainder(yaw(after[1]) - yaw(before[1]), 2 * math.pi) / .24
    if linear >= .04:
        motion = "translation"
    elif abs(angular) >= .08:
        motion = "rotation"
    else:
        motion = "stationary"
    return linear, angular, motion


def target_pixels(camera, world_base, base_optical, targets):
    result = {}
    fx, fy, cx, cy = camera.k[0], camera.k[4], camera.k[2], camera.k[5]
    for name, target in targets.items():
        optical = inverse_point(base_optical, inverse_point(world_base, [*target, .85]))
        d = optical[2]
        if d <= 0.:
            continue
        u, v = fx * optical[0] / d + cx, fy * optical[1] / d + cy
        if 0. <= u < camera.width and 0. <= v < camera.height:
            result[name] = (float(u), float(v), float(.454 * fx / d))
    return result


def match_by_bearing(projected, batch, measured):
    """Match boxes to expected image locations without using observed depth."""
    names, candidates = list(projected), []
    for name in names:
        u, v, radius = projected[name]
        eligible = [(None, 0.)]
        for index in measured:
            box = batch.detections[index].bbox
            dx = abs(u - box.center.position.x)
            dy = abs(v - box.center.position.y)
            if dx <= .5 * box.size_x + radius and dy <= .5 * box.size_y + radius:
                eligible.append((index, math.hypot(dx, dy)))
        candidates.append(eligible)
    best = None
    for assignment in itertools.product(*candidates):
        selected = [index for index, _ in assignment if index is not None]
        if len(selected) != len(set(selected)):
            continue
        rank = (-len(selected), sum(cost for _, cost in assignment))
        if best is None or rank < best[0]:
            best = rank, dict(zip(names, (index for index, _ in assignment)))
    return {name: index for name, index in best[1].items() if index is not None} if best else {}


def event_at(events, begins, stamp):
    i = bisect_right(begins, stamp) - 1
    return events[i] if i >= 0 and stamp < events[i]["end_ns"] else {
        "phase": "between_events", "label": ""}


def errors(point, target, ray):
    dx, dy = np.asarray(point[:2]) - target
    return dict(xy_error_m=math.hypot(dx, dy), radial_m=dx * ray[0] + dy * ray[1],
                transverse_m=-dx * ray[1] + dy * ray[0], dx=float(dx), dy=float(dy))


def summarize(rows, key):
    result = {}
    for mode in ("TF", "Gazebo"):
        selected = [row[mode] for row in rows]
        if not selected:
            continue
        values = np.asarray([r[key] for r in selected])
        result[mode] = dict(median=float(np.median(values)), mean=float(np.mean(values)),
                            p95_abs=float(np.quantile(np.abs(values), .95)),
                            rmse=float(np.sqrt(np.mean(values ** 2))),
                            max_abs=float(np.max(np.abs(values))),
                            outward_ge_075=int(np.count_nonzero(values >= .75)),
                            outward_ge_100=int(np.count_nonzero(values >= 1.0)))
    return result


def serialize_csv(path, rows):
    with path.open("x", newline="") as stream:
        if rows:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)


def repeated_payloads(frames):
    groups = defaultdict(Counter)
    for previous, current in zip(frames, frames[1:]):
        if current["stamp"] - previous["stamp"] > 750_000_000:
            continue
        motion = "moving" if any(r["motion"] in {"translation", "rotation"}
                                 for r in (previous, current)) else "stationary_or_unknown"
        groups[motion]["pairs"] += 1
        for stream in ("rgb", "depth"):
            groups[motion][f"identical_{stream}"] += previous[f"{stream}_hash"] == current[f"{stream}_hash"]
    return {motion: dict(counts) for motion, counts in groups.items()}


def analyze(args):
    args.output.mkdir(parents=True)
    trial = args.trial
    paths = sorted(trial.glob("views/*/*.npz"))
    if not paths:
        raise ValueError(f"no raw synchronized snapshots in {trial}")
    poses = read_poses(trial / "gazebo.jsonl", args.model)
    stamps = sorted(poses)
    events_path = trial / "phases.jsonl"
    events = [json.loads(line) for line in events_path.read_text().splitlines()] if events_path.exists() else [
        dict(begin_ns=int(paths[0].stem), end_ns=int(paths[-1].stem) + 1,
             phase="stationary", label=trial.name)]
    begins = [e["begin_ns"] for e in events]
    truth = json.loads(args.manifest.read_text())["people"]
    targets = {person["name"]: np.array(person["xy_m"]) for person in truth if person["name"] in args.target}
    if set(targets) != set(args.target):
        raise ValueError("each requested diagnostic target must exist in the offline manifest")
    measurements, frames, pairs, missing = [], [], [], []
    unreadable = []
    lag_samples = defaultdict(list)
    lags_ms = (-300, -200, -100, 0, 100, 200, 300)
    origin_ns = int(paths[0].stem)
    with gzip.open(args.output / "reprojection.jsonl.gz", "xt") as output:
        for path in paths:
            try:
                stamp, frame = synchronized_frame(path)
            except (BadZipFile, zlib.error, EOFError) as error:
                unreadable.append(dict(file=path.name, reason=str(error)))
                continue
            pose = interpolate(poses, stamps, stamp, .10e9)
            result = compare_frame(frame, pose)
            event = event_at(events, begins, stamp)
            assignments = {}
            if pose is not None:
                time_s = (stamp - origin_ns) / 1e9
                base_optical = ros_pose(frame["base_to_camera"])
                camera_xy = apply(pose, base_optical[0])[:2]
                expected = target_pixels(frame["camera"], pose, base_optical, targets)
                sampled = {box["ordinal"]: box for box in result["boxes"]}
                assignments = match_by_bearing(expected, frame["detections"], sampled)
                linear, angular, motion = kinematics(poses, stamps, stamp)
                delta = result["camera_delta_xyz_m"]
                data = dict(stamp=stamp, time_s=time_s, label=event["label"],
                            phase=event["phase"], motion=motion, linear_m_s=linear,
                            angular_rad_s=angular, base_x_m=float(pose[0][0]),
                            base_y_m=float(pose[0][1]), base_yaw_rad=yaw(pose[1]),
                            camera_dx_m=delta[0], camera_dy_m=delta[1], camera_dz_m=delta[2],
                            camera_xy_m=math.hypot(*delta[:2]), camera_xyz_m=math.hypot(*delta),
                            optical_axis_angle_deg=result["optical_axis_angle_deg"],
                            camera_rotation_deg=result["camera_rotation_deg"],
                            expected_targets=len(expected), matched_targets=len(assignments),
                            boxes=len(sampled), rgb_hash=result["rgb_sha256"],
                            depth_hash=result["depth_sha256"])
                frames.append(data)
                pair = []
                for name, index in assignments.items():
                    box = sampled[index]
                    target = targets[name]
                    diff = target - camera_xy
                    distance = float(np.linalg.norm(diff))
                    ray = diff / distance
                    row = dict(**data, target=name, ordinal=index, viewing_range_m=distance,
                               selected_depth_m=box["optical_xyz_m"][2],
                               expected_u_px=expected[name][0],
                               box_u_px=frame["detections"].detections[index].bbox.center.position.x,
                               TF=errors(box["tf_xyz_m"], target, ray),
                               Gazebo=errors(box["gazebo_xyz_m"], target, ray))
                    measurements.append(row)
                    pair.append(row)
                    if motion in {"rotation", "translation"} and event["phase"] not in {
                        "staging", "alignment", "between_events"
                    }:
                        shifted = [interpolate(poses, stamps, stamp + offset * 1_000_000, .10e9)
                                   for offset in lags_ms]
                        if all(p is not None for p in shifted):
                            base_point = apply(base_optical, np.asarray(box["optical_xyz_m"]))
                            for offset, alternate in zip(lags_ms, shifted):
                                error = apply(alternate, base_point)[:2] - target
                                lag_samples[(motion, offset)].append(float(np.dot(error, error)))
                if len(pair) == 2:
                    values = {}
                    for label in ("TF", "Gazebo"):
                        vectors = np.asarray([[row[label]["dx"], row[label]["dy"]] for row in pair])
                        common = np.mean(vectors, axis=0)
                        values[label] = dict(common_xy_m=common.tolist(),
                                             common_norm_m=float(np.linalg.norm(common)),
                                             disagreement_m=float(np.linalg.norm(vectors[1] - vectors[0])))
                    pairs.append(dict(stamp=stamp, time_s=time_s, label=event["label"], **values))
                result["expected_target_uv"] = expected
            else:
                missing.append(stamp)
            output.write(json.dumps(dict(stamp=stamp, assignments=assignments, **result)) + "\n")
    serialize_csv(args.output / "frames.csv", frames)
    serialize_csv(args.output / "measurements.csv", [
        {**{k: v for k, v in row.items() if k not in ("TF", "Gazebo")},
         **{f"{mode}_{key}": value for mode in ("TF", "Gazebo")
            for key, value in row[mode].items()}} for row in measurements])
    modes = defaultdict(list)
    for row in measurements:
        modes[row["motion"]].append(row)
    by_event = []
    for event in events:
        selected = [r for r in frames if event["begin_ns"] <= r["stamp"] < event["end_ns"]]
        points = [r for r in measurements if event["begin_ns"] <= r["stamp"] < event["end_ns"]]
        if selected:
            pose = [float(np.median([r[key] for r in selected]))
                    for key in ("base_x_m", "base_y_m", "base_yaw_rad")]
            by_event.append(dict(**event, frames=len(selected), matches=len(points),
                                 max_targets=max(r["matched_targets"] for r in selected),
                                 gazebo_median_pose=pose,
                                 measured_peak_linear_m_s=max((r["linear_m_s"] or 0.) for r in selected),
                                 measured_peak_angular_rad_s=max(abs(r["angular_rad_s"] or 0.)
                                                                 for r in selected),
                                 radial=summarize(points, "radial_m")))
    summary = dict(frames=len(frames), missing_pose=len(missing), unreadable_frames=unreadable,
                   assignments=len(measurements),
                   motion_frames=dict(Counter(r["motion"] for r in frames)),
                   radial=summarize(measurements, "radial_m"),
                   xy=summarize(measurements, "xy_error_m"),
                   by_motion={mode: dict(count=len(rows), radial=summarize(rows, "radial_m"),
                                       transverse=summarize(rows, "transverse_m"),
                                       xy=summarize(rows, "xy_error_m")) for mode, rows in modes.items()},
                   by_event=by_event, paired_frames=len(pairs),
                   paired_largest=sorted(pairs, key=lambda p: p["TF"]["common_norm_m"],
                                         reverse=True)[:8],
                   repeated_payloads=repeated_payloads(frames),
                   pose_time_sensitivity=[
                       dict(motion=motion, offset_ms=offset, count=len(values),
                            xy_rmse_m=float(np.sqrt(np.mean(values))))
                       for (motion, offset), values in sorted(lag_samples.items())])
    if measurements:
        summary["largest_outward"] = {
            mode: sorted(measurements, key=lambda r: r[mode]["radial_m"], reverse=True)[:8]
            for mode in ("TF", "Gazebo")}
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(f"{len(frames)} pose-paired frames, {len(missing)} missing pose, "
          f"{len(measurements)} target matches, {len(pairs)} paired target frames")
    if unreadable:
        print(f"{len(unreadable)} unreadable snapshot files listed in summary.json")
    for mode, rows in modes.items():
        stat = summary["by_motion"][mode]
        print(f"{mode:12} n={len(rows):4} | radial median TF/Gazebo "
              f"{stat['radial']['TF']['median']:+.3f}/{stat['radial']['Gazebo']['median']:+.3f} m | "
              f"XY RMSE {stat['xy']['TF']['rmse']:.3f}/{stat['xy']['Gazebo']['rmse']:.3f} m")
    if frames and not args.no_plots:
        from plot_motion_diagnostics import plot
        plot(args.output, frames, measurements, pairs, events, origin_ns)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--target", action="append", required=True)
    parser.add_argument("--model", default="turtlebot4")
    parser.add_argument("--no-plots", action="store_true")
    analyze(parser.parse_args())


if __name__ == "__main__":
    main()

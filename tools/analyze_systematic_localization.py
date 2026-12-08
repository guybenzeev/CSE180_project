#!/usr/bin/env python3
"""Audit exact replay memberships and estimate motion from the practice camera geometry."""

import argparse
from bisect import bisect_right
from collections import defaultdict
import json
import math
from pathlib import Path
import statistics

from analyze_tracking_replay import audit_rows


def camera_yaw(row):
    """Recover level optical yaw from the nominal camera and the logged point."""
    x, y = row[:2]
    u, width = row[4], row[6]
    depth, camera_x, camera_y, _, projected_width = row[14:19]
    left, right = max(0., u - width / 2), min(320., u + width / 2)
    trim = (right - left) / 4
    pixel = (math.floor(left + trim) + math.ceil(right - trim) - 1) / 2
    fx = depth * width / projected_width
    return math.atan2(y - camera_y, x - camera_x) + math.atan((pixel - 160.) / fx)


def estimate_motion(frames):
    poses = {}
    for stamp, rows in frames.items():
        yaws = [camera_yaw(row) for row in rows]
        yaw = math.atan2(sum(map(math.sin, yaws)), sum(map(math.cos, yaws)))
        x, y = rows[0][15:17]
        # The documented camera is 0.060 m behind base_link.
        poses[stamp] = (x + .06 * math.cos(yaw), y + .06 * math.sin(yaw), yaw)
    neighbors = defaultdict(list)
    stamps = sorted(poses)
    for first, second in zip(stamps, stamps[1:]):
        dt = (second - first) / 1e9
        if dt > .65:
            continue
        x, y, yaw = poses[first]
        tx, ty, tyaw = poses[second]
        velocity = math.hypot(tx - x, ty - y) / dt
        spin = abs(math.remainder(tyaw - yaw, 2 * math.pi)) / dt
        mode = "translating" if velocity >= .05 else (
            "rotating" if spin >= math.radians(5.) else "stationary")
        neighbors[first].append(mode)
        neighbors[second].append(mode)
    return {stamp: votes[0] for stamp, votes in neighbors.items() if len(set(votes)) == 1}


def recorded_phases(audit, stamps):
    intervals = sorted((int(start), int(end), phase)
                       for label, start, end, phase in
                       (line.split() for line in audit.splitlines()
                        if line.startswith("acquisition_phase ")))
    if not intervals:
        return None
    starts = [begin for begin, _, _ in intervals]
    result = {}
    for stamp in stamps:
        index = bisect_right(starts, stamp) - 1
        if index >= 0 and stamp < intervals[index][1]:
            result[stamp] = intervals[index][2]
    return result


def trace_membership(trace):
    members = defaultdict(list)
    decisions = defaultdict(list)
    votes = defaultdict(list)
    covariances = defaultdict(list)
    for line in trace.splitlines():
        if line.startswith("track_obs "):
            _, track, stamp, *fields, ordinal = line.split()
            members[int(track)].append((int(stamp), int(ordinal), tuple(map(float, fields[:2]))))
        elif line.startswith("confirmation_decision "):
            _, stamp, track, *fields = line.split()
            decisions[int(track)].append(dict(stamp=int(stamp), **dict(v.split("=") for v in fields)))
        elif line.startswith("confirmation_vote "):
            _, stamp, track, acquisition, ordinal, *fields = line.split()
            votes[int(track)].append(dict(stamp=int(stamp), acquisition=int(acquisition),
                ordinal=int(ordinal), **{k: float(v) for k, v in (field.split("=") for field in fields)}))
        elif line.startswith("confirmation_covariance "):
            _, stamp, track, *fields = line.split()
            covariances[int(track)].append(dict(stamp=int(stamp), **{
                k: float(v) for k, v in (field.split("=") for field in fields)}))
    return members, decisions, votes, covariances


def rows_for_track(members, frames, motion, target):
    rows = defaultdict(list)
    for stamp, ordinal, corrected in members:
        row = frames[stamp][ordinal]
        x, y = row[:2]
        camera_x, camera_y = row[15:17]
        ray = math.atan2(y - camera_y, x - camera_x)
        truth_ray = math.atan2(target[1] - camera_y, target[0] - camera_x)
        yaw = camera_yaw(row)
        fx = row[14] * row[6] / row[18]
        u_truth = 160. + fx * math.tan(yaw - truth_ray)
        u, v, width, height = row[4:8]
        dx, dy = target[0] - x, target[1] - y
        longitudinal = dx * math.cos(ray) + dy * math.sin(ray)
        lateral = -dx * math.sin(ray) + dy * math.cos(ray)
        corrected_range_residual = sum((a-b)*axis for a, b, axis in
                                       zip(target, corrected, (math.cos(ray), math.sin(ray))))
        details = {
            "depth_m": row[14], "width_px": width, "mad_m": row[13], "confidence": row[3],
            "selected_fraction": row[12] / row[9],
            "clipped": min(u - width/2, 320 - u - width/2, v - height/2, 240 - v - height/2) <= 1.,
            "origin_outside_box_x": abs(u_truth - u) > width / 2,
            "origin_pixels_beyond_box": max(0., abs(u_truth-u) - width/2),
            "raw_radial_m": longitudinal, "raw_lateral_m": lateral,
            "corrected_radial_m": corrected_range_residual,
            "corrected_x_m": corrected[0], "corrected_y_m": corrected[1],
        }
        rows[motion.get(stamp, "unknown")].append(details)
        rows["all"].append(details)
    return rows


def summarize(rows):
    summary = {}
    for phase, samples in rows.items():
        summary[phase] = {"count": len(samples)}
        for key in samples[0]:
            values = [point[key] for point in samples]
            summary[phase][key] = sum(values) if isinstance(values[0], bool) else statistics.median(values)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("observations", type=Path)
    parser.add_argument("trace", type=Path, help="current search_replay --trace output")
    parser.add_argument("--merge-audit", type=Path)
    parser.add_argument("--pair", nargs=4, metavar=("MAIN", "EXTRA", "TRUTH_X", "TRUTH_Y"),
                        action="append", required=True)
    args = parser.parse_args()
    frames = defaultdict(list)
    for line in args.observations.read_text().splitlines():
        if line.startswith("obs "):
            _, stamp, *fields = line.split()
            if len(fields) < 20:
                parser.error("motion and pixel audit requires logged projected box dimensions")
            frames[int(stamp)].append(tuple(map(float, fields[:20])))
    trace = args.trace.read_text()
    records, decisions, votes, covariances = trace_membership(trace)
    audit_text = args.merge_audit.read_text() if args.merge_audit else ""
    audit = audit_rows(audit_text)
    motion = recorded_phases(audit_text, frames)
    phase_source = "recorded action intervals"
    if motion is None:
        motion = estimate_motion(frames)
        phase_source = "estimated motion"
    for track_votes in votes.values():
        for vote in track_votes:
            vote["phase"] = motion.get(vote["acquisition"], "unknown")
    results = {}
    for primary, fragment, x, y in args.pair:
        first, second = sorted((int(primary), int(fragment)))
        results[f"{primary}/{fragment}"] = {
            "merge_checks": audit.get((first, second), []),
            "phase_source": phase_source,
            **{i: {"members": summarize(rows_for_track(records[int(i)], frames, motion,
                                                        (float(x), float(y)))),
                   "decisions": decisions[int(i)], "qualifying_votes": votes[int(i)],
                   "confirmation_covariances": covariances[int(i)],
                   "viewpoint_witnesses": [v for v in votes[int(i)] if v["viewpoint_witness"]]}
               for i in (primary, fragment)}
        }
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()

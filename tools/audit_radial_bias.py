#!/usr/bin/env python3
"""Compare exact replay members, co-acquisitions and repeated RGB-D summaries offline."""

import argparse
from collections import Counter, defaultdict
from itertools import combinations, groupby
import json
import math
from pathlib import Path
from statistics import median

from analyze_systematic_localization import recorded_phases, trace_membership
from evaluate_run import evaluate, parse_log, truth_from_file


def read_log(path):
    observations, depths = defaultdict(list), defaultdict(list)
    depth_stamps = []
    for line in path.read_text().splitlines():
        fields = line.split()
        if not fields:
            continue
        if fields[0] == "obs":
            observations[int(fields[1])].append(tuple(map(float, fields[2:])))
        elif fields[0] == "depth":
            stamp, depth_stamp = int(fields[1]), int(fields[12])
            depth_stamps.append((stamp, depth_stamp))
            depths[stamp].append(tuple(fields[2:12] + fields[13:]))
    return observations, depths, depth_stamps


def point_errors(raw, corrected, target):
    camera = raw[15:17]
    dx, dy = raw[0] - camera[0], raw[1] - camera[1]
    scale = math.hypot(dx, dy)
    ray = (dx / scale, dy / scale)
    radial = sum((x - t) * d for t, x, d in zip(target, raw, ray))
    lateral = (raw[1] - target[1]) * ray[0] - (raw[0] - target[0]) * ray[1]
    corrected_radial = sum((x - t) * d for t, x, d in zip(target, corrected, ray))
    corrected_lateral = ((corrected[1] - target[1]) * ray[0] -
                         (corrected[0] - target[0]) * ray[1])
    median_shift = scale * (raw[10] / raw[14] - 1)
    return dict(raw_radial_m=radial, raw_transverse_m=lateral,
                corrected_radial_m=corrected_radial, corrected_transverse_m=corrected_lateral,
                median_radial_m=radial + median_shift, full_minus_selected_depth_m=raw[10] - raw[14],
                box_width_px=raw[6], selected_depth_m=raw[14], selected_mad_m=raw[13],
                projected_width_m=raw[18], full_mad_m=raw[11],
                selected_fraction=raw[12] / raw[9])


def summarize(rows):
    return {name: [min(values), median(values), max(values)]
            for name, values in ((key, [row[key] for row in rows]) for key in rows[0])}


def repeat_runs(depths, frames, phases):
    repeats = []
    for _, items in groupby(sorted(depths), key=depths.get):
        stamps = list(items)
        if len(stamps) < 2:
            continue
        records = [frames[t] for t in stamps if frames[t]]
        camera = [record[0][15:17] for record in records]
        displacement = max((math.hypot(a[0] - b[0], a[1] - b[1])
                            for a in camera for b in camera), default=None)
        repeats.append(dict(stamps=stamps, phases=dict(Counter(phases.get(t, "unknown")
                                                              for t in stamps)),
                            camera_span_m=displacement,
                            identical_map_rows=bool(records) and all(r == records[0] for r in records)))
    return repeats


def comparison(first, second, truth_first, truth_second):
    observed_baseline = [b - a for a, b in zip(first, second)]
    truth_baseline = [b - a for a, b in zip(truth_first, truth_second)]
    residuals = [[p - t for p, t in zip(x, y)] for x, y in
                 ((first, truth_first), (second, truth_second))]
    shift = [(a + b) / 2 for a, b in zip(*residuals)]
    angle = math.atan2(observed_baseline[1], observed_baseline[0]) - math.atan2(
        truth_baseline[1], truth_baseline[0])
    return dict(raw_minus_truth_xy_m=residuals, common_shift_xy_m=shift,
                post_translation_residual_m=math.hypot(*(a - b for a, b in zip(*residuals))) / 2,
                separation_difference_m=math.hypot(*observed_baseline) - math.hypot(*truth_baseline),
                baseline_yaw_difference_deg=math.degrees(math.remainder(angle, 2 * math.pi)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("observations", type=Path)
    parser.add_argument("trace", type=Path)
    parser.add_argument("audit", type=Path)
    parser.add_argument("truth", type=Path)
    parser.add_argument("--pair", nargs=2, type=int, action="append", required=True,
                        metavar=("PRIMARY", "FRAGMENT"))
    args = parser.parse_args()
    trace = args.trace.read_text()
    matches = {entry["track"]: entry["truth_xy_m"] for entry in
               evaluate(parse_log(trace), truth_from_file(args.truth), .50)["matched"]}
    members, decisions, votes, covariances = trace_membership(trace)
    frames, depths, depth_stamps = read_log(args.observations)
    phases = recorded_phases(args.audit.read_text(), frames) or {}
    controls = [(track, stamp, ordinal, corrected) for track in matches
                for stamp, ordinal, corrected in members[track]]
    fragments = {}
    for primary, fragment in args.pair:
        target = matches[primary]
        first = decisions[fragment][0]["stamp"]
        qualifying = {vote["acquisition"] for vote in votes[fragment] if vote["stamp"] == first}
        rows = {stamp: point_errors(frames[stamp][ordinal], corrected, target)
                for stamp, ordinal, corrected in members[fragment]}
        fragments[fragment] = dict(
            primary=primary, membership_by_phase=dict(Counter(phases.get(stamp, "unknown")
                                                               for stamp in rows)),
            all_members=summarize(list(rows.values())), first_confirmation=decisions[fragment][0],
            first_confirmation_members=summarize([row for stamp, row in rows.items()
                                                   if stamp in qualifying]),
            first_confirmation_covariance=covariances[fragment][0])
    coacquisitions = []
    for (_, left), (_, right) in combinations(args.pair, 2):
        left_rows = {s: (i, p) for s, i, p in members[left]}
        right_rows = {s: (i, p) for s, i, p in members[right]}
        for stamp in sorted(left_rows.keys() & right_rows.keys()):
            first, second = frames[stamp][left_rows[stamp][0]], frames[stamp][right_rows[stamp][0]]
            reference = first[15:17]
            nearby = sorted((math.hypot(x[15] - reference[0], x[16] - reference[1]), t, s, i, p)
                            for t, s, i, p in controls for x in [frames[s][i]])
            nearest = {}
            for distance, track, time, ordinal, corrected in nearby:
                if track in nearest:
                    continue
                nearest[track] = dict(
                    camera_distance_m=distance, stamp=time, phase=phases.get(time, "unknown"),
                    **point_errors(frames[time][ordinal], corrected, matches[track]))
            coacquisitions.append(dict(
                stamp=stamp, camera_xy_m=reference, phase=phases.get(stamp, "unknown"),
                fragments=[left, right],
                same_stamp_control_tracks=[t for t, s, _, _ in controls if s == stamp],
                nearest_camera_controls_by_track=nearest,
                observations={str(t): point_errors(raw, corrected, matches[fragments[t]["primary"]])
                              for t, raw, corrected in
                              ((left, first, left_rows[stamp][1]), (right, second, right_rows[stamp][1]))},
                **comparison(first[:2], second[:2], matches[fragments[left]["primary"]],
                             matches[fragments[right]["primary"]])))

    exact_projection = [math.hypot(row[0] - row[15] - row[14] * row[24],
                                   row[1] - row[16] - row[14] * row[27])
                        for rows in frames.values() for row in rows if len(row) == 28]
    print(json.dumps(dict(
        fragments=fragments, coacquisitions=coacquisitions, depth_frames=len(depths),
        exact_depth_stamp_mismatches=sum(a != b for a, b in depth_stamps),
        projection_rows_checked=len(exact_projection),
        max_projection_closure_m=max(exact_projection, default=None),
        repeated_frame_summaries=repeat_runs(depths, frames, phases)), indent=2))


if __name__ == "__main__":
    main()

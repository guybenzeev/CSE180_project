#!/usr/bin/env python3
"""Run the optimized tracker ablations on prerecorded observations."""

import argparse
import json
import math
from pathlib import Path
import re
from statistics import median
import subprocess

from analyze_tracking_replay import CONTROLLED
from evaluate_run import evaluate, parse_log, truth_from_file


FULL_RUNS = (
    ("pilot-experimental", "practice", 3),
    ("pilot-optimized", "practice", 3),
    ("pilot-seed789-optimized", "practice-seed789", 13),
    ("seed42-refined", "seed-42-n12", 12),
    ("seed42-experimental", "seed-42-n12", 12),
    ("seed123-experimental", "seed-123-n12", 12),
    ("seed123-suppression", "seed-123-n12", 12),
    ("seed456-suppression-v2", "seed-456-n12", 12),
)
VARIANTS = (
    ("baseline", "uniform", "legacy", "average"),
    ("geometry", "uniform", "angular_lateral", "average"),
    ("covariance", "uniform", "legacy", "kalman"),
    ("correlated", "uniform", "legacy", "viewpoint_kalman"),
    ("combined", "uniform", "angular_lateral", "viewpoint_kalman"),
    ("geometry_covariance", "uniform", "angular_lateral", "kalman"),
    ("angle_only", "uniform", "angular", "average"),
    ("depth_quality", "depth_quality", "legacy", "average"),
    ("depth_confidence", "depth_confidence", "legacy", "average"),
)
COMMON = (
    "--revisable-fragments", "5",
    "--single-view-max-depth", "8", "--single-view-max-height", "3",
    "--map-bounds", "-15.1", "-25", "0", "30.1799993254", "50.2199988782",
    "--legacy-image-size", "320", "240",
)


def score(output, truth):
    parsed = parse_log(output)
    metrics = evaluate(parsed, truth, .50)
    matches = {item["track"]: item for item in metrics["matched"]}
    # Classify only the unmatched estimates without changing the matching gate.
    fragments = []
    for track in parsed["confirmed_tracks"]:
        if track["id"] not in matches and any(
            math.hypot(track["xyz_m"][0] - match["truth_xy_m"][0],
                       track["xyz_m"][1] - match["truth_xy_m"][1]) <= 1.
            for match in matches.values()
        ):
            fragments.append(track["id"])
    metrics["fragment_audit_1m"] = fragments
    metrics["outside_fragment_audit_1m"] = sorted(
        set(metrics["duplicate_tracks"] + metrics["other_false_positive_tracks"]) - set(fragments))

    squared_errors = []
    for track, xx, xy, yy in re.findall(r"^track_covariance (\d+) (\S+) (\S+) (\S+) \d+$",
                                        output, re.MULTILINE):
        if int(track) not in matches:
            continue
        match = matches[int(track)]
        dx, dy = (value - truth_value for value, truth_value in
                  zip(match["estimated_xyz_m"], match["truth_xy_m"]))
        xx, xy, yy = map(float, (xx, xy, yy))
        determinant = xx * yy - xy * xy
        if determinant <= 0.:
            raise ValueError(f"non-positive covariance determinant for track {track}")
        squared_errors.append((yy * dx * dx - 2 * xy * dx * dy + xx * dy * dy) / determinant)
    if squared_errors:
        metrics["matched_position_calibration"] = {
            "tracks": len(squared_errors),
            "median_squared_mahalanobis_error": median(squared_errors),
            "inside_nominal_95_percent_ellipse": sum(value <= 5.991 for value in squared_errors),
        }
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("replay", type=Path, help="path to compiled C++ search_replay")
    parser.add_argument("--runtime", type=Path, default=Path(".cse180-runtime"))
    parser.add_argument("--manifests", type=Path, default=Path("docs/evaluation"))
    parser.add_argument("--repetitions", type=int, default=5)
    parser.add_argument("--seed789-recording", type=Path,
                        help="add a 13-person seed-789 capture and the measurement-quality ablations")
    args = parser.parse_args()
    if args.repetitions < 1:
        parser.error("--repetitions must be positive")

    runs = args.runtime / "runs"
    captures = {}
    for name, manifest, population in FULL_RUNS:
        directory = args.manifests if manifest.startswith("practice") else args.runtime / "populations"
        truth = truth_from_file(directory / f"{manifest}.json")
        if not len(truth) == len({tuple(person["xy_m"]) for person in truth}) == population:
            raise ValueError(f"expected {population} unique positions in {manifest}")
        captures[name] = (runs / f"{name}.observations", truth)
    variants = [(name, weighting, viewpoints, estimation, ".31")
                for name, weighting, viewpoints, estimation in VARIANTS]
    if args.seed789_recording:
        _, truth = captures["pilot-seed789-optimized"]
        captures[args.seed789_recording.stem] = (args.seed789_recording, truth)
        variants.extend((
            ("uncertainty_lateral", "uniform", "uncertainty_lateral", "average", ".31"),
            ("resolved_lateral", "uniform", "resolved_lateral", "average", ".31"),
            ("resolved", "uniform", "resolved", "average", ".31"),
            ("no_surface_shift", "uniform", "angular_lateral", "average", "0"),
        ))
    for label, file, points in CONTROLLED:
        captures[label] = (runs / file, [{"name": str(i), "xy_m": xy} for i, xy in enumerate(points)])

    results = {}
    for name, (capture, truth) in captures.items():
        results[name] = {}
        for variant, weighting, viewpoints, estimation, shift in variants:
            command = [str(args.replay.resolve()), str(capture), "evidence", "5", weighting, "2",
                       *COMMON, "--viewpoints", viewpoints, "--estimation", estimation,
                       "--surface-to-center", shift, "--benchmark"]
            times = []
            for _ in range(args.repetitions):
                output = subprocess.check_output(command, text=True)
                times.append(float(re.search(r"^Tracking milliseconds: (\S+)$",
                                             output, re.MULTILINE)[1]))
            metrics = score(output, truth)
            metrics["median_tracking_ms"] = median(times)
            results[name][variant] = metrics
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()

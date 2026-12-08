#!/usr/bin/env python3
"""Run the optimized tracker ablations on prerecorded observations."""

import argparse
import json
import math
from pathlib import Path
import re
from statistics import median
import subprocess
from tempfile import TemporaryDirectory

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
CONFIRMATION_TRIALS = (
    ("live_resolved", "optical_depth", "none", "average"),
    ("viewing_range", "range", "none", "average"),
    ("single_uncertainty", "uncertainty", "none", "average"),
    ("single_range_and_uncertainty", "range_uncertainty", "none", "average"),
    ("angular_pair", "optical_depth", "pair", "average"),
    ("angular_grouped", "optical_depth", "grouped", "average"),
    ("range_and_pair", "range", "pair", "average"),
    ("range_and_grouped", "range", "grouped", "average"),
    ("uncertainty_and_grouped", "uncertainty", "grouped", "average"),
    ("both_paths", "range_uncertainty", "grouped", "average"),
    ("grouped_position", "optical_depth", "none", "viewpoint_kalman"),
)
UNCERTAINTY_PROFILE = (
    "--viewpoints", "resolved_lateral", "--single-view", "range",
    "--angular-uncertainty", "grouped",
)


def with_full_region_median(capture, output):
    """Change only usable measurements along their already recorded projection rays."""
    with capture.open() as src, output.open("x") as dest:
        for line in src:
            if not line.startswith("obs "):
                dest.write(line)
                continue
            _, stamp, *raw = line.split()
            median_depth, selected_depth = float(raw[10]), float(raw[14])
            if not (.3 <= median_depth <= 100.) or selected_depth <= 0.:
                dest.write(line)
                continue
            scale = median_depth / selected_depth
            camera = [float(value) for value in raw[15:18]]
            position = [origin + (float(point) - origin) * scale
                        for point, origin in zip(raw[:3], camera)]
            if not 0. <= position[2] <= 2.3:
                continue
            raw[:3] = [str(value) for value in position]
            raw[12:15] = [raw[8], raw[11], raw[10]]
            # Projected box width and height, then the pixel columns of the XY Jacobian.
            for index in (18, 19, 22, 23, 25, 26):
                if index < len(raw):
                    raw[index] = str(float(raw[index]) * scale)
            dest.write(f"obs {stamp} {' '.join(raw)}\n")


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
    parser.add_argument("--seed789-recording", type=Path, action="append", default=[],
                        help="add a 13-person seed-789 capture (repeatable)")
    parser.add_argument("--confirmation-pathways", action="store_true",
                        help="compare range and covariance changes on top of demo_resolved")
    parser.add_argument("--recording", nargs=2, type=Path, action="append", default=[],
                        metavar=("OBSERVATIONS", "TRUTH_JSON"))
    parser.add_argument("--include-unlabeled", action="store_true",
                        help="replay other archives and report counts without ground truth")
    parser.add_argument("--radial-bias", action="store_true",
                        help="compare demo_uncertainty, no radial shift, and full-region median")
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
    for capture in args.seed789_recording:
        _, truth = captures["pilot-seed789-optimized"]
        captures[capture.stem] = (capture, truth)
    for capture, manifest in args.recording:
        truth = truth_from_file(manifest)
        if not truth or len(truth) != len({tuple(person["xy_m"]) for person in truth}):
            raise ValueError(f"expected unique positions in {manifest}")
        captures[capture.stem] = (capture, truth)
    if args.radial_bias:
        variants = [(name, "uniform", [*UNCERTAINTY_PROFILE, "--surface-to-center", shift])
                    for name, shift in (("demo_uncertainty", ".31"), ("no_surface_shift", "0"),
                                        ("full_region_median", ".31"))]
    elif args.confirmation_pathways:
        variants = [(name, "uniform", ["--viewpoints", "resolved_lateral",
                                      "--surface-to-center", ".31", "--estimation", estimation,
                                      "--single-view", single, "--angular-uncertainty", angular])
                    for name, single, angular, estimation in CONFIRMATION_TRIALS]
    else:
        configurations = [(name, weighting, viewpoints, estimation, ".31")
                          for name, weighting, viewpoints, estimation in VARIANTS]
        if args.seed789_recording:
            configurations.extend((
                ("uncertainty_lateral", "uniform", "uncertainty_lateral", "average", ".31"),
                ("resolved_lateral", "uniform", "resolved_lateral", "average", ".31"),
                ("resolved", "uniform", "resolved", "average", ".31"),
                ("no_surface_shift", "uniform", "angular_lateral", "average", "0"),
            ))
        variants = [(name, weighting, ["--viewpoints", viewpoints, "--estimation", estimation,
                                      "--surface-to-center", shift])
                    for name, weighting, viewpoints, estimation, shift in configurations]
    for label, file, points in CONTROLLED:
        captures[label] = (runs / file, [{"name": str(i), "xy_m": xy} for i, xy in enumerate(points)])
    if args.include_unlabeled:
        known = {capture.resolve() for capture, _ in captures.values()}
        for capture in sorted(runs.rglob("*.observations")):
            if capture.resolve() not in known:
                captures[str(capture.relative_to(runs))] = (capture, None)

    results = {}
    with TemporaryDirectory(prefix="warehouse-replay-") as directory:
        for index, (name, (capture, truth)) in enumerate(captures.items()):
            results[name] = {}
            for variant, weighting, options in variants:
                source = capture
                if variant == "full_region_median":
                    source = Path(directory) / f"{index}.observations"
                    with_full_region_median(capture, source)
                command = [str(args.replay.resolve()), str(source), "evidence", "5", weighting, "2",
                           *COMMON, *options, "--benchmark"]
                times = []
                for _ in range(args.repetitions):
                    output = subprocess.check_output(command, text=True)
                    times.append(float(re.search(r"^Tracking milliseconds: (\S+)$",
                                                 output, re.MULTILINE)[1]))
                metrics = score(output, truth) if truth is not None else {"summary": parse_log(output)["summary"]}
                metrics["median_tracking_ms"] = median(times)
                results[name][variant] = metrics
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Score C++ observation replays and reconstruct the refined duplicate histories."""

import argparse
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import re
import statistics
import subprocess

from evaluate_run import evaluate, parse_log, truth_from_file


TRACK = re.compile(
    r"^(Confirmed|Tentative) person (\d+): \(([^,]+), ([^,]+), ([^)]+)\), observations=(\d+)$",
    re.MULTILINE,
)
REPLAY = re.compile(r"^Replay: (.*)$", re.MULTILINE)
SCORE_GATE = .5
FRAGMENT_AUDIT_GATE = .8
CONTROLLED = (
    ("nearby simultaneous", "tracking-verified/tracking-geometry.observations",
     [(0., 0.), (3., 0.), (3.35, 0.)]),
    ("brief, occluded, distant, low object", "overcount-controlled/evidence-geometry.observations",
     [(1., 0.), (3., 0.), (5., 0.)]),
    ("stationary synthetic RGB-D", "tracking-verified/foreground-100.observations",
     [(d, -(u - 180.) * d / 220.) for u, d in [(40, 5.5), (95, 6.2), (150, 7.4), (205, 4.)]]),
    ("south + clipped west", "overcount-west-replay/foreground-100.observations", [(-12., 15.)]),
    ("brief south", "overcount-west-replay/south-first-two.observations", [(-12., 15.)]),
    ("brief clipped west", "overcount-west-replay/west-first-five.observations", [(-12., 15.)]),
    ("injected chairs, foreground", "overcount-furniture-replay/foreground-100.observations", []),
    ("injected chairs, median", "overcount-furniture-replay/median-100.observations", []),
)


def experiment_options(fraction=None, anchors=None, depth=None):
    result = []
    for flag, value in (("--surface-to-center", fraction), ("--revisable-fragments", anchors),
                        ("--single-view-max-depth", depth)):
        if value is not None:
            result.extend((flag, str(value)))
    return result


def replay(binary, capture, extras=(), weighting="uniform"):
    output = subprocess.check_output(
        [binary, capture, "evidence", "5", weighting, "2", *extras], text=True)
    counters = {key: int(value) for key, value in
                (pair.split("=") for pair in REPLAY.search(output)[1].split())}
    tracks = [
        {"id": int(i), "xyz_m": [float(x), float(y), float(z)], "observations": int(n)}
        for status, i, x, y, z, n in TRACK.findall(output) if status == "Confirmed"
    ]
    return {"confirmed_tracks": tracks, "tentative_tracks": counters["tentative"]}, counters, output


def audit_rows(output):
    rows = defaultdict(list)
    for line in output.splitlines():
        if line.startswith("merge_pair "):
            _, stamp, first, second, *fields = line.split()
            row = dict(field.split("=") for field in fields)
            rows[tuple(sorted((int(first), int(second))))].append({
                "stamp": int(stamp), **{key: value if key == "verdict" else float(value)
                                       for key, value in row.items()}})
    return rows


def parse_trace(output, capture):
    raw = defaultdict(list)
    for line in capture.read_text().splitlines():
        if line.startswith("obs "):
            _, stamp, *values = line.split()
            raw[int(stamp)].append(tuple(map(float, values)))
    assignments, means = defaultdict(list), defaultdict(list)
    lineage, retained = defaultdict(set), defaultdict(set)
    separations, merges = [], []
    for line in output.splitlines():
        kind, *fields = line.split() if line.strip() else ("",)
        if kind == "association":
            stamp, ordinal, track = map(int, fields[:3])
            assignments[track].append(
                (stamp, ordinal, fields[3], float(fields[4]), raw[stamp][ordinal]))
        elif kind == "track_mean":
            stamp, track = map(int, fields[:2])
            means[track].append((stamp, *map(float, fields[2:5]), int(fields[5])))
        elif kind == "track_member":
            track, member = map(int, fields)
            lineage[track].add(member)
        elif kind == "track_obs":
            track, stamp = map(int, fields[:2])
            retained[track].add(stamp)
        elif kind == "separation":
            separations.append(tuple(map(int, fields)))
        elif kind == "merge":
            stamp, keep, retire = map(int, fields[:3])
            merges.append((stamp, keep, retire, fields[3], *map(float, fields[4:])))
    return assignments, means, lineage, retained, separations, merges, min(raw)


def track_stats(samples, truth):
    points = [record[-1] for record in samples]
    rays = [(row[0] - row[15], row[1] - row[16]) for row in points]
    residuals = []
    for row, (dx, dy) in zip(points, rays):
        norm = math.hypot(dx, dy)
        if norm:
            ex, ey = truth[0] - row[0], truth[1] - row[1]
            residuals.append(((ex * dx + ey * dy) / norm, (-ex * dy + ey * dx) / norm))
    bearings = [math.atan2(-dy, -dx) for dx, dy in rays]
    median = statistics.median
    return {
        "assigned_observations_before_timestamp_deduplication": len(samples),
        "confidence_median": median(row[3] for row in points),
        "depth_median_m": median(row[14] for row in points),
        "selected_mad_median_m": median(row[13] for row in points),
        "selected_fraction_median": median(row[12] / row[9] for row in points),
        "projected_width_median_m": median(row[18] for row in points),
        "camera_bearing_circular_mean_deg": math.degrees(math.atan2(
            sum(map(math.sin, bearings)), sum(map(math.cos, bearings)))),
        "camera_baseline_m": max(math.dist(a[15:17], b[15:17]) for a in points for b in points),
        "truth_minus_observation_radial_median_m": median(r[0] for r in residuals),
        "truth_minus_observation_cross_ray_median_m": median(r[1] for r in residuals),
    }


def track_destinations(baseline, experimental, wanted, confirmed):
    """Count each original assignment by its surviving experimental owner."""
    assignments, _, lineage, *_ = experimental
    owners = {(stamp, ordinal): track for track, members in lineage.items()
              for member in members for stamp, ordinal, *_ in assignments[member]}
    assignments, _, lineage, *_ = baseline
    return {track: [
        {"experimental_id": owner, "confirmed": owner in confirmed, "assigned_observations": n}
        for owner, n in Counter(owners[stamp, ordinal] for member in lineage[track]
                               for stamp, ordinal, *_ in assignments[member]).most_common()]
            for track in sorted(wanted)}


def plot_pair(path, pair, truth, trace):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MultipleLocator

    assignments, means, lineage, _, separations, merges, start = trace
    elapsed = lambda stamp: (stamp - start) / 1e9
    fig, axes = plt.subplots(4, 2, figsize=(13, 12), layout="constrained")
    xy, camera, mean_x, mean_y, confidence, depth, quality, decisions = axes.flat
    dispersion = quality.twinx()
    for ix, (track, color) in enumerate(zip(pair, ("#0072b2", "#d55e00"))):
        members = lineage[track]
        label = f"Track {track}"
        for member in sorted(members):
            series = assignments[member]
            stamps = [elapsed(row[0]) for row in series]
            rows = [row[-1] for row in series]
            legend = label if member == track else None
            xy.scatter([r[0] for r in rows], [r[1] for r in rows], s=14, alpha=.55,
                       color=color, label=legend)
            camera.scatter([r[15] for r in rows], [r[16] for r in rows], s=12,
                           color=color, alpha=.55, label=legend)
            for r in rows[::max(1, len(rows) // 14)]:
                camera.annotate("", xy=r[:2], xytext=r[15:17],
                                arrowprops=dict(arrowstyle="->", color=color, alpha=.19, lw=.8))
            for col, ax in ((1, mean_x), (2, mean_y)):
                history = means[member]
                ax.plot([elapsed(r[0]) for r in history], [r[col] for r in history],
                        color=color, alpha=1. if member == track else .45, label=legend)
                ax.scatter(stamps[0], rows[0][col-1], color=color, marker="^", s=24)
            confidence.scatter(stamps, [r[3] for r in rows], color=color, s=9)
            depth.scatter(stamps, [r[14] for r in rows], color=color, s=9)
            quality.scatter(stamps, [r[12] / r[9] for r in rows], color=color, s=9)
            dispersion.scatter(stamps, [r[13] for r in rows], color=color, marker="x", s=12, alpha=.5)
            decisions.scatter(stamps, [ix * .9 + max(0., row[3]) for row in series],
                              color=color, s=9)
            decisions.scatter(stamps[0], ix * .9, marker="^", color=color, s=40)
        for stamp, keep, retire, *_ in merges:
            if stamp and keep in members and retire in members:
                decisions.scatter(elapsed(stamp), ix * .9 + .68, color=color, marker="D", s=25)
        for stamp, a, b in separations:
            if (a in members) != (b in members):
                decisions.scatter(elapsed(stamp), ix * .9 + .79, color=color, marker="|", s=85)
    for ax in (xy, camera):
        ax.scatter(*truth, marker="*", color="black", s=75, label="Model origin", zorder=5)
        ax.set(xlabel="Map x (m)", ylabel="Map y (m)", aspect="equal")
        ax.legend(fontsize=8)
    xy.set_title("Localized observations")
    camera.set_title("Camera positions and sampled viewing rays")
    mean_x.set(ylabel="Mean x (m)", title="Track mean x (▲ creation)")
    mean_y.set(ylabel="Mean y (m)", title="Track mean y (▲ creation)")
    confidence.set(ylabel="Detector confidence", title="Observation confidence")
    depth.set(ylabel="Optical depth (m)", title="Selected depth")
    quality.set(ylabel="Selected / total pixels", title="Selected depth support (•) and dispersion (×)")
    dispersion.set_ylabel("Selected-band MAD (m)")
    decisions.set(yticks=[.3, 1.2], yticklabels=[str(track) for track in pair], ylabel="Track",
                  title="Assignment residual (0–0.6 m per row)\n▲ Create · ◆ Merge · | Separation vote")
    times = [elapsed(s) for track in pair for member in lineage[track]
             for s, *_ in assignments[member]]
    margin = max(5., .04 * (max(times) - min(times)))
    for ax in (mean_x, mean_y, confidence, depth, quality, decisions):
        ax.set_xlabel("Simulated seconds since first localized observation")
        if max(times) - min(times) > 800:
            ax.xaxis.set_major_locator(MultipleLocator(200))
        ax.set_xlim(left=min(times) - margin, right=max(times) + margin)
    for ax in axes.flat:
        ax.grid(alpha=.2)
    fig.suptitle(f"Refined replay · matched track {pair[0]} and excess track {pair[1]}")
    fig.savefig(path, dpi=140)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--runtime", type=Path, default=Path(".cse180-runtime"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--figures", type=Path)
    parser.add_argument("--fraction", type=float, default=.31)
    parser.add_argument("--anchor-evidence", type=int, default=5)
    parser.add_argument("--single-view-depth", type=float, default=8.)
    args = parser.parse_args()
    runs = args.runtime / "runs"
    truth = truth_from_file(args.runtime / "populations/seed-42-n12.json")
    live = parse_log((runs / "seed42-refined-full.log").read_text())
    capture = runs / "seed42-refined.observations"
    baseline, counts, output = replay(args.binary, capture, ["--trace", "--explain"])
    live_by_id = {t["id"]: t for t in live["confirmed_tracks"]}
    baseline_by_id = {t["id"]: t for t in baseline["confirmed_tracks"]}
    assert live_by_id.keys() == baseline_by_id.keys()
    assert all(live_by_id[i]["observations"] == t["observations"] for i, t in baseline_by_id.items())
    max_coordinate_delta = max(abs(x-y) for i, t in baseline_by_id.items()
                               for x, y in zip(t["xyz_m"], live_by_id[i]["xyz_m"]))
    live_counts = dict(re.findall(r"(\w+)=(\d+)", live["latest_perception"]))
    assert (counts["frames"], counts["localized"], counts["confirmed"], counts["tentative"],
            counts["retired"]) == (852, *(int(live_counts[key]) for key in
                                          ("localized", "confirmed", "tentative", "consolidated")))
    assert max_coordinate_delta <= .000501
    trace = parse_trace(output, capture)
    assignments, _, lineage, retained, separations, merges, _ = trace
    audit = audit_rows((runs / "seed42-refined.merge.log").read_text())
    replay_audit = audit_rows(output)
    live_metrics = evaluate(live, truth, SCORE_GATE)
    audit_metrics = evaluate(live, truth, FRAGMENT_AUDIT_GATE)
    pair_results = []
    for excess in audit_metrics["duplicate_tracks"]:
        item = min(live_metrics["matched"], key=lambda m:
                   math.dist(m["truth_xy_m"], live_by_id[excess]["xyz_m"][:2]))
        matched, origin = item["track"], item["truth_xy_m"]
        pair = matched, excess
        key = tuple(sorted(pair))
        terminal = audit[key][-1]
        replay_terminal = replay_audit[key][-1]
        assert terminal["verdict"] == replay_terminal["verdict"]
        for column in ("distance_m", "max_checked_fragment_m"):
            assert abs(terminal[column] - replay_terminal[column]) <= .000001
        sides = [lineage[t] for t in pair]
        history = [row for row in merges if any(row[1] in side and row[2] in side for side in sides)]
        pair_results.append({
            "pair": pair, "person": item["person"], "truth_xy_m": origin,
            "excess_error_m": math.dist(origin, live_by_id[excess]["xyz_m"][:2]),
            "terminal": terminal, "audit_verdicts": dict(Counter(row["verdict"] for row in audit[key])),
            "cross_fragment_separation_votes": sum(
                (a in sides[0] and b in sides[1]) or (a in sides[1] and b in sides[0])
                for _, a, b in separations),
            "shared_retained_stamps": len(retained[matched] & retained[excess]),
            "members": [sorted(s) for s in sides], "merges": history,
            "track_stats": [track_stats([sample for member in sorted(side)
                                         for sample in assignments[member]], origin) for side in sides],
        })
        if args.figures:
            args.figures.mkdir(parents=True, exist_ok=True)
            plot_pair(args.figures / f"tracks-{matched}-{excess}.png", pair, origin, trace)

    fraction, anchors, depth = args.fraction, args.anchor_evidence, args.single_view_depth
    experiments = {
        "refined": ([], "uniform"),
        "depth quality": ([], "depth_quality"),
        "depth confidence": ([], "depth_confidence"),
        "anchor revision only": (experiment_options(anchors=anchors), "uniform"),
        "depth-dependent confirmation only": (experiment_options(depth=depth), "uniform"),
        "center and anchor revision": (experiment_options(fraction, anchors), "uniform"),
        "experimental": (experiment_options(fraction, anchors, depth), "uniform"),
        **{f"center only {f:g}": (experiment_options(f), "uniform")
           for f in (.15, .25, fraction, .4, .5)},
        **{f"combined, fraction {f:g}": (experiment_options(f, anchors, depth), "uniform")
           for f in (.25, .30, .32, .35, .4)},
        **{f"combined, single-view {d:g} m": (experiment_options(fraction, anchors, d), "uniform")
           for d in (7.5, 8.5, 9., 10.)},
    }
    results = {}
    for name, (flags, weighting) in experiments.items():
        parsed, counters, detail = replay(
            args.binary, capture, [*flags, "--trace"] if name == "experimental" else flags, weighting)
        results[name] = {
            "flags": flags, "weighting": weighting, "replay": counters,
            "score": evaluate(parsed, truth, SCORE_GATE),
            "fragment_audit": evaluate(parsed, truth, FRAGMENT_AUDIT_GATE),
        }
        if name == "experimental":
            selected_trace = parse_trace(detail, capture)
            results[name]["revised_anchor_merges"] = [
                row for row in selected_trace[5] if row[3] == "anchor_revised"]
            results[name]["original_track_destinations"] = track_destinations(
                trace, selected_trace, {t for p in pair_results for t in p["pair"]},
                {t["id"] for t in parsed["confirmed_tracks"]})
    controlled = {}
    for name, relative_path, origins in CONTROLLED:
        local_truth = [{"name": f"target-{n+1}", "xy_m": xy} for n, xy in enumerate(origins)]
        controlled[name] = {}
        for mode in ("refined", "depth-dependent confirmation only", "experimental",
                     "combined, fraction 0.35", "combined, single-view 10 m"):
            flags, weighting = experiments[mode]
            parsed, counters, _ = replay(args.binary, runs / relative_path, flags, weighting)
            controlled[name][mode] = evaluate(parsed, local_truth, SCORE_GATE) | {"replay": counters}

    report = {
        "live": live_metrics, "live_fragment_audit": audit_metrics, "pairs": pair_results,
        "reproduction": {"replay": counts, "max_abs_coordinate_delta_m": max_coordinate_delta},
        "seed42_replay": results, "controlled_replay": controlled,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n")
    for name, result in results.items():
        score = result["score"]
        print(f"{name}: {score['true_positives']}/{score['confirmed_track_count']} matched/confirmed, "
              f"F1={score['f1_score']:.3f}, RMSE={score['localization_error_m']['rmse']}")


if __name__ == "__main__":
    main()

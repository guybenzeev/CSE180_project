#!/usr/bin/env python3
"""Evaluate final confirmed search tracks against independent ground truth."""

import argparse
import csv
import json
import math
from pathlib import Path
import re
import statistics


def parse_log(log):
    # If a file contains appended launches, evaluate only the most recent run.
    run_starts = list(re.finditer(r"Saved runtime start \(", log))
    if run_starts:
        log = log[run_starts[-1].start():]
    visits = [
        {"waypoint": int(index), "observed": int(observed), "planned": int(planned)}
        for index, observed, planned in re.findall(
            r"Waypoint (\d+) visited, observed (\d+)/(\d+) headings", log)
    ]
    failures = [int(index) for index in re.findall(r"Waypoint (\d+) failed to reach", log)]
    tracks = [
        {"id": int(index), "xyz_m": [float(x), float(y), float(z)], "observations": int(count)}
        for index, x, y, z, count in re.findall(
            r"Confirmed person (\d+): \(([^,]+), ([^,]+), ([^)]+)\), observations=(\d+)", log)
    ]
    summaries = re.findall(r"Search (finished|interrupted): ([^\n]+)", log)
    replays = re.findall(r"Replay: ([^\n]+)", log)
    summary_text = summaries[-1][1] if summaries else (replays[-1] if replays else None)
    timings = re.findall(r"sim=([\d.]+) s wall=([\d.]+) s", summary_text or "")
    offsets = re.findall(r"Return offset from start: ([\d.]+) m", log)
    stats = re.findall(r"Perception: ([^\n]+)", log)
    starts = re.findall(r"Saved runtime start \(([^)]+)\), visiting (\d+) waypoints", log)
    last_goals = re.findall(r"Waypoint (\d+)/(\d+) \(", log)
    latest = stats[-1] if stats else (replays[-1] if replays else "")
    counters = {key: int(value) for key, value in re.findall(r"(\w+)=(\d+)", latest)}
    action_failures = re.search(r"action_failures=(\d+)", summary_text or "")
    incomplete = re.search(r"incomplete=(\d+)", summary_text or "")
    return {
        "status": summaries[-1][0] if summaries else ("replay" if replays else "no_terminal_summary"),
        "summary": summary_text,
        "search_duration": {
            "sim_seconds": float(timings[-1][0]) if timings else None,
            "wall_seconds": float(timings[-1][1]) if timings else None,
        },
        "start": starts[-1][0] if starts else None,
        "last_dispatched_waypoint": int(last_goals[-1][0]) if last_goals else None,
        "visited": visits,
        "navigation_failures": {
            "failed_waypoints": failures,
            "incomplete_stops": int(incomplete.group(1)) if incomplete else None,
            "action_failures": int(action_failures.group(1)) if action_failures else None,
        },
        "return_to_start_accuracy_m": float(offsets[-1]) if offsets else None,
        "latest_perception": latest or None,
        "tentative_tracks": counters.get("tentative"),
        "suppressed_tracks": counters.get("suppressed"),
        "promoted_tracks": counters.get("promoted"),
        "demoted_tracks": counters.get("demoted"),
        "pending_observations": counters.get("pending"),
        # Track positions are terminal-only. In-progress logs must not present
        # a partial marker history as the final confirmed result.
        "confirmed_tracks": tracks if summaries or replays else None,
    }


def best_assignment(truth, tracks, gate):
    """Maximum-cardinality, minimum-cost bipartite matching via residual flow."""
    errors = [[math.hypot(track["xyz_m"][0] - person["xy_m"][0],
                          track["xyz_m"][1] - person["xy_m"][1])
               for track in tracks] for person in truth]
    truth_count, track_count = len(truth), len(tracks)
    source, truth_start = 0, 1
    track_start, sink = truth_start + truth_count, truth_start + truth_count + track_count
    graph = [[] for _ in range(sink + 1)]

    def add_edge(origin, end, capacity, cost):
        forward = [end, len(graph[end]), capacity, cost]
        reverse = [origin, len(graph[origin]), 0, -cost]
        graph[origin].append(forward)
        graph[end].append(reverse)
        return forward

    for person in range(truth_count):
        add_edge(source, truth_start + person, 1, 0.0)
    for track in range(track_count):
        add_edge(track_start + track, sink, 1, 0.0)
    match_edges = []
    for person, row in enumerate(errors):
        for track, error in enumerate(row):
            if error <= gate:
                match_edges.append((person, track, add_edge(
                    truth_start + person, track_start + track, 1, error)))

    # Bellman-Ford on this small residual network supports negative reverse
    # edges. Repeated shortest augmenting paths give min cost at maximum flow.
    while True:
        distance = [math.inf] * len(graph)
        parent = [None] * len(graph)
        distance[source] = 0.0
        for _ in range(len(graph) - 1):
            changed = False
            for node, edges in enumerate(graph):
                if not math.isfinite(distance[node]):
                    continue
                for edge_index, edge in enumerate(edges):
                    if edge[2] and distance[node] + edge[3] < distance[edge[0]] - 1e-12:
                        distance[edge[0]] = distance[node] + edge[3]
                        parent[edge[0]] = (node, edge_index)
                        changed = True
            if not changed:
                break
        if parent[sink] is None:
            break
        node = sink
        while node != source:
            previous, edge_index = parent[node]
            edge = graph[previous][edge_index]
            edge[2] -= 1
            graph[node][edge[1]][2] += 1
            node = previous
    assignment = [None] * truth_count
    for person, track, edge in match_edges:
        if edge[2] == 0:
            assignment[person] = track
    return assignment, errors


def evaluate(parsed, truth, gate):
    tracks = parsed["confirmed_tracks"]
    if tracks is None:
        return None
    assignment, errors = best_assignment(truth, tracks, gate)
    used = {index for index in assignment if index is not None}
    matched_truth = {person for person, index in enumerate(assignment) if index is not None}
    duplicates, false_positives = [], []
    for index, track in enumerate(tracks):
        if index in used:
            continue
        near_matched = [person for person in matched_truth if errors[person][index] <= gate]
        (duplicates if near_matched else false_positives).append(track["id"])
    matched = [{"person": truth[person]["name"], "truth_xy_m": truth[person]["xy_m"],
                "track": tracks[index]["id"], "estimated_xyz_m": tracks[index]["xyz_m"],
                "observations": tracks[index]["observations"],
                "horizontal_error_m": round(errors[person][index], 6)}
               for person, index in enumerate(assignment) if index is not None]
    missed = [truth[person]["name"] for person, index in enumerate(assignment) if index is None]
    localization = [item["horizontal_error_m"] for item in matched]
    tp, fp, fn = len(matched), len(tracks) - len(matched), len(truth) - len(matched)
    precision = tp / (tp + fp) if tp + fp else (1.0 if not truth else 0.0)
    recall = tp / (tp + fn) if tp + fn else 1.0
    f1 = 2 * precision * recall / (precision + recall) if precision + recall else 0.0
    return {
        "association_distance_m": gate,
        "ground_truth_population": len(truth),
        "confirmed_track_count": len(tracks),
        "tentative_track_count": parsed["tentative_tracks"],
        "suppressed_track_count": parsed["suppressed_tracks"],
        "promoted_track_count": parsed["promoted_tracks"],
        "demoted_track_count": parsed["demoted_tracks"],
        "true_positives": tp, "false_positives": fp, "missed_people_count": fn,
        "duplicate_track_count": len(duplicates),
        "precision": round(precision, 6), "recall": round(recall, 6),
        "f1_score": round(f1, 6),
        "localization_error_m": {
            "mean": round(sum(localization) / len(localization), 6) if localization else None,
            "median": round(statistics.median(localization), 6) if localization else None,
            "rmse": round(math.sqrt(sum(value * value for value in localization) / len(localization)), 6)
                    if localization else None,
            "maximum": round(max(localization), 6) if localization else None,
        },
        "observations_per_confirmed_track": [
            {"track": track["id"], "observations": track["observations"]} for track in tracks],
        "matched": matched, "missed_people": missed, "duplicate_tracks": duplicates,
        "other_false_positive_tracks": false_positives,
    }


def truth_from_file(path):
    document = json.loads(path.read_text())
    people = document.get("people")
    if not isinstance(people, list):
        raise ValueError("ground-truth JSON must contain a people array")
    result = []
    for index, person in enumerate(people):
        xy = person.get("xy_m")
        if not (isinstance(xy, list) and len(xy) == 2 and all(math.isfinite(float(v)) for v in xy)):
            raise ValueError(f"ground-truth person {index} has invalid xy_m")
        result.append({"name": str(person.get("name", f"person_{index}")),
                       "xy_m": [float(xy[0]), float(xy[1])]})
    return result


def save_csv(path, result):
    evaluation = result.get("evaluation") or {}
    timing = result["run"]["search_duration"]
    navigation = result["run"]["navigation_failures"]
    error = evaluation.get("localization_error_m", {})
    row = {
        "status": result["run"]["status"],
        "ground_truth_population": evaluation.get("ground_truth_population"),
        "confirmed_tracks": evaluation.get("confirmed_track_count"),
        "tentative_tracks": evaluation.get("tentative_track_count"),
        "suppressed_tracks": evaluation.get("suppressed_track_count"),
        "promoted_tracks": evaluation.get("promoted_track_count"),
        "demoted_tracks": evaluation.get("demoted_track_count"),
        "true_positives": evaluation.get("true_positives"),
        "false_positives": evaluation.get("false_positives"),
        "missed_people": evaluation.get("missed_people_count"),
        "duplicate_tracks": evaluation.get("duplicate_track_count"),
        "precision": evaluation.get("precision"), "recall": evaluation.get("recall"),
        "f1_score": evaluation.get("f1_score"), "mean_error_m": error.get("mean"),
        "median_error_m": error.get("median"), "rmse_m": error.get("rmse"),
        "maximum_error_m": error.get("maximum"), "sim_seconds": timing["sim_seconds"],
        "wall_seconds": timing["wall_seconds"],
        "incomplete_stops": navigation["incomplete_stops"],
        "action_failures": navigation["action_failures"],
        "return_offset_m": result["run"]["return_to_start_accuracy_m"],
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=row)
        writer.writeheader()
        writer.writerow(row)


def save_plot(path, truth, parsed, evaluation, warehouse_map=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    path.parent.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(9, 7))
    if warehouse_map:
        from plan_search import WarehouseMap
        warehouse = WarehouseMap.read(warehouse_map)
        ax.imshow(warehouse.grid == 0, origin="lower", extent=warehouse.extent,
                  cmap="Greys_r", alpha=.27)
    if truth:
        ax.scatter([p["xy_m"][0] for p in truth], [p["xy_m"][1] for p in truth],
                   marker="*", s=110, color="#1f78b4", label="Ground truth", zorder=3)
        for person in truth:
            ax.annotate(person["name"], person["xy_m"], xytext=(4, 4),
                        textcoords="offset points", fontsize=7)
    tracks = parsed["confirmed_tracks"] or []
    duplicate_ids = set((evaluation or {}).get("duplicate_tracks", []))
    fp_ids = set((evaluation or {}).get("other_false_positive_tracks", []))
    for track in tracks:
        color = "#ff7f00" if track["id"] in duplicate_ids else ("#e31a1c" if track["id"] in fp_ids else "#33a02c")
        ax.scatter(track["xyz_m"][0], track["xyz_m"][1], marker="x", s=55, color=color, zorder=4)
        ax.annotate(f"track {track['id']} ({track['observations']} obs)", track["xyz_m"][:2],
                    xytext=(4, -10), textcoords="offset points", fontsize=7)
    for match in (evaluation or {}).get("matched", []):
        ax.plot([match["truth_xy_m"][0], match["estimated_xyz_m"][0]],
                [match["truth_xy_m"][1], match["estimated_xyz_m"][1]],
                color="#666666", linewidth=.8, linestyle="--")
    ax.scatter([], [], marker="x", color="#33a02c", label="Matched confirmed")
    ax.scatter([], [], marker="x", color="#ff7f00", label="Duplicate confirmed")
    ax.scatter([], [], marker="x", color="#e31a1c", label="Other false positive")
    ax.set(title=f"Confirmed tracks vs ground truth · tentative tracks: {parsed['tentative_tracks']}",
           xlabel="map x (m)", ylabel="map y (m)", aspect="equal")
    ax.grid(True, alpha=.25)
    ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=170)
    plt.close(fig)


def summarize(log, truth, gate=1.0):
    parsed = parse_log(log)
    return {"run": parsed, "evaluation": evaluate(parsed, truth, gate)}


def confirmation_sweep(parsed, truth, gate, thresholds):
    """Re-score terminal confirmed records after filtering by their logged counts."""
    tracks = parsed["confirmed_tracks"]
    if tracks is None:
        raise ValueError("The observation sweep requires a terminal search summary")
    return [
        {"minimum_observations": minimum, **evaluate(
            {**parsed, "confirmed_tracks": [t for t in tracks if t["observations"] >= minimum],
             "tentative_tracks": None}, truth, gate)}
        for minimum in thresholds
    ]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--ground-truth", type=Path, help="population JSON from populate_warehouse.py")
    parser.add_argument("--person", nargs=3, action="append", default=[],
                        metavar=("NAME", "MAP_X", "MAP_Y"), help="legacy inline truth entry")
    parser.add_argument("--gate", type=float, default=1.0, help="maximum one-to-one XY match distance")
    parser.add_argument("--output", type=Path, help="write evaluation JSON")
    parser.add_argument("--csv", type=Path, help="write one-row metric CSV")
    parser.add_argument("--plot", type=Path, help="write comparison PNG")
    parser.add_argument("--map", type=Path, help="optional occupancy-map YAML for --plot")
    parser.add_argument("--sweep-counts", type=int, nargs="+",
                        help="re-score subsets of recorded terminal tracks")
    args = parser.parse_args()
    if not math.isfinite(args.gate) or args.gate <= 0:
        parser.error("--gate must be positive and finite")
    if args.ground_truth and args.person:
        parser.error("use --ground-truth or --person, not both")
    truth = truth_from_file(args.ground_truth) if args.ground_truth else [
        {"name": name, "xy_m": [float(x), float(y)]} for name, x, y in args.person]
    result = summarize(args.log.read_text(errors="replace"), truth, args.gate)
    if args.sweep_counts:
        if min(args.sweep_counts) < 2 or result["run"]["confirmed_tracks"] is None:
            parser.error("--sweep-counts requires counts >= 2 and a terminal summary")
        result["retrospective_confirmation_sweep"] = confirmation_sweep(
            result["run"], truth, args.gate, args.sweep_counts)
    rendered = json.dumps(result, indent=2) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered)
    if args.csv:
        save_csv(args.csv, result)
    if args.plot:
        save_plot(args.plot, truth, result["run"], result["evaluation"], args.map)
    print(rendered, end="")


if __name__ == "__main__":
    main()

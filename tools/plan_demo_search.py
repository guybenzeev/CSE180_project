#!/usr/bin/env python3
"""Compare time-budgeted warehouse routes using only the static Nav2 map.

Run in the project's planning environment (NumPy, SciPy, Pillow, Matplotlib).
"""
import argparse
import json
import math
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from plan_search import (
    PlanningGrid, RouteGraph, WarehouseMap, angular_distance, candidate_visibility,
    major_components, ordered_headings, select_waypoints, StopTimeEstimate, timed_route,
)


# From the instrumented stationary runs and the short detector A/B comparison.
SECONDS_PER_METRE = 2.18
NAV_GOAL_SECONDS = 1.20
SECONDS_PER_SPIN_RADIAN = 1.16
SPIN_GOAL_SECONDS = .08
DWELL_SECONDS = 1.45
SETTLE_SECONDS = .20
FINAL_DRAIN_SECONDS = 1.6
RELIABLE_RANGE = 5.8
RELIABLE_HALF_ANGLE = math.radians(27)
FRAMING_DEPTH = 2.7
SCENARIOS = (
    ("conservative", 5.8, 98.5, 74., .12),
    ("balanced", 7.0, 97.0, 73., .07),
    ("fast", 7.8, 95.5, 63.5, .04),
    ("targeted", 7.8, 96.5, 71., .04),
)


def pair_distances(graph, nodes):
    # Keep only distances between planning candidates; discard the larger blocks.
    rows = np.repeat(np.arange(len(graph.adj)), [len(edges) for edges in graph.adj])
    columns, lengths = zip(*(edge for edges in graph.adj for edge in edges))
    road = csr_matrix((lengths, (rows, columns)), shape=(len(graph.adj),) * 2)
    return np.vstack([dijkstra(road, indices=nodes[i:i + 24])[:, nodes]
                      for i in range(0, len(nodes), 24)])


def view_samples(warehouse, planning, args, cells, headings_by_stop):
    """Avoid rebuilding visibility work for repeated headings at a stop."""
    active = sorted({yaw for headings in headings_by_stop for yaw in headings})
    models = candidate_visibility(
        warehouse, replace(planning, candidates=np.asarray(cells)), args, active, per_heading=True,
    )
    for cell, headings, views in zip(cells, headings_by_stop, models):
        base = planning.tile_centers(cell)
        for yaw in headings:
            indices, depth = views[active.index(yaw)]
            camera = base + args.camera_offset / warehouse.resolution * np.array(
                [math.cos(yaw), math.sin(yaw)])
            ranges = np.linalg.norm(planning.target_centers[indices] - camera, axis=1)
            yield indices, depth, ranges * warehouse.resolution


def masks(samples, radius):
    geometric, reliable = [], []
    for indices, depth, ranges in samples:
        geometric.append(indices[ranges <= radius + 1e-10])
        reliable.append(indices[(ranges <= min(radius, RELIABLE_RANGE) + 1e-10)
                                & (depth >= FRAMING_DEPTH)
                                & (depth >= ranges * math.cos(RELIABLE_HALF_ANGLE))])
    return geometric, reliable


def view_matrix(views, samples):
    offsets = np.r_[0, np.cumsum([len(view) for view in views])]
    return csr_matrix((np.ones(offsets[-1], dtype=np.float32), np.concatenate(views), offsets),
                      shape=(len(views), samples))


def select(geometric, reliable, weights, steps, distances, start, goal, quality, redundancy,
           seeded_stops=(), allow_extra_stops=False):
    """Greedily add a heading or open a stop by marginal coverage per second."""
    geo_matrix = view_matrix(geometric, len(weights))
    quality_matrix = view_matrix(reliable, len(weights))
    geo_count = np.zeros(len(weights), dtype=np.int16)
    quality_stops = np.zeros(len(weights), dtype=np.int16)
    stop_count = np.zeros(distances.shape[0], dtype=int)
    covered_here = {}
    route = [start, start]
    selected = set()
    allowed = np.isin(np.arange(len(geometric)) // steps, seeded_stops) if seeded_stops else None
    total = weights.sum()
    for _ in range(300):
        geo_pct = 100 * weights[geo_count > 0].sum() / total
        quality_pct = 100 * weights[quality_stops > 0].sum() / total
        if geo_pct >= goal and quality_pct >= quality:
            break
        gain = geo_matrix @ (weights * (geo_count == 0))
        first = weights * (quality_stops == 0) * (1.4 if quality_pct < quality else .15)
        second = weights * (quality_stops == 1) * redundancy
        gain += quality_matrix @ (first + second)
        for stop, seen in covered_here.items():
            indices = slice(stop * steps, (stop + 1) * steps)
            gain[indices] -= quality_matrix[indices] @ (second * seen)
        if selected:
            gain[list(selected)] = 0
        if allowed is not None and (not allow_extra_stops or geo_pct < goal):
            gain[~allowed] = 0

        insertion = np.maximum(0, distances[route[:-1]] + distances[route[1:]]
                               - distances[route[:-1], route[1:]][:, None])
        # Charge an opening penalty to share visits and favor compact tours.
        # The full path and actual number of goals determine the reported cost.
        open_cost = 12.0 + SECONDS_PER_METRE * insertion.min(axis=0) / 2
        if seeded_stops:
            open_cost[seeded_stops] = 0.
        service = DWELL_SECONDS + SETTLE_SECONDS + SECONDS_PER_SPIN_RADIAN * math.tau / steps
        cost = service + np.where(stop_count == 0, open_cost, 0)
        winner = int(np.argmax(gain / np.repeat(cost[:-1], steps)))
        if gain[winner] <= 0:
            break
        stop = winner // steps
        if stop_count[stop] == 0:
            route.insert(int(np.argmin(insertion[:, stop])) + 1, stop)
            covered_here[stop] = np.zeros(len(weights), dtype=bool)
        selected.add(winner)
        stop_count[stop] += 1
        geo_count[geometric[winner]] += 1
        indices = reliable[winner]
        quality_stops[indices[~covered_here[stop][indices]]] += 1
        covered_here[stop][indices] = True

    # Remove headings (including whole stops) with no meaningful unique coverage.
    # Preserve the requested first-view coverage and most of the second-view area.
    required_geo = min(goal / 100 * total, weights[geo_count > 0].sum())
    required_quality = min(quality / 100 * total, weights[quality_stops > 0].sum())
    required_twice = weights[quality_stops > 1].sum() - .04 * total
    quality_at = {stop: np.zeros(len(weights), dtype=np.int8) for stop in covered_here}
    for view in selected:
        quality_at[view // steps][reliable[view]] += 1
    for view in sorted(selected, key=lambda v: (stop_count[v // steps], v)):
        stop = view // steps
        geo_count[geometric[view]] -= 1
        indices = reliable[view]
        last_here = indices[quality_at[stop][indices] == 1]
        quality_stops[last_here] -= 1
        if (weights[geo_count > 0].sum() >= required_geo
                and weights[quality_stops > 0].sum() >= required_quality
                and weights[quality_stops > 1].sum() >= required_twice):
            selected.remove(view)
            quality_at[stop][indices] -= 1
        else:
            quality_stops[last_here] += 1
            geo_count[geometric[view]] += 1
    return sorted(selected)


def route_plan(warehouse, planning, graph, args, by_node, reference=None):
    start = graph.node(planning.start_cell)
    route = graph.order(start, by_node) if reference is None else [start, *by_node, start]
    if reference is None:
        route, _ = timed_route(graph, route, by_node, args)
    paths = [warehouse.xy(planning.tile_centers(graph.path(a, b)[0]))
             for a, b in zip(route, route[1:])]
    paths[0] = np.vstack([args.start[:2], paths[0]])
    paths[-1] = np.vstack([paths[-1], args.start[:2]])
    distances = [float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()) for path in paths]

    def direction(delta):
        return math.atan2(delta[1], delta[0]) if delta.any() else args.start[2]

    waypoints, spin, nav_alignment = [], 0., 0.
    nav_alignment += angular_distance(args.start[2], direction(paths[0][1] - paths[0][0]))
    nav_alignment += angular_distance(direction(paths[-1][-1] - paths[-1][-2]), args.start[2])
    for i, (stop, incoming, outgoing) in enumerate(zip(route[1:-1], paths, paths[1:])):
        arrival = direction(incoming[-1] - incoming[-2])
        departure = direction(outgoing[1] - outgoing[0])
        headings = by_node[stop]
        if reference is None:
            headings = ordered_headings(headings, arrival, departure)
            xy = incoming[-1].tolist()
        else:
            xy = [reference[i]["x_m"], reference[i]["y_m"]]
        spin += sum(angular_distance(a, b) for a, b in zip(headings, headings[1:]))
        nav_alignment += angular_distance(arrival, headings[0]) + angular_distance(headings[-1], departure)
        waypoints.append([*xy, list(headings)])
    return distances, spin, nav_alignment, waypoints, paths


def coverage(planning, warehouse, geometric, reliable, visits):
    count = np.zeros(len(planning.weights), dtype=int)
    preferred = count.copy()
    for geo in geometric:
        count[geo] += 1
    for group in visits:
        preferred[np.unique(np.concatenate([reliable[i] for i in group]))] += 1
    weighted = planning.weights
    metrics = {
        name: round(100 * weighted[mask].sum() / weighted.sum(), 3)
        for name, mask in [
            ("coverage_pct", count > 0), ("two_stationary_views_pct", count > 1),
            ("preferred_view_pct", preferred > 0), ("two_preferred_stops_pct", preferred > 1),
        ]
    }
    x, y = planning.target_tiles.T
    weights = np.zeros_like(planning.reachable, dtype=int)
    weights[y, x] = weighted
    for key, mask in [("largest_unseen_regions", count == 0), ("largest_weak_regions", preferred == 0)]:
        tiles = np.zeros_like(planning.reachable)
        tiles[y, x] = mask
        metrics[key] = major_components(tiles, weights, warehouse, planning.block, limit=3)
    return metrics


def motion_visibility(warehouse, planning, args, paths, geometric, radius):
    """Audit potential forward visibility along the route, without scan credit."""
    sites = {}
    for path in paths:
        distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
        points = np.arange(.75, distance[-1] - .4, 1.2)
        if not points.size:
            continue
        at = lambda stations: np.column_stack([
            np.interp(stations, distance, axis) for axis in path.T])
        xy = at(points)
        direction = at(points + .35) - at(points - .35)
        directions = np.rint(np.arctan2(direction[:, 1], direction[:, 0]) / (math.tau / 8))
        cells = np.floor((xy - warehouse.origin) / (planning.block * warehouse.resolution))
        for cell, yaw in zip(cells.astype(int), directions.astype(int)):
            key = yaw % 8 * math.tau / 8
            sites.setdefault(key, set()).add(tuple(cell))

    covered = np.zeros(len(planning.weights), dtype=bool)
    for view in geometric:
        covered[view] = True
    sampled = covered.copy()
    for yaw, cells in sites.items():
        samples = view_samples(warehouse, planning, args, sorted(cells), [(yaw,)] * len(cells))
        for indices, _, ranges in samples:
            sampled[indices[ranges <= radius]] = True
    return round(100 * planning.weights[sampled & ~covered].sum() / planning.weights.sum(), 3)


def summarize(route, metrics, dwell):
    distances, spin, alignment, waypoints, _ = route
    headings = sum(len(yaws) for _, _, yaws in waypoints)
    navigate = SECONDS_PER_METRE * sum(distances) + NAV_GOAL_SECONDS * (len(waypoints) + 1)
    # Endpoint yaw and in-path controller behavior are already in the measured
    # effective navigation coefficients. Report endpoint yaw separately.
    rotate = SECONDS_PER_SPIN_RADIAN * spin + SPIN_GOAL_SECONDS * (headings - len(waypoints))
    observe = headings * dwell
    settle = headings * (SETTLE_SECONDS if dwell == DWELL_SECONDS else .31)
    return dict(metrics, waypoints=len(waypoints), headings=headings,
                route_m=round(sum(distances), 2), return_m=round(distances[-1], 2),
                spin_rad=round(spin, 2), endpoint_alignment_rad=round(alignment, 2),
                total_turn_rad=round(spin + alignment, 2), navigate_s=round(navigate, 2),
                spin_s=round(rotate, 2), dwell_s=round(observe, 2), settle_s=round(settle, 2),
                estimate_s=round(navigate + rotate + observe + settle + FINAL_DRAIN_SECONDS, 2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--header", type=Path, help="export the selected hardcoded route")
    parser.add_argument("--select", choices=[scenario[0] for scenario in SCENARIOS], default="targeted")
    args = parser.parse_args()
    args.radii = [max(scenario[1] for scenario in SCENARIOS)]
    args.start = [2.12, -21.30, 1.57]
    args.grid_spacing = .15
    args.candidate_spacing = 1.20
    args.clearance = .32
    args.hfov = 71.62
    args.camera_offset = -.060
    args.min_forward = .30
    args.travel_speed = 1 / SECONDS_PER_METRE
    args.turn_rate = 1 / SECONDS_PER_SPIN_RADIAN
    warehouse = WarehouseMap.read(args.map)
    planning = PlanningGrid.build(warehouse, args)
    headings = tuple(i * math.tau / 8 for i in range(8))
    cells = planning.candidates
    samples = list(view_samples(warehouse, planning, args, cells, [headings] * len(cells)))
    reference = json.loads((Path(__file__).resolve().parent.parent /
                            "docs/waypoint_plans/final/radius_5.8m.json").read_text())["waypoints"]
    reference_cells = np.floor((np.array([[v["x_m"], v["y_m"]] for v in reference])
                                - warehouse.origin) / (planning.block * warehouse.resolution)).astype(int)
    reference_headings = [tuple(v["headings_rad"]) for v in reference]
    # The reference uses the same six yaws at every stop before heading pruning.
    reference_samples = list(view_samples(warehouse, planning, args, reference_cells, reference_headings))
    graph = RouteGraph(planning.reachable, planning.block * warehouse.resolution,
                       [planning.start_cell, *cells, *reference_cells])
    nodes = [graph.node(cell) for cell in cells]
    distances = pair_distances(graph, [*nodes, graph.node(planning.start_cell)])
    # Routing needs parent trees only for stops actually selected. Avoid keeping
    # full candidate-distance dictionaries for the per-route Dijkstra calls.
    graph.locations = {graph.node(planning.start_cell), *map(graph.node, reference_cells)}
    ref_route = route_plan(warehouse, planning, graph, args,
                           dict(zip(map(graph.node, reference_cells), reference_headings)), reference)
    offsets = np.r_[0, np.cumsum([len(yaws) for yaws in reference_headings])]
    ref_groups = [range(begin, end) for begin, end in zip(offsets, offsets[1:])]
    ref_geo, ref_preferred = masks(reference_samples, 5.8)
    ref_metrics = coverage(planning, warehouse, ref_geo, ref_preferred, ref_groups)
    ref_metrics["additional_motion_visibility_pp"] = motion_visibility(
        warehouse, planning, args, ref_route[4], ref_geo, 5.8)
    report = {"reference": summarize(ref_route, ref_metrics, 2.)}
    report["reference"]["waypoint_sequence"] = ref_route[3]
    for name, radius, goal, quality, redundancy in SCENARIOS:
        geo, preferred = masks(samples, radius)
        step = len(headings)
        stop_views = [
            np.unique(np.concatenate(geo[i:i + step])) for i in range(0, len(geo), step)
        ]
        seed_inputs = [(indices, np.full(len(indices), radius)) for indices in stop_views]
        proposals = []
        modes = ("joint", "seeded", "targeted") if name == "targeted" else ("joint", "seeded")
        for mode in modes:
            seed = ()
            if mode != "joint":
                placement = StopTimeEstimate(
                    warehouse.xy(planning.tile_centers(cells)), args.start[:2], args.travel_speed,
                    5 * (DWELL_SECONDS + SETTLE_SECONDS) + NAV_GOAL_SECONDS,
                )
                seed, *_ = select_waypoints(
                    seed_inputs, planning.weights, radius, min(99.5, goal + 1.0), placement)
            selected = select(geo, preferred, planning.weights.astype(np.float32), step,
                              distances, len(cells), goal, quality, redundancy, seed,
                              allow_extra_stops=mode == "targeted")
            visits = {}
            for view in selected:
                visits.setdefault(nodes[view // step], []).append(view)
            graph.locations = {*visits, graph.node(planning.start_cell)}
            graph.cache.clear()
            by_node = {node: tuple(headings[view % step] for view in views)
                       for node, views in visits.items()}
            route = route_plan(warehouse, planning, graph, args, by_node)
            selected_geo = [geo[i] for i in selected]
            metrics = coverage(planning, warehouse, selected_geo, preferred, visits.values())
            plan = summarize(route, dict(metrics, radius_m=radius), DWELL_SECONDS)
            # Prioritize candidates satisfying both coverage targets.
            deficit = max(0, goal - plan["coverage_pct"]) + max(0, quality - plan["preferred_view_pct"])
            proposals.append((deficit, plan["estimate_s"], plan, route, selected_geo))
            print(name, mode, plan["estimate_s"],
                  plan["coverage_pct"], plan["preferred_view_pct"], flush=True)
        _, _, plan, route, selected_geo = min(proposals, key=lambda proposal: proposal[:2])
        plan["additional_motion_visibility_pp"] = motion_visibility(
            warehouse, planning, args, route[4], selected_geo, radius)
        report[name] = dict(plan, waypoint_sequence=route[3])
        print(name, plan, flush=True)
        if name == args.select and args.header:
            entries = []
            for x, y, yaws in route[3]:
                angles = ", ".join(f"{math.remainder(yaw, math.tau):.9f}" for yaw in yaws)
                entries.append(f"  {{{x:.6f}, {y:.6f}, {{{angles}}}}},")
            args.header.write_text(
                '#pragma once\n\n#include "search/waypoints.hpp"\n\nnamespace warehouse_search\n{\n\n'
                '// Generated by tools/plan_demo_search.py. Start and return use the live pose.\n'
                'inline const std::vector<Waypoint> kDemoWaypoints = {\n'
                + "\n".join(entries) + "\n};\n\n}  // namespace warehouse_search\n")
    args.output.write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()

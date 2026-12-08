#!/usr/bin/env python3
"""Plan offline camera surveys from a Nav2 trinary map.

Requires NumPy, Pillow and Matplotlib. Reads the map YAML and its grayscale
image, and writes JSON, C++ initializers and static figures. No ROS connection.
Run with --help for inputs, defaults and output paths.
"""

import argparse
import hashlib
import heapq
import itertools
import json
import math
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch
from PIL import Image, ImageDraw


@dataclass
class WarehouseMap:
    pixels: np.ndarray
    grid: np.ndarray
    resolution: float
    origin: np.ndarray
    image_sha256: str

    @classmethod
    def read(cls, yaml_path):
        # Nav2's warehouse YAML uses flat scalar keys and a three-value origin.
        fields = {}
        for line in yaml_path.read_text().splitlines():
            key, separator, value = line.split("#", 1)[0].partition(":")
            if separator:
                fields[key.strip()] = value.strip().strip("'\"")
        if fields.get("mode", "trinary") != "trinary":
            raise ValueError("The planner requires a trinary occupancy map")
        ox, oy, yaw = map(float, fields["origin"].strip("[]").split(","))
        if yaw != 0:
            raise ValueError("The planner requires a zero-yaw map origin")
        resolution = float(fields["resolution"])
        free, occupied = float(fields["free_thresh"]), float(fields["occupied_thresh"])
        if not (resolution > 0 and 0 <= free < occupied <= 1):
            raise ValueError("Invalid resolution or occupancy thresholds")
        image_path = yaml_path.parent / fields["image"]
        with Image.open(image_path) as image:
            pixels = np.asarray(image.convert("L"))[::-1].copy()
        occupancy = pixels / 255.0
        if not int(fields.get("negate", "0")):
            occupancy = 1 - occupancy
        grid = np.select([occupancy < free, occupancy > occupied], [0, 100], -1)
        return cls(pixels, grid.astype(np.int8), resolution, np.array([ox, oy]),
                   hashlib.sha256(image_path.read_bytes()).hexdigest())

    def xy(self, grid_xy):
        return self.origin + np.asarray(grid_xy) * self.resolution

    @property
    def extent(self):
        xmin, ymin = self.origin
        xmax, ymax = self.xy(self.grid.shape[::-1])
        return [xmin, xmax, ymin, ymax]


def connected(mask, cell):
    """Four-connected component containing (column, row)."""
    x, y = cell
    if not (0 <= y < mask.shape[0] and 0 <= x < mask.shape[1] and mask[y, x]):
        raise ValueError("The start falls outside the requested free-space mask")
    image = Image.fromarray(mask.astype(np.uint8)).copy()
    ImageDraw.floodfill(image, (int(x), int(y)), 2)
    return np.asarray(image) == 2


def clearance_mask(free, distance_cells):
    """Erode by a disk of native-cell offsets, treating beyond-map as blocked."""
    bound = math.ceil(distance_cells)
    h, w = free.shape
    padded = np.pad(free, bound)
    clear = free.copy()
    for dy in range(-bound, bound + 1):
        remaining = distance_cells**2 - dy**2
        if remaining < 0:
            continue
        for dx in range(-int(math.sqrt(remaining)), int(math.sqrt(remaining)) + 1):
            y, x = bound + dy, bound + dx
            clear &= padded[y:y + h, x:x + w]
    return clear


def tiles(mask, block):
    """Return (tile row, tile col, native pixel within tile), padded with False."""
    h, w = mask.shape
    padded = np.pad(mask, ((0, -h % block), (0, -w % block)))
    return padded.reshape(-1, block, padded.shape[1] // block, block).transpose(
        0, 2, 1, 3).reshape(padded.shape[0] // block, padded.shape[1] // block, -1)


@dataclass
class PlanningGrid:
    block: int
    floor: np.ndarray
    reachable: np.ndarray
    start_cell: tuple
    candidates: np.ndarray
    target_tiles: np.ndarray
    target_centers: np.ndarray
    weights: np.ndarray
    candidate_stride: int

    @classmethod
    def build(cls, warehouse, args):
        res = warehouse.resolution
        block = max(1, int(round(args.grid_spacing / res)))
        start_px = (np.array(args.start[:2]) - warehouse.origin) / res
        floor = connected(warehouse.grid == 0, np.floor(start_px).astype(int))
        # The two cell half-diagonals cover any point inside a traversed cell
        # and any point inside a blocked cell, respectively.
        safe = clearance_mask(floor, args.clearance / res + math.sqrt(2))
        start_cell = tuple((start_px // block).astype(int))
        reachable = connected(tiles(safe, block).all(axis=-1), start_cell)
        stride = max(1, int(round(args.candidate_spacing / (block * res))))
        candidate_mask = np.zeros_like(reachable)
        candidate_mask[stride // 2::stride, stride // 2::stride] = True
        candidate_mask &= reachable
        candidate_mask[start_cell[1], start_cell[0]] = True

        # One representative native free pixel per tile. Weight by the number
        # of native connected-floor pixels the representative stands for.
        floor_tiles = tiles(floor, block)
        weights = floor_tiles.sum(axis=-1)
        rows, cols = np.nonzero(weights)
        yy, xx = np.indices((block, block))
        center = (block - 1) / 2
        offsets = np.argsort(((xx - center)**2 + (yy - center)**2).ravel(), kind="stable")
        nearest = offsets[np.argmax(floor_tiles[rows, cols][:, offsets], axis=1)]
        target_centers = np.column_stack((cols * block + nearest % block + .5,
                                          rows * block + nearest // block + .5))
        return cls(block, floor, reachable, start_cell, np.argwhere(candidate_mask)[:, ::-1],
                   np.column_stack((cols, rows)), target_centers, weights[rows, cols], stride)

    def tile_centers(self, cells):
        return (np.asarray(cells) + .5) * self.block

    def expand(self, tile_values):
        h, w = self.floor.shape
        return tile_values.repeat(self.block, axis=0).repeat(self.block, axis=1)[:h, :w]


def clear_rays(free, origin, targets):
    """Vectorized 2-D grid traversal. An opaque cell or corner contact blocks LOS."""
    dx, dy = (targets - origin).T
    tx, ty = np.floor(targets).astype(np.int32).T
    x = np.full(len(targets), math.floor(origin[0]), dtype=np.int32)
    y = np.full(len(targets), math.floor(origin[1]), dtype=np.int32)
    sx, sy = np.sign(dx).astype(np.int32), np.sign(dy).astype(np.int32)
    with np.errstate(divide="ignore"):
        step_x, step_y = 1 / abs(dx), 1 / abs(dy)
    edge_x = np.where(sx > 0, x + 1 - origin[0], origin[0] - x)
    edge_y = np.where(sy > 0, y + 1 - origin[1], origin[1] - y)
    next_x, next_y = np.full(len(x), np.inf), np.full(len(y), np.inf)
    np.multiply(edge_x, step_x, out=next_x, where=sx != 0)
    np.multiply(edge_y, step_y, out=next_y, where=sy != 0)
    alive = np.full(len(tx), free[y[0], x[0]], dtype=bool) if len(tx) else np.zeros(0, bool)
    while True:
        active = np.flatnonzero(alive & ((x != tx) | (y != ty)))
        if not active.size:
            break
        ax = np.where(x[active] != tx[active], next_x[active], np.inf)
        ay = np.where(y[active] != ty[active], next_y[active], np.inf)
        cross_x = ax <= ay + 1e-12
        cross_y = ay <= ax + 1e-12
        corner = active[cross_x & cross_y]
        alive[corner] &= free[y[corner], x[corner] + sx[corner]]
        alive[corner] &= free[y[corner] + sy[corner], x[corner]]
        move_x, move_y = active[cross_x], active[cross_y]
        x[move_x] += sx[move_x]
        y[move_y] += sy[move_y]
        next_x[move_x] += step_x[move_x]
        next_y[move_y] += step_y[move_y]
        alive[active] &= free[y[active], x[active]]
    return alive


def candidate_visibility(warehouse, planning, args, headings, candidates=None, per_heading=False,
                         limit_radius=None):
    """For each candidate, store target indices and shortest visible camera range."""
    res = warehouse.resolution
    max_radius_px = (limit_radius if limit_radius is not None else max(args.radii)) / res
    offset_px = args.camera_offset / res
    slope = math.tan(math.radians(args.hfov) / 2)
    forward_min = args.min_forward / res
    free = warehouse.grid == 0
    targets = planning.target_centers
    result = []
    cells = planning.candidates if candidates is None else planning.candidates[candidates]
    for i, candidate in enumerate(planning.tile_centers(cells)):
        # Restrict the first pass to the largest tested radius plus mount offset.
        delta = targets - candidate
        nearby = np.flatnonzero(np.sum(delta**2, axis=1) <= (max_radius_px + abs(offset_px))**2)
        nearest = np.full(len(nearby), np.inf)
        views = []
        for yaw in headings:
            forward = np.array([math.cos(yaw), math.sin(yaw)])
            origin = candidate + offset_px * forward
            rays = targets[nearby] - origin
            z = rays[:, 0] * forward[0] + rays[:, 1] * forward[1]
            lateral = rays[:, 0] * forward[1] - rays[:, 1] * forward[0]
            ranges = np.hypot(rays[:, 0], rays[:, 1])
            eligible = np.flatnonzero((z >= forward_min) & (abs(lateral) <= z * slope)
                                      & (ranges <= max_radius_px)
                                      & (per_heading | (ranges < nearest)))
            visible = clear_rays(free, origin, targets[nearby[eligible]])
            hits = eligible[visible]
            nearest[hits] = np.minimum(nearest[hits], ranges[hits])
            if per_heading:
                views.append((nearby[hits], z[hits] * res))
        seen = np.isfinite(nearest)
        result.append(views if per_heading else (nearby[seen], nearest[seen] * res))
        if (i + 1) % 100 == 0:
            print(f"Visibility {i + 1}/{len(planning.candidates)} candidates", flush=True)
    return result


def select_waypoints(visibility, weights, radius, threshold, travel_cost=None):
    views = [targets[distances <= radius + 1e-10] for targets, distances in visibility]
    possible = np.zeros(len(weights), dtype=bool)
    for view in views:
        possible[view] = True
    remaining = weights.copy()
    goal = weights.sum() * threshold / 100
    selected = []
    covered_weight = 0
    while covered_weight < goal:
        gains = [remaining[view].sum() for view in views]
        winner = int(np.argmax(gains if travel_cost is None else gains / travel_cost.costs()))
        if not gains[winner]:
            break
        selected.append(winner)
        if travel_cost is not None:
            travel_cost.insert(winner)
        covered_weight += gains[winner]
        remaining[views[winner]] = 0
    # Prune redundant stops while preserving the achieved coverage goal.
    multiplicity = np.zeros(len(weights), dtype=np.int32)
    for index in selected:
        multiplicity[views[index]] += 1
    required = min(goal, covered_weight)
    for index in selected[::-1]:
        view = views[index]
        loss = weights[view[multiplicity[view] == 1]].sum()
        if covered_weight - loss >= required:
            selected.remove(index)
            covered_weight -= loss
            multiplicity[view] -= 1
    return selected, views, multiplicity > 0, possible


class StopTimeEstimate:
    """Cheap insertion cost for placement. Routing later uses clearance-safe paths."""

    def __init__(self, coordinates, start, speed, service_seconds):
        self.coordinates = coordinates
        self.route = [np.asarray(start), np.asarray(start)]
        self.speed = speed
        self.service_seconds = service_seconds

    def increments(self):
        edges = [(np.linalg.norm(self.coordinates - a, axis=1) +
                  np.linalg.norm(self.coordinates - b, axis=1) - np.linalg.norm(a - b))
                 for a, b in zip(self.route, self.route[1:])]
        return np.maximum(0., np.array(edges))

    def costs(self):
        return self.service_seconds + self.increments().min(axis=0) / self.speed

    def insert(self, index):
        edge = int(np.argmin(self.increments()[:, index]))
        self.route.insert(edge + 1, self.coordinates[index])


def prune_headings(views, weights, goal, standoff):
    """Remove dispensable views, favoring retention of well-framed floor samples."""
    active = {(stop, yaw): view for stop, headings in enumerate(views)
              for yaw, view in enumerate(headings)}
    counts = np.zeros(len(weights), dtype=np.int32)
    framed_counts = counts.copy()
    stop_counts = [len(headings) for headings in views]
    for indices, depth in active.values():
        counts[indices] += 1
        framed_counts[indices[depth >= standoff]] += 1
    all_heading_framed_pct = 100 * weights[framed_counts > 0].sum() / weights.sum()
    covered = weights[counts > 0].sum()
    required = min(covered, goal / 100 * weights.sum())
    while True:
        removable = []
        for key, (indices, depth) in active.items():
            if stop_counts[key[0]] == 1:
                continue
            loss = weights[indices[counts[indices] == 1]].sum()
            if covered - loss >= required:
                framed = indices[depth >= standoff]
                framed_loss = weights[framed[framed_counts[framed] == 1]].sum()
                removable.append((loss, framed_loss, key))
        if not removable:
            break
        loss, _, key = min(removable)
        indices, depth = active.pop(key)
        counts[indices] -= 1
        framed_counts[indices[depth >= standoff]] -= 1
        covered -= loss
        stop_counts[key[0]] -= 1
    return active, counts > 0, framed_counts > 0, all_heading_framed_pct


def ordered_headings(yaws, arrival, departure):
    """Minimize absolute yaw changes, including alignment on both route legs."""
    def cost(sequence):
        turns = (arrival, *sequence, departure)
        return sum(abs(math.remainder(b - a, math.tau)) for a, b in zip(turns, turns[1:]))

    return min(itertools.permutations(yaws), key=cost)


def angular_distance(a, b):
    return abs(math.remainder(b - a, math.tau))


def timed_route(graph, route, stop_headings, args):
    """Improve a safe distance tour using arrival, departure and scan rotations."""
    from functools import lru_cache

    @lru_cache(None)
    def leg(a, b):
        path, length = graph.path(a, b)
        if len(path) == 1:
            return length, args.start[2], args.start[2]
        departure = math.atan2(*(path[1] - path[0])[::-1])
        arrival = math.atan2(*(path[-1] - path[-2])[::-1])
        return length, departure, arrival

    @lru_cache(None)
    def scan(node, entry, exit_):
        yaws = ordered_headings(stop_headings[node], entry, exit_)
        sequence = (entry, *yaws, exit_)
        return sum(angular_distance(a, b) for a, b in zip(sequence, sequence[1:])) / args.turn_rate

    def cost(ordered):
        legs = [leg(a, b) for a, b in zip(ordered, ordered[1:])]
        return (sum(edge[0] for edge in legs) / args.travel_speed +
                sum(scan(stop, incoming[2], outgoing[1]) for stop, incoming, outgoing
                    in zip(ordered[1:-1], legs, legs[1:])) +
                (angular_distance(args.start[2], legs[0][1]) +
                 angular_distance(legs[-1][2], args.start[2])) / args.turn_rate)

    current = cost(route)
    for _ in range(8):
        best = route
        for i in range(1, len(route) - 2):
            for j in range(i + 1, len(route) - 1):
                proposal = route[:i] + route[i:j + 1][::-1] + route[j + 1:]
                seconds = cost(proposal)
                if seconds < current - 1e-6:
                    current, best = seconds, proposal
        if best is route:
            break
        route = best
    return route, current


class RouteGraph:
    """8-neighbor distance over fully clearance-safe tiles."""

    def __init__(self, reachable, step_m, locations):
        h, self.width = reachable.shape
        self.adj = [[] for _ in range(h * self.width)]
        for x, y in np.argwhere(reachable)[:, ::-1].tolist():
            node = self.node((x, y))
            for dx, dy in ((1, 0), (0, 1), (-1, 0), (0, -1),
                           (1, 1), (-1, 1), (-1, -1), (1, -1)):
                nx, ny = x + dx, y + dy
                if (0 <= nx < self.width and 0 <= ny < h and reachable[ny, nx]
                        and reachable[y, nx] and reachable[ny, x]):
                    self.adj[node].append((self.node((nx, ny)), step_m * math.hypot(dx, dy)))
        self.locations = set(map(self.node, locations))
        self.cache = {}

    def node(self, cell):
        x, y = cell
        return int(y) * self.width + int(x)

    def search(self, origin):
        if origin in self.cache:
            return self.cache[origin]
        remaining = self.locations.copy()
        costs = [math.inf] * len(self.adj)
        parent = np.full(len(costs), -1, dtype=np.int32)
        costs[origin] = 0.0
        queue = [(0.0, origin)]
        while queue and remaining:
            cost, node = heapq.heappop(queue)
            if cost > costs[node]:
                continue
            remaining.discard(node)
            for neighbor, edge in self.adj[node]:
                next_cost = cost + edge
                if next_cost < costs[neighbor]:
                    costs[neighbor] = next_cost
                    parent[neighbor] = node
                    heapq.heappush(queue, (next_cost, neighbor))
        if remaining:
            raise RuntimeError("Route graph has disconnected endpoints")
        result = ({node: costs[node] for node in self.locations}, parent)
        self.cache[origin] = result
        return result

    def order(self, start, stops):
        distance = {node: self.search(node)[0] for node in dict.fromkeys([start, *stops])}
        remaining = set(stops)
        route = [start]
        while remaining:
            closest = min(remaining, key=lambda node: (distance[route[-1]][node], node))
            route.append(closest)
            remaining.remove(closest)
        route.append(start)
        while True:
            best_gain = 1e-9
            best_swap = None
            for i in range(1, len(route) - 2):
                a, b = route[i - 1:i + 1]
                for j in range(i + 1, len(route) - 1):
                    c, d = route[j:j + 2]
                    gain = distance[a][b] + distance[c][d] - distance[a][c] - distance[b][d]
                    if gain > best_gain:
                        best_gain = gain
                        best_swap = (i, j)
            if best_swap is None:
                return route
            i, j = best_swap
            route[i:j + 1] = reversed(route[i:j + 1])

    def path(self, origin, end):
        costs, parent = self.search(origin)
        path = [end]
        while path[-1] != origin:
            path.append(int(parent[path[-1]]))
        return np.array([(n % self.width, n // self.width) for n in path[::-1]]), costs[end]


def major_components(mask, tile_weights, warehouse, block, limit=5):
    """Summarize the largest four-connected missed regions by tile area."""
    pending = set(map(tuple, np.argwhere(mask).tolist()))
    regions = []
    while pending:
        seed = pending.pop()
        queue = deque([seed])
        rows, cols = [], []
        while queue:
            y, x = queue.popleft()
            rows.append(y)
            cols.append(x)
            for point in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
                if point in pending:
                    pending.remove(point)
                    queue.append(point)
        lo = warehouse.xy((min(cols) * block, min(rows) * block))
        hi = warehouse.xy(np.minimum(((max(cols) + 1) * block, (max(rows) + 1) * block),
                                     warehouse.grid.shape[::-1]))
        regions.append({"area_m2": round(tile_weights[rows, cols].sum()
                                         * warehouse.resolution**2, 6),
                        "bounds_map_m": [*lo.round(6), *hi.round(6)]})
    return sorted(regions, key=lambda item: (-item["area_m2"], item["bounds_map_m"]))[:limit]


def make_plan(warehouse, planning, graph, radius, selection, args, headings, heading_views=None):
    selected, views, covered, possible = selection
    if heading_views is not None:
        full_scan_coverage = 100 * planning.weights[covered].sum() / planning.weights.sum()
        active, covered, framed, full_scan_framed = prune_headings(
            heading_views, planning.weights, args.goal, args.framing_depth)
        selected_rows = {index: row for row, index in enumerate(selected)}
        views = views.copy()
        for row, candidate in enumerate(selected):
            views[candidate] = np.unique(np.concatenate(
                [indices for (stop, _), (indices, _) in active.items() if stop == row]))
    start = graph.node(planning.start_cell)
    lookup = {graph.node(planning.candidates[i]): i for i in selected}
    route = graph.order(start, list(lookup))
    modeled_motion = None
    if heading_views is not None and args.time_objective:
        by_stop = {node: tuple(headings[j] for row, j in active if row == selected_rows[index])
                   for node, index in lookup.items()}
        route, modeled_motion = timed_route(graph, route, by_stop, args)
    visits, paths = [], []
    length = 0.0
    total_start = np.asarray(args.start[:2])
    for i, (origin, end) in enumerate(zip(route, route[1:])):
        path, distance = graph.path(origin, end)
        points = warehouse.xy(planning.tile_centers(path))
        if i == 0:
            distance += float(np.linalg.norm(total_start - points[0]))
            points = np.vstack((total_start, points))
        if i == len(route) - 2:
            distance += float(np.linalg.norm(total_start - points[-1]))
            points = np.vstack((points, total_start))
        length += distance
        paths.append(points)
        if i < len(route) - 2:
            candidate = lookup[end]
            # Start each scan at the planned heading nearest the arriving leg.
            dx, dy = points[-1] - points[-2] if len(points) > 1 else (0, 0)
            arrival = math.atan2(dy, dx) if dx or dy else args.start[2]
            yaw = min(headings, key=lambda a: abs(math.remainder(a - arrival, math.tau)))
            x, y = points[-1]
            visits.append({"waypoint_index": i + 1, "visit_order": i + 1,
                           "x_m": round(x, 6), "y_m": round(y, 6),
                           "yaw_rad": round(math.remainder(yaw, math.tau), 9),
                           "incoming_distance_m": round(distance, 6),
                           "visible_area_m2": round(planning.weights[views[candidate]].sum()
                                                    * warehouse.resolution**2, 6)})
            if heading_views is not None:
                outgoing, _ = graph.path(end, route[i + 2])
                delta = np.subtract(outgoing[1], outgoing[0]) if len(outgoing) > 1 else (0, 0)
                departure = math.atan2(delta[1], delta[0]) if any(delta) else args.start[2]
                yaws = [headings[j] for row, j in active if row == selected_rows[candidate]]
                ordered = [round(math.remainder(yaw, math.tau), 9)
                           for yaw in ordered_headings(yaws, arrival, departure)]
                visits[-1].update(yaw_rad=ordered[0], headings_rad=ordered)

    area_unit = warehouse.resolution**2
    weight = planning.weights
    tile_x, tile_y = planning.target_tiles.T
    tile_weight = np.zeros_like(planning.reachable, dtype=np.int32)
    tile_weight[tile_y, tile_x] = weight
    missed_tiles = np.zeros_like(planning.reachable)
    possible_tiles = np.zeros_like(planning.reachable)
    missed_tiles[tile_y, tile_x] = ~covered
    possible_tiles[tile_y, tile_x] = possible
    plan = {
        "frame": "map",
        "assumed_detection_radius_m": radius,
        "map_image_sha256": warehouse.image_sha256,
        "start_and_return": {"x_m": args.start[0], "y_m": args.start[1], "yaw_rad": args.start[2]},
        "parameters": {
            "goal_pct": args.goal, "obstacle_clearance_m": args.clearance,
            "grid_spacing_m": planning.block * warehouse.resolution,
            "candidate_spacing_m": planning.candidate_stride * planning.block * warehouse.resolution,
            "candidate_count": len(planning.candidates), "horizontal_fov_deg": args.hfov,
            "camera_forward_offset_m": args.camera_offset, "min_camera_forward_m": args.min_forward,
            "views_per_stop": len(headings), "yaw_step_rad": round(math.tau / len(headings), 9),
        },
        "metrics": {
            "waypoints": len(visits), "floor_area_m2": round(weight.sum() * area_unit, 6),
            "covered_area_m2": round(weight[covered].sum() * area_unit, 6),
            "coverage_pct": round(100 * weight[covered].sum() / weight.sum(), 6),
            "candidate_ceiling_pct": round(100 * weight[possible].sum() / weight.sum(), 6),
            "uncovered_area_m2": round(weight[~covered].sum() * area_unit, 6),
            "unseen_by_any_candidate_area_m2": round(weight[~possible].sum() * area_unit, 6),
            "visible_but_unselected_area_m2": round(weight[possible & ~covered].sum() * area_unit, 6),
            "base_unreachable_floor_area_m2": round(weight[~planning.reachable[tile_y, tile_x]].sum()
                                                    * area_unit, 6),
            "uncovered_on_base_unreachable_floor_area_m2": round(
                weight[~covered & ~planning.reachable[tile_y, tile_x]].sum() * area_unit, 6),
            "round_trip_distance_m": round(length, 6),
            "return_leg_distance_m": round(float(np.linalg.norm(np.diff(paths[-1], axis=0), axis=1).sum()), 6),
        },
        "largest_uncovered_components": major_components(
            missed_tiles, tile_weight, warehouse, planning.block),
        "largest_unseen_by_any_candidate_components": major_components(
            missed_tiles & ~possible_tiles, tile_weight, warehouse, planning.block),
        "waypoints": visits,
        "route_legs_xy_m": [points.round(6).tolist() for points in paths],
    }
    if heading_views is not None:
        parameters, metrics = plan["parameters"], plan["metrics"]
        parameters["candidate_headings_per_stop"] = parameters.pop("views_per_stop")
        parameters.update(heading_pruning=True, framing_depth_m=args.framing_depth,
                          dwell_seconds=2.0, settling_seconds=0.3)
        metrics.update(
            observation_headings=sum(len(visit["headings_rad"]) for visit in visits),
            six_heading_coverage_pct=round(full_scan_coverage, 6),
            six_heading_framing_pct=round(full_scan_framed, 6),
            framing_pct=round(100 * weight[framed].sum() / weight.sum(), 6),
            spin_angle_rad=round(sum(
                abs(math.remainder(b - a, math.tau))
                for visit in visits for a, b in zip(visit["headings_rad"], visit["headings_rad"][1:])
            ), 6))
        if modeled_motion is not None:
            headings_count = metrics["observation_headings"]
            parameters.update(travel_speed_m_s=args.travel_speed, turn_rate_rad_s=args.turn_rate,
                              observation_budget_s=args.observation_budget,
                              action_budget_s=args.action_budget,
                              dwell_seconds=args.observation_budget, settling_seconds=0.)
            metrics["modeled_execution_s"] = round(
                modeled_motion + headings_count * args.observation_budget +
                (len(visits) + 1 + max(0, headings_count - len(visits))) * args.action_budget, 2)
    return plan, route, paths, views, covered


COLORS = ["#74c9ad", "#edaa53", "#bc4372", "#8b82be"]


def make_axes(ax, warehouse):
    ax.imshow(warehouse.pixels, origin="lower", extent=warehouse.extent,
              cmap="gray", vmin=0, vmax=255, interpolation="nearest")
    ax.set(xlabel="map x (m)", ylabel="map y (m)", aspect="equal")


def overlay(ax, warehouse, planning, tile_classes):
    values = planning.expand(tile_classes)
    ax.imshow(np.ma.masked_where((values == 0) | ~planning.floor, values), origin="lower",
              extent=warehouse.extent, cmap=ListedColormap(COLORS), vmin=.5, vmax=4.5,
              interpolation="nearest", alpha=.85)


def mark_start(ax, args):
    ax.scatter(*args.start[:2], marker="*", s=85, facecolor="#f9e851",
               edgecolor="#202333", linewidth=.8, zorder=5)


def route_figure(ax, warehouse, planning, plan, paths, covered, possible, args, label):
    make_axes(ax, warehouse)
    tile_classes = np.zeros_like(planning.reachable, dtype=np.uint8)
    x, y = planning.target_tiles.T
    tile_classes[y, x] = np.where(covered, 1, np.where(possible, 2, 3))
    overlay(ax, warehouse, planning, tile_classes)
    for points in paths:
        ax.plot(*points.T, color="#18356d", lw=.75, alpha=.82)
        if label and len(points) > 8:
            p = len(points) // 2
            ax.annotate("", points[p + 1], points[p - 1],
                        arrowprops={"arrowstyle": "->", "color": "#18356d", "lw": .7})
    for visit in plan["waypoints"]:
        x, y = visit["x_m"], visit["y_m"]
        ax.plot(x, y, "o", color="#18356d", markersize=2.4)
        if label:
            ax.annotate(visit["visit_order"], (x, y), xytext=(3, 3), textcoords="offset points",
                        fontsize=6, color="#172d53", weight="semibold")
    mark_start(ax, args)
    m = plan["metrics"]
    headings = f" / {m['observation_headings']} views" if 'observation_headings' in m else ''
    ax.set_title(f"{plan['assumed_detection_radius_m']:g} m | {m['waypoints']} stops{headings} | "
                 f"{m['coverage_pct']:.2f}% | {m['round_trip_distance_m']:.1f} m", fontsize=10)


def save_figures(warehouse, planning, args, analyses, location_to_index):
    handles = [Patch(facecolor=color, label=label) for color, label in zip(
        COLORS, ("Modeled visibility", "Visible from an unused view", "Unseen by every candidate",
                 "Floor outside base-center component"))]
    fig, axes = plt.subplots(1, 2, figsize=(10, 8), layout="constrained")
    for ax in axes:
        make_axes(ax, warehouse)
        mark_start(ax, args)
    axes[0].set_title("Original warehouse occupancy image")
    axes[0].legend(handles=[Patch(facecolor="white", edgecolor="#555", label="Free"),
                            Patch(facecolor="#cdcdcd", label="Unknown"),
                            Patch(facecolor="black", label="Occupied")],
                   loc="upper center", ncol=3, bbox_to_anchor=(.5, -.065), fontsize=8)
    axes[1].set_title("Clearance-safe base-center component")
    overlay(axes[1], warehouse, planning, np.where(planning.reachable, 1, 4))
    axes[1].legend(handles=[Patch(facecolor=COLORS[0], label="Reachable base center"), handles[3]],
                   loc="upper center", bbox_to_anchor=(.5, -.065), fontsize=8)
    fig.supxlabel("Yellow star marks the shared start and return")
    fig.savefig(args.figures_dir / "warehouse_map.png", dpi=180)
    plt.close(fig)

    count = len(analyses)
    cols = min(3, count)
    rows = math.ceil(count / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(4 * cols, 5.6 * rows + .7), squeeze=False)
    for ax, (plan, _, paths, _, covered, possible) in zip(axes.flat, analyses):
        route_figure(ax, warehouse, planning, plan, paths, covered, possible, args, False)
    for ax in list(axes.flat)[count:]:
        ax.set_axis_off()
    fig.suptitle("Warehouse survey sensitivity · assumed range and geometric visibility", y=.98)
    fig.legend(handles=handles[:3], loc="lower center", ncol=min(3, count), fontsize=8)
    fig.tight_layout(rect=(0, .065, 1, .96))
    fig.savefig(args.figures_dir / "radius_comparison.png", dpi=170)
    plt.close(fig)

    for plan, route, paths, views, covered, possible in analyses:
        radius = plan["assumed_detection_radius_m"]
        stem = output_stem(radius)
        fig, ax = plt.subplots(figsize=(9, 12))
        fig.subplots_adjust(top=.965, bottom=.13, left=.09, right=.94)
        route_figure(ax, warehouse, planning, plan, paths, covered, possible, args, True)
        fig.legend(handles=handles[:3], loc="lower center", bbox_to_anchor=(.5, .050),
                   ncol=3, fontsize=8)
        fig.supxlabel("Numbered visit order · navy path and arrows · yellow start/return star",
                      y=.027, fontsize=9)
        fig.savefig(args.figures_dir / f"{stem}_route.png", dpi=180)
        plt.close(fig)

        if args.routes_only:
            continue
        with PdfPages(args.figures_dir / f"{stem}_views.pdf") as pdf:
            stops = list(zip(plan["waypoints"], route[1:-1]))
            if not stops:
                fig = plt.figure(figsize=(10, 6))
                fig.text(.5, .5, "No candidate views reach the modeled floor.", ha="center")
                pdf.savefig(fig)
                plt.close(fig)
            for offset in range(0, len(stops), 12):
                fig, axes = plt.subplots(3, 4, figsize=(13, 10), layout="constrained")
                for ax, (visit, node) in zip(axes.flat, stops[offset:offset + 12]):
                    x, y = visit["x_m"], visit["y_m"]
                    make_axes(ax, warehouse)
                    visible = planning.target_tiles[views[location_to_index[node]]]
                    visible_tiles = np.zeros_like(planning.reachable, dtype=np.uint8)
                    visible_tiles[visible[:, 1], visible[:, 0]] = 1
                    overlay(ax, warehouse, planning, visible_tiles)
                    ax.scatter(x, y, color="#18356d", s=13, zorder=5)
                    for yaw in visit.get("headings_rad", []):
                        ax.arrow(x, y, 1.1 * math.cos(yaw), 1.1 * math.sin(yaw),
                                 width=.025, head_width=.23, color="#18356d", zorder=6)
                    pad = radius + .4 + abs(args.camera_offset)
                    ax.set(xlim=(x - pad, x + pad), ylim=(y - pad, y + pad),
                           title=f"Stop {visit['visit_order']} · {visit['visible_area_m2']:.1f} m²")
                    ax.tick_params(labelsize=7)
                    ax.xaxis.label.set_size(8)
                    ax.yaxis.label.set_size(8)
                for ax in list(axes.flat)[len(stops[offset:offset + 12]):]:
                    ax.set_axis_off()
                fig.suptitle(f"{radius:g} m assumed range · sampled geometric visibility per stop")
                fig.supxlabel("Green denotes modeled visibility at that stop. Arrows mark retained headings.")
                pdf.savefig(fig, dpi=110)
                plt.close(fig)


def output_stem(radius):
    return f"radius_{radius:g}m"


def write_plan(plan, path, experimental=False):
    stem = output_stem(plan["assumed_detection_radius_m"])
    (path / f"{stem}.json").write_text(json.dumps(plan, indent=2) + "\n")
    if plan["parameters"].get("heading_pruning"):
        cpp = [
            "#pragma once",
            "",
            "#include <vector>",
            "",
            "namespace warehouse_search",
            "{",
            "",
            "struct Waypoint",
            "{",
            "  double x;",
            "  double y;",
            "  std::vector<double> headings;",
            "};",
            "",
            "// Generated by tools/plan_search.py with --prune-headings.",
            "// The localized start/return pose is captured at runtime.",
            "inline const std::vector<Waypoint> kWaypoints = {",
        ]
        if experimental:
            cpp = [line for line in cpp[:cpp.index("struct Waypoint")] if line != "#include <vector>"]
            cpp.insert(2, '#include "search/waypoints.hpp"')
            cpp.append("inline const std::vector<Waypoint> kRuntimeWaypoints = {")
        for visit in plan["waypoints"]:
            yaws = ", ".join(f"{yaw:.9f}" for yaw in visit["headings_rad"])
            cpp.append(f"  {{{visit['x_m']:.6f}, {visit['y_m']:.6f}, {{{yaws}}}}},")
        return "\n".join([*cpp, "};", "", "}  // namespace warehouse_search", ""])
    cpp = [
        "// Provisional observation waypoints in map coordinates (metres and radians).",
        "// The live localized start is saved separately and used for the final return.",
        "#include <array>",
        "#include <vector>",
        "",
        "const std::vector<std::array<double, 3>> waypoints = {",
    ]
    for visit in plan["waypoints"]:
        cpp.append(f"    {{{visit['x_m']:.6f}, {visit['y_m']:.6f}, {visit['yaw_rad']:.9f}}},"
                   f"  // {visit['visit_order']}")
    (path / f"{stem}_waypoints.txt").write_text("\n".join([*cpp, "};", ""]))
    return None


def parse_args():
    repo = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, required=True, help="Nav2 map YAML")
    parser.add_argument("--radii", type=float, nargs="+", default=[2, 3, 4, 5, 6, 8],
                        help="assumed detector ranges in metres")
    parser.add_argument("--start", type=float, nargs=3, default=[2.12, -21.30, 1.57],
                        metavar=("X", "Y", "YAW"), help="localized starting pose (metres, radians)")
    parser.add_argument("--hfov", type=float, default=71.62, help="horizontal field of view (deg)")
    parser.add_argument("--overlap", type=float, default=.15, help="minimum angular overlap fraction")
    parser.add_argument("--camera-offset", type=float, default=-.060,
                        help="signed forward camera offset from base_link (m)")
    parser.add_argument("--min-forward", type=float, default=.30, help="camera near clip (m)")
    parser.add_argument("--clearance", type=float, default=.32,
                        help="obstacle edge to base center clearance (m)")
    parser.add_argument("--candidate-spacing", type=float, default=1.05, help="candidate lattice spacing (m)")
    parser.add_argument("--grid-spacing", type=float, default=.15, help="routing/coverage tile size (m)")
    parser.add_argument("--goal", type=float, default=99.5, help="target coverage percentage")
    parser.add_argument("--plans-dir", type=Path, default=repo / "docs/waypoint_plans")
    parser.add_argument("--figures-dir", type=Path, default=repo / "docs/figures/search_planning")
    parser.add_argument("--no-figures", action="store_true", help="generate plan data only")
    parser.add_argument("--routes-only", action="store_true", help="skip individual view atlases")
    parser.add_argument("--prune-headings", action="store_true", help="remove redundant headings")
    parser.add_argument("--time-objective", action="store_true", help="use time-aware placement and ordering")
    parser.add_argument("--travel-speed", type=float, default=.39)
    parser.add_argument("--turn-rate", type=float, default=.85)
    parser.add_argument("--observation-budget", type=float, default=1.45,
                        help="modeled settle plus dwell per heading, in seconds")
    parser.add_argument("--action-budget", type=float, default=.25)
    parser.add_argument("--framing-depth", type=float, default=2.7,
                        help="forward depth for the preferred vertical-framing metric (m)")
    parser.add_argument("--cpp-header", type=Path, help="write the final C++ waypoint header")
    args = parser.parse_args()
    settings = [*args.radii, *args.start, args.hfov, args.overlap, args.camera_offset, args.min_forward,
                args.clearance, args.candidate_spacing, args.grid_spacing, args.goal]
    if not all(map(math.isfinite, settings)):
        parser.error("numeric settings must be finite")
    if (min(args.radii) <= 0 or not 0 < args.hfov < 180 or not 0 <= args.overlap < 1
            or not 0 < args.goal <= 100 or args.min_forward < 0
            or args.clearance <= abs(args.camera_offset)
            or min(args.candidate_spacing, args.grid_spacing) <= 0):
        parser.error("invalid range, FOV, overlap, coverage, camera offset or spacing")
    args.radii = sorted(set(args.radii))
    if args.cpp_header and (not args.prune_headings or len(args.radii) != 1):
        parser.error("--cpp-header requires --prune-headings and a single radius")
    estimates = [args.travel_speed, args.turn_rate, args.observation_budget, args.action_budget]
    if not all(math.isfinite(value) and value > 0 for value in estimates):
        parser.error("time estimates must be positive and finite")
    if args.time_objective and not args.prune_headings:
        parser.error("--time-objective requires --prune-headings")
    if not math.isfinite(args.framing_depth) or args.framing_depth <= 0:
        parser.error("--framing-depth must be positive and finite")
    return args


def main():
    args = parse_args()
    warehouse = WarehouseMap.read(args.map)
    planning = PlanningGrid.build(warehouse, args)
    views_per_stop = math.ceil(360 / (args.hfov * (1 - args.overlap)))
    headings = np.arange(views_per_stop) * math.tau / views_per_stop
    print(f"Map {warehouse.grid.shape[::-1]}, flipped raster hash "
          f"{hashlib.sha256(warehouse.grid.tobytes()).hexdigest()}", flush=True)
    print(f"{len(planning.candidates)} candidates, {len(planning.weights)} floor samples, "
          f"{planning.reachable.sum()} route tiles, {len(headings)} scan headings", flush=True)
    visibility = candidate_visibility(warehouse, planning, args, headings)
    def time_estimate():
        if not args.time_objective:
            return None
        return StopTimeEstimate(warehouse.xy(planning.tile_centers(planning.candidates)),
                                args.start[:2], args.travel_speed,
                                len(headings) * args.observation_budget + args.action_budget)

    selections = [select_waypoints(visibility, planning.weights, radius, args.goal, time_estimate())
                  for radius in args.radii]
    all_stops = sorted({index for selected, *_ in selections for index in selected})
    graph = RouteGraph(planning.reachable, planning.block * warehouse.resolution,
                       [planning.start_cell, *planning.candidates[all_stops]])
    location_to_index = {graph.node(planning.candidates[i]): i for i in all_stops}
    args.plans_dir.mkdir(parents=True, exist_ok=True)
    analyses = []
    summary = []
    for radius, selection in zip(args.radii, selections):
        heading_views = None
        if args.prune_headings:
            heading_views = candidate_visibility(
                warehouse, planning, args, headings, selection[0], per_heading=True, limit_radius=radius)
        plan, route, paths, views, covered = make_plan(
            warehouse, planning, graph, radius, selection, args, headings, heading_views)
        cpp = write_plan(plan, args.plans_dir, experimental=args.time_objective)
        if cpp:
            (args.plans_dir / f"{output_stem(radius)}_waypoints.txt").write_text(cpp)
            if args.cpp_header:
                args.cpp_header.write_text(cpp)
        possible = selection[3]
        analyses.append((plan, route, paths, views, covered, possible))
        summary.append({"radius_m": radius, **plan["metrics"]})
        print(json.dumps(summary[-1]), flush=True)
    (args.plans_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    if not args.no_figures:
        args.figures_dir.mkdir(parents=True, exist_ok=True)
        save_figures(warehouse, planning, args, analyses, location_to_index)


if __name__ == "__main__":
    main()

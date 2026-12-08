#!/usr/bin/env python3
"""Create reproducible, map-valid Gazebo warehouse test populations.

This is an offline test utility: generated truth is written to disk and is
never published to ROS or passed to the search node.  Run inside the MRTP
Jazzy container, with the warehouse simulation already running.
"""

import argparse
import fcntl
import json
import math
import os
import random
import re
import shlex
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path


WORLD = "warehouse"
PREFIX = "cse180_test_person_"
REQUEST_ATTEMPTS = 3
POLL_ATTEMPTS = 4
RETRY_DELAY = .2
ORIGINALS = (
    {"name": "Person 1 - Standing", "model": "MaleVisitorOnPhone",
     "xy_m": [1.0, -1.0], "z_m": 0.0, "yaw_rad": 1.57},
    {"name": "Person 2 - Walking", "model": "casual_female",
     "xy_m": [-12.0, 15.0], "z_m": 0.0, "yaw_rad": 0.0},
)
MODEL_ALIASES = {
    "MaleVisitorOnPhone": ("malevisitoronphone",),
    "casual_female": ("casual female", "casual_female"),
}


class CommandError(RuntimeError):
    pass


def diagnostics(result):
    return (f"exit={result.returncode}, stdout={result.stdout.strip()!r}, "
            f"stderr={result.stderr.strip()!r}")


def run(command, timeout=15, check=True):
    command_text = " ".join(map(shlex.quote, command))
    try:
        result = subprocess.run(command, text=True, capture_output=True, timeout=timeout)
    except subprocess.TimeoutExpired as error:
        raise CommandError(f"{command_text} timed out after {timeout}s; "
                           f"stdout={error.stdout!r}, stderr={error.stderr!r}") from error
    except OSError as error:
        raise CommandError(f"Could not run {command_text}: {error}") from error
    if check and result.returncode:
        raise CommandError(f"{command_text} failed: {diagnostics(result)}")
    return result


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def find_map(explicit=None):
    candidates = []
    if explicit:
        candidates.append(Path(explicit))
    if os.environ.get("CSE180_WAREHOUSE_MAP"):
        candidates.append(Path(os.environ["CSE180_WAREHOUSE_MAP"]))
    candidates.append(Path("/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.yaml"))
    try:
        prefix = run(["ros2", "pkg", "prefix", "--share", "nav2_bringup"]).stdout.strip()
        candidates.append(Path(prefix) / "maps/warehouse.yaml")
    except CommandError:
        pass
    for path in candidates:
        if path.is_file():
            return path.resolve()
    raise CommandError("Warehouse map not found; pass --map /path/to/warehouse.yaml")


def resource_roots(extra=()):
    roots = [Path(item) for item in extra]
    for variable in ("GZ_SIM_RESOURCE_PATH", "IGN_GAZEBO_RESOURCE_PATH"):
        roots.extend(Path(item) for item in os.environ.get(variable, "").split(os.pathsep) if item)
    roots.extend((Path.home() / ".gz/fuel", Path.home() / ".ignition/fuel"))
    return [path for path in dict.fromkeys(roots) if path.exists()]


def find_models(extra=()):
    """Locate the actual cached SDF for both warehouse people, version-independently."""
    found = {}
    for root in resource_roots(extra):
        for sdf in root.rglob("model.sdf"):
            lowered = {part.lower() for part in sdf.parts}
            for model, aliases in MODEL_ALIASES.items():
                if model not in found and any(alias in lowered for alias in aliases):
                    found[model] = sdf.resolve()
    missing = sorted(set(MODEL_ALIASES) - set(found))
    if missing:
        raise CommandError("Cached person model(s) not found: " + ", ".join(missing) +
                           ". Start the warehouse once or pass --resource-root.")
    return found


def floats(text):
    return [float(value) for value in text.split()]


def mesh_path(uri, sdf):
    candidate = (sdf.parent / uri).resolve()
    if candidate.is_file():
        return candidate
    basename = Path(uri).name.lower()
    matches = [path for path in sdf.parent.rglob("*")
               if path.is_file() and path.name.lower() == basename]
    return matches[0] if matches else None


def obj_points(path, scale):
    points = []
    with path.open(errors="replace") as stream:
        for line in stream:
            if line.startswith("v "):
                values = floats(line[2:])
                if len(values) >= 2:
                    points.append((values[0] * scale[0], values[1] * scale[1]))
    return points


def convex_hull(points):
    points = sorted(set(points))
    if len(points) <= 2:
        return points

    def cross(origin, a, b):
        return ((a[0] - origin[0]) * (b[1] - origin[1]) -
                (a[1] - origin[1]) * (b[0] - origin[0]))

    lower = []
    for point in points:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    upper = []
    for point in reversed(points):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return lower[:-1] + upper[:-1]


def transform_polygon(polygon, x, y, yaw):
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return [(x + cosine * px - sine * py, y + sine * px + cosine * py)
            for px, py in polygon]


def polygons_clear(first, second, margin):
    """Return true when convex polygons are disjoint by at least margin."""
    for polygon in (first, second):
        for start, end in zip(polygon, polygon[1:] + polygon[:1]):
            dx, dy = end[0] - start[0], end[1] - start[1]
            length = math.hypot(dx, dy)
            if not length:
                continue
            axis = (-dy / length, dx / length)
            projection_a = [point[0] * axis[0] + point[1] * axis[1] for point in first]
            projection_b = [point[0] * axis[0] + point[1] * axis[1] for point in second]
            if max(projection_a) + margin <= min(projection_b):
                return True
            if max(projection_b) + margin <= min(projection_a):
                return True
    return False


def model_polygon(sdf):
    """Conservative convex XY footprint from SDF collision geometry."""
    root = ET.parse(sdf).getroot()
    points = []
    for collision in root.findall(".//collision"):
        pose = floats(collision.findtext("pose", "0 0 0 0 0 0"))
        geometry = collision.find("geometry")
        if geometry is None:
            continue
        box = geometry.find("box/size")
        cylinder = geometry.find("cylinder/radius")
        sphere = geometry.find("sphere/radius")
        mesh = geometry.find("mesh")
        local = []
        if box is not None:
            size = floats(box.text)
            local = [(x * size[0] / 2, y * size[1] / 2)
                     for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        elif cylinder is not None or sphere is not None:
            radius = float((cylinder if cylinder is not None else sphere).text)
            local = [(radius * math.cos(index * math.tau / 24),
                      radius * math.sin(index * math.tau / 24)) for index in range(24)]
        elif mesh is not None:
            uri = mesh.findtext("uri", "")
            scale = floats(mesh.findtext("scale", "1 1 1"))
            path = mesh_path(uri, sdf)
            if path and path.suffix.lower() == ".obj":
                local = obj_points(path, scale)
        points.extend(transform_polygon(local, pose[0], pose[1], pose[5]))
    polygon = convex_hull(points)
    if len(polygon) < 3:
        raise CommandError(f"Cannot determine collision footprint from {sdf}")
    return polygon


def model_radius(sdf):
    """Conservative circumradius used for obstacle and robot clearance."""
    return max(math.hypot(x, y) for x, y in model_polygon(sdf))


def retry_read(description, read):
    failures = []
    for attempt in range(POLL_ATTEMPTS):
        if attempt:
            time.sleep(RETRY_DELAY)
        try:
            return read()
        except CommandError as error:
            failures.append(str(error))
    raise CommandError(f"{description}: " + " | ".join(dict.fromkeys(failures)))


def read_model_names():
    result = run(["gz", "model", "--list"], timeout=5)
    header = re.search(r"^Available models:\s*$", result.stdout, re.MULTILINE)
    names = set(re.findall(r"^[ \t]+- (.+)$", result.stdout[header.end():],
                           re.MULTILINE)) if header else set()
    # The warehouse always has its static shell. Empty/error output is
    # indeterminate, even when gz exits zero, and cannot prove absence.
    if WORLD not in names:
        raise CommandError(f"Invalid warehouse model list: {diagnostics(result)}")
    return names


def model_names():
    return retry_read("Could not list warehouse models", read_model_names)


def read_model_pose(name):
    result = run(["gz", "model", "-m", name, "-p"], timeout=5)
    text = result.stdout
    reported_name = re.search(r"^\s*- Name: (.+)$", text, re.MULTILINE)
    number = r"([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)"
    vector = r"\[\s*" + r"\s+".join([number] * 3) + r"\s*\]"
    pose = re.search(r"Pose\s*\[\s*XYZ \(m\)\s*\]\s*\[\s*RPY \(rad\)\s*\]\s*:\s*"
                     + vector + r"\s*" + vector, text)
    if reported_name and reported_name.group(1) == name and pose:
        values = [float(value) for value in pose.groups()]
        if all(map(math.isfinite, values)):
            return values[:3], values[5]
    raise CommandError(f"Invalid pose response for {name!r}: {diagnostics(result)}")


def model_pose(name):
    return retry_read(f"Could not read pose of {name!r}", lambda: read_model_pose(name))


def service_providers(service):
    result = run(["gz", "service", "-i", "-s", service], timeout=5)
    addresses = set(re.findall(r"^\s*(tcp://[^,\s]+),", result.stdout, re.MULTILINE))
    return addresses, diagnostics(result)


def warehouse_provider():
    service = f"/world/{WORLD}/scene/info"

    def discover():
        providers, detail = service_providers(service)
        if not providers:
            raise CommandError(f"{service}: {detail}")
        return providers

    providers = retry_read("Warehouse discovery failed", discover)
    if len(providers) != 1:
        raise CommandError(f"Multiple Gazebo servers advertise {service}: "
                           f"{', '.join(sorted(providers))}. Use a single warehouse "
                           "server in this Gazebo partition before running the utility.")
    return next(iter(providers))


def mutation_services():
    """Prefer blocking commands and ensure they belong to the observed world."""
    provider = warehouse_provider()
    services = {}
    for operation in ("create", "remove"):
        base = f"/world/{WORLD}/{operation}"

        def discover():
            for service in (f"{base}/blocking", base):
                providers, detail = service_providers(service)
                if providers:
                    return service, providers, detail
            raise CommandError(f"Warehouse server {provider} does not advertise {base} "
                               f"or its blocking variant: {detail}")

        service, providers, detail = retry_read("Entity service discovery failed", discover)
        if providers != {provider}:
            raise CommandError(f"{service} does not uniquely match the warehouse "
                               f"server at {provider}: {detail}")
        services[operation] = service
    return provider, services


def autonomous_search_present():
    process = run(["pgrep", "-af", "full_search.launch.py"], timeout=5, check=False)
    if process.returncode == 0 and process.stdout.strip():
        return "full_search.launch.py process"
    result = run(["ros2", "node", "list"], timeout=8)
    nodes = set(result.stdout.split())
    candidates = [node for node in nodes if node.rstrip("/").endswith("warehouse_search")]
    for node in candidates:
        value = run(["ros2", "param", "get", node, "autonomous"], timeout=5, check=False)
        if value.returncode != 0 or value.stdout.strip().lower().endswith("true"):
            return node
    return None


def require_safe_mutation():
    active = autonomous_search_present()
    if active:
        raise CommandError(f"Refusing to modify Gazebo while autonomous node {active} is running. "
                           "Stop its launch first; the utility will not interrupt it.")


def request(service, request_type, payload):
    result = run(["gz", "service", "-s", service, "--reqtype", request_type,
                  "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", payload],
                 timeout=5, check=False)
    detail = f"{service} request {payload!r}: {diagnostics(result)}"
    if result.returncode or result.stdout.strip() != "data: true":
        raise CommandError(f"Missing affirmative Gazebo service reply. {detail}")
    return detail


def verify_pose(name, expected_xyz, expected_yaw):
    xyz, yaw = read_model_pose(name)
    distance = math.sqrt(sum((a - b) ** 2 for a, b in zip(xyz, expected_xyz)))
    if distance > .05 or abs(math.remainder(yaw - expected_yaw, math.tau)) > .01:
        raise CommandError(f"{name!r} pose mismatch: observed XYZ={xyz}, yaw={yaw}; "
                           f"expected XYZ={expected_xyz}, yaw={expected_yaw}")
    return xyz, yaw


def change_entity(name, service, request_type, payload, pose=None):
    """Reconcile each service attempt with a fresh observation of the world."""
    creating = pose is not None
    operation = "create" if creating else "remove"
    observations = []
    present = name in model_names()
    if creating and present:
        return retry_read(f"Could not verify existing model {name!r}",
                          lambda: verify_pose(name, *pose))
    if not creating and not present and name not in model_names():
        return False
    if not creating:
        present = True

    last_reply = None
    absent_reads = 0
    for attempt in range(1, REQUEST_ATTEMPTS + 1):
        # Never enqueue another create if the preceding polling saw the name
        # or couldn't determine presence. The same name also disables renaming.
        if (creating and present is False) or (not creating and present is True):
            absent_reads = 0
            try:
                last_reply = request(service, request_type, payload)
                observations.append(f"attempt {attempt}: {last_reply}")
                last_reply = None
            except CommandError as error:
                last_reply = str(error)
                observations.append(f"attempt {attempt}: {last_reply}")
        else:
            observations.append(f"attempt {attempt}: checking state before another request")

        for poll in range(1, POLL_ATTEMPTS + 1):
            try:
                present = None
                present = name in read_model_names()
                if creating and present:
                    verified = verify_pose(name, *pose)
                    break
                absent_reads = absent_reads + 1 if not present else 0
                if not creating and absent_reads >= 2:
                    verified = True
                    break
                observations.append(f"poll {attempt}.{poll}: {name!r} "
                                    f"{'present' if present else 'absent'}")
            except CommandError as error:
                absent_reads = 0
                observations.append(f"poll {attempt}.{poll}: {error}")
            time.sleep(RETRY_DELAY)
        else:
            continue
        if last_reply:
            print(f"warning: verified {operation} state for {name!r} after an "
                  f"unconfirmed service reply: {last_reply}", file=sys.stderr)
        return verified
    raise CommandError(f"Could not verify {operation} of {name!r}:\n  " +
                       "\n  ".join(observations))


def spawn_entity(name, sdf, x, y, yaw, service, z=0.0):
    payload = (f"sdf_filename: {json.dumps(str(sdf), ensure_ascii=False)} "
               f"name: {json.dumps(name, ensure_ascii=False)} allow_renaming: false "
               f"pose: {{position: {{x: {x:.12g} y: {y:.12g} z: {z:.12g}}} "
               f"orientation: {{z: {math.sin(yaw / 2):.12g} w: {math.cos(yaw / 2):.12g}}}}}"
               )
    return change_entity(name, service, "gz.msgs.EntityFactory", payload, ([x, y, z], yaw))


def remove_entity(name, service):
    payload = f"name: {json.dumps(name, ensure_ascii=False)} type: MODEL"
    return change_entity(name, service, "gz.msgs.Entity", payload)


@dataclass
class Candidate:
    name: str
    model: str
    sdf: Path
    radius: float
    x: float
    y: float
    yaw: float

    def record(self):
        return {"name": self.name, "model": self.model, "model_sdf": str(self.sdf),
                "xy_m": [round(self.x, 6), round(self.y, 6)], "z_m": 0.0,
                "yaw_rad": round(self.yaw, 9), "footprint_radius_m": round(self.radius, 6),
                "source": "spawned"}


def sample_population(args, models, live_names=None):
    # Import lazily so list/clear do not load Matplotlib through plan_search.
    from plan_search import WarehouseMap, clearance_mask
    import numpy as np

    warehouse = WarehouseMap.read(find_map(args.map))
    polygons = {name: model_polygon(path) for name, path in models.items()}
    radii = {name: max(math.hypot(x, y) for x, y in polygon)
             for name, polygon in polygons.items()}
    max_radius = max(radii.values()) + args.obstacle_margin
    valid = clearance_mask(warehouse.grid == 0, max_radius / warehouse.resolution + math.sqrt(2))
    rows, cols = np.nonzero(valid)
    if not len(rows) and args.count:
        raise CommandError("No map cells satisfy the requested person clearance")
    rng = random.Random(args.seed)
    if live_names is None:
        live_names = set()
    existing_people = []
    if not getattr(args, "remove_originals", False):
        for original in ORIGINALS:
            if original["name"] in live_names:
                xyz, yaw = model_pose(original["name"])
                model = original["model"]
                existing_people.append((xyz[0], xyz[1], radii[model],
                                        transform_polygon(polygons[model], xyz[0], xyz[1],
                                                          yaw if yaw is not None else original["yaw_rad"])))
    robot_xy = args.robot
    if robot_xy is None:
        robot_xy = model_pose("turtlebot4")[0][:2]

    cluster_center = None
    accepted = []
    max_attempts = max(1000, args.count * 2000)
    for attempt in range(max_attempts):
        if len(accepted) >= args.count:
            break
        model = rng.choice(sorted(models))
        radius = radii[model]
        yaw = rng.uniform(-math.pi, math.pi)
        if args.clustered and cluster_center is not None:
            angle, distance = rng.random() * math.tau, args.cluster_radius * math.sqrt(rng.random())
            x = cluster_center[0] + distance * math.cos(angle)
            y = cluster_center[1] + distance * math.sin(angle)
            col = math.floor((x - warehouse.origin[0]) / warehouse.resolution)
            row = math.floor((y - warehouse.origin[1]) / warehouse.resolution)
            if not (0 <= row < valid.shape[0] and 0 <= col < valid.shape[1] and valid[row, col]):
                continue
        else:
            index = rng.randrange(len(rows))
            row, col = int(rows[index]), int(cols[index])
            x, y = warehouse.xy((col + .5, row + .5))
            if args.clustered and cluster_center is None:
                cluster_center = (float(x), float(y))
        if math.hypot(float(x) - robot_xy[0], float(y) - robot_xy[1]) < radius + args.robot_clearance:
            if args.clustered and not accepted:
                cluster_center = None
            continue
        footprint = transform_polygon(polygons[model], float(x), float(y), yaw)
        if any(math.hypot(float(x) - other.x, float(y) - other.y) < args.min_separation or
               not polygons_clear(footprint,
                                  transform_polygon(polygons[other.model], other.x, other.y, other.yaw),
                                  args.person_margin)
               for other in accepted):
            continue
        if any(math.hypot(float(x) - other_x, float(y) - other_y) < args.min_separation or
               not polygons_clear(footprint, other_footprint, args.person_margin)
               for other_x, other_y, _, other_footprint in existing_people):
            continue
        index = len(accepted) + 1
        name = f"{PREFIX}{args.seed}_{index:03d}"
        accepted.append(Candidate(name, model, models[model], radius, float(x), float(y), yaw))
    if len(accepted) != args.count:
        detail = " in one cluster" if args.clustered else ""
        raise CommandError(f"Placed only {len(accepted)}/{args.count} people{detail}; "
                           "increase --cluster-radius, reduce --min-separation/count, or margins")
    return warehouse, accepted, robot_xy


def ground_truth(args, candidates, live_names):
    people = []
    for original in ORIGINALS:
        if original["name"] in live_names and not args.remove_originals:
            xyz, yaw = model_pose(original["name"])
            people.append({**original, "xy_m": xyz[:2], "z_m": xyz[2],
                           "yaw_rad": yaw, "source": "original"})
    people.extend(candidate.record() for candidate in candidates)
    return {"schema_version": 1, "generated_at": utc_now(), "world": WORLD,
            "seed": args.seed, "distribution": "clustered" if args.clustered else "uniform",
            "population": len(people), "additional_count": len(candidates),
            "originals_removed": bool(args.remove_originals),
            "minimum_separation_m": args.min_separation, "people": people}


def save_plot(warehouse, truth, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np
    path.parent.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(8, 11))
    image = np.where(warehouse.grid == 0, 1.0, np.where(warehouse.grid == 100, .05, .55))
    ax.imshow(image, origin="lower", extent=warehouse.extent, cmap="gray", vmin=0, vmax=1)
    for person in truth["people"]:
        x, y = person["xy_m"]
        color = "#e31a1c" if person["source"] == "spawned" else "#ff9f1c"
        ax.scatter(x, y, s=35, color=color, edgecolor="black", linewidth=.4, zorder=3)
        ax.text(x + .12, y + .12, person["name"], fontsize=6, zorder=4)
    ax.set(title=f"Warehouse ground truth · {truth['population']} people · seed {truth['seed']}",
           xlabel="map x (m)", ylabel="map y (m)", aspect="equal")
    fig.tight_layout()
    fig.savefig(path, dpi=170)
    plt.close(fig)


def state_path(args):
    return Path(args.state).resolve()


def read_state(args, required=False):
    path = state_path(args)
    if not path.is_file():
        if required:
            raise CommandError(f"No population manifest at {path}")
        return None
    return json.loads(path.read_text())


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as stream:
        temp = Path(stream.name)
        try:
            json.dump(value, stream, indent=2)
            stream.write("\n")
            stream.flush()
            temp.replace(path)
        finally:
            if temp.exists():
                temp.unlink()


def verify_world(provider):
    current = warehouse_provider()
    if current != provider:
        raise CommandError(f"Warehouse provider changed from {provider} to {current}")


def rollback_spawn(provider, services, attempted, originals, models):
    verify_world(provider)
    failures = []
    for name in reversed(attempted):
        try:
            remove_entity(name, services["remove"])
        except CommandError as error:
            failures.append(str(error))
    for original in originals:
        try:
            restore_originals(models, [original], services["create"])
        except CommandError as error:
            failures.append(str(error))
    remaining = set(attempted) & model_names()
    if remaining:
        failures.append("Managed entities still present: " + ", ".join(sorted(remaining)))
    verify_world(provider)
    if failures:
        raise CommandError("\n  ".join(failures))


def command_spawn(args):
    if args.dry_run:
        provider = warehouse_provider()
    else:
        require_safe_mutation()
        if read_state(args):
            raise CommandError(f"A managed population already exists at {state_path(args)}; run clear first")
        provider, services = mutation_services()
    live = model_names()
    managed_live = sorted(name for name in live if name.startswith(PREFIX))
    if managed_live and not args.dry_run:
        raise CommandError("Managed entities already exist in Gazebo; run clear first: " +
                           ", ".join(managed_live))
    models = find_models(args.resource_root)
    warehouse, candidates, robot_xy = sample_population(args, models, live)
    collisions = sorted(candidate.name for candidate in candidates if candidate.name in live)
    if collisions:
        raise CommandError("Generated entity names already exist: " + ", ".join(collisions))
    truth = ground_truth(args, candidates, live)
    output = Path(args.output or
                  f".cse180-runtime/populations/seed-{args.seed}-n{truth['population']}.json").resolve()
    plot = Path(args.plot or output.with_suffix(".png")).resolve()
    path = state_path(args)
    if len({output, plot, path}) != 3:
        raise CommandError("Ground-truth JSON, plot, and manifest must have different paths")
    print(f"Proposed {len(candidates)} additional people")
    for item in candidates:
        print(f"  {item.name}: {item.model} at ({item.x:.3f}, {item.y:.3f}), yaw={item.yaw:.3f}")
    if args.dry_run:
        verify_world(provider)
        truth["status"] = "proposed"
        write_json(output, truth)
        save_plot(warehouse, truth, plot)
        print(f"Preview JSON: {output}; plot: {plot}")
        print(f"Dry run: Gazebo unchanged; robot exclusion centered at {tuple(round(v, 3) for v in robot_xy)}")
        return

    removed_originals = []
    if args.remove_originals:
        for original in ORIGINALS:
            if original["name"] in live:
                xyz, yaw = model_pose(original["name"])
                removed_originals.append({**original, "xy_m": xyz[:2], "z_m": xyz[2], "yaw_rad": yaw})
    verify_world(provider)
    manifest = {"schema_version": 1, "created_at": utc_now(), "world": WORLD,
                "status": "pending", "truth_file": str(output), "plot_file": str(plot),
                "spawned": [item.record() for item in candidates], "removed_originals": removed_originals}
    write_json(path, manifest)
    attempted = []
    spawned = []
    try:
        for original in removed_originals:
            remove_entity(original["name"], services["remove"])
        for item in candidates:
            attempted.append(item.name)
            xyz, observed_yaw = spawn_entity(item.name, item.sdf, item.x, item.y, item.yaw,
                                             services["create"])
            record = item.record()
            record.update({"xy_m": xyz[:2], "z_m": xyz[2], "yaw_rad": observed_yaw})
            spawned.append(record)
        final_names = model_names()
        missing = set(attempted) - final_names
        unexpected = {record["name"] for record in removed_originals} & final_names
        if missing or unexpected:
            raise CommandError(f"Population changed during verification: missing={sorted(missing)}, "
                               f"unexpected originals={sorted(unexpected)}")
        verify_world(provider)
        actual = {item["name"]: item for item in spawned}
        truth["people"] = [actual.get(person["name"], person) for person in truth["people"]]
        truth["status"] = "verified"
        save_plot(warehouse, truth, plot)
        write_json(path, {**manifest, "status": "verified", "spawned": spawned})
        write_json(output, truth)
    except (Exception, KeyboardInterrupt) as error:
        try:
            rollback_spawn(provider, services, attempted, removed_originals, models)
            path.unlink()
        except (Exception, KeyboardInterrupt) as rollback_error:
            raise CommandError(f"Spawn failed: {error or type(error).__name__}\n"
                               f"Rollback could not be verified: {rollback_error}\n"
                               f"Recovery manifest: {path}. Run clear to retry cleanup.") from error
        raise CommandError(f"Spawn failed: {error or type(error).__name__}\n"
                           "Rollback verified.") from error
    print(f"Spawned and verified {len(spawned)} entities; manifest: {path}")
    print(f"Verified ground truth: {output}; plot: {plot}")


def command_list(args):
    provider = warehouse_provider()
    names = model_names()
    managed = sorted(name for name in names if name.startswith(PREFIX))
    rows = [name for name in (item["name"] for item in ORIGINALS) if name in names] + managed
    if args.json:
        records = []
        for name in rows:
            xyz, yaw = model_pose(name)
            records.append({"name": name, "xyz_m": xyz, "yaw_rad": yaw,
                            "kind": "managed" if name.startswith(PREFIX) else "original"})
        verify_world(provider)
        print(json.dumps({"world": WORLD, "people": records}, indent=2))
    else:
        print(f"Warehouse people: {len(rows)} ({len(managed)} managed)")
        for name in rows:
            xyz, yaw = model_pose(name)
            suffix = f", yaw={yaw:.3f}" if yaw is not None else ""
            print(f"  {name}: ({xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f}){suffix}")


def restore_originals(models, originals, service):
    current = model_names()
    restored = 0
    for original in originals:
        spawn_entity(original["name"], models[original["model"]], *original["xy_m"],
                     original["yaw_rad"], service, z=original["z_m"])
        restored += original["name"] not in current
    return restored


def command_clear(args):
    require_safe_mutation()
    provider, services = mutation_services()
    manifest = read_state(args)
    names = model_names()
    targets = {name for name in names if name.startswith(PREFIX)}
    if manifest:
        targets.update(item["name"] for item in manifest.get("spawned", []))
    removed = sum(remove_entity(name, services["remove"]) for name in sorted(targets))
    originals = manifest.get("removed_originals", []) if manifest else []
    restored = (restore_originals(find_models(args.resource_root), originals, services["create"])
                if originals else 0)
    remaining = {name for name in model_names() if name.startswith(PREFIX) or name in targets}
    if remaining:
        raise CommandError("Clear could not verify removal of: " + ", ".join(sorted(remaining)))
    verify_world(provider)
    path = state_path(args)
    if path.exists():
        path.unlink()
    print(f"Removed {removed} managed entities and restored {restored} originals")


def command_remove(args):
    require_safe_mutation()
    provider, services = mutation_services()
    names = model_names()
    for name in args.names:
        if name in {item["name"] for item in ORIGINALS} and not args.allow_original:
            raise CommandError(f"Refusing to remove original {name!r} without --allow-original")
        if name not in names:
            raise CommandError(f"Gazebo model not found: {name}")
    removed = sum(remove_entity(name, services["remove"]) for name in dict.fromkeys(args.names))
    verify_world(provider)
    print(f"Removed {removed} entities")


def command_restore(args):
    require_safe_mutation()
    provider, services = mutation_services()
    restore_originals(find_models(args.resource_root), ORIGINALS, services["create"])
    verify_world(provider)
    print("Original two-person warehouse restored")


def command_evaluate(args):
    script = Path(__file__).with_name("evaluate_run.py")
    command = [sys.executable, str(script), str(args.log), "--ground-truth", str(args.ground_truth),
               "--gate", str(args.gate)]
    for flag, value in (("--output", args.output), ("--csv", args.csv), ("--plot", args.plot)):
        if value:
            command.extend((flag, str(value)))
    result = subprocess.run(command)
    if result.returncode:
        raise CommandError(f"Evaluation exited with status {result.returncode}")


def add_shared(parser):
    parser.add_argument("--state", default=".cse180-runtime/populations/current.json",
                        help="managed-population manifest")
    parser.add_argument("--resource-root", action="append", default=[], type=Path,
                        help="additional Gazebo model search root")


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    spawn = sub.add_parser("spawn", help="sample and spawn a reproducible population")
    add_shared(spawn)
    spawn.add_argument("--count", type=int, default=5, help="number of additional people")
    spawn.add_argument("--seed", type=int, default=42)
    spawn.add_argument("--map", type=Path, help="Nav2 warehouse YAML")
    spawn.add_argument("--min-separation", type=float, default=1.0,
                       help="minimum center-to-center separation (m)")
    spawn.add_argument("--obstacle-margin", type=float, default=.12,
                       help="extra model-to-obstacle clearance (m)")
    spawn.add_argument("--person-margin", type=float, default=.05,
                       help="extra collision-footprint separation (m)")
    spawn.add_argument("--robot-clearance", type=float, default=.7,
                       help="clearance beyond the person radius from robot center (m)")
    spawn.add_argument("--robot", nargs=2, type=float, metavar=("X", "Y"),
                       help="robot map position; defaults to live turtlebot4 pose")
    spawn.add_argument("--clustered", action="store_true")
    spawn.add_argument("--cluster-radius", type=float, default=2.0)
    spawn.add_argument("--remove-originals", action="store_true")
    spawn.add_argument("--dry-run", action="store_true")
    spawn.add_argument("--output", type=Path, help="ground-truth JSON path")
    spawn.add_argument("--plot", type=Path, help="ground-truth PNG path")
    spawn.set_defaults(func=command_spawn)

    listing = sub.add_parser("list", help="list original and managed people in Gazebo")
    add_shared(listing)
    listing.add_argument("--json", action="store_true")
    listing.set_defaults(func=command_list)

    clear = sub.add_parser("clear", help="remove managed people and restore removed originals")
    add_shared(clear)
    clear.set_defaults(func=command_clear)

    remove = sub.add_parser("remove", help="remove explicitly named Gazebo people")
    add_shared(remove)
    remove.add_argument("names", nargs="+")
    remove.add_argument("--allow-original", action="store_true")
    remove.set_defaults(func=command_remove)

    restore = sub.add_parser("restore", help="restore the assignment's original two people")
    add_shared(restore)
    restore.set_defaults(func=command_restore)

    evaluate = sub.add_parser("evaluate", help="evaluate a search log against exported truth")
    evaluate.add_argument("log", type=Path)
    evaluate.add_argument("--ground-truth", type=Path, required=True)
    evaluate.add_argument("--gate", type=float, default=1.0)
    evaluate.add_argument("--output", type=Path)
    evaluate.add_argument("--csv", type=Path)
    evaluate.add_argument("--plot", type=Path)
    evaluate.set_defaults(func=command_evaluate)
    args = parser.parse_args()
    numeric = [getattr(args, name) for name in ("min_separation", "obstacle_margin", "person_margin",
                                                "robot_clearance", "cluster_radius") if hasattr(args, name)]
    if hasattr(args, "count") and args.count < 0:
        parser.error("--count cannot be negative")
    if any(not math.isfinite(value) or value < 0 for value in numeric):
        parser.error("clearances, margins, separation, and cluster radius must be finite and nonnegative")
    if getattr(args, "clustered", False) and args.count > 1 and args.cluster_radius <= 0:
        parser.error("--cluster-radius must be positive for multiple clustered people")
    if hasattr(args, "gate") and (not math.isfinite(args.gate) or args.gate <= 0):
        parser.error("--gate must be positive and finite")
    return args


def main():
    args = parse_args()
    try:
        if args.command in {"spawn", "remove", "clear", "restore"} and not getattr(args, "dry_run", False):
            lock = Path(__file__).resolve().parent.parent / ".cse180-runtime/populations/mutation.lock"
            lock.parent.mkdir(parents=True, exist_ok=True)
            with lock.open("a") as stream:
                try:
                    fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError as error:
                    raise CommandError("Another warehouse population command is modifying Gazebo") from error
                args.func(args)
        else:
            args.func(args)
    except (CommandError, OSError, ValueError, ET.ParseError, json.JSONDecodeError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

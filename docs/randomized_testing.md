# Randomized warehouse testing

`tools/populate_warehouse.py` creates reproducible test populations in the
running Gazebo warehouse without changing the installed warehouse SDF, the
MRTP repository, the search route, or any runtime detector/search input. Its
ground truth is used only for spawning and offline evaluation.

## Safety and installed interfaces

The utility was developed against the installed ROS 2 Jazzy / Gazebo Harmonic
system, Gazebo Sim 8.11.0. The live warehouse exposes:

| Operation | Gazebo service | Request | Reply |
|---|---|---|---|
| Create | `/world/warehouse/create/blocking` | `gz.msgs.EntityFactory` | `gz.msgs.Boolean` |
| Remove | `/world/warehouse/remove/blocking` | `gz.msgs.Entity` | `gz.msgs.Boolean` |

The utility falls back to the corresponding service without `/blocking` when
the server does not advertise the blocking variant. It checks for a single
warehouse server in the Gazebo partition and verifies that the entity services
belong to that server. Two warehouse launches in the same partition can answer
the same model queries with different states.

Gazebo can exit with code 0 after a service timeout or a missing model lookup.
The utility checks the Boolean reply and polls for the named entity at the
requested pose after creation, or for consecutive model lists confirming
absence after removal. If a reply times out but the intended state is verified,
it prints a diagnostic and uses the observed state. Create retries use the
same name with automatic renaming disabled.

Every mutating command checks the ROS graph. If a `warehouse_search` node has
its `autonomous` parameter set, the command refuses to run. Stop the autonomous
launch first. The utility never cancels a goal or stops a node itself. Dry runs
and listing remain safe during a search.

The two person SDFs are discovered recursively from Gazebo resource paths and
the Fuel cache; no cache version is hardcoded. In the inspected installation
they resolve to OpenRobotics `MaleVisitorOnPhone` and Plateau
`casual_female`. The utility reads their collision geometry. It derives a
convex XY footprint from collision box/cylinder/sphere geometry or OBJ vertices.
The current conservative circumradii are approximately 0.454 m and 0.414 m.

## Placement design

The loader and erosion function from `tools/plan_search.py` classify the Nav2
trinary occupancy map. A proposed model center must pass a clearance mask that
treats occupied cells, unknown cells, and the map boundary as blocked. The
clearance is the largest selected person footprint plus `--obstacle-margin`
(0.12 m by default). A conservative common mask allows random model selection
without invalidating a sampled pose.

Wall clearance uses the footprint's conservative circumradius. Person-to-person
checks rotate each convex collision footprint by its sampled yaw and use the
separating-axis test, including `--person-margin`. This permits valid close
side-by-side poses that circular bounds would reject while still preventing
model overlap.

Uniform mode samples all valid map cells with equal probability. It does not
use waypoints, detector range, visibility, or generated route coverage.
Clustered mode samples a random cluster center, then samples area-uniform
offsets within `--cluster-radius`. Both modes reject placements that are too
close to the live `turtlebot4` pose or another person. Pair centers must meet
`--min-separation`, and their yaw-aware collision polygons must also be
disjoint by `--person-margin`. Yaw is uniform on `[-pi, pi)`.

`--seed` reproduces model choices, positions, and orientations for the same
map, model files, and options. Entity names contain the seed and a sequence
number. A live spawn publishes JSON after all requested poses are verified.
The JSON records every ground-truth person, including the originals when
retained, and the PNG shows them on the occupancy map. Dry-run JSON is marked
`proposed`. A failed spawn attempts to remove every name it submitted and
restore any original people. If rollback cannot be verified, the error gives
the recovery manifest path so `clear` can retry cleanup.

## Commands

Run these inside the MRTP container from the project directory, after sourcing
Jazzy and the course underlay. Keep the original two-person warehouse by
default and add ten test people:

~~~bash
source /opt/ros/jazzy/setup.bash
source /MRTP/MRTP/install/setup.bash
python3 tools/populate_warehouse.py spawn --count 10 --seed 42
python3 tools/populate_warehouse.py list
~~~

Preview the same algorithm without changing Gazebo:

~~~bash
python3 tools/populate_warehouse.py spawn --count 5 --seed 123 --dry-run
~~~

Create an exact five-person experiment by temporarily removing the original
two, then restore the assignment world:

~~~bash
python3 tools/populate_warehouse.py spawn \
  --count 5 --seed 1805 --remove-originals \
  --output .cse180-runtime/populations/five-seed-1805.json
# Run and evaluate the search before clearing.
python3 tools/populate_warehouse.py clear
~~~

`clear` removes every entity with the managed `cse180_test_person_` prefix,
restores originals recorded as removed in the manifest, and removes the active
manifest. `restore` independently recreates either missing original model.
`remove NAME...` handles explicitly named entities and requires
`--allow-original` for either assignment person.

## Complete reproducible workflow

Do not run the population command while `full`, `demo`, or another autonomous
search launch is active. In separate terminals:

~~~bash
# 1. Simulation terminal
bash tools/warehouse.sh sim

# 2. Scenario setup terminal
source /opt/ros/jazzy/setup.bash
source /MRTP/MRTP/install/setup.bash
python3 tools/populate_warehouse.py spawn --count 5 --seed 1805 \
  --remove-originals \
  --output .cse180-runtime/populations/five-seed-1805.json \
  --plot .cse180-runtime/populations/five-seed-1805.png

# 3. Search terminal (do not pass truth or a population count)
mkdir -p .cse180-runtime/runs
bash tools/warehouse.sh full 2>&1 | \
  tee .cse180-runtime/runs/five-seed-1805.log

# 4. After the search prints its final summary, stop that launch, then evaluate
python3 tools/populate_warehouse.py evaluate \
  .cse180-runtime/runs/five-seed-1805.log \
  --ground-truth .cse180-runtime/populations/five-seed-1805.json \
  --gate 1.0 \
  --output .cse180-runtime/runs/five-seed-1805.result.json \
  --csv .cse180-runtime/runs/five-seed-1805.result.csv \
  --plot .cse180-runtime/runs/five-seed-1805.evaluation.png

# 5. Restore the original warehouse
python3 tools/populate_warehouse.py clear
~~~

The spawn JSON is never given to `warehouse_search`; only the offline evaluator
reads it. The route remains the fixed 39-stop plan.

## Reproducible experiment configurations

Machine-readable presets are in
[`tools/randomized_scenarios.json`](../tools/randomized_scenarios.json). The
following commands correspond to them. Counts are total people because these
experiments remove the original pair before adding the requested count.

| Experiment | Spawn arguments |
|---|---|
| Zero | `--count 0 --seed 1800 --remove-originals` |
| Two | `--count 2 --seed 1802 --remove-originals` |
| Five | `--count 5 --seed 1805 --remove-originals` |
| Ten | `--count 10 --seed 1810 --remove-originals` |
| Twenty | `--count 20 --seed 1820 --remove-originals` |
| Close group | `--count 5 --seed 1860 --remove-originals --clustered --cluster-radius 1.4 --min-separation 0.6` |
| Random orientations | `--count 10 --seed 1899 --remove-originals` |

All modes randomize orientation. Use `clear` between runs. The
`original_assignment` preset is a dry-run count of zero without removal; the
default installed warehouse remains the assignment's two-person environment.
Twenty-person or tight cluster placement can fail cleanly when the requested
separation and margins do not fit; the error suggests which constraint to
relax.

## Evaluation metrics

`tools/evaluate_run.py` parses only final `Confirmed person` records after a
terminal search summary. It reports the latest tentative count separately;
tentative tracks never enter matching or precision/recall. Ground truth and
confirmed tracks are paired one-to-one by first maximizing the number of pairs
within `--gate`, then minimizing total horizontal error.

An unmatched confirmed track inside the gate of an already matched person is
a duplicate. All unmatched confirmed tracks, including duplicates, count as
false positives. Unmatched ground-truth people are misses. The report includes
population, confirmed/tentative counts, TP, FP, misses, duplicates, precision,
recall, F1, mean/median/RMSE/maximum matched horizontal error, observations for
every confirmed track, simulated and wall search duration, incomplete stops,
action failures, and horizontal return-to-start offset. JSON preserves the
match details, CSV supplies a one-row metric summary, and the plot shows truth,
confirmed estimates, classifications, and match lines.

If a log has no terminal summary, evaluation is deliberately `null`; the
parser still reports interim waypoint and counter status without presenting
partial tracks as final results.

## Verification and limitations

Offline regression tests cover collision-radius extraction, seeded placement,
minimum separation, one-to-one metrics, duplicate classification, tentative
separation, duration, and return accuracy:

~~~bash
python3 -m unittest tools/test_randomized_testing.py
~~~

A dry run with five additional people and seed 123 was executed in the live
Gazebo 8.11.0 container. It located both actual cached models, read the live
robot pose, generated JSON and a PNG, and left Gazebo unchanged. After the
pre-existing autonomous survey completed and its launch exited, a mutating
smoke test spawned one `casual_female` with seed 4242 at
`(-11.935, -11.215)`, verified the live entity pose, validated the exported
three-person JSON and PNG, removed the test entity, and confirmed that only the
original two people remained. A separate zero-person smoke test removed both
originals, verified an empty population, restored both cached models, and
verified the two original names and poses again. The safety check blocked
mutation by design, and the smoke tests were held until the autonomous process
was gone. The close-group preset was also dry-run against the actual collision
meshes; its closest pair of model origins was 0.614 m with no polygon overlap.

The occupancy map is a 2D approximation. It cannot represent overhangs or
dynamic obstacles, and a circular footprint is conservative for rotated
non-circular people. Model-origin localization error includes the detector's
visible-surface estimate and AMCL error. Tentative track positions are not
printed by the existing search node, so offline reports include their count
but cannot plot their coordinates. The exhaustive assignment is appropriate
for the requested populations (up to 20) but is not intended for hundreds of
mutually ambiguous tracks.

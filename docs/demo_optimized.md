# Demo optimized warehouse search

## Checkpoints

1. **Preservation.** Reviewed the original plans, detector trials, runtime
   profiles, tracking audits and replay captures. The baseline, experimental,
   suppression v1/v2 and earlier timing profiles remain available.
2. **Planning.** Compared static-map routes with a closed-loop cost model and
   measured the coverage and redundancy of the scheduled camera views.
3. **Observation.** Reused the detector worker and the stamped completion
   buffer. Added a minimum acquisition span to the settled-frame quota.
4. **Localization.** Replayed every randomized observation stream with its
   existing manifest and investigated the pilot’s isolated confirmation.
5. **Configuration.** Added an optional wrapper profile for the same ROS packages
   and independently launched warehouse simulation.
6. **Compliance.** Checked the new profile against the [existing assignment
   audit](search_evaluation.md#final-cse180-compliance-audit).
7. **Verification.** See build, regression and live test status below.

## Runtime diagnosis

The 1,317.07 s measured run used 675.0 s outbound navigation, 16.2 s returning
to start, 208.1 s rotating, 360.2 s dwelling and 55.8 s settling. Navigation and
return take 52% of elapsed time. Dwell and settling take another 32%. The pilot
experimental run took 1,325.72 s simulated and 1,352.29 s wall, with all 39
waypoints and 180 headings, zero action or synchronization failures, and a
0.074 m return offset.

Earlier speed-limit changes left measured peak odometry at 0.50 m/s and
1.00 rad/s. The sweep trials credited zero sectors and spent extra time on
stationary fallback. Shortening fixed dwell to 0.5–1.0 s often left too few
fresh completions. Adaptive two-frame dwell recovered seconds in a one-stop
trial, but only one of two estimates matched at 0.50 m even with a longer
hold on boxes. The recordings cannot distinguish a missed detection from a
localization shift outside that gate. The new timing uses a longer minimum
and wider timestamp support before it accepts the view. The original,
tracking, refined and experimental live configurations reported 35, 24, 18
and 14–15 tracks in 12-person runs. Suppression v1 and v2 produced cleaner
retrospective replays, but their live examples still reported 16 and 15
tracks. [Runtime comparisons](runtime_optimization.md) ·
[Tracking comparisons](search_evaluation.md)

## Time and coverage model

The planner samples the existing Nav2 occupancy raster on 0.15 m tiles and
uses a 1.20 m lattice of possible stops. It checks rays at the native 0.03 m
resolution, with obstacles and unknown cells opaque. Routes stay on the
connected clearance-safe graph and include the return leg. The planner
compares joint stop-and-heading selection with seeded placement followed by
heading selection. It charges additional travel and waypoint cost for opening
a stop, prunes redundant views and orders stops and headings to reduce
endpoint alignment and stationary rotation. The first scheduled heading is
the NavigateToPose goal yaw.

Geometric coverage means at least one stationary line of sight within the
candidate radius and the measured 71.62° camera field of view. A preferred
view also has at least 2.70 m forward depth, at most 5.8 m planar range and
at most 27° off-axis. The detector trials support using roughly 3–6 m with
good framing. Both centered test models also scored 30/30 near 8 m at 640 px,
but clipped, off-axis and occluded detections remain less certain. The
preferred-view percentages are geometric proxies. The second preferred stop
metric measures location redundancy. Floor area is not a proxy for the
probability of finding a person in a specific aisle. [Detector trials](detector_evaluation.md)

Navigation uses 2.18 s/m plus 1.20 s per goal, including the return goal.
Spin uses 1.16 s/rad plus 0.08 s per scheduled turn between headings.
These coefficients reproduce the two measured full runs’ navigation and
rotation totals to roughly one to three percent on the reference route.
They are aggregate fits, not independent measurements of per-goal overhead.
The estimate uses 1.45 s mean dwell, 0.20 s settling and 1.60 s final drain.
The model charges Nav2 alignment through the navigation fit and reports
nominal endpoint yaw separately. It excludes unplanned recovery and depends
on the actual start pose, live Nav2 route and detector throughput.

Forward-looking samples at 1.2 m intervals on the reference paths estimate
what the camera might additionally see during navigation. Those samples
receive no stationary coverage or completion credit, since Nav2 can drive
a different path and camera yaw and detector throughput can vary.

### Route comparison

Distances include the return leg. Turns are the modeled sum of Spin and
Nav2 endpoint yaw changes, with the Spin-only value in parentheses.
Coverage and redundancy are percentages of the connected survey floor.

| Plan / radius | Stops | Headings | Route / return (m) | Turns / Spin (rad) | Stationary coverage | 2+ headings | Preferred / 2+ preferred stops | Added motion visibility (pp) | Estimated sim time |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Original / 5.8 m | 39 | 180 | 294.72 / 8.42 | 220.96 / 167.55 | 99.50% | 61.92% | 72.87% / 17.96% | 0.12 | 21:54 |
| Conservative / 5.8 m | 49 | 159 | 290.98 / 0.05 | 247.91 / 147.65 | 98.52% | 71.91% | 82.14% / 25.30% | 0.72 | 18:58 |
| Balanced / 7.0 m | 39 | 150 | 271.29 / 8.37 | 192.70 / 137.44 | 97.00% | 78.89% | 77.72% / 18.05% | 1.72 | 17:37 |
| Fast / 7.8 m | 22 | 118 | 229.40 / 16.27 | 122.24 / 89.54 | 95.52% | 72.93% | 63.52% / 9.37% | 2.78 | 13:56 |
| **Selected / 7.8 m** | **27** | **128** | **237.00 / 0.05** | **150.29 / 100.53** | **97.36%** | **78.34%** | **71.03% / 9.98%** | **1.20** | **14:48** |

| Plan | Largest stationary blind patches | Largest patches without a preferred view |
| --- | --- | --- |
| Original | East barrier edge (1.02 m²), north shelf projections (0.56 and 0.53 m²) | Central cross-aisle and southeast rows |
| Conservative | East barrier edge (1.13 m²), lower east barrier (1.04 m²), northwest projection (0.97 m²) | North projections and southwestern shelf ends |
| Balanced | East shelf/barrier approaches (11.90 m²), north projections (3.11 m²), west partition recess (2.90 m²) | East shelf approaches, north projections and west side |
| Fast | Southwest shelf ends (9.40 m²), east barrier (4.10 m²), north projection (3.96 m²) | East-side aisle, northwest shelves and southern central aisles |
| **Selected** | **East barrier (4.10 m²), north projections (3.90 m²), upper aisle west side (3.16 m²)** | **East aisle and barrier margins, northwest shelves and west side of the central aisle** |

The selected route adds five stops and ten views over the fast candidate.
It recovers 1.84 percentage points of stationary coverage and 7.51 points of
preferred viewing area, at a modeled cost of 52 seconds. The largest
blind-region boxes in map metres span x = 7.7–15.05, y = −5.8–8.45 on the east,
x = −10.3–−6.1, y = 19.1–23.75 north of the upper shelf, and x = −10.3–−4.3,
y = 14.9–17.15 west of the upper aisle. Oblique, distant and partly occluded
people in these regions remain the main recall risk. Preferred two-stop
coverage also falls from 17.96% to 9.98%, which can matter when a person needs
independent views to confirm.

The 887.76 s modeled runtime is 429.31 s (32.6%) below the 1,317.07 s measured
baseline. With the same motion costs, all headings at the 1.20 s minimum
would yield about 14:16, and all at 2.00 s would yield about 15:58 before
timeouts or additional navigation delays. Neither bound is a live
measurement. The selected sequence is hardcoded in C++.
[Waypoint sequence](../search/include/search/demo_waypoints.hpp)

Regenerate candidate coordinates, heading lists and exact patch bounds
inside the sourced container. The output directory is new.

```bash
out=$(mktemp -d "$PWD/.cse180-runtime/demo-plan.XXXXXX")
planner=.cse180-runtime/$(uname -m)-$(/usr/bin/python3 -c   'import sys; print(sys.implementation.cache_tag)')/venv/bin/python
"$planner" tools/plan_demo_search.py   --map "$(ros2 pkg prefix --share nav2_bringup)/maps/warehouse.yaml"   --output "$out/plans.json" --header "$out/demo_waypoints.hpp"
```

## Observation policy

The worker at a 5 Hz cap keeps the original 640-pixel YOLO11n configuration
and two CPU threads. Isolated A/B ROS replay measured 3.50 completed arrays/s
and 310–320 ms median acquisition-to-publication with the worker, versus
1.25–1.37 arrays/s and 721–802 ms with inline inference. The worker study did
not include an autonomous full survey. The worker preserves each RGB header
and publishes valid empty arrays.

After each attained heading, wait 0.20 simulated seconds, then acquire three
distinct completed frames spanning at least 0.55 simulated seconds. A
nonempty frame must finish the search node’s RGB-D processing before counting.
The minimum window is 1.20 s. A fresh frame with boxes extends that minimum
to 2.00 s. If frames are late or missing, wait up to 2.80 s and report a
heading incomplete on timeout. Rotation, settling and earlier navigation
frames cannot satisfy the heading quota. Navigation frames continue feeding
the tracker with stamped depth and TF. Continuous sweep credit remains
exclusive to the separate trial profile.

## Localization and replay

The two pilot observations for track 3 were acquired at 638.700 and 639.000 s,
0.3 s apart from nearly the same view. Both boxes reached within one pixel of the right border
of the 320 × 240 image, and the second also reached the top edge. Their sizes were
60.2 × 150.0 px and 46.4 × 152.7 px, with confidence 0.934 and 0.827. Selected
depth was 6.966 and 6.730 m, with selected MAD 0.010 and 0.004 m. The projected
box sizes were 1.89 × 4.71 m and 1.41 × 4.63 m. Their projected points were
1.673 and 1.579 m above the map plane. Stable depth can describe a background
surface. Here the inferred height, image clipping and lack of a second view
undercut the confidence scores.

Both raw XY points were in free raster cells near y = 24.97 m. The existing
0.31 × capped box-width surface correction moved them to y = 25.230 and
25.232 m, beyond the live map’s nominal 25.220 m upper bound. The new profile
checks track means against the current transient-local `/map` origin
(including yaw), resolution and dimensions. Out-of-bounds means stay
tentative and can recover when more evidence moves the mean. No occupancy
cell veto is applied. If a map message is delayed, the check begins when
valid metadata arrives.

An observation with a projected box height above 3.0 m must earn confirmation
through the existing independent-view rules. It can still associate and
contribute evidence. This leaves clipped small boxes eligible and avoids a
range or box-edge rejection. Experimental foreground depth, uniform
position updates, center correction, anchor reconsideration and the 0.60 m
gate remain in use. The evidence supports the two confirmation checks as
safeguards. It does not show a reduction in randomized duplicate tracks.

| Observation recording | Experimental → demo confirmed | TP at 0.50 m | FP / duplicates at 1.00 m audit | XY RMSE (m) |
| --- | ---: | ---: | ---: | ---: |
| Seed 42, refined collection | 12 → 12 | 12 | 0 / 0 | 0.1570 |
| Seed 42, experimental collection | 14 → 14 | 12 | 2 / 2 | 0.1475 |
| Seed 123, experimental collection | 15 → 15 | 12 | 3 / 3 | 0.1390 |
| Seed 123, suppression v1 collection | 16 → 16 | 12 | 4 / 3 | 0.1610 |
| Seed 456, suppression v2 collection | 15 → 15 | 12 | 3 / 2 | 0.1266 |
| Pilot, experimental collection | 4 → 3 | 3¹ | 0 / 0¹ | Same matched coordinates¹ |

¹ The pilot row uses the supplied live validation’s identifications. The
three matched IDs, positions and supporting counts were unchanged in
replay, retaining the supplied mean and maximum XY errors of approximately
0.175 m and 0.215 m. Each check alone excluded the fourth track. No pilot truth was
extracted from the SDF. Five additional controlled playback comparisons
also matched experimental exactly. These covered real south/west sightings,
the brief and clipped slices, and the two chair-depth captures.

Pixel scale grows with distance. At roughly 7 m and 222 px focal length, a
one-pixel box displacement projects to about 0.032 m before TF, and oblique
views can shift both depth and box center. Earlier duplicate audits found
opposite-view radial bias and 0.49–0.54 m lateral residuals on distant
fragments with small depth MAD. Without raw RGB-D and independent pose truth
on the full runs, the separate contributions of occlusion, foreground
selection and AMCL error cannot be measured. Existing depth-quality and
depth-confidence weighting modestly improved several replay RMSE results
and removed one seed-456 duplicate, but both created a duplicate in the
seed-42 refined capture and slightly worsened the seed-123 suppression
capture’s RMSE. Uniform updates are retained.

Reproduce the offline comparisons after sourcing the project overlay. The
bounds below come from the course Nav2 raster. Only the evaluator reads the
population manifests.

```bash
runs=.cse180-runtime/runs
out=$(mktemp -d "$PWD/$runs/demo-replay.XXXXXX")
for input in "$runs"/seed*.observations "$runs"/pilot-experimental.observations; do
  name=$(basename "$input" .observations)
  common=(evidence 5 uniform 2 --surface-to-center .31     --revisable-fragments 5 --single-view-max-depth 8)
  ros2 run search search_replay "$input" "${common[@]}" --explain     > "$out/$name-experimental.log"
  ros2 run search search_replay "$input" "${common[@]}" --explain     --map-bounds -15.1 -25 0 30.1799993254 50.2199988782     --single-view-max-height 3 > "$out/$name-demo.log"
  if [[ "$name" == seed* ]]; then
    seed=${name#seed}
    seed=${seed%%-*}
    for profile in experimental demo; do
      for gate in .5 1.0; do
        python3 tools/evaluate_run.py "$out/$name-$profile.log" --gate "$gate"           --ground-truth ".cse180-runtime/populations/seed-$seed-n12.json"           --output "$out/$name-$profile-$gate.json"
      done
    done
  fi
done
```

## Verification

Built both packages in Docker container `a2795dfc1d74` with the final
waypoints. Colcon reported 51 tests, zero errors, zero failures and one
existing skip. The detector linter emitted its existing fork-safety
warnings. The installed C++ replay reproduced all six local replay reports
byte for byte.

| Two-stop pilot check | Stops / headings | Fresh frames / heading timeouts | Sim / wall (s) | Return |
| --- | ---: | ---: | ---: | --- |
| Initial check | 2 / 9 | 42 / 0 | 105.90 / 106.38 | Harness capped the run during return |
| Retry | 2 / 9 | 41 / 0 | 98.39 / 99.00 | Succeeded, 0.036 m from retry start |

The first harness capped the run at 110 wall seconds from launch and sent
SIGINT to both the launch process and its children. It canceled the return
goal and interrupted detector shutdown. The retry used a longer harness
deadline, which allowed the return to complete, and signaled the launch
process alone. Both project nodes then exited cleanly. The retry saved
the robot’s localized pose after the initial cancellation and used that
pose for its return.

The retry spent 22.596 simulated seconds navigating to stops, 11.667
spinning, 1.866 settling, 12.681 observing and 48.018 on its return, plus
dispatch and drain. Mean dwell was 1.41 s/heading. The worker and 5 Hz cap
were verified through ROS parameters. The retry had zero failed actions,
depth-sync failures, TF failures or queue drops. The two-stop return
cost reflects an early end to the route, while the full plan ends close
to the reference start. The full practice-world result appears below.

- [Successful practice smoke log](../.cse180-runtime/runs/demo-optimized-smoke.8lnxlemx/search.log)
- [Interrupted practice smoke log](../.cse180-runtime/runs/demo-optimized-smoke.p36swkx4/search.log)
- [Candidate planning metrics](../.cse180-runtime/demo-redesign.6AFd94/plans-targeted.json)
- [Randomized and pilot replay metrics](../.cse180-runtime/demo-redesign.6AFd94/replay-results.json)

## Final practice-world validation

The optimized live run completed all 27 waypoints and 128 headings, with
zero navigation failures, observation timeouts, depth-sync failures or TF
failures. It returned within 0.103 m of the saved start. The measured result
was **915.36 s simulated (15:15.36)** and **927.03 s wall (15:27.03)**.
That is 410.36 simulated seconds faster than the earlier experimental run
on the same practice world, a 31.0% reduction. The measured time was 27.60 s
above the route estimate. The supplied practice validation matched all three
people within 0.50 m, with one duplicate and no isolated false positives.
[Full live log](../.cse180-runtime/runs/pilot-optimized-full.log)

The rebuilt C++ replay reproduced all four terminal IDs, coordinates at
live log precision, and supporting counts from 500 localized observations
in 488 frames. Track 4 had 235 observations over 284.20 simulated seconds,
225 qualified votes and two independent bearing groups. Its median selected
depth was 6.25 m. Track 18 had 18 observations in two bursts over 20.0 s,
13 qualified votes and one bearing group. Its median depth was 13.47 m,
median selected depth MAD was 0.032 m, and the median box width was 11.0 px.
The first box reached within one pixel of the right image edge. Projected heights of 1.66–1.75 m
and in-bounds coordinates passed the optimized geometry checks.

The first corrected observation assigned to track 18 landed 1.643 m from
track 4’s then-current mean, outside the 0.60 m association gate. Prefix
replay first confirmed track 18 at acquisition time 3556.401 s. Eight votes
passed the ordinary consistency check by then. The latest qualified camera
position was 0.767 m from an earlier one, which satisfied the tracker’s
0.75 m camera displacement test for a second view even as the bearing
changed by less than 1°. Every selected depth was above the 8 m single-view
cutoff. The latest vote was 0.249 m from the track mean, so it counted
toward ordinary confirmation with multiple views. The two tracks shared
no image stamps or reliable distinct-box co-detections. The final separation
was 0.969 m, chiefly lateral from track 18’s cameras. A consistent lateral
projection error is compatible with the recorded evidence. The recordings
do not separate image-box, depth and pose errors.

Both suppression versions retained track 18. Its 0.969 m separation from
track 4 exceeded V1’s 0.80 m radius and V2’s 0.906 m effective radius
computed from the qualified boxes. The final V2 qualified support ratio was
13/225 and the paired ranges differed by a median of 0.037 m. The distance
test excluded the pair before the support and lateral checks could apply.

| Recording | Optimized FP / duplicates | With V1 | With V2 |
| --- | ---: | ---: | ---: |
| Pilot, optimized | 1 / 1 | 1 / 1 | 1 / 1 |
| Seed 42, refined collection | 0 / 0 | 0 / 0 | 0 / 0 |
| Seed 42, experimental collection | 2 / 2 | 0 / 0 | 0 / 0 |
| Seed 123, experimental collection | 3 / 3 | 0 / 0 | 0 / 0 |
| Seed 123, suppression V1 collection | 4 / 3 | 4 / 3 | 1 / 0 |
| Seed 456, suppression V2 collection | 3 / 2 | 3 / 2 | 3 / 2 |

All five randomized captures retained 12/12 matches at 0.50 m and identical
matched coordinates under both policies. The randomized duplicate column uses
the 1.00 m audit gate. The earlier pilot experimental capture retained its three
true tracks with both policies, and the optimized geometry checks still kept
its isolated false positive tentative. All eight controlled playback cases
had identical terminal reports under the three policies, including the
0.35 m pair, brief and clipped views, and the existing synthetic-fixture
misses.

Use **`bash tools/warehouse.sh full profile:=demo_optimized`** for the demo.
Neither suppression policy resolved the current pilot duplicate, and the
randomized improvements are replay results. The practice-tested profile
remains the recommendation. No separate suppression profile or runtime
changes were made. The container rebuild and regression suite reported 51
tests, zero errors or failures and one existing skip. The installed replay
matched the complete offline comparison, and launch argument discovery passed.

To replay the pilot with each policy from a sourced project overlay:

```bash
run=.cse180-runtime/runs
out=$(mktemp -d "$PWD/$run/demo-pilot-replay.XXXXXX")
for mode in evidence suppression suppression_v2; do
  ros2 run search search_replay "$run/pilot-optimized.observations" "$mode" 5 uniform 2 \
    --surface-to-center .31 --revisable-fragments 5 --single-view-max-depth 8 \
    --single-view-max-height 3 --map-bounds -15.1 -25 0 30.1799993254 50.2199988782 \
    --explain --trace > "$out/$mode.log"
done
```

- [Replay comparison with scores](../.cse180-runtime/runs/demo-final-replay.MRM4yD/comparison.json)
- [Track history calculations](../.cse180-runtime/runs/demo-final-replay.MRM4yD/history.txt)

## Run the profile

From the host, enter the existing container and work in the project directory.

```bash
docker exec -it a2795dfc1d74 bash
cd /MRTP/CSE180/src/CSE180_project
bash tools/warehouse.sh build
bash tools/warehouse.sh test
```

Use the already running practice simulation if available. For a fresh practice
session, run this in a separate container terminal.

```bash
source /opt/ros/jazzy/setup.bash
source /MRTP/MRTP/install/setup.bash
ros2 launch gazeboenvs tb4_warehouse.launch.py world:=/MRTP/MRTP/pilot_world.sdf
```

For the official world, use its supplied path in the same container. Shut
down the previous simulation before switching worlds.

```bash
source /opt/ros/jazzy/setup.bash
source /MRTP/MRTP/install/setup.bash
official_sdf=/absolute/container/path/to/supplied_world.sdf
ros2 launch gazeboenvs tb4_warehouse.launch.py world:="$official_sdf"
```

In the project terminal, run the same search command for either world.

```bash
cd /MRTP/CSE180/src/CSE180_project
mkdir -p .cse180-runtime/runs
run_dir=$(mktemp -d "$PWD/.cse180-runtime/runs/demo-optimized.XXXXXX")
set -o pipefail
bash tools/warehouse.sh full profile:=demo_optimized \
  "observation_log:=$run_dir/search.observations" \
  "merge_diagnostic_log:=$run_dir/search.merge.log" \
  2>&1 | tee "$run_dir/search.log"
```

`bash tools/warehouse.sh demo profile:=demo_optimized` limits the search to
the first two stops and returns to the saved pose. Stop the combined launch
with Ctrl-C after the final summary. The wrapper passes `use_sim_time:=true`
and starts only the project nodes. For a conservative full fallback, select
`profile:=experimental`. Select `profile:=original` for strict sequential
association. `profile:=suppression` and `profile:=suppression_v2` remain
available.

## Compliance

The C++ ROS package `search` still uses robust foreground depth from valid
box pixels, camera-info pinhole projection, stamped map TF2, MRTP Navigator,
hardcoded waypoints, Spin, singleton rejection, MarkerArray and final
coordinates with supporting counts. The pretrained Python detector still
publishes original-header `vision_msgs/msg/Detection2DArray`. Only the
detector is an operational Python processing node. The run returns to its
saved live pose. All development Python tools here run offline.

The experimental tracker’s batch association and post-frame consolidation
remain a potential interpretation concern. Both enforce the required 0.60 m
gate. The original profile retains literal sequential association. Course
launch commands select the world independently. The hardcoded geometry
assumes the course warehouse layout and map frame. The search reads no SDF,
entity poses, population scripts, random seeds or population counts.

# Warehouse search runtime

## Recommendation

Use `profile:=tracking` on the original 39-stop route for the next full
warehouse validation. It retains the original search timing and isolates
the C++ tracking changes. Use `profile:=optimized` for a separate bounded
trial of two-frame adaptive dwell with full dwell on person boxes. The
final one-waypoint optimized run saved 3.18 simulated seconds and
completed all headings. It matched one of two confirmed estimates
within 0.5 m. The staged fixed run matched both. The current experiment does not
support promoting adaptive dwell, continuous sweeps, or a longer planning
radius to the reference full-survey configuration.

## What the baseline measured

The preserved 12-person run took 1321.39 s simulated and 1342.07 s wall.
It visited 39 stops, completed 180 headings, had zero navigation failures,
and returned within 0.114 m. Its 294.72 m reference route has 99.501%
modeled geometric coverage at a 5.8 m horizontal recognition radius.
The running launch used YOLO11n, 640-pixel inference, two CPU threads,
a 3 Hz wall-time cap, and 320 × 240 RGB images. The baseline detector
completed 3716 arrays, or 2.77 per wall second across the run.

The baseline fixed timing budgets 360 simulated seconds of observation
and 54 seconds of settling. Its wall log measures 18.66 s from return
dispatch to localization at the saved pose and 1.53 s from there to the
summary. The original log does not separate travel, navigation turns,
Spin, action overhead, or individual inference latencies. The baseline
log and waypoint header are preserved.

The new timing report prints simulated and wall seconds for
`navigate`, `rotate`, `settle`, `observe`, `action_dispatch`,
`return`, and `final_drain`. Dispatch measures submission through goal
acceptance. Navigation measures the complete NavigateToPose action wait,
including motion, controller behavior, endpoint yaw alignment and result
polling. It is an upper bound on pure translational time. Inference
overlaps motion and observation and should not be added to the sum.

| First-stop fixed run phase | Simulated seconds | Wall seconds |
| --- | ---: | ---: |
| Outbound NavigateToPose | 4.227 | 4.578 |
| Spin | 5.310 | 5.506 |
| Settling | 1.524 | 1.640 |
| Observation | 10.029 | 10.460 |
| Action dispatch | 0.012 | 0.030 |
| Return NavigateToPose | 10.065 | 10.607 |
| Final perception drain | 1.389 | 1.538 |

## Observation and rotation

Adaptive dwell starts its acquisition window after settling, counts
unique acquisition stamps, and credits nonempty arrays after depth and
TF processing completes. Empty arrays count on receipt. The adaptive
profile waits at least 0.5 simulated seconds in blank sectors and targets
two fresh completed frames. A fresh frame with any detection box raises
the minimum to 2.0 s. Both cases are capped at 2.5 simulated seconds.
A separate wall
deadline handles a stalled simulation clock. A missed frame quota marks
the heading incomplete.

The experimental `partial` sweep chooses the shorter rotation direction
covering the planned sectors and includes 0.20 rad of trailing room.
`full` tests a continuous revolution. Both use the existing MRTP
Navigator Spin interface. The C++ node checks the optical forward yaw
from TF at each completed frame's acquisition stamp. A sector needs
the frame quota within 20° of its center and either a near-centered
sample or samples on both sides. This uses overlap within the 71.62°
camera FOV and limits the effect of samples near its edges. After a
bounded drain for in-flight frames, unobserved sectors fall back to
stationary headings. The node retains timestamp-specific localization
during both motion and stationary observation.

### First-waypoint experiments

All runs used the improved tracker, the existing live detector and
the original waypoint. The 1.5 s cap applied to the initial adaptive
and sweep comparisons. The two-frame follow-up used a 2.5 s cap.
Several short runs started from slightly different return poses.
The counts below describe this short route with a 0.5 m offline
association gate. They are not a measure of twelve-person survey recall.

| Scan | Sim / wall (s) | Headings | Motion-credited sectors | Offline matches / unmatched | Matched RMSE (m) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Fixed 2.0 s | 32.56 / 34.36 | 5/5 | — | 2 / 0 | 0.285 |
| Fixed 1.0 s | 27.36 / 29.00 | 5/5 | — | 2 / 0 | 0.451 |
| Fixed 0.75 s | 26.22 / 28.11 | 5/5 | — | 1 / 1 | 0.349 |
| Fixed 0.5 s | 25.31 / 26.55 | 5/5 | — | 2 / 0 | 0.458 |
| Adaptive, 2 frames | 30.04 / 31.87 | 2/5 | — | 2 / 0 | 0.377 |
| Adaptive, 3 frames | 30.85 / 32.59 | 0/5 | — | 2 / 0 | 0.306 |
| Adaptive, 4 frames | 30.00 / 31.82 | 0/5 | — | 2 / 0 | 0.426 |
| Partial, 3 frames | 37.69 / 40.72 | 0/5 | 0 | 0 / 3 | — |
| Full, 3 frames | 38.62 / 40.53 | 2/5 | 0 | 2 / 0 | 0.341 |
| Adaptive, 2 frames, 2.5 s cap | 29.27 / 31.11 | 5/5 | — | 0 / 1 | — |
| Partial, 2 frames, 2.5 s cap | 36.25 / 38.79 | 5/5 | 0 | 1 / 1 | 0.444 |

None of these short runs had a failed Nav2 action. Return errors were
0.031–0.105 m measured from the localized start of each run. The fixed
0.5, 0.75, 1.0 and 2.0 s windows received 1, 2, 5 and 15 total fresh
frames over five headings. The fixed columns mark a heading complete
when its timer ends. The adaptive columns require fresh completions.
Neither sweep earned a sector on this sample. Their final estimates
include observations from the sweep, stationary fallback, and navigation.
No unmatched estimate met the evaluator's duplicate definition under
the 0.5 m gate in these runs. Fragmentation across that gate and map
localization drift can contribute to the unmatched count.

The fixed and two-frame variants were then compared with the same map
staging goal. The fixed run took 33.71 s simulated and 35.10 s wall.
It matched both nearby estimates with 0.310 m RMSE. The adaptive run
took 29.21 s simulated and 30.33 s wall, with 5/5 headings and no
timeouts. It matched one of two estimates at 0.306 m error and returned
0.201 m from its saved start. This motivated retaining full dwell on
sectors with detected boxes in the final optimized profile.

With the longer minimum on boxes, the staged one-waypoint run took
30.53 s simulated and 31.58 s wall. It completed 5/5 headings with
14 fresh frames, no timeouts, no navigation failures, and a 0.038 m
return error. Observation fell from 9.99 to 6.85 simulated seconds.
At the 0.5 m gate, one of its two confirmed estimates matched with
0.337 m error. The other estimate stayed outside the gate.
Odometry recorded 12.67 s above 0.03 m/s and 15.23 s above 0.10 rad/s,
including 6.41 s when the robot translated and turned simultaneously.
These motion totals include the return and overlap.

## Detector throughput

The offline size/thread matrix ran the same unchanged YOLO weights and
confidence cutoff on 13 hand-labeled live RGB captures, with 26 timed
predictions per setting after warmup. The device was the existing ARM64
Docker VM with eleven logical CPUs visible. The live simulation and
other controlled tests contributed load, so absolute timings are local
and size comparisons are small-sample evidence.

| Input | 1 thread p50 / p95 (ms) | 2 threads p50 / p95 (ms) | 4 threads p50 / p95 (ms) | Near / far / cropped hits | Median IoU / confidence |
| --- | ---: | ---: | ---: | ---: | ---: |
| 320 | 1185 / 1334 | 368 / 465 | 443 / 546 | 4/4 · 0/4 · 3/3 | .926 / .880 |
| 416 | 1271 / 1446 | 442 / 568 | 615 / 926 | 4/4 · 2/4 · 2/3 | .923 / .875 |
| 480 | 1131 / 1276 | 565 / 622 | 976 / 1150 | 4/4 · 2/4 · 3/3 | .930 / .883 |
| 640 | 1451 / 2491 | 485 / 600 | 1100 / 1377 | 4/4 · 2/4 · 2/3 | .937 / .849 |

Here near means below 4 m, far means beyond 8 m, and cropped means
the camera boundary clips the person. The test scored boxes at IoU
0.5. A supplemental 5–8 m capture scored 1/3, 1/3, 2/3 and 3/3 in
ascending input-size order. Two controlled shelf-texture occlusions
covered part of the lower body at medium distance. All sizes scored
0/2 on them. These were synthetic masks over real Gazebo images.
The size matrix supports keeping 640 for the full validation.

The old single-threaded executor runs inference inside a timer callback.
Its image callback cannot run during inference, though best-effort
depth-one DDS delivery can still replace an unread image. The opt-in
worker owns one in-flight inference job. While it runs, the executor
keeps one replaceable pending RGB frame. The executor publishes completed
results, including empty arrays, with the input header and original-image
box coordinates. Metrics report inference, queue and acquisition-to-publish
latencies. The live search uses the existing detector unless the launch
opts into the worker.

The isolated ROS replay exercised 3, 5 and 8 Hz caps. In the first
pass, 640/two threads with the worker delivered 2.87, 3.12 and 3.37 Hz
at those caps. The 5 Hz worker at 480 delivered 3.62 Hz. Results are
completion rates, not camera rates. They exclude warmup.

In an alternating A/B repeat at 640, two threads and a 5 Hz cap,
the inline detector completed 1.25–1.37 Hz and ran 10–11 image
callbacks for 80 published frames. The worker completed 3.50 Hz and
ran 79–80 image callbacks. Median acquisition-to-publish latency was
721–802 ms inline and 310–320 ms in the worker. The paired worker
p95 latency was 436–535 ms. Queue age after callback was typically
higher with the worker because it receives messages while the prior
job runs. End-to-end age includes unread DDS time and is the more
useful freshness measure. PyTorch reported two threads from both
execution threads. Live search timing with the worker remains a
separate validation.

## Route candidates and speed limits

The optional planner objective estimates translation time on clearance-safe
paths, arrival and departure alignment, optimized heading order,
stationary observation budgets and action overhead. It chooses new
stops by marginal coverage per estimated insertion time, then performs
time-aware 2-opt on the safe distance tour. Placement uses the occupancy
map alone. Heading pruning keeps coverage at the requested target.
The figures and table use the same 0.32 m clearance with a 99.1% target.
The model assumes 0.39 m/s effective travel, 0.85 rad/s turns,
1.45 s of observation plus settling per heading, and 0.25 s per modeled
action. These are planning scenarios, not measured full-search times.

| Radius | Stops | Headings | Coverage | Distance | Modeled time | Route |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| 5.8 m | 43 | 180 | 99.100% | 271.32 m | 21.38 min | [Figure](figures/runtime_optimization/radius_5.8m_route.png) |
| 6.0 m | 42 | 166 | 99.101% | 270.16 m | 20.73 min | [Figure](figures/runtime_optimization/radius_6m_route.png) |
| 6.5 m | 36 | 156 | 99.100% | 271.22 m | 19.99 min | [Figure](figures/runtime_optimization/radius_6.5m_route.png) |
| 7.0 m | 35 | 144 | 99.100% | 277.77 m | 19.65 min | [Figure](figures/runtime_optimization/radius_7m_route.png) |
| 8.0 m | 30 | 126 | 99.101% | 254.40 m | 17.57 min | [Figure](figures/runtime_optimization/radius_8m_route.png) |

The 6.5 m candidate is hardcoded as `route_plan:=time65`. The
original plan remains the default. The controlled 8 m optical depth
result and the short RGB trials support further testing. Neither
establishes warehouse recognition throughout an 8 m horizontal radius.
[Candidate comparison](figures/runtime_optimization/radius_comparison.png)

Live limits and course configuration agree on a 0.50 m/s MPPI forward
cap, a 1.9 rad/s MPPI yaw cap, and a smoother cap of 0.50 m/s and
2.0 rad/s. The Spin behavior caps rotation at 1.0 rad/s. The smoother
uses linear acceleration/deceleration magnitudes of 2.5 m/s² and
angular magnitudes of 3.2 rad/s². Nav2's goal tolerances are 0.25 m
and 0.25 rad. Repeated short runs can drift when each run saves a new
start inside those tolerances. Tightening tolerances would change
endpoint behavior and needs its own comparison.

The installed Create3 drive model caps linear velocity at 0.50 m/s,
angular velocity at 2.0 rad/s, and linear acceleration at 2 m/s². The
one-waypoint speed trial requested 0.55 m/s in MPPI and the smoother,
1.15 rad/s for Spin, and modest acceleration increases. ROS accepted
the parameters. Odometry still peaked at 0.50 m/s and 1.00 rad/s
in both runs. The standard run took 33.71 s simulated and the raised-limit
run 32.96 s. Both completed 5/5 headings, with return offsets of 0.005
and 0.024 m. A single sub-second difference with unchanged observed
speed gives no basis for a faster profile. Neither confirmed estimate
in the raised-limit trial matched within 0.5 m. All live limits were restored.
An earlier two-waypoint fixed-timing check completed both stops and all
11 headings, then hit the harness return deadline before any speed changes.

On the original route, even continuous travel along all 294.72 m
at the 0.50 m/s cap would take 9.82 minutes before turns, observation,
braking or return alignment. The short adaptive trials saved 2.59–3.14 s
of observation over five headings. Applying those savings to all 180
headings would give about 20.1–20.5 simulated minutes if the other phases
stay at their baseline durations. A reliable
10–15 minute full survey remains unverified.

## Simulation wall time

The running GUI simulation reported an idle real-time factor near 0.997.
The first fixed 2 s short run achieved about 0.95 simulated seconds per
wall second. A full baseline ratio was 0.985. For a separate future
session, the course headless launch can omit both the Gazebo client
and RViz with `headless:=True use_rviz:=False`. Headless wall savings
depend on the host and physics settings. The benchmark used the running
server. It did not measure an accelerated physics configuration.

At 5 Hz cap with the worker, the isolated 10 Hz replay completed 3.12
frames per wall second and 20 Hz replay completed 3.50. Interpreting
the latter as a 2× simulated camera workload gives only about 1.75
completions per simulated second. Capture timestamps in that test use
wall time. This is a throughput illustration, separate from a real
accelerated Gazebo run. Adaptive dwell detects low frame counts and
reports sectors that hit the deadline.

## Commands, artifacts, and tests

Run these inside the MRTP container from the project root with a single
healthy warehouse and no other autonomous controller. Choose one search
profile per experiment. Use fresh logs and observation paths.

```bash
bash tools/warehouse.sh build
bash tools/warehouse.sh test
mkdir -p .cse180-runtime/runs

# Original tracker and original timing.
bash tools/warehouse.sh full profile:=original 2>&1 | tee .cse180-runtime/runs/original-repeat.log

# Improved tracker and original timing.
bash tools/warehouse.sh full profile:=tracking 2>&1 | tee .cse180-runtime/runs/tracking-validation.log

# Improved tracker and adaptive timing. Run the short check first.
bash tools/warehouse.sh demo profile:=optimized
# After the demo returns, stop its launch with Ctrl-C.
bash tools/warehouse.sh full profile:=optimized 2>&1 | tee .cse180-runtime/runs/adaptive-validation.log

# Separate experiments for route and detector speed.
bash tools/warehouse.sh demo profile:=optimized route_plan:=time65
bash tools/warehouse.sh demo profile:=tracking detector_inference_worker:=true \
  detector_max_inference_hz:=5.0 detector_metrics_topic:=/detector/runtime_metrics
```

`profile:=sweep` is the experimental partial sweep.
Pass `runtime_config:=/absolute/path/to/params.yaml` to select
`scan_mode: full` or adjust the dwell, settle and frame parameters.
The `detector_input_size`, `detector_cpu_threads`, `detector_max_inference_hz`,
`detector_inference_worker`, and `detector_metrics_topic` launch arguments
can be varied independently. `observation_log:=/absolute/path/to/new.log`
captures the raw C++ tracking inputs for offline replay.

```bash
source /opt/ros/jazzy/setup.bash
source /MRTP/MRTP/install/setup.bash
profile_root=.cse180-runtime/$(uname -m)-$(/usr/bin/python3 -c 'import sys; print(sys.implementation.cache_tag)')
python="$profile_root/venv/bin/python"
source "$profile_root/install/setup.bash"
bin="$(ros2 pkg prefix search)/lib/search"

"$python" tools/benchmark_search_runtime.py "$bin/search_node" \
  .cse180-runtime/runs/runtime-repeat --anchor 2.12 -21.30 1.57 fixed-2 adaptive-safe

"$python" tools/plan_search.py --map /opt/ros/jazzy/share/nav2_bringup/maps/warehouse.yaml \
  --radii 5.8 6.0 6.5 7.0 8.0 --goal 99.1 --prune-headings --time-objective --routes-only \
  --plans-dir .cse180-runtime/runs/runtime-plans --figures-dir .cse180-runtime/runs/runtime-figures

python3 tools/evaluate_run.py .cse180-runtime/runs/tracking-validation.log \
  --ground-truth .cse180-runtime/populations/seed-42-n12.json --gate .5
```

The benchmark tools and captured inputs are available under
`.cse180-runtime/runs/runtime-short`, `runtime-safe`, `runtime-anchor`,
`runtime-people`, `runtime-speed-base` and `runtime-speed-trial`.
The detector matrix used `benchmark_detector_runtime.py`.
`benchmark_detector_ros.py` replays RGB at controlled rates on an
unused nonzero ROS domain. `nav2_speed_profile.py` creates a separate
trial YAML from the existing course Nav2 YAML for a future Gazebo
launch with `params_file:=/absolute/path/to/trial.yaml`.

The C++ tests exercise stale and repeated stamps, frame quotas, minimum
and maximum dwell, short sweep direction, angular wrap and measured
sector coverage. The detector regression test exercises a busy worker
replacing a pending frame with the latest image. The earlier tracking
tests are included. The normal workspace build and test command reported
30 tests with zero failures and one existing skip. All four profile
command lines passed launch-argument inspection.

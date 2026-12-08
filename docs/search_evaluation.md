# Search evaluation

## Follow-up live suppression evaluation

The latest live seed-123 suppression run finished 39/39 waypoints and 180/180
headings in 1364.49 s of simulation time, with a successful return and zero
navigation, depth synchronization, TF or queue failures. It produced 16
confirmed, 21 tentative, zero suppressed and 26 consolidations. Both
experimental and suppression v1 reproduce the same terminal IDs, counts and
coordinates to the live log's precision from the same 1,470 observations.
The 1,143 replay frames contain accepted localizations. The live counter
also includes one nonempty frame with no accepted localization.

The offline 0.50 m score gate measures detection and localization. A separate
1.00 m evaluation audit labels the three latest excess IDs 1, 4 and 37
as duplicate candidates and 29 as the isolated false positive. The audit
gate is used only by the evaluator. Every row below has 12 true positives,
zero misses and 100% recall.

| Recording | Policy | Confirmed | FP / duplicate audit | Precision | F1 | Mean / RMSE / max XY (m) | Suppressed at end | Promotions / demotions |
| --- | --- | ---: | ---: | ---: | ---: | --- | ---: | ---: |
| Seed 42 experimental | Experimental | 14 | 2 / 2 | 85.7% | .923 | .1319 / .1475 / .2549 | 0 | 0 / 0 |
| Seed 42 experimental | Suppression v1 | 12 | 0 / 0 | 100% | 1 | .1319 / .1475 / .2549 | 2 | 0 / 1 |
| Seed 42 experimental | Suppression v2 | 12 | 0 / 0 | 100% | 1 | .1319 / .1475 / .2549 | 2 | 0 / 1 |
| Seed 123 experimental | Experimental | 15 | 3 / 3 | 80.0% | .889 | .1265 / .1390 / .2379 | 0 | 0 / 0 |
| Seed 123 experimental | Suppression v1 | 12 | 0 / 0 | 100% | 1 | .1265 / .1390 / .2379 | 3 | 1 / 1 |
| Seed 123 experimental | Suppression v2 | 12 | 0 / 0 | 100% | 1 | .1265 / .1390 / .2379 | 3 | 1 / 3 |
| Latest seed 123 | Experimental | 16 | 4 / 3 | 75.0% | .857 | .1444 / .1610 / .2730 | 0 | 0 / 0 |
| Latest seed 123 | Suppression v1 | 16 | 4 / 3 | 75.0% | .857 | .1444 / .1610 / .2730 | 0 | 2 / 1 |
| Latest seed 123 | Suppression v2 | 13 | 1 / 0 | 92.3% | .960 | .1444 / .1610 / .2730 | 3 | 1 / 6 |

### Threshold ablations and held-out comparisons

Using the latest stream, disabling only the absolute-support override
removed track 37. Widening only the fixed radius to 0.95 m removed track 1.
Applying both changes kept two false positives because track 4 still exceeded
the relative threshold. The bounded pixel-based rule adds directional
checks to control that extrapolation at short range and along the viewing ray.

Across the three recordings, a grid of 3/4/5/7 px and ratios 0.15/0.18/0.20
kept 12 TP in every case. Using only the two earlier captures to pick the
smallest successful pixel allowance and ratio gives 4 px / 0.15. Applied
to the latest stream, it removes one of the three duplicate candidates
and leaves three total FP. Using only the latest to choose the smallest
grid values that remove its three duplicate candidates gives 5 px / 0.18.
It produces 12/12 with zero FP when applied to either earlier recording.
At 7 px or a ratio of 0.20 there was no terminal gain over 5 px / 0.18.
These are retrospective recording holdouts. The two seed-123 streams
share the same population, and the newest stream motivated the rule.
A fresh population with close and occluded people remains the stronger
generalization check.

### Controlled evidence and compliance

All eight existing controlled captures have identical matched positions
and TP/FP/miss counts under experimental, suppression v1 and suppression v2.
They include the 0.35 m pair (2/0/1, with the pre-existing miss on the
third target), the evidence fixture with brief and occluded people (3/0/0),
stationary RGB-D (3/0/1), south plus clipped west and each short sequence
separately (each 1/0/0), and injected chairs under foreground and median
depth (0/0/0 and 0/1/0). Synthetic C++ regressions additionally cover a
110-versus-5 observation cluster including a partially visible person
0.35 m away, two-frame people at 0.65 m with fine pixel scale and 0.85 m
with clear radial separation, the cap at 1.20 m, and promotion after a
0.90 m lateral candidate obtains an independent bearing. Build and test
in the existing container completed with 49 reported tests, zero errors
or failures and one existing skip.

The prior compliance audit continues to apply to the ROS packages, detector,
RGB-D projection and timestamped TF2, Navigator, waypoints, Spin, simulation
time, return, and reporting. The new option adds a C++ report classification
based on existing camera and detection inputs. Association and consolidation
still use 0.60 m, singleton rejection is unchanged, and the runtime reads
no evaluation truth or map occupancy. Suppression statuses still drive the
live count, RViz markers and final list. No final-profile live validation
was performed. The existing batch assignment and consolidation
interpretation remains a potential compliance concern. The strict
`profile:=original` remains available if literal sequential association
is required.

### Reproduction and next live run

From `/MRTP/CSE180/src/CSE180_project` in the existing container:

```bash
source /opt/ros/jazzy/setup.bash
source /MRTP/MRTP/install/setup.bash
source .cse180-runtime/$(uname -m)-$(/usr/bin/python3 -c \
  'import sys; print(sys.implementation.cache_tag)')/install/setup.bash
run=.cse180-runtime/runs
out=$(mktemp -d "$run/suppression-v2-offline.XXXXXX")
for recording in seed42-experimental seed123-experimental seed123-suppression; do
  seed=${recording#seed}
  seed=${seed%%-*}
  for mode in evidence suppression suppression_v2; do
    ros2 run search search_replay "$run/$recording.observations" "$mode" 5 uniform 2 \
      --surface-to-center .31 --revisable-fragments 5 --single-view-max-depth 8 \
      --explain > "$out/$recording-$mode.log"
    for gate in .5 1.0; do
      python3 tools/evaluate_run.py "$out/$recording-$mode.log" --gate "$gate" \
        --ground-truth ".cse180-runtime/populations/seed-$seed-n12.json" \
        --output "$out/$recording-$mode-$gate.json"
    done
  done
done
```

For the grid, repeat `suppression_v2` with `--lateral-pixels 3|4|5|7` and
`--support-ratio .15|.18|.20` (one value per flag). Use `--nearby-support 1000`
and/or `--suppression-radius .95` in `suppression` for the fixed-rule
ablations. The captured comparison, including exact controlled metrics, is
in `.cse180-runtime/runs/suppression-v2-offline.9sBP81/comparisons.json`.

When ready for a live test against the running simulator:

```bash
cd /MRTP/CSE180/src/CSE180_project
out=$(mktemp -d "$PWD/.cse180-runtime/runs/live-suppression-v2.XXXXXX")
bash tools/warehouse.sh full profile:=suppression_v2 \
  observation_log:="$out/search.observations" \
  merge_diagnostic_log:="$out/search.merge.log" 2>&1 | tee "$out/search.log"
```

Use exported truth only after the run. Prioritize a new population that
includes close people with unequal support and partial occlusion.

## Seed-42 full-survey comparison

All three runs visited 39/39 waypoints, completed 180/180 headings and
reported zero navigation failures. The offline evaluator used the same
recorded 12-person population and a 0.50 m one-to-one matching gate.
That gate scores the results. The C++ association gate remains 0.60 m.

| Run | Confirmed / tentative | Matched / excess | Duplicates inside score gate | Precision / recall | XY RMSE | Sim / wall | Return offset |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Original | 35 / 15 | 12 / 23 | 8 | 34.3% / 100% | 0.172 m | 1321.39 / 1342.07 s | 0.114 m |
| Frame tracking | 24 / 18 | 12 / 12 | 1 | 50.0% / 100% | 0.191 m | 1319.79 / 1354.39 s | 0.051 m |
| Refined | 18 / 19 | 12 / 6 | 0 | 66.7% / 100% | 0.183 m | 1322.37 / 1358.56 s | 0.129 m |

The second run consolidated 15 tracks and reported 1221 localized
observations, compared with 1272 in the original. Duplicates within
the scoring gate are part of the excess column. An excess estimate
outside that gate may still be a fragment of a real person.
The refined run localized 1,136 observations, consolidated 16 tracks,
and reported zero depth synchronization or TF failures.
[Original map](figures/overcounting/original.png) ·
[Frame-tracking map](figures/overcounting/frame-tracking.png)

The confirmation sweep re-scores subsets of **terminal confirmed
records**. It cannot recreate the observation stream or account for
retired tracks. These are matched/confirmed counts at each cutoff.

| Minimum distinct observations | Original | Frame tracking |
| --- | ---: | ---: |
| 2 | 12 / 35 | 12 / 24 |
| 3 | 12 / 31 | 12 / 23 |
| 5 | 12 / 25 | 12 / 17 |
| 10 | 12 / 23 | 12 / 14 |
| 30 | 12 / 13 | 12 / 13 |
| 38 | 11 / 11 | 12 / 12 |

All 12 matched positions in the frame-tracking run remained identical
across the sweep. The original run missed a person at 38. Controlled
short-visibility tests also showed recall loss at fixed thresholds
of 5 and 10. The refined profile uses evidence-dependent confirmation.
[Remaining overcount and controlled trials](tracking_improvements.md#remaining-overcount-in-the-second-seed-42-survey)

Reproduce the count sweep and maps inside the MRTP container.

```bash
run=.cse180-runtime/runs
truth=.cse180-runtime/populations/seed-42-n12.json
map=/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.yaml
out="$run/overcount-reproduction"
mkdir -p "$out"
for stage in clean tracking; do
  python3 tools/evaluate_run.py "$run/randomized-seed42-n12-$stage.log" \
    --ground-truth "$truth" --gate .5 --sweep-counts 2 3 5 10 30 38 \
    --output "$out/$stage.json" --csv "$out/$stage.csv" \
    --map "$map" --plot "$out/$stage.png"
done
```

Testing used the existing Gazebo warehouse in the MRTP ROS 2 Jazzy
container. The replacement container mounted the course repository at
`/MRTP`, with the MRTP underlay in `/MRTP/MRTP/install` and the student
workspace in `/MRTP/CSE180`. The live camera info reported 320 × 240 and
`oakd_rgb_camera_optical_frame`. The live start was at the warehouse spawn.
The detector used the pinned YOLO11n checkpoint and the existing CPU
environment. Build and launch commands are in the [README](../README.md).

## Seed-42 offline tracker replay

The refined C++ replay reproduced all 18 confirmed IDs, all their
per-track observation counts, 19 tentative tracks and 16 retirements.
It read 1,136 observations from 852 images with at least one accepted
localization. The run had 853 nonempty detector arrays and one geometry
rejection. Coordinates agreed within 0.000498 m per axis, within the
0.000501 m tolerance for the live log's millimeter rounding and
replay's micrometer rounding. Terminal distances and maximum checked
anchor distances for the six pairs agreed within 0.000001 m.

At the official 0.50 m scoring gate, false positives count every
unmatched confirmed track, including duplicates inside the gate.
The separate 0.80 m audit associates each of the six refined excess
tracks with a matched person. Their errors to the corresponding model
origins span 0.522–0.750 m. The runtime association and current-center
consolidation gates are both 0.60 m.

| Configuration | Confirmed | TP | FP | Duplicates 0.50 / 0.80 m | Missed | Precision | Recall | F1 | Mean XY | RMSE | Max XY |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Refined live | 18 | 12 | 6 | 0 / 6 | 0 | .667 | 1.000 | .800 | .1623 m | .1830 m | .3151 m |
| Refined replay | 18 | 12 | 6 | 0 / 6 | 0 | .667 | 1.000 | .800 | .1623 m | .1830 m | .3156 m |
| Depth quality weighting | 19 | 12 | 7 | 1 / 7 | 0 | .632 | 1.000 | .774 | .1621 m | .1774 m | .2809 m |
| Depth and confidence weighting | 19 | 12 | 7 | 1 / 7 | 0 | .632 | 1.000 | .774 | .1630 m | .1773 m | .2791 m |
| Anchor revision only | 17 | 12 | 5 | 0 / 4 | 0 | .706 | 1.000 | .828 | .1713 m | .1876 m | .3156 m |
| Depth-dependent confirmation only | 13 | 12 | 1 | 0 / 1 | 0 | .923 | 1.000 | .960 | .1623 m | .1830 m | .3156 m |
| Surface correction only, 0.31 | 16 | 12 | 4 | 1 / 4 | 0 | .750 | 1.000 | .857 | .1353 m | .1570 m | .3043 m |
| Surface correction and anchor revision | 14 | 12 | 2 | 0 / 2 | 0 | .857 | 1.000 | .923 | .1388 m | .1570 m | .2913 m |
| Experimental, all three changes | 12 | 12 | 0 | 0 / 0 | 0 | 1.000 | 1.000 | 1.000 | .1388 m | .1570 m | .2913 m |

The experimental replay leaves 23 tentative tracks and consolidates
20. In the combined sweep, width fractions 0.25 and 0.30 give 13
confirmed, while 0.31, 0.32, 0.35 and 0.40 each give 12. The latter
four have XY RMSE between 0.157 and 0.159 m. At a width fraction of
0.31, single-view cutoffs from 7.5 to 10 m give the same seed-42
result. The controlled RGB-D recording distinguishes those cutoffs
and the real short-view recordings distinguish width fractions.
[Controlled results and duplicate histories](tracking_improvements.md#refined-run-duplicate-investigation)

### Reproduction and next live test

Run these offline commands inside the existing container. The analyzer
prints the sweep summary and writes full scores, replay parity checks,
the merge audit, and original-to-experimental observation destinations.

```bash
docker exec -it a574321b168c bash
cd /MRTP/CSE180/src/CSE180_project
run="$PWD/.cse180-runtime/runs"
truth="$PWD/.cse180-runtime/populations/seed-42-n12.json"
replay="$PWD/.cse180-runtime/aarch64-cpython-312/build/search/search_replay"
python3 tools/evaluate_run.py "$run/seed42-refined-full.log" --ground-truth "$truth" --gate .5
"$replay" "$run/seed42-refined.observations" evidence 5 uniform 2 --explain
"$replay" "$run/seed42-refined.observations" evidence 5 uniform 2 \
  --surface-to-center .31 --revisable-fragments 5 --single-view-max-depth 8 --explain
python3 tools/analyze_tracking_replay.py "$replay" \
  --output "$run/duplicate-replay/report.json" --figures docs/figures/duplicate_replay
```

For the next authorized live run, verify that the existing simulator
has the recorded seed-42 population loaded and that the previous
search launch has exited. Use a new directory for the live logs. Score
at 0.50 m and compare route completion, recall, excess tracks and XY
error against the refined run. Retain both diagnostic logs for follow-up.
A subsequent independently seeded run is needed to measure generalization
on a different warehouse population.

```bash
cd /MRTP/CSE180/src/CSE180_project
run="$PWD/.cse180-runtime/runs"
truth="$PWD/.cse180-runtime/populations/seed-42-n12.json"
out=$(mktemp -d "$run/seed42-experimental.XXXXXX")
set -o pipefail
bash tools/warehouse.sh full profile:=experimental \
  observation_log:="$out/search.observations" \
  merge_diagnostic_log:="$out/search.merge.log" \
  2>&1 | tee "$out/search.log"
python3 tools/evaluate_run.py "$out/search.log" --ground-truth "$truth" --gate .5 \
  --output "$out/evaluation.json" --csv "$out/evaluation.csv"
```

## Build and tests

Both packages built in the temporary project overlay. All ten search C++
tests passed, covering clipping, depth filtering and median, projection,
calibration rejection, timestamp matching, track association and means,
singleton exclusion, repeated timestamps, and the map-height filter. The detector test suite had
four passes and one pre-existing copyright skip. Colcon reported zero
errors or failures.

## Perception startup and autonomous smoke test

In the stationary perception-only run, the search node counted 50
detector arrays by its 20 s status report. All were empty at the spawn,
which had no person in view. The project search process exited cleanly
on SIGINT.

The autonomous run used the first two stops of the final plan. It visited
`(2.225, −19.225)` and `(3.275, −13.975)`, completed all 11 observation
headings and successfully returned to the recorded start
`(2.120, −21.300, yaw 1.570)`. The reported horizontal return offset was
0.049 m. The node logged 104.66 s simulated and 107.38 s wall time
from first dispatch through the final drain, zero failed actions and zero
incomplete stops. The perception executor continued receiving detection
arrays throughout the run. No boxes were reported in the two-stop route.
The standalone detector from the prior check overlapped part of this
smoke run until it was stopped, so the smoke run's detection-array
count is unsuitable for throughput analysis.

The final executable was also tested through `full_search.launch.py` with
`waypoint_limit:=1` and a single detector. It received 99 background arrays,
visited the first stop, observed all five headings, and returned from the
actual saved pose `(2.078, −21.307, yaw 1.754)` with 0.046 m horizontal
offset and no failed actions. It took 33.97 s simulated and 34.83 s wall.
Live ROS parameter queries showed `use_sim_time=true` on the detector,
search node, and Navigator.

## Localization trial method

The live ground truth was read with Gazebo in the same simulation instance.

~~~bash
gz model -m 'Person 1 - Standing' -p
gz model -m 'Person 2 - Walking' -p
~~~

The current map-aligned Gazebo model origins were `(1.000, −1.000, 0)`
and `(−12.000, 15.000, 0)`. For localization testing, run perception
only and use separate Nav2 goals to position the camera near the centered
views from the detector trials. This is an evaluation procedure. The
survey waypoint optimizer and C++ runtime do not consume those poses.
Read the map-frame sphere centers and counts from `/found_people` after
the robot settles. Associate confirmed tracks to model origins by
maximizing the number of distinct pairs inside a 1.0 m horizontal gate,
then minimizing total Euclidean error. The gate tolerates model surface
and localization offsets and is independent of the runtime 0.6 m merge
radius. Additional confirmed estimates near a matched model count as
duplicate tracks. Other unmatched confirmed estimates are false positives.
Report unmatched models as misses for the tested run.

The estimates represent visible body surfaces at the center of image
boxes. The model reference is its origin on the floor. Report horizontal
error and observation counts, and retain estimated Z for interpretation.

### Reproduction

With the detector running and the search node in perception-only mode,
send the evaluation goals one at a time. Run the marker check from the
README once the robot has observed from each pose. Use an exclusive
Nav2 session for the evaluation and wait for each goal result.

~~~bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 3.95, y: -0.98}, orientation: {z: 1.0, w: 0.0}}}}'
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: -12.02, y: 18.16}, orientation: {z: -0.7006, w: 0.7135}}}}'
~~~

### Initial result

Both evaluation goals succeeded. The marker snapshot at the second pose
had three confirmed tracks and no tentative tracks. The two matched
people and the unmatched track gave zero misses, zero duplicate confirmed
tracks, and one false positive in this targeted trial.

| Track | Model origin (x, y) m | Estimate (x, y, z) m | Observations | Horizontal error |
|---|---|---|---:|---:|
| 1, Standing | (1.00, −1.00) | (0.942, −0.917, 0.878) | 45 | 0.102 m |
| 2, Walking | (−12.00, 15.00) | (−11.553, 15.245, 0.820) | 61 | 0.509 m |
| 0, unmatched | — | (−7.340, −0.241, 2.466) | 2 | — |

The search timer reported 100 nonempty detection arrays processed with
exact depth and timestamped TF at the status update nearest the second
snapshot, with zero depth synchronization, TF, input, or queue failures.
The snapshot and status timer are asynchronous. RViz subscribed with
reliable, transient-local QoS and rendered the standing and spurious tracks
during the move between evaluation poses.

The two observations of the false track both reconstructed to about 2.466 m
above the floor. This motivated the final geometry gate at 2.3 m and a
regression test. Errors in the other two tracks can include AMCL bias,
person-pose/model-origin differences, clothing surface depth, box
placement, and motion-dependent sampling.

### Repeat with the geometry gate

The same two Nav2 evaluation goals succeeded with the height filter
enabled. The marker snapshot at the second view contained the following
two estimates. The one-to-one match gave zero misses, false positives, or
duplicate confirmed tracks at that snapshot. There were no tentative
tracks at that time.

| Track | Model origin (x, y) m | Estimate (x, y, z) m | Observations | Horizontal error |
|---|---|---|---:|---:|
| 0, Standing | (1.00, −1.00) | (0.903, −0.872, 0.897) | 32 | 0.160 m |
| 1, Walking | (−12.00, 15.00) | (−11.697, 15.320, 0.820) | 60 | 0.441 m |

The nearest log sample recorded 91 exact matches for 91 nonempty arrays,
85 observations accepted for localization, and six points rejected by
the height check. It recorded zero depth synchronization, TF, input, or
queue failures. These counters are sampled separately from the marker
echo. A check with the TF listener on the final perception executor also
confirmed the walking person from the same detector stream while the
robot was moving and then stationary. Two green markers rendered in the
installed overhead display at the second pose. [RViz capture](figures/localization_rviz.png)

Nav2 subsequently returned the robot to the spawn area. The last
perception report before shutdown showed 183 exact matches for the 183
nonempty arrays, 177 accepted localizations, and six height rejections.
It still showed two confirmed tracks and one additional tentative track,
which did not count toward the confirmed results. All synchronization,
TF, input, and queue failure counts stayed at zero.

## Persistent workspace and full-route attempt

The detector's tested CPU Python packages were seeded into a new venv
in the bind mount, the model checksum was verified, and both packages
were rebuilt there so the installed entry points reference the persistent
interpreter. The rebuilt packages passed ten C++ cases and four detector
checks, with the existing copyright skip. A fresh disposable container
using the same image and mount, with networking disabled, reused the
environment and overlay and started both nodes. Colcon discovered only
`detector` and `search`. In a repeated offline check, signaling only
the launch process shut down both child nodes cleanly. The isolated
container had no navigation targets.

A full 39-waypoint run was started in the existing warehouse on December 6,
2026, from the live pose `(2.061, −21.342, yaw 1.968)`. It uses the same
previously verified executable while the persistent overlay is prepared.
The live trace is in `.cse180-runtime/runs/full-warehouse.log`, with a
one-hour wall limit. An offline collector waits for the terminal summary
and writes `.cse180-runtime/runs/full-warehouse.result.json`. The JSON
records the visited stop IDs, heading counts, failed stops, measured
duration, return offset, and confirmed positions and errors when available.
The two live Gazebo origins were verified before offline association.
Use the parser in the [README](../README.md) to read an interim snapshot.
Full-route time and return accuracy come from the terminal summary only.

At the last interactive check, waypoints 1–11 had all been reached and
all 50 scheduled headings at those stops had finished. No failed stop or
navigation action had been logged. The standing person's live confirmed
marker was `(1.153, −0.917, 1.378)` m with three observations and
0.174 m horizontal error. This is an interim estimate, and the second
person's status, final localization errors, and return accuracy remain
pending until the rest of the route runs.

## Two-seed secondary-suppression evaluation

This section supersedes the interim note immediately above.  The historical
`full-warehouse.log` did finish 39/39 waypoints and 180/180 headings and
returned to its saved start.  The two newer experimental searches supplied for
this investigation also completed 39/39 and 180/180.  No new live search was
launched for suppression; all suppression results below are offline replay.

### Before and after

The evaluator uses a 0.50 m ground-truth scoring gate.  That scoring gate is
independent of the runtime's unchanged 0.60 m observation association and
merge gates.  “Fragments” counts the audited 0.617–0.768 m secondary tracks;
the evaluator labels them unmatched false positives because they lie beyond
its 0.50 m gate.

| Seed / configuration | Confirmed | TP | FP / fragments | Missed | Precision | Recall | F1 | Mean XY | XY RMSE | Max XY | Suppressed | Promoted / demoted during replay |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 42 experimental replay | 14 | 12 | 2 / 2 | 0 | .857143 | 1.0 | .923077 | .131915 m | .147499 m | .254878 m | 0 | 0 / 0 |
| 42 suppression replay | 12 | 12 | 0 / 0 | 0 | 1.0 | 1.0 | 1.0 | .131915 m | .147499 m | .254878 m | 2 | 0 / 1 |
| 123 experimental replay | 15 | 12 | 3 / 3 | 0 | .800000 | 1.0 | .888889 | .126498 m | .139037 m | .237944 m | 0 | 0 / 0 |
| 123 suppression replay | 12 | 12 | 0 / 0 | 0 | 1.0 | 1.0 | 1.0 | .126498 m | .139037 m | .237944 m | 3 | 1 / 1 |

The confirmed track coordinates are byte-for-byte the same replay values
before and after classification.  Suppression therefore changes neither mean
error nor RMSE.  Live-log metrics differ by at most 0.0004 m because live
terminal coordinates have three decimals and replay prints six.  The selected
configuration suppresses tracks 21 and 34 for seed 42 and tracks 34, 42 and 50
for seed 123.  Final diagnostics name their influencing tracks and evidence.

Choosing only the smallest seed-42-successful radius (0.70 m) leaves the
0.768 m seed-123 fragment, while the selected 0.80 m configuration succeeds on
both.  Conversely, the seed-123 selection produces the seed-42 target result.
This is limited two-population cross-validation, not proof of live
generalization.

### Global observation-count baseline

A retrospective global requirement of 15 total observations also keeps all 12
matched people and removes all five fragments in these two recordings.  Its
precision, recall, F1 and localization rows therefore equal suppression here.
It is not the runtime choice: the controlled suite confirms a high-quality
isolated person after two frames and a partially occluded nearby person after
five reliable co-detections.  A global 15-count filter would reject both,
whereas contextual suppression reports both.

### Controlled recall protection

All cases below run the production C++ `TrackStore`; no ground truth or
expected count enters the tracker.

| Scenario | Result |
| --- | --- |
| One person producing clusters 0.75 m apart | Three-observation, one-direction secondary suppressed; all evidence retained |
| Initially suppressed candidate gains an orthogonal view | Promoted immediately with `independent_bearings` reason |
| Few-observation partially occluded person beside 103-observation person | Five observations remain confirmed through five reliable simultaneous distinct-box frames |
| Nearby tracks with unequal but comparable support | 20 versus 10 qualified observations remain confirmed by relative support |
| Brief isolated person | Two strong observations remain confirmed because there is no established neighbor |
| Two people visible from different directions | Weak candidate promotes when the second qualified 35-degree bearing arrives |
| Three-person cluster at 0.00, 0.35 and 0.75 m | All three remain confirmed after repeated distinct-box frames |
| Candidate confirmed before a stronger neighbor develops | Recomputed state demotes it; later evidence can still promote it |
| Suppressed middle track near a third candidate | Middle track cannot suppress the third; no cascade |

The suite also retains the earlier opposed-surface, 0.35 m nearby-person,
frame assignment, merge-anchor, repeated-timestamp, depth, confirmation and
marker-deletion cases.  Final container result: 46 tests, 0 errors, 0 failures
and one existing detector copyright skip.  Detector tests emit 11 fork-safety
warnings from the multithreaded test process; they are warnings, not failures.

### Exact offline commands

Run these in the existing ROS Jazzy container.  They do not start Gazebo or a
search.

```bash
cd /MRTP/CSE180/src/CSE180_project
source /opt/ros/jazzy/setup.bash
source /MRTP/MRTP/install/setup.bash
source .cse180-runtime/$(uname -m)-$(/usr/bin/python3 -c \
  'import sys; print(sys.implementation.cache_tag)')/install/setup.bash

for seed in 42 123; do
  ros2 run search search_replay \
    .cse180-runtime/runs/seed${seed}-experimental.observations \
    evidence 5 uniform 2 --surface-to-center .31 \
    --revisable-fragments 5 --single-view-max-depth 8 \
    > .cse180-runtime/runs/suppression-analysis/seed${seed}-experimental-replay.log

  ros2 run search search_replay \
    .cse180-runtime/runs/seed${seed}-experimental.observations \
    suppression 5 uniform 2 --surface-to-center .31 \
    --revisable-fragments 5 --single-view-max-depth 8 \
    --suppression-radius .8 --established-support 20 \
    --nearby-support 15 --support-ratio .15 --distinct-frames 2 \
    --independent-bearings 2 --bearing-separation-deg 35 --explain \
    > .cse180-runtime/runs/suppression-analysis/seed${seed}-suppression-replay.log

  python3 tools/evaluate_run.py \
    .cse180-runtime/runs/suppression-analysis/seed${seed}-suppression-replay.log \
    --ground-truth .cse180-runtime/populations/seed-${seed}-n12.json --gate .5 \
    --output .cse180-runtime/runs/suppression-analysis/seed${seed}-suppression-eval.json
done

bash tools/warehouse.sh build
bash tools/warehouse.sh test
```

The exact grid command is preserved as the `command` array in every row of
`.cse180-runtime/runs/suppression-analysis/parameter-sweep.json`; the generic
driver is `tools/sweep_suppression.py`.  It is a development-only Python
utility, uses exported truth only after replay, is not installed by either ROS
package and is not part of the operational solution.  Whether development
utilities may accompany the submitted package should be confirmed with the
instructor; excluding `tools/` does not affect runtime behavior.

### Next live validation command

Do not run this while another search owns Nav2.  It uses fresh filenames and
does not start or restart Gazebo.  The required simulator remains
`ros2 launch gazeboenvs tb4_warehouse.launch.py` in its existing session.

```bash
cd /MRTP/CSE180/src/CSE180_project
mkdir -p .cse180-runtime/runs/next-suppression
bash tools/warehouse.sh full profile:=suppression \
  observation_log:="$PWD/.cse180-runtime/runs/next-suppression/search.observations" \
  merge_diagnostic_log:="$PWD/.cse180-runtime/runs/next-suppression/search.merge.log" \
  2>&1 | tee .cse180-runtime/runs/next-suppression/search.log
```

### Assignment validation checklist

| Required scenario | Status and evidence | Remaining work |
| --- | --- | --- |
| Original warehouse, two default people | Live 39-waypoint `full-warehouse.log` completed and detected both | Overcount belonged to the historical profile; rerun with suppression if this exact scenario is required for final presentation |
| Both default people within about 0.5 m | Verified in the completed live run: best tracks are about 0.19 m and 0.13 m from `(1,-1)` and `(-12,15)` | Repeat live with final profile |
| Additional Fuel people | Verified live in seed 42 and seed 123, 12/12 matched in both | Final profile is replay-only |
| Partially hidden person | Controlled C++ partial-occlusion and real clipped-view captures pass | No dedicated final-profile full live occlusion run |
| Poorly covered area | Short-view/distant controlled captures and randomized full routes provide partial evidence | A named live placement in the poorest coverage cell remains outstanding |
| Random unknown populations | Two different live randomized populations completed with 100% recall; suppression replays both | Run a third unseen live population with final profile |
| Genuinely close people | C++ 0.35 m and three-person cluster tests pass | Final-profile live close-person experiment remains outstanding |

Offline replay is not claimed as live validation.

### Probabilistic estimation replay

The optimized practice and seed-789 captures reproduced 4 and 20 live reports.
Geometric viewpoint assessment reduced those totals to 3 and 17 with 3/3 and
13/13 one-to-one matches at 0.50 m. The assessment requires a change in
camera-to-person bearing and credits sufficient lateral displacement at smaller
angles. The strict angle-only trial missed a distant controlled person.

`demo_probabilistic` uses geometric viewpoint assessment and uniform position
updates on the optimized route. Covariance-weighted and correlation-aware
fusion are available as experiments. The subsequent live seed-789 run
completed 27 waypoints and 128 headings in 951.16 simulated seconds with
13/13 matches and 17 reports (76.47% precision). The follow-up
`demo_resolved` profile yielded 15 replay reports with the same 13 matches and
subsequently reproduced that result live in 954.62 simulated seconds. It is
the earlier live-validated fallback. `demo_uncertainty` subsequently
reported 13/13 with 13 tracks live on seed 789 and 12/12 with 14 tracks on
unseen seed 2026. It is the current demo choice.
[Estimation ablations](probabilistic_estimation.md) ·
[Systematic localization follow-up](systematic_localization.md) ·
[Confirmation pathway ablations](confirmation_pathways.md) ·
[Shared radial bias](radial_localization_bias.md)

### Final CSE180 compliance audit

| Assignment requirement | Implementation location | Status | Supporting evidence | Limitation / outstanding validation |
| --- | --- | --- | --- | --- |
| ROS 2 package `search`; operational search/localization/tracking in C++ | `search/package.xml`, `search/CMakeLists.txt`, `search/src/*.cpp` | Verified compliant | Container build and 39 C++ tests pass | ROS launch descriptions are Python orchestration, not processing nodes |
| Separate Python package `detector`; no new Python processing in search | `detector/`, `tools/sweep_suppression.py` | Verified compliant | Package metadata/build types; only detector exports a Python node | `tools/` is development-only and instructor permission for submission is uncertain |
| Correct package/build metadata | Both package manifests, `CMakeLists.txt`, `setup.py` | Verified compliant | Clean two-package colcon build; detector maintainer/license metadata corrected | The pre-existing detector copyright-header test remains intentionally skipped |
| All operational nodes use simulation time | Both launch files and `tools/warehouse.sh` | Verified compliant | Launch default and wrapper explicitly pass `use_sim_time:=true`; installed launch inspected | No new live launch performed |
| Required Gazebo launch compatibility | Project launches only detector/search against existing topics | Implemented but not fully validated | Two prior full searches ran against required warehouse; no simulator dependency changed | Final suppression profile not live-tested |
| MRTP Navigator, Nav2 and Spin; hardcoded route/timing; return to saved start | `search_node.cpp`, `waypoints.hpp`, `runtime_stationary.yaml` | Verified compliant | Two supplied runs: 39/39, 180/180, successful return; code still calls `Navigator::Spin` and saved-start navigation | Suppression live run outstanding |
| RGB pretrained person detector publishes stamped `Detection2DArray` with boxes/scores | `person_detector.py`, `messages.py` | Verified compliant | Detector tests; person-only class/filter; original header copied to array/detections; threshold remains 0.50 | Model reliability claims remain those already documented |
| C++ subscriptions to detections, depth and calibration; robust multi-pixel depth | `search_node.cpp:180-235`, `perception.cpp` | Verified compliant | Foreground/median depth tests and live exact-depth counters | Foreground selection remains heuristic |
| Pinhole camera projection and optical conventions/units | `perception.cpp:160-171`, `search_node.cpp:474-535` | Verified compliant | Projection/depth tests; documented 320×240 RGB8/32FC1 topics and intrinsics | No new sensor calibration run |
| TF2 at original acquisition timestamp | `search_node.cpp:501-503`, buffer/listener members | Verified compliant | Both live runs report zero TF failures; source uses detection header stamp/frame | Replay starts after localization and cannot retest TF |
| Mandatory 0.60 m new-observation association | `search_node.cpp:326-339`, `perception.cpp:add_frame` | Verified compliant | Startup rejects any gate other than 0.60; regression at 0.61 creates a track | Frame-level maximum matching is an assignment-consistent extension, but differs from unspecified sequential tie ordering |
| No merge outside 0.60 m | `assess_merge`, `tracking_suppression.yaml` | Verified compliant | Five 0.617–0.768 m pairs remain separate with `distance_gate`; tests cover anchors | Consolidation itself is an extension not explicitly required by the assignment |
| Frame assignment and post-frame consolidation extensions | `assign_frame`, `consolidate`; strict `profile:=original` fallback | Potential compliance concern | Every accepted edge/merge is still at most 0.60 m and tests enforce it | The assignment does not specify batch tie-breaking or later track-to-track consolidation; use `profile:=original` if the instructor requires only literal sequential association |
| Ignore singleton tracks | confirmation validation and `meets_confirmation` | Verified compliant | Constructor requires at least two; singleton regression remains tentative | None |
| Secondary radius is confirmation-only and reversible | `classify_all`, suppression config | Verified compliant | Coordinates/evidence unchanged; promotion/demotion/cascade tests; replay transitions | Final live marker transition not observed in RViz |
| Preserve genuinely distinct close people | simultaneous/bearing/relative/absolute overrides | Implemented but not fully validated | 0.35 m, partial occlusion, unequal support, different-view and cluster tests pass | Needs live close-person validation |
| Unknown arbitrary population; no runtime truth, seed, IDs or count | C++ `TrackStore` and config | Verified compliant | Code/config inspection; truth only enters offline tools | Two populations are limited evidence of generalization |
| Consistent count, RViz markers and final coordinates | `publish_markers`, `log_perception`, terminal loop | Implemented but not fully validated | All use `classify_all`; marker-update and deletion code/tests; replay outputs consistent | Live suppression marker demotion/promotion still unobserved |
| Diagnostics and observation preservation | observation log, merge/classification diagnostics, replay | Verified compliant | Final reason/evidence lines for all five; transition and promoted/demoted counters | Live logs require optional filenames |
| Presentation information retained | `system_exploration.md`, `search_implementation.md`, tracking/evaluation reports | Verified compliant | Topics, encodings, intrinsics, equations, frames, depth, Navigator, route, thresholds and limitations documented | Final presentation still must distinguish live results from replay |

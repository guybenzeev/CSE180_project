# Motion-dependent localization diagnostics

The historical outward radial error of approximately one metre did not
recur. The new experiment did reproduce a large transverse TF error
during turns in the return area. Substituting the Gazebo camera pose for
the same pixels and depths reduced the largest XY error from 0.766 m to
0.110 m. This establishes a pose contribution to that new excursion.
The cause of the historical radial error remains unresolved.

The detector, Gazebo, AMCL and Nav2 were already running. The detector had
one publisher and the lifecycle nodes were active. The tests used the
existing population, simulator and navigation configuration. Ground
truth was read by the offline analysis after motion ended.

## Archived reference captures

Gazebo recorded exactly the same constant physical pose throughout
archives A and B. Their errors were numerically identical. The resulting
poses establish that the requested heading change did not occur. Nav2
goal tolerance is a plausible explanation, since the archive does not
contain the goal and controller feedback.

| Archive | Actual base X, Y, yaw | Paired frames | Target observations | Median radial error TF / Gazebo |
| --- | --- | ---: | ---: | ---: |
| A | 2.0784, −20.8008, 1.5830 rad | 23 | 46 | +0.043 / −0.100 m |
| B | 2.0784, −20.8008, 1.5830 rad | 15 | 30 | +0.043 / −0.100 m |
| C | 4.7183, −23.3844, 2.0287 rad | 22 | 0 | — |

Archived C was about 0.31 m from the requested base position and 14.4°
short of its yaw. Both target torso centers project inside the image
near (159, 108) and (192, 106). Small silhouettes are visible among the
shelf posts at those locations. The raw detector arrays contain no
boxes. Apparent size and clutter are plausible contributors. There are
no archived pre-threshold scores to identify the exact rejection reason.
[Archived C image](../.cse180-runtime/runs/radial-C.IrpnZm/views/test_view/19274601000000-context.png)

## Executed motion trials

The main suite executed three passes in each slow and normal rotation
direction, three slow forward translations and three navigated return
passes. It used NavigateToPose for staging and return, explicit
collision-aware Nav2 Spin for normal turns, AssistedTeleop for slow turns,
and DriveOnHeading for 0.60 m translations. Slow turn commands were
0.15 rad/s. Actual median speed was 0.141 rad/s, with higher rates at
some transition boundaries. Normal Spin reached 0.940 rad/s, and the
controlled translations reached 0.122 m/s.

Recording began before the first move and ended after the last hold.
The native pose stream and synchronized snapshots yielded 1,118
pose-paired acquisitions over 267.2 simulated seconds, 1,424 target
observations and 605 frames with both targets matched. The MCAP bag
preserved 7,444 odometry messages, 242 AMCL poses, 15,379 dynamic TF
messages, the simulation clock and velocity topics. The raw snapshots
preserve the image, depth, boxes, calibration, and both map-to-optical
and base-to-optical transforms.

| Main-run hold | Actual stationary median X, Y, yaw | Planar offset from request | Both targets matched on stationary frames |
| --- | --- | ---: | ---: |
| A | 2.011, −20.944, 1.232 rad | 0.200 m | 20/20 |
| B | 2.011, −20.944, 1.762 rad | 0.200 m | 21/21 |
| C, return 1 | 4.697, −23.203, 2.108 rad | 0.135 m | 0/19 |
| C, return 2 | 4.716, −23.486, 2.209 rad | 0.416 m | 20/20 |
| C, return 3 | 4.757, −23.623, 2.188 rad | 0.554 m | 0/22 |

The new A and B headings were physically distinct and both targets
matched while the base remained at effectively the same XY. C is
viewpoint-sensitive. The first and third return holds matched one
target per stationary frame. The second matched both. The observed
position and heading offsets limit claims of exact replay of the
historical return exposure.

### Refined reference check

A short second run used slow collision-checked heading refinements from
settled TF estimates. Gazebo was used only to verify the achieved pose
after recording.

| Hold | Actual stationary median X, Y, yaw | Planar offset | Both targets matched |
| --- | --- | ---: | ---: |
| A | 2.100, −20.776, 1.339 rad | 0.019 m | 21/21 |
| B | 2.100, −20.776, 1.634 rad | 0.018 m | 21/21 |
| C requested yaw | 4.677, −23.281, 2.283 rad | 0.215 m | 0/21 |
| C alternative yaw | 4.677, −23.282, 2.456 rad | 0.216 m | 22/22 |

The refined A and B captures reproduce the intended viewpoints closely.
At C, an explicit 0.17 rad rotation at essentially the same base
position recovered both targets. The exact-yaw C capture remained a
visibility probe. This demonstrates sensitivity to the viewing angle,
with the precise source of the detector miss still unresolved.

The follow-up yielded 366 pose-paired acquisitions and 380 matched
observations. Its maximum outward TF radial error was 0.199 m and
Gazebo-based XY RMSE was 0.107 m. One final snapshot was unreadable after
recorder shutdown and was excluded by filename in the recovery summary.
The snapshots now publish atomically after compression. An interrupt
test retained 15 readable snapshots and no partial files. The remaining
366 frames paired with TF reconstruction from the bag. In the
follow-up one adjacent pair with identical RGB/depth hashes was labeled
moving by the centered velocity window at the end of a turn. The two
native poses were identical at the actual exposure stamps.

## Pose, timing and depth findings

Use the same crop-center pixel and selected depth with both camera
transforms. Bracket the image stamp with native Gazebo model poses no
more than 0.10 s apart. Match detections to target identities one-to-one
from the expected image bearings and box extents, with no gate on
measured depth or projected map error. Score valid localizations
against the person origins. A fixed Gazebo camera-to-target ray
defines positive outward radial error and the transverse component
for both projection methods.

| Measured motion | Target observations | Median radial TF / Gazebo | Transverse RMSE TF / Gazebo | XY RMSE TF / Gazebo |
| --- | ---: | ---: | ---: | ---: |
| Stationary | 699 | +0.091 / −0.093 m | 0.165 / 0.055 m | 0.203 / 0.109 m |
| Rotation | 351 | +0.117 / −0.096 m | 0.201 / 0.046 m | 0.234 / 0.107 m |
| Translation | 374 | +0.109 / −0.095 m | 0.163 / 0.051 m | 0.213 / 0.108 m |
| All | 1,424 | +0.100 / −0.094 m | — | 0.214 / 0.108 m |

Motion comes from centered 0.24 s Gazebo pose differences. Translation
starts at 0.04 m/s, and rotation at 0.08 rad/s when linear speed is below
that threshold. Using commanded phase labels instead, slow rotation,
normal rotation, slow translation and return navigation yielded
190, 54, 122 and 319 target observations. Their TF/Gazebo XY RMSE
values were 0.176/0.105 m, 0.203/0.106 m, 0.193/0.101 m and
0.184/0.112 m, respectively.

- **Pose discrepancy.** Camera XY disagreement was 0.220 m median,
  0.432 m at the 95th percentile and 0.597 m maximum. Full camera
  rotation disagreement was 0.855°, 2.684° and 5.442° at the same
  statistics. TF radial error correlated with camera XY discrepancy
  at +0.967, compared with −0.232 for linear speed, −0.016 for angular
  speed magnitude and −0.443 for viewing range. These are descriptive
  correlations over repeated views.
- **Largest observed excursion.** At 20137.002 simulated seconds the
  first person's 0.766 m XY error comprised +0.170 m radial and
  −0.747 m transverse error. The second person shared that displacement.
  Their frame mean error magnitude fell from 0.710 m with TF to
  0.109 m with Gazebo. Reconstructing the recorded TF chain from
  the bag matched the saved camera pose at 1,115 of 1,118 acquisitions,
  with maximum XY disagreement below 4e−14 m at matched stamps.
  At the largest excursion the reported map-to-odom rotation differed
  by −3.707° from the correction implied by Gazebo and the same odom
  pose. The new pose error is visible in the map/odometry relationship.
  The data cannot assign a specific internal AMCL cause.
- **Synchronization.** At zero native-pose offset, rotating samples
  had 0.107 m XY RMSE. Artificial offsets of ±100 ms produced
  0.351–0.366 m and ±300 ms produced 0.967–1.008 m. Translation RMSE
  was 0.104 m at zero and 0.110–0.137 m at ±100 ms. Zero offset was
  best on the tested grid. This provides evidence against a persistent
  offset of the tested sizes in these captures.
- **Repeated payloads.** Neither RGB nor depth payload hashes repeated
  in 696 adjacent frame pairs with measured motion. Both repeated in
  264 of 421 adjacent pairs with no measured motion. This is consistent
  with ordinary static scene repeats. The earlier full-survey summaries
  lacked raw payloads, so intermittent historical reuse remains
  unverified.
- **Depth and registration.** With independent pose, maximum XY error
  was 0.181 m and median radial error stayed close to −0.094 m in all
  motion categories, consistent with visible surface depth. The greatest
  outward TF radial error was +0.285 m during a slow translation.
  With Gazebo pose the same observation was −0.094 m. No matched
  observation approached the historical +0.85–1.04 m radial band.
  Unmatched or undetected views still limit the conclusions.

## Artifacts

The main trial is under `.cse180-runtime/runs/motion-dependent.CtjRuX/trial`.
Its analysis includes CSVs, a summary, the TF-chain audit and compressed
per-image reprojection data with selected foreground pixels. These
runtime artifacts are excluded from Git.

The refined capture and its recovered analysis are in
`.cse180-runtime/runs/motion-reference.Qx6j4T`.

- [Motion, pose discrepancy and error timeline](../.cse180-runtime/runs/motion-dependent.CtjRuX/analysis-trial/timeline.png)
- [Error distributions by measured phase](../.cse180-runtime/runs/motion-dependent.CtjRuX/analysis-trial/phase-errors.png)
- [Error relationships with speed, range and pose discrepancy](../.cse180-runtime/runs/motion-dependent.CtjRuX/analysis-trial/error-relationships.png)
- [Common displacement in paired detections](../.cse180-runtime/runs/motion-dependent.CtjRuX/analysis-trial/common-displacement.png)
- [Refined reference-check timeline](../.cse180-runtime/runs/motion-reference.Qx6j4T/analysis-recovered/timeline.png)

Docker verification passed eight offline diagnostics tests. Colcon
reported 64 tests, zero failures, and one existing skip. The operational
tracking code, route, thresholds, 0.60 m gates and profiles are unchanged.

## Reproduction

The runner performs only the targeted motion suite. With a manifest and
target names it automatically analyzes the capture after recording
processes have exited.

```bash
docker exec -it -w /MRTP/CSE180/src/CSE180_project a2795dfc1d74 bash
source /opt/ros/jazzy/setup.bash
source /MRTP/MRTP/install/setup.bash
abi=$(/usr/bin/python3 -c 'import sys; print(sys.implementation.cache_tag)')
platform=".cse180-runtime/$(uname -m)-$abi"
source "$platform/install/setup.bash"
out=$(mktemp -d "$PWD/.cse180-runtime/runs/motion-dependent.XXXXXX")
"$platform/venv/bin/python" tools/run_motion_diagnostics.py "$out/trial" --repeats 3 \
  --manifest docs/evaluation/practice-seed2026.json \
  --target cse180_test_person_2026_001 --target cse180_test_person_2026_005
```

Use `--references-only` for the shorter post-settle heading refinement.
To regenerate plots from a saved trial without moving the robot, choose
a fresh output directory.

```bash
"$platform/venv/bin/python" tools/analyze_motion_diagnostics.py "$out/trial" "$out/reanalysis" \
  --manifest docs/evaluation/practice-seed2026.json \
  --target cse180_test_person_2026_001 --target cse180_test_person_2026_005
"$platform/venv/bin/python" tools/analyze_motion_tf.py "$out/trial" "$out/reanalysis"
"$platform/venv/bin/python" -m unittest discover -s tools -p 'test_*diagnostics.py'
```

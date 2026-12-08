# Systematic localization after the seed-789 live validation

The live-validated `demo_probabilistic` implementation was checkpointed at
`a81837fb250cd2197700a9c9d785ab3862c7847b`, with the same source tree as
`1bfd8de`. The newest capture is `pilot-seed789-probabilistic-20261208-021012`.
Replay reproduced all 17 final IDs, coordinates at log precision and
observation counts from 1,902 localized boxes in 1,389 frames. All 13 people
matched within 0.50 m. The live run completed 27/27 waypoints and 128/128
headings, returned to start and reported zero navigation, TF, depth sync or
observation timeout failures in 951.16 simulated seconds.

## First confirmation and exact track membership

IDs below are acquisition time in simulated seconds and the zero-based
localized box ordinal at that acquisition. The original audit's
`independent_bearings` field counts greedy 35° groups. The actual confirmation
policy can use a pair at 25° or accept a smaller angle with lateral motion, so
the 35° count alone cannot explain the decision.

| Main / fragment | Final gap (m) | Observations | Depth / box width / selected MAD, medians | First confirmation (sim s) | Path / qualified votes | Decision pair (stamp:ordinal at optical depth) | Angle / lateral baseline |
| --- | ---: | ---: | --- | ---: | --- | --- | --- |
| 0 / 4 | 0.878 | 148 / 33 | 17.72 m / 7.70 px / 0.026 m | 8683.701 | Ordinary, lateral / 23 | 8628.600:0 at 16.96 m and 8683.500:1 at 8.88 m | 16.33° / 2.49 m |
| 0 / 47 | 0.833 | 148 / 43 | 11.87 m / 8.54 px / 0.015 m | 9414.000 | Ordinary, lateral / 21 | 9407.100:1 at 13.27 m and 9414.000:1 at 11.87 m | 5.36° / 1.19 m |
| 2 / 45 | 0.767 | 203 / 46 | 8.93 m / 17.97 px / 0.035 m | 9412.302 | Strong, lateral / 10 | 9407.601:0 at 10.64 m and 9412.302:0 at 9.16 m | 5.76° / 1.12 m |
| 10 / 41 | 0.617 | 178 / 20 | 9.32 m / 9.60 px / 0.037 m | 9404.601 | Ordinary, angular / 11 | 9218.502:0 at 10.85 m and 9404.601:0 at 6.75 m | 25.19° / 2.87 m |

The corresponding merge audit contains 100, 17, 16 and 37 checks in table
order. All 170 hit the 0.60 m Euclidean gate with zero shared timestamps
and zero simultaneous detection frames. The confirmation paths were based
on each track's own evidence. Matching sampled audit timestamps to the
full-search progress logs places track 4 during waypoint 3 and tracks 41,
45 and 47 during waypoint 24.

Ordinary votes require a score of at least 0.55, at least 25% selected
foreground support, selected MAD at most 0.18 m and distance to the current
mean at most 0.35 m. The existing low-and-short geometry veto also applies.
Strong votes require a score of at least 0.75, at least 50% support, MAD at
most 0.08 m and distance to the mean at most 0.22 m. The persistent path
uses the strong spatial and depth checks with a 0.65 score and five votes.
The separate single-view paths accept two strong or five persistent votes
at optical depth at most 8 m and projected height at most 3 m. Each of the
four first confirmations instead used two geometric witnesses.

`search_replay --trace` and the optional live merge audit now print
`confirmation_decision`, `confirmation_baseline` and `confirmation_vote`
records when a track becomes confirmed. The vote rows identify every
qualifying acquisition and mark the actual geometric witnesses. They
include depth, box width, confidence, sampled support, residual, bearing,
map covariance and cross-ray standard deviation. The live audit also
records ROS-time intervals for navigation, Spin, settling and observation.

## What the measurements say about bias

The most direct repeat is track 45 at (10.621, −4.369) and the earlier
optimized track 57 at (10.592, −4.357), approximately 0.031 m apart across
independent runs. Relative to the matched primary's offline truth, the
median raw radial residuals were +0.004 and +0.023 m. The signed cross-ray
residuals were +0.691 and +0.658 m. Surface-to-center correction moved the
medians to −0.202 and −0.155 m radially, with the same cross-ray direction.
An isotropic depth cutoff or a change to the existing radial correction
cannot account for this repeat. Removing the radial shift from replay
increased pooled position RMSE and retained the four latest unmatched
reports.

| Fragment | Offline origin outside detected box horizontally | Median distance beyond box, px | Median raw cross-ray residual (m) | Median radial residual raw → corrected (m) |
| --- | ---: | ---: | ---: | ---: |
| 4 | 33/33 | 12.26 | −0.90 | +0.02 → −0.18 |
| 47 | 43/43 | 10.16 | +0.74 | +0.16 → +0.01 |
| 45 | 46/46 | 10.36 | +0.69 | +0.00 → −0.20 |
| 41 | 20/20 | 5.61 | +0.35 | +0.08 → −0.04 |
| Earlier 57 | 38/38 | 8.98 | +0.66 | +0.02 → −0.16 |

These projections use the documented 320 × 240 level optical geometry and
recover the nominal acquisition heading from the logged map ray, intrinsics
and exact crop-center formula. They share the original map transform's
localization error. The result indicates a consistent disagreement between
the box and the expected physical center under that pose. A centroid within
the same box cannot reach the projected center at the same assumed pose.
Most fragment boxes did not touch an image edge. Occlusion inside the box,
a detector box on the wrong visible surface, depth/pixel inconsistency or
map-pose yaw bias all remain plausible. The low depth MAD and near-zero raw
radial bias on track 45 make random depth noise a poor explanation of its
cross-ray error.

The full runs contain depth summaries, boxes, projected points and camera
translations. They lack the original RGB-D arrays, selected pixels, complete
TF and independently referenced base poses. Two older synchronized captures
do contain raw arrays and exact TF. The offline foreground probe applied the
same depth-band support rules to the central box, projected every selected
pixel and took a coordinate-wise median in optical XYZ.

| Controlled view at the same person | Localized | Raw box RMSE | Raw foreground XYZ RMSE | Corrected box RMSE | Corrected foreground XYZ RMSE | Median pixel shift |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| South | 16 | 0.092 m | 0.101 m | 0.237 m | 0.243 m | −0.5 px |
| Clipped west | 12 | 0.246 m | 0.230 m | 0.240 m | 0.220 m | −2.5 px |

The centroid gave a small improvement on one view and a small regression on
the other. The surface shift similarly helped west and hurt south. The
existing position estimator remains the operational choice. A targeted
capture should use repeated stationary headings, the same headings during a
slow approach and Spin, then a clear side view of the same person. Record a
separate pose reference where possible. Compare the detector box with the RGB
silhouette, the selected depth band with depth across the silhouette, and each
projection under both pose sources.

Two staging references for that comparison are the estimated base poses
`(-1.68, -0.78, yaw 0.32)` and `(3.00, -0.24, yaw −0.03)` in map metres
and radians. The boxes supporting track 45 were centered near columns 308
and 269 at those respective poses. At each pose, capture both the original
heading and a heading that centers the person. This varies image position
while holding the aisle occlusion and translational geometry approximately
fixed. Then vary the physical viewpoint to test occlusion.

## Motion

The latest logs lack per-frame odometry or navigation action states. The table
uses adjacent detections no more than 0.65 s apart and reconstructs camera
yaw and base displacement using the documented 0.060 m camera offset.
Translation means at least 0.05 m/s. Rotation is at least 5°/s below that
translation threshold. Gaps or conflicting adjacent estimates are unknown.
These categories describe estimated motion, independently of action state.

| Track | Translating | Rotating | Stationary | Unknown | Depth trans. / stationary | Signed lateral error trans. / stationary |
| --- | ---: | ---: | ---: | ---: | --- | --- |
| 4 | 9 | 3 | 12 | 9 | 17.90 / 16.96 m | −0.86 / −1.16 m |
| 47 | 33 | 1 | 5 | 4 | 12.19 / 9.93 m | +0.79 / +0.49 m |
| 45 | 35 | 2 | 5 | 4 | 8.97 / 7.11 m | +0.72 / +0.52 m |
| 41 | 7 | 4 | 5 | 4 | 6.60 / 9.32 m | +0.23 / +0.35 m |
| Three unique primaries, pooled counts | 308 | 59 | 80 | 82 | — | — |

The fragments received 84/121 classified measurements while translating.
Their primaries received 308/447, also about 69%. Tracks 45 and 47 were
mostly observed while moving, but both had the signed error while stationary
as well. Track 4 had larger stationary error. Evidence supports retaining
navigation observations. Action intervals in future merge logs and
timestamped odometry in a diagnostic bag can distinguish motion from a
commanded action that paused or settled.

## Distance-aware corroboration

The 100 m value caps eligible optical depths in the localizer. Detection can
occur wherever a box is visible and passes detector criteria, and valid
localization also depends on depth support, intrinsics, TF and geometry.
The 5.8 m planning value describes preferred views rather than a range limit.
Confirmation is a separate decision. Under the calibrated 8 px nominal
uncertainty, the lateral scale is roughly 0.21 m at 5.8 m and 0.43 m at
12 m for this camera, before the clip allowance. Small boxes can be stable
in depth and still have insufficient lateral resolution.

The optional `demo_resolved` profile adds one check to small-angle lateral
corroboration. At least one witness must have projected cross-ray standard
deviation at most the existing 0.22 m strong consistency threshold. The
standard deviation is the square root of the observation covariance projected
onto the horizontal tangent to its ray, using the acquisition-time transform
at runtime and the documented legacy approximation for old captures. The
25° path, depth localization, strong single-view paths, actual supporting
counts and Euclidean gates stay as before. Wide-baseline distant views and
brief strong single-view observations remain eligible. Trials also tested a
two-sigma lateral baseline and a resolution requirement on all pairs.

## Validation

Each entry is matched / confirmed using one-to-one assignment within 0.50 m.
The nine full recordings include repeated populations. This makes the pooled
result a measure of replay repeatability, with a live generalization check
still needed for `demo_resolved`.

| Recording | Live-validated policy | Angle only | Two-sigma lateral | Resolved lateral | Resolution on all pairs | No surface shift | Geometry + Kalman | Geometry + grouped Kalman |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Practice experimental | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 |
| Practice optimized | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 |
| Seed 42 refined | 12/12 | 12/12 | 12/12 | 12/12 | 12/12 | 12/13 | 12/12 | 12/13 |
| Seed 42 experimental | 12/14 | 12/12 | 12/14 | 12/12 | 12/12 | 12/15 | 12/14 | 12/14 |
| Seed 123 experimental | 12/14 | 12/14 | 12/14 | 12/14 | 12/13 | 12/13 | 12/15 | 12/14 |
| Seed 123 suppression | 12/14 | 12/12 | 12/14 | 12/12 | 12/12 | 12/15 | 12/14 | 12/14 |
| Seed 456 suppression v2 | 12/15 | 12/14 | 12/14 | 12/14 | 12/14 | 12/15 | 12/14 | 12/14 |
| Seed 789 optimized | 13/17 | 13/14 | 13/17 | 13/14 | 13/14 | 13/17 | 13/17 | 13/18 |
| Seed 789 probabilistic, latest | 13/17 | 13/15 | 13/17 | 13/15 | 13/15 | 13/17 | 13/17 | 13/18 |

| Variant | Full-run unmatched | 1 m fragment audit / outside | Pooled precision / recall / F1 | Pooled XY RMSE | Total tracker time |
| --- | ---: | ---: | ---: | ---: | ---: |
| Live-validated policy | 17 | 14 / 3 | 84.40 / 100 / 91.54% | 0.1533 m | 999 ms |
| Angle only | 7 | 6 / 1 | 92.93 / 100 / 96.34% | 0.1533 m | 1008 ms |
| Two-sigma lateral | 16 | 13 / 3 | 85.19 / 100 / 92.00% | 0.1533 m | 1044 ms |
| Resolved lateral | 7 | 6 / 1 | 92.93 / 100 / 96.34% | 0.1533 m | 1091 ms |
| Resolution on all pairs | 6 | 5 / 1 | 93.88 / 100 / 96.84% | 0.1533 m | 1102 ms |
| No surface shift | 19 | 16 / 3 | 82.88 / 100 / 90.64% | 0.1871 m | 1055 ms |
| Geometry + Kalman | 17 | 15 / 2 | 84.40 / 100 / 91.54% | 0.1483 m | 976 ms |
| Geometry + grouped Kalman | 19 | 16 / 3 | 82.88 / 100 / 90.64% | 0.1542 m | 977 ms |

On the latest capture, resolved lateral corroboration kept tracks 4 and 47
tentative. Track 41 still qualified through the 25.19° pair. Track 45 first
confirmed later at 9419.301 s via two strong single-view observations as the
robot got closer. Those observations were acquired at 9417.900:0 and
9418.200:0 at 7.50 and 7.41 m. The new policy therefore addresses the reliability of
small-angle evidence. The recurring biased track needs additional sensor
evidence or a better localization model. Latest precision rose from 76.47%
to 86.67%, recall was 100% in both, and F1 rose from 86.67% to 92.86%. All
13 matched estimates had the same 0.1655 m RMSE and supporting coordinates.

Timing is the sum of three-run median tracker times in the existing Docker
container, including frame association and classification. The latest replay
took 238.6 ms with the live-validated policy and 274.4 ms with resolved lateral
corroboration, around 36 ms extra across 1,389 frames. This measures offline
tracker cost. The separate RGB-D, TF, detector and navigation costs are
outside the measurement.

Resolved lateral corroboration retained every matched person in all eight
controlled captures, including the distant and occluded fixture and the brief
clipped real view. Angle only missed one of three in the distant fixture.
The two synthetic baseline misses carried through. The close simultaneous
case retained its two 0.35 m-separated people, and regression tests covered
0.35–1.20 m pairs and unequal support. The new C++ tests exercise the
below-35° diagnostic distinction and confirm a distant person from wide
views even when both have high uncertainty. Colcon reported 60 tests, zero
failures, zero errors and one existing skip.

The assignment paths remain C++ in the existing ROS packages. The two existing
demo profiles retain their launch parameters and route. The `original` profile
retains strict sequential association. The optional profile uses the same detector
topics and timestamped projection, association and merge gates, marker
publishing, actual counts, simulator timing, Nav2 waypoint and Spin
sequence, and return to start. Runtime input is observation data only.
`demo_resolved` subsequently completed a live seed-789 run in 954.62
simulated seconds with 13/13 matches and 15 confirmed tracks. It is the
live-validated demo recommendation. The [confirmation follow-up](confirmation_pathways.md)
traces the two remaining fragments and evaluates `demo_uncertainty` in replay.

## Exact commands

The Docker commands below use the existing simulator. The replay and
build steps leave navigation and the population alone.

```bash
docker exec -w /MRTP/CSE180/src/CSE180_project a2795dfc1d74 \
  bash -c 'bash tools/warehouse.sh build && bash tools/warehouse.sh test'
docker exec -it -w /MRTP/CSE180/src/CSE180_project a2795dfc1d74 bash
```

Inside the container, use a fresh result directory.

```bash
source /opt/ros/jazzy/setup.bash
source /MRTP/MRTP/install/setup.bash
abi=$(/usr/bin/python3 -c 'import sys; print(sys.implementation.cache_tag)')
platform=".cse180-runtime/$(uname -m)-$abi"
source "$platform/install/setup.bash"
replay="$(ros2 pkg prefix search)/lib/search/search_replay"
runs=.cse180-runtime/runs
capture="$runs/pilot-seed789-probabilistic-20261208-021012.observations"
out=$(mktemp -d "$PWD/$runs/systematic-replay.XXXXXX")
python3 tools/evaluate_probabilistic.py "$replay" --seed789-recording "$capture" \
  --repetitions 3 > "$out/ablation.json"
for variant in angular_lateral resolved_lateral; do
  "$replay" "$capture" evidence 5 uniform 2 --viewpoints "$variant" \
    --surface-to-center .31 --revisable-fragments 5 --single-view-max-depth 8 \
    --single-view-max-height 3 --map-bounds -15.1 -25 0 30.1799993254 50.2199988782 \
    --legacy-image-size 320 240 --trace --explain > "$out/$variant.trace"
done
python3 tools/analyze_systematic_localization.py "$capture" "$out/angular_lateral.trace" \
  --merge-audit "${capture%.observations}.merge.log" \
  --pair 0 4 13.655 -2.545 --pair 0 47 13.655 -2.545 \
  --pair 2 45 10.715 -3.685 --pair 10 41 .965 4.085 > "$out/membership.json"
"$platform/venv/bin/python" tools/probe_foreground_center.py --truth -12 15 \
  "$runs/overcount-west/person_south" "$runs/overcount-west/person_west"
```

When gathering a controlled diagnostic sample, start the detector if needed
and run the recorder in a separate terminal. Position the robot for a short
capture, and stop the recorder with Ctrl+C. The output directory is new.
A passive smoke capture verified RGB, depth, detections, camera calibration,
TF, odometry, simulation clock and the available AMCL pose.

```bash
bash tools/warehouse.sh detector
```

```bash
out=$(mktemp -d "$PWD/.cse180-runtime/runs/targeted-rgbd.XXXXXX")
bash tools/warehouse.sh record-rgbd "$out/bag"
```

For a held-heading capture using the same synchronized NPZ format as the
foreground probe, run the following with the detector already running.

```bash
out=$(mktemp -d "$PWD/.cse180-runtime/runs/targeted-view.XXXXXX")
"$platform/venv/bin/python" tools/capture_tracking_views.py "$out/view" \
  --at-current held_heading --seconds 6
```

When a full live comparison is authorized, run against the already running
warehouse, using the manifest appropriate to its population.

```bash
set -o pipefail
out=$(mktemp -d "$PWD/.cse180-runtime/runs/resolved-live.XXXXXX")
bash tools/warehouse.sh full profile:=demo_resolved \
  observation_log:="$out/search.observations" merge_diagnostic_log:="$out/search.merge.log" \
  2>&1 | tee "$out/search.log"
python3 tools/evaluate_run.py "$out/search.log" --gate .50 \
  --ground-truth docs/evaluation/practice-seed789.json --output "$out/evaluation.json"
```

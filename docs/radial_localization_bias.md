# Shared radial localization bias in the unseen seed-2026 run

The live-validated `demo_uncertainty` source was checkpointed at
`83d1474312d37ded5ad6d5ac7c6af2c6c55c68b2`. The archived live seed-789 run
yielded 13/13 matches and 13 reports. The unseen seed-2026 run
`pilot-seed2026-uncertainty-20261208-060306` yielded 12/12 matches and
14 reports in 995.01 simulated seconds. It completed 27 waypoints and 128
headings with zero navigation, TF, depth synchronization or observation
timeout failures and returned within 0.020 m of its start.

C++ replay reproduced all 14 IDs, positions to live log precision and
supporting counts from 1,585 localized observations in 1,132 frames. The
[evaluation manifest](evaluation/practice-seed2026.json) includes the
three original practice people and nine spawned people. All 12 positions
matched read-only Gazebo model pose queries and the nine additions matched
the population utility's manifest.

## Confirmed findings

The radial sign below is positive when a point is farther from the camera
than the model origin along the observation ray. The transverse sign uses
the left-hand side of the horizontal ray as positive.

| Primary / fragment | Final separation | Fragment detections | First confirmation | Qualifying observations | Raw radial median (range) | Corrected radial median (range) | Raw transverse range |
| --- | ---: | ---: | --- | ---: | --- | --- | --- |
| 9 / 8 | 1.092 m | 20 | Ordinary lateral, 16166.100 s | 14 | +1.001 m (+0.850 to +1.043) | +1.150 m (+1.028 to +1.234) | −0.291 to +0.428 m |
| 10 / 51 | 1.276 m | 35 | Single persistent, 16144.902 s | 5 | +0.927 m (+0.871 to +0.942) | +1.096 m (+0.994 to +1.106) | +0.331 to +0.560 m |

All 89 logged merge checks for tracks 8 and 9 failed the 0.60 m distance
gate. Tracks 10 and 51 had no sampled pair rows in the 1.20 m audit neighborhood.
Their final 1.276 m separation exceeds the 0.60 m merge gate.

- Track 8's geometric witnesses were acquisition 16144.101 s, box ordinal 0
  during Spin, and 16166.100 s, ordinal 1 during return navigation. Their
  angular separation was 9.571623°, with a 1.328037 m lateral baseline
  and 3.531292 m translation. The first witness had 0.198 m transverse
  uncertainty, within the existing lateral corroboration limit. The 14
  ordinary votes fell into one covariance group, with a 0.324 m major-axis
  standard deviation. Its retained evidence included seven observe frames,
  three while settling, three during Spin and seven during navigation.
- Track 51 used five persistent votes over 1.101 s, three during Spin
  and two during observe. The acquisition seconds and ordinals were
  16143.801:0, 16144.101:1, 16144.401:1, 16144.701:0 and 16144.902:0.
  The measured viewing ranges were 7.05–7.09 m. The group had 0.281 m
  major-axis standard deviation and no independent-viewpoint witnesses.
  Its retained evidence included seven observe frames, five during Spin
  and 23 during navigation.

### Shared frames and comparison observations

Exact track membership revealed four common acquisitions. The same
camera transform is used by both detections in each row. The fit below is
the mean of the two raw map-coordinate errors. The final column is the
remaining error magnitude for either point after subtracting that mean.

| Acquisition (sim s) | Phase | Camera XY (m) | Common XY shift (m) | Error left after translation |
| --- | --- | --- | --- | ---: |
| 16144.101 | Spin | (2.077, −20.817) | (−0.656, +0.754) | 0.093 m |
| 16144.401 | Spin | (2.085, −20.814) | (−0.681, +0.761) | 0.097 m |
| 16147.401 | Spin | (2.125, −20.688) | (−0.440, +0.929) | 0.061 m |
| 16166.100 | Return navigation | (4.761, −23.111) | (−0.167, +1.070) | 0.032 m |

Each shared frame contained the two fragment detections and no matched
control. At the first two stamps the closest correctly localized primary
observations were from camera positions 4.89–4.92 m away. They had raw
radial errors of +0.011 and +0.029 m and transverse errors of +0.345 and
+0.283 m. At the return witness the closest matched observations came
from camera positions 1.38–1.41 m away. The data support comparison of
different views of the two people, with no correctly localized control
from the exact fragment poses. The four shared displacements are large
and vary in direction. A constant map-space translation or a universal
person-center offset would therefore be a poor correction.

### Depth, projection and visible model surface

- The selected pixels occupied 85–94% of the actual sampled region for
  track 8's qualifying votes and 71–88% for track 51's. Selected MAD was
  0.019–0.053 m and 0.020–0.044 m, respectively. The whole sampled
  region's median was only 0.003–0.011 m or 0.007–0.023 m farther in
  optical depth. Under the logged projection, replacing the selected
  band with the full-region median slightly **increases** the radial
  errors on these witnesses. A coherent background or wrong surface
  could still occupy most of a region.
- Recovered focal lengths from both projected dimensions were 221.765
  px for all localized observations. The logged ray derivative predicts
  horizontal displacements from the camera to within `1e-14` m across
  all 1,585 rows. All 1,143 nonempty detection stamps have exact depth
  timestamps, and the implementation transforms at the acquisition
  stamp. These checks establish internal consistency of the saved
  projection. The Jacobian and point share calibration and TF, so
  neither provides an independent check of the raw pixel correspondence
  or absolute pose.
- Both affected people are instances of `MaleVisitorOnPhone`. The
  model body has zero local transform. The cached visual mesh has a
  maximum horizontal radius of 0.359 m about its origin and a height
  extent of about 1.74 m. The collision mesh reaches 0.454 m. Model
  origin placement and visible body surface alone cannot account for
  the measured 0.85–1.04 m radial residuals under correct pose and
  target correspondence.
- The existing surface-to-center shift moved these observations roughly
  another 0.15–0.17 m away from the camera. It amplified the pre-existing
  outward bias. Removing it globally in replay worsened pooled RMSE and
  added a false report on seed 2026.

### Repeated observations and timing

Across the 1,143 nonempty detection acquisitions, 40 runs of consecutive
logged frames shared byte-for-byte box and depth **summary fields**.
There were 218 acquisitions beyond the first of each run, and the longest
run had eight acquisitions. Distinct image and depth stamps advanced.
Camera XY changed within 34 runs, and all localized map rows were
identical within only three. More than one of the persistent qualifying
votes for track 51 had identical summaries while their map points changed
slightly. Most repeated frames occurred while observing. The archives
omit the original pixel payloads.

The detector consumes a queued RGB message once and copies its acquisition
header into detections. Depth is paired by exact stamp in this profile.
The tracker counts distinct stamps and rejects another update for the same
stamp. Those mechanisms address message duplication, while repeated camera
payloads can still accompany advancing stamps. A stationary recorder smoke
capture independently matched nine RGB-D frames to Gazebo poses. All nine
had distinct stamps and the same RGB payload hash and depth payload hash.
No person boxes were visible in that smoke view. This demonstrates why
equal statistics in the historical run cannot establish stale reuse.

## Hypotheses and the next discriminating capture

The four common-frame residuals make a shared translation or shared
depth/registration error plausible. A pure yaw error about a correct
camera center cannot account for both excessive ranges. Pose error may
include translation or a combination of translation and rotation. The
same residual pattern could arise if both boxes sample surfaces behind the
people. Both boxes showed similar errors across different image columns
during Spin and the return, so one bad pixel column is an unlikely complete
explanation. Tight depth bands and exact header stamps leave coherent
background selection or misregistration possible. The current observing
pose smoke test measured roughly 0.13 m of camera translation discrepancy
and 2.21° of optical-axis discrepancy between TF and Gazebo. This was a
different pose and time from the four fragment frames.

Use the native stamped `gz.msgs.Pose_V` stream for the independent camera
comparison. The tested Gazebo-to-ROS TF bridge yielded unnamed transforms
with zero stamps for this stream. The native JSON preserves both the world
simulation stamp and the `turtlebot4` model name. In this world the
robot's base link is the model origin and map XY matches Gazebo world XY
under the course frame convention. Check that alignment against fixed
world geometry before using a different SDF or map. Avoid fitting the
alignment from AMCL or the person residuals being tested.

Use manual staging to hold near base pose (2.09, −20.76) at the logged
yaws of 1.34 and 1.62 rad, then center the two people without translating.
Also capture the return view near (4.72, −23.07, yaw 2.28). These are
references inferred from the logged TF. Repeat the heading from a
different distance, and include a fixed landmark of known world pose if
visible. Take both held and manually commanded slow-moving samples with
the current population. The two reference poses help distinguish an
error tied to map pose from one tied to image position or occlusion.

At each image stamp, use a bracketing pair of Gazebo model poses and the
recorded base-to-optical transform to derive a second camera transform.
Project the **same** chosen pixels and depths with both transforms.
Compare projections against the person origin and fixed landmarks. A
shared error disappearing under Gazebo pose would implicate the pose
chain. An error persisting with both transforms calls for comparing the
foreground mask and selected depth band against the RGB silhouette,
individual depth pixels and expected source geometry. Compare raw RGB and
depth payload hashes with timestamps and independent motion before
classifying frames as stale. Preserve unmatched timestamps if poses fail
to bracket them.

## Replay and acceptance

The offline replay inventory covered all 76 archived observation streams,
including 12 full captures and eight scored controlled captures. The
other 56 partial, depth-cutoff, or derived streams were replayed for
terminal counts without treating their population as known. The scored
controls include close simultaneous people, occlusion, distant and brief
views, and injected background detections. The C++ depth regression
includes foreground/boundary contamination, and the motion-phase audit
uses the actual logged action intervals.

| Offline variant | Seed 2026 matched / reports | Seed 2026 precision / recall / F1 | Seed 2026 XY RMSE | All 12 full captures matched / reports | Pooled XY RMSE |
| --- | ---: | ---: | ---: | ---: | ---: |
| `demo_uncertainty` | 12/14 | 85.71 / 100 / 92.31% | 0.1743 m | 130/135 | 0.1611 m |
| Disable surface shift | 12/15 | 80.00 / 100 / 88.89% | 0.2267 m | 130/136 | 0.1948 m |
| Substitute the sampled-region median | 12/13 | 92.31 / 100 / 96.00% | 0.1743 m | 130/137 | 0.1636 m |

Every baseline controlled match remained. The full-region counterfactual
reprojects only accepted archived observations and applies the existing
height filter. It cannot recover previously rejected boxes or choose a new
silhouette. In seed 2026, the tentative successor of track 8 retained
19 of its 20 acquisitions while their radial errors remained. The count
change does not show a localization correction and the aggregate replay
adds two false reports. No measurement correction or confirmation rule
was added to the operational tracker. The four existing demo profiles,
0.60 m association and consolidation gates, route and runtime
configuration are intact. Keep the live-validated `demo_uncertainty`
profile for the current demo.

The [automated motion follow-up](motion_dependent_localization.md)
completed three repeated motion passes and refined stationary reference
captures. The historical radial error did not recur. The follow-up
isolated a distinct large transverse error in the timestamped pose
chain using simultaneous Gazebo and RGB-D data.

Both ROS packages built in Docker. Colcon reported 64 tests, zero failures
and one existing skip, and four additional offline diagnostics tests
passed. The short stationary capture verified exact raw RGB, depth,
calibration and timestamped map/base TF pairing with native Gazebo poses.
The pose-comparison code also recovered a deliberately injected
translation from 28 boxed observations in the existing raw south and west
captures, preserving the selected pixel coordinates and depths.

## Reproduction commands

Use the existing container and current simulator. The following build and
replay steps create new files and do not dispatch navigation goals.

```bash
docker exec -w /MRTP/CSE180/src/CSE180_project a2795dfc1d74 \
  bash -c 'bash tools/warehouse.sh build && bash tools/warehouse.sh test'
docker exec -it -w /MRTP/CSE180/src/CSE180_project a2795dfc1d74 bash
```

```bash
source /opt/ros/jazzy/setup.bash
source /MRTP/MRTP/install/setup.bash
abi=$(/usr/bin/python3 -c 'import sys; print(sys.implementation.cache_tag)')
platform=".cse180-runtime/$(uname -m)-$abi"
source "$platform/install/setup.bash"
replay="$(ros2 pkg prefix search)/lib/search/search_replay"
runs=.cse180-runtime/runs
latest="$runs/pilot-seed2026-uncertainty-20261208-060306"
out=$(mktemp -d "$PWD/$runs/radial-replay.XXXXXX")
python3 -m unittest discover -s tools -p test_radial_diagnostics.py
python3 tools/evaluate_probabilistic.py "$replay" --radial-bias --include-unlabeled --repetitions 1 \
  --seed789-recording "$runs/pilot-seed789-probabilistic-20261208-021012.observations" \
  --seed789-recording "$runs/pilot-seed789-resolved-20261208-025704.observations" \
  --seed789-recording "$runs/pilot-seed789-uncertainty-20261208-053701.observations" \
  --recording "$latest.observations" docs/evaluation/practice-seed2026.json > "$out/ablations.json"
"$replay" "$latest.observations" evidence 5 uniform 2 --viewpoints resolved_lateral \
  --single-view range --angular-uncertainty grouped --surface-to-center .31 \
  --revisable-fragments 5 --single-view-max-depth 8 --single-view-max-height 3 \
  --map-bounds -15.1 -25 0 30.1799993254 50.2199988782 --legacy-image-size 320 240 \
  --trace --explain > "$out/uncertainty.trace"
python3 tools/audit_radial_bias.py "$latest.observations" "$out/uncertainty.trace" \
  "$latest.merge.log" docs/evaluation/practice-seed2026.json \
  --pair 9 8 --pair 10 51 > "$out/radial.json"
```

For raw capture, use the existing detector, or start it in a separate
terminal if its topic is absent. Hold at a chosen heading or move manually
during the sampling interval. The capture code below sends no goals.

```bash
bash tools/warehouse.sh detector inference_worker:=true max_inference_hz:=5.0
```

Use a separate output directory for every held heading or moving pass.
Start native pose logging just before the synchronized snapshots to
bracket the image acquisition times.

```bash
out=$(mktemp -d "$PWD/.cse180-runtime/runs/radial-capture.XXXXXX")
gz topic -e --json-output -d 13 -t /world/warehouse/dynamic_pose/info > "$out/gazebo.jsonl" &
pose_capture=$!
sleep 1
"$platform/venv/bin/python" tools/capture_tracking_views.py "$out/views" \
  --at-current test_view --pose-comparison --seconds 7
wait "$pose_capture"
"$platform/venv/bin/python" tools/compare_rgbd_gazebo.py "$out/views/test_view" \
  "$out/gazebo.jsonl" --output "$out/comparison.json"
```

The NPZ files retain original serialized RGB, depth, detection boxes,
calibration and both TFs. The comparison JSON retains per-message payload
hashes and per-box selected pixel coordinates with their depth values. It
records each projection with the same chosen depth and leaves unmatched
pose times in a separate field. For continuous raw streams and AMCL
context, the existing bag recorder collects image and calibration topics,
full TF, odometry, clock and AMCL pose in a fresh MCAP directory.

```bash
bash tools/warehouse.sh record-rgbd "$out/bag"
```

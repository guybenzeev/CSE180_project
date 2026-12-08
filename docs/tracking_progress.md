# Secondary-track suppression checkpoint

## 2026-12-07 · Automated motion diagnostics

- Verified archived A and B had identical physical poses. Recorded
  distinct, refined stationary headings near both requested poses.
- Completed three slow and normal rotation pairs, three slow translations
  and three return passes on the running seed-2026 simulation. The
  1,118 paired frames in the main suite showed a maximum outward
  radial error of 0.285 m.
- A separate return-turn error reached 0.766 m XY with TF and fell to
  0.110 m using the same pixels with Gazebo pose. The historical radial
  error did not recur. See [motion findings, plots and commands](motion_dependent_localization.md).

## 2026-12-07 · Shared radial localization bias

- Checkpointed the live-validated `demo_uncertainty` at
  `83d1474312d37ded5ad6d5ac7c6af2c6c55c68b2`. Replayed all 14 seed-2026
  reports and verified the three original and nine spawned truth positions.
- The two excess tracks had outward errors around a metre over four
  shared frames. There are no matched controls at those exact
  acquisitions. The logged foreground-to-full median difference was
  far too small to correct the error.
- Replayed all 76 observation archives. The full-region median reduced
  the latest report count but worsened aggregate counts without removing
  the bias. The operational profile remains unchanged.
- Verified a passive synchronized RGB-D and native Gazebo pose capture.
  The [radial bias report](radial_localization_bias.md) includes the exact
  witnesses, limitations, ablations and target views.

## 2026-12-07 · Remaining confirmation pathways

- Checkpointed the live-validated `demo_resolved` source at
  `8c607a87b2d0a4488ab299bef9a171e7f9a2f9e8`. Exact replay reproduced all
  15 reports and both fragments' witnesses.
- One fragment passed an 87.696° corroboration pair with uncertain
  measurements. The other passed strong single-view confirmation
  because optical depth was below 8 m while actual range was above it.
- The optional `demo_uncertainty` candidate uses viewing range and
  covariance across independent bearing groups. It preserved all 105
  matches across ten full replays and all existing controlled matches.
  The latest replay yielded 13 reports. See the [confirmation report](confirmation_pathways.md).

## 2026-12-07 · Systematic localization follow-up

- Checkpointed the live-validated profile at
  `a81837fb250cd2197700a9c9d785ab3862c7847b`. The latest 13-person run
  reproduced 17 reports in exact replay.
- Logged actual confirmation paths, observation IDs, covariance and geometric
  baseline. The four suspected fragments first confirmed through geometric
  corroboration. The older 35° bearing counter served a separate purpose.
- The recurring fragment showed 0.66–0.69 m of signed cross-ray error across
  two live captures. Controlled raw RGB-D gave mixed results from a
  foreground centroid, and the phase audit found the same bias at rest.
- The optional `demo_resolved` profile retained 92/92 matches across nine
  full-capture replays, with 10 fewer unmatched reports. The live-validated
  `demo_probabilistic` remains the demo recommendation. See
  [confirmation traces, motion, and reproduction commands](systematic_localization.md).

## 2026-12-07 · Probabilistic estimation

- Checkpointed the existing system on GitHub at
  `3f5283c1692bde34f213e2802b2cfde3e57640a1` and developed on
  `probabilistic-estimation`.
- Reproduced the practice and seed-789 optimized runs. Distant fragments
  retained large signed lateral errors after surface correction, even with
  tight depth bands.
- Added geometric viewpoint corroboration, a C++ XY measurement covariance,
  and independent and viewpoint-grouped static Kalman estimators. The angular
  plus lateral geometry preserved controlled recall and reduced full-run
  duplicates. The covariance variants remain experimental.
- Added the optional geometry profile. See the [priority checkpoints, results
  and reproducible commands](probabilistic_estimation.md).

## 2026-12-07: first live suppression follow-up

- Replayed the 1,470 accepted observations in the new seed-123 capture using
  both existing policies. Both returned the same 16 confirmed and 21 tentative
  tracks with 26 consolidations. The live run and replay agree on IDs and counts.
- Scored the new live log with `python3 tools/evaluate_run.py
  .cse180-runtime/runs/seed123-suppression-full.log --ground-truth
  .cse180-runtime/populations/seed-123-n12.json --gate 1.0`. The duplicate audit
  returned IDs 1, 4, 37 and the remaining false positive was 29.
- Read the final live classifications and matched frame-by-frame replay
  transitions. Track 4 returned to confirmed when it left the 0.80 m
  neighborhood. Track 38 returned to confirmed on relative support. Final
  qualified counts for tracks 1/3/4/30/37/29 were 8/89/14/114/17/3.
- Checked the installed 3 cm warehouse map from the existing container.
  All three estimates for track 29 and its mean fall in unknown cells next
  to the map boundary and within 0.15 m of known free space. A hard map
  rejection would be poorly supported.
- Ran fixed-width and support ablations and the 12-point adaptive grid across
  all three captures. Added optional `suppression_v2` with a bounded
  pixel-scale neighborhood and additional range and established-bearing
  checks outside 0.60 m. The association and consolidation code is unchanged.
- Confirmed that the three uncorrected track-29 points lie in free cells
  and the corrected points in nearby unknown cells. Kept this as an offline
  diagnosis. No reliable map-based veto was supported.
- In container `a574321b168c`, ran `bash tools/warehouse.sh build` and
  `bash tools/warehouse.sh test`. Colcon reported 49 tests, zero errors,
  zero failures and one existing skip. Compared the installed
  `tracking_suppression_v2.yaml` against source and checked
  `bash tools/warehouse.sh full profile:=suppression_v2 --show-args`.
- Replayed all three inputs with the installed C++ binary. V2 confirms
  12, 12 and 13 tracks, suppressing 2, 3 and 3. All retain 12 TP and
  the exact matched coordinates. Eight controlled capture outcomes are
  unchanged. Logs, metrics and the parameter/controlled comparison are
  in `.cse180-runtime/runs/suppression-v2-offline.9sBP81/`.
- Full reproduction, holdout results, compliance and next live command
  are in [search_evaluation.md](search_evaluation.md#follow-up-live-suppression-evaluation).
  Live validation of v2 and the cause of track 29 remain outstanding.

## 2026-12-06: new two-seed investigation started

Scope is offline only.  No Gazebo restart, new search, recording overwrite,
commit, push, or course-underlay change has been performed.  The operational
files being inspected are the student project under
`/MRTP/CSE180/src/CSE180_project`; `/MRTP/MRTP` is treated as the read-only
course underlay.

Completed stages:

- Located both requested recordings and population exports and preserved the
  existing experimental configuration unchanged.
- Audited the package split and operational language before implementation:
  `search` is an `ament_cmake` C++ package; localization, tracking,
  consolidation, navigation and markers are in C++; `detector` remains the
  separate Python package.  The search launch passes `use_sim_time`; the node
  retains detection, depth and camera-info subscriptions, timestamped TF2,
  pinhole projection, MRTP `Navigator`, the hardcoded route, Nav2 navigation,
  `Spin`, return-to-start, marker publication and terminal coordinates/counts.
  Detailed requirement evidence and the post-change audit remain pending.
- Verified that `merge_distance_m` must equal `0.6` at node startup and that
  both frame association and consolidation use that value.  The proposed
  neighborhood logic will be report classification only: it will neither
  associate nor merge observations outside 0.60 m.
- Reproduced the live terminal tracking state exactly with the installed C++
  replay: seed 42 has 14 confirmed, 23 tentative and 20 retired tracks from
  1,251 observations/926 frames; seed 123 has 15 confirmed, 25 tentative and
  21 retired tracks from 1,494 observations/1,127 frames.  IDs, observation
  counts and unrounded coordinates agree with the live summaries.  No replay
  difference has been found.
- Verified all five requested pair distances in replay: 6/21 = 0.681155 m,
  0/34 = 0.697083 m, 27/34 = 0.689483 m, 24/42 = 0.616555 m and 11/50 =
  0.767967 m.  Each is rejected from consolidation by `distance_gate`, has
  zero reliable simultaneous frames and zero shared timestamps.
- Re-scored the live logs at the existing 0.50 m evaluation gate. Seed 42 is
  12 TP, 2 FP, 0 missed, precision 0.857143, recall 1.0, F1 0.923077, mean
  XY error 0.132024 m, RMSE 0.147540 m and max 0.254490 m. Seed 123 is 12 TP,
  3 FP, 0 missed, precision 0.8, recall 1.0, F1 0.888889, mean XY error
  0.126514 m, RMSE 0.139093 m and max 0.238288 m.  The evaluator calls the
  five tracks generic false positives at 0.50 m; the 0.62--0.77 m pair audit
  establishes that they are secondary fragments.

Exact baseline replay commands (inside existing container
`a574321b168c`):

```bash
cd /MRTP/CSE180/src/CSE180_project
source /opt/ros/jazzy/setup.bash
source /MRTP/MRTP/install/setup.bash
source .cse180-runtime/$(uname -m)-$(/usr/bin/python3 -c \
  'import sys; print(sys.implementation.cache_tag)')/install/setup.bash
ros2 run search search_replay \
  .cse180-runtime/runs/seed42-experimental.observations \
  evidence 5 uniform 2 --surface-to-center .31 \
  --revisable-fragments 5 --single-view-max-depth 8 --explain
ros2 run search search_replay \
  .cse180-runtime/runs/seed123-experimental.observations \
  evidence 5 uniform 2 --surface-to-center .31 \
  --revisable-fragments 5 --single-view-max-depth 8 --explain
```

Next stages: extract pair evidence distributions and creation/duration/view
geometry; implement configurable, reversible classification in `TrackStore`;
add `profile:=suppression`, diagnostics and marker consistency; add controlled
tests; sweep both recordings; build/test in the same container; repeat the
compliance audit and update all three reports.

## 2026-12-06: implementation and parameter checkpoint

Completed since the baseline checkpoint:

- Diagnosed all five histories.  Secondary/main qualified-support counts are
  13/95, 8/74, 14/103, 3/140 and 8/82; ratios are 0.137, 0.108, 0.136,
  0.021 and 0.098.  Every secondary has only one qualified 35-degree bearing
  group and no reliable same-frame pair evidence.  Their durations are 6.6,
  33.399, 40.2, 0.6 and 131.4 s.  Depth and confidence are often good, so a
  simple low-quality rejection is not supported by the data.  Surface-center
  correction reduces three pair distances but increases two; corrected
  separations remain 0.617--0.768 m and the offsets are mostly transverse to
  the viewing ray, so increasing that correction is not a general fix.
- Added a reversible, evidence-only classification stage to the C++
  `TrackStore`.  It keeps observations/tracks unchanged, recomputes status from
  all current evidence, processes candidates in deterministic support order,
  and permits only accepted established tracks to influence weaker tracks.
  Suppression is overridden by sufficient absolute support, comparable
  relative support, two reliable simultaneous distinct-box frames, or two
  qualified camera bearings separated by the configured angle.
- Added C++ runtime parameters, final/current classification diagnostics,
  transition diagnostics in replay, suppressed RViz styling, consistent live
  counters/final reports, `tracking_suppression.yaml`, and
  `profile:=suppression`.  Existing profiles leave suppression disabled.
- Added controlled C++ tests for a fragmented person, suppressed-to-promoted
  reassessment, late demotion, a few-observation partially occluded real person
  next to a 100+ observation person, comparable-support neighbors, isolated
  brief visibility, a three-person 0.35/0.40 m cluster, and cascade prevention.
  After correcting the partial-occlusion fixture, the container suite reported
  46 tests, 0 errors, 0 failures and 1 existing skip.
- Ran a 36-configuration two-seed sweep over radius 0.70/0.80/0.85/0.90 m,
  nearby qualified support 12/15/18 and ratio 0.15/0.20/0.25.  Eighteen
  configurations achieved 12 TP, 0 FP and 0 missed on both seeds.  Radius
  0.70 did not generalize from seed 42 to seed 123; nearby support 12 retained
  13- and 14-observation fragments.  A focused 18-run sensitivity sweep found
  the same target result for established support 15/20/30 and bearing
  separation 30/35/45 degrees.
- Selected the least expansive successful neighborhood (0.80 m), established
  qualified support 20, nearby qualified support 15, ratio 0.15, two distinct
  frames, two qualified bearing groups and 35 degrees.  The stricter 0.15 ratio
  preserves more unequal genuine pairs than 0.20/0.25 while still covering all
  observed fragment ratios.
- Selected replay outcome: seed 42 = 12 confirmed, 12 TP, 0 FP, 0 missed,
  precision/recall/F1 1.0, 2 suppressed; seed 123 = the same with 3 suppressed.
  Exact confirmed coordinates are unchanged.  Seed 123 exercised one promotion
  and one demotion during replay before its final classification.
- Retrospective global count >=15 also produces 12/12 and no excess on both
  recordings, but unlike contextual suppression it would reject the controlled
  two-frame isolated track and five-frame partially occluded nearby person.

Sweep artifacts and exact per-configuration commands are in
`.cse180-runtime/runs/suppression-analysis/parameter-sweep.{json,csv}` and
`sensitivity-sweep.{json,csv}`.  `tools/sweep_suppression.py` is explicitly a
development-only utility; it consumes exported ground truth and is neither
installed nor used by the operational detector/search pipeline.

## 2026-12-06: offline implementation complete

- Final selected defaults are radius 0.80 m, established qualified support 20,
  nearby qualified support 15, support ratio 0.15, two reliable simultaneous
  frames, two qualified bearings and 35-degree bearing separation.
- Regenerated both selected replays and JSON evaluations.  Final seed-42 result
  is 12 confirmed/12 TP/0 FP/0 missed with 2 suppressed, 0 promotions and 1
  demotion; seed 123 is 12/12/0/0 with 3 suppressed, 1 promotion and 1 demotion.
  Both have precision, recall and F1 of 1.0 and unchanged localization errors.
- Rebuilt both packages and reran the full suite after final C++ changes:
  46 tests, 0 errors, 0 failures, 1 existing skip.  Corrected the pre-existing
  detector package maintainer/license placeholders and verified the installed
  suppression YAML is identical to source.
- Ran `bash tools/warehouse.sh full profile:=suppression --show-args`; it exited
  after displaying launch arguments, with `use_sim_time` defaulting to true.
  No operational nodes, Gazebo instance or warehouse search were started.
- Completed the post-change compliance table, validation checklist, exact
  replay/build/test commands and next-live command in `search_evaluation.md`.
  Detailed pair evidence and the mathematical decision rule are in
  `tracking_improvements.md`.

Offline work is complete.  Outstanding evidence is intentionally live-only:
run the final profile on an unseen population, a dedicated close-person group,
the two-default-person warehouse if required for the presentation, and a
named poor-coverage placement.  Do not describe the completed replays as live
suppression validation.

# Prior offline duplicate tracking checkpoint

Offline investigation complete. The experimental profile is installed
in the existing Docker container `a574321b168c`. The project directory
in the container is `/MRTP/CSE180/src/CSE180_project`.

- Refined replay matched 852 localized frames, 1,136 observations,
  18 confirmed tracks, 19 tentative tracks and 16 retirements.
  Confirmed IDs and counts matched exactly. Maximum coordinate
  deviation was 0.000498 m per axis.
- Tracks 21/27 and 5/43 hit historical fragment anchors. The other
  four pairs hit the 0.60 m center-distance gate. All six had zero
  votes for simultaneous separation within the pair.
- `profile:=experimental` enables a 0.31 width correction, revision
  of anchors with five coherent observations per fragment and no
  distinct-box separation vote, and an 8 m single-view confirmation
  limit. Replay confirmed 12/12 people with zero excess tracks,
  23 tentative tracks, 20 retirements and 0.157 m XY RMSE.
- Eight controlled captures preserved the refined profile's recall.
  The 0.35 m simultaneous pair stayed separate. One stationary
  false object was suppressed. The two-frame south estimate worsened,
  while the combined south and clipped-west estimate improved.
- Docker build and test completed with 40 reported tests, zero errors,
  zero failures and one existing skip. Live profile selection was
  checked using `--show-args` and the installed config was checked
  against its source. No live search was launched.
- The exact replay and future live commands are in
  [search_evaluation.md](search_evaluation.md#seed-42-offline-tracker-replay).
  The machine-readable result is
  `.cse180-runtime/runs/duplicate-replay/report.json`. The six
  diagnostic plots are linked in
  [tracking_improvements.md](tracking_improvements.md#refined-run-duplicate-investigation).

The remaining validation is the next authorized live comparison on
the existing seed-42 population, followed by a separate population for
generalization. Use fresh log paths for each run.

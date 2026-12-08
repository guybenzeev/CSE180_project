# Confirmation pathways after the resolved live run

The checkpoint for the live-validated `demo_resolved` source is
`8c607a87b2d0a4488ab299bef9a171e7f9a2f9e8`. The run
`pilot-seed789-resolved-20261208-025704` matched all 13 people and reported
15 tracks, completing 27 waypoints and 128 headings in 954.62 simulated
seconds. The log shows one recovered NavigateToPose failure, a successful
return with 0.227 m start offset, and zero TF, depth synchronization or
observation timeout failures.

## Exact evidence

C++ replay reproduced all 15 track IDs, coordinates at live precision and
support counts from 1,811 localized observations in 1,326 frames. The
capture includes the exact horizontal projection Jacobian for each of
those observations. Track 53 finished 0.740 m from track 16, and track 64
finished 0.849 m from track 19. All 35 and 8 corresponding merge checks
respectively hit the 0.60 m distance gate. Both pairs had zero shared
timestamps and zero simultaneous detections.

### Track 53

The first seven observations arrived at 11938.500–11940.102 simulated
seconds. The live action intervals place the first five in NavigateToPose
and the last two in Spin. Optical depths were 11.76–13.87 m, box widths
7.24–8.31 px and cross-ray standard deviations 0.360–0.500 m. Their
bearings differed by only about 0.30°. The eighth observation arrived
258.198 seconds after the burst ended, during Spin.

The first confirmation was at 12198.300 s through `ordinary_views` with
`angular` geometry. The decisive pair consisted of the following two
acquisitions. The ordinal identifies the localized box within its frame.

| Acquisition / ordinal | Optical depth | Confidence | Cross-ray sigma |
| --- | ---: | ---: | ---: |
| 11938.500 / 0 | 12.759 m | 0.637 | 0.425 m |
| 12198.300 / 1 | 11.695 m | 0.578 | 0.414 m |

The angle was 87.696°, the camera translation was 18.014 m and the
lateral baseline was 11.983 m. The geometry is genuinely diverse. The
first witness had a 0.098 m residual to the current track and the eighth
vote had a 0.299 m residual, both within the ordinary 0.35 m limit. All
eight observations passed the ordinary quality checks. Each still
carried substantial spatial uncertainty.

### Track 64

The first confirmation was at 12198.801 s through `single_strong`. No
geometric pair was required. Both qualifying observations were acquired
during Spin and counted toward the same viewing group.

| Acquisition / ordinal | Optical depth | Planar range to track mean | Slant range to localized observation | Confidence | Cross-ray sigma |
| --- | ---: | ---: | ---: | ---: | ---: |
| 12196.101 / 1 | 7.463 m | 8.783 m | 8.772 m | 0.778 | 0.235 m |
| 12198.801 / 0 | 7.595 m | 8.700 m | 8.731 m | 0.788 | 0.244 m |

The camera moved about 0.126 m and the bearing changed 0.625°. Both
observations met the strong checks for detector score, depth support,
dispersion, projected height and positional consistency. The existing
8 m limit compares against optical-axis depth. Off-axis, optical depth
is smaller than actual viewing range. This is how both observations
qualified despite being roughly 8.7 m from the camera.

## What changed in the candidate

`demo_uncertainty` is an optional profile based on `demo_resolved`. It
changes two checks while preserving uniform position estimates.

- **Single-view range.** For strong and persistent single-view confirmation,
  interpret the existing 8 m limit as the Euclidean distance from the
  camera to the localized observation in XYZ. Detection and localization
  beyond 8 m still feed the tracker. The existing quality checks and vote
  counts preserve the brief high-quality confirmation path.
- **Angular resolution.** Keep the existing ≥25° geometric test and require
  a well-resolved XY estimate from its qualifying observations. Assign each
  observation to the nearest existing group within 25° of its initial
  bearing, or start a group. The bearing is computed relative to the
  current track mean. Repeated observations contribute the group's mean
  information matrix. Valid angular witnesses and sufficient groups are
  required. The candidate reuses the existing 0.22 m strong consistency
  scale as the limit on the largest one-standard-deviation axis.

```text
I_group = sum(inverse(Q_i)) / number_of_group_observations
P_track = inverse(sum(I_group))
major_axis_sigma = sqrt(largest_eigenvalue(P_track))
```

Each matrix uses the observation's propagated RGB-D covariance. Cholesky
solves avoid explicit division by a matrix determinant. The grouping
approximates within-group correlation with one equivalent measurement per
bearing group. It assumes independence between groups, which remains an
approximation when camera calibration or pose errors recur. Geometry and
precision are checked for whichever of the strong, persistent, or ordinary
multi-view pathways qualifies. The existing resolved lateral test still
requires a well-localized witness for small angles.

For track 53, treating eight frames as independent gives a 0.126 m
major-axis sigma. Accounting for two groups gives 0.224 m. The precise
threshold comparison is close and depends on calibration. The pair-only
ablation combined just the two angular witnesses. Its tightest possible
pair among the eight gave 0.232 m, and the first qualifying geometric pair
gave 0.284 m. For track 64, treating the two qualifying frames as
independent gives 0.190 m, compared with 0.268 m for their one group. This
covariance calculation diagnoses overconfidence. The candidate uses
per-observation range to decide single-view eligibility.

As an independent trial, a single-view transverse sigma cap of 0.22 m
reduced false reports but lost five existing controlled matches in the
nearby and stationary synthetic recordings. Those files lack modern
projection metadata and therefore use the conservative legacy covariance
fallback. This leaves the single-view covariance cap unvalidated for
preserving those cases. The candidate uses the measured viewing range
without that cap.

New live merge audits and C++ replay traces include the grouped
covariance at confirmation and the per-observation slant range. Older logs
retain replay compatibility. The diagnostics report the commanded phase
when the audit contains acquisition intervals.

## Replay ablations

Each entry is matched / confirmed with one-to-one matching within 0.50 m.
The baseline here is `demo_resolved` replayed on each recording. Earlier
profiles remain available. Repeated populations across recordings provide
separate trials of the observation stream.

| Recording | Resolved | Range | Single-view sigma cap | Angular pair | Angular groups | Range + pair | Range + groups | Grouped positions |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Practice experimental | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 |
| Practice optimized | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 |
| Seed 42 refined | 12/12 | 12/12 | 12/12 | 12/12 | 12/12 | 12/12 | 12/12 | 12/13 |
| Seed 42 experimental | 12/12 | 12/12 | 12/12 | 12/12 | 12/12 | 12/12 | 12/12 | 12/13 |
| Seed 123 experimental | 12/14 | 12/14 | 12/13 | 12/13 | 12/13 | 12/13 | 12/13 | 12/13 |
| Seed 123 suppression | 12/12 | 12/12 | 12/12 | 12/12 | 12/12 | 12/12 | 12/12 | 12/12 |
| Seed 456 suppression v2 | 12/14 | 12/13 | 12/12 | 12/14 | 12/14 | 12/13 | 12/13 | 12/13 |
| Seed 789 optimized | 13/14 | 13/13 | 13/13 | 13/14 | 13/14 | 13/13 | 13/13 | 13/16 |
| Seed 789 probabilistic | 13/15 | 13/14 | 13/14 | 13/15 | 13/15 | 13/14 | 13/14 | 13/16 |
| Seed 789 resolved | 13/15 | 13/14 | 13/14 | 13/14 | 13/14 | 13/13 | 13/13 | 13/14 |

| All ten full recordings | Confirmed | TP / FN | 1 m fragment audit / other FP | Precision / recall / F1 | XY RMSE |
| --- | ---: | ---: | ---: | ---: | ---: |
| Resolved | 114 | 105/0 | 8 / 1 | 92.11 / 100 / 95.89% | 0.1562 m |
| Range | 110 | 105/0 | 5 / 0 | 95.45 / 100 / 97.67% | 0.1562 m |
| Single-view sigma cap | 108 | 105/0 | 3 / 0 | 97.22 / 100 / 98.59% | 0.1562 m |
| Angular pair | 112 | 105/0 | 6 / 1 | 93.75 / 100 / 96.77% | 0.1562 m |
| Angular groups | 112 | 105/0 | 6 / 1 | 93.75 / 100 / 96.77% | 0.1562 m |
| Range + pair | 108 | 105/0 | 3 / 0 | 97.22 / 100 / 98.59% | 0.1562 m |
| Range + groups | 108 | 105/0 | 3 / 0 | 97.22 / 100 / 98.59% | 0.1562 m |
| Grouped positions | 116 | 105/0 | 10 / 1 | 90.52 / 100 / 95.02% | 0.1542 m |

Possible fragments are unmatched estimates within 1.00 m of a person
already matched at 0.50 m. The two latest fragments remain tentative
when the respective confirmation changes are combined. The latest replay
then has 13/13 matches, 100% precision, recall and F1, and the same
0.1751 m XY RMSE. Five matched tracks first confirm later, by 1.6–33.2
simulated seconds. One of them uses ordinary angular corroboration after
previously qualifying with the strong single-view path. The other four
still qualify through strong single-view evidence at a later acquisition.

The range and angular group rules preserve all baseline matches in eight
controlled recordings. This includes both 0.35 m-separated people in the
close simultaneous capture, all three people in the brief, occluded and
distant fixture, and each brief clipped or isolated real view. The two
older synthetic baseline misses carry through. Both injected-chair
captures continue to yield zero confirmed reports. The pair and group
variants score equally here. Grouping uses all eligible bearing groups and
directly limits repeated information. Grouped position fusion increased
false reports, so the candidate uses grouping only for confirmation.

In Docker, the latest replay took a median of 233.7 ms with `demo_resolved`
and 240.7 ms with the candidate, about 7 ms extra over 1,326 frames. Across
the ten full captures the sum of three-run medians rose from 1,376.9 to
1,459.9 ms. This measures C++ association, estimation, consolidation and
classification. Live detector, TF and navigation timing are outside that
measurement.

Both ROS packages built successfully. Colcon reported 64 tests with zero
failures, zero errors and one existing skip. The new tests cover a
high-confidence off-axis observation paired with a centered brief occluded
view, per-vote covariance, complementary distant views, and a correlated
burst with a missing viewing ray. The earlier regressions cover singleton
rejection, unequal observation counts and 0.35–1.20 m separation.
Replays with `demo_optimized`, `demo_probabilistic`, `demo_resolved`
and `original` produced byte-identical terminal reports to the checkpoint
across the 18 recordings.

The same C++ ROS packages, detector, timestamped TF/depth projection,
0.60 m association and consolidation, visualization, actual detection
counts, hardcoded waypoint and Spin schedules, and return-to-start path
apply. The new checks never inspect neighbors, recorded identities or
ground truth. The existing `demo_optimized`, `demo_probabilistic`,
`demo_resolved` and sequential `original` profiles retain their settings.
`demo_uncertainty` subsequently matched 13/13 people with 13 reports in
seed 789 and 12/12 with 14 reports in the unseen seed 2026. It is the
live-validated demo recommendation. [Radial bias follow-up](radial_localization_bias.md)

## Reproduction

Build and run the tests in the existing container.

```bash
docker exec -w /MRTP/CSE180/src/CSE180_project a2795dfc1d74 \
  bash -c 'bash tools/warehouse.sh build && bash tools/warehouse.sh test'
docker exec -it -w /MRTP/CSE180/src/CSE180_project a2795dfc1d74 bash
```

Inside the container, replay the full matrix, capture the two latest decision
traces and check the live merge and action audits.

```bash
source /opt/ros/jazzy/setup.bash
source /MRTP/MRTP/install/setup.bash
abi=$(/usr/bin/python3 -c 'import sys; print(sys.implementation.cache_tag)')
source ".cse180-runtime/$(uname -m)-$abi/install/setup.bash"
replay="$(ros2 pkg prefix search)/lib/search/search_replay"
runs=.cse180-runtime/runs
prior="$runs/pilot-seed789-probabilistic-20261208-021012.observations"
latest="$runs/pilot-seed789-resolved-20261208-025704.observations"
out=$(mktemp -d "$PWD/$runs/confirmation-replay.XXXXXX")
python3 tools/evaluate_probabilistic.py "$replay" --confirmation-pathways \
  --seed789-recording "$prior" --seed789-recording "$latest" --repetitions 3 \
  > "$out/ablation.json"
for policy in resolved uncertainty; do
  single=optical_depth
  angular=none
  if [[ $policy == uncertainty ]]; then
    single=range
    angular=grouped
  fi
  "$replay" "$latest" evidence 5 uniform 2 --viewpoints resolved_lateral \
    --single-view "$single" --angular-uncertainty "$angular" --surface-to-center .31 \
    --revisable-fragments 5 --single-view-max-depth 8 --single-view-max-height 3 \
    --map-bounds -15.1 -25 0 30.1799993254 50.2199988782 --legacy-image-size 320 240 \
    --trace --explain > "$out/$policy.trace"
done
python3 tools/analyze_systematic_localization.py "$latest" "$out/resolved.trace" \
  --merge-audit "${latest%.observations}.merge.log" \
  --pair 16 53 3.065 -3.235 --pair 19 64 1.565 -6.835 > "$out/membership.json"
```

For a future authorized live comparison, use the running warehouse and a
fresh output directory. The manifest below applies to the 13-person seed-789
world.

```bash
set -o pipefail
out=$(mktemp -d "$PWD/.cse180-runtime/runs/uncertainty-live.XXXXXX")
bash tools/warehouse.sh full profile:=demo_uncertainty \
  observation_log:="$out/search.observations" merge_diagnostic_log:="$out/search.merge.log" \
  2>&1 | tee "$out/search.log"
python3 tools/evaluate_run.py "$out/search.log" --gate .50 \
  --ground-truth docs/evaluation/practice-seed789.json --output "$out/evaluation.json"
```

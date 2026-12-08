# Warehouse tracking improvements

## Follow-up after the first live suppression run

On the latest seed-123 stream, both existing policies replay to the same 16
reported tracks. The original 0.80 m suppression neighborhood and the
qualified support ratio limit of 0.15 explain two of the three fragments.
The absolute qualified-support override explains the third.

| Main / extra | Final distance | Qualified extra / main | Ratio | Why suppression v1 retained it |
| --- | ---: | ---: | ---: | --- |
| 3 / 1 | 0.925 m | 8 / 89 | 0.090 | Outside 0.80 m. Its ratio would pass. |
| 3 / 4 | 0.841 m | 14 / 89 | 0.157 | Outside 0.80 m. Its final ratio would also fail. |
| 30 / 37 | 0.769 m | 17 / 114 | 0.149 | Inside 0.80 m and below the ratio cap. The 15-vote absolute override protected it. |
| 29 | Isolated | 3 / — | — | No established neighbor. The normal experimental confirmation rule accepted two strong far observations from camera positions about 0.96 m apart. |

The three pairs have zero shared frames or reliable distinct-box votes,
and each fragment has one qualified direction. Track 1 collected nine
samples over 356.5 s at 8.97–21.94 m. Track 4 collected 21 over 301.5 s at
9.13–18.94 m. Track 37 collected 20 over 37.2 s at 8.24–13.65 m. Their
XY RMS spreads were 0.229, 0.306 and 0.263 m respectively. The pair offsets
are mostly transverse to the camera rays. A radial surface correction
can only address part of this error, and the logs cannot separate box
placement, depth sampling, camera pose, or true lateral separation.

Track 4 was suppressed at a 0.772 m separation and promoted when it
left the neighborhood. Track 38 was suppressed and promoted on relative
support rising to 7/42. It did not remain a final reported track. In all,
eight IDs entered suppression and two came back to confirmed during
the run. The terminal snapshot had zero suppressed tracks.

### Isolated track 29

The three tight left-edge boxes came from a 2.0 s sequence. Their left edges
were about 0.05 px inside the 320 px image, consistent with severe edge
truncation. Confidence was 0.720–0.757. All region pixels had valid depth,
55–60% supported the chosen band, and selected MAD was 0.016–0.020 m.
The selected depths were 12.78–13.37 m, within 0.04 m of the region medians.
The 1.12–1.14 m map heights pass the geometry gate, while the projected box
height of 2.56–2.57 m is suspicious. These measurements support a repeated
edge detection on a consistent surface. Without the original RGB, raw
depth or camera orientation, the object class, exact clipping, and
foreground identity cannot be established from the boxes alone.

In the installed Nav2 warehouse map (0.03 m resolution), the three
uncorrected XY points are in known free cells. The surface correction
moves them into unknown cells (PGM grey 205), as is their final mean
at cell column 1005, row 260 (zero-based, top-down). None is in an occupied
cell or out of the raster. Known free cell centers are within 0.11–0.15 m
of the corrected samples. That is smaller than the localization errors
already measured on people in the same survey. A single-cell veto could
reject genuine people near shelving or map boundaries. Track 29 remains
reported and the optional profile adds no runtime map filter.

### Bounded lateral uncertainty in `suppression_v2`

The C++ tracker estimates a rough horizontal pixel scale from the
projected width divided by image-box width for the candidate's qualified
observations. With valid scale on a majority of votes, it sets the
confirmation neighborhood to `min(1.00 m, 0.60 m + 5 px × lower median scale)`.
Missing geometry falls back to 0.60 m. The scale is a proxy for how far
box-center jitter can move a distant projection in the map. It is not
a calibrated confidence interval.

The established neighbor still needs at least 20 qualified observations,
and the candidate-to-neighbor qualified ratio must be at most 0.18.
Outside 0.60 m, the established track also needs two independent 35° bearing
groups. A majority of qualified candidate observations must see the track
centers within 0.30 m of the same horizontal range. This targets lateral
splits while protecting a consistently nearer or farther person. The old
15-qualified-observation override still applies inside 0.60 m. In the
expanded neighborhood, the absolute override gives way to the directional
and relative evidence. The candidate can override suppression with two
reliable distinct-box frames or two qualified bearing groups, as before.
For tracks 1, 4 and 37 the final radii are 0.979, 0.878 and 0.866 m.

A distant, weak, laterally adjacent person who is never reliably co-detected
and is seen from one side can still be observationally indistinguishable
from a fragment. Conversely, fragments can survive if dispersed across
several bearings, strongly supported, or outside the bounded neighborhood.
The optional profile keeps weak tracks and their evidence for reassessment.
Association and merging still use 0.60 m. The original sequential profile
and the earlier experimental profiles remain selectable.

[Replay metrics, sensitivity, and validation commands](search_evaluation.md#follow-up-live-suppression-evaluation)

## Preserved baseline

The completed seed-42 run visited 39 waypoints and completed 180 headings
with zero navigation failures. The log contains 1,272 localized observations,
35 confirmed tracks, and 15 tentative tracks. At a 0.5 m offline matching
gate, all 12 actual people matched. The other 23 confirmed tracks included
8 inside the gate of an already matched person. Precision was 34.3%,
recall was 100%, and matched horizontal RMSE was 0.172 m. The 0.5 m scoring
gate is independent of the assignment's 0.6 m runtime association distance.

The baseline artifacts remain at their original paths.

- `.cse180-runtime/runs/randomized-seed42-n12-clean.log`
- `.cse180-runtime/populations/seed-42-n12.json`

The aggregate log holds terminal estimates and counters. Replaying the
original image-by-image observations or changing its depth settings would
require a new capture. The [baseline profile](../search/config/tracking_baseline.yaml)
reproduces sequential nearest-track association, per-track timestamp
deduplication, uniform means, the 100 m median, and two-image confirmation.
The detector and the fixed waypoint plan are shared by all profiles.

## Runtime tracking

- Match each complete image as a batch. The assignment chooses the largest
  set of one-to-one observation–track pairs inside 0.6 m in the map plane,
  then minimizes their total distance. Every unmatched detection starts a track.
- Consolidate after each batch and again before final reporting. Eligible
  tracks must have means within 0.6 m and compatible fragment centers.
  The retained centers from earlier merges prevent a chain of individually
  close fragments from fusing endpoints outside the gate. The oldest ID
  survives. Merges combine the observation records and count each exact
  image timestamp once. If a timestamp occurs in both histories, the
  surviving track's sample is used.
- Remember separations when two distinct projected boxes occur together
  with scores of at least 0.50 and box IoU of at most 0.25. That evidence
  survives a merge and can block a later one. Repeated delivery of an
  already processed image cannot create or confirm tracks in frame mode.
- Publish RViz `DELETE` entries for both the sphere and label of every
  retired ID. Deletions travel with the current marker snapshot so an RViz
  display can remove an old marker after receiving a later snapshot.
- Use one confirmation rule for the log, perception counters, and RViz.
  `confirmation_count` defaults to two distinct images and cannot be set
  below two. `minimum_views` defaults to one. Higher values require each
  additional view to differ from every chosen view by at least 0.75 m in
  camera position or 25° of bearing around the estimate.

The runtime consumes camera calibration, timestamped person boxes, depth,
and TF2. It matches depth by exact image stamp by default and uses the RGB
stamp for the camera-to-map transform.

## Depth and observation quality

The `median` method retains the original median of the valid pixels in
the center of each box. The `foreground` method looks for a supported near
band, splitting sorted optical depth at a gap greater than 0.25 m or a
band span greater than 0.65 m. It requires at least 30% of valid pixels,
the normal validity threshold, and at least 25% of valid pixels in the
central core. It uses the band's median if one qualifies and falls back
to the region median otherwise. These checks reduce sensitivity to tiny
foreground occluders and a predominantly distant background.

Each accepted observation retains the exact image stamp, map point,
detector confidence, image box, camera position, and depth quality.
Depth quality includes valid and total pixel counts, median depth, median
absolute deviation (MAD), selected depth, selected support, and selected
MAD. `depth_quality` weighting downweights distant or dispersed samples.
`depth_confidence` also applies a bounded detector-score multiplier.
Both are heuristic sensitivity settings. A detector score measures
classification confidence and supplies no calibrated position variance.

## Controlled measurements

The depth benchmark published identical synthetic images, person boxes,
intrinsics, and static TF to the C++ node in an isolated ROS domain.
It included four labeled targets, one with majority background pixels,
a distant false detection, and a short-lived false detection. It tested
all eight depth-method and cutoff combinations with the same frame tracker,
uniform weights, and two-image confirmation. Counts are `true positives /
false positives / misses` under a 0.5 m offline gate.

| Optical depth cap | Median | Foreground |
| --- | --- | --- |
| 5.8 m | 2 / 1 / 2 | 2 / 1 / 2 |
| 6.5 m | 3 / 1 / 1 | 3 / 1 / 1 |
| 8.0 m | 4 / 1 / 0 | 4 / 1 / 0 |
| 100 m | 3 / 3 / 1 | 4 / 2 / 0 |

At 100 m the foreground method recovered the 4 m target whose region median
was near 10 m. At 8 m range filtering removed that background before either
method computed its median. The matched-target error in this fixture was
within 0.000001 m because the input uses fixed calibration, pose, and known
depths. The fixture measures cutoff and estimator behavior under controlled
conditions. The 5.8 m plan refers to horizontal observation radius and the
filter measures optical-axis depth. The previous detector experiments
include a centered hit at about 8.03 m optical depth. [Detector evaluation](detector_evaluation.md)

Replaying the same 8 m foreground capture gave the following confirmation
sensitivity. The two-view rule required movement or a changed bearing, so
the stationary fixture confirmed zero people with that rule.

| Minimum images | True positives | False positives | Misses |
| --- | ---: | ---: | ---: |
| 2 | 4 | 1 | 0 |
| 3 | 4 | 0 | 0 |
| 5 | 3 | 0 | 1 |
| 10 | 1 | 0 | 3 |

A separate C++ replay fixture included a converging fragment, two nearby
people with simultaneous boxes, and higher-confidence far observations
with deliberately biased positions.

| Tracker and weight | True positives | False positives | Misses | Matched RMSE |
| --- | ---: | ---: | ---: | ---: |
| Baseline, uniform | 2 | 1 | 1 | 0.099 m |
| Frame, uniform | 3 | 0 | 0 | 0.173 m |
| Frame, depth quality | 3 | 0 | 0 | 0.118 m |
| Frame, depth and detector score | 3 | 0 | 0 | 0.134 m |

Consolidating the biased fragment increased its location error under
uniform weighting. Depth-quality weighting reduced that error in the
fixture. The baseline and frame rows score different sets of matched
people, so preserve both recall and matched errors when comparing a
new warehouse run.

## Reproduction and recommendation

Run the unit tests and controlled benchmark inside the sourced MRTP Jazzy
container. The benchmark needs an unused nonzero ROS domain and starts
perception-only nodes against synthetic topics.

```bash
bash tools/warehouse.sh build
bash tools/warehouse.sh test

source /opt/ros/jazzy/setup.bash
source /MRTP/MRTP/install/setup.bash
search_install=.cse180-runtime/$(uname -m)-$(/usr/bin/python3 -c 'import sys; print(sys.implementation.cache_tag)')/install
source "$search_install/setup.bash"
search_share=$(ros2 pkg prefix --share search)
search_bin="$(ros2 pkg prefix search)/lib/search"
ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 tools/benchmark_tracking.py "$search_bin" .cse180-runtime/runs/tracking-fixture-new
```

For the first warehouse comparison, use the [default profile](../search/config/tracking_default.yaml).
It changes the tracker while retaining the original depth and confirmation
settings. Then compare the [8 m foreground trial](../search/config/tracking_depth_trial.yaml)
in a separate short perception session. Keep uniform weighting and two-image
confirmation for that comparison. The fixture supports measuring three-image
confirmation and depth-quality weighting on later captures. Five or ten
images and a two-view requirement caused misses in the controlled test.

```bash
# Stop the previous project search node before starting another.
# The existing detector may keep publishing the same input.
bash tools/warehouse.sh perception \
  tracking_config:="$search_share/config/tracking_depth_trial.yaml" \
  observation_log:="$PWD/.cse180-runtime/runs/foreground-short.observations"

# After stopping that session, replay its accepted observations.
ros2 run search search_replay .cse180-runtime/runs/foreground-short.observations \
  baseline 2 uniform 1
ros2 run search search_replay .cse180-runtime/runs/foreground-short.observations \
  frame 3 depth_quality 1
```

When ready for a full comparison, choose a new output name and the baseline
or default profile. Use ground truth only in the offline scoring command.

```bash
bash tools/warehouse.sh full tracking_config:="$search_share/config/tracking_default.yaml" \
  observation_log:="$PWD/.cse180-runtime/runs/seed42-frame.observations" \
  2>&1 | tee .cse180-runtime/runs/seed42-frame.log

python3 tools/evaluate_run.py .cse180-runtime/runs/seed42-frame.log \
  --ground-truth .cse180-runtime/populations/seed-42-n12.json --gate 0.5
```

Use a fresh diagnostic filename for each session. The versioned text log
contains `depth` rows with region quality and both detection and depth image
stamps, along with `obs` rows containing accepted localization inputs.
`search_replay` groups the accepted rows by image stamp and calls the same
C++ tracker used by the node. A change to depth parameters needs another
pass over the images because the log stores summaries, not raw depth pixels.

## Limits and verification

The C++ tests cover convergence across the 0.6 m boundary, frame matching,
nearby distinct people, shared and repeated timestamps, weighted means,
transitive-merge protection, background depth and outliers, marker
deletions, configurable confirmation, and diagnostic round trips.
The depth sweep and tracking replay were controlled tests. A full
post-change warehouse survey is still needed to measure the change in
overcount, recall, and localization on the actual route.

People within 0.6 m who are never reliably co-detected can remain
ambiguous. Persistent false detections can still reach confirmation.
Strong simultaneous evidence and the fragment-center guard can also keep
some genuine duplicates apart. The foreground method can select a
supported occluder, and view diversity does not guarantee independent
localization errors. Observation records and retired IDs are kept for
the duration of a run.

## Remaining overcount in the second seed-42 survey

The second survey matched all 12 people but returned 24 confirmed
tracks. The original returned 35. The retrospective count sweep, map
overlays and localization metrics are in the search evaluation report.
[Full-run comparison](search_evaluation.md#seed-42-full-survey-comparison)

### Why tracks 14 and 37 can survive the 0.6 m gate

The logged centers of tracks 14 and 37 are 0.5924 m apart. Final
consolidation runs before the node prints the terminal counts and
positions. The gate alone permits this pair. A reliable same-image
separation vote or a retained fragment center more than 0.6 m from
the other fragment can still block it. Shared timestamps are
deduplicated on merge, so overlap is not a merge veto. Greedy nearest
pair ordering matters because a merge retains the historical centers
that constrain later merges. The two terminal records do not include
anchors, co-detection votes, or observation timestamps. The exact veto
for this historical pair is unresolved.

The existing tracking profile retains its original one-image separation
rule. The refined profile needs two distinct reliable co-detections for
durable separation. One vote temporarily protects both tracks.
Four later unique observations of either track without a second vote
allow reconsideration. A re-delivered stamp cannot add a vote.
The 0.6 m current and fragment-center guards are unchanged. Tests cover
transient vetoes, repeated simultaneous detections, shared timestamps,
and preservation of separation through merges. The optional merge audit
records candidate IDs, center distance, reason, vote counts, later
evidence, shared stamps, and the largest fragment distance checked.

### Furniture and depth

The two full logs show near-floor tracks in the west furniture bay.
In the original these were `(-11.217, 5.355, 0.396)` and
`(-14.136, 5.330, 0.412)`. In the second run they were
`(-10.891, 5.497, 0.431)` and `(-13.957, 5.424, 0.407)`.
The installed warehouse has two folding chairs at approximately
`(-11.5, 6.4)` and `(-14, 6.5)`, with a concrete barrier behind
them from the recorded north-side views.

YOLO reported zero person boxes in the 28 exact frames from those two
stationary chair views. Controlled zoom and rotation of the captured
RGB produced five subthreshold responses, with a maximum score of
0.444 against the live 0.50 cutoff. These views could not establish
the original detector trigger or rule out an intermittent false box
from a different viewpoint.

The manual-box experiment isolates the downstream mechanism.
Two boxes drawn around the chairs were injected into each real
RGB-D capture. The recorded TF, intrinsics and depth stayed fixed.
With median depth the tracker reported two points near the barrier,
`(-10.874, 5.322, 0.466)` and `(-14.374, 5.273, 0.474)`,
close to the historical false-track region. The median inflated
their projected box heights to about 1.17–1.22 m. Foreground depth
selected the nearer chair surfaces with heights of 0.81–0.89 m.
The filtered observations remained low, about 0.40–0.42 m in map Z.
The evidence rule confirmed one out of two injected tracks with
median depth and zero with either 8 m or 100 m foreground depth.
A simple five-count rule confirmed both under all three depth
settings. The injection models a persistent erroneous classification
and supplies no estimate of its frequency.
[Furniture scene](figures/overcounting/furniture-context.png) ·
[Offline injection boxes](figures/overcounting/furniture-injected.png)

### Confirmation and a real two-view comparison

The refined profile applies a joint plausibility check to confirmation
votes. A center below 0.50 m and a projected box shorter than 0.95 m
make a weak combination. Projected width and height are logged in
meters using the chosen optical depth and camera intrinsics. A short
box alone can still qualify when an upper body is visible. Each
vote also needs enough depth support, low dispersion, adequate
confidence and spatial agreement with the estimate. The preset admits
five coherent votes from two camera viewpoints, five especially
coherent and sufficiently confident votes from a single viewpoint,
or two high-quality votes with stricter confidence, depth and
position consistency. Singletons always remain tentative.
The same rule drives RViz, counters and terminal output.

The isolated evidence fixture included a two-image appearance, an
occluded upper body, a distant two-view person, and a persistent
low-object false detection. Count 2 matched all three people plus the
false object. Count 5 missed the brief and occluded people and kept
the false object. Count 10 kept only the object. The evidence rule
matched all three and rejected the false object. A separate simultaneous
two-person fixture and the C++ tests exercise separation independently
of the seed-42 placements.

The live trials also captured 16 frames of one person from the south
and 12 frame-clipped frames from the west. The camera repositioning
was separate from the autonomous search. Both methods associated the
two observed clusters with the same person. Neither inter-view mean
shift exceeded 0.6 m.

| Depth method | Inter-view XY shift | Uniform final XY error | Depth-weighted final XY error |
| --- | ---: | ---: | ---: |
| Median at 100 m | 0.279 m | 0.100 m | 0.113 m |
| Foreground at 8 m | 0.271 m | 0.108 m | 0.123 m |
| Foreground at 100 m | 0.271 m | 0.108 m | 0.123 m |

The west box's mean confidence was 0.665 and mean projected height
was about 1.24 m. Uniform fusion gave smaller absolute error in this
sample. The foreground estimator slightly reduced view-to-view
disagreement, and its separation of chair from background was the
substantive reason to select it. The 8 m cutoff supplied no further
benefit in these near views. A prior short warehouse capture contained
a localized real person at optical depth above 8 m, so the refined
profile retains the 100 m limit.
[South view](figures/overcounting/person-south.png) ·
[Frame-clipped west view](figures/overcounting/person-west.png)

The final foreground, uniform, evidence profile also confirmed the
person on the first two south frames alone and on the first five
frame-clipped west frames alone. These are subsets of the controlled
captures and preserve their exact timestamps. The normal build and test
command reported 36 tests, zero failures, and one existing skip.
The live robot returned to the staging area after the captures.

### Refined full validation

The refined profile leaves the original route and stationary timing
in place. It uses foreground depth at 100 m, uniform positions,
two-frame durable co-detection protection, and evidence confirmation
with a five-vote ordinary path. The profiles `original`, `tracking`,
and the existing timing profiles remain selectable. Depth-quality
weighting and 8 m foreground depth remain independent experiments.
The refined run completed all 39 stops and 180 headings and confirmed
18 tracks for 12 people. See the [full-survey comparison](search_evaluation.md#seed-42-full-survey-comparison).

Use fresh diagnostic filenames. The observation log adds projected
dimensions while replay can still read previous rows. Replay can compare
`frame`, `guarded`, and `evidence` policies using the same localized
inputs. The 87-domain synthetic fixtures and the recorded exact RGB-D
frames used the same C++ localization and tracker.

```bash
run="$PWD/.cse180-runtime/runs"
ros2 run search search_replay "$run/seed42-refined.observations" evidence 5 uniform 2 --explain
```

To replay the captured west-room inputs after sourcing the project
overlay, choose an unused ROS domain and new output directory.

```bash
bin="$(ros2 pkg prefix search)/lib/search"
west="$run/overcount-west"
ROS_DOMAIN_ID=86 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 tools/benchmark_tracking.py "$bin" "$run/furniture-replay-repeat" \
  --recorded-view "$west/south_facing" --recorded-view "$west/furniture_north" \
  --inject-boxes "$west/furniture-manual-boxes.json"
ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 tools/benchmark_tracking.py "$bin" "$run/person-replay-repeat" \
  --recorded-view "$west/person_south" --recorded-view "$west/person_west" \
  --recorded-truth .cse180-runtime/populations/seed-42-n12.json
```

## Refined run duplicate investigation

The existing evaluator matched all 12 people at 0.50 m. At 0.80 m its
duplicate audit classified all six excess tracks as fragments near those
same matched people. This wider threshold is for evaluation only. The
recorded audit supplies the exact terminal veto and the reproduced
C++ association trace shows which earlier merges created the anchors.

| Main / excess | Counts | Terminal XY gap | Veto and supporting evidence | Experimental disposition of excess observations |
| --- | ---: | ---: | --- | --- |
| [2 / 1](figures/duplicate_replay/tracks-2-1.png) | 39 / 39 | 0.711 m | Distance gate. The logged checks were outside the gate throughout. | All 39 join track 2's 39 observations in one confirmed track. |
| [21 / 27](figures/duplicate_replay/tracks-21-27.png) | 92 / 10 | 0.595 m | The merge of 21 with 26 retained center `(-12.136, 14.817)` from 26, 0.840 m from 27. | Nine join the main track after anchor revision, one remains tentative. |
| [12 / 41](figures/duplicate_replay/tracks-12-41.png) | 111 / 15 | 0.638 m | Distance gate. Track 41 is a distant, stable single-view cluster. | All 15 remain tentative. |
| [5 / 43](figures/duplicate_replay/tracks-5-43.png) | 100 / 16 | 0.577 m | The merge of 5 with 30 retained center `(0.941, 1.478)` from 30, 0.739 m from 43. | Seven join the main track after anchor revision, nine remain tentative. |
| [37 / 47](figures/duplicate_replay/tracks-37-47.png) | 76 / 5 | 0.611 m | Distance gate. Track 47 comes from the south while main observations come chiefly from the north. | Four associate to the main track, one remains tentative. |
| [38 / 49](figures/duplicate_replay/tracks-38-49.png) | 83 / 10 | 0.718 m | Distance gate. The excess cluster appeared at the south end of the route. | Seven associate to the main track, three remain tentative. |

All six pairs had zero shared retained timestamps and zero separation
votes between their constituent tracks throughout replay. The merge
audit exits early at the distance gate. The assignment and separation
trace independently verifies the zero votes. Earlier nearest-eligible
merges determined the historical centers that later blocked 21/27
and 5/43. Track 5 had 101 assignments and 100 retained observations
because a merge deduplicated one timestamp within its own lineage.
Tracks 41 and 43 were often seen together, consistent with the
separation of their corresponding people.

The diagnostic plots show each accepted observation, timestamped
assignment residuals, creation and merge events, running means for live
IDs and their ancestors, camera positions, detector confidence,
selected depth, depth support and dispersion. The plotted arrows
are reconstructed camera-to-detection rays. Separation marks show
reliable boxes associated to the plotted lineage and another track.

### Viewpoint and localization error

Tracks 1 and 2 have equal support and substantial camera motion. Their
mean bearings from the localized observation toward the camera are
77° and 7° respectively. Their median depths are 6.66 and 6.76 m and
their median projected widths are 0.521 and 0.493 m. The vector from
observation to model origin has median components of +0.271 and
+0.221 m along the camera-to-detection ray. This is consistent with
depth picking the camera-facing surface. Median cross-ray components
of +0.193 and −0.110 m indicate that a radial surface correction can
explain only part of the split. Box placement and map-frame pose error
are also plausible contributors.
The correction brings their current means to 0.599 m apart in
experimental replay. Their furthest historical centers are still
1.212 m apart at that decision, so the final merge also needs the
new anchor policy.

Tracks 27, 41, 43, 47 and 49 have camera baselines of 0.05–0.09 m
within each fragment, median selected depths of 8.16–13.30 m, median
detector confidence of 0.782–0.886 and median selected depth MAD of
0.024–0.037 m. Tracks 41 and 43 come from the same stop and have
0.49 and 0.54 m median cross-ray residuals in the same direction.
Tracks 27, 47 and 49 also have large cross-ray errors. Low depth
dispersion measures consistency within the selected region.
A consistent occluder, off-center box or biased camera pose can
still produce a coherent cluster in the wrong place.

The full observation capture contains localized points, box geometry,
camera translations and depth summaries. Testing different foreground
pixels or measuring systematic TF/robot pose error requires the raw
full-route RGB-D images and independently referenced camera poses.
Those inputs are unavailable for this run. The selected depth band's
individual pixels and the camera's full orientation are unavailable
in the observation log.

### Experimental changes and controlled replay

- Shift each measured XY point away from its camera along the
  horizontal viewing ray by 31% of the projected box width, with the
  width capped at 1 m. Apply the same corrected measurements to
  association, track means and evidence consistency. This is a bounded
  approximation of surface depth, and the 0.60 m association and
  current-center consolidation gates apply to the corrected points.
- Reconsider stale historical anchors when each track has at least
  five observations within 0.35 m of its current mean, those
  observations comprise at least half of each track, and the pair
  has no recorded distinct-box co-detection vote. The ordinary
  separation rules still apply. Replay identifies such merges as
  `anchor_revised`.
- Count only strong or persistent votes at up to 8 m optical depth
  toward the single-view shortcut. Beyond that distance, strong or
  persistent confirmation needs independent views among the
  qualifying votes. The regular five-vote, two-view path and
  the low-body/short-box filter still apply. Depth observations are
  accepted through the existing foreground limit of 100 m.

| Existing capture | Refined TP / FP / miss | Experimental TP / FP / miss | Refined → experimental XY RMSE |
| --- | ---: | ---: | ---: |
| Synthetic geometry, nearby pair 0.35 m apart | 2 / 0 / 1 | 2 / 0 / 1 | 0.000 → 0.000 m |
| Synthetic brief, clipped, distant two-view and low-object fixture | 3 / 0 / 0 | 3 / 0 / 0 | 0.022 → 0.165 m |
| Stationary synthetic RGB-D with multiple simultaneous boxes | 3 / 1 / 1 | 3 / 0 / 1 | <0.001 → <0.001 m |
| Real south and clipped west capture of the same person | 1 / 0 / 0 | 1 / 0 / 0 | 0.108 → 0.032 m |
| First two south frames | 1 / 0 / 0 | 1 / 0 / 0 | 0.169 → 0.267 m |
| First five clipped west frames | 1 / 0 / 0 | 1 / 0 / 0 | 0.245 → 0.240 m |
| Injected chairs with foreground depth | 0 / 0 / 0 | 0 / 0 / 0 | N/A |
| Injected chairs with median depth | 0 / 1 / 0 | 0 / 1 / 0 | N/A |

The nearby pair is retained in both configurations. The third synthetic
geometry target and the weak stationary foreground target were already
missed by refined. The synthetic evidence fixture places detections
at or near the model centers, so shifting them adds error. The
actual short-view errors also vary by direction. At 0.35, south-only
error rises to 0.287 m and the two-view error rises to 0.042 m.
The 8 m single-view cutoff rejects the additional false object in the
stationary RGB-D capture that reappears at 10 m. The 0.31 correction
and 8 m cutoff balance those observations with the seed-42 results.
An opposed-camera regression test exercises a 0.70 m raw surface
split and a genuinely outside-gate corrected point. Further tests
cover coherent anchor revision, persistent co-detection separation
and distant strong evidence.

Use `profile:=experimental` for the final live comparison.
People beyond 8 m seen from only one pose can be missed. Anchor
revision also retains the ambiguity between two close people who
never produce reliable distinct boxes in the same frame. The replay
reuses detections from one full route and cannot estimate unseen
viewpoints, detection changes, or full-route runtime.
[Offline metrics and exact validation commands](search_evaluation.md#seed-42-offline-tracker-replay)

## Context-aware secondary-track suppression

### Diagnosis of the five final fragments

The new seed-42 and seed-123 captures replay exactly under the unchanged
experimental profile: seed 42 produces 14 confirmed, 23 tentative and 20
retired tracks from 1,251 observations in 926 nonempty frames; seed 123
produces 15 confirmed, 25 tentative and 21 retired tracks from 1,494
observations in 1,127 frames.  IDs, counts and unrounded coordinates match the
live terminal records.  The only evaluation difference is expected rounding:
the live log prints millimetres while replay retains six decimals.

The positional-view count below uses the existing confirmation definition
(camera translation at least 0.75 m or bearing change at least 25 degrees).
The directional count uses only qualified observations and requires a
35-degree bearing change.  Thus a fragment can satisfy the old two-view rule
while still coming entirely from one side of a person.

| Seed, pair | Secondary support / main qualified support | Positional views / directional groups | Confidence q25 / median / q75 | Selected depth range; median | Median selected fraction / MAD | XY RMS dispersion | Created after first accepted observation; duration | Camera bearing range |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 42, 6/21 | 13 / 95 | 4 / 1 | .693 / .751 / .800 | 7.81–10.38; 8.95 m | .900 / .068 m | .103 m | 414.6 s; 6.6 s | −145.4° to −137.7° |
| 42, 0/34 | 8 / 69 (10 total) | 2 / 1 | .575 / .668 / .696 | 10.21–13.86; 12.09 m | .647 / .033 m | .192 m | 1046.5 s; 33.4 s | 77.5° to 95.6° |
| 123, 27/34 | 14 / 103 | 2 / 1 | .708 / .739 / .805 | 8.65–13.63; 11.74 m | .508 / .023 m | .175 m | 614.4 s; 40.2 s | −81.7° to −80.5° |
| 123, 24/42 | 3 / 137 | 1 / 1 | .768 / .798 / .802 | 6.02–6.58; 6.56 m | .970 / .026 m | .018 m | 816.3 s; 0.6 s | 90.2° to 91.0° |
| 123, 11/50 | 8 / 82 (11 total) | 3 / 1 | .630 / .806 / .820 | 6.24–20.63; 10.34 m | .939 / .046 m | .230 m | 950.9 s; 131.4 s | −37.2° to −10.5° |

All five pairs have zero shared timestamps and zero reliable distinct-box
co-detections.  Each secondary observation is nevertheless within 0.3–0.4 s
of a primary observation at least once, and every secondary observation is
within five seconds of one.  This alternating-frame pattern, one-direction
geometry, low support ratio and proximity to a well-established track support
the fragment interpretation.  Good detector scores and low within-region
depth MAD show why confidence or depth filtering alone is unsafe.

The 31% surface-to-center correction changes the five fixed-membership pair
distances from 0.793→0.681, 0.666→0.697, 0.722→0.689, 0.556→0.617 and
0.828→0.768 m.  It helps three pairs, hurts two and leaves all five outside
0.60 m.  Most secondary-to-primary error is transverse to the candidate's
viewing ray.  Increasing a radial correction therefore cannot reliably fix
these clusters and would harm other directions.

They survived because association and consolidation correctly reject their
0.617–0.768 m center distances at the required 0.60 m gate.  Fragment anchors
and separation votes only affect consolidation candidates inside that gate.
The experimental evidence confirmation can accept two strong, nearby samples
or five qualified samples and its positional view test can count camera motion
on the same side.  Before this change it had no relative neighborhood test.

### Reversible decision rule

Suppression is a report classification, not association or consolidation.
No observation or track is deleted, no observations are transferred, and
neither the 0.60 m assignment gate nor the 0.60 m merge gate changes.

For track `i`, let `Q_i` be the number of observations that have a valid depth,
at least 25% selected depth pixels, selected depth MAD at most 0.18 m,
confidence at least 0.55, horizontal residual at most 0.35 m, and do not meet
the existing low/short-body rejection.  Let `B_i` be the greedily selected
number of qualified camera bearings separated from every selected bearing by
at least 35 degrees.

The tracker first applies the unchanged experimental confirmation rule.  It
sorts those candidates by `(Q_i, total observations, inverse ID)`, so current
evidence rather than confirmation time determines precedence.  A candidate
`c` is suppressed by an already accepted track `e` exactly when:

```text
distance(c,e) <= 0.80 m
Q_e >= 20
Q_c < 15
Q_c / Q_e <= 0.15
reliable simultaneous distinct-box frames(c,e) < 2
B_c < 2
```

Otherwise it remains confirmed.  An isolated candidate has no influencing
neighbor and retains the experimental criteria, including the two-detection
minimum.  Only accepted established tracks can influence later candidates;
a suppressed track cannot cause cascading suppression.  Classification is
recomputed from all retained evidence after every frame and at final reporting.
It therefore supports promotion, demotion and position/support reassessment.

The rule considers absolute and relative support, camera direction, spatial
consistency, valid-depth support/MAD, detector confidence and pair-specific
simultaneous evidence.  Two reliable simultaneous boxes override suppression
even for a five-observation partially occluded person beside a 100+ observation
person.  Two qualified directions also override it without co-detection.
Comparable-support tracks and candidates reaching 15 qualified observations
remain separate.  These recall-protecting exits are deliberately asymmetric:
ambiguous one-direction evidence stays visible as `suppressed`, not deleted.

The suppression profile colors suppressed RViz markers purple and labels them
`suppressed`; they are not included in the live confirmed count or terminal
person list.  Reclassification replaces the same marker ID, so a demoted green
confirmed marker is updated immediately.  Consolidated track IDs still receive
the existing `DELETE` markers.  Optional merge diagnostics now include every
track's state, reason, influencing ID and evidence values; replay also logs
suppressed/confirmed transitions and final promotion/demotion totals.

### Configuration selection and limitations

The two-seed grid covered radius 0.70/0.80/0.85/0.90 m, nearby support
12/15/18 and support ratio 0.15/0.20/0.25.  Half of the 36 configurations
reached 12 TP, 0 FP and 0 misses on both recordings.  Radius 0.70 selected on
seed 42 fails on seed 123's 0.768 m fragment; 0.80 is the smallest cross-seed
choice.  Nearby support 12 retains 13- and 14-observation fragments; 15 is the
smallest successful value and matches the requested count baseline.  Ratio
0.15 is the most recall-protective successful value.  A focused sweep showed
no result change for established support 15/20/30 or bearing separation
30/35/45 degrees.  The middle values 20 and 35 are retained.

A genuine person with fewer than 15 qualified observations, one viewing
direction, no reliable co-detection and a much stronger neighbor within 0.80 m
remains intrinsically ambiguous and will be shown as suppressed until more
evidence arrives.  The controlled tests exercise every available override, but
they cannot replace a live clustered-population survey.  Suppression does not
change estimates, so it adds no localization error; replay cannot measure a
detector or viewpoint response not present in the recordings.

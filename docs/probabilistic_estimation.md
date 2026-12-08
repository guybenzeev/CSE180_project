# Probabilistic person estimation

## Progress

| Priority | Checkpoint |
| --- | --- |
| 0 | GitHub `main` verified at `3f5283c1692bde34f213e2802b2cfde3e57640a1`. Development is on `probabilistic-estimation`. |
| 1 | The C++ replay reproduced all live optimized terminal reports and counts. Verified the ten spawned seed-789 entries against the population utility's current-state record and added the three supplied original positions to a separate offline manifest. |
| 2 | An angular-only corroboration trial reduced confirmed tracks from 4 to 3 in practice and 20 to 14 in seed 789, keeping all 3 and all 13 matches respectively at 0.50 m. Radial-motion and strong single-view regression cases are in the test suite. |
| 3 | Implemented timestamped map-frame covariance propagation and a documented approximation for older recordings. Seed 42 refined and the south/west controlled recording supplied calibration residuals. |
| 4 | Implemented static XY filtering with Cholesky solves and Joseph covariance updates. Compared it to the existing uniform, depth-quality and depth-confidence estimates. |
| 5 | Grouped near-parallel viewing rays and limited each group to one equivalent observation. Nominal 95% ellipse coverage rose from 9/79 to 74/79 across matched full-run estimates. |
| 6 | Completed eight full-capture and eight controlled ablations, verified the launch arguments, and built and tested both ROS packages. The geometry-only candidate preserved all baseline matches. |
| 7–8 | Deferred multi-pixel centroid and existence modeling. Full-route raw RGB-D was unavailable, and the controlled results supported the simpler confirmation change. |

## Measurement clusters

The practice duplicate began 1.643 m from the main estimate and finished 0.969 m away. At confirmation, the camera had moved 0.767 m with less than 1° bearing change. Its median optical depth was 13.47 m, selected depth MAD was 0.032 m, median detector score was 0.745, and one of 18 boxes touched an image margin. The median radial residual fell from 0.220 to 0.024 m after the existing surface correction. The cross-ray residual remained −0.977 m.

Both optimized practice logs matched the replay's final IDs, coordinates at live precision and counts. The ten entries in the seed-789 population utility manifest matched its current-state record. Read-only Gazebo pose queries verified all thirteen XY entries, including the three omissions. The [13-person evaluation manifest](evaluation/practice-seed789.json) and the [three-person practice evaluation manifest](evaluation/practice.json) are evaluator inputs.

The table uses the surviving track's unique acquisitions and the 320 × 240 image boundaries, with clipping defined as a box edge within one pixel of the boundary. Bearing is the circular mean direction toward the camera with maximum absolute deviation. Residuals point from the observation to the matched person's origin. Positive radial residual means the observation is on the near side. The start gap uses the main track's mean immediately before the fragment was created.

| Main/fragment | Counts | Bearing (°) | Depth/MAD (m) | Confidence / clipped | Median raw → corrected XY (m) | Radial before → after / lateral (m) | Start gap (m) | First confirmation (sim s) / qualified votes |
| --- | ---: | ---: | ---: | ---: | --- | --- | ---: | ---: |
| Practice 4/18 | 235/18 | 167.8 ± 5.3 | 13.47/0.032 | 0.745/1 | (9.99, 21.00) → (10.19, 20.96) | 0.22 → 0.02 / −0.98 | 1.643 | 3556.401/8 |
| 2/5 | 189/17 | −94.7 ± 2.7 | 14.51/0.056 | 0.592/0 | (9.82, −3.57) → (9.83, −3.40) | −0.04 → −0.22 / −0.90 | 1.246 | 4935.102/9 |
| 0/8 | 155/47 | 167.0 ± 83.3 | 11.96/0.016 | 0.701/0 | (13.23, −3.21) → (13.36, −3.25) | 0.21 → 0.07 / 0.74 | 1.535 | 5705.901/9 |
| 2/39 | 189/23 | 151.3 ± 1.9 | 17.59/0.027 | 0.614/0 | (11.09, −2.80) → (11.29, −2.89) | 0.09 → −0.12 / −0.96 | 1.313 | 5463.801/6 |
| 54/40 | 26/7 | 92.4 ± 2.8 | 15.47/0.029 | 0.625/0 | (−4.56, −11.67) → (−4.56, −11.84) | 0.26 → 0.10 / −0.95 | Main formed later | 5470.500/5 |
| 50/41 | 66/10 | 95.9 ± 7.9 | 23.26/0.053 | 0.628/0 | (−3.02, −21.27) → (−3.01, −21.45) | 0.24 → 0.07 / −1.20 | Main formed later | 5467.002/7 |
| 2/57 | 189/38 | 156.4 ± 7.2 | 9.30/0.032 | 0.837/2 | (10.43, −4.30) → (10.63, −4.38) | 0.02 → −0.16 / 0.66 | 0.663 | 5705.400/7 |
| 15/62 | 87/3 | −74.8 ± 3.5 | 7.74/0.053 | 0.781/0 | (1.13, −6.49) → (1.08, −6.26) | −0.49 → −0.73 / −0.34 | 0.876 | 5789.901/2 |

The full-search logs give terminal results. The live merge logs show sampled classification state, and replay traces provide the exact confirmation acquisitions. All eight fragments had one 35° bearing group at their first confirmation. Track 18 and seed-789 tracks 5, 39 and 40 stayed tentative with angular-plus-lateral corroboration. Seed-789 track 62 met the strong single-view test on two acquisitions and finished with three. Track 41 had a narrow but laterally displaced set of far views. Track 8's broader bearing distribution and track 57's cross-ray residual illustrate why a revised confirmation rule leaves some fragments.

The prior opposite-side investigation found signed near-surface offsets of 0.22–0.27 m and a typical projected body width of about 0.522 m. Applying the existing 0.31 × capped-width shift reduced many radial offsets. The persistent lateral offsets in the table are several times the 0.20–0.28 m within-fragment RMS fluctuation in most distant examples. This points to viewpoint-dependent bias. Depth selection, box centering, occlusion and camera-pose error remain plausible contributors. The captures contain summary depth, projected points, boxes and camera translations. Independent pose truth and raw full-route RGB-D would be needed to distinguish those effects. [Earlier opposite-side diagnosis](tracking_improvements.md#viewpoint-and-localization-error)

## Viewpoint corroboration

Use qualified samples under the existing consistency, foreground support, dispersion and score conditions. For camera centers $c_i$ and current XY estimate $\mu$, form unit rays $r_i=(c_i-\mu)/\lVert c_i-\mu\rVert$. For the usual two-view policy, test every pair until one qualifies. A pair qualifies at 25° or more, including opposite views. Smaller angles qualify when both rays see at least 0.75 m of lateral displacement, computed as $\min(\lVert c_1-\mu\rVert,\lVert c_2-\mu\rVert)\lvert\sin\theta\rvert$, and $\theta$ is at least $\arctan(0.75/8)\approx5.36^\circ$. This uses the existing 0.75 m baseline, 25° separation and 8 m preferred single-view depth. A qualified lateral pair confirmed the controlled distant person that a fixed 25° rule missed.

Distinct acquisition stamps still count toward persistence. Additional time alone earns no geometric corroboration, and near-collinear motion along the ray earns no new view. The existing strong and persistent single-view paths still accept sufficiently coherent, well-supported observations. The rule uses YOLO score only in the existing detection-quality checks.

## RGB-D measurement covariance

For $q=[u,v,d]^T$, $p=[(u-c_x)d/f_x,(v-c_y)d/f_y,d]^T$, with $u,v$ taken from the actual sampled depth region. The pinhole derivative and projected covariance are

```text
J = [ d/fx    0       (u-cx)/fx ]
    [   0    d/fy     (v-cy)/fy ]
    [   0      0           1    ]
C_camera = J C_q Jᵀ
C_map = R C_camera Rᵀ
Q_xy = (R J)_xy C_q (R J)_xyᵀ + σ_map² I + σ_radial² r rᵀ
```

The C++ node uses the rotation $R$ from the same acquisition-timestamp TF2 lookup as the point transformation. The last term models residual uncertainty along the horizontal viewing ray after surface correction. The independent diagonal $C_q$ is an approximation. The depth variance includes $(1.4826\,\mathrm{MAD}_{\rm selected})^2$, a depth floor and the two-component mixture spread $p(1-p)(d_{\rm median}-d_{\rm selected})^2$, with $p$ the selected fraction of sampled pixels. The spread marks ambiguity when the selected band and the overall region disagree, including some partial occlusions. A tight background band can still be confidently wrong.

Calibration used corrected radial residuals and cross-ray residuals converted to equivalent pixels via projected width divided by box width. Observations were summarized within 30° bearing bins with at least two samples per clipping category. The seed-42 refined calibration capture had 45 unclipped and 24 clipped groups, with across-group cross-ray RMS of 7.91 and 15.10 px. The controlled south/west capture had one group per category with absolute cross-ray residuals of 2.99 and 28.23 px, respectively. The adopted scales are 8 px and 15 px, with the same scale used for the vertical pixel coordinate in the absence of a separate vertical calibration. The unclipped corrected radial group RMS was 0.263 m in seed 42, motivating a 0.26 m systematic-residual scale. Typical within-group radial deviations were 0.011–0.014 m. The 0.02 m depth floor is conservative at that scale. A 0.01 m map-plane numerical floor is roughly half a pixel's map displacement at the typical 4–6 m and 220 px focal length. These are aggregate scales, including unresolved pose and box effects. The model does not estimate AMCL covariance. No pose covariance was available at the measurement stamps, and YOLO score is absent from $C_q$.

New covariance-enabled observation logs store image dimensions and the two horizontal rows of $RJ$. Older logs include depth, the camera translation and projected box dimensions. For those records the depth derivative is recovered from $(p_{\rm map}-c)/d$, and projected width divided by pixel width gives the pixel scale. The lateral pixel derivative uses the horizontal ray's perpendicular, assuming a level camera and small optical offset. The horizontal effect of the vertical pixel coordinate is unavailable in legacy rows. An isotropic 0.50 m standard deviation is used if the projection scale is unavailable, comparable to the lateral eight-pixel scale at the longer observed ranges. Consequently the historical replays approximate the exact runtime projection on the new diagnostic format.

## Static estimation and correlation

For a stationary person use $A=I$, $H=I$, and zero process noise. A track starts at its first position and observation covariance. For each new eligible observation the estimator uses $S=\Sigma+Q$ and solves $SK^T=\Sigma$ by Cholesky factorization. It updates the mean and uses the symmetric Joseph form.

```text
mu_new = mu + K (z - mu)
Sigma_new = (I - K) Sigma (I - K)ᵀ + K Q Kᵀ
```

Under independent unbiased Gaussian measurements this is covariance-weighted fusion with no additional information from the static prediction step. Coherent lateral biases can pass the spatial gate and remain in the estimate. A large innovation can also come from the first good observation of a biased track. The coherent residuals and absence of independent pose truth gave little basis for adding robust innovation weighting to the filter.

The correlation ablation assigns observations to the nearest existing viewing ray within 25°, or starts a new group. Within a group, the representative uses $I_g=\sum_i Q_i^{-1}/n_g$ and $b_g=\sum_i Q_i^{-1}z_i/n_g$. The equivalent observation has mean $I_g^{-1}b_g$ and covariance $I_g^{-1}$. The same static filter fuses the group representatives. This bounds the influence of a long stationary burst to one equivalent measurement and still favors lower-variance samples within that burst. Similar bearings remain grouped across time gaps. Different group representatives can still share calibration and pose errors. On a permitted track merge, the groups are rebuilt in stamp order from unique retained evidence. The node reports actual acquisition counts in all modes.

## Replay results

One-to-one matching maximizes the match count and minimizes XY distance within 0.50 m. For the separate 1.00 m fragment audit, an unmatched estimate within 1.00 m of an already matched truth is a possible duplicate. Unmatched estimates farther away need trace review for attribution. The practice track 18 and seed-789 tracks 5 and 41 are examples where the trace suggests fragmentation beyond this audit radius.

Entries are **matched / confirmed**. The full-run captures include two practice configurations and multiple runs with the same seed. Seed 42 refined was used for calibration. Seed 123, seed 456 and seed 789 did not supply covariance coefficients. The practice optimized and seed-789 optimized captures were also used to diagnose geometry.

| Capture | Demo optimized | Geometry | Kalman | Grouped Kalman | Geometry + grouped | Geometry + Kalman | Angle only |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Practice, experimental capture | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 |
| Practice, optimized capture | 3/4 | 3/3 | 3/4 | 3/4 | 3/3 | 3/3 | 3/3 |
| Seed 789 plus practice | 13/20 | 13/17 | 13/20 | 13/20 | 13/18 | 13/17 | 13/14 |
| Seed 42, refined capture | 12/12 | 12/12 | 12/12 | 12/13 | 12/13 | 12/12 | 12/12 |
| Seed 42, experimental capture | 12/14 | 12/14 | 12/14 | 12/14 | 12/14 | 12/14 | 12/12 |
| Seed 123, experimental capture | 12/15 | 12/14 | 12/15 | 12/14 | 12/14 | 12/15 | 12/14 |
| Seed 123, suppression capture | 12/16 | 12/14 | 12/16 | 12/16 | 12/14 | 12/14 | 12/12 |
| Seed 456, suppression v2 capture | 12/15 | 12/15 | 12/14 | 12/14 | 12/14 | 12/14 | 12/14 |

| Capture | Geometry precision / recall / F1 | Possible fragments before → after | Outside 1 m before → after | Mean / RMSE / max matched XY error in metres for both profiles |
| --- | ---: | ---: | ---: | ---: |
| Practice, experimental | 100 / 100 / 100% | 0 → 0 | 0 → 0 | 0.175 / 0.183 / 0.215 |
| Practice, optimized | 100 / 100 / 100% | 0 → 0 | 1 → 0 | 0.159 / 0.168 / 0.230 |
| Seed 789 plus practice | 76.5 / 100 / 86.7% | 5 → 3 | 2 → 1 | 0.138 / 0.159 / 0.272 |
| Seed 42, refined | 100 / 100 / 100% | 0 → 0 | 0 → 0 | 0.139 / 0.157 / 0.291 |
| Seed 42, experimental | 85.7 / 100 / 92.3% | 2 → 2 | 0 → 0 | 0.132 / 0.147 / 0.255 |
| Seed 123, experimental | 85.7 / 100 / 92.3% | 3 → 2 | 0 → 0 | 0.126 / 0.139 / 0.238 |
| Seed 123, suppression | 85.7 / 100 / 92.3% | 3 → 2 | 1 → 0 | 0.144 / 0.161 / 0.273 |
| Seed 456, suppression v2 | 80.0 / 100 / 88.9% | 2 → 2 | 1 → 1 | 0.116 / 0.127 / 0.201 |

### Pooled full-run metrics

The totals count each replayed run, including repeated populations. Timing is the sum of seven-run median tracking times per capture in container `a2795dfc1d74`. The timed region includes per-frame track association, estimation, merging and classification. It excludes parsing, terminal output, RGB-D processing, detector inference and navigation.

| Variant | Confirmed | TP / missed | Fragment audit / other FP | Precision / recall / F1 | Mean / RMSE / max (m) | Tracking (ms) | Inside nominal 95% ellipse |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Demo optimized, uniform | 99 | 79/0 | 15/5 | 79.8 / 100 / 88.8% | 0.135 / 0.151 / 0.291 | 723.2 | — |
| Geometry only | 92 | 79/0 | 11/2 | 85.9 / 100 / 92.4% | 0.135 / 0.151 / 0.291 | 738.1 | — |
| Kalman only | 98 | 79/0 | 16/3 | 80.6 / 100 / 89.3% | 0.135 / 0.148 / 0.285 | 756.9 | 9/79 |
| Grouped Kalman | 98 | 79/0 | 15/4 | 80.6 / 100 / 89.3% | 0.144 / 0.156 / 0.325 | 714.6 | 74/79 |
| Geometry + grouped Kalman | 93 | 79/0 | 11/3 | 84.9 / 100 / 91.9% | 0.144 / 0.156 / 0.325 | 829.1 | 74/79 |
| Geometry + Kalman | 92 | 79/0 | 11/2 | 85.9 / 100 / 92.4% | 0.135 / 0.148 / 0.285 | 767.5 | 9/79 |
| Angle only | 84 | 79/0 | 4/1 | 94.0 / 100 / 96.9% | 0.135 / 0.151 / 0.291 | 775.5 | — |
| Depth-quality mean | 99 | 79/0 | 17/3 | 79.8 / 100 / 88.8% | 0.129 / 0.142 / 0.263 | 735.7 | — |
| Depth-confidence mean | 99 | 79/0 | 17/3 | 79.8 / 100 / 88.8% | 0.130 / 0.143 / 0.266 | 755.3 | — |

The largest capture took 216.4 ms in baseline replay and 242.2 ms with the geometry candidate, about 26 ms more across 1,376 observation frames. The prior live optimized runs measured 915.36 and 945.59 simulated seconds. Replay provides a tracker-cost estimate, with live duration and detector scheduling still to be verified for the candidate.

The 95% calibration check tests the squared Mahalanobis error of each matched estimate against 5.991. In held-out-for-calibration seed 789, independent and grouped coverage was 2/13 and 12/13. The corresponding median squared errors were 45.24 and 1.20. This is a conditional check on matched people with an approximate legacy projection, repeated populations and shared poses. It still exposes the independent filter's excessive certainty and shows the effect of limiting repeated information. Grouping increased pooled position RMSE, and adding it to geometry reported one extra unmatched estimate. The ungrouped filter improved pooled RMSE by about 3 mm with geometry, produced the same total unmatched count and gave poorly calibrated ellipses. Uniform estimation paired with the lateral geometry rule is the candidate.

### Controlled replay and regression

| Controlled recording | Expected | Baseline matched / confirmed | Geometry | Kalman | Grouped | Geometry + grouped | Angle only |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Close simultaneous detections | 3 | 2/2 | 2/2 | 2/2 | 2/2 | 2/2 | 2/2 |
| Brief, occluded and distant people plus low object | 3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 2/2 |
| Stationary synthetic RGB-D | 4 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 |
| South and clipped west | 1 | 1/1 | 1/1 | 1/1 | 1/1 | 1/1 | 1/1 |
| Brief south | 1 | 1/1 | 1/1 | 1/1 | 1/1 | 1/1 | 1/1 |
| Brief clipped west | 1 | 1/1 | 1/1 | 1/1 | 1/1 | 1/1 | 1/1 |
| Injected chairs, foreground | 0 | 0/0 | 0/0 | 0/0 | 0/0 | 0/0 | 0/0 |
| Injected chairs, median | 0 | 0/1 | 0/0 | 0/1 | 0/1 | 0/0 | 0/0 |

The two synthetic misses in the uniform baseline carried through to the geometry candidate. Separate C++ regression tests cover 0.35–1.20 m co-detected tracks, unequal support, singleton rejection, opposite-side observations, strong brief and clipped people, radial movement with negligible bearing change and lateral recovery. New estimation tests verify non-diagonal propagation and diagnostic serialization, the closed-form two-observation fusion, positive-definite covariance after 10,000 updates and the effect of a 100-image correlated burst on both covariance and reported count. The Docker build succeeded for both packages. Colcon reported 58 tests, zero errors, zero failures and one existing skip. The detector linter emitted its existing fork warnings.

## Assignment compliance and live recommendation

- Both profiles use the same ROS packages, pretrained detector, `Detection2DArray` headers, bounding-box depth sampling, pinhole intrinsics, acquisition-time TF2 and C++ tracking. Both use the optimized 27-waypoint, 128-heading plan, its scan timing, Nav2 speeds, detector worker and weights, `use_sim_time:=true`, live markers and the return-to-start behavior. The separate Gazebo launch continues to choose the SDF.
- The observation-to-current-mean and current-mean-to-current-mean Euclidean gates remain 0.60 m in all ablations. Neither confirmation variant accepts a singleton or reads ground truth, random seeds, identities or expected counts. The existing optimized surface correction and reevaluation of historical merge anchors are potential ambiguities if the assignment interprets the gate against raw visible-surface points or every historical pair. Submitted baseline `original` retains sequential association. See the [assignment audit](search_evaluation.md#final-cse180-compliance-audit).
- `demo_probabilistic` subsequently passed a live seed-789 survey with 13/13 matches, 17 reports and 951.16 simulated seconds. Use it for the demo and keep `demo_optimized` as the earlier live-validated fallback. The [follow-up report](systematic_localization.md) describes the remaining systematic bias and the replay-only `demo_resolved` candidate.

## Reproduction

These commands use the existing container and create new outputs.

```bash
docker exec -w /MRTP/CSE180/src/CSE180_project a2795dfc1d74 \
  bash -c 'bash tools/warehouse.sh build && bash tools/warehouse.sh test'
docker exec -it -w /MRTP/CSE180/src/CSE180_project a2795dfc1d74 bash
```

From the container project directory, reproduce the full replay matrix and the two baseline traces.

```bash
source /opt/ros/jazzy/setup.bash
source /MRTP/MRTP/install/setup.bash
abi=$(/usr/bin/python3 -c 'import sys; print(sys.implementation.cache_tag)')
source ".cse180-runtime/$(uname -m)-$abi/install/setup.bash"
replay="$(ros2 pkg prefix search)/lib/search/search_replay"
out=$(mktemp -d "$PWD/.cse180-runtime/runs/probabilistic-replay.XXXXXX")
python3 tools/evaluate_probabilistic.py "$replay" --repetitions 7 > "$out/metrics.json"
for name in pilot-optimized pilot-seed789-optimized; do
  "$replay" ".cse180-runtime/runs/$name.observations" evidence 5 uniform 2 \
    --surface-to-center .31 --revisable-fragments 5 --single-view-max-depth 8 \
    --single-view-max-height 3 --map-bounds -15.1 -25 0 30.1799993254 50.2199988782 \
    --explain --trace > "$out/$name.trace"
done
```

Only when ready for an authorized live comparison, run against the already
running warehouse. Use the corresponding truth file for the running world.
The seed-789 command below applies to the verified 13-person population.

```bash
set -o pipefail
out=$(mktemp -d "$PWD/.cse180-runtime/runs/geometry-live.XXXXXX")
bash tools/warehouse.sh full profile:=demo_probabilistic \
  observation_log:="$out/search.observations" merge_diagnostic_log:="$out/search.merge.log" \
  2>&1 | tee "$out/search.log"
python3 tools/evaluate_run.py "$out/search.log" --gate .50 \
  --ground-truth docs/evaluation/practice-seed789.json --output "$out/evaluation.json"
```

Use `profile:=demo_optimized` in a fresh output directory for the live control. For a separate covariance trial, pass `position_estimation:=kalman` or `position_estimation:=viewpoint_kalman` to the launcher. With observation logging enabled, these modes also record the exact map projection derivative for replay.

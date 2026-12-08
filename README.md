# CSE180 Warehouse Person Search

## 1. Project overview

A simulated TurtleBot 4 autonomously searches a warehouse for stationary people. The project uses ROS 2 Jazzy, Gazebo, Nav2, and the MRTP Navigator. It visits hardcoded observation waypoints, scans with Spin actions, publishes person locations in RViz, and returns to its starting pose. The final report gives map coordinates and actual supporting detection counts.

Use `demo_calibrated` for the live demo, which keeps this warehouse and moves only the people. It corrects the supplied map with an offline calibration fitted to Gazebo **robot** poses from one pilot run. No person positions were used, and the node reads no ground truth at run time. Use `demo_refined` if the calibration is not allowed or the layout changes. [Scan-refined robot pose](docs/scan_pose_refinement.md) Use `original` to reproduce the strict sequential assignment implementation.

```mermaid
flowchart LR
    RGB["RGB image"] --> YOLO["Python YOLO detector"]
    YOLO -->|"Stamped Detection2DArray"| SEARCH["C++ search node"]
    DEPTH["Depth image, camera_info, and TF"] --> SEARCH
    SEARCH --> TRACK["Map-frame localization and tracking"]
    TRACK --> OUT["RViz markers and final report"]
    SEARCH <-->|"Waypoints, Spin, and return"| NAV["MRTP Navigator and Nav2"]
```

## 2. Implementation

- **Detection.** The Python `detector` package runs pretrained YOLO11n on the CPU and publishes person boxes as `vision_msgs/msg/Detection2DArray` with the original image header and acquisition timestamp. The demo profiles use a bounded inference worker.
- **RGB-D localization.** The C++ `search` package pairs detections with aligned depth by acquisition time, estimates depth from valid bounding-box pixels, projects through `camera_info` intrinsics, and transforms the resulting point into `map` using TF2 at the measurement timestamp. The experimental tracker configuration selects a foreground depth band and applies a surface-to-center correction.
- **Tracking.** The strict baseline processes detections sequentially. More recent profiles associate detections jointly by frame and add consolidation and confirmation checks. Observation association and track consolidation retain the required **0.60 m Euclidean XY gates**. Singletons cannot become final reports. Ground truth is used only for offline evaluation, except for the robot poses used to fit the `demo_calibrated` map calibration.
- **Measurement uncertainty and confirmation.** The tracker propagates pixel and depth uncertainty through the pinhole Jacobian and the camera-to-map rotation, then uses the horizontal covariance. The recommended profiles use viewing range for single-view confirmation and group correlated observations when assessing large-angle corroboration. Angular change and lateral translation provide geometric evidence. They retain uniform position updates. Kalman and viewpoint-grouped fusion are available for experiments.
- **Robot pose.** `demo_refined` and `demo_calibrated` align each laser scan with the map to correct AMCL drift before projecting detections, and reseed AMCL for the return leg. `demo_calibrated` also removes the map's distortion relative to Gazebo, which is up to about 0.27 m. [Scan-refined robot pose](docs/scan_pose_refinement.md)
- **Search and visualization.** The C++ node coordinates navigation and observations in simulation time, publishes `MarkerArray` on `/found_people`, prints the final tracks and their detection counts, and commands a return to the initial pose.

[Search implementation](docs/search_implementation.md) · [Detector implementation](docs/detector_implementation.md) · [Confirmation pathways](docs/confirmation_pathways.md)

## 3. Installation and setup

You need Git, GNU Make, Docker with Linux containers, and internet access for the container images, Python packages, and checkpoint. MRTP supplies the Jazzy, Gazebo, Nav2, and TurtleBot 4 environment. On Docker Desktop 4.34 or later, enable **Settings → Resources → Network → Enable host networking**, then apply and restart. This lets the ROS and noVNC containers share host networking. [Docker host networking](https://docs.docker.com/engine/network/drivers/host/)

**On the host**, run the following from the directory that will contain the course repository.

```bash
git clone https://github.com/stefanocarpin/MRTP.git
git -C MRTP switch --detach 09aee3e8aa8a173be27c7b4fbefd00c095826f96
mkdir -p MRTP/CSE180/src
git clone --branch probabilistic-estimation https://github.com/guybenzeev/CSE180_project.git MRTP/CSE180/src/CSE180_project
cd MRTP/docker
make build-image
make vnc
make bash
```

The published `probabilistic-estimation` branch predates `demo_refined` and `demo_calibrated`. To use them, put this copy of the project, for example from the submitted zip, at `MRTP/CSE180/src/CSE180_project` instead of cloning it.

Open [noVNC](http://localhost:8080/vnc.html) in your host browser and connect. Keep the MRTP container open. From another host terminal in `MRTP/docker`, run `make shell` to open another shell in that container. If several MRTP containers are running, use `docker ps` and `docker exec -it <container-name> bash` to select the intended one. [MRTP Docker instructions](https://github.com/stefanocarpin/MRTP/blob/09aee3e8aa8a173be27c7b4fbefd00c095826f96/docker/README.md)

**Inside Docker**, build the course underlay first, then set up and build the project.

```bash
source /opt/ros/jazzy/setup.bash
cd /MRTP/MRTP
# Limited parallelism avoids running out of memory on 8 GB Docker VMs.
MAKEFLAGS=-j4 colcon build --executor sequential

cd /MRTP/CSE180/src/CSE180_project
bash tools/warehouse.sh setup
bash tools/warehouse.sh build
bash tools/warehouse.sh test
```

The wrapper loads Jazzy and the built MRTP underlay. Set `MRTP_INSTALL` to your course install directory if it differs from `/MRTP/MRTP/install`. The setup command installs the pinned CPU detector dependencies in a virtual environment and verifies the YOLO11n checkpoint checksum. The project stores the environment, checkpoint, and build overlay under the bind-mounted `.cse180-runtime/` directory, so they survive container replacement on the same platform.

## 4. Running the project

Run the commands below **inside Docker** from `/MRTP/CSE180/src/CSE180_project`. Use a separate shell for the simulator and wait for Gazebo and Nav2 to initialize.

```bash
bash tools/warehouse.sh sim
```

Run the standalone detector to inspect its output. Optionally run passive localization in a second shell with `bash tools/warehouse.sh perception`.

```bash
bash tools/warehouse.sh detector
```

Stop standalone detector and perception processes before starting a combined launch. The short demo uses the first two search waypoints and then returns to its start. The full command covers the selected route.

```bash
bash tools/warehouse.sh demo profile:=demo_calibrated
# Run separately for a full survey.
bash tools/warehouse.sh full profile:=demo_calibrated
```

For the supplied RViz layout, run `bash tools/warehouse.sh rviz`. To configure RViz manually, choose `map` as the fixed frame, add a **MarkerArray** display for `/found_people`, and use **Reliable** reliability and **Transient Local** durability. Green markers indicate confirmed tracks, and amber markers indicate tentative tracks.

![RViz visualization of localized people](docs/figures/localization_rviz.png)

### Demo day

Build everything beforehand. Copy the official `demo_world.sdf` to `/MRTP/MRTP` inside the container, then start the simulator.

```bash
bash tools/warehouse.sh sim world:=/MRTP/MRTP/demo_world.sdf
```

Once Gazebo and Nav2 are ready, start the search in a second container shell.

```bash
bash tools/warehouse.sh full profile:=demo_calibrated
```

Allow about 18 minutes. The final list of people prints after the robot returns to its start. To rehearse, use `pilot_world.sdf` in the same way.

### Profiles

| Profile | Route and purpose |
| --- | --- |
| `original` | Strict sequential assignment baseline with median depth, 0.60 m gates, and singleton rejection. Standard stationary route. |
| `tracking` | Default wrapper profile. Frame-level assignment and protected consolidation on the standard route. |
| `refined` | Standard route with evidence-based confirmation and additional measurement quality checks. |
| `experimental` | Standard route with foreground depth, surface correction, and revisable fragment consolidation. |
| `suppression` | Historical experiment adding a secondary hypothesis policy to the experimental tracker. |
| `suppression_v2` | Follow-up suppression experiment with range-dependent lateral corroboration. |
| `optimized` | Adaptive stationary dwell experiment using the default tracker. |
| `sweep` | Experimental moving scan with stationary fallback, using the default tracker. |
| `demo_optimized` | Experimental tracker on the 27-waypoint, 128-heading route with bounded inference. Live-validated fallback. |
| `demo_probabilistic` | Same demo route with angular and lateral viewpoint corroboration. |
| `demo_resolved` | Same demo route with a transverse uncertainty check for small-angle lateral corroboration. Live-validated fallback. |
| `demo_uncertainty` | Adds viewing-range single-view checks and covariance grouped by viewing direction for large-angle confirmation. |
| `demo_refined` | `demo_uncertainty` with scan-refined robot poses and a corrected return. Fallback without calibration. |
| `demo_calibrated` | Recommended. `demo_refined` plus the warehouse map calibration. Valid only for this map and layout. |

[Wrapper profile definitions](tools/warehouse.sh) · [Tracking configurations](search/config) · [Assignment compliance audit](docs/search_evaluation.md#final-cse180-compliance-audit)

### Custom practice world

Place your SDF inside the host MRTP checkout so the container can see it under `/MRTP`. Start the simulator with that SDF in place of the default world.

```bash
read -r -p 'Path to your practice SDF inside Docker: ' world_sdf
bash tools/warehouse.sh sim "world:=$(realpath -- "$world_sdf")"
```

The custom SDF and its model resources must be readable by the course launcher. Person placements can change within the warehouse layout. If you change the layout, the map, navigation configuration, and hardcoded route must still agree with the world.

### Randomized populations and scoring

With the simulator running and autonomous search stopped, use the following commands in a single project shell. The dry run previews placements. The next command actually spawns the additional people and saves the ground truth. Stop the search launch with Ctrl-C after the final report before evaluating or clearing the population.

```bash
source /opt/ros/jazzy/setup.bash
source "${MRTP_INSTALL:-/MRTP/MRTP/install}/setup.bash"
abi=$(/usr/bin/python3 -c 'import sys; print(sys.implementation.cache_tag)')
platform=".cse180-runtime/$(uname -m)-$abi"
python="$platform/venv/bin/python"

set -o pipefail
mkdir -p .cse180-runtime/runs
run=$(mktemp -d "$PWD/.cse180-runtime/runs/search.XXXXXX")
"$python" tools/populate_warehouse.py spawn --count 5 --seed 123 --dry-run
"$python" tools/populate_warehouse.py spawn --count 5 --seed 123 --output "$run/truth.json"
"$python" tools/populate_warehouse.py list

bash tools/warehouse.sh full profile:=demo_calibrated \
  "observation_log:=$run/search.observations" \
  "merge_diagnostic_log:=$run/search.merge.log" 2>&1 | tee "$run/search.log"

"$python" tools/evaluate_run.py "$run/search.log" \
  --ground-truth "$run/truth.json" --gate 0.50 --output "$run/metrics.json"
"$python" tools/populate_warehouse.py clear
```

Verify the manifest before scoring. The utility recognizes the two original people by name in the default warehouse. For custom SDFs, add any pre-existing people the utility missed to a separate offline manifest and score against that file. `clear` removes the managed additions and restores any default originals removed by the utility. The **0.50 m evaluation gate** is for one-to-one ground-truth matching. [Randomized testing](docs/randomized_testing.md) · [Seed 789 manifest](docs/evaluation/practice-seed789.json) · [Seed 2026 manifest](docs/evaluation/practice-seed2026.json)

## 5. Experimental results

The demo route reduced the standard 39 waypoints and 180 headings to 27 and 128. It reached **97.36% modeled geometric coverage** at the 7.8 m planning setting, which estimates potential visibility under model assumptions. The optimized practice run took **915.36 simulated seconds**, down 31.0% from 1,325.72 simulated seconds for the earlier experimental profile on the same world. The optimized run took **927.03 wall seconds**. [Route and runtime evaluation](docs/demo_optimized.md)

**Live randomized surveys.** An evaluated match is a one-to-one XY match within 0.50 m. Times use the simulation clock. The last two surveys in this table each completed all 27 waypoints and 128 headings and returned to their starting pose.

| Population | Profile | Matches / actual | Reports | Precision | Recall | F1 | Matched XY RMSE | Simulated time |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Practice + seed 789 | `demo_optimized` | 13/13 | 20 | 65.00% | 100% | 78.79% | — | 945.59 s |
| Practice + seed 789 | `demo_probabilistic` | 13/13 | 17 | 76.47% | 100% | 86.67% | — | 951.16 s |
| Practice + seed 789 | `demo_resolved` | 13/13 | 15 | 86.67% | 100% | 92.86% | — | 954.62 s |
| Practice + seed 789 | `demo_uncertainty` | 13/13 | 13 | 100% | 100% | 100% | 0.185 m | 950.92 s |
| Practice + unseen seed 2026 | `demo_uncertainty` | 12/12 | 14 | 85.71% | 100% | 92.31% | 0.174 m | 995.01 s |

The seed 789 `demo_uncertainty` run recovered from one navigation action failure. Seed 2026 had zero navigation, TF, synchronization, or observation timeout failures and returned within 0.020 m of its start. [Search evaluation](docs/search_evaluation.md) · [Seed 2026 analysis](docs/radial_localization_bias.md)

**Scan refinement and map calibration.** These runs use the same 0.50 m matching gate. Replay rows push recorded sensor data through the search node. The last two rows share one recording of a world with seven people in new positions and six unmapped objects. None of these populations was used to fit the calibration.

| World | Profile | Matches / actual | Reports | XY RMSE | Max error |
| --- | --- | ---: | ---: | ---: | ---: |
| Pilot + unseen seed 31415 | `demo_uncertainty`, replay | 12/12 | 13 | 0.169 m | 0.281 m |
| Pilot + unseen seed 31415 | `demo_refined`, replay | 12/12 | 12 | 0.159 m | 0.254 m |
| Pilot + unseen seed 31415 | `demo_calibrated`, live | 12/12 | 12 | 0.087 m | 0.138 m |
| New people, seed 777 | `demo_refined`, live | 7/7 | 7 | 0.157 m | 0.236 m |
| New people, seed 777 | `demo_calibrated`, replay | 7/7 | 7 | 0.075 m | 0.117 m |

The live seed 777 run completed all 27 waypoints and 128 headings without an action failure, in 923.16 simulated seconds and 1,092.68 wall seconds. [All refinement results](docs/scan_pose_refinement.md#results)

**Offline replay.** Across 12 archived full captures, `demo_uncertainty` matched all 130 truth entries with 135 reports, yielding 96.30% precision, 100% recall, 98.11% F1, and 0.1611 m pooled matched XY RMSE. The wider audit replayed 76 streams, including the full captures and eight scored controls for cases such as nearby people, occlusion, and distant or brief views. Some full captures reuse a population. [Replay inventory and ablations](docs/radial_localization_bias.md#replay-and-acceptance)

**Controlled detector tests.** Both tested person models, centered near 8 m, produced 30/30 detection hits at 640 px in the controlled trials. In a separate ROS replay benchmark, the inference worker completed 3.50 detection arrays per second versus 1.25–1.37 with inline inference. Median acquisition-to-publication latency fell from 721–802 ms to 310–320 ms. [Detector evaluation](docs/detector_evaluation.md) · [Detector runtime benchmark](docs/runtime_optimization.md)

## 6. Research and technical investigations

- Depth often measures the visible body surface. Clipping, small boxes, and biased pixel centers can yield separated estimates for the same person. Covariance propagation models how pixel and depth uncertainty affect map XY, while the distance gates limit when estimates can be associated or consolidated. [Probabilistic estimation](docs/probabilistic_estimation.md) · [Systematic localization](docs/systematic_localization.md)
- Moving toward a person provides little angular diversity. Later profiles credit angular and lateral geometry, apply projected uncertainty to confirmation, and group similar viewpoints so repeated frames do not overstate independent evidence. The grouped-confirmation profile keeps high-quality single-view pathways. [Confirmation pathways](docs/confirmation_pathways.md)
- Seed 2026 produced two extra reports with a shared outward radial error of roughly one metre. The raw error preceded surface correction. Its cause remains unresolved. [Radial localization bias](docs/radial_localization_bias.md)
- Later motion trials produced a separate transverse error during turns. Replacing the TF camera pose with an independent Gazebo camera pose for the same pixels and depths reduced the largest XY error from **0.766 m to 0.110 m**, establishing a pose-chain contribution to that event. The historical radial error did not recur in those trials. [Motion-dependent localization](docs/motion_dependent_localization.md)

## 7. Repository structure

| Path | Contents |
| --- | --- |
| [`detector/`](detector) | Python ROS package, YOLO worker, launch configuration, pinned dependencies, and tests. |
| [`search/`](search) | C++ ROS package, localization and tracking, Navigator integration, profiles, RViz layout, replay executable, and tests. |
| [`tools/`](tools) | Project wrapper, population and scoring utilities, route planning, benchmarks, and offline diagnostics. |
| [`docs/`](docs) | Implementation and experiment reports, figures, waypoint plans, and evaluation manifests. |
| `.cse180-runtime/` | Local models, virtual environments, build and install outputs, logs, population state, and sensor recordings. Created as needed and ignored by Git. |

## 8. Testing and reproducibility

Run `bash tools/warehouse.sh test` inside Docker after building. The recorded Docker suite had 71 tests, zero failures, and one existing skip. Tests cover detector behavior, depth and projection, timestamp handling, association, singleton rejection, nearby people, viewpoint geometry, covariance, and scan alignment. With `python` set as in the randomized workflow, run the standalone diagnostic tests with `"$python" -m unittest discover -s tools -p 'test_*diagnostics.py'`. [Test and replay procedures](docs/radial_localization_bias.md#replay-and-acceptance)

Replay a practice-warehouse observation log recorded by the full-search command above. In the same Docker shell, with `platform` and `run` set as above:

```bash
source "$platform/install/setup.bash"
ros2 run search search_replay "$run/search.observations" evidence 5 uniform 2 \
  --viewpoints resolved_lateral --single-view range --angular-uncertainty grouped \
  --surface-to-center .31 --revisable-fragments 5 \
  --single-view-max-depth 8 --single-view-max-height 3 \
  --map-bounds -15.1 -25 0 30.1799993254 50.2199988782 --legacy-image-size 320 240
```

The replay command exercises the tracker policy. For archived comparisons, follow the report commands to use the original capture metadata, map bounds, and manifests. For raw diagnostics, run this in another project shell while the sensors are active.

```bash
mkdir -p .cse180-runtime/runs
capture=$(mktemp -d "$PWD/.cse180-runtime/runs/rgbd.XXXXXX")
bash tools/warehouse.sh record-rgbd "$capture/bag"
```

The bag captures RGB, depth, camera calibration, detections, TF, odometry, clock, and AMCL poses. Use the motion-diagnostics workflow to compare against Gazebo camera poses. [Archived replay commands](docs/radial_localization_bias.md) · [Capture and analysis commands](docs/motion_dependent_localization.md)

Git includes the source, configurations, figures, manifests, and reports. Model weights, environments, build outputs, and large bags and run logs stay local. Use `setup` and `build` to regenerate the environment, the logged search command to regenerate observation and merge logs, and `record-rgbd` to collect new sensor evidence.

## 9. Limitations

- Shelf occlusion, clutter, body orientation, and small image footprints can hide people or reduce detection quality. Coverage modeling estimates visibility and the live results apply to the populations tested.
- Foreground depth and surface correction are sensitive to body geometry and mixed pixels. Repeated views can share a systematic error, and covariance weighting alone cannot remove it.
- Map-frame estimates depend on timestamped camera and robot poses. TF2 supplies transforms without pose covariance. Pose errors can carry through even when RGB-D pairing and depth look consistent.
- Duplicate reports remain possible, as seed 2026 showed. Measurements separated by more than 0.60 m cannot consolidate under the assignment gate. The `demo_calibrated` correction is valid only for the supplied warehouse map and layout. Hardcoded search routes assume a compatible warehouse map and people are assumed to be stationary.

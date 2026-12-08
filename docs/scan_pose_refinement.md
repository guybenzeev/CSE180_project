# Scan-refined robot pose

Person positions are only as good as the camera pose used to project them.
Across a recorded pilot survey AMCL was off by 0.139 m median, 0.559 m at the
95th percentile and 0.81 m at worst, with heading errors of 1.2° median and
4° at the 95th percentile. At 8 m, 4° moves a person by 0.56 m.

## Method

`search/src/scan_localizer.cpp` aligns every laser scan with the `/map`
occupancy grid and maintains its own `map → odom` transform.

1. Build a distance field: metres from each cell to the nearest occupied cell.
2. Predict the robot pose from the previous `map → odom` and current odometry.
3. Use robust Gauss–Newton steps to move the pose until scan endpoints lie on
   mapped surfaces. Unmapped objects such as people and chairs get low weight.
4. Keep a narrow prior around the prediction (2 cm, 0.01 rad). In a uniform
   aisle the scan cannot see motion along the aisle, so odometry holds it.
5. Every tenth scan, also align from AMCL. Switch only if it fits clearly better.

A detection uses `T_map_odom(nearest scan) × T_odom_camera(image timestamp)`.
Odometry is still evaluated at the image timestamp, so a turning robot is
handled as before. Without a usable scan the node falls back to the AMCL chain.

Before the return leg and on arrival, the node compares AMCL with the aligned
pose and publishes `/initialpose` if they differ by 0.15 m or 0.05 rad.

## Map distortion and the optional calibration

The warehouse map is itself bent relative to the Gazebo world by 0.10 m median
and up to about 0.27 m, mainly toward +y in the north. `demo_refined` reports
positions in the map as supplied. `demo_calibrated` also subtracts a quadratic
offset stored in `search/config/calibration_warehouse.yaml`.

**The calibration was fitted offline using Gazebo robot poses** from one pilot
survey, with `tools/fit_map_calibration.py`. It uses no person positions and the
node reads no ground truth at run time. It is valid only for this map file and
for worlds that keep this warehouse layout. Markers can sit up to about 0.25 m
from the corresponding place on the RViz map.

## Results

XY RMSE against Gazebo model origins, with a 0.50 m matching gate. Replay rows
push the same recorded sensor data through the node.

| World | Method | Matches | Reports | RMSE | Max |
| --- | --- | ---: | ---: | ---: | ---: |
| Pilot | `demo_uncertainty`, live | 3/3 | 3 | 0.200 m | 0.248 m |
| Pilot | `demo_refined`, live | 3/3 | 3 | 0.151 m | 0.168 m |
| Pilot + seed 2026 | `demo_uncertainty`, live | 12/12 | 13 | 0.164 m | 0.279 m |
| Pilot + seed 2026 | scan refinement, replay | 12/12 | 12 | 0.167 m | 0.299 m |
| Pilot + unseen seed 31415 | `demo_uncertainty` policy, replay | 12/12 | 13 | 0.169 m | 0.281 m |
| Pilot + unseen seed 31415 | scan refinement, replay | 12/12 | 12 | 0.159 m | 0.254 m |
| Pilot + unseen seed 31415 | `demo_calibrated`, live | 12/12 | 12 | 0.087 m | 0.138 m |
| New people, seed 777 | `demo_refined`, live | 7/7 | 7 | 0.157 m | 0.236 m |
| New people, seed 777 | `demo_calibrated`, replay | 7/7 | 7 | 0.075 m | 0.117 m |

The seed 777 world keeps the warehouse but replaces the pilot's people and extra
chairs with seven people in new positions and six unmapped objects.

Refinement alone removed the false duplicate in both 12-person worlds. Its RMSE
there barely changes, because averaging many views already cancels much of the
AMCL noise and the map distortion remains. True robot poses gave 0.082 m on seed
2026, so the remainder is body shape and box centering.

The robot's physical distance from its start after returning was 0.66 m and
1.01 m in the two `demo_uncertainty` runs, and 0.32 m and 0.30 m in the first two
runs with refinement.

# CSE180 Final Project — Step 4 Search Planning

The final route uses the 5.8 m horizontal planning radius and 2 s stationary
observation interval from [Step 5](detector_evaluation.md). The six original
range studies below remain available for comparison.

## Final 5.8 m route

The planner uses the same occupancy map, obstacle clearance, weighted
waypoint selection and path-distance routing described below. The input
raster matches the original planning runs and the published
[Nav2 Jazzy warehouse map](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_bringup/maps).
It evaluates
each 60° lattice heading separately at the selected stops and removes the
heading with the smallest unique area contribution while coverage stays at
or above 99.5%. When two removals cost the same geometric area, it favors
the one that loses less floor visible at good framing distance. At each
stop it tries all orders of the retained headings and minimizes the
absolute angle turned, including alignment with the incoming and outgoing
grid-path directions. This is a local optimization at fixed stops.

| Metric | All six headings at the same stops | Final schedule |
|---|---:|---:|
| Stops | 39 | 39 |
| Stationary views | 234 | 180 |
| Modeled visible floor | 99.502% | 99.501% |
| Floor visible at ≥2.7 m forward depth | 86.048% | 79.233% |
| Reference round trip | 294.72 m | 294.72 m |
| Nominal in-place rotation after arrival | 204.20 rad | 167.55 rad |

The 2.7 m framing proxy follows from the 56.84° vertical FOV, an
approximately level camera 0.244 m above the base, and an assumed 1.7 m
person height. A head that high reaches the top of the image at about
`(1.7 − 0.244) / tan(56.84° / 2) ≈ 2.7 m` of forward depth. This
supports the preference for roughly 3 m standoff. The proxy measures floor
samples with at least one such view and does not model person height,
pose, pixel scale, or 3D occlusion. The remaining 6.388 m² of geometrically
unseen floor lies largely along thin east and north barrier margins and
near the central short barrier. The final JSON records the exact regions.
Coverage derives entirely from stationary views. The map and planning
inputs exclude Gazebo person positions.

For the final route, assuming an effective 0.35 m/s drive speed and
0.60 rad/s spin speed gives 842 s driving and 279 s spinning. The 180
headings add 360 s of dwell and 54 s of settling at 0.3 s per heading.
An assumed 2 s per navigation leg adds another 80 s for goal handling
and alignment. The result is approximately **26.9 simulated minutes**,
compared with **30.0 minutes** at all six headings using the same model.
These are planning estimates. Nav2 paths, retries, simulated real-time
factor, and the live start pose affect measured time.

The reference round trip starts at `(2.12, −21.30, 1.57)` in map
coordinates, the original spawn and the pose observed in the replacement
container before the smoke test. The earlier parked pose near
`(−13.75, 18.42)` belonged to the previous simulation instance. The
search executes the hardcoded order from its live pose and returns to the
pose it recorded before dispatch. Its first and last legs can differ
from the illustrated grid route.

- [Numbered route and coverage](figures/search_planning/final/radius_5.8m_route.png)
- [Per-stop coverage and headings](figures/search_planning/final/radius_5.8m_views.pdf)
- [Final plan JSON](waypoint_plans/final/radius_5.8m.json) and
  [hardcoded route](../search/include/search/waypoints.hpp)

Regenerate the route from the project root in the sourced Jazzy container
with NumPy, Pillow and Matplotlib available.

~~~bash
/tmp/cse180-detector-venv/bin/python tools/plan_search.py \
  --map "$(ros2 pkg prefix --share nav2_bringup)/maps/warehouse.yaml" \
  --radii 5.8 --start 2.12 -21.30 1.57 --prune-headings \
  --plans-dir docs/waypoint_plans/final \
  --figures-dir docs/figures/search_planning/final \
  --cpp-header search/include/search/waypoints.hpp
~~~

## Warehouse Map and Coordinate System

The running map server reported
<code>/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.yaml</code>.
The warehouse launch selects that file by default from the
<code>nav2_bringup</code> package. The observations from Step 3 provide the
camera and map-frame conventions. [Step 3 system exploration](system_exploration.md)

| Property | Installed map and live <code>/map</code> |
|---|---|
| Image and map mode | <code>warehouse.pgm</code>, binary grayscale PGM, trinary |
| Width × height | 1,006 × 1,674 cells |
| Resolution | 0.03 m/cell in YAML, 0.029999999329 m/cell as a ROS float |
| Origin | x = −15.10 m, y = −25.00 m, yaw = 0 |
| Raster bounds in map coordinates | x ∈ [−15.10, 15.08] m, y ∈ [−25.00, 25.22] m |
| Classification | <code>negate: 0</code>, <code>free_thresh: 0.1</code>, <code>occupied_thresh: 0.65</code> |
| Free | Pixel 254 or 255 in this image, ROS value 0, 1,422,292 cells |
| Occupied | Pixel 0 in this image, ROS value 100, 30,951 cells |
| Unknown | Pixel 205 in this image, ROS value −1, 230,801 cells |
| Starting pose | x = 2.120 m, y = −21.300 m, yaw = 1.570 rad in <code>map</code> |

For 8-bit gray level $g$, occupancy is $1-g/255$. Values below the free
threshold are free and values above the occupied threshold are occupied. The
intermediate values in this image represent unknown space. Outside the
raster, occupied cells and unknown cells all block travel and sightlines.

For image column $c$ and image row $r$, both zero-indexed from the upper left,
with image height $H$ and resolution $s$, the pixel center is

$$
x=o_x+(c+0.5)s,\qquad y=o_y+(H-r-0.5)s.
$$

The inverse for a point inside the raster is
$c=\lfloor(x-o_x)/s\rfloor$ and
$r=H-1-\lfloor(y-o_y)/s\rfloor$. The live start falls at PGM pixel
$(574,1550)$ using the live pose and YAML resolution, up to the usual
floating-point ambiguity for coordinates on a cell edge.
ROS OccupancyGrid data starts at the lower left, so the PGM is flipped
vertically exactly once. The SHA-256 of the decoded signed-byte grid in ROS
row order matched the live <code>/map</code> data byte for byte
(<code>cacdc3916c0b575ce45af6b6d5f907a7fa87017a904f93fdf51c11b129bbb4c9</code>).
The start pose also matched live <code>map → base_link</code> TF.

The map has three long north–south shelf blocks across the lower half,
two long east–west shelf blocks in the upper half and a partition along the
west side. Short obstacle rows project from the east edge and between the
upper aisles. The long aisles, the central cross-aisle and the space around
the shelf ends connect the open floor. Shelf interiors include unknown cells.
[Original map and navigable component](figures/search_planning/warehouse_map.png)

## Navigable Space

The warehouse configuration and live Nav2 parameters report a circular
0.22 m robot radius, 0.01 m footprint padding, 0.05 m local/global costmap
resolution, and 0.70 m inflation radius with cost scaling factor 3.0.
Nav2's inflation extends a graded cost past the robot's collision radius.
The offline planner uses a 0.32 m minimum center clearance, giving 0.10 m
above the configured radius for padding and static-map margin. The course
configuration lists the local and global values in
<code>MRTP/src/gazeboenvs/params/nav2_params_wh_tb4.yaml</code>, lines 195–269
relative to the MRTP Git repository. The configured initial pose is at lines
40–47.

The planner first flood-fills the native free pixels from the start to define
the survey floor. It erodes that floor with a disk and keeps only 0.15 m
routing tiles whose native pixels all pass the clearance test. The erosion
uses radius $0.32+\sqrt{2}s$ in the native grid to include the half-diagonal
of both a traversed pixel and an obstacle pixel. A second flood fill keeps
the routing tiles connected to the start. A circular footprint with this
clearance can turn in place geometrically at any selected position.

Base-center access and observation coverage use different masks. For example,
a robot center cannot hug a shelf, but a camera can see the floor next to
it from a nearby tile. The visibility denominator includes floor connected
on the original free raster, including those shelf margins. Unknown shelf
interiors and any isolated free fragments outside the native start component
are outside that denominator.

## Camera Visibility Model

Step 3 verified a 71.62° horizontal FOV, 56.84° vertical FOV, 320 × 240 RGB-D
images and a camera origin 0.060 m behind and 0.244 m above <code>base_link</code>.
The model uses six world-aligned headings at 60° increments. This gives
11.62° of nominal overlap between neighboring views and covers all
azimuths. At each heading the camera origin moves with the robot's yaw.

For base position $b$, heading $\theta$, forward unit vector
$e_\theta=(\cos\theta,\sin\theta)$ and floor sample $p$, let
$q=p-(b-0.060e_\theta)$. A sample passes the planar FOV and range tests when
the following inequalities hold:

$$
q\cdot e_\theta \geq 0.30\ \mathrm m,\qquad
|\det(q,e_\theta)| \leq (q\cdot e_\theta)\tan(71.62^\circ/2),\qquad
\|q\|_2 \leq R.
$$

$R$ is the assumed planar recognition radius. The 0.30 m forward constraint
uses the measured system's configured near clip. A grid traversal at native
0.03 m resolution rejects rays that touch occupied or unknown pixels,
including diagonal corner contacts. The union of all six individual views
defines the cells visible from a stop.

With continuous rotation at angular speed $\omega$, an unobstructed fixed
direction spends approximately $\phi/\omega$ seconds in a camera of
horizontal FOV $\phi$, with angles in consistent units. This can reduce
stop-and-settle time, but a low detector processing rate can yield only one
or zero usable frames in that interval. Image motion also changes how long
a person stays in view and can reduce detection reliability.

Discrete 60° turns followed by stationary observation periods give the
detector time to process multiple frames from each heading, with overlap
for people near image edges. They add settling and dwell time at every stop.
Use discrete headings as the provisional scan schedule. Select the first
heading from the six-angle lattice near the estimated arrival direction.
Measure settling time and the effective detector frame rate in Step 5
before deciding how long to dwell. If the detector needs $N$ fresh output
frames at effective rate $f$, budget approximately $N/f$ after settling.

## Waypoint Selection Algorithm

1. Use the reachable 0.15 m routing tiles to generate a 1.05 m lattice
   of candidate stops. Include the routing-tile center at the start.
2. Use one representative native free-pixel center per floor tile, nearest
   the tile center. Weight each sample by the count of native connected-floor
   pixels in its tile times $s^2$. This preserves the floor-area denominator
   while estimating visibility from point samples near tile boundaries.
3. Evaluate the shortest visible camera-to-sample distance across the planned
   headings at every candidate. Reuse this result for all six radii.
4. For each radius, greedily select the candidate that contributes the
   most previously uncovered floor area. Stop at 99.5% coverage or when no
   candidate can add area. Remove a selected stop if its removal preserves
   the achieved target.

For covered sample set $S$, the computed coverage is
$100\sum_{i\in S}w_i/\sum_i w_i$, with sample weights $w_i$ in m². Greedy
selection balances coverage and the number of observation stops. The result
depends on the lattice and threshold, and the reported stop counts are
heuristic counts. Waypoint selection and routing take the static occupancy
map, robot start and configurable geometry as inputs. Person entity
positions are excluded.

## Route Ordering Method

The planner builds an eight-neighbor graph over the reachable routing tiles.
Cardinal edges have length 0.15 m and diagonals have length
$0.15\sqrt{2}$ m. A diagonal requires both adjacent cardinal tiles to be
clear, preventing corner cutting. Dijkstra's algorithm computes
shortest traversable distances between stops and the start tile.

Nearest-neighbor ordering on these path distances gives a closed initial
route. Improving 2-opt swaps shorten that route until no two-edge reversal
improves it. Every leg follows a reconstructed graph path. Distance includes
the connectors between the live start and its routing-tile center at the
beginning and end. The total describes translation on the static grid and
excludes turning, dwell, dynamic avoidance and controller behavior.

## Detection Range Sensitivity Analysis

The six radii were planning inputs in metres. Each run used the same start,
candidate lattice, clearance, optics and coverage goal.

| Assumed radius | Stops | Coverage | Uncovered (m²) | Unseen by any candidate (m²) | Round trip (m) | Return leg (m) |
|---:|---:|---:|---:|---:|---:|---:|
| 2 m | 292 | 99.500% | 6.395 | 5.770 | 565.18 | 1.69 |
| 3 m | 130 | 99.505% | 6.340 | 4.237 | 441.64 | 2.74 |
| 4 m | 73 | 99.501% | 6.388 | 3.971 | 338.51 | 4.01 |
| 5 m | 51 | 99.503% | 6.356 | 3.812 | 301.18 | 3.70 |
| 6 m | 37 | 99.502% | 6.376 | 3.733 | 299.80 | 9.99 |
| 8 m | 28 | 99.504% | 6.345 | 3.578 | 274.50 | 6.46 |

Every radius reached the 99.5% goal. The 2 m plan has 1,752 stationary
headings for the full survey. An assumed 4 m range drops that to 438 headings.
Between 5 and 6 m the route shortens by 1.38 m, while the reduction of 14 stops
removes 84 stationary headings. The route metric and the scan schedule
therefore describe separate parts of the search cost. Round trips include the
final translation from the last observation stop back to the start.
[Full generated metrics](waypoint_plans/summary.json)

## Coverage Results

The native start component contains 1,421,654 free cells, or 1,279.4886 m².
The other 638 free pixels form disconnected fragments totaling 0.5742 m².
The routing graph contains 46,942 tiles, with 919 candidates to observe
58,552 weighted floor samples. Of the connected floor, 223.2936 m² sits
outside the base-center component after clearance and tiling. Most of that
area is visible from nearby stops. For the 8 m plan, 6.1425 m² of the total
6.3450 m² missed falls outside the base-center component.

The largest uncovered region for every tested radius is a strip near the
east barrier at roughly $x=8$ to $15$ m and $y=4.25$ to $5$ m. Thin strips
around the northern barriers at $x\approx-10$, $-7$, and $-4$ m also persist.
These strips include free pixels among thin occupied or unknown details
in the raster. The clearance mask keeps the camera's base out of the
tightest regions, and intervening pixels block many oblique rays. The
candidate ceiling rises from 99.549% at 2 m to 99.720% at 8 m. The
remaining modeled blind area includes floor missed by every candidate
and floor visible at candidates omitted after reaching the coverage
target. The ceiling applies to the sampled lattice and headings.
A finer candidate lattice or different headings may recover some gaps.

| Assumed radius | Additional major missed patch | Navigation and observation considerations |
|---:|---|---|
| 2 m | West partition recess near x = −15 to −14.35 m, y = 5 to 6.8 m | Dense stops along lower aisles and around shelf ends add alignment and turning time. |
| 3 m | Central short barrier near x = −1.75 to 1.70 m, y = −2.20 to −1.60 m | Frequent turns around the north projections and east barrier ends. |
| 4 m | Strip at the north end of the center projection around x = −7 m | Passes both sides of the upper shelves and turns near the projection ends. |
| 5 m | Lower east barrier near x = 11.3 to 15.05 m, y = −15.25 to −14.65 m | Fewer stops, with close passage around shelf ends. |
| 6 m | Central short barrier around y = −2 m | Shelf turns still constrain the path, and the return leg adds about 10 m. |
| 8 m | Lower east barrier near y = −15 m and the northwest projection near x = −10 m | Long aisles have sparse observation stops, with occluded areas requiring views around shelf ends. |

Some missed regions may be too narrow for a person, since the survey
estimates floor area. Nav2 may also choose longer paths around inflated
costs or obstacles present in live sensor data. Review the north projections,
east barrier ends, and shelf turns first when validating the eventual route.
Each plan's JSON gives bounding boxes and areas for its five largest
uncovered components.

## Proposed Waypoint Plans

Each JSON plan gives the visit order, map-frame x/y in metres, initial yaw
in radians, scan settings, and exact route polyline at grid resolution.
Each C++ text file provides a copy-pastable <code>{x, y, yaw}</code> list
in that visit order. The observation lists end at the last survey stop.
The separate start/return entry specifies the last routing leg back to the
start. At runtime, record the localized start as described in Step 3.

| Assumed radius | Machine-readable plan | C++ initializer |
|---:|---|---|
| 2 m | [JSON](waypoint_plans/radius_2m.json) | [C++](waypoint_plans/radius_2m_waypoints.txt) |
| 3 m | [JSON](waypoint_plans/radius_3m.json) | [C++](waypoint_plans/radius_3m_waypoints.txt) |
| 4 m | [JSON](waypoint_plans/radius_4m.json) | [C++](waypoint_plans/radius_4m_waypoints.txt) |
| 5 m | [JSON](waypoint_plans/radius_5m.json) | [C++](waypoint_plans/radius_5m_waypoints.txt) |
| 6 m | [JSON](waypoint_plans/radius_6m.json) | [C++](waypoint_plans/radius_6m_waypoints.txt) |
| 8 m | [JSON](waypoint_plans/radius_8m.json) | [C++](waypoint_plans/radius_8m_waypoints.txt) |

## Visualization Results

The original PGM is the backdrop throughout. All axes show map metres.
The warehouse overview shows the navigable base-center component in green
and floor outside that component in purple. In route views, green marks
covered floor, orange marks floor visible from at least one unused candidate,
and pink marks floor unseen by every sampled candidate. The navy lines show
traversable grid paths, and the yellow star marks start and return. The
individual PDF panels show geometric visibility from one stop across all six
headings.

- [Original occupancy map and navigable floor](figures/search_planning/warehouse_map.png)
- [All six range scenarios side by side](figures/search_planning/radius_comparison.png)

| Assumed radius | Numbered route and combined coverage | Per-stop visibility |
|---:|---|---|
| 2 m | [Route](figures/search_planning/radius_2m_route.png) | [Atlas PDF](figures/search_planning/radius_2m_views.pdf) |
| 3 m | [Route](figures/search_planning/radius_3m_route.png) | [Atlas PDF](figures/search_planning/radius_3m_views.pdf) |
| 4 m | [Route](figures/search_planning/radius_4m_route.png) | [Atlas PDF](figures/search_planning/radius_4m_views.pdf) |
| 5 m | [Route](figures/search_planning/radius_5m_route.png) | [Atlas PDF](figures/search_planning/radius_5m_views.pdf) |
| 6 m | [Route](figures/search_planning/radius_6m_route.png) | [Atlas PDF](figures/search_planning/radius_6m_views.pdf) |
| 8 m | [Route](figures/search_planning/radius_8m_route.png) | [Atlas PDF](figures/search_planning/radius_8m_views.pdf) |

## Assumptions and Limitations

- The 2D map treats shelves and walls as opaque at camera height. It
  cannot model seeing over a low obstacle, below a shelf, or around an
  unmapped object. The 56.84° vertical FOV matters for how much of a person
  appears in the image, particularly at short range with a low camera.
  The projected floor locations are horizontal line-of-sight samples.
- Visibility is sampled on 0.15 m tiles. Coloring a tile extends its
  sample's result to the connected free pixels in that tile. The metrics
  are approximate near edges and very narrow occlusions.
- The depth sensor's far clip is 100 m. Detector performance depends on
  the person appearing at sufficient scale and contrast in 320 × 240
  images, and also on occlusion, heading, and processing rate.
- Obstacles observed by the live costmaps, cost inflation and controller
  tolerances can affect passage and turning. The offline graph certifies
  only the modeled static clearance. No navigation goals were used to
  validate paths or stops in this analysis.

## Finalization After Detector Testing

Measure the largest repeatable recognition distance during Step 5, including
stationary and partially off-center observations. Choose a conservative
effective planar radius based on that evidence. Measure inference throughput
to set the per-heading dwell time. Then rerun the script with the measured
radius and review the remaining blind spots and clearance-sensitive legs in
RViz or against read-only Nav2 path queries before adopting the C++ list.

To reproduce the provisional plans, run these commands from the project root
on a host with Docker access and Python with NumPy, Pillow and Matplotlib.
Use the ID of the course container running the warehouse launch.

~~~sh
map_stage=$(mktemp -d)
map_dir=/opt/ros/jazzy/share/nav2_bringup/maps
docker cp "$container_id:$map_dir/warehouse.yaml" "$map_stage/warehouse.yaml"
docker cp "$container_id:$map_dir/warehouse.pgm" "$map_stage/warehouse.pgm"
python3 tools/plan_search.py --map "$map_stage/warehouse.yaml"
~~~

For the final planning run, set <code>measured_radius_m</code> to the
conservative measured value in metres. Write it to separate directories
to preserve the six sensitivity plans.

~~~sh
python3 tools/plan_search.py --map "$map_stage/warehouse.yaml" \
  --radii "$measured_radius_m" \
  --plans-dir docs/waypoint_plans/final \
  --figures-dir docs/figures/search_planning/final
~~~

<code>--no-figures</code> generates plan data alone. <code>--hfov</code>,
<code>--clearance</code>, <code>--candidate-spacing</code>,
<code>--grid-spacing</code> and <code>--goal</code> control the model.
Use <code>--help</code> to see the full set of inputs.
[Offline planning script](../tools/plan_search.py)

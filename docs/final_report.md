# CSE180 warehouse search

The project combines a pretrained RGB detector with depth-based C++ person
localization and a Nav2 survey. The robot visits the precomputed positions,
observes at each prescribed heading, returns to its actual localized
starting pose, and reports confirmed person coordinates. Its route length
and termination are independent of the number of people found.

## Sensing and detection

The warehouse provides aligned 320 × 240 RGB and depth images, optical-frame
calibration, and time-indexed TF. The camera has 71.62° horizontal and
56.84° vertical FOV. Step 5 evaluated a CPU YOLO11n detector at 640 px model
input, selecting a confidence threshold of 0.50 and a 3 Hz rate cap. The
recorded median prediction latency was 329 ms and p95 was 439 ms over 788
processed frames in 27 trials. Both centered models were detected in all
30 frames at roughly 8 m, while the closest standing trial at 2.10 m
cropped the head and missed every frame. We use a planning radius of 5.8 m
and favor a standoff near 3 m. See [sensor exploration](system_exploration.md)
and [detector evaluation](detector_evaluation.md).

## Survey and localization

The final geometric plan covers 99.501% of the modeled connected floor
using 39 stops and 180 stationary headings. Routing follows a clearance-safe
grid around shelving and walls. The path is 294.72 m from and back to the
reference spawn. Nav2 computes its own local paths from the live pose.
Selected headings preserve the floor coverage target while reducing
stationary observations by 54. Vertical framing, obstacles outside the map,
and recognition errors can reduce achieved detection coverage. Estimated
survey time is 26.9 simulated minutes.
[Plan, figures and time model](search_planning.md)

The C++ node holds depth history for delayed detections, uses median depth
from the clipped center of each box, projects using the camera intrinsics,
and transforms points to `map` at acquisition time. Nearby observations
within 0.6 m update running means. Two distinct image times are required for
confirmation. The perception executor remains active while a separate
navigation thread uses MRTP Navigator. Stable RViz markers represent both
tentative and confirmed estimates. See [search implementation](search_implementation.md).

## Validation and demonstration

Both project packages built and their functional tests passed in the Jazzy
container. The two-stop smoke test completed all 11 headings and returned
within 0.049 m of the saved pose in 104.66 simulated seconds and 107.38 wall
seconds. The final-build single-stop check completed all five headings
in 33.97 simulated seconds and 34.83 wall seconds and returned within
0.046 m, with simulation time verified on all project nodes. In the
targeted localization repeat, RViz displayed both
simulated people with horizontal model-origin errors of 0.160 m and
0.441 m. The snapshot at the second evaluation pose had no missed people,
duplicate tracks, or false positives. The earlier baseline produced a
false track above the expected person height, motivating a flat-floor
height check. The full survey remains unmeasured. The
[evaluation record](search_evaluation.md) documents live localization and
scope limits. Use the [README](../README.md) for reproducible build, launch,
and RViz instructions.

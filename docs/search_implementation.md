# C++ search implementation

The `warehouse_search` node subscribes to `/person_detections`,
`/rgbd_camera/depth_image`, and `/rgbd_camera/camera_info`. Detector arrays
use the original RGB acquisition header. The ROS adapter and route worker are
in [search_node.cpp](../search/src/search_node.cpp). The C++ core in
[perception.cpp](../search/src/perception.cpp) handles image geometry,
timestamp selection, and tracking. Both launch modes default to simulation time.

## Synchronization and localization

The depth buffer is keyed by acquisition time. Its default horizon is 2
simulated seconds with a hard ceiling of 100 messages, giving margin over
measured detector latency. The 32-entry pending queue waits up to 2 wall
seconds for depth, calibration or acquisition-time TF. Once a frame matches,
the pending entry retains a reference to that depth frame while it waits for
TF. Exact matching is the default. A positive `depth_tolerance_sec` enables
nearest matching inside the tolerance after a 150 ms wait for out-of-order
exact matches. Zero timestamps are rejected, since TF interprets them as
a latest-transform request.

If a different aligned camera requires a known small tolerance, it can be
set at startup. For example, this runs a perception-only check with a
20 ms maximum time difference.

~~~bash
ros2 run search search_node --ros-args -p use_sim_time:=true -p depth_tolerance_sec:=0.02
~~~

Each candidate must be a person box carrying the same header as its array.
Depth and live calibration must agree on dimensions and optical frame.
Depth decoding handles row padding, byte order, and `32FC1` values in
metres. Bounding boxes are clipped first. Their central half in each
dimension limits background pixels near the edges. The sample must contain
at least 20 finite values in the sensor interval [0.3, 100] m, with at
least 25% valid pixels. These are conservative engineering defaults for
the 320 × 240 stream. They reject mostly invalid regions and can reject very
small or partly occluded people.

The median represents optical-axis depth `d`. At the central region's pixel
midpoint `(u, v)`, calibration `K` gives
`X = (u − cx)d/fx`, `Y = (v − cy)d/fy` and `Z = d`. The optical axes
point right, down, and forward. The simulated camera reports zero distortion.
The node looks up one transform from the optical frame into `map` at the
original acquisition time and applies it to all reconstructed points in
the frame. Unavailable TF is retried on the wall timer. The node reports
depth, TF, and input failures separately.

The flat warehouse floor is at approximately `z = 0` in `map`. Before
association, the node rejects nonfinite map coordinates and central-box
points below the floor or above `max_person_height_m` (2.3 m by default).
This removes implausibly high background points without using any entity
positions. Use of this height gate assumes a flat warehouse and ordinary
standing adult heights.

## Tracking and markers

The nearest estimate in horizontal Euclidean distance absorbs an observation
within 0.6 m. Each estimate updates its three coordinates by
`mean += (point − mean) / (n + 1)`. A new track receives a stable ID.
Each track counts a timestamp once, including when two boxes in one image
associate with the same track. The pending/recent timestamp checks also
reject repeated detection arrays. Two distinct image timestamps confirm
a track. The final coordinate list excludes tentative tracks. Close people
can merge, and different views of one person can split into separate tracks.

`/found_people` carries stable sphere and label IDs in the `map` frame.
The reliable, transient-local publisher retains the latest complete marker
array while the search process is alive. The search freezes the final
estimates after a short drain interval following return.

## Navigation

The perception executor services sensor and TF subscriptions, processing,
and Nav2 readiness probes. TF lookups are nonblocking, so unavailable
transforms can arrive between timer ticks. On a separate thread, the
MRTP `Navigator` spins its own node while handling actions.
Only the navigation worker invokes its action methods. A mutex protects
perception state shared with the final summary. Perception-only mode creates
no Navigator or action probes.

The readiness check requires active AMCL and BT Navigator lifecycle states,
available NavigateToPose and Spin action servers, a nonzero clock, and a
localized `map → base_link` transform. The MRTP `WaitUntilNav2Active()`
helper republishes its configured initial pose, so the local readiness
check is used to preserve existing AMCL localization. The pose from TF
becomes the return target. Each waypoint is a NavigateToPose goal. Spin
uses the shortest angle from current TF yaw to the next planned heading.
After action success, the node allows 0.3 simulated seconds to settle and
observes for 2 simulated seconds. Perception also runs during driving and
rotation. The saved starting pose is used for the final NavigateToPose.

Each failed navigation action gets one retry by default. Readiness has
a 60 s wall deadline. Accepted navigation and spin goals have wall
deadlines of 180 s and 45 s respectively. SIGINT and SIGTERM request
cancellation of an active goal before ROS shuts down. MRTP's goal acceptance
and cancellation calls themselves are synchronous and have no internal
timeout if a server stops responding. Run exclusive navigation during
the demo, since the course client's cancellation requests apply to all
goals of that action type.

# CSE180 Final Project — Step 3 System Exploration

Investigation date: 2026-12-05 (America/Los_Angeles)

This document records only Step 3, “Explore the system before writing any
code.” No detector, navigation behavior, waypoint plan, or later project step
was implemented.

Evidence labels used below:

- **Experimentally verified** — observed in the running ROS 2 / Gazebo system.
- **Verified from source code** — read from the exact launch, Xacro, SDF, or
  MRTP source used by this installation.
- **Inferred** — a conclusion based on the verified observations or source.
- **Not yet verified** — not established in the current run.

## Environment and Workspace Configuration

**Experimentally verified.** The host workspace and repositories are arranged
as follows:

| Purpose | Host path relative to the directory containing the course checkout | Container path |
|---|---|---|
| Course Git repository | <code>MRTP/</code> | <code>/MRTP</code> |
| Course colcon workspace | <code>MRTP/MRTP/</code> | <code>/MRTP/MRTP</code> |
| CSE180 colcon workspace | <code>MRTP/CSE180/</code> | <code>/MRTP/CSE180</code> |
| Shared final-project Git repository | <code>MRTP/CSE180/src/CSE180_project/</code> | <code>/MRTP/CSE180/src/CSE180_project</code> |
| This report | <code>MRTP/CSE180/src/CSE180_project/docs/system_exploration.md</code> | same path under <code>/MRTP</code> |

The course checkout is Git commit <code>09aee3e</code> from
<code>https://github.com/stefanocarpin/MRTP</code>. The final-project repository
has its own Git metadata and remote
<code>https://github.com/guybenzeev/CSE180_project.git</code>.

**Experimentally verified.** Two containers based on
<code>ghcr.io/ucmercedrobotics/mrtp</code> were running. Process inspection,
rather than the ephemeral container name, identified the simulation container:
it contained the process

    ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True

as well as Gazebo server/client, RViz, robot state publisher, and the composed
Nav2 container. Both course containers bind-mounted the same host
<code>MRTP/</code> checkout at <code>/MRTP</code>. No second simulator was
started and the running simulator was not stopped or restarted.

**Experimentally verified.**

| Component | Observed value |
|---|---|
| ROS distribution | ROS 2 Jazzy |
| Gazebo Sim | 8.11.0 |
| Course overlay used by the launch process | <code>/MRTP/MRTP/install</code> |
| <code>gazeboenvs</code> prefix | <code>/MRTP/MRTP/install/gazeboenvs</code> |
| ROS domain | default domain 0 |
| Discovery range | <code>ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET</code> |
| Nav2 composition | <code>/nav2_container</code>, 14 loaded components |
| AMCL lifecycle state | active |
| BT Navigator lifecycle state | active |
| <code>use_sim_time</code> on AMCL, BT Navigator, robot state publisher | true |

The environment used for the commands was:

    source /opt/ros/jazzy/setup.bash
    source /MRTP/MRTP/install/setup.bash

**Verified from source code.** The course launch file
<code>MRTP/src/gazeboenvs/launch/tb4_warehouse.launch.py</code> (course
workspace-relative) defaults <code>use_sim_time</code> to true at lines
101–105, selects the warehouse map at lines 95–99, selects the warehouse SDF
at lines 158–162, and includes the Nav2 bringup at lines 198–211. It launches
the robot state publisher with the generated TurtleBot 4 Xacro at lines
174–184.

## ROS Topics and Sensor Specifications

**Experimentally verified.** These are the uncompressed topics required by the
project. The names came from the live graph; they were not assumed from a
standard TurtleBot namespace.

| Data | Exact topic | Message type | Publishing node | Measured rate | Frame ID | Resolution | Encoding |
|---|---|---|---|---:|---|---:|---|
| RGB image | <code>/rgbd_camera/image</code> | <code>sensor_msgs/msg/Image</code> | <code>/bridge_gz_ros_camera_image</code> | 9.953 Hz (100-message window) | <code>oakd_rgb_camera_optical_frame</code> | 320 × 240 | <code>rgb8</code> |
| Depth image | <code>/rgbd_camera/depth_image</code> | <code>sensor_msgs/msg/Image</code> | <code>/bridge_gz_ros_camera_depth</code> | 9.988 Hz (85-message window) | <code>oakd_rgb_camera_optical_frame</code> | 320 × 240 | <code>32FC1</code> |
| Calibration | <code>/rgbd_camera/camera_info</code> | <code>sensor_msgs/msg/CameraInfo</code> | <code>/bridge_ros_gz</code> | 9.970 Hz (100-message window) | <code>oakd_rgb_camera_optical_frame</code> | 320 × 240 | not applicable |

The RGB row step was 960 bytes (320 pixels × 3 bytes); the depth row step was
1280 bytes (320 pixels × 4 bytes). The depth image reported
<code>is_bigendian=0</code>.

**Experimentally verified.** <code>ros2 topic info --verbose</code> reported the
same offered endpoint QoS for all three publishers:

| QoS policy | Live value |
|---|---|
| Reliability | RELIABLE |
| Durability | VOLATILE |
| History depth | UNKNOWN (the graph endpoint did not expose a numeric depth) |
| Lifespan | Infinite |
| Deadline | Infinite |
| Liveliness | AUTOMATIC |
| Liveliness lease duration | Infinite |

The numeric publisher queue depth is therefore **not yet verified**. It must
not be silently described as 10 merely because 10 is a common subscription
default.

**Verified from source code.** The installed
<code>nav2_minimal_tb4_sim/launch/spawn_tb4.launch.py</code> creates separate
<code>ros_gz_image</code> bridges for the color and depth image topics at lines
88–106. Its general bridge configuration
<code>nav2_minimal_tb4_sim/configs/tb4_bridge.yaml</code>, lines 53–58, maps the
Gazebo camera-info topic to the ROS CameraInfo topic. All three bridge nodes
receive the launch <code>use_sim_time</code> value.

### RGB/depth alignment and timestamps

**Experimentally verified.** RGB and depth have the same resolution, the same
optical frame ID, and compatible calibration. A temporary node using reliable,
volatile QoS collected 50 RGB, 50 depth, and 50 CameraInfo messages. In the
unloaded run, all 50 timestamps in each stream exactly matched a timestamp in
each other stream: minimum, maximum, and mean nearest-stamp difference were all
0.0 ms.

A second run while temporarily bridging the Gazebo point cloud still found
exact RGB/depth matches for all 50 samples. It found 48 exact CameraInfo
matches in the independently truncated 50-message arrays; the two unmatched
boundary samples were 201 ms away because one array started/stopped earlier.
This was a sampling-window artifact, not an observed per-frame timestamp
offset.

**Verified from source code.** A single Gazebo
<code>rgbd_camera</code> sensor generates both images
(<code>nav2_minimal_tb4_description/urdf/sensors/oakd.urdf.xacro</code>,
lines 123–141). The sensor declares one optical frame, one 320 × 240 image
geometry, and one 10 Hz update rate.

**Inferred.** RGB bounding-box coordinates can index the depth image directly
in this simulation. The future implementation should nevertheless match by
header timestamp and verify dimensions, rather than using whichever depth
message happened to arrive most recently.

## Camera Calibration and Pinhole Model

**Experimentally verified.** The live CameraInfo message was:

| Field | Value |
|---|---|
| Width × height | 320 × 240 |
| Distortion model | <code>plumb_bob</code> |
| Distortion coefficients D | [0, 0, 0, 0, 0] |
| Rectification R | identity 3 × 3 |
| Binning | 0 × 0 |
| ROI | all zero; <code>do_rectify=false</code> |

The intrinsic matrix, in row-major order, is

$$
K =
\begin{bmatrix}
221.76500407999384 & 0 & 160.0 \\
0 & 221.76500407999382 & 120.0 \\
0 & 0 & 1
\end{bmatrix}.
$$

The projection matrix is

$$
P =
\begin{bmatrix}
221.76500407999384 & 0 & 160.0 & 0 \\
0 & 221.76500407999382 & 120.0 & 0 \\
0 & 0 & 1 & 0
\end{bmatrix}.
$$

Thus:

| Parameter | K entry (zero-based array index) | P entry (zero-based array index) | Value |
|---|---:|---:|---:|
| $f_x$ | <code>K[0]</code> | <code>P[0]</code> | 221.76500407999384 px |
| $f_y$ | <code>K[4]</code> | <code>P[5]</code> | 221.76500407999382 px |
| $c_x$ | <code>K[2]</code> | <code>P[2]</code> | 160.0 px |
| $c_y$ | <code>K[5]</code> | <code>P[6]</code> | 120.0 px |

The zero fourth column of P means there is no stereo projection offset in this
calibration (<code>P[3]=P[7]=0</code>).

### Pixel to optical-frame point

For pixel coordinates $(u,v)$ and valid optical-axis depth $d$ in metres, the
pinhole equations are

$$
Z=d,\qquad
X=\frac{(u-c_x)Z}{f_x},\qquad
Y=\frac{(v-c_y)Z}{f_y}.
$$

Substituting the live calibration:

$$
\boxed{
\begin{aligned}
X &= \frac{(u-160.0)d}{221.76500407999384},\\
Y &= \frac{(v-120.0)d}{221.76500407999382},\\
Z &= d.
\end{aligned}}
$$

Here $X$ is optical-frame right, $Y$ is optical-frame down, and $Z$ is forward.
For example, the principal-point pixel $(160,120)$ becomes $(0,0,d)$.

**Experimentally verified.** Both images use the same frame, dimensions, and
per-frame timestamps. The one CameraInfo stream supplies the exact intrinsics
consistent with both images. Its focal length also agrees with the Xacro’s
1.25 rad horizontal field of view:

$$
2\tan^{-1}\left(\frac{320}{2f_x}\right)=71.6197^\circ.
$$

The corresponding vertical field of view is 56.8368°. Because all distortion
coefficients are zero, no nontrivial undistortion is required in this
simulation.

## Coordinate Frames and TF2

**Experimentally verified.** An 8-second <code>tf2_tools view_frames</code>
capture found the relevant live chain:

    map
      └── odom
          └── base_link
              └── shell_link
                  └── oakd_camera_bracket
                      └── oakd_link
                          └── oakd_rgb_camera_frame
                              └── oakd_rgb_camera_optical_frame

Other declared OAK-D frames are
<code>oakd_left_camera_frame</code>,
<code>oakd_left_camera_optical_frame</code>,
<code>oakd_right_camera_frame</code>, and
<code>oakd_right_camera_optical_frame</code>. There is **no separate depth
frame** in this simulated RGB-D sensor: the live depth header names
<code>oakd_rgb_camera_optical_frame</code>, the same frame as RGB.

The tree capture measured dynamic publication at approximately 10.128 Hz for
<code>map → odom</code> and 27.916 Hz for <code>odom → base_link</code>.
Robot-description fixed transforms appeared on <code>/tf_static</code>.

### Required tf2_echo result

**Experimentally verified.** The command

    ros2 run tf2_ros tf2_echo base_link oakd_rgb_camera_optical_frame

reported the transform that maps optical-frame coordinates into
<code>base_link</code>:

| Quantity | Value |
|---|---|
| Translation (m) | [-0.060, 0.000, 0.244] |
| Quaternion (x, y, z, w) | [-0.500, 0.500, -0.500, 0.500] |
| RPY (rad) | [-1.571, -0.000, -1.571] |
| RPY (deg) | [-90.000, -0.000, -90.000] |

The rotation/translation matrix printed by tf2 was

$$
{}^{base}T_{optical} =
\begin{bmatrix}
0 & 0 & 1 & -0.060\\
-1 & 0 & 0 & 0\\
0 & -1 & 0 & 0.244\\
0 & 0 & 0 & 1
\end{bmatrix}.
$$

The corresponding non-optical RGB camera frame has the same translation and
identity rotation relative to <code>base_link</code>.

**Verified from source code.** The Xacro defines the optical joint rotation as
roll $-\pi/2$, pitch 0, yaw $-\pi/2$ at
<code>nav2_minimal_tb4_description/urdf/sensors/oakd.urdf.xacro</code>,
lines 58–66. The accumulated camera position comes from the standard TB4
mounting values in
<code>nav2_minimal_tb4_description/urdf/standard/turtlebot4.urdf.xacro</code>,
lines 35–41 and 138–144.

### Axis conventions

| Frame | +X | +Y | +Z |
|---|---|---|---|
| <code>base_link</code> / ordinary robot frame | forward | left | up |
| camera optical frame | right in the image | down in the image | forward through the lens |

The tf2 matrix confirms the mapping: optical +X maps to robot −Y, optical +Y
maps to robot −Z, and optical +Z maps to robot +X. The optical convention is
different because camera projection and image-coordinate conventions use
right/down/forward; ordinary mobile-robot frames use forward/left/up.

### Transforming a detection to map

After reconstructing $p_{optical}=[X,Y,Z,1]^T$, the map point is

$$
p_{map}={}^{map}T_{optical}(t_{image})p_{optical}.
$$

The future C++ node should request the transform whose target is
<code>map</code>, whose source is the detection/image header frame, and whose
time is the original image header stamp. The transform chain then composes the
static camera mounting transform with the time-varying
<code>map → odom → base_link</code> transforms.

**Inferred.** Using the latest transform is wrong while the robot is driving
or spinning: it applies the robot pose at processing time, not exposure time.
Detector inference and ROS scheduling can make those times materially
different and shift the map estimate.

### Map/world cross-check

**Experimentally verified.** The stationary robot’s live Gazebo model pose was
$(2.12,-21.30,-0.00445)$ with yaw approximately 1.57 rad. After AMCL
localization, <code>tf2_echo map base_link</code> reported translation
$(2.120,-21.300,0.000)$ and yaw 1.570 rad; <code>/amcl_pose</code> reported the
same map x/y and quaternion $(0,0,0.7068251811,0.7073882692)$. The negligible z
difference is the planar base-frame convention versus the simulated contact
pose.

This direct x/y/yaw agreement verifies the assignment’s statement that map
coordinates coincide with Gazebo world coordinates in this launch. The map
YAML’s <code>origin: [-15.1, -25, 0]</code> is the occupancy-image pixel
origin in the map frame; it is not a second transform between map and world.

## Depth Image Representation

### Format, units, and range

**Experimentally verified.**

| Property | Value |
|---|---|
| Encoding | <code>32FC1</code> |
| Numeric type | IEEE-754 32-bit float, one channel |
| Endianness | little-endian in the sampled message |
| Units | metres |
| Meaning | distance along the camera forward/optical axis, i.e. optical $Z$ |
| Invalid/no-return value observed | positive infinity |

**Verified from source code.** The exact simulated sensor’s Xacro sets
<code>&lt;near&gt;0.3&lt;/near&gt;</code> and
<code>&lt;far&gt;100&lt;/far&gt;</code> at
<code>nav2_minimal_tb4_description/urdf/sensors/oakd.urdf.xacro</code>,
lines 132–135. Therefore the configured sensing interval is 0.3 m to 100 m.

### Actual pixel statistics

**Experimentally verified.** A temporary read-only subscriber decoded one
complete 320 × 240 frame without dumping the array:

| Statistic | Count/value | Proportion |
|---|---:|---:|
| Total pixels | 76,800 | 100% |
| Finite pixels | 76,401 | 99.48046875% |
| Invalid pixels | 399 | 0.51953125% |
| Positive infinity | 399 | 0.51953125% |
| NaN | 0 | 0% |
| Negative infinity | 0 | 0% |
| Zero | 0 | 0% |
| Negative finite | 0 | 0% |
| Nonzero finite below 0.3 m | 0 | 0% |
| Finite above 100 m | 0 | 0% |
| Minimum valid depth | 0.4468383789 m | — |
| Maximum valid depth | 46.36310959 m | — |
| Center pixel | 29.42137718 m | — |

The minimum and maximum are scene-dependent observed values, not the configured
sensor limits.

### Optical-axis versus Euclidean distance

**Experimentally verified.** A temporary Gazebo-to-ROS point-cloud bridge was
started only for this diagnostic and then stopped. At $(u,v)=(80,120)$ the
depth image contained 8.8776979 m. The corresponding native Gazebo camera
point had forward coordinate 8.8776979 m but Euclidean norm 9.4309334 m.
At $(160,60)$ the depth was 43.5860062 m, forward coordinate 43.5860062 m,
and norm 45.1276432 m. Thus the image stores the perpendicular forward depth,
not ray length.

The captured depth and cloud messages were 201 ms apart because the temporary
bridge began after the image subscriber; the robot and scene were stationary,
and the compared pixel geometry was unchanged. The equality was checked at
five pixels, including the principal point and off-axis locations.

Gazebo’s native point-cloud fields in this bridge use its camera basis with
+X forward. In the ROS optical frame, forward is +Z, so this is exactly the
$Z=d$ quantity used in the pinhole equations above. The temporary point cloud
is not part of the proposed project architecture.

**Not yet verified.** The current static scene did not independently exercise
an object closer than the near clip or farther than the far clip. The actual
no-return pixels present in the image were +∞; source establishes the clip
limits.

## Nav2 Action Servers

**Experimentally verified.** <code>ros2 action list -t</code> returned:

| Action server | Action type |
|---|---|
| <code>/assisted_teleop</code> | <code>nav2_msgs/action/AssistedTeleop</code> |
| <code>/backup</code> | <code>nav2_msgs/action/BackUp</code> |
| <code>/compute_and_track_route</code> | <code>nav2_msgs/action/ComputeAndTrackRoute</code> |
| <code>/compute_path_through_poses</code> | <code>nav2_msgs/action/ComputePathThroughPoses</code> |
| <code>/compute_path_to_pose</code> | <code>nav2_msgs/action/ComputePathToPose</code> |
| <code>/compute_route</code> | <code>nav2_msgs/action/ComputeRoute</code> |
| <code>/dock_robot</code> | <code>nav2_msgs/action/DockRobot</code> |
| <code>/drive_on_heading</code> | <code>nav2_msgs/action/DriveOnHeading</code> |
| <code>/follow_gps_waypoints</code> | <code>nav2_msgs/action/FollowGPSWaypoints</code> |
| <code>/follow_path</code> | <code>nav2_msgs/action/FollowPath</code> |
| <code>/follow_waypoints</code> | <code>nav2_msgs/action/FollowWaypoints</code> |
| <code>/navigate_through_poses</code> | <code>nav2_msgs/action/NavigateThroughPoses</code> |
| <code>/navigate_to_pose</code> | <code>nav2_msgs/action/NavigateToPose</code> |
| <code>/smooth_path</code> | <code>nav2_msgs/action/SmoothPath</code> |
| <code>/spin</code> | <code>nav2_msgs/action/Spin</code> |
| <code>/undock_robot</code> | <code>nav2_msgs/action/UndockRobot</code> |
| <code>/wait</code> | <code>nav2_msgs/action/Wait</code> |

The current MRTP Navigator wraps only Spin, NavigateToPose, FollowPath, BackUp,
ComputePathToPose, and FollowWaypoints. The existence of additional Jazzy
servers does not create corresponding Navigator methods.

## MRTP Navigator API

The inspected implementation is the course package
<code>MRTP/src/navigation</code> (course Git repository-relative):

- Public API:
  <code>include/navigation/navigation.hpp</code>, lines 43–75.
- Implementation:
  <code>src/navigation.cpp</code>.
- Usage examples:
  <code>src/testnavigator.cpp</code> and
  <code>src/testpackage.cpp</code>.
- Porting notes:
  <code>README.md</code>.

### Methods needed by the future search node

| Purpose | Exact method/signature | Return | Blocking behavior and future use | Source |
|---|---|---|---|---|
| Construct navigation node | <code>Navigator(bool debug=false, bool verbose=false)</code> | constructor | Nonblocking construction; creates publishers, subscriber, action clients, and service clients. Call only after <code>rclcpp::init</code>. | header 54; cpp 33–63 |
| Supply AMCL initial pose | <code>void SetInitialPose(const geometry_msgs::msg::Pose::SharedPtr pose)</code> | void | Publishes an initial pose; does not wait for confirmation. Pose is interpreted in <code>map</code>. | header 58; cpp 69–78, 623–631 |
| Wait for Nav2/localization | <code>void WaitUntilNav2Active()</code> | void | Blocking, with no overall timeout. Waits for AMCL active, waits for an AMCL pose after republishing the initial pose, then waits for BT Navigator active. | header 59; cpp 80–97, 633–669 |
| Navigate one map pose | <code>bool GoToPose(const geometry_msgs::msg::Pose::SharedPtr pose)</code> | bool | Waits indefinitely for the action server and blocks until goal acceptance, then returns before the result. The bool means accepted/rejected, not succeeded/failed. Use for each search pose and for the saved start pose at the end. | header 61; cpp 148–206 |
| Submit a waypoint sequence | <code>bool FollowWaypoints(const std::vector&lt;geometry_msgs::msg::PoseStamped&gt;&amp; poses)</code> | bool | Same accept-then-asynchronous behavior. Caller must populate PoseStamped headers/orientations. It cannot directly interleave a custom Spin after every arrival. | header 63; cpp 261–310 |
| Turn in place | <code>bool Spin(double spin_dist=1.57)</code> | bool | Waits for server and goal acceptance, then asynchronous. Angle is radians; sign controls direction. | header 60; cpp 100–146 |
| Poll completion | <code>bool IsTaskComplete()</code> | bool | Each call spins the Navigator for up to 0.1 s while checking the active result future. Returns true when no tracked task remains. | header 66; cpp 425–476 |
| Read final result code | <code>rclcpp_action::ResultCode GetResult()</code> | result-code enum | Inline/nonblocking. Compare with <code>SUCCEEDED</code>, <code>ABORTED</code>, or <code>CANCELED</code> after completion. | header 67; example <code>testpackage.cpp</code> 49–53, 84–88 |
| Cancel | <code>void CancelTask()</code> | void | Blocking if cancellation is accepted; README explicitly documents this. Implementation calls <code>async_cancel_all_goals()</code> for the active action type. | header 68; cpp 583–621, 710–720; README 91–95 |
| Optional action feedback | <code>std::shared_ptr&lt;const void&gt; GetFeedback() const</code> | generic const pointer | Nonblocking; cast to the matching action Feedback type. Useful for diagnostics, not required to determine completion. | header 69; example <code>testpackage.cpp</code> 41–46, 78–82 |

### Starting pose and returning

**Verified from source code.** Navigator has no method that reads the robot’s
current pose and no getter for its private <code>initial_pose</code>. Its
<code>SetInitialPose</code> name means “tell AMCL the initial pose,” not “capture
where the robot is now.”

**Inferred.** Once AMCL is initialized, record
<code>map → base_link</code> from a TF2 buffer at the search start (or subscribe
to <code>/amcl_pose</code>) and copy that pose. Return with
<code>GoToPose(saved_start_pose)</code>, poll
<code>IsTaskComplete()</code>, and inspect <code>GetResult()</code>. No new
Navigator method is necessary for the return, but an external TF/AMCL read is
necessary to obtain the start.

### Visiting waypoints and spinning

Although <code>FollowWaypoints</code> exists, the assignment requires a spin
at each observation location. The most direct future control flow is an
explicit sequence of <code>GoToPose</code>, completion/result checking, then
<code>Spin</code>, completion/result checking. This is an API conclusion only;
no waypoints were selected and no goals were sent during Step 3.

### Executors and callback processing

**Verified from source code.**

- Goal methods call <code>rclcpp::spin_until_future_complete</code> on the
  Navigator’s own node until goal acceptance.
- <code>IsTaskComplete</code> calls
  <code>spin_until_future_complete(..., 0.1s)</code>, so repeated polling also
  services Navigator callbacks.
- <code>WaitUntilNav2Active</code> and initial-pose waiting also spin the
  Navigator node internally.
- The provided examples busy-wait on <code>IsTaskComplete</code>; they do not
  demonstrate a second node receiving high-rate sensor callbacks.

**Inferred.** If sensor subscriptions live in a
separate search node, that node must also be spun while Navigator actions are
active. If the search class derives from Navigator and creates the sensor
subscriptions on that same node, Navigator’s internal spins can service them.
If separate nodes and an executor are used, the design must avoid adding the
Navigator node to an executor at the same time that its methods try to spin it
internally. This needs deliberate executor design; otherwise image, detection,
and TF-related callbacks may starve or rclcpp may report that the node is
already associated with an executor.

### API limitations and cautions

- **Verified from source code:** There is no current-pose getter.
- **Verified from source code:** There is no per-waypoint task callback in this
  wrapper, so <code>FollowWaypoints</code> alone cannot command custom spins.
- **Verified from source code:** Action-server waits have no timeout.
- **Verified from source code:** <code>CancelTask</code> cancels all goals on
  the relevant action server, not only a stored goal handle.
- **Verified from source code:** The bool returned by action-start methods
  reports acceptance only; completion outcome comes from
  <code>GetResult()</code>.
- **Verified from source code:** The example waypoint PoseStamped objects do
  not populate headers, but the wrapper simply forwards them. Future code
  should explicitly use <code>map</code> frame IDs, valid orientations, and
  appropriate stamps.
- **Verified from source code:** <code>navigation/package.xml</code> declares
  fewer dependencies than its CMake/source use: CMake also finds
  <code>nav_msgs</code>, <code>lifecycle_msgs</code>, and
  <code>action_msgs</code>. The external MRTP repository was not modified.

## Ground-Truth Person Positions

**Experimentally verified.** **Verified from source code.** The installed world
file
<code>nav2_minimal_tb4_sim/worlds/warehouse.sdf</code>, lines 242–256, includes
exactly two person models. <code>gz model --list</code> found both entities in
the running world, and <code>gz model -m ... -p</code> returned the same world
poses:

| Gazebo entity | Referenced model/type | World position (m) | World orientation RPY (rad) | Corresponding map position (m) |
|---|---|---:|---:|---:|
| <code>Person 1 - Standing</code> | OpenRobotics <code>MaleVisitorOnPhone</code>, static standing mesh | (1.000000, -1.000000, 0.000000) | (0, 0, 1.570000) | (1.0, -1.0, 0.0) |
| <code>Person 2 - Walking</code> | Plateau <code>Casual Female</code> / SDF model <code>casual_female</code>, static standing person | (-12.000000, 15.000000, 0.000000) | (0, 0, 0) | (-12.0, 15.0, 0.0) |

For Person 1, yaw 1.57 corresponds to quaternion approximately
$(x,y,z,w)=(0,0,0.7068251811,0.7073882692)$. Person 2 has identity orientation
$(0,0,0,1)$.

The name “Person 2 - Walking” is only the included entity name; the cached
model SDF declares <code>&lt;static&gt;true&lt;/static&gt;</code> and its
description says standing person.

### Nested/local pose resolution

**Verified from source code.** The cached
<code>MaleVisitorOnPhone</code> model has a body link at local pose
$(0,0,0,0,0,0)$, so its included model pose is directly its entity origin.
The cached <code>casual_female</code> model has a collision pose at local
z = 0.9 m and a visual pose at local z = 0.02 m with roll 0.04 rad. Those are
link geometry offsets, not an offset of the model entity. The live
<code>gz model -p</code> results above are already resolved world poses and
therefore avoid mistaking those geometry offsets for the person’s ground-truth
position.

The robot map/world cross-check in the TF section establishes the same
coordinate basis, so the people’s world x/y values are their map x/y ground
truth. These positions are for later evaluation only and must not be hardcoded
into detection, localization, or waypoint selection.

## Future Implementation Considerations

The following are investigation findings, not implemented solutions.

### Synchronization and alignment

- **Experimentally verified:** RGB, depth, and CameraInfo use the same 320 ×
  240 geometry, optical frame, and normally identical timestamps.
- **Inferred:** Copying the RGB header into each future
  <code>Detection2DArray</code> is essential. The search node should retrieve
  the depth frame with that stamp rather than use the latest depth.
- **Inferred:** Cache depth frames or use exact/approximate message
  synchronization. Exact matching is viable in the current simulation, but a
  small tolerance plus explicit validation is more robust to bridge changes.
- **Inferred:** Reject or clip bounding-box pixels outside the 320 × 240 image,
  and use only finite, positive central-region depths for the median.

### QoS

- **Experimentally verified:** All three relevant publishers currently offer
  reliable, volatile QoS.
- **Inferred:** A reliable/volatile subscriber is an exact match. ROS sensor
  data QoS (best effort/volatile) is also compatible with a reliable publisher,
  but QoS should be chosen explicitly and checked if the simulator/bridge
  changes.
- **Not yet verified:** Publisher history depth is not exposed by the live
  graph and should not be assumed.

### TF2 and inference latency

- **Experimentally verified:** Dynamic map/odom/base transforms and static
  camera transforms are present after AMCL initialization.
- **Inferred:** Lookup must use the image/detection stamp and frame ID.
- **Inferred:** TF lookup can initially fail before AMCL publishes
  <code>map → odom</code>, or if the requested stamp lies outside the buffer.
  Handle lookup exceptions and wait with a bounded timeout.
- **Inferred:** Detector inference delay does not invalidate the image stamp,
  but a delay longer than the TF buffer history can cause “extrapolation into
  the past.” Keep inference bounded/process promptly, or configure a longer
  TF buffer cache in the future search node.

### Simulation time

- **Experimentally verified:** The launch and active Nav2/localization nodes
  use simulation time, and sensor stamps are Gazebo simulation stamps.
- **Inferred:** Every future detector/search node and its TF buffer must set
  <code>use_sim_time:=true</code>. Mixing wall time and simulation time will
  make synchronized lookup fail even when frame names are correct.

### Camera limitations

- **Verified from source code:** 320 × 240, 10 Hz, horizontal FOV 1.25 rad,
  configured depth range 0.3–100 m.
- **Experimentally verified:** no-return pixels are +∞ and must be filtered
  before statistics or projection.
- **Inferred:** The depth sensor’s 100 m far clip is not the detector’s usable
  person-recognition range; that range belongs to later detector measurement
  and was intentionally not measured in Step 3.
- **Inferred:** Occlusion, box edges, background pixels, and low resolution
  make a central-region median safer than a single depth sample.

### Navigator and callbacks

- **Verified from source code:** action-start methods are accept-then-async,
  and Navigator internally spins itself.
- **Inferred:** The future control loop must check both the start-method bool
  and the eventual result code, while continuing to service perception
  callbacks.
- **Inferred:** Save the actual localized start via TF/AMCL; Navigator cannot
  provide it.

### Likely direct ROS package dependencies

**Inferred from the required interfaces and inspected API.** The future C++
search package will likely need direct declarations for
<code>rclcpp</code>, <code>navigation</code>, <code>sensor_msgs</code>,
<code>vision_msgs</code>, <code>geometry_msgs</code>,
<code>visualization_msgs</code>, <code>tf2</code>,
<code>tf2_ros</code>, and <code>tf2_geometry_msgs</code>; possibly
<code>message_filters</code>, <code>cv_bridge</code>, or
<code>image_geometry</code> depending on the chosen implementation. This
report does not modify any package manifest.

## Commands Used and Supporting Evidence

Container and process discovery:

    docker ps --format '{{.ID}}\t{{.Names}}\t{{.Image}}\t{{.Status}}\t{{.Mounts}}'
    docker inspect --format '{{.Name}} {{json .Mounts}}' CONTAINER_ID
    docker exec CONTAINER_ID bash -lc \
      'ps -eo pid,ppid,stat,etime,args'

ROS environment and graph:

    source /opt/ros/jazzy/setup.bash
    source /MRTP/MRTP/install/setup.bash
    ros2 topic list -t
    ros2 node list
    ros2 component list
    ros2 action list -t

The existing ROS CLI daemon initially returned a stale partial graph (sensor
topics but no Nav2 nodes/actions). Restarting only the CLI discovery daemon,
not any simulation node, refreshed the graph:

    ros2 daemon stop
    ros2 daemon start

Topic metadata, message fields, and rate:

    ros2 topic info /rgbd_camera/image --verbose
    ros2 topic info /rgbd_camera/depth_image --verbose
    ros2 topic info /rgbd_camera/camera_info --verbose
    ros2 topic echo /rgbd_camera/camera_info --once
    ros2 topic echo /rgbd_camera/image --once --field header
    ros2 topic echo /rgbd_camera/image --once --field encoding
    ros2 topic echo /rgbd_camera/depth_image --once --field header
    ros2 topic echo /rgbd_camera/depth_image --once --field encoding
    timeout 15 ros2 topic hz /rgbd_camera/image --window 100
    timeout 15 ros2 topic hz /rgbd_camera/depth_image --window 100
    timeout 15 ros2 topic hz /rgbd_camera/camera_info --window 100

TF:

    timeout 5 ros2 run tf2_ros tf2_echo \
      base_link oakd_rgb_camera_optical_frame
    timeout 5 ros2 run tf2_ros tf2_echo map base_link
    ros2 run tf2_tools view_frames -t 8 -o /tmp/step3_frames

Gazebo entity inspection:

    gz model --list
    gz model -m "Person 1 - Standing" -p
    gz model -m "Person 2 - Walking" -p
    gz model -m turtlebot4 -p

Relevant installed sources:

    /opt/ros/jazzy/share/nav2_minimal_tb4_sim/worlds/warehouse.sdf
    /opt/ros/jazzy/share/nav2_minimal_tb4_sim/launch/spawn_tb4.launch.py
    /opt/ros/jazzy/share/nav2_minimal_tb4_sim/configs/tb4_bridge.yaml
    /opt/ros/jazzy/share/nav2_minimal_tb4_description/urdf/standard/turtlebot4.urdf.xacro
    /opt/ros/jazzy/share/nav2_minimal_tb4_description/urdf/sensors/oakd.urdf.xacro

Relevant course sources, relative to the course colcon workspace:

    src/navigation/include/navigation/navigation.hpp
    src/navigation/src/navigation.cpp
    src/navigation/src/testnavigator.cpp
    src/navigation/src/testpackage.cpp
    src/navigation/README.md
    src/gazeboenvs/launch/tb4_warehouse.launch.py

The depth/timestamp diagnostic used a temporary rclpy subscriber with
<code>use_sim_time:=true</code>. The optical-axis diagnostic temporarily ran:

    ros2 run ros_gz_bridge parameter_bridge \
      "/rgbd_camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked"

It was stopped immediately after the read-only comparison. The diagnostic
script was temporary and was not retained as project implementation.

Representative live evidence:

    /rgbd_camera/image:
      frame_id: oakd_rgb_camera_optical_frame
      height: 240
      width: 320
      encoding: rgb8

    /rgbd_camera/depth_image:
      frame_id: oakd_rgb_camera_optical_frame
      height: 240
      width: 320
      encoding: 32FC1

    tf2_echo base_link oakd_rgb_camera_optical_frame:
      Translation: [-0.060, 0.000, 0.244]
      Quaternion (xyzw): [-0.500, 0.500, -0.500, 0.500]
      RPY (degree): [-90.000, -0.000, -90.000]

    Gazebo:
      Person 1 - Standing: [1.000000 -1.000000 0.000000], yaw 1.570000
      Person 2 - Walking: [-12.000000 15.000000 0.000000], yaw 0.000000

## Unresolved Questions and Limitations

- **Not yet verified:** The live DDS graph reports publisher history depth as
  UNKNOWN for the three sensor topics; the numeric queue depth remains
  unknown.
- **Not yet verified:** Near-clip and far-clip invalid behavior were not
  separately forced by changing the scene. Existing no-return pixels were
  experimentally +∞, and the clip values are source-verified.
- **Not yet verified:** Detector reliability range and inference latency are
  later-step measurements. No model was downloaded or run.
- **Not yet verified:** The executor architecture for the eventual search node
  must be chosen and tested when implementation begins. This investigation
  identifies the Navigator constraints but intentionally does not implement a
  solution.
- The first CLI graph query used stale daemon data. All final topic/action/node
  results in this report came from the refreshed graph and were cross-checked
  against live component/process inspection.

### Step 3 completion audit

- [x] Color, depth, and calibration topics: exact names, message types,
  publishers, frequencies, QoS, resolutions, encodings, and frames recorded.
- [x] Camera intrinsics: K, P, D/model, $f_x$, $f_y$, $c_x$, $c_y$, and
  pixel-to-3D equations recorded; RGB/depth alignment checked.
- [x] Optical-frame transformation: live translation/quaternion/RPY captured;
  axes and timestamped map transformation explained.
- [x] Depth representation: float32 metres, optical-axis distance, configured
  range, actual statistics, and +∞ invalid sentinel established.
- [x] Nav2 actions and MRTP Navigator: live server/type list plus exact API,
  source lines, blocking behavior, results, cancellation, and executor
  constraints documented.
- [x] Two Gazebo people: entity/model names, resolved live world poses,
  orientations, and corresponding map coordinates recorded.

All six Step 3 requirements were successfully verified. The explicitly open
items above are implementation details or extra DDS/edge-case measurements;
they do not leave a Step 3 completion item unchecked.

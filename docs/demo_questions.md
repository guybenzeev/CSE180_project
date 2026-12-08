# Demo questions and answers

- [Official demo questions](#official-demo-questions)
- [Likely follow-ups](#likely-follow-ups)
- [Step 3: system exploration](#step-3-system-exploration)
- [Demo world result](#demo-world-result)

## Official demo questions

### Why is the optical frame oriented the way it is?

It matches the image. Pixel columns increase to the right, so x points right.
Rows increase downward, so y points down. Depth goes into the scene, so z
points forward. The pinhole equations then work directly, with no sign flips.

The robot's frame is different: x forward, y left, z up. TF applies the fixed
rotation between them.

| Optical axis | Image direction | Robot axis |
| --- | --- | --- |
| x | right | −y |
| y | down | −z |
| z | forward | +x |

### Why is the transform at the image's timestamp needed?

YOLO takes about 0.3 s, and the robot may have moved or turned since the
picture was taken. The pixel and depth describe what the camera saw then, so we
need the camera's pose at that moment.

For example, if the robot turns at 0.5 rad/s, using the latest pose would be
about 9° off. For a person 8 m away, that is an error of over 1 m.

In the code, the detector copies the image header into its output. The search
node uses that timestamp to find the matching depth image and camera pose.

### What does the merge rule do when two people stand close together?

The basic rule treats any detection within 0.6 m of a known person as that
person. Two people closer than that could become one, reported somewhere
between them.

We reduce this by matching boxes one-to-one within each image, so two boxes in
one picture cannot both be the same person. If we repeatedly see both at once,
they stay separate. If one always hides the other, they could still be merged.

## Likely follow-ups

### How does a pixel become a map position?

1. Take a robust depth d from the person's box.
2. Apply the pinhole model to get a point in the optical frame:

   ```text
   X = (u − cx) · d / fx
   Y = (v − cy) · d / fy
   Z = d
   ```

3. Transform the point to `map` with the camera pose from when the image was
   taken.
4. Push the point back slightly, from the body surface toward the body center.

### Why not use a single depth pixel?

It could land on the wall behind the person or between their legs. We find the
group of depths that belongs to the person in front and use that.

### What does the 0.31 surface correction do?

Depth measures the front of the body, but the true position is the center. We
push the point away from the camera by 0.31 times the person's estimated width,
which is capped at 1 m.

### How do you avoid false positives?

- Keep only "person" boxes with a confidence of at least 0.5.
- Never report a person from a single detection.
- Require several consistent detections, usually from different viewpoints.
  Fewer are enough when they are very strong.
- Reject points at impossible heights or outside the map.

### Why a threshold of 0.5?

We tested it on 476 labeled frames. A threshold of 0.25 gave 30 duplicate boxes,
and 0.6 lost 30 detections of a partly cropped person. 0.5 did neither.
[Detector evaluation](detector_evaluation.md)

### How did you choose the waypoints?

We modeled what the camera can see from different positions, with walls and
shelves blocking the view. We then picked stops that cover the floor with a
short drive. The route has 27 stops and 128 headings, with about 97% modeled
coverage, so someone in a blind spot could be missed.
[Route evaluation](demo_optimized.md)

### Why not just use AMCL?

It drifts. We measured errors of up to about 1 m. We line up each laser scan
with the map to get a better pose, and use odometry to get the pose at the
image's exact time. [Scan-refined robot pose](scan_pose_refinement.md)

### Did you use ground truth?

Not while running, and never the positions of people.

We used it once offline. The supplied map is up to about 0.27 m off from Gazebo.
We compared our scan-aligned robot pose with Gazebo's true robot pose in one
pilot run and fitted a correction. Without it, the average error is about 0.15 m
instead of 0.09 m.

### Did you test on the demo world beforehand?

Yes. We ran it once after receiving the file. It found all four people, and we
did not change the code, the waypoints or the world file afterward.

### Did you use AI?

Yes. YOLO is our detector. We also used an AI assistant to help write and test
the code, including the scan alignment and the map calibration.

### How do you read the final count?

Count the `Confirmed person` lines printed after `Search finished`. There is one
line per person. The number after "person" is an internal ID, not a count.

## Step 3: system exploration

### Which topics carry the camera data?

| Data | Topic | Type | Encoding |
| --- | --- | --- | --- |
| Color | `/rgbd_camera/image` | `sensor_msgs/msg/Image` | `rgb8` |
| Depth | `/rgbd_camera/depth_image` | `sensor_msgs/msg/Image` | `32FC1` |
| Calibration | `/rgbd_camera/camera_info` | `sensor_msgs/msg/CameraInfo` | — |

All three are 320 × 240 and use the frame `oakd_rgb_camera_optical_frame`.

### Which `camera_info` entries are fx, fy, cx and cy?

| Parameter | Entry | Value |
| --- | --- | ---: |
| fx | `k[0]` | 221.77 |
| fy | `k[4]` | 221.77 |
| cx | `k[2]` | 160 |
| cy | `k[5]` | 120 |

### Where is the camera on the robot?

`tf2_echo base_link oakd_rgb_camera_optical_frame` gives (−0.06, 0, 0.244) m,
with the axes in the [table above](#why-is-the-optical-frame-oriented-the-way-it-is).

### What unit does depth use, and what does an empty pixel hold?

Depth is in metres, stored as 32-bit floats. It is measured along the camera's
forward axis, not as the straight-line distance. A pixel with nothing in range
holds `+inf`, so we discard non-finite values.

### Which Nav2 actions and `Navigator` methods matter?

The main action servers are `navigate_to_pose`, `navigate_through_poses`,
`follow_waypoints`, `compute_path_to_pose`, `follow_path`, `spin`, `backup` and
`wait`. We use the `Navigator` methods `GoToPose`, `Spin`, `IsTaskComplete`,
`GetResult` and `CancelTask`.

### Where are the two people in the default world?

Person 1 (Standing) is at (1, −1). Person 2 (Walking) is at (−12, 15).

## Demo world result

One full run of `demo_world_Lab-04L.sdf` with `demo_calibrated`, before the demo.
It found 4 of 4 people with no false positives in 15.4 minutes.

| Person | True (x, y) m | Reported (x, y) m | Error | Detections |
| --- | --- | --- | ---: | ---: |
| 1 | (12.6, 6.6) | (12.657, 6.623) | 0.061 m | 61 |
| 2 | (12.9, −23.2) | (12.965, −23.130) | 0.096 m | 168 |
| 3 | (−7.0, 11.0) | (−7.089, 10.953) | 0.101 m | 244 |
| 4 | (−12.5, −16.0) | (−12.400, −16.011) | 0.101 m | 191 |

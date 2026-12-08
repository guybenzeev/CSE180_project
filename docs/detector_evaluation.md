# Step 5 Detector Evaluation

Measurement date: 2026-12-05 (America/Los_Angeles).

## Experiment design

The trials use the live Gazebo RGB camera with the COCO YOLO11n checkpoint
running on the ROS container's CPU. The simulator continued to run while
the robot was driven between fixtures by bounded teleop velocity commands.
The commands used the existing velocity smoother and collision monitor. The
trial conditions were primarily stationary. The robot faced the target, then
held position while the recorder collected 30 distinct processed frames.

The two static Gazebo models provide evaluation targets. Their world
positions enter only the trial records, where they establish distances and
viewing angles. The detector uses camera frames alone. For every processed
frame the recorder joins the original RGB image, the detection array, the
detector's timing message, and the timestamped camera TF. The horizontal
distance is from the camera lens origin to the model origin in the map
plane. Optical $Z$ is the projection onto the camera's forward axis. It
can differ substantially from horizontal range when the subject is
off-center. Neither quantity is a depth value sampled inside a box.
The Walking-model trials additionally recorded the Gazebo base pose
while stationary. For those trials the reported distances use the Gazebo
pose composed with the measured camera mounting translation.

The acquisition score floor was 0.10. The same saved predictions are
scored at multiple confidence thresholds so that each threshold sees
identical frames. Target boxes are reviewed from saved RGB snapshots and
recorded in the labels file. A processed frame counts as a hit when a
retained person box has intersection-over-union of at least 0.30 with the
reviewed target box. At most one box per frame counts toward the hit rate.
Extra retained boxes are counted separately, including duplicates.
The reliability criterion is at least 27 hits in 30 visibly positive
stationary frames at the selected operating settings.

## Standing model results

These centered trials viewed the Standing model from the east. Distances
are medians from the stamped TF samples. The paired rows at 2, 4, 6 and
8 m used the same stationary pose. The 3 and 5 m settings were tested
on separate approaches within 0.17 m of each other.

| Nominal range | Measured range, 320 / 640 (m) | 320 px hits | 640 px hits | Median 640 px confidence on hits |
|---:|---:|---:|---:|---:|
| 2 m | 2.10 / 2.10 | 0/30 | 0/30 | — |
| 3 m | 3.10 / 2.93 | 0/30 | 30/30 | 0.757 |
| 4 m | 4.09 / 4.09 | 0/30 | 30/30 | 0.811 |
| 5 m | 5.10 / 4.95 | 0/30 | 30/30 | 0.766 |
| 6 m | 6.09 / 6.09 | 0/30 | 30/30 | 0.811 |
| 8 m | 7.92 / 7.92 | 0/30 | 30/30 | 0.686 |

The table uses a score cutoff of 0.50. At 2.10 m the camera framed the
Standing model from the upper torso down, with the head outside the image.
No person boxes cleared even the 0.10 capture floor. A single maximum
recognition radius does not describe this close-range behavior.

At about 4 m and 25° off-center, both sizes scored 30/30 hits at 0.50,
including 30/30 at 640 px with median confidence 0.789. In the 640 px trial
the planar range was 3.91 m and the optical-axis $Z$ to the model origin
was 3.52 m. A separate slow 50.3° sweep at 3.94 m yielded 26/26 hits, including
17 samples whose heading changed by more than 0.015 rad since the preceding
processed frame. The sweep stayed within about −24° to +26° of the subject.
This trial covers one slow turn and includes brief stationary samples at
either end.

## Walking model results

These trials viewed the Walking model from the north, with one additional
northwest viewpoint. Distances and bearings come from the stationary
Gazebo pose. Every array contains boxes in the original 320 × 240 image.
The results use a score cutoff of 0.50 and 30 frames per setting.

| Condition | Horizontal range (m) | Optical Z (m) | Target bearing | 320 px hits | 640 px hits | Median 640 px confidence |
|---|---:|---:|---:|---:|---:|---:|
| Centered, nominal 2 m | 1.81 | 1.81 | +2.0° | — | 30/30 | 0.529 |
| Centered, nominal 3 m | 2.80 | 2.80 | +1.8° | — | 30/30 | 0.911 |
| Centered, nominal 4 m | 3.85 | 3.85 | +1.3° | 30/30 | 30/30 | 0.913 |
| Centered, nominal 5 m | 4.89 | 4.89 | +1.5° | — | 30/30 | 0.879 |
| Centered, nominal 6 m | 5.95 | 5.94 | +2.5° | — | 30/30 | 0.886 |
| Centered, nominal 8 m | 8.07 | 8.03 | +5.2° | 30/30 | 30/30 | 0.845 |
| Off-center, nominal 6 m | 5.92 | 5.58 | −19.7° | — | 30/30 | 0.897 |
| Northwest aspect, nominal 4 m | 3.90 | 3.89 | +4.3° | — | 30/30 | 0.827 |

The head and shoulders were clipped at 1.81 m. This model still produced
a consistent 0.529 score at that pose. The Standing model failed at
2.10 m, so the two close-range outcomes cannot be combined into a claim
of reliable detection within 2 m. As a distance cross-check, Gazebo put
the camera about 2.08 m from the Standing model during its 2.10 m TF
trial. The Walking trial at 8 m measured 8.07 m from Gazebo and 8.20 m
from localized TF. The full CSV retains both values where captured.

## Confidence and input size

The table includes all 476 reviewed visible-target frames at 640 px with
the 3 Hz cap, including the sweep. Extra boxes include duplicates.

| Score cutoff | Matched frames | Extra boxes | Note |
|---:|---:|---:|---|
| 0.25 | 446/476 | 30 | Second box on the Standing model in all 30 of the 7.92 m frames |
| 0.35 | 446/476 | 0 | Removed those duplicate boxes |
| 0.50 | 446/476 | 0 | Retained all credited hits at 0.35 and selected as the default |
| 0.60 | 416/476 | 0 | Lost all 30 hits on the cropped Walking model at 1.81 m |

At the 640 px operating setting, 0.50 preserves the measured recall at
0.35 with more score margin against unseen backgrounds. It also preserves
the cropped Walking-model hits lost at 0.60. The 30-frame start background
check used 320 px and returned an empty array for every frame even at the
0.10 capture floor. Background diversity is limited.

The 640 px setting restored the Standing model's detections in the paired
4, 6 and 8 m centered trials. The Walking model passed the paired 4 and
8 m trials at both input sizes. The larger input changes the scale at
which the model sees the same RGB pixels. Its additional compute cost
is justified by the difference on the Standing model.
[Reliability and throughput figure](figures/detector_performance.png)

## Inference timing and queue behavior

Prediction time is wall time around the Ultralytics prediction call.
These pooled values use the 3 Hz cap. The observed output rate uses the
detector's processed-frame counter over each capture window. The CSV
also reports the exact-join rate, which can be lower when the recorder
misses one of the source messages.

| Model input | Timed frames | Mean (ms) | Median (ms) | p95 (ms) | Median output rate | Trial rate range |
|---:|---:|---:|---:|---:|---:|---:|
| 320 px | 300 | 145 | 124 | 242 | 2.94 Hz | 2.88–3.03 Hz |
| 640 px | 476 | 325 | 329 | 439 | 2.76 Hz | 2.41–2.98 Hz |

The rate estimate uses receipt times, so short-window queue and transport
jitter can move it slightly above the inference start cap. At a separate
1 Hz cap the detector produced 12 joined frames in 11.06 wall seconds,
or 0.99 Hz. Between those first and last outputs it handled 91 camera
callbacks, overwrote 80 pending frames and completed 11 new predictions.
That confirms the latest-frame policy under throttling.

The 640 px Walking runs measured 0.48–0.60 s p95 from image acquisition
to the independent recorder's receipt, in simulation seconds. Earlier
Standing raw files carry a detector-local <code>source_age_sim_ms</code>
field. The inference callback delayed dispatching that node's clock
updates, so that field is excluded from the age results. The 640 px
prediction time includes preprocessing and postprocessing, and its wall
measurements remain valid. Simulation time advanced about 0.96–1.02 s
per wall second across the capture windows. One detector process snapshot
used about 451 MiB of resident memory while Gazebo was running.

## Handoff to Sessions 2 and 3

| Setting | Recommendation |
|---|---|
| Model and input | COCO <code>yolo11n.pt</code>, CPU, two compute threads, 640 px input |
| Person score threshold | 0.50 |
| Inference cap and expected cadence | 3.0 Hz cap, measured roughly 2.4–3.0 processed frames per wall second |
| Effective planning radius | **5.8 m horizontal**, a conservative input for the next planning session |
| Close observation | Prefer roughly 3 m of standoff when possible. The Standing model missed at 2.10 m. |
| Observation dwell | **2.0 s after each heading settles**, aiming for at least three outputs whose image stamps are after settling |
| Perception fusion | Match RGB acquisition stamps to depth and TF. Start with at least one second of recent depth history given the measured delivery ages. |

The 5.8 m radius is below the 5.92 m successful off-center Walking trial
and both centered limits of about 8 m. The Standing model passed the
off-center and sweep tests at about 4 m. Treat longer off-center
recognition for that model and other viewpoints as unmeasured. At the
slowest observed 640 px rate, a two-second stationary dwell allows
roughly four to five processed frames before accounting for settling
and delivery phase. Use the acquisition stamp to decide which frames
belong to the current view.

## Verification and data

The CSE180 detector built with the MRTP underlay. Its package test suite
passed four tests. The generated copyright test remained skipped per
its existing template. The labeled dataset contains 27 trials and
788 joined processed frames. Every analyzed output was matched to a
source RGB frame. Each emitted box had the agreed <code>person</code>
class, finite in-bounds coordinates and a matching individual header.
The annotated image also published with the original optical header.
In a final standalone launch at the oblique Walking viewpoint, the
default 0.50 threshold published a <code>person</code> box at score 0.827.
Raising the live threshold to 0.99 produced a stamped empty array.
Restoring 0.50 restored the detection.

The simulator remains parked at the last experimental pose, approximately
<code>(-13.75, 18.42, -1.174)</code> in Gazebo world x, y and yaw.

- [Raw per-frame JSON](detector_trials/)
- [Image-space ground-truth labels](detector_trial_labels.json)
- [Per-trial and per-threshold metrics CSV](detector_metrics.csv)
- [Reliability and performance plot](figures/detector_performance.png)

## Repeat the experiment

Run the tested build and setup from the [implementation guide](detector_implementation.md).
In the simulation container, start the detector with a low score floor and
the timestamped timing topic enabled.

~~~bash
ros2 launch detector detector.launch.py use_sim_time:=true \
  input_size:=640 confidence_threshold:=0.10 max_inference_hz:=3.0 \
  metrics_topic:=/person_detector/frame_metrics
~~~

In a separate terminal, use the existing simulator and keyboard teleop.
Set a low forward speed, confirm clearance in Gazebo or RViz, and release
the controls before collecting each stationary trial. Keep other velocity
clients idle while teleoperating. Check the optical view in RViz with the RGB
stream or start the detector with <code>publish_annotated:=true</code>.

~~~bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/cmd_vel_nav -p use_sim_time:=true
~~~

Use the reported camera coordinates and trial labels to reproduce the
views. Center the Standing model from the east along approximately
<code>y = -1 m</code>. Approach the Walking model from the north along
approximately <code>x = -12 m</code>. The Walking model is a static mesh
despite its entity name. Take a 30-frame sample with the robot parked.
Save images outside the checkout for label review.

~~~bash
cd /MRTP/CSE180/src/CSE180_project
env_python=/tmp/cse180-detector-venv/bin/python
trial_dir=/tmp/cse180-detector-repeat
"$env_python" tools/capture_detector_trial.py --target standing --xyz 1 -1 0 \
  --view centered --frames 30 --output "$trial_dir/raw/standing_repeat.json" \
  --snapshots "$trial_dir/snapshots" --ros-args -p use_sim_time:=true
~~~

For the Walking trials use <code>--target walking --xyz -12 15 0</code>.
While parked, use <code>gz model -m turtlebot4 -p</code> and pass the
six printed XYZ and RPY values to <code>--gazebo-base-pose</code>.
The capture tool writes both the Gazebo reference and the stamped TF
observations when given this reference.

Change <code>input_size</code> with <code>ros2 param set /person_detector
input_size 320</code> to repeat at the same pose. Review the samples and add
an entry keyed by the trial name with <code>"roi": [left, top, right,
bottom]</code> in original pixels. For a background trial use a null ROI.
For a moving trial use <code>per_frame</code> to assign separate ROIs keyed
by the zero-based frame index. Summarize the included trials from the
project root as follows.

~~~bash
python3 tools/summarize_detector_trials.py \
  --trials docs/detector_trials --labels docs/detector_trial_labels.json \
  --output docs/detector_metrics.csv \
  --plot docs/figures/detector_performance.png
~~~

## Limits of the measurements

Repeated images of static meshes are correlated. The reliability criterion
describes the recorded viewpoints and image conditions of this simulator.
Surface appearance, occlusion, person orientation, camera motion, and CPU
load can shift the usable distance and cadence. The collector measures
throughput and inference latency while Gazebo and Nav2 are running.

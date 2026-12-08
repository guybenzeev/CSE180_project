# Step 5 Detector Implementation

The standalone <code>person_detector</code> node runs pretrained COCO YOLO11n
on the warehouse RGB stream. YOLO11n is the 2.6-million-parameter Nano model.
The container exposed 11 ARM64 CPUs and no NVIDIA or Direct Rendering
device. PyTorch confirmed that both CUDA and MPS were unavailable. The CPU
inference measurements are for Docker running alongside the active warehouse.
[YOLO11 model specifications](https://docs.ultralytics.com/models/yolo11/)

## Environment and build

Run inside the course container on Jazzy, with the course workspace already
built. These commands use Python 3.12.3, the container's ROS-compatible
CPython. The virtual environment and the detector build directories sit
outside the course checkout. Setting the build interpreter explicitly
ensures that the generated ROS entry point uses the same environment as
PyTorch. The existing CSE180 and MRTP overlays remain available separately.

~~~bash
source /opt/ros/jazzy/setup.bash
source /MRTP/MRTP/install/setup.bash
cd /MRTP/CSE180

detector_venv=/tmp/cse180-detector-venv
detector_build=/tmp/cse180-detector-build
project=/MRTP/CSE180/src/CSE180_project
/usr/bin/python3 -m venv --system-site-packages "$detector_venv"
"$detector_venv/bin/python" -m pip install \
  --index-url https://download.pytorch.org/whl/cpu torch==2.7.1 torchvision==0.22.1
"$detector_venv/bin/python" -m pip install -r "$project/detector/requirements-cpu.txt"

mkdir -p "$HOME/.cache/cse180-detector"
curl -fL https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt \
  -o "$HOME/.cache/cse180-detector/yolo11n.pt"
sha256sum "$HOME/.cache/cse180-detector/yolo11n.pt"

"$detector_venv/bin/python" /usr/bin/colcon --log-base "$detector_build/log" \
  build --packages-select detector --symlink-install \
  --build-base "$detector_build/build" --install-base "$detector_build/install"
source "$detector_build/install/setup.bash"
~~~

The tested release asset has SHA-256
<code>0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1</code>.
Use this trusted pretrained asset or another trusted model file. The tested
runtime was Ultralytics 8.3.187, Torch 2.7.1+cpu, torchvision 0.22.1,
NumPy 1.26.4, and OpenCV 4.11.0.86. ROS package dependencies are declared
in <code>package.xml</code>. The model and environment are local setup
artifacts.

Other resolved dependencies were Polars 2.2.0, ultralytics-thop 2.2.5,
SciPy 1.11.4, Matplotlib 3.6.3, Pillow 10.2.0, PyYAML 6.0.1,
Requests 2.31.0 and psutil 5.9.8. The plot and capture utilities use the
same environment.

## Standalone launch

~~~bash
ros2 launch detector detector.launch.py use_sim_time:=true
ros2 topic echo /person_detections --once
~~~

Use separate terminals for the launch and echo. The launch can also be
run directly with <code>ros2 run detector person_detector --ros-args -p
use_sim_time:=true</code> after sourcing the overlay.

| Parameter | Purpose |
|---|---|
| <code>image_topic</code> | <code>/rgbd_camera/image</code> by default |
| <code>detection_topic</code> | <code>/person_detections</code> by default |
| <code>model</code> | Local pretrained model file, default <code>~/.cache/cse180-detector/yolo11n.pt</code> |
| <code>confidence_threshold</code> | Minimum accepted score of 0.50 by default, tune at runtime |
| <code>max_inference_hz</code> | Maximum of 3.0 inference starts per wall second, tune at runtime |
| <code>input_size</code> | Letterboxed 640 px network input by default, multiple of 32, tune at runtime |
| <code>device</code> | <code>cpu</code> in the tested environment |
| <code>cpu_threads</code> | Two PyTorch CPU compute threads by default |
| <code>publish_annotated</code> | Optional debugging image, false by default |
| <code>annotated_topic</code> | <code>/person_detections/image</code> by default |
| <code>metrics_topic</code> | Optional timestamped <code>DiagnosticArray</code> channel, disabled by default |
| <code>use_sim_time</code> | True in the standalone launch |

For the evaluated confidence and input settings, see the
[performance handoff](detector_evaluation.md).

## Image and detection contract

| Field | Value |
|---|---|
| Source | <code>/rgbd_camera/image</code>, <code>sensor_msgs/msg/Image</code>, 320 × 240 <code>rgb8</code> |
| Output | <code>/person_detections</code>, <code>vision_msgs/msg/Detection2DArray</code>, reliable and volatile |
| Result class | Literal <code>person</code> in <code>results[0].hypothesis.class_id</code> |
| Result confidence | Model score in <code>results[0].hypothesis.score</code> |
| Pixel box | <code>bbox.center.position.x/y</code>, <code>bbox.size_x/y</code> and zero <code>bbox.center.theta</code> |
| Frame and time | Original acquisition time and <code>oakd_rgb_camera_optical_frame</code> copied to the array and each detection |
| No accepted boxes | A stamped empty array for every successfully processed frame |

The converter uses the message row stride and changes RGB to BGR for the
Ultralytics NumPy interface. An already packed BGR message can use a view.
Ultralytics returns image-space <code>xyxy</code> after reversing its resize
and padding. The node checks the returned original shape, clips coordinates
to the image rectangle and rejects degenerate boxes. It also checks the
class and confidence when constructing the ROS messages. The ROS
<code>id</code> stays empty because the node does not track identities.
[Ultralytics prediction API](https://docs.ultralytics.com/modes/predict/)

## Frame scheduling and timing

The camera subscriber requests best-effort, volatile delivery with a depth
of one. The subscription callback overwrites one pending image in the node.
A steady-clock timer processes the pending image when the wall-time rate
limit permits, with one inference active at a time. The timer consumes that
pending message once. This bounds the input queue and favors recent frames
even if simulated time drifts relative to wall time. The model is initialized
and warmed once at startup.

For evaluation, enable <code>metrics_topic:=/person_detector/frame_metrics</code>.
The device, model prediction wall time, processing wall time and input/output
counters are reported with the original camera
header. Model prediction time includes Ultralytics preprocessing and
postprocessing. It excludes the RGB conversion and ROS publication.
Metrics delivery is separate from the detection interface. To estimate
capture-to-receipt age, the recorder compares the acquisition stamp to its
own simulation clock at receipt.

## Checks

Run the detector tests in the sourced ROS container with the same interpreter.

~~~bash
cd /MRTP/CSE180/src/CSE180_project/detector
/tmp/cse180-detector-venv/bin/python -m pytest -q -p no:cacheprovider test
~~~

Message tests cover padded RGB/BGR conversion, image-edge clipping, non-person
and score filtering, the installed Jazzy box fields and preserved headers on
empty and nonempty arrays. The live capture tool additionally joins outputs
back to the source RGB and TF by acquisition stamp.
[Live evaluation](detector_evaluation.md)

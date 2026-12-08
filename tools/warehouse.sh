#!/usr/bin/env bash
set -eo pipefail

project=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)
mrtp_install=${MRTP_INSTALL:-/MRTP/MRTP/install}
runtime="$project/.cse180-runtime"
model="$runtime/models/yolo11n.pt"
model_sha=0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1

if [[ ! -r /opt/ros/jazzy/setup.bash || ! -r "$mrtp_install/setup.bash" ]]; then
  echo "Run this inside the MRTP Jazzy container with a built course underlay." >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
source "$mrtp_install/setup.bash"
abi=$(/usr/bin/python3 -c 'import sys; print(sys.implementation.cache_tag)')
platform="$runtime/$(uname -m)-$abi"
venv="$platform/venv"
build="$platform/build"
install="$platform/install"
log="$platform/log"
export PIP_CACHE_DIR="$platform/pip-cache"
export YOLO_CONFIG_DIR="$platform/ultralytics"
python="$venv/bin/python"

prepare_runtime() {
  mkdir -p "$platform" "$runtime/models"
  touch "$runtime/COLCON_IGNORE"
}

check_model() {
  printf '%s  %s\n' "$model_sha" "$1" | sha256sum --check --status
}

check_python() {
  "$python" -c 'import cv2, rclpy, torch, torchvision, ultralytics
assert torch.__version__.split("+")[0] == "2.7.1"
assert torch.version.cuda is None
assert torchvision.__version__.split("+")[0] == "0.22.1"
assert ultralytics.__version__ == "8.3.187"'
}

setup() {
  prepare_runtime
  if [[ ! -x "$python" ]]; then
    /usr/bin/python3 -m venv --system-site-packages "$venv"
  fi
  if ! check_python 2>/dev/null; then
    if [[ -n "${CSE180_SEED_VENV:-}" ]]; then
      seed_python="$CSE180_SEED_VENV/bin/python"
      seed_site=$("$seed_python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
      site=$("$python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
      cp -a "$seed_site/." "$site/"
    else
      "$python" -m pip install --index-url https://download.pytorch.org/whl/cpu \
        torch==2.7.1 torchvision==0.22.1
      "$python" -m pip install -r "$project/detector/requirements-cpu.txt"
    fi
    check_python
  fi
  if [[ -f "$model" ]]; then
    if ! check_model "$model"; then
      echo "Checkpoint checksum mismatch. Move $model aside and rerun setup." >&2
      return 1
    fi
  else
    candidate=$(mktemp "$runtime/models/yolo11n.part.XXXXXX")
    if [[ -n "${CSE180_SEED_MODEL:-}" ]]; then
      cp -- "$CSE180_SEED_MODEL" "$candidate"
    else
      curl -fL --retry 2 https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt \
        -o "$candidate"
    fi
    check_model "$candidate"
    mv -- "$candidate" "$model"
  fi
  printf 'Detector environment and verified checkpoint ready in %s\n' "$runtime"
}

source_overlay() {
  if [[ ! -r "$install/setup.bash" ]]; then
    echo "Run bash tools/warehouse.sh setup and build first." >&2
    exit 1
  fi
  source "$install/setup.bash"
}

mode=${1:-full}
if (( $# > 0 )); then shift; fi
case "$mode" in
  setup) setup ;;
  build)
    prepare_runtime
    if [[ ! -x "$python" || ! -r "$model" ]]; then
      echo "Run bash tools/warehouse.sh setup first." >&2
      exit 1
    fi
    "$python" /usr/bin/colcon --log-base "$log" build \
      --base-paths "$project/detector" "$project/search" \
      --packages-select detector search --build-base "$build" --install-base "$install"
    ;;
  test)
    source_overlay
    "$python" /usr/bin/colcon --log-base "$log" test \
      --base-paths "$project/detector" "$project/search" \
      --packages-select detector search --build-base "$build" --install-base "$install"
    exec colcon --log-base "$log" test-result --test-result-base "$build" --verbose
    ;;
  sim) exec ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True "$@" ;;
  full|demo)
    source_overlay
    profile=tracking
    launch_args=()
    for arg in "$@"; do
      case "$arg" in
        profile:=*) profile=${arg#profile:=} ;;
        *) launch_args+=("$arg") ;;
      esac
    done
    tracking_file=tracking_default.yaml
    runtime_file=runtime_stationary.yaml
    profile_args=()
    case "$profile" in
      original) tracking_file=tracking_baseline.yaml ;;
      tracking) ;;
      refined) tracking_file=tracking_refined.yaml ;;
      experimental) tracking_file=tracking_experimental.yaml ;;
      demo_optimized|demo_probabilistic|demo_resolved|demo_uncertainty|demo_refined|demo_calibrated)
        tracking_file=tracking_experimental.yaml
        runtime_file=runtime_demo_optimized.yaml
        profile_args=(route_plan:=demo_optimized detector_inference_worker:=true
          detector_max_inference_hz:=5.0)
        case "$profile" in
          demo_probabilistic) profile_args+=(viewpoint_assessment:=angular_lateral) ;;
          demo_resolved) profile_args+=(viewpoint_assessment:=resolved_lateral) ;;
          demo_uncertainty|demo_refined|demo_calibrated)
            profile_args+=(viewpoint_assessment:=resolved_lateral
              single_view_assessment:=range angular_uncertainty:=grouped)
            ;;&
          demo_refined|demo_calibrated) profile_args+=(pose_refinement:=scan) ;;&
          demo_calibrated)
            profile_args+=("calibration_config:=$(ros2 pkg prefix --share search)/config/calibration_warehouse.yaml")
            ;;
        esac
        ;;
      suppression) tracking_file=tracking_suppression.yaml ;;
      suppression_v2) tracking_file=tracking_suppression_v2.yaml ;;
      optimized) runtime_file=runtime_adaptive.yaml ;;
      sweep) runtime_file=runtime_sweep.yaml ;;
      *) echo "Unknown warehouse profile: $profile" >&2; exit 2 ;;
    esac
    configs="$(ros2 pkg prefix --share search)/config"
    set -- "tracking_config:=$configs/$tracking_file" "runtime_config:=$configs/$runtime_file" "${profile_args[@]}" "${launch_args[@]}"
    if [[ "$mode" == demo ]]; then set -- waypoint_limit:=2 "$@"; fi
    exec ros2 launch search full_search.launch.py use_sim_time:=true "model:=$model" "$@"
    ;;
  detector)
    source_overlay
    exec ros2 launch detector detector.launch.py use_sim_time:=true "model:=$model" "$@"
    ;;
  perception)
    source_overlay
    exec ros2 launch search search.launch.py use_sim_time:=true autonomous:=false "$@"
    ;;
  record-rgbd)
    if [[ $# -ne 1 || -e "$1" ]]; then
      echo "Usage: bash tools/warehouse.sh record-rgbd NEW_BAG_DIRECTORY" >&2
      exit 2
    fi
    exec ros2 bag record -s mcap -o "$1" --topics /rgbd_camera/image /rgbd_camera/depth_image \
      /rgbd_camera/camera_info /person_detections /tf /tf_static /odom /clock /amcl_pose
    ;;
  rviz)
    source_overlay
    exec rviz2 -d "$(ros2 pkg prefix --share search)/rviz/found_people.rviz" \
      --ros-args -p use_sim_time:=true "$@"
    ;;
  *)
    echo "Usage: bash tools/warehouse.sh {setup|build|test|sim|full|demo|detector|perception|record-rgbd|rviz}" >&2
    exit 2
    ;;
esac

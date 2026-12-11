#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "$ROOT/real_maps/car_env.sh" ]]; then
    source "$ROOT/real_maps/car_env.sh"
fi

IMAGE="${SHOOT_ZHOU_IMAGE:-shoot_zhou_real:jazzy}"
CONTAINER_NAME="${SHOOT_ZHOU_CONTAINER_NAME:-shoot_zhou_real_active}"
UI_PORT="${AIM_TUNER_PORT:-18765}"
BASE_PORT="${BASE_PORT:-/dev/abot}"
SHOOT_PORT="${SHOOT_PORT:-/dev/shoot}"
SHOOT_BAUD="${SHOOT_BAUD:-9600}"
HOST_UID="$(id -u)"
container_log_pid=""
container_started=false

if [[ -z "${DISPLAY:-}" ]]; then
    if [[ -S /tmp/.X11-unix/X0 ]]; then
        DISPLAY=:0
        export DISPLAY
    else
        echo "No desktop DISPLAY is available; launch this shortcut from the car desktop session." >&2
        exit 1
    fi
fi

for required in \
    "$ROOT/real_maps/car_env.sh" \
    "$ROOT/ros2_ws/src/abot_driver_ros2/launch/hardware.launch.py" \
    "$ROOT/ros2_ws/src/shoot_bringup/launch/real_car.launch.py" \
    "$ROOT/ros2_ws/src/shoot_vision_ros2/scripts/target_detector_node.py" \
    "$ROOT/ros2_ws/src/shoot_vision_ros2/scripts/opencv_uvc_camera_node.py" \
    "$ROOT/ros2_ws/src/shoot_control_ros2/scripts/aim_shoot_tuner.py" \
    "$ROOT/ros2_ws/src/shoot_control_ros2/shoot_control_ros2/aim_shoot_core.py" \
    "$ROOT/ros2_ws/src/shoot_bringup/config/fastdds_local_shm.xml"; do
    if [[ ! -f "$required" ]]; then
        echo "Required hot-mounted file is missing: $required" >&2
        exit 1
    fi
done
mkdir -p "$ROOT/real_logs"

cleanup() {
    status=$?
    trap - EXIT INT TERM
    if [[ -n "$container_log_pid" ]]; then
        kill -TERM "$container_log_pid" 2>/dev/null || true
        wait "$container_log_pid" 2>/dev/null || true
    fi
    if [[ "$container_started" == true ]] && docker inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
        docker stop -t 3 "$CONTAINER_NAME" >/dev/null 2>&1 || true
    fi
    if [[ "$status" -ne 0 && -t 0 ]]; then
        read -r -p "启动失败（退出码 $status），按回车关闭终端..."
    fi
    exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

for old_name in "$CONTAINER_NAME" shoot_zhou_real_active; do
    if docker inspect "$old_name" >/dev/null 2>&1; then
        docker stop -t 3 "$old_name" >/dev/null
        docker rm "$old_name" >/dev/null 2>&1 || true
    fi
done

container_script="$(cat <<'CONTAINER'
set -euo pipefail
set +u
source /opt/ros/jazzy/setup.bash
source /ws/ros2_ws/install/setup.bash
set -u
hardware_pid=""
camera_pid=""
detector_pid=""
tuner_pid=""
shutdown() {
    status=$?
    trap - EXIT INT TERM
    if [[ -n "$tuner_pid" ]]; then
        kill -TERM "$tuner_pid" 2>/dev/null || true
        wait "$tuner_pid" 2>/dev/null || true
    fi
    for pid in "$detector_pid" "$camera_pid" "$hardware_pid"; do
        if [[ -n "$pid" ]]; then
            kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
            wait "$pid" 2>/dev/null || true
        fi
    done
    exit "$status"
}
trap shutdown EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

setsid ros2 launch abot_driver_ros2 hardware.launch.py \
    base_port:="${BASE_PORT:-/dev/abot}" \
    shoot_port:="${SHOOT_PORT:-/dev/shoot}" \
    perform_calibration:=false use_shooter:=false use_ekf:=true \
    > /ws/real_logs/aim_tune_hardware.log 2>&1 &
hardware_pid=$!

if [[ "${CAMERA_BACKEND:-opencv_uvc}" == "opencv_uvc" ]]; then
    setsid ros2 run shoot_vision_ros2 opencv_uvc_camera_node.py --ros-args \
        -p video_device:="${VIDEO_DEVICE:-/dev/video0}" \
        -p pixel_format:="${CAMERA_PIXEL_FORMAT:-MJPG}" \
        -p width:=640 -p height:=480 \
        -p fps:="${CAMERA_FPS:-60}" \
        -p camera_info_file:=/ws/ros2_ws/install/shoot_vision_ros2/share/shoot_vision_ros2/config/camera_calibration.yaml \
        > /ws/real_logs/aim_tune_camera.log 2>&1 &
else
    setsid ros2 launch shoot_bringup real_car.launch.py \
        use_hardware:=false use_navigation:=false use_lidar:=false \
        use_camera:=true use_vision:=false use_slam:=false \
        video_device:="${VIDEO_DEVICE:-/dev/video0}" \
        camera_backend:="${CAMERA_BACKEND:-opencv_uvc}" \
        orbbec_launch_file:="${ORBBEC_LAUNCH_FILE:-gemini2.launch.py}" \
        camera_pixel_format:="${CAMERA_PIXEL_FORMAT:-MJPG}" \
        camera_fps:="${CAMERA_FPS:-60}" \
        > /ws/real_logs/aim_tune_camera.log 2>&1 &
fi
camera_pid=$!

setsid ros2 run shoot_vision_ros2 target_detector_node.py --ros-args \
    -p use_sim_time:=false -p simulation_mode:=false \
    -p processing_rate:="${TARGET_RATE:-120.0}" \
    -p tag_size:="${TAG_SIZE:-0.05}" \
    -p aruco_dict_mode:="${ARUCO_DICT_MODE:-alvar_5x5}" \
    -p aruco_pose_mode:="${ARUCO_POSE_MODE:-fixed_distance}" \
    -p fixed_target_distance:="${FIXED_TARGET_DISTANCE:-1.35}" \
    -p aruco_min_side_px:="${ARUCO_MIN_SIDE_PX:-9.0}" \
    -p aruco_max_side_px:="${ARUCO_MAX_SIDE_PX:-140.0}" \
    -p draw_top_left_hud:=false \
    > /ws/real_logs/aim_tune_detector.log 2>&1 &
detector_pid=$!

python3 /tmp/aim_shoot_tuner.py --mode node --port "${AIM_TUNER_PORT:-18765}" &
tuner_pid=$!
wait "$tuner_pid"
CONTAINER
)"

docker_args=(
    --rm -d
    --name "$CONTAINER_NAME"
    --network=host
    --ipc=host
    --privileged
    -e "FASTRTPS_DEFAULT_PROFILES_FILE=/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/config/fastdds_local_shm.xml"
    -v /dev:/dev
    -v "$ROOT/real_maps:/ws/real_maps:ro"
    -v "$ROOT/real_maps/car_env.sh:/ws/real_maps/car_env.sh:rw"
    -v "$ROOT/real_logs:/ws/real_logs"
    -v "$ROOT/ros2_ws/src/shoot_bringup/config/fastdds_local_shm.xml:/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/config/fastdds_local_shm.xml:ro"
    -v "$ROOT/ros2_ws/src/abot_driver_ros2/launch/hardware.launch.py:/ws/ros2_ws/install/abot_driver_ros2/share/abot_driver_ros2/launch/hardware.launch.py:ro"
    -v "$ROOT/ros2_ws/src/shoot_bringup/launch/real_car.launch.py:/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/launch/real_car.launch.py:ro"
    -v "$ROOT/ros2_ws/src/shoot_vision_ros2/scripts/opencv_uvc_camera_node.py:/ws/ros2_ws/install/shoot_vision_ros2/lib/shoot_vision_ros2/opencv_uvc_camera_node.py:ro"
    -v "$ROOT/ros2_ws/src/shoot_vision_ros2/scripts/target_detector_node.py:/ws/ros2_ws/install/shoot_vision_ros2/lib/shoot_vision_ros2/target_detector_node.py:ro"
    -v "$ROOT/ros2_ws/src/shoot_vision_ros2/scripts/illumination.py:/ws/ros2_ws/install/shoot_vision_ros2/lib/shoot_vision_ros2/illumination.py:ro"
    -v "$ROOT/ros2_ws/src/shoot_vision_ros2/config/camera_calibration.yaml:/ws/ros2_ws/install/shoot_vision_ros2/share/shoot_vision_ros2/config/camera_calibration.yaml:ro"
    -v "$ROOT/ros2_ws/src/shoot_control_ros2/scripts/aim_shoot_tuner.py:/tmp/aim_shoot_tuner.py:ro"
    -v "$ROOT/ros2_ws/src/shoot_control_ros2/shoot_control_ros2/aim_shoot_core.py:/ws/ros2_ws/install/shoot_control_ros2/lib/python3.12/site-packages/shoot_control_ros2/aim_shoot_core.py:ro"
    -e "BASE_PORT=$BASE_PORT"
    -e "SHOOT_PORT=$SHOOT_PORT"
    -e "SHOOT_BAUD=$SHOOT_BAUD"
    -e "VIDEO_DEVICE=${VIDEO_DEVICE:-/dev/video0}"
    -e "TAG_SIZE=${TAG_SIZE:-0.05}"
    -e "TARGET_RATE=${TARGET_RATE:-120.0}"
    -e "ARUCO_DICT_MODE=${ARUCO_DICT_MODE:-alvar_5x5}"
    -e "ARUCO_POSE_MODE=${ARUCO_POSE_MODE:-fixed_distance}"
    -e "FIXED_TARGET_DISTANCE=${FIXED_TARGET_DISTANCE:-1.35}"
    -e "ARUCO_MIN_SIDE_PX=${ARUCO_MIN_SIDE_PX:-9.0}"
    -e "ARUCO_MAX_SIDE_PX=${ARUCO_MAX_SIDE_PX:-140.0}"
    -e "AIM_PIXEL_X=${AIM_PIXEL_X:-}"
    -e "AIM_PIXEL_Y=${AIM_PIXEL_Y:-}"
    -e "RING_AIM_PIXEL_X=${RING_AIM_PIXEL_X:-}"
    -e "RING_AIM_PIXEL_Y=${RING_AIM_PIXEL_Y:-}"
    -e "ROTATING_AIM_PIXEL_X=${ROTATING_AIM_PIXEL_X:-}"
    -e "ROTATING_AIM_PIXEL_Y=${ROTATING_AIM_PIXEL_Y:-}"
    -e "MOVING_AIM_PIXEL_X=${MOVING_AIM_PIXEL_X:-}"
    -e "MOVING_AIM_PIXEL_Y=${MOVING_AIM_PIXEL_Y:-}"
    -e "SHOOT_PULSE_MS=${SHOOT_PULSE_MS:-180}"
    -e "SHOOT_CONTROL_ARGS=${SHOOT_CONTROL_ARGS:-}"
    -e "ARUCO_LK_MAX_MISS=${ARUCO_LK_MAX_MISS:-8}"
    -e "CAMERA_BACKEND=${CAMERA_BACKEND:-opencv_uvc}"
    -e "ORBBEC_LAUNCH_FILE=${ORBBEC_LAUNCH_FILE:-gemini2.launch.py}"
    -e "CAMERA_PIXEL_FORMAT=${CAMERA_PIXEL_FORMAT:-MJPG}"
    -e "CAMERA_FPS=${CAMERA_FPS:-60}"
    -e "CAMERA_UNDISTORT=${CAMERA_UNDISTORT:-0}"
    -e "CAMERA_APPLY_V4L2=${CAMERA_APPLY_V4L2:-0}"
    -e "CAMERA_EXPOSURE_AUTO=${CAMERA_EXPOSURE_AUTO:-}"
    -e "CAMERA_EXPOSURE_ABSOLUTE=${CAMERA_EXPOSURE_ABSOLUTE:-}"
    -e "CAMERA_GAIN=${CAMERA_GAIN:-}"
    -e "CAMERA_SOFT_AE=${CAMERA_SOFT_AE:-1}"
    -e "CAMERA_ROTATE_180=${CAMERA_ROTATE_180:-1}"
    -e "DOUBAO_API_KEY=${DOUBAO_API_KEY:-}"
    -e "DOUBAO_MODEL=${DOUBAO_MODEL:-}"
    -e "DOUBAO_ENDPOINT_ID=${DOUBAO_ENDPOINT_ID:-}"
    -e "DOUBAO_BASE_URL=${DOUBAO_BASE_URL:-}"
    -e "AUDIO_TEMPO=${AUDIO_TEMPO:-1.25}"
    -e "AUDIO_ALSA_DEVICE=${AUDIO_ALSA_DEVICE:-plughw:0,0}"
    -e "AIM_TUNER_PORT=$UI_PORT"
)
if [[ -S "/run/user/$HOST_UID/pulse/native" ]]; then
    docker_args+=(-v "/run/user/$HOST_UID/pulse/native:/tmp/pulse-native" -e "PULSE_SERVER=unix:/tmp/pulse-native")
fi
if [[ -r "$HOME/.config/pulse/cookie" ]]; then
    docker_args+=(-v "$HOME/.config/pulse/cookie:/tmp/pulse-cookie:ro" -e "PULSE_COOKIE=/tmp/pulse-cookie")
fi
if [[ -d /dev/snd ]]; then
    docker_args+=(--device /dev/snd:/dev/snd)
fi

active_containers="$(docker ps -q)"
if [[ -z "$active_containers" ]]; then
    shopt -s nullglob
    stale_shm=(/dev/shm/fastrtps_*)
    if ((${#stale_shm[@]})); then
        if ! rm -f -- "${stale_shm[@]}" 2>/dev/null; then
            docker run --rm --ipc=host --network=none --entrypoint /bin/rm "$IMAGE" \
                -f -- "${stale_shm[@]}" >/dev/null 2>&1 || true
        fi
        echo "Removed ${#stale_shm[@]} stale Fast DDS shared-memory lock file(s)."
    fi
    shopt -u nullglob
fi

docker run "${docker_args[@]}" "$IMAGE" /bin/bash -lc "$container_script"
container_started=true
docker logs -f "$CONTAINER_NAME" >> "$ROOT/real_logs/aim_shoot_tune.log" 2>&1 &
container_log_pid=$!

python3 "$ROOT/ros2_ws/src/shoot_control_ros2/scripts/aim_shoot_tuner.py" \
    --mode host-ui --port "$UI_PORT"

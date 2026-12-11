#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cli_ENABLE_RVIZ_set="${ENABLE_RVIZ+x}"; cli_ENABLE_RVIZ="${ENABLE_RVIZ-}"
cli_ENABLE_RVIZ_CAMERA_set="${ENABLE_RVIZ_CAMERA+x}"; cli_ENABLE_RVIZ_CAMERA="${ENABLE_RVIZ_CAMERA-}"
cli_CAMERA_DEBUG_PREVIEW_FPS_set="${CAMERA_DEBUG_PREVIEW_FPS+x}"; cli_CAMERA_DEBUG_PREVIEW_FPS="${CAMERA_DEBUG_PREVIEW_FPS-}"
cli_CAMERA_SOFT_AE_set="${CAMERA_SOFT_AE+x}"; cli_CAMERA_SOFT_AE="${CAMERA_SOFT_AE-}"
cli_CAMERA_ROTATE_180_set="${CAMERA_ROTATE_180+x}"; cli_CAMERA_ROTATE_180="${CAMERA_ROTATE_180-}"
cli_DOUBAO_DISABLE_THINKING_set="${DOUBAO_DISABLE_THINKING+x}"; cli_DOUBAO_DISABLE_THINKING="${DOUBAO_DISABLE_THINKING-}"
cli_CLUE_MODE_set="${CLUE_MODE+x}"; cli_CLUE_MODE="${CLUE_MODE-}"
if [[ -f "$ROOT/real_maps/car_env.sh" ]]; then
    source "$ROOT/real_maps/car_env.sh"
fi
[[ "$cli_ENABLE_RVIZ_set" != x ]] || ENABLE_RVIZ="$cli_ENABLE_RVIZ"
[[ "$cli_ENABLE_RVIZ_CAMERA_set" != x ]] || ENABLE_RVIZ_CAMERA="$cli_ENABLE_RVIZ_CAMERA"
[[ "$cli_CAMERA_DEBUG_PREVIEW_FPS_set" != x ]] || CAMERA_DEBUG_PREVIEW_FPS="$cli_CAMERA_DEBUG_PREVIEW_FPS"
[[ "$cli_CAMERA_SOFT_AE_set" != x ]] || CAMERA_SOFT_AE="$cli_CAMERA_SOFT_AE"
[[ "$cli_CAMERA_ROTATE_180_set" != x ]] || CAMERA_ROTATE_180="$cli_CAMERA_ROTATE_180"
[[ "$cli_DOUBAO_DISABLE_THINKING_set" != x ]] || DOUBAO_DISABLE_THINKING="$cli_DOUBAO_DISABLE_THINKING"
[[ "$cli_CLUE_MODE_set" != x ]] || CLUE_MODE="$cli_CLUE_MODE"
shoot_config=""
for candidate in "${SHOOT_CONFIG_YAML:-}" "$HOME/Desktop/shoot_config.yaml" "$HOME/桌面/shoot_config.yaml" "$ROOT/docker/shoot_config.yaml"; do
    if [[ -n "$candidate" && -f "$candidate" ]]; then
        shoot_config="$candidate"
        break
    fi
done
if [[ -f "$shoot_config" ]]; then
    while IFS= read -r line || [[ -n "$line" ]]; do
        line="${line%%#*}"
        [[ "$line" == *:* ]] || continue
        key="${line%%:*}"
        value="${line#*:}"
        key="${key//[[:space:]]/}"
        value="${value%$'\r'}"
        value="${value#"${value%%[![:space:]]*}"}"
        value="${value%"${value##*[![:space:]]}"}"
        if [[ ${#value} -ge 2 ]]; then
            case "$value" in
                \"*\"|\'*\') value="${value:1:${#value}-2}" ;;
            esac
        fi
        case "$key" in
            enable_rviz) [[ "$cli_ENABLE_RVIZ_set" == x ]] || ENABLE_RVIZ="$value" ;;
            enable_rviz_camera) [[ "$cli_ENABLE_RVIZ_CAMERA_set" == x ]] || ENABLE_RVIZ_CAMERA="$value" ;;
            camera_debug_fps) [[ "$cli_CAMERA_DEBUG_PREVIEW_FPS_set" == x ]] || CAMERA_DEBUG_PREVIEW_FPS="$value" ;;
            camera_soft_ae) [[ "$cli_CAMERA_SOFT_AE_set" == x ]] || CAMERA_SOFT_AE="$value" ;;
            camera_rotate_180) [[ "$cli_CAMERA_ROTATE_180_set" == x ]] || CAMERA_ROTATE_180="$value" ;;
            doubao_disable_thinking) [[ "$cli_DOUBAO_DISABLE_THINKING_set" == x ]] || DOUBAO_DISABLE_THINKING="$value" ;;
            clue_mode) [[ "$cli_CLUE_MODE_set" == x ]] || CLUE_MODE="$value" ;;
        esac
    done < "$shoot_config"
fi
nav2_params_file="$ROOT/ros2_ws/src/shoot_bringup/config/nav2_params_real.yaml"
for candidate in "${NAV2_PARAMS_YAML:-}" "$HOME/Desktop/nav2_params_real.yaml" "$HOME/桌面/nav2_params_real.yaml" "$ROOT/ros2_ws/src/shoot_bringup/config/nav2_params_real.yaml"; do
    if [[ -n "$candidate" && -f "$candidate" ]]; then
        nav2_params_file="$candidate"
        break
    fi
done
if [[ -z "${LIDAR_PORT:-}" ]]; then
    if [[ -e /dev/rplidar ]]; then
        LIDAR_PORT="/dev/rplidar"
    else
        shopt -s nullglob
        for candidate in /dev/serial/by-id/*b400e7a8b66def119b9ce7c2c169b110*; do
            if [[ -e "$candidate" ]]; then
                LIDAR_PORT="$candidate"
                break
            fi
        done
        shopt -u nullglob
        if [[ -z "${LIDAR_PORT:-}" ]]; then
            LIDAR_PORT="/dev/rplidar"
        fi
    fi
fi
IMAGE="${SHOOT_ZHOU_IMAGE:-shoot_zhou_real:jazzy}"
HOST_UID="$(id -u)"
HOST_GID="$(id -g)"
container_name="${SHOOT_ZHOU_CONTAINER_NAME:-shoot_zhou_real_active}"
container_run_attempted=false
docker_pid=""
host_audio_dir=""
host_audio_pid=""
stop_timeout=10
mkdir -p "$ROOT/real_maps" "$ROOT/real_logs"

write_desktop_run_summary() {
    local desktop_dir="" candidate_dir
    for candidate_dir in "$HOME/Desktop" "$HOME/桌面"; do
        if [[ -d "$candidate_dir" ]]; then
            desktop_dir="$candidate_dir"
            break
        fi
    done
    [[ -n "$desktop_dir" ]] || return 0

    local target_file="$desktop_dir/Abot最近一次运行日志.txt"
    local tmp_file
    tmp_file="$(mktemp "$desktop_dir/.Abot_last_run_log.XXXXXX" 2>/dev/null)" || return 0

    local repo_head="unknown"
    repo_head="$(git -C "$ROOT" rev-parse --short HEAD 2>/dev/null || echo unknown)"

    {
        echo "========================================"
        echo "[1. 运行概览与生效参数]"
        echo "========================================"
        echo "生成时间: $(date '+%Y-%m-%d %H:%M:%S %z')"
        echo "运行模式: ${action:-}"
        echo "退出码: ${status:-0}"
        echo "仓库版本: $repo_head"
        echo "shoot_config.yaml: ${shoot_config:-未使用}"
        echo "nav2_params_real.yaml: ${nav2_params_file:-}"
        echo "ENABLE_RVIZ: ${ENABLE_RVIZ:-0}"
        echo "ENABLE_RVIZ_CAMERA: ${ENABLE_RVIZ_CAMERA:-0}"
        echo "LIDAR_PORT: ${LIDAR_PORT:-}"
        echo "VIDEO_DEVICE: ${VIDEO_DEVICE:-/dev/video0}"
        echo ""
        echo "========================================"
        echo "[2. 当前点位 real_waypoints.yaml]"
        echo "========================================"
        if [[ -s "$ROOT/real_maps/real_waypoints.yaml" ]]; then
            cat "$ROOT/real_maps/real_waypoints.yaml"
        else
            echo "(空或不存在)"
        fi
        echo ""
        echo "========================================"
        echo "[3. 当前导航参数核心摘要]"
        echo "========================================"
        if [[ -n "${nav2_params_file:-}" && -s "$nav2_params_file" ]]; then
            grep -nE 'inflation_radius|cost_scaling_factor|xy_goal_tolerance|yaw_goal_tolerance|vx_max|vx_min|vy_max|wz_max|time_before_collision|min_points|controller_frequency|time_steps|batch_size' "$nav2_params_file" || true
        else
            echo "(空或不存在)"
        fi
        echo ""
        echo "========================================"
        echo "[4. 控制与成绩日志 control.log]"
        echo "========================================"
        if [[ -s "$ROOT/real_logs/control.log" ]]; then
            cat "$ROOT/real_logs/control.log"
        else
            echo "(空或不存在)"
        fi
        echo ""
        echo "========================================"
        echo "[5. 视觉与识别日志 vision.log (末尾 150 行)]"
        echo "========================================"
        if [[ -s "$ROOT/real_logs/vision.log" ]]; then
            tail -n 150 "$ROOT/real_logs/vision.log"
        else
            echo "(空或不存在)"
        fi
        echo ""
        echo "========================================"
        echo "[6. 导航与雷达日志 nav.log (末尾 250 行)]"
        echo "========================================"
        if [[ -s "$ROOT/real_logs/nav.log" ]]; then
            tail -n 250 "$ROOT/real_logs/nav.log"
        else
            echo "(空或不存在)"
        fi
        echo ""
        echo "========================================"
        echo "[7. 底盘与硬件日志 hardware.log (末尾 120 行)]"
        echo "========================================"
        if [[ -s "$ROOT/real_logs/hardware.log" ]]; then
            tail -n 120 "$ROOT/real_logs/hardware.log"
        else
            echo "(空或不存在)"
        fi
        echo ""
        echo "========================================"
        echo "[8. RViz 与叠加日志 rviz.log / overlay.log (各末尾 50 行)]"
        echo "========================================"
        echo "--- rviz.log ---"
        if [[ -s "$ROOT/real_logs/rviz.log" ]]; then
            tail -n 50 "$ROOT/real_logs/rviz.log"
        else
            echo "(空或不存在)"
        fi
        echo "--- overlay.log ---"
        if [[ -s "$ROOT/real_logs/overlay.log" ]]; then
            tail -n 50 "$ROOT/real_logs/overlay.log"
        else
            echo "(空或不存在)"
        fi
    } > "$tmp_file" 2>/dev/null

    if mv -f "$tmp_file" "$target_file" 2>/dev/null; then
        echo "已更新桌面运行日志: $target_file"
    else
        rm -f -- "$tmp_file" 2>/dev/null || true
    fi
}

cleanup_host_outputs() {
    status=$?
    trap - EXIT
    trap '' INT TERM
    if [[ -n "$host_audio_pid" ]]; then
        kill -TERM -- "-$host_audio_pid" 2>/dev/null || kill -TERM "$host_audio_pid" 2>/dev/null || true
        wait "$host_audio_pid" 2>/dev/null || true
        host_audio_pid=""
    fi
    if [[ -n "$host_audio_dir" && -d "$host_audio_dir" ]]; then
        rm -rf -- "$host_audio_dir"
        host_audio_dir=""
    fi
    if [[ "$container_run_attempted" == true ]] && docker image inspect "$IMAGE" >/dev/null 2>&1; then
        if ! docker run --rm --network=none \
            -v "$ROOT/real_maps:/ws/real_maps" \
            -v "$ROOT/real_logs:/ws/real_logs" \
            --entrypoint /usr/bin/chown "$IMAGE" -R "$HOST_UID:$HOST_GID" \
            /ws/real_maps /ws/real_logs >/dev/null 2>&1; then
            echo "Could not restore host ownership on real_maps/real_logs." >&2
        fi
    fi
    case "${action:-}" in
        start|slam|nav|lidar|control)
            if [[ "$container_run_attempted" == true ]]; then
                write_desktop_run_summary || true
            fi
            ;;
    esac
    exit "$status"
}
trap cleanup_host_outputs EXIT
handle_host_signal() {
    local signal_name="$1"
    local signal_status=130
    case "$signal_name" in
        TERM) signal_status=143 ;;
    esac
    trap '' INT TERM
    if [[ "$container_run_attempted" == true ]]; then
        docker stop -t "$stop_timeout" "$container_name" >/dev/null 2>&1 || true
    fi
    if [[ -n "$docker_pid" ]]; then
        kill -TERM "$docker_pid" 2>/dev/null || true
    fi
    exit "$signal_status"
}
trap 'handle_host_signal INT' INT
trap 'handle_host_signal TERM' TERM

usage() {
    echo "Usage: $0 {start|slam|nav|lidar|control|imu-cal|imu-monitor|shoot|shell|auto-waypoints} [arguments...]" >&2
    echo "  shoot [serial_port] [baud_rate] (defaults: /dev/shoot 9600)" >&2
}

if [[ $# -lt 1 ]]; then
    usage
    exit 2
fi

action="$1"
shift
if [[ "$action" == slam ]]; then stop_timeout=15; fi

select_navigation_map() {
    if [[ -f "$ROOT/real_maps/field_map.yaml" ]]; then
        echo "Loading real field map: $ROOT/real_maps/field_map.yaml" >&2
        printf 'map:=/ws/real_maps/field_map.yaml'
    else
        echo "错误：未找到实车地图 $ROOT/real_maps/field_map.yaml；请先运行建图并保存地图。" >&2
        echo "ERROR: real map is missing; run slam and save a map before navigation." >&2
        return 1
    fi
}

stack_script='set -euo pipefail
mode="$1"
map_arg="$2"
shift 2
mkdir -p /ws/real_logs /ws/real_maps
for name in hardware nav vision control rviz overlay; do : > "/ws/real_logs/${name}.log"; done
pids=()
nav_pid=
save_map_on_exit=false
configure_camera() {
    [[ "${CAMERA_APPLY_V4L2:-0}" == 1 ]] || return 0
    local device="${VIDEO_DEVICE:-/dev/video0}"
    [[ -e "$device" ]] || { echo "WARNING: camera device $device is unavailable; skipping V4L2 setup."; return 0; }
    if ! v4l2-ctl -d "$device" --set-fmt-video=width=640,height=480,pixelformat=${CAMERA_PIXEL_FORMAT:-MJPG}; then
        echo "WARNING: could not set 640x480 ${CAMERA_PIXEL_FORMAT:-MJPG} on $device; continuing camera startup."
    fi
    if [[ "${CAMERA_SOFT_AE:-1}" == 1 ]]; then
        echo "CAMERA_SOFT_AE=1: skipping V4L2 exposure/gain pre-write."
        return 0
    fi
    local control_listing auto_control="" absolute_control=""
    if ! control_listing="$(v4l2-ctl -d "$device" --list-ctrls 2>&1)"; then
        echo "WARNING: could not list V4L2 controls on $device: $control_listing; skipping exposure setup."
        return 0
    fi
    if grep -Eq "^[[:space:]]*auto_exposure([[:space:]]|$)" <<< "$control_listing"; then
        auto_control=auto_exposure
    elif grep -Eq "^[[:space:]]*exposure_auto([[:space:]]|$)" <<< "$control_listing"; then
        auto_control=exposure_auto
    fi
    if grep -Eq "^[[:space:]]*exposure_time_absolute([[:space:]]|$)" <<< "$control_listing"; then
        absolute_control=exposure_time_absolute
    elif grep -Eq "^[[:space:]]*exposure_absolute([[:space:]]|$)" <<< "$control_listing"; then
        absolute_control=exposure_absolute
    fi
    local exposure_controls=()
    if [[ -n "${CAMERA_EXPOSURE_AUTO:-}" ]]; then
        if [[ -n "$auto_control" ]]; then
            exposure_controls+=("$auto_control=${CAMERA_EXPOSURE_AUTO}")
        else
            echo "WARNING: $device supports neither auto_exposure nor exposure_auto; skipping exposure mode."
        fi
    fi
    if [[ -n "${CAMERA_EXPOSURE_ABSOLUTE:-}" ]]; then
        if [[ -n "$absolute_control" ]]; then
            exposure_controls+=("$absolute_control=${CAMERA_EXPOSURE_ABSOLUTE}")
        else
            echo "WARNING: $device supports neither exposure_time_absolute nor exposure_absolute; skipping exposure value."
        fi
    fi
    if [[ -n "${CAMERA_GAIN:-}" ]]; then
        if grep -Eq "^[[:space:]]*gain([[:space:]]|$)" <<< "$control_listing"; then
            exposure_controls+=("gain=${CAMERA_GAIN}")
        else
            echo "WARNING: $device does not support gain control; skipping gain value."
        fi
    fi
    if ((${#exposure_controls[@]})); then
        if ! v4l2-ctl -d "$device" --set-ctrl="$(IFS=,; echo "${exposure_controls[*]}")"; then
            echo "WARNING: could not set exposure controls on $device; continuing camera startup."
        fi
    fi
}
cleanup() {
    status=$?
    trap - EXIT INT TERM
    if [[ "$save_map_on_exit" == true ]]; then
        echo "Saving map to /ws/real_maps/field_map.yaml and field_map.pgm (overwriting existing files)."
        rm -f /ws/real_maps/.field_map_tmp.yaml /ws/real_maps/.field_map_tmp.pgm
        if ros2 run nav2_map_server map_saver_cli -f /ws/real_maps/.field_map_tmp --ros-args -p save_map_timeout:=8.0 >>/ws/real_logs/nav.log 2>&1 \
            && [[ -s /ws/real_maps/.field_map_tmp.yaml && -s /ws/real_maps/.field_map_tmp.pgm ]]; then
            sed -i "s|image:.*|image: field_map.pgm|" /ws/real_maps/.field_map_tmp.yaml
            mv -f /ws/real_maps/.field_map_tmp.pgm /ws/real_maps/field_map.pgm
            mv -f /ws/real_maps/.field_map_tmp.yaml /ws/real_maps/field_map.yaml
        else
            rm -f /ws/real_maps/.field_map_tmp.yaml /ws/real_maps/.field_map_tmp.pgm
            echo "Map save failed; inspect /ws/real_logs/nav.log." >&2
            status=1
        fi
    fi
    for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
    for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
    exit "$status"
}
trap cleanup EXIT
trap "exit 130" INT TERM
launch_logged() {
    log_name="$1"; shift
    setsid "$@" >>"/ws/real_logs/${log_name}.log" 2>&1 &
    pids+=("$!")
}
wait_for_active() {
    node="$1"
    for ((tick = 0; tick < 360; tick++)); do
        state="$(ros2 lifecycle get "$node" 2>/dev/null || true)"
        if [[ "$state" == active* ]]; then echo "$node is active"; return 0; fi
        if [[ -n "$nav_pid" ]] && ! kill -0 "$nav_pid" 2>/dev/null; then
            wait "$nav_pid" || true
            echo "Navigation launch exited before $node became active; inspect nav.log." >&2
            return 1
        fi
        sleep 0.5
    done
    echo "Timed out waiting for $node; inspect /ws/real_logs/nav.log." >&2
    return 1
}
shooter_enabled=false
if [[ "$mode" == start ]]; then shooter_enabled=true; fi
launch_logged hardware ros2 launch abot_driver_ros2 hardware.launch.py \
    perform_calibration:=false imu_calibration_file:=/ws/real_maps/imu_calibration.yaml \
    "use_shooter:=$shooter_enabled" use_ekf:=true fire_pulse_ms:="${SHOOT_PULSE_MS:-180}"
slam_enabled=false
if [[ "$mode" == slam ]]; then slam_enabled=true; fi
nav_args=(ros2 launch shoot_bringup real_car.launch.py \
    use_hardware:=false use_navigation:=true use_vision:=false \
    use_lidar:=true use_camera:=false "use_slam:=$slam_enabled" \
    "video_device:=${VIDEO_DEVICE:-/dev/video0}" \
    "serial_port:=${LIDAR_PORT:-/dev/rplidar}" \
    "serial_baudrate:=${LIDAR_BAUDRATE:-1000000}" \
    "scan_mode:=${LIDAR_SCAN_MODE-DenseBoost}" \
    "scan_frequency:=${LIDAR_SCAN_FREQUENCY:-10.0}" \
    "camera_backend:=${CAMERA_BACKEND:-opencv_uvc}" \
    "orbbec_launch_file:=${ORBBEC_LAUNCH_FILE:-gemini2.launch.py}" \
    "camera_pixel_format:=${CAMERA_PIXEL_FORMAT:-MJPG}" \
    "camera_fps:=${CAMERA_FPS:-60}" \
    "target_tag_size:=${TAG_SIZE:-0.05}" \
    "target_processing_rate:=${TARGET_RATE:-120.0}")
if [[ -n "$map_arg" ]]; then nav_args+=("$map_arg"); fi
nav_args+=("$@")
launch_logged nav "${nav_args[@]}"
nav_pid="${pids[-1]}"
if [[ "$mode" != slam ]]; then
    configure_camera
    launch_logged vision ros2 launch shoot_bringup real_car.launch.py \
        use_hardware:=false use_navigation:=false use_lidar:=false \
        use_camera:=true use_vision:=true use_slam:=false \
        "video_device:=${VIDEO_DEVICE:-/dev/video0}" \
        "camera_backend:=${CAMERA_BACKEND:-opencv_uvc}" \
        "orbbec_launch_file:=${ORBBEC_LAUNCH_FILE:-gemini2.launch.py}" \
        "camera_pixel_format:=${CAMERA_PIXEL_FORMAT:-MJPG}" \
        "camera_fps:=${CAMERA_FPS:-60}" \
        "target_tag_size:=${TAG_SIZE:-0.05}" \
        "target_processing_rate:=${TARGET_RATE:-120.0}"
fi
if [[ "$mode" == slam ]]; then
    wait_for_active /slam_toolbox
    save_map_on_exit=true
    if [[ -n "${DISPLAY:-}" ]] && command -v rviz2 >/dev/null 2>&1; then
        cat > /tmp/slam_only.rviz <<RVIZ
Panels:
  - Class: rviz_common/Displays
    Help Height: 0
    Name: Displays
    Property Tree Widget:
      Expanded: []
      Splitter Ratio: 0.55
    Tree Height: 580
Visualization Manager:
  Class: ""
  Displays:
    - Alpha: 0.45
      Cell Size: 0.5
      Class: rviz_default_plugins/Grid
      Color: 160; 160; 164
      Enabled: true
      Line Style:
        Line Width: 0.02
        Value: Lines
      Name: Grid
      Normal Cell Count: 0
      Offset:
        X: 0
        Y: 0
        Z: 0
      Plane: XY
      Plane Cell Count: 20
      Reference Frame: <Fixed Frame>
      Value: true
    - Alpha: 1
      Class: rviz_default_plugins/RobotModel
      Collision Enabled: false
      Description File: ""
      Description Source: Topic
      Description Topic:
        Depth: 1
        Durability Policy: Transient Local
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /robot_description
      Enabled: true
      Links:
        All Links Enabled: true
        Expand Joint Details: false
        Expand Link Details: false
        Expand Tree: false
        Link Tree Style: ""
      Mass Properties:
        Inertia: false
        Mass: false
      Name: RobotModel
      TF Prefix: ""
      Update Interval: 0
      Value: true
      Visual Enabled: true
    - Class: rviz_default_plugins/TF
      Enabled: true
      Filter (blacklist): ""
      Filter (whitelist): ""
      Frame Timeout: 15
      Frames:
        All Enabled: false
        base_footprint:
          Value: true
        base_imu:
          Value: true
        base_link:
          Value: true
        laser_link:
          Value: true
        map:
          Value: true
        odom:
          Value: true
      Marker Scale: 0.3
      Name: TF
      Show Arrows: true
      Show Axes: true
      Show Names: true
      Tree:
        {}
      Update Interval: 0
      Value: true
    - Alpha: 1
      Autocompute Intensity Bounds: true
      Autocompute Value Bounds:
        Max Value: 10
        Min Value: -10
        Value: true
      Axis: Z
      Channel Name: intensity
      Class: rviz_default_plugins/LaserScan
      Color: 0; 255; 0
      Color Transformer: FlatColor
      Decay Time: 0
      Enabled: true
      Invert Rainbow: false
      Max Color: 255; 255; 255
      Max Intensity: 0
      Min Color: 0; 0; 0
      Min Intensity: 0
      Name: LaserScan
      Position Transformer: XYZ
      Selectable: true
      Size (Pixels): 4
      Size (m): 0.04
      Style: Flat Squares
      Topic:
        Depth: 5
        Durability Policy: Volatile
        Filter size: 10
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /scan
      Use Fixed Frame: true
      Use rainbow: false
      Value: true
    - Alpha: 1
      Binary representation: false
      Binary threshold: 100
      Class: rviz_default_plugins/Map
      Color Scheme: map
      Draw Behind: true
      Enabled: true
      Name: Map
      Topic:
        Depth: 1
        Durability Policy: Transient Local
        Filter size: 10
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /map
      Update Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /map_updates
      Use Timestamp: false
      Value: true
    - Angle Tolerance: 0.05
      Class: rviz_default_plugins/Odometry
      Covariance:
        Orientation:
          Alpha: 0.5
          Color: 255; 255; 127
          Color Style: Unique
          Frame: Local
          Offset: 1
          Scale: 1
          Value: false
        Position:
          Alpha: 0.3
          Color: 204; 51; 204
          Scale: 1
          Value: false
        Value: false
      Enabled: true
      Keep: 150
      Name: Odometry (/odom)
      Position Tolerance: 0.02
      Shape:
        Alpha: 1
        Axes Length: 0.25
        Axes Radius: 0.02
        Color: 255; 170; 0
        Head Length: 0.06
        Head Radius: 0.03
        Shaft Length: 0.14
        Shaft Radius: 0.015
        Value: Arrow
      Topic:
        Depth: 5
        Durability Policy: Volatile
        Filter size: 10
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /odom
      Value: true
  Enabled: true
  Global Options:
    Background Color: 48; 48; 48
    Fixed Frame: map
    Frame Rate: 20
  Name: root
  Tools:
    - Class: rviz_default_plugins/Interact
      Hide Inactive Objects: true
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Select
    - Class: rviz_default_plugins/FocusCamera
    - Class: rviz_default_plugins/Measure
      Line color: 128; 128; 0
  Transformation:
    Current:
      Class: rviz_default_plugins/TF
  Value: true
  Views:
    Current:
      Angle: 1.5708
      Class: rviz_default_plugins/TopDownOrtho
      Enable Stereo Rendering:
        Stereo Eye Separation: 0.06
        Stereo Focal Distance: 1
        Swap Stereo Eyes: false
        Value: false
      Invert Z Axis: false
      Name: Current View
      Near Clip Distance: 0.01
      Scale: 95
      Target Frame: base_footprint
      Value: TopDownOrtho (rviz_default_plugins)
      X: 0
      Y: 0
    Saved: ~
Window Geometry:
  Displays:
    collapsed: false
  Height: 700
  Hide Left Dock: false
  Hide Right Dock: true
  Width: 1100
  X: 56
  Y: 32
RVIZ
        launch_logged rviz rviz2 -d /tmp/slam_only.rviz
    fi
    echo "SLAM is active. Keyboard teleop runs in this terminal when available; exit it or press Ctrl+C to save the map."
    if [[ -t 0 ]] && ros2 pkg prefix teleop_twist_keyboard >/dev/null 2>&1; then
        ros2 run teleop_twist_keyboard teleop_twist_keyboard || true
    else
        wait "$nav_pid"
    fi
elif [[ "$mode" == start ]]; then
    wait_for_active /bt_navigator
    if [[ ( "${ENABLE_RVIZ:-0}" == 1 || "${ENABLE_RVIZ_CAMERA:-0}" == 1 ) && -n "${DISPLAY:-}" ]] && command -v rviz2 >/dev/null 2>&1; then
        launch_logged overlay python3 /tmp/field_overlay_publisher.py
        rviz_config=/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/config/real_car.rviz
        if [[ "${ENABLE_RVIZ_CAMERA:-0}" == 1 ]]; then
            python3 - <<PY
from pathlib import Path
import yaml

source = Path("/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/config/real_car.rviz")
config = yaml.safe_load(source.read_text(encoding="utf-8"))
cameras = [
    display for display in config["Visualization Manager"]["Displays"]
    if display.get("Name") == "Camera"
    and display.get("Class") == "rviz_default_plugins/Image"
    and display.get("Topic", {}).get("Value") == "/camera/debug_preview"
]
if len(cameras) != 1:
    raise SystemExit("Expected exactly one Camera display for /camera/debug_preview")
cameras[0]["Enabled"] = True
Path("/tmp/real_car_camera.rviz").write_text(
    yaml.safe_dump(config, sort_keys=False), encoding="utf-8"
)
PY
            rviz_config=/tmp/real_car_camera.rviz
        fi
        launch_logged rviz rviz2 -d "$rviz_config"
    fi
    ros2 topic pub --once /shoot_sim/target_id std_msgs/msg/UInt8 "{data: 255}" >/dev/null 2>&1 || true
    rm -f /tmp/start_competition /tmp/start_competition.ready
    control_args=()
    if [[ -n "${SHOOT_CONTROL_ARGS:-}" ]]; then
        read -r -a control_args <<< "$SHOOT_CONTROL_ARGS"
    fi
    setsid ros2 launch shoot_control_ros2 shoot_control.launch.py \
        use_sim_time:=false auto_start:=false start_trigger_file:=/tmp/start_competition \
        mock_clue:=false fast_omni_executor:=false \
        skip_moving_center_align:=true align_clue_board:=false \
        "${control_args[@]}" > >(tee -a /ws/real_logs/control.log) 2>&1 &
    control_pid=$!
    pids+=("$control_pid")
    for ((tick = 0; tick < 300; tick++)); do
        [[ -f /tmp/start_competition.ready ]] && break
        if ! kill -0 "$control_pid" 2>/dev/null; then
            if wait "$control_pid"; then control_status=0; else control_status=$?; fi
            echo "Control node exited before start prewarm completed; inspect control.log." >&2
            ((control_status != 0)) || control_status=1
            exit "$control_status"
        fi
        sleep 0.1
    done
    if [[ ! -f /tmp/start_competition.ready ]]; then
        echo "Timed out waiting for control/AMCL prewarm; inspect control.log." >&2
        exit 1
    fi
    while true; do
        read -r -p "已预热就绪，输入 1 立刻起跑（q 退出）：" start_key || exit 1
        case "${start_key,,}" in
            1)
                touch /tmp/start_competition
                if wait "$control_pid"; then control_status=0; else control_status=$?; fi
                exit "$control_status"
                ;;
            q|quit|exit) echo "已退出起跑等待。"; exit 0 ;;
            *) echo "请输入 1 起跑或 q 退出。" ;;
        esac
    done
else
    wait_for_active /bt_navigator
    if [[ "${ENABLE_RVIZ:-0}" == 1 && -n "${DISPLAY:-}" ]] && command -v rviz2 >/dev/null 2>&1; then
        launch_logged overlay python3 /tmp/field_overlay_publisher.py
        launch_logged rviz rviz2 -d /ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/config/real_car.rviz
    fi
    echo "Navigation is active. Press Ctrl+C to stop all modules."
    wait "$nav_pid"
fi'

case "$action" in
    auto-waypoints)
        if [[ ! -f "$ROOT/real_maps/field_map.yaml" ]]; then
            echo "Missing real map: $ROOT/real_maps/field_map.yaml" >&2
            exit 1
        fi
        docker run --rm --network=none --user "$HOST_UID:$HOST_GID" \
            -v "$ROOT/real_maps:/ws/real_maps" \
            -v "$ROOT/ros2_ws/src/shoot_bringup/scripts/auto_waypoints_from_map.py:/tmp/auto_waypoints_from_map.py:ro" \
            --entrypoint python3 "$IMAGE" \
            /tmp/auto_waypoints_from_map.py \
            --map-yaml /ws/real_maps/field_map.yaml \
            --output /ws/real_maps/real_waypoints.yaml "$@"
        exit $?
        ;;
    start|slam|nav)
        selected_map=""
        if [[ "$action" == start || "$action" == nav ]]; then
            selected_map="$(select_navigation_map)"
            echo "Selected map: ${selected_map#map:=}"
        fi
        container_command=(bash -lc "$stack_script" bash "$action" "$selected_map" "$@")
        ;;
    imu-cal|imu-monitor)
        container_script='set -euo pipefail
mode="$1"
mkdir -p /ws/real_logs /ws/real_maps
if [[ "$mode" == imu-monitor && ! -f /ws/real_maps/imu_calibration.yaml ]]; then
  echo "IMU calibration file is missing: /ws/real_maps/imu_calibration.yaml" >&2
  exit 1
fi
: > /ws/real_logs/hardware.log
perform_calibration=false
if [[ "$mode" == imu-cal ]]; then perform_calibration=true; fi
setsid ros2 launch abot_driver_ros2 hardware.launch.py \
  perform_calibration:="$perform_calibration" imu_calibration_file:=/ws/real_maps/imu_calibration.yaml \
  use_shooter:=false use_ekf:=false >>/ws/real_logs/hardware.log 2>&1 &
hardware_pid=$!
setsid bash -lc "source /opt/ros/jazzy/setup.bash && exec python3 -" <<PY_IMU &
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

class ImuStream(Node):
    def __init__(self):
        super().__init__("shoot_zhou_imu_stream")
        self.last_emit = 0.0
        self.subscription = self.create_subscription(Imu, "/imu/data", self.on_imu,
                                                     qos_profile_sensor_data)

    def on_imu(self, message):
        now = time.monotonic()
        if now - self.last_emit < 0.05:
            return
        self.last_emit = now
        print("IMU_DATA {:.3f} {:.6f} {:.6f} {:.6f} {:.6f} {:.6f} {:.6f}".format(
            time.time(), message.linear_acceleration.x, message.linear_acceleration.y,
            message.linear_acceleration.z, message.angular_velocity.x,
            message.angular_velocity.y, message.angular_velocity.z), flush=True)

rclpy.init()
node = ImuStream()
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    rclpy.shutdown()
PY_IMU
imu_data_pid=$!
cleanup() {
  status=$?
  trap - EXIT INT TERM
  for pid in "$imu_data_pid" "$hardware_pid"; do
    if kill -0 -- "-$pid" 2>/dev/null; then kill -INT -- "-$pid" 2>/dev/null || true; fi
  done
  wait "$imu_data_pid" 2>/dev/null || true
  wait "$hardware_pid" 2>/dev/null || true
  exit "$status"
}
trap cleanup EXIT
trap "exit 130" INT TERM
if [[ "$mode" == imu-monitor ]]; then
  wait "$hardware_pid"
  exit $?
fi
for ((elapsed = 0; elapsed < 180; elapsed++)); do
  if grep -q "60-second Welford calibration complete" /ws/real_logs/hardware.log; then
    echo "IMU calibration saved to /ws/real_maps/imu_calibration.yaml"
    wait "$hardware_pid"
    exit $?
  fi
  if ! kill -0 "$hardware_pid" 2>/dev/null; then
    wait "$hardware_pid" || true
    echo "Hardware launch exited before calibration completed; inspect hardware.log." >&2
    exit 1
  fi
  sleep 1
done
echo "Timed out waiting for IMU calibration; inspect hardware.log." >&2
exit 1'
        container_command=(bash -lc "$container_script" bash "$action")
        ;;
    shoot)
        shoot_port="${1:-/dev/shoot}"
        shoot_baud="${2:-9600}"
        container_script='set -euo pipefail
mkdir -p /ws/real_logs
: > /ws/real_logs/control.log
: > /ws/real_logs/vision.log
pids=()
cleanup() {
  status=$?
  trap - EXIT INT TERM
  for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
  for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
  exit "$status"
}
trap cleanup EXIT
trap "exit 130" INT TERM
configure_camera() {
    [[ "${CAMERA_APPLY_V4L2:-0}" == 1 ]] || return 0
    local device="${VIDEO_DEVICE:-/dev/video0}"
    [[ -e "$device" ]] || { echo "WARNING: camera device $device is unavailable; skipping V4L2 setup."; return 0; }
    if ! v4l2-ctl -d "$device" --set-fmt-video=width=640,height=480,pixelformat=${CAMERA_PIXEL_FORMAT:-MJPG}; then
        echo "WARNING: could not set 640x480 ${CAMERA_PIXEL_FORMAT:-MJPG} on $device; continuing camera startup."
    fi
    if [[ "${CAMERA_SOFT_AE:-1}" == 1 ]]; then
        echo "CAMERA_SOFT_AE=1: skipping V4L2 exposure/gain pre-write."
        return 0
    fi
    local control_listing auto_control="" absolute_control=""
    if ! control_listing="$(v4l2-ctl -d "$device" --list-ctrls 2>&1)"; then
        echo "WARNING: could not list V4L2 controls on $device: $control_listing; skipping exposure setup."
        return 0
    fi
    if grep -Eq "^[[:space:]]*auto_exposure([[:space:]]|$)" <<< "$control_listing"; then
        auto_control=auto_exposure
    elif grep -Eq "^[[:space:]]*exposure_auto([[:space:]]|$)" <<< "$control_listing"; then
        auto_control=exposure_auto
    fi
    if grep -Eq "^[[:space:]]*exposure_time_absolute([[:space:]]|$)" <<< "$control_listing"; then
        absolute_control=exposure_time_absolute
    elif grep -Eq "^[[:space:]]*exposure_absolute([[:space:]]|$)" <<< "$control_listing"; then
        absolute_control=exposure_absolute
    fi
    local exposure_controls=()
    if [[ -n "${CAMERA_EXPOSURE_AUTO:-}" ]]; then
        if [[ -n "$auto_control" ]]; then
            exposure_controls+=("$auto_control=${CAMERA_EXPOSURE_AUTO}")
        else
            echo "WARNING: $device supports neither auto_exposure nor exposure_auto; skipping exposure mode."
        fi
    fi
    if [[ -n "${CAMERA_EXPOSURE_ABSOLUTE:-}" ]]; then
        if [[ -n "$absolute_control" ]]; then
            exposure_controls+=("$absolute_control=${CAMERA_EXPOSURE_ABSOLUTE}")
        else
            echo "WARNING: $device supports neither exposure_time_absolute nor exposure_absolute; skipping exposure value."
        fi
    fi
    if [[ -n "${CAMERA_GAIN:-}" ]]; then
        if grep -Eq "^[[:space:]]*gain([[:space:]]|$)" <<< "$control_listing"; then
            exposure_controls+=("gain=${CAMERA_GAIN}")
        else
            echo "WARNING: $device does not support gain control; skipping gain value."
        fi
    fi
    if ((${#exposure_controls[@]})); then
        if ! v4l2-ctl -d "$device" --set-ctrl="$(IFS=,; echo "${exposure_controls[*]}")"; then
            echo "WARNING: could not set exposure controls on $device; continuing camera startup."
        fi
    fi
}
if [[ "${CAMERA_BACKEND:-opencv_uvc}" == "orbbec" || -e "${VIDEO_DEVICE:-/dev/video0}" ]]; then
  if [[ "${CAMERA_BACKEND:-opencv_uvc}" != "orbbec" ]]; then configure_camera; fi
  setsid ros2 launch shoot_bringup real_car.launch.py use_hardware:=false use_navigation:=false use_lidar:=false use_camera:=true use_vision:=true use_slam:=false video_device:="${VIDEO_DEVICE:-/dev/video0}" camera_backend:="${CAMERA_BACKEND:-opencv_uvc}" orbbec_launch_file:="${ORBBEC_LAUNCH_FILE:-gemini2.launch.py}" camera_pixel_format:="${CAMERA_PIXEL_FORMAT:-MJPG}" camera_fps:="${CAMERA_FPS:-60}" target_tag_size:="${TAG_SIZE:-0.05}" target_processing_rate:="${TARGET_RATE:-120.0}" >>/ws/real_logs/vision.log 2>&1 &
  pids+=("$!")
  echo "Camera started."
else
  echo "No ${VIDEO_DEVICE:-/dev/video0} detected; starting shooter only."
fi
setsid ros2 run abot_driver_ros2 abot_shoot_driver --ros-args \
  -p use_sim_time:=false -p serial_port:="$1" -p baud_rate:="$2" \
  -p fire_pulse_ms:="${SHOOT_PULSE_MS:-180}" \
  >>/ws/real_logs/control.log 2>&1 &
driver_pid=$!
pids+=("$driver_pid")
sleep 0.6
if ! kill -0 "$driver_pid" 2>/dev/null; then
  wait "$driver_pid" || true
  echo "Shoot driver exited before becoming ready; inspect control.log." >&2
  exit 1
fi
echo "Shooter ready on $1 at $2 baud. Press Enter or 1 to fire once; q to quit."
while IFS= read -r answer; do
  case "$answer" in
    ""|1) ros2 topic pub --once /shoot std_msgs/msg/String "{data: '\''fire'\''}" >>/ws/real_logs/control.log 2>&1 ;;
    q|Q) break ;;
    *) echo "Press Enter or 1 to fire once; q to quit." ;;
  esac
done'
        container_command=(bash -lc "$container_script" bash "$shoot_port" "$shoot_baud")
        ;;
    control)
        container_script='mkdir -p /ws/real_logs; control_args=(); if [[ -n "$SHOOT_CONTROL_ARGS" ]]; then read -r -a control_args <<< "$SHOOT_CONTROL_ARGS"; fi; exec ros2 launch shoot_control_ros2 shoot_control.launch.py use_sim_time:=false auto_start:=true mock_clue:=false fast_omni_executor:=false skip_moving_center_align:=true align_clue_board:=false "${control_args[@]}" "$@" 2>&1 | tee -a /ws/real_logs/control.log'
        container_command=(bash -lc "$container_script" bash "$@")
        ;;
    lidar)
        container_command=(bash -lc 'set -euo pipefail
mkdir -p /ws/real_logs
: > /ws/real_logs/nav.log
lidar_pid=
cleanup() {
    status=$?
    trap - EXIT INT TERM
    if [[ -n "$lidar_pid" ]]; then
        kill -INT -- "-$lidar_pid" 2>/dev/null || true
        wait "$lidar_pid" 2>/dev/null || true
    fi
    exit "$status"
}
trap cleanup EXIT
trap "exit 130" INT TERM
setsid ros2 launch abot_driver_ros2 rplidar_ros2_template.launch.py "serial_port:=${LIDAR_PORT:-/dev/rplidar}" serial_baudrate:=${LIDAR_BAUDRATE:-1000000} scan_mode:=${LIDAR_SCAN_MODE-DenseBoost} scan_frequency:=${LIDAR_SCAN_FREQUENCY:-10.0} frame_id:=laser_link > >(tee -a /ws/real_logs/nav.log) 2>&1 &
lidar_pid=$!
wait "$lidar_pid"')
        ;;
    shell)
        container_command=(bash "$@")
        ;;
    *)
        usage
        exit 2
        ;;
esac

if existing_state="$(docker inspect --format '{{.State.Running}}' "$container_name" 2>/dev/null)"; then
    if [[ "$existing_state" == true ]]; then
        echo "Container $container_name is already running; refusing a second hardware stack." >&2
        exit 1
    fi
    docker rm "$container_name" >/dev/null
fi

tty_args=(-i)
if [[ -t 0 ]]; then tty_args=(-it); fi
docker_args=(
    --rm "${tty_args[@]}"
    --name "$container_name"
    --network=host
    --ipc=host
    --privileged
    -e "FASTRTPS_DEFAULT_PROFILES_FILE=/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/config/fastdds_local_shm.xml"
    -v /dev:/dev
    -v "$ROOT/real_maps:/ws/real_maps"
    -v "$ROOT/real_logs:/ws/real_logs"
    -e "VIDEO_DEVICE=${VIDEO_DEVICE:-/dev/video0}"
    -e "LIDAR_PORT=${LIDAR_PORT:-/dev/rplidar}"
    -e "LIDAR_BAUDRATE=${LIDAR_BAUDRATE:-1000000}"
    -e "LIDAR_SCAN_MODE=${LIDAR_SCAN_MODE-DenseBoost}"
    -e "LIDAR_SCAN_FREQUENCY=${LIDAR_SCAN_FREQUENCY:-10.0}"
    -e "TAG_SIZE=${TAG_SIZE:-0.05}"
    -e "TARGET_RATE=${TARGET_RATE:-120.0}"
    -e "ARUCO_DICT_MODE=${ARUCO_DICT_MODE:-alvar_5x5}"
    -e "ARUCO_POSE_MODE=${ARUCO_POSE_MODE:-fixed_distance}"
    -e "FIXED_TARGET_DISTANCE=${FIXED_TARGET_DISTANCE:-1.35}"
    -e "ARUCO_MIN_SIDE_PX=${ARUCO_MIN_SIDE_PX:-9.0}"
    -e "ARUCO_MAX_SIDE_PX=${ARUCO_MAX_SIDE_PX:-140.0}"
    -e "CAMERA_BACKEND=${CAMERA_BACKEND:-opencv_uvc}"
    -e "ORBBEC_LAUNCH_FILE=${ORBBEC_LAUNCH_FILE:-gemini2.launch.py}"
    -e "CAMERA_PIXEL_FORMAT=${CAMERA_PIXEL_FORMAT:-MJPG}"
    -e "CAMERA_FPS=${CAMERA_FPS:-60}"
    -e "CAMERA_UNDISTORT=${CAMERA_UNDISTORT:-0}"
    -e "AIM_PIXEL_X=${AIM_PIXEL_X:-}"
    -e "AIM_PIXEL_Y=${AIM_PIXEL_Y:-}"
    -e "RING_AIM_PIXEL_X=${RING_AIM_PIXEL_X:-}"
    -e "RING_AIM_PIXEL_Y=${RING_AIM_PIXEL_Y:-}"
    -e "ROTATING_AIM_PIXEL_X=${ROTATING_AIM_PIXEL_X:-}"
    -e "ROTATING_AIM_PIXEL_Y=${ROTATING_AIM_PIXEL_Y:-}"
    -e "MOVING_AIM_PIXEL_X=${MOVING_AIM_PIXEL_X:-}"
    -e "MOVING_AIM_PIXEL_Y=${MOVING_AIM_PIXEL_Y:-}"
    -e "SHOOT_CONTROL_ARGS=${SHOOT_CONTROL_ARGS:-}"
    -e "ARUCO_LK_MAX_MISS=${ARUCO_LK_MAX_MISS:-8}"
    -e "DOUBAO_API_KEY=${DOUBAO_API_KEY:-}"
    -e "ARK_API_KEY=${ARK_API_KEY:-}"
    -e "DOUBAO_MODEL=${DOUBAO_MODEL:-}"
    -e "DOUBAO_ENDPOINT_ID=${DOUBAO_ENDPOINT_ID:-}"
    -e "DOUBAO_BASE_URL=${DOUBAO_BASE_URL:-}"
    -e "DOUBAO_DISABLE_THINKING=${DOUBAO_DISABLE_THINKING:-1}"
    -e "CLUE_MODE=${CLUE_MODE:-finals}"
    -e "SHOOT_PULSE_MS=${SHOOT_PULSE_MS:-180}"
    -e "CAMERA_APPLY_V4L2=${CAMERA_APPLY_V4L2:-0}"
    -e "CAMERA_EXPOSURE_AUTO=${CAMERA_EXPOSURE_AUTO:-}"
    -e "CAMERA_EXPOSURE_ABSOLUTE=${CAMERA_EXPOSURE_ABSOLUTE:-}"
    -e "CAMERA_GAIN=${CAMERA_GAIN:-}"
    -e "CAMERA_SOFT_AE=${CAMERA_SOFT_AE:-1}"
    -e "CAMERA_ROTATE_180=${CAMERA_ROTATE_180:-1}"
    -e "ENABLE_RVIZ=${ENABLE_RVIZ:-0}"
    -e "ENABLE_RVIZ_CAMERA=${ENABLE_RVIZ_CAMERA:-0}"
    -e "CAMERA_DEBUG_PREVIEW_FPS=${CAMERA_DEBUG_PREVIEW_FPS:-10}"
    -e "ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
    -e "OPENCV_NUM_THREADS=${OPENCV_NUM_THREADS:-2}"
    -e "OMP_NUM_THREADS=${OMP_NUM_THREADS:-2}"
    -e "OPENBLAS_NUM_THREADS=${OPENBLAS_NUM_THREADS:-2}"
    -e "MKL_NUM_THREADS=${MKL_NUM_THREADS:-2}"
    -e "NUMEXPR_NUM_THREADS=${NUMEXPR_NUM_THREADS:-2}"
)
if [[ "${SHOOT_MOUNT_SRC:-1}" != 0 ]]; then
    echo "Using Nav2 params: $nav2_params_file"
    host_paths=(
        "$nav2_params_file"
        "$ROOT/ros2_ws/src/shoot_bringup/config/nav_through_poses_real.xml"
        "$ROOT/ros2_ws/src/shoot_bringup/config/real_waypoints.yaml"
        "$ROOT/ros2_ws/src/shoot_bringup/config/slam_toolbox.yaml"
        "$ROOT/ros2_ws/src/shoot_bringup/config/real_car.rviz"
        "$ROOT/ros2_ws/src/shoot_bringup/config/fastdds_local_shm.xml"
        "$ROOT/ros2_ws/src/shoot_bringup/launch/real_car.launch.py"
        "$ROOT/ros2_ws/src/abot_model/urdf/abot_model.urdf"
        "$ROOT/ros2_ws/src/shoot_bringup/scripts/scan_box_filter.py"
        "$ROOT/ros2_ws/src/shoot_bringup/scripts/field_overlay_publisher.py"
        "$ROOT/ros2_ws/src/abot_driver_ros2/config/driver.yaml"
        "$ROOT/ros2_ws/src/abot_driver_ros2/config/hardware_ekf.yaml"
        "$ROOT/ros2_ws/src/abot_driver_ros2/launch/hardware.launch.py"
        "$ROOT/ros2_ws/src/abot_driver_ros2/launch/rplidar_ros2_template.launch.py"
        "$ROOT/ros2_ws/src/shoot_control_ros2/shoot_control_ros2/competition_node.py"
        "$ROOT/ros2_ws/src/shoot_control_ros2/scripts/aim_shoot_tuner.py"
        "$ROOT/ros2_ws/src/shoot_control_ros2/shoot_control_ros2/aim_shoot_core.py"
        "$ROOT/ros2_ws/src/shoot_control_ros2/launch/shoot_control.launch.py"
        "$ROOT/ros2_ws/src/shoot_vision_ros2/launch/vision.launch.py"
        "$ROOT/ros2_ws/src/shoot_vision_ros2/scripts/opencv_uvc_camera_node.py"
        "$ROOT/ros2_ws/src/shoot_vision_ros2/scripts/target_detector_node.py"
        "$ROOT/ros2_ws/src/shoot_vision_ros2/scripts/clue_detection_node.py"
        "$ROOT/ros2_ws/src/shoot_vision_ros2/scripts/illumination.py"
        "$ROOT/ros2_ws/src/shoot_vision_ros2/config/camera_calibration.yaml"
        "$ROOT/ros2_ws/src/shoot_vision_ros2/models/finals_scene_cls.onnx"
    )
    container_paths=(
        "/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/config/nav2_params_real.yaml"
        "/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/config/nav_through_poses_real.xml"
        "/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/config/real_waypoints.yaml"
        "/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/config/slam_toolbox.yaml"
        "/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/config/real_car.rviz"
        "/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/config/fastdds_local_shm.xml"
        "/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/launch/real_car.launch.py"
        "/ws/ros2_ws/install/abot_model/share/abot_model/urdf/abot_model.urdf"
        "/ws/ros2_ws/install/shoot_bringup/lib/shoot_bringup/scan_box_filter.py"
        "/tmp/field_overlay_publisher.py"
        "/ws/ros2_ws/install/abot_driver_ros2/share/abot_driver_ros2/config/driver.yaml"
        "/ws/ros2_ws/install/abot_driver_ros2/share/abot_driver_ros2/config/hardware_ekf.yaml"
        "/ws/ros2_ws/install/abot_driver_ros2/share/abot_driver_ros2/launch/hardware.launch.py"
        "/ws/ros2_ws/install/abot_driver_ros2/share/abot_driver_ros2/launch/rplidar_ros2_template.launch.py"
        "/ws/ros2_ws/install/shoot_control_ros2/lib/python3.12/site-packages/shoot_control_ros2/competition_node.py"
        "/tmp/aim_shoot_tuner.py"
        "/ws/ros2_ws/install/shoot_control_ros2/lib/python3.12/site-packages/shoot_control_ros2/aim_shoot_core.py"
        "/ws/ros2_ws/install/shoot_control_ros2/share/shoot_control_ros2/launch/shoot_control.launch.py"
        "/ws/ros2_ws/install/shoot_vision_ros2/share/shoot_vision_ros2/launch/vision.launch.py"
        "/ws/ros2_ws/install/shoot_vision_ros2/lib/shoot_vision_ros2/opencv_uvc_camera_node.py"
        "/ws/ros2_ws/install/shoot_vision_ros2/lib/shoot_vision_ros2/target_detector_node.py"
        "/ws/ros2_ws/install/shoot_vision_ros2/lib/shoot_vision_ros2/clue_detection_node.py"
        "/ws/ros2_ws/install/shoot_vision_ros2/lib/shoot_vision_ros2/illumination.py"
        "/ws/ros2_ws/install/shoot_vision_ros2/share/shoot_vision_ros2/config/camera_calibration.yaml"
        "/ws/ros2_ws/install/shoot_vision_ros2/share/shoot_vision_ros2/models/finals_scene_cls.onnx"
    )
    for i in "${!host_paths[@]}"; do
        host_path="${host_paths[$i]}"
        container_path="${container_paths[$i]}"
        if [[ -f "$host_path" ]]; then
            docker_args+=(-v "$host_path:$container_path:ro")
        fi
    done
fi
if [[ -z "${DISPLAY+x}" && -S /tmp/.X11-unix/X0 ]]; then
    DISPLAY=":0"
fi
if [[ -n "${DISPLAY:-}" && -d /tmp/.X11-unix ]]; then
    if [[ -z "${XAUTHORITY:-}" || ! -r "${XAUTHORITY:-}" ]]; then
        gdm_xauth="/run/user/$HOST_UID/gdm/Xauthority"
        if [[ -r "$gdm_xauth" ]]; then
            export XAUTHORITY="$gdm_xauth"
        elif [[ -r "$HOME/.Xauthority" ]]; then
            export XAUTHORITY="$HOME/.Xauthority"
        fi
    fi
    DISPLAY="$DISPLAY" xhost +local:docker >/dev/null 2>&1 || true
    docker_args+=(-e "DISPLAY=$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix)
    if [[ -n "${XAUTHORITY:-}" && -r "$XAUTHORITY" ]]; then
        docker_args+=(-v "$XAUTHORITY:/tmp/.X11-Xauthority:ro" -e "XAUTHORITY=/tmp/.X11-Xauthority")
    fi
fi
pulse_socket="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
pulse_socket="$pulse_socket/pulse/native"
if [[ -S "$pulse_socket" ]]; then
    docker_args+=(-v "$pulse_socket:/tmp/pulse-native" -e "PULSE_SERVER=unix:/tmp/pulse-native")
fi
pulse_cookie="$HOME/.config/pulse/cookie"
if [[ -r "$pulse_cookie" ]]; then
    docker_args+=(-v "$pulse_cookie:/tmp/pulse-cookie:ro" -e "PULSE_COOKIE=/tmp/pulse-cookie")
fi
if [[ -d /dev/snd ]]; then
    docker_args+=(--device /dev/snd:/dev/snd)
fi

host_audio_bridge() {
    local request rel_path file rc ffmpeg_bin paplay n filter_graph tempo lead_ms gap_sec i
    local -a requested_paths=() valid_files=() command=()
    exec 3<> "$HOST_AUDIO_DIR/req.fifo"
    exec 4<> "$HOST_AUDIO_DIR/ack.fifo"
    : > "$HOST_AUDIO_DIR/ready"
    ffmpeg_bin="$(command -v ffmpeg || true)"
    paplay="$(command -v paplay || true)"
    tempo="${AUDIO_TEMPO:-1.0}"
    lead_ms="${AUDIO_LEAD_MS:-200}"
    gap_sec="${AUDIO_GAP_SEC:-0.25}"
    while IFS= read -r request <&3; do
        requested_paths=()
        valid_files=()
        IFS='|' read -r -a requested_paths <<< "$request"
        for rel_path in "${requested_paths[@]}"; do
            if [[ -z "$rel_path" || "$rel_path" == /* || "$rel_path" == *..* ]]; then
                continue
            fi
            file="$HOST_AUDIO_ROOT/$rel_path"
            if [[ -f "$file" ]]; then
                valid_files+=("$file")
            fi
        done

        if ((${#valid_files[@]} == 0)); then
            rc=2
        elif [[ -z "$ffmpeg_bin" ]]; then
            rc=127
        else
            set -o pipefail
            if ((${#valid_files[@]} >= 2)); then
                n="${#valid_files[@]}"
                filter_graph=""
                for ((i = 0; i < n - 1; i++)); do
                    if [[ -n "$filter_graph" ]]; then
                        filter_graph+=";"
                    fi
                    filter_graph+="[$i:a]apad=pad_dur=${gap_sec}[gap$i]"
                done
                filter_graph+=";"
                for ((i = 0; i < n; i++)); do
                    if ((i < n - 1)); then
                        filter_graph+="[gap$i]"
                    else
                        filter_graph+="[$i:a]"
                    fi
                done
                filter_graph+="concat=n=$n:v=0:a=1,atempo=${tempo},adelay=${lead_ms}:all=1[out]"
            fi
            if [[ -n "$paplay" ]]; then
                if ((${#valid_files[@]} == 1)); then
                    if "$ffmpeg_bin" -hide_banner -loglevel error \
                        -i "${valid_files[0]}" -af "atempo=${tempo},adelay=${lead_ms}:all=1" -f wav - \
                        | "$paplay" --client-name=shoot_car; then
                        rc=0
                    else
                        rc=$?
                    fi
                else
                    command=("$ffmpeg_bin" -hide_banner -loglevel error)
                    for file in "${valid_files[@]}"; do
                        command+=(-i "$file")
                    done
                    if "${command[@]}" -filter_complex "$filter_graph" -map '[out]' -f wav - \
                        | "$paplay" --client-name=shoot_car; then
                        rc=0
                    else
                        rc=$?
                    fi
                fi
            else
                command=("$ffmpeg_bin" -hide_banner -loglevel error)
                if ((${#valid_files[@]} == 1)); then
                    command+=(-re -i "${valid_files[0]}" -af "atempo=${tempo},adelay=${lead_ms}:all=1" -f pulse shoot_car)
                else
                    for file in "${valid_files[@]}"; do
                        command+=(-re -i "$file")
                    done
                    command+=(-filter_complex "$filter_graph" -map '[out]' -f pulse shoot_car)
                fi
                if "${command[@]}"; then
                    rc=0
                else
                    rc=$?
                fi
            fi
        fi
        printf '%s\n' "$rc" >&4
    done
}

host_audio_dir="/tmp/shoot_audio_$$"
mkdir -m 700 "$host_audio_dir"
mkfifo "$host_audio_dir/req.fifo" "$host_audio_dir/ack.fifo"
export HOST_AUDIO_DIR="$host_audio_dir"
export HOST_AUDIO_ROOT="$ROOT/ros2_ws/src/shoot_control_ros2/mp3"
export AUDIO_TEMPO="${AUDIO_TEMPO:-1.0}"
export AUDIO_LEAD_MS="${AUDIO_LEAD_MS:-200}"
export AUDIO_GAP_SEC="${AUDIO_GAP_SEC:-0.25}"
setsid bash -c "$(declare -f host_audio_bridge); host_audio_bridge" \
    </dev/null >/dev/null 2>&1 &
host_audio_pid=$!
for _ in {1..50}; do
    [[ -p "$host_audio_dir/req.fifo" && -p "$host_audio_dir/ack.fifo" && -f "$host_audio_dir/ready" ]] && break
    sleep 0.02
done
if [[ ! -f "$host_audio_dir/ready" ]]; then
    echo "Host audio bridge failed to start." >&2
    exit 1
fi
docker_args+=(-v "$host_audio_dir:/tmp/shoot_audio" -e "HOST_AUDIO_DIR=/tmp/shoot_audio")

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

container_run_attempted=true
docker run "${docker_args[@]}" "$IMAGE" "${container_command[@]}" <&0 &
docker_pid=$!
run_status=0
wait "$docker_pid" || run_status=$?
docker_pid=""
exit "$run_status"

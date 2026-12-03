#!/usr/bin/env bash
set -euo pipefail

IMAGE="${SHOOT_ZHOU_IMAGE:-shoot_zhou_real:jazzy}"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEFAULT_MAP="/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/maps/shoot.yaml"
mkdir -p "$ROOT/real_maps" "$ROOT/real_logs"

usage() {
    echo "Usage: $0 {start|slam|nav|lidar|control|imu-cal|shoot|shell} [arguments...]" >&2
    echo "  shoot [serial_port] [baud_rate] (defaults: /dev/shoot 9600)" >&2
}

if [[ $# -lt 1 ]]; then
    usage
    exit 2
fi

action="$1"
shift

select_navigation_map() {
    if [[ -f "$ROOT/real_maps/field_map.yaml" ]]; then
        echo "Loading real field map: $ROOT/real_maps/field_map.yaml" >&2
        printf 'map:=/ws/real_maps/field_map.yaml'
    else
        echo "No real map at $ROOT/real_maps/field_map.yaml; falling back to the bundled default map." >&2
        printf 'map:=%s' "$DEFAULT_MAP"
    fi
}

stack_script='set -euo pipefail
mode="$1"
map_arg="$2"
shift 2
mkdir -p /ws/real_logs /ws/real_maps
for name in hardware nav vision control bridge; do : > "/ws/real_logs/${name}.log"; done
pids=()
nav_pid=
save_map_on_exit=false
cleanup() {
    status=$?
    trap - EXIT INT TERM
    if [[ "$save_map_on_exit" == true ]]; then
        echo "Saving map to /ws/real_maps/field_map.yaml and field_map.pgm (overwriting existing files)."
        if ! ros2 run nav2_map_server map_saver_cli -f /ws/real_maps/field_map >>/ws/real_logs/nav.log 2>&1; then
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
    for ((elapsed = 0; elapsed < 180; elapsed += 2)); do
        state="$(ros2 lifecycle get "$node" 2>/dev/null || true)"
        if [[ "$state" == active* ]]; then echo "$node is active"; return 0; fi
        if [[ -n "$nav_pid" ]] && ! kill -0 "$nav_pid" 2>/dev/null; then
            wait "$nav_pid" || true
            echo "Navigation launch exited before $node became active; inspect nav.log." >&2
            return 1
        fi
        sleep 2
    done
    echo "Timed out waiting for $node; inspect /ws/real_logs/nav.log." >&2
    return 1
}
launch_logged hardware ros2 launch abot_driver_ros2 hardware.launch.py \
    perform_calibration:=false imu_calibration_file:=/ws/real_maps/imu_calibration.yaml \
    use_shooter:=true use_ekf:=true
nav_args=(ros2 launch shoot_bringup real_car.launch.py \
    use_hardware:=false use_navigation:=true use_vision:=false \
    use_lidar:=true use_camera:=false use_slam:=false)
if [[ "$mode" == slam ]]; then nav_args[-1]='use_slam:=true'; fi
if [[ -n "$map_arg" ]]; then nav_args+=("$map_arg"); fi
nav_args+=("$@")
launch_logged nav "${nav_args[@]}"
nav_pid="${pids[-1]}"
launch_logged vision ros2 launch shoot_bringup real_car.launch.py \
    use_hardware:=false use_navigation:=false use_lidar:=false \
    use_camera:=true use_vision:=true use_slam:=false
launch_logged bridge ros2 run shoot_bringup web_telemetry_bridge.py
if [[ "$mode" == slam ]]; then
    wait_for_active /slam_toolbox
    save_map_on_exit=true
    echo "SLAM is active. Press Ctrl+C to save the map and stop all processes."
    wait "$nav_pid"
elif [[ "$mode" == start ]]; then
    wait_for_active /bt_navigator
    echo "All modules are running. Enter 1 in the foreground to start the match."
    setsid bash -c "ros2 launch shoot_control_ros2 shoot_control.launch.py use_sim_time:=false auto_start:=false mock_clue:=false fast_omni_executor:=true 2>&1 | tee -a /ws/real_logs/control.log" &
    control_pid=$!
    pids+=("$control_pid")
    wait "$control_pid"
else
    wait_for_active /bt_navigator
    echo "Navigation is active. Press Ctrl+C to stop all modules."
    wait "$nav_pid"
fi'

case "$action" in
    start|slam|nav)
        selected_map=""
        if [[ "$action" == start || "$action" == nav ]]; then
            selected_map="$(select_navigation_map)"
            echo "Selected map: ${selected_map#map:=}"
        fi
        container_command=(bash -lc "$stack_script" bash "$action" "$selected_map" "$@")
        ;;
    imu-cal)
        container_script='set -euo pipefail
mkdir -p /ws/real_logs /ws/real_maps
: > /ws/real_logs/hardware.log
setsid ros2 launch abot_driver_ros2 hardware.launch.py \
  perform_calibration:=true imu_calibration_file:=/ws/real_maps/imu_calibration.yaml \
  use_shooter:=false use_ekf:=false >>/ws/real_logs/hardware.log 2>&1 &
calibration_pid=$!
cleanup() {
  status=$?
  trap - EXIT INT TERM
  if kill -0 -- "-$calibration_pid" 2>/dev/null; then kill -INT -- "-$calibration_pid" 2>/dev/null || true; fi
  wait "$calibration_pid" 2>/dev/null || true
  exit "$status"
}
trap cleanup EXIT
trap "exit 130" INT TERM
for ((elapsed = 0; elapsed < 180; elapsed++)); do
  if grep -q "60-second Welford calibration complete" /ws/real_logs/hardware.log; then
    echo "IMU calibration saved to /ws/real_maps/imu_calibration.yaml"
    exit 0
  fi
  if ! kill -0 "$calibration_pid" 2>/dev/null; then
    wait "$calibration_pid" || true
    echo "Hardware launch exited before calibration completed; inspect hardware.log." >&2
    exit 1
  fi
  sleep 1
done
echo "Timed out waiting for IMU calibration; inspect hardware.log." >&2
exit 1'
        container_command=(bash -lc "$container_script")
        ;;
    shoot)
        shoot_port="${1:-/dev/shoot}"
        shoot_baud="${2:-9600}"
        container_script='set -euo pipefail
mkdir -p /ws/real_logs
: > /ws/real_logs/control.log
: > /ws/real_logs/vision.log
: > /ws/real_logs/bridge.log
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
if [[ -e /dev/video0 ]]; then
  setsid ros2 launch shoot_bringup real_car.launch.py use_hardware:=false use_navigation:=false use_lidar:=false use_camera:=true use_vision:=true use_slam:=false >>/ws/real_logs/vision.log 2>&1 &
  pids+=("$!")
  setsid ros2 run shoot_bringup web_telemetry_bridge.py >>/ws/real_logs/bridge.log 2>&1 &
  pids+=("$!")
  echo "Camera and telemetry bridge started."
else
  echo "No /dev/video0 detected; starting shooter only."
fi
setsid ros2 run abot_driver_ros2 abot_shoot_driver --ros-args \
  -p use_sim_time:=false -p serial_port:="$1" -p baud_rate:="$2" \
  >>/ws/real_logs/control.log 2>&1 &
driver_pid=$!
pids+=("$driver_pid")
sleep 1.5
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
        container_script='mkdir -p /ws/real_logs; exec ros2 launch shoot_control_ros2 shoot_control.launch.py use_sim_time:=false auto_start:=true mock_clue:=false fast_omni_executor:=true 2>&1 | tee -a /ws/real_logs/control.log'
        container_command=(bash -lc "$container_script" bash "$@")
        ;;
    lidar)
        container_command=(bash -lc 'mkdir -p /ws/real_logs; if ros2 pkg list | grep -Fxq rplidar_ros; then ros2 launch shoot_bringup rplidar_ros2_template.launch.py serial_port:=/dev/rplidar serial_baudrate:=115200; else ros2 launch sllidar_ros2 sllidar_a1_launch.py serial_port:=/dev/rplidar serial_baudrate:=115200; fi 2>&1 | tee -a /ws/real_logs/nav.log')
        ;;
    shell)
        container_command=(bash "$@")
        ;;
    *)
        usage
        exit 2
        ;;
esac

exec docker run --rm -it \
    --network=host \
    --ipc=host \
    --privileged \
    -v /dev:/dev \
    -v "$ROOT/real_maps:/ws/real_maps" \
    -v "$ROOT/real_logs:/ws/real_logs" \
    "$IMAGE" "${container_command[@]}"

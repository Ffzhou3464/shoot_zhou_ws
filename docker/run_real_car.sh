#!/usr/bin/env bash
set -euo pipefail

IMAGE="${SHOOT_ZHOU_IMAGE:-shoot_zhou_real:jazzy}"
ROOT="$(pwd)"
DEFAULT_MAP="/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/maps/shoot.yaml"

usage() {
    echo "Usage: $0 {start|slam|nav|lidar|control|shoot|shell} [arguments...]" >&2
    echo "  shoot [serial_port] [baud_rate] (defaults: /dev/shoot 9600)" >&2
}

if [[ $# -lt 1 ]]; then
    usage
    exit 2
fi

action="$1"
shift
mkdir -p "$ROOT/real_maps"

select_navigation_map() {
    if [[ -f "$ROOT/real_maps/field_map.yaml" ]]; then
        echo "Loading real field map: $ROOT/real_maps/field_map.yaml" >&2
        printf 'map:=/ws/real_maps/field_map.yaml'
    else
        echo "No real map at $ROOT/real_maps/field_map.yaml; falling back to the bundled default map." >&2
        printf 'map:=%s' "$DEFAULT_MAP"
    fi
}

case "$action" in
    start)
        selected_map="$(select_navigation_map)"
        echo "${selected_map#map:=}"
        container_script='set -euo pipefail
map_arg="$1"; shift
bringup_pid=
cleanup() {
    status=$?
    trap - EXIT INT TERM
    if [[ -n "$bringup_pid" ]] && kill -0 -- "-$bringup_pid" 2>/dev/null; then
        kill -INT -- "-$bringup_pid" 2>/dev/null || true
        wait "$bringup_pid" || true
    fi
    exit "$status"
}
trap cleanup EXIT
trap "exit 130" INT TERM
wait_for_active() {
    node="$1"
    for ((elapsed = 0; elapsed < 180; elapsed += 2)); do
        state="$(ros2 lifecycle get "$node" 2>/dev/null || true)"
        if [[ "$state" == active* ]]; then
            echo "$node is active"
            return 0
        fi
        if ! kill -0 "$bringup_pid" 2>/dev/null; then
            wait "$bringup_pid" || true
            echo "Bringup exited before $node became active" >&2
            return 1
        fi
        sleep 2
    done
    echo "Timed out waiting for $node to become active" >&2
    return 1
}
setsid ros2 launch shoot_bringup real_car.launch.py "$map_arg" "$@" &
bringup_pid=$!
wait_for_active /bt_navigator
ros2 launch shoot_control_ros2 shoot_control.launch.py use_sim_time:=false auto_start:=false mock_clue:=false fast_omni_executor:=true'
        container_command=(bash -lc "$container_script" bash "$selected_map" "$@")
        ;;
    slam)
        container_script='set -euo pipefail
bringup_pid=
slam_ready=false
cleanup() {
    status=$?
    trap - EXIT INT TERM
    if [[ "$slam_ready" == true ]]; then
        echo "Saving map to /ws/real_maps/field_map.yaml and /ws/real_maps/field_map.pgm (overwriting any existing map)."
        if ! ros2 run nav2_map_server map_saver_cli -f /ws/real_maps/field_map; then
            echo "Map save failed; see the slam_toolbox and map_saver logs above." >&2
            status=1
        fi
    fi
    if [[ -n "$bringup_pid" ]] && kill -0 -- "-$bringup_pid" 2>/dev/null; then
        kill -INT -- "-$bringup_pid" 2>/dev/null || true
        wait "$bringup_pid" || true
    fi
    exit "$status"
}
trap cleanup EXIT
trap "exit 130" INT TERM
wait_for_active() {
    node="$1"
    for ((elapsed = 0; elapsed < 180; elapsed += 2)); do
        state="$(ros2 lifecycle get "$node" 2>/dev/null || true)"
        if [[ "$state" == active* ]]; then
            echo "$node is active"
            return 0
        fi
        if ! kill -0 "$bringup_pid" 2>/dev/null; then
            wait "$bringup_pid" || true
            echo "Bringup exited before $node became active" >&2
            return 1
        fi
        sleep 2
    done
    echo "Timed out waiting for $node to become active" >&2
    return 1
}
setsid ros2 launch shoot_bringup real_car.launch.py use_slam:=true "$@" &
bringup_pid=$!
wait_for_active /slam_toolbox
wait_for_active /map_saver
slam_ready=true
echo "SLAM running; Ctrl+C saves the map to /ws/real_maps/field_map.yaml and .pgm"
wait "$bringup_pid"'
        container_command=(bash -lc "$container_script" bash "$@")
        ;;
    nav)
        selected_map="$(select_navigation_map)"
        echo "${selected_map#map:=}"
        container_command=(ros2 launch shoot_bringup real_car.launch.py "$selected_map" "$@")
        ;;
    lidar)
        container_command=(bash -c '
            if ros2 pkg list | grep -Fxq rplidar_ros; then
                exec ros2 launch shoot_bringup rplidar_ros2_template.launch.py serial_port:=/dev/rplidar serial_baudrate:=115200 "$@"
            else
                exec ros2 launch sllidar_ros2 sllidar_a1_launch.py serial_port:=/dev/rplidar serial_baudrate:=115200 "$@"
            fi
        ' bash "$@")
        ;;
    control)
        container_command=(ros2 launch shoot_control_ros2 shoot_control.launch.py use_sim_time:=false auto_start:=true mock_clue:=false fast_omni_executor:=true "$@")
        ;;
    shoot)
        shoot_port="${1:-/dev/shoot}"
        shoot_baud="${2:-9600}"
        container_script='set -euo pipefail
shoot_port="$1"
shoot_baud="$2"
driver_pid=
cleanup() {
    status=$?
    trap - EXIT INT TERM
    if [[ -n "$driver_pid" ]] && kill -0 -- "-$driver_pid" 2>/dev/null; then
        kill -INT -- "-$driver_pid" 2>/dev/null || true
        wait "$driver_pid" || true
    fi
    exit "$status"
}
trap cleanup EXIT
trap "exit 130" INT TERM
setsid ros2 run abot_driver_ros2 abot_shoot_driver --ros-args -p use_sim_time:=false -p serial_port:="$shoot_port" -p baud_rate:="$shoot_baud" &
driver_pid=$!
sleep 1.5
if ! kill -0 "$driver_pid" 2>/dev/null; then
    wait "$driver_pid"
    echo "Shoot driver exited before becoming ready." >&2
    exit 1
fi
echo "Shoot driver ready on $shoot_port at $shoot_baud baud. Press Enter or 1 to fire; q to quit."
while IFS= read -r answer; do
    case "$answer" in
        ""|1) ros2 topic pub --once /shoot std_msgs/msg/String "{data: '\''fire'\''}" ;;
        q|Q) break ;;
        *) echo "Press Enter or 1 to fire; q to quit." ;;
    esac
done'
        container_command=(bash -lc "$container_script" bash "$shoot_port" "$shoot_baud")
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
    "$IMAGE" "${container_command[@]}"

#!/usr/bin/env bash
set -euo pipefail

IMAGE="${SHOOT_ZHOU_IMAGE:-shoot_zhou_real:jazzy}"
ROOT="$(pwd)"

usage() {
    echo "Usage: $0 {start|slam|nav|lidar|control|shell} [launch arguments...]" >&2
}

if [[ $# -lt 1 ]]; then
    usage
    exit 2
fi

action="$1"
shift
mkdir -p "$ROOT/real_maps"

case "$action" in
    start)
        container_script='set -euo pipefail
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
setsid ros2 launch shoot_bringup real_car.launch.py map:=/ws/real_maps/map.yaml "$@" &
bringup_pid=$!
wait_for_active /bt_navigator
ros2 launch shoot_control_ros2 shoot_control.launch.py use_sim_time:=false auto_start:=false mock_clue:=false fast_omni_executor:=true'
        container_command=(bash -lc "$container_script" bash "$@")
        ;;
    slam)
        container_script='set -euo pipefail
bringup_pid=
slam_ready=false
cleanup() {
    status=$?
    trap - EXIT INT TERM
    if [[ "$slam_ready" == true ]]; then
        echo "Saving map to /ws/real_maps/map.yaml and map.pgm..."
        if ! ros2 run nav2_map_server map_saver_cli -f /ws/real_maps/map; then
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
setsid ros2 launch shoot_bringup real_car.launch.py use_slam:=true map:=/ws/real_maps/map.yaml "$@" &
bringup_pid=$!
wait_for_active /slam_toolbox
wait_for_active /map_saver
slam_ready=true
echo "SLAM running; Ctrl+C saves the map under /ws/real_maps/"
wait "$bringup_pid"'
        container_command=(bash -lc "$container_script" bash "$@")
        ;;
    nav)
        container_command=(ros2 launch shoot_bringup real_car.launch.py "map:=/ws/real_maps/map.yaml" "$@")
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

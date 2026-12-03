#!/usr/bin/env bash
set -euo pipefail

IMAGE="${SHOOT_ZHOU_IMAGE:-shoot_zhou_real:jazzy}"
ROOT="$(pwd)"

usage() {
    echo "Usage: $0 {nav|lidar|control|shell} [launch arguments...]" >&2
}

if [[ $# -lt 1 ]]; then
    usage
    exit 2
fi

action="$1"
shift
mkdir -p "$ROOT/real_maps"

case "$action" in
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

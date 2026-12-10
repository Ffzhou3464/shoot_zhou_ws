#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "$ROOT/real_maps/car_env.sh" ]]; then
    source "$ROOT/real_maps/car_env.sh"
fi

IMAGE="${SHOOT_ZHOU_IMAGE:-shoot_zhou_real:jazzy}"
CONTAINER_NAME="shoot_zhou_real_active"
UI_PORT="${WAYPOINT_TUNER_PORT:-18766}"
BASE_PORT="${BASE_PORT:-/dev/abot}"
SHOOT_PORT="${SHOOT_PORT:-/dev/shoot}"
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
HOST_UID="$(id -u)"
container_started=false
container_log_pid=""

export DISPLAY="${DISPLAY:-:0}"

nav2_params_file="$ROOT/ros2_ws/src/shoot_bringup/config/nav2_params_real.yaml"
for candidate in "${NAV2_PARAMS_YAML:-}" "$HOME/Desktop/nav2_params_real.yaml" "$HOME/桌面/nav2_params_real.yaml" "$ROOT/ros2_ws/src/shoot_bringup/config/nav2_params_real.yaml"; do
    if [[ -n "$candidate" && -f "$candidate" ]]; then
        nav2_params_file="$candidate"
        break
    fi
done
echo "Using Nav2 params: $nav2_params_file"

for required in \
    "$ROOT/real_maps/field_map.yaml" \
    "$ROOT/real_maps/real_waypoints.yaml" \
    "$ROOT/real_maps/car_env.sh" \
    "$ROOT/ros2_ws/src/abot_driver_ros2/launch/hardware.launch.py" \
    "$ROOT/ros2_ws/src/abot_driver_ros2/launch/rplidar_ros2_template.launch.py" \
    "$ROOT/ros2_ws/src/abot_driver_ros2/config/driver.yaml" \
    "$ROOT/ros2_ws/src/abot_driver_ros2/config/hardware_ekf.yaml" \
    "$ROOT/ros2_ws/src/shoot_bringup/launch/real_car.launch.py" \
    "$nav2_params_file" \
    "$ROOT/ros2_ws/src/shoot_bringup/config/fastdds_local_shm.xml" \
    "$ROOT/ros2_ws/src/shoot_bringup/scripts/scan_box_filter.py" \
    "$ROOT/ros2_ws/src/abot_model/urdf/abot_model.urdf" \
    "$ROOT/ros2_ws/src/shoot_control_ros2/scripts/waypoint_tuner.py"; do
    if [[ ! -f "$required" ]]; then
        echo "Required waypoint tuner file is missing: $required" >&2
        exit 1
    fi
done

cleanup() {
    status=$?
    trap - EXIT INT TERM
    if [[ -n "$container_log_pid" ]]; then
        kill -TERM "$container_log_pid" 2>/dev/null || true
        wait "$container_log_pid" 2>/dev/null || true
    fi
    if [[ "$container_started" == true ]] && docker inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
        docker stop -t 5 "$CONTAINER_NAME" >/dev/null 2>&1 || true
    fi
    exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if docker inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
    docker stop -t 5 "$CONTAINER_NAME" >/dev/null
    docker rm "$CONTAINER_NAME" >/dev/null 2>&1 || true
fi

container_script="$(cat <<'CONTAINER'
set -euo pipefail
# ROS 2 setup scripts are not nounset-safe: /opt/ros/jazzy/setup.bash line 8
# dereferences AMENT_TRACE_SETUP_FILES unguarded and aborts under set -u.
set +u
source /opt/ros/jazzy/setup.bash
source /ws/ros2_ws/install/setup.bash
set -u
mkdir -p /ws/real_logs
hardware_pid=""
nav_pid=""
tuner_pid=""
shutdown() {
    status=$?
    trap - EXIT INT TERM
    for pid in "$tuner_pid" "$nav_pid" "$hardware_pid"; do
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
    perform_calibration:=false imu_calibration_file:=/ws/real_maps/imu_calibration.yaml \
    use_shooter:=false use_ekf:=true \
    > /ws/real_logs/waypoint_hardware.log 2>&1 &
hardware_pid=$!

setsid ros2 launch shoot_bringup real_car.launch.py \
    use_hardware:=false use_navigation:=true use_vision:=false \
    use_camera:=false use_lidar:=true use_slam:=false \
    map:=/ws/real_maps/field_map.yaml \
    serial_port:="${LIDAR_PORT:-/dev/rplidar}" \
    "serial_baudrate:=${LIDAR_BAUDRATE:-1000000}" \
    "scan_mode:=${LIDAR_SCAN_MODE-DenseBoost}" \
    "scan_frequency:=${LIDAR_SCAN_FREQUENCY:-10.0}" \
    > /ws/real_logs/waypoint_navigation.log 2>&1 &
nav_pid=$!

amcl_ready=false
for _ in $(seq 1 180); do
    if ros2 lifecycle get /amcl 2>/dev/null | grep -q 'active'; then
        amcl_ready=true
        break
    fi
    if ! kill -0 "$nav_pid" 2>/dev/null; then
        echo "Navigation launch exited before /amcl became active" >&2
        exit 1
    fi
    sleep 1
done
if [[ "$amcl_ready" != true ]]; then
    echo "Timed out waiting for /amcl to become active" >&2
    exit 1
fi

python3 /tmp/waypoint_tuner.py \
    --mode node --port "$WAYPOINT_TUNER_PORT" \
    --map-yaml /ws/real_maps/field_map.yaml \
    --waypoints-yaml /ws/real_maps/real_waypoints.yaml &
tuner_pid=$!
wait "$tuner_pid"
CONTAINER
)"

docker_args=(
    --rm -d
    --name "$CONTAINER_NAME"
    --network host
    --ipc host
    --privileged
    -v /dev:/dev
    -v "$ROOT/real_maps:/ws/real_maps:rw"
    -v "$ROOT/real_logs:/ws/real_logs:rw"
    -v "$ROOT/ros2_ws/src/abot_driver_ros2/launch/hardware.launch.py:/ws/ros2_ws/install/abot_driver_ros2/share/abot_driver_ros2/launch/hardware.launch.py:ro"
    -v "$ROOT/ros2_ws/src/abot_driver_ros2/launch/rplidar_ros2_template.launch.py:/ws/ros2_ws/install/abot_driver_ros2/share/abot_driver_ros2/launch/rplidar_ros2_template.launch.py:ro"
    -v "$ROOT/ros2_ws/src/abot_driver_ros2/config/driver.yaml:/ws/ros2_ws/install/abot_driver_ros2/share/abot_driver_ros2/config/driver.yaml:ro"
    -v "$ROOT/ros2_ws/src/abot_driver_ros2/config/hardware_ekf.yaml:/ws/ros2_ws/install/abot_driver_ros2/share/abot_driver_ros2/config/hardware_ekf.yaml:ro"
    -v "$ROOT/ros2_ws/src/shoot_bringup/launch/real_car.launch.py:/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/launch/real_car.launch.py:ro"
    -v "$nav2_params_file:/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/config/nav2_params_real.yaml:ro"
    -v "$ROOT/ros2_ws/src/shoot_bringup/config/fastdds_local_shm.xml:/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/config/fastdds_local_shm.xml:ro"
    -v "$ROOT/ros2_ws/src/shoot_bringup/scripts/scan_box_filter.py:/ws/ros2_ws/install/shoot_bringup/lib/shoot_bringup/scan_box_filter.py:ro"
    -v "$ROOT/ros2_ws/src/abot_model/urdf/abot_model.urdf:/ws/ros2_ws/install/abot_model/share/abot_model/urdf/abot_model.urdf:ro"
    -v "$ROOT/ros2_ws/src/shoot_control_ros2/scripts/waypoint_tuner.py:/tmp/waypoint_tuner.py:ro"
    -e "BASE_PORT=$BASE_PORT"
    -e "SHOOT_PORT=$SHOOT_PORT"
    -e "LIDAR_PORT=$LIDAR_PORT"
    -e "LIDAR_BAUDRATE=${LIDAR_BAUDRATE:-1000000}"
    -e "LIDAR_SCAN_MODE=${LIDAR_SCAN_MODE-DenseBoost}"
    -e "LIDAR_SCAN_FREQUENCY=${LIDAR_SCAN_FREQUENCY:-10.0}"
    -e "WAYPOINT_TUNER_PORT=$UI_PORT"
)

mkdir -p "$ROOT/real_logs"
docker run "${docker_args[@]}" "$IMAGE" /bin/bash -lc "$container_script"
container_started=true
docker logs -f "$CONTAINER_NAME" >> "$ROOT/real_logs/waypoint_tune.log" 2>&1 &
container_log_pid=$!

python3 - "$UI_PORT" "$CONTAINER_NAME" <<'PY'
import subprocess
import sys
import time
from urllib.request import urlopen

url = "http://127.0.0.1:{}/state".format(sys.argv[1])
container = sys.argv[2]
deadline = time.monotonic() + 180.0
while time.monotonic() < deadline:
    try:
        with urlopen(url, timeout=0.5):
            break
    except Exception:
        # Fail fast when the container already exited instead of idling for
        # the full deadline with no chance of recovery.
        # text= requires Python 3.7 but the host may still run 3.6:
        # decode explicitly so the liveness probe itself cannot crash.
        running = subprocess.run(
            ["docker", "inspect", "-f", "{{.State.Running}}", container],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
        ).stdout.decode("utf-8", "replace").strip()
        if running != "true":
            raise SystemExit(
                "Waypoint tuner container {} exited before the local service "
                "became reachable; check real_logs/waypoint_tune.log".format(container)
            )
        time.sleep(0.25)
else:
    raise SystemExit("Timed out waiting for the local waypoint tuner service")
PY

python3 "$ROOT/ros2_ws/src/shoot_control_ros2/scripts/waypoint_tuner.py" \
    --mode host-ui --port "$UI_PORT" \
    --map-yaml "$ROOT/real_maps/field_map.yaml"

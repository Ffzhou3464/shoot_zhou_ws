#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
mode="${1:-headless}"
case "$mode" in
    headless) headless=true ;;
    gui) headless=false ;;
    *)
        echo "Usage: $0 [gui]" >&2
        exit 2
        ;;
esac
if [[ $# -gt 1 ]]; then
    echo "Usage: $0 [gui]" >&2
    exit 2
fi

source /opt/ros/jazzy/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"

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

setsid ros2 launch shoot_bringup nav.launch.py \
    "headless:=$headless" rviz:=false render_engine:=ogre \
    scan_source:=map realistic_sim:=false &
bringup_pid=$!

for ((elapsed = 0; elapsed < 180; elapsed += 2)); do
    state="$(ros2 lifecycle get /bt_navigator 2>/dev/null || true)"
    if [[ "$state" == active* ]]; then
        echo "/bt_navigator is active"
        break
    fi
    if ! kill -0 "$bringup_pid" 2>/dev/null; then
        wait "$bringup_pid" || true
        echo "Simulation bringup exited before Nav2 became active" >&2
        exit 1
    fi
    sleep 2
done
if [[ "$state" != active* ]]; then
    echo "Timed out waiting for /bt_navigator to become active" >&2
    exit 1
fi

ros2 launch shoot_control_ros2 shoot_control.launch.py \
    use_sim_time:=true auto_start:=false mock_clue:=false fast_omni_executor:=true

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

set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"
set -u

bringup_pid=
control_pid=
stop_child() {
    local pid="$1"
    [[ -n "$pid" ]] || return 0
    kill -0 -- "-$pid" 2>/dev/null || return 0
    kill -INT "$pid" 2>/dev/null || true
    for _ in {1..100}; do
        kill -0 -- "-$pid" 2>/dev/null || break
        sleep 0.2
    done
    if kill -0 -- "-$pid" 2>/dev/null; then
        kill -TERM -- "-$pid" 2>/dev/null || true
        for _ in {1..25}; do
            kill -0 -- "-$pid" 2>/dev/null || break
            sleep 0.2
        done
    fi
    if kill -0 -- "-$pid" 2>/dev/null; then
        kill -KILL -- "-$pid" 2>/dev/null || true
    fi
    wait "$pid" 2>/dev/null || true
}
cleanup() {
    status=$?
    trap - EXIT INT TERM
    stop_child "$control_pid"
    stop_child "$bringup_pid"
    exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

setsid python3 -c 'import os,signal,sys; signal.signal(signal.SIGINT, signal.SIG_DFL); signal.signal(signal.SIGTERM, signal.SIG_DFL); os.execvp("ros2", ["ros2", "launch"] + sys.argv[1:])' \
    shoot_bringup nav.launch.py \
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

setsid python3 -c 'import os,signal,sys; signal.signal(signal.SIGINT, signal.SIG_DFL); signal.signal(signal.SIGTERM, signal.SIG_DFL); os.execvp("ros2", ["ros2", "launch"] + sys.argv[1:])' \
    shoot_control_ros2 shoot_control.launch.py \
    use_sim_time:=true auto_start:=false mock_clue:=false fast_omni_executor:=true \
    rotating_y_high:=-0.24 <&0 &
control_pid=$!
wait "$control_pid"
control_pid=

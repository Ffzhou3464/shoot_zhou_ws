#!/usr/bin/env bash
set -e

source /opt/ros/jazzy/setup.bash
source /ws/ros2_ws/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE="/ws/ros2_ws/install/shoot_bringup/share/shoot_bringup/config/fastdds_local_shm.xml"

exec "$@"

#!/usr/bin/env bash
# Bring up the LiDAR and its RViz view.
#
#     scripts/sensors.sh                   # LiDAR + RViz
#     scripts/sensors.sh rviz:=false       # any sensors.launch.py argument
#     scripts/sensors.sh camera:=true      # also capture and display camera images
#
# This is `ros2 launch mitt_bringup sensors.launch.py` with the workspace
# environment sourced first, so it works from a fresh terminal. The checks
# (drivers built, devices present, groups) are the launch file's, and it
# prints what is missing instead of starting half.
#
# Once: sudo scripts/setup_sensor_laptop.sh, then colcon build in ros2_ws.
set -euo pipefail

ws="$(cd "$(dirname "$0")/../ros2_ws" && pwd)"
if [[ ! -f "$ws/install/setup.bash" ]]; then
    echo "ros2_ws is not built: cd $ws && colcon build --symlink-install" >&2
    exit 1
fi

# setup_env.sh sets RMW, loopback and the domain, and sources the install.
# It has `set -u` traps of its own, so source it outside strict mode.
set +u
# shellcheck disable=SC1091
source "$ws/setup_env.sh"
set -u

exec ros2 launch mitt_bringup sensors.launch.py "$@"

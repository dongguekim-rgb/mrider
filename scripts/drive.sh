#!/usr/bin/env bash
# Real-vehicle driving on a saved map, everything in one command.
#
#     scripts/drive.sh                       # vehicle 1, newest config/maps/*.yaml
#     scripts/drive.sh map:=/abs/path.yaml   # any drive.launch.py argument
#     MITT_VEHICLE=2 scripts/drive.sh        # another vehicle
#
# Starts the micro-ROS agent, the camera steering node, the steering gains,
# ros2_control + LiDAR, AMCL + EKF, Nav2 and RViz
# (ros2_ws/src/mitt_bringup/launch/drive.launch.py). Then, by hand:
#
#   1. Someone at the E-stop.
#   2. RViz: 2D Pose Estimate where the vehicle stands on the map. This ARMS
#      the DBW (scripts/arm_on_pose.py). With auto_arm:=false, arm by hand:
#        ros2 service call /mitt_dbw/arm std_srvs/srv/Trigger
#   3. RViz: 2D Goal Pose.
#
# Stop the old agent/camera node first: two agents on one Teensy fight.
set -euo pipefail

repo="$(cd "$(dirname "$0")/.." && pwd)"
ws="$repo/ros2_ws"
if [[ ! -f "$ws/install/setup.bash" ]]; then
    echo "ros2_ws is not built: cd $ws && colcon build --symlink-install" >&2
    exit 1
fi
export MITT_VEHICLE="${MITT_VEHICLE:-1}"

set +u
# shellcheck disable=SC1091
source "$ws/setup_env.sh"
# The agent is built in its own workspace.
if [[ -f "$HOME/uros_ws/install/local_setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "$HOME/uros_ws/install/local_setup.bash"
fi
set -u

if pgrep -f "micro_ros_agent serial" >/dev/null || pgrep -f "scripts/steer_cam.py" >/dev/null; then
    echo "A micro-ROS agent or steer_cam.py is already running; stop it first:" >&2
    pgrep -af "micro_ros_agent serial|scripts/steer_cam.py" >&2
    exit 1
fi

exec ros2 launch mitt_bringup drive.launch.py vehicle:="$MITT_VEHICLE" "$@"

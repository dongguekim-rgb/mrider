#!/usr/bin/env bash
# Steering zero at the 1:2 point between the two end stops, wheel turned by hand
# (run after every DBW boot).
#
#     scripts/steer_calib.sh                  # vehicle 1
#     MITT_VEHICLE=2 scripts/steer_calib.sh   # another vehicle
#
# Needs the micro-ROS agent running and DBW in ESTOP (joystick off).
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
ws="$here/../ros2_ws"
if [[ ! -f "$ws/install/setup.bash" ]]; then
    echo "ros2_ws is not built: cd $ws && colcon build --symlink-install" >&2
    exit 1
fi

export MITT_VEHICLE="${MITT_VEHICLE:-1}"
set +u
# shellcheck disable=SC1091
source "$ws/setup_env.sh" >/dev/null
set -u

exec python3 "$here/steer_calib.py" "$@"

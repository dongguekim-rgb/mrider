#!/usr/bin/env bash
# Live steering view in the terminal (steering angle, magnet, mode, faults).
#
#     scripts/steer_view.sh                  # vehicle 1
#     MITT_VEHICLE=2 scripts/steer_view.sh   # another vehicle
#
# Listens only; safe beside teleop. Needs the micro-ROS agent running.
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

exec python3 "$here/steer_view.py" "$@"

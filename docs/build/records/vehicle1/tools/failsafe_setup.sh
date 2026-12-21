#!/usr/bin/env bash
# Bring up ONLY the micro-ROS agent and steer_cam.py, for
#   failsafe_test.py stale               (wheels off the ground)
#   ros2 run mitt_bench dbw_link_monitor (vehicle parked)
# Do not run drive.launch.py or drive.sh at the same time: both open the Teensy.
# Ctrl-C here stops the agent and the camera node.
#
#   bash docs/build/records/vehicle1/tools/failsafe_setup.sh

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../../.." && pwd)"
export MITT_VEHICLE=1
# shellcheck disable=SC1091
source "${REPO}/ros2_ws/setup_env.sh"
# The micro-ROS agent lives in its own workspace, as in scripts/drive.sh.
if [ -f "$HOME/uros_ws/install/local_setup.bash" ]; then
    # shellcheck disable=SC1091
    source "$HOME/uros_ws/install/local_setup.bash"
fi

if pgrep -f "micro_ros_agent serial" >/dev/null || pgrep -f "scripts/steer_cam.py" >/dev/null; then
    echo "An agent or steer_cam.py is already running (drive.sh?). Stop it first:" >&2
    pgrep -af "micro_ros_agent serial|scripts/steer_cam.py" >&2
    exit 1
fi

PORT="${DBW_PORT:-/dev/mitt_dbw}"
if [ ! -e "${PORT}" ]; then
    PORT="$(ls /dev/serial/by-id/*Teensyduino* 2>/dev/null | head -1)"
fi
if [ -z "${PORT}" ]; then
    echo "No Teensy: /dev/mitt_dbw and /dev/serial/by-id/*Teensyduino* are missing." >&2
    exit 1
fi

ros2 run micro_ros_agent micro_ros_agent serial --dev "${PORT}" -b 115200 &
AGENT=$!
python3 "${REPO}/scripts/steer_cam.py" &
CAM=$!
trap 'kill ${AGENT} ${CAM} 2>/dev/null; wait' EXIT INT TERM

# Same steering gains as drive.launch.py (RAM only). Retried while the Teensy joins.
ok=0
for _ in $(seq 30); do
    if ros2 param set /mitt_dbw steer_kp 1.0 >/dev/null 2>&1 &&
       ros2 param set /mitt_dbw steer_ki 1.0 >/dev/null 2>&1 &&
       ros2 param set /mitt_dbw steer_kd 0.05 >/dev/null 2>&1; then
        ok=1; break
    fi
    sleep 1
done
if [ "${ok}" = 1 ]; then
    echo "[failsafe_setup] Teensy joined, steer_kp 1.0 / steer_ki 1.0 / steer_kd 0.05 set."
else
    echo "[failsafe_setup] could not set the steering gains in 30 s (Teensy not joined?)" >&2
fi
echo "[failsafe_setup] ready. In another terminal (MITT_VEHICLE=1 sourced):"
echo "    python3 ${REPO}/docs/build/records/vehicle1/tools/failsafe_test.py stale"
wait

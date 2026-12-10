#!/usr/bin/env bash
#
# setup_dbw_laptop.sh - make a Ubuntu 22.04 + ROS 2 Humble laptop ready to
# flash the Teensy, run the micro-ROS agent, and run the bring-up checks.
#
#     bash scripts/setup_dbw_laptop.sh
#
# Safe to run again: every step is skipped when it is already done.
# Steps follow docs/build/04-firmware.md 4.2 and 05-software.md 5.4-5.5.
# Uses sudo for apt (rosdep), the Teensy udev rule and the dialout group.
set -eu

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
step() { printf '\n\033[1m== %s\033[0m\n' "$1"; }
skip() { printf '   already done: %s\n' "$1"; }

step "1/6 OS and ROS"
. /etc/os-release
case "${VERSION_ID}" in
  22.04|24.04) echo "   Ubuntu ${VERSION_ID}" ;;
  *) echo "   Ubuntu ${VERSION_ID}: the firmware build needs 22.04+ (glibc 2.34)"; exit 1 ;;
esac
[ -f /opt/ros/humble/setup.bash ] || { echo "   /opt/ros/humble missing - install ROS 2 Humble first"; exit 1; }
set +u; source /opt/ros/humble/setup.bash; set -u

step "2/6 PlatformIO (official installer, not pip)"
if [ -x "$HOME/.platformio/penv/bin/pio" ]; then
  skip "$("$HOME/.platformio/penv/bin/pio" --version)"
else
  tmp="$(mktemp -d)"
  curl -fsSL -o "$tmp/get-platformio.py" \
    https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py
  python3 "$tmp/get-platformio.py"
  rm -rf "$tmp"
fi
grep -q '.platformio/penv/bin' "$HOME/.bashrc" ||
  echo 'export PATH="$PATH:$HOME/.platformio/penv/bin"' >> "$HOME/.bashrc"

step "3/6 USB access: Teensy udev rule and dialout group"
if [ -f /etc/udev/rules.d/00-teensy.rules ]; then
  skip "00-teensy.rules"
else
  curl -fsSL https://www.pjrc.com/teensy/00-teensy.rules |
    sudo tee /etc/udev/rules.d/00-teensy.rules >/dev/null
  sudo udevadm control --reload-rules && sudo udevadm trigger
fi
if id -nG "$USER" | grep -qw dialout; then
  skip "$USER is in dialout"
else
  sudo usermod -aG dialout "$USER"
  echo "   added $USER to dialout - LOG OUT AND BACK IN before using /dev/ttyACM0"
fi

step "4/6 micro-ROS agent (~/uros_ws, built from source)"
if [ -f "$HOME/uros_ws/install/micro_ros_agent/share/micro_ros_agent/package.xml" ]; then
  skip "micro_ros_agent"
else
  mkdir -p "$HOME/uros_ws/src" && cd "$HOME/uros_ws"
  [ -d src/micro_ros_setup ] ||
    git clone -b humble https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
  rosdep install --from-paths src --ignore-src -y
  colcon build
  set +u; source install/local_setup.bash; set -u
  ros2 run micro_ros_setup create_agent_ws.sh
  ros2 run micro_ros_setup build_agent.sh
fi
echo "   agent commit: $(git -C "$HOME/uros_ws/src/uros/micro-ROS-Agent" rev-parse --short HEAD 2>/dev/null || echo '?')"

step "5/6 ros2_ws (mitt_msgs, mitt_control, mitt_bench, ...)"
cd "$REPO/ros2_ws"
# setup_env.sh carries the workarounds the workspace build needs (see its header).
set +u; source setup_env.sh; set -u
rosdep install --from-paths src/mitt_msgs src/mitt_control src/mitt_bench --ignore-src -y
colcon build --symlink-install --packages-up-to mitt_control mitt_bench

step "6/6 Done"
cat <<EOF
   In EVERY new terminal:
       MITT_VEHICLE=<1|2|3> source $REPO/ros2_ws/setup_env.sh
   In the agent terminal, also:
       source ~/uros_ws/install/local_setup.bash
   Next: firmware/mitt_dbw -> pio run -e vehicle<N> -t upload (a terminal WITHOUT ROS sourced)
EOF

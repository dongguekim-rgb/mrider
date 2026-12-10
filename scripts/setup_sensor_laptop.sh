#!/usr/bin/env bash
# Prepare a laptop to read the vehicle's LiDAR and camera over ROS 2.
#
#     sudo scripts/setup_sensor_laptop.sh
#
# Installs the two drivers real.launch.py starts (docs/design/software.md 7),
# gives the invoking user the device groups, and pins stable device names
# (docs/build/05-software.md 5.6) so the launch files never guess at
# /dev/ttyUSB* or /dev/video*. Run once per laptop; re-running is harmless.
#
# The Teensy side is scripts/setup_dbw_laptop.sh - the agent is a source
# build, not an apt package, and does not belong here.
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
    echo "run with sudo: sudo $0" >&2
    exit 1
fi
user="${SUDO_USER:-}"
if [[ -z "$user" ]]; then
    echo "SUDO_USER is empty - run through sudo, not as root directly" >&2
    exit 1
fi

# -- 1. Drivers ------------------------------------------------------------
# usb_cam     : the UVC front camera; v4l2_camera cannot request MJPEG in
#               Humble, which this class of camera needs for 30 fps
#               (docs/design/sensors.md 1).
# rviz2       : what sensors.launch.py opens on the scan and the image.
# v4l-utils   : `v4l2-ctl --list-devices`, the camera diagnostic every
#               build page names.
apt-get update
apt-get install -y ros-humble-usb-cam ros-humble-rviz2 v4l-utils

# sllidar_ros2: the LiDAR driver, a source build. NOT ros-humble-rplidar-ros:
# the units in hand run firmware 1.20, which that package crashes on
# (sensors.launch.py says how). Cloned as the invoking user at the commit
# pinned in ros2_ws/sensors.repos; the checkout is gitignored.
repo_root="$(cd "$(dirname "$0")/.." && pwd)"
ws="$repo_root/ros2_ws"
read_pin() { grep -A3 "src/sllidar_ros2:" "$ws/sensors.repos" | awk -v k="$1" '$1 == k":" {print $2}'; }
url="$(read_pin url)"; rev="$(read_pin version)"
if [[ ! -d "$ws/src/sllidar_ros2/.git" ]]; then
    sudo -u "$user" git clone --quiet "$url" "$ws/src/sllidar_ros2"
fi
sudo -u "$user" git -C "$ws/src/sllidar_ros2" fetch --quiet origin "$rev"
sudo -u "$user" git -C "$ws/src/sllidar_ros2" checkout --quiet "$rev"

# -- 2. Groups -------------------------------------------------------------
# /dev/ttyUSB* is root:dialout, /dev/video* is root:video. Takes effect at
# the next login, not in the shell that ran this.
usermod -aG dialout,video "$user"

# -- 3. Stable device names ------------------------------------------------
# One rule per device, matched on USB vendor/product so the name follows the
# device across ports. The camera exposes two video nodes (capture and
# metadata); index 0 is the one that produces frames.
#
# Teensy: its serial is per-board, so that rule is written by the DBW setup.
# The LiDAR's CP2102 reports serial "0001" on every unit, so it cannot tell
# two LiDARs apart - fine, a laptop has one.
cat > /etc/udev/rules.d/99-mrider-sensors.rules <<'EOF'
# RPLIDAR A1M8 - Silicon Labs CP2102 USB-UART bridge on the LiDAR's adapter
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="mitt_lidar", MODE="0666"
# Front USB camera ("Web Camera", 32e6:9221) - capture node only
SUBSYSTEM=="video4linux", ATTRS{idVendor}=="32e6", ATTRS{idProduct}=="9221", ATTR{index}=="0", SYMLINK+="mitt_camera"
EOF
udevadm control --reload-rules
udevadm trigger

echo
echo "installed. Now:"
echo "  1. log out and back in (or: newgrp video) so the group change applies"
echo "  2. cd ros2_ws && colcon build --symlink-install   # builds sllidar_ros2"
echo "  3. ls -l /dev/mitt_lidar /dev/mitt_camera"
echo "  4. scripts/sensors.sh"

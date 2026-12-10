#!/usr/bin/env bash
# LiDAR and RViz only - no camera. scripts/sensors.sh with camera:=false;
# any other sensors.launch.py argument still passes through.
#
#     scripts/lidar.sh
#     scripts/lidar.sh rviz:=false
exec "$(dirname "$0")/sensors.sh" camera:=false "$@"

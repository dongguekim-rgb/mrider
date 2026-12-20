#!/usr/bin/env bash
# vehicle 1 printed parts -> STL. The upstream SCAD in cad/ is not edited; our fitted values go in with -D.
#   cad/vehicle1/build.sh
# Values come from docs/build/records/vehicle1/chassis-measurements.md §5 (print fit on our printer).
set -euo pipefail
cd "$(dirname "$0")"
command -v openscad > /dev/null || { echo "openscad is missing: sudo apt install openscad" >&2; exit 1; }

# Magnet ring: 6.5 mm wide (upstream 6.0), magnet pocket Ø5.1 (upstream Ø4.9). Fitted on the vehicle.
openscad -q -o encoder_ring.stl -D 'PART="ring"' -D WIDTH=6.5 -D MAG_CLEAR=0.1 ../drive_encoder_carrier.scad
# Kingpin cap: hex socket 13.0 across flats = HEAD_AF 12.7 + upstream SOCKET_CLEAR 0.3. Fitted on the vehicle.
openscad -q -o steering_cap.stl -D HEAD_AF=12.7 ../steering_magnet_cap.scad
# Our SCAD parts. cam-lidar-mount, holder1 and holder2 are Onshape exports and have no source here.
for p in hall_bracket lidar_cap camera_mount; do
    openscad -q -o "$p.stl" "$p.scad"
done
ls -l ./*.stl

#!/usr/bin/env bash
# Save the map being built (while mapping runs) and remove isolated specks.
#
#     scripts/save_map.sh                 # config/maps/map_<date>_<time>[_clean]
#     scripts/save_map.sh test_course     # config/maps/test_course_<date>_<time>[_clean]
#     MITT_VEHICLE=2 scripts/save_map.sh  # another vehicle's ROS domain
#
# 1. map_saver_cli saves /map (slam_toolbox's) as <name>.pgm/.yaml (trinary).
# 2. scripts/clean_map.py writes <name>_clean.pgm/.yaml: small occupied groups
#    alone in free space are made free; walls and anything near them stay.
# drive.sh loads the newest *.yaml in config/maps, i.e. the _clean one.
# The raw map is kept next to it; delete the _clean pair to drive on the raw map.
set -euo pipefail

repo="$(cd "$(dirname "$0")/.." && pwd)"
ws="$repo/ros2_ws"
export MITT_VEHICLE="${MITT_VEHICLE:-1}"
set +u
# shellcheck disable=SC1091
source "$ws/setup_env.sh"
set -u

name="${1:-map}_$(date +%Y%m%d_%H%M%S)"
out="$repo/config/maps/$name"
mkdir -p "$repo/config/maps"

echo "[save_map] saving /map to $out.{pgm,yaml}"
ros2 run nav2_map_server map_saver_cli -f "$out" --ros-args -p save_map_timeout:=10.0
if [[ ! -f "$out.yaml" ]]; then
    echo "[save_map] no map saved: is mapping running and /map published (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)?" >&2
    exit 1
fi

echo "[save_map] removing isolated specks"
python3 "$repo/scripts/clean_map.py" "$out.yaml"
echo "[save_map] done: drive.sh will load ${name}_clean.yaml (newest in config/maps)"

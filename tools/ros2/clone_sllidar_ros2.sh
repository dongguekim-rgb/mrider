#!/usr/bin/env bash
# Prepare the sensor source pinned in sensors.repos without changing an existing
# checkout. Works as a normal host user or inside Docker; installs no packages
# and touches no USB devices. Build it with the chosen workspace/overlay later.
# Usage: bash tools/ros2/clone_sllidar_ros2.sh [workspace] [manifest]
set -euo pipefail
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
workspace="${1:-$repo_root/ros2_ws}"
manifest="${2:-$repo_root/ros2_ws/sensors.repos}"
spec="$(python3 - "$manifest" <<'PY'
import re
import sys
import yaml
with open(sys.argv[1], encoding='utf-8') as stream:
    entry = yaml.safe_load(stream)['repositories']['src/sllidar_ros2']
url = entry['url']
revision = entry['version']
if entry['type'] != 'git' or url != 'https://github.com/Slamtec/sllidar_ros2.git':
    raise SystemExit('Unexpected sensor repository: inspect sensors.repos')
if not isinstance(revision, str) or not re.fullmatch(r'[0-9a-f]{40}', revision):
    raise SystemExit('sensors.repos must pin a full 40-character commit')
print(url)
print(revision)
PY
)"
mapfile -t sensor_pin <<< "$spec"
url="${sensor_pin[0]}"
revision="${sensor_pin[1]}"
destination="$workspace/src/sllidar_ros2"

if [ -e "$destination" ] || [ -L "$destination" ]; then
    if [ -L "$destination" ] || [ ! -d "$destination/.git" ]; then
        printf 'Refusing existing non-checkout or symlink: %s\n' "$destination" >&2
        exit 2
    fi
    origin="$(git -C "$destination" remote get-url origin)"
    if [ "${origin%.git}" != "${url%.git}" ]; then
        printf 'Refusing checkout with another origin: %s\n' "$destination" >&2
        exit 2
    fi
    if [ -n "$(git -C "$destination" status --porcelain --untracked-files=all)" ]; then
        printf 'Refusing locally changed checkout: %s\n' "$destination" >&2
        exit 2
    fi
    if [ "$(git -C "$destination" rev-parse HEAD)" != "$revision" ]; then
        printf 'Refusing another revision; preserve and review it first: %s\n' "$destination" >&2
        exit 2
    fi
else
    mkdir -p "$workspace/src"
    git clone --no-checkout "$url" "$destination"
    git -C "$destination" checkout --detach "$revision"
fi
printf 'Sensor source verified: %s %s\n' "$destination" "$revision"

#!/usr/bin/env bash
# Clone gz_ros2_control into ros2_ws/src so colcon builds it against Harmonic.
#
# There is no Harmonic build of gz_ros2_control in apt for Humble: only 0.7.x,
# which targets Fortress. The project's answer is a source build against
# libgz-sim8, which the image carries the headers for
# (docs/build/05-software.md 5.3 "Resolved 2026-08-08").
#
# The clone is upstream source, not team code, so .gitignore keeps
# ros2_ws/src/gz_ros2_control/ out of the repository. Run this once per
# checkout, before the first colcon build, then build as usual: GZ_VERSION is
# exported by ros2_ws/setup_env.sh.
set -euo pipefail
branch=humble
url=https://github.com/ros-controls/gz_ros2_control
cd "$(dirname "$0")/../.."
dest=ros2_ws/src/gz_ros2_control

if [ -e "$dest" ]; then
  test -d "$dest/.git" || { echo "$dest exists but is not a Git checkout" >&2; exit 2; }
  test "$(git -C "$dest" remote get-url origin)" = "$url" || {
    echo "$dest is a checkout of something else" >&2; exit 2;
  }
  printf 'Already present: %s\n' "$dest"
  git -C "$dest" log -1 --format='%h %s'
  exit 0
fi

git clone --depth 1 --branch "$branch" "$url" "$dest"
git -C "$dest" log -1 --format='%h %s'

# The repository ships five packages; the workspace needs only the plugin.
# Without these markers colcon builds and TESTS the demos and the Fortress-era
# ign_ros2_control shim too, which would land their lint results in this
# workspace's `colcon test` totals and move the team's test baseline.
for extra in gz_ros2_control_demos gz_ros2_control_tests \
             ign_ros2_control ign_ros2_control_demos; do
  if [ -d "$dest/$extra" ]; then
    : > "$dest/$extra/COLCON_IGNORE"
    printf 'COLCON_IGNORE: %s\n' "$extra"
  fi
done
cat <<'NOTE'

Built by the normal workspace build; nothing else to do. In the container:

  source ros2_ws/setup_env.sh      # exports GZ_VERSION=harmonic
  cd ros2_ws
  colcon build --symlink-install --build-base build-docker --install-base install-docker

Verify the plugin links against Harmonic, not Fortress:

  ros2 pkg prefix gz_ros2_control
NOTE

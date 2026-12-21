#!/bin/bash
# usage: run_limit.sh <steer limit in deg, or "stock"> <outdir>
# Runs the twin of vehicle 1 three ways with the given steering limit:
#   1. full lock circles on an open floor          -> lock.csv
#   2. the 11/28 run: depot, SLAM, two Nav2 goals   -> depot/
#   3. the 12/20 run: test course, AMCL, two goals  -> course/
# A limit is put into vehicles/vehicle1.yaml for the run only and taken out again:
# that file also describes the real vehicle, and 14.2 deg is a computed value.
LIM=$1; O=$2; mkdir -p "$O"; O=$(readlink -f "$O")
HERE=$(dirname "$(readlink -f "$0")")
TOP=$(git -C "$HERE" rev-parse --show-toplevel)
Y=$TOP/ros2_ws/src/mitt_description/config/vehicles/vehicle1.yaml
EV=$TOP/docs/build/evidence
restore() { git -C "$TOP" checkout -- "$Y"; }
trap restore EXIT
if [ "$LIM" != stock ]; then
  echo "steer_limit_deg: $LIM   # TEMPORARY, run_limit.sh" >> "$Y"
fi
cd "$TOP/ros2_ws" || exit 1
set +u
source /opt/ros/humble/setup.bash
source setup_env.sh >/dev/null 2>&1
source install/setup.bash
stop_all() {
  pkill -INT -f "[r]os2 launch mitt_"; sleep 6
  for p in "[g]z sim" "[e]kf_node" "[r]obot_state_publisher" "[p]arameter_bridge" \
           "[t]wist_mux" "[v]ehicle_config.py"; do pkill -9 -f "$p"; done
}
stop_all; sleep 2
ros2 launch mitt_bringup sim.launch.py vehicle:=1 \
  world:="$EV/twin-gates-2026-12-21/tools/open_floor.sdf" gz_args:="-r -s" > "$O/sim.log" 2>&1 &
timeout 240 bash -c "until grep -q 'activated .*ackermann_steering_controller' '$O/sim.log'; do sleep 2; done" \
  || { echo "sim did not come up"; stop_all; exit 1; }
ros2 run ros_gz_bridge parameter_bridge \
  "/world/open_floor/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V" > "$O/bridge.log" 2>&1 &
sleep 5
python3 "$HERE/lock_circle.py" open_floor "$O/lock.csv"
stop_all
bash "$EV/merge2-sim-2026-11-28/tools/run_twin.sh" 1 "$O/depot"
bash "$EV/test-course-twin-2026-12-20/tools/run_test_course.sh" "$O/course"
exit 0

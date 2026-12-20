#!/bin/bash
# usage: run_test_course.sh <outdir>
# Twin of vehicle 1 in the world made from the real map (test_course.sdf), headless,
# localized on that same saved map with AMCL, then two Nav2 goals: forward and back.
O=$1; mkdir -p "$O"; O=$(readlink -f "$O")
HERE=$(dirname "$(readlink -f "$0")")
TOP=$(git -C "$HERE" rev-parse --show-toplevel)
MAP=$TOP/config/maps/test_course_20261219_202702_clean.yaml
REC=$TOP/docs/build/evidence/merge2-sim-2026-11-28/tools/recorder.py
X0=0.7; Y0=-1.0          # spawn = initial pose, map frame (clear of walls by > 0.8 m)
cd "$TOP/ros2_ws" || exit 1
set +u
source /opt/ros/humble/setup.bash
source setup_env.sh >/dev/null 2>&1
source install/setup.bash

stop_all() {
  pkill -INT -f "[r]os2 launch mitt_"; sleep 6
  for p in "[g]z sim" "[a]mcl" "[m]ap_server" "[e]kf_node" "[r]obot_state_publisher" \
           "[p]arameter_bridge" "[t]wist_mux" "[c]ontroller_server" "[p]lanner_server" \
           "[b]t_navigator" "[l]ifecycle_manager" "[b]ehavior_server" \
           "[v]elocity_smoother" "[v]ehicle_config.py" "[s]moother_server" "[w]aypoint_follower"; do
    pkill -9 -f "$p"
  done
}
stop_all; sleep 2

ros2 launch mitt_bringup sim.launch.py vehicle:=1 world:=test_course.sdf \
  x:=$X0 y:=$Y0 gz_args:="-r -s" > "$O/sim.log" 2>&1 &
timeout 150 bash -c "until grep -q 'activated .*ackermann_steering_controller' '$O/sim.log'; do sleep 2; done" \
  || { echo "sim did not come up"; stop_all; exit 1; }
ros2 launch mitt_navigation localization.launch.py map:="$MAP" > "$O/localization.log" 2>&1 &
sleep 20
timeout 8 ros2 topic pub -r 2 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: $X0, y: $Y0}, orientation: {w: 1.0}}, covariance: [0.05,0,0,0,0,0, 0,0.05,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.03]}}" > /dev/null 2>&1
ros2 launch mitt_navigation nav2.launch.py vehicle:=1 > "$O/nav2.log" 2>&1 &
timeout 120 bash -c "until grep -q 'Managed nodes are active' '$O/nav2.log'; do sleep 2; done" \
  || { echo "nav2 did not come up"; stop_all; exit 1; }

python3 "$REC" "$O/run.pkl" 100 > "$O/rec.log" 2>&1 &
sleep 4

goal() {  # x y qz qw
  local n=$(( $(wc -l < "$O/nav2.log") + 1 ))
  timeout 6 ros2 topic pub -r 2 /goal_pose geometry_msgs/msg/PoseStamped \
    "{header: {frame_id: map}, pose: {position: {x: $1, y: $2, z: 0.0}, orientation: {z: $3, w: $4}}}" > /dev/null 2>&1
  timeout 70 bash -c "until tail -n +$n '$O/nav2.log' | grep -q -i 'Goal succeeded\|Goal failed\|Goal was aborted\|Aborting'; do sleep 2; done"
  echo "goal ($1, $2): $(tail -n +$n "$O/nav2.log" | grep -i -o 'Goal succeeded\|Goal failed\|Goal was aborted\|Aborting' | tail -1)" | tee -a "$O/goals.txt"
  ros2 run tf2_ros tf2_echo map base_link 2>/dev/null | grep -m1 Translation | tee -a "$O/goals.txt"
}
rm -f "$O/goals.txt"
goal 3.5 -1.4 0.0 1.0      # forward
goal 1.0 -1.0 0.0 1.0      # back to the start area, same heading (a reverse)

timeout 110 bash -c "until grep -q saved '$O/rec.log'; do sleep 2; done"
tail -1 "$O/rec.log"
stop_all
exit 0

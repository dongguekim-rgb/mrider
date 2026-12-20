#!/bin/bash
# usage: run_gates.sh open|slam <outdir>
#   open  twin of vehicle 1 on an open floor: 20 m straight x3, then figure-8 x3
#   slam  twin in loop_room.sdf (make_loop_room.py) with slam_toolbox mapping from
#         scratch, driven once round loop_waypoints.txt, then the map is saved
WHAT=$1; O=$2; mkdir -p "$O"; O=$(readlink -f "$O")
HERE=$(dirname "$(readlink -f "$0")")
TOP=$(git -C "$HERE" rev-parse --show-toplevel)
cd "$TOP/ros2_ws" || exit 1
set +u
source /opt/ros/humble/setup.bash
source setup_env.sh >/dev/null 2>&1
source install/setup.bash

stop_all() {
  pkill -INT -f "[r]os2 launch mitt_"; sleep 6
  for p in "[g]z sim" "[s]lam_toolbox" "[e]kf_node" "[r]obot_state_publisher" \
           "[p]arameter_bridge" "[t]wist_mux" "[v]ehicle_config.py"; do
    pkill -9 -f "$p"
  done
}
up() {  # world-arg world-name x y
  ros2 launch mitt_bringup sim.launch.py vehicle:=1 world:="$1" x:=$3 y:=$4 \
    gz_args:="-r -s" > "$O/sim.log" 2>&1 &
  timeout 240 bash -c "until grep -q 'activated .*ackermann_steering_controller' '$O/sim.log'; do sleep 2; done" \
    || { echo "sim did not come up"; stop_all; exit 1; }
  ros2 run ros_gz_bridge parameter_bridge \
    "/world/$2/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V" > "$O/bridge.log" 2>&1 &
}
stop_all; sleep 2

if [ "$WHAT" = open ]; then
  up "$HERE/open_floor.sdf" open_floor 0.0 0.0
  ros2 launch mitt_localization ekf.launch.py > "$O/ekf.log" 2>&1 &
  sleep 10
  for i in 1 2 3; do python3 "$HERE/gate_drive.py" straight open_floor "$O/straight_$i.csv"; done
  for i in 1 2 3; do python3 "$HERE/gate_drive.py" fig8 open_floor "$O/fig8_$i.csv"; done
else
  up "$HERE/loop_room.sdf" loop_room 0.0 -3.5
  ros2 launch mitt_navigation slam.launch.py > "$O/slam.log" 2>&1 &
  sleep 25
  python3 "$HERE/gate_drive.py" loop loop_room "$O/loop.csv" "$HERE/loop_waypoints.txt"
  sleep 5
  ros2 run nav2_map_server map_saver_cli -f "$O/twin_slam_map" > "$O/map_saver.log" 2>&1
fi
stop_all
exit 0

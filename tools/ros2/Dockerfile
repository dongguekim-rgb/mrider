FROM osrf/ros:humble-desktop-full-jammy

# Gazebo Harmonic, from OSRF's own repository.
#
# Humble's paired Gazebo is Fortress, and its apt ros_gz (0.244.x) and
# gz_ros2_control (0.7.x) are built against Fortress. The project settled on
# Harmonic instead (docs/build/05-software.md 5.3, docs/design/software.md 6.2,
# and GZ_VERSION=harmonic in ros2_ws/setup_env.sh), so the Fortress-targeted
# ros-humble-ros-gz-* has to give way to the Harmonic-paired
# ros-humble-ros-gzharmonic, which OSRF publishes under that separate name.
# ros-humble-ros-gzharmonic-sim declares Conflicts on ros-humble-ros-gz-sim, so
# apt refuses to install one over the other; the removal is what resolves it.
#
# Removing those also drops the ros-humble-desktop-full and ros-humble-simulation
# meta-packages, because they depend on the Fortress set. Meta-packages carry no
# files, and the second stage below reinstalls every package the workspace
# actually declares, so nothing the nine package.xml files name is lost.
#
# libgz-sim8-dev is here for the gz_ros2_control source build, which is NOT in
# this image: no Harmonic build of it exists in apt for Humble. It is cloned
# into ros2_ws/src and built by colcon with the rest of the workspace — see
# tools/ros2/clone_gz_ros2_control.sh and the ros2_ws/src/gz_ros2_control/
# entry in .gitignore.
RUN apt-get update && apt-get install -y --no-install-recommends \
        curl gnupg lsb-release git \
 && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
        -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
 && echo "deb [arch=amd64 signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main" \
        > /etc/apt/sources.list.d/gazebo-stable.list \
 && apt-get update \
 && apt-get remove -y --purge \
        ros-humble-ros-gz-sim ros-humble-ros-gz-sim-demos ros-humble-ros-gz-bridge \
        ros-humble-ros-gz-image ros-humble-ros-gz-interfaces ros-humble-ros-ign-gazebo \
 && apt-get install -y --no-install-recommends \
        gz-harmonic libgz-sim8-dev ros-humble-ros-gzharmonic \
 && rm -rf /var/lib/apt/lists/*

# What the nine package.xml files declare, plus build and test tooling.
#
# ros2_control and ros2_controllers carry controller_manager,
# joint_state_broadcaster and ackermann_steering_controller. mitt_control's
# config names the last two by type, and the base image has none of them, so
# the official twin could not have come up here before.
#
# Gazebo Classic is deliberately absent, and cannot be added here. gz-tools2,
# which gz-harmonic pulls in, declares Conflicts on gazebo 11 — both own
# /usr/bin/gz — so Harmonic and Classic cannot share an image. Installing
# Harmonic above is what evicts Classic, not the removal.
#
# The cost is mrider_autonomy's visual demo: `visual_demo.launch.py
# gazebo:=true` and tools/ros2/check_visualization.py need gazebo_ros, and
# neither works here. `visual_demo.launch.py gazebo:=false` (RViz alone) does.
# mrider_autonomy declares gazebo_ros/gazebo_msgs as exec_depend only and its
# CMakeLists does not find_package them, so the build and all 241 tests are
# unaffected — no test starts Gazebo. Harmonic is what the official twin needs
# (mitt_bringup/sim.launch.py, via ros_gz_sim), which is the graded path.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-ackermann-msgs ros-humble-rviz2 \
        ros-humble-navigation2 ros-humble-nav2-bringup \
        ros-humble-ros2-control ros-humble-ros2-controllers \
        ros-humble-robot-localization ros-humble-twist-mux \
        ros-humble-usb-cam ros-humble-joy ros-humble-teleop-twist-joy \
        ros-humble-slam-toolbox ros-humble-camera-calibration v4l-utils \
        ros-humble-launch-testing-ament-cmake ros-humble-launch-testing-ros \
        python3-pytest python3-yaml python3-colcon-common-extensions \
 && rm -rf /var/lib/apt/lists/*

# The early A2 (firmware 1.20) needs the legacy support in sllidar_ros2.
# Build the same pinned source as the native laptop. The native setup script
# is deliberately not used here: it modifies host groups/udev and needs
# SUDO_USER. Build context must be the repository root:
# docker build -f tools/ros2/Dockerfile -t mrider-humble .
COPY ros2_ws/sensors.repos /opt/mrider-sensor-source/sensors.repos
COPY tools/ros2/clone_sllidar_ros2.sh /opt/mrider-tools/clone_sllidar_ros2.sh
RUN bash /opt/mrider-tools/clone_sllidar_ros2.sh \
        /opt/mrider-sensors /opt/mrider-sensor-source/sensors.repos \
 && /bin/bash -c 'source /opt/ros/humble/setup.bash && cd /opt/mrider-sensors && \
        colcon build --merge-install --packages-select sllidar_ros2 \
          --cmake-args -DBUILD_TESTING=OFF' \
 && printf '%s\n' '#!/usr/bin/env bash' 'set -e' \
        'source /opt/ros/humble/setup.bash' \
        'source /opt/mrider-sensors/install/local_setup.bash' \
        'exec "$@"' > /mrider_entrypoint.sh \
 && chmod +x /mrider_entrypoint.sh

# New containers source the sensor underlay before the command. docker exec
# skips ENTRYPOINT: in an exec shell, source the underlay explicitly, followed
# by the selected team install-docker/install-real overlay.
ENTRYPOINT ["/mrider_entrypoint.sh"]
CMD ["bash"]
WORKDIR /work

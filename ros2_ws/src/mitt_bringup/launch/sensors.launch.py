# Copyright 2026 Jaerock Kwon
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
The vehicle's laptop-side sensors: LiDAR and front camera, and RViz to look
at both.

    ros2 launch mitt_bringup sensors.launch.py                 # both + RViz
    ros2 launch mitt_bringup sensors.launch.py rviz:=false
    ros2 launch mitt_bringup sensors.launch.py camera:=false   # LiDAR only

Or `scripts/sensors.sh`, which sources the environment first.

This is the sensor column of real.launch.py, on its own, so the sensors can
be brought up and checked on a bench with no Teensy, no mitt_hardware and no
controller stack - real.launch.py refuses to start without those, on purpose.
real.launch.py INCLUDES this file (with rviz:=false); the node definitions
live here and nowhere else, so a frame or topic name fixed on the bench is
fixed on the vehicle.

Topic and frame names are the twin's, not the drivers' defaults:

    sllidar_ros2 -> /scan               frame laser_link
    usb_cam      -> /camera/image_raw   frame camera_optical_link
                 -> /camera/camera_info

A bag recorded here and one recorded in the twin must be playable into the
same stack (docs/design/software.md 7).

WHY sllidar_ros2 AND NOT THE apt rplidar_ros
--------------------------------------------
The LiDARs in hand (order-log #16) are not the A1M8 the docs assumed: they
report model 0x24, firmware 1.20, hardware rev 2 - an early A2. Firmware
below 1.24 has no scan-mode query, and ros-humble-rplidar-ros 2.1.4 (SDK
2.0.0) then hands its node an empty mode and a sample period of 0, which it
divides by:

    current scan mode: , sample rate: -2147483648 Khz, max_distance: 0.0 m
    terminate called after throwing an instance of 'std::bad_array_new_length'

Found 2026-12-07. Slamtec's sllidar_ros2 (SDK 2.1.0) has the legacy path
and runs the same unit in Express mode at ~11.5 Hz, 16 m. It is not in the
Humble apt repositories; scripts/setup_sensor_laptop.sh clones the commit
pinned in ros2_ws/sensors.repos into this workspace.

There is no IMU here: it is on the Teensy's I2C bus and arrives through the
micro-ROS agent (docs/design/sensors.md 3).

Like real.launch.py, it refuses to start rather than start half: a missing
package or device is reported by name, with the fix, before any node runs.
Device names are the udev symlinks from scripts/setup_sensor_laptop.sh.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

SETUP = "sudo scripts/setup_sensor_laptop.sh, then colcon build"


def _refuse(problems):
    lines = "\n".join(f"[sensors]   - {p}" for p in problems)
    return [
        LogInfo(msg="\n[sensors] NOT STARTING THE SENSORS.\n" + lines + "\n"),
        Shutdown(reason="sensors.launch.py preflight failed"),
    ]


def _sensors(context, *_args, **_kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    def on(name):
        return arg(name).lower() in ("true", "1", "yes")

    problems = []

    # -- Is the software installed? ------------------------------------------
    needed = []
    if on("lidar"):
        needed.append(("sllidar_ros2", SETUP))
    if on("camera"):
        needed.append(("usb_cam", SETUP))
    if on("rviz"):
        needed.append(("rviz2", "sudo apt install ros-humble-rviz2"))
    for pkg, hint in needed:
        try:
            get_package_prefix(pkg)
        except PackageNotFoundError:
            problems.append(f"package '{pkg}' is not installed - {hint}")

    # -- Are the devices there, and can this user open them? -----------------
    devices = []
    if on("lidar"):
        devices.append((arg("lidar_port"),
                        "the LiDAR. Plugged in? udev rule: "
                        "scripts/setup_sensor_laptop.sh"))
    if on("camera"):
        devices.append((arg("camera_device"),
                        "the camera. Plugged in? `v4l2-ctl --list-devices`; "
                        "udev rule: scripts/setup_sensor_laptop.sh"))
    for dev, hint in devices:
        if not os.path.exists(dev):
            problems.append(f"{dev} does not exist - {hint}")
        elif not os.access(dev, os.R_OK | os.W_OK):
            problems.append(
                f"{dev} exists but this user cannot open it - add yourself to "
                "the dialout and video groups (setup_sensor_laptop.sh does), "
                "then log out and back in")

    if problems:
        return _refuse(problems)

    # Both drivers respawn if they die: a bench tool that silently loses a
    # sensor is worse than one that restarts it and says so.
    actions = []

    if on("lidar"):
        actions.append(Node(
            package="sllidar_ros2",
            executable="sllidar_node",
            name="lidar",
            parameters=[{
                "serial_port": arg("lidar_port"),
                "serial_baudrate": 115200,      # A1 and early A2 (model 0x24)
                "frame_id": "laser_link",
                "angle_compensate": True,
                # Empty = the unit's typical mode. The pre-1.24 firmware in
                # hand has no mode list to pick from, so a name here fails.
                "scan_mode": "",
            }],
            output="screen",
            respawn=True, respawn_delay=2.0,
        ))

    if on("camera"):
        camera_params = {
            "video_device": arg("camera_device"),
            # mjpeg2rgb, not the YUYV default: this camera does 10 fps at
            # 720p in YUYV and 30 in MJPG (docs/order-log.md, line 17).
            "pixel_format": "mjpeg2rgb",
            "image_width": 1280,
            "image_height": 720,
            "framerate": 30.0,
            "camera_name": "camera_front",
            "frame_id": "camera_optical_link",
        }
        # No intrinsics are shipped: each camera is calibrated on its own
        # vehicle (06-bench-test 6.7). Without a file usb_cam publishes an
        # empty camera_info and says so; that is the honest state.
        if arg("camera_info_url"):
            camera_params["camera_info_url"] = arg("camera_info_url")
        actions.append(Node(
            package="usb_cam",
            executable="usb_cam_node_exe",
            name="camera_front",
            parameters=[camera_params],
            remappings=[
                ("image_raw", "/camera/image_raw"),
                ("camera_info", "/camera/camera_info"),
            ],
            output="screen",
            # usb_cam 0.8.1 has been seen to abort (exit -6) seconds after
            # start when brought up alongside the LiDAR and RViz
            # (2026-12-07), and run for minutes when started alone. Until
            # that is understood, a driver that dies comes back; the first
            # death is still in the log.
            respawn=True, respawn_delay=2.0,
        ))

    # -- RViz: the scan and the image side by side ---------------------------
    # Fixed frame is laser_link: nothing here publishes TF (that is
    # robot_state_publisher's, in real.launch.py), and the image display
    # needs no frame.
    if on("rviz"):
        actions.append(Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", PathJoinSubstitution([
                FindPackageShare("mitt_bringup"), "rviz", "sensors.rviz"])],
            output="screen",
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("lidar", default_value="true"),
        DeclareLaunchArgument("lidar_port", default_value="/dev/mitt_lidar"),
        DeclareLaunchArgument("camera", default_value="true"),
        DeclareLaunchArgument("camera_device", default_value="/dev/mitt_camera"),
        DeclareLaunchArgument(
            "camera_info_url", default_value="",
            description="file:///abs/path/camera_front.yaml from the "
                        "calibration in 06-bench-test 6.7. Empty = "
                        "uncalibrated."),
        DeclareLaunchArgument(
            "rviz", default_value="true",
            description="Open RViz on the scan and the image. real.launch.py "
                        "passes false."),
        OpaqueFunction(function=_sensors),
    ])

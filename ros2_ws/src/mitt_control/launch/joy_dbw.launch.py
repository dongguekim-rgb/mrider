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
Joystick drive on the REAL vehicle, one command:

    MITT_VEHICLE=1 source ros2_ws/setup_env.sh
    ros2 launch mitt_control joy_dbw.launch.py

    joy_node -> teleop_twist_joy -> /cmd_vel_joy -> twist_mux
             -> cmd_vel_to_dbw -> /mitt/dbw/command -> Teensy (micro-ROS)

The micro-ROS agent is NOT started here; it must already be running on the
Teensy's port. use_sim_time is forced false: there is no /clock on a vehicle.

F710: hold LB (deadman), left stick up/down = speed, right stick left/right =
steering. The MODE LED must be OFF - with it on, the left stick and the D-pad
swap and the speed axis reads zero.

Stopping this launch is the kill: /mitt/dbw/command goes stale and the
firmware drops to ESTOP after 500 ms.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    launch_dir = PathJoinSubstitution([FindPackageShare("mitt_control"), "launch"])
    real_time = {"use_sim_time": "false"}

    return LaunchDescription([
        DeclareLaunchArgument("joy_dev", default_value="0"),
        DeclareLaunchArgument("max_speed", default_value="0.5",
                              description="m/s cap applied by cmd_vel_to_dbw"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([launch_dir, "teleop.launch.py"])),
            launch_arguments={**real_time,
                              "joy_dev": LaunchConfiguration("joy_dev"),
                              # cmd_vel_to_dbw reads angular.z as a wheel angle
                              "stick_steers_wheels": "false"}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([launch_dir, "twist_mux.launch.py"])),
            launch_arguments=real_time.items(),
        ),
        Node(
            package="mitt_control",
            executable="cmd_vel_to_dbw",
            name="cmd_vel_to_dbw",
            parameters=[{"max_speed": ParameterValue(
                LaunchConfiguration("max_speed"), value_type=float)}],
            output="screen",
        ),
    ])

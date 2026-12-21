# Copyright 2026 MRider team contributors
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

"""Drive a real vehicle on a saved map: everything in one launch.

    scripts/drive.sh                                   # vehicle 1, newest map
    scripts/drive.sh map:=/abs/x.yaml                  # any argument below

Start order (each step waits for the one before, because the hardware plugin
refuses to activate on a DBW that reports a fault):

    0 s   micro-ROS agent (Teensy), camera steering node (scripts/steer_cam.py)
          then steer_kp / steer_ki / steer_kd set on the Teensy (RAM only, not EEPROM);
          retried for 30 s, and this is what waits for the Teensy to join
   +2 s   real bringup: ros2_control + mitt_hardware, LiDAR, twist_mux
  +12 s   AMCL + EKF on the map;  +20 s Nav2;  +28 s RViz

With no map:= the newest *.yaml in <repo>/config/maps is loaded (by file
modification time), and the launch prints which one. Save a new map there
and the next drive picks it up.

AMCL does not guess the start pose (set_initial_pose: false): give a
2D Pose Estimate in RViz first, then a 2D Goal Pose. The DBW still needs
/mitt_dbw/arm with this firmware (MITT_LAPTOP_AUTHORITY).

AMCL, Nav2 and RViz read the masked scan (/mapping/scan) when the vehicle has
a scan mask, as SLAM does in mapping.launch.py, so the vehicle's own body is
not an obstacle at its own position. The driver keeps publishing /scan.
"""

import os
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.actions import ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.actions import TimerAction
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from mitt_localization.mapping_launch import with_mapping_scan

sys.path.insert(0, os.path.join(
    get_package_share_directory('mitt_description'), 'config'))
import vehicle_config  # noqa: E402

REAL_DELAY_S = 2.0       # after the gains are set (Teensy connected), for the camera angle
CONSUMER_DELAY_S = 10.0  # after the real bringup
CONSUMER_STAGGER_S = 8.0  # AMCL+EKF, then Nav2, then RViz


def _repo():
    # Installed with --symlink-install, this file resolves into the source
    # tree: <repo>/ros2_ws/src/mitt_bringup/launch/drive.launch.py.
    return Path(os.path.realpath(__file__)).parents[4]


def _maps_dir():
    return _repo() / 'config' / 'maps'


def _dbw_port(arg):
    if arg:
        return arg
    if os.path.exists('/dev/mitt_dbw'):
        return '/dev/mitt_dbw'
    teensy = sorted(Path('/dev/serial/by-id').glob('*Teensyduino*'))
    if teensy:
        return str(teensy[0])
    raise RuntimeError('[drive] no Teensy: /dev/mitt_dbw and /dev/serial/by-id/*Teensyduino* '
                       'are both missing. Plug it in or give dbw_port:=')


def _newest_map():
    maps = sorted(_maps_dir().glob('*.yaml'), key=lambda p: p.stat().st_mtime)
    if not maps:
        raise RuntimeError(f'[drive] no map given and no *.yaml in {_maps_dir()}')
    return maps[-1]


def _staggered(vehicle, consumers, start_s):
    """Start each consumer CONSUMER_STAGGER_S after the previous one.

    All at once, the start-up burst of AMCL + Nav2 + RViz has delayed DbwStatus
    past status_timeout and stopped the DBW (vehicle 1, 2026-12-19). Each is
    wrapped on its own in the masked-scan remap, inside its timer, so the
    remap is in scope when the timer fires; the mask node starts once.
    """
    masked = with_mapping_scan(vehicle, [])
    actions = masked[:-1] if len(masked) > 1 else []
    for k, consumer in enumerate(consumers):
        wrapped = with_mapping_scan(vehicle, [consumer])
        actions.append(TimerAction(period=start_s + k * CONSUMER_STAGGER_S,
                                   actions=[wrapped[-1]]))
    return actions


def _drive(context, *_args, **_kwargs):
    raw_vehicle = LaunchConfiguration('vehicle').perform(context)
    try:
        vehicle = vehicle_config.parse_vehicle(raw_vehicle)
        if vehicle not in vehicle_config.VEHICLES:
            raise ValueError('driving requires a real vehicle; vehicle 0 is simulation only')
        problem = vehicle_config.domain_problem(vehicle, os.environ.get('ROS_DOMAIN_ID', ''))
        if problem:
            raise ValueError(problem)
    except ValueError as error:
        raise RuntimeError(f'[drive] will not start: {error}') from error

    map_arg = LaunchConfiguration('map').perform(context)
    map_file = Path(map_arg) if map_arg else _newest_map()
    if not map_file.is_file():
        raise RuntimeError(f'[drive] map {map_file} does not exist')

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    dbw_port = _dbw_port(arg('dbw_port'))
    early = [Node(
        package='micro_ros_agent', executable='micro_ros_agent', name='micro_ros_agent',
        arguments=['serial', '--dev', dbw_port, '-b', arg('dbw_baud')], output='screen')]
    if arg('camera_steer').lower() == 'true':
        early.append(ExecuteProcess(
            cmd=[sys.executable, str(_repo() / 'scripts' / 'steer_cam.py')],
            name='steer_cam', output='screen',
            # No camera angle means no steering: stop everything, loudly.
            on_exit=Shutdown(reason='steer_cam exited (camera unplugged?)')))
    if arg('auto_arm').lower() == 'true':
        # A 2D Pose Estimate arms the DBW (scripts/arm_on_pose.py says when not).
        early.append(ExecuteProcess(
            cmd=[sys.executable, str(_repo() / 'scripts' / 'arm_on_pose.py')],
            name='arm_on_pose', output='screen'))
    # RViz text at the goal: PATH OK, or NO PATH - pick another goal.
    early.append(ExecuteProcess(
        cmd=[sys.executable, str(_repo() / 'scripts' / 'goal_feedback.py')],
        name='goal_feedback', output='screen'))
    # The Teensy keeps its gains in RAM until save_params; a reboot restores
    # EEPROM. Retry until its parameter server is up (agent session).
    gains = ' && '.join(
        f'ros2 param set /mitt_dbw {name} {arg(name)}' for name in ('steer_kp', 'steer_ki', 'steer_kd'))
    gains_proc = ExecuteProcess(
        cmd=['bash', '-c', f'for i in $(seq 30); do {gains} && exit 0; sleep 1; done; '
                           'echo "[drive] could not set steering gains" >&2; exit 1'],
        name='dbw_gains', output='screen')
    early.append(gains_proc)

    captured_rviz = arg('rviz')
    real_arguments = {
        name: arg(name)
        for name in ('lidar', 'lidar_port', 'camera', 'camera_device', 'camera_info_url')
    }
    real_arguments.update(vehicle=str(vehicle), agent='false', dbw_port=dbw_port,
                          dbw_baud=arg('dbw_baud'))
    real = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('mitt_bringup'), 'launch', 'real.launch.py'])),
        launch_arguments=real_arguments.items(),
    )
    consumers = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('mitt_navigation'), 'launch', 'localization.launch.py'])),
            launch_arguments={'use_sim_time': 'false', 'ekf': 'true', 'imu': 'false',
                              'map': str(map_file)}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('mitt_navigation'), 'launch', 'nav2.launch.py'])),
            launch_arguments={'use_sim_time': 'false', 'vehicle': str(vehicle)}.items(),
        ),
        Node(
            package='rviz2', executable='rviz2', name='drive_rviz',
            arguments=['-d', PathJoinSubstitution([
                FindPackageShare('mitt_bringup'), 'rviz', 'drive.rviz'])],
            parameters=[{'use_sim_time': False}],
            condition=IfCondition(captured_rviz),
            output='screen',
        ),
    ]
    # Started together with the real bringup, AMCL + Nav2 + RViz delayed the
    # DBW status past status_timeout during activation and the hardware
    # stopped (vehicle 1, 2026-12-19). Start them once the hardware is up.
    return [LogInfo(msg=f'[drive] map: {map_file}  Teensy: {dbw_port}'), *early,
            # The gains can only be set once the Teensy has joined through
            # the agent, so their success is the go signal for everything
            # that needs DbwStatus. No Teensy in 30 s: stop, saying so.
            RegisterEventHandler(OnProcessExit(
                target_action=gains_proc,
                on_exit=lambda event, _ctx: [
                    TimerAction(period=REAL_DELAY_S, actions=[real]),
                    *_staggered(vehicle, consumers, REAL_DELAY_S + CONSUMER_DELAY_S),
                ] if event.returncode == 0 else [Shutdown(
                    reason='Teensy did not join the agent in 30 s: replug it and retry')]))]


def generate_launch_description():
    """Drive on a saved map with AMCL, Nav2 and optional RViz."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'vehicle', default_value='',
            description=f'REQUIRED. Vehicle number in {vehicle_config.VEHICLES}. '
                        'Shell domain must be 10 + vehicle.'),
        DeclareLaunchArgument(
            'map', default_value='',
            description='Map .yaml; empty loads the newest in <repo>/config/maps.'),
        DeclareLaunchArgument(
            'dbw_port', default_value='',
            description='Teensy serial; empty tries /dev/mitt_dbw, then /dev/serial/by-id.'),
        DeclareLaunchArgument(
            'camera_steer', default_value='true',
            description='Run scripts/steer_cam.py (firmware built with MITT_CAMERA_STEER).'),
        DeclareLaunchArgument(
            'auto_arm', default_value='true',
            description='Arm the DBW on every RViz 2D Pose Estimate (scripts/arm_on_pose.py). '
                        'false: arm by hand with the /mitt_dbw/arm service.'),
        DeclareLaunchArgument('steer_kp', default_value='1.0'),
        # 3.0 overshot ~0.08 rad with the ~100 ms camera angle (vehicle 1, 2026-12-20).
        # 1.5 with kd 0 crossed centre by up to 0.13 rad on release after the steering
        # was freed (vehicle 1, 2026-12-21); ki 1.0 + kd 0.05 kept it under ~0.04 rad.
        DeclareLaunchArgument('steer_ki', default_value='1.0'),
        DeclareLaunchArgument('steer_kd', default_value='0.05'),
        DeclareLaunchArgument('dbw_baud', default_value='115200'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/mitt_lidar'),
        DeclareLaunchArgument('camera', default_value='false'),
        DeclareLaunchArgument('camera_device', default_value='/dev/mitt_camera'),
        DeclareLaunchArgument('camera_info_url', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=_drive),
    ])

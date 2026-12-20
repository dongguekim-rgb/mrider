# Copyright 2026 MRider vehicle 1 team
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
Launch the twin of vehicle 1 in the test-course world and drive it.

This starts Gazebo (headless), waits for the controllers, and then checks the
two things a launch that "came up" can still get wrong: the LiDAR sees the
walls of this world, and a velocity command moves the vehicle.

It takes one to three minutes and needs Gazebo with software or GPU
rendering, so it is skipped where that is not wanted:

    no `gz` on the PATH          skipped
    CI=true (GitHub Actions)     skipped - run it locally
    MITT_SKIP_GZ_TESTS=1         skipped
"""
import math
import os
import re
import shutil
import signal
import subprocess
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

SPAWN = (0.7, -1.0)           # map frame; the nearest wall cell is about 1.0 m away
STARTUP_TIMEOUT_S = 240.0
# The spawner prints the name in bold, so colour codes sit between the words.
READY = re.compile(r'activated .*ackermann_steering_controller')

pytestmark = pytest.mark.skipif(
    shutil.which('gz') is None or os.environ.get('CI') == 'true'
    or os.environ.get('MITT_SKIP_GZ_TESTS') == '1',
    reason='needs Gazebo and minutes of run time; run it locally')


@pytest.fixture(scope='module')
def twin(tmp_path_factory):
    """Start sim.launch.py in test_course.sdf and stop it afterwards."""
    log = tmp_path_factory.mktemp('twin') / 'sim.log'
    with open(log, 'w') as out:
        proc = subprocess.Popen(
            ['ros2', 'launch', 'mitt_bringup', 'sim.launch.py', 'vehicle:=1',
             'world:=test_course.sdf', f'x:={SPAWN[0]}', f'y:={SPAWN[1]}', 'gz_args:=-r -s'],
            stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        deadline = time.monotonic() + STARTUP_TIMEOUT_S
        while not READY.search(log.read_text()):
            assert proc.poll() is None, f'sim.launch.py exited:\n{log.read_text()[-3000:]}'
            assert time.monotonic() < deadline, f'no controllers:\n{log.read_text()[-3000:]}'
            time.sleep(2.0)
        rclpy.init()
        node = rclpy.create_node('test_twin_test_course')
        yield node
        node.destroy_node()
        rclpy.shutdown()
    finally:
        for sig, wait in ((signal.SIGINT, 10.0), (signal.SIGKILL, 5.0)):
            try:
                os.killpg(proc.pid, sig)
                proc.wait(timeout=wait)
                break
            except (ProcessLookupError, subprocess.TimeoutExpired):
                continue


def _wait(node, done, timeout_s, each=None):
    deadline = time.monotonic() + timeout_s
    while not done() and time.monotonic() < deadline:
        if each:
            each()
        rclpy.spin_once(node, timeout_sec=0.05)
    return done()


def test_the_lidar_sees_the_walls_of_the_test_course(twin):
    scans = []
    qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
    sub = twin.create_subscription(LaserScan, '/scan', scans.append, qos)
    assert _wait(twin, lambda: len(scans) >= 3, 60.0), 'no /scan from the twin'
    twin.destroy_subscription(sub)
    ranges = [r for r in scans[-1].ranges if math.isfinite(r)]
    # An empty world returns nothing. Here the room is around the vehicle and
    # its nearest wall is about a metre from the spawn point.
    assert len(ranges) > 0.3 * len(scans[-1].ranges)
    assert 0.3 < min(ranges) < 2.5


def test_a_velocity_command_moves_the_twin(twin):
    poses = []
    sub = twin.create_subscription(
        Odometry, '/ackermann_steering_controller/odometry',
        lambda m: poses.append(m.pose.pose.position), 10)
    pub = twin.create_publisher(Twist, '/cmd_vel_joy', 10)
    assert _wait(twin, lambda: len(poses) >= 1, 30.0), 'no odometry from the controller'
    start = poses[-1]
    forward = Twist()
    forward.linear.x = 0.3

    def moved():
        return math.hypot(poses[-1].x - start.x, poses[-1].y - start.y)

    # 0.3 m/s towards open floor; 0.5 m is far below the 1 m to the nearest wall.
    _wait(twin, lambda: moved() > 0.5, 60.0, each=lambda: pub.publish(forward))
    pub.publish(Twist())
    twin.destroy_subscription(sub)
    assert moved() > 0.5, f'the twin moved {moved():.2f} m in 60 s'

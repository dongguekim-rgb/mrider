#!/usr/bin/env python3
"""Hold the twin at full steering lock and log where it really goes.

usage: lock_circle.py <world name> <out.csv>

0.30 m/s with a yaw rate the steering cannot reach, 50 s to the left and 50 s to
the right. Columns: sim time, true x, y, yaw (Gazebo), commanded yaw rate, the two
front steering joint angles.
"""
import csv
import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

WORLD, OUT = sys.argv[1:3]
V, W, T = 0.30, 2.0, 50.0


class Lock(Node):

    def __init__(self):
        super().__init__('lock_circle',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.truth = None
        self.steer = (math.nan, math.nan)
        self.rows = []
        self.t0 = None
        self.done = False
        self.create_subscription(TFMessage, f'/world/{WORLD}/dynamic_pose/info',
                                 self.on_truth, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel_joy', 10)
        self.create_timer(0.05, self.tick)

    def on_truth(self, m):
        # the model itself is the first entry of Gazebo's message
        t = m.transforms[0].transform
        q = t.rotation
        self.truth = (t.translation.x, t.translation.y,
                      math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_js(self, m):
        a = dict(zip(m.name, m.position))
        self.steer = (a.get('front_left_steer_joint', math.nan),
                      a.get('front_right_steer_joint', math.nan))

    def tick(self):
        if self.done or self.truth is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
        t = now - self.t0
        w = W if t < T else -W if t < 2 * T else 0.0
        m = Twist()
        m.linear.x = V if t < 2 * T else 0.0
        m.angular.z = w
        self.pub.publish(m)
        self.rows.append((now,) + self.truth + (w,) + self.steer)
        self.done = t > 2 * T + 2.0


def main():
    rclpy.init()
    n = Lock()
    while rclpy.ok() and not n.done:
        rclpy.spin_once(n, timeout_sec=0.1)
    with open(OUT, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'true_x', 'true_y', 'true_yaw', 'cmd_w', 'steer_left', 'steer_right'])
        for r in n.rows:
            w.writerow([f'{v:.4f}' for v in r])
    print('saved', OUT, len(n.rows))


if __name__ == '__main__':
    main()

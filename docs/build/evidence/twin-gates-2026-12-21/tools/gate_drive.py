#!/usr/bin/env python3
"""Drive the twin and log where it really is next to where its odometry says it is.

usage: gate_drive.py straight|fig8|loop <world name> <out.csv> [waypoints.txt]

  straight  0.30 m/s, wheels straight, until the twin has really moved 20 m
  fig8      0.30 m/s, one left circle then one right circle of radius 2.21 m
            (the radius Nav2 plans vehicle 1 at), open loop
  loop      follows the waypoints (x y per line, world frame) with pure pursuit on
            the true pose, 0.30 m/s, and stops when the last one is reached

The true pose comes from Gazebo (/world/<name>/dynamic_pose/info, bridged by
run_gates.sh). Columns: sim time; true x, y, yaw; wheel odometry x, y, yaw
(/ackermann_steering_controller/odometry); EKF x, y, yaw (/odometry/filtered);
commanded v, w; SLAM x, y, yaw (tf map -> base_link, nan when there is no map frame).
"""
import csv
import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
import tf2_ros
from tf2_msgs.msg import TFMessage

MODE, WORLD, OUT = sys.argv[1:4]
V = 0.30
R = 2.21
LOOKAHEAD = 1.0
WHEELBASE = 0.533


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Drive(Node):

    def __init__(self):
        super().__init__('gate_drive',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.truth = self.odom = self.ekf = None
        self.rows = []
        self.t0 = None
        self.dist = 0.0
        self.last = None
        self.done = False
        self.wp = []
        self.i = 0
        if MODE == 'loop':
            self.wp = [tuple(map(float, ln.split()[:2])) for ln in open(sys.argv[4])
                       if ln.strip() and not ln.startswith('#')]
        self.create_subscription(TFMessage, f'/world/{WORLD}/dynamic_pose/info',
                                 self.on_truth, 10)
        self.create_subscription(Odometry, '/ackermann_steering_controller/odometry',
                                 lambda m: setattr(self, 'odom', self.p(m)), 10)
        self.create_subscription(Odometry, '/odometry/filtered',
                                 lambda m: setattr(self, 'ekf', self.p(m)), 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel_joy', 10)
        self.buf = tf2_ros.Buffer()
        self.tl = tf2_ros.TransformListener(self.buf, self)
        self.create_timer(0.05, self.tick)

    @staticmethod
    def p(m):
        return (m.pose.pose.position.x, m.pose.pose.position.y,
                yaw_of(m.pose.pose.orientation))

    def on_truth(self, m):
        # The bridge drops the entity names. The model itself ("mitt") is the first
        # entry of Gazebo's message, ahead of its links.
        t = m.transforms[0].transform
        self.truth = (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def command(self, t):
        if MODE == 'straight':
            return (V, 0.0) if self.dist < 20.0 else None
        if MODE == 'fig8':
            lap = 2 * math.pi * R / V
            if t < lap:
                return V, V / R
            if t < 2 * lap:
                return V, -V / R
            return None
        x, y, yaw = self.truth
        while self.i < len(self.wp) and math.hypot(self.wp[self.i][0] - x,
                                                   self.wp[self.i][1] - y) < LOOKAHEAD:
            self.i += 1
        if self.i >= len(self.wp):
            return None
        gx, gy = self.wp[self.i]
        a = math.atan2(gy - y, gx - x) - yaw
        a = math.atan2(math.sin(a), math.cos(a))
        d = math.hypot(gx - x, gy - y)
        k = 2 * math.sin(a) / d
        k = max(-1 / R, min(1 / R, k))
        return V, V * k

    def tick(self):
        if self.done or None in (self.truth, self.odom, self.ekf):
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
            self.last = self.truth
        self.dist += math.hypot(self.truth[0] - self.last[0], self.truth[1] - self.last[1])
        self.last = self.truth
        c = self.command(now - self.t0)
        m = Twist()
        if c is None:
            self.stop_at = getattr(self, 'stop_at', now)
            c = (0.0, 0.0)
            if now - self.stop_at > 3.0:
                self.done = True
        m.linear.x, m.angular.z = c
        self.pub.publish(m)
        try:
            t = self.buf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
            slam = (t.translation.x, t.translation.y, yaw_of(t.rotation))
        except Exception:
            slam = (math.nan,) * 3
        self.rows.append((now,) + self.truth + self.odom + self.ekf + c + slam)


def main():
    rclpy.init()
    n = Drive()
    while rclpy.ok() and not n.done:
        rclpy.spin_once(n, timeout_sec=0.1)
    with open(OUT, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'true_x', 'true_y', 'true_yaw', 'odom_x', 'odom_y', 'odom_yaw',
                    'ekf_x', 'ekf_y', 'ekf_yaw', 'cmd_v', 'cmd_w',
                    'slam_x', 'slam_y', 'slam_yaw'])
        for r in n.rows:
            w.writerow([f'{v:.4f}' for v in r])
    print('saved', OUT, len(n.rows), 'rows, true distance %.2f m' % n.dist)


if __name__ == '__main__':
    main()

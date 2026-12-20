#!/usr/bin/env python3
"""Find goals Nav2 can plan to from where the vehicle stands, and show them in RViz.

Planning only (ComputePathToPose): nothing is sent to the vehicle. Candidate
poses on rings around the vehicle, on free cells of the global costmap, are
planned to one by one until N spread-out successes are found. They appear on
/goal_feedback/marker (the "Goal status" display of drive.rviz) as numbered
cyan arrows; pick one with 2D Goal Pose, same spot and direction.

    scripts/goal_candidates.py            # 3 candidates
    scripts/goal_candidates.py --count 5
"""
import argparse
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import tf2_ros
from visualization_msgs.msg import Marker

FREE_COST = 30        # OccupancyGrid value (0-100) a goal cell must stay under
MIN_SPACING = 1.5     # m between chosen candidates


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--count', type=int, default=3)
    ap.add_argument('--max-tries', type=int, default=40)
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('goal_candidates')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    grid = {}
    node.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                             lambda m: grid.__setitem__('m', m), latched)
    # Transient local, like goal_feedback and the RViz display: a volatile
    # publisher is QoS-incompatible with it and RViz gets nothing.
    markers = node.create_publisher(Marker, '/goal_feedback/marker', QoSProfile(
        depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE))
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)
    planner = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')

    t0 = time.time()
    while time.time() - t0 < 5 and 'm' not in grid:
        rclpy.spin_once(node, timeout_sec=0.1)
    if 'm' not in grid:
        raise SystemExit('no /global_costmap/costmap: is Nav2 up and the initial pose set?')
    tr = None
    while time.time() - t0 < 8 and tr is None:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            tr = buf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except tf2_ros.TransformException:
            pass
    if tr is None:
        raise SystemExit('no map -> base_link: set the initial pose (2D Pose Estimate) first')
    if not planner.wait_for_server(timeout_sec=5):
        raise SystemExit('compute_path_to_pose action not available')

    x0, y0 = tr.transform.translation.x, tr.transform.translation.y
    yaw0 = yaw_of(tr.transform.rotation)
    m = grid['m']
    res = m.info.resolution
    cells = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
    ox, oy = m.info.origin.position.x, m.info.origin.position.y

    def cost(x, y):
        i, j = int((y - oy) / res), int((x - ox) / res)
        if not (0 <= i < cells.shape[0] and 0 <= j < cells.shape[1]):
            return 100
        c = cells[i, j]
        return 100 if c < 0 else c

    # Smac refuses every goal when a lethal cell lies under the footprint
    # ("Starting point in lethal space"): say so instead of trying 40 goals.
    blocked = []
    for bx in np.arange(-0.18, 0.82, 0.05):     # nav2_params footprint, base_link
        for by in np.arange(-0.28, 0.29, 0.05):
            x = x0 + bx * math.cos(yaw0) - by * math.sin(yaw0)
            y = y0 + bx * math.sin(yaw0) + by * math.cos(yaw0)
            if cost(x, y) >= 100:
                blocked.append((round(float(bx), 2), round(float(by), 2)))
    if blocked:
        warn = Marker()
        warn.header.frame_id = 'map'
        warn.ns, warn.id = 'goal_feedback', 0
        warn.type, warn.action = Marker.TEXT_VIEW_FACING, Marker.ADD
        warn.pose.position.x, warn.pose.position.y, warn.pose.position.z = x0, y0, 1.0
        warn.pose.orientation.w = 1.0
        warn.scale.z = 0.5
        warn.color.r, warn.color.g, warn.color.b, warn.color.a = 1.0, 0.1, 0.1, 1.0
        warn.text = 'START BLOCKED - move the car or redo the pose'
        markers.publish(warn)
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.05)
        raise SystemExit(f'start blocked: {len(blocked)} lethal cell(s) under the footprint '
                         f'(base_link x, y): {blocked[:8]} - Nav2 cannot plan from here')

    # Ahead first, then to the sides, then behind; nearer rings first.
    cands = []
    for rel in (0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180):
        for dist in (3.0, 4.0, 2.5, 5.0):
            a = yaw0 + math.radians(rel)
            x, y = x0 + dist * math.cos(a), y0 + dist * math.sin(a)
            if cost(x, y) >= FREE_COST:
                continue
            # Arrive facing away from the vehicle (a natural forward arc);
            # also try the vehicle's own heading.
            for heading in (a, yaw0):
                cands.append((x, y, heading))
    print(f'robot ({x0:.2f}, {y0:.2f}) yaw {math.degrees(yaw0):.0f} deg; '
          f'{len(cands)} free candidate poses, trying up to {args.max_tries}')

    found = []
    for x, y, heading in cands[:args.max_tries]:
        if any(math.hypot(x - fx, y - fy) < MIN_SPACING for fx, fy, _, _ in found):
            continue
        goal = ComputePathToPose.Goal()
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = node.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
        goal.goal, goal.planner_id, goal.use_start = p, 'GridBased', False
        f = planner.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, f, timeout_sec=5)
        if not f.result() or not f.result().accepted:
            continue
        r = f.result().get_result_async()
        rclpy.spin_until_future_complete(node, r, timeout_sec=10)
        poses = r.result().result.path.poses if r.result() else []
        ok = r.result() is not None and r.result().status == 4 and poses
        print(f'  ({x:5.2f}, {y:5.2f}) heading {math.degrees(heading):4.0f} deg: '
              + (f'PATH {len(poses)} poses' if ok else 'no path'))
        if ok:
            length = sum(math.hypot(b.pose.position.x - a.pose.position.x,
                                    b.pose.position.y - a.pose.position.y)
                         for a, b in zip(poses, poses[1:]))
            found.append((x, y, heading, length))
            if len(found) >= args.count:
                break

    # Clear old candidates and the goal_feedback text left by these test plans.
    for ns, n in (('goal_candidates', 20), ('goal_feedback', 1)):
        for i in range(n):
            d = Marker()
            d.header.frame_id = 'map'
            d.ns, d.id, d.action = ns, i, Marker.DELETE
            markers.publish(d)
    for k, (x, y, heading, _) in enumerate(found, 1):
        arrow = Marker()
        arrow.header.frame_id = 'map'
        arrow.header.stamp = node.get_clock().now().to_msg()
        arrow.ns, arrow.id = 'goal_candidates', 2 * k
        arrow.type, arrow.action = Marker.ARROW, Marker.ADD
        arrow.pose.position.x, arrow.pose.position.y, arrow.pose.position.z = x, y, 0.1
        arrow.pose.orientation.z = math.sin(heading / 2)
        arrow.pose.orientation.w = math.cos(heading / 2)
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.8, 0.15, 0.15
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 0.0, 0.9, 1.0, 1.0
        markers.publish(arrow)
        text = Marker()
        text.header = arrow.header
        text.ns, text.id = 'goal_candidates', 2 * k + 1
        text.type, text.action = Marker.TEXT_VIEW_FACING, Marker.ADD
        text.pose.position.x, text.pose.position.y, text.pose.position.z = x, y, 0.8
        text.pose.orientation.w = 1.0
        text.scale.z = 0.6
        text.color.r, text.color.g, text.color.b, text.color.a = 0.0, 0.9, 1.0, 1.0
        text.text = str(k)
        markers.publish(text)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.05)
    print(f'{len(found)} candidate(s):')
    for k, (x, y, heading, length) in enumerate(found, 1):
        print(f'  {k}: ({x:.2f}, {y:.2f}) facing {math.degrees(heading):.0f} deg, '
              f'path {length:.1f} m')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

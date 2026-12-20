#!/usr/bin/env python3
"""Tell the RViz operator whether Nav2 found a path to the clicked goal.

The plan itself is drawn by RViz's "Nav2 plan" display (/plan, green). This
node adds a text marker at the goal on /goal_feedback/marker:

  red    "NO PATH - pick another goal"  FAILS_IN_A_ROW planning failures with no
                                        plan between, or Nav2 gave the goal up
  green  "PATH OK"                      a plan arrived after the last goal

Nav2 replans every second; near the reachable edge single replans fail and
succeed in turn, which made the text flip (2026-12-20). One failure no longer
changes it.

Planning failures are read from /rosout (planner_server WARN/ERROR), so the
planner runs once per goal as before. English only: RViz's marker font has no
Hangul glyphs.
"""
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker

FAILS_IN_A_ROW = 3
FAIL_WORDS = ('failed to create plan', 'failed to generate a valid path', 'occupied',
              'lethal', 'no valid path')


class GoalFeedback(Node):

    def __init__(self):
        super().__init__('goal_feedback')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(Marker, '/goal_feedback/marker', latched)
        self.goal = None
        self.state = None
        self.fails = 0  # planning failures since the last plan
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        self.create_subscription(Log, '/rosout', self.on_log, 50)

    def on_goal(self, goal):
        self.goal = goal
        self.state = None
        self.fails = 0
        self.show('PLANNING...', (1.0, 1.0, 0.0))

    def on_plan(self, path):
        if path.poses:
            self.fails = 0
        if path.poses and self.state != 'ok':
            self.state = 'ok'
            self.show('PATH OK', (0.0, 1.0, 0.0))

    def on_log(self, log):
        if log.level < 30:  # WARN; Log.WARN is a bytes constant in Python
            return
        text = log.msg.lower()
        if log.name == 'bt_navigator' and 'goal failed' in text:
            self.fails = FAILS_IN_A_ROW  # Nav2 gave up: no path now
        elif log.name == 'planner_server' and any(word in text for word in FAIL_WORDS):
            # planner_server logs two lines per failure; count the first only.
            if 'planning algorithm' in text:
                return
            self.fails += 1
        else:
            return
        if self.fails >= FAILS_IN_A_ROW and self.state != 'fail':
            self.state = 'fail'
            self.get_logger().warning(f'no path to the goal: {log.msg}')
            self.show('NO PATH - pick another goal', (1.0, 0.1, 0.1))

    def show(self, text, rgb):
        m = Marker()
        m.header.frame_id = self.goal.header.frame_id if self.goal else 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id = 'goal_feedback', 0
        m.type, m.action = Marker.TEXT_VIEW_FACING, Marker.ADD
        if self.goal:
            m.pose.position.x = self.goal.pose.position.x
            m.pose.position.y = self.goal.pose.position.y
        m.pose.position.z = 1.0
        m.pose.orientation.w = 1.0
        m.scale.z = 0.5
        m.color.r, m.color.g, m.color.b = rgb
        m.color.a = 1.0
        m.text = text
        self.pub.publish(m)


def main():
    rclpy.init()
    node = GoalFeedback()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

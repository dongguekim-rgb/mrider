#!/usr/bin/env python3
"""Arm the DBW when a 2D Pose Estimate arrives (drive.launch.py, auto_arm:=true).

RViz's 2D Pose Estimate publishes /initialpose; each one calls /mitt_dbw/arm.
Placing the pose is then the operator's statement that the vehicle is where
the map says and that someone is at the E-stop - the same condition as arming
by hand.

No check on /cmd_vel: with a goal already running, the vehicle starts the
instant the DBW switches to AUTONOMOUS.
"""
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger


class ArmOnPose(Node):

    def __init__(self):
        super().__init__('arm_on_pose')
        self.arm = self.create_client(Trigger, '/mitt_dbw/arm')
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_pose, 10)
        self.get_logger().info('2D Pose Estimate will arm the DBW: someone at the E-stop first')

    def on_pose(self, _pose):
        if not self.arm.service_is_ready():
            self.get_logger().warning('NOT arming: /mitt_dbw/arm is not available (Teensy?)')
            return
        self.arm.call_async(Trigger.Request()).add_done_callback(self.on_armed)

    def on_armed(self, future):
        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001 - report whatever the call raised
            self.get_logger().error(f'arm call failed: {exc}')
            return
        log = self.get_logger().info if result.success else self.get_logger().error
        log(f'arm on pose estimate: success={result.success} "{result.message}"')


def main():
    rclpy.init()
    node = ArmOnPose()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

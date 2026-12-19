#!/usr/bin/env python3
"""Steering angle from a camera watching an ArUco marker (vehicle 1).

The AS5600 slips on its shaft under motor torque, so firmware built with
MITT_CAMERA_STEER runs the steering loop on the angle published here.

  /mitt/dbw/steer_camera  std_msgs/Float32  road-wheel angle, rad, + = left
  /steer_cam/roll_deg     std_msgs/Float32  raw marker roll (detected frames only)
  /steer_cam/image        sensor_msgs/Image annotated 800x600 view for rviz

The marker roll is taken as the steering angle: steer = -(roll - centre), with
left (+) angles scaled by --left-scale (default 1.0, off). 0.5 was tried on
2026-12-19 because the mount sits nearer the left wheel; it was turned off.
When the marker is not seen the last good angle is published again, so the
firmware holds it. If this node stops, the firmware sees no message for
500 ms and faults the angle.

Marker: DICT_4X4_50 id 1. Camera: USB "Web Camera", 1600x1200 MJPG.
Vehicle 1, 2026-12-19: roll centre -0.98, left end -16.07, right end +19.31 deg.
"""
import argparse
import math
import os
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

CAMERA = '/dev/v4l/by-id/usb-Web_Camera_Web_Camera_202508067-video-index0'


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--device', default=CAMERA)
    ap.add_argument('--centre-deg', type=float, default=-0.98,
                    help='marker roll with the wheels straight')
    ap.add_argument('--marker-id', type=int, default=1)
    ap.add_argument('--left-scale', type=float, default=1.0,
                    help='multiplier on left (+) angles')
    args = ap.parse_args()

    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    params = aruco.DetectorParameters_create()
    params.adaptiveThreshConstant = 1  # the black prints grey under this light

    rclpy.init()
    node = rclpy.create_node('steer_cam')
    steer_pub = node.create_publisher(Float32, '/mitt/dbw/steer_camera', 10)
    roll_pub = node.create_publisher(Float32, '/steer_cam/roll_deg', 10)
    img_pub = node.create_publisher(Image, '/steer_cam/image', 1)
    bridge = CvBridge()

    def open_camera():
        # by-id survives re-enumeration (video2 -> video3) after a USB drop.
        cap = cv2.VideoCapture(os.path.realpath(args.device), cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1600)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1200)
        cap.set(cv2.CAP_PROP_FPS, 30)
        return cap

    cap = open_camera()
    if not cap.isOpened():
        raise SystemExit(f'cannot open camera {args.device}')

    steer = None  # last good angle, rad
    last_frame = time.monotonic()
    try:
        while rclpy.ok():
            ok, frame = cap.read()
            if not ok:
                # No frame: publish nothing, so the firmware faults the angle
                # after 500 ms. Reopen after 1 s without frames.
                if time.monotonic() - last_frame > 1.0:
                    node.get_logger().warning('camera lost, reopening')
                    cap.release()
                    time.sleep(0.5)
                    cap = open_camera()
                    last_frame = time.monotonic()
                else:
                    time.sleep(0.01)
                continue
            last_frame = time.monotonic()
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = aruco.detectMarkers(gray, dictionary, parameters=params)
            seen = ids is not None and args.marker_id in ids.flatten()
            if seen:
                c = corners[list(ids.flatten()).index(args.marker_id)]
                v = c[0][1] - c[0][0]
                roll = math.degrees(math.atan2(v[1], v[0]))
                steer = -math.radians(roll - args.centre_deg)
                if steer > 0.0:
                    steer *= args.left_scale
                roll_pub.publish(Float32(data=roll))
                aruco.drawDetectedMarkers(frame, [c], np.array([[args.marker_id]]))
            if steer is not None:
                steer_pub.publish(Float32(data=steer))

            if seen:
                txt, col = f'steer {math.degrees(steer):+.1f} deg', (0, 255, 0)
            elif steer is not None:
                txt, col = f'NONE hold {math.degrees(steer):+.1f} deg', (0, 0, 255)
            else:
                txt, col = 'NONE (no angle yet)', (0, 0, 255)
            view = cv2.resize(frame, (800, 600))
            cv2.putText(view, txt, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.4, col, 3)
            msg = bridge.cv2_to_imgmsg(view, 'bgr8')
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = 'steer_cam'
            img_pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

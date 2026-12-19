#!/usr/bin/env python3
"""Steering angle from a camera watching an ArUco marker (vehicle 1).

The AS5600 slips on its shaft under motor torque, so firmware built with
MITT_CAMERA_STEER runs the steering loop on the angle published here.

  /mitt/dbw/steer_camera  std_msgs/Float32  road-wheel angle, rad, + = left
  /steer_cam/roll_deg     std_msgs/Float32  raw marker roll (detected frames only)
  /steer_cam/image        sensor_msgs/Image annotated 640x480 view for rviz, 3 Hz

The marker roll is taken as the steering angle: steer = -(roll - centre), with
left (+) angles scaled by --left-scale (default 1.0, off). 0.5 was tried on
2026-12-19 because the mount sits nearer the left wheel; it was turned off.
When the marker is not seen the last good angle is published again, so the
firmware holds it. If this node stops, the firmware sees no message for
500 ms and faults the angle.

Marker: DICT_4X4_50 id 1. Camera: USB "Web Camera", 1600x1200 MJPG.

CPU (2026-12-20): with Nav2 + RViz up this ran at ~10 Hz with gaps near the
firmware's 500 ms, and a start-up burst faulted the angle. So the marker is
searched in a crop around its last position (whole frame only when lost) and
the RViz view is 640x480 at 3 Hz. (A 1-frame V4L2 buffer halved the camera's
frame rate to 5 Hz: not used.)
Vehicle 1, 2026-12-19: roll centre -0.98, left end -16.07, right end +19.31 deg.
Vehicle 1, 2026-12-20: re-zeroed, roll centre -4.72 deg (wheels set straight by eye;
the old -0.98 read both ends ~9 deg to the left: hand-turned ends +0.42 / -0.20 rad).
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
    ap.add_argument('--centre-deg', type=float, default=-4.72,
                    help='marker roll with the wheels straight')
    ap.add_argument('--marker-id', type=int, default=1)
    ap.add_argument('--left-scale', type=float, default=1.0,
                    help='multiplier on left (+) angles')
    ap.add_argument('--view-hz', type=float, default=3.0,
                    help='rate of the annotated /steer_cam/image (0 = off)')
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

    def detect(gray, roi):
        """Marker corners in full-frame pixels, searching roi first."""
        if roi is not None:
            x0, y0, x1, y1 = roi
            corners, ids, _ = aruco.detectMarkers(
                gray[y0:y1, x0:x1], dictionary, parameters=params)
            if ids is not None and args.marker_id in ids.flatten():
                c = corners[list(ids.flatten()).index(args.marker_id)]
                return c + np.array([x0, y0], dtype=c.dtype)
        corners, ids, _ = aruco.detectMarkers(gray, dictionary, parameters=params)
        if ids is not None and args.marker_id in ids.flatten():
            return corners[list(ids.flatten()).index(args.marker_id)]
        return None

    def roi_around(c, shape):
        # The marker's box grown by its own size on every side: room for a
        # frame's worth of steering motion.
        x0, y0 = c[0].min(axis=0)
        x1, y1 = c[0].max(axis=0)
        m = max(x1 - x0, y1 - y0)
        h, w = shape[:2]
        return (int(max(0, x0 - m)), int(max(0, y0 - m)),
                int(min(w, x1 + m)), int(min(h, y1 + m)))

    cap = open_camera()
    if not cap.isOpened():
        raise SystemExit(f'cannot open camera {args.device}')

    steer = None  # last good angle, rad
    roi = None    # crop to search first
    last_frame = time.monotonic()
    last_view = 0.0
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
            c = detect(gray, roi)
            seen = c is not None
            roi = roi_around(c, gray.shape) if seen else None
            if seen:
                v = c[0][1] - c[0][0]
                roll = math.degrees(math.atan2(v[1], v[0]))
                steer = -math.radians(roll - args.centre_deg)
                if steer > 0.0:
                    steer *= args.left_scale
                roll_pub.publish(Float32(data=roll))
            if steer is not None:
                steer_pub.publish(Float32(data=steer))
            rclpy.spin_once(node, timeout_sec=0)

            now = time.monotonic()
            if args.view_hz <= 0 or now - last_view < 1.0 / args.view_hz:
                continue
            last_view = now
            if seen:
                aruco.drawDetectedMarkers(frame, [c], np.array([[args.marker_id]]))
            if seen:
                txt, col = f'steer {math.degrees(steer):+.1f} deg', (0, 255, 0)
            elif steer is not None:
                txt, col = f'NONE hold {math.degrees(steer):+.1f} deg', (0, 0, 255)
            else:
                txt, col = 'NONE (no angle yet)', (0, 0, 255)
            view = cv2.resize(frame, (640, 480), interpolation=cv2.INTER_AREA)
            cv2.putText(view, txt, (15, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.1, col, 2)
            msg = bridge.cv2_to_imgmsg(view, 'bgr8')
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = 'steer_cam'
            img_pub.publish(msg)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

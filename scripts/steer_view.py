#!/usr/bin/env python3
"""Live steering view for the bench: steering angle, setpoint, magnet status,
mode and faults, printed as a new line 10 times a second. Listens only. Ctrl+C to quit.

    scripts/steer_view.sh          # vehicle 1
    MITT_VEHICLE=2 scripts/steer_view.sh

Magnet status comes from the firmware diagnostic text on /mitt/dbw/event,
which is published every 5 s, so it lags; the age is shown next to it.
"""
import math, re, time, rclpy, rclpy.executors
from mitt_msgs.msg import DbwStatus
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
MODES = {0: 'ESTOP', 1: 'MANUAL_RC', 2: 'AUTO'}
FAULTS = [(1, '조향센서'), (2, '명령없음'), (4, '끝단'), (8, '스톨'), (16, 'RC끊김'), (32, '과전류')]
s = {'a': None, 'sp': 0.0, 'mode': None, 'f': 0, 'mag': '확인중', 'mag_t': None}
def on_status(m): s.update(a=m.steering_angle, sp=m.steering_setpoint, mode=m.mode, f=m.faults)
def on_event(m):
    r = re.search(r'raw (\d+)( \(bad\))?', m.data)
    if r: s.update(mag='불량(bad)' if r.group(2) else '정상', mag_t=time.time())
rclpy.init(); n = rclpy.create_node('steerview')
n.create_subscription(DbwStatus, '/mitt/dbw/status', on_status, qos_profile_sensor_data)
n.create_subscription(String, '/mitt/dbw/event', on_event, 10)
PERIOD = 0.1  # s between printed lines (10 per second)
t0 = time.time(); nxt = t0
try:
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.02)
        if s['a'] is None or time.time() < nxt: continue
        nxt += PERIOD
        f = [name for bit, name in FAULTS if s['f'] & bit]
        ang = f"{math.degrees(s['a']):+6.1f}°" + ('  (센서 fault: 값 멈춤)' if s['f'] & 1 else '')
        age = f"{time.time() - s['mag_t']:.0f}s 전" if s['mag_t'] else ''
        line = (f"{time.time() - t0:6.1f}s | 조향 {ang} | 목표 {math.degrees(s['sp']):+5.1f}° | 자석 {s['mag']} {age} | "
                f"{MODES.get(s['mode'], s['mode'])} | fault {', '.join(f) if f else '없음'}")
        print(line, flush=True)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    print()

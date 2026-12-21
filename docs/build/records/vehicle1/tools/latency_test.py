#!/usr/bin/env python3
"""
Joystick-to-wheel latency, gate "F710 gamepad to wheel-motion latency <= 100 ms
at p95" (docs/design/software.md 8). Listens only; publishes nothing.

WHEELS OFF THE GROUND. Run beside the usual stack and the joystick:

    scripts/drive.sh                                         # terminal 1
    ros2 launch mitt_control teleop.launch.py use_sim_time:=false \
      enable_turbo_button:=-1 scale_linear:=0.30 scale_linear_turbo:=0.30 \
      scale_angular:=0.10                                    # terminal 2
    (arm: 2D Pose Estimate in RViz, or
     ros2 service call /mitt_dbw/arm std_srvs/srv/Trigger)
    python3 latency_test.py --kind steer --events 20         # terminal 3
    python3 latency_test.py --kind drive --events 20

Hold the deadman (LB). Then, --events times: leave the stick centred for at
least 1 s, push it hard to one side, hold about 1 s, release. For --kind steer
use the steering stick (axis 3), for --kind drive the speed stick (axis 1).

For each push it times, on this laptop's clock:
    joy      /joy leaves the rest band            (t0: joy_node read the pad)
    cmd_vel  /cmd_vel_joy changes                 (teleop_twist_joy + relay)
    command  /mitt/dbw/command changes            (controller + mitt_hardware)
    setpoint DbwStatus.steering_setpoint changes  (Teensy received it; steer only)
    motion   the wheel moves: steer = DbwStatus.steering_angle (camera) moves
             more than --motion-rad; drive = DbwStatus.drive_ticks changes
and reports each segment and joy->motion with median, p95 and max.

Not measured: thumb to joy_node (the F710's radio and USB). Motion is seen
through the sensors, so it is quantised by them: one camera frame (about
70-100 ms) for steer, one encoder tick for drive.

Writes <out-dir>/latency_<kind>_<time>.yaml (summary), _events.csv (one row
per push) and _raw.csv (every message received).
"""
import argparse
import csv
import datetime
import math
import os
import pathlib
import threading
import time

import yaml

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parents[4]
WINDOW_S = 1.5   # look for each stage this long after the push
REST_S = 1.0     # stick must rest this long before a push counts
SEGMENTS = ['cmd_vel', 'command', 'setpoint', 'motion']


# ---------------------------------------------------------------- analysis
# raw: list of (t, topic, value). value is the quantity that should change:
#   joy -> the axis; cmd_vel -> angular.z (steer) or linear.x (drive);
#   command -> steering_angle or speed; setpoint -> steering_setpoint;
#   motion -> steering_angle (steer) or drive_ticks (drive).

def find_pushes(joy, push=0.5, rest=0.1, rest_s=REST_S, rise_s=0.3):
    """Times the axis leaves |a| <= rest, after resting there rest_s, on a push
    that reaches |a| >= push within rise_s. The time is the first sample out of
    the rest band, so a stick that passes 0.3 on its way to 1.0 still counts."""
    pushes, rest_since, cand = [], None, None
    for t, a in joy:
        if abs(a) <= rest:
            if rest_since is None:
                rest_since = t
            cand = None
            continue
        if rest_since is not None and t - rest_since >= rest_s:
            cand = t
        rest_since = None
        if cand is not None and abs(a) >= push and t - cand <= rise_s:
            pushes.append(cand)
            cand = None
    return pushes


def first_change(series, t0, eps, window=WINDOW_S):
    """First time after t0 the value differs from its last value at or before t0."""
    before = [v for t, v in series if t <= t0]
    if not before:
        return None
    base = before[-1]
    for t, v in series:
        if t0 < t <= t0 + window and abs(v - base) > eps:
            return t
    return None


def p95(xs):
    s = sorted(xs)
    return s[max(0, math.ceil(0.95 * len(s)) - 1)] if s else None


def stats(xs):
    xs = [x for x in xs if x is not None]
    if not xs:
        return None
    s = sorted(xs)
    mid = len(s) // 2
    med = s[mid] if len(s) % 2 else (s[mid - 1] + s[mid]) / 2
    return {'n': len(s), 'median_ms': round(med * 1e3, 1), 'p95_ms': round(p95(s) * 1e3, 1),
            'max_ms': round(s[-1] * 1e3, 1), 'min_ms': round(s[0] * 1e3, 1)}


def analyse(raw, kind, motion_rad=0.02):
    by = {k: [(t, v) for t, topic, v in raw if topic == k]
          for k in ['joy', 'cmd_vel', 'command', 'setpoint', 'motion']}
    eps = {'cmd_vel': 1e-4, 'command': 1e-4, 'setpoint': 1e-4,
           'motion': motion_rad if kind == 'steer' else 0.5}
    events = []
    for i, t0 in enumerate(find_pushes(by['joy']), 1):
        row = {'push': i, 't0': t0}
        for seg in SEGMENTS:
            if seg == 'setpoint' and kind == 'drive':
                row[seg] = None
                continue
            t = first_change(by[seg], t0, eps[seg])
            row[seg] = None if t is None else t - t0
        events.append(row)
    summary = {seg: stats([e[seg] for e in events]) for seg in SEGMENTS}
    return events, summary


def laptop():
    parts = []
    for f in ('sys_vendor', 'product_name'):
        try:
            parts.append(open(f'/sys/class/dmi/id/{f}').read().strip())
        except OSError:
            pass
    return ' '.join(parts)


# ---------------------------------------------------------------- ROS side

def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('--kind', choices=['steer', 'drive'], required=True)
    ap.add_argument('--events', type=int, default=20, help='pushes to collect')
    ap.add_argument('--axis', type=int, default=None,
                    help='joy axis (default 3 for steer, 1 for drive, as teleop.launch.py)')
    ap.add_argument('--motion-rad', type=float, default=0.02,
                    help='steer: camera angle change that counts as motion (0.02 rad = 1.1 deg)')
    ap.add_argument('--who', default='')
    ap.add_argument('--out-dir', type=pathlib.Path, default=HERE.parent / 'data')
    args = ap.parse_args()
    axis = args.axis if args.axis is not None else (3 if args.kind == 'steer' else 1)

    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import Joy
    from mitt_msgs.msg import DbwCommand, DbwStatus

    steer = args.kind == 'steer'
    raw, lock = [], threading.Lock()

    def add(topic, v):
        with lock:
            raw.append((time.monotonic(), topic, float(v)))

    class Listen(Node):
        def __init__(self):
            super().__init__('latency_test')
            self.create_subscription(Joy, '/joy', self.on_joy, 50)
            self.create_subscription(Twist, '/cmd_vel_joy', lambda m: add(
                'cmd_vel', m.angular.z if steer else m.linear.x), 50)
            self.create_subscription(DbwCommand, '/mitt/dbw/command', lambda m: add(
                'command', m.steering_angle if steer else m.speed), 50)
            self.create_subscription(DbwStatus, '/mitt/dbw/status', self.on_status,
                                     qos_profile_sensor_data)

        def on_joy(self, m):
            if axis < len(m.axes):
                add('joy', m.axes[axis])

        def on_status(self, m):
            if steer:
                add('setpoint', m.steering_setpoint)
                add('motion', m.steering_angle)
            else:
                add('motion', m.drive_ticks)

    rclpy.init()
    node = Listen()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    stick = 'steering stick (right, left-right)' if steer else 'speed stick (left, fore-aft)'
    print(f'\n>>> WHEELS OFF. Hold LB. {args.events} times: rest {REST_S:.0f} s, push the '
          f'{stick} hard, hold ~1 s, release. Ctrl-C to stop early.\n', flush=True)
    seen = 0
    try:
        while seen < args.events:
            time.sleep(0.2)
            with lock:
                joy = [(t, v) for t, k, v in raw if k == 'joy']
            n = len(find_pushes(joy))
            if n != seen:
                seen = n
                print(f'    push {seen}/{args.events}', flush=True)
        time.sleep(WINDOW_S + 0.2)
    except KeyboardInterrupt:
        print('\n>>> stopped early; analysing what was recorded', flush=True)
    finally:
        ex.shutdown()
        rclpy.try_shutdown()

    with lock:
        data = list(raw)
    events, summary = analyse(data, args.kind, args.motion_rad)
    e2e = summary['motion']
    result = {
        'gate': 'F710 gamepad to wheel-motion latency <= 100 ms at p95',
        'kind': args.kind,
        'date': datetime.datetime.now().isoformat(timespec='seconds'),
        'vehicle': os.environ.get('MITT_VEHICLE', ''),
        'git_commit': os.popen(f'git -C {REPO} rev-parse --short HEAD').read().strip(),
        'firmware': 'vehicle1_drive (ca982bc) - change this line if reflashed',
        'who': args.who,
        'laptop': laptop(),
        'condition': 'wheels off the ground; drive.sh + teleop.launch.py; joy axis '
                     f'{axis}; times are receipt times on this laptop',
        'not_measured': 'thumb to joy_node (F710 radio and USB)',
        'segments_from_joy': summary,
        'joy_to_motion_p95_ms': e2e['p95_ms'] if e2e else None,
        'pass': bool(e2e and e2e['p95_ms'] <= 100.0),
        'pushes_without_motion': sum(1 for e in events if e['motion'] is None),
    }
    args.out_dir.mkdir(parents=True, exist_ok=True)
    base = args.out_dir / f"latency_{args.kind}_{datetime.datetime.now():%Y%m%d_%H%M%S}"
    with open(f'{base}.yaml', 'w') as f:
        yaml.safe_dump(result, f, sort_keys=False, allow_unicode=True)
    with open(f'{base}_events.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['push'] + [f'{s}_ms' for s in SEGMENTS])
        for e in events:
            w.writerow([e['push']] + ['' if e[s] is None else f'{e[s] * 1e3:.1f}'
                                      for s in SEGMENTS])
    t0 = data[0][0] if data else 0.0
    with open(f'{base}_raw.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'topic', 'value'])
        for t, k, v in data:
            w.writerow([f'{t - t0:.4f}', k, v])
    print(yaml.safe_dump(result, sort_keys=False, allow_unicode=True))
    print(f'>>> wrote {base}.yaml, _events.csv, _raw.csv')


if __name__ == '__main__':
    main()

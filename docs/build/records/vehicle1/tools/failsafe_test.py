#!/usr/bin/env python3
"""
Failsafe and E-stop tests for vehicle 1 (build vehicle1_drive: laptop arm,
camera steering, no E-stop sense).

    stale   WHEELS OFF. The laptop stops commanding (failsafe row 1).
            Time from the last /mitt/dbw/command to ESTOP + FAULT_SETPOINT_STALE.
    usb     WHEELS OFF. The USB link is lost (failsafe row 2). The wheels turn
            at --speed (default 0.3 m/s); the operator UNPLUGS THE TEENSY USB and
            says whether the wheels stopped. The laptop cannot see the Teensy
            after the unplug, so the result is the operator's observation.
    coast   ON THE FLOOR. E-stop under motion (build step 7.5): three trials,
            straight, mid-left-turn, mid-right-turn. Only listens. Press Enter
            when the spotter presses the E-stop; the encoder gives the
            coast-down distance, and the tape-measured one is asked for.

stale and usb PUBLISH /mitt/dbw/command: run them with only the micro-ROS
agent and steer_cam.py up (failsafe_setup.sh), never beside drive.launch.py.
coast publishes nothing: run it beside the usual joystick driving.

    python3 failsafe_test.py stale --trials 3
    python3 failsafe_test.py usb
    python3 failsafe_test.py coast

Every run writes <out-dir>/failsafe_<test>_<time>.yaml (summary) and .csv
(every /mitt/dbw/status received). Times are receipt times on this laptop, so
they include the USB link and one status period (10 ms at 100 Hz).
"""
import argparse
import csv
import datetime
import os
import pathlib
import sys
import threading
import time

import yaml

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parents[4]
ODOM_YAML = REPO / 'config' / 'calibration' / 'odom.yaml'

MODE_ESTOP, MODE_MANUAL_RC, MODE_AUTONOMOUS = 0, 1, 2
MODE_NAMES = {0: 'ESTOP', 1: 'MANUAL_RC', 2: 'AUTONOMOUS'}
FAULT_SETPOINT_STALE = 2

LIMIT_S = 0.6        # firmware threshold 0.5 s + control tick + status period + USB
HOLD_S = 3.0         # armed and commanded before the cut
ESTOP_WAIT_S = 3.0   # how long to wait for ESTOP after the cut
STILL_S = 1.0        # no tick change for this long = stopped
COAST_CONDITIONS = ['straight', 'mid-left-turn', 'mid-right-turn']


# ---------------------------------------------------------------- analysis
# Rows are dicts: t, mode, faults, wheel_speed, drive_ticks, steering_angle,
# steering_setpoint. Pure functions, so they can be checked without ROS.

def first_estop_after(rows, t0, fault_bit):
    """First row after t0 in ESTOP; (row, fault_bit_set) or (None, False)."""
    for r in rows:
        if r['t'] > t0 and r['mode'] == MODE_ESTOP:
            return r, bool(r['faults'] & fault_bit)
    return None, False


def coast_from_rows(rows, t_mark, m_per_tick, still_s=STILL_S):
    """Coast-down after an E-stop marked at t_mark, from the drive encoder.

    Returns ticks, distance (m), speed at the mark (m/s, largest |wheel_speed|
    in the 0.5 s before it) and time from the mark to the last tick change.
    """
    before = [r for r in rows if r['t'] <= t_mark]
    after = [r for r in rows if r['t'] > t_mark]
    if not before or not after:
        return None
    ticks0 = before[-1]['drive_ticks']
    window = [abs(r['wheel_speed']) for r in before if r['t'] >= t_mark - 0.5]
    t_last_change = t_mark
    last = ticks0
    for r in after:
        if r['drive_ticks'] != last:
            last = r['drive_ticks']
            t_last_change = r['t']
    stopped = after[-1]['t'] - t_last_change >= still_s
    delta = abs(last - ticks0)
    return {
        'ticks': int(delta),
        'distance_m': round(delta * m_per_tick, 3),
        'speed_at_mark_mps': round(max(window), 3) if window else None,
        'time_to_stop_s': round(t_last_change - t_mark, 3),
        'stopped': stopped,
    }


def coast_auto(rows, t_end, m_per_tick, look_s=8.0, frac=0.8):
    """Coast-down found without a mark, for one person: Enter is pressed after
    the stop. The stop is the last tick change before t_end; the E-stop is taken
    as the last moment before it that the wheel still ran at frac of the top
    speed seen in the look_s before the stop. An estimate: the tape is the record.
    """
    win = [r for r in rows if t_end - look_s <= r['t'] <= t_end]
    if len(win) < 2:
        return None
    t_stop, last = None, win[0]['drive_ticks']
    for r in win[1:]:
        if r['drive_ticks'] != last:
            last = r['drive_ticks']
            t_stop = r['t']
    if t_stop is None:
        return {'ticks': 0, 'distance_m': 0.0, 'speed_at_mark_mps': None,
                'time_to_stop_s': None, 'stopped': True,
                'note': 'no encoder ticks in the window; use the tape'}
    pre = [r for r in win if r['t'] <= t_stop]
    vmax = max(abs(r['wheel_speed']) for r in pre)
    fast = [r for r in pre if abs(r['wheel_speed']) >= frac * vmax]
    t_mark = fast[-1]['t'] if fast else pre[0]['t']
    ticks0 = [r for r in pre if r['t'] <= t_mark][-1]['drive_ticks']
    delta = abs(last - ticks0)
    return {'ticks': int(delta), 'distance_m': round(delta * m_per_tick, 3),
            'speed_at_mark_mps': round(vmax, 3),
            'time_to_stop_s': round(t_stop - t_mark, 3), 'stopped': True,
            'estimated_mark': True}


def m_per_tick_from_config(path=ODOM_YAML, vehicle='vehicle1'):
    with open(path) as f:
        return float(yaml.safe_load(f)[vehicle]['rollout']['m_per_tick'])


# ---------------------------------------------------------------- ROS side

def make_node(publish):
    import rclpy  # noqa: F401  (imported here so the analysis runs without ROS)
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_srvs.srv import Trigger
    from mitt_msgs.msg import DbwCommand, DbwStatus

    class Bench(Node):

        def __init__(self):
            super().__init__('failsafe_test')
            self.lock = threading.Lock()
            self.rows = []
            self.create_subscription(DbwStatus, '/mitt/dbw/status', self.on_status,
                                     qos_profile_sensor_data)
            self.publishing = False
            self.speed = 0.0
            self.last_pub_t = None
            if publish:
                self.pub = self.create_publisher(DbwCommand, '/mitt/dbw/command', 10)
                self.create_timer(0.02, self.on_timer)  # 50 Hz
                self.arm = self.create_client(Trigger, '/mitt_dbw/arm')
            self.Cmd = DbwCommand
            self.Trigger = Trigger

        def on_status(self, m):
            row = {'t': time.monotonic(), 'mode': int(m.mode), 'faults': int(m.faults),
                   'wheel_speed': float(m.wheel_speed), 'drive_ticks': int(m.drive_ticks),
                   'steering_angle': float(m.steering_angle),
                   'steering_setpoint': float(m.steering_setpoint)}
            with self.lock:
                self.rows.append(row)

        def on_timer(self):
            if not self.publishing:
                return
            c = self.Cmd()
            c.stamp = self.get_clock().now().to_msg()
            c.steering_angle = 0.0
            c.speed = float(self.speed)
            self.pub.publish(c)
            self.last_pub_t = time.monotonic()

        def snapshot(self):
            with self.lock:
                return list(self.rows)

        def last(self):
            with self.lock:
                return self.rows[-1] if self.rows else None

    return Bench()


def wait_for(cond, timeout, step=0.02):
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        if cond():
            return True
        time.sleep(step)
    return False


def say(text):
    print(f'\n>>> {text}', flush=True)


def need_status(node):
    if not wait_for(lambda: node.last() is not None, 15.0):
        sys.exit('No /mitt/dbw/status in 15 s. Is failsafe_setup.sh (or the agent) '
                 'running, and MITT_VEHICLE=1 sourced in this terminal?')


def arm(node, timeout=30.0):
    """Zero command flowing, then /mitt_dbw/arm until the mode is AUTONOMOUS."""
    node.speed = 0.0
    node.publishing = True
    if not node.arm.wait_for_service(timeout_sec=10.0):
        sys.exit('/mitt_dbw/arm is not available (Teensy not joined?)')
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        time.sleep(0.5)  # firmware wants a fresh zero command and a still vehicle
        res = node.arm.call(node.Trigger.Request())
        if wait_for(lambda: node.last()['mode'] == MODE_AUTONOMOUS, 1.0):
            return True
        print(f'    arm refused: "{res.message}" (retrying)', flush=True)
    return False


def write_outputs(out_dir, test, summary, rows):
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    base = out_dir / f'failsafe_{test}_{stamp}'
    t0 = rows[0]['t'] if rows else 0.0
    with open(f'{base}.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'mode', 'faults', 'wheel_speed', 'drive_ticks',
                    'steering_angle', 'steering_setpoint'])
        for r in rows:
            w.writerow([f"{r['t'] - t0:.4f}", MODE_NAMES.get(r['mode'], r['mode']),
                        r['faults'], f"{r['wheel_speed']:.4f}", r['drive_ticks'],
                        f"{r['steering_angle']:.4f}", f"{r['steering_setpoint']:.4f}"])
    with open(f'{base}.yaml', 'w') as f:
        yaml.safe_dump(summary, f, sort_keys=False, allow_unicode=True)
    say(f'wrote {base}.yaml and {base}.csv')


def laptop():
    parts = []
    for f in ('sys_vendor', 'product_name'):
        try:
            parts.append(open(f'/sys/class/dmi/id/{f}').read().strip())
        except OSError:
            pass
    return ' '.join(parts)


def common_summary(test, args):
    return {
        'test': test,
        'vehicle': os.environ.get('MITT_VEHICLE', ''),
        'date': datetime.datetime.now().isoformat(timespec='seconds'),
        'git_commit': os.popen(f'git -C {REPO} rev-parse --short HEAD').read().strip(),
        'firmware': 'vehicle1_drive (ca982bc) - change this line if reflashed',
        'operator': args.who,
        'laptop': laptop(),
        'limit_s': LIMIT_S if test != 'coast' else None,
    }


def run_cut_test(node, args, test):
    """stale: stop publishing and time the fall to ESTOP."""
    fault_bit = FAULT_SETPOINT_STALE
    need_status(node)
    trials = []
    for i in range(1, args.trials + 1):
        say(f'{test} trial {i}/{args.trials}: arming (WHEELS OFF THE GROUND)')
        if not arm(node):
            sys.exit('Could not arm in 30 s. Check the E-stop is released.')
        node.speed = args.speed
        time.sleep(HOLD_S)
        if node.last()['mode'] != MODE_AUTONOMOUS:
            say('Dropped out of AUTONOMOUS before the cut; trial not counted.')
            continue
        node.publishing = False
        time.sleep(0.05)
        t_cut = node.last_pub_t
        wait_for(lambda: first_estop_after(node.snapshot(), t_cut, fault_bit)[0], ESTOP_WAIT_S)
        row, bit = first_estop_after(node.snapshot(), t_cut, fault_bit)
        if row is None:
            res = {'trial': i, 'estop': False, 'latency_s': None, 'pass': False}
        else:
            lat = row['t'] - t_cut
            res = {'trial': i, 'estop': True, 'latency_s': round(lat, 3),
                   'fault_bit_set': bit, 'faults': row['faults'],
                   'pass': bool(lat <= LIMIT_S and bit)}
        print(f'    {res}', flush=True)
        trials.append(res)
        time.sleep(2.0)
    node.publishing = False
    lats = [t['latency_s'] for t in trials if t['latency_s'] is not None]
    summary = common_summary(test, args)
    summary.update({
        'condition': 'wheels off the ground, steering commanded 0, '
                     f'speed {args.speed} m/s before the cut',
        'trials': trials,
        'latency_s': {'min': min(lats), 'max': max(lats),
                      'mean': round(sum(lats) / len(lats), 3)} if lats else None,
        'pass_all': bool(trials) and all(t['pass'] for t in trials),
    })
    return summary


def run_usb(node, args):
    need_status(node)
    speed = args.speed if args.speed > 0 else 0.3
    say('usb: arming (WHEELS OFF THE GROUND)')
    if not arm(node):
        sys.exit('Could not arm in 30 s. Check the E-stop is released.')
    node.speed = speed
    if not wait_for(lambda: abs(node.last()['wheel_speed']) > 0.05, 5.0):
        say('The encoder shows no wheel speed; check by eye that the wheels turn.')
    say('UNPLUG THE TEENSY USB NOW and watch the wheels.')
    if not wait_for(lambda: time.monotonic() - node.last()['t'] > 0.25, 60.0):
        node.publishing = False
        sys.exit('Status kept arriving for 60 s; was the Teensy USB unplugged?')
    node.publishing = False
    stopped = input('    Did the wheels stop? (y/n): ').strip().lower().startswith('y')
    secs = input('    About how long until they stopped, s (Enter = not judged): ').strip()
    summary = common_summary('usb', args)
    summary.update({
        'condition': f'wheels off the ground, {speed} m/s commanded, Teensy USB unplugged',
        'last_status_before_unplug': {k: v for k, v in node.last().items() if k != 't'},
        'wheels_stopped': stopped,
        'time_to_stop_s_by_eye': float(secs) if secs else None,
        'note': 'Observed by the operator; the laptop has no link to the Teensy after the '
                'unplug. The agent may need restarting (failsafe_setup.sh) afterwards.',
    })
    return summary


def run_coast(node, args):
    need_status(node)
    mpt = args.m_per_tick or m_per_tick_from_config()
    trials = []
    for i, cond in enumerate(args.conditions, 1):
        if args.alone:
            say(f'coast trial {i}/{len(args.conditions)}: {cond}. Drive at walking pace, '
                'press the E-stop as the front bumper crosses the tape line on the floor. '
                'Press Enter AFTER the vehicle has stopped.')
            input()
            res = coast_auto(node.snapshot(), time.monotonic(), mpt) or {}
        else:
            say(f'coast trial {i}/{len(args.conditions)}: {cond}. Drive at walking pace. '
                'Press Enter the moment the spotter presses the E-stop.')
            input()
            t_mark = time.monotonic()
            say('Waiting for the vehicle to stop...')
            wait_for(lambda: (coast_from_rows(node.snapshot(), t_mark, mpt) or {})
                     .get('stopped'), 15.0)
            res = coast_from_rows(node.snapshot(), t_mark, mpt) or {}
        print(f'    encoder: {res}', flush=True)
        tape = input('    Tape-measured coast-down distance in m (Enter = not measured): ')
        behavior = input('    Behavior (e.g. coasted straight, hand-steered easily): ')
        trials.append({'trial': i, 'condition': cond, 'encoder': res,
                       'tape_m': float(tape) if tape.strip() else None,
                       'behavior': behavior.strip()})
        input('    Reset the E-stop (sticks centred, hands off). Enter for the next trial.')
    summary = common_summary('coast', args)
    summary.update({
        'condition': ('on the floor, walking pace, one person driving and pressing the '
                      'E-stop at a tape line' if args.alone else
                      'on the floor, walking pace, spotter at the E-stop'),
        'm_per_tick': mpt,
        'note': ('E-stop moment estimated from the wheel speed (last moment at 80% of top '
                 'speed before the stop). ' if args.alone else
                 'The Enter mark is a human reaction after the press (about 0.2-0.3 s), '
                 'so the encoder distance can be short. ') +
                'The tape distance is the record.',
        'trials': trials,
    })
    return summary


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('test', choices=['stale', 'usb', 'coast'])
    ap.add_argument('--trials', type=int, default=3)
    ap.add_argument('--speed', type=float, default=0.0,
                    help='m/s commanded before the cut, wheels off (stale)')
    ap.add_argument('--conditions', nargs='+', default=COAST_CONDITIONS)
    ap.add_argument('--m-per-tick', type=float, default=None)
    ap.add_argument('--alone', action='store_true',
                    help='coast with one person: Enter after the stop, E-stop moment estimated')
    ap.add_argument('--who', default='', help='names of the people running it')
    ap.add_argument('--out-dir', type=pathlib.Path, default=HERE.parent / 'data')
    args = ap.parse_args()

    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    rclpy.init()
    node = make_node(publish=args.test != 'coast')
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    summary = None
    try:
        if args.test == 'coast':
            summary = run_coast(node, args)
        elif args.test == 'usb':
            summary = run_usb(node, args)
        else:
            summary = run_cut_test(node, args, args.test)
    except KeyboardInterrupt:
        say('Interrupted; writing what was recorded.')
    finally:
        node.publishing = False
        if summary is None:
            summary = common_summary(args.test, args)
            summary['aborted'] = True
        write_outputs(args.out_dir, args.test, summary, node.snapshot())
        ex.shutdown()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

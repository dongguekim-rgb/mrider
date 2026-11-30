# Copyright 2026 Jaerock Kwon
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Guided Stage 0 checks: the operator does one thing, the tool judges it.

    ros2 run mitt_bench dbw_sensor_check --ros-args -p out_dir:=docs/build/records/vehicle2
    ros2 run mitt_bench dbw_joy_check    --ros-args -p out_dir:=docs/build/records/vehicle2

dbw_sensor_check - Teensy + agent running, XT60 UNPLUGGED, vehicle in ESTOP.
  link     status >= 50 Hz, IMU >= 100 Hz
  imu      frame, unit quaternion, gravity on +z, nose-up -> +x, CCW -> +yaw rate
  steer    zero_steering, measure both locks against an angle gauge, write
           steer_rad_per_count, re-check left lock within 1 deg
  encoder  forward -> drive_ticks up, one turn = 36, push a known distance,
           write drive_m_per_tick
  fault    unplug the angle sensor -> FAULT_ENCODER and ESTOP
  then save_params (asked). Pick steps with -p steps:=imu,encoder

dbw_joy_check - joystick, teleop.launch.py, twist_mux.launch.py and
  cmd_vel_to_dbw running. No Teensy needed. Judges /mitt/dbw/command:
  50 Hz with no input, LB + stick -> speed / steering at full scale and with
  the right sign, LB released -> speed 0.

Each run writes bench_<sensor|joy>_v<N>_<time>.yaml in out_dir.
"""

import math
import threading
import time

from mitt_msgs.msg import DbwCommand, DbwStatus
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger

from .common import DEG, MODE_NAMES, STATUS_QOS, record_path, write_yaml

STEER_LIMIT = 0.3927
FAULT_ENCODER = 1


# --------------------------------------------------------------- plumbing
class Recorder:
    """Keeps (time, msg) for each topic so a step can look back over a window."""

    def __init__(self, keep_s=10.0):
        self.keep_s = keep_s
        self.lock = threading.Lock()
        self.data = {}

    def add(self, key, msg):
        t = time.monotonic()
        with self.lock:
            q = self.data.setdefault(key, [])
            q.append((t, msg))
            while q and q[0][0] < t - self.keep_s:
                q.pop(0)

    def since(self, key, t0):
        with self.lock:
            return [m for t, m in self.data.get(key, []) if t >= t0]

    def last(self, key):
        with self.lock:
            q = self.data.get(key, [])
            return q[-1][1] if q else None


class Check:
    """Spins a node in a background thread; the main thread talks to the operator."""

    def __init__(self, name, tool):
        rclpy.init()
        self.node = Node(name)
        self.out_dir = self.node.declare_parameter('out_dir', 'bench_records').value
        self.tool = tool
        self.rec = Recorder()
        self.results = {}
        self.exec = SingleThreadedExecutor()
        self.exec.add_node(self.node)
        threading.Thread(target=self.exec.spin, daemon=True).start()

    # -- operator
    @staticmethod
    def ask(text):
        return input(f'\n>>> {text}\n    [Enter] ')

    @staticmethod
    def ask_number(text):
        while True:
            try:
                return float(input(f'>>> {text} '))
            except ValueError:
                print('    a number, please')

    def verdict(self, key, ok, detail):
        self.results[key] = {'pass': bool(ok), 'detail': detail}
        print(f'    {"PASS" if ok else "FAIL"}  {key}: {detail}')
        return ok

    def wait(self, seconds):
        t0 = time.monotonic()
        time.sleep(seconds)
        return t0

    def rate(self, key, seconds):
        t0 = self.wait(seconds)
        return len(self.rec.since(key, t0)) / seconds

    # -- services
    def call(self, srv_type, name, request, timeout=5.0):
        cli = self.node.create_client(srv_type, name)
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{name} is not available - is the agent running?')
        fut = cli.call_async(request)
        t_end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < t_end:
            time.sleep(0.02)
        if not fut.done():
            raise RuntimeError(f'{name} did not answer within {timeout} s')
        return fut.result()

    def trigger(self, name):
        r = self.call(Trigger, name, Trigger.Request())
        return r.success, r.message

    def get_double(self, name):
        req = GetParameters.Request(names=[name])
        return self.call(GetParameters, '/mitt_dbw/get_parameters', req).values[0].double_value

    def set_double(self, name, value):
        p = Parameter(name=name, value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)))
        r = self.call(SetParameters, '/mitt_dbw/set_parameters',
                      SetParameters.Request(parameters=[p])).results[0]
        return r.successful, r.reason

    def finish(self, extra=None):
        passed = sum(1 for v in self.results.values() if v['pass'])
        print(f'\n{passed}/{len(self.results)} passed')
        path = record_path(self.out_dir, self.tool, 'yaml')
        write_yaml(path, {'tool': f'dbw_{self.tool}_check', 'results': self.results,
                          **(extra or {})})
        print(f'record: {path}')
        self.exec.shutdown()
        self.node.destroy_node()
        rclpy.try_shutdown()


def mean(xs):
    return sum(xs) / len(xs) if xs else float('nan')


# --------------------------------------------------------------- sensors
def steer_scale(current, gauge_left, gauge_right, seen_left, seen_right):
    """calibration.md 1.2 through the firmware's own scale: the reported angle is
    current * (raw - zero), so the right scale is current * true span / seen span."""
    if abs(seen_left - seen_right) < 1e-4:
        raise ValueError('the angle did not change between the locks')
    return current * (gauge_left - gauge_right) / (seen_left - seen_right)


class SensorCheck(Check):

    def __init__(self):
        super().__init__('dbw_sensor_check', 'sensor')
        n = self.node
        steps = n.declare_parameter('steps', 'link,imu,steer,encoder,fault').value
        self.steps = [s.strip() for s in steps.split(',') if s.strip()]
        self.distance = float(n.declare_parameter('distance_m', 5.0).value)
        self.counts_per_rev = int(n.declare_parameter('counts_per_rev', 36).value)
        n.create_subscription(DbwStatus, '/mitt/dbw/status',
                              lambda m: self.rec.add('status', m), STATUS_QOS)
        n.create_subscription(Imu, '/imu/data', lambda m: self.rec.add('imu', m), STATUS_QOS)
        self.changed = {}

    def status_mean(self, field, seconds=0.5):
        t0 = self.wait(seconds)
        return mean([getattr(m, field) for m in self.rec.since('status', t0)])

    def ticks(self):
        s = self.rec.last('status')
        if s is None:
            raise RuntimeError('no /mitt/dbw/status - is the agent running?')
        return s.drive_ticks

    def run(self):
        print('Stage 0 sensor check. XT60 UNPLUGGED, logic power on, agent running.')
        t_end = time.monotonic() + 5.0
        while self.rec.last('status') is None and time.monotonic() < t_end:
            time.sleep(0.1)
        if self.rec.last('status') is None:
            raise RuntimeError('no /mitt/dbw/status in 5 s - is the agent running, '
                               'and is this shell in the vehicle domain (setup_env.sh)?')
        for step in self.steps:
            getattr(self, f'step_{step}')()
        if self.changed and input('\n>>> save the new values to EEPROM? [y/N] ').lower() == 'y':
            ok, msg = self.trigger('/mitt_dbw/save_params')
            self.verdict('save_params', ok, msg or 'saved')
        self.finish({'written_params': self.changed})

    def step_link(self):
        print('\n== link')
        hz = self.rate('status', 3.0)
        self.verdict('status_hz', hz >= 50.0, f'{hz:.0f} Hz (>= 50)')
        hz = self.rate('imu', 3.0)
        self.verdict('imu_hz', hz >= 100.0, f'{hz:.0f} Hz (>= 100)')
        s = self.rec.last('status')
        if s is not None:
            print(f'    mode {MODE_NAMES.get(s.mode, s.mode)}, faults {s.faults}')

    def step_imu(self):
        print('\n== imu')
        self.ask('Vehicle level and still.')
        t0 = self.wait(2.0)
        ms = self.rec.since('imu', t0)
        if not self.verdict('imu_data', bool(ms), f'{len(ms)} messages in 2 s'):
            return
        m = ms[-1]
        self.verdict('imu_frame', m.header.frame_id == 'imu_link', m.header.frame_id)
        q = m.orientation
        norm = math.sqrt(q.x ** 2 + q.y ** 2 + q.z ** 2 + q.w ** 2)
        self.verdict('imu_quaternion', abs(norm - 1.0) < 0.02, f'|q| = {norm:.3f}')
        ax = mean([x.linear_acceleration.x for x in ms])
        ay = mean([x.linear_acceleration.y for x in ms])
        az = mean([x.linear_acceleration.z for x in ms])
        self.verdict('imu_gravity_z', abs(az - 9.81) < 1.0 and abs(ax) < 1.0 and abs(ay) < 1.0,
                     f'x {ax:+.2f}, y {ay:+.2f}, z {az:+.2f} m/s^2 (z ~ +9.8)')
        wz = mean([x.angular_velocity.z for x in ms])
        self.verdict('imu_still', abs(wz) < 0.02, f'yaw rate {wz:+.3f} rad/s at rest')

        self.ask('Lift the FRONT of the vehicle 10-20 cm and hold it, then press Enter.')
        t0 = self.wait(1.0)
        ax = mean([x.linear_acceleration.x for x in self.rec.since('imu', t0)])
        self.verdict('imu_forward_is_x', ax > 1.0, f'x {ax:+.2f} m/s^2 nose up (> +1)')

        self.ask('Put it down. Press Enter, then turn the vehicle LEFT (CCW from above) for 2 s.')
        t0 = self.wait(3.0)
        wz = max([x.angular_velocity.z for x in self.rec.since('imu', t0)] or [0.0])
        self.verdict('imu_left_is_plus_z', wz > 0.3, f'max yaw rate {wz:+.2f} rad/s (> +0.3)')

    def step_steer(self):
        print('\n== steering (AS5600). Vehicle must be in ESTOP.')
        self.ask('Wheels STRAIGHT.')
        ok, msg = self.trigger('/mitt_dbw/zero_steering')
        if not self.verdict('zero_steering', ok, msg or 'ok'):
            return
        a0 = self.status_mean('steering_angle')
        self.verdict('zero_reads_zero', abs(a0) < 1.0 * DEG, f'{a0 / DEG:+.2f} deg')

        cur = self.get_double('steer_rad_per_count')
        self.ask('Turn to FULL LEFT lock and hold.')
        seen_l = self.status_mean('steering_angle')
        g_l = abs(self.ask_number('angle gauge at LEFT lock, degrees:')) * DEG
        self.ask('Turn to FULL RIGHT lock and hold.')
        seen_r = self.status_mean('steering_angle')
        g_r = -abs(self.ask_number('angle gauge at RIGHT lock, degrees:')) * DEG
        print(f'    firmware saw left {seen_l / DEG:+.2f} deg, right {seen_r / DEG:+.2f} deg')
        try:
            new = steer_scale(cur, g_l, g_r, seen_l, seen_r)
        except ValueError as e:
            self.verdict('steer_scale', False, f'{e} - is the magnet on the shaft?')
            return
        ok, why = self.set_double('steer_rad_per_count', new)
        if not self.verdict('steer_scale', ok, f'{cur:.6g} -> {new:.6g} rad/count {why}'.strip()):
            return
        self.changed['steer_rad_per_count'] = new

        self.ask('Back to FULL LEFT lock and hold.')
        a = self.status_mean('steering_angle')
        self.verdict('left_lock_matches_gauge', abs(a - g_l) < 1.0 * DEG,
                     f'{a / DEG:+.2f} deg vs gauge {g_l / DEG:+.2f} (within 1, left = +)')

    def step_encoder(self):
        print('\n== drive encoder (Hall)')
        self.ask('Ready to roll a wheel FORWARD by hand. Press Enter, then roll it ~1/4 turn.')
        t0 = self.ticks()
        self.wait(3.0)
        d = self.ticks() - t0
        self.verdict('forward_counts_up', d > 0,
                     f'{d:+d} counts' + ('' if d > 0 else ' - swap the A and B wires'))

        self.ask('Mark the hub. Press Enter, then turn the wheel EXACTLY one turn forward. '
                 'Press Enter again when done.')
        t0 = self.ticks()
        input('    [Enter when one turn is done] ')
        self.wait(0.3)  # let the last status arrive
        d = self.ticks() - t0
        self.verdict('counts_per_rev', abs(d - self.counts_per_rev) <= 2,
                     f'{d} counts (expect {self.counts_per_rev})')

        self.ask(f'On the floor, wheels down. Press Enter, push the vehicle STRAIGHT '
                 f'{self.distance:g} m, then press Enter again.')
        t0 = self.ticks()
        input('    [Enter at the end mark] ')
        self.wait(0.3)  # let the last status arrive
        d = self.ticks() - t0
        if not self.verdict('distance_counts', d > 0, f'{d} counts over {self.distance:g} m'):
            return
        m_per_tick = self.distance / d
        ok, why = self.set_double('drive_m_per_tick', m_per_tick)
        if self.verdict('drive_m_per_tick', ok, f'{m_per_tick:.6g} m/count {why}'.strip()):
            self.changed['drive_m_per_tick'] = m_per_tick

    def step_fault(self):
        print('\n== angle sensor fault')
        self.ask('UNPLUG the angle sensor connector, then press Enter.')
        self.wait(1.0)
        s = self.rec.last('status')
        self.verdict('unplug_sets_fault',
                     s is not None and bool(s.faults & FAULT_ENCODER) and s.mode == 0,
                     'no status' if s is None else f'faults {s.faults}, mode {s.mode}')
        self.ask('Plug it back in, then press Enter.')
        self.wait(1.0)
        s = self.rec.last('status')
        self.verdict('replug_clears_fault', s is not None and not s.faults & FAULT_ENCODER,
                     'no status' if s is None else f'faults {s.faults}')


# --------------------------------------------------------------- joystick
class JoyCheck(Check):

    def __init__(self):
        super().__init__('dbw_joy_check', 'joy')
        self.max_speed = float(self.node.declare_parameter('max_speed', 0.5).value)
        self.node.create_subscription(DbwCommand, '/mitt/dbw/command',
                                      lambda m: self.rec.add('cmd', m), 10)

    def hold(self, text, seconds=1.0):
        self.ask(text + ' Hold it, then press Enter.')
        t0 = self.wait(seconds)
        return self.rec.since('cmd', t0)

    def run(self):
        print('Joystick check. teleop, twist_mux and cmd_vel_to_dbw running. Pad switch on X.')
        self.ask('Do NOT touch the pad.')
        hz = self.rate('cmd', 2.0)
        self.verdict('rate_without_input', hz >= 45.0, f'{hz:.0f} Hz (~50)')
        last = self.rec.last('cmd')
        self.verdict('idle_speed_zero', last is not None and last.speed == 0.0,
                     'no command' if last is None else f'speed {last.speed}')

        full = 0.9
        ms = self.hold('Hold LB and push the LEFT stick fully FORWARD.')
        v = max([m.speed for m in ms] or [0.0])
        self.verdict('forward_is_plus_speed', v >= full * self.max_speed,
                     f'speed {v:+.2f} m/s (expect +{self.max_speed:g})')
        ms = self.hold('Hold LB and push the RIGHT stick fully LEFT.')
        a = max([m.steering_angle for m in ms] or [0.0])
        self.verdict('left_is_plus_steer', a >= full * STEER_LIMIT,
                     f'steering {a:+.4f} rad (expect +{STEER_LIMIT})')
        ms = self.hold('Hold LB and push the RIGHT stick fully RIGHT.')
        a = min([m.steering_angle for m in ms] or [0.0])
        self.verdict('right_is_minus_steer', a <= -full * STEER_LIMIT,
                     f'steering {a:+.4f} rad (expect -{STEER_LIMIT})')
        ms = self.hold('Push the LEFT stick fully forward WITHOUT LB.')
        v = max([abs(m.speed) for m in ms] or [0.0])
        self.verdict('no_lb_no_motion', v == 0.0, f'speed {v:.2f} m/s (expect 0)')
        self.finish()


def _run(cls):
    c = cls()
    try:
        c.run()
    except (KeyboardInterrupt, EOFError):
        c.finish({'aborted': True})
    except RuntimeError as e:
        print(f'\nSTOPPED: {e}')
        c.finish({'aborted': str(e)})


def sensor_main():
    _run(SensorCheck)


def joy_main():
    _run(JoyCheck)

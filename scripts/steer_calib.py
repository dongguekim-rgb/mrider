#!/usr/bin/env python3
"""Steering zero from the two end stops, turned by hand. Run once after every
DBW firmware boot (the bench build auto-zeroes at boot and overrides EEPROM).

    scripts/steer_calib.sh
    MITT_VEHICLE=2 scripts/steer_calib.sh

Needs: micro-ROS agent running, DBW in ESTOP (joystick/teleop OFF).
Turn the wheel fully LEFT, let go, Enter; fully RIGHT, let go, Enter.
The zero is set at the LEFT:RIGHT = 1:2 point between the two ends (raw
counts), i.e. one third of the way from the left end. Not saved to EEPROM.
"""
import math, sys, time, rclpy
from rclpy.signals import SignalHandlerOptions
from mitt_msgs.msg import DbwStatus
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.qos import qos_profile_sensor_data

RATIO_LEFT, RATIO_RIGHT = 1, 2   # zero sits at left + span * 1/(1+2)
N_SAMPLES = 50                   # ~1 s of /mitt/dbw/status
MAX_SPREAD = 3                   # counts; more = wheel or magnet still moving

rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C -> KeyboardInterrupt, ROS stays up to restore
node = rclpy.create_node('steer_calib')
last = {'m': None}
samples = []
def on_status(m):
    last['m'] = m
    samples.append(m)
node.create_subscription(DbwStatus, '/mitt/dbw/status', on_status, qos_profile_sensor_data)
get_cli = node.create_client(GetParameters, '/mitt_dbw/get_parameters')
set_cli = node.create_client(SetParameters, '/mitt_dbw/set_parameters')


def call(cli, req, what):
    if not cli.wait_for_service(timeout_sec=5.0):
        raise RuntimeError(f'{what} 서비스 없음 (agent/DBW 확인)')
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    if fut.result() is None:
        raise RuntimeError(f'{what} 응답 없음')
    return fut.result()


def get_params(names):
    res = call(get_cli, GetParameters.Request(names=names), 'get_parameters')
    return {n: (v.integer_value if v.type == ParameterType.PARAMETER_INTEGER else v.double_value)
            for n, v in zip(names, res.values)}


def set_zero(counts):
    p = Parameter(name='steer_zero_counts',
                  value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=int(counts)))
    return call(set_cli, SetParameters.Request(parameters=[p]), 'set_parameters').results[0].successful


def wrap(c):
    c %= 4096
    return c - 4096 if c >= 2048 else c


def wait(sec):
    t_end = time.time() + sec
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.05)


def read_raw(k):
    """Raw counts at the current wheel position. Zero is -1 here (c0 = 0),
    so steering_angle = wrap(raw) * k."""
    samples.clear()
    t_end = time.time() + 5.0
    while len(samples) < N_SAMPLES and time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.05)
    if len(samples) < N_SAMPLES:
        return None, '상태 메시지가 안 들어옴'
    if any(m.faults & 1 for m in samples):
        return None, '센서 fault (자석/배선 확인)'
    raws = [round(m.steering_angle / k) % 4096 for m in samples]
    rel = [wrap(r - raws[0]) for r in raws]
    if max(rel) - min(rel) > MAX_SPREAD:
        return None, f'값이 흔들림 ({max(rel) - min(rel)} counts) - 끝에 붙인 채로 다시'
    return (raws[0] + round(sum(rel) / len(rel))) % 4096, None


def measure(k, label):
    while True:
        input(f'\n바퀴를 가장 {label}으로 끝까지 틀고 손 떼고 Enter... ')
        raw, err = read_raw(k)
        if raw is not None:
            print(f'  {label} 끝 raw = {raw}', flush=True)
            return raw
        print(f'  다시: {err}', flush=True)


old_zero = None
try:
    wait(1.0)
    if last['m'] is None:
        raise RuntimeError('/mitt/dbw/status 없음 (agent/DBW 확인)')
    if last['m'].mode != 0:
        raise RuntimeError('ESTOP 아님. 조이스틱/teleop 끄고 다시 실행')
    prm = get_params(['steer_zero_counts', 'steer_rad_per_count'])
    zero0, k = prm['steer_zero_counts'], prm['steer_rad_per_count']
    print(f'현재 영점 {zero0}, k = {k:.5f} rad/count', flush=True)
    if not set_zero(-1):
        raise RuntimeError('영점 해제 거부 (ESTOP/릴레이 확인)')
    old_zero = zero0
    wait(0.5)

    left = measure(k, '왼쪽')
    right = measure(k, '오른쪽')
    d = wrap(right - left)  # signed span, left -> right
    zero = round(left + d * RATIO_LEFT / (RATIO_LEFT + RATIO_RIGHT)) % 4096
    deg = lambda c: math.degrees(abs(c) * abs(k))
    if not set_zero(zero):
        raise RuntimeError('영점 설정 거부')
    old_zero = None
    print(f'\n영점 = {zero}  (왼쪽 {left} : 오른쪽 {right} 의 {RATIO_LEFT}:{RATIO_RIGHT} 지점, 폭 {abs(d)} counts)')
    print(f'왼쪽 끝 +{deg(wrap(left - zero)):.1f}°, 오른쪽 끝 -{deg(wrap(right - zero)):.1f}° (k 기준)')
    print('EEPROM 저장 안 함. 재부팅하면 다시 실행.')
except (KeyboardInterrupt, EOFError, RuntimeError) as e:
    print(f'\n실패: {e}' if isinstance(e, RuntimeError) else '\n중단')
finally:
    if old_zero is not None:
        try:
            ok = set_zero(old_zero)
        except RuntimeError:
            ok = False
        print(f'영점 원래대로 ({old_zero}): {"OK" if ok else "실패 - 수동 복구 필요"}')
    node.destroy_node()
    rclpy.try_shutdown()

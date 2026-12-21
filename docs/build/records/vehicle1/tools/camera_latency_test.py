#!/usr/bin/env python3
"""
Steering-camera latency on its own, for the joystick-latency gate: how much of
"joy -> steering motion" is the camera that sees the motion.

NOTHING ELSE MAY HOLD THE CAMERA: run it with drive.sh and failsafe_setup.sh
stopped. Car stationary, marker in view. No ROS needed.

    python3 camera_latency_test.py --who "name"            # 30 s

It opens the camera exactly as scripts/steer_cam.py does (same device, 1600x1200
MJPG, 30 fps requested, same ArUco settings, same search crop) and, per frame:

    interval        time between two V4L2 buffer timestamps (camera delivery)
    buffer_to_angle V4L2 buffer timestamp -> marker angle computed. The buffer
                    timestamp is when the driver received the frame
                    (CLOCK_MONOTONIC, same clock as time.monotonic()), so this
                    is USB transfer + JPEG decode + marker detection.
    read, detect    the two parts of buffer_to_angle that run in this process

Camera latency seen by the steering loop, from a wheel movement to the angle:
    sampling wait   the movement waits for the next frame: 0..interval,
                    on average interval / 2
    buffer_to_angle as above
    (+ publish to the Teensy and DbwStatus, a few ms, not in this test)

Not measured: exposure and the camera's own JPEG encoding, before the buffer
timestamp. The estimate is therefore a lower bound.

Writes <out-dir>/camera_latency_<time>.yaml (summary) and _frames.csv.
"""
import argparse
import csv
import datetime
import importlib.util
import math
import os
import pathlib
import statistics
import subprocess
import time

import cv2
import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parents[4]


def steer_cam_module():
    spec = importlib.util.spec_from_file_location('steer_cam', REPO / 'scripts' / 'steer_cam.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def stats(xs):
    if not xs:
        return None
    s = sorted(xs)
    return {'n': len(s), 'median_ms': round(statistics.median(s), 1),
            'p95_ms': round(s[min(len(s) - 1, math.ceil(0.95 * len(s)) - 1)], 1),
            'max_ms': round(s[-1], 1), 'min_ms': round(s[0], 1)}


def laptop():
    parts = []
    for f in ('sys_vendor', 'product_name'):
        try:
            parts.append(open(f'/sys/class/dmi/id/{f}').read().strip())
        except OSError:
            pass
    return ' '.join(parts)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('--duration', type=float, default=30.0, help='seconds to record')
    ap.add_argument('--who', default='')
    ap.add_argument('--out-dir', type=pathlib.Path, default=HERE.parent / 'data')
    args = ap.parse_args()

    busy = subprocess.run(['pgrep', '-af', 'scripts/steer_cam.py'],
                          capture_output=True, text=True).stdout.strip()
    if busy:
        raise SystemExit(f'steer_cam.py holds the camera; stop drive.sh / failsafe_setup.sh:\n{busy}')

    sc = steer_cam_module()
    device = os.path.realpath(sc.CAMERA)
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    params = aruco.DetectorParameters_create()
    params.adaptiveThreshConstant = 1  # as steer_cam.py
    marker_id = 1

    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1600)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1200)
    cap.set(cv2.CAP_PROP_FPS, 30)
    if not cap.isOpened():
        raise SystemExit(f'cannot open camera {device}')
    width, height = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    # The frame rate depends on these: exposure_dynamic_framerate=1 lets the
    # camera drop to 10 fps (2026-12-21); the camera comes back with 1 after
    # every USB re-enumeration.
    controls = subprocess.run(
        ['v4l2-ctl', '-d', device, '--get-ctrl',
         'exposure_dynamic_framerate,auto_exposure,exposure_time_absolute,gain'],
        capture_output=True, text=True).stdout.strip().splitlines()
    for _ in range(15):  # let exposure and the queue settle
        cap.read()

    print(f'>>> recording {args.duration:.0f} s from {device} ({width}x{height}); '
          'keep the car still', flush=True)
    rows = []
    roi = None
    prev_buf = None
    t_end = time.monotonic() + args.duration
    last_ok = time.monotonic()
    while time.monotonic() < t_end:
        t_read = time.monotonic()
        ok, frame = cap.read()
        t_got = time.monotonic()
        if not ok:
            if t_got - last_ok > 1.0:
                raise SystemExit('no frame for 1 s (camera USB dropped?): nothing written, '
                                 'check journalctl -k and run again')
            continue
        last_ok = t_got
        buf_ms = cap.get(cv2.CAP_PROP_POS_MSEC)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        c = None
        if roi is not None:
            x0, y0, x1, y1 = roi
            corners, ids, _ = aruco.detectMarkers(gray[y0:y1, x0:x1], dictionary, parameters=params)
            if ids is not None and marker_id in ids.flatten():
                c = corners[list(ids.flatten()).index(marker_id)] + np.array([x0, y0], dtype=np.float32)
        if c is None:
            corners, ids, _ = aruco.detectMarkers(gray, dictionary, parameters=params)
            if ids is not None and marker_id in ids.flatten():
                c = corners[list(ids.flatten()).index(marker_id)]
        t_angle = time.monotonic()
        roll = None
        if c is not None:
            q = c[0]
            v = q[1] - q[0]
            roll = math.degrees(math.atan2(v[1], v[0]))
            m = max(np.ptp(q[:, 0]), np.ptp(q[:, 1]))
            roi = (int(max(0, q[:, 0].min() - m)), int(max(0, q[:, 1].min() - m)),
                   int(min(width, q[:, 0].max() + m)), int(min(height, q[:, 1].max() + m)))
        else:
            roi = None
        age = t_angle * 1000.0 - buf_ms if buf_ms > 0 else None
        if age is not None and not 0.0 < age < 1000.0:
            age = None  # buffer clock is not CLOCK_MONOTONIC: do not use it
        rows.append({'t_s': t_angle, 'buffer_ms': buf_ms,
                     'interval_ms': (buf_ms - prev_buf) if (prev_buf and buf_ms > 0) else None,
                     'buffer_to_angle_ms': age,
                     'read_ms': (t_got - t_read) * 1000.0,
                     'detect_ms': (t_angle - t_got) * 1000.0,
                     'roll_deg': roll})
        prev_buf = buf_ms if buf_ms > 0 else prev_buf
    cap.release()

    intervals = [r['interval_ms'] for r in rows if r['interval_ms']]
    ages = [r['buffer_to_angle_ms'] for r in rows if r['buffer_to_angle_ms'] is not None]
    rolls = [r['roll_deg'] for r in rows if r['roll_deg'] is not None]
    seconds = rows[-1]['t_s'] - rows[0]['t_s'] if len(rows) > 1 else 0.0
    mean_interval = statistics.mean(intervals) if intervals else None
    age_med = statistics.median(ages) if ages else None
    result = {
        'test': 'steering camera latency (scripts/steer_cam.py pipeline), wheel movement -> angle',
        'date': datetime.datetime.now().isoformat(timespec='seconds'),
        'vehicle': os.environ.get('MITT_VEHICLE', '1'),
        'git_commit': os.popen(f'git -C {REPO} rev-parse --short HEAD').read().strip(),
        'who': args.who,
        'laptop': laptop(),
        'camera': {'device': sc.CAMERA, 'resolution': f'{width}x{height}', 'format': 'MJPG',
                   'fps_requested': 30, 'controls': controls},
        'condition': 'car still, marker in view, nothing else using the camera or the CPU '
                     'heavily (drive.sh stopped)',
        'frames': len(rows),
        'fps_delivered': round(len(rows) / seconds, 2) if seconds else None,
        'marker_seen': f"{len(rolls)}/{len(rows)}",
        'roll_noise_sd_deg': round(statistics.pstdev(rolls), 3) if len(rolls) > 1 else None,
        'interval': stats(intervals),
        'buffer_to_angle': stats(ages),
        'read': stats([r['read_ms'] for r in rows]),
        'detect': stats([r['detect_ms'] for r in rows]),
        'sampling_wait_mean_ms': round(mean_interval / 2.0, 1) if mean_interval else None,
        'camera_latency_estimate_ms': (round(mean_interval / 2.0 + age_med, 1)
                                       if mean_interval and age_med is not None else None),
        'estimate_is': 'mean sampling wait + median buffer_to_angle; lower bound, exposure and '
                       'in-camera JPEG encoding are before the buffer timestamp and not included',
    }
    if not ages:
        result['warning'] = 'no usable V4L2 buffer timestamps: buffer_to_angle not measured'
    args.out_dir.mkdir(parents=True, exist_ok=True)
    base = args.out_dir / f"camera_latency_{datetime.datetime.now():%Y%m%d_%H%M%S}"
    with open(f'{base}.yaml', 'w') as f:
        yaml.safe_dump(result, f, sort_keys=False, allow_unicode=True)
    t0 = rows[0]['t_s'] if rows else 0.0
    with open(f'{base}_frames.csv', 'w', newline='') as f:
        w = csv.writer(f)
        cols = ['interval_ms', 'buffer_to_angle_ms', 'read_ms', 'detect_ms', 'roll_deg']
        w.writerow(['t_s'] + cols)
        for r in rows:
            w.writerow([f"{r['t_s'] - t0:.4f}"] +
                       ['' if r[k] is None else f'{r[k]:.2f}' for k in cols])
    print(yaml.safe_dump(result, sort_keys=False, allow_unicode=True))
    print(f'>>> wrote {base}.yaml, _frames.csv')


if __name__ == '__main__':
    main()

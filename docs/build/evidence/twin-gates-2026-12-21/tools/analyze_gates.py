#!/usr/bin/env python3
"""Turn the logs of run_gates.sh into numbers and figures.

usage: analyze_gates.py <dir with straight_*.csv, fig8_*.csv> <dir with loop.csv> <outdir>
"""
import csv
import glob
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402
import yaml  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import make_loop_room as room  # noqa: E402

OPEN, SLAM, OUT = sys.argv[1:4]
os.makedirs(OUT, exist_ok=True)
lines = []


def say(s=''):
    print(s)
    lines.append(s)


def load(path):
    rows = list(csv.DictReader(open(path)))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def moving(d):
    """Rows from the first to the last non-zero speed command."""
    i = np.nonzero(d['cmd_v'])[0]
    return slice(i[0], len(d['t']))


def path_len(x, y):
    return float(np.sum(np.hypot(np.diff(x), np.diff(y))))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


say('Twin gates, vehicle 1 twin (sim.launch.py vehicle:=1), headless Gazebo. NOT the real vehicle.')
say()
say('1. Odometry, 20 m straight (gate: drift <= 2% of distance). 0.30 m/s, open floor.')
say('   run  true path  wheel odom  drift    EKF      drift    sideways (true)')
worst = 0.0
for f in sorted(glob.glob(os.path.join(OPEN, 'straight_*.csv'))):
    d = load(f)
    s = moving(d)
    t = path_len(d['true_x'][s], d['true_y'][s])
    o = path_len(d['odom_x'][s], d['odom_y'][s])
    e = path_len(d['ekf_x'][s], d['ekf_y'][s])
    c, sn = math.cos(d['true_yaw'][s][0]), math.sin(d['true_yaw'][s][0])
    side = -(d['true_x'][s][-1] - d['true_x'][s][0]) * sn + (d['true_y'][s][-1] - d['true_y'][s][0]) * c
    worst = max(worst, abs(o - t) / t, abs(e - t) / t)
    say(f'   {os.path.basename(f)[9]}    {t:7.3f} m  {o:7.3f} m  {100 * abs(o - t) / t:5.3f}%  '
        f'{e:7.3f} m  {100 * abs(e - t) / t:5.3f}%  {100 * side:+.1f} cm')
say(f'   worst drift {100 * worst:.3f}%')
say()

lap = 2 * math.pi * 2.21
say('2. Heading after a closed figure-8 (gate: <= 5 deg after 20 m). 0.30 m/s, open loop,')
say(f'   two circles of radius 2.21 m = {2 * lap:.1f} m commanded (a 20 m figure-8 needs r = 1.59 m,')
say('   tighter than vehicle 1 can turn, 2.10 m).')
say('   run  true path  heading error: wheel odom  EKF         position error at the end: wheel odom  EKF      end to start (true)')
worst = 0.0
worst_p = 0.0
worst_mid = 0.0
fig8 = None
for f in sorted(glob.glob(os.path.join(OPEN, 'fig8_*.csv'))):
    d = load(f)
    s = moving(d)
    fig8 = fig8 or (d, s)
    t = path_len(d['true_x'][s], d['true_y'][s])
    dt = np.unwrap(d['true_yaw'][s])
    do = np.unwrap(d['odom_yaw'][s])
    de = np.unwrap(d['ekf_yaw'][s])
    ho = math.degrees((do[-1] - do[0]) - (dt[-1] - dt[0]))
    he = math.degrees((de[-1] - de[0]) - (dt[-1] - dt[0]))
    gap = math.hypot(d['true_x'][s][-1] - d['true_x'][s][0], d['true_y'][s][-1] - d['true_y'][s][0])
    worst = max(worst, abs(ho), abs(he))
    po, pe = [math.hypot((d[k + '_x'][s][-1] - d[k + '_x'][s][0]) - (d['true_x'][s][-1] - d['true_x'][s][0]),
                         (d[k + '_y'][s][-1] - d[k + '_y'][s][0]) - (d['true_y'][s][-1] - d['true_y'][s][0]))
              for k in ('odom', 'ekf')]
    worst_p = max(worst_p, po, pe)
    mid = math.degrees(np.abs((do - do[0]) - (dt - dt[0])).max())
    worst_mid = max(worst_mid, mid)
    say(f'   {os.path.basename(f)[5]}    {t:7.3f} m  {ho:+24.3f} deg  {he:+.3f} deg  {po:36.2f} m  {pe:.2f} m  {gap:.2f} m')
say(f'   worst heading error {worst:.3f} deg. Worst position error {worst_p:.2f} m = {100 * worst_p / t:.1f}% of the path:')
say('   the heading closes, the position does not. The gate asks for heading only.')
say(f'   During the run the wheel-odometry heading is off by up to {worst_mid:.2f} deg; the left and right')
say('   circles cancel, so the end value hides it. The EKF here fuses the simulated IMU;')
say('   vehicle 1 has no IMU (imu:=false), so the wheel-odometry column is the one that applies to it.')
say()

d = load(os.path.join(SLAM, 'loop.csv'))
s = moving(d)
t = path_len(d['true_x'][s], d['true_y'][s])
ok = ~np.isnan(d['slam_x'])
# slam_toolbox starts its map frame at the twin's starting pose
sx = d['slam_x'] + room.START[0]
sy = d['slam_y'] + room.START[1]
err = np.hypot(sx - d['true_x'], sy - d['true_y'])[ok]
herr = np.degrees([wrap(a - b) for a, b in zip(d['slam_yaw'][ok], d['true_yaw'][ok])])
say('3. SLAM loop (gate: closes a >= 30 m loop, the same wall agrees within 10 cm).')
say('   slam_toolbox mapping from scratch in loop_room.sdf, once round the block, 0.30 m/s.')
say(f'   true path {t:.2f} m. The twin ends {math.hypot(d["true_x"][-1] - d["true_x"][s][0], d["true_y"][-1] - d["true_y"][s][0]):.2f} m past its start, on the same straight.')
say(f'   SLAM pose against the true pose over the run: median {100 * np.median(err):.1f} cm, '
    f'95% {100 * np.percentile(err, 95):.1f} cm, max {100 * err.max():.1f} cm, at the end {100 * err[-1]:.1f} cm')
say(f'   SLAM heading against the true heading: max {np.abs(herr).max():.2f} deg, at the end {herr[-1]:+.2f} deg')

meta = yaml.safe_load(open(os.path.join(SLAM, 'twin_slam_map.yaml')))
img = np.array(Image.open(os.path.join(SLAM, meta['image'])).convert('L'))
res = meta['resolution']
ox, oy = meta['origin'][:2]
rr, cc = np.nonzero(img < 100)
wx = ox + (cc + 0.5) * res + room.START[0]
wy = oy + (img.shape[0] - 1 - rr + 0.5) * res + room.START[1]
x0, x1, y0, y1 = room.OUTER
b0, b1, c0, c1 = room.BLOCK


def to_faces(x, y):
    """Distance from a point to the nearest wall face the LiDAR can see."""
    outer = min(abs(x - x0), abs(x - x1), abs(y - y0), abs(y - y1))
    dx = max(b0 - x, 0, x - b1)
    dy = max(c0 - y, 0, y - c1)
    block = math.hypot(dx, dy) if (dx or dy) else min(x - b0, b1 - x, y - c0, c1 - y)
    return min(outer, block)


dist = np.array([to_faces(x, y) for x, y in zip(wx, wy)])
say(f'   saved map: {img.shape[1]} x {img.shape[0]} cells, {res} m/cell, {len(dist)} occupied cells.')
say(f'   occupied cells against the true wall faces: median {100 * np.median(dist):.1f} cm, '
    f'95% {100 * np.percentile(dist, 95):.1f} cm, max {100 * dist.max():.1f} cm, '
    f'within 10 cm {100 * np.mean(dist <= 0.10):.1f}%')
say('   (a cell is 5 cm, so half a cell, 2.5 cm, is the floor of this number)')

open(os.path.join(OUT, 'summary.txt'), 'w').write('\n'.join(lines) + '\n')

fig, ax = plt.subplots(1, 2, figsize=(13, 5.2))
dd, ss = fig8
ax[0].plot(dd['true_x'][ss], dd['true_y'][ss], color='#002060', lw=2.4, label='true path (Gazebo)')
ax[0].plot(dd['odom_x'][ss], dd['odom_y'][ss], color='#E87722', lw=1.2, ls='--', label='wheel odometry')
ax[0].plot(dd['true_x'][ss][0], dd['true_y'][ss][0], 'o', color='#2E8B57', label='start')
ax[0].set_aspect('equal')
ax[0].set_title('Twin, figure-8 run 1: two circles of radius 2.21 m')
ax[0].set_xlabel('x (m)')
ax[0].set_ylabel('y (m)')
ax[0].legend(loc='upper right', fontsize=8)
ax[0].grid(alpha=0.3)
ext = [ox + room.START[0], ox + room.START[0] + img.shape[1] * res,
       oy + room.START[1], oy + room.START[1] + img.shape[0] * res]
ax[1].imshow(img, cmap='gray', extent=ext, vmin=0, vmax=255)
for cx, cy, sx_, sy_ in room.BOXES:
    ax[1].add_patch(plt.Rectangle((cx - sx_ / 2, cy - sy_ / 2), sx_, sy_, fill=False,
                                  ec='#DC291E', lw=1.0))
ax[1].plot(d['true_x'][s], d['true_y'][s], color='#002060', lw=2.0, label='true path (Gazebo)')
ax[1].plot(sx[ok], sy[ok], color='#E87722', lw=1.0, ls='--', label='SLAM pose (map -> base_link)')
ax[1].plot([], [], color='#DC291E', lw=1.0, label='true walls')
ax[1].set_title(f'Twin, SLAM loop: {t:.1f} m round the block, map saved at the end')
ax[1].set_xlabel('x (m)')
ax[1].set_ylabel('y (m)')
ax[1].legend(loc='upper center', bbox_to_anchor=(0.5, -0.13), ncol=3, fontsize=8)
fig.tight_layout()
fig.savefig(os.path.join(OUT, 'twin_gates.png'), dpi=130)

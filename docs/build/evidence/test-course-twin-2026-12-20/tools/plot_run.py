#!/usr/bin/env python3
"""Plot a run recorded by run_test_course.sh on the saved map, and print its numbers.

    python3 plot_run.py <run.pkl> <map.yaml> <outdir>
"""
import csv
import pickle
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image

run, map_yaml, out = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3])
d = pickle.load(open(run, 'rb'))
meta = yaml.safe_load(map_yaml.read_text())
img = np.array(Image.open(map_yaml.parent / meta['image']))
res, (ox, oy) = meta['resolution'], meta['origin'][:2]
h, w = img.shape
extent = [ox, ox + w * res, oy, oy + h * res]

pose = np.array(d['pose'])            # t, x, y, yaw in the map frame
cmd = np.array(d['cmd'])              # t, v, w
goals = []
for t, x, y in d['goal']:
    if not goals or (goals[-1][1], goals[-1][2]) != (x, y):
        goals.append((t, x, y))

with open(out / 'pose.csv', 'w', newline='') as f:
    csv.writer(f).writerows([['t_s', 'x_m', 'y_m', 'yaw_rad']] + pose.round(4).tolist())
with open(out / 'cmd_vel.csv', 'w', newline='') as f:
    csv.writer(f).writerows([['t_s', 'v_mps', 'w_radps']] + cmd.round(4).tolist())

occ = np.argwhere(img == 0)
wall_xy = np.c_[ox + (occ[:, 1] + 0.5) * res, oy + (h - occ[:, 0] - 0.5) * res]
step = np.hypot(np.diff(pose[:, 1]), np.diff(pose[:, 2]))
lines = [f'pose samples {len(pose)}, {pose[-1, 0] - pose[0, 0]:.1f} s of sim time',
         f'start ({pose[0, 1]:.2f}, {pose[0, 2]:.2f}) m',
         f'distance travelled {step.sum():.2f} m',
         f'closest approach of base_link to a wall cell {min(np.hypot(*(wall_xy - p).T).min() for p in pose[::5, 1:3]):.2f} m',
         f'commanded speed: max forward {cmd[:, 1].max():.2f} m/s, max reverse {cmd[:, 1].min():.2f} m/s, '
         f'{np.mean(cmd[:, 1] < -0.01) * 100:.0f}% of commands in reverse']
bounds = [g[0] for g in goals] + [pose[-1, 0] + 1]
for i, (t, x, y) in enumerate(goals):
    seg = pose[(pose[:, 0] >= t) & (pose[:, 0] < bounds[i + 1])]
    c = cmd[(cmd[:, 0] >= t) & (cmd[:, 0] < bounds[i + 1])]
    end = seg[-1]
    lines.append(f'goal {i + 1} ({x:.1f}, {y:.1f}): stopped at ({end[1]:.2f}, {end[2]:.2f}), '
                 f'{np.hypot(end[1] - x, end[2] - y):.2f} m from the goal, '
                 f'moved {np.hypot(np.diff(seg[:, 1]), np.diff(seg[:, 2])).sum():.2f} m, '
                 f'{np.mean(c[:, 1] < -0.01) * 100:.0f}% of commands in reverse')
(out / 'summary.txt').write_text('\n'.join(lines) + '\n')
print('\n'.join(lines))

fig, ax = plt.subplots(figsize=(9, 5.4))
ax.imshow(img, cmap='gray', vmin=0, vmax=255, extent=extent, interpolation='nearest')
colors = ['#1f77b4', '#d62728']
for i, (t, x, y) in enumerate(goals):
    seg = pose[(pose[:, 0] >= t) & (pose[:, 0] < bounds[i + 1])]
    ax.plot(seg[:, 1], seg[:, 2], color=colors[i % 2], linewidth=2.2,
            label=f'goal {i + 1}: path of the twin')
    ax.plot(x, y, marker='*', markersize=16, color=colors[i % 2], markeredgecolor='black',
            linestyle='none')
    ax.annotate(f'goal {i + 1}', (x, y), textcoords='offset points', xytext=(8, 8), fontsize=10)
ax.plot(pose[0, 1], pose[0, 2], marker='o', markersize=9, color='#2ca02c', markeredgecolor='black',
        linestyle='none', label='start')
ax.set_xlim(-3.5, 6.5)
ax.set_ylim(-4.2, 3.2)
ax.set_xlabel('x (m), map frame')
ax.set_ylabel('y (m), map frame')
ax.set_title('Twin of vehicle 1 in test_course.sdf, localized on the real map')
ax.legend(loc='upper right', fontsize=9, framealpha=0.95)
fig.tight_layout()
fig.savefig(out / 'twin_test_course.png', dpi=130)

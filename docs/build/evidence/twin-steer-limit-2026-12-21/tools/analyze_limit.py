#!/usr/bin/env python3
"""Numbers from run_limit.sh. usage: analyze_limit.py <label>=<dir> [<label>=<dir> ...]"""
import csv
import math
import pickle
import sys

import numpy as np

LIMIT = math.atan(0.533 / 2.10)   # what the measured turning radius implies, rad


def circle(x, y):
    a = np.c_[2 * x, 2 * y, np.ones(len(x))]
    cx, cy, c = np.linalg.lstsq(a, x * x + y * y, rcond=None)[0]
    return math.sqrt(c + cx * cx + cy * cy)


def lock(path):
    rows = list(csv.DictReader(open(path)))
    d = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}
    t = d['t'] - d['t'][0]
    out = []
    for name, a, b in (('left', 15, 50), ('right', 65, 100)):
        m = (t > a) & (t < b)
        inner = d['steer_left'][m] if name == 'left' else d['steer_right'][m]
        outer = d['steer_right'][m] if name == 'left' else d['steer_left'][m]
        out.append((name, circle(d['true_x'][m], d['true_y'][m]),
                    math.degrees(np.mean(np.abs(inner))), math.degrees(np.mean(np.abs(outer)))))
    return out


def run(path, goals):
    d = pickle.load(open(path, 'rb'))
    p = np.array(d['pose'])
    dist = float(np.sum(np.hypot(np.diff(p[:, 1]), np.diff(p[:, 2]))))
    # (time, left joint, right joint): the larger of the two is the inner wheel
    st = np.array([(s[0], max(abs(s[1]), abs(s[2]))) for s in d['steer']])
    return p, dist, st, d


for arg in sys.argv[1:]:
    label, root = arg.split('=')
    print(f'== steering limit {label}')
    for name, r, inner, outer in lock(f'{root}/lock.csv'):
        print(f'   full lock {name:5s}: true radius of base_link {r:.2f} m, '
              f'inner wheel {inner:.1f} deg, outer wheel {outer:.1f} deg')
    for what in ('depot', 'course'):
        p, dist, st, d = run(f'{root}/{what}/run.pkl', None)
        t = p[:, 0] - p[0, 0]
        ang = np.abs(st[:, 1]) if len(st) else np.zeros(0)
        ts = st[:, 0] if len(st) else np.zeros(0)
        dt = np.median(np.diff(ts)) if len(ts) > 1 else 0.0
        steering = ang > math.radians(1.0)
        over = ang > LIMIT + math.radians(0.2)
        print(f'   {what:6s}: path {dist:.2f} m in {t[-1]:.0f} s of recording, end ({p[-1, 1]:.2f}, {p[-1, 2]:.2f}); '
              f'steering {steering.sum() * dt:.1f} s, of which above 14.2 deg {over.sum() * dt:.1f} s, '
              f'largest angle {math.degrees(ang.max()) if len(ang) else float("nan"):.1f} deg')
        print('           ' + ' | '.join(ln.strip() for ln in open(f'{root}/{what}/goals.txt')))

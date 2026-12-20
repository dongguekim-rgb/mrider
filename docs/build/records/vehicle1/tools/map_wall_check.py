#!/usr/bin/env python3
"""Wall thickness on a saved occupancy map: is a re-observed wall drawn once or twice?

    python3 map_wall_check.py config/maps/test_course_20261219_202702.yaml out.png

For each straight wall listed in WALLS (picked by eye on this map), every map
column across the wall is read and the extent of occupied cells around the wall
line is taken as the wall's thickness there. A wall seen once is 1-2 cells
thick; a wall drawn twice by a drifted pose shows as a wider extent.
Resolution limits the reading to one cell (0.05 m on this map).
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image

# name: (orientation, x0, x1, y0, y1) in map cells, image coordinates
WALLS = {
    'A bottom wall, right': ('H', 219, 291, 160, 172),
    'B bottom wall, left': ('H', 142, 190, 160, 176),
    'C top wall, left': ('H', 147, 176, 44, 56),
    'D top wall, right': ('H', 253, 267, 78, 88),
    'E left wall': ('V', 168, 182, 50, 72),
}
REACH = 4  # cells either side of the wall line that still count as this wall


def thickness(occ):
    """Occupied extent per column, following the wall line along the segment."""
    out = []
    line = int(np.argmax(occ.sum(axis=1)))
    for c in range(occ.shape[1]):
        rows = np.where(occ[:, c])[0]
        rows = rows[np.abs(rows - line) <= REACH]
        if len(rows):
            out.append(int(rows.max() - rows.min() + 1))
            line = int(round(np.median(rows)))
    return np.array(out)


def main():
    meta_path = Path(sys.argv[1])
    meta = yaml.safe_load(meta_path.read_text())
    res = meta['resolution']
    img = np.array(Image.open(meta_path.parent / meta['image']))
    occ = img == 0
    free = img == 254
    ys, xs = np.where(free)
    print(f'map {img.shape[1]} x {img.shape[0]} cells, {res} m/cell')
    print(f'free space: {free.sum() * res * res:.1f} m2, '
          f'bounding box {(xs.max() - xs.min() + 1) * res:.2f} x {(ys.max() - ys.min() + 1) * res:.2f} m')

    fig, (ax_map, ax_hist) = plt.subplots(1, 2, figsize=(12, 4.6), gridspec_kw={'width_ratios': [1.7, 1]})
    ax_map.imshow(img, cmap='gray', vmin=0, vmax=255, interpolation='nearest')
    everything = []
    for name, (o, x0, x1, y0, y1) in WALLS.items():
        sub = occ[y0:y1 + 1, x0:x1 + 1]
        t = thickness(sub.T if o == 'V' else sub)
        everything.append(t)
        length = (x1 - x0 + 1 if o == 'H' else y1 - y0 + 1) * res
        print(f'{name}: {length:.2f} m, {len(t)} columns, '
              f'1 cell {np.sum(t == 1)}, 2 cells {np.sum(t == 2)}, 3 cells {np.sum(t == 3)}, '
              f'4+ cells {np.sum(t >= 4)}, median {np.median(t) * res * 100:.0f} cm, '
              f'mean {t.mean() * res * 100:.1f} cm')
        ax_map.add_patch(plt.Rectangle((x0 - 0.5, y0 - 0.5), x1 - x0 + 1, y1 - y0 + 1,
                                       fill=False, edgecolor='#d62728', linewidth=1.2))
        ax_map.text(x0, y0 - 2, name.split()[0], color='#d62728', fontsize=11, fontweight='bold')
    t = np.concatenate(everything)
    print(f'all walls: {len(t)} columns, {len(t) * res:.2f} m. '
          f'<= 2 cells ({2 * res * 100:.0f} cm): {np.mean(t <= 2) * 100:.0f}%, '
          f'3 cells: {np.mean(t == 3) * 100:.0f}%, 4+ cells: {np.mean(t >= 4) * 100:.0f}%, '
          f'median {np.median(t) * res * 100:.0f} cm')
    ax_map.set_xlim(120, 310)
    ax_map.set_ylim(190, 30)
    ax_map.set_title(f'{meta["image"]} ({res} m/cell), walls measured')
    ax_map.set_xlabel('cell')
    ax_map.set_ylabel('cell')
    bins = np.arange(1, t.max() + 2) - 0.5
    ax_hist.hist(t * res * 100, bins=bins * res * 100, color='#1f77b4', edgecolor='white')
    ax_hist.axvline(10, color='#d62728', linestyle='--', linewidth=1)
    ax_hist.text(10.6, ax_hist.get_ylim()[1] * 0.92, '10 cm', color='#d62728')
    ax_hist.set_xlabel('wall thickness across the wall (cm)')
    ax_hist.set_ylabel('map columns')
    ax_hist.set_title(f'{len(t)} columns on {len(WALLS)} walls')
    for side in ('top', 'right'):
        ax_hist.spines[side].set_visible(False)
    fig.tight_layout()
    fig.savefig(sys.argv[2], dpi=130)


if __name__ == '__main__':
    main()

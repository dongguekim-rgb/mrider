#!/usr/bin/env python3
"""Remove isolated occupied specks from a saved occupancy map (post-processing).

A speck is a connected group of occupied cells (8-connected) that is
  - small:      at most --max-cells cells,
  - in the open: at least --min-free of the cells around it are free
                 (a wall fragment borders unknown space, a speck does not),
  - alone:      farther than --keep-dist cells from any larger group.
Specks become free. Walls, wall fragments and anything bigger stay.

Writes <name>_clean.pgm/.yaml next to the input (the original is kept), so
drive.launch.py - which loads the newest *.yaml in config/maps - picks it up.

    scripts/clean_map.py config/maps/test_course_20261219_202702.yaml
    scripts/clean_map.py MAP.yaml --max-cells 4 --dry-run
"""
import argparse
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage
import yaml

FREE, UNKNOWN, OCCUPIED = 254, 205, 0     # map_saver trinary values


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('map_yaml')
    ap.add_argument('--max-cells', type=int, default=4, help='largest speck, in cells')
    ap.add_argument('--min-free', type=float, default=0.6,
                    help='share of free cells in the 1-cell ring around a speck')
    ap.add_argument('--keep-dist', type=int, default=2,
                    help='keep specks this close (cells) to a larger group')
    ap.add_argument('--dry-run', action='store_true')
    args = ap.parse_args()

    src = Path(args.map_yaml)
    meta = yaml.safe_load(src.read_text())
    pgm = src.parent / meta['image']
    im = np.array(Image.open(pgm))
    if meta.get('mode', 'trinary') != 'trinary' or meta.get('negate', 0):
        raise SystemExit('only trinary, non-negated maps (map_saver default) are handled')
    occ = im < 128
    labels, n = ndimage.label(occ, structure=np.ones((3, 3)))
    sizes = np.bincount(labels.ravel())
    small = np.zeros(n + 1, bool)
    small[1:] = sizes[1:] <= args.max_cells
    big_mask = occ & ~small[labels]
    near_big = ndimage.binary_dilation(big_mask, iterations=args.keep_dist) \
        if big_mask.any() else np.zeros_like(occ)

    out = im.copy()
    removed = kept = 0
    for k in np.flatnonzero(small):
        cells = labels == k
        ring = ndimage.binary_dilation(cells, structure=np.ones((3, 3))) & ~cells
        free_share = np.mean(im[ring] == FREE) if ring.any() else 0.0
        if free_share >= args.min_free and not (near_big & cells).any():
            out[cells] = FREE
            removed += 1
        else:
            kept += 1
    res = meta['resolution']
    print(f'{pgm.name}: {n} occupied groups, {int(occ.sum())} cells; '
          f'{int(small.sum())} small (<= {args.max_cells} cells = '
          f'{args.max_cells * res * res * 1e4:.0f} cm^2): removed {removed}, kept {kept} '
          f'(next to walls or unknown)')
    if args.dry_run:
        return
    dst_pgm = src.parent / f'{src.stem}_clean.pgm'
    dst_yaml = src.parent / f'{src.stem}_clean.yaml'
    Image.fromarray(out).save(dst_pgm)
    meta['image'] = dst_pgm.name
    dst_yaml.write_text(yaml.safe_dump(meta, sort_keys=False))
    print(f'wrote {dst_yaml} and {dst_pgm.name}')


if __name__ == '__main__':
    main()

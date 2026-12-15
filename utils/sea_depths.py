#!/usr/bin/env python3
"""Price a sea's colour ramp against its own bathymetry (#1584).

The game clamps a Flat sea to sea_level, so the depth under the water never reaches
the colour. This reads it back off the map file and answers the two questions a
shipped value has to be chosen against: how deep is this ocean, and which ramp
scale spans it without brightening or darkening the planet.

    utils/sea_depths.py res/heightmaps/earth/earth_hm.i16
    utils/sea_depths.py res/heightmaps/earth/earth_hm.i16 --ramp 0.45 3500 7000 14000

WHAT IT IS BLIND TO: the map, not the render. It cannot say what a camera resolves
-- the map's own texel pitch (14.8 km for Earth) is coarser than the ~40 km of water
a camera 120 m up sees, so a ramp this table likes is an ORBITAL cue. Pair it with
utils/terrain_look.py at both altitudes before shipping a number. It also takes
"depth" as map metres below the file's 0 datum, which is wrong for below-sea-level
land (#757, #755): there is no land/water mask in the file.
"""
import argparse
import numpy as np


def load(path):
    """int16 metres, row-major row 0 = north, behind a u32 magic/w/h/fmt header."""
    hdr = np.fromfile(path, dtype=np.uint32, count=4)
    if hdr.size < 4:
        raise SystemExit(f'{path}: too small to carry a header')
    w, h = int(hdr[1]), int(hdr[2])
    m = np.fromfile(path, dtype=np.int16, offset=16)
    if m.size != w * h:
        raise SystemExit(f'{path}: header says {w}x{h} = {w*h} texels, '
                         f'file holds {m.size}')
    return w, h, m.astype(float)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('heightmap')
    ap.add_argument('--sea-color', default='0,0.18,0.5',
                    help='surface.sea_color as r,g,b (default: Earth)')
    ap.add_argument('--ramp', type=float, default=0.45,
                    help='the shipped gain on the centred ramp')
    ap.add_argument('shelves', nargs='*', type=float,
                    default=[1500, 3500, 7000, 14000],
                    help='DEPTH_M values to price (the ramp bottoms out here)')
    ns = ap.parse_args()

    w, h, m = load(ns.heightmap)
    sea = m[m <= 0.0]
    if sea.size == 0:
        print(f'{ns.heightmap}: {w}x{h}, nothing below the datum -- no sea to tint')
        return 0
    depth = -sea
    print(f'{ns.heightmap}: {w}x{h}; sea {sea.size} texels = '
          f'{100.0*sea.size/m.size:.1f}% of the map')
    print(f'  depth [m] mean {depth.mean():7.0f}  median {np.median(depth):7.0f}'
          f'  max {depth.max():7.0f}')
    # One body radius is enough to state the scale, and the caveat says it: this is
    # the map's grid, not a per-body distance.
    print('  texel pitch ~%.1f km per row, so a ramp cannot resolve below that'
          ' scale' % (np.pi / 180.0 * (180.0 / (h - 1)) * 6371000.0 / 1000.0))
    # [lo, hi): a texel exactly AT the datum is the ramp's brightest point, so an
    # exclusive lower edge would drop the coastline from the shallowest band.
    edges = [0, 50, 200, 500, 1000, 2000, 4000, None]
    for lo, hi in zip(edges, edges[1:]):
        band = ((depth >= lo) & (depth < hi)).sum() if hi is not None \
            else (depth >= lo).sum()
        print('    %6d..%-6s %6.2f%% of sea' % (lo, 'inf' if hi is None else str(hi),
                                                100.0 * band / sea.size))

    sc = np.array([float(x) for x in ns.sea_color.split(',')])
    lw = np.array([0.299, 0.587, 0.114])
    base = sc @ lw
    print(f'\n  centred ramp, gain {ns.ramp}; sea_color {sc.tolist()}'
          f' luma {base:.4f}')
    print('    shelf  mean k   luma      sd   pinned deep')
    for shelf in ns.shelves:
        k = 1 - 2 * np.clip(depth / shelf, 0, 1)
        lum = (sc * (1 + ns.ramp * k)[:, None]) @ lw
        print('    %6.0f %+7.3f  %.4f  %.4f   %5.1f%%'
              % (shelf, k.mean(), lum.mean(), lum.std(),
                 100.0 * (depth >= shelf).mean()))
    print('\n  The shelf that holds the mean sits its MIDPOINT at the sea\'s mean'
          ' depth,\n  i.e. about twice it (Earth: 2x3403 -> 7000). Under that the'
          ' ramp saturates\n  and the planet darkens; over it the spread collapses'
          ' and the planet brightens.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

#!/usr/bin/env python3
"""A mapped body's land hypsometry against where its palette puts its stops.

The palette keys on tt = (h - sea) / max_height, so a stop at 0.12 lands at
0.12 * max_height metres. This reads the committed map and bills how much of the
land sits inside each stop span -- which is how a palette authored as even
fractions of the tallest mountain ends up painting half the planet one colour
(#1599). Read-only; no game boot.

max_height is the ENGINE's, not the map's peak: src/terrain.h takes
max(1, (authoredPeak() - sea_level) * 1.05) and authoredPeak() adds the authored
residual and near-field band to the map's peak. Confirm with
`./osp --system S --terrain-audit | grep peak=`: the peak column is authoredPeak.
"""
import json
import struct
import sys

import numpy as np

PATH = sys.argv[1] if len(sys.argv) > 1 else "res/heightmaps/earth/earth_hm.i16"
SYS = sys.argv[2] if len(sys.argv) > 2 else "res/systems/solar_system.json"
BODY = sys.argv[3] if len(sys.argv) > 3 else "Earth"

with open(PATH, "rb") as fh:
    magic, w, h, fmt = struct.unpack("<4sIII", fh.read(16))
    assert magic == b"HM16" and fmt == 1, (magic, fmt)
    s = np.frombuffer(fh.read(), dtype="<i2").reshape(h, w).astype(np.float64)

d = json.load(open(SYS))


def find(o):
    if isinstance(o, dict):
        if o.get("name") == BODY and "surface" in o:
            return o["surface"]
        for v in o.values():
            r = find(v)
            if r:
                return r
    elif isinstance(o, list):
        for v in o:
            r = find(v)
            if r:
                return r


sv = find(d)
sea = float(sv.get("sea_level") or 0.0)
# Surface::authoredPeak() for a mapped body, then terrain.h's 1.05 headroom.
peak = float(s.max()) + max(0.0, float(sv.get("detail_amplitude") or 0.0)
                            + float(sv.get("micro_amplitude") or 0.0))
land = s[s > sea]
print(f"{PATH}  {w}x{h}   land {land.size} of {s.size} "
      f"({100.0 * land.size / s.size:.1f}%)   map max {s.max():.0f} m")
print(f"authoredPeak {peak:.0f} m (map + detail {sv.get('detail_amplitude')}"
      f" + micro {sv.get('micro_amplitude')})   -> max_height "
      f"{max(1.0, (peak - sea) * 1.05):.1f} m")
mh = max(1.0, (peak - sea) * 1.05)
print("land height percentiles [m ASL]:")
for p in (1, 5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 95, 99):
    v = float(np.percentile(land, p))
    print(f"   p{p:<3} {v:8.0f} m   tt {v / mh:6.4f}")

stops = [(float(a), rgb) for a, rgb in sv["palette"]]
print(f"\npalette stops (as authored -> metres ASL at max_height {mh:.0f}):")
for a, rgb in stops:
    print(f"   {a:5.3f} -> {a * mh:7.0f} m   {rgb}")
edges = [a * mh for a, _ in stops]
print("\nshare of Earth's LAND per stop span:")
for i in range(len(edges) - 1):
    lo, hi = edges[i], edges[i + 1]
    n = int(((land >= lo) & (land < hi)).sum())
    bar = "#" * int(round(40.0 * n / land.size))
    print(f"   {lo:7.0f}..{hi:8.0f} m  {100.0 * n / land.size:6.2f}%  {bar}")
below = int((land < edges[0]).sum())
print(f"   below the first stop ({edges[0]:.0f} m): {100.0 * below / land.size:.2f}%")
# Where the first three stops' colours actually differ by more than a few counts.
c0 = np.array(stops[0][1])
for i, (a, rgb) in enumerate(stops):
    dn = float(np.linalg.norm(np.array(rgb) - c0))
    print(f"   stop {i} colour distance from stop 0: {dn:.3f}")

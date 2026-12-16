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

Then it bills the COLOUR the land actually gets -- terrainSurfaceColorH()'s ramp
and the #1599 latitude blend, minus the +-50 m height jitter, because this bills
the palette's span and not its speckle. `--check` asserts the #1599 law as a
bound: no single colour owns a fifth of the land, and the latitude ramp must move
that number. Earth shipped at 21.9% with no ramp and 13.9% at weight 0.8.
"""
import json
import struct
import sys

import numpy as np

ARGS = [a for a in sys.argv[1:] if not a.startswith("-")]
PATH = ARGS[0] if len(ARGS) > 0 else "res/heightmaps/earth/earth_hm.i16"
SYS = ARGS[1] if len(ARGS) > 1 else "res/systems/solar_system.json"
BODY = ARGS[2] if len(ARGS) > 2 else "Earth"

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

# THE COLOUR BILL (#1599): stop spans say where the ramp sits, this says how many
# colours the land ends up with. Quantized to 4 bits a channel because a one-count
# difference is not a colour a player can tell.
lats = [(float(a), rgb) for a, rgb in sv.get("palette_lat", [])]
lat_w = float(sv.get("palette_lat_w") or 0.0)
lat_alt = float(sv.get("palette_lat_alt") or 0.0)


def ramp(st, k):
    ks = np.array([a for a, _ in st])
    cs = np.array([c for _, c in st], dtype=np.float64)
    i = np.clip(np.searchsorted(ks, k, "right") - 1, 0, len(ks) - 2)
    f = np.clip((k - ks[i]) / np.maximum(ks[i + 1] - ks[i], 1e-12), 0.0, 1.0)
    return cs[i] * (1.0 - f[:, None]) + cs[i + 1] * f[:, None]


# row 0 = north (the equirect layout heightmap_params.json states), so latitude
# is free here exactly as it is in the engine.
latk = np.broadcast_to(
    np.abs(np.sin(np.deg2rad(90.0 - (np.arange(h)[:, None] + 0.5) * 180.0 / h))),
    (h, w))[s > sea]


def landcolours(w_lat):
    c = ramp(stops, (land - sea) / mh)
    c = 0.5 * (c + c.sum(axis=1, keepdims=True) / 6.0)   # the shader's wash
    if lats and w_lat > 0.0:
        fade = 1.0 if lat_alt <= 0.0 else np.clip(1.0 - (land - sea) / lat_alt,
                                                  0.0, 1.0)
        wl = (w_lat * fade)[:, None]
        c = c * (1.0 - wl) + ramp(lats, latk) * wl
    return c


print("\nland COLOUR bill (no height jitter -- this bills the palette's span, "
      "not its speckle):")
print("   weight   colours   biggest colour   entropy   rms spread")


def bill(w_lat):
    c = landcolours(w_lat)
    q = np.round(np.clip(c, 0.0, 1.0) * 15.0).astype(np.int64)
    cnt = np.bincount((q[:, 0] << 8) | (q[:, 1] << 4) | q[:, 2])
    p = cnt[cnt > 0] / land.size
    return (int(cnt.size), 100.0 * p.max(), float(-(p * np.log2(p)).sum()),
            float(np.sqrt(((c - c.mean(axis=0)) ** 2).sum(axis=1).mean())))


rows = {}
for wl in sorted({0.0, lat_w, 0.25, 0.5, 0.75}):
    ncol, modal, ent, spread = rows[wl] = bill(wl)
    print(f"   {wl:6.2f} {ncol:9d}   {modal:12.2f}%  {ent:7.2f}   {spread:9.4f}"
          + ("   <- authored" if wl == lat_w and lat_w > 0 else ""))
if not lats:
    print("   (no surface.palette_lat authored: every row above is the same look)")

# --check: the #1599 law, stated as a bound rather than a value. No single colour
# may own a fifth of a mapped body's land; a palette that drifts back to even
# fractions of the tallest mountain reddens here (Earth's shipped one reads 21.9).
if "--check" in sys.argv:
    bad = []
    if not lats:
        bad.append(f"{BODY}: no surface.palette_lat, so the low country gets "
                   f"only the height ramp")
    else:
        ncol, modal, ent, spread = bill(lat_w)
        if modal > 20.0:
            bad.append(f"{BODY}: one land colour covers {modal:.2f}% of the land "
                       f"(bound 20%) -- #1599")
        if rows[0.0][1] - modal <= 0.0:
            bad.append(f"{BODY}: the ramp does not spread the land at all")
    for b in bad:
        print(f"CHECK FAIL {b}")
    print(f"CHECK {'OK  ' if not bad else 'FAIL'} {BODY}: biggest land colour "
          f"{rows[lat_w][1] if lats else rows[0.0][1]:.2f}% of the land")
    sys.exit(1 if bad else 0)

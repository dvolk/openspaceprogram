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

Then it bills the COLOUR the land actually gets -- terrainSurfaceColorH()'s ramp,
the wash and the #1599 latitude blend, minus the +-50 m height jitter and minus
the residual and near-field band, which this cannot replay. So the counts are a
FLOOR on what the player sees, not a measurement of it: the engine adds up to
detail+micro metres more spread on top. `--check` asserts the #1599 law: a body
with a sea authors a latitude ramp, and the ramp raises the land's colour count
and its entropy. Earth reads 24 colours / 3.27 bits with no ramp, 54 / 4.39 at
the authored weight 0.8 -- one of those colours and 0.14 bits of that is #1634's
floor under the fade line.
"""
import json
import struct
import sys

import numpy as np

# --check asserts the law; --wash F bills the chroma mix at F instead of the engine's
# 0.5, and --no-wash is --wash 0 (#1623). --shelf D bills seaColorAt's depth ramp as
# if the body authored sea_shelf_depth D (#1584). Rest is positional.
CHECK = "--check" in sys.argv
ARGS, WASH, SHELF, i = [], 0.5, 0.0, 1


def wash_value(tok):
    try:
        w = float(tok)
    except ValueError:
        sys.exit(f"usage: --wash F, with F in [0..1], got {tok!r}")
    if not 0.0 <= w <= 1.0:
        sys.exit(f"--wash {tok!r}: F is a share of a colour, so it lives in [0..1]")
    return w


def depth_value(tok):
    try:
        d = float(tok)
    except ValueError:
        sys.exit(f"usage: --shelf D, with D [m], got {tok!r}")
    if d < 0.0:
        sys.exit(f"--shelf {tok!r}: a depth, so >= 0 (0 = the sea stays one colour)")
    return d


while i < len(sys.argv):
    a = sys.argv[i]
    if a == "--wash":
        if i + 1 >= len(sys.argv):
            sys.exit("usage: --wash F, with F in [0..1]")
        WASH = wash_value(sys.argv[i + 1])
        i += 2
    elif a.startswith("--wash="):
        WASH = wash_value(a[7:])
        i += 1
    elif a == "--no-wash":
        WASH = 0.0
        i += 1
    elif a == "--shelf":
        if i + 1 >= len(sys.argv):
            sys.exit("usage: --shelf D, with D [m] the depth the ramp bottoms out at")
        SHELF = depth_value(sys.argv[i + 1])
        i += 2
    elif a.startswith("--shelf="):
        SHELF = depth_value(a[8:])
        i += 1
    elif a.startswith("-"):
        i += 1
    else:
        ARGS.append(a)
        i += 1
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
lat_polar = float(sv.get("palette_lat_alt_polar") or 0.0)


def ramp(st, k):
    ks = np.array([a for a, _ in st])
    cs = np.array([c for _, c in st], dtype=np.float64)
    i = np.clip(np.searchsorted(ks, k, "right") - 1, 0, len(ks) - 2)
    f = np.clip((k - ks[i]) / np.maximum(ks[i + 1] - ks[i], 1e-12), 0.0, 1.0)
    return cs[i] * (1.0 - f[:, None]) + cs[i + 1] * f[:, None]


# row 0 = north (the equirect layout heightmap_params.json states), so latitude
# is free here exactly as it is in the engine. Shares are weighted by cos(lat),
# because a texel that far north covers that much of the ground -- the same
# weighting the [surfmap] biome census uses, and the one a raw pixel count lacks.
LAT = np.broadcast_to(90.0 - (np.arange(h)[:, None] + 0.5) * 180.0 / h, (h, w))
latk = np.abs(np.sin(np.deg2rad(LAT)))[s > sea]
wt = np.cos(np.deg2rad(LAT))[s > sea]

# BuildRootGeoms cuts the biome buckets at percentiles of an area-uniform walk of the land,
# and paletteLatWeight floors its fade line at the p95 of that walk (#1634). On this grid
# area-uniform means cos-weighted, so the cut is taken the same way.
_osrt = np.argsort(land - sea)
_cum = np.cumsum(wt[_osrt]) / wt.sum()
biome_high = float((land - sea)[_osrt][min(int(np.searchsorted(_cum, 0.95)),
                                           _osrt.size - 1)])
print(f"\nbiome cut [m ASL]: p95 of the land, cos-weighted = {biome_high:.0f}")


def fade_top(floor_v):
    """paletteLatWeight()'s fade line [m ASL]: authored at the equator, climbing as
    latk^4 to lat_polar at |lat| 90, floored at `floor_v` (0 = no floor, #1634)."""
    rise = (np.full_like(latk, lat_alt) if lat_polar <= 0.0 else
            lat_alt + (lat_polar - lat_alt) * latk ** 4)
    return np.maximum(rise, floor_v)


def landcolours(w_lat, wash=WASH, floor_v=biome_high):
    c = ramp(stops, (land - sea) / mh)
    # terrainSurfaceColorH's chroma mix, before the latitude blend. 2W*(sum/6) is
    # W*mean, so W=0.5 -- the engine's value -- keeps the shipped arithmetic.
    b = c.sum(axis=1, keepdims=True) / 6.0
    c = (1.0 - wash) * c + np.repeat((2.0 * wash) * b, 3, axis=1)
    if lats and w_lat > 0.0:
        # paletteLatWeight() as the engine runs it, biome floor and all (#1633, #1634):
        # fade_top() is this file's one copy, so that a drifting bill cannot quietly lie.
        top = fade_top(floor_v)
        fade = 1.0 if lat_alt <= 0.0 else np.clip(1.0 - (land - sea) / top, 0.0, 1.0)
        wl = (w_lat * fade)[:, None]
        c = c * (1.0 - wl) + ramp(lats, latk) * wl
    return c


print("\nland COLOUR bill (area-weighted by cos lat, as the biome census is; no "
      "height jitter -- this bills the palette's span, not its speckle; wash "
      f"{WASH:.2f}" + (" = as shipped" if WASH == 0.5 else ", engine paints 0.50")
      + "):")
print("   weight   colours   biggest colour   entropy   rms spread")


def bill(w_lat, wash=WASH):
    c = landcolours(w_lat, wash)
    q = np.round(np.clip(c, 0.0, 1.0) * 15.0).astype(np.int64)
    cnt = np.bincount((q[:, 0] << 8) | (q[:, 1] << 4) | q[:, 2], weights=wt)
    p = cnt[cnt > 0] / wt.sum()
    mean = (c * wt[:, None]).sum(axis=0) / wt.sum()
    spread = np.sqrt((wt * ((c - mean) ** 2).sum(axis=1)).sum() / wt.sum())
    return (int((cnt > 0).sum()), 100.0 * p.max(), float(-(p * np.log2(p)).sum()),
            float(spread))


rows = {}
for wl in sorted({0.0, lat_w, 0.25, 0.5, 0.75}):
    ncol, modal, ent, spread = rows[wl] = bill(wl)
    print(f"   {wl:6.2f} {ncol:9d}   {modal:12.2f}%  {ent:7.2f}   {spread:9.4f}"
          + ("   <- authored" if wl == lat_w and lat_w > 0 else ""))
if not lats:
    print("   (no surface.palette_lat authored: every row above is the same look)")


lc = ramp(lats, latk)
# climateFromLatk's ice test on the ramp at full weight: the word it names is the word
# the cursor prints, and the buckets keep that word at ANY height (#1634).
pol = (lc[:, 0] > 0.55) & (lc[:, 1] > 0.55) & (np.abs(lc[:, 0] - lc[:, 1]) < 0.08) \
      & (np.abs(lc[:, 1] - lc[:, 2]) < 0.08)


def law_floor():
    """paletteLatFloorM(): the measured cut, or the top of the land wherever the ramp
    reads ice -- there `mountains` is not a word the buckets will use."""
    return np.where(pol, peak - sea, biome_high)


def census(floor_v):
    """(share of the land the height ramp paints alone, share of that under a climate
    word). A climate word is ground the buckets have not called mountains, so the second
    number is a cursor and a ground disagreeing over one point."""
    w = np.clip(1.0 - (land - sea) / fade_top(floor_v), 0.0, 1.0) * lat_w
    above = w <= 0.0
    climate = ((land - sea) < biome_high) | pol
    gap = np.linalg.norm(landcolours(0.0) - lc, axis=1)
    return (100.0 * wt[above].sum() / wt.sum(),
            100.0 * wt[above & climate & (gap > 0.15)].sum() / wt.sum())


if lats and lat_w > 0.0:
    floored, unfl = census(law_floor()), census(0.0)
    shift = np.linalg.norm(landcolours(lat_w, WASH, law_floor())
                           - landcolours(lat_w, WASH, 0.0), axis=1)
    moved = shift > 0.05
    print(f"\npainter / biome agreement: under the shipped floor the height ramp paints"
          f" {floored[0]:.2f}% of the land alone and {floored[1]:.2f}% of that under a"
          f" climate word -- that second figure is 0 because the floor makes it so. Dial"
          f" the floor out and it is {unfl[0]:.2f}% and {unfl[1]:.2f}%, which is the price"
          f" of the rule; dialling it in recolours {100.0 * wt[moved].sum() / wt.sum():.2f}%"
          f" of the land by a mean {float(shift[moved].mean()):.3f} rgb (median"
          f" {float(np.median(shift[moved])):.3f}, worst {float(shift.max()):.3f}).")

# The trust anchor (#1623): this pipeline's whole-map mean, unweighted like the
# engine's albedo=[...], so it tracks that row as the wash moves; the offset is
# the jitter and the bake's grid. The sea term is seaColorAt(), shelf included.
sea_col = np.array(sv.get("sea_color") or [0.0, 0.0, 0.0])
shelf = max(SHELF, float(sv.get("sea_shelf_depth") or 0.0))
below = s[s <= sea]
if shelf > 0.0:
    shade = 1.0 - 0.45 * np.clip(np.maximum(0.0, sea - below) / shelf, 0.0, 1.0)
    sea_term = (sea_col[None, :] * shade[:, None]).mean(axis=0)
else:
    sea_term = sea_col
sea_px = below.size
mean_land = landcolours(lat_w).mean(axis=0)
whole = (land.size * mean_land + sea_px * sea_term) / s.size
print(f"\nwhole-map colour mean: [{whole[0]:.4f} {whole[1]:.4f} {whole[2]:.4f}]"
      f"   (sea {100.0 * sea_px / s.size:.1f}% at "
      f"[{sea_term[0]:.4f} {sea_term[1]:.4f} {sea_term[2]:.4f}]"
      f" from [{sea_col[0]:.4f} {sea_col[1]:.4f} {sea_col[2]:.4f}]"
      f" at shelf {shelf:.0f} m,"
      f" land [{mean_land[0]:.4f} {mean_land[1]:.4f} {mean_land[2]:.4f}])")

# --check: the #1599 law, gated on the two figures that move monotonically -- the ramp must
# add colours and at least 0.3 bits of entropy. The biggest colour is printed, not gated:
# the blend can merge two belts, so at 0.5 Earth reads worse than with no ramp at all.
if CHECK:
    # The law bills the SHIPPED pipeline: --wash is a probe, not a moving goalpost.
    rows = {wl: bill(wl, 0.5) for wl in (0.0, lat_w)}
    bad = []
    if not lats:
        bad.append(f"{BODY}: no surface.palette_lat, so the low country gets "
                   f"only the height ramp -- #1599")
    else:
        ncol, modal, ent, spread = rows[lat_w]
        if ncol <= rows[0.0][0]:
            bad.append(f"{BODY}: the ramp adds no land colours "
                       f"({ncol} vs {rows[0.0][0]})")
        if ent - rows[0.0][2] < 0.3:
            bad.append(f"{BODY}: the ramp adds only {ent - rows[0.0][2]:.2f} bits "
                       f"of land colour entropy, under 0.3")
        if modal > rows[0.0][1]:
            bad.append(f"{BODY}: the ramp leaves one colour owning more of the "
                       f"land than the height ramp does ({modal:.2f}% vs "
                       f"{rows[0.0][1]:.2f}%)")
    for b in bad:
        print(f"CHECK FAIL {b}")
    endt = rows[lat_w][2] if lats else rows[0.0][2]
    encol = rows[lat_w][0] if lats else rows[0.0][0]
    print(f"CHECK {'OK  ' if not bad else 'FAIL'} {BODY}: land colours "
          f"{rows[0.0][0]} -> {encol}, entropy {rows[0.0][2]:.2f} -> {endt:.2f} bits")
    sys.exit(1 if bad else 0)

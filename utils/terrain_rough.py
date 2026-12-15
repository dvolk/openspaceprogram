#!/usr/bin/env python3
"""Local roughness of a body's heightmap: what the map carries vs what the FBM
invents, and where a near-field amplitude should be allowed to bite (#1580).

The map is read straight off the .i16: 16-byte header ("HM16", int32 w, int32 h,
int32 version), then int16 metres versus sea level, equirect with lon 0 at the
left edge and north up (src/surfmap.h). Nothing here imports the game, so it runs
against a map the loader has never seen.

  terrain_rough.py relief            # rms height difference vs lag: the law
  terrain_rough.py probes [--body Earth]   # +/-2 texel peak-to-peak at named places
  terrain_rough.py sites  [--body Earth]   # same, at every authored world_buildings row
  terrain_rough.py octaves [--body Earth]  # each FBM octave's wavelength vs the map

Distances are km along the ground, so a +/-2 texel window is ~30 km north-south
and 2*14.8*cos(lat) km east-west; the window is a disc only after the cos()
widening, which is what the probes do.
"""
import argparse
import json
import numpy as np


def load_map(path):
    with open(path, "rb") as f:
        head = f.read(16)
        if head[:4] != b"HM16":
            raise SystemExit(f"{path}: not an HM16 file (magic {head[:4]!r})")
        w, h, ver = np.frombuffer(head[4:16], dtype="<i4")
        data = np.fromfile(path, dtype="<i2", offset=16)
    if data.size != int(w) * int(h):
        raise SystemExit(f"{path}: {data.size} texels, header says {w}x{h}")
    return data.reshape(int(h), int(w)).astype(np.float64), int(w), int(h)


def km_per_texel(w):
    return 40075.0 / w          # equatorial circumference / texels


def tex(lon, lat, w, h):
    return int((90.0 - lat) / 180.0 * h), int((lon % 360.0) / 360.0 * w)


def relief_law(hmap, lags):
    h, w = hmap.shape
    clat = np.cos(np.radians(90.0 - ((np.arange(h) + 0.5) / h * 180.0)))[:, None]
    land = hmap > 0
    out = []
    for lag in lags:
        dh = (hmap[:, lag:] - hmap[:, :-lag]) * clat
        mh = land[:, lag:] & land[:, :-lag]
        dv = hmap[lag:, :] - hmap[:-lag, :]
        mv = land[lag:, :] & land[:-lag, :]
        both = np.concatenate([dh[mh].ravel(), dv[mv].ravel()])
        out.append((lag, both.std(), np.percentile(both, 90), mh.mean()))
    return out


def patch_p2p(hmap, lon, lat, r):
    """Peak-to-peak height over a lat/lon-corrected +/- r texel window."""
    h, w = hmap.shape
    y, x = tex(lon, lat, w, h)
    rx = max(1, int(round(r / max(np.cos(np.radians(lat)), 1e-3))))
    win = hmap[max(0, y - r):min(h, y + r + 1), max(0, x - rx):min(w, x + rx + 1)]
    return win.max() - win.min(), win.mean()


def authored_sites(system_path, body):
    sysd = json.load(open(system_path))
    files = sysd.get("world_buildings_files", [])
    inline = sysd.get("world_buildings", [])
    rows = list(inline)
    for f in files:
        rows += json.load(open(f)).get("world_buildings", [])
    return [b for b in rows if b.get("body") == body]


PROBES = [
    ("himalaya", 86.9, 28.0), ("andes", -70.0, -32.0), ("alps", 10.4, 46.5),
    ("tibet_e", 90.0, 32.0), ("rockies", -105.5, 40.0),
    ("appalachian", -80.5, 37.5), ("kansas", -98.0, 38.5),
    ("nebraska", -100.0, 41.2), ("netherlands", 4.75, 52.3),
    ("heathrow", -0.454, 51.47), ("amazon", -60.0, -3.5),
    ("congo", 22.0, -1.0), ("sahara", 15.0, 23.0), ("syberia", 100.0, 62.0),
    ("pacific", 200.0, 0.0), ("atlantic", -30.0, 30.0),
]


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("what", choices=["relief", "probes", "sites", "octaves"])
    ap.add_argument("--heightmap", default="res/heightmaps/earth/earth_hm.i16")
    ap.add_argument("--system", default="res/systems/solar_system.json")
    ap.add_argument("--body", default="Earth")
    ap.add_argument("--radius", type=int, default=2,
                    help="window radius in texels for probes/sites (2 ~ 30 km)")
    a = ap.parse_args()
    hmap, w, h = load_map(a.heightmap)
    kmt = km_per_texel(w)

    if a.what == "relief":
        print(f"map {w}x{h}, texel {kmt:.2f} km at the equator, "
              f"land {(hmap > 0).mean() * 100:.1f}% of texels")
        print(f"{'lag_tx':>6s} {'km':>8s} {'rms_m':>7s} {'p90_m':>7s} {'H_vs_prev':>9s}")
        prev = None
        for lag, rms, p90, frac in relief_law(hmap, (1, 2, 4, 8, 16, 32, 64, 128)):
            H = "" if prev is None else f"{np.log2(rms / prev[0]):9.2f}"
            print(f"{lag:6d} {lag * kmt:8.1f} {rms:7.0f} {p90:7.0f} {H:>9s}")
            prev = (rms,)
        print("H = the local exponent of rms ~ lag^H; an FBM with persistence p "
              f"has H = log2(1/p), so p=0.6 -> H=0.585.")
        return

    if a.what == "probes":
        print(f"{'probe':13s} {'lat':>7s} {'lon':>9s} {'map_h':>7s} {'p2p_m':>7s}")
        for name, lon, lat in PROBES:
            y, x = tex(lon, lat, w, h)
            p2p, _ = patch_p2p(hmap, lon, lat, a.radius)
            print(f"{name:13s} {lat:7.2f} {lon:9.2f} {hmap[y, x]:7.0f} {p2p:7.0f}")
        return

    if a.what == "octaves":
        bodies = json.load(open(a.system)).get("bodies", [])
        if isinstance(bodies, dict):
            bodies = [dict(v, name=k) for k, v in bodies.items()]
        body = next((b for b in bodies if b.get("name") == a.body), None)
        if body is None:
            raise SystemExit(f"{a.system}: no body named {a.body}")
        sv = body.get("surface", {})
        r = float(body.get("radius", 0.0))
        freq = float(sv.get("frequency", 1.0))
        octs = int(sv.get("octaves", 9))
        noct = int(sv.get("micro_octaves", 6))
        # lambda_i = r / (frequency * 2^(i+1)): terrainGridFade's keep-2-cells law,
        # inverted. No 2*pi -- one radian on a unit sphere is one unit of the noise
        # argument. terrainaudit.cpp's fine= refusal spells the same expression.
        print(f"{a.body}: r={r:.0f} m, frequency {freq}, octaves {octs}, "
              f"micro_octaves {noct}, detail_amplitude "
              f"{sv.get('detail_amplitude', 250)} m, micro_amplitude "
              f"{sv.get('micro_amplitude', 0)} m")
        print(f"map {w}x{h}: texel {kmt:.2f} km, carries nothing below "
              f"~{2 * kmt:.0f} km (two texels)")
        print(f"{'oct':>4s} {'km':>9s} {'band':>12s} {'share':>7s} vs the map")
        pers = float(sv.get("persistence", 0.5))
        mpers = float(sv.get("micro_persistence", 0.6))
        for i in range(octs + noct):
            wl = r / (freq * 2.0 ** (i + 1))
            if 2 <= i < octs:
                band, first, p = "residual", 2, pers
            elif octs <= i < octs + noct:
                band, first, p = "micro", octs, mpers
            else:
                band, first, p = "--", 0, 1.0
            # terrainFbmOctaves divides by the sum of the octave amplitudes, so a
            # band's dial value lands on octave i with this share of itself.
            share = ""
            if band != "--":
                norm = sum(p ** k for k in range(
                    (octs - 2) if band == "residual" else noct))
                share = f"{p ** (i - first) / norm * 100:6.1f}%"
            where = "map already draws it" if wl > 2 * kmt * 1000.0 else (
                "invented" if wl < kmt * 1000.0 else "at the map's edge")
            print(f"{i:4d} {wl / 1000.0:9.1f} {band:>12s} {share:>7s} {where}")
        return

    rows = []
    for b in authored_sites(a.system, a.body):
        lon = float(b.get("lon_deg", b.get("lon", 0.0)))
        lat = float(b.get("lat_deg", b.get("lat", 0.0)))
        y, x = tex(lon, lat, w, h)
        p2p, _ = patch_p2p(hmap, lon, lat, a.radius)
        rows.append((b.get("id", "?"), lat, lon, hmap[y, x], p2p))
    rows.sort(key=lambda r: -r[4])
    print(f"{a.body}: {len(rows)} authored rows, "
          f"+/-{a.radius} texel window (~{a.radius * kmt:.0f} km)")
    print(f"{'id':18s} {'lat':>7s} {'lon':>9s} {'map_h':>7s} {'p2p_m':>7s}")
    for r in rows:
        print(f"{r[0]:18s} {r[1]:7.2f} {r[2]:9.2f} {r[3]:7.0f} {r[4]:7.0f}")
    p = np.array([r[4] for r in rows])
    print(f"max {p.max():.0f} m, median {np.median(p):.0f} m, "
          f"{int((p >= 300).sum())} of {len(p)} at 300 m or more")


if __name__ == "__main__":
    main()

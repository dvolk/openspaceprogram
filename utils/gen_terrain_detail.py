#!/usr/bin/env python3
"""Generate the terrain detail texture: seamless tiling 3-channel ground map.

  R = hand-made grain (GIMP map from git 4b101b07^): albedo darkening and the
      fragment normal gradient
  G = soil/vegetation clumps (mid frequency, neutral 0.5)
  B = rock grain (higher-frequency ridged noise, neutral 0.5)

G/B are value noise on a torus (tiles both axes), domain-warped; R is the
owner's GIMP map read from git history, copied through untouched.
"""

import argparse
import io
import os
import struct
import subprocess
import zlib

import numpy as np
from PIL import Image


def png_chunk(tag, data):
    c = struct.pack(">I", len(data)) + tag + data
    return c + struct.pack(">I", zlib.crc32(tag + data) & 0xffffffff)


def write_png(dst, arr):
    """arr: h*w*3 uint8, row-major, unfiltered RGB."""
    h, w, _ = arr.shape
    raw = b"".join(b"\x00" + arr[y].tobytes() for y in range(h))
    ihdr = struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)
    png = (b"\x89PNG\r\n\x1a\n"
           + png_chunk(b"IHDR", ihdr)
           + png_chunk(b"IDAT", zlib.compress(raw, 6))
           + png_chunk(b"IEND", b""))
    with open(dst, "wb") as f:
        f.write(png)


def smoothstep(t):
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0)


def tile_noise(rng, n, cells, wx=None, wy=None, warp=0.0):
    """Tileable smooth value noise in [-1, 1]; `cells` lattice cells per tile."""
    lat = rng.uniform(-1.0, 1.0, (cells, cells)).astype(np.float32)
    x = (np.arange(n, dtype=np.float32)[None, :] + 0.5) * (cells / n)
    y = (np.arange(n, dtype=np.float32)[:, None] + 0.5) * (cells / n)
    if wx is not None:
        x = x + wx * warp
        y = y + wy * warp
    x0 = np.floor(x).astype(np.int64)
    y0 = np.floor(y).astype(np.int64)
    fx = x - x0
    fy = y - y0
    gx = smoothstep(fx)
    gy = smoothstep(fy)
    ix0 = x0 % cells
    ix1 = (x0 + 1) % cells
    iy0 = y0 % cells
    iy1 = (y0 + 1) % cells
    a = lat[iy0, ix0]
    b = lat[iy0, ix1]
    c = lat[iy1, ix0]
    d = lat[iy1, ix1]
    return (a + (b - a) * gx) * (1.0 - gy) + (c + (d - c) * gx) * gy


def fbm(rng, n, octaves, wx, wy, warp, ridged=False):
    acc = np.zeros((n, n), dtype=np.float32)
    for cells, amp in octaves:
        v = tile_noise(rng, n, cells, wx, wy, warp)
        if ridged:
            v = 1.0 - np.abs(v)
        acc += amp * v
    return acc


def shape(acc, mean, spread, lo, hi):
    z = (acc - acc.mean()) / max(float(acc.std()), 1e-6)
    return np.clip(mean + spread * z, lo, hi)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("dst", help="destination .png")
    ap.add_argument("--size", type=int, default=2048,
                    help="square pixel size, a multiple of 128 (default 2048)")
    ap.add_argument("--seed", type=int, default=1337,
                    help="lattice RNG seed (default 1337)")
    ap.add_argument("--warp", type=float, default=0.35,
                    help="domain-warp displacement in lattice cells (default 0.35)")
    ap.add_argument("--r-from", default=None,
                    help="grayscale R source (default: the GIMP map from git "
                         "4b101b07^:res/textures/terrain_detail.png)")
    a = ap.parse_args()
    if a.size < 128 or a.size % 128 != 0:
        ap.error("--size must be a multiple of 128 (>= 128)")

    n = a.size
    # Shared low-frequency warp fields, one pair per channel so the three
    # patterns do not line up with each other.
    wrng = np.random.default_rng(a.seed + 900)
    warps = []
    for i in range(3):
        wx = tile_noise(np.random.default_rng(a.seed + 900 + i * 2), n, 4)
        wy = tile_noise(np.random.default_rng(a.seed + 901 + i * 2), n, 4)
        warps.append((wx, wy))
    _ = wrng

    # R is the owner's GIMP grain, not generated; never replace it with fBm.
    if a.r_from is None:
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        blob = subprocess.check_output(
            ["git", "-C", root, "show",
             "4b101b07^:res/textures/terrain_detail.png"])
        r_img = Image.open(io.BytesIO(blob))
    else:
        r_img = Image.open(a.r_from)
    r_img = r_img.convert("L")
    if r_img.size != (n, n):
        ap.error("--r-from is %dx%d, need %dx%d" % (r_img.width, r_img.height, n, n))
    r = np.asarray(r_img, dtype=np.float32) / 255.0

    # G: soil/vegetation grain, ~32 m down to ~4 m.
    g_acc = fbm(np.random.default_rng(a.seed + 2), n, [
        (16, 0.25), (32, 0.35), (64, 0.35), (128, 0.25)],
        warps[1][0], warps[1][1], a.warp)
    g = shape(g_acc, 0.50, 0.17, 0.06, 0.94)

    # B: rock grain, ridged and crisp (~11 m down to ~1.3 m).
    b_acc = fbm(np.random.default_rng(a.seed + 3), n, [
        (48, 0.35), (96, 0.40), (192, 0.35), (384, 0.25)],
        warps[2][0], warps[2][1], a.warp, ridged=True)
    b = shape(b_acc, 0.50, 0.19, 0.06, 0.94)

    rgb = np.stack([r, g, b], axis=-1)
    arr = np.clip(np.round(rgb * 255.0), 0, 255).astype(np.uint8)
    write_png(a.dst, arr)
    for name, ch in (("R", r), ("G", g), ("B", b)):
        print("%s: mean %.3f sd %.3f range %.0f..%.0f"
              % (name, float(ch.mean()), float(ch.std()),
                 float(ch.min() * 255), float(ch.max() * 255)))
    print("%s: %dx%d, seed %d, warp %g" % (a.dst, n, n, a.seed, a.warp))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Bake real albedo textures for the part families from their own meshes (#1774).

The textures the lathe and tube parts wore were UV-checker debug maps with the
island silhouettes painted over them, so a hull in the world read as a black and
white grid with a cross marker. Painting 512x512 canvases by hand against each
packed per-face UV layout is busywork, and one family shares one layout across
every size in it. So this script rasterises the islands of a family's mesh and
shades every texel from the interpolated 3D position and face normal: rings,
seams, bands, heat shields and caps land where they belong on the part, and the
same image serves every scaled sibling because the coordinates are normalised
by the mesh's own radius and height.

Painters are small functions of (position, face normal, uv) -> rgb. The canvas
gets a 6 px bleed of island colours into the gutter so mip levels do not sample
a blank seam, and a little position-keyed grain so large flat areas are not
dead plastic. Triangles are rasterised at pixel centres and the islands tile
the canvas, so every face of the model samples paint.

  python3 utils/art/gen_part_textures.py --out tmp/textest --force
  python3 utils/art/gen_part_textures.py --family capsule --force
  python3 utils/art/gen_part_textures.py --check      # what check_mesh_pins does

The output is deterministic (fixed seeds), so utils/art/check_mesh_pins.py pins
each family's PNG byte-for-byte.
"""
import argparse
import json
import math
import os
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gen_out import add_args, ship  # noqa: E402
from gen_wing import WING_UV  # noqa: E402
from gen_kerbal import KERBAL_RGB, RIDGES, WARTS  # noqa: E402


def _rgb(r, g, b):
    return np.array([r, g, b], dtype=np.float32)


WHITE = _rgb(226, 223, 215)
OFFWHITE = _rgb(208, 210, 211)
SLATE = _rgb(74, 84, 98)
METAL_L = _rgb(186, 191, 197)
METAL_M = _rgb(142, 148, 156)
METAL_D = _rgb(88, 95, 105)
CHAR = _rgb(54, 57, 63)
AMBER = _rgb(220, 148, 50)
HEAT = _rgb(58, 54, 50)
HEAT_HOT = _rgb(84, 72, 60)
BRONZE = _rgb(112, 92, 72)
CREAM = _rgb(228, 224, 210)
OCHRE = _rgb(206, 158, 96)
RED = _rgb(198, 62, 48)


# ---------------------------------------------------------------- helpers

def smoothstep(e0, e1, x):
    t = np.clip((x - e0) / (e1 - e0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def band(x, lo, hi, f=0.004):
    """1 inside [lo, hi], soft edges f wide."""
    return smoothstep(lo - f, lo + f, x) * (1.0 - smoothstep(hi - f, hi + f, x))


def mix(col, target, t):
    t = np.asarray(t, dtype=np.float32)
    if t.ndim == 1:
        t = t[:, None]
    return col * (1.0 - t) + target * t


def base(n, colour):
    return np.broadcast_to(colour, (n, 3)).astype(np.float32)


def coords(p, d):
    """(r, theta 0..1, h 0..1, r/rmax) for a lathe-like part (axis = +Z)."""
    r = np.hypot(p[:, 0], p[:, 1])
    th = (np.arctan2(p[:, 1], p[:, 0]) / (2.0 * math.pi)) % 1.0
    h = (p[:, 2] - d["zmin"]) / d["h"]
    return r, th, h, r / d["rmax"]


def vline(th, centre, half, f=0.0015):
    """Vertical seam at angular fraction centre."""
    d = np.abs(((th - centre + 0.5) % 1.0) - 0.5)
    return 1.0 - smoothstep(half - f, half + f, d)


def vseams(th, angles, half=0.0022, f=0.0012):
    out = np.zeros_like(th, dtype=np.float32)
    for c in angles:
        out = np.maximum(out, vline(th, c, half, f))
    return out


FOUR = (0.125, 0.375, 0.625, 0.875)

# The old flat skins (#1774 art before the bake): dark hulls with white stripes,
# light structural parts. HULL_DARK matches the pre-bake #292929.
HULL_DARK = _rgb(41, 41, 41)
OFFWHITE_HI = _rgb(235, 235, 233)
YELLOW = _rgb(226, 178, 52)
ACCENT_GREEN = _rgb(70, 156, 84)
ACCENT_BLUE = _rgb(56, 112, 190)


def vstripes(th, centres, half, f=0.003):
    """Angular stripes at fraction centres, half-width half (soft edge f)."""
    out = np.zeros_like(th, dtype=np.float32)
    for c in centres:
        d = np.abs(((th - c + 0.5) % 1.0) - 0.5)
        out = np.maximum(out, 1.0 - smoothstep(half - f, half + f, d))
    return out


def seam_line(h, at, half=0.004, f=0.002):
    return 1.0 - smoothstep(half - f, half + f, np.abs(h - at))


# ---------------------------------------------------------------- noise

_TABLES = {}


def _trilerp(tab, q):
    n = tab.shape[0]
    q = q * n
    i = np.floor(q).astype(np.int32)
    f = (q - i).astype(np.float32)
    i0 = i % n
    i1 = (i + 1) % n
    x0, y0, z0 = i0[:, 0], i0[:, 1], i0[:, 2]
    x1, y1, z1 = i1[:, 0], i1[:, 1], i1[:, 2]
    fx, fy, fz = f[:, 0], f[:, 1], f[:, 2]
    c00 = tab[x0, y0, z0] * (1 - fx) + tab[x1, y0, z0] * fx
    c10 = tab[x0, y1, z0] * (1 - fx) + tab[x1, y1, z0] * fx
    c01 = tab[x0, y0, z1] * (1 - fx) + tab[x1, y0, z1] * fx
    c11 = tab[x0, y1, z1] * (1 - fx) + tab[x1, y1, z1] * fx
    c0 = c00 * (1 - fy) + c10 * fy
    c1 = c01 * (1 - fy) + c11 * fy
    return c0 * (1 - fz) + c1 * fz


def _table(seed):
    if seed not in _TABLES:
        _TABLES[seed] = np.random.default_rng(seed).random((32, 32, 32),
                                                         dtype=np.float32)
    return _TABLES[seed]


def grain(rgb, pnorm, seed):
    """+-3% position-keyed value noise at two scales: kills flat plastic."""
    q = pnorm.astype(np.float32) * 0.5  # p / L spans about [-1, 1]
    coarse = _trilerp(_table(seed), (q * 3.0 + 0.37) % 1.0)
    fine = _trilerp(_table(seed + 7919), (q * 9.0 + 0.11) % 1.0)
    k = 1.0 + 0.045 * (coarse * 2.0 - 1.0) + 0.025 * (fine * 2.0 - 1.0)
    return rgb * k[:, None]


# ---------------------------------------------------------------- painters

def tank_paint(p, n, uv, d):
    N = p.shape[0]
    r, th, h, rn = coords(p, d)
    if n[2] > 0.98:
        col = base(N, METAL_M)
        col = mix(col, METAL_D, band(rn, 0.74, 0.79, 0.02))
        return mix(col, METAL_L, 1.0 - smoothstep(0.26, 0.31, rn))
    if n[2] < -0.98:
        col = base(N, METAL_D)
        return mix(col, CHAR, band(rn, 0.74, 0.79, 0.02))
    col = base(N, HULL_DARK)
    col = mix(col, WHITE, vstripes(th, (0.0, 0.25, 0.5, 0.75), 0.0625))  # 4 x 45deg
    # No horizontal bands or seams: stacked tanks must read as one continuous hull.
    col = mix(col, SLATE, vseams(th, FOUR) * 0.42)
    return col


def capsule_wall(col, th, h, stripe=True):
    if stripe:
        col = mix(col, WHITE, vstripes(th, (0.25,), 0.0315))  # one ~23deg stripe
    col = mix(col, HEAT, 1.0 - smoothstep(0.095, 0.105, h))
    col = mix(col, AMBER, band(h, 0.105, 0.118, 0.003))
    col = mix(col, SLATE, band(h, 0.888, 0.905, 0.004))
    col = mix(col, METAL_M, smoothstep(0.905, 0.915, h))
    col = mix(col, SLATE, seam_line(h, 0.5, 0.005, 0.002) * 0.50)
    col = mix(col, SLATE, vseams(th, FOUR) * 0.38 * (1.0 - smoothstep(0.88, 0.90, h)))
    return col


def capsule_paint(p, n, uv, d):
    N = p.shape[0]
    r, th, h, rn = coords(p, d)
    if n[2] < -0.98:
        col = base(N, HEAT)
        col = mix(col, HEAT_HOT, band(rn, 0.66, 0.72, 0.02) * 0.8)
        return mix(col, _rgb(40, 37, 34), 1.0 - smoothstep(0.18, 0.22, rn))
    if n[2] > 0.98:
        col = base(N, METAL_M)
        col = mix(col, SLATE, band(rn, 0.62, 0.74, 0.03))
        return mix(col, CHAR, 1.0 - smoothstep(0.38, 0.42, rn))
    return capsule_wall(base(N, HULL_DARK), th, h, True)


def capsule_cyl_paint(p, n, uv, d):
    N = p.shape[0]
    r, th, h, rn = coords(p, d)
    if n[2] < -0.98:
        col = base(N, HEAT)
        col = mix(col, HEAT_HOT, band(rn, 0.66, 0.72, 0.02) * 0.8)
        return mix(col, _rgb(40, 37, 34), 1.0 - smoothstep(0.18, 0.22, rn))
    if n[2] > 0.98:
        col = base(N, METAL_M)
        col = mix(col, SLATE, band(rn, 0.62, 0.74, 0.03))
        return mix(col, CHAR, 1.0 - smoothstep(0.38, 0.42, rn))
    # The old cylinder capsule was flat dark: no stripe on this one.
    return capsule_wall(base(N, HULL_DARK), th, h, False)


def nose_cone_paint(p, n, uv, d):
    N = p.shape[0]
    r, th, h, rn = coords(p, d)
    if n[2] < -0.98:
        col = base(N, METAL_D)
        col = mix(col, CHAR, band(rn, 0.72, 0.78, 0.02))
        return mix(col, METAL_M, 1.0 - smoothstep(0.20, 0.25, rn))
    col = base(N, WHITE)
    col = mix(col, CHAR, smoothstep(0.855, 0.875, h))
    col = mix(col, SLATE, band(h, 0.835, 0.852, 0.004))
    col = mix(col, SLATE, band(h, 0.03, 0.05, 0.004) * 0.8)
    col = mix(col, SLATE, vseams(th, FOUR) * 0.35 * (1.0 - smoothstep(0.83, 0.86, h)))
    return col


def nose_cap_paint(p, n, uv, d):
    N = p.shape[0]
    r, th, h, rn = coords(p, d)
    if n[2] < -0.98:
        col = base(N, METAL_D)
        col = mix(col, CHAR, band(rn, 0.72, 0.78, 0.02))
        return mix(col, METAL_M, 1.0 - smoothstep(0.20, 0.25, rn))
    col = base(N, WHITE)
    col = mix(col, CHAR, smoothstep(0.78, 0.81, h))
    col = mix(col, SLATE, band(h, 0.755, 0.775, 0.004))
    col = mix(col, SLATE, 1.0 - smoothstep(0.04, 0.075, h))
    col = mix(col, SLATE, vseams(th, FOUR) * 0.35 * (1.0 - smoothstep(0.75, 0.78, h)))
    return col


def adapter_paint(p, n, uv, d):
    N = p.shape[0]
    r, th, h, rn = coords(p, d)
    if n[2] > 0.98:
        col = base(N, METAL_M)
        col = mix(col, SLATE, band(rn, 0.78, 0.84, 0.02) * 0.8)
        return mix(col, METAL_D, 1.0 - smoothstep(0.30, 0.36, rn))
    if n[2] < -0.98:
        col = base(N, METAL_D)
        return mix(col, CHAR, band(rn, 0.78, 0.84, 0.02) * 0.8)
    col = base(N, OFFWHITE_HI)
    rim = np.clip(band(h, -0.1, 0.075, 0.006) + band(h, 0.925, 1.1, 0.006), 0.0, 1.0)
    col = mix(col, OFFWHITE, rim)
    edge = np.clip(band(h, 0.075, 0.09, 0.003) + band(h, 0.91, 0.925, 0.003), 0.0, 1.0)
    col = mix(col, SLATE, edge * 0.8)
    col = mix(col, SLATE, seam_line(h, 0.5, 0.005, 0.002) * 0.55)
    col = mix(col, SLATE, vseams(th, FOUR) * 0.42)
    return col


def engine_paint(p, n, uv, d):
    N = p.shape[0]
    r, th, h, rn = coords(p, d)
    if n[2] > 0.98:                       # top cap
        col = base(N, METAL_D)
        col = mix(col, SLATE, band(rn, 0.70, 0.78, 0.02))
        return mix(col, METAL_M, 1.0 - smoothstep(0.30, 0.35, rn))
    if n[2] < -0.98:
        if float(p[:, 2].mean()) < -0.5:  # nozzle exit disc at z = -1
            col = base(N, CHAR)
            col = mix(col, METAL_D, band(rn, 0.80, 0.90, 0.02) * 0.7)
            return mix(col, _rgb(36, 38, 42), 1.0 - smoothstep(0.35, 0.40, rn))
        col = base(N, METAL_D)            # mount plate underside (z = 0)
        return mix(col, CHAR, band(rn, 0.55, 0.75, 0.03) * 0.7)
    if float(p[:, 2].mean()) > 0.0:       # mount collar (bell ends at z = 0)
        col = base(N, CHAR)
        col = mix(col, SLATE, band(h, 0.555, 0.575, 0.004) * 0.7)
        col = mix(col, SLATE, smoothstep(0.94, 0.97, h))
        col = mix(col, SLATE, vseams(th, FOUR) * 0.35)
        return col
    # bell
    col = base(N, CHAR)
    col = mix(col, BRONZE, smoothstep(0.095, 0.02, h) * 0.85)   # heat near exit
    col = mix(col, _rgb(36, 38, 42), smoothstep(0.40, 0.50, h))  # throat
    col = mix(col, SLATE, band(h, 0.196, 0.204, 0.003) * 0.75)
    col = mix(col, SLATE, band(h, 0.345, 0.355, 0.003) * 0.75)
    return mix(col, METAL_L, 1.0 - smoothstep(0.0, 0.012, h))   # bright exit lip


def decoupler_paint(p, n, uv, d):
    N = p.shape[0]
    r, th, h, rn = coords(p, d)
    if n[2] > 0.98:
        col = base(N, METAL_M)
        col = mix(col, SLATE, band(rn, 0.72, 0.80, 0.02))
        return mix(col, CHAR, 1.0 - smoothstep(0.35, 0.40, rn))
    if n[2] < -0.98:
        col = base(N, METAL_D)
        return mix(col, CHAR, band(rn, 0.72, 0.80, 0.02))
    col = base(N, CHAR)
    rim = np.clip(band(h, -0.1, 0.10, 0.006) + band(h, 0.90, 1.1, 0.006), 0.0, 1.0)
    col = mix(col, METAL_M, rim)
    col = mix(col, AMBER, band(h, 0.38, 0.62, 0.004))
    col = mix(col, SLATE, band(h, 0.482, 0.518, 0.003))
    col = mix(col, SLATE, vseams(th, FOUR) * 0.35 * (1.0 - rim))
    return col


def decoupler_radial_paint(p, n, uv, d):
    N = p.shape[0]
    u, v = uv[:, 0], uv[:, 1]
    edge = np.minimum(np.minimum(u, 1.0 - u), np.minimum(v, 1.0 - v))
    frame = 1.0 - smoothstep(0.085, 0.10, edge)
    col = base(N, CHAR)
    col = mix(col, METAL_M, frame)
    col = mix(col, AMBER, band(v, 0.44, 0.56, 0.006) * (1.0 - frame))
    return col


def docking_port_paint(p, n, uv, d):
    N = p.shape[0]
    r, th, h, rn = coords(p, d)
    if n[2] > 0.98:
        col = base(N, METAL_L)
        col = mix(col, SLATE, band(rn, 0.68, 0.75, 0.02))
        col = mix(col, METAL_D, band(rn, 0.34, 0.40, 0.015))
        return mix(col, CHAR, 1.0 - smoothstep(0.32, 0.36, rn))
    if n[2] < -0.98:
        col = base(N, METAL_D)
        col = mix(col, CHAR, band(rn, 0.68, 0.75, 0.02))
        return col
    col = base(N, METAL_M)
    rim = np.clip(band(h, -0.1, 0.09, 0.006) + band(h, 0.91, 1.1, 0.006), 0.0, 1.0)
    col = mix(col, METAL_L, rim)
    col = mix(col, SLATE, band(h, 0.38, 0.62, 0.004))
    col = mix(col, CREAM, band(h, 0.482, 0.518, 0.003) * 0.8)
    col = mix(col, SLATE, vseams(th, FOUR) * 0.35 * (1.0 - rim))
    return col


def battery_paint(p, n, uv, d):
    """The original off-white puck, kept for the battery (#1776)."""
    N = p.shape[0]
    r, th, h, rn = coords(p, d)
    if n[2] > 0.98:
        col = base(N, METAL_M)
        col = mix(col, SLATE, band(rn, 0.72, 0.79, 0.02))
        return mix(col, METAL_L, 1.0 - smoothstep(0.28, 0.33, rn))
    if n[2] < -0.98:
        col = base(N, METAL_D)
        return mix(col, CHAR, band(rn, 0.72, 0.79, 0.02))
    col = base(N, OFFWHITE)
    rim = np.clip(band(h, -0.1, 0.14, 0.006) + band(h, 0.86, 1.1, 0.006), 0.0, 1.0)
    col = mix(col, SLATE, rim)
    col = mix(col, SLATE, seam_line(h, 0.5, 0.005, 0.002) * 0.45)
    col = mix(col, SLATE, vseams(th, FOUR) * 0.35 * (1.0 - rim))
    return col


def striped_puck(p, n, uv, d, alt):
    """Puck wall with slanted hazard stripes alternating alt / YELLOW (#1776)."""
    N = p.shape[0]
    r, th, h, rn = coords(p, d)
    if n[2] > 0.98:
        col = base(N, METAL_M)
        col = mix(col, SLATE, band(rn, 0.72, 0.79, 0.02))
        return mix(col, METAL_L, 1.0 - smoothstep(0.28, 0.33, rn))
    if n[2] < -0.98:
        col = base(N, METAL_D)
        return mix(col, CHAR, band(rn, 0.72, 0.79, 0.02))
    col = base(N, HULL_DARK)
    rim = np.clip(band(h, -0.1, 0.12, 0.006) + band(h, 0.88, 1.1, 0.006), 0.0, 1.0)
    col = mix(col, METAL_D, rim)
    stripe = th * 12.0 + h * 2.5
    idx = np.floor(stripe)
    f = stripe - idx
    a = (idx.astype(np.int32) % 2) == 0
    hz = np.where(a[:, None], np.broadcast_to(alt, (N, 3)),
                  np.broadcast_to(YELLOW, (N, 3))).astype(np.float32)
    hz = mix(hz, SLATE, (1.0 - smoothstep(0.0, 0.08, np.minimum(f, 1.0 - f))) * 0.35)
    col = mix(col, hz, band(h, 0.16, 0.84, 0.02))
    col = mix(col, SLATE, vseams(th, FOUR) * 0.35)
    return col


def reaction_wheel_paint(p, n, uv, d):
    """Charcoal/yellow slanted hazard stripes; the RTG uses the same with red (#1776)."""
    return striped_puck(p, n, uv, d, CHAR)


def rtg_paint(p, n, uv, d):
    """Dark puck with slanted red/yellow hazard stripes (#1776)."""
    return striped_puck(p, n, uv, d, RED)


def mono_tank_paint(p, n, uv, d):
    """Dark monopropellant tank (#1776): plain charcoal with metal rims."""
    N = p.shape[0]
    r, th, h, rn = coords(p, d)
    if n[2] > 0.98:
        col = base(N, METAL_M)
        col = mix(col, SLATE, band(rn, 0.72, 0.79, 0.02))
        return mix(col, METAL_L, 1.0 - smoothstep(0.28, 0.33, rn))
    if n[2] < -0.98:
        col = base(N, METAL_D)
        return mix(col, CHAR, band(rn, 0.72, 0.79, 0.02))
    col = base(N, HULL_DARK)
    rim = np.clip(band(h, -0.1, 0.12, 0.006) + band(h, 0.88, 1.1, 0.006), 0.0, 1.0)
    col = mix(col, METAL_D, rim)
    col = mix(col, SLATE, vseams(th, FOUR) * 0.4 * (1.0 - rim))
    return col


def materials_pod_paint(p, n, uv, d):
    N = p.shape[0]
    r, th, h, rn = coords(p, d)
    if n[2] > 0.98:
        col = base(N, METAL_M)
        col = mix(col, SLATE, band(rn, 0.72, 0.79, 0.02))
        return mix(col, METAL_L, 1.0 - smoothstep(0.28, 0.33, rn))
    if n[2] < -0.98:
        col = base(N, METAL_D)
        return mix(col, CHAR, band(rn, 0.72, 0.79, 0.02))
    col = base(N, OCHRE)
    rim = np.clip(band(h, -0.1, 0.12, 0.006) + band(h, 0.88, 1.1, 0.006), 0.0, 1.0)
    col = mix(col, METAL_M, rim)
    col = mix(col, CHAR, seam_line(h, 0.5, 0.008, 0.003) * 0.75)
    col = mix(col, SLATE, vseams(th, FOUR) * 0.32 * (1.0 - rim))
    return col


def liftbody_paint(p, n, uv, d):
    N = p.shape[0]
    z = p[:, 2]
    span = d["rmax"]
    if abs(n[2]) > 0.98:                  # front/back hexagon ends
        col = base(N, METAL_D)
        return mix(col, CHAR, band(np.hypot(p[:, 0], p[:, 1]) / span, 0.0, 0.55, 0.08)
                   * 0.5)
    if n[1] < -0.98:                      # belly: heat shield
        col = base(N, _rgb(62, 60, 58))
        seam = 1.0 - smoothstep(0.0, 0.02, np.abs(z) / span)
        return mix(col, _rgb(44, 42, 40), seam * 0.7)
    if n[1] > 0.98:                       # upper skin
        col = base(N, WHITE)
        seam = 1.0 - smoothstep(0.0, 0.018, np.abs(z) / span)
        col = mix(col, SLATE, seam * 0.5)
        seam_x = 1.0 - smoothstep(0.0, 0.018, np.abs(p[:, 0]) / span)
        return mix(col, SLATE, seam_x * 0.4)
    col = base(N, METAL_M)                # chine panels (|n.y| ~ 0.9)
    seam = 1.0 - smoothstep(0.0, 0.02, np.abs(z) / span)
    return mix(col, SLATE, seam * 0.55)


def barometer_paint(p, n, uv, d):
    N = p.shape[0]
    u, v = uv[:, 0], uv[:, 1]
    edge = np.minimum(np.minimum(u, 1.0 - u), np.minimum(v, 1.0 - v))
    frame = 1.0 - smoothstep(0.085, 0.10, edge)
    col = base(N, METAL_L)
    col = mix(col, METAL_M, frame)
    rr = np.hypot(u - 0.5, v - 0.5)
    col = mix(col, SLATE, band(rr, 0.18, 0.215, 0.012))
    col = mix(col, CREAM, 1.0 - smoothstep(0.16, 0.18, rr))
    col = mix(col, CHAR, 1.0 - smoothstep(0.025, 0.035, rr))
    return col


def rcs_box_paint(p, n, uv, d):
    """One nozzle per face: the RCS box is a cube with a bell on each side (#1776)."""
    N = p.shape[0]
    u, v = uv[:, 0], uv[:, 1]
    edge = np.minimum(np.minimum(u, 1.0 - u), np.minimum(v, 1.0 - v))
    frame = 1.0 - smoothstep(0.10, 0.115, edge)
    col = base(N, METAL_M)
    col = mix(col, SLATE, frame)
    rr = np.hypot(u - 0.5, v - 0.5)
    col = mix(col, METAL_D, band(rr, 0.27, 0.32, 0.012))
    col = mix(col, CHAR, 1.0 - smoothstep(0.23, 0.27, rr))
    col = mix(col, _rgb(28, 30, 34), 1.0 - smoothstep(0.12, 0.16, rr))
    return col


def chute_paint(p, n, uv, d):
    """Canopy dome skin: 8 red/cream gores around u, rim hem and apex vent (#1776)."""
    N = p.shape[0]
    u, v = uv[:, 0], uv[:, 1]
    g = u * 8.0
    idx = np.floor(g)
    f = g - idx
    col = np.where((idx.astype(np.int32) % 2)[:, None] == 0,
                   np.broadcast_to(RED, (N, 3)), np.broadcast_to(CREAM, (N, 3))).astype(np.float32)
    seam = 1.0 - smoothstep(0.0, 0.05, np.minimum(f, 1.0 - f))
    col = mix(col, SLATE, seam * 0.45)
    col = col * (0.88 + 0.12 * np.sin(math.pi * np.clip(f, 0.0, 1.0)))[:, None]
    col = mix(col, SLATE, smoothstep(0.86, 0.97, v) * 0.55)
    col = mix(col, _rgb(58, 32, 28), (1.0 - smoothstep(0.045, 0.075, v)) * 0.85)
    return col


def chute_cap_paint(p, n, uv, d):
    """Stowed chute cap: cream drum with a red band, shallow cone above (#1776)."""
    N = p.shape[0]
    r, th, h, rn = coords(p, d)
    if n[2] < -0.98:
        col = base(N, METAL_D)
        return mix(col, CHAR, band(rn, 0.72, 0.79, 0.02))
    col = base(N, WHITE)
    col = mix(col, RED, band(h, 0.08, 0.33, 0.008))
    col = mix(col, SLATE, band(h, 0.405, 0.445, 0.006) * 0.75)
    col = mix(col, SLATE, band(h, 0.90, 0.93, 0.004) * 0.6)
    col = mix(col, SLATE, vseams(th, FOUR) * 0.35 * (1.0 - smoothstep(0.42, 0.45, h)))
    return col


def chute_radial_paint(p, n, uv, d):
    """Radial chute pack: cream face with a red band and slate frame (#1776)."""
    N = p.shape[0]
    u, v = uv[:, 0], uv[:, 1]
    edge = np.minimum(np.minimum(u, 1.0 - u), np.minimum(v, 1.0 - v))
    frame = 1.0 - smoothstep(0.075, 0.09, edge)
    col = base(N, WHITE)
    col = mix(col, RED, band(v, 0.36, 0.64, 0.015))
    col = mix(col, SLATE, frame)
    return col


# ---------------------------------------------------------------- plane & building skins

def surface_paint(p, n, uv, d, accent):
    """Wing/control-surface skin in WING_UV slots; accent is the painted tip band."""
    N = p.shape[0]
    u, v = uv[:, 0], uv[:, 1]
    col = base(N, _rgb(214, 214, 210))
    for key, kind in (("skin_top", "skin"), ("skin_bottom", "skin"),
                      ("edge_pos", "edge_pos"), ("edge_neg", "edge_neg"),
                      ("root", "root"), ("tip", "tip")):
        u0, v0, du, dv = WING_UV[key]
        m = ((u >= u0 - 1e-4) & (u <= u0 + du + 1e-4)
             & (v >= v0 - 1e-4) & (v <= v0 + dv + 1e-4))
        if not m.any():
            continue
        lu = np.clip((u - u0) / du, 0.0, 1.0)
        lv = np.clip((v - v0) / dv, 0.0, 1.0)
        if kind == "skin":
            c = base(N, _rgb(216, 216, 211) if key == "skin_top" else _rgb(196, 200, 205))
            for sx in (0.25, 0.5, 0.75):
                c = mix(c, SLATE, (1.0 - smoothstep(0.0, 0.006, np.abs(lu - sx))) * 0.42)
            c = mix(c, SLATE, (1.0 - smoothstep(0.0, 0.007, np.abs(lv - 0.5))) * 0.32)
            c = mix(c, SLATE, band(lu, 0.825, 0.84, 0.003) * 0.6)
            c = mix(c, accent, band(lu, 0.865, 0.975, 0.004) * 0.85)
        elif kind == "edge_pos":
            c = base(N, METAL_M)
            c = mix(c, SLATE, (1.0 - smoothstep(0.0, 0.012, np.abs(lu - 0.5))) * 0.45)
        elif kind == "edge_neg":
            c = base(N, METAL_D)
            c = mix(c, SLATE, (1.0 - smoothstep(0.0, 0.012, np.abs(lu - 0.5))) * 0.45)
        elif kind == "root":
            c = base(N, METAL_D)
            c = mix(c, SLATE, (1.0 - smoothstep(0.0, 0.012, np.abs(lu - 0.5))) * 0.45)
        else:
            c = base(N, METAL_M)
            c = mix(c, accent, band(lu, 0.32, 0.68, 0.03) * 0.8)
        col = np.where(m[:, None], c, col)
    return col


def wing_paint(p, n, uv, d):
    return surface_paint(p, n, uv, d, AMBER)


def aileron_paint(p, n, uv, d):
    return surface_paint(p, n, uv, d, ACCENT_GREEN)


def elevator_paint(p, n, uv, d):
    return surface_paint(p, n, uv, d, RED)


def rudder_paint(p, n, uv, d):
    return surface_paint(p, n, uv, d, ACCENT_BLUE)


def solar_panel_paint(p, n, uv, d):
    N = p.shape[0]
    if abs(n[0]) > 0.5:                       # the two 2x2 m faces: photovoltaic cells
        yn = p[:, 1] / d["rmax"]
        zn = ((p[:, 2] - d["zmin"]) / d["h"]) * 2.0 - 1.0
        g = 6.0
        gy = (yn * 0.5 + 0.5) * g
        gz = (zn * 0.5 + 0.5) * g
        cy = np.floor(gy)
        cz = np.floor(gz)
        fy = gy - cy
        fz = gz - cz
        tone = 1.0 + 0.10 * (((cy * 7.0 + cz * 13.0) % 5.0) / 4.0 - 0.5)
        cell = base(N, _rgb(26, 40, 80)) * tone[:, None]
        gap = np.minimum(np.minimum(fy, 1.0 - fy), np.minimum(fz, 1.0 - fz))
        line = 1.0 - smoothstep(0.035, 0.065, gap)
        col = mix(cell, _rgb(150, 160, 182), line * 0.9)
        edge = np.maximum(np.abs(yn), np.abs(zn))
        return mix(col, _rgb(176, 182, 190), smoothstep(0.90, 0.94, edge))
    col = base(N, _rgb(176, 182, 190))
    return mix(col, SLATE, (1.0 - smoothstep(0.0, 0.02, np.abs(p[:, 2]) / d["h"])) * 0.6)


def gear_paint(p, n, uv, d):
    N = p.shape[0]
    x, y, z = p[:, 0], p[:, 1], p[:, 2]
    ryz = np.hypot(y, z)
    wheel = (np.abs(x) <= 0.1105) & (ryz <= 0.352)
    rn = ryz / 0.35
    col = base(N, _rgb(142, 148, 156))        # strut post
    col = mix(col, SLATE, band(z, 0.255, 0.285, 0.008) * 0.6)
    col = mix(col, SLATE, band(z, 0.60, 0.63, 0.008) * 0.6)
    if abs(n[0]) > 0.7:                       # wheel hub caps
        c = base(N, METAL_M)
        c = mix(c, SLATE, band(rn, 0.62, 0.72, 0.03))
        c = mix(c, METAL_L, 1.0 - smoothstep(0.28, 0.34, rn))
        c = mix(c, CHAR, 1.0 - smoothstep(0.09, 0.14, rn))
    else:                                     # tyre tread
        th = (np.arctan2(z, y) / (2.0 * math.pi)) % 1.0
        c = base(N, _rgb(38, 40, 44))
        c = mix(c, _rgb(24, 25, 28),
                vseams(th, tuple(i / 24.0 for i in range(24)), 0.005, 0.002) * 0.6)
        c = mix(c, _rgb(52, 55, 60), band(np.abs(x) / 0.11, 0.70, 1.05, 0.08) * 0.5)
    return np.where(wheel[:, None], c, col)


def leg_paint(p, n, uv, d):
    N = p.shape[0]
    x, y, z = p[:, 0], p[:, 1], p[:, 2]
    rxy = np.hypot(x, y)
    pad = (z <= 0.0505) & (rxy <= 0.305)
    col = base(N, _rgb(142, 148, 156))        # strut + mount plate
    col = mix(col, SLATE, band(z, 1.02, 1.07, 0.02) * 0.45)
    col = mix(col, SLATE, band(z, 2.50, 2.54, 0.02) * 0.5)
    c = base(N, _rgb(46, 48, 52))
    c = mix(c, _rgb(66, 70, 76), band(rxy / 0.3, 0.84, 0.99, 0.05))
    if n[2] > 0.5:
        c = mix(c, METAL_M, 1.0 - smoothstep(0.30, 0.40, rxy / 0.3))
        c = mix(c, CHAR, 1.0 - smoothstep(0.10, 0.16, rxy / 0.3))
    return np.where(pad[:, None], c, col)


def jet_paint(p, n, uv, d):
    N = p.shape[0]
    x, y, z = p[:, 0], p[:, 1], p[:, 2]
    r = np.hypot(x, y)
    rn = r / d["rmax"]
    zn = ((z - d["zmin"]) / d["h"]) * 2.0 - 1.0   # -1 exhaust .. +1 mouth
    th = (np.arctan2(y, x) / (2.0 * math.pi)) % 1.0
    col = base(N, _rgb(178, 182, 188))             # outer cowl metal
    for h in (0.55, 0.0, -0.86):
        col = mix(col, SLATE, seam_line(zn, h, 0.025, 0.02) * 0.55)
    col = mix(col, AMBER, band(zn, 0.44, 0.60, 0.025) * 0.85)
    col = mix(col, SLATE, vseams(th, FOUR) * 0.35)
    radial = np.where(r > 1e-6, (x * n[0] + y * n[1]) / np.maximum(r, 1e-6), 0.0)
    interior = (radial < -0.15) | ((np.abs(n[2]) > 0.7) & (n[2] < 0.0))
    c_int = base(N, _rgb(56, 58, 62))
    c_int = mix(c_int, _rgb(78, 70, 62), smoothstep(0.5, 1.0, zn) * 0.5)
    col = np.where(interior[:, None], c_int, col)
    col = mix(col, METAL_L, smoothstep(0.92, 0.97, zn) * 0.8)     # lip crest ring
    plug = rn < 0.40                             # centrebody spinner
    c_plug = base(N, _rgb(92, 86, 78))
    c_plug = mix(c_plug, _rgb(60, 58, 56), band(zn, -0.9, -0.55, 0.06) * 0.6)
    c_plug = mix(c_plug, _rgb(132, 126, 116), smoothstep(0.10, 0.28, zn) * 0.8)
    return np.where(plug[:, None], c_plug, col)


def pad_paint(p, n, uv, d):
    """Space-port launch pad: hex frustum, z = 0 top deck, -10 skirt foot."""
    N = p.shape[0]
    r = np.hypot(p[:, 0], p[:, 1])
    z = p[:, 2]
    th = (np.arctan2(p[:, 1], p[:, 0]) / (2.0 * math.pi)) % 1.0
    if n[2] > 0.9:                            # top deck
        col = base(N, _rgb(150, 148, 142))
        col = mix(col, _rgb(162, 160, 152), 1.0 - smoothstep(2.6, 3.2, r))
        col = mix(col, _rgb(112, 110, 104), smoothstep(9.2, 9.7, r))
        for rr in (5.0, 8.0):
            col = mix(col, _rgb(112, 110, 104), seam_line(r, rr, 0.06, 0.04) * 0.55)
        col = mix(col, _rgb(112, 110, 104),
                  vseams(th, (0.0, 1 / 6, 2 / 6, 3 / 6, 4 / 6, 5 / 6), 0.003, 0.0015)
                  * 0.35 * smoothstep(4.8, 5.2, r))
        return mix(col, _rgb(198, 192, 176), band(r, 3.0, 3.25, 0.06) * 0.8)
    if n[2] < -0.9:
        return base(N, _rgb(92, 92, 88))
    col = base(N, _rgb(120, 118, 112))        # sloped skirt
    col = mix(col, _rgb(138, 136, 130), band(z, -1.4, -0.2, 0.15) * 0.5)
    col = mix(col, AMBER, band(z, -1.05, -0.72, 0.12) * 0.8)
    return mix(col, _rgb(92, 90, 86),
               vseams(th, (0.0, 1 / 6, 2 / 6, 3 / 6, 4 / 6, 5 / 6), 0.004, 0.002) * 0.7)


def runway_paint(p, n, uv, d):
    """Top-down runway canvas: u along the length, v across the width."""
    N = p.shape[0]
    u, v = uv[:, 0], uv[:, 1]
    col = base(N, _rgb(56, 59, 64))           # shoulder / underside strip
    deck = band(v, 0.056, 0.944, 0.004)
    dv = np.clip((v - 0.06) / 0.88, 0.0, 1.0)
    col = mix(col, _rgb(64, 67, 72), deck)
    tracks = np.zeros(N, np.float32)
    for c in (0.40, 0.60):
        tracks = np.maximum(tracks, 1.0 - smoothstep(0.0, 0.06, np.abs(dv - c)))
    col = mix(col, _rgb(53, 56, 61), tracks * deck * 0.5)
    edge = (1.0 - smoothstep(0.008, 0.018, np.abs(dv - 0.045))) \
         + (1.0 - smoothstep(0.008, 0.018, np.abs(dv - 0.955)))
    col = mix(col, _rgb(214, 212, 200), np.clip(edge, 0.0, 1.0) * deck * 0.9)
    dash = ((np.floor(u * 26.0) % 2.0) == 0.0) & (np.abs(dv - 0.5) < 0.016)
    col = mix(col, _rgb(220, 218, 205), dash.astype(np.float32) * deck * 0.9)
    lane = (dv * 12.0) % 1.0
    key = 1.0 - smoothstep(0.24, 0.32, np.abs(lane - 0.5))
    in_mid = band(dv, 0.20, 0.80, 0.01)
    ends = np.clip(1.0 - smoothstep(0.028, 0.036, u), 0.0, 1.0) \
         + np.clip(smoothstep(0.964, 0.972, u), 0.0, 1.0)
    return mix(col, _rgb(218, 216, 204), np.clip(ends * in_mid * key, 0.0, 1.0) * 0.85)


def station_paint(p, n, uv, d):
    N = p.shape[0]
    x, y, z = p[:, 0], p[:, 1], p[:, 2]
    col = base(N, _rgb(226, 223, 215))
    arm = (np.abs(x) > 3.2) | (np.abs(y) > 3.2)
    if arm.any():
        along = np.where(np.abs(x) > 3.2, x, y)
        across = np.where(np.abs(x) > 3.2, y, x)
        if abs(n[2]) > 0.5:                   # arm faces: solar arrays
            gx = (along + 20.0) / 1.25
            gy = (across + 1.5) / 1.0
            fx = gx - np.floor(gx)
            fy = gy - np.floor(gy)
            gap = np.minimum(np.minimum(fx, 1.0 - fx), np.minimum(fy, 1.0 - fy))
            c = mix(base(N, _rgb(30, 46, 88)),
                    _rgb(152, 162, 184), (1.0 - smoothstep(0.05, 0.10, gap)) * 0.9)
        else:                                 # arm sides: panelled truss
            c = base(N, _rgb(170, 176, 184))
            f = (along / 4.0) % 1.0
            c = mix(c, SLATE, (1.0 - smoothstep(0.0, 0.03, np.minimum(f, 1.0 - f))) * 0.6)
        col = np.where(arm[:, None], c, col)
    hub = ~arm
    if hub.any():
        ch = base(N, _rgb(226, 223, 215))
        if abs(n[2]) > 0.5:                   # hub caps: hatch rings
            r = np.hypot(x, y)
            ch = mix(ch, METAL_M, smoothstep(2.6, 2.9, r))
            ch = mix(ch, SLATE, band(r, 2.3, 2.55, 0.08))
            ch = mix(ch, METAL_D, 1.0 - smoothstep(1.5, 1.8, r))
            ch = mix(ch, CHAR, 1.0 - smoothstep(0.7, 0.95, r))
        else:                                 # hub walls: dark window band
            coord = np.where(abs(n[0]) > 0.5, y, x)
            win = band(z, -0.75, 0.75, 0.10)
            ch = mix(ch, _rgb(40, 50, 68), win)
            f = (coord / 1.5 + 0.5) % 1.0
            mull = 1.0 - smoothstep(0.03, 0.07, np.minimum(f, 1.0 - f))
            ch = mix(ch, _rgb(150, 156, 166), win * mull * 0.8)
        col = np.where(hub[:, None], ch, col)
    return col


def dock_paint(p, n, uv, d):
    N = p.shape[0]
    x, y, z = p[:, 0], p[:, 1], p[:, 2]
    col = base(N, _rgb(130, 136, 144))
    f = (z / 5.0) % 1.0
    col = mix(col, SLATE, (1.0 - smoothstep(0.04, 0.12, np.minimum(f, 1.0 - f) * 5.0)) * 0.55)
    if abs(n[2]) > 0.5:                       # end faces: bay door
        m = np.maximum(np.abs(x), np.abs(y))
        col = mix(col, _rgb(206, 196, 170), band(m, 6.2, 6.7, 0.15) * 0.85)
        col = mix(col, _rgb(40, 44, 52), 1.0 - smoothstep(5.7, 6.1, m))
        shut = ((y + 10.0) / 1.4) % 1.0
        col = mix(col, _rgb(60, 66, 76),
                  (1.0 - smoothstep(0.0, 0.08, np.minimum(shut, 1.0 - shut)))
                  * (1.0 - smoothstep(5.7, 6.1, m)) * 0.8)
        return col
    coord = np.where(abs(n[0]) > 0.5, y, x)
    win = band(z, -0.55, 0.55, 0.08) * (1.0 - smoothstep(8.5, 9.5, np.abs(coord)))
    pane = band((coord / 2.4) % 1.0, 0.18, 0.82, 0.06)
    return mix(col, _rgb(200, 208, 196), win * pane * 0.75)


def balloon_paint(p, n, uv, d):
    N = p.shape[0]
    u, v = uv[:, 0], uv[:, 1]
    col = base(N, _rgb(230, 226, 214))
    mb = v < 0.62                              # balloon envelope: 12 gores
    if mb.any():
        uu = np.mod(u, 1.0)
        lv = np.clip((v - 0.02) / 0.58, 0.0, 1.0)
        g = uu * 12.0
        gi = np.floor(g)
        alt = (gi.astype(np.int32) % 2 == 0)
        cb = np.where(alt[:, None], np.broadcast_to(_rgb(232, 228, 216), (N, 3)),
                      np.broadcast_to(_rgb(214, 206, 190), (N, 3))).astype(np.float32)
        ff = g - gi
        cb = mix(cb, _rgb(150, 142, 128),
                 (1.0 - smoothstep(0.0, 0.04, np.minimum(ff, 1.0 - ff))) * 0.5)
        for s in (0.30, 0.62):
            cb = mix(cb, _rgb(170, 160, 146),
                     (1.0 - smoothstep(0.0, 0.012, np.abs(lv - s))) * 0.35)
        col = np.where(mb[:, None], cb, col)
    md = (v >= 0.62) & (v < 0.82)              # deck: hex landing pad
    if md.any():
        dx = (u - 0.5) * 2.0
        lv = np.clip((v - 0.64) / 0.16, 0.0, 1.0)
        dy = (lv - 0.5) * 2.0
        hd = np.maximum(np.abs(dy), np.maximum(np.abs(0.866025 * dx + 0.5 * dy),
                                               np.abs(0.866025 * dx - 0.5 * dy))) / 0.866025
        th = (np.arctan2(dy, dx) / (2.0 * math.pi)) % 1.0
        cd = base(N, _rgb(150, 155, 162))
        cd = mix(cd, _rgb(120, 126, 134), smoothstep(0.86, 0.92, hd))
        cd = mix(cd, SLATE, band(hd, 0.54, 0.56, 0.015) * 0.55)
        cd = mix(cd, SLATE, vseams(th, (0.0, 1 / 6, 2 / 6, 3 / 6, 4 / 6, 5 / 6),
                                   0.004, 0.002) * 0.35 * (1.0 - smoothstep(0.5, 0.55, hd)))
        cd = mix(cd, AMBER, band(hd, 0.78, 0.84, 0.015) * 0.85)
        cd = mix(cd, CHAR, 1.0 - smoothstep(0.09, 0.13, hd))
        col = np.where(md[:, None], cd, col)
    mt = v >= 0.82                             # tethers: dark cable
    if mt.any():
        lv = np.clip((v - 0.84) / 0.12, 0.0, 1.0)
        ct = base(N, _rgb(76, 80, 88))
        tw = 0.5 + 0.5 * np.sin(2.0 * math.pi * (6.0 * u + 8.0 * lv))
        ct = mix(ct, _rgb(100, 104, 112), tw * 0.3)
        col = np.where(mt[:, None], ct, col)
    return col


KERBAL_GREEN = _rgb(*KERBAL_RGB)


def kerbal_paint(p, n, uv, d):
    """Cucumber skin: base green, seven ribbed ridges, pale warted bumps, stem/scars."""
    N = p.shape[0]
    x, y, z = p[:, 0], p[:, 1], p[:, 2]
    r = np.hypot(x, y)
    th = np.arctan2(y, x)
    h = (z - d["zmin"]) / d["h"]
    col = base(N, KERBAL_GREEN)
    # Longitudinal ribs: the geometry's seven wavy ridges (gen_kerbal.ridge_cos).
    ridge = np.cos(RIDGES * th + 0.35 * np.sin(3.0 * math.pi * h))
    col = col * (0.91 + 0.11 * (0.5 + 0.5 * ridge))[:, None]
    col = mix(col, KERBAL_GREEN * 0.74, (1.0 - smoothstep(-0.95, -0.45, ridge)) * 0.45)
    # Broad mottled patches so the skin is not one flat coat.
    q = (p / 0.75).astype(np.float32)
    blot = _trilerp(_table(9001), (q * 2.4 + 0.37) % 1.0)
    col = col * (0.94 + 0.12 * blot)[:, None]
    # Warts at the same (theta, z) as the geometric bumps: pale spot, soft dark rim.
    for wt, wz, amp, st, sz in WARTS:
        dth = (th - wt + math.pi) % (2.0 * math.pi) - math.pi
        w = np.exp(-0.5 * ((dth / st) ** 2 + ((z - wz) / sz) ** 2))
        rim = np.exp(-0.5 * ((dth / (st * 1.9)) ** 2 + ((z - wz) / (sz * 1.9)) ** 2))
        col = mix(col, KERBAL_GREEN * _rgb(1.16, 1.04, 0.68),
                  np.clip(w * 1.15, 0.0, 1.0) * 0.75)
        col = mix(col, KERBAL_GREEN * 0.72, np.clip(rim - w, 0.0, 1.0) * 0.55)
    # Blossom scar on the bottom pole: dark olive ring, pale centre.
    d_bot = np.sqrt(r * r + (z - d["zmin"]) ** 2)
    col = mix(col, _rgb(58, 58, 34), (1.0 - smoothstep(0.020, 0.060, d_bot)) * 0.85)
    col = mix(col, _rgb(122, 108, 62), (1.0 - smoothstep(0.004, 0.018, d_bot)) * 0.8)
    # Top taper + stem nub: olive green, darker up the stem, pale cut tip.
    col = mix(col, _rgb(104, 108, 46), smoothstep(0.895, 0.945, h))
    col = mix(col, _rgb(70, 74, 34), smoothstep(0.95, 0.99, h) * 0.6)
    d_top = np.sqrt(r * r + (z - (d["zmin"] + d["h"])) ** 2)
    col = mix(col, _rgb(150, 132, 72), (1.0 - smoothstep(0.004, 0.016, d_top)) * 0.75)
    return col


# family -> (mesh or None, output png name, painter, grain seed, size)
FAMILIES = {
    "capsule":         ("meshes/capsule.obj", "capsule.png", capsule_paint, 101, 512),
    "capsule_cyl":     ("meshes/capsule_cyl_r1h2.obj", "capsule_cyl.png", capsule_cyl_paint, 102, 512),
    "fuel_tank":       ("meshes/tank_r1h1.obj", "fuel_tank.png", tank_paint, 103, 512),
    "liftbody":        ("meshes/liftbody_4m.obj", "liftbody.png", liftbody_paint, 104, 512),
    "engine":          ("meshes/engine.obj", "engine.png", engine_paint, 105, 512),
    "nose_cone":       ("meshes/nose_cone_r1h3.obj", "nose_cone.png", nose_cone_paint, 106, 512),
    # r1h2's lathe atlas is not r1h3's: the packing came out different, so it gets its
    # own canvas rather than sampling r1h3's islands (caught in the #1774 review).
    "nose_cone_r1h2":  ("meshes/nose_cone_r1h2.obj", "nose_cone_r1h2.png", nose_cone_paint, 117, 512),
    "nose_cap":        ("meshes/nose_cap.obj", "nose_cap.png", nose_cap_paint, 107, 512),
    "adapter":         ("meshes/adapter_r1to1.5.obj", "adapter.png", adapter_paint, 108, 512),
    "decoupler":       ("meshes/decoupler_r1.obj", "decoupler.png", decoupler_paint, 109, 512),
    "decoupler_radial": ("meshes/decoupler_radial.obj", "decoupler_radial.png",
                         decoupler_radial_paint, 110, 512),
    "docking_port":    ("meshes/docking_port_r1.obj", "docking_port.png", docking_port_paint, 111, 512),
    "reaction_wheel":  ("meshes/reaction_wheel_r1h0.25.obj", "reaction_wheel.png",
                        reaction_wheel_paint, 112, 512),
    # The four pucks share one mesh/UV; battery/rtg/mono_tank get their own skins (#1776).
    "battery":         ("meshes/reaction_wheel_r1h0.25.obj", "battery.png", battery_paint, 132, 512),
    "rtg":             ("meshes/reaction_wheel_r1h0.25.obj", "rtg.png", rtg_paint, 133, 512),
    "mono_tank":       ("meshes/reaction_wheel_r1h0.25.obj", "mono_tank.png", mono_tank_paint, 134, 512),
    "materials_pod":   ("meshes/materials_pod.obj", "materials_pod.png", materials_pod_paint, 113, 512),
    "barometer":       ("meshes/barometer.obj", "barometer.png", barometer_paint, 114, 512),
    "rcs_box":         ("meshes/rcs_box.obj", "rcs_box.png", rcs_box_paint, 115, 128),
    "chute":           (None, "chute.png", chute_paint, 116, 256),
    "chute_cap":       ("meshes/chute_cap.obj", "chute_cap.png", chute_cap_paint, 138, 512),
    "chute_radial":    ("meshes/chute_radial.obj", "chute_radial.png", chute_radial_paint, 139, 256),
    # The EVA kerbal: the v1 sentient gherkin (KERBAL_RGB base so the roster tint applies).
    "kerbal":          ("meshes/kerbal.obj", "kerbal.png", kerbal_paint, 131, 512),
    # Plane parts (#1774): one skin shared by every wing and control surface.
    "wing":            ("meshes/wing_r1h1.obj", "wing.png", wing_paint, 120, 1024),
    "aileron":         ("meshes/fin_r1h2.obj", "aileron.png", aileron_paint, 135, 1024),
    "elevator":        ("meshes/fin_r1h2.obj", "elevator.png", elevator_paint, 136, 1024),
    "rudder":          ("meshes/fin_r1h2.obj", "rudder.png", rudder_paint, 137, 1024),
    "gear":            ("meshes/gear.obj", "gear.png", gear_paint, 121, 512),
    "leg":             ("meshes/leg.obj", "leg.png", leg_paint, 122, 512),
    "jet":             ("meshes/jet.obj", "jet_engine.png", jet_paint, 123, 512),
    "jet_small":       ("meshes/jet_r0.25h1.obj", "jet_engine_small.png", jet_paint, 124, 512),
    "solar_panel":     ("meshes/solar_panel.obj", "solar_panel.png", solar_panel_paint, 125, 512),
    # Buildings (#1774).
    "space_port":      ("meshes/space_port.obj", "space_port.png", pad_paint, 126, 512),
    "runway":          ("meshes/runway.obj", "runway.png", runway_paint, 127, 512),
    "station":         ("meshes/station.obj", "station.png", station_paint, 128, 512),
    "spacedock":       ("meshes/spacedock.obj", "spacedock.png", dock_paint, 129, 512),
    "balloon_platform": ("meshes/balloon_platform.obj", "balloon_platform.png",
                         balloon_paint, 130, 512),
}

# Families whose meshes wrap u past 1 (spherical balloons, cylindrical tethers).
WRAP_U = {"balloon_platform"}


# ---------------------------------------------------------------- baking

def read_obj(path):
    verts, uvs, faces = [], [], []
    with open(path) as fh:
        for line in fh:
            t = line.split()
            if not t:
                continue
            if t[0] == "v":
                verts.append((float(t[1]), float(t[2]), float(t[3])))
            elif t[0] == "vt":
                uvs.append((float(t[1]), float(t[2])))
            elif t[0] == "f":
                corner = []
                for tok in t[1:]:
                    q = tok.split("/")
                    vi = int(q[0])
                    vi = vi - 1 if vi > 0 else len(verts) + vi
                    ti = int(q[1]) if len(q) > 1 and q[1] else None
                    if ti is not None:
                        ti = ti - 1 if ti > 0 else len(uvs) + ti
                    corner.append((vi, ti))
                faces.append(corner)
    return np.array(verts, dtype=np.float64), np.array(uvs, dtype=np.float64), faces


def newell(pts):
    nx = ny = nz = 0.0
    n = len(pts)
    for i in range(n):
        x1, y1, z1 = pts[i]
        x2, y2, z2 = pts[(i + 1) % n]
        nx += (y1 - y2) * (z1 + z2)
        ny += (z1 - z2) * (x1 + x2)
        nz += (x1 - x2) * (y1 + y2)
    m = math.sqrt(nx * nx + ny * ny + nz * nz)
    if m == 0.0:
        return None
    return np.array([nx / m, ny / m, nz / m], dtype=np.float32)


def paint_tri(P, T, n, painter, d, L, seed, rgb, mask):
    H, W = mask.shape
    x = T[:, 0] * H          # uv is scaled by the canvas HEIGHT: wrap canvases are 2x wide
    y = (1.0 - T[:, 1]) * H
    x0 = max(int(math.floor(x.min())) - 1, 0)
    x1 = min(int(math.ceil(x.max())) + 1, W - 1)
    y0 = max(int(math.floor(y.min())) - 1, 0)
    y1 = min(int(math.ceil(y.max())) + 1, H - 1)
    if x1 < x0 or y1 < y0:
        return
    det = (y[1] - y[2]) * (x[0] - x[2]) + (x[2] - x[1]) * (y[0] - y[2])
    if abs(det) < 1e-12:
        return
    X, Y = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
    w0 = ((y[1] - y[2]) * (X - x[2]) + (x[2] - x[1]) * (Y - y[2])) / det
    w1 = ((y[2] - y[0]) * (X - x[2]) + (x[0] - x[2]) * (Y - y[2])) / det
    w2 = 1.0 - w0 - w1
    eps = 1e-6
    inside = (w0 >= -eps) & (w1 >= -eps) & (w2 >= -eps)
    if not inside.any():
        return
    ii = np.nonzero(inside)
    ww = np.stack([w0[ii], w1[ii], w2[ii]], axis=1).astype(np.float32)
    pos = ww @ P.astype(np.float32)
    uvp = ww @ T.astype(np.float32)
    col = painter(pos, n, uvp, d)
    col = grain(col, pos / L, seed)
    yy = np.arange(y0, y1 + 1)[ii[0]]
    xx = np.arange(x0, x1 + 1)[ii[1]]
    rgb[yy, xx] = np.clip(col, 0.0, 255.0)
    mask[yy, xx] = True
    return int(yy.size)


def bleed(rgb, mask, passes=6):
    """Spread island colours into the gutter so minified texels stay painted."""
    for _ in range(passes):
        acc = np.zeros_like(rgb)
        cnt = np.zeros(mask.shape, dtype=np.float32)
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            sm = np.zeros_like(mask)
            sc = np.zeros_like(rgb)
            ys0, ys1 = max(dy, 0), mask.shape[0] + min(dy, 0)
            xs0, xs1 = max(dx, 0), mask.shape[1] + min(dx, 0)
            yd0, yd1 = max(-dy, 0), mask.shape[0] + min(-dy, 0)
            xd0, xd1 = max(-dx, 0), mask.shape[1] + min(-dx, 0)
            sm[yd0:yd1, xd0:xd1] = mask[ys0:ys1, xs0:xs1]
            sc[yd0:yd1, xd0:xd1] = rgb[ys0:ys1, xs0:xs1]
            acc += sc * sm[..., None]
            cnt += sm
        grow = (~mask) & (cnt > 0)
        rgb[grow] = acc[grow] / cnt[grow][:, None]
        mask |= grow
    if not mask.all():
        if mask.any():
            rgb[~mask] = rgb[mask].mean(axis=0)
        else:
            rgb[:] = 128.0


def bake(family):
    mesh, png_name, painter, seed, size = FAMILIES[family]
    if mesh is None:
        rgb = np.zeros((size, size, 3), dtype=np.float32)
        mask = np.zeros((size, size), dtype=bool)
        xs = (np.arange(size) + 0.5) / size
        X, Y = np.meshgrid(xs, xs[::-1])
        uv = np.stack([X.ravel(), Y.ravel()], axis=1)
        pos = np.zeros((uv.shape[0], 3), dtype=np.float32)
        d = {"zmin": 0.0, "h": 1.0, "rmax": 1.0}
        col = painter(pos, np.array([0, 0, 1], np.float32), uv, d)
        col = grain(col, pos, seed)
        rgb[:] = np.clip(col.reshape(size, size, 3), 0.0, 255.0)
        mask[:] = True
    else:
        verts, uvs, faces = read_obj(os.path.join(REPO_RES, mesh))
        zmin, zmax = float(verts[:, 2].min()), float(verts[:, 2].max())
        rmax = float(np.hypot(verts[:, 0], verts[:, 1]).max())
        d = {"zmin": zmin, "h": max(zmax - zmin, 1e-6), "rmax": max(rmax, 1e-6)}
        L = max(rmax, (zmax - zmin) * 0.5)
        wrap = family in WRAP_U
        umax = 2.0 if wrap else 1.0
        if not (uvs >= -1e-4).all() or not (uvs[:, 0] <= umax + 1e-4).all() \
                or not (uvs[:, 1] <= 1.0 + 1e-4).all():
            raise ValueError("%s: UVs leave the canvas" % mesh)
        cw = size * 2 if wrap else size
        rgb = np.zeros((size, cw, 3), dtype=np.float32)
        mask = np.zeros((size, cw), dtype=bool)
        painted_total = 0
        zero_faces = 0
        for f in faces:
            if any(ti is None for _, ti in f):
                continue
            P = np.array([verts[vi] for vi, _ in f], dtype=np.float64)
            T = np.array([uvs[ti] for _, ti in f], dtype=np.float64)
            n = newell(P)
            if n is None:
                continue
            painted = 0
            for k in range(1, len(f) - 1):
                painted += paint_tri(np.array([P[0], P[k], P[k + 1]]),
                                     np.array([T[0], T[k], T[k + 1]]),
                                     n, painter, d, L, seed, rgb, mask) or 0
            if painted == 0:
                zero_faces += 1
            painted_total += painted
        # A dense mesh (the balloon platform's 7848 triangles) may have a sliver under
        # one texel; a collapsed UV collapses the whole mesh and still fails here.
        if painted_total == 0 or zero_faces > max(2, len(faces) // 50):
            raise ValueError("%s: %d faces rasterised to zero texels" % (mesh, zero_faces))
        if wrap:
            ext = mask[:, size:2 * size]
            folded = rgb[:, :size].copy()
            fmask = mask[:, :size].copy()
            folded[ext] = rgb[:, size:2 * size][ext]
            fmask |= ext
            rgb, mask = folded, fmask
        bleed(rgb, mask)
    return np.rint(np.clip(rgb, 0.0, 255.0)).astype(np.uint8)


HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(os.path.dirname(HERE))
REPO_RES = os.path.join(REPO_ROOT, "res")


def uv_sig(rel_mesh):
    _, uvs, faces = read_obj(os.path.join(REPO_RES, rel_mesh))
    return sorted(tuple((round(uvs[ti][0], 4), round(uvs[ti][1], 4))
                        for _, ti in f) for f in faces)


def layout_mismatches():
    """Parts wearing a baked canvas must share its source mesh's UV layout (#1774).

    Two families with different atlases (nose_cone r1h2 vs r1h3) would otherwise
    sample each other's islands, which reads as paint on the wrong faces.
    """
    entries = []
    for rel, key in (("data/parts.json", "parts"), ("data/buildings.json", "buildings")):
        path = os.path.join(REPO_RES, rel)
        if os.path.exists(path):
            with open(path) as fh:
                entries.extend(json.load(fh)[key])
    out = []
    for family, (mesh, png_name, _, _, _) in sorted(FAMILIES.items()):
        if mesh is None:
            continue
        base = uv_sig(mesh)
        users = {p["mesh"] for p in entries
                 if p.get("texture") == "textures/" + png_name and p.get("mesh")}
        for m in sorted(users):
            if m != mesh and uv_sig(m) != base:
                out.append("%s (%s): %s does not share %s's UV layout"
                           % (png_name, family, m, mesh))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    add_args(ap)
    ap.add_argument("--family", action="append", choices=sorted(FAMILIES),
                    help="bake one family (repeatable); default all")
    ap.add_argument("--check", action="store_true",
                    help="compare against the shipped PNGs, write nothing")
    a = ap.parse_args()

    bad = layout_mismatches()
    for line in bad:
        print("error: " + line)
    if bad:
        return 1

    names = a.family or sorted(FAMILIES)
    changed = 0
    for name in names:
        data = bake(name)
        png_name = FAMILIES[name][1]
        img = Image.fromarray(data, "RGB")
        if a.check:
            shipped = os.path.join(REPO_RES, "textures", png_name)
            cur = np.asarray(Image.open(shipped).convert("RGB"))
            if cur.shape != data.shape or not np.array_equal(cur, data):
                print("%s: differs" % png_name)
                changed += 1
            else:
                print("%s: matches" % png_name)
            continue
        dst = ship(a.out, "textures", png_name, force=a.force)
        img.save(dst)
        print("wrote %s (%dx%d)" % (dst, data.shape[1], data.shape[0]))
    if a.check and changed:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

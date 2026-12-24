#!/usr/bin/env python3
"""Generate res/meshes/kerbal.obj: the v1 sentient gherkin, limbless and faceless (axis +Z).

The kerbal is a cucumber, not a person-in-a-suit: the whole model is one lumpy
gherkin standing upright on its blossom end, with a little stem nub at the top,
longitudinal ridges and a handful of warts. No face, no limbs, no backpack --
those wait on a future suit/jetpack item system. The envelope is kept at the
old placeholder's 0.75 m x 0.398 m so PartDef radius/height, mass and the EVA
ladder/rest laws do not move. The baked skin is gen_part_textures.py's `kerbal`
family, painted in KERBAL_RGB (kKerbalBaseGreen) so the roster complexion tint
still turns each kerbal their own shade.
"""
import argparse
import math

import numpy as np

import repack_uv
import smooth_normals
from gen_out import add_args, ship

H = 0.75
Z0 = -H / 2.0
Z1 = H / 2.0
N_SEG = 24
# Widest horizontal span: half-extent 0.199 m rounds to the old PartDef radius.
SPAN = 0.3978

KERBAL_RGB = (60, 200, 60)     # kKerbalBaseGreen, mirrored by src/crew.h

# (theta rad, z m, amplitude m, sigma_theta rad, sigma_z m): warts shared with
# gen_part_textures' kerbal painter so the painted spot sits on the geometric bump.
WARTS = [
    (0.55, -0.22, 0.012, 0.45, 0.040),
    (2.30, -0.08, 0.010, 0.40, 0.034),
    (4.10, -0.26, 0.013, 0.50, 0.042),
    (1.15,  0.10, 0.011, 0.42, 0.036),
    (3.35,  0.06, 0.009, 0.38, 0.032),
    (5.10,  0.16, 0.012, 0.45, 0.038),
    (0.15, -0.05, 0.010, 0.40, 0.034),
    (2.95, -0.30, 0.011, 0.42, 0.036),
]
RIDGES = 7
RIDGE_AMP = 0.022

# (z, r) silhouette controls from blossom end (bottom) to the stem tip: rounded bottom,
# slightly fuller lower body, taper toward the neck, then a small stem nub.
PROFILE = [
    (-0.3750, 0.000),
    (-0.3725, 0.035),
    (-0.3610, 0.075),
    (-0.3410, 0.113),
    (-0.3110, 0.145),
    (-0.2660, 0.170),
    (-0.2010, 0.187),
    (-0.1010, 0.197),
    (-0.0010, 0.199),
    ( 0.0790, 0.196),
    ( 0.1490, 0.188),
    ( 0.2090, 0.174),
    ( 0.2540, 0.151),
    ( 0.2890, 0.113),
    ( 0.3140, 0.070),
    ( 0.3310, 0.038),
    ( 0.3420, 0.026),
    ( 0.3510, 0.024),
    ( 0.3630, 0.023),
    ( 0.3690, 0.018),
    ( 0.3725, 0.010),
    ( 0.3750, 0.000),
]


def ridge_cos(theta, z):
    h = (z - Z0) / H
    return math.cos(RIDGES * theta + 0.35 * math.sin(3.0 * math.pi * h))


def radius_at(z, r0, theta):
    """Profile radius + gentle longitudinal ridges + warts at this (z, theta)."""
    r = r0 * (1.0 + RIDGE_AMP * ridge_cos(theta, z))
    for wt, wz, amp, st, sz in WARTS:
        dth = (theta - wt + math.pi) % (2.0 * math.pi) - math.pi
        r += amp * math.exp(-0.5 * ((dth / st) ** 2 + ((z - wz) / sz) ** 2))
    return r


def build():
    # Rings: every PROFILE entry with a non-zero radius; the zero-radius ends become poles.
    rings = [(z, r) for z, r in PROFILE if r > 0.0]
    verts = [(0.0, 0.0, Z0)]          # bottom pole
    ring_start = []
    for z, r0 in rings:
        ring_start.append(len(verts))
        for k in range(N_SEG):
            th = 2.0 * math.pi * k / N_SEG
            rr = radius_at(z, r0, th)
            verts.append((rr * math.cos(th), rr * math.sin(th), z))
    top_pole = len(verts)
    verts.append((0.0, 0.0, Z1))

    # Recentre and normalise the horizontal span to SPAN so mesh_geom mints radius 0.199.
    arr = np.array(verts, dtype=float)
    arr[:, 0] -= 0.5 * (arr[:, 0].min() + arr[:, 0].max())
    arr[:, 1] -= 0.5 * (arr[:, 1].min() + arr[:, 1].max())
    sx = arr[:, 0].max() - arr[:, 0].min()
    sy = arr[:, 1].max() - arr[:, 1].min()
    scale = SPAN / max(sx, sy)
    arr[:, 0] *= scale
    arr[:, 1] *= scale
    verts = [tuple(float(x) for x in v) for v in arr]

    faces = []
    r0 = ring_start[0]
    for k in range(N_SEG):            # bottom cap, outward -Z
        k1 = (k + 1) % N_SEG
        faces.append((0, r0 + k1, r0 + k))
    for i in range(len(rings) - 1):   # bands
        a = ring_start[i]
        b = ring_start[i + 1]
        for k in range(N_SEG):
            k1 = (k + 1) % N_SEG
            faces.append((a + k, a + k1, b + k1, b + k))
    a = ring_start[-1]
    for k in range(N_SEG):            # top cap, outward +Z
        k1 = (k + 1) % N_SEG
        faces.append((a + k, a + k1, top_pole))
    return verts, faces


def face_normal(verts, face):
    nx = ny = nz = 0.0
    n = len(face)
    for i in range(n):
        x1, y1, z1 = verts[face[i]]
        x2, y2, z2 = verts[face[(i + 1) % n]]
        nx += (y1 - y2) * (z1 + z2)
        ny += (z1 - z2) * (x1 + x2)
        nz += (x1 - x2) * (y1 + y2)
    m = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
    return (nx / m, ny / m, nz / m)


def obj_text(verts, faces):
    out = ["# gen_kerbal.py: the v1 sentient cucumber\n"]
    for v in verts:
        out.append("v %.8f %.8f %.8f\n" % v)
    for f in faces:
        nx, ny, nz = face_normal(verts, f)
        out.append("vn %.6f %.6f %.6f\n" % (nx + 0.0, ny + 0.0, nz + 0.0))
    for fi, f in enumerate(faces):
        out.append("f " + " ".join("%d//%d" % (vi + 1, fi + 1) for vi in f) + "\n")
    text = "".join(out)
    text, _ = smooth_normals.smooth(text)
    text, _ = repack_uv.repack_text(text)
    return text


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    add_args(ap)
    ap.add_argument("--dry-run", action="store_true",
                    help="print the geometry without writing")
    a = ap.parse_args()

    verts, faces = build()
    arr = np.array(verts)
    ext = arr.max(axis=0) - arr.min(axis=0)
    radius = round(max(ext[0], ext[1]) / 2.0, 3)
    height = round(float(ext[2]), 3)
    print("kerbal cucumber: radius=%.3f m height=%.3f m, %d verts, %d faces, %d warts"
          % (radius, height, len(verts), len(faces), len(WARTS)))
    assert radius == 0.199 and height == 0.75, (radius, height)

    if a.dry_run:
        print("[dry-run] not writing")
        return

    text = obj_text(verts, faces)
    obj_path = ship(a.out, "meshes", "kerbal.obj", force=a.force)
    with open(obj_path, "w") as f:
        f.write(text)
    print("wrote %s" % obj_path)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Generate the balloon-platform meshes: a hexagonal deck (the collider) and
the full visual (deck + six balloons on long tethers). The deck top is local
z=0 -- the building origin convention (space_port.obj): a spawn rests its gear
on the pose origin. Balloons and tethers are VISUAL ONLY: the collision mesh is
the deck alone, so a ship passes through the balloons (v1, by design).

Sizing story (reports/air-buildings2026_11_14): at 56 km on Venus a 10 t
platform needs ~13,500 m3 of helium; six balloons r=8.5 m carry ~15,400 m3
(~14% margin). Tethers ~60 m for visual impact.
"""
import argparse
import math
import numpy as np
import trimesh

from gen_out import add_args, ship
import repack_uv


DECK_R = 40.0      # hex circumradius: 80 m across corners
DECK_T = 2.0       # slab thickness, below z=0
BALLOON_R = 8.5
BALLOON_Z = 68.0   # balloon centre height -> ~60 m tethers
TETHER_R = 0.15
TETHER_RING = 32.0   # tether anchor ring, inside the deck edge
N = 6

# UV bands in balloon_platform.png (#1774): balloons take the full width so their
# azimuth wrap lands on the texture edge (GL_REPEAT); the deck and tethers get
# their own rows below.
BALLOON_BAND = (0.02, 0.60)
DECK_BAND = (0.64, 0.80)
TETHER_BAND = (0.84, 0.96)


def _centres():
    return [(TETHER_RING * math.cos(2.0 * math.pi * i / N),
             TETHER_RING * math.sin(2.0 * math.pi * i / N)) for i in range(N)]


def platform_uvs(verts, faces):
    """Per-corner UVs: sphere around each balloon, planar deck, cylinders for tethers."""
    centres = _centres()
    out = []
    for _, corners in faces:
        pts = [verts[vi] for vi, _ in corners]
        cx = [sum(p[k] for p in pts) / len(pts) for k in range(3)]
        rad = math.hypot(cx[0], cx[1])
        dmin = min(math.sqrt((cx[0] - c[0]) ** 2 + (cx[1] - c[1]) ** 2
                             + (cx[2] - BALLOON_Z) ** 2) for c in centres)
        if dmin <= BALLOON_R + 0.2:               # balloon skins (bottom cap sits at 59.5)
            bx, by = min(centres, key=lambda c: math.hypot(cx[0] - c[0], cx[1] - c[1]))
            us, vs = [], []
            for p in pts:
                dx, dy, dz = p[0] - bx, p[1] - by, p[2] - BALLOON_Z
                r = math.sqrt(dx * dx + dy * dy + dz * dz) or 1.0
                us.append(math.atan2(dy, dx) / (2.0 * math.pi) + 0.5)
                vs.append(math.asin(max(-1.0, min(1.0, dz / r))) / math.pi + 0.5)
            if max(us) - min(us) > 0.5:
                us = [u + 1.0 if u < 0.5 else u for u in us]
            out.append([(u, BALLOON_BAND[0] + (BALLOON_BAND[1] - BALLOON_BAND[0]) * v)
                        for u, v in zip(us, vs)])
        elif cx[2] <= 1.0 and rad <= DECK_R + 4.0:   # deck, planar from above
            out.append([(0.5 + p[0] / (2.0 * DECK_R),
                         DECK_BAND[0] + (DECK_BAND[1] - DECK_BAND[0])
                         * (0.5 + p[1] / (2.0 * DECK_R))) for p in pts])
        else:                                     # tethers, cylinder per anchor
            k = int(round(math.atan2(cx[1], cx[0]) / (2.0 * math.pi / N)))
            tx, ty = centres[k % N]
            us, vs = [], []
            for p in pts:
                us.append(math.atan2(p[1] - ty, p[0] - tx) / (2.0 * math.pi) + 0.5)
                vs.append(max(0.0, min(1.0, p[2] / 60.0)))
            if max(us) - min(us) > 0.5:
                us = [u + 1.0 if u < 0.5 else u for u in us]
            out.append([(u, TETHER_BAND[0] + (TETHER_BAND[1] - TETHER_BAND[0]) * v)
                        for u, v in zip(us, vs)])
    return out


def deck():
    d = trimesh.creation.cylinder(radius=DECK_R, height=DECK_T, sections=N)
    d.apply_translation([0, 0, -DECK_T / 2.0])   # top at z=0
    return d


def visual():
    parts = [deck()]
    for i in range(N):
        a = 2.0 * np.pi * i / N
        x, y = TETHER_RING * np.cos(a), TETHER_RING * np.sin(a)
        b = trimesh.creation.icosphere(subdivisions=3, radius=BALLOON_R)
        b.apply_translation([x, y, BALLOON_Z])
        parts.append(b)
        tether_h = BALLOON_Z - BALLOON_R
        t = trimesh.creation.cylinder(radius=TETHER_R, height=tether_h, sections=6)
        t.apply_translation([x, y, tether_h / 2.0])
        parts.append(t)
    return trimesh.util.concatenate(parts)


def main():
    ap = argparse.ArgumentParser(
        description="Generate res/meshes/balloon_platform*.obj (sizing story in the header)")
    add_args(ap)
    a = ap.parse_args()

    d = deck()
    v = visual()
    dst_d = ship(a.out, "meshes", "balloon_platform_deck.obj", force=a.force)
    dst_v = ship(a.out, "meshes", "balloon_platform.obj", force=a.force)
    d.export(dst_d, include_normals=True)
    text = v.export(file_type="obj", include_normals=True)
    lines, verts, faces = repack_uv.parse_text(text)
    text = repack_uv.render(lines, verts, faces, platform_uvs(verts, faces))
    with open(dst_v, "w") as f:
        f.write(text)
    print("%s: extents %s (collider)" % (dst_d, np.round(d.extents, 2)))
    print("%s: extents %s (visual)" % (dst_v, np.round(v.extents, 2)))


if __name__ == "__main__":
    main()

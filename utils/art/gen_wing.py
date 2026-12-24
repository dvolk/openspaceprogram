#!/usr/bin/env python3
"""Generate a wing/fin .obj: a flat plate (span X, chord +Z, thickness Y).
Shared verts keep the mesh watertight (for volume/mass); each face carries its own
normal, because averaging the meeting faces at the corner makes a board read as one soft
gradient (#1178).

Axes are the SURFACE-MOUNT frame, because that is how a plate part is used: the
synthesized surface node sits at -radius (shipdef.h synthesizeNodes), so -X is
the hull side and +X is outboard, and the mating rotation lays the part's +Z
along the parent's stack axis (shipdef.cpp surfaceMatingRot). So X = the span
(root at the hull, tip outboard) and Z = the chord (fore-aft)."""

import argparse
import math


# Shared wing/fin atlas (#1774): normalised per part (0..1 across span/chord/thickness)
# so every mesh this writes samples the same baked skin. Slots are (u0, v0, du, dv);
# a face maps into its slot by normal, with areas balanced for the 2x density spread.
WING_UV = {
    "skin_top":    (0.02, 0.56, 0.44, 0.40),
    "skin_bottom": (0.52, 0.56, 0.44, 0.40),
    "edge_pos":    (0.02, 0.48, 0.44, 0.022),
    "edge_neg":    (0.02, 0.42, 0.44, 0.022),
    "root":        (0.02, 0.34, 0.44, 0.010),
    "tip":         (0.52, 0.34, 0.44, 0.010),
}


def uv_for(i, n, corners, hx, ht, hz):
    """UV of corner `i` on a face with outward normal n (see WING_UV)."""
    x, y, z = corners[i]
    nx = (x + hx) / (2.0 * hx)      # 0 root .. 1 tip
    nz = (z + hz) / (2.0 * hz)      # 0 .. 1 chord
    ny = (y + ht) / (2.0 * ht)      # 0 bottom .. 1 top
    if abs(n[1]) > 0.5:
        key, lu, lv = ("skin_top" if n[1] > 0.0 else "skin_bottom"), nx, nz
    elif abs(n[2]) > 0.5:
        key, lu, lv = ("edge_pos" if n[2] > 0.0 else "edge_neg"), nx, ny
    else:
        key, lu, lv = ("tip" if n[0] > 0.0 else "root"), nz, ny
    u0, v0, du, dv = WING_UV[key]
    return (u0 + du * lu, v0 + dv * lv)


def cross(a, b):
    return (a[1]*b[2] - a[2]*b[1],
            a[2]*b[0] - a[0]*b[2],
            a[0]*b[1] - a[1]*b[0])


def sub(a, b):
    return (a[0]-b[0], a[1]-b[1], a[2]-b[2])


def norm(v):
    L = math.sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2])
    if L == 0.0:
        return (0.0, 0.0, 0.0)
    return (v[0]/L, v[1]/L, v[2]/L)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("dst", help="destination .obj")
    ap.add_argument("--span", type=float, default=2.0,
                    help="root-to-tip span along X, hull side -X (default 2.0)")
    ap.add_argument("--chord", type=float, default=2.0,
                    help="fore-aft chord along Z (default 2.0)")
    ap.add_argument("--thickness", type=float, default=0.1,
                    help="plate thickness along Y (default 0.1)")
    ap.add_argument("--planform", choices=("delta", "rect"), default="delta",
                    help="planform: tapered delta (default) or full rectangle")
    a = ap.parse_args()
    if a.span <= 0 or a.chord <= 0 or a.thickness <= 0:
        ap.error("span/chord/thickness must be > 0")

    hx = a.span / 2.0            # root at -hx (the hull), tip at +hx
    hz = a.chord / 2.0
    ht = a.thickness / 2.0

    if a.planform == "rect":
        # Full rectangular plate: the planform is exactly span * chord, which is
        # what a part's lift_area declares (gen_parts.py reads it off the mesh).
        corners = [( hx,  ht,  hz), ( hx,  ht, -hz), (-hx,  ht, -hz), (-hx,  ht,  hz),
                   ( hx, -ht,  hz), ( hx, -ht, -hz), (-hx, -ht, -hz), (-hx, -ht,  hz)]
        face_idx = [
            (0, 1, 2), (0, 2, 3),    # top cap (+Y)
            (4, 6, 5), (4, 7, 6),    # bottom cap (-Y)
            (0, 4, 5), (0, 5, 1),    # tip side (+X)
            (2, 6, 7), (2, 7, 3),    # root side (-X, the hull)
            (0, 3, 7), (0, 7, 4),    # +Z side
            (1, 5, 6), (1, 6, 2),    # -Z side
        ]
    else:
        # tapered prism: full-chord root edge at -hx, apex at +hx, extruded +-ht
        corners = [(-hx,  ht,  hz), (-hx,  ht, -hz), (hx, ht, 0.0),
                   (-hx, -ht,  hz), (-hx, -ht, -hz), (hx, -ht, 0.0)]
        # 8 triangles: 2 triangular caps + 3 rectangular sides (each split in two)
        face_idx = [
            (0, 2, 1),   # top cap (+Y)
            (3, 4, 5),   # bottom cap (-Y)
            (0, 3, 4),   # root chord side, tri 1
            (0, 4, 1),   # root chord side, tri 2
            (0, 2, 5),   # leading edge side, tri 1
            (0, 5, 3),   # leading edge side, tri 2
            (1, 4, 5),   # trailing edge side, tri 1
            (1, 5, 2),   # trailing edge side, tri 2
        ]

    # One normal per face: a board has to shade as a board, and averaging the three meeting
    # faces at the corner is what made it read as one soft gradient (#1178). Corners are
    # still shared -- watertightness comes from shared positions, so mesh_geom still reads
    # true volume rather than falling back to the bounding cylinder.
    faces = []
    face_normals = []
    for (i0, i1, i2) in face_idx:
        p0, p1, p2 = corners[i0], corners[i1], corners[i2]
        n = norm(cross(sub(p1, p0), sub(p2, p0)))
        c = ((p0[0]+p1[0]+p2[0])/3.0, (p0[1]+p1[1]+p2[1])/3.0,
             (p0[2]+p1[2]+p2[2])/3.0)
        if (n[0]*c[0] + n[1]*c[1] + n[2]*c[2]) < 0.0:
            i1, i2 = i2, i1                  # flip winding -> CCW from outside
            n = (-n[0], -n[1], -n[2])
        faces.append((i0, i1, i2))
        face_normals.append(n)

    out = ["# generated by gen_wing.py (%s planform: chord=%.6g span=%.6g t=%.6g)"
           % (a.planform, a.chord, a.span, a.thickness), "o Wing"]
    for v in corners:
        out.append("v %.6f %.6f %.6f" % v)
    uvs = []
    for (i0, i1, i2), n in zip(faces, face_normals):
        for i in (i0, i1, i2):
            u, v = uv_for(i, n, corners, hx, ht, hz)
            uvs.append((u, v))
            out.append("vt %.6f %.6f" % (u, v))
    for n in face_normals:
        out.append("vn %.6f %.6f %.6f" % tuple(x + 0.0 for x in n))   # -0.0 + 0.0 is 0.0
    for k, (i0, i1, i2) in enumerate(faces):
        t = 3 * k
        out.append("f %d/%d/%d %d/%d/%d %d/%d/%d" % (
            i0 + 1, t + 1, k + 1, i1 + 1, t + 2, k + 1, i2 + 1, t + 3, k + 1))
    out.append("")

    with open(a.dst, "w") as f:
        f.write("\n".join(out))
    print("%s: %d corners, %d faces (chord=%.6g span=%.6g t=%.6g)" %
          (a.dst, len(corners), len(face_idx), a.chord, a.span, a.thickness))


if __name__ == "__main__":
    main()

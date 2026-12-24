#!/usr/bin/env python3
"""Give a mesh's faces a flat, non-overlapping per-face UV atlas (#1774).

The hand-authored nose caps and adapters carry a shared-vertex projection whose
UV triangles fold over one another. A texture baked from 3D position cannot tell
which surface a texel belongs to there -- the last face rasterised wins -- so the
part shows the other island's paint (dark bowties on the adapters). This rewrites
only the `vt` lines and each `f` corner's `vt` index: vertices, normals, winding
and face count are untouched, so mass, collision and save stamps cannot move.

Every face becomes its own planar island at one scale (a local frame on the face
plane, so texel density is equal across the part), shelf-packed into the unit
canvas with a margin.

  python3 utils/art/repack_uv.py --check res/meshes/nose_cap.obj
  python3 utils/art/repack_uv.py --in-place res/meshes/nose_cap.obj
  python3 utils/art/repack_uv.py --in-place --like res/meshes/nose_cap.obj \\
      res/meshes/nose_cap_r1.5h0.75.obj res/meshes/nose_cap_r2.25h1.125.obj

A family shares one texture, so scaled siblings must share one canvas layout:
--like BASE computes the layout from BASE and copies that exact uv table onto
each target (the siblings have the same faces and corner order).
"""
import argparse
import math
import sys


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
        return (0.0, 0.0, 1.0)
    return (nx / m, ny / m, nz / m)


def parse_text(text):
    lines = text.splitlines()
    verts = []
    faces = []          # (line index, [(v_idx0, token fields), ...])
    for li, ln in enumerate(lines):
        t = ln.split()
        if not t:
            continue
        if t[0] == "v":
            verts.append((float(t[1]), float(t[2]), float(t[3])))
        elif t[0] == "f":
            corners = []
            for tok in t[1:]:
                q = tok.split("/")
                vi = int(q[0])
                vi = vi - 1 if vi > 0 else len(verts) + vi
                corners.append((vi, q))
            faces.append((li, corners))
    return lines, verts, faces


def parse(path):
    return parse_text(open(path, encoding="utf-8").read())


def islands(verts, faces):
    out = []
    for _, corners in faces:
        pts = [verts[vi] for vi, _ in corners]
        n = newell(pts)
        ax = pts[1][0] - pts[0][0]
        ay = pts[1][1] - pts[0][1]
        az = pts[1][2] - pts[0][2]
        al = math.sqrt(ax * ax + ay * ay + az * az)
        if al == 0.0:
            ax, ay, az, al = 1.0, 0.0, 0.0, 1.0
        e1 = (ax / al, ay / al, az / al)
        e2 = (n[1] * e1[2] - n[2] * e1[1],
              n[2] * e1[0] - n[0] * e1[2],
              n[0] * e1[1] - n[1] * e1[0])
        p0 = pts[0]
        flat = []
        for p in pts:
            d = (p[0] - p0[0], p[1] - p0[1], p[2] - p0[2])
            u = d[0] * e1[0] + d[1] * e1[1] + d[2] * e1[2]
            v = d[0] * e2[0] + d[1] * e2[1] + d[2] * e2[2]
            flat.append((u, v))
        xs = [p[0] for p in flat]
        ys = [p[1] for p in flat]
        out.append((flat, min(xs), min(ys), max(xs) - min(xs), max(ys) - min(ys)))
    return out


def shelf_pack(isles, margin):
    order = sorted(range(len(isles)), key=lambda i: (-isles[i][4], -isles[i][3], i))
    lo, hi = 0.0, 100.0

    def try_scale(s):
        pos = [None] * len(isles)
        x = margin
        y = margin
        row_h = 0.0
        for i in order:
            _, _, _, w, h = isles[i]
            ws, hs = w * s, h * s
            if ws > 1.0 - 2.0 * margin:
                return None
            if x + ws > 1.0 - margin:
                x = margin
                y += row_h + margin
                row_h = 0.0
            if y + hs > 1.0 - margin:
                return None
            pos[i] = (x, y)
            x += ws + margin
            row_h = max(row_h, hs)
        return pos

    best = None
    for _ in range(48):
        mid = (lo + hi) * 0.5
        got = try_scale(mid)
        if got is not None:
            lo = mid
            best = (mid, got)
        else:
            hi = mid
    if best is None:
        raise ValueError("no layout fits the canvas at margin %g" % margin)
    return best


def layout(verts, faces, margin=0.006):
    """[(u, v) per face corner] at one scale, plus the scale."""
    isles = islands(verts, faces)
    scale, pos = shelf_pack(isles, margin)
    uvs = []
    for fi in range(len(faces)):
        flat, mx, my, _, _ = isles[fi]
        ox, oy = pos[fi]
        # Local projections are taken from corner 0, so an obtuse corner (hexagon,
        # fan ngon) reaches negative; shift the island into its own bbox first.
        uvs.append([(ox + (u - mx) * scale, oy + (v - my) * scale) for (u, v) in flat])
    return uvs, scale


def render(lines, verts, faces, uvs):
    vts = []
    new_faces = {}
    for fi, (li, corners) in enumerate(faces):
        refs = []
        for ci, (vi, q) in enumerate(corners):
            vts.append(uvs[fi][ci])
            idx = len(vts)
            q2 = list(q)
            if len(q2) < 2:
                q2.append(str(idx))
            else:
                q2[1] = str(idx)
            refs.append("/".join(q2))
        new_faces[li] = "f " + " ".join(refs)
    out = []
    vt_done = False
    for li, ln in enumerate(lines):
        t = ln.split()
        if t and t[0] == "vt":
            continue
        if li in new_faces:
            if not vt_done:
                for u, v in vts:
                    out.append("vt %.6f %.6f" % (u, v))
                vt_done = True
            out.append(new_faces[li])
        else:
            out.append(ln)
    if not vt_done:
        for u, v in vts:
            out.append("vt %.6f %.6f" % (u, v))
    return "\n".join(out) + "\n"


def repack_text(text, margin=0.006, like_text=None):
    """The same rewrite on an OBJ held in memory (generators call this before writing)."""
    lines, verts, faces = parse_text(text)
    if like_text is None:
        uvs, scale = layout(verts, faces, margin)
    else:
        _, bv, bf = parse_text(like_text)
        uvs, scale = layout(bv, bf, margin)
        if len(bf) != len(faces):
            raise ValueError("template has %d faces, this mesh %d" % (len(bf), len(faces)))
        for fi, ((_, c1), (_, c2)) in enumerate(zip(bf, faces)):
            if len(c1) != len(c2) or [vi for vi, _ in c1] != [vi for vi, _ in c2]:
                raise ValueError("face %d differs in corner count or vertex order" % fi)
    return render(lines, verts, faces, uvs), scale


def repack(path, margin=0.006, like=None):
    text = open(path, encoding="utf-8").read()
    like_text = open(like, encoding="utf-8").read() if like else None
    return repack_text(text, margin, like_text)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("paths", nargs="+")
    ap.add_argument("--margin", type=float, default=0.006)
    ap.add_argument("--like", metavar="BASE",
                    help="copy BASE's uv layout onto each path instead of computing one")
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true")
    mode.add_argument("--in-place", action="store_true")
    a = ap.parse_args()
    dirty = failed = 0
    for p in a.paths:
        try:
            text = open(p, encoding="utf-8").read()
            new, scale = repack(p, a.margin, a.like)
        except (OSError, ValueError) as exc:
            print("%s: %s" % (p, exc))
            failed += 1
            continue
        if new == text:
            print("%s: already repacked" % p)
            continue
        dirty += 1
        if a.check:
            print("%s: differs (uv scale %.4f)" % (p, scale))
            continue
        with open(p, "w", encoding="utf-8") as fh:
            fh.write(new)
        print("%s: repacked (uv scale %.4f)" % (p, scale))
    return 1 if (failed or (a.check and dirty)) else 0


if __name__ == "__main__":
    sys.exit(main())

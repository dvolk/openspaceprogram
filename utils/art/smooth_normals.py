#!/usr/bin/env python3
"""Auto-smooth an .obj: corners on gentle curvature share a normal, creases stay hard.

Parts used to carry one normal per face (flatten_normals.py, #1178) so flat
plates would not blend into boxes. That also flattened every 32-segment lathe
and engine bell (#1773): a cylinder got 32 constant-shaded bands. This tool
keeps the two properties at once. Around a vertex, faces connected across an
edge whose normals differ by less than `--crease` degrees (default 16) share an
angle-weighted normal; at every sharper edge the corner keeps its own face's
normal. A box corner (90 deg), a flat cap, and a 19.65 deg hull chine stay flat;
a 32-gon wall (11.25 deg join) shades smoothly. A singular vertex (a cone apex
whose smooth average would bend past `--max-corner` from its faces) falls back to
per-face normals instead of pinching.

`v`, `vt` and the face's vertex/uv tokens pass through untouched, so volume,
mass pins, collision hulls and UVs cannot move, and a second run is a no-op.
`usemtl`/`s` lines are hoisted above the vertex block, as flatten_normals does.

  python3 utils/art/smooth_normals.py --check res/meshes/capsule.obj
  python3 utils/art/smooth_normals.py --in-place res/meshes/capsule.obj
  python3 utils/art/smooth_normals.py --in-place res/meshes/*.obj
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from flatten_normals import parse, corner_field, newell  # noqa: E402

DEFAULT_CREASE_DEG = 16.0
DEFAULT_MAX_CORNER_DEG = 15.0


def _unit(v):
    m = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    return (v[0] / m, v[1] / m, v[2] / m) if m > 0.0 else None


def _corner_angle(verts, cs, ci):
    m = len(cs)
    p = verts[cs[ci][0] - 1]
    a = verts[cs[ci - 1][0] - 1]
    b = verts[cs[(ci + 1) % m][0] - 1]
    u = (a[0] - p[0], a[1] - p[1], a[2] - p[2])
    w = (b[0] - p[0], b[1] - p[1], b[2] - p[2])
    ul = math.sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2])
    wl = math.sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2])
    if ul == 0.0 or wl == 0.0:
        return 0.0
    d = (u[0] * w[0] + u[1] * w[1] + u[2] * w[2]) / (ul * wl)
    return math.acos(max(-1.0, min(1.0, d)))


def smooth(text, crease_deg=DEFAULT_CREASE_DEG, max_corner_deg=DEFAULT_MAX_CORNER_DEG):
    """New file text with crease-aware smooth normals. Returns (text, face_count).
    A mesh whose faces are all flat already comes back unchanged."""
    lead, v_lines, vt_lines, vn_values, faces, verts = parse(text)
    counts = (len(verts), len(vt_lines), len(vn_values))
    corners = []
    fnorm = []
    for fields in faces:
        line = "f " + " ".join(fields)
        cs = [corner_field(f, counts, line) for f in fields]
        if any(c is None or c[0] is None for c in cs):
            raise ValueError("face `%s` does not resolve" % line)
        n = newell([verts[c[0] - 1] for c in cs])
        if n is None:
            raise ValueError("degenerate face `%s`: refusing to invent a normal" % line)
        corners.append(cs)
        fnorm.append(n)

    # Edges shared by exactly two faces are the only smooth joins: a boundary or
    # non-manifold edge stays hard, as it does in any auto-smooth implementation.
    edges = {}
    for fi, cs in enumerate(corners):
        vi = [c[0] for c in cs]
        for j in range(len(vi)):
            a, b = vi[j], vi[(j + 1) % len(vi)]
            edges.setdefault((a, b) if a < b else (b, a), []).append(fi)

    dot_min = math.cos(math.radians(crease_deg))
    # vertex -> pairs of incident faces that may share a normal there
    vadj = {}
    for (a, b), fl in edges.items():
        if len(fl) != 2:
            continue
        n1, n2 = fnorm[fl[0]], fnorm[fl[1]]
        if n1[0] * n2[0] + n1[1] * n2[1] + n1[2] * n2[2] >= dot_min:
            vadj.setdefault(a, []).append((fl[0], fl[1]))
            vadj.setdefault(b, []).append((fl[0], fl[1]))

    vc = {}
    for fi, cs in enumerate(corners):
        for ci, c in enumerate(cs):
            vc.setdefault(c[0], []).append((fi, ci))

    corner_normals = {}
    for v, inc in vc.items():
        vfaces = [fi for fi, _ in inc]
        pos = {fi: k for k, fi in enumerate(vfaces)}
        parent = list(range(len(vfaces)))

        def find(x):
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        for f1, f2 in vadj.get(v, ()):
            if f1 in pos and f2 in pos:
                r1, r2 = find(pos[f1]), find(pos[f2])
                if r1 != r2:
                    parent[r2] = r1

        acc = {}
        for fi, ci in inc:
            r = find(pos[fi])
            ang = _corner_angle(verts, corners[fi], ci)
            n = fnorm[fi]
            a = acc.setdefault(r, [0.0, 0.0, 0.0])
            a[0] += n[0] * ang
            a[1] += n[1] * ang
            a[2] += n[2] * ang
        for fi, ci in inc:
            r = find(pos[fi])
            corner_normals[(fi, ci)] = _unit(acc[r]) or fnorm[fi]

    max_rad = math.radians(max_corner_deg)
    curved = False
    for (fi, ci), n in list(corner_normals.items()):
        f = fnorm[fi]
        d = max(-1.0, min(1.0, n[0] * f[0] + n[1] * f[1] + n[2] * f[2]))
        ang = math.acos(d)
        if ang > 1e-4:
            curved = True
        if ang > max_rad:
            corner_normals[(fi, ci)] = f
    if not curved:
        return text, len(faces)

    vn_lines = []
    ids = {}
    out = list(lead)
    out.extend(v_lines)
    out.extend(vt_lines)
    face_lines = []
    for fi, fields in enumerate(faces):
        refs = []
        for ci, f in enumerate(fields):
            n = corner_normals[(fi, ci)]
            token = "%.6f %.6f %.6f" % tuple(x + 0.0 for x in n)
            if token not in ids:
                ids[token] = len(vn_lines) + 1
                vn_lines.append("vn " + token)
            parts = f.split("/")[:3]
            while len(parts) < 3:
                parts.append("")
            parts[2] = str(ids[token])
            refs.append("/".join(parts))
        face_lines.append("f " + " ".join(refs))
    out.extend(vn_lines)
    out.extend(face_lines)
    return "\n".join(out) + "\n", len(faces)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("paths", nargs="+")
    ap.add_argument("--crease", type=float, default=DEFAULT_CREASE_DEG,
                    help="max face-normal angle in degrees to share a normal")
    ap.add_argument("--max-corner", type=float, default=DEFAULT_MAX_CORNER_DEG,
                    help="a vertex whose smooth normal bends further falls back to flat (degrees)")
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true",
                      help="report which files differ from the smoothed result, write nothing")
    mode.add_argument("--in-place", action="store_true", help="rewrite each file")
    a = ap.parse_args()
    dirty = failed = 0
    for p in a.paths:
        try:
            text = open(p, encoding="utf-8").read()
            new, nf = smooth(text, a.crease, a.max_corner)
        except (OSError, ValueError) as exc:
            print("%s: %s" % (p, exc))
            failed += 1
            continue
        if new == text:
            print("%s: already smooth (%d faces)" % (p, nf))
            continue
        dirty += 1
        if a.check:
            print("%s: differs (%d faces)" % (p, nf))
            continue
        with open(p, "w", encoding="utf-8") as fh:
            fh.write(new)
        print("%s: smoothed %d faces" % (p, nf))
    return 1 if (failed or (a.check and dirty)) else 0


if __name__ == "__main__":
    sys.exit(main())

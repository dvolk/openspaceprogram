#!/usr/bin/env python3
"""Generate the turbojet nacelles (meshes/jet.obj, meshes/jet_r0.25h1.obj).

Until now the jet family wore the rocket engine's meshes: a de Laval bell under a hull,
which says "rocket" to anyone looking, and it inherited the engine's shroud for the same
reason -- a fairing cylinder that appears when a part hangs off the exhaust face, which on
a nacelle just doubles the silhouette. This is a duct instead, as two swept shells: a cowl
(a closed cross-section loop, so a solid torus of cowl material with the duct as its hole)
and a centrebody (an open loop capped across each end ring) whose base sits on the duct's
inner edge at the exhaust plane, so the plug's aft face and the cowl's exhaust annulus tile
that plane rather than overlap it.

Two shells, not one, because one loop cannot do both jobs: make the plug a bulge in the
cowl's inner wall and the nacelle stays a pipe you can see straight through, which reads as
a washer from both ends -- the first cut of this script did exactly that.

    gen_jet.py                                          # the 2 m nacelle, into res/
    gen_jet.py --out tmp/probe --radius 0.25 --height 1.0 --segs 12   # a scratch tree

Part frame, like every other part here: +Z is the direction the part pushes, so the MOUTH
is the +Z end and the exhaust is -Z, matching src/vehicle.cpp:partThrustDir. The bounding
box is NOT a free knob: mesh_geom() reads radius and height off it, and for a jet those two
numbers mint the mass, the intake area, the fan ceiling and the fuel pump
(gen_parts.py, `elif ptype == "jet"`). Both shipped nacelles therefore keep the box of the
mesh they replace -- r 1.0 x h 2.0 and r 0.25 x h 1.0 -- so the swap is art only.

The proportions are fractions of that box, so both sizes share one shape. The mouth is
drawn at 0.88 of the cowl radius because that is what a low-bypass nacelle looks like; the
billed jet_intake_area is 0.35 m2 per m2 of part radius, which would be a mouth of 0.33 R,
so the drawn mouth is not the rated one. #1207 (the intake's momentum defect) is where that
disagreement belongs. The aero probe cannot settle it either way: it integrates the CONVEX
HULL, which closes the mouth and erases the duct, so every nacelle shape measures the same
blunt drum no matter how much intake you draw.

Crease-aware smooth normals (smooth_normals.py), CCW winding seen from outside, one uv island per face at one scale
(gen_lathe.pack) -- the lathed family's conventions. Like the propeller's 8x8 fill, this
layout only has to be non-degenerate until someone paints a nacelle.
"""

import argparse
import math

from gen_lathe import pack, poly_area
from gen_out import add_args, ship
import smooth_normals


def unit(v):
    n = math.sqrt(sum(c * c for c in v))
    assert n > 0.0, "a zero-length direction"
    return tuple(c / n for c in v)


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def duct(a):
    """The duct's inner wall as (z, radius) aft to forward: it opens toward the mouth, so
    the passage is a diffuser. One list, read by the cowl's outline and by the guard that
    the centrebody stays inside it."""
    return [(-1.00, a.plug_r), (0.10, a.plug_r + (a.mouth - a.plug_r) * 0.42),
            (1.00, a.mouth)]


def duct_r(a, z):
    """The duct's inner radius at fraction z of half-height."""
    pts = duct(a)
    for (z0, r0), (z1, r1) in zip(pts, pts[1:]):
        if z <= z1:
            return r0 + (r1 - r0) * (z - z0) / (z1 - z0)
    return pts[-1][1]


def cowl(a):
    """The cowl's cross-section as a closed (radius, z) loop. z is ±1 across the part's
    height, r is a fraction of --radius: mouth at the +Z end, exhaust plane at -Z.

    Traced: down the cowl's outside from the lip to the exhaust plane, inward across that
    plane to the duct's inner edge, forward up the duct wall, and the lip's front annulus
    closes the loop. Simple (no self-crossing) but not convex -- the duct is the concavity,
    and it is the whole point. Revolve it and the result is a solid torus of cowl material
    with the duct as its hole: watertight, no caps, one manifold."""
    lip, aft = 1.00, a.cowl_aft
    return [(lip * 0.96, 1.00),          # the lip's crest: the box's front face, inboard of
                                         # the widest ring so the lip reads round, not square
            (lip, 0.90),                 # the lip's outer edge: the widest ring, the box
            (lip, 0.55),                 # the cowl's max, well aft of the lip
            (0.94 * lip, 0.0),
            (aft, -0.86),                # the aft shoulder
            (aft * 0.94, -1.0)] + [(r, z) for (z, r) in duct(a)]


def plug(a):
    """The centrebody as an OPEN (radius, z) loop swept aft to nose; sweep() closes each
    end ring with one polygon, so it is a solid you can see down the intake. Make it a
    bulge in the cowl's inner wall instead and the nacelle stays a pipe you can see straight
    through, which reads as a washer from both ends -- the first cut of this script did
    exactly that.

    The base ring sits INSIDE the nozzle wall rather than on its edge. Two shells that share
    a circle leave that circle's edges with four faces each, so the file stops being a
    manifold even though each shell is one; interpenetration is what stays manifold, the way
    the propeller's roots meet its hub (#1620). The widest point is forward, like a spinner."""
    r = a.plug_r
    return [(r * 1.12, -0.96),           # the base, buried in the nozzle
            (r * 0.92, -0.66),
            (r * 0.82, -0.28),
            (r * 0.98, 0.04),            # the spinner's widest
            (r * 0.34, 0.30)]            # its nose


def signed_area(pts):
    n = len(pts)
    return 0.5 * sum(pts[i][0] * pts[(i + 1) % n][1] - pts[(i + 1) % n][0] * pts[i][1]
                     for i in range(n))


class Mesh:
    """Shared positions, one uv island per face; written through smooth_normals."""

    def __init__(self):
        self.verts = []
        self.faces = []

    def face(self, idx, out):
        """Append a face, asserting its winding points where the caller says out does."""
        n = cross(sub(self.verts[idx[1]], self.verts[idx[0]]),
                  sub(self.verts[idx[2]], self.verts[idx[0]]))
        assert n[0] * out[0] + n[1] * out[1] + n[2] * out[2] > 0.0, \
               "a face normal points inward (winding or an inside-out profile)"
        self.faces.append(idx)

    def add(self, pts):
        base = len(self.verts)
        self.verts.extend(pts)
        return base


def ring(m, a, r, z):
    """One ring of `segs` vertices at (fraction of radius, fraction of half-height)."""
    return m.add([(a.radius * r * math.cos(2.0 * math.pi * k / a.segs),
                   a.radius * r * math.sin(2.0 * math.pi * k / a.segs),
                   a.height * 0.5 * z) for k in range(a.segs)])


def sweep(m, a, prof, caps):
    """Sweep a (radius, z) outline one full turn, one quad band per outline edge.

    `caps` says the outline is OPEN and bounds a solid against the axis: then it gets one
    polygon face across each end ring, and the loop used to pick the winding closes along
    the axis, which sweeps to nothing. Without `caps` the outline is a loop and the last
    band wraps round to the first."""
    if caps:
        loop = prof + [(0.0, prof[-1][1]), (0.0, prof[0][1])]
    else:
        loop = prof
    if signed_area(loop) < 0.0:
        prof = list(reversed(prof))
    n = len(prof)
    rings = [ring(m, a, r, z) for (r, z) in prof]
    for i in range(n if not caps else n - 1):
        r0, z0 = prof[i]
        r1, z1 = prof[(i + 1) % n]
        dr, dz = r1 - r0, z1 - z0
        assert math.hypot(dr, dz) > 1e-9, "two identical outline points make a zero band"
        # For a CCW outline the outward normal of an edge is the edge turned -90 deg.
        nr, nz = unit((dz, -dr))
        lo, hi = rings[i], rings[(i + 1) % n]
        for k in range(a.segs):
            m.face((lo + k, lo + (k + 1) % a.segs, hi + (k + 1) % a.segs, hi + k),
                   (nr * math.cos(2.0 * math.pi * (k + 0.5) / a.segs),
                    nr * math.sin(2.0 * math.pi * (k + 0.5) / a.segs), nz))
    if caps:
        # A ring in increasing theta is CCW seen from +Z, so the face order is what says
        # which way a cap points, and it must point away from the solid along z.
        for base, up in ((rings[0], prof[0][1] > prof[1][1]),
                         (rings[-1], prof[-1][1] > prof[-2][1])):
            idx = tuple(range(base, base + a.segs)) if up \
                else tuple(reversed(range(base, base + a.segs)))
            m.face(idx, (0.0, 0.0, 1.0 if up else -1.0))


def build(a):
    m = Mesh()
    sweep(m, a, cowl(a), caps=False)
    sweep(m, a, plug(a), caps=True)
    return m


def uv_layout(m, margin):
    """Each face drawn congruent to itself in its own plane, then packed at one scale."""
    islands = []
    for idx in m.faces:
        p0 = m.verts[idx[0]]
        n = cross(sub(m.verts[idx[1]], p0), sub(m.verts[idx[2]], p0))
        ax1 = unit(sub(m.verts[idx[1]], p0))
        ax2 = unit(cross(n, ax1))
        flat = [(sum(sub(m.verts[i], p0)[d] * ax1[d] for d in range(3)),
                 sum(sub(m.verts[i], p0)[d] * ax2[d] for d in range(3))) for i in idx]
        mx, my = min(q[0] for q in flat), min(q[1] for q in flat)
        flat = [(q[0] - mx, q[1] - my) for q in flat]
        w, h = max(q[0] for q in flat), max(q[1] for q in flat)
        assert w > 0.0 and h > 0.0, "a face collapses to a line in its own plane"
        islands.append((flat, w, h))
    scale_, origin, turned = pack([(w, h, poly_area(f)) for f, w, h in islands], margin)
    assert origin, "no uv layout fits %d islands at margin %g" % (len(islands), margin)
    uvs, bases, run = [], [], 0
    for k, (flat, w, h) in enumerate(islands):
        bases.append(run)
        run += len(flat)
        ox, oy = origin[k]
        pts = [(h - v, u) for (u, v) in flat] if turned[k] else flat
        uvs.extend((ox + u * scale_, oy + v * scale_) for (u, v) in pts)
    return uvs, bases, scale_


def write(a, m):
    uvs, bases, uv_scale = uv_layout(m, a.margin)
    normals = [unit(cross(sub(m.verts[i[1]], m.verts[i[0]]),
                          sub(m.verts[i[2]], m.verts[i[0]]))) for i in m.faces]
    obj_path = ship(a.out, "meshes", a.name + ".obj", force=a.force)
    lines = ["# generated by gen_jet.py (radius=%.6g height=%.6g mouth=%.6g "
             "plug_r=%.6g cowl_aft=%.6g segs=%d uvscale=%.6f)\n"
             % (a.radius, a.height, a.mouth, a.plug_r, a.cowl_aft, a.segs, uv_scale)]
    lines.append("o %s\n" % a.name)
    for v in m.verts:
        lines.append("v %.6f %.6f %.6f\n" % v)
    for t in uvs:
        lines.append("vt %.6f %.6f\n" % t)
    for n in normals:
        lines.append("vn %.6f %.6f %.6f\n" % n)
    for k, idx in enumerate(m.faces):
        lines.append("f " + " ".join("%d/%d/%d" % (vi + 1, bases[k] + j + 1, k + 1)
                                     for j, vi in enumerate(idx)) + "\n")
    text, _ = smooth_normals.smooth("".join(lines))
    with open(obj_path, "w") as fh:
        fh.write(text)
    ext = [max(v[d] for v in m.verts) - min(v[d] for v in m.verts) for d in range(3)]
    # mesh_geom() mints the mass, intake area, fan ceiling and fuel pump off this box, so a
    # profile that misses it is a physics change wearing an art costume.
    want = (2.0 * a.radius, 2.0 * a.radius, a.height)
    assert all(abs(ext[d] - want[d]) < 1e-9 for d in range(3)), \
           "the mesh box is %.4f x %.4f x %.4f, not %.4f x %.4f x %.4f" % (
               ext[0], ext[1], ext[2], want[0], want[1], want[2])
    print("%s: %d verts, %d faces; spans %.3f x %.3f x %.3f m"
          % (obj_path, len(m.verts), len(m.faces), ext[0], ext[1], ext[2]))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--radius", type=float, default=1.0, help="cowl radius (m)")
    ap.add_argument("--height", type=float, default=2.0, help="nacelle length (m)")
    ap.add_argument("--mouth", type=float, default=0.88,
                    help="intake mouth radius, as a fraction of --radius")
    ap.add_argument("--plug-r", dest="plug_r", type=float, default=0.34,
                    help="centrebody radius at the exhaust plane, fraction of --radius "
                         "(it is also the duct's inner edge there)")
    ap.add_argument("--cowl-aft", dest="cowl_aft", type=float, default=0.70,
                    help="cowl radius at the aft shoulder, fraction of --radius")
    ap.add_argument("--segs", type=int, default=16, help="segments around the nacelle")
    ap.add_argument("--margin", type=float, default=0.004, help="uv gutter, canvas frac")
    ap.add_argument("--name", default="jet", help="asset base name under res/")
    add_args(ap)
    a = ap.parse_args()
    if a.segs < 3 or a.height <= 0.0 or a.radius <= 0.0:
        ap.error("a revolve needs three segments and a positive box")
    if not 0.0 < a.cowl_aft < 1.0 or not 0.0 < a.plug_r < a.mouth < 0.96:
        ap.error("mouth, cowl and plug all sit inside the box, each inside the last, or "
                 "the outline crosses itself and the revolve is not a manifold")
    if a.plug_r >= a.cowl_aft * 0.94:
        ap.error("the exhaust plane needs an annulus between the cowl and the plug")
    for r, z in plug(a)[1:]:
        assert r < duct_r(a, z), \
               "the centrebody pokes through the duct at z=%.2f: r %.3f > %.3f" \
               % (z, r, duct_r(a, z))

    write(a, build(a))


if __name__ == "__main__":
    main()

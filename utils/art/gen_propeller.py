#!/usr/bin/env python3
"""Generate res/meshes/propeller.obj: the propeller part's own disc (#1605's family).

Until now the family wore `meshes/engine.obj` -- a rocket bell bolted under a hull,
standing in for a prop while its physics got built. This is the art for the law that
already exists: a spinner hub under straight blades, each lofted from a root section to
a tip section with the pitch washing out toward the tip, which is what a fixed-pitch
prop looks like.

    gen_propeller.py                                  # the shipped 2 m disc, into res/
    gen_propeller.py --out tmp/probe --blades 4       # a scratch tree, never res/

Part frame, like every other part here: +Z is the stack axis AND the direction the disc
pushes (src/vehicle.cpp:partThrustDir is partRot[2]), the disc lies in XY, blades run
radially, and the box is centred on the origin -- main() asserts it, because a child
stacks at height/2 and mesh_geom() mints `radius`, which prop_area and both ratings ride,
from the widest half-span. That assert is also why --blades offers only even counts: three
blades cannot sit symmetrically, and their widest half-span reads 0.893 of the disc they
actually sweep.

Each blade root starts buried in the spinner and fills out to full chord over the inner
third of the span; main() asserts the buried section still fits the barrel.

Crease-aware smooth normals (smooth_normals.py), CCW winding seen from outside, one uv island per face at one scale
(gen_lathe.pack) -- the lathed family's convention. The shipped texture is a flat fill, so
today that layout only has to be non-degenerate; a PAINTED propeller owes a bigger canvas
and a re-laid-out mesh, not just a new PNG.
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


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def scale(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def lerp(a, b, t):
    return a + (b - a) * t


def ramp(f, pts):
    """Piecewise-linear through ((spanwise frac, value), ...), held past the ends."""
    for (f0, v0), (f1, v1) in zip(pts, pts[1:]):
        if f <= f1:
            return lerp(v0, v1, (f - f0) / (f1 - f0))
    return pts[-1][1]


# The innermost section's chord, as a fraction of --chord-root. See the spinner fit below.
ROOT_CHORD = 0.55


def blade_sections(a, s):
    """One blade's rings of 4 section corners, low span to high, CCW seen from the tip.

    A section lies in the plane perpendicular to the span s: chord along c, thickness
    along u, with c tilted off the disc plane by pitch(r). Listed leading edge, upper,
    trailing, lower, its normal is +s for ANY pitch (c x u = s), which is what makes the
    band and cap winding below come out outward rather than by luck."""
    z = (0.0, 0.0, 1.0)
    t = (-s[1], s[0], 0.0)                     # the rotation's tangential
    rings = []
    for k in range(a.stations + 1):
        f = k / float(a.stations)
        r = lerp(a.hub_r * 0.75, a.radius, f)  # the root hides inside the hub
        # The chord fills out over the inner third of the span and closes again over the
        # outer sixth: a blade already at --chord-root where it leaves the hub reads as a
        # plank stabbed through a cone, and a square cut end reads as a plank sawn off.
        chord = ramp(f, ((0.0, a.chord_root * ROOT_CHORD), (0.3, a.chord_root),
                         (0.85, a.chord_tip), (1.0, a.chord_tip * 0.6)))
        thick = ramp(f, ((0.0, a.thick_root * ROOT_CHORD), (0.3, a.thick_root),
                         (1.0, a.thick_tip)))
        p = math.radians(ramp(f, ((0.0, a.pitch_root), (0.3, a.pitch_root * 0.8),
                                  (1.0, a.pitch_tip))))
        c = add(scale(t, math.cos(p)), scale(z, math.sin(p)))
        u = add(scale(t, -math.sin(p)), scale(z, math.cos(p)))
        p0 = scale(s, r)
        rings.append((r, [add(p0, scale(c, chord / 2.0)), add(p0, scale(u, thick / 2.0)),
                          add(p0, scale(c, -chord / 2.0)), add(p0, scale(u, -thick / 2.0))]))
    return rings


def hub_profile(a):
    """The spinner, as (radius, z) low z first: a barrel the root sections hide inside,
    then a blunt ogive, the lot slid aft by half the nose so the box centres on the part
    origin (tests/test_shipload.cpp pins it: a child stacks at height/2 and would hang in
    air). Ring order and increasing z hold the band winding; the square-ended barrel makes
    the fit asserted in main() one box, not a curve."""
    zo = -a.spinner / 2.0
    return [(a.hub_r, -a.hub_half + zo), (a.hub_r, a.hub_half + zo),
            (a.hub_r * 0.78, a.hub_half + zo + a.spinner * 0.55),
            (a.hub_r * 0.30, a.hub_half + zo + a.spinner)]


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


def build(a):
    m = Mesh()

    for blade in range(a.blades):
        phi = 2.0 * math.pi * blade / a.blades
        s = (math.cos(phi), math.sin(phi), 0.0)
        rings = blade_sections(a, s)
        for k in range(len(rings) - 1):
            lo, hi = rings[k], rings[k + 1]
            axis = scale(s, (lo[0] + hi[0]) / 2.0)     # the blade axis at this band
            for i in range(4):
                j = (i + 1) % 4
                base = m.add([lo[1][i], lo[1][j], hi[1][j], hi[1][i]])
                cx = (lo[1][i][0] + lo[1][j][0] + hi[1][j][0] + hi[1][i][0]) / 4.0
                cy = (lo[1][i][1] + lo[1][j][1] + hi[1][j][1] + hi[1][i][1]) / 4.0
                cz = (lo[1][i][2] + lo[1][j][2] + hi[1][j][2] + hi[1][i][2]) / 4.0
                m.face((base, base + 1, base + 2, base + 3),
                       (cx - axis[0], cy - axis[1], cz - axis[2]))
        base = m.add(rings[-1][1])                     # tip cap, facing +span
        m.face(tuple(range(base, base + 4)), s)
        base = m.add(list(reversed(rings[0][1])))      # root cap, facing -span
        m.face(tuple(range(base, base + 4)), scale(s, -1.0))

    prof = hub_profile(a)
    rims = []
    for r, z in prof:
        base = m.add([(r * math.cos(2.0 * math.pi * k / a.segs),
                       r * math.sin(2.0 * math.pi * k / a.segs), z)
                      for k in range(a.segs)])
        rims.append(base)
    for ri in range(len(prof) - 1):
        lo, hi = rims[ri], rims[ri + 1]
        for k in range(a.segs):
            n = (k + 1) % a.segs
            theta = 2.0 * math.pi * (k + 0.5) / a.segs
            m.face((lo + k, lo + n, hi + n, hi + k),
                   (math.cos(theta), math.sin(theta), 0.0))
    m.face(tuple(reversed(range(rims[0], rims[0] + a.segs))), (0.0, 0.0, -1.0))
    m.face(tuple(range(rims[-1], rims[-1] + a.segs)), (0.0, 0.0, 1.0))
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


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--radius", type=float, default=1.0, help="tip radius (m)")
    ap.add_argument("--blades", type=int, default=2, choices=(2, 4),
                    help="an odd count cannot centre its box, so its radius lies")
    ap.add_argument("--stations", type=int, default=4,
                    help="spanwise sections per blade; the taper is linear, so more "
                         "than 4 buys nothing but faces")
    ap.add_argument("--hub-r", dest="hub_r", type=float, default=0.16)
    ap.add_argument("--hub-half", dest="hub_half", type=float, default=0.12,
                    help="half the spinner barrel's length along Z (m)")
    ap.add_argument("--spinner", type=float, default=0.09,
                    help="how far the nose cone stands past the barrel (m)")
    ap.add_argument("--chord-root", dest="chord_root", type=float, default=0.34)
    ap.add_argument("--chord-tip", dest="chord_tip", type=float, default=0.18,
                    help="chord where the tip starts closing, at 85%% span (m)")
    ap.add_argument("--thick-root", dest="thick_root", type=float, default=0.055)
    ap.add_argument("--thick-tip", dest="thick_tip", type=float, default=0.014)
    ap.add_argument("--pitch-root", dest="pitch_root", type=float, default=30.0,
                    help="blade angle to the disc plane, at the root (deg)")
    ap.add_argument("--pitch-tip", dest="pitch_tip", type=float, default=10.0)
    ap.add_argument("--segs", type=int, default=12, help="spinner segments")
    ap.add_argument("--margin", type=float, default=0.004, help="uv gutter, canvas frac")
    ap.add_argument("--name", default="propeller", help="asset base name under res/")
    add_args(ap)
    a = ap.parse_args()
    if a.radius <= a.hub_r or a.chord_tip <= 0.0 or a.thick_tip <= 0.0:
        ap.error("the tip must clear the hub and keep a chord and a thickness, or a "
                 "blade closes on itself and the loft degenerates")
    if a.stations < 1 or a.segs < 3:
        ap.error("a loft needs a section to span and a ring needs three corners")
    # The root section is buried in the spinner barrel, so it has to fit inside it: at
    # full --chord-root and 30 deg the corners swing 0.18 m along Z and stab out of the
    # nose as barbs. abs() because a reversed blade (-pitch) swings the other way.
    rc = a.chord_root * ROOT_CHORD / 2.0
    rt = a.thick_root * ROOT_CHORD / 2.0
    p = math.radians(a.pitch_root)
    assert abs(rc * math.sin(p)) + abs(rt * math.cos(p)) <= a.hub_half - a.spinner / 2.0, \
           "the root section stands proud of the spinner; raise --hub-half"
    tang = abs(rc * math.cos(p)) + abs(rt * math.sin(p))
    assert math.hypot(a.hub_r * 0.75, tang) <= a.hub_r, \
           "the root section stands proud of the spinner; raise --hub-r"

    m = build(a)
    # tests/test_shipload.cpp reddens an off-centre part mesh -- a child stacks at
    # height/2 -- and an odd blade count is how that happens; catch it at the source.
    for d in range(3):
        lo, hi = min(v[d] for v in m.verts), max(v[d] for v in m.verts)
        assert abs(lo + hi) < 1e-9, \
               "the mesh box is off-centre on %s (%.3f .. %.3f)" % ("xyz"[d], lo, hi)

    uvs, bases, uv_scale = uv_layout(m, a.margin)
    normals = [unit(cross(sub(m.verts[i[1]], m.verts[i[0]]),
                          sub(m.verts[i[2]], m.verts[i[0]]))) for i in m.faces]

    obj_path = ship(a.out, "meshes", a.name + ".obj", force=a.force)
    lines = ["# generated by gen_propeller.py (blades=%d radius=%.6g hub_r=%.6g "
             "chord=%.6g/%.6g thick=%.6g/%.6g pitch=%.6g/%.6g segs=%d "
             "uvscale=%.6f)\n"
             % (a.blades, a.radius, a.hub_r, a.chord_root, a.chord_tip, a.thick_root,
                a.thick_tip, a.pitch_root, a.pitch_tip, a.segs, uv_scale)]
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
    print("%s: %d verts, %d faces, %d uv islands, uv scale %.4f; spans %.3f x %.3f x "
          "%.3f m" % (obj_path, len(m.verts), len(m.faces), len(m.faces), uv_scale,
                      ext[0], ext[1], ext[2]))


if __name__ == "__main__":
    main()

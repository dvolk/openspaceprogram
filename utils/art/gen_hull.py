#!/usr/bin/env python3
"""Emit the chined lifting-body hull meshes (#1231, for #1336).

The palette's `liftbody_4m` was a flat 4 x 0.5 x 1.6 m plate: it exists to exercise the
`body_lift` code path, and a player who reaches for it as a hull section gets a slab
(#1231). These are the same opt-in drawn as what a lifting body IS -- a flat bottom with
chined shoulders, extruded along the part's chord.

The section is mirror-symmetric about the span plane, and the two ends are identical:
reversing the flow cannot tell this hull fore from aft, so the drag pair's fore/back gap
(`drag_forward` 0.1 against `drag_backward` 0.5) is the catalogue's base-wake convention
rather than a shape claim (gen_parts.py's DRAG_CD note). What the section is NOT is
symmetric top-to-bottom -- flat bottom, chined shoulder -- which is what makes it a
lifting body rather than a plate, and what moves `bodycp` off the 0 the plate gave free.

Box axes follow the chord convention shipdef.h:558 insists on -- x span, y thickness,
z chord/stack. Get that backwards and body_lift's chord silently rotates 90 degrees.
"""
import argparse
import math
import sys

import gen_out
import smooth_normals

# x = span, y = thickness, z = chord. CCW in x-y viewed from +z. Flat bottom
# (y = -0.3) 2.6 m wide, chines 2.0 m wide just below the midplane, flat top 2.6 m.
SEC4 = [(-1.3, -0.3), (1.3, -0.3), (2.0, -0.05), (1.3, 0.3), (-1.3, 0.3),
        (-2.0, -0.05)]


def scale(sec, k):
    return [(x * k, y * k) for x, y in sec]


def area(sec):
    s = 0.0
    for i, (x, y) in enumerate(sec):
        nx, ny = sec[(i + 1) % len(sec)]
        s += x * ny - nx * y
    return abs(s) / 2.0


def bbox(poly):
    """(width, height) of a face's unrolled outline, in metres."""
    us = [p[0] for p in poly]
    vs = [p[1] for p in poly]
    return max(us) - min(us), max(vs) - min(vs)


def newell(idx, verts):
    """Unit normal of a planar face, from its vertex order (Newell's method), so it
    can be checked against the normal the generator claims for it."""
    nx = ny = nz = 0.0
    n = len(idx)
    for k in range(n):
        ax, ay, az = verts[idx[k] - 1]
        bx, by, bz = verts[idx[(k + 1) % n] - 1]
        nx += (ay - by) * (az + bz)
        ny += (az - bz) * (ax + bx)
        nz += (ax - bx) * (ay + by)
    m = math.sqrt(nx * nx + ny * ny + nz * nz)
    return (nx / m, ny / m, nz / m)


def signed_area(sec):
    """Shoelace WITH its sign: positive when the ring runs CCW in x-y."""
    s = 0.0
    for i, (x, y) in enumerate(sec):
        nx, ny = sec[(i + 1) % len(sec)]
        s += x * ny - nx * y
    return s / 2.0


def same_points(a, b, tol=1e-9):
    """Two point sets equal, tolerantly. Only meaningful on strictly convex rings,
    whose vertex set IS the polygon."""
    if len(a) != len(b):
        return False
    sa, sb = sorted(a), sorted(b)
    return all(abs(p[0] - q[0]) <= tol and abs(p[1] - q[1]) <= tol
               for p, q in zip(sa, sb))


def check_section(sec, name):
    """Strictly convex, span-symmetric, and NOT thickness-symmetric, or the pins
    elsewhere are about another hull.

    Convexity matters because the air and the physics both see the CONVEX HULL of the
    mesh's vertices (physics.cpp BuildHull, vehicle.cpp projectSilhouette): a concave
    section bills as its filling, not as drawn. Span symmetry is what lets one
    `drag_side` anchor speak for port and starboard.

    What this section is NOT is symmetric in thickness -- a flat bottom and a chined
    shoulder are the same hull seen from above and below, and they are not the same
    face. That is the point of a lifting body, and it is why the flight pin reads
    `bodycp` as a signed band rather than the 0 the old plate gave for free.
    flight/1097-a's two runaway pins ride on that line: symmetrise the section (same
    1.98 m2 area, same mass) and the hull stops tumbling while every other CHECK in
    that case stays green.
    """
    n = len(sec)
    # The traversal direction is a checked input, not a convention: emit() gives the
    # far cap the ring as drawn, so a CW section would close an inside-out shell.
    assert signed_area(sec) > 0.0, \
        "%s: the section must run CCW in x-y (signed area %.6f)" % (name, signed_area(sec))
    # Strictly convex: every vertex lies strictly to the LEFT of every edge. The usual
    # "all consecutive triples turn the same way" test is not enough -- a pentagram
    # turns the same way at all five points, crosses itself, and its shoelace is
    # neither the drawn region nor the hull the air bills (a unit pentagram reports
    # 1.4695 m2 against a 2.3776 m2 hull), so the mass would be minted from a region
    # that does not exist while every topology rule stays green. Collinear vertices
    # fail here too, which is what stops a redundant point from faking asymmetry below.
    for i in range(n):
        ax, ay = sec[i]
        bx, by = sec[(i + 1) % n]
        for k in range(n):
            if k in (i, (i + 1) % n):
                continue
            px, py = sec[k]
            assert (bx - ax) * (py - ay) - (by - ay) * (px - ax) > 1e-12, \
                "%s: vertex %d is not left of edge %d, so the convex hull the air " \
                "sees is not the section drawn" % (name, k, i)
    pts = [(x, y) for x, y in sec]
    assert same_points(pts, [(-x, y) for x, y in sec]), \
        "%s: section is not mirror-symmetric in span" % name
    # Tolerant, unlike an == on floats: a rounded shoulder will be authored with trig,
    # and math.sin(math.pi) is 1.22e-16, not 0.
    assert not same_points(pts, [(x, -y) for x, y in sec]), \
        "%s: expected a flat-bottom section, asymmetric in thickness" % name


def emit(path, name, sec, chord, header):
    """Two end ngons plus one quad per section edge, closed and outward-wound.

    Faces are built as vertex index lists so the winding can be asserted here rather
    than only weighed after the fact: utils/art/check_mesh_pins.py checks shared edges
    too, but `make test` runs it as a warning, and an inside-out cap shades the inside of
    the hull while every size rule in the gate still reads it as perfect.
    """
    z0, z1 = -chord / 2.0, chord / 2.0
    lo = len(sec)
    verts = [(x, y, z0) for x, y in sec] + [(x, y, z1) for x, y in sec]
    lines = [header, "o " + name]
    for x, y, z in verts:
        lines.append("v %.3f %.3f %.3f" % (x, y, z))
    # (face vertex indices, 2D metres for its own island, outward normal, kind). The 2D
    # frame is the face unrolled: a cap keeps its section outline, a wall keeps edge
    # length against chord, so the island says what the panel is. The section runs CCW
    # viewed from +z, so the far end takes the ring as drawn and the near end takes it
    # reversed -- get that backwards and the near cap shades the inside of the hull while
    # every size rule still reads it as perfect.
    faces = [([i for i in reversed(range(1, lo + 1))],
              [(sec[i][0], sec[i][1]) for i in reversed(range(lo))], (0, 0, -1), "cap")]
    faces.append(([lo + i + 1 for i in range(lo)], [(x, y) for x, y in sec],
                  (0, 0, 1), "cap"))
    for i in range(lo):
        j = (i + 1) % lo
        a, b = i + 1, j + 1
        c, d = lo + j + 1, lo + i + 1
        ex, ey = sec[j][0] - sec[i][0], sec[j][1] - sec[i][1]
        el = math.hypot(ex, ey)
        n = (ey, -ex)
        m = math.hypot(*n)
        faces.append(([a, b, c, d], [(0.0, z0), (el, z0), (el, z1), (0.0, z1)],
                      (n[0] / m, n[1] / m, 0.0), "wall"))
    # Winding: every undirected edge exactly twice, running opposite ways.
    seen = {}
    for vi, _, _, _kind in faces:
        for k in range(len(vi)):
            p, q = vi[k], vi[k - 1]
            seen.setdefault((p, q) if p < q else (q, p), []).append((p, q))
    assert all(len(dd) == 2 and dd[0] != dd[1] for dd in seen.values()), \
        "%s: an edge runs the same way in both faces, so one face is inside out" % name
    assert len(seen) == 3 * lo, "%s: not a closed solid (%d edges, expected %d)" \
                                % (name, len(seen), 3 * lo)
    # The edge test above is invariant under flipping the WHOLE solid -- every pair
    # flips together -- so it cannot tell an outward shell from an inside-out one.
    # Signed volume from each face's own winding (divergence theorem over a fan) can:
    # a reversed traversal still closes a watertight, correctly sized, 8-face hull that
    # every size rule in the art gate reads as perfect, and the only symptom is that
    # the render shades the inside.
    vol3 = 0.0
    for vi, _poly, _n, _k in faces:
        for k in range(1, len(vi) - 1):
            ax, ay, az = verts[vi[0] - 1]
            bx, by, bz = verts[vi[k] - 1]
            cx, cy, cz = verts[vi[k + 1] - 1]
            vol3 += (ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz)
                     + az * (bx * cy - by * cx)) / 6.0
    assert vol3 > 0.0, "%s: the shell is inside out (signed volume %.4f m3)" \
                       % (name, vol3)
    # And the declared normals must agree with the winding they sit on, rather than
    # being a second source of truth that can drift (the caps' are hardcoded).
    for vi, _poly, (nx, ny, nz), _k in faces:
        w = newell(vi, verts)
        assert w[0] * nx + w[1] * ny + w[2] * nz > 0.9999, \
            "%s: a face normal disagrees with its winding" % name
    # UV islands: one per face, congruent to the face, all at ONE scale (#1176 -- the
    # lofted family's lesson: at one shared scale the density is equal by construction
    # rather than an operator's approximation of it). An extruded prism packs without
    # searching, because its faces come in two heights: the walls are all chord tall and
    # the caps are all as tall as the section, so each kind runs as a band of
    # equal-height shelves and the scale is the largest one whose bands fit the canvas
    # height. Bisection, because "fits" is monotone in the scale. (Two shelves with the
    # scale that guarantees is what this did first: correct, and it left v at 0.34 of the
    # canvas -- two thirds of the texture thrown away at zero cost to fix.) The old plate
    # had every face addressing the same 0..1 corners, which is #1173: paint one panel
    # and all of them change.
    capH = max(bbox(p)[1] for _vi, p, _n, k in faces if k == "cap")
    bandH = {"wall": chord, "cap": capH}

    def pack(s):
        """Greedy shelf layout, walls in one band then caps in the next. Returns the
        islands' (u0, v0) and the canvas extents they actually occupy."""
        at = [None] * len(faces)
        vBase, right, top = 0.0, 0.0, 0.0
        for kind in ("wall", "cap"):
            u, rowTop = 0.0, vBase
            for i, (_vi, p, _n, kk) in enumerate(faces):
                if kk != kind:
                    continue
                w, h = bbox(p)
                if u + w * s > 1.0 + 1e-12:   # this band's shelves are all one height
                    u, rowTop = 0.0, rowTop + bandH[kind] * s
                at[i] = (u, rowTop)
                right = max(right, u + w * s)
                top = max(top, rowTop + h * s)
                u += w * s
            vBase = rowTop + bandH[kind] * s
        return at, right, top

    # The scale's ceiling is the widest single island (it can never wrap), not the
    # widest band: bounding by the band is what left 66% of the canvas unused, because
    # "the whole wall band fits one shelf" is a stricter rule than the canvas has.
    lo_s, hi_s = 0.0, 1.0 / max(bbox(p)[0] for _vi, p, _n, _k in faces)
    for _ in range(60):
        mid = (lo_s + hi_s) / 2.0
        if pack(mid)[2] <= 1.0:
            lo_s = mid
        else:
            hi_s = mid
    s = lo_s
    slots, right, top = pack(s)
    assert right <= 1.0 + 1e-12 and top <= 1.0 + 1e-12, \
        "%s: the islands leave the canvas (u to %.6f, v to %.6f)" % (name, right, top)
    for (vi, poly, _n, _k), (u0, v0) in zip(faces, slots):
        bx = min(p[0] for p in poly)
        by = min(p[1] for p in poly)
        for p in poly:
            lines.append("vt %.4f %.4f" % (u0 + (p[0] - bx) * s,
                                           v0 + (p[1] - by) * s))
    # Normals, one per face, in face order.
    for _vi, _poly, (nx, ny, nz), _k in faces:
        lines.append("vn %.4f %.4f %.4f" % (nx, ny, nz))
    nextVt = 1              # vt has its own index space, starting at the first vt line
    for k, (vi, _poly, _n, _k) in enumerate(faces):
        fields = " ".join("%d/%d/%d" % (v, nextVt + i, k + 1)
                          for i, v in enumerate(vi))
        lines.append("f " + fields)
        nextVt += len(vi)
    text, _ = smooth_normals.smooth("\n".join(lines) + "\n")
    with open(path, "w") as f:
        f.write(text)
    return area(sec) * chord, s, top


SPECS = [
    ("liftbody_4m", SEC4, 2.2,
     "# A flat bottom with chined shoulders, ends alike (#1231).\n"
     "# Box axes: x span, y thickness, z chord/stack -- bodyLiftForce's chord convention\n"
     "# (shipdef.h). Constant section, identical ends: a hull SECTION to join end to end,\n"
     "# so the flow cannot tell fore from aft and the pair's fore/back anchors are the\n"
     "# catalogue's base-wake convention, not a shape claim."),
    ("liftbody_2m", scale(SEC4, 0.5), 1.1,
     "# The small section of the same hull family (#1231), half the 4m section in every\n"
     "# axis, same chined profile.\n"
     "# Box axes: x span, y thickness, z chord/stack."),
]


def bottom_width(sec):
    ys = [y for _, y in sec]
    xs = [x for x, y in sec if y == min(ys)]
    return max(xs) - min(xs)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    gen_out.add_args(ap)
    args = ap.parse_args()
    for name, sec, chord, notes in SPECS:
        check_section(sec, name)
        path = gen_out.ship(args.out, "meshes", name + ".obj", force=args.force)
        vol, uvS, uvTop = emit(path, name, sec, chord,
                               header_for(name, sec, chord, notes))
        xs = max(abs(x) for x, _ in sec)
        ys = max(abs(y) for _, y in sec)
        # The areas the aero law reads, printed so the anchors in gen_parts.py can be
        # argued off the mesh instead of remembered. The silhouette the pass bills is
        # the CONVEX HULL's projection, so these are what it sees per flow direction:
        # section = head-on (flow along the chord), broadside = span x chord, planform
        # = the flat bottom, which is what Newtonian lift is made of.
        print("%s -> %s" % (name, path))
        print("    section %.3f m2  volume %.3f m3" % (area(sec), vol))
        print("    uv scale %.4f  islands reach v %.3f of the canvas" % (uvS, uvTop))
        print("    span %.2f  thickness %.2f  chord %.2f" % (2 * xs, 2 * ys, chord))
        print("    head-on %.3f m2  broadside %.3f m2  bottom planform %.3f m2"
              % (area(sec), 2 * xs * chord, bottom_width(sec) * chord))
    return 0


def header_for(name, sec, chord, notes):
    """The first line declares the generator, which is how utils/art/check_mesh_pins.py
    notices a generated asset at all; the lines under it say what the shape claims."""
    return ("# generated by gen_hull.py (chined hex section: span=%.6g chord=%.6g "
            "t=%.6g)\n" % (2 * max(abs(x) for x, _ in sec), chord,
                           2 * max(abs(y) for _, y in sec)) + notes)


if __name__ == "__main__":
    sys.exit(main())

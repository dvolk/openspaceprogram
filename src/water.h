#pragma once

// water.h -- buoyancy, water drag and splashdown policy, pure math (glm + STL)
// so tests/ can pin the law without Bullet or GL. Applier:
// Vehicle::applyWaterForces; datum: TerrainBody::waterSurfaceRadius().

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

namespace water {

/* ---- tuning: one spelling each ---- */
inline constexpr double kDefaultDensity = 1000.0;  // kg/m^3, when a body authors none
inline constexpr double kDragCd = 1.0;             // quadratic drag coefficient
/* Linear drag coefficient, in velocity units [m/s]: F_lin = rho*area*kLinearDrag*v.
   Wave-making/viscous damping that does not vanish at low speed, so a floating
   hull settles instead of bobbing for ages (quadratic drag is tiny below ~1 m/s). */
inline constexpr double kLinearDrag = 1.0;
/* Splashdown damage policy (forgiving like KSP): a water entry slower than this
   normal speed costs nothing; above it the usual impact cost applies. Retune
   here, or replace splashHurts(), without touching the applier. */
inline constexpr double kSplashSafeSpeed = 20.0;   // m/s
inline bool splashHurts(double speed) { return speed > kSplashSafeSpeed; }

/* A part's displaced-volume shape: its convex hull (part-local, faces CCW from
   outside), measured once at build. The volume model seam is clipBelow(): swap
   that function (and captureWaterHull) for another model. */
struct Hull {
    std::vector<glm::dvec3> verts;
    std::vector<uint32_t> faceStart;   // numFaces + 1 offsets into faceVerts
    std::vector<uint32_t> faceVerts;   // vertex indices, one polygon per face
    double volume = 0.0;               // [m^3]
    glm::dvec3 center = glm::dvec3(0.0);   // volume centroid, part-local
    double radius = 0.0;               // bounding sphere about center [m]

    bool valid() const {
        return volume > 0.0 && radius > 0.0
            && faceStart.size() >= 2 && !faceVerts.empty();
    }
};

/* Submerged volume of a convex polyhedron cut by the plane n.x = offset:
   the side n.x <= offset (the UNDERWATER side; n is the unit up vector). */
struct Submerged {
    double volume = 0.0;               // [m^3]
    glm::dvec3 centroid = glm::dvec3(0.0);   // part-local volume centroid
};

/* Measure a closed, outward-oriented convex hull (volume, centroid, radius).
   False when the faces enclose no positive volume (degenerate/flat). */
inline bool measure(Hull &h) {
    if(h.verts.size() < 4 || h.faceStart.size() < 2) { return false; }
    glm::dvec3 o(0.0);
    for(const glm::dvec3 &v : h.verts) { o += v; }
    o /= (double)h.verts.size();
    double vol6 = 0.0;
    glm::dvec3 cen6(0.0);
    auto addTri = [&](const glm::dvec3 &a, const glm::dvec3 &b,
                      const glm::dvec3 &c) {
        const double v6 = glm::dot(a - o, glm::cross(b - o, c - o));
        vol6 += v6;
        cen6 += v6 * (o + a + b + c);
    };
    const size_t nf = h.faceStart.size() - 1;
    for(size_t f = 0; f < nf; f++) {
        const uint32_t b = h.faceStart[f], e = h.faceStart[f + 1];
        if(e < b + 3) { return false; }
        const glm::dvec3 &v0 = h.verts[h.faceVerts[b]];
        for(uint32_t i = b + 1; i + 1 < e; i++) {
            addTri(v0, h.verts[h.faceVerts[i]], h.verts[h.faceVerts[i + 1]]);
        }
    }
    if(!(vol6 > 0.0) || !std::isfinite(vol6)) { return false; }
    h.volume = vol6 / 6.0;
    h.center = cen6 / (4.0 * vol6);
    if(!(h.volume > 1e-12) || !std::isfinite(h.volume)) { return false; }
    h.radius = 0.0;
    for(const glm::dvec3 &v : h.verts) {
        h.radius = std::max(h.radius, glm::length(v - h.center));
    }
    return h.radius > 0.0 && std::isfinite(h.radius);
}

/* Volume and centroid of the part of `h` below the plane n.x = offset
   (n unit, submerged side n.x <= offset). */
inline Submerged clipBelow(const Hull &h, const glm::dvec3 &n, double offset) {
    assert(std::fabs(glm::dot(n, n) - 1.0) < 1e-6 && "water plane normal is not unit");
    if(!h.valid()) { return Submerged{}; }
    /* Quick rejects and the fully-submerged fast path (no clip work). */
    const double centerDepth = offset - glm::dot(n, h.center);
    if(centerDepth <= -h.radius) { return Submerged{}; }
    if(centerDepth >= h.radius) { return Submerged{h.volume, h.center}; }

    const glm::dvec3 o = h.center;
    double vol6 = 0.0;
    glm::dvec3 cen6(0.0);
    auto addTri = [&](const glm::dvec3 &a, const glm::dvec3 &b,
                      const glm::dvec3 &c) {
        const double v6 = glm::dot(a - o, glm::cross(b - o, c - o));
        vol6 += v6;
        cen6 += v6 * (o + a + b + c);
    };
    std::vector<glm::dvec3> cut;   // plane-crossing points, for the cap
    cut.reserve(32);
    std::vector<glm::dvec3> poly, out;
    poly.reserve(32);
    out.reserve(32);

    const size_t nf = h.faceStart.size() - 1;
    for(size_t f = 0; f < nf; f++) {
        const uint32_t b = h.faceStart[f], e = h.faceStart[f + 1];
        poly.clear();
        for(uint32_t i = b; i < e; i++) { poly.push_back(h.verts[h.faceVerts[i]]); }
        out.clear();
        const size_t m = poly.size();
        for(size_t i = 0; i < m; i++) {
            const glm::dvec3 &p0 = poly[i];
            const glm::dvec3 &p1 = poly[(i + 1) % m];
            const double s0 = offset - glm::dot(n, p0);   // > 0 = submerged
            const double s1 = offset - glm::dot(n, p1);
            const bool in0 = s0 >= 0.0, in1 = s1 >= 0.0;
            if(in0 && in1) {
                out.push_back(p1);
            } else if(in0 != in1) {
                const double d = s0 - s1;
                const glm::dvec3 x = p0 + (p1 - p0) * (s0 / d);
                out.push_back(x);
                cut.push_back(x);
                if(in1) { out.push_back(p1); }
            }
        }
        for(size_t i = 1; i + 1 < out.size(); i++) {
            addTri(out[0], out[i], out[i + 1]);
        }
    }

    /* The waterline cap: dedupe the crossing points, order them around their
       mean in the plane, fan with normal +n (out of the submerged region). */
    const double tol = 1e-9 * std::max(1.0, h.radius);
    std::vector<glm::dvec3> cap;
    cap.reserve(cut.size());
    for(const glm::dvec3 &p : cut) {
        bool dup = false;
        for(const glm::dvec3 &q : cap) {
            if(glm::dot(p - q, p - q) <= tol * tol) { dup = true; break; }
        }
        if(!dup) { cap.push_back(p); }
    }
    if(cap.size() >= 3) {
        glm::dvec3 c(0.0);
        for(const glm::dvec3 &p : cap) { c += p; }
        c /= (double)cap.size();
        /* u perp n, v = n x u -> u x v = n; increasing angle is CCW from +n. */
        glm::dvec3 u = std::fabs(n.x) < 0.9 ? glm::cross(n, glm::dvec3(1.0, 0.0, 0.0))
                                            : glm::cross(n, glm::dvec3(0.0, 1.0, 0.0));
        u = glm::normalize(u);
        const glm::dvec3 v = glm::cross(n, u);
        std::sort(cap.begin(), cap.end(), [&](const glm::dvec3 &a, const glm::dvec3 &b) {
            return std::atan2(glm::dot(a - c, v), glm::dot(a - c, u))
                 < std::atan2(glm::dot(b - c, v), glm::dot(b - c, u));
        });
        for(size_t i = 1; i + 1 < cap.size(); i++) {
            addTri(cap[0], cap[i], cap[i + 1]);
        }
    }

    if(!(vol6 > 0.0) || !std::isfinite(vol6)) { return Submerged{}; }
    Submerged s;
    s.volume = std::min(h.volume, vol6 / 6.0);
    s.centroid = cen6 / (4.0 * vol6);
    if(!std::isfinite(s.volume) || !std::isfinite(s.centroid.x)) {
        return Submerged{};
    }
    return s;
}

/* Upward buoyant force for displaced `volume` in water of `density`, where the
   effective gravity (gravity + static frame terms) points along `down` [m/s^2]:
   F = -rho * V * down. Units: kg/m^3 * m^3 * m/s^2 = N. */
inline glm::dvec3 buoyantForce(double density, double volume,
                               const glm::dvec3 &down) {
    if(!(volume > 0.0) || !(density > 0.0)) { return glm::dvec3(0.0); }
    return -density * volume * down;
}

/* Hydrodynamic drag on a part moving at `vRel` through water: quadratic
   0.5*rho*Cd*A*|v|*v plus linear rho*area*linear*v, opposing the flow. */
inline glm::dvec3 dragForce(double density, double cd, double area,
                            const glm::dvec3 &vRel,
                            double linear = kLinearDrag) {
    const double speed = glm::length(vRel);
    if(!(speed > 1e-9) || !(area > 0.0) || !(density > 0.0)) {
        return glm::dvec3(0.0);
    }
    return -density * area * (0.5 * cd * speed + linear) * vRel;
}

/* Momentum clamp for an explicit drag force (wheel.h's stopRate pattern):
   never spend more than the point's relative momentum in one substep, i.e.
   |F| <= stopRate * speed. stopRate <= 0 turns the clamp off. */
inline glm::dvec3 clampDrag(const glm::dvec3 &force, double speed, double stopRate) {
    if(!(stopRate > 0.0)) { return force; }
    const double mag = glm::length(force);
    const double mom = stopRate * speed;
    if(mag > mom && mag > 0.0) { return force * (mom / mag); }
    return force;
}

}  // namespace water

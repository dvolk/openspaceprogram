// test_water -- the water law (src/water.h), as pure math.
// No Bullet, no GL: measure() and clipBelow() turn a convex part hull and a
// water plane into displaced volume + centroid; the force helpers and the
// splashdown policy are pinned beside them. The applier
// (Vehicle::applyWaterForces) and the per-part hull capture are covered in game.
//
// Build & run (from repo root): make test_water   (or: make test).

#include <cmath>
#include <cstdio>

#include <glm/glm.hpp>

#include "water.h"
#include "tchecks.h"

static water::Hull hullFrom(const std::vector<glm::dvec3> &verts,
                            const std::vector<std::vector<uint32_t>> &faces) {
    water::Hull h;
    h.verts = verts;
    h.faceStart.push_back(0);
    for(const std::vector<uint32_t> &f : faces) {
        for(uint32_t i : f) { h.faceVerts.push_back(i); }
        h.faceStart.push_back((uint32_t)h.faceVerts.size());
    }
    CHECK_TRUE(water::measure(h), "test hull measures");
    return h;
}

// Cube [-1,1]^3, faces CCW seen from outside.
static water::Hull unitCube() {
    return hullFrom(
        {{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
         {-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1}},
        {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4},
         {3, 7, 6, 2}, {0, 4, 7, 3}, {1, 2, 6, 5}});
}

// Octahedron with vertices on the unit axes; 8 triangular faces.
static water::Hull unitOctahedron() {
    return hullFrom(
        {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}},
        {{0, 2, 4}, {0, 4, 3}, {0, 3, 5}, {0, 5, 2},
         {1, 2, 5}, {1, 4, 2}, {1, 3, 4}, {1, 5, 3}});
}

int main() {
    const glm::dvec3 Z(0.0, 0.0, 1.0);
    const glm::dvec3 X(1.0, 0.0, 0.0);

    printf("== water::measure ==\n");
    {
        water::Hull c = unitCube();
        CHECK_NEAR(c.volume, 8.0, 1e-12, "cube volume");
        CHECK_NEAR(glm::length(c.center), 0.0, 1e-12, "cube center");
        CHECK_NEAR(c.radius, std::sqrt(3.0), 1e-12, "cube radius");

        water::Hull o = unitOctahedron();
        CHECK_NEAR(o.volume, 4.0 / 3.0, 1e-12, "octahedron volume");
        CHECK_NEAR(glm::length(o.center), 0.0, 1e-12, "octahedron center");
        CHECK_NEAR(o.radius, 1.0, 1e-12, "octahedron radius");

        CHECK_TRUE(!water::Hull{}.valid(), "empty hull is invalid");
        water::Hull bad;
        CHECK_TRUE(!water::measure(bad), "an empty hull does not measure");
    }

    printf("== water::clipBelow ==\n");
    {
        const water::Hull c = unitCube();
        // Half submerged (plane z = 0): lower half, centroid at z = -0.5.
        water::Submerged s = water::clipBelow(c, Z, 0.0);
        CHECK_NEAR(s.volume, 4.0, 1e-12, "half cube volume");
        CHECK_NEAR(s.centroid.z, -0.5, 1e-12, "half cube centroid z");
        CHECK_NEAR(glm::length(glm::dvec2(s.centroid.x, s.centroid.y)), 0.0,
                   1e-12, "half cube centroid is on the z axis");

        // Cut at z = 0.5: slab [-1, 0.5] -> height 1.5, volume 6, centroid -0.25.
        s = water::clipBelow(c, Z, 0.5);
        CHECK_NEAR(s.volume, 6.0, 1e-12, "z=0.5 cube volume");
        CHECK_NEAR(s.centroid.z, -0.25, 1e-12, "z=0.5 cube centroid z");

        // Fully submerged (offset past the bounding sphere) -> fast path.
        s = water::clipBelow(c, Z, 2.0);
        CHECK_NEAR(s.volume, 8.0, 1e-12, "full cube volume");
        CHECK_NEAR(glm::length(s.centroid), 0.0, 1e-12, "full cube centroid");

        // Fully above.
        s = water::clipBelow(c, Z, -2.0);
        CHECK_NEAR(s.volume, 0.0, 1e-12, "dry cube volume");
        CHECK_NEAR(glm::length(s.centroid), 0.0, 1e-12, "dry cube centroid");

        // Plane exactly on the bottom face (tangent, zero volume).
        s = water::clipBelow(c, Z, -1.0);
        CHECK_TRUE(s.volume <= 1e-9, "tangent plane has no volume");

        // Tilted plane through the centre: half the cube by symmetry; the centroid
        // lies opposite the plane normal. Per-component centroid = -13/48.
        const glm::dvec3 n = glm::normalize(glm::dvec3(1.0, 1.0, 1.0));
        s = water::clipBelow(c, n, 0.0);
        CHECK_NEAR(s.volume, 4.0, 1e-10, "tilted half cube volume");
        for(int i = 0; i < 3; i++) {
            CHECK_NEAR(s.centroid[i], -13.0 / 48.0, 1e-9,
                       "tilted half cube centroid component");
        }
        const water::Submerged other = water::clipBelow(c, -n, 0.0);
        CHECK_NEAR(s.volume + other.volume, 8.0, 1e-10,
                   "opposite half-spaces close on the full volume");
        CHECK_NEAR(glm::length(s.centroid * s.volume
                               + other.centroid * other.volume),
                   0.0, 1e-9, "opposite centroids balance");

        // Octahedron (triangular faces): z <= 0 is a square pyramid, vol 2/3,
        // centroid a quarter of the height below the base.
        const water::Hull o = unitOctahedron();
        s = water::clipBelow(o, Z, 0.0);
        CHECK_NEAR(s.volume, 2.0 / 3.0, 1e-12, "octahedron lower half volume");
        CHECK_NEAR(s.centroid.z, -0.25, 1e-12, "octahedron lower half centroid");
        // Sideways: x <= 0 is the left half, symmetric in y/z.
        s = water::clipBelow(o, X, 0.0);
        CHECK_NEAR(s.volume, 2.0 / 3.0, 1e-12, "octahedron side half volume");
        CHECK_NEAR(s.centroid.x, -0.25, 1e-12, "octahedron side half centroid");
        CHECK_NEAR(glm::length(glm::dvec2(s.centroid.y, s.centroid.z)), 0.0,
                   1e-12, "octahedron side half is centered on x");
    }

    printf("== buoyancy, drag and splash ==\n");
    {
        const glm::dvec3 down(0.0, 0.0, -9.81);
        const glm::dvec3 Fb = water::buoyantForce(1025.0, 2.0, down);
        CHECK_NEAR(Fb.z, 1025.0 * 2.0 * 9.81, 1e-9, "buoyancy magnitude = rho V g");
        CHECK_NEAR(glm::length(glm::dvec2(Fb.x, Fb.y)), 0.0, 1e-12,
                   "buoyancy opposes effective gravity");
        CHECK_NEAR(glm::length(water::buoyantForce(1000.0, 0.0, down)), 0.0,
                   1e-12, "no displaced volume, no buoyancy");

        const glm::dvec3 v(3.0, 0.0, 0.0);
        const glm::dvec3 Fd = water::dragForce(1000.0, 1.0, 2.0, v, 0.0);
        CHECK_NEAR(Fd.x, -0.5 * 1000.0 * 1.0 * 2.0 * 9.0, 1e-9,
                   "quadratic drag = 0.5 rho Cd A v^2");
        const glm::dvec3 Fl = water::dragForce(1000.0, 1.0, 2.0, v, 0.4);
        CHECK_NEAR(Fl.x,
                   -1000.0 * 2.0 * (0.5 * 1.0 * 3.0 + 0.4) * 3.0, 1e-9,
                   "linear drag adds rho*area*linear*v");
        CHECK_TRUE(glm::length(water::dragForce(1000.0, 1.0, 2.0, v))
                   > glm::length(water::dragForce(1000.0, 1.0, 2.0, v, 0.0)),
                   "the default drag includes damping at low speed");
        CHECK_NEAR(glm::length(water::dragForce(1000.0, 1.0, 2.0,
                                                glm::dvec3(0.0))), 0.0,
                   1e-12, "at rest, no drag");
        const glm::dvec3 raw = water::dragForce(1000.0, 1.0, 2.0, v, 0.0);
        const glm::dvec3 clamped = water::clampDrag(raw, 3.0, 100.0);
        CHECK_NEAR(glm::length(clamped), 100.0 * 3.0, 1e-9,
                   "momentum clamp caps |F| at stopRate * speed");
        CHECK_NEAR(glm::length(water::clampDrag(raw, 3.0, 0.0)),
                   glm::length(raw), 1e-12, "stopRate 0 turns the clamp off");
        CHECK_NEAR(glm::length(water::clampDrag(raw, 3.0, 100000.0)),
                   glm::length(raw), 1e-12, "a generous budget leaves drag alone");

        // Splashdown policy: forgiving below the single threshold.
        CHECK_TRUE(!water::splashHurts(water::kSplashSafeSpeed),
                   "at the safe speed, no damage");
        CHECK_TRUE(!water::splashHurts(water::kSplashSafeSpeed * 0.5),
                   "a gentle splash is free");
        CHECK_TRUE(water::splashHurts(water::kSplashSafeSpeed * 1.5),
                   "a hard entry hurts");
        CHECK_TRUE(water::kSplashSafeSpeed > 0.0, "threshold is positive");
    }

    printf("test_water: %d checks, %d red\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}

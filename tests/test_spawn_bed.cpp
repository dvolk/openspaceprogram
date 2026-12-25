// test_spawn_bed -- the spawn bed's pure orientation geometry (src/spawn_bed.h,
// #1685 P3, the first slice lifted out of vehicle.cpp). This file includes NOTHING
// but spawn_bed.h: that is the point. The module is geometry over glm, so a check
// that needed a world, a Game or Bullet would mean the boundary had leaked -- and
// this object failing to COMPILE is the canary for that, which test_scenarios.cpp
// (reaching the same functions through vehicle.h) cannot see. The deep angle pins
// live in test_scenarios.cpp; these are the load-bearing invariants the module
// stands on, pinned without the heavy header.
//
// Build & run (from repo root): make test_spawn_bed   (or: make test)

#include <cstdio>

#include "spawn_bed.h"
#include "tchecks.h"

int main() {
    printf("== faceAlong: an orthonormal basis, nose along dir ==\n");
    {
        const glm::dvec3 dir = glm::normalize(glm::dvec3(1, 2, -3));
        const glm::dmat3 b = faceAlong(dir);   // columns are (left, up, nose)
        CHECK_NEAR(glm::length(b[2]), 1.0, 1e-12, "the nose column is unit");
        CHECK_NEAR(glm::dot(b[2], dir), 1.0, 1e-12, "the nose column points along dir");
        CHECK_NEAR(glm::dot(b[0], b[1]), 0.0, 1e-12, "left is orthogonal to up");
        CHECK_NEAR(glm::dot(b[0], b[2]), 0.0, 1e-12, "left is orthogonal to the nose");
        CHECK_NEAR(glm::dot(b[1], b[2]), 0.0, 1e-12, "up is orthogonal to the nose");
    }

    printf("== faceAlong(dir, up_ref): the roll is named, not picked ==\n");
    {
        const glm::dvec3 dir = glm::normalize(glm::dvec3(0.3, -0.2, 0.9));
        const glm::dvec3 up = glm::normalize(glm::dvec3(0, 1, 0));
        const glm::dmat3 b = faceAlong(dir, up);
        // +Y takes up_ref with its component along the nose removed, so it is
        // parallel to up projected out of dir.
        const glm::dvec3 upProj = glm::normalize(up - glm::dot(up, dir) * dir);
        CHECK_NEAR(glm::dot(b[1], upProj), 1.0, 1e-9,
                   "the named roll axis is up_ref projected out of the nose");
    }

    printf("== bedNoseDir: a vertical aim asks for no heading ==\n");
    {
        const glm::dvec3 up(0, 0, 1), east(1, 0, 0), north(0, 1, 0);
        // |pitch| = 90 carries the heading terms away (cos(p) -> 0), so any heading
        // gives straight up: the two aims must meet.
        const glm::dvec3 a = bedNoseDir(up, east, north, 0.0, 90.0);
        const glm::dvec3 c = bedNoseDir(up, east, north, 180.0, 90.0);
        CHECK_NEAR(glm::length(a - c), 0.0, 1e-12, "a vertical aim ignores the heading");
        CHECK_NEAR(glm::dot(a, up), 1.0, 1e-12, "and it points straight up");
    }

    printf("== bedTurnTo: the bed still passes over the point, velocity across ==\n");
    {
        const glm::dvec3 rhat(1, 0, 0);                    // bed at +X
        const glm::dvec3 vhat(0, 1, 0);                    // moving +Y: plane is z = 0
        const glm::dvec3 want(0.6, 0.0, 0.8);              // unit: fly over a tilted point
        double tilt = -1.0;
        const glm::dvec3 v1 = bedTurnTo(tilt, rhat, vhat, want);
        CHECK(tilt >= 0.0, "the tilt is reported as a magnitude");
        CHECK_NEAR(glm::length(v1), 1.0, 1e-12, "the velocity stays unit");
        CHECK_NEAR(glm::dot(v1, want), 0.0, 1e-9, "the velocity is still across the circle");
    }

    printf("== bedPathAzimuth: a radial path inherits north ==\n");
    {
        const glm::dvec3 up(0, 0, 1), east(1, 0, 0), north(0, 1, 0);
        // a purely radial velocity has no horizontal component, so there is no
        // azimuth to inherit and the answer is north (0).
        CHECK_NEAR(bedPathAzimuth(glm::dvec3(0, 0, 5), up, east, north), 0.0, 1e-12,
                   "a radial path answers north");
    }

    if(g_failures == 0) { printf("test_spawn_bed: OK\n"); return 0; }
    printf("test_spawn_bed: %d of %d checks red\n", g_failures, g_checks);
    return 1;
}
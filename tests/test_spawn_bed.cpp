// test_spawn_bed -- the spawn bed's pure orientation geometry (src/spawn_bed.h,
// #1685 P3, the first slice lifted out of vehicle.cpp). This file pulls in
// spawn_bed.h and the check harness only -- no vehicle.h, no Game, no Bullet -- so
// compiling it proves the geometry is self-contained over core glm and std and runs
// headless with no Game/Bullet symbols; a Game TYPE used inside the header would
// fail this TU's compile, which test_scenarios.cpp (reaching the same functions
// through vehicle.h) cannot see. The deep angle pins live in test_scenarios.cpp;
// these are the load-bearing invariants the module stands on.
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

    printf("== bedNoseDir: vertical asks no heading; the basis reads N/E ==\n");
    {
        const glm::dvec3 up(0, 0, 1), east(1, 0, 0), north(0, 1, 0);
        // |pitch| = 90 carries the heading terms away (cos(p) -> 0), so any heading
        // gives straight up: the two aims must meet.
        const glm::dvec3 a = bedNoseDir(up, east, north, 0.0, 90.0);
        const glm::dvec3 c = bedNoseDir(up, east, north, 180.0, 90.0);
        CHECK_NEAR(glm::length(a - c), 0.0, 1e-12, "a vertical aim ignores the heading");
        CHECK_NEAR(glm::dot(a, up), 1.0, 1e-12, "and it points straight up");
        // the basis itself: heading 0 reads north, heading 90 reads east. A swap of
        // east/north passes the vertical check above (the heading terms are gone)
        // but reddens these.
        CHECK_NEAR(glm::length(bedNoseDir(up, east, north, 0.0, 0.0) - north), 0.0, 1e-12,
                   "heading 0 reads north");
        CHECK_NEAR(glm::length(bedNoseDir(up, east, north, 90.0, 0.0) - east), 0.0, 1e-12,
                   "heading 90 reads east");
    }

    printf("== bedTurnTo: the bed still passes over the point, velocity across ==\n");
    {
        const glm::dvec3 rhat(1, 0, 0);                    // bed at +X
        const glm::dvec3 vhat(0, 1, 0);                    // moving +Y: plane is z = 0
        // want is unit and off the bed's plane normal, tilted so the in-plane phase
        // turn (the contract's second half) actually runs; vhat is NOT across this
        // want (dot 0.48), so a bedTurnTo that no-oped would redden the check below.
        const glm::dvec3 want(0.6, 0.48, 0.64);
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

    printf("test_spawn_bed: %d checks, %d red\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}

// spawn_bed.h -- the spawn bed's pure orientation geometry, the first slice lifted
// out of vehicle.cpp: the attitude and turn math a bed is aimed and rolled with, over
// glm alone -- no Game, no Bullet, no world -- so the tests can pin it by hand. The
// scenario table, the TerrainBody-dependent helpers (wind, floors, radius) and the
// Game-coupled spawn orchestration follow in later slices; this is geometry and
// nothing else.
#pragma once

#include <algorithm>
#include <cassert>
#include <cmath>
#include <numbers>

#include <glm/glm.hpp>

// Nose (local +Z) along `dir`; roll axis = the coordinate axis most orthogonal to
// dir, so it is never singular for a unit dir.
inline glm::dmat3 faceAlong(const glm::dvec3 &dir)
{
    const glm::dvec3 z = glm::normalize(dir);
    const glm::dvec3 refs[3] = { {1, 0, 0}, {0, 1, 0}, {0, 0, 1} };
    int best = 0;
    for(int i = 1; i < 3; i++) {
        if(fabs(glm::dot(refs[i], z)) < fabs(glm::dot(refs[best], z))) best = i;
    }
    const glm::dvec3 x = glm::normalize(refs[best] - glm::dot(refs[best], z) * z);
    const glm::dvec3 y = glm::cross(z, x);
    return glm::dmat3(x, y, z);
}

// The same basis with the roll NAMED: +Y along `up_ref` once its component along
// the nose is removed. The one above picks its roll axis from three candidates,
// and a candidate is chosen by comparison, so `dir` tilting a degree or two off
// a coordinate plane rotates the whole airframe 90 deg about its own nose.
inline glm::dmat3 faceAlong(const glm::dvec3 &dir, const glm::dvec3 &up_ref)
{
    const glm::dvec3 z = glm::normalize(dir);
    const glm::dvec3 y0 = up_ref - glm::dot(up_ref, z) * z;
    assert(glm::dot(y0, y0) > 1e-12);   // up_ref along the nose: no roll to solve for
    const glm::dvec3 y = glm::normalize(y0);
    const glm::dvec3 x = glm::cross(y, z);
    return glm::dmat3(x, y, z);
}

/* An asked bed aim (#1220). The compass pair first: heading from local NORTH toward
   east (the atlas reading; buildingair's heading is about a platform deck's +X, which is
   a different quantity), pitch up out of the plane that basis spans. The basis is the
   caller's, so this stays axis-agnostic -- spawn_vehicle hands it the body's ROTATING
   frame, the one equirect.h owns.
   |pitch| = 90 is a direction, not a singularity: cos(p) carries the heading terms away
   and the answer is straight up (or down), where a heading asks for nothing. */
inline glm::dvec3 bedNoseDir(const glm::dvec3 &up, const glm::dvec3 &east,
                      const glm::dvec3 &north, double heading_deg, double pitch_deg) {
    const double h = glm::radians(heading_deg), p = glm::radians(pitch_deg);
    const double cp = std::cos(p);
    return glm::normalize(north * (std::cos(h) * cp) + east * (std::sin(h) * cp)
                          + up * std::sin(p));
}

/* The attitude of an aimed bed: nose along `nose`, roll named by the local up -- with
   the vertical case folded in rather than branched. The reference is
   up*cos(p) - ahead*sin(p), where sin(p) = dot(nose, up) and `ahead` is the horizon
   bearing the azimuth aimed: for any aim short of vertical that is parallel to up
   itself, so faceAlong picks the hull it always did; at vertical it is the continuous
   limit instead. The sign of the sin(p) term is the whole content at vertical: nose UP
   leaves the hull's top TRAILING at -ahead, nose DOWN LEADING at +ahead. Both signs
   are load bearing: a descending vertical aim given the up-nose limit arrives 180 deg
   rolled, and an asked aoa= then rides the reversed +X while the aero law keeps
   reporting the old AoA. tests/test_scenarios.cpp pins the two sides meeting. */
inline glm::dmat3 bedAttitude(const glm::dvec3 &nose, const glm::dvec3 &up,
                       const glm::dvec3 &east, const glm::dvec3 &north,
                       double heading_deg) {
    const double sp = glm::dot(nose, up);
    const double cp = std::sqrt(std::max(0.0, 1.0 - sp * sp));
    const double h = glm::radians(heading_deg);
    const glm::dvec3 ahead = north * std::cos(h) + east * std::sin(h);
    return faceAlong(nose, up * cp - ahead * sp);
}

/* Then the three turns the FLIGHT PATH does not take: roll about the hull's +Z, yaw
   about its +Y and incidence about its +X, post-multiplied so they read as body-frame
   turns. faceAlong(dir, up) builds the hull as (left, up, nose) -- +X is the pilot's
   LEFT -- and the signs are chosen for the reading a PLAYER types, not for the axes:
   roll + tips the RIGHT wing down; yaw + sends the nose to the pilot's right, so it
   needs Ry(-yaw); aoa + puts the nose ABOVE the flow, so it needs Rx(-aoa) -- that
   sign is drag.h's alpha and the SURFACE AoA readout's, so `aoa=4` and the row's
   `AoA=+4.0` are one angle. tests/test_scenarios.cpp pins all three against the
   basis. */
inline glm::dmat3 bedHullTurns(const glm::dmat3 &att, double roll_deg, double yaw_deg,
                        double aoa_deg) {
    /* Applied yaw, then bank, then incidence -- att * Ryaw * Rbank * Ralpha -- because
       post-multiplying makes each turn happen about the axes the previous ones left:
       yaw about the aimed-but-still-upright +Y (bank first and yaw=3 at roll=90 is a
       spin about the nose instead); bank about the nose that yaw left, so `roll=`
       never moves the nose; incidence LAST, about the wing span in its FINAL attitude
       -- the axis drag.h measures alpha about. Incidence before the bank leaves a
       banked hull's asked incidence short of the row's AoA: the incidence silently
       converts into sideslip (#459's trap, in the ask rather than the readout).
       No order makes all three exact at once -- with a yaw AND a bank asked together
       the row's alpha carries a cross term; test_scenarios pins the pairs and states
       the triple's residual there rather than here. */
    glm::dmat3 out = att;
    if(yaw_deg != 0.0) {
        const double r = glm::radians(-yaw_deg);
        const double c = std::cos(r), s = std::sin(r);
        out = out * glm::dmat3(glm::dvec3(c, 0.0, -s), glm::dvec3(0.0, 1.0, 0.0),
                               glm::dvec3(s, 0.0, c));
    }
    if(roll_deg != 0.0) {
        const double r = glm::radians(roll_deg);
        const double c = std::cos(r), s = std::sin(r);
        out = out * glm::dmat3(glm::dvec3(c, s, 0.0), glm::dvec3(-s, c, 0.0),
                               glm::dvec3(0.0, 0.0, 1.0));
    }
    if(aoa_deg != 0.0) {
        const double r = glm::radians(-aoa_deg);
        const double c = std::cos(r), s = std::sin(r);
        out = out * glm::dmat3(glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(0.0, c, s),
                               glm::dvec3(0.0, -s, c));
    }
    return out;
}

/* bedNoseDir read backwards, for the azimuth the player did NOT type: a lone `pitch=`
   lifts whatever path the bed had already settled onto, it does not steer the hull due
   north. So the azimuth comes from the velocity that bed had, projected into the horizon
   -- across the up is the only plane a flight-path azimuth lives in. A purely radial
   path has none to inherit and answers north, which is harmless because bedNoseDir
   ignores heading entirely at |pitch| = 90, where a radial velocity and an asked pitch
   meet. tests/test_scenarios.cpp pins the quadrant and the radial answer. */
inline double bedPathAzimuth(const glm::dvec3 &air, const glm::dvec3 &up,
                      const glm::dvec3 &east, const glm::dvec3 &north) {
    const glm::dvec3 across = air - up * glm::dot(air, up);
    if(glm::dot(across, across) <= 1e-18) { return 0.0; }
    return glm::degrees(std::atan2(glm::dot(across, east), glm::dot(across, north)));
}

/* Rodrigues: `v` turned by `ang` [rad] about the UNIT `axis`. Written out instead
   of through a quaternion because a bed turn rotates three vectors and builds no
   attitude, and vehicle.cpp builds attitudes with faceAlong, not quaternions. */
inline glm::dvec3 rotAbout(const glm::dvec3 &axis, double ang, const glm::dvec3 &v) {
    const double c = std::cos(ang), s = std::sin(ang);
    return v * c + glm::cross(axis, v) * s + axis * glm::dot(axis, v) * (1.0 - c);
}

/* WORLD unit vectors: `rhat` the bed's position dir, `vhat` its velocity (the plane
   normal is rhat x vhat), `want` the surface dir to fly over. Returns where the
   velocity goes under the two turns; `tilt_deg` reports the plane tilt. */
inline glm::dvec3 bedTurnTo(double &tilt_deg, const glm::dvec3 &rhat,
                     const glm::dvec3 &vhat, const glm::dvec3 &want)
{
    const glm::dvec3 nraw = glm::cross(rhat, vhat);
    const double nl = glm::length(nraw);
    assert(nl > 1e-9);   // a bed with no plane has no heading either
    const glm::dvec3 n0 = nraw / nl;
    /* How far the asked-for point sits out of the bed's plane: |want| = |n0| = 1,
       so asin is exact and the answer is within +-90 deg. */
    const double sin_off = glm::dot(want, n0);
    const double off = std::asin(sin_off);
    /* The tilt is a rotation about the node line -- the axis that already lies in
    BOTH the bed's plane and the plane through want -- by exactly that angle, which
    is the least turn that can put want in the plane (n0 - want*sin_off over
    cos(off) is its new normal: unit, and perpendicular to want). A point over the
    bed's own pole has no node line; any in-plane axis works there, and rhat keeps
    the meridian the bed already sat in. */
    glm::dvec3 k = glm::cross(want, n0);
    const double kl = glm::length(k);
    double tilt;
    if(kl < 1e-9) {
        k = glm::normalize(rhat);
        tilt = (sin_off >= 0.0 ? 1.0 : -1.0) * std::numbers::pi / 2.0;
    } else {
        k /= kl;
        tilt = off;
    }
    const glm::dvec3 n1 = rotAbout(k, tilt, n0);
    const glm::dvec3 r1 = rotAbout(k, tilt, rhat);
    /* Then turn within the tilted plane until the position direction is the point. */
    const double phase = std::atan2(glm::dot(glm::cross(r1, want), n1),
                                    glm::dot(r1, want));
    const glm::dvec3 v1 = rotAbout(n1, phase, rotAbout(k, tilt, vhat));
    tilt_deg = glm::degrees(std::fabs(tilt));
    /* Both halves of the contract, checked rather than assumed: the bed sits over
       the point, and its velocity is still across the circle (a tilt that left the
       velocity out of the plane would buy an eccentric bed at spawn). */
    assert(glm::dot(rotAbout(n1, phase, r1), want) > 1.0 - 1e-12);
    assert(std::fabs(glm::dot(v1, want)) < 1e-9);
    return v1;
}

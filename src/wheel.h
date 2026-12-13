// wheel.h -- the landing-gear ground law as pure math (glm + STL only), so tests
// can pin it without the physics chain. A wheel is a FORCE APPLIER on the one-body
// hull: the caller fills an Input, force() answers at the patch -- spring-damper,
// slip tire, static hold while it creeps, inside one friction circle mu*N; no
// drive force in v1. RIDE HEIGHT: compression measures from FULL EXTENSION, so
// the drawn wheel floats; a grounded face needs a mesh ride allowance (#1072).
#pragma once

#include <algorithm>
#include <cmath>

#include <glm/glm.hpp>

namespace wheel {

// Tire constants -- one spelling, tuned here.
inline constexpr double kGrip       = 0.9;    // friction coefficient mu
inline constexpr double kRollResist = 0.02;   // rolling-resistance coefficient
inline constexpr double kLatStiff   = 4000.0; // N per (m/s) of lateral slip
inline constexpr double kBrakeGrip  = 0.8;    // brake friction coefficient
inline constexpr double kSlipEps    = 0.3;    // m/s, tanh knee (viscous near 0)

/* Ray reach past full extension [m]. The ground can fall away faster than the
   strut extends: a banked deck edge (#1496) drops tan(30 deg) per metre crossed,
   so at 13 m/s of cross-track it falls 0.37 m in one 0.05 s step. At the old 0.2 m
   slop the ray missed the bank and the analytic fall-through dropped the wheel
   ~1.7 m; 1.0 m holds the surface to ~30 m/s of cross-track. Past R+T the spring
   clamps to zero force, so the longer ray only keeps CONTACT, never adds load. */
inline constexpr double kGroundRaySlop = 1.0;

/* A ray may only ever RAISE a wheel's ground (#1535): both candidates are metres
   down from the wheel, so the shorter wins. A collider built INTO the terrain --
   runway.obj's banks -- is not a floor; docs/terrain.md 5 has the measurements. */
inline double groundDist(double rayDist, double analyticDist) {
    return std::min(rayDist, analyticDist);
}

/* One strut's ground: its ray and its analytic answer, the latter projected onto
   the strut (it measures along local UP) and refused when non-positive, i.e. a
   hub under the surface. Why the projection lives here: #1535, docs/terrain.md. */
inline double strutGround(double rayDist, double analyticDist, double along) {
    const double down_strut = analyticDist / std::max(along, 0.2);
    return down_strut > 0.0 ? groundDist(rayDist, down_strut) : rayDist;
}

/* Bump stop (#1254): travel is the END OF THE FREE STROKE; past kStopStart x travel
   a quadratic buffer ramps in (never kicks), solid by kStopMax x travel. EXPLICIT
   force held a whole substep: the band's rate must stay inside h < 2/omega. */
inline constexpr double kStopStart = 1.0;    // fraction of travel where the buffer bites
inline constexpr double kStopMax   = 1.25;   // fraction of travel where it is solid
inline constexpr double kStopScale = 4.0;    // x spring AND damper over the stop band

/* THE DRAWN STRUT (#1166): `travel` is measured with the strut fully stretched, so
   slide = (travel - compression) - ride puts the drawn face `ride` above the deck.
   Meshes author the contact face at comp == travel. Nothing here reaches the
   physics: the collision hull keeps the part's nominal pose. */
inline double visualSlide(double travel, double compression, double ride) {
    return (travel - compression) - ride;
}

/* Strut sizing: a hull heavier than its authored strut rests on BULLET COLLISION
   (the regime the RIDE HEIGHT note refuses), so past the designed ride the GROUP
   sizes to the load -- springs in PARALLEL, comp = W / sum(k), damper scaled
   one-for-one to hold zeta. Corners and warp-10 touchdowns still out-load it (#1216). */
inline constexpr double kRideStroke = 0.106;  // m of static compression a strut group is sized for
inline constexpr double kRideMaxFraction = 0.75;   // of travel, the stroke a sized group may use
// What one hull's whole strut group must be multiplied by to stand at the designed
// ride: 1.0 (leave the catalogue alone) until the group's authored rate cannot hold
// `hullWeightN` up at kRideStroke, then the ratio that says it can. `shortestTravel`
// is the least stroke any strut in the group has, since they all compress together.
inline double sizingFactor(double hullWeightN, double sumAuthoredK, double shortestTravel) {
    if(hullWeightN <= 0.0 || sumAuthoredK <= 0.0 || shortestTravel <= 0.0) { return 1.0; }
    const double ride = std::min(kRideStroke, kRideMaxFraction * shortestTravel);
    const double need = hullWeightN / ride;
    return need > sumAuthoredK ? need / sumAuthoredK : 1.0;
}

// Everything force() needs about one wheel this substep. The caller computes
// the contact (ray + analytic fall-through) and the patch velocity; this header
// only turns those into a force.
struct Input {
    double compression;      // m, (radius+travel) - rayDistance, clamped [0, kStopMax*travel]
    /* m, the strut's free stroke (wheel_travel / leg_travel). 0 means "no authored
       bump stop" -- what a caller with no stroke figure to pass should use. */
    double travel = 0.0;
    double compressRate;     // m/s, d(compression)/dt (positive = closing)
    double spring;           // N/m
    double damp;             // N s/m
    glm::dvec3 normal;       // unit ground normal
    glm::dvec3 forward;      // unit rolling direction, in the ground plane (steered)
    glm::dvec3 contactVel;   // hull velocity at the patch (world)
    double brake;            // 0..1 brake demand
    /* kg/s: the hull's effective mass at this patch over the physics substep,
       split across the ground contacts sharing it. 0 turns the clamp off;
       defaulted so garbage lands on "off" -- a small positive one guts the brakes. */
    double stopRate = 0.0;
    /* Same budget along the strut normal, spent on the STRUT's closing rate
       (#862). 0 turns that clamp off. See force(). */
    double normalStopRate = 0.0;
    /* N: this contact's share of the force the REST of the substep handed the hull;
       force() throws away the normal part. While the patch CREEPS the contact answers
       what is left up to the friction circle -- else a steady side load parks a hull
       at a permanent crawl (#1184). A DRIVE force must NOT go in: the hold brakes motors. */
    glm::dvec3 push{0.0, 0.0, 0.0};
};

// The force the ground applies to the hull at the contact patch (world N).
// Zero when uncompressed (the wheel is airborne).
inline glm::dvec3 force(const Input &in) {
    if(in.compression <= 0.0) { return glm::dvec3(0.0); }

    /* Suspension: push along the normal, never pull. The damper is EXPLICIT: once
       damp*h > m/n it over-corrects the closing rate, so it gets impulse treatment (#862).
       The SPRING is not capped -- it holds the hull up -- but the strut PITCH mode can
       reach h*omega = 2; its bound is the caller's impulseMass(hull, rel, n)/(h*h). */
    /* Where the buffer is, computed BEFORE the damper: the stop band is damper-bound
       too. See the bump-stop block below. */
    const double band = in.travel > 0.0 ? (kStopMax - kStopStart) * in.travel : 0.0;
    double bite = 0.0;
    if(band > 0.0 && in.compression > kStopStart * in.travel) {
        bite = (in.compression - kStopStart * in.travel) / band;
        if(bite > 1.0) { bite = 1.0; }
    }
    double damper = in.damp * (1.0 + kStopScale * bite) * in.compressRate;
    if(in.normalStopRate > 0.0) {
        const double mom = in.normalStopRate * std::fabs(in.compressRate);
        if(std::fabs(damper) > mom) { damper = std::copysign(mom, damper); }
    }
    double N = in.spring * in.compression + damper;
    if(N < 0.0) { N = 0.0; }

    /* The bump stop: quadratic in the bite, so the rate comes in from nothing rather
       than stepping -- a step puts a force discontinuity where a parked hull sits.
       Added after the never-pull clamp: the stop only ever pushes. The damper's
       kStopScale rise holds the damping ratio through the band; without it, it rings. */
    if(bite > 0.0) { N += kStopScale * in.spring * band * bite * bite; }

    // Tire: split the patch velocity into rolling / lateral components.
    const glm::dvec3 n = in.normal;
    const glm::dvec3 f = in.forward;
    const glm::dvec3 l = glm::cross(n, f);
    const double vF = glm::dot(in.contactVel, f);
    const double vL = glm::dot(in.contactVel, l);
    const double slipMag = std::sqrt(vF * vF + vL * vL);
    double fLat  = -kLatStiff * vL;
    double fLong = -(kRollResist + in.brake * kBrakeGrip) * N
                   * std::tanh(vF / kSlipEps);

    /* Nor can a contact spend more than the slip momentum in front of it: both tire
       terms are EXPLICIT forces held for a whole substep, so a gain past mass/substep
       over-corrects the patch velocity and flips its sign -- a braked hull has exactly
       that gain (#770). This budget bounds the two VELOCITY terms; the static hold
       below is not a gain on velocity, so it answers to the friction circle alone. */
    if(in.stopRate > 0.0) {
        const double mag = std::sqrt(fLat * fLat + fLong * fLong);
        const double mom = in.stopRate * slipMag;
        if(mag > mom && mag > 0.0) {
            const double s = mom / mag;
            fLat *= s;
            fLong *= s;
        }
    }

    /* Static friction: holds the patch STILL, cancelling the push the rest of THIS
       substep handed the hull (exact, not a step behind). Only a BRAKED contact holds
       along rolling; across it every contact holds. Off past kSlipEps -- holding a
       SLIDING contact would gut a braked rollout. The share is the LINEAR push (#1193). */
    const glm::dvec3 pushT = in.push - n * glm::dot(in.push, n);
    double hLat = 0.0, hLong = 0.0;
    if(slipMag <= kSlipEps) {
        hLat = -glm::dot(pushT, l);
        if(in.brake > 0.0) { hLong = -glm::dot(pushT, f); }
    }

    /* Friction circle: over the SUM, because a contact cannot spend mu*N damping
       and mu*N holding on top of that. */
    const double mag = std::sqrt((fLat + hLat) * (fLat + hLat)
                                 + (fLong + hLong) * (fLong + hLong));
    if(mag > kGrip * N && mag > 0.0) {
        const double s = kGrip * N / mag;
        fLat *= s;
        fLong *= s;
        hLat *= s;
        hLong *= s;
    }

    return n * N + l * (fLat + hLat) + f * (fLong + hLong);
}

} // namespace wheel

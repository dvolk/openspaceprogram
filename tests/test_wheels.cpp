// test_wheels -- the landing-gear ground law (src/wheel.h), as pure math.
// No Bullet, no GL: wheel::force turns a contact + patch velocity into a force,
// and these pins keep that turn honest. The contact-finding (ray + analytic
// fall-through) and the one-body application live in Vehicle::applyGroundForces
// and are covered end-to-end by the runway e2e cases.
//
// Build & run (from repo root): make test_wheels   (or: make test). The sleeve
// pin at the end reads res/shaders/partsShader.vs as text, so the cwd matters.

#include <cmath>
#include <cstdio>
#include <cstring>

#include <glm/glm.hpp>

#include "wheel.h"
#include "tchecks.h"

// A wheel on flat ground: normal +Z, rolling +Y, at rest unless told otherwise.
static wheel::Input rest(double compression) {
    wheel::Input in;
    in.compression = compression;
    in.compressRate = 0.0;
    in.spring = 10000.0;
    in.damp = 1000.0;
    in.normal = glm::dvec3(0.0, 0.0, 1.0);
    in.forward = glm::dvec3(0.0, 1.0, 0.0);
    in.contactVel = glm::dvec3(0.0);
    in.brake = 0.0;
    in.stopRate = 0.0;   // momentum clamp off: these pins are about the gains, not
                         // the clamp -- at warp 1 the clamp cannot bind (2.7*g*h is
                         // ~0.04), so the clamp has its own pins below and a hull
                         // case at warp 10 in e2e.
    in.normalStopRate = 0.0;   // likewise for the strut damper (#862)
    return in;
}

int main() {
    printf("== wheel::force ==\n");
    const glm::dvec3 Z(0.0, 0.0, 1.0);

    // Airborne: no compression, no force (whatever the velocity).
    {
        wheel::Input in = rest(0.0);
        in.contactVel = glm::dvec3(0.0, 50.0, -5.0);
        CHECK_NEAR(glm::length(wheel::force(in)), 0.0, 1e-12, "airborne -> zero");
        in.compression = -0.1;
        CHECK_NEAR(glm::length(wheel::force(in)), 0.0, 1e-12, "negative compression -> zero");
    }

    // Static spring: F = k*x along the normal, nothing in the plane.
    {
        wheel::Input in = rest(0.1);
        const glm::dvec3 F = wheel::force(in);
        CHECK_NEAR(F.z, 10000.0 * 0.1, 1e-9, "spring push = k*x");
        CHECK_NEAR(F.x, 0.0, 1e-12, "static: no lateral");
        CHECK_NEAR(F.y, 0.0, 1e-12, "static: no rolling");
    }

    // Damper: closing fast adds push; opening fast subtracts, but never pulls.
    {
        wheel::Input in = rest(0.1);
        in.compressRate = 1.0;   // closing
        CHECK_NEAR(wheel::force(in).z, 10000.0 * 0.1 + 1000.0 * 1.0, 1e-9,
                   "damper adds on closing");
        in.compressRate = -1.0;  // opening hard: k*x - c = 1000 - 1000 = 0
        CHECK_NEAR(wheel::force(in).z, 0.0, 1e-9, "damper subtracts on opening");
        in.compressRate = -5.0;  // would go negative -> clamped to 0 (no stick)
        CHECK_NEAR(glm::length(wheel::force(in)), 0.0, 1e-12, "suspension never pulls");
    }

    // Rolling resistance opposes forward motion (and is small).
    {
        wheel::Input in = rest(0.1);
        in.contactVel = glm::dvec3(0.0, 20.0, 0.0);   // rolling forward
        const glm::dvec3 F = wheel::force(in);
        CHECK_TRUE(F.y < 0.0, "rolling resistance opposes forward");
        CHECK_TRUE(std::fabs(F.y) < 0.1 * F.z, "rolling resistance is a small fraction of load");
    }

    // Brake opposes forward motion, harder than rolling resistance.
    {
        wheel::Input in = rest(0.1);
        in.contactVel = glm::dvec3(0.0, 20.0, 0.0);
        const double roll = wheel::force(in).y;
        in.brake = 1.0;
        const double braked = wheel::force(in).y;
        CHECK_TRUE(braked < roll, "brake pushes back harder than rolling");
        CHECK_TRUE(braked < 0.0, "brake opposes forward");
    }

    // Lateral grip opposes sideways slip.
    {
        wheel::Input in = rest(0.1);
        in.contactVel = glm::dvec3(5.0, 0.0, 0.0);   // slipping +X (lateral)
        const glm::dvec3 F = wheel::force(in);
        CHECK_TRUE(F.x < 0.0, "lateral grip opposes slip");
        CHECK_NEAR(F.y, 0.0, 1e-9, "pure lateral slip: no rolling force");
    }

    // Friction circle: a huge slip cannot exceed mu*N in the plane.
    {
        wheel::Input in = rest(0.1);
        in.contactVel = glm::dvec3(500.0, 500.0, 0.0);
        const glm::dvec3 F = wheel::force(in);
        const double N = F.z;
        const double tang = std::sqrt(F.x * F.x + F.y * F.y);
        CHECK_TRUE(tang <= wheel::kGrip * N + 1e-6, "tangential capped at mu*N");
        CHECK_NEAR(N, 10000.0 * 0.1, 1e-9, "normal unaffected by slip");
    }

    // The normal component is always along the ground normal (a tilted deck).
    {
        wheel::Input in = rest(0.1);
        const glm::dvec3 n = glm::normalize(glm::dvec3(0.1, 0.0, 1.0));
        in.normal = n;
        in.forward = glm::normalize(glm::dvec3(0.0, 1.0, 0.0) - n * glm::dot(glm::dvec3(0.0, 1.0, 0.0), n));
        const glm::dvec3 F = wheel::force(in);
        const glm::dvec3 tang = F - n * glm::dot(F, n);
        CHECK_NEAR(glm::length(tang), 0.0, 1e-9, "static force is along the normal");
        CHECK_TRUE(glm::dot(F, n) > 0.0, "pushes out of the deck");
    }

    /* The momentum clamp (#770): the tangential pair may not spend more than
       stopping this substep's slip needs. Without it, a braked wheel's near-zero
       slip gain -- (kBrakeGrip+kRollResist)/kSlipEps = 2.7 N per N of load per
       m/s, against a one-substep budget of m/(n*h) -- over-corrects the patch
       velocity: the ratio is 2.7*g*h, mass-free, and it passes 1 at h = 0.042 s on
       Venus (warp 8 at --physics-hz 60). The sign flips every step, the suspension
       pumps, and a parked hull walks itself across a balloon deck at warp. */
    {
        // Lateral slip of 0.05 m/s: the raw gain is 4000 * 0.05 = 200 N.
        wheel::Input noClamp = rest(0.1);
        noClamp.contactVel = glm::dvec3(0.05, 0.0, 0.0);
        const glm::dvec3 raw = wheel::force(noClamp);
        CHECK_NEAR(std::fabs(raw.x), wheel::kLatStiff * 0.05, 1e-9,
                   "no clamp: lateral gain sets the force");

        noClamp.stopRate = 2000.0;   // 2000 kg/s * 0.05 m/s = 100 N of momentum
        const glm::dvec3 held = wheel::force(noClamp);
        CHECK_NEAR(std::fabs(held.x), 100.0, 1e-9,
                   "the contact spends its slip momentum, not its gain");
        CHECK_TRUE(held.x < 0.0 && raw.x < 0.0, "and it still opposes the slip");
        CHECK_NEAR(held.z, 10000.0 * 0.1, 1e-9, "the clamp leaves the normal alone");

        // A slip the friction circle already owns is unaffected: 5 m/s wants
        // 20 kN, mu*N is 900 N, and the momentum budget (10 kN) is not the limit.
        noClamp.contactVel = glm::dvec3(5.0, 0.0, 0.0);
        const glm::dvec3 slid = wheel::force(noClamp);
        CHECK_NEAR(std::hypot(slid.x, slid.y), wheel::kGrip * 1000.0, 1e-9,
                   "a slipping wheel still gets mu*N");

        // The brake is the term that bit: 0.05 m/s of rolling under a full brake
        // asks for 820 * tanh(0.05/0.3) = 135 N, above the 100 N in front of it.
        wheel::Input braked = rest(0.1);
        braked.brake = 1.0;
        braked.contactVel = glm::dvec3(0.0, 0.05, 0.0);
        const double want = (wheel::kRollResist + wheel::kBrakeGrip) * 1000.0
                            * std::tanh(0.05 / wheel::kSlipEps);
        const double unbuilt = wheel::force(braked).y;
        CHECK_NEAR(std::fabs(unbuilt), want, 1e-9, "no clamp: the brake drinks the slip");
        braked.stopRate = 2000.0;
        const double clamped = wheel::force(braked).y;
        CHECK_NEAR(std::fabs(clamped), 100.0, 1e-9, "a braked wheel cannot brake past a stop");
        CHECK_TRUE(clamped < 0.0, "still backwards");
    }

    /* The strut's DAMPER gets the same budget as the tire pair (#862). It is an
       explicit force held for a whole substep, so damp*compressRate over-corrects
       the closing rate once damp*h passes the mass one strut carries: shipped gear
       is 3000 N s/m under ~220 kg per wheel, so past h = 0.073 s -- which a
       hand-set --physics-hz 30 crosses and warp 10 at 60 Hz does not. */
    {
        wheel::Input strut = rest(0.1);
        strut.compressRate = 1.0;                     // closing at 1 m/s
        CHECK_NEAR(wheel::force(strut).z, 10000.0 * 0.1 + 1000.0, 1e-9,
                   "uncapped: the strut bills its own gain");
        strut.normalStopRate = 400.0;                 // 400 N of momentum in front of it
        CHECK_NEAR(wheel::force(strut).z, 10000.0 * 0.1 + 400.0, 1e-9,
                   "capped: the strut spends its substep momentum, not its gain");
        strut.compressRate = -1.0;                    // rebounding
        CHECK_NEAR(wheel::force(strut).z, 10000.0 * 0.1 - 400.0, 1e-9,
                   "the same cap on the rebound");
        wheel::Input soft = rest(0.01);
        soft.compressRate = -1.0;
        soft.normalStopRate = 400.0;
        CHECK_NEAR(wheel::force(soft).z, 0.0, 1e-9, "and a wheel still cannot stick");
        wheel::Input still = rest(0.1);
        still.normalStopRate = 1.0;                   // a tiny budget, no closing rate
        CHECK_NEAR(wheel::force(still).z, 10000.0 * 0.1, 1e-9,
                   "the SPRING is never capped -- it is what holds the hull up");
    }

    /* #862's mechanism, pinned at the one place it happens: a substep of the
       uncapped damper does not stop the strut closing, it REVERSES the closing
       rate past zero, and the rebound it invents is the energy the strut pumps.
       Shipped gear (wheel_damp 3000) under the ~220 kg one strut of a 658 kg hull
       carries, at h = 0.111 s (a hand-set --physics-hz 30) closing at 0.1 m/s:
       the damper alone asks 300 N, which over one substep is 0.151 m/s of change
       against 0.1 m/s of motion -- 1.5x too much. Capped at m/h = 1982 kg/s it
       asks 198 N, which spends the closing exactly (deadbeat). The real caller
       divides the budget across all the gear as well, so it lands under this.
       An envelope loop over 400 substeps was tried first and does NOT show growth
       at these constants (0.321 m decays to 0.049 m either way: the strut is
       damped at zeta 0.64); the growth shows up in the hull, through the friction
       circle, which is what the --physics-hz 30 platform run measures. */
    {
        const double m = 220.0, h = 0.111, v0 = 0.1;
        wheel::Input in = rest(0.1);
        in.damp = 3000.0;                              // shipped wheel_damp
        const double springOnly = wheel::force(in).z;   // compressRate 0
        in.compressRate = v0;
        const double damperRaw = wheel::force(in).z - springOnly;
        const double dvRaw = damperRaw / m * h;
        CHECK_NEAR(damperRaw, 3000.0 * v0, 1e-9, "the damper alone is c * closing rate");
        CHECK_TRUE(dvRaw > v0, "uncapped, one substep buys MORE velocity change than there is motion");
        in.normalStopRate = m / h;
        const double damperCap = wheel::force(in).z - springOnly;
        const double dvCap = damperCap / m * h;
        CHECK_NEAR(dvCap, v0, 1e-9, "capped at m/h the substep spends the closing, deadbeat");
        printf("   [strut h=%.3f] raw %.0f N = %.3f m/s against %.3f m/s of closing;"
               " capped %.0f N\n", h, damperRaw, dvRaw, v0, damperCap);
    }

    /* STATIC FRICTION (#1184). A surface holds a patch still; it does not merely
       damp it. Kerbin authors 5 m/s of surface wind, which is ~380 N of air on a
       parked 2.2 t lander, and against a tire pair proportional to SLIP that
       parked the hull at a permanent crawl -- load/gain, with the gain m/h from
       the momentum budget above, so the crawl grew with the substep: 0.01 m/s at
       warp 1, 0.05 m/s at warp 10, 21 m of track and the edge of the pad in three
       minutes of sim. The pins below are that wind, in N, on a contact whose
       whole friction circle (mu*N = 900 N here) is far bigger than the load. */
    {
        // A footpad (brake held on) answers a steady fore-and-aft load exactly.
        wheel::Input pad = rest(0.1);            // N = 10000*0.1 = 1000, circle 900
        pad.brake = 1.0;
        pad.push = glm::dvec3(0.0, 500.0, 0.0);  // the substep's push, +forward
        const glm::dvec3 held = wheel::force(pad);
        CHECK_NEAR(held.y, -500.0, 1e-9, "the hold cancels the push, not a fraction of it");
        CHECK_NEAR(held.z, 1000.0, 1e-9, "the suspension is untouched by it");

        // A free wheel holds ACROSS itself but rolls fore-and-aft: otherwise a
        // wheeled hull could never be pushed along its own wheels by the wind.
        wheel::Input free_ = rest(0.1);
        free_.push = glm::dvec3(0.0, 500.0, 0.0);
        CHECK_NEAR(wheel::force(free_).y, 0.0, 1e-9, "unbraked: no fore-and-aft hold");
        // l = n x f = -X, so a +X push asks for +500 along l, which is a force
        // applied at -X -- opposing the push, as it must be.
        free_.push = glm::dvec3(500.0, 0.0, 0.0);
        CHECK_NEAR(wheel::force(free_).x, -500.0, 1e-9, "a free wheel still grips sideways");

        // A push along the normal is the suspension's business, not the tire's.
        // With n = +Z these two CHECKs cannot tell whether force() projects push
        // into the ground plane at all (l and f are already in it), so the
        // tilted-deck block below is what weighs that projection.
        wheel::Input down = rest(0.1);
        down.brake = 1.0;
        down.push = glm::dvec3(0.0, 0.0, -5000.0);
        CHECK_NEAR(wheel::force(down).z, 1000.0, 1e-9, "no hold along the strut");
        CHECK_NEAR(wheel::force(down).y, 0.0, 1e-9, "and no invented tangential force");

        // The circle, not the momentum budget, bounds the hold. The old note here
        // warned that a caller capping the pair at stopRate*|v| would cancel a
        // hold in silence, so pin that the budget bounds only the velocity terms.
        wheel::Input poor = rest(0.1);
        poor.brake = 1.0;
        poor.stopRate = 1.0;                     // a hull with almost no slip momentum
        poor.push = glm::dvec3(0.0, 500.0, 0.0);
        CHECK_NEAR(wheel::force(poor).y, -500.0, 1e-9,
                   "a steady load is held even where the slip budget is nothing");

        // Overwhelm it and the surface gives, at mu*N exactly.
        wheel::Input slip = rest(0.1);
        slip.brake = 1.0;
        slip.push = glm::dvec3(0.0, 5000.0, 0.0);
        CHECK_NEAR(wheel::force(slip).y, -wheel::kGrip * 1000.0, 1e-9,
                   "past the circle the hull slides, at mu*N");

        // One circle for the sum: damping and holding together cannot exceed it.
        // The slip is inside the creep band (0.1 m/s) so the hold is live at all.
        wheel::Input both = rest(0.1);
        both.brake = 1.0;
        both.push = glm::dvec3(600.0, 0.0, 0.0);      // 600 N of hold, sideways
        both.contactVel = glm::dvec3(0.1, 0.0, 0.0);  // and 400 N of tire to damp
        const glm::dvec3 tot = wheel::force(both);
        const double tangential = std::sqrt(tot.x * tot.x + tot.y * tot.y);
        CHECK_NEAR(tangential, wheel::kGrip * 1000.0, 1e-9,
                   "the pair shares one mu*N rather than each getting one");
        CHECK_NEAR(tot.z, 1000.0, 1e-9, "and the sum leaves the strut alone");
    }

    /* The hold is STICTION, so it only exists while the patch creeps (the same
       kSlipEps band the tanh knee uses). An ungated hold answers a SLIDING
       contact too, and that is a different bug with the same signature: a braked
       hull rolling out is under kinetic friction, and cancelling this substep's
       air force there silently deletes the drag from its stopping distance (and
       a throttled braked plane from its acceleration). */
    {
        // 6 m/s of rolling under a 500 N fore-and-aft load: the load is not held.
        wheel::Input roll = rest(0.1);
        roll.brake = 1.0;
        roll.contactVel = glm::dvec3(0.0, 6.0, 0.0);
        roll.push = glm::dvec3(0.0, 500.0, 0.0);
        const double withLoad = wheel::force(roll).y;
        roll.push = glm::dvec3(0.0);
        CHECK_NEAR(withLoad, wheel::force(roll).y, 1e-12,
                   "a sliding wheel neither holds nor un-holds the substep's air");
        CHECK_TRUE(withLoad < 0.0, "and it still brakes the roll");
        CHECK_NEAR(withLoad, -(wheel::kRollResist + wheel::kBrakeGrip) * 1000.0, 1e-9,
                   "the brake at full kinetic grip, unmodified");

        // Same across the wheel: a drifting wheel grips by slip, not by holding.
        // N is 5x here (compression 0.5) so mu*N = 4500 leaves the 1600 N of slip
        // grip unscaled -- otherwise the circle clips both sides and the pin proves
        // nothing.
        wheel::Input drift = rest(0.5);
        drift.brake = 1.0;
        drift.contactVel = glm::dvec3(0.4, 0.0, 0.0);
        drift.push = glm::dvec3(500.0, 0.0, 0.0);
        const double drifted = wheel::force(drift).x;
        drift.push = glm::dvec3(0.0);
        CHECK_NEAR(drifted, wheel::force(drift).x, 1e-12, "no lateral hold past the band");
        CHECK_NEAR(drifted, -wheel::kLatStiff * 0.4, 1e-9, "just the slip grip");

        // The band edge: 0.2 m/s creeps (full hold), 0.4 m/s slides (none). The
        // load is 400 N, not 500, because at 0.2 m/s of braked slip the tyre is
        // already 478 N into mu*N = 900 and a bigger load would clip the circle
        // instead of showing the hold.
        wheel::Input edge = rest(0.1);
        edge.brake = 1.0;
        edge.push = glm::dvec3(0.0, 400.0, 0.0);
        edge.contactVel = glm::dvec3(0.0, 0.2, 0.0);
        const double creep = wheel::force(edge).y;
        edge.push = glm::dvec3(0.0);
        CHECK_NEAR(creep - wheel::force(edge).y, -400.0, 1e-9, "creeping: the hold is full");
        edge.contactVel = glm::dvec3(0.0, 0.4, 0.0);
        edge.push = glm::dvec3(0.0, 400.0, 0.0);
        const double sliding = wheel::force(edge).y;
        edge.push = glm::dvec3(0.0);
        CHECK_NEAR(sliding - wheel::force(edge).y, 0.0, 1e-12, "sliding: no hold at all");

        // A free wheel holds ACROSS itself at rest, so the gate is about slip, not
        // about the brake: without this, a wheeled hull would weathervane downwind.
        wheel::Input parked = rest(0.1);
        parked.contactVel = glm::dvec3(0.0, 0.2, 0.0);   // rolling free, slowly
        parked.push = glm::dvec3(500.0, 0.0, 0.0);       // and a crossload on it
        CHECK_NEAR(wheel::force(parked).x, -500.0, 1e-9,
                   "a slow free wheel still grips sideways");
        CHECK_NEAR(wheel::force(parked).y,
                   -wheel::kRollResist * 1000.0 * std::tanh(0.2 / wheel::kSlipEps), 1e-9,
                   "and rolls fore-and-aft: rolling resistance only, no hold");
    }

    /* The player-facing shape of #1184: a hull parked on a SLOPE, where the load
       to hold is gravity itself. n = normalize(0, 0.6, 1) is a 31 deg deck, whose
       downhill axis is f and whose normal is n, and a 1000 N vertical load then
       asks 1000*sin(31) = 514.5 N in the plane -- well inside the 900 N circle of
       this patch, so a held patch reads exactly that and nothing else.
       (Note what this does NOT pin: dropping force()'s projection of push into
       the ground plane changes nothing here or anywhere, because l and f are
       perpendicular to n by construction, so the normal part of push cannot
       reach dot(pushT, l) or dot(pushT, f). That line is insurance for a caller
       that fails to project its own `forward`, which both shipped loops do.) */
    {
        const glm::dvec3 n = glm::normalize(glm::dvec3(0.0, 0.6, 1.0));
        const glm::dvec3 f = glm::normalize(glm::dvec3(0.0, 1.0, 0.0)
                                             - n * n.y);
        const double downSlope = 1000.0 * 0.6 / std::sqrt(1.36);
        wheel::Input hill = rest(0.1);
        hill.normal = n;
        hill.forward = f;
        hill.brake = 1.0;
        hill.push = glm::dvec3(0.0, 0.0, -1000.0);   // a weight-like load, straight down
        const glm::dvec3 F = wheel::force(hill);
        CHECK_NEAR(glm::dot(F, f), -downSlope, 1e-6, "the deck holds the slope component");
        CHECK_NEAR(glm::dot(F, n), 1000.0, 1e-6, "while the strut carries the rest");
        CHECK_NEAR(glm::dot(F, glm::cross(n, f)), 0.0, 1e-6, "and nothing appears across it");

        // The same deck with the brake off: a wheel is free to roll away, and the
        // hold must not invent a force that keeps it on the hill.
        hill.brake = 0.0;
        CHECK_NEAR(glm::dot(wheel::force(hill), f), 0.0, 1e-12,
                   "an unbraked wheel holds no slope at all");
    }

    /* sizingFactor: any hull stands on its springs, not on Bullet collision. The
       GROUP is the unit, not the strut: the hull is rigid, so every wheel and
       footpad compresses by the same amount, comp = W / sum(k), and it is the sum
       that has to hold the weight up. Four things to hold -- at or under the
       designed ride the factor is exactly 1.0 (no shipped hull moves); past it the
       group lands back on the designed ride; every strut carries the SAME factor,
       which is what keeps the damper scaling with mass and the damping ratio still;
       and the ride never asks for more stroke than the shortest strut in the group
       can reach. */
    {
        const double kAuth = 25000.0, cAuth = 3000.0, travel = 0.15;
        const double g = 9.81;
        // The shipped datum: the skiff's loaded main compresses 0.106..0.109 of its
        // 0.4 travel (e2e 1158-b reads the free stroke), so a group sized to land an even
        // share on 0.106 engages just past where that hull sits at all -- and at that
        // hull the factor is exactly 1.0, bit for bit.
        const double skiffW = 658.11 * g;
        CHECK_NEAR(wheel::sizingFactor(skiffW, 3 * kAuth, travel), 1.0, 1e-12,
                   "a hull the strut was authored for is not retuned at all");
        CHECK_TRUE(3 * kAuth * wheel::kRideStroke > skiffW,
                   "which is because its authored group already clears the ride");
        CHECK_NEAR(3 * kAuth * wheel::kRideStroke / g, 810.4, 0.5,
                   "and the shipped gear starts sizing at this hull mass");

        // A 4.1 t spaceplane on three of these wants ~39.8 kN, against the 11.25 kN
        // (sum k x travel) the authored group can ever push. Before this rule that
        // hull sat on the runway on collision: nose wheel on its bump stops, a plane
        // the player read as glued to the deck.
        const double heavyW = 4061.63 * g;
        CHECK_TRUE(3 * kAuth * travel < heavyW, "the authored group cannot hold a 4 t hull");
        const double gain = wheel::sizingFactor(heavyW, 3 * kAuth, travel);
        CHECK_NEAR(gain * 3 * kAuth * wheel::kRideStroke, heavyW, 1e-6,
                   "sized, the group holds the weight up AT the designed ride");
        // The rate the game prints for this hull (e2e 1215). The 95 N/m gap between
        // this 9.81 and the sim's own 9.8026 at the runway deck is why the band is not
        // tighter: the sim answers local g, not a constant.
        CHECK_NEAR(gain * kAuth, 125202.0, 200.0, "which is the k= --leg-log prints for it");
        // The damper takes the SAME factor, so c/k never moves. Scaling it sqrt(k)
        // -- the c = 2 sqrt(k m) reflex -- leaves zeta falling like 1/sqrt(mass):
        // a 4 t hull lands at 0.26 vs the skiff's 0.64, ~40% overshoot per landing.
        const double massPer = heavyW / g / 3.0;
        CHECK_NEAR(cAuth * gain / (2.0 * std::sqrt(gain * kAuth * massPer)), 0.58, 0.01,
                   "linear scaling keeps the damping ratio near the skiff's");
        CHECK_NEAR(cAuth * std::sqrt(gain) / (2.0 * std::sqrt(gain * kAuth * massPer)), 0.26, 0.01,
                   "sqrt scaling is what leaves a heavy hull under-damped");

        // A hull standing on wheels AND footpads is ONE group: the legs' stiffness
        // counts towards holding the load up, so this hull needs nothing. Sizing each
        // strut against its own even share -- what the first cut of this rule did --
        // stiffened its gear to 35069 N/m while the legs already covered the load.
        const double mixedK = 2 * kAuth + 2 * 60000.0;
        CHECK_NEAR(wheel::sizingFactor(1516.92 * g, mixedK, travel), 1.0, 1e-12,
                   "a mixed group is sized as one spring, not two");
        CHECK_NEAR(wheel::sizingFactor(60000.0 * g, mixedK, travel),
                   60000.0 * g / wheel::kRideStroke / mixedK, 1e-9,
                   "and a heavier one is retuned once, for all of them together");

        // The ride is capped by the shortest strut in the group, since they all
        // compress together: a 0.02 m wheel would otherwise be asked to sit at 0.106,
        // permanently on its own bump stop.
        CHECK_NEAR(wheel::sizingFactor(heavyW, 3 * kAuth, 0.02),
                   heavyW / (wheel::kRideMaxFraction * 0.02) / (3 * kAuth), 1e-9,
                   "a short-travel group sizes to ITS stroke, not the default ride");
        CHECK_TRUE(wheel::sizingFactor(heavyW, 3 * kAuth, 0.02) > gain,
                   "which makes it stiffer still");
        CHECK_NEAR(wheel::sizingFactor(heavyW, 3 * kAuth, 0.3), gain, 1e-12,
                   "and a long-travel group is not capped at all");

        // Nothing to size.
        CHECK_NEAR(wheel::sizingFactor(0.0, 3 * kAuth, travel), 1.0, 1e-12,
                   "a hull with no weight on its struts changes nothing");
        CHECK_NEAR(wheel::sizingFactor(heavyW, 0.0, travel), 1.0, 1e-12,
                   "and neither does a group with no rate to scale");
        CHECK_NEAR(wheel::sizingFactor(heavyW, 3 * kAuth, 0.0), 1.0, 1e-12,
                   "nor one with no stroke to size against");
    }

    /* Bump stop (#1254). `travel` is the free stroke; past it the buffer keeps working,
       which is the difference between a strut that owns a landing and a strut that hands
       the landing to Bullet collision. */
    {
        // No authored stroke -> no stop at all. Every pin written before this change
        // builds Input without .travel, so this is the back-compat door.
        wheel::Input in = rest(10.0);
        CHECK_NEAR(wheel::force(in).z, 100000.0, 1e-9,
                   "no travel authored: the spring term stands alone, however deep");

        const double T = 0.4;
        in = rest(wheel::kStopStart * T);
        in.travel = T;
        CHECK_NEAR(wheel::force(in).z, 10000.0 * wheel::kStopStart * T, 1e-9,
                   "at the bite point the stop contributes exactly nothing");
        wheel::Input qUnder = rest(wheel::kStopStart * T - 1e-9);
        qUnder.travel = T;
        wheel::Input qOver = rest(wheel::kStopStart * T + 1e-9);
        qOver.travel = T;
        CHECK_TRUE(std::fabs(wheel::force(qOver).z - wheel::force(qUnder).z) < 1.0,
                   "and it ramps in rather than stepping at the bite");

        // Quadratic in the bite: half way into the band is a quarter of its wall force.
        in.compression = wheel::kStopStart * T + 0.5 * (wheel::kStopMax - wheel::kStopStart) * T;
        in.travel = T;
        const double band = (wheel::kStopMax - wheel::kStopStart) * T;
        CHECK_NEAR(wheel::force(in).z, 10000.0 * in.compression
                   + wheel::kStopScale * 10000.0 * band * 0.25,
                   1e-9, "half into the band = a quarter of the stop's force");
        in.compression = wheel::kStopMax * T;
        CHECK_NEAR(wheel::force(in).z, 10000.0 * wheel::kStopMax * T
                   + wheel::kStopScale * 10000.0 * band, 1e-9, "solid end = the whole stop");
        in.compression = 3.0 * T;
        CHECK_NEAR(wheel::force(in).z, 10000.0 * 3.0 * T
                   + wheel::kStopScale * 10000.0 * band, 1e-9,
                   "past solid the stop saturates -- the spring keeps its own slope");

        // Monotone, and never a pull, whatever the rate.
        double prev = -1.0;
        for(double x = 0.0; x <= 2.0 * T; x += T / 20.0) {
            wheel::Input q = rest(x);
            q.travel = T;
            const double F = wheel::force(q).z;
            CHECK_TRUE(F >= prev, "the push only ever grows through the stop");
            CHECK_TRUE(F >= 0.0, "and never pulls, however deep");
            prev = F;
        }
        wheel::Input open = rest(0.05);
        open.travel = T;
        open.compressRate = -50.0;   // opening like mad
        CHECK_NEAR(glm::length(wheel::force(open)), 0.0, 1e-12,
                   "a strut on the stop still cannot stick");
    }

    /* What the stop buys, in joules rather than in feel. The parked ride and the solid
       end bound the energy one strut can take; three of them bound the hull's. These are
       the numbers behind #1254: the shipped strut's wall is worth about 1.3 m/s of
       descent, which is why a "gentle" 1-3 m/s touchdown used to flip a plane. */
    {
        const double g = 9.8026;                       // Kerbin's runway deck
        const double m = 658.11;                       // skiff_gear
        // Integrate force over compression at zero rate: what the strut can store.
        auto absorb = [](double spring, double travel, double from, double to) {
            const int n = 2000;
            const double h = (to - from) / n;
            double W = 0.0;
            for(int i = 0; i < n; i++) {
                const double x = from + h * (i + 0.5);
                wheel::Input in = rest(x);
                in.spring = spring;   // rest() authors 10 kN/m; these pins rate the struts we ship
                in.travel = travel;
                W += wheel::force(in).z * h;
            }
            return W;
        };
        // The OLD shipped strut (travel 0.15, before #1254 restored 0.4): 25 kN/m, 0.15 m,
        // parked 0.086 m down. Kept as the reference the bump stop was sized against.
        const double oldStatic = m * g / (3 * 25000.0);
        CHECK_NEAR(oldStatic, 0.0860, 1e-3, "the old 0.15 strut parks this far down");
        CHECK_TRUE(oldStatic < wheel::kStopStart * 0.15,
                   "which is short of the bite, so a parked hull never meets the stop");
        const double oldFree = 3.0 * absorb(25000.0, 0.15, oldStatic, 0.15);
        CHECK_NEAR(std::sqrt(2.0 * oldFree / m), 1.312, 0.05,
                   "its free stroke is worth this much touchdown sink");
        CHECK_TRUE(oldFree < 0.5 * m * 1.5 * 1.5,
                   "so a 1.5 m/s arrival used to be past the strut entirely");
        // What the stop itself buys on the old 0.15 strut: it nearly doubles the wall, and
        // that is all it buys -- the rest is stroke, which is what #1254 restored.
        const double oldSolid = 3.0 * absorb(25000.0, 0.15, oldStatic, wheel::kStopMax * 0.15);
        CHECK_NEAR(std::sqrt(2.0 * oldSolid / m), 1.895, 0.05,
                   "and the stop takes the shipped strut's ceiling to this");
        CHECK_TRUE(oldSolid > 1.7 * oldFree, "measured, that is most of a doubling");
        // The softer-spring retune TARGET considered for #1254: 21 kN/m, 0.4 m of free
        // stroke, stop to 0.5 m, parked 0.102 m down. The shipped catalogue did NOT take the
        // softer spring -- it kept 25 kN/m and restored the stroke (next block); stroke, not
        // rate, is what fixed the endo.
        const double newStatic = m * g / (3 * 21000.0);
        const double newW = 3.0 * absorb(21000.0, 0.4, newStatic, wheel::kStopMax * 0.4);
        CHECK_NEAR(newStatic, 0.1024, 1e-3, "the retuned strut parks here");
        CHECK_NEAR(std::sqrt(2.0 * newW / m), 5.048, 0.1,
                   "and stroke plus stop takes the touchdown ceiling to this");
        CHECK_TRUE(newW > 8.0 * oldFree, "measured, that is an order of magnitude more strut");
        // The ACTUAL shipped catalogue after #1254: 25 kN/m (unchanged), travel restored to
        // 0.4 m, parked 0.086 m down. This is the config e2e 1254-a/b land upright on.
        const double shipFree = 3.0 * absorb(25000.0, 0.4, oldStatic, 0.4);
        const double shipSolid = 3.0 * absorb(25000.0, 0.4, oldStatic, wheel::kStopMax * 0.4);
        CHECK_NEAR(std::sqrt(2.0 * shipFree / m), 4.17, 0.1,
                   "the shipped 0.4 free stroke is worth ~4.2 m/s of touchdown sink");
        CHECK_NEAR(std::sqrt(2.0 * shipSolid / m), 5.54, 0.2,
                   "and to the solid end of the stop ~5.5 m/s");
        CHECK_TRUE(shipFree > 8.0 * oldFree,
                   "restoring the stroke is an order of magnitude more cushion than 0.15");
    }

    /* THE DRAWN STRUT (#1166). visualSlide() is the whole render rule: the collision hull
       stays at the nominal pose and keeps travel - comp of clearance, while the mesh moves
       down the strut by (travel - comp) - float, so the gap the eye sees is the authored
       float at every compression. That un-welds the two quantities #1166 found tangled:
       the ride height (travel - W/nk) and the stroke the spring has used are no longer the
       same number wearing two hats. */
    {
        const double T = 0.4, flt = 0.02;
        CHECK_NEAR(wheel::visualSlide(T, T, flt), -flt, 1e-12,
                   "solid on its stop: the pad draws ABOVE where it was placed");
        CHECK_NEAR(wheel::visualSlide(T, 0.0, flt), T - flt, 1e-12,
                   "fully stretched: the pad draws at the end of its travel");
        CHECK_NEAR(wheel::visualSlide(T, T - flt, flt), 0.0, 1e-12,
                   "no slide at all at the authored pose");
        // The point of the whole thing: what the player sees does not move while the strut
        // works, from fully stretched through the bump stop.
        for(double comp = 0.0; comp <= wheel::kStopMax * T + 1e-12; comp += T / 10.0) {
            const double drawn = (T - comp) - wheel::visualSlide(T, comp, flt);
            CHECK_NEAR(drawn, flt, 1e-12, "the drawn float holds while the strut works");
        }
        CHECK_TRUE(wheel::visualSlide(T, wheel::kStopMax * T, flt) < 0.0,
                   "bottomed out, the pad draws up rather than through the deck");
        // The shipped gear (travel 0.15, float 0.02) at the compression the game actually
        // parks it at, and at the end of the stop. The second line is the #1158 hover: with
        // no slide, a bottomed-out 0.15 m strut showed its pad 150 mm in the air.
        CHECK_NEAR(wheel::visualSlide(0.15, 0.086, 0.02), 0.044, 1e-3,
                   "the shipped gear, parked: 44 mm of slide");
        CHECK_NEAR(wheel::visualSlide(0.15, 0.15 * wheel::kStopMax, 0.02), -0.0575, 1e-3,
                   "and at the stop: 57 mm up, not 150 mm down");
    }

    /* THE SLEEVE HAS TO STAY LIT (#1302). The oleo post is drawn as a unit mesh stretched
       along +Z by the slide, so the model matrix handed to the shader is not orthonormal --
       and this project's "Normal" uniform IS the model matrix (body.cpp DrawModelAt). The
       cap's normal arrives with length == slide, which is 0.25..0.29 for the shipped gear
       parked on the runway, and partsShader.fs clamps its light term into [0.15, 1.0], so
       an un-normalized normal puts that 10x10 cm face at the dark floor exactly where the
       strut meets the hull -- the one place the sleeve is supposed to be looking at. The
       shader source is not compiled by any unit test, so the line is pinned as text. */
    {
        FILE *f = std::fopen("res/shaders/partsShader.vs", "r");
        CHECK_TRUE(f != nullptr, "partsShader.vs readable");
        if(f) {
            char buf[4096];
            const size_t n = std::fread(buf, 1, sizeof(buf) - 1, f);
            buf[n] = '\0';
            std::fclose(f);
            CHECK_TRUE(std::strstr(buf, "normalize(Normal * vec4(normal, 0.0))") != nullptr,
                       "partsShader.vs normalizes the model-transformed normal");
        }
    }

    /* ONE STRUT, TWO ANSWERS (#1535): the nearer wins, and the analytic one measures
       along local UP while the ray runs down the strut, so it projects first -- at 60
       deg a 1.8 m surface is 3.6 m of strut, and a raw min sinks the hull's patch. */
    {
        CHECK_NEAR(wheel::groundDist(2.0, 3.0), 2.0, 1e-12, "a deck over the ground holds");
        CHECK_NEAR(wheel::groundDist(5.0, 2.0), 2.0, 1e-12, "a bank buried in it does not");
        CHECK_NEAR(wheel::strutGround(5.0, 2.0, 1.0), 2.0, 1e-12, "up: nothing to project");
        CHECK_NEAR(wheel::strutGround(2.0, 1.8, 0.5), 2.0, 1e-12,
                   "leaned strut: the radial 1.8 m is 3.6 m down the strut");
        CHECK_NEAR(wheel::strutGround(2.0, 0.5, 0.0), 2.0, 1e-12,
                   "cos clamps at 0.2: a sideways strut cannot invent ground");
        CHECK_NEAR(wheel::strutGround(5.0, -1.0, 1.0), 5.0, 1e-12,
                   "a hub under the surface: the analytic answer offers nothing");
    }

    printf("test_wheels: %d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}

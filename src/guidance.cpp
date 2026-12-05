#include "guidance.h"
#include "vehicle.h"
#include "frame.h"
#include "terrain.h"
#include <cassert>
#include <cmath>
#include <map>
#include <algorithm>

// glm::length2 lives in gtx/norm; the experimental opt-in must precede the
// include. This file only compiled before because vehicle.h opens it first.
#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/norm.hpp>

/* Tuning constants, hoisted so the flight test can be re-flown against a
   different value with a one-line diff. Every number is what the closed loop in
   tests/test_guidance.cpp settled on, not what looked plausible. */
static const double kFlatHalf = 0.03;  // pitch-over half-angle altitude, as a fraction of the ask
/* Flight-tuned like the line above, and still under 1 so the scheduled turn ends INSIDE
   the air it was sized from: at and above the air top lastDynPressure is exactly 0, so a
   turn that outlasts the sky is flying blind in vacuum. Capped by the ask in pathAngle(). */
static const double kFlatAir = 0.40;   // ... and as a fraction of the air OVERHEAD (#960, #962)
/* Air column (kg per m^2 above the launch point) at which a sky counts FULLY
   in the schedule: where "air that can push back" starts. Authored bodies leave
   a wide gap around it (out: Pluto 2, Mars 171, Duna 204; in: Kerbin 10328,
   Eve 11904, Venus 1.04e6), but Kerbin sits only ~3% over its own column and
   readings follow each hull's COM -- the threshold's placement in that band is
   untested and #978 owns the decision. */
static const double kAirColumnFull = 10e3;
static const double kLeadFrac = 0.5;   // node burn starts this fraction of its length early
/* #941: logic ticks (not seconds -- step() takes no dt) between asking for a
   press the caller refused. ~1 s of real time at any warp: enough that an EVA
   fix shows the mission carry on, not often enough to bury the log. */
static const int kPressRetryTicks = 60;

/* The pitch schedule: a commanded PATH ANGLE against ALTITUDE. 90 deg (straight
   up) off the pad, 45 deg at h_half metres of climb, -> 0 as we climb.

   That altitude is metres of CLIMB SINCE THE LAUNCH, not height above the datum
   (#979): a launch born inside its own sky would otherwise start kilometres INTO
   its turn, and #930's ratchet means it can never ask steeper again.

   Airless, flat EARLY and LOW is what buys apoapsis cheaply -- that is what
   kFlatHalf * ask is for. Inside air that shape is wrong: drag bills (CdA/m) *
   integral(1/2 rho v ds), the PATH flown through dense air times how fast, so a
   hull that only balances drag at speed must climb out first and lean over
   after. Hence the air term: in air, h_half is at least kFlatAir * the air
   overhead. It only ever DELAYS the flatten -- airless bodies (or all-air-below)
   get overhead 0 and the shape pinned in tests/test_guidance.cpp. The profile's
   overshoot past the ask at these values is the finite-burn question #611 owns.

   The caller feeds this the HIGH-WATER CLIMB, not the live height (#930): a
   schedule over a coordinate is two-way in time, so a hull dragged back down
   would be told to point up harder and sink for ever. */
static double pathAngle(double climb, double ask_alt, const AirFacts &air) {
    const double h_ask = kFlatHalf * std::max(ask_alt, 0.0);
    /* Two bounds on the air term, both found on Duna (50 km of sky over a 20 km
       mission): CAPPED BY THE ASK -- a turn that outlasts the ask has no stopping
       point; WEIGHTED BY THE AIR -- the term sizes the turn by path LENGTH through
       air while drag bills its MASS ((CdA/m) * int(rho v ds)), and a thin sky buys
       no trajectory, so below kAirColumnFull it stops counting at all. Both read
       the air OVERHEAD at the hull (#962): top minus where the launch began, and
       the profile's own pressure there. */
    const double weight = std::min(1.0, std::max(air.column, 0.0) / kAirColumnFull);
    const double h_air = kFlatAir * weight
                       * std::min(std::max(air.overhead, 0.0), std::max(ask_alt, 0.0));
    const double h_half = std::max(1000.0, std::max(h_ask, h_air));
    return std::atan2(h_half, std::max(0.0, climb));   // 90 deg at launch, -> 0 as we climb
}

/* The speed ceiling: how fast the ship may go at this radius and still have its
   apoapsis at the ask (current point as the arc's low end):
   v^2 = mu (2/r - 2/(r + r_ask)). The throttle is not decoration on this game's
   stages -- an over-throttled ship spends the mission's delta-v in its first
   minutes -- so the law steers ENERGY with the throttle and DIRECTION with the
   aim, and following this cap IS the transfer: it falls as the ship climbs and
   equals circular speed exactly at the ask. */
static double speedCap(double mu, double r, double ask_r) {
    const double v2 = mu * (2.0 / std::max(1.0, r) - 2.0 / (std::max(1.0, r) + std::max(r, ask_r)));
    return std::sqrt(std::max(0.0, v2));
}

/* A unit vector perpendicular to `up` that does not need the body to spin: seed
   with the coordinate least aligned with up (never parallel, so the difference
   can never be the zero vector), then remove the radial part. Seeding +x
   unconditionally NaNs at a pole where x happens to be 1, and NaN < eps is
   false -- the NaN then sails through every gate below. */
static glm::dvec3 tangent(glm::dvec3 up) {
    const glm::dvec3 seed = (std::fabs(up.x) < 0.9) ? glm::dvec3(1.0, 0.0, 0.0)
                                                    : glm::dvec3(0.0, 0.0, 1.0);
    return glm::normalize(seed - up * glm::dot(seed, up));
}

void AscentLaw::setLaunchHeading(const GuidanceState &s) {
    const glm::dvec3 up = glm::normalize(s.pos);
    /* east: the direction the body's pole-line carries a point at this latitude.
       The axis is the body's POLE (Frame::spinAxisRelTo), not omega() -- a body
       that does not spin still has a pole, and reading omega() zeroed this cross
       product, handing back a RADIAL heading for the whole flight (#610 review). */
    glm::dvec3 e1 = glm::cross(s.spin_axis, up);
    if(!(glm::length2(e1) > 1e-12)) {
        /* Standing on the pole, or no usable axis: azimuth is meaningless there.
           Take any HORIZONTAL direction and say so. */
        launch_h_ = tangent(up);
        why_ = "no launch azimuth at this site: inclination left to the launch heading";
        return;
    }
    e1 = glm::normalize(e1);
    const glm::dvec3 e2 = glm::normalize(glm::cross(up, e1));   // toward the pole
    if(target.inc_rad < 0.0) { launch_h_ = e1; return; }        // due east
    /* A horizontal launch's inclination comes from how much of its heading points
       POLEWARD: cos(i) = cos(az_from_east) * cos(lat), and e1 is east / e2
       poleward at every latitude, so the poleward share IS cos(i)/cos(lat).
       Measured from east (where e1 falls out of the cross product); the textbook
       "azimuth from north" is 90 deg off it. */
    const double cos_lat = std::abs(glm::dot(e2, s.spin_axis));
    if(!(cos_lat > 1e-6)) {
        /* The pole itself: cos(lat) is 0 there, so the division below has no
           answer. Any heading from a pole gives the same inclination (90 deg),
           so take one and say what happened. */
        launch_h_ = tangent(up);
        why_ = "asked inclination unreachable from a pole: flew a meridian instead";
        return;
    }
    const double poleward = std::cos(target.inc_rad) / cos_lat;
    if(std::abs(poleward) > 1.0) {
        /* Unreachable from this latitude: an inclination flatter than the site's
           own cannot be had by any heading. Due east is the closest the geometry
           allows -- say so rather than pretending. This is a RANGE gate, not a
           NaN gate: std::abs(NaN) > 1.0 is false, so it would wave a NaN into the
           acos below (#622). The arm doors refuse a NaN inclination before here. */
        launch_h_ = e1;
        why_ = "asked inclination unreachable from this site: flew due east instead";
        return;
    }
    const double az = std::acos(poleward);   // [0,pi] from due east, toward the pole
    launch_h_ = glm::normalize(std::cos(az) * e1 + std::sin(az) * e2);
}

void AscentLaw::pressRefused(PressRefusal kind) {
    /* #941: the press the law asked for did not happen, and stages_left -- its
       only staging feedback -- stays exactly where it was, so the caller has to
       say so. A refusal is a door held shut, not a verdict: the phase machine
       and the throttle latch stay as they were, and a stage that runs dry while
       the door is shut still ends the mission the tick after its ask
       (guidance.h: waiting on a player for an unbounded time is the rejected
       alternative design). */
    if(!active()) { return; }
    press_refused_ = kind;
    if(kind != PressRefusal::Crew) { return; }
    /* Only the fixable refusal is asked again: EVA the kerbal and the next ask
       separates. A root seam is how the craft was built in the VAB, so re-asking
       would print one refusal per second until the mission ended. */
    stage_asked_at_ = -1;
    stage_retry_in_ = kPressRetryTicks;
}

AscentCommand AscentLaw::step(const GuidanceState &s) {
    AscentCommand c;
    assert(s.sea_r >= 0.0);   // a datum below the centre would make altitudes lie
    conic_ok_ = false;
    if(!active()) { return c; }
    if(s.railed) {
        /* Bullet is not stepping this hull, so an armed thrust here is a silent
           no-op (tick.cpp skips railed ships in the force loop). Say so rather
           than logging a burn that never happened. */
        why_ = "ship is on rails: no commands sent";
        return c;
    }
    if(!(glm::length2(s.pos) > 1.0) || !std::isfinite(s.mu) || s.mu <= 0.0) {
        phase_ = AscentPhase::Failed; why_ = "no usable conic around this body"; return c;
    }

    /* A hull that has come back to the ground is not a mission still flying
       (#931): the Pad -> Ascent edge below is one-way and nothing else re-reads
       grounded, so a landed ship kept a live mission and the verdict it printed
       was the consequence ("the tanks are dry"), not the cause. Ask first, so
       the landing outranks the dry tanks. Anything past Pad was airborne at
       least once -- a return, not a refusal to start. */
    if(phase_ != AscentPhase::Pad && s.grounded) {
        phase_ = AscentPhase::Failed; why_ = "the ship came back down"; return c;
    }

    const OrbitElements o = computeOrbitElements(s.pos, s.vel, s.mu);
    last_el_ = o;
    conic_ok_ = true;
    const glm::dvec3 up = glm::normalize(s.pos);
    const double r = glm::length(s.pos);
    const double speed = glm::length(s.vel);
    const bool elliptic = o.traj == TrajectoryClass::Elliptic;
    const double apo_asl = elliptic ? apoapsisAsl(o, s.sea_r) : -1.0;
    const double peri_asl = periapsisAsl(o, s.sea_r);

    if(phase_ == AscentPhase::Pad && launch_h_ == glm::dvec3(0.0)) {
        setLaunchHeading(s);
        /* The turn follows this vector for the whole flight, so a bad one is not
           a local bug: a non-horizontal heading climbs for ever and a NaN one
           poisons every command after it. */
        assert(std::isfinite(launch_h_.x) && std::isfinite(launch_h_.y) && std::isfinite(launch_h_.z));
        assert(std::fabs(glm::dot(launch_h_, up)) < 1e-6);
    }

    /* A stage that cannot push is not a stage to fly, and the two ways it cannot
       are different answers: no engine pointing the way, or nothing left to burn.
       availableAccel() alone cannot tell them apart -- a potential that never
       reads the tanks (#607), healthy at zero fuel -- hence has_propellant.
       Staging (#928): the law ASKS, it never presses. A stage is over when the
       plan says so (s.stage_due) or it has run dry while presses remain. One ask
       per value of stages_left (stage_asked_at_) so a press does not fire every
       tick; a press that separated nothing stepped the counter, so a later one
       can still be asked. A REFUSAL is the case the counter cannot see --
       stages_left stays put -- so pressRefused() carries the answer back (#941)
       and stage_retry_in_ throttles an unfixed refusal to about one ask a second. */
    if(stage_retry_in_ > 0) { stage_retry_in_--; }
    if(s.stages_left != last_stages_seen_) {
        /* The counter moved, so a press did happen -- and any refusal the caller
           reported before it is not the reason the stack is still together. */
        press_refused_ = PressRefusal::None;
        last_stages_seen_ = s.stages_left;
    }
    bool press = false;
    if(stage_retry_in_ <= 0 && s.stages_left > 0 && s.stages_left != stage_asked_at_) {
        if(s.stage_due || !s.has_propellant) { press = true; }
    }
    if(press) {
        c.want_stage = true;
        stage_asked_at_ = s.stages_left;
    }

    const bool can_thrust = s.accel_max > 0.0 && s.has_propellant;
    if(!can_thrust && !press && (phase_ == AscentPhase::Pad || phase_ == AscentPhase::Ascent
                       || phase_ == AscentPhase::Coast || phase_ == AscentPhase::Circ)) {
        phase_ = AscentPhase::Failed;
        /* "the tanks are dry" alone is true but useless when the stack is still
           in one piece because a press was refused (#941) -- say which. Static
           strings: why_ is a const char *. */
        why_ = s.accel_max <= 0.0 ? "no thrust available"
             : press_refused_ == PressRefusal::Crew ? "the tanks are dry, and a stage press was refused (crew aboard)"
             : press_refused_ == PressRefusal::Root ? "the tanks are dry, and a stage press was refused (root seam)"
             : "the tanks are dry";
        return c;
    }

    /* The third way a stage cannot fly: engine and fuel, but less push than the
       planet's pull. Nothing downstream can discover it -- the phase machine
       waits for an apoapsis a grounded TWR<1 hull never builds -- so the only
       verdict the player ever got was the empty tanks. Ask on the first tick
       instead. accel_max is rated full throttle (guidance.h), so a partly closed
       lever is not a false alarm. Only while grounded: in the air a weak stage is
       a slow climb, the law's business, not a refusal. */
    if(s.grounded && s.accel_max < s.mu / (r * r)) {
        phase_ = AscentPhase::Failed;
        why_ = "this stage cannot lift off: its thrust is below its own weight";
        return c;
    }

    /* Done is a pair of apsides, never a speed: periapsis at or above the ask
       (the FLOOR -- the ground is cleared) and apoapsis within shape_band above
       it (the CEILING -- we did not overshoot). Periapsis alone would call a
       20 x 300 km answer to an 80 x 200 km ask a success, and a ship thrown past
       the target at 900 m/s Done. The band is not a fudge: it is how far a finite
       burn overshoots the number it steers at (~4%); outside it is a different
       orbit from the one asked for. */
    const double shape_band = std::max(3e3, 0.06 * std::max(target.apo_asl, 0.0));
    if(elliptic && peri_asl >= target.peri_asl && apo_asl <= target.apo_asl + shape_band) {
        phase_ = AscentPhase::Done; why_ = "periapsis at the ask, apoapsis inside the band";
        c.throttle = 0.0; return c;
    }

    // ---- phase machine ----------------------------------------------------
    if(phase_ == AscentPhase::Pad && !s.grounded) { phase_ = AscentPhase::Ascent; }

    if(phase_ == AscentPhase::Ascent) {
        /* Burn until the APOAPSIS is at the ask: that is the transfer, and the
           rest of the mission is one burn at its far end. */
        if(elliptic && apo_asl >= target.apo_asl) { phase_ = AscentPhase::Coast; }
    } else if(phase_ == AscentPhase::Coast && can_thrust) {
        /* Start the circularisation burn BEFORE the node, by half of its own
           length: the node is where dv is cheapest, so the burn should straddle
           it. Sizing the lead from the burn rather than from a constant matters
           at low asks, where the dv is big and the burn is not impulsive -- the
           further it strays from the node the more of it raises the apsis it is
           NOT trying to fix. */
        const double r_node = std::max(1.0, o.apoapsis_r);
        const double v_node = (elliptic && o.semi_major > 0.0)
            ? std::sqrt(std::max(0.0, s.mu * (2.0/r_node - 1.0/o.semi_major))) : 0.0;
        const double dv_need = std::sqrt(s.mu / r_node) - v_node;   // what the burn owes
        assert(can_thrust);   // the branch above tests it: a dry tick that is
                              // pressing this tick has no burn to size, and the next
                              // tick either has thrust or has nothing left to press
                              // and Fails (#928)
        const double burn_len = dv_need / s.accel_max;
        /* The lead is sized from the burn, never from the tick: half a burn-
           length is seconds to tens of seconds at every in-envelope ask, so no
           tick rate makes it vanish (#610 review: a 2*dt floor changed no flown
           case and left). Sleeping past the time test is not a failure mode --
           the radial_vel term catches an approach that has passed the node. */
        const double lead = burn_len * kLeadFrac;
        const bool at_node = (o.time_to_apo >= 0.0 && o.time_to_apo <= lead) || o.radial_vel <= 0.0;
        if(at_node) {
            phase_ = AscentPhase::Circ;
            /* Capture the node: gating the cutoff on the LIVE apoapsis, which
               this very burn is raising as it speaks, stops early (the old
               prototype answered a 50 km ask with 16.9 x 50.1 km). Stop against
               this captured number instead. */
            circ_node_r_ = std::max(o.apoapsis_r, r);
        }
    } else if(phase_ == AscentPhase::Circ
              && o.periapsis_r >= std::min(circ_node_r_, s.sea_r + target.peri_asl)) {
        /* The burn has caught the node it was aimed at: periapsis cannot be
           lifted past the apoapsis it is matched to without over-circularising
           somewhere else, so this is as done as this profile gets. The shape
           test above decides WHICH verdict -- claiming an orbit nobody asked for
           is worse than admitting the profile missed it. */
        if(elliptic && peri_asl >= target.peri_asl && apo_asl <= target.apo_asl + shape_band) {
            phase_ = AscentPhase::Done; why_ = "circularised at the captured node";
        } else {
            phase_ = AscentPhase::Failed;
            why_ = "the burn caught the node but the orbit is not the ask: this profile "
                   "overshoots at this altitude";
        }
        c.throttle = 0.0;
        return c;
    }

    // ---- the aim ----------------------------------------------------------
    const bool at_node_burn = (phase_ == AscentPhase::Coast || phase_ == AscentPhase::Circ);
    if(at_node_burn) {
        /* Prograde: while coasting it costs nothing and the ship is ready the
           instant the burn starts; during the burn itself the dv has to be
           exactly along the velocity or it bends the plane instead of raising
           the periapsis. */
        c.burn = (phase_ == AscentPhase::Circ) && can_thrust;
        pitch_ = 0.0;
        c.aim = speed > 1.0 ? glm::normalize(s.vel) : up;
        if(!c.burn) { return c; }
    } else {
        const double alt = r - s.sea_r;
        /* The turn's zero, set ONCE on the schedule's first tick (#979): the
           question is "what ground did this hull come from". A hull ON the ground
           there (a pad, an air platform's deck, #977) takes its own height --
           the datum reading would put a 56 km deck 56 km INTO its own turn, and
           #930's ratchet means it can never ask steeper. A hull already FLYING
           reads its climb from the datum; reading the arm tick as a launch holds
           it at exactly 90 deg while it loses height and buries its periapsis
           (#982). */
        if(apex_alt_ < 0.0) {
            apex_alt_ = alt;
            launch_alt_ = s.grounded ? alt : 0.0;
        } else if(alt > apex_alt_) {
            /* The high-water mark, not this tick's height (pathAngle()'s note):
               stops the nose swinging back up when the hull sinks. */
            apex_alt_ = alt;
        }
        const double gamma = pathAngle(apex_alt_ - launch_alt_, target.apo_asl, air_);
        pitch_ = glm::degrees(gamma);
        /* Until the ship is actually moving downrange, "horizontal" is the
           heading we chose for the target inclination. After that it is where
           the ship is really going, which keeps the turn in the plane the conic
           already has. */
        const glm::dvec3 horiz_v = s.vel - up * glm::dot(s.vel, up);
        const glm::dvec3 hdir = (glm::length(horiz_v) > 20.0) ? glm::normalize(horiz_v) : launch_h_;
        glm::dvec3 aim = std::sin(gamma) * up + std::cos(gamma) * hdir;
        if(!(glm::length2(aim) > 1e-12)) { aim = up; }   // NaN must fall back too
        c.aim = glm::normalize(aim);
        c.burn = can_thrust;
    }

    // ---- the throttle: close on the speed ceiling ------------------------
    const double v_cap = speedCap(s.mu, r, s.sea_r + std::max(target.apo_asl, 0.0));
    const double band = 0.1 * v_cap + 20.0;    // proportional band, about a second of full thrust
    c.throttle = c.burn ? std::clamp((v_cap - speed) / band, 0.05, 1.0) : 0.0;
    return c;
}

const char *AscentLaw::phaseName() const {
    switch(phase_) {
        case AscentPhase::Pad:      return "pad";
        case AscentPhase::Ascent:   return "ascent";
        case AscentPhase::Coast:    return "coast";
        case AscentPhase::Circ:     return "circ";
        case AscentPhase::Done:     return "done";
        case AscentPhase::Failed:   return "failed";
    }
    return "?";
}

/* The air a mission is armed inside, read off the hull once (#961 moves it off
   the tick, #962 moves it from the datum to the hull).

   The HEIGHT half is how much of the climb happens inside air -- NOT
   atmosphere.enabled, the LOADER's flag: physical() is this repo's one answer to
   "is there air here?", so the law cannot disagree with the aero pass. An
   airless body hands the law zeros and gets the schedule it has always had.

   The WEIGHT half is the profile's own pressure ABOVE the hull, weighed with
   airGravity() the way dragAtm() weighs air (#697, #739) -- Pa into the kg/m^2
   the drag integral gets to spend. Read at the hull's COM, not the pad's
   plaque, so a deck starting inside its own sky is sized from the air overhead
   rather than the whole column. */
AirFacts airAboveHull(const Vehicle &v) {
    if(v.m_parent == nullptr) { return AirFacts(); }
    const AtmosphereParams &atmo = v.m_parent->surface.atmosphere;
    if(!atmo.physical()) { return AirFacts(); }
    /* A body with air is a body to fly in, so by here the mission needs a built hull:
       comPos() below walks its bullet body. A frameless fixture returned earlier. */
    assert(v.hull != nullptr);
    /* Metres above the datum, from the body's ROTATING frame. A building bubble's
       origin is the building, not the body centre (#850), so |com| at kerbin_dock
       would read a few hundred metres and credit a hull that is above every kilometre
       of Kerbin's air with all of it. */
    const double r = glm::length(v.posInBodyRot(v.comPos()));
    const double alt_asl = r - v.m_parent->seaLevelRadius();
    const double air_g = v.m_parent->airGravity();
    /* Same rule as dragAtm's (#708): air needs a field to be weighed in. A loaded
       body always has a mu, so this only fires on a hand-built one. */
    assert(air_g > 0.0);
    /* One profile read, at arm time. The aero pass builds its DragAtmosphere per hull
       per substep; this builds one once per mission, and it is the same copy so the
       pressure cannot come from a different profile than the drag will bill. */
    const DragAtmosphere atm = dragAtm(atmo, *v.m_parent);
    return airOverhead(atmo.top(), alt_asl, airPressure(atm, alt_asl), air_g);
}

/* The SlewFree latch, and only the latch. Idempotent: Command's Sas case TOGGLES,
   so sending the mode that IS latched releases it and the next call finds
   SlewNone and sends nothing. flyAscent runs this on every tick it does not fly
   and Game::cancelAscent runs it once, so it must be safe either way. */
static void releaseAscentSas(Vehicle &v) {
    if(v.slewRequestMode() == SlewFree) { v.Command(ShipCmd(Sas, SlewFree), true); }
}

void releaseAscent(Vehicle &v) {
    releaseAscentSas(v);
    if(!v.throttleKeyHeld()) {
        v.Command(ShipCmd(ThrottleSet, 0.0f), true);
    }
}

bool flyAscent(Vehicle &v, AscentLaw &law, double dt, bool *want_stage) {
    /* The law's press request, if this caller wants one (#928). Cleared first so a
       bail-out tick -- inactive law, no frame, a NaN aim -- reports no ask rather
       than last tick's. */
    if(want_stage != nullptr) { *want_stage = false; }
    if(!law.active()) {
        /* Let go of the ship: SlewFree is a latch that keeps a hull awake (off
           rails) forever, so leaving it set after Done would hand the ship to a
           law that has already stopped thinking. The LEVER is not touched --
           the verdict tick already wrote it -- and a Cancel mid-burn has no
           such tick, so it calls releaseAscent() to close both. */
        releaseAscentSas(v);
        return false;
    }
    if(v.m_parent == nullptr || v.frame == nullptr) { return false; }

    /* One frame dance per tick, then the law never sees a frame. The rotating
       frame is what a hull near the surface lives in, and its GetVel() is the
       ground-relative velocity: on a pad ship that is literally zero. */
    Frame *inertial = v.frame->getNonRotFrame();
    if(inertial == nullptr) { inertial = v.frame; }
    GuidanceState s;
    v.comStateIn(inertial, s.pos, s.vel);
    s.mu = v.m_parent->mu;
    s.sea_r = v.m_parent->seaLevelRadius();
    /* Nothing about the air is read here any more (#961): the law holds what it was
       armed with, from airAboveHull() above. This stays a snapshot of what MOVES. */
    s.grounded = v.isGrounded();
    s.railed = v.onRails;
    s.accel_max = v.availableAccel();
    /* The tanks, not the potential (see step()'s can_thrust gate): canBurn() asks
       per IGNITED engine, over the resources THAT engine actually draws and the
       fuel groups it can reach (#607/#610) -- a stage carrying unburnt ore or a
       colleague's monoprop is still not a stage that can fly. */
    s.has_propellant = v.canBurn();
    /* The staging plan, from the hull and not from the law (#928): which presses are
       still reachable, and whether this one is due. stageIsDue() walks the fuel graph
       the way canBurn() does, so it lives with the graph; the law sees two facts. */
    s.stages_left = v.stagesLeft();
    s.stage_due = v.stageIsDue();
    /* The body's POLE, from the frame that owns it -- not omega(), which is zero
       for a body that does not spin and left the launch heading degenerate. */
    s.spin_axis = v.frame->spinAxisRelTo(inertial);

    const AscentCommand c = law.step(s);
    /* Report the press here rather than at the end: a press has nothing to do with
       the aim, so a tick that bails below on a bad aim still honours the law's ask
       (the counter has already been spent in the law, so swallowing the request
       here would strand the stage for the rest of the mission). */
    if(want_stage != nullptr) { *want_stage = c.want_stage; }
    /* A NaN aim means something upstream is broken: ShipCmd(Aim) would leave the
       hull holding its last good setpoint, so refuse the whole tick rather than
       send it (pointingTo() fails closed on the same thing, #609). */
    if(!(std::isfinite(c.aim.x) && std::isfinite(c.aim.y) && std::isfinite(c.aim.z))) { return false; }
    /* A ZERO aim is a different answer -- "there is no direction to point at",
       what the Done and Failed ticks return. It cancels the aim, NOT the rest
       of the command: an early return here left the throttle lever wherever
       the circularisation burn had parked it. */
    const bool aimed = glm::length2(c.aim) > 1e-12;
    if(aimed) {
        /* Back into the hull's basis: pointingTo() and ShipCmd(Aim) both speak
           the frame the hull lives in, exactly as slewTargetDir() does when it
           resolves prograde from the conic. */
        const glm::dvec3 aim_hull = glm::transpose(v.frame->GetOrientRelTo(inertial)) * c.aim;
        /* The latch, not the toggle: Command's Sas case releases a mode that is
           already latched, so it is only ever sent when the mode is NOT latched.
           A law that re-sent it every tick would flicker itself off. */
        if(v.slewRequestMode() != SlewFree) { v.Command(ShipCmd(Sas, SlewFree), true); }
        v.Command(ShipCmd(Aim, aim_hull), true);
    }
    assert(!c.burn || aimed);   // burning along no direction is a contradiction, not a coast

    /* burn is not decoration: armed thrust is cleared every tick (tick.cpp), so
       ShipCmd(Thrust) is what lights the engine -- and the throttle LEVER latches
       separately, so a stale full lever burns through the whole coast phase.
       Light it when the law says burn; put the lever back when it does not. */
    if(c.burn) {
        v.Command(ShipCmd(Thrust), true, dt);   // armed thrust is cleared every tick
    }
    if(!v.throttleKeyHeld()) {
        /* #400 F3's yield rule: while a throttle key is down the player owns the
           lever, and the law takes it back the tick the key is up. */
        v.Command(ShipCmd(ThrottleSet, (float)(c.burn ? c.throttle : 0.0)), true);
    }
    return aimed;
}

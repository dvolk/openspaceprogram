/* Ascent guidance: fly a ship from a body's surface to a circular orbit. The
   bottom of this header lists what the law does NOT do yet.

   The law is split in two on purpose:
     AscentLaw  -- PURE: state + capability in, aim + throttle out. No Vehicle,
                   Frame or renderer, so a test can feed it a synthetic
                   trajectory without a hull or a world.
     flyAscent  -- the driver (guidance.cpp): the frame dance, feeding AscentLaw
                   and sending the result through Vehicle::Command (#424).

   Everything the law computes is in the body's NON-ROTATING frame: in a
   rotating surface frame GetVel() is ground-relative velocity, which on a ship
   crawling off a pad points nowhere near its orbit's prograde. The driver
   converts once per tick and back; the law never sees a frame.
*/
#ifndef GUIDANCE_H
#define GUIDANCE_H

#include <cassert>
#include <cmath>     // std::isfinite, on the air facts the ctor guards
#include <glm/glm.hpp>
#include "orbit.h"

/* What the mission wants. Altitudes are metres ABOVE SEA LEVEL (the body's
   datum) -- what periapsisAsl()/apoapsisAsl() return and a player reads off the
   navball -- not radii (#404). peri_asl is the FLOOR, apo_asl the CEILING
   (peri <= apo, asserted in the ctor): the climb stops at apo and the node burn
   when peri is caught; a swapped pair has no stopping point. */
struct AscentTarget {
    double apo_asl = 100e3;
    double peri_asl = 100e3;
    double inc_rad = -1.0;   // <0: keep whatever the launch geometry gives us.
                             // A sentinel, not a range: an inclination is 0..180,
                             // so a caller that parses a field must ask whether a
                             // value was GIVEN, not test the number for < 0.
};

/* The fields a player types into the Guidance window, held apart from the law
   they arm (#612). These outlive a mission -- the loop is read the readout,
   tweak a field, re-fly -- while an AscentLaw is thrown away and rebuilt from
   them, phase machine and all. */
struct AscentAsk {
    double peri_asl = 100e3;
    double apo_asl = 100e3;
    /* Whether a plane was ASKED is its own flag, not a magic number: an
       inclination is 0..180 deg, so no value is free to mean "none" -- reading
       a negative field as the law's sentinel made a due-equator ask unsayable
       (#610 review). Off: fly the plane this pad already gives us. */
    bool ask_inc = false;
    double inc_deg = 0.0;

    /* "Did the player touch these fields at all?" is then one comparison: the save
       writes the ask only when it differs from the default (#612 stage 2), and a
       test can ask the same question without spelling four fields. */
    bool operator==(const AscentAsk &) const = default;

    AscentTarget target() const {
        AscentTarget t;
        t.peri_asl = peri_asl;
        t.apo_asl = apo_asl;
        t.inc_rad = ask_inc ? glm::radians(inc_deg) : -1.0;   // the law's "not asked"
        return t;
    }
};

/* The air a mission starts inside, measured ONCE from the hull it is armed on
   and held by the law for the whole flight (#961). Both numbers count UP from
   the launch point (#962): air above THIS hull, not the body's whole column --
   a hull starting inside its own sky gets only what is left above it.
   Arm-time, not per-tick: they describe the LAUNCH, so they live here and not
   in GuidanceState. A flight crossing an SOI keeps the launch body's air while
   mu/sea_r follow the new parent -- the v1 assumption: the schedule was sized
   for the pad it started at. */
struct AirFacts {
    double overhead = 0.0;   // [m] of air above the launch point, up to the air top
    double column = 0.0;     // [kg/m^2] of THAT air: the weight that can push back
};

/* The arithmetic half, standalone so a test can weigh a deck without a hull, a
   body or a frame. `pressure_at_launch` is the profile's own [Pa] at
   `launch_alt_asl` (negative = under the datum; the profile is flat below it,
   #245); dividing by datum_g is the hydrostatic reading dragAtm() weighs air
   with (#697), so the law cannot size its turn from a different figure than
   bills the flight. Guards fail CLOSED on !(x > 0.0): NaN answers "no air"
   (src/angmath.h). */
inline AirFacts airOverhead(double air_top_asl, double launch_alt_asl,
                            double pressure_at_launch, double datum_g) {
    AirFacts a;
    if(!(air_top_asl > 0.0) || !(datum_g > 0.0)) { return a; }
    const double alt = launch_alt_asl > 0.0 ? launch_alt_asl : 0.0;
    if(air_top_asl <= alt) { return a; }   // born at or above the sky: nothing overhead
    a.overhead = air_top_asl - alt;
    a.column = pressure_at_launch > 0.0 ? pressure_at_launch / datum_g : 0.0;
    return a;
}

enum class AscentPhase {
    Pad,      // still on the ground (or just cleared it): vertical
    Ascent,   // burning, commanding a path angle, until Ap reaches the ask
    Coast,    // Ap made: falling toward the node with the engine off
    Circ,     // the circularisation burn, centred on the node
    Done,     // periapsis at or above the ask: the orbit is the deliverable
    Failed    // gave up; why() says how
};

/* A snapshot of what the ship knows about itself, all in the non-rotating frame of
   the body it is launching from. Everything here MOVES; the sky it launches into is
   arm-time furniture and lives in AscentLaw as AirFacts (#961). */
struct GuidanceState {
    glm::dvec3 pos = glm::dvec3(0.0);   // m from the body centre
    glm::dvec3 vel = glm::dvec3(0.0);   // m/s, ORBITAL (conic) velocity
    double mu = 0.0;                    // m^3/s^2
    double sea_r = 0.0;                 // the body's sea-level radius, m
    glm::dvec3 spin_axis = glm::dvec3(0.0);  // unit pole (Frame::spinAxisRelTo). A
                                        // body that does not still spin has a pole
                                        // all the same, and it is what "east" and
                                        // the asked inclination are measured from.
    double accel_max = 0.0;             // availableAccel(), m/s^2 at full throttle
    bool has_propellant = true;         // THIS stage can actually burn: the driver
                                        // MUST fill it from Vehicle::canBurn() (#607)
                                        // -- availableAccel() never reads the tanks,
                                        // so on its own it reads healthy at zero fuel.
    /* The staging plan, as two facts the hull owns and the law only reads (#928):
       stages_left is presses still reachable; stage_due is Vehicle::stageIsDue(),
       the VAB's own question on live tanks. The law gets no fuel groups or part
       lists -- hull structure answers once, staging.cpp draws the same answer. */
    int stages_left = 0;
    bool stage_due = false;
    bool grounded = false;
    bool railed = false;                // Bullet is not stepping this hull
};

struct AscentCommand {
    glm::dvec3 aim = glm::dvec3(0.0);   // unit, same frame as GuidanceState.
                                        // Zero = "no direction to point at": an
                                        // answer, not a failure, and it cancels
                                        // the aim only -- never the throttle.
    double throttle = 0.0;              // 0..1 of rated thrust, from the speed ceiling
    bool burn = false;                  // hold the engine lit this tick? The
                                        // driver MUST honour this one: the lever
                                        // latches, so a stale one burns alone.
    bool want_stage = false;            // REQUEST to press the stage key THIS tick
                                        // (#928): a press restructures the vehicle
                                        // list, not one hull's state, so it goes
                                        // through Game::stageVehicle and the caller
                                        // acts. One ask per value of
                                        // GuidanceState::stages_left.
};

/* Which way the caller said no to a press the law asked for (#941), or None until
   it has. The names are the two Game::StageOutcome values that are refusals;
   guidance.cpp stays free of Game, so the caller maps one onto the other. */
enum class PressRefusal { None, Crew, Root };

class AscentLaw {
public:
    /* The ask, and the air the hull starts in -- neither optional (#961): a law
       built without the sky silently flies the airless schedule. airAboveHull()
       reads the air off a hull at arm time; no air to speak of says AirFacts{}. */
    AscentLaw(const AscentTarget &t, const AirFacts &air) : target(t), air_(air) {
        /* Swapped apsides: the climb ends at once and the node burn has no
           periapsis to catch, so the law coasts for ever. The Guidance window
           refuses the pair at the field; this is the contract for every other
           caller. */
        assert(t.peri_asl <= t.apo_asl);
        /* 0 means no air overhead; negative or NaN is not a thing. NaN matters
           because min/max SWALLOW it: a NaN column would buy the FULL Kerbin
           bend (#960 review; checked at arm time, the number cannot move after). */
        assert(std::isfinite(air_.overhead) && air_.overhead >= 0.0);
        assert(std::isfinite(air_.column) && air_.column >= 0.0);
    }

    /* One call per logic tick. The law takes no dt: nothing it computes scales
       with the tick length (the node-burn lead is sized from the burn's own
       length, not the clock). What DOES depend on the tick rate is the trajectory
       integrated between calls -- the mid-profile is an unguided gravity turn;
       widening shape_band is #611's question, pinned by tests/test_guidance.cpp. */
    AscentCommand step(const GuidanceState &s);

    /* The caller's answer to a press the law asked for (#941): without it the
       once-per-value latch made a refusal permanent.
         Crew -- fixable mid-flight (EVA the kerbal): latch released, re-ask
                 throttled to one line a second until fixed, then it gets its stage.
         Root -- not fixable mid-flight (root is decided in the VAB): remembered
                 for the verdict, never re-asked.
       NothingSeparated is NOT a refusal: it steps stages_left, the ordinary
       feedback. A stage that runs dry while a press is unanswered still ends the
       mission -- a law that waits on a player flies unscoreable missions. */
    void pressRefused(PressRefusal kind);

    AscentPhase phase() const { return phase_; }
    bool active() const { return phase_ != AscentPhase::Done && phase_ != AscentPhase::Failed; }
    const char *phaseName() const;
    const char *why() const { return why_; }
    /* The air this mission starts inside (#961): printing from the law means the
       readout and the schedule cannot quote different skies. */
    AirFacts airFacts() const { return air_; }
    OrbitElements elements() const { return last_el_; }   // the tick's conic
    /* Is elements() this tick's conic? step() bails before solving one when the
       hull is railed or the body has no mu, and last_el_ would otherwise be a
       default-constructed conic that a log would print as real numbers. */
    bool conicOk() const { return conic_ok_; }
    glm::dvec3 launchHeading() const { return launch_h_; }  // the heading the turn follows
    double node_r() const { return circ_node_r_; }        // the node the Circ burn was sized against
    double pitch_deg() const { return pitch_; }           // the pitch schedule, degrees

private:
    AscentTarget target;
    /* Air overhead, settled at arm time (#961): nothing in the flight changes it,
       so step() never re-reads it. */
    AirFacts air_;
    AscentPhase phase_ = AscentPhase::Pad;
    OrbitElements last_el_ = {};
    bool conic_ok_ = false;
    glm::dvec3 launch_h_ = glm::dvec3(0.0);  // the horizontal the turn aims along
    double circ_node_r_ = -1.0;
    double pitch_ = 90.0;
    const char *why_ = "";
    /* Highest altitude the pitch schedule has seen (m above the datum), -1 until
       the first aim tick: pathAngle() schedules over CLIMB, and reading this
       ratchet instead of the live altitude stops a hull that loses height from
       being told to point higher than it did at the pad (#930, #982). */
    double apex_alt_ = -1.0;
    /* Altitude the pitch schedule measures its turn FROM (m above the datum),
       written once with apex_alt_ on the schedule's first tick -- its -1 is a
       marker, never a tested sentinel, so a first tick below the datum cannot
       re-arm it (#982 review). pathAngle()'s denominator is CLIMB SINCE THE
       LAUNCH: a mission born high would otherwise start inside its own turn and
       be told to fly nearly flat (#979). A hull not on the ground at that tick
       came from the surface, so its zero is the datum (#982). */
    double launch_alt_ = -1.0;

    /* The stages_left value this law last asked a press at (#928), -1 until it
       asks. One ask per value is the retry policy for everything the caller does
       NOT report; refusals answer back through pressRefused() (#941). */
    int stage_asked_at_ = -1;

    /* Logic ticks to wait before the next ask is allowed after a reported refusal
       (#941). A tick count, not a clock: step() deliberately takes no dt. */
    int stage_retry_in_ = 0;

    /* Last refusal reported (#941), so the dry verdict can say why the stack is
       still in one piece. Cleared when stages_left moves: a press has happened by
       then and an old refusal is no longer the reason. */
    PressRefusal press_refused_ = PressRefusal::None;
    int last_stages_seen_ = -1;

    /* The horizontal launch direction that puts the conic at the asked
       inclination, worked out once from the pad's own geometry: sin(az) =
       cos(i)/cos(lat), the textbook relation, derived here from the two
       in-plane basis vectors rather than from a latitude we do not have. */
    void setLaunchHeading(const GuidanceState &s);
};

/* The driver: one call per logic tick, AFTER the key input (the law sees this
   tick's throttle keys) and BEFORE the physics substeps (commands are armed for
   them). Commands go through Vehicle::Command only:
     Sas/SlewFree  -- a LATCH and Command's Sas case TOGGLES: send only while
                      not already latched, and release it on the first tick the
                      law decides not to fly -- else the ship steers on after
                      the law is gone, and a latched slew keeps it off rails.
     Aim           -- a per-tick SETPOINT: restate it every tick.
     Thrust        -- arms THIS tick only (tick.cpp clears it); only when burning.
     ThrottleSet   -- the LEVER, which latches: the driver zeroes it on coast
                      ticks, else a stale full lever burns through its coast.
   All throttle writes are skipped while the player holds a throttle key (#400).
   Staging is the one ask that is NOT a Command (#928): a press restructures the
   world, so the caller acts on *want_stage BEFORE the substeps.
   One law per hull, one hull per law: a second mission fights the first for the
   aim and lever channels (the Guidance window refuses a second Go, #612). Keep
   calling this on the hull the law was armed on -- Game::ascent_ship is the gate.
   Returns false when there was no aim to send. A zero aim cancels the aim ONLY:
   the throttle write still goes out, because the lever latches. */
class Vehicle;
/* Read the air above THIS hull once, at the moment a mission is armed (#961/#962).
   Asks the body the same questions the aero pass does (physical(), dragAtm()'s
   profile at the hull, airGravity()) so the schedule cannot be sized from a
   different air than the one that bills the flight. AirFacts{} for no body, no
   air, or no air left above it. */
AirFacts airAboveHull(const Vehicle &v);
/* want_stage is NOT optional: the law spends its once-per-stage press latch the
   tick it asks (#928), so a caller that cannot act on the ask strands that stage
   for the rest of the mission and never hears about it. */
bool flyAscent(Vehicle &v, AscentLaw &law, double dt, bool *want_stage);

/* Let go of a hull, once: releases the SlewFree latch and closes the throttle
   lever (a throttle key wins -- #400 F3). A Cancel can land mid-burn, where no
   verdict tick writes the lever back; flyAscent's going-away pass releases the
   latch only. */
void releaseAscent(Vehicle &v);

/* What v1 does NOT do: no drag (the air reaches the law only as AirFacts -- no q,
   no flight-path closure, no throttle response to it), no descent or landing (a
   hull back at the ground FAILS with that reason, #931), no transfers, no plane
   change after launch (inclination comes from the launch heading, not steered),
   no mid-course re-burn (a missed circularisation cutoff reports Done/Failed,
   not retried).
   Staging is an ASK only (#928): the law presses when the stage is due or run
   dry with presses left; it does not resequence the plan, choose drops for
   performance, or know what the press did. */
#endif

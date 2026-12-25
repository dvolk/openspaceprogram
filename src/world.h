// world.h -- the world the sim kernel steps (#1685 P1). Pure ownership: no
// SDL, no Bullet, no GL -- a headless caller can hold one.
#pragma once

#include <array>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "guidance.h"   // AscentLaw (Band 3a ascent carry; light: orbit.h + glm, no SDL)
#include "flightlog.h"  // FlightSummary + EndingTally (B2 pending-ending carrier; light: science.h, no SDL)

class PhysicsEngine;
class Vehicle;    // vehicle.h -- the list + ship pointers below are non-owning
struct Frame;     // frame.h   -- the static-content frame
struct Kerbal;    // eva.h     -- struct Kerbal : Vehicle
struct System;    // system.h  -- borrowed star system; main owns the one instance
/* Band 3b: the borrowed adapter state below + the adapter-pair params are defined in
   other headers; reference-only here so world.h stays SDL/Bullet/GL-free. */
struct CrewRoster;
struct PartSel;
struct Inputs;
class Sink;
struct View;

/* Log gates: each throttled log needs its own "last fired" stamp or only the
   first fires; --sim-steps swaps in the tick clock, so a SIM gate is silent
   paused and floods at warp (#472). */
enum LogGate { kGateOrbit, kGateDbg, kGateInfo, kGateAtt, kGateShake,
               kGateCam, kGateEva, kGateDrag, kGateTerrain, kGatePlane,
               kGateSkyDim, kGateXfer, kGateDv, kGateCompound, kGateProxSnap,
               kGateSpin, kGateMass, kGateFuel, kGateDrain, kGatePower,
               kGateSteer, kGateSlew, kGateAscent, kGateRec, kGateSolar,
               kGateBldg, kGateRelVel, kGateSurfMark, kGateTgtMark, kGateLeg,
               kGateDockHud, kGateGateHud, kGateFleet, kGateForce, kGateMap,
               kGatePadShadow, kGateProp, kGateWater,
               kGateCount };

// Above this accel every ship coasts on rails and the Bullet world is not stepped.
// 11 == first accel above 10.
static constexpr int kRailsWarp = 11;

/* What one tick knows about each proximity neighbour (#943): built by updateProximity,
   read by its snapshot + cullFarDebris on the same tick. */
struct ProxNeighbour {
    Vehicle *v;
    double dist;       // m, hull-to-hull gap (Vehicle::gapTo)
    double rate;       // m/s, > 0 = pulling away
    bool onRails;      // as this pass left it
};

/* What a stage press did (#928, #545): stageVehicle answers with this; the autopilot
   needs the ANSWER, not the player key's prints and toasts. */
enum class StageOutcome {
    Staged,            // at least one subtree came off as its own ship
    NothingSeparated,  // the counter stepped; no decoupler had a side to give
    RootRefused,       // a decoupler's side is the whole ship (the root seam)
    CrewRefused,       // a crewed capsule rides the stage (EVA them first)
    NoHull,            // no ship, or an EVA kerbal: nothing to press
};
const char *stageOutcomeName(StageOutcome o);   // the outcome in words, for the log line
// Re-run SoI detection at an ending (recover's grounded-at-home test, the loss's
// journal row): switchFrames/railsTick before the physics substeps. Kernel-side.
void reobserveEndOfFlight(Vehicle *v, double time);

/* The flight recorder's FILE channel (#662, S4.8): moved off Game so the step
   writes the trace without a Game. The ring + transport stay Game-side (View
   binds them). DEFAULTS ARE LAW: f=null (not recording), failed=false, rows=0. */
struct RecorderFile {
    std::FILE *f = nullptr;
    bool failed = false;       // the open failed: say it once, then stay quiet
    std::string path;
    uint32_t started_ms = 0;   // the log clock when the trace opened
    long rows = 0;
};

/* One hull's death (#1685 Band 3c): World::retire pushes it, Game::drainDied
   (in sweepRetired) runs the adapter half + frees v. Transient carrier, not world
   state (P2 skips). The endFlight tail is NOT here -- see loseVehicleToImpact. */
struct DiedEntry {
    Vehicle *v = nullptr;        // the hull; VALID until the sweep drains it
};

/* The sim's world, owned. UI/scene fields are deliberately NOT at home:
   tick() reads those today (architecture.md P1), and World is where they
   stop. */
struct World {
    std::unique_ptr<PhysicsEngine> physics;

    // --- the sim clock scalars (#1685 P1 S4.5), moved off Game --------------
    /* DEFAULTS ARE LAW: a bare declaration zero-initializes and the game boots
       PAUSED (time_accel 0). Carry each value verbatim from Game. */
    int time_accel = 1;
    double time = 0;              // the analytic sim clock (s), advanced by the tick
    double accumulator = 0.0;     // fixed-step debt
    long long logic_ticks = 0;    // counts TICKS, not Bullet substeps
    double sim_seconds_ran = 0.0;     // sum of tickSim(): what the run simulated
    /* #402: the sim time the 10-frame catch-up cap threw away. Non-zero means
       this run is shorter than --timeout x --time-accel asks for. */
    double sim_seconds_dropped = 0.0;

    /* DEFAULTS ARE LAW: a bare `double dt;` zero-inits and the sim STALLS
       silently (the accumulator never reaches it). Boot assigns
       1.0/args.physics_hz (main.cpp, after create_physics). */
    double dt = 1.0 / 60.0;             // cli.h physics_hz=60 default
    /* How far one logic tick advances at the current rung: dt off-rails (#1269),
       the dt*time_accel hop on rails, 0 paused. A function, not a field -- the
       tick loop changes time_accel mid-tick. */
    double tickSim() const {
        const int ta = time_accel;
        return (ta > 0 && ta < kRailsWarp) ? dt : dt * (double)ta;
    }

    /* The fleet (#1685 P1 S4.6 Band 1). DEFAULTS ARE LAW (S4.5): carry verbatim.
       vehicles is in spawn order -- hulls die BEFORE their bodies (resetWorld)
       or the tick follows freed memory. World owns the list; Game owns hulls. */
    std::vector<Vehicle *> vehicles;

    // The player-controlled ship (every vessel is in vehicles above).
    Vehicle *ship = nullptr;
    // `kerbal` is the one most recently EVA'd (the V toggle-back); `lastShip`
    // the ship they came from.
    Kerbal *kerbal = nullptr;
    Vehicle *lastShip = nullptr;

    /* The frame the ONE Bullet world's static content (terrain leaves, building
       colliders) lives in: the active ship's frame, synced by syncWorldFrame()
       (#850). nullptr = no active ship yet. */
    Frame *worldFrame = nullptr;

    /* Band 3a carries (#1685 P1), off Game so the step reads no Game; DEFAULTS ARE LAW
       (ascent empty, ascent_ship null, dock_go_at -1). ascent is mixed-writer like
       time_accel: Game arms/cancels/clears it, tick mutates it (flyAscent/press). */
    std::optional<AscentLaw> ascent;
    Vehicle *ascent_ship = nullptr;
    /* #1039: the last mate by NAME. updateDocking writes it as the hulls join (panel draws
       after the gate, #1040); dockedJustNow reads it. Names not pointers: b is retired. */
    std::string dock_go_a, dock_go_b;
    double dock_go_at = -1.0;   // log clock (0.001*logClockMs), -1 = never

    /* The borrowed star system (main.cpp owns the one instance; the Game ctor
       wires &sys). The three building methods below walk sys->bodies; never
       null once wired. */
    System *sys = nullptr;

    /* Band 3b borrowed adapter state (#1685 P1): stageVehicle needs the crew pool (name
       dedup) + the part-window list (drop) mid-tick, and the step signature reaches them
       nowhere else -- World borrows them, ctor-wired + asserted like sys. */
    CrewRoster *roster = nullptr;
    std::vector<PartSel> *partSels = nullptr;

    /* Proximity state (#943): rebuilt each tick by updateProximity, read by its snapshot
       + cullFarDebris on the same tick. prox_stamp_ is the tick it was built on. */
    std::vector<ProxNeighbour> prox_;
    double prox_stamp_ = -1.0;

    /* S4.8: the flight recorder's FILE channel (#662). openRecorder composes the
       path from the borrowed identity (gameId/gameName, ctor-wired like sys); the
       ring + transport stay Game-side (View binds them). */
    RecorderFile rec;
    const std::string *gameId = nullptr;
    const std::string *gameName = nullptr;

    /* Band 3c: the died queue. World::retire pushes a DiedEntry per death; Game::
       drainDied (in sweepRetired) drains it. DEFAULTS ARE LAW: empty. Transient
       carrier, not world state (P2 skips it). CONTRACT: a headless step caller
       has no Game to drain -- drain died yourself each step or the tripwire in
       World::retire fires (4096). */
    std::vector<DiedEntry> died;

    /* B2: the pending-ending carrier. loseVehicleToImpact sets it when the ACTIVE ship
       dies; runPendingEnding runs the tail the SAME frame (the scene switch cannot lag).
       DEFAULTS ARE LAW: empty. Engagement IS the flag; transient, not world state. */
    std::optional<FlightSummary> pendingEnding;

    /* Wall-clock log gates (--orbit-interval). DEFAULTS ARE LAW: boot assigns
       both from args (main.cpp, after create_physics); the defaults are the CLI
       defaults, so an unassigned read is correct. */
    uint32_t orbit_log_interval_ms = 1000;
    uint32_t record_interval_ms = 250;
    std::array<uint32_t, kGateCount> log_last_ms = {};

    // True once per interval_ms, stamping the gate as it fires.
    bool logDue(LogGate gate, uint32_t now_ms, uint32_t interval_ms) {
        assert(gate >= 0 && gate < kGateCount);
        uint32_t &last = log_last_ms[(size_t)gate];
        if(now_ms - last < interval_ms) { return false; }
        last = now_ms;
        return true;
    }

    /* Re-express the Bullet world's static content when the active ship's frame
       changes (see worldFrame). Cheap no-op otherwise. */
    void syncWorldFrame();
    /* Drive every driven building's collider pose to the current instant
       (pure f(time)); the tick calls it while paused / at rails warp, and boot
       + load-commit call it before the rails check so a parked ship finds its deck. */
    void driveBuildingPoses();
    /* The proximity gate: a driven building's collider is in the world only while
       a ship is near. Per tick, and once before the boot/commit rails check so
       isGrounded can see the deck. */
    void gateBuildingColliders(double prox_fly_on, double prox_fly_off);

    /* Band 3b adapter pair (#1685 P1), off Game so the step reads no Game. Explicit deps
       at the call site (the S4.2 idiom); the bodies live in game.cpp. */
    void updateProximity(const Inputs &in, Sink &sink, View &view);
    StageOutcome stageVehicle(Vehicle *a, const Inputs &in, Sink &sink, View &view);
    bool anySuitHangsOn(const Vehicle *v) const;
    const char *railRefusalReason(const Vehicle *v) const;
    void dropPartWindowsFor(Vehicle *ship);

    /* B2: the two clean mid-tick verbs (cull + dock), off Game so the step reads no
       Game -- neither loses the active ship, so neither needs a Game-state tail. */
    void cullFarDebris(const Inputs &in, Sink &sink, View &view);
    void updateDocking(const Inputs &in, Sink &sink, View &view);

    /* B2: the impact ending. loseVehicleToImpact retires + sets pendingEnding (the tail
       runs in Game::runPendingEnding); endFlight ends a flight, banking science only when
       bankScience -- the wreck path passes science=nullptr. */
    void loseVehicleToImpact(Vehicle *v, double speed, const Inputs &in, Sink &sink, View &view);
    EndingTally endFlight(Vehicle *v, FlightSummary &fs, bool bankScience, Career *science);

    /* Band 3c: the one door a live hull dies by (#297). The SIM half runs now --
       out of the fleet, out of the focus pointers, out of the Bullet world -- and
       pushes a DiedEntry; Game::drainDied runs the adapter half + frees. */
    void retire(Vehicle *v);

    /* S4.8: open the trace file at the first due sample (#662). The path is composed
       from the borrowed gameId/gameName + the ship's display name; now_ms is the
       tick's log-clock reading. False = could not open, printed once then left. */
    bool openRecorder(uint32_t now_ms);
};

/* The one world: a TU-local static in physics.cpp; this is the reach point for
   every other TU. The struct exists from static-init; create_physics() builds
   the engine (world.physics is null until then). */
World &simWorld();

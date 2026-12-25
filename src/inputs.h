// inputs.h -- the per-frame input product the sim kernel is handed (#1685 P1,
// step 4). S4.1 lands ClockSource; S4.4 lands the input product (PadState /
// SimTuning / LogFlags / Inputs: held probe, pad snapshot, latch, flips, SAS
// policy, tuning, log gates). SlotProbe pulls keys.h -- SDL header typedefs/
// enums only, no SDL runtime, so a headless harness still constructs Inputs
// without SDL_Init. Clock methods stay DECLARED here, DEFINED out-of-line in
// clock.cpp (the SDL side).
#pragma once

#include <cstdint>

#include "keys.h"          // SlotProbe (the held-control probe)
#include "sas_policy.h"    // SasPolicy (pilot vs. law)

struct ClockSource {
    bool scripted = false;      // --sim-steps budget active. == (sim_steps_left >= 0):
                                //   the loop-top fill mirrors it, the tick tail re-stamps
                                //   it when it spends the budget, tick asserts the two agree.
    uint32_t frame_now_ms = 0;  // wall ms at frame start, loop-supplied every iteration
    uint32_t loop_start_ms = 0; // run-relative base for the schedule clock (main.cpp)
    long long frames_run = 0;   // scripted clock base: FRAMES, one per tick() call. Not a
                                //   tick count -- off rails a frame runs --time-accel ticks
                                //   (#1269), so counting ticks would shorten every warped
                                //   case's press schedule by its warp.
    double dt = 1.0 / 60.0;     // the fill MUST set 1.0/args.physics_hz (game.h); the 60.0
                                //   default is the frame_now_ms=0 silent-stall trap class
    double currentTime = 0;     // live-branch wall debt, seeded at construction (Game ctor)
                                //   as 0.001*SDL_GetTicks(). NOT left default-0: the first
                                //   live frame would owe the whole wall epoch -> catch-up cap.

    uint32_t nowMs() const;     // schedClockMs: scripted ? scriptedClockMs : SDL - loop_start
    uint32_t logNowMs() const;  // logClockMs:   scripted ? scriptedClockMs : SDL
    double smoothingDt(uint32_t &last_ms) const;  // scripted ? dt : SDL delta (#475)
};

// One gamepad poll per frame (main.cpp), snapshotted at the fill: the tick reads
// the frozen state, never the live pad (the sticks are set only by poll()).
struct PadState {
    bool connected = false, any_active = false;
    float pitch = 0, yaw = 0, roll = 0;
    bool throttle_up = false, throttle_down = false;
};

// The args subset the sim reads per tick (cli.h). drag_cd is DOUBLE, not float:
// 1.2 is not binary-exact, and a float copy shifts every drag/aero number and
// the beds that parse [drag] rows.
struct SimTuning {
    float exhaust_scale = 1.0f;   // difficulty: scales ve (cli.h:117)
    double drag_cd = 1.2;         // drag BILL multiplier (cli.h:129)
    float hull_lift_scale = 1.0f; // hull-family lift (cli.h:122)
    bool dv_log_enabled = false;  // the ship's delta-v budget row (cli.h:255)
    // Proximity + cull knobs (cli.h:263-276); DEFAULTS ARE LAW = the CLI defaults.
    // All double -- no narrowing (the drag_cd lesson). Band 3b repoints
    // updateProximity / cullFarDebris off args onto these.
    double prox_fly_on = 2000.0;     // engage radius while flying (m)
    double prox_fly_off = 10000.0;   // release radius while flying (m)
    double prox_ground_on = 10.0;    // engage radius while grounded (m; 0 = never auto-wake)
    double prox_ground_off = 20.0;   // release radius while grounded (m)
    double prox_warp = 1.0;          // max time accel while engaged
    double prox_close_v = 50.0;      // closing-speed floor for bearing_down (#937)
    double cull_radius = 25000.0;    // debris cull radius (m; 0 = off) (#939)
};

// The ~30 log/behavior gates tick reads (cli.h): snapshotted once at fill so the
// tick reads no live GameArgs. radial_test_active is !args.radial_test.empty()
// (a string never enters Inputs); max_sub_step is the substep cap (cli.h:328).
struct LogFlags {
    bool mass_log = false, fleet_log = false, fuel_log = false, drain_log = false,
         power_log = false, prop_log = false, steer_log = false, slew_log_enabled = false,
         ascent_log = false, orbit_log = false, dv_log = false, dbg_log = false,
         drag_log = false, solar_log = false, spin_log_enabled = false, att_log = false,
         tq_log = false, compound_check = false, leg_log = false, eva_log = false,
         water_log = false, force_log = false, record = false, debug_accel = false,
         ground_log = false, no_ground_hold = false, terrain_log = false,
         impact_damage = false, impact_destroy = false;
    bool prox_log = false;       // proximity engage/release + distances (cli.h:260)
    bool radial_test_active = false;   // !args.radial_test.empty(), computed once
    double max_sub_step = 0.0;         // substep cap (cli.h:328)
};

// The per-frame input product: fillInputs snapshots it once at the fill site; the
// tick reads CONTROL and LOG gates from here, never the live SDL key array. The
// exit report's sim_steps reads and clock/ctl flags leave in S4.7.
struct Inputs {
    SlotProbe held{};             // M2a's one-per-frame read (keys.h; binds + presses ptrs)
    PadState pad;
    ClockSource clock;            // the per-frame clock product, copied at fill (Band 3b's
                                  // in.clock.logNowMs(); S4.7's path pulled forward -- the
                                  // loop fills game.clock before fillInputs, tick tail after)
    bool thrust_latched = false;  // the events.cpp latch
    bool flip_pitch = false, flip_yaw = false, flip_roll = false;
    // Control routing (#1685 P1): syncObservation derives these once per frame,
    // fill snaps them; the kernel branches on them, reading no scene/camera state.
    bool ctl_pilot = false, ctl_free_cam = false;
    SasPolicy sas_policy = SasStickOwnsAxis;
    SimTuning tuning;
    LogFlags log;
};

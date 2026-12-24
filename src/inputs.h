// inputs.h -- the per-frame input product the sim kernel is handed (#1685 P1,
// step 4). S4.1 lands ClockSource only; SlotProbe / PadState / SimTuning /
// LogFlags and the full Inputs struct land in S4.4. Deliberately SDL-free: the
// clock methods are DECLARED here and DEFINED out-of-line in clock.cpp (the
// adapter TU that owns the SDL reads), so the kernel's parameter surface never
// pulls SDL in -- a headless harness adopts the scripted path without it.
#pragma once

#include <cstdint>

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

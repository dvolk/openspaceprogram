#pragma once

#include <cmath>
#include <cstdint>

/* How the tick loop (src/tick.cpp) splits one tick of `step` simulated seconds
   into Bullet substeps: each <= kMaxSubStep (or --max-sub-step, below), never
   fewer than 3 (the low-accel baseline), never more than kMaxSubSteps (a hitch
   must not stall the frame). The only definition -- unit tests mirror the tick
   loop through it; this header must stay free of other declarations so the
   standalone math tests can include it. */
constexpr double kMaxSubStep = 0.1;
constexpr int kMaxSubSteps = 2000;

/* How many FRAMES one frame may catch up (tick.cpp's spiral-of-death cap):
   kMaxCatchUpFrames / physics_hz of hitch tolerance before the leftover wall
   time is discarded rather than simulated. Counted in frames rather than
   ticks because a frame's debt scales with --time-accel off rails, while the
   tolerance a player wants does not. A --timeout-driven run must know what it
   cost (Game::sim_seconds_dropped, #402; main.cpp reports it). */
constexpr int kMaxCatchUpFrames = 10;

inline int substepCount(double step, double maxSubStep = kMaxSubStep) {
    /* --max-sub-step (#1266): 0 = the shipped cap. It can only make h FINER:
       the floor of 3 still pins h >= step/3, and every kMaxSubStep citation
       elsewhere is a coarsest-h bound, so none of them moves. cli.cpp refuses
       0 < cap < 1e-3, so the cast below cannot overflow. */
    if(maxSubStep == 0.0) { maxSubStep = kMaxSubStep; }
    const double want = step / maxSubStep + 0.5;
    // Clamp before casting: step/maxSubStep is unbounded in double range, and a
    // double->int cast outside int range is UB (it lands on INT_MIN on x86, which
    // the floor below would turn into the COARSEST substep the caller refused).
    int n = (want >= (double)kMaxSubSteps) ? kMaxSubSteps : (int)want;
    if (n < 3) { n = 3; }
    return n;
}

/* --sim-steps (cli.cpp) keys a scripted run's input schedules and log gates to FRAMES RUN,
   not simWorld().time and not the tick count: a mid-run load or New Game rewrites simWorld().time, and off
   rails a frame runs --time-accel ticks (#1269). Frames run is monotone by construction and
   tracks RUN time, which is what the option promises. */
inline uint32_t scriptedClockMs(long long framesRun, double dt) {
    if(framesRun < 0) { framesRun = 0; }
    const double ms = (double)framesRun * dt * 1000.0;
    // Round rather than truncate: N steps at 60 Hz must land exactly on the log
    // interval, or the run's last row falls off the end.
    double whole = std::llround(ms);
    if(whole > 4294967295.0) { whole = 4294967295.0; }   // ~49.7 days of run
    return (uint32_t)whole;
}

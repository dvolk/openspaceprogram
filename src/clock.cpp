// clock.cpp -- the SDL side of ClockSource (#1685 P1, step 4). inputs.h declares
// the clock methods SDL-free; the live branches read SDL here, out of line, so
// the kernel's parameter surface and a headless harness never pull SDL in. The
// scripted branch is pure arithmetic (scriptedClockMs) and never reaches here.
#include "inputs.h"
#include "timestep.h"   // scriptedClockMs

#include <SDL3/SDL.h>

uint32_t ClockSource::nowMs() const {
    return scripted ? scriptedClockMs(frames_run, dt)
                    : (uint32_t)(SDL_GetTicks() - loop_start_ms);
}

uint32_t ClockSource::logNowMs() const {
    return scripted ? scriptedClockMs(frames_run, dt)
                    : (uint32_t)SDL_GetTicks();
}

double ClockSource::smoothingDt(uint32_t &last_ms) const {
    if(scripted) { return dt; }
    const uint32_t now_ms = SDL_GetTicks();
    const double d = (now_ms - last_ms) * 0.001;
    last_ms = now_ms;
    return d;
}

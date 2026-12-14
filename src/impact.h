// impact.h -- the floors that decide what a hard contact costs (#1553).
// tick.cpp applies them; --help and the New Game sheet quote them, so a threshold change
// cannot leave the copy behind. Tuning history: docs/parts.md.
#pragma once

#include <cstdio>   // snprintf
#include <string>

/* The impact seam's report floor: NORMAL closing speed, not ground speed. Both report walks
   skip anything under it, so every cost threshold has to sit at or above it. */
inline constexpr double kHardImpactSpeed = 10.0;

/* --impact-destroy ends a mission past this. */
inline constexpr double kDestroyImpactSpeed = 30.0;

static_assert(kDestroyImpactSpeed >= kHardImpactSpeed,
              "a destroy threshold under the report floor is dead code");

/* One threshold as player-facing copy, for the places that build a std::string rather than
   printf into a buffer (CLI11's help text). */
inline std::string impactSpeedCell(double s) {
    char buf[24];
    snprintf(buf, sizeof buf, "%.0f", s);
    return buf;
}

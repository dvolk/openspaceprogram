// stagestate.h -- the ship's persisted staging bookkeeping (#1685 P2, the fourth
// slice after fuel, pose and orders): which stage is about to fire and how many
// stages the ladder carries, plus the marker both stage readers share. The slice
// owns its data, its verdict and its canonical hash; save.h keeps the JSON
// writing and save.cpp the Vehicle-coupled capture/restore. Pure over SavedStages
// -- no Game, no Bullet -- so tests/test_stagestatehash.cpp pins it alone, the
// way consumables.h / pose.h / orders.h do.
#pragma once

#include <cstdint>
#include <limits>
#include <string>

#include "hash.h"   // fnv::start / mix

/* The marker for a saved "stage" figure that is not a count the game can hold;
   both stage readers write it. INT_MIN because stages run 1..kMaxStage, so even a
   hand-typed -2147483648 arrives as this marker rather than a lookalike value. */
inline constexpr int kStageOutOfRange = std::numeric_limits<int>::min();
static_assert(kStageOutOfRange < 1, "the stage marker must not be a legal stage");

/* The ship's staging counter: `active` is the stage about to fire, `total` the
   ladder's top. The counter starts at total and only steps down, so a live ship
   always holds 1 <= active <= total; outside that is hand-edited corruption. */
struct SavedStages {
    int active = 1;   // the stage about to fire (the monotonic counter)
    int total = 1;    // the ladder's top stage
};

/* The hash rule's version (docs/state-classification.md §3): bump it when the mix
   changes, so a rule change invalidates loudly instead of drifting. */
inline constexpr uint64_t kStagesEpoch = 1;

// Fixed order (active then total), each int mixed as a uint64_t bit pattern.
inline uint64_t stagesHash(const SavedStages &s) {
    uint64_t h = fnv::start();
    fnv::mix(h, kStagesEpoch);
    fnv::mix(h, (uint64_t)(int64_t)s.active);
    fnv::mix(h, (uint64_t)(int64_t)s.total);
    return h;
}

/* The staging verdict (#518): the ladder's top runs 1..maxStage and the counter
   runs 1..total, so a live ship cannot leave that window. The ceiling is a
   parameter because this header does not own it (shipdef.h's kMaxStage). */
inline std::string refuseSavedStages(const SavedStages &s, int maxStage) {
    if(s.active == kStageOutOfRange) {
        return "has an \"active_stage\" that is not a whole number it can store";
    }
    if(s.total == kStageOutOfRange) {
        return "has a \"total_stages\" that is not a whole number it can store";
    }
    if(s.total < 1 || s.total > maxStage) {
        return "has a \"total_stages\" " + std::to_string(s.total)
             + ", outside 1.." + std::to_string(maxStage);
    }
    if(s.active < 1 || s.active > s.total) {
        return "has an \"active_stage\" " + std::to_string(s.active)
             + ", outside 1.." + std::to_string(s.total);
    }
    return "";
}

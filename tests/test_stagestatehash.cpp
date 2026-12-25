// test_stagestatehash -- the staging-slice canonical hash (src/stagestate.h,
// #1685 P2, the fourth slice after fuel, pose and orders). Pure layer only: no
// Game, no Bullet (the test_save.cpp banner's rule -- a hash that needs the sim
// is not a unit). Pins, per docs/state-classification.md §3:
//   - sentinel round-trip: the counters survive a dump/parse of their flat JSON
//     keys with the hash unchanged -- the hash against the TEXT format.
//   - stability: the same stages hash identically twice (no pointer/order).
//   - sensitivity: perturbing either field moves the hash, and swapping the pair
//     moves it too, so a dropped, misordered or transposed field reddens here.
//   - validity: refuseSavedStages (#518) refuses the marker, a counter outside
//     1..total and a ladder above the ceiling, and accepts the live window.
// The epoch (kStagesEpoch) is by construction, not by test: one TU cannot span a
// rule version, so no check reddens if it goes. The hash rule itself is
// docs/state-classification.md §3; these checks guard it.
//
// Build & run (from repo root): make test_stagestatehash   (or: make test)

#include <cstdio>

#include <nlohmann/json.hpp>

#include "stagestate.h"
#include "tchecks.h"

int main() {
    // A sentinel pair: distinct values, so a dropped or misordered field loses
    // its sentinel and the two hashes disagree.
    SavedStages s;
    s.active = 2;
    s.total = 3;
    const uint64_t h1 = stagesHash(s);

    printf("== sentinel round-trip ==\n");
    // The save writes the counters as flat JSON keys (save.h); dump and parse
    // back and the hash must be unchanged -- the hash against the TEXT format.
    nlohmann::json j;
    j["active_stage"] = s.active;
    j["total_stages"] = s.total;
    const nlohmann::json back = nlohmann::json::parse(j.dump());
    SavedStages s2;
    s2.active = back["active_stage"].get<int>();
    s2.total = back["total_stages"].get<int>();
    CHECK(stagesHash(s2) == h1, "the sentinel hash survives the JSON round-trip");

    printf("== stability ==\n");
    CHECK(stagesHash(s) == h1, "the same stages hash identically twice");

    printf("== sensitivity: every field ==\n");
    // docs/state-classification.md §3 demands the hash depend on each field in
    // fixed order. Perturb any one and the hash must move.
    { SavedStages c = s; c.active = 4;   // past the sentinel's 2, total untouched
      CHECK(stagesHash(c) != h1, "active_stage moves the hash"); }
    { SavedStages c = s; c.total = 4;
      CHECK(stagesHash(c) != h1, "total_stages moves the hash"); }
    { SavedStages c; c.active = s.total; c.total = s.active;   // the pair transposed
      CHECK(stagesHash(c) != h1, "swapping the pair moves the hash"); }

    printf("== the verdict refuses (#518) ==\n");
    // The ceiling is a parameter (shipdef.h's kMaxStage in production); the test
    // passes its own so the boundary is pinned without pulling the catalog in.
    const int kMax = 3;
    CHECK(refuseSavedStages(s, kMax).empty(), "a live ship's window is loadable");
    { SavedStages c = s; c.active = 0;
      CHECK(!refuseSavedStages(c, kMax).empty(), "a counter below the first stage is refused"); }
    { SavedStages c = s; c.active = -5;
      CHECK(!refuseSavedStages(c, kMax).empty(), "a negative counter is refused"); }
    { SavedStages c = s; c.active = 4;
      CHECK(!refuseSavedStages(c, kMax).empty(), "a counter past the top stage is refused"); }
    { SavedStages c = s; c.total = 4;
      CHECK(!refuseSavedStages(c, kMax).empty(), "a ladder above the ceiling is refused"); }
    { SavedStages c = s; c.active = kStageOutOfRange;
      CHECK(!refuseSavedStages(c, kMax).empty(), "a marked counter is refused, not quoted back"); }
    { SavedStages c = s; c.total = kStageOutOfRange;
      CHECK(!refuseSavedStages(c, kMax).empty(), "a marked ladder top is refused"); }

    printf("test_stagestatehash: %d checks, %d red\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}

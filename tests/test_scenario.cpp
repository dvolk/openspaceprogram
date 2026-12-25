// test_scenario -- the spawn scenario's data and pure lookups (src/scenario.h +
// scenario.cpp, #1685 P3, the second slice lifted out of vehicle.cpp). It compiles
// against scenario.h and links only scenario.o -- no vehicle.h, no world, no Bullet --
// so the table and its accessors are pinned without the sim. bed_refusal (the
// world-aware validity law) is NOT here: it needs a TerrainBody and the aero bridge
// (dragAtm), so it stays with the coupled spawn path. The deep bed geometry is in
// test_spawn_bed.
//
// Build & run (from repo root): make test_scenario   (or: make test)

#include <cstdio>
#include <exception>
#include <set>
#include <string>

#include "scenario.h"
#include "tchecks.h"

int main() {
    printf("== the table enumerates ==\n");
    CHECK(scenario_count() > 0, "the scenario table is not empty");

    printf("== lookup resolves the row's authored fields ==\n");
    const ScenarioDef *pad = scenario_by_name("pad");
    CHECK(!pad->dev_only, "pad is player-visible");
    CHECK(pad->on_pad, "pad is a pad bed");
    const ScenarioDef *rot = scenario_by_name("rot-orbit");
    CHECK(rot->dev_only, "rot-orbit is dev-only");
    CHECK_NEAR(rot->alt_frac, 0.85, 1e-12, "rot-orbit sits at 0.85 of the shell");
    const ScenarioDef *esc = scenario_by_name("escape");
    CHECK_NEAR(esc->esc_frac, 2.0, 1e-12, "escape leaves at two escape velocities");

    printf("== an unknown name throws and lists the table ==\n");
    bool threw = false;
    try {
        scenario_by_name("no-such-bed");
    } catch(const std::exception &e) {
        threw = true;
        CHECK(std::string(e.what()).find("pad") != std::string::npos,
              "the error names the available beds");
    }
    CHECK(threw, "an unknown scenario throws");

    printf("== the enumerate accessors read one table ==\n");
    // Names are unique, and name_at(i) resolved back through by_name agrees with
    // dev_only_at(i) on every row -- all four accessors read the one table.
    std::set<std::string> seen;
    for(size_t i = 0; i < scenario_count(); i++) {
        const char *n = scenario_name_at(i);
        CHECK(n != nullptr, "every row has a name");
        if(n == nullptr) { continue; }   // std::string(nullptr) below would be UB
        CHECK(seen.insert(n).second, "scenario names are unique");
        CHECK(scenario_by_name(n)->dev_only == scenario_dev_only_at(i),
              "name_at, dev_only_at and by_name agree on every row");
    }

    printf("test_scenario: %d checks, %d red\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}

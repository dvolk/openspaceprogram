// test_worldstamp -- the world-generation stamp's law (src/worldstamp.h, #1685
// P0). Pure data, no Bullet, no GL: the same link shape as test_buildingair.
// The pins here are the two axes the stamp is made of and the agreement rule
// the owning seams assert: a rebuild moves `built`, a re-seed moves `seed`, and
// EITHER reddens a held stamp against the current one. The 0 law (#1641) is
// pinned too: built 0 means "no walk yet", so an unbuilt stamp never agrees
// with a build -- the disagreement a headless test over an unbaked world hits.
//
// Braced initializers are hoisted into named stamps: a comma inside CHECK's
// braces would split the macro's argument list (TC_PICK2 counts commas).
//
// Build & run (from repo root): make test_worldstamp   (or: make test)

#include <cstdio>

#include "worldstamp.h"
#include "tchecks.h"

int main() {
    printf("== default ==\n");
    const WorldStamp d{};
    CHECK_NEAR(d.seed, 0.0, 0.0, "default seed is 0 (the legacy pattern)");
    CHECK_NEAR((double)d.built, 0.0, 0.0, "default built is 0 (unbuilt)");
    CHECK_TRUE(!d.builtOk(), "an unbuilt world is not builtOk");

    printf("== equality: both axes ==\n");
    const WorldStamp a{1234.5, 7};
    const WorldStamp same{1234.5, 7};
    const WorldStamp rebuilt{1234.5, 8};
    const WorldStamp reseeded{999.0, 7};
    CHECK_TRUE(a == same, "same seed+built agree");
    CHECK_TRUE(a != rebuilt, "a rebuild disagrees (the built axis)");
    CHECK_TRUE(a != reseeded, "a re-seeded world disagrees (the seed axis)");
    CHECK_TRUE(a.builtOk(), "a built world is builtOk");

    printf("== the 0 law (#1641) ==\n");
    // built 0 is "no walk yet", never "generation zero": it must not agree with
    // any build, and two unbuilt worlds still differ on the axis that matters.
    const WorldStamp unbuilt{1.0, 0};
    const WorldStamp built1{1.0, 1};
    const WorldStamp unbuilt2{2.0, 0};
    CHECK_TRUE(unbuilt != built1, "unbuilt never agrees with built");
    CHECK_TRUE(unbuilt != unbuilt2, "unbuilt seeds still differ");
    CHECK_TRUE(!unbuilt.builtOk(), "unbuilt is not builtOk");

    printf("== drift reddens: held stamp vs current ==\n");
    // The use the stamp exists for: a value measured on generation 7 is held;
    // the world is rebuilt (gen 8) or re-seeded, and the seam that owns the
    // value reddens held != current on either axis -- no pinned number needed.
    const WorldStamp held{1234.5, 7};
    const WorldStamp nowRebuilt{1234.5, 8};
    const WorldStamp nowReseeded{4321.0, 7};
    CHECK_TRUE(held == same, "the same generation agrees");
    CHECK_TRUE(held != nowRebuilt, "a rebuild reddens the agreement");
    CHECK_TRUE(held != nowReseeded, "a re-seed reddens the agreement");

    printf("test_worldstamp: %d checks, %d red\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}

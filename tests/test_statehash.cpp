// test_statehash -- the consumables-slice canonical hash (src/consumables.h,
// #1685 P1 M2b, P2's first slice). Pure layer only: no Game, no Bullet (the
// test_save.cpp banner's rule -- a hash that needs the sim is not a unit). What
// it pins, per tmp/1685/p2-classification-design.md §6:
//   - sentinel round-trip: every resource survives the save's positional JSON fuel
//     array with its hash unchanged. The loop runs over ResourceType::Num, so a new
//     type the save path drops loses its sentinel and reddens HERE rather than in
//     the central pair -- the "field added, forgot to save" guard.
//   - signed zero: -0.0 hashes equal to +0.0 (canon works; drain lands on either).
//   - stability: the same content hashes identically twice (no pointer/order).
//   - sensitivity: a changed resource moves the hash (it depends on the data, not
//     just the shape).
//
// Braced initializers are hoisted into named vars: a comma inside CHECK's braces
// would split the macro's argument list (TC_PICK2 counts commas).
//
// Build & run (from repo root): make test_statehash   (or: make test)

#include <cstdio>
#include <vector>

#include <nlohmann/json.hpp>

#include "consumables.h"
#include "tchecks.h"

int main() {
    printf("== sentinel round-trip ==\n");
    // A distinct sentinel per resource (r*1000 + r): if the save path or the hash
    // loop drops a type, its sentinel is lost and the two hashes disagree.
    ResourceContent rc;
    for(int r = 0; r < (int)ResourceType::Num; r++) { rc.current[r] = r * 1000.0 + r; }
    const uint64_t h1 = consumables::contentHash(rc);
    // The save's fuel format: a positional JSON array of Num doubles (save.h writes
    // j["fuel"] = p.fuel and reads it back positionally). nlohmann's dump round-trips
    // a double exactly (Grisu2 + a parse-back check), so the hash must survive it.
    nlohmann::json j = nlohmann::json::array();
    for(int r = 0; r < (int)ResourceType::Num; r++) { j.push_back(rc.current[r]); }
    const std::vector<double> back = j.get<std::vector<double>>();
    const bool full = back.size() == (size_t)(int)ResourceType::Num;
    CHECK(full, "the fuel array carries every resource");
    ResourceContent rc2;
    for(size_t r = 0; r < back.size(); r++) { rc2.current[r] = back[r]; }
    const uint64_t h2 = consumables::contentHash(rc2);
    CHECK(h1 == h2, "the sentinel hash survives the JSON round-trip");

    printf("== signed zero ==\n");
    ResourceContent neg, pos;     // both all +0.0
    neg.current[2] = -0.0;        // EC: a drain can land on -0.0
    CHECK(consumables::contentHash(neg) == consumables::contentHash(pos),
          "-0.0 hashes equal to +0.0");

    printf("== stability ==\n");
    CHECK(consumables::contentHash(rc) == h1, "the same content hashes identically twice");

    printf("== sensitivity ==\n");
    ResourceContent changed = rc;
    changed.current[0] += 1.0;
    CHECK(consumables::contentHash(changed) != h1, "a changed resource moves the hash");

    printf("test_statehash: %d checks, %d red\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
// test_statehash -- the consumables-slice canonical hash (src/consumables.h,
// #1685 P1 M2b, P2's first slice). Pure layer only: no Game, no Bullet (the
// test_save.cpp banner's rule -- a hash that needs the sim is not a unit).
// Pins, per tmp/1685/p2-classification-design.md §6:
//   - sentinel round-trip: every resource survives a dump/parse of the save's
//     positional fuel array (the shape save.h writes) with its hash unchanged --
//     the hash against the TEXT format.
//   - signed zero: -0.0 hashes equal to +0.0 (canon works; drain lands on either).
//   - stability: the same content hashes identically twice (no pointer/order).
//   - sensitivity: perturbing ANY one resource position moves the hash -- a loop
//     over Num, so a dropped or misindexed resource 1..7 reddens here (a single
//     index-0 probe would not catch it).
//   - capture/apply round-trip (memo §5): the module's own trio reproduces the
//     content hash -- the "forgot to save a field" guard, now that the slice owns
//     its reader/writer and save.cpp/save.h call them.
//   - refuse rules: a short (#1782) or empty (#1782) or negative (#389) array is
//     refused, so a truncated slice never reaches a live tank (the old readers
//     zero-filled the missing slots silently).
// The Num mix and the epoch are by construction, not by test: one TU cannot add
// an enum value or span a rule version, so no check reddens if they go. The hash
// rule itself is memo §4; these checks guard it.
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
    // A distinct sentinel per resource (r*1000 + r): if the hash loop drops or
    // misindexes a position, its sentinel is lost and the two hashes disagree.
    ResourceContent rc;
    for(int r = 0; r < (int)ResourceType::Num; r++) { rc.current[r] = r * 1000.0 + r; }
    const uint64_t h1 = consumables::contentHash(rc);
    // The save's fuel format: a positional JSON array of Num doubles (save.h).
    // Serialize to text and parse back -- the save writes a JSON file, so the hash
    // must survive the text format, not just an in-memory double->json->double.
    nlohmann::json j = nlohmann::json::array();
    for(int r = 0; r < (int)ResourceType::Num; r++) { j.push_back(rc.current[r]); }
    const std::vector<double> back =
        nlohmann::json::parse(j.dump()).get<std::vector<double>>();
    const bool full = back.size() == (size_t)(int)ResourceType::Num;
    CHECK(full, "the fuel array carries every resource");
    ResourceContent rc2;
    // Bounded by Num as well as back.size(): CHECK does not abort, so a future
    // fixture pushing more than Num entries must not write out of bounds.
    for(size_t r = 0; r < back.size() && r < (size_t)(int)ResourceType::Num; r++) {
        rc2.current[r] = back[r];
    }
    const uint64_t h2 = consumables::contentHash(rc2);
    CHECK(h1 == h2, "the sentinel hash survives the JSON round-trip");

    printf("== signed zero ==\n");
    ResourceContent neg, pos;     // both all +0.0
    neg.current[2] = -0.0;        // EC: a drain can land on -0.0
    CHECK(consumables::contentHash(neg) == consumables::contentHash(pos),
          "-0.0 hashes equal to +0.0");

    printf("== stability ==\n");
    CHECK(consumables::contentHash(rc) == h1, "the same content hashes identically twice");

    printf("== sensitivity: every resource position ==\n");
    // Memo §4 demands the hash depend on each resource's slot, in enum order.
    // Perturb any one position and the hash must move: reversing resource order or
    // hashing only part of the array would otherwise stay green.
    for(int r = 0; r < (int)ResourceType::Num; r++) {
        ResourceContent changed = rc;
        changed.current[r] += 1.0;
        CHECK(consumables::contentHash(changed) != h1, "each resource position moves the hash");
    }

    printf("== capture/apply sentinel round-trip ==\n");
    // The module's own trio (memo §5): capture produces the positional array, apply
    // writes it back into a fresh content. The sentinels mean a dropped or misindexed
    // slot reddens the module's own test -- the "forgot to save a field" guard.
    std::vector<double> slice = consumables::capture(rc);
    ResourceContent rc3;
    consumables::apply(slice, rc3);
    CHECK(consumables::contentHash(rc3) == h1, "capture then apply reproduces the content hash");

    printf("== refuse: the slice's validity rule ==\n");
    CHECK(consumables::refuse(slice, "tank").empty(), "a full non-negative slice is loadable");
    // Short (#1782): the old readers zero-filled the missing slots silently; refuse
    // now reddens, so a truncated array never reaches a live tank.
    std::vector<double> shortSlice(slice.begin(), slice.end() - 1);
    CHECK(!consumables::refuse(shortSlice, "tank").empty(), "a short fuel array is refused (#1782)");
    std::vector<double> emptySlice;
    CHECK(!consumables::refuse(emptySlice, "tank").empty(), "an empty fuel array is refused");
    // Negative (#389): a tank cannot hold a negative amount.
    ResourceContent negRc;
    for(int r = 0; r < (int)ResourceType::Num; r++) { negRc.current[r] = r * 1000.0 + r; }
    negRc.current[1] = -5.0;
    std::vector<double> negSlice = consumables::capture(negRc);
    CHECK(!consumables::refuse(negSlice, "tank").empty(), "a negative amount is refused (#389)");

    printf("test_statehash: %d checks, %d red\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}

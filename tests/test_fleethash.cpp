// test_fleethash -- the fleet consumables hash's COMPOSITION rule (#1685 M2b).
//
// What the two-run determinism check cannot see: it proves run1 == run2, but a
// rule change drifts BOTH runs identically. A refactor that folds each part with
// consumables::contentHash (which re-mixes kEpoch per part) instead of
// beginHash() once + mixContent per part changes every run's hash yet keeps the
// determinism check green. This bed pins the rule the hash is DEFINED by:
// fleetConsumablesHash must equal an independent expression of "epoch once, then
// mixContent per part, in fleet order", and must move when ship order or part
// order moves -- the orderings a sort or a rebuild could silently introduce.
//
// The hash reads only v->parts and p->resources, so bare parts (no init, no
// physics world, no GL) are enough: ~Vehicle guards RemoveBody on hull != nullptr
// and ~Part is null-safe, so a bare ship builds and tears down cleanly. Links
// TBASE for fleetConsumablesHash + the teardown symbols (test_staging's shape).
//
// Runs from the repo root:
//   make test_fleethash   (or: make test)

#include <cstdint>
#include <cstdio>
#include <utility>
#include <vector>

#include "vehicle.h"      // Vehicle, fleetConsumablesHash (Part fwd-declared)
#include "part.h"         // Part's resources member
#include "consumables.h"  // beginHash / mixContent: the reference rule
#include "tchecks.h"

/* A bare part carrying one resource amount; appended to the ship's parts list. */
static Part *mkPart(Vehicle *v, int slot, double amount) {
    Part *p = new Part;
    p->resources.current[slot] = amount;
    v->parts.push_back(p);
    return p;
}

int main() {
    /* Two ships, two parts each, one distinct resource slot apiece. */
    Vehicle *a = new Vehicle;
    Part *a0 = mkPart(a, 0, 1.0);
    Part *a1 = mkPart(a, 1, 2.0);
    Vehicle *b = new Vehicle;
    mkPart(b, 2, 3.0);
    mkPart(b, 3, 4.0);

    std::vector<Vehicle *> fleet = {a, b};
    const uint64_t h = fleetConsumablesHash(fleet);

    printf("== composition: epoch once, then mixContent per part, in order ==\n");
    /* The rule stated independently of the implementation: seed the epoch once,
       then fold each part's contents in fleet order. A per-part contentHash (or
       any per-part epoch) diverges from this and reddens. */
    uint64_t ref = consumables::beginHash();
    consumables::mixContent(ref, a0->resources);
    consumables::mixContent(ref, a1->resources);
    consumables::mixContent(ref, b->parts[0]->resources);
    consumables::mixContent(ref, b->parts[1]->resources);
    CHECK(h == ref, "fleet hash = epoch once + mixContent per part, in fleet order");

    printf("== sensitivity: ship order and part order both move the hash ==\n");
    std::vector<Vehicle *> swapped = {b, a};
    CHECK(fleetConsumablesHash(swapped) != h, "ship order changes the hash");
    std::swap(a->parts[0], a->parts[1]);
    CHECK(fleetConsumablesHash(fleet) != h, "part order within a ship changes the hash");
    std::swap(a->parts[0], a->parts[1]);
    CHECK(fleetConsumablesHash(fleet) == h, "the restored order hashes identically");

    delete a;   // ~Vehicle frees a0, a1
    delete b;

    printf("test_fleethash: %d checks, %d red\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}

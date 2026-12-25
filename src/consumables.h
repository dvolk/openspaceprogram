// consumables.h -- the canonical hash of the fuel/consumables slice (#1685 P1
// M2b, P2's first slice). This is the hash M2's replay-to-identical-world-state
// compares: two scripted runs of one segment must land here on the same uint64_t,
// and a save/load round-trip must not move it. Pure over ResourceContent -- no
// Game, no Bullet, no GL -- so tests/test_statehash.cpp pins it alone (the
// worldstamp.h / hash.h pattern).
//
// The rule (tmp/1685/p2-classification-design.md §4), and why each piece earns
// its place:
//   - FNV-1a 64 from hash.h, byte at a time: already written to disk for geometry
//     fingerprints (#456). Like #456 it mixes a double's bytes in address order,
//     so it is deterministic on the little-endian hosts that write saves today --
//     not portable across architectures. kEpoch goes in first the way shipdef.cpp's
//     kGeomEpoch does, so a rule change invalidates a held hash loudly instead of
//     drifting it quietly.
//   - Each double's BIT PATTERN (fnv::mixDouble), not a quantized form: M2's
//     done-when is an *identical* hash, so a 1-ULP divergence in the sim's most
//     sensitive accumulator (propellant/EC accounting) shows up here, not hides.
//   - Signed zero canonicalized: -0.0 == 0.0 but differs in bits, and drain can
//     land on either spelling; hash by value so the two agree.
//   - ResourceType::Num is mixed so ADDING a resource type changes the hash -- the
//     save path is already Num-generic, but the hash must not silently skip a type.
//   - Parts compose in v->parts vector order (build order is load-bearing and
//     survives save/load). NEVER key by uid: a saved uid is never restored, parts
//     are re-minted (save.md §8), so uid-keying breaks save/load equality.
#pragma once

#include <cassert>
#include <cstdint>
#include <string>
#include <vector>

#include "hash.h"     // fnv::start / mix / mixDouble
#include "shipdef.h"  // ResourceType, ResourceContent

namespace consumables {

/* The hash rule's version. Bump it when the mix below changes, so a rule change
   is a declared invalidation, not silent drift in a held hash. */
inline constexpr uint64_t kEpoch = 1;

// -0.0 == 0.0 but differs in bits; drain lands on either, so hash by value. NaN
// rides through as its pattern (deterministic; refuseBadContents keeps it out of saves).
inline double canon(double d) { return d == 0.0 ? 0.0 : d; }

/* Mix one part's contents into h: ResourceType::Num first (so a new type reddens),
   then each double's bit pattern in enum order. This is the composition primitive
   -- a fleet hash walks its ships' parts and calls this per part, in vector order. */
inline void mixContent(uint64_t &h, const ResourceContent &rc) {
    fnv::mix(h, (uint64_t)(int)ResourceType::Num);
    for(int r = 0; r < (int)ResourceType::Num; r++) {
        fnv::mixDouble(h, canon(rc.current[r]));
    }
}

// Begin a slice hash: offset basis then the epoch, so every composition -- one
// part, a ship, the whole fleet -- starts from the same state and a bumped
// kEpoch invalidates them all together.
inline uint64_t beginHash() {
    uint64_t h = fnv::start();
    fnv::mix(h, kEpoch);
    return h;
}

// The slice hash of one ResourceContent. The unit-level convenience; a fleet
// composes out of beginHash + mixContent per part, in vector order.
inline uint64_t contentHash(const ResourceContent &rc) {
    uint64_t h = beginHash();
    mixContent(h, rc);
    return h;
}

/* The module's save/load trio (#1685 P2, design §5): the slice owns how it is
   captured, refused and restored, so the central envelope (save.cpp/save.h) calls
   these instead of hand-rolling the loop. A new resource type touches only here. */

// Capture: the positional fuel array the save writes -- one entry per resource,
// in ResourceType order (the shape save.h emits and test_statehash round-trips).
inline std::vector<double> capture(const ResourceContent &rc) {
    std::vector<double> out;
    out.reserve((size_t)(int)ResourceType::Num);
    for(int r = 0; r < (int)ResourceType::Num; r++) { out.push_back(rc.current[r]); }
    return out;
}

// Refuse: the slice's validity rule -- exactly Num entries, none negative. "" when
// the array is loadable, else the reason. A short array (#1782) is refused here, so
// the zero-fill in the old readers never runs and the hash never sees a truncation.
inline std::string refuse(const std::vector<double> &fuel, const std::string &who) {
    if(fuel.size() != (size_t)(int)ResourceType::Num) {
        return "load: " + who + " holds " + std::to_string(fuel.size())
               + " resource slots, expected " + std::to_string((int)ResourceType::Num);
    }
    for(size_t r = 0; r < fuel.size(); r++) {
        if(fuel[r] >= 0.0) { continue; }
        return "load: " + who + " holds " + std::to_string(fuel[r])
               + " kg in resource slot " + std::to_string(r)
               + ", which is not an amount a tank can hold";
    }
    return "";
}

// Restore: write a refused (so exactly-Num) slice back into contents. The assert is
// the invariant: refuse() ran upstream, so a short array never reaches a live tank.
inline void apply(const std::vector<double> &fuel, ResourceContent &rc) {
    assert(fuel.size() == (size_t)(int)ResourceType::Num);
    for(int r = 0; r < (int)ResourceType::Num; r++) { rc.current[r] = fuel[r]; }
}

}   // namespace consumables

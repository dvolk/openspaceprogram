// orders.h -- the control-orders slice (#1685 P2, the third slice after fuel and
// pose): a vessel's persisted control orders -- the enable masks, the SAS turn-rate
// ceiling, the two RCS dials, and the gear latch. The slice owns its data, its
// validity rules and its canonical hash; save.h keeps the JSON writing and save.cpp
// keeps the Vehicle-coupled capture/restore (the ship's live fields in, the
// absorbed seam's frozen orders out). Pure over SavedOrders -- no Game, no Bullet --
// so tests/test_ordershash.cpp pins it alone, the way consumables.h / pose.h do.
//
// The hash rule (docs/state-classification.md §3): FNV-1a from hash.h, a
// kOrdersEpoch mixed first so a rule change invalidates loudly, each double's bit
// pattern, signed zero canonicalized, fixed order.
#pragma once

#include <cstdint>
#include <string>

#include "hash.h"   // fnv::start / mix / mixDouble / mixText

/* The ship (SaveShip::orders) and every dock seam (SaveDock::orders -- the
   absorbed hull's orders frozen at the dock, #657) share these eight fields, so
   one definition keeps them from drifting. Absent reads as the default below. */
struct SavedOrders {
    bool wheels_enabled = true;        // #425 D-2: the landing drums' enable mask
    bool surfaces_enabled = true;      // #649: the control surfaces' mask
    bool rcs_attitude_enabled = true;  // #595: the RCS ring's attitude door
    bool tvc_enabled = true;           // #768: the nozzle door
    double sas_turn_rate = 0.0;        // #678: 0 = unlimited
    double rcs_thrust_frac = 1.0;      // #1067: 1 = full authority
    double rcs_attitude_frac = 1.0;    // #1124: 1 = full authority
    bool gear_stowed = false;          // #1305: false = gear down
};

/* The hash rule's version. Bump it when the mix below changes, so a rule change is
   a declared invalidation, not silent drift in a held hash. */
inline constexpr uint64_t kOrdersEpoch = 1;

// -0.0 == 0.0 but differs in bits; hash by value so the two agree.
inline double ordersCanon(double d) { return d == 0.0 ? 0.0 : d; }

// The orders slice's canonical hash: fixed order (the struct's field order), each
// double's bit pattern. The JSON round trip re-parses a double to the same bits, so
// orders hash the same before and after a save (test_ordershash pins it).
inline uint64_t ordersHash(const SavedOrders &o) {
    uint64_t h = fnv::start();
    fnv::mix(h, kOrdersEpoch);
    fnv::mix(h, (uint64_t)(o.wheels_enabled ? 1 : 0));
    fnv::mix(h, (uint64_t)(o.surfaces_enabled ? 1 : 0));
    fnv::mix(h, (uint64_t)(o.rcs_attitude_enabled ? 1 : 0));
    fnv::mix(h, (uint64_t)(o.tvc_enabled ? 1 : 0));
    fnv::mixDouble(h, ordersCanon(o.sas_turn_rate));
    fnv::mixDouble(h, ordersCanon(o.rcs_thrust_frac));
    fnv::mixDouble(h, ordersCanon(o.rcs_attitude_frac));
    fnv::mix(h, (uint64_t)(o.gear_stowed ? 1 : 0));
    return h;
}

/* The turn-rate verdict (#678), tested for the ship AND every seam (#657): a
   seam's figure is copied onto the hull that undocks and commands its laws from
   then on. `!(rate >= 0.0)` catches NaN as well as negative. Refused, not
   clamped -- a ceiling above the hardware simply never binds. */
inline std::string refuseSavedSasRate(double rate) {
    if(!(rate >= 0.0)) {
        return "SAS turn rate " + std::to_string(rate) + ", which is not a rate";
    }
    return "";
}

/* #1067's dial, refused the same way: !(...) catches NaN too. Outside [0,1] the
   save lies about what the ship can do (above 1) or reads as "off" in rcsPlan's
   early-out while printing the negative (below). The verdict takes a noun because
   #1124's dial shares it: a bad value has to NAME THE DOOR. */
inline std::string refuseSavedFraction(double frac, const char *what) {
    if(!(frac >= 0.0 && frac <= 1.0)) {
        return std::string(what) + " " + std::to_string(frac) + ", not a 0..1 fraction";
    }
    return "";
}

inline std::string refuseSavedRcsFrac(double frac) {
    return refuseSavedFraction(frac, "RCS thrust fraction");
}

inline std::string refuseSavedRcsAttFrac(double frac) {
    return refuseSavedFraction(frac, "RCS attitude fraction");
}

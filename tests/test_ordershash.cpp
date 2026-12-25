// test_ordershash -- the control-orders-slice canonical hash (src/orders.h,
// #1685 P2, the third slice after fuel and pose). Pure layer only: no Game, no
// Bullet (the test_save.cpp banner's rule -- a hash that needs the sim is not a
// unit). Pins, per docs/state-classification.md §3:
//   - sentinel round-trip: the orders survive a dump/parse of their flat JSON keys
//     with the hash unchanged -- the hash against the TEXT format.
//   - signed zero: -0.0 hashes equal to +0.0 (ordersCanon works).
//   - stability: the same orders hash identically twice (no pointer/order).
//   - sensitivity: perturbing ANY one field moves the hash, so a dropped or
//     misordered field reddens here.
//   - validity: the SAS-rate / RCS-fraction verdicts moved to orders.h with the
//     slice; they still refuse (and catch NaN), so the move kept them alive.
// The epoch (kOrdersEpoch) is by construction, not by test: one TU cannot span a
// rule version, so no check reddens if it goes. The hash rule itself is
// docs/state-classification.md §3; these checks guard it.
//
// Build & run (from repo root): make test_ordershash   (or: make test)

#include <cmath>
#include <cstdio>

#include <nlohmann/json.hpp>

#include "orders.h"
#include "tchecks.h"

int main() {
    // A sentinel set: a distinct value in every field, so a dropped or misordered
    // field loses its sentinel and the two hashes disagree.
    SavedOrders o;
    o.wheels_enabled = false;
    o.surfaces_enabled = false;
    o.rcs_attitude_enabled = false;
    o.tvc_enabled = false;
    o.sas_turn_rate = 1.25;
    o.rcs_thrust_frac = 0.75;
    o.rcs_attitude_frac = 0.3;
    o.gear_stowed = true;
    const uint64_t h1 = ordersHash(o);

    printf("== sentinel round-trip ==\n");
    // The save writes the orders as flat JSON keys (save.h); dump and parse back
    // and the hash must be unchanged. nlohmann re-parses a double to the same
    // bits, so the hash survives the text format, not just an in-memory double.
    nlohmann::json j;
    j["wheels_enabled"] = o.wheels_enabled;
    j["surfaces_enabled"] = o.surfaces_enabled;
    j["rcs_attitude_enabled"] = o.rcs_attitude_enabled;
    j["tvc_enabled"] = o.tvc_enabled;
    j["sas_turn_rate"] = o.sas_turn_rate;
    j["rcs_thrust_frac"] = o.rcs_thrust_frac;
    j["rcs_attitude_frac"] = o.rcs_attitude_frac;
    j["gear_stowed"] = o.gear_stowed;
    const nlohmann::json back = nlohmann::json::parse(j.dump());
    SavedOrders o2;
    o2.wheels_enabled = back["wheels_enabled"].get<bool>();
    o2.surfaces_enabled = back["surfaces_enabled"].get<bool>();
    o2.rcs_attitude_enabled = back["rcs_attitude_enabled"].get<bool>();
    o2.tvc_enabled = back["tvc_enabled"].get<bool>();
    o2.sas_turn_rate = back["sas_turn_rate"].get<double>();
    o2.rcs_thrust_frac = back["rcs_thrust_frac"].get<double>();
    o2.rcs_attitude_frac = back["rcs_attitude_frac"].get<double>();
    o2.gear_stowed = back["gear_stowed"].get<bool>();
    CHECK(ordersHash(o2) == h1, "the sentinel hash survives the JSON round-trip");

    printf("== signed zero ==\n");
    SavedOrders neg = o, pos = o;
    neg.sas_turn_rate = -0.0;        // a dial can land on -0.0
    pos.sas_turn_rate = 0.0;
    CHECK(ordersHash(neg) == ordersHash(pos), "-0.0 hashes equal to +0.0");

    printf("== stability ==\n");
    CHECK(ordersHash(o) == h1, "the same orders hash identically twice");

    printf("== sensitivity: every field ==\n");
    // docs/state-classification.md §3 demands the hash depend on each field in
    // fixed order. Perturb any one and the hash must move.
    { SavedOrders c = o; c.wheels_enabled = !c.wheels_enabled;
      CHECK(ordersHash(c) != h1, "wheels_enabled moves the hash"); }
    { SavedOrders c = o; c.surfaces_enabled = !c.surfaces_enabled;
      CHECK(ordersHash(c) != h1, "surfaces_enabled moves the hash"); }
    { SavedOrders c = o; c.rcs_attitude_enabled = !c.rcs_attitude_enabled;
      CHECK(ordersHash(c) != h1, "rcs_attitude_enabled moves the hash"); }
    { SavedOrders c = o; c.tvc_enabled = !c.tvc_enabled;
      CHECK(ordersHash(c) != h1, "tvc_enabled moves the hash"); }
    { SavedOrders c = o; c.sas_turn_rate += 1.0;
      CHECK(ordersHash(c) != h1, "sas_turn_rate moves the hash"); }
    { SavedOrders c = o; c.rcs_thrust_frac += 0.05;
      CHECK(ordersHash(c) != h1, "rcs_thrust_frac moves the hash"); }
    { SavedOrders c = o; c.rcs_attitude_frac += 0.05;
      CHECK(ordersHash(c) != h1, "rcs_attitude_frac moves the hash"); }
    { SavedOrders c = o; c.gear_stowed = !c.gear_stowed;
      CHECK(ordersHash(c) != h1, "gear_stowed moves the hash"); }

    printf("== the moved verdicts still refuse ==\n");
    // refuseSavedSasRate / refuseSavedRcsFrac / refuseSavedRcsAttFrac moved to
    // orders.h with the slice; main.cpp reuses them for the CLI dials, so the move
    // must keep them reachable and still catching NaN (#678, #1067, #1124).
    CHECK(!refuseSavedSasRate(-1.0).empty(), "a negative SAS rate is refused");
    CHECK(refuseSavedSasRate(0.0).empty(), "a zero (unlimited) SAS rate is loadable");
    CHECK(!refuseSavedSasRate(std::nan("")).empty(), "a NaN SAS rate is refused");
    CHECK(!refuseSavedRcsFrac(1.5).empty(), "an RCS thrust fraction above 1 is refused");
    CHECK(!refuseSavedRcsAttFrac(-0.1).empty(), "an RCS attitude fraction below 0 is refused");
    CHECK(refuseSavedRcsFrac(0.5).empty(), "a mid-range RCS fraction is loadable");

    printf("test_ordershash: %d checks, %d red\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}

// test_save: the pure save/load JSON (de)serialization (src/save.h).
// Runs from the repo root (needs no res/ -- it round-trips in-memory data):
//   make test   (or: ./test_save)
//
// Covers: SaveMeta + SaveShip <-> nlohmann round-trip (every field), the
// permissive reads (an absent/unknown key keeps the struct's default, an
// unknown key never crashes), the one non-permissive read (a save from
// another "format" is refused), and the mat3/vec3 serialization.
//
// Also the uid keying of the cross-part references (see save.h): two parts
// sharing an `id` -- the shape a docked pair of same-def ships saves as --
// still round-trip as two distinguishable parts, and a string where a uid is
// expected reads back as 0, the "absent" value load refuses outright rather
// than resolving by guesswork.
//
// The Game-coupled capture/restore (save_game / load_game in save.cpp) needs
// Game / Ships / Bullet, so it is NOT covered here (the e2e save-load case
// exercises it headless through the game).

#include "save.h"
#include "shipdef.h"   // ResourceType (phase 4.6 inventory fuel index)

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include "tchecks.h"

static bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }
static bool vnear(const glm::dvec3 &a, const glm::dvec3 &b) {
    return glm::length(a - b) < 1e-9;
}
static bool mnear(const glm::dmat3 &a, const glm::dmat3 &b) {
    const glm::dmat3 d = a - b;
    double s = 0;
    for(int i = 0; i < 3; i++) for(int j = 0; j < 3; j++) s += d[i][j] * d[i][j];
    return std::sqrt(s) < 1e-9;
}

int main() {
    // --- a non-trivial ship (2 parts, a fuel link, a dock seam, a target) --
    SaveShip ship;
    ship.name = "racer";
    ship.defPath = "res/ships/racer.json";
    ship.is_crew = false;
    ship.home = "Kerbin";
    ship.scenario = "rot-orbit";

    // part 0: the root (identity pose -- the save omits pos/rot for it)
    SavePart root;
    root.part = "capsule";
    root.uid = 101;          // the key every cross-part reference uses
    root.id = "capsule_1";
    root.parent = 0;         // 0 = the root
    root.stage = 1;
    root.pos = glm::dvec3(0.0);
    root.rot = glm::dmat3(1.0);
    root.hull_margin = -1.0;   // unset (omitted in the JSON)
    for(int r = 0; r < 3; r++) {
        root.fuel.push_back(r == 2 ? 1999.8 : 0.0);   // EC = index 2
    }
    ship.parts.push_back(root);

    // part 1: a child with a non-identity pose + fuel
    SavePart tank;
    tank.part = "fuel_tank";
    tank.uid = 102;
    tank.id = "fuel_tank_1";
    tank.parent = 101;       // the capsule, by uid
    tank.stage = 2;
    tank.chute = 1;          // deployed (ChuteDeployed, part.h)
    tank.trim = -12.0;       // as the pilot left it (Part::trimDeg, #492)
    tank.funcs_off = 3;      // #1554: both functions switched off, as the part window leaves them
    tank.health = 40;        // and the punishment it has taken (0 is broken, not gone)
    tank.pos = glm::dvec3(0.0, 0.0, -2.25);
    tank.rot = glm::dmat3(1.0);
    tank.hull_margin = 0.1;
    for(int r = 0; r < 3; r++) {
        tank.fuel.push_back((r == 0 || r == 1) ? 406.58 : 0.0);   // Hydrogen=0, LOX=1
    }
    ship.parts.push_back(tank);

    ship.fuel_links.push_back(SaveFuelLink{ 102, 101 });
    ship.controller = 101;

    // a non-trivial pose in a rotating frame
    ship.pose.body = "Kerbin";
    ship.pose.rotating = true;
    ship.pose.pos = glm::dvec3(11030.05, -354.31, 684912.32);
    ship.pose.rot = glm::dmat3(
        0.0002, 0.9999, -2.6e-9,
        3.2e-5, -4e-9, 0.9999,
        0.9999, -0.0002, -3.2e-5);
    ship.pose.vel = glm::dvec3(2489.5, -79.4, -39.3);
    ship.pose.angvel = glm::dvec3(1.5e-9, 2.16e-5, -9.28e-5);

    ship.onRails = false;
    ship.throttle = 0.5f;
    ship.stages.active = 2;
    ship.stages.total = 3;
    ship.slew_request = 1;   // SlewMode SlewPrograde (vehicle.h); the int is what saves
    ship.orders.wheels_enabled = false;   // the wheels' enable mask travels with the vessel (#425 D-2)
    ship.orders.surfaces_enabled = false;  // and so does the aero one (#649)
    ship.orders.tvc_enabled = false;       // and the nozzle door (#768)
    ship.orders.rcs_thrust_frac = 0.75;    // #1067's RCS-authority dial
    ship.orders.rcs_attitude_frac = 0.3;   // #1124's second dial, a different figure so a
                                           // field swapped for its neighbour cannot pass
    SaveDock seam; seam.port = 101; seam.root = 101; seam.name = "station";
    /* A seam carries the absorbed vessel's ORDERS (#657), so a save between the dock
       and the undock must not reset what the undock hands back. Non-defaults here, and
       the all-default case is checked below as an old save. */
    seam.orders.wheels_enabled = false; seam.orders.surfaces_enabled = false;
    seam.orders.rcs_attitude_enabled = false; seam.orders.tvc_enabled = false;
    seam.orders.sas_turn_rate = 1.25;
    seam.orders.rcs_thrust_frac = 0.4;   // #1067's dial, a non-default on the same rail
    seam.orders.rcs_attitude_frac = 0.15;   // #1124's second dial, a different figure again
    ship.docks.push_back(seam);   // the seam is still a LABEL, not a key
    ship.dock_target_ship = "v1";   // a SAVE SLUG, not a display name (#266)
    ship.dock_target_port = 103;   // a part uid on the TARGET ship
    ship.dock_arm_port = 101;

    nlohmann::json j = saveShipToJson(ship);
    SaveShip out = saveShipFromJson(j);
    CHECK(out.name == ship.name);
    CHECK(out.defPath == ship.defPath);
    CHECK(out.is_crew == ship.is_crew);
    CHECK(out.home == ship.home);
    CHECK(out.scenario == ship.scenario);
    CHECK(out.parts.size() == ship.parts.size());
    for(size_t i = 0; i < out.parts.size() && i < ship.parts.size(); i++) {
        const SavePart &a = out.parts[i];
        const SavePart &b = ship.parts[i];
        CHECK(a.part == b.part);
        CHECK(a.uid == b.uid);
        CHECK(a.id == b.id);
        CHECK(a.parent == b.parent);
        CHECK(a.stage == b.stage);
        CHECK(a.chute == b.chute);
        CHECK(near(a.trim, b.trim));   // #492: a trimmed surface stays trimmed
        CHECK(a.funcs_off == b.funcs_off);   // #1554: the switches a flight was left with
        CHECK(a.health == b.health);         // ...and the health it was left at
        CHECK(vnear(a.pos, b.pos));
        CHECK(mnear(a.rot, b.rot));
        CHECK(near(a.hull_margin, b.hull_margin));
        CHECK(a.fuel.size() == b.fuel.size());
        for(size_t r = 0; r < a.fuel.size() && r < b.fuel.size(); r++) {
            CHECK(near(a.fuel[r], b.fuel[r]));
        }
    }
    CHECK(out.fuel_links.size() == ship.fuel_links.size());
    if(out.fuel_links.size() == 1 && ship.fuel_links.size() == 1) {
        CHECK(out.fuel_links[0].from == ship.fuel_links[0].from);
        CHECK(out.fuel_links[0].to == ship.fuel_links[0].to);
    }
    CHECK(out.controller == ship.controller);
    CHECK(out.pose.body == ship.pose.body);
    CHECK(out.pose.rotating == ship.pose.rotating);
    CHECK(vnear(out.pose.pos, ship.pose.pos));
    CHECK(mnear(out.pose.rot, ship.pose.rot));
    CHECK(vnear(out.pose.vel, ship.pose.vel));
    CHECK(vnear(out.pose.angvel, ship.pose.angvel));
    CHECK(out.onRails == ship.onRails);
    CHECK(near(out.throttle, ship.throttle));
    CHECK(out.stages.active == ship.stages.active);
    CHECK(out.stages.total == ship.stages.total);
    CHECK(out.slew_request == ship.slew_request);
    CHECK(out.orders.wheels_enabled == false);
    CHECK(out.orders.surfaces_enabled == false);
    CHECK(out.orders.tvc_enabled == false);
    CHECK(near(out.orders.rcs_thrust_frac, 0.75));   // #1067: the dial survives the round trip
    CHECK(near(out.orders.rcs_attitude_frac, 0.3));  // #1124: and so does the pointing dial
    /* A seam whose ONLY exception is the dial: switches all open, ceiling capped. The
       writer groups the five keys behind one "anything non-default?" gate, so a gate that
       forgets the dial drops it here while every check above stays green -- and the dial
       is the figure a hull commands its laws with after the undock. */
    {
        SaveDock d; d.port = 7; d.root = 8; d.name = "probe";
        d.orders.sas_turn_rate = 1.25;
        SaveShip s2; s2.name = "host"; s2.docks.push_back(d);
        SaveShip o2 = saveShipFromJson(saveShipToJson(s2));
        CHECK(o2.docks.size() == 1);
        if(o2.docks.size() == 1) {
            CHECK(o2.docks[0].orders.wheels_enabled && o2.docks[0].orders.surfaces_enabled
                  && o2.docks[0].orders.rcs_attitude_enabled && o2.docks[0].orders.tvc_enabled);
            CHECK(near(o2.docks[0].orders.sas_turn_rate, 1.25));
        }
    }
    /* Same gate test one dial over (#1067): a seam whose ONLY exception is its RCS
       authority. The dock block is written behind an "anything non-default?" condition,
       so a condition that never looks at rcs_thrust_frac loses the dial silently. */
    {
        SaveDock d; d.port = 7; d.root = 8; d.name = "tug";
        d.orders.rcs_thrust_frac = 0.4;
        SaveShip s2; s2.name = "host"; s2.docks.push_back(d);
        nlohmann::json j = saveShipToJson(s2);
        SaveShip o2 = saveShipFromJson(j);
        CHECK(o2.docks.size() == 1);
        if(o2.docks.size() == 1) {
            CHECK(near(o2.docks[0].orders.rcs_thrust_frac, 0.4));
            CHECK(near(o2.docks[0].orders.sas_turn_rate, 0.0));   // the rest stays default
        }
    }
    /* And one dial further (#1124): the pointing dial has its OWN write condition on the
       ship and shares the seam's group gate, so both need the same "only exception"
       probe. Nothing else about the seam is non-default here. */
    {
        SaveDock d; d.port = 7; d.root = 8; d.name = "tug";
        d.orders.rcs_attitude_frac = 0.25;
        SaveShip s2; s2.name = "host"; s2.docks.push_back(d);
        nlohmann::json j = saveShipToJson(s2);
        SaveShip o2 = saveShipFromJson(j);
        CHECK(o2.docks.size() == 1);
        if(o2.docks.size() == 1) {
            CHECK(near(o2.docks[0].orders.rcs_attitude_frac, 0.25));
            CHECK(near(o2.docks[0].orders.rcs_thrust_frac, 1.0));   // the keys' dial stays default
        }
    }
    /* Wrong-typed seam keys are ignored, exactly as on the ship: a quoted "false" must
       not silently become true, and must not throw. */
    {
        nlohmann::json j = saveShipToJson(ship);
        j["docks"] = nlohmann::json::array();
        j["docks"].push_back(nlohmann::json{{"port", 101}, {"root", 101},
                                            {"wheels_enabled", "false"},
                                            {"sas_turn_rate", "1.5"},
                                            {"rcs_thrust_frac", "0.5"},
                                            {"rcs_attitude_frac", "0.5"}});
        SaveShip o = saveShipFromJson(j);
        CHECK(o.docks.size() == 1);
        if(o.docks.size() == 1) {
            CHECK(o.docks[0].orders.wheels_enabled);   // the bad value did not land
            CHECK(near(o.docks[0].orders.sas_turn_rate, 0.0));
            CHECK(near(o.docks[0].orders.rcs_thrust_frac, 1.0));   // #1067: quoted "0.5" ignored
            CHECK(near(o.docks[0].orders.rcs_attitude_frac, 1.0)); // #1124: same on the second dial
        }
    }
    /* And the sentences the loader says for a bad ceiling (#678, #657). The check runs
       for the ship and for every seam on it; refuseSavedSasRate lives in save.h so its
       wording can be pinned here. */
    CHECK(refuseSavedSasRate(-0.5) == "SAS turn rate -0.500000, which is not a rate");
    CHECK(refuseSavedSasRate(0.0).empty());
    CHECK(refuseSavedSasRate(1.5).empty());
    CHECK_TRUE(refuseSavedSasRate(std::nan("rate"))
               == "SAS turn rate nan, which is not a rate",
               "a NaN ceiling is refused, not read as unlimited");
    /* The RCS dial's own sentences (#1067). The range is a fraction, not a rate, so
       both ends are legal and only outside is not -- including the NaN that would
       otherwise read as "full authority" to a `frac >= 0` test written carelessly. */
    CHECK(refuseSavedRcsFrac(0.0).empty());
    CHECK(refuseSavedRcsFrac(1.0).empty());
    CHECK(refuseSavedRcsFrac(-0.1) == "RCS thrust fraction -0.100000, not a 0..1 fraction");
    CHECK(refuseSavedRcsFrac(1.5) == "RCS thrust fraction 1.500000, not a 0..1 fraction");
    CHECK_TRUE(refuseSavedRcsFrac(std::nan("frac"))
               == "RCS thrust fraction nan, not a 0..1 fraction",
               "a NaN dial is refused, not read as full authority");
    /* #1124's dial shares the verdict, so the one thing worth pinning is the NOUN: a
       reader who is told "RCS thrust fraction" goes looking for the keys' slider, while
       the field that broke commands pointing. Same range, different door. */
    CHECK(refuseSavedRcsAttFrac(0.0).empty());
    CHECK(refuseSavedRcsAttFrac(1.0).empty());
    CHECK(refuseSavedRcsAttFrac(-0.1) == "RCS attitude fraction -0.100000, not a 0..1 fraction");
    CHECK(refuseSavedRcsAttFrac(1.5) == "RCS attitude fraction 1.500000, not a 0..1 fraction");
    CHECK_TRUE(refuseSavedRcsAttFrac(std::nan("att"))
               == "RCS attitude fraction nan, not a 0..1 fraction",
               "the pointing dial's NaN is refused too, for the same reason the keys' is: "
               "in the sim both fail CLOSED (the !(left > 0.0) row guard, rcsPlan's "
               "!(Fmax > 1e-9) gate), but a NaN written to a save prints null, which the "
               "reader's is_number() gate drops, so one round trip quietly restores FULL "
               "authority -- hence refusal at both doors rather than a clamped read.");
    CHECK(out.docks.size() == ship.docks.size());
    if(out.docks.size() == 1 && ship.docks.size() == 1) {
        CHECK(out.docks[0].port == ship.docks[0].port);
        CHECK(out.docks[0].root == ship.docks[0].root);
        CHECK(out.docks[0].name == ship.docks[0].name);
        CHECK(out.docks[0].orders.wheels_enabled == false);
        CHECK(out.docks[0].orders.surfaces_enabled == false);
        CHECK(out.docks[0].orders.rcs_attitude_enabled == false);
        CHECK(out.docks[0].orders.tvc_enabled == false);
        CHECK(near(out.docks[0].orders.sas_turn_rate, 1.25));
        CHECK(near(out.docks[0].orders.rcs_thrust_frac, 0.4));
        CHECK(near(out.docks[0].orders.rcs_attitude_frac, 0.15));   // #1124
    }
    /* And the other direction of the same optional-field rule: a save written before
       #657 has no order keys on its seams at all. They must read as the defaults --
       which is exactly what that build did at the cut -- not as zeroed switches. */
    {
        nlohmann::json oldj = saveShipToJson(ship);
        oldj["docks"] = nlohmann::json::array();
        oldj["docks"].push_back(nlohmann::json{{"port", 101}, {"root", 101},
                                               {"name", "station"}});
        SaveShip old = saveShipFromJson(oldj);
        CHECK(old.docks.size() == 1);
        if(old.docks.size() == 1) {
            CHECK(old.docks[0].orders.wheels_enabled && old.docks[0].orders.surfaces_enabled
                  && old.docks[0].orders.rcs_attitude_enabled && old.docks[0].orders.tvc_enabled);
            CHECK(near(old.docks[0].orders.sas_turn_rate, 0.0));
        }
    }
    CHECK(out.dock_target_ship == ship.dock_target_ship);
    CHECK(out.dock_target_port == ship.dock_target_port);
    CHECK(out.dock_arm_port == ship.dock_arm_port);

    // --- flight journal (flog): round-trips so a recovered vessel after a
    // load shows its full mission, not one restarting at the load instant ---
    SaveShip fship;
    fship.name = "racer";
    fship.is_crew = false;
    fship.flog.started = true;
    fship.flog.start_t = 12.5;
    fship.flog.start_body = "Kerbin";
    fship.flog.last_body = "Mun";
    fship.flog.events.push_back(FlightEvent{12.5, true, "Kerbin"});
    fship.flog.events.push_back(FlightEvent{90.0, false, "Kerbin"});
    fship.flog.events.push_back(FlightEvent{90.0, true, "Mun"});
    SaveShip fOut = saveShipFromJson(saveShipToJson(fship));
    CHECK(fOut.flog.started == true);
    CHECK(near(fOut.flog.start_t, 12.5));
    CHECK(fOut.flog.start_body == "Kerbin");
    CHECK(fOut.flog.last_body == "Mun");
    CHECK(fOut.flog.events.size() == 3);
    if(fOut.flog.events.size() == 3) {
        CHECK(near(fOut.flog.events[1].t, 90.0));
        CHECK(fOut.flog.events[1].enter == false);
        CHECK(fOut.flog.events[1].body == "Kerbin");
        CHECK(fOut.flog.events[2].enter == true);
        CHECK(fOut.flog.events[2].body == "Mun");
    }

    // A journal that never started writes NO flog key, and loads back default
    // (so the placement's setSoi starts it fresh) -- and an old save with no
    // flog key at all is indistinguishable from that, hence backward-safe.
    SaveShip fresh;
    fresh.name = "racer";
    fresh.is_crew = false;
    nlohmann::json freshJ = saveShipToJson(fresh);
    CHECK(!freshJ.contains("flog"));
    SaveShip freshOut = saveShipFromJson(freshJ);
    CHECK(freshOut.flog.started == false);
    CHECK(freshOut.flog.events.empty());

    // Crew carry a journal too (the same shared field).
    SaveShip fcrew;
    fcrew.name = "kerbal";
    fcrew.is_crew = true;
    fcrew.flog.started = true;
    fcrew.flog.start_body = "Kerbin";
    fcrew.flog.last_body = "Kerbin";
    fcrew.flog.events.push_back(FlightEvent{5.0, true, "Kerbin"});
    SaveShip fcOut = saveShipFromJson(saveShipToJson(fcrew));
    CHECK(fcOut.flog.started == true);
    CHECK(fcOut.flog.last_body == "Kerbin");
    CHECK(fcOut.flog.events.size() == 1);

    // A started journal with ZERO events (a vessel placed in no SoI body, or
    // one whose only observe was an empty body) still round-trips: the emit
    // rule keys on `started`, not on events being non-empty.
    SaveShip zship;
    zship.name = "racer";
    zship.is_crew = false;
    zship.flog.started = true;
    zship.flog.start_t = 7.0;
    zship.flog.start_body = "";
    zship.flog.last_body = "";
    nlohmann::json zj = saveShipToJson(zship);
    CHECK(zj.contains("flog"));
    SaveShip zOut = saveShipFromJson(zj);
    CHECK(zOut.flog.started == true);
    CHECK(near(zOut.flog.start_t, 7.0));
    CHECK(zOut.flog.events.empty());

    // A malformed flog degrades to defaults and never throws (the permissive
    // read matches the rest of this file): a non-object flog, a non-array
    // events, and event entries with missing/wrong-typed fields.
    SaveShip flogBad = saveShipFromJson(nlohmann::json::parse(
        R"({"name":"x","is_crew":false,"flog":42})"));
    CHECK(flogBad.flog.started == false);
    CHECK(flogBad.flog.events.empty());
    SaveShip flogBad2 = saveShipFromJson(nlohmann::json::parse(
        R"({"name":"x","is_crew":false,"flog":{"started":true,"events":"nope"}})"));
    CHECK(flogBad2.flog.started == true);
    CHECK(flogBad2.flog.events.empty());
    SaveShip flogBad3 = saveShipFromJson(nlohmann::json::parse(
        R"({"name":"x","is_crew":false,"flog":{"started":true,"events":[{"body":7},{"t":"x","enter":"y","body":"Kerbin"}]}})"));
    CHECK(flogBad3.flog.events.size() == 2);
    if(flogBad3.flog.events.size() == 2) {
        CHECK(flogBad3.flog.events[0].body.empty());   // non-string body -> default
        CHECK(flogBad3.flog.events[1].t == 0.0);        // non-number t -> default
        CHECK(flogBad3.flog.events[1].enter == true);   // non-bool enter -> default (true)
        CHECK(flogBad3.flog.events[1].body == "Kerbin");
    }

    /* A hand-edited save can carry a stage the game cannot use, and the reader used
       to narrow it into a legal one: get<int>() turned "stage": 4294967297 into 1, so
       the ship loaded with that part's thrust impossible to cut and its decoupler
       never firing, and nothing said so. A number that is not a whole count an int can
       hold is now read as the marker, which validateShipParts refuses. Only the read
       is pinned here -- the refusal lives in save.cpp, which this test does not link
       -- so it is the marker's VALUE that has to stay distinguishable. */
    {
        SaveShip wide;
        wide.name = "racer";
        SavePart sp;
        sp.part = "capsule";
        sp.uid = 7;
        sp.id = "capsule.7";
        sp.stage = 3;
        wide.parts.push_back(sp);
        nlohmann::json j = saveShipToJson(wide);
        j["parts"][0]["stage"] = 4294967297;
        CHECK(saveShipFromJson(j).parts[0].stage == kStageOutOfRange);
        j["parts"][0]["stage"] = 2000000000000.0;   // fits a double, not an int
        CHECK(saveShipFromJson(j).parts[0].stage == kStageOutOfRange);
        j["parts"][0]["stage"] = -3000000000;
        CHECK(saveShipFromJson(j).parts[0].stage == kStageOutOfRange);
        j["parts"][0]["stage"] = 2.7;   // a stage number is not a quantity to round
        CHECK(saveShipFromJson(j).parts[0].stage == kStageOutOfRange);
        // The window test is strict at the bottom, so the marker value itself cannot
        // be produced by a number in the file.
        j["parts"][0]["stage"] = -2147483648;
        CHECK(saveShipFromJson(j).parts[0].stage == kStageOutOfRange);
        j["parts"][0]["stage"] = 4;
        CHECK(saveShipFromJson(j).parts[0].stage == 4);
        // A quoted number used to be IGNORED, which left the part at the default
        // stage -- 1, the last one to fire. Presence now commits: refuse the ship.
        j["parts"][0]["stage"] = "4";
        CHECK(saveShipFromJson(j).parts[0].stage == kStageOutOfRange);
        // Absent stays permissive, like every other read in this file.
        j["parts"][0].erase("stage");
        CHECK(saveShipFromJson(j).parts[0].stage == 1);

        // And the sentences the loader says, pinned here because validateShipParts is
        // static in save.cpp. The bound is spelled out, so raising kMaxStage without
        // thinking about the save path makes a noise.
        CHECK(refuseSavedStage(kStageOutOfRange, kMaxStage)
              == "has a \"stage\" that is not a whole number it can store");
        CHECK(refuseSavedStage(0, kMaxStage) == "has \"stage\" 0, outside 1..10000");
        CHECK(refuseSavedStage(1000000, kMaxStage)
              == "has \"stage\" 1000000, outside 1..10000");
        CHECK(refuseSavedStage(1, kMaxStage).empty());
        CHECK(refuseSavedStage(10000, kMaxStage).empty());
    }

    /* #547: the SHIP-total door. One part's capacity is already the catalog's
       business (#530); what nothing added up was the ship, and an infinite
       compound mass is not a refusal -- Bullet's principal-axis solve answers it
       with a NaN inertia tensor and a NaN centre of mass. validateShipParts is
       static in save.cpp, which this test does not link, so pin its two pieces:
       what one saved part weighs, and the sentence the total gets. The summand is
       worth pinning on its own -- it is NOT partLoadMass, because a save names its
       own contents and an old or short list leaves the missing slots empty. */
    {
        const double dry = 900.0;
        const std::vector<double> none;
        CHECK(partSavedMass(dry, none) == 900.0);   // dry: a part with no `fuel`
        std::vector<double> full((size_t)ResourceType::Num, 0.0);
        full[(size_t)ResourceType::Hydrogen] = 100.0;
        full[(size_t)ResourceType::LOX] = 50.0;
        CHECK(partSavedMass(dry, full) == 1050.0);
        /* EC is watt-hours, massless -- the same skip partLoadMass makes, or a
           battery would weigh its charge. */
        full[(size_t)ResourceType::EC] = 1e6;
        CHECK(partSavedMass(dry, full) == 1050.0);
        /* A hand-edited file naming slots past the enum adds nothing and cannot
           read off the end of anything. */
        std::vector<double> extra = full;
        extra.push_back(1e308);
        extra.push_back(1e308);
        CHECK(partSavedMass(dry, extra) == 1050.0);

        // The pair that matters: each part legal on its own, the ship not.
        std::vector<double> huge((size_t)ResourceType::Num, 0.0);
        huge[(size_t)ResourceType::Hydrogen] = 1e308;
        const double one = partSavedMass(1.0, huge);
        CHECK(std::isfinite(one));                   // one such tank still loads
        CHECK(refuseSavedShipMass(one, "t1").empty());
        const double both = one + one;               // 2e308: what the sum becomes
        CHECK(std::isinf(both));
        CHECK(refuseSavedShipMass(both, "t2")
              == "weighs more than the game can store (part 't2' takes the running"
                 " total past it)");
    }

    /* #582: the pose door. The total above can be finite and the hull still not be
       solvable, because calculatePrincipalAxisTransform forms two OTHER sums over the
       same parts -- `centre += pos * mass` per child, then about that centre a tensor
       whose point-mass term weighs a SQUARED offset (btCompoundShape.cpp:213/244).
       Pin what each of the two bounds means and, exactly as #547's test does, that a
       big-but-representable structure still loads: this is not a size limit, it is
       the range of a double. The numbers below are the measured arithmetic, not the
       ticket's guesses: 1e307 kg spaced 2e10 m apart is 1e327 of tensor. */
    {
        const long double kMax = (long double)std::numeric_limits<double>::max();

        /* The ticket's case: two 5e306 kg tanks 2e10 m apart. The mass door lets the
           1e307 kg total through by 18 orders of magnitude, and BOTH of the solve's
           other sums break on it -- 5e316 of pos*mass for the centre, 1e327 of
           tensor. */
        SavedPoseSum far;
        far.add(glm::dvec3(-1e10, 0.0, 0.0), 5e306);
        far.add(glm::dvec3(1e10, 0.0, 0.0), 5e306);
        CHECK(std::isfinite((double)far.total));
        CHECK(refuseSavedShipMass((double)far.total, "tank_2").empty());
        CHECK(far.moment() > kMax);
        CHECK(far.spread() > kMax);
        CHECK(refuseSavedPose(far, "tank_2")
              == "spans more distance than the game can store (part 'tank_2' takes"
                 " the running mass-times-distance sum past it)");

        /* The square, on its own: 1 kg at either end of a 2e155 m spar. The centre
           sum fits (1e155 kg m), the total is 2 kg, and `o.length2()` = 1e310 is
           what stops being a number -- which is the half the centre bound cannot
           see, and the reason the door needs both. */
        SavedPoseSum spar;
        spar.add(glm::dvec3(-1e155, 0.0, 0.0), 1.0);
        spar.add(glm::dvec3(1e155, 0.0, 0.0), 1.0);
        CHECK(spar.moment() < kMax);
        CHECK(spar.spread() > kMax);
        CHECK(!refuseSavedPose(spar, "spar_2").empty());

        // The same 1e307 kg bar 2 m across. 1e307 kg m^2 of tensor fits a double, so
        // the door says nothing -- the half that keeps it from being a size limit.
        SavedPoseSum short_bar;
        short_bar.add(glm::dvec3(-1.0, 0.0, 0.0), 5e306);
        short_bar.add(glm::dvec3(1.0, 0.0, 0.0), 5e306);
        CHECK(short_bar.spread() > 0.99e307L && short_bar.spread() < 1.01e307L);
        CHECK(refuseSavedPose(short_bar, "tank_2").empty());

        /* The centre, on its own: one 1.7e308 kg part standing 10 m off the origin.
           There is no spread to speak of -- its centre IS its position, and the
           parallel-axis form leaves only rounding -- but Bullet multiplies pos * mass
           (1.7e309) before it ever subtracts the centre, so the centre comes back
           inf and every offset taken against it after that. */
        SavedPoseSum heavy;
        heavy.add(glm::dvec3(10.0, 0.0, 0.0), 1.7e308);
        CHECK(heavy.spread() < kMax);
        CHECK(heavy.moment() > kMax);
        CHECK(!refuseSavedPose(heavy, "engine_1").empty());

        // A shipped airframe, for scale: the skiff -- 569 kg, 16.8 m of tip, ~7e3
        // kg m^2 of tensor and ~4e2 kg m of moment against a 1e308 bound.
        SavedPoseSum skiff;
        skiff.add(glm::dvec3(-8.4, 0.0, -1.2), 48.0);
        skiff.add(glm::dvec3(8.4, 0.0, -1.2), 48.0);
        skiff.add(glm::dvec3(0.0, 0.0, 0.0), 473.0);
        CHECK(skiff.spread() > 6e3L && skiff.spread() < 8e3L);
        CHECK(skiff.moment() > 3e2L && skiff.moment() < 5e2L);
        CHECK(refuseSavedPose(skiff, "wing_l").empty());

        // A pose that is not a number lands in the same refusal: NaN compares false
        // against the bound, so it cannot pass the door.
        SavedPoseSum nan;
        nan.add(glm::dvec3(0.0, std::numeric_limits<double>::quiet_NaN(), 0.0), 1000.0);
        CHECK(!refuseSavedPose(nan, "bad_part").empty());
    }

    /* --- a walking kerbal (the ship fields are empty) ---------------------
       A crew entry is a kerbal on its own two feet: a SEATED person is not a
       fleet entry at all, but a `seats` element of their capsule's part entry
       (SavePart). A crew entry always has a pose -- it is a vehicle. */
    SaveShip crew;
    crew.name = "kerbal";
    crew.defPath = "./res/ships/kerbal.json";
    crew.is_crew = true;
    nlohmann::json crewJ = saveShipToJson(crew);
    CHECK(crewJ.contains("pose"));   // no seat to inherit a pose from
    SaveShip crewOut = saveShipFromJson(crewJ);
    CHECK(crewOut.is_crew == true);
    CHECK(crewOut.name == "kerbal");
    CHECK(crewOut.parts.empty());   // the ship fields are not written for a crew

    // phase 4.1: the suit tank contents round-trip (a kerbal that burned some
    // EVA propellant does not get a free re-seed on load)
    SaveShip crewFuel;
    crewFuel.name = "kerbal";
    crewFuel.defPath = "./res/ships/kerbal.json";
    crewFuel.is_crew = true;
    // 8.5 kg of hydrazine (was 10.0 full) -- the rest are 0
    crewFuel.suit_fuel.push_back(0.0);   // Hydrogen
    crewFuel.suit_fuel.push_back(0.0);   // LOX
    crewFuel.suit_fuel.push_back(0.0);   // EC
    crewFuel.suit_fuel.push_back(0.0);   // Oxygen
    crewFuel.suit_fuel.push_back(0.0);   // Water
    crewFuel.suit_fuel.push_back(0.0);   // Food
    crewFuel.suit_fuel.push_back(8.5);   // Hydrazine
    crewFuel.suit_fuel.push_back(0.0);   // JetFuel
    SaveShip crewFuelOut = saveShipFromJson(saveShipToJson(crewFuel));
    CHECK(crewFuelOut.suit_fuel.size() == 8);
    CHECK(near(crewFuelOut.suit_fuel[6], 8.5));   // Hydrazine
    CHECK(crewFuelOut.suit_fuel[0] == 0.0);       // Hydrogen
    /* #379: the tank vector is double all the way to the part (make_part
       copies it into the double store), so a quantity a float cannot hold must
       survive the save. Half a float ULP at 12 kWh is one substep of charge:
       a load that rounds it away quietly refunds part of a burn. */
    SaveShip fineFuel = crewFuel;
    fineFuel.suit_fuel[2] = 11999.99965;   // EC; float would read 12000.0
    SaveShip fineFuelOut = saveShipFromJson(saveShipToJson(fineFuel));
    CHECK(fineFuelOut.suit_fuel[2] == 11999.99965);
    // an absent suit_fuel (a save that predates the field) stays empty
    SaveShip crewOld;
    crewOld.name = "kerbal";
    crewOld.defPath = "./res/ships/kerbal.json";
    crewOld.is_crew = true;
    SaveShip crewOldOut = saveShipFromJson(saveShipToJson(crewOld));
    CHECK(crewOldOut.suit_fuel.empty());

    /* #238: the QE yaw offset. It is accumulated state the space attitude law
       chases every substep, so a load that drops it slews the suit back to
       camera-facing even though the pose round-tripped. */
    SaveShip crewYaw;
    crewYaw.name = "kerbal";
    crewYaw.defPath = "./res/ships/kerbal.json";
    crewYaw.is_crew = true;
    crewYaw.view_yaw = 3.025;
    CHECK(near(saveShipFromJson(saveShipToJson(crewYaw)).view_yaw, 3.025));
    // A save that predates the field (or names it with junk) stays 0 = the
    // camera-facing default, rather than reading past the end of the object.
    CHECK(saveShipFromJson(nlohmann::json::parse(
              R"({"name":"kerbal","is_crew":true})")).view_yaw == 0.0);
    CHECK(saveShipFromJson(nlohmann::json::parse(
              R"({"name":"kerbal","is_crew":true,"view_yaw":"nope"})")).view_yaw == 0.0);
    // The field is crew-only: a ship must not pick up a stray key.
    SaveShip yawShip;
    yawShip.name = "racer";
    yawShip.is_crew = false;
    CHECK(!saveShipToJson(yawShip).contains("view_yaw"));
    CHECK(saveShipFromJson(saveShipToJson(yawShip)).view_yaw == 0.0);

    // --- science: experiments on a suit + on a part, and the meta score ----
    {
        Experiment e1;
        e1.type = "observation";
        e1.body = "Mun";
        e1.situation = SciSituation::LowOrbit;
        e1.biome = "midlands";
        Experiment e2;
        e2.type = "observation";
        e2.body = "Mun";
        e2.situation = SciSituation::HighOrbit;
        e2.biome = "midlands";
        Experiment e3;
        e3.type = "observation";
        e3.body = "Mun";
        e3.situation = SciSituation::FlyingLow;
        e3.biome = "midlands";
        Experiment e4;
        e4.type = "observation";
        e4.body = "Mun";
        e4.situation = SciSituation::FlyingHigh;
        e4.biome = "midlands";

        SaveShip crewSci;
        crewSci.name = "kerbal";
        crewSci.is_crew = true;
        crewSci.suit_experiments.push_back(e1);
        crewSci.suit_experiments.push_back(e2);
        crewSci.suit_experiments.push_back(e3);
        crewSci.suit_experiments.push_back(e4);
        SaveShip crewSciOut = saveShipFromJson(saveShipToJson(crewSci));
        CHECK(crewSciOut.suit_experiments.size() == 4);
        if(crewSciOut.suit_experiments.size() == 4) {
            CHECK(crewSciOut.suit_experiments[0] == e1);
            CHECK(crewSciOut.suit_experiments[1] == e2);
            CHECK(crewSciOut.suit_experiments[2] == e3);
            CHECK(crewSciOut.suit_experiments[3] == e4);
            CHECK(crewSciOut.suit_experiments[0].situation == SciSituation::LowOrbit);
            CHECK(crewSciOut.suit_experiments[1].situation == SciSituation::HighOrbit);
            CHECK(crewSciOut.suit_experiments[2].situation == SciSituation::FlyingLow);
            CHECK(crewSciOut.suit_experiments[3].situation == SciSituation::FlyingHigh);
        }

        // an absent suit_experiments (pre-science save) stays empty
        CHECK(saveShipFromJson(saveShipToJson(crewOld)).suit_experiments.empty());

        // a part's own experiment list (future instrument parts)
        SavePart p;
        p.part = "capsule";
        p.uid = 301;
        p.id = "capsule_1";
        p.experiments.push_back(e1);
        SavePart pOut = savePartFromJson(savePartToJson(p));
        CHECK(pOut.experiments.size() == 1);
        if(pOut.experiments.size() == 1) { CHECK(pOut.experiments[0] == e1); }
        CHECK(savePartFromJson(savePartToJson(SavePart{})).experiments.empty());

        /* The reading an instrument took (#665). == cannot see it (the reading is
           not part of the key), so the checks above are blind to it: check the
           fields themselves, plus the ways a save says "no reading" -- an absent
           key (a pre-#665 save) and an unreadable array. */
        Experiment baro;
        baro.type = "barometer";
        baro.body = "Kerbin";
        baro.situation = SciSituation::FlyingLow;
        baro.biome = "lowlands";
        baro.meas.has = true;
        baro.meas.pressure = 12345.5;
        baro.meas.temperature = 251.4;
        baro.meas.alt_asl = -5.0;
        baro.meas.lon = 6.0;
        baro.meas.lat = -1.5;
        SavePart bp;
        bp.part = "barometer";
        bp.uid = 302;
        bp.id = "barometer_1";
        bp.experiments.push_back(baro);
        SavePart bpOut = savePartFromJson(savePartToJson(bp));
        CHECK(bpOut.experiments.size() == 1);
        if(bpOut.experiments.size() == 1) {
            const Measurement &m = bpOut.experiments[0].meas;
            CHECK(m.has);
            CHECK(m.pressure == 12345.5);
            CHECK(m.temperature == 251.4);
            CHECK(m.alt_asl == -5.0);
            CHECK(m.lon == 6.0);
            CHECK(m.lat == -1.5);
            CHECK(bpOut.experiments[0] == baro);
        }
        // Vacuum is a reading of zero, never an absence of one.
        Experiment vacuum = baro;
        vacuum.meas.pressure = 0.0;
        vacuum.meas.temperature = 0.0;
        bp.experiments[0] = vacuum;
        SavePart vOut = savePartFromJson(savePartToJson(bp));
        CHECK(vOut.experiments.size() == 1);
        CHECK(vOut.experiments.size() == 1 && vOut.experiments[0].meas.has);
        CHECK(vOut.experiments.size() == 1 && vOut.experiments[0].meas.lon == 6.0);
        // A finding with no reading writes no key and reads back as none.
        bp.experiments[0] = e1;
        SavePart bare = savePartFromJson(savePartToJson(bp));
        CHECK(bare.experiments.size() == 1);
        CHECK(bare.experiments.size() == 1 && !bare.experiments[0].meas.has);
        // Half a measurement is not a measurement: short or non-numeric arrays
        // read as "no reading" rather than a partly-filled one.
        nlohmann::json shortj = savePartToJson(bp);
        shortj["experiments"][0]["meas"] = nlohmann::json::array({1.0, 2.0});
        SavePart shortOut = savePartFromJson(shortj);
        CHECK(shortOut.experiments.size() == 1
              && !shortOut.experiments[0].meas.has);
        nlohmann::json junkj = savePartToJson(bp);
        junkj["experiments"][0]["meas"] =
            nlohmann::json::array({1.0, 2.0, 3.0, 4.0, "x"});
        SavePart junkOut = savePartFromJson(junkj);
        CHECK(junkOut.experiments.size() == 1 && !junkOut.experiments[0].meas.has);
    }

    // phase 4.6: nested inventory round-trip (a container holding items,
    // one of which holds a third -- depth-first serialization)
    {
        SavePart container;
        container.part = "cargo";
        container.uid = 201;
        container.id = "cargo_1";
        container.fuel = std::vector<double>(8, 0.0);

        // item 1: a mono tank (directly in the container)
        SavePart item1;
        item1.part = "mono_tank_r1";
        item1.uid = 202;
        item1.id = "mono_1";
        item1.fuel = std::vector<double>(8, 0.0);
        item1.fuel[(int)ResourceType::Hydrazine] = 42.5;
        container.inventory.push_back(item1);

        // item 2: a kerbal suit (directly in the container), holding item 3
        SavePart item2;
        item2.part = "kerbal";
        item2.uid = 203;
        item2.id = "suit_1";
        item2.fuel = std::vector<double>(8, 0.0);
        item2.fuel[(int)ResourceType::Hydrazine] = 3.0;
        // item 3: a small part nested inside item2
        SavePart item3;
        item3.part = "cargo";
        item3.uid = 204;
        item3.id = "nested_cargo_1";
        item3.fuel = std::vector<double>(8, 0.0);
        item2.inventory.push_back(item3);
        container.inventory.push_back(item2);

        SavePart containerOut = savePartFromJson(savePartToJson(container));
        CHECK(containerOut.inventory.size() == 2);
        CHECK(containerOut.inventory[0].part == "mono_tank_r1");
        CHECK(containerOut.inventory[0].fuel[(int)ResourceType::Hydrazine] == 42.5);
        CHECK(containerOut.inventory[1].part == "kerbal");
        CHECK(containerOut.inventory[1].inventory.size() == 1);
        CHECK(containerOut.inventory[1].inventory[0].part == "cargo");
        CHECK(containerOut.inventory[1].inventory[0].uid == 204);

        // an absent inventory (a save that predates the field) stays empty
        SavePart noInv;
        noInv.part = "cargo";
        noInv.uid = 205;
        noInv.fuel = std::vector<double>(8, 0.0);
        SavePart noInvOut = savePartFromJson(savePartToJson(noInv));
        CHECK(noInvOut.inventory.empty());
    }

    /* Seat occupants ride INSIDE the capsule's part entry, in their own array
       rather than `inventory`: a person is not cargo, so the loader never has to
       route one by part type. Identity is the roster id, or a name for an
       occupant the roster has no entry for. */
    {
        SavePart cap;
        cap.part = "capsule";
        cap.uid = 401;
        cap.id = "capsule_1";
        cap.fuel = std::vector<double>(8, 0.0);

        SavePart ash;
        ash.part = "kerbal";
        ash.uid = 402;
        ash.id = "kerbal_1";
        ash.fuel = std::vector<double>(8, 0.0);
        ash.fuel[(int)ResourceType::Hydrazine] = 6.25;
        ash.seat_profile = 1;
        // what the person carries stays in the suit's own inventory
        SavePart pocket;
        pocket.part = "mono_tank_r1";
        pocket.uid = 404;
        pocket.fuel = std::vector<double>(8, 0.0);
        ash.inventory.push_back(pocket);
        cap.seats.push_back(ash);

        /* A seat naming no roster entry round-trips as 0. Parsing is shape-only;
           refusing that id is the loader's job (refuseUnknownRosterId). There is
           no name key to carry a spelling any more -- the roster owns it (#394). */
        SavePart unprofiled;
        unprofiled.part = "kerbal";
        unprofiled.uid = 403;
        cap.seats.push_back(unprofiled);

        nlohmann::json capJ = savePartToJson(cap);
        CHECK(capJ.contains("seats"));
        // The capsule is not itself a seat: no identity keys on it.
        CHECK(!capJ.contains("seat_profile"));
        CHECK(!capJ.contains("seat_name"));
        CHECK(!capJ["seats"][0].contains("seat_name"));
        SavePart capOut = savePartFromJson(capJ);
        CHECK(capOut.seats.size() == 2);
        if(capOut.seats.size() == 2) {
            CHECK(capOut.seats[0].part == "kerbal");
            CHECK(capOut.seats[0].uid == 402);
            CHECK(capOut.seats[0].seat_profile == 1);
            CHECK(near(capOut.seats[0].fuel[(int)ResourceType::Hydrazine], 6.25));
            CHECK(capOut.seats[0].inventory.size() == 1);
            if(!capOut.seats[0].inventory.empty()) {
                CHECK(capOut.seats[0].inventory[0].uid == 404);
            }
            CHECK(capOut.seats[1].seat_profile == 0);
        }
        // A part with no seats writes no `seats` key at all.
        CHECK(!savePartToJson(SavePart{}).contains("seats"));
        CHECK(savePartFromJson(savePartToJson(SavePart{})).seats.empty());
        /* A `seats` array at the TOP level of a ship file belongs to nothing:
           seats live inside a capsule's PART entry, and a crew entry has no
           parts at all. Parsing is the only layer that still sees the key -- the
           builders get a SaveShip, where a discarded array is a vanished person
           -- so this one unknown key refuses instead of being ignored. */
        bool topSeats = false;
        try {
            saveShipFromJson(nlohmann::json::parse(
                R"({"name":"racer","seats":[{"part":"kerbal","uid":9}]})"));
        } catch(const std::runtime_error &) { topSeats = true; }
        CHECK(topSeats);
        /* The same array in the right place is not a refusal: this is what the
           writer produces, so the guard must not bite it. */
        CHECK(saveShipFromJson(nlohmann::json::parse(R"({
                 "name":"racer","parts":[{"part":"capsule","uid":1,
                   "seats":[{"part":"kerbal","uid":2}]}]})")).parts.size() == 1);
    }

    // phase 4.6: the SUIT inventory round-trips on the crew ship (the pocket
    // items a kerbal carries free), alongside the suit's own fuel
    {
        SaveShip crewInv;
        crewInv.name = "kerbal";
        crewInv.defPath = "./res/ships/kerbal.json";
        crewInv.is_crew = true;
        for(int r = 0; r < 8; r++) {
            crewInv.suit_fuel.push_back(r == (int)ResourceType::Hydrazine ? 8.5 : 0.0);
        }
        SavePart pocket;
        pocket.part = "mono_tank_r1";
        pocket.uid = 301;
        pocket.id = "pocket_tank_1";
        pocket.fuel = std::vector<double>(8, 0.0);
        pocket.fuel[(int)ResourceType::Hydrazine] = 78.54;
        // and a nested item, depth-first like a ship part's inventory
        SavePart nested;
        nested.part = "cargo";
        nested.uid = 302;
        nested.id = "pocket_cargo_1";
        nested.fuel = std::vector<double>(8, 0.0);
        pocket.inventory.push_back(nested);
        crewInv.suit_inventory.push_back(pocket);

        SaveShip crewInvOut = saveShipFromJson(saveShipToJson(crewInv));
        CHECK(crewInvOut.suit_inventory.size() == 1);
        if(crewInvOut.suit_inventory.size() == 1) {
            CHECK(crewInvOut.suit_inventory[0].part == "mono_tank_r1");
            CHECK(crewInvOut.suit_inventory[0].uid == 301);
            CHECK(near(crewInvOut.suit_inventory[0].fuel[(int)ResourceType::Hydrazine],
                       78.54));
            CHECK(crewInvOut.suit_inventory[0].inventory.size() == 1);
            if(crewInvOut.suit_inventory[0].inventory.size() == 1) {
                CHECK(crewInvOut.suit_inventory[0].inventory[0].uid == 302);
            }
        }
        CHECK(crewInvOut.suit_fuel.size() == 8);
        CHECK(near(crewInvOut.suit_fuel[6], 8.5));   // the suit's own fuel

        // a crew save without the field (predates it) stays empty
        SaveShip crewNoInv;
        crewNoInv.name = "kerbal";
        crewNoInv.defPath = "./res/ships/kerbal.json";
        crewNoInv.is_crew = true;
        SaveShip crewNoInvOut = saveShipFromJson(saveShipToJson(crewNoInv));
        CHECK(crewNoInvOut.suit_inventory.empty());
    }

    // a walking (EVA) kerbal carries its pose (the load restores it)
    SaveShip eva;
    eva.name = "kerbal";
    eva.defPath = "./res/ships/kerbal.json";
    eva.is_crew = true;
    eva.pose.body = "Duna";
    eva.pose.rotating = true;
    eva.pose.pos = glm::dvec3(2500.0, -32000.0, 1500.0);
    eva.pose.rot = glm::dmat3(
        0.999, 0.0, 0.043,
        0.0, 1.0, 0.0,
        -0.043, 0.0, 0.999);
    eva.pose.vel = glm::dvec3(1.5, -2.25, 0.75);
    eva.pose.angvel = glm::dvec3(0.01, -0.02, 0.03);
    eva.onRails = true;   // coasting on the rails (the load re-parks it)
    SaveShip evaOut = saveShipFromJson(saveShipToJson(eva));
    CHECK(evaOut.is_crew == true);
    CHECK(evaOut.defPath == "./res/ships/kerbal.json");
    CHECK(evaOut.pose.body == "Duna");
    CHECK(evaOut.pose.rotating == true);
    CHECK(vnear(evaOut.pose.pos, eva.pose.pos));
    CHECK(mnear(evaOut.pose.rot, eva.pose.rot));
    CHECK(vnear(evaOut.pose.vel, eva.pose.vel));
    CHECK(vnear(evaOut.pose.angvel, eva.pose.angvel));
    CHECK(evaOut.onRails == true);

    // --- the meta ----------------------------------------------------------
    SaveMeta meta;
    // format left at its default: saveMetaFromJson REFUSES another format, and
    // the format checks below cover that with kSaveFormat +/- 1.
    meta.saved_at = "2026-09-16T06:21:44";
    meta.system = "res/systems/ksp_system.json";
    meta.parts = "res/data/parts.json";
    meta.time = 4.459999999999993;
    meta.time_accel = 1;
    meta.active_ship = "v0";   // a SAVE SLUG, not a display name (#266)
    meta.exhaust_scale = 2.5f;
    /* 0 on purpose: the hull-lift scale's low end is a real setting (wings-only), so the
       round trip has to prove zero survives the write instead of reading back as 1. */
    meta.hull_lift_scale = 0.0f;
    /* #1553: both on, because on is the interesting case -- a default-false pair that
       never gets written would round-trip true against a reader that ignores the keys. */
    meta.impact_damage = true;
    meta.impact_destroy = true;
    meta.science_score = 7;
    // A touched Guidance ask: non-default in every field, so it must be written.
    meta.ascent_ask = AscentAsk{ 80e3, 150e3, true, 28.0 };
    // Three banks of the same key (the append-only log), each with provenance.
    Experiment e3;
    e3.body = "Mun";
    e3.situation = SciSituation::HighOrbit;
    e3.biome = "mountains";
    e3.ran_at = 123.0;
    e3.recovered_at = 456.0;
    e3.kerbal = "Jebediah";
    e3.ship = "racer";
    meta.recovered.push_back(e3);
    meta.recovered.push_back(e3);
    meta.recovered.push_back(e3);
    meta.ships.push_back("v0");
    meta.ships.push_back("v1");
    SaveMeta metaOut = saveMetaFromJson(saveMetaToJson(meta));
    CHECK(metaOut.format == meta.format);
    CHECK(metaOut.saved_at == meta.saved_at);
    CHECK(metaOut.system == meta.system);
    CHECK(metaOut.parts == meta.parts);
    CHECK(near(metaOut.time, meta.time));
    CHECK(metaOut.time_accel == meta.time_accel);
    CHECK(metaOut.active_ship == meta.active_ship);
    CHECK(metaOut.active_ship_recorded == true);   // this build always records
    CHECK(near(metaOut.exhaust_scale, meta.exhaust_scale));
    CHECK(metaOut.hull_lift_scale == 0.0f);   // 0 is a setting, not a missing value
    CHECK(metaOut.impact_damage == true);     // #1553
    CHECK(metaOut.impact_destroy == true);
    /* A save that predates #1553 has neither key, and reads as both off -- the game
       that save actually played. A non-boolean (a hand-edited 1) reads as off too:
       these are permissions to break things, so nothing but literal true enables them. */
    {
        const nlohmann::json old = nlohmann::json::parse(
            "{\"format\":" + std::to_string(kSaveFormat) + ","
            "\"system\":\"res/systems/ksp_system.json\","
            "\"impact_damage\":1,\"impact_destroy\":\"yes\"}");
        const SaveMeta oldOut = saveMetaFromJson(old);
        CHECK(oldOut.impact_damage == false);
        CHECK(oldOut.impact_destroy == false);
    }
    CHECK(metaOut.science_score == 7);
    /* The ask is four fields, and the defaulted == is how the save decides whether
       to write them, so == is also the honest round-trip claim (#612 stage 2). */
    CHECK(metaOut.ascent_ask == meta.ascent_ask);
    /* Pin the FILE contract too, not just the struct: the hand-authored e2e
       fixture (e2e/fixtures/save_racer_ask) spells these four key names, and the
       aggregate literal above is easy to swap by eye -- AscentTarget next door
       declares apo_asl BEFORE peri_asl (guidance.h), AscentAsk the other way. */
    {
        const nlohmann::json touched = saveMetaToJson(meta);
        const nlohmann::json &aj = touched["ascent_ask"];
        CHECK(aj.size() == 4);
        CHECK(near(aj["peri_asl"].get<double>(), 80e3));
        CHECK(near(aj["apo_asl"].get<double>(), 150e3));
        CHECK(aj["ask_inc"].get<bool>() == true);
        CHECK(near(aj["inc_deg"].get<double>(), 28.0));
    }
    CHECK(metaOut.recovered.size() == 3);   // the log round-trips as 3 entries
    for(const Experiment &x : metaOut.recovered) {
        CHECK(x == e3);                     // key-only ==
        CHECK(x.kerbal == "Jebediah");      // provenance survives the round-trip
        CHECK(x.ship == "racer");
        CHECK(x.ran_at == 123.0);
        CHECK(x.recovered_at == 456.0);
    }
    CHECK(metaOut.ships.size() == 2);
    CHECK(metaOut.ships[0] == "v0");
    CHECK(metaOut.ships[1] == "v1");

    // --- recovered: permissive load (bare -> 1; count:0 -> 1; count:3 -> 3)
    {
        // A pre-v2 save: a plain experiment object, no "count" at all.
        nlohmann::json preV2 = nlohmann::json::array();
        nlohmann::json entry;
        entry["type"] = "observation";
        entry["body"] = "Mun";
        entry["situation"] = "high_orbit";
        entry["biome"] = "mountains";
        preV2.push_back(entry);
        auto preOut = recoveredListFromJson(preV2);
        CHECK(preOut.size() == 1);
        if(preOut.size() == 1) {
            CHECK(preOut[0].body == "Mun");
            CHECK(preOut[0].situation == SciSituation::HighOrbit);
            CHECK(preOut[0].kerbal.empty());   // pre-v2 entry: no provenance
        }

        // A hand-edited / corrupt "count" degrades to one entry.
        nlohmann::json zeroCount = nlohmann::json::array();
        nlohmann::json z;
        z["type"] = "observation";
        z["body"] = "Mun";
        z["situation"] = "low_orbit";
        z["biome"] = "midlands";
        z["count"] = 0;
        zeroCount.push_back(z);
        CHECK(recoveredListFromJson(zeroCount).size() == 1);   // clamps to 1

        // A "count":3 entry (the first/last-era shape) expands to 3 entries.
        nlohmann::json c3 = nlohmann::json::array();
        nlohmann::json t;
        t["type"] = "observation";
        t["body"] = "Kerbin";
        t["situation"] = "low_orbit";
        t["biome"] = "midlands";
        t["count"] = 3;
        c3.push_back(t);
        CHECK(recoveredListFromJson(c3).size() == 3);   // count 3 -> three

        // Non-object entries are skipped; a non-array degrades to empty.
        nlohmann::json junk = nlohmann::json::array();
        junk.push_back("not an object");
        junk.push_back(42);
        CHECK(recoveredListFromJson(junk).empty());
        CHECK(recoveredListFromJson(nlohmann::json("nope")).empty());
    }

    // --- permissive reads: an empty / partial document never crashes -------
    SaveMeta emptyMeta = saveMetaFromJson(nlohmann::json::object());
    CHECK(emptyMeta.format == kSaveFormat);   // the defaults survive
    CHECK(emptyMeta.ships.empty());
    CHECK(emptyMeta.active_ship.empty());
    CHECK(near(emptyMeta.exhaust_scale, 1.0));  // missing -> the 1.0 default
    CHECK(near(emptyMeta.hull_lift_scale, 1.0));  // a pre-opt-in save lifts as authored
    CHECK(emptyMeta.science_score == 0);
    CHECK(emptyMeta.recovered.empty());
    // a save that predates the Guidance window loads the default ask
    CHECK(emptyMeta.ascent_ask == AscentAsk());
    // ...and an untouched ask writes no key at all, so the file stays small
    CHECK(!saveMetaToJson(SaveMeta()).contains("ascent_ask"));

    /* ...except "format": a save from ANOTHER format is refused, not
       half-parsed into defaults. Every other read defaults silently, so a
       renamed key would load as a fleet of zeroed poses (a missing "pos"
       parks the ship at the body centre) and the load would report success. */
    auto format_refused = [](const nlohmann::json &j) {
        try { saveMetaFromJson(j); }
        catch(const std::runtime_error &) { return true; }
        return false;
    };
    nlohmann::json future = nlohmann::json::object();
    future["format"] = kSaveFormat + 1;
    CHECK(format_refused(future));
    // a save from an OLDER format too -- the gate is equality, not "newer"
    nlohmann::json past = nlohmann::json::object();
    past["format"] = kSaveFormat - 1;
    CHECK(format_refused(past));
    // a format that is present but not an integer is a header this build
    // cannot read: "99"/null/true must not load, and 1.5 must not truncate
    // its way into the accepted range
    const nlohmann::json weird[] = {std::string("99"), nullptr, true, 1.5};
    for(const nlohmann::json &w : weird) {
        nlohmann::json j = nlohmann::json::object();
        j["format"] = w;
        CHECK(format_refused(j));
    }
    // the format this build writes is the one it reads
    CHECK(saveMetaToJson(SaveMeta()).at("format").get<int>() == kSaveFormat);

    /* SHAPE refusals. A document that is not an object has no keys, so the
       permissive reads turn it into a legal empty career: json::contains is false
       for an array or a null, "format" looks merely ABSENT (= this format), and
       the load reports success with no fleet, no cast and the clock at 0. What
       makes it destructive is what happens next -- a Save-as into that slot sweeps
       the now-orphan ships/ files, so the career is gone. A collection key of the
       wrong type is the same failure one level down: "ships": "v0" is not an
       empty fleet, and a junk roster/pool entry is not a member to skip. */
    auto meta_refused = [](const nlohmann::json &j) {
        try { saveMetaFromJson(j); }
        catch(const std::runtime_error &) { return true; }
        return false;
    };
    CHECK(meta_refused(nlohmann::json()));            // the file held "null"
    CHECK(meta_refused(nlohmann::json::array()));     // the file held "[]"
    CHECK(meta_refused(nlohmann::json("a save")));    // prose, not JSON
    // an empty OBJECT is still the permissive case: absent keys, not wrong ones
    CHECK(!meta_refused(nlohmann::json::object()));
    {
        const nlohmann::json shapes[] = {std::string("v0"), 42, nlohmann::json::object()};
        for(const nlohmann::json &shape : shapes) {
            for(const char *key : {"ships", "roster", "crew_pool", "recovered"}) {
                nlohmann::json j = nlohmann::json::object();
                j[key] = shape;
                CHECK(meta_refused(j));
            }
        }
        // a member that is not an object is a thing the save recorded and lost
        nlohmann::json jr = nlohmann::json::object();
        jr["roster"] = nlohmann::json::array();
        jr["roster"].push_back(7);
        CHECK(meta_refused(jr));
        nlohmann::json jp = nlohmann::json::object();
        jp["crew_pool"] = nlohmann::json::array();
        jp["crew_pool"].push_back("suit");
        CHECK(meta_refused(jp));
    }
    /* A ship file of the wrong shape reads as a ship with no parts, and the
       loader then places a compound body that was never built (the load
       segfaults before it can say anything). Refuse the document. */
    auto ship_refused = [](const nlohmann::json &j) {
        try { saveShipFromJson(j); }
        catch(const std::runtime_error &) { return true; }
        return false;
    };
    CHECK(ship_refused(nlohmann::json::array()));     // the file held "[]"
    CHECK(ship_refused(nlohmann::json()));            // the file held "null"
    {
        nlohmann::json bp = saveShipToJson(ship);
        bp["parts"] = "capsule";
        CHECK(ship_refused(bp));
        nlohmann::json je = saveShipToJson(ship);
        je["parts"].push_back(3);   // an entry that is not a part
        CHECK(ship_refused(je));
    }

    /* A slug is both a filename (ships/<slug>.json) and the key every
       cross-vehicle reference uses, so a hand-edited ships list gets two
       guards: it must not escape the save directory, and one key must not be
       claimed twice -- the second is the ambiguous-reference bug (#266)
       arriving from the other direction. */
    auto ships_refused = [](const std::vector<std::string> &list) {
        nlohmann::json j = nlohmann::json::object();
        j["ships"] = list;
        try { saveMetaFromJson(j); }
        catch(const std::runtime_error &) { return true; }
        return false;
    };
    CHECK(ships_refused({"v0", "v0"}));        // two vehicles, one key
    CHECK(ships_refused({"../escape"}));       // out of the save directory
    CHECK(ships_refused({"a/b"}));
    CHECK(ships_refused({""}));                // would read ships/.json
    CHECK(ships_refused({".."}));
    /* Control characters: readJsonFile hands path.c_str() to ifstream, so a NUL
       truncates the path and the ".json" suffix with it -- the failure lands as
       a misleading "cannot open", and the two keys alias one file. */
    CHECK(ships_refused({"v0", std::string("v0\0x", 4)}));
    CHECK(ships_refused({"v0\n"}));
    CHECK(!ships_refused({"v0", "v1", "capsule-7"}));   // ordinary keys pass

    /* "active_ship" has three states and the file says which one it is (#270):
       a slug, "" (a fleet with nothing flown), or no key at all. Only the third
       is unrecorded, and it is the only one the loader may "recover" by picking
       a vessel for the player. */
    {
        nlohmann::json j = nlohmann::json::object();
        j["ships"] = {"v0", "v1"};
        CHECK(saveMetaFromJson(j).active_ship_recorded == false);   // no key
        j["active_ship"] = "";
        const SaveMeta none = saveMetaFromJson(j);
        CHECK(none.active_ship_recorded == true);
        CHECK(none.active_ship.empty());        // a deliberate "nothing is flown"
        j["active_ship"] = "v1";
        CHECK(saveMetaFromJson(j).active_ship == "v1");
    }
    /* A recorded slug the "ships" list lacks refuses rather than flying a
       DIFFERENT vessel, and so does a recorded value of the wrong type: "" is a
       meaning this build writes on purpose, so "active_ship": 42 must not
       degrade into it. */
    auto active_refused = [](const nlohmann::json &val) {
        nlohmann::json j = nlohmann::json::object();
        j["ships"] = {"v0", "v1"};
        j["active_ship"] = val;
        try { saveMetaFromJson(j); } catch(const std::runtime_error &) { return true; }
        return false;
    };
    CHECK(active_refused("v9"));
    CHECK(active_refused(42));
    CHECK(active_refused(nullptr));
    CHECK(!active_refused(""));        // the deliberate "nothing is flown"
    CHECK(!active_refused("v0"));
    // this build always records, so what it writes always reads back recorded
    CHECK(saveMetaFromJson(saveMetaToJson(SaveMeta())).active_ship_recorded == true);

    /* A non-string entry is not a vehicle to skip: skipping drops a ship file
       and the load reports success with a smaller fleet. */
    {
        nlohmann::json j = nlohmann::json::object();
        j["ships"] = nlohmann::json::array();
        j["ships"].push_back("v0");
        j["ships"].push_back(5);
        bool threw = false;
        try { saveMetaFromJson(j); } catch(const std::runtime_error &) { threw = true; }
        CHECK(threw);
    }

    // a hand-edited scale is clamped to the CLI range (0.5-5)
    nlohmann::json wild = nlohmann::json::object();
    wild["exhaust_scale"] = 100.0;
    CHECK(near(saveMetaFromJson(wild).exhaust_scale, 5.0));
    wild["exhaust_scale"] = 0.0;
    CHECK(near(saveMetaFromJson(wild).exhaust_scale, 0.5));

    /* The hull-lift scale clamps in the same shape with a DIFFERENT low end, and that
       difference is the knob: 0 here is the wings-only setting it exists to offer, so a
       hand-edited 0 survives instead of being nudged up (above, a 0 would silently
       multiply every engine by nothing). The top is 3.0, the same bound shipdef.cpp puts
       on a def's own body_lift -- which bounds the multiplier, not the product: 3.0 x a
       3.0 anchor bills 9.0, further out than the catalogue would author. That is the
       difficulty's reach, stated here so nobody reads the cap as a content guarantee.
       And a value that is not a number at all falls back to 1.0, as authored: a
       hand-edited NaN must not switch the hull's lift off. */
    nlohmann::json hullScale = nlohmann::json::object();
    hullScale["hull_lift_scale"] = -2.0;
    CHECK(near(saveMetaFromJson(hullScale).hull_lift_scale, 0.0));
    hullScale["hull_lift_scale"] = 9.0;
    CHECK(near(saveMetaFromJson(hullScale).hull_lift_scale, 3.0));
    hullScale["hull_lift_scale"] = 0.0;
    CHECK(near(saveMetaFromJson(hullScale).hull_lift_scale, 0.0));
    hullScale["hull_lift_scale"] = std::nanf("");
    CHECK(near(saveMetaFromJson(hullScale).hull_lift_scale, 1.0));

    // a hand-edited negative score degrades to the >=0 floor
    nlohmann::json negScore = nlohmann::json::object();
    negScore["science_score"] = -50;
    CHECK(saveMetaFromJson(negScore).science_score == 0);

    /* The ask: wrong types keep the defaults, and an out-of-range inclination
       clamps. The inclination is the one field clamped here because a player
       who never opens the window still feeds it straight to the law; the
       apsides are left alone -- the Guidance window's arm-time guards own them
       (peri > 0, apo >= peri, ask inside the SoI), each written so NaN fails
       closed (#612 stage 2). */
    {
        nlohmann::json junk = nlohmann::json::object();
        junk["ascent_ask"] = 5;   // not an object at all
        CHECK(saveMetaFromJson(junk).ascent_ask == AscentAsk());

        nlohmann::json wrong = nlohmann::json::object();
        wrong["ascent_ask"] = {{"peri_asl", "high"}, {"apo_asl", nullptr},
                               {"ask_inc", "yes"},   {"inc_deg", nlohmann::json::array()}};
        CHECK(saveMetaFromJson(wrong).ascent_ask == AscentAsk());

        nlohmann::json wildInc = nlohmann::json::object();
        wildInc["ascent_ask"] = {{"peri_asl", 200e3}, {"apo_asl", 200e3},
                                 {"ask_inc", true},   {"inc_deg", 500.0}};
        SaveMeta hi = saveMetaFromJson(wildInc);
        CHECK(hi.ascent_ask.ask_inc == true);
        CHECK(near(hi.ascent_ask.peri_asl, 200e3));
        CHECK(near(hi.ascent_ask.apo_asl, 200e3));
        CHECK(near(hi.ascent_ask.inc_deg, 180.0));
        wildInc["ascent_ask"]["inc_deg"] = -20.0;
        CHECK(near(saveMetaFromJson(wildInc).ascent_ask.inc_deg, 0.0));

        /* ...and the apsides pass through, absurd values and all. Pinned because
           that is a decision, not an oversight: the arm-time guards refuse them at
           Go, and a "safety" clamp here would silently rewrite a player's ask into
           a different mission. */
        nlohmann::json silly = nlohmann::json::object();
        silly["ascent_ask"] = {{"peri_asl", -5.0}, {"apo_asl", 1e300}};
        SaveMeta passthru = saveMetaFromJson(silly);
        CHECK(near(passthru.ascent_ask.peri_asl, -5.0));
        CHECK(near(passthru.ascent_ask.apo_asl, 1e300));
    }

    /* A non-finite ask is not saved at all (#612 review). json::dump writes null
       for a NaN rather than throwing, and null reads back as this struct's
       default -- which does not drop the garbage, it RESTATES the ask: ask_inc
       true beside a null inc_deg is a due-equator ask nobody typed, and a null
       peri_asl is 100 km. Typing "nan" into a Guidance field is reachable
       (gameui.cpp: an InputDouble with no step buttons filters no characters). */
    {
        SaveMeta dirty;
        dirty.ascent_ask = AscentAsk{ std::nan(""), 150e3, true, 28.0 };
        const nlohmann::json j = saveMetaToJson(dirty);
        CHECK(!j.contains("ascent_ask"));
        // ...and the file it writes carries no null either, so the reader's
        // type-guarded defaults are never reached by the game's own bytes.
        CHECK(j.dump().find("null") == std::string::npos);
        dirty.ascent_ask = AscentAsk{ 80e3, 150e3, true, std::nan("") };
        CHECK(!saveMetaToJson(dirty).contains("ascent_ask"));
    }

    SaveShip emptyShip = saveShipFromJson(nlohmann::json::object());
    CHECK(emptyShip.name.empty());
    CHECK(emptyShip.is_crew == false);
    CHECK(emptyShip.parts.empty());
    CHECK(emptyShip.stages.active == 1);      // the default stage bookkeeping
    CHECK(emptyShip.orders.wheels_enabled == true);  // an absent mask means the drums are on
    CHECK(emptyShip.orders.surfaces_enabled == true);  // and the same for the fins (#649)
    CHECK(emptyShip.orders.tvc_enabled == true);       // ...and for the nozzles (#768)

    // a ship that mentions a key with the wrong type keeps the default
    nlohmann::json bad = nlohmann::json::object();
    bad["throttle"] = true;  // a bool where a number is expected
    bad["wheels_enabled"] = "off";   // a string where a bool is expected
    bad["surfaces_enabled"] = 0;     // a number where a bool is expected
    bad["tvc_enabled"] = "locked";   // and the nozzle door (#768)
    SaveShip badShip = saveShipFromJson(bad);
    CHECK(badShip.throttle == 0.0f);
    CHECK(badShip.orders.wheels_enabled == true);
    CHECK(badShip.orders.surfaces_enabled == true);
    CHECK(badShip.orders.tvc_enabled == true);

    // #518: stage counts are NOT permissive -- a quoted figure or a number too
    // big for an int becomes the marker and validateShipParts refuses the ship
    // out loud, instead of a silent default.
    nlohmann::json badStage = nlohmann::json::object();
    badStage["active_stage"] = "one";        // a string where a number is expected
    badStage["total_stages"] = 4294967297;   // #496's measured narrowing case
    SaveShip badStageShip = saveShipFromJson(badStage);
    CHECK(badStageShip.stages.active == kStageOutOfRange);
    CHECK(badStageShip.stages.total == kStageOutOfRange);

    // "slot" is retired (nothing reads a loaded ship's slot: placement
    // recomputes it), but saves written before it went away still carry it --
    // an unknown key must load, not throw.
    nlohmann::json retired = nlohmann::json::object();
    retired["slot"] = 2;
    SaveShip retiredShip = saveShipFromJson(retired);
    CHECK(retiredShip.parts.empty());

    // a part that omits the optional keys keeps the struct defaults
    nlohmann::json part = nlohmann::json::object();
    part["part"] = "engine";
    part["id"] = "engine_1";
    SavePart partOut = savePartFromJson(part);
    CHECK(partOut.part == "engine");
    CHECK(partOut.id == "engine_1");
    CHECK(partOut.uid == 0);          // absent -- load refuses a part with no uid
    CHECK(partOut.parent == 0);       // 0 = the root
    CHECK(partOut.stage == 1);
    CHECK(partOut.chute == 0);       // absent = stowed (older saves)
    CHECK(near(partOut.trim, 0.0));  // absent = neutral trim (#492, same shape)
    CHECK(vnear(partOut.pos, glm::dvec3(0.0)));
    CHECK(mnear(partOut.rot, glm::dmat3(1.0)));
    CHECK(near(partOut.hull_margin, -1.0));

    /* TRIM (#492): the value a pilot left, per part. Read permissively like the
       scalars around it -- a hand-edited or future-typed "trim" is ignored rather
       than loading a garbage angle, and the law caps a wild value at the surface's
       own travel anyway. */
    {
        nlohmann::json t = nlohmann::json::object();
        t["part"] = "elevator";
        t["id"] = "elev_l";
        t["trim"] = -12.5;
        CHECK(near(savePartFromJson(t).trim, -12.5));
        t["trim"] = "left";
        CHECK(near(savePartFromJson(t).trim, 0.0));
        // And it round-trips out of the writer only when it is not neutral, so a
        // ship that never trims keeps writing the same part entries it did before.
        SavePart sp;
        sp.part = "elevator";
        sp.id = "elev_l";
        CHECK(!savePartToJson(sp).contains("trim"));
        sp.trim = 3.0;
        CHECK(near(savePartFromJson(savePartToJson(sp)).trim, 3.0));
    }

    /* #1554: the switches and the health a flight was left with -- read permissively like
       trim, written only when not at the default. Both are clamped HERE, the same way the
       ship-file parser clamps them, so a hand-edited save cannot hand a Part a health that
       checkPartInvariants would abort on, nor a negative that reads as a feature flag. */
    {
        nlohmann::json t = nlohmann::json::object();
        t["part"] = "engine";
        t["id"] = "eng_l";
        t["funcs_off"] = 3;
        t["health"] = 40;
        CHECK(savePartFromJson(t).funcs_off == 3);
        CHECK(savePartFromJson(t).health == 40);
        t["funcs_off"] = "no";
        t["health"] = "totaled";
        CHECK(savePartFromJson(t).funcs_off == 0);
        CHECK(savePartFromJson(t).health == kPartHealthFull);
        t["funcs_off"] = -1;
        t["health"] = -5;
        CHECK(savePartFromJson(t).funcs_off == 0);
        CHECK(savePartFromJson(t).health == 0);
        t["health"] = 500;
        CHECK(savePartFromJson(t).health == kPartHealthFull);
        SavePart sp;
        sp.part = "engine";
        sp.id = "eng_l";
        CHECK(!savePartToJson(sp).contains("funcs_off"));
        CHECK(!savePartToJson(sp).contains("health"));
        sp.funcs_off = 2;
        sp.health = 0;      // broken: the part is carried, and runs nothing
        const nlohmann::json back = savePartToJson(sp);
        CHECK(back.contains("funcs_off") && back.contains("health"));
        CHECK(savePartFromJson(back).funcs_off == 2);
        CHECK(savePartFromJson(back).health == 0);
    }

    /* A reference keyed by STRING where a uid is expected reads back as 0 --
       which is what an old-format save looks like, and why load treats 0 as a
       hard error rather than a miss to paper over. */
    nlohmann::json oldFmt = nlohmann::json::object();
    oldFmt["part"] = "engine";
    oldFmt["uid"] = "engine_1";
    oldFmt["parent"] = "capsule_1";
    SavePart oldOut = savePartFromJson(oldFmt);
    CHECK(oldOut.uid == 0);
    CHECK(oldOut.parent == 0);

    /* A part's geometry fingerprint (#456): written when the save has one,
       absent when it predates the key, and the one SavePart read that is NOT
       permissive about its type -- a fingerprint that fails to read would turn a
       reshape refusal back into silence. The value is shipdef.cpp's 16-hex-digit
       form, which this test only compares as a string (it does not link
       shipdef.cpp). */
    {
        SavePart gp;
        gp.part = "wing";
        gp.geom = "000000001234abcd";
        nlohmann::json gj = savePartToJson(gp);
        CHECK(gj.contains("geom"));
        CHECK(gj["geom"].get<std::string>() == "000000001234abcd");
        CHECK(savePartFromJson(gj).geom == "000000001234abcd");
        CHECK(!savePartToJson(SavePart{}).contains("geom"));
        CHECK(savePartFromJson(savePartToJson(SavePart{})).geom.empty());
        bool geomThrew = false;
        try {
            savePartFromJson(nlohmann::json::parse(
                R"({"part":"wing","uid":3,"geom":19})"));
        } catch(const std::runtime_error &) { geomThrew = true; }
        CHECK(geomThrew);
    }

    /* A seat's roster id is uid-keyed like every other reference in a save: a
       non-uid value (a string -- the shape a hand-edited file could have) reads
       back as the "absent" 0, which the loader refuses rather than rebuilding
       somebody unnamed (#394). A float would truncate to a valid id and bind
       the wrong person, so it is refused the same way. */
    CHECK(savePartFromJson(nlohmann::json::parse(
              R"({"part":"kerbal","uid":5,"seat_profile":"1"})")).seat_profile == 0);
    CHECK(savePartFromJson(nlohmann::json::parse(
              R"({"part":"kerbal","uid":5,"seat_profile":1.9})")).seat_profile == 0);

    /* Two parts with the SAME id must still round-trip as two distinguishable
       parts. This is the shape a docked pair of same-def ships saves as, and
       the case that made id-keyed resolution silently pick one of them; uid
       is what keeps them apart. */
    {
        SaveShip dup;
        dup.name = "docked";
        dup.is_crew = false;
        SavePart a; a.part = "fuel_tank"; a.uid = 7; a.id = "fuel_tank_1"; a.parent = 0;
        SavePart b; b.part = "fuel_tank"; b.uid = 8; b.id = "fuel_tank_1"; b.parent = 7;
        dup.parts.push_back(a);
        dup.parts.push_back(b);
        dup.controller = 8;                                  // the SECOND one
        dup.fuel_links.push_back(SaveFuelLink{ 7, 8 });
        dup.docks.push_back(SaveDock{ 7, 8, "docked" });
        SaveShip dupOut = saveShipFromJson(saveShipToJson(dup));
        CHECK(dupOut.parts.size() == 2);
        if(dupOut.parts.size() == 2) {
            CHECK(dupOut.parts[0].id == dupOut.parts[1].id);   // ids DO collide
            CHECK(dupOut.parts[0].uid == 7);
            CHECK(dupOut.parts[1].uid == 8);                   // uids do not
            CHECK(dupOut.parts[1].parent == 7);
        }
        CHECK(dupOut.controller == 8);
        CHECK(dupOut.fuel_links.size() == 1);
        if(dupOut.fuel_links.size() == 1) {
            CHECK(dupOut.fuel_links[0].from == 7);
            CHECK(dupOut.fuel_links[0].to == 8);
        }
        CHECK(dupOut.docks.size() == 1);
        if(dupOut.docks.size() == 1) {
            CHECK(dupOut.docks[0].port == 7);
            CHECK(dupOut.docks[0].root == 8);
        }
    }

    // the mat3/vec3 helpers round-trip
    nlohmann::json mvec = mat3ToVec(ship.pose.rot);
    CHECK(mvec.size() == 9);
    CHECK(mnear(mat3FromVec(mvec), ship.pose.rot));

    // --- the save-directory helpers (pure file-system, no game) -----------
    // Work in a scratch dir under tmp/ so we never touch a real saves/.
    // Setup + assertions use std::filesystem too, like the code under test.
    namespace fs = std::filesystem;
    auto write_file = [](const std::string &p) {
        fs::create_directories(fs::path(p).parent_path());
        std::ofstream(p) << "{}";
    };
    const std::string base = "tmp/test_save_dir";
    fs::remove_all(base);

    // ensure_dir: creates the dir and any missing parents (no-op if exists).
    ensure_dir(base + "/a/b/c");
    CHECK(fs::exists(base + "/a/b/c"));
    ensure_dir(base + "/a/b/c");   // again: no throw, still there
    CHECK(fs::exists(base + "/a/b/c"));

    // list_saves: a subdir WITH a save.json is listed (sorted); one without
    // is skipped, and so is a plain file at the top level.
    fs::create_directories(base + "/bravo");   // no save.json -> skip
    write_file(base + "/note.txt");            // a file, not a dir
    write_file(base + "/alpha/save.json");
    write_file(base + "/charlie/save.json");
    std::vector<std::string> saves = list_saves(base);
    CHECK(saves.size() == 2);
    if(saves.size() == 2) {
        CHECK(saves[0] == "alpha");    // sorted: alpha < charlie
        CHECK(saves[1] == "charlie");
    }

    // delete_save: refuses anything not STRICTLY under base -- a sibling that
    // shares the prefix, a leading "..", a nested ".." that climbs out, and
    // base itself (which would wipe the whole saves dir) -- and deletes a
    // valid in-base path, leaving the rest.
    bool refused = false;
    try { delete_save("tmp/otherplace", base); }
    catch(const std::exception &) { refused = true; }
    CHECK(refused);

    refused = false;
    try { delete_save(base + "/../evil", base); }
    catch(const std::exception &) { refused = true; }
    CHECK(refused);

    refused = false;
    try { delete_save(base + "/alpha/../../evil", base); }
    catch(const std::exception &) { refused = true; }
    CHECK(refused);   // a nested ".." that escapes base

    refused = false;
    try { delete_save(base, base); }
    catch(const std::exception &) { refused = true; }
    CHECK(refused);   // dir == base
    CHECK(!fs::exists("tmp/evil"));   // none of the escapes happened

    delete_save(base + "/alpha", base);
    CHECK(!fs::exists(base + "/alpha"));   // alpha is gone
    CHECK(fs::exists(base + "/charlie/save.json"));  // charlie stays

    fs::remove_all(base);   // clean up the scratch dir

    // saveShipBodies: the bodies the saved fleet sits on, in fleet order
    // (pose.body, falling back to the ship's home; unique, first-wins) --
    // the set the boot --load path sync-builds. Corrupt / missing ship files
    // are skipped, a missing dir yields the empty set rather than a throw.
    {
        const std::string sb = "tmp/test_save_shipbodies";
        fs::remove_all(sb);
        fs::create_directories(sb + "/ships");
        {
            std::ofstream f(sb + "/save.json");
            f << R"({"ships":["v0","v1","v2","v3","v4"]})";
        }
        auto ship_json = [&](const std::string &slug, const std::string &body,
                             const std::string &home) {
            nlohmann::json s = nlohmann::json::object();
            if(!body.empty()) {
                s["pose"] = nlohmann::json::object();
                s["pose"]["body"] = body;
            }
            if(!home.empty()) { s["home"] = home; }
            std::ofstream f(sb + "/ships/" + slug + ".json");
            f << s.dump();
        };
        ship_json("v0", "Mun", "Kerbin");   // pose.body wins over home
        ship_json("v1", "", "Kerbin");      // no pose -> the home fallback
        { std::ofstream f(sb + "/ships/v2.json"); f << "{not json"; }   // corrupt
        ship_json("v3", "Mun", "");         // duplicates v0's body -> deduped
        // v4: listed in the meta but the file is missing
        std::vector<std::string> bodies = saveShipBodies(sb);
        CHECK(bodies.size() == 2);
        if(bodies.size() == 2) {
            CHECK(bodies[0] == "Mun");      // fleet order
            CHECK(bodies[1] == "Kerbin");   // the home fallback
        }
        CHECK(saveShipBodies("tmp/test_save_shipbodies_nope").empty());
        fs::remove_all(sb);
    }

    // --- games: the <stamp>-<name> dirs under saves/ -----------------------
    // The stamp is a local-time round-trip (mktime is localtime_r's inverse),
    // and the display name strips exactly ONE leading <stamp>-.
    {
        struct tm m = {};
        m.tm_year = 2026 - 1900;
        m.tm_mon = 8;      // September
        m.tm_mday = 29;
        m.tm_hour = 17;
        m.tm_min = 40;
        m.tm_sec = 12;
        m.tm_isdst = -1;
        CHECK(gameStamp(mktime(&m)) == "20260929_174012");
    }
    CHECK(gameDisplayName("20260929_174012-My Career") == "My Career");
    CHECK(gameDisplayName("20260929_174012-game1") == "game1");
    // A name that itself starts with stamp-like digits still round-trips:
    // exactly one leading stamp is stripped (the one newGameDir prepended).
    CHECK(gameDisplayName("20260929_174012-20260101_000000-restart")
          == "20260101_000000-restart");
    // Renamed / mangled by hand: no valid leading stamp -> the whole name.
    CHECK(gameDisplayName("My Career") == "My Career");
    CHECK(gameDisplayName("2026092-174012-Career") == "2026092-174012-Career");
    CHECK(gameDisplayName("x20260929_174012-Career") == "x20260929_174012-Career");

    // newGameDir: <stamp>-<name> under base; a taken dir bumps the second.
    {
        const std::string base = "tmp/test_save_gamedirs";
        fs::remove_all(base);
        struct tm m = {};
        m.tm_year = 2026 - 1900;
        m.tm_mon = 8;
        m.tm_mday = 29;
        m.tm_hour = 17;
        m.tm_min = 40;
        m.tm_sec = 12;
        m.tm_isdst = -1;
        const time_t t = mktime(&m);
        CHECK(newGameDir(base, "game1", t) == base + "/20260929_174012-game1");
        // a same-named game started the same second gets the next second
        fs::create_directories(base + "/20260929_174012-game1");
        CHECK(newGameDir(base, "game1", t) == base + "/20260929_174013-game1");
        // ...and a differently-named one may share the original second
        CHECK(newGameDir(base, "solar", t) == base + "/20260929_174012-solar");
        /* #269: the name is concatenated into a directory path, so it is refused
           HERE -- not only at the New Game widget, which was the one caller that
           checked. A name carrying a separator names a dir outside base. */
        CHECK(newGameDir(base, "../../evil", t).empty());
        CHECK(newGameDir(base, "sub/game", t).empty());
        CHECK(newGameDir(base, "/abs/path", t).empty());
        CHECK(newGameDir(base, "", t).empty());
        CHECK(newGameDir(base, ".", t).empty());
        CHECK(newGameDir(base, "..", t).empty());
        // A space is fine: this is a blocklist, not the slot whitelist.
        CHECK(newGameDir(base, "Kerbin, year 2", t)
              == base + "/20260929_174012-Kerbin, year 2");
        fs::remove_all(base);
    }

    // list_games + find_slot: the two-tier saves/<game>/<slot> layout.
    {
        const std::string base = "tmp/test_save_games/saves";
        fs::remove_all("tmp/test_save_games");
        auto slot = [&](const std::string &game, const std::string &s) {
            fs::create_directories(base + "/" + game + "/" + s);
            std::ofstream f(base + "/" + game + "/" + s + "/save.json");
            f << "{}";
        };
        // two same-named games (different stamps), one other game, a renamed
        // dir, a legacy flat save, and a game that never saved (hidden)
        slot("20260101_100000-Career", "save1");
        slot("20260202_110000-Career", "save1");   // save1 -> ambiguous
        slot("20260303_120000-Solar", "orbit");    // orbit -> unique two-tier
        slot("My Career", "save3");                // hand-renamed dir
        fs::create_directories(base + "/save2");   // legacy flat save
        { std::ofstream f(base + "/save2/save.json"); f << "{}"; }
        fs::create_directories(base + "/20260404_140000-Empty");   // no slots

        std::vector<GameEntry> gs = list_games(base);
        CHECK(gs.size() == 4);
        if(gs.size() == 4) {
            CHECK(gs[0].dirName == "20260101_100000-Career");
            CHECK(gs[0].name == "Career (2026-01-01 10:00:00)");
            CHECK(gs[1].dirName == "20260202_110000-Career");
            CHECK(gs[1].name == "Career (2026-02-02 11:00:00)");
            CHECK(gs[2].dirName == "20260303_120000-Solar");
            CHECK(gs[2].name == "Solar");          // a unique label stays bare
            CHECK(gs[3].dirName == "My Career");
            CHECK(gs[3].name == "My Career");
        }

        CHECK(find_slot(base, "save2") == base + "/save2");   // legacy flat
        CHECK(find_slot(base, "orbit")
              == base + "/20260303_120000-Solar/orbit");
        CHECK(find_slot(base, "save3") == base + "/My Career/save3");
        CHECK(find_slot(base, "save1").empty());   // two games hold it
        CHECK(find_slot(base, "missing").empty());
        /* #269: find_slot resolves a NAME, so it refuses anything shaped like a
           path instead of concatenating it. The hole was on the command-line side:
           the UI checked what the player typed, --load checked nothing, and
           `--load ../../somewhere` came back as a path under base that ISN'T. (The
           write side of that -- --save/--resave/--reload -- has since left the CLI;
           a caller holding a real path never reaches find_slot at all, main.cpp
           uses it verbatim when <path>/save.json exists. These pins are the floor
           staying put if such an option comes back.) */
        CHECK(find_slot(base, "../save2").empty());
        CHECK(find_slot(base, "20260101_100000-Career/save1").empty());
        CHECK(find_slot(base, "/etc").empty());
        CHECK(find_slot(base, "..").empty());
        CHECK(find_slot(base, "save2/").empty());   // a trailing slash is not a name
        CHECK(find_slot(base, "save\t2").empty());  // a control char ends a path at C
        fs::remove_all("tmp/test_save_games");
    }

    /* #269: the two name floors live in save.h, next to the helpers that turn a
       name into a path, so a caller cannot skip them. A SLOT is one directory: the
       whitelist-grade floor rejects separators and control characters. A GAME name
       is a blocklist -- it may hold a space or a comma, and only what breaks a
       directory name is refused. */
    {
        CHECK(slugUsable("v1"));
        CHECK(slugUsable("quicksave.03"));
        CHECK(!slugUsable("a/b"));
        CHECK(!slugUsable("a\\b"));
        CHECK(!slugUsable(std::string("save\t2")));
        CHECK(!slugUsable(""));
        CHECK(!slugUsable("."));
        CHECK(!slugUsable(".."));
        CHECK(gameNameUsable("Kerbin, year 2"));   // the blocklist is not a whitelist
        CHECK(gameNameUsable("Eeloo"));
        CHECK(!gameNameUsable("../../evil"));
        CHECK(!gameNameUsable("a:b"));
        CHECK(!gameNameUsable("a*b"));
        CHECK(!gameNameUsable("a|b"));
        CHECK(!gameNameUsable(std::string("a\nb")));
        CHECK(!gameNameUsable(""));
        CHECK(!gameNameUsable(".."));
    }

    /* list_games over MULTIPLE roots: the Load sheet's save locations (Game
       Debug adds save.h kFixtureRoot). What the sheet depends on is that each
       entry knows the root it came from -- it builds root/dirName/slot -- that
       root order is the listing order, and that a missing root contributes
       nothing instead of throwing. */
    {
        const std::string saves = "tmp/test_save_roots/saves";
        const std::string e2e = "tmp/test_save_roots/e2e";
        fs::remove_all("tmp/test_save_roots");
        auto slot = [&](const std::string &base, const std::string &game,
                        const std::string &s) {
            fs::create_directories(base + "/" + game + "/" + s);
            std::ofstream f(base + "/" + game + "/" + s + "/save.json");
            f << "{}";
        };
        slot(saves, "20260101_100000-Career", "save1");
        // The fixture layout: one game dir, a slot per fixture.
        slot(e2e, "fixtures", "save_racer");
        slot(e2e, "fixtures", "save_mun");
        fs::create_directories(e2e + "/cases");   // no slot inside: not a game

        const std::vector<std::string> roots{saves, e2e};
        std::vector<GameEntry> gs = list_games(roots);
        CHECK(gs.size() == 2);
        if(gs.size() == 2) {
            CHECK(gs[0].root == saves);
            CHECK(gs[0].name == "Career");
            CHECK(gs[1].root == e2e);
            CHECK(gs[1].dirName == "fixtures");
            CHECK(gs[1].name == "fixtures");
            CHECK(list_saves(gs[1].root + "/" + gs[1].dirName)
                  == (std::vector<std::string>{"save_mun", "save_racer"}));
        }

        // A player game dir named like the fixture tree is two ROWS, and the
        // label says which root each came from (dir names are unique only
        // within one base). Concatenated in root order, so Career (the only
        // saves/ game that sorts before "fixtures") comes first. The root goes
        // by its last element: datadir::saves() is often absolute and the
        // sheet's column is not.
        slot(saves, "fixtures", "save1");
        std::vector<GameEntry> clash = list_games(roots);
        CHECK(clash.size() == 3);
        if(clash.size() == 3) {
            CHECK(clash[0].name == "Career");
            CHECK(clash[1].name == "fixtures (saves)");
            CHECK(clash[2].name == "fixtures (e2e)");
        }

        // A missing root is empty, not an error (a dist build has no e2e/).
        const std::vector<std::string> gone{saves, "tmp/test_save_roots/nope"};
        CHECK(list_games(gone).size() == 2);

        // Labelling runs ONCE over the joined list. Stamping per-base and again
        // over the concatenation suffixes an in-base duplicate twice -- and the
        // trigger is the commonest one there is, two games named game1.
        slot(saves, "20260101_100000-game1", "save1");
        slot(saves, "20260101_100001-game1", "save1");
        std::vector<GameEntry> twins = list_games(roots);
        CHECK(twins.size() == 5);
        if(twins.size() == 5) {
            CHECK(twins[1].name == "game1 (2026-01-01 10:00:00)");
            CHECK(twins[2].name == "game1 (2026-01-01 10:00:01)");
        }

        // newGameDir breaks a name clash by bumping SECONDS (save.h), so the
        // stamp has to reach the seconds or the two rows read identically.
        CHECK(twins.size() != 5 || twins[1].name != twins[2].name);

        // Two roots sharing a last element (".../a/saves", ".../b/saves") widen
        // to the whole path -- the leaf alone would put the same label on both.
        const std::string a = "tmp/test_save_roots/a/saves";
        const std::string b = "tmp/test_save_roots/b/saves";
        slot(a, "fixtures", "save1");
        slot(b, "fixtures", "save1");
        const std::vector<std::string> both{a, b};
        std::vector<GameEntry> wide = list_games(both);
        CHECK(wide.size() == 2);
        if(wide.size() == 2) {
            CHECK(wide[0].name == "fixtures (" + a + ")");
            CHECK(wide[1].name == "fixtures (" + b + ")");
        }

        // A base listed twice contributes once: twice would be two entries
        // sharing dirName AND root, i.e. labels nothing can separate.
        const std::vector<std::string> twice{e2e, e2e};
        CHECK(list_games(twice).size() == 1);
        fs::remove_all("tmp/test_save_roots");
    }

    // --- quicksaves: the quicksave-00..99 rotating pool --------------------
    // NN parsing (exactly two digits), next-slot selection (max NN + 1, and
    // overwrite-the-oldest-by-mtime at the wrap), and the newest-by-mtime
    // load target (mtime, not NN: after a wrap the number order lies).
    {
        CHECK(quicksaveNN("quicksave-00") == 0);
        CHECK(quicksaveNN("quicksave-42") == 42);
        CHECK(quicksaveNN("quicksave-99") == 99);
        CHECK(quicksaveNN("quicksave-0") == -1);     // one digit: not a slot
        CHECK(quicksaveNN("quicksave-0a") == -1);
        CHECK(quicksaveNN("quicksave-100") == -1);   // three digits: not one
        CHECK(quicksaveNN("my-quicksave-00") == -1);
        CHECK(quicksaveNN("save1") == -1);
        CHECK(quicksaveName(0) == "quicksave-00");
        CHECK(quicksaveName(42) == "quicksave-42");
        CHECK(quicksaveName(99) == "quicksave-99");
    }
    {
        const std::string base = "tmp/test_save_quicksave/game";
        fs::remove_all("tmp/test_save_quicksave");
        // a pool slot whose save.json is `age` seconds old (the pool orders
        // by the FILE's mtime -- a rewrite moves the file, not the dir).
        // The stream is closed in its own scope BEFORE last_write_time: an
        // ofstream flushes on destruction, and a flush after the mtime set
        // would reset it to "now".
        auto slot = [&](const std::string &s, int age) {
            fs::create_directories(base + "/" + s);
            {
                std::ofstream f(base + "/" + s + "/save.json");
                f << "{}";
            }
            std::error_code ec;
            fs::last_write_time(base + "/" + s + "/save.json",
                fs::file_time_type::clock::now() - std::chrono::seconds(age),
                ec);
        };
        // an empty (or missing) game dir -> the first slot; nothing to load
        CHECK(nextQuicksave(base) == "quicksave-00");
        CHECK(latestQuicksave(base).empty());

        // a few slots: next is max NN + 1 (holes are not chased)
        slot("quicksave-00", 300);
        slot("quicksave-01", 200);
        slot("quicksave-05", 100);
        CHECK(nextQuicksave(base) == "quicksave-06");
        // the load target is the newest by MTIME, not the highest NN
        slot("quicksave-04", 50);
        CHECK(latestQuicksave(base) == "quicksave-04");
        // a non-quicksave slot is invisible to the pool
        slot("save1", 10);
        CHECK(nextQuicksave(base) == "quicksave-06");
        CHECK(latestQuicksave(base) == "quicksave-04");

        // a hole past the top (max NN is 99) wraps: overwrite the oldest
        slot("quicksave-99", 5);
        CHECK(nextQuicksave(base) == "quicksave-00");   // age 300, oldest
        fs::remove_all("tmp/test_save_quicksave");
    }
    {
        // The in-place-rewrite case (the bug a dir-mtime design has): a slot
        // OVERWRITTEN most recently is the newest even though it was CREATED
        // first. save_game rewrites save.json in place, so its mtime -- not
        // the slot dir's -- is the pool's age. Here 00 is created first, 01
        // second, then 00 is rewritten (age 5) and becomes the newest.
        const std::string base = "tmp/test_save_quickrewrite/game";
        fs::remove_all("tmp/test_save_quickrewrite");
        auto slot = [&](const std::string &s, int age) {
            fs::create_directories(base + "/" + s);
            {
                std::ofstream f(base + "/" + s + "/save.json");
                f << "{}";
            }
            std::error_code ec;
            fs::last_write_time(base + "/" + s + "/save.json",
                fs::file_time_type::clock::now() - std::chrono::seconds(age),
                ec);
        };
        slot("quicksave-00", 100);   // created first
        slot("quicksave-01", 50);    // created second
        CHECK(latestQuicksave(base) == "quicksave-01");
        slot("quicksave-00", 5);    // ...then 00 is rewritten (newest)
        CHECK(latestQuicksave(base) == "quicksave-00");
        // a third slot, oldest written: still not the full pool, so next is
        // max NN + 1 (the oldest-overwrite rule is the 100-slot test's)
        fs::create_directories(base + "/quicksave-02");
        {
            std::ofstream f(base + "/quicksave-02/save.json");
            f << "{}";
        }
        std::error_code ec;
        fs::last_write_time(base + "/quicksave-02/save.json",
            fs::file_time_type::clock::now() - std::chrono::seconds(200), ec);
        CHECK(latestQuicksave(base) == "quicksave-00");
        CHECK(nextQuicksave(base) == "quicksave-03");   // max NN + 1
        fs::remove_all("tmp/test_save_quickrewrite");
    }
    {
        // pool full (all 100 slots) -> overwrite the oldest by mtime
        const std::string base = "tmp/test_save_quickfull/game";
        fs::remove_all("tmp/test_save_quickfull");
        for(int nn = 0; nn < 100; nn++) {
            const std::string s = quicksaveName(nn);
            fs::create_directories(base + "/" + s);
            {
                std::ofstream f(base + "/" + s + "/save.json");
                f << "{}";
            }
            std::error_code ec;
            // ages 1..1000 apart, quicksave-37 the oldest, 99 the newest
            const int age = (nn == 37) ? 100000 : (1000 - nn);
            fs::last_write_time(base + "/" + s + "/save.json",
                fs::file_time_type::clock::now() - std::chrono::seconds(age),
                ec);
        }
        CHECK(nextQuicksave(base) == "quicksave-37");
        CHECK(latestQuicksave(base) == "quicksave-99");
        fs::remove_all("tmp/test_save_quickfull");
    }
    {
        // latestSave: the newest save anywhere under saves/, which is what the
        // title menu's "Load last save" offers. Recency is the save.json
        // WRITE time, not the game dir's start stamp -- the game you were just
        // in is usually not the newest one you started.
        const std::string base = "tmp/test_save_latest";
        fs::remove_all(base);
        auto slot = [&](const std::string &s, int age) {
            fs::create_directories(base + "/" + s);
            {
                std::ofstream f(base + "/" + s + "/save.json");
                f << "{}";
            }
            std::error_code ec;
            fs::last_write_time(base + "/" + s + "/save.json",
                fs::file_time_type::clock::now() - std::chrono::seconds(age),
                ec);
        };
        CHECK(latestSave(base).empty());
        CHECK(latestSave("tmp/test_save_no_saves_dir").empty());

        slot("20260101_000000-old_game/save1", 10);
        CHECK(latestSave(base) == "20260101_000000-old_game/save1");
        // A newer game dir whose slot was written earlier does not take over:
        // the dir stamp is when the game STARTED, not when it was saved.
        slot("20260909_000000-new_game/quicksave-00", 500);
        CHECK(latestSave(base) == "20260101_000000-old_game/save1");
        // ...and the newest write wins across the game boundary.
        slot("20260909_000000-new_game/quicksave-01", 1);
        CHECK(latestSave(base) == "20260909_000000-new_game/quicksave-01");
        // A game dir with no slot, a dir that is not a slot (no save.json) and
        // a legacy flat saves/<slot>/ are all invisible -- the same call
        // list_games makes. The flat one is stamped newest on purpose.
        fs::create_directories(base + "/20261010_000000-empty_game");
        fs::create_directories(base + "/20261011_000000-no_slot/save1");
        fs::create_directories(base + "/legacy_flat");
        {
            std::ofstream f(base + "/legacy_flat/save.json");
            f << "{}";
        }
        std::error_code ec;
        fs::last_write_time(base + "/legacy_flat/save.json",
            fs::file_time_type::clock::now() + std::chrono::seconds(1000), ec);
        CHECK(latestSave(base) == "20260909_000000-new_game/quicksave-01");
        fs::remove_all(base);

        // An exact mtime tie breaks on the path, so the answer never depends
        // on directory_iterator order.
        auto tie_slot = [&](const std::string &s) {
            fs::create_directories(base + "/" + s);
            {
                std::ofstream f(base + "/" + s + "/save.json");
                f << "{}";
            }
            std::error_code tec;
            const auto same = fs::file_time_type::clock::now();
            fs::last_write_time(base + "/" + s + "/save.json", same, tec);
        };
        tie_slot("20260101_000000-aaa/save1");
        tie_slot("20260101_000000-bbb/save1");
        CHECK(latestSave(base) == "20260101_000000-bbb/save1");
        fs::remove_all(base);
    }

    if(g_failures) {
        printf("test_save: %d FAILURE(S)\n", g_failures);
        return 1;
    }
    printf("test_save: OK\n");
    return 0;
}

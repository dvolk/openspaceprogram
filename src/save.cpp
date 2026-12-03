// save.cpp -- the Game-coupled capture/restore (save_game / load_game).

#include "save.h"

#include <algorithm>   // std::find (save_game's orphan ship-file sweep)
#include <cassert>
#include <cstdio>
#include <ctime>
#include <filesystem>  // directory_iterator in save_game
#include <fstream>
#include <map>
#include <memory>   // unique_ptr (BuiltSave's build/commit halves)
#include <set>
#include <stdexcept>
#include <string>
#include <utility>   // std::pair

#include "body.h"      // Body
#include "constants.h" // kMaxStage (saved-stage validation)
#include "datadir.h"   // writeJson (the atomic JSON write, #304)
#include "eva.h"       // Kerbal
#include "game.h"      // Game, Scene
#include "physics.h"   // RemoveBody, AddPhysicsBody, SetAngVelocity, GetAngVelocity
#include "part.h"      // Part, make_part
#include "resdir.h"    // resdir::path
#include "shipdef.h"   // PartsCatalog, PartDef, ResourceType, ShipDef, scenario_by_name
#include "system.h"    // System
#include "terrain.h"   // TerrainBody
#include "vehicle.h"   // Vehicle, build_ship, SlewMode, ScenarioDef

namespace {

// ---- small helpers ----------------------------------------------------------

std::string slug(size_t i) { return "v" + std::to_string(i); }

/* The slug a vehicle got in THIS save, for a reference written into another
   ship's file (a kerbal's ship, a dock target). save_game assigns every slug
   before writing any file, so a miss means the referent is not in the list. */
std::string slugOf(const std::map<const Vehicle *, std::string> &slugs,
                   const Vehicle *v) {
    if(v == nullptr) { return ""; }
    std::map<const Vehicle *, std::string>::const_iterator it = slugs.find(v);
    return it == slugs.end() ? std::string() : it->second;
}

// UTC stamp, unambiguous across timezones. gmtime's static buffer: main thread only.
std::string nowString() {
    time_t t = time(nullptr);
    char buf[64];
    strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", gmtime(&t));
    return std::string(buf);
}

/* One roster id, one lookup, one sentence. The builders throw with these words
   and preflightSave refuses with them, so the two paths cannot disagree about
   either the rule or the wording (#302) -- the same reason validateShipParts
   exists. The roster IS the cast (crew.h), so 0 names nothing: a save carrying a
   kerbal with no roster entry is refused, not rebuilt as somebody anonymous.
   There used to be such a thing -- a save predating the roster, and a walker
   minted on a spent pad pool -- and both are gone (#394). */
static std::string refuseUnknownRosterId(const CrewRoster &roster, uint64_t id,
                                         const std::string &who) {
    if(id != 0 && roster.find(id) != nullptr) { return ""; }
    return "load: " + who + " names roster id " + std::to_string(id)
           + ", which the roster has no entry for";
}

/* One roster entry, one wearer -- over a set of ids rather than a built world.
   refuseDoubleClaim applies it to the parts the load built; preflightSave
   applies it to the ids the SAVE names, which is the same set: a suit's id is
   its seat's seat_profile and a kerbal's is its profile_id, whatever the roster
   swap does to the name beside it (#302). Every id here is one the roster has,
   because refuseUnknownRosterId ran first at every site. */
static std::string refuseDoubleClaimId(std::set<uint64_t> &claimed, uint64_t id) {
    if(claimed.insert(id).second) { return ""; }
    return "load: two people claim roster id " + std::to_string(id);
}

/* A virtual def (a fuel_link) is a directed fuel-group edge, not a Body: the
   catalog skips its mesh/mass/size validation (shipdef.cpp), so minting a Part
   from it asserts in make_part. Refuse it wherever a save NAMES a part, so a
   hand-edited file costs a sentence rather than the process (#389). */
static std::string refuseVirtualPartDef(const PartDef &pd, const std::string &who) {
    if(!pd.fuel_link) { return ""; }
    return "load: " + who + " is the virtual part '" + pd.name
           + "', which has no body to build";
}

/* What a part HOLDS is save data and what it CAN hold is catalog data (#383),
   but a negative amount is neither: it drives a part's effectiveMass below its
   own structure, and rebuildCompound asserts every child of the compound weighs
   something -- so a hand-edited file would abort the process instead of being
   refused (#389). A crew_pool suit is in no compound, so there the refusal is
   preventive rather than dodging an assert; it is the same rule either way.
   Refuse it wherever a save names contents, the way the other save rules do.
   Over-capacity is deliberately NOT refused: #389 made the catalog
   authoritative for a part's mass, so a rebalanced parts file reaches existing
   saves on purpose, and a tank that was legal when it was written must not
   brick the career over night. */
static std::string refuseBadContents(const std::vector<double> &fuel,
                                     const std::string &who) {
    for(size_t r = 0; r < fuel.size(); r++) {
        if(fuel[r] >= 0.0) { continue; }
        return "load: " + who + " holds " + std::to_string(fuel[r])
               + " kg in resource slot " + std::to_string(r)
               + ", which is not an amount a tank can hold";
    }
    return "";
}

nlohmann::json readJsonFile(const std::string &path) {
    std::ifstream f(path.c_str());
    if(!f.is_open()) { throw std::runtime_error("load: cannot open " + path); }
    nlohmann::json doc;
    try {
        doc = nlohmann::json::parse(f, nullptr, true);
    } catch(const std::exception &e) {
        throw std::runtime_error("load: bad JSON in " + path + ": " + e.what());
    }
    return doc;
}

/* "" -> no spawn bed. An unknown name is NOT a reason to refuse the save:
   scenario_by_name throws, and that used to brick a whole career over a name the
   bed table stopped carrying -- while after a load the field changes nothing.
   Vehicle::scenario feeds apply_scenarios, which main.cpp runs only on the
   no-load boot path; it keys the slot spacing in place_vehicle; and a walking
   kerbal inherits its ship's bed (game.cpp). None of the three re-moves a ship
   the save already posed. The beds are a dev-facing table that gets renamed and
   extended freely, so a rename is not a save-format break. The caller says the
   sentence once -- preflight stays silent, like the other pre-checks. */
const ScenarioDef *resolveScenario(const std::string &name) {
    if(name.empty()) { return nullptr; }
    try {
        return scenario_by_name(name);
    } catch(const std::exception &) {
        return nullptr;
    }
}

// The live Part a saved uid names, only if it is one of `owner`'s: the uid map
// spans the whole save, so a uid alone does not prove ownership.
Part *findSavedPart(const std::map<uint64_t, Part *> &byUid, uint64_t uid,
                    const Vehicle *owner) {
    if(uid == 0 || owner == nullptr) { return nullptr; }
    std::map<uint64_t, Part *>::const_iterator it = byUid.find(uid);
    if(it == byUid.end()) { return nullptr; }
    for(size_t i = 0; i < owner->parts.size(); i++) {
        if(owner->parts[i] == it->second) { return it->second; }
    }
    return nullptr;
}


// ---- inventory items ----------------------------------------------------
// An item is a standalone Part owned by its container (Part::contents);
// a container may itself be an item, so capture and restore recurse in one
// shared depth-first order.

SavePart saveItemPart(const Part *c) {
    SavePart si;
    si.part = c->def->name;
    si.uid = c->uid;
    si.id = c->id;
    si.hull_margin = c->body->hull_margin;
    for(int r = 0; r < (int)ResourceType::Num; r++) {
        si.fuel.push_back(c->resources.current[r]);
    }
    si.experiments = c->experiments;
    for(Part *n : c->contents) {
        si.inventory.push_back(saveItemPart(n));
    }
    return si;
}

/* A seat occupant (part.h) as a SavePart of its capsule's `seats`. Same capture
   as an inventory item -- a suit is a Part like any other -- plus the identity
   the suit owns (Part::kerbal). */
SavePart saveSeatPart(const Part *suit) {
    SavePart sp = saveItemPart(suit);
    /* A kerbal suit always wears a roster entry (crew.h: the roster is the
       cast), so the save names the entry and nothing else -- not the name,
       which is the entry's (#394). */
    assert(suit->kerbal != nullptr && suit->kerbal->id != 0);
    sp.seat_profile = suit->kerbal->id;
    if(suit->container != nullptr) {
        for(size_t i = 0; i < suit->container->seats.size(); i++) {
            if(suit->container->seats[i] == suit) {
                sp.seat_slot = (int)i;
                break;
            }
        }
    }
    return sp;
}

/* A suit's pockets are validated by the inventory rules below, which a seat
   array therefore needs before it is defined. */
static std::string validateInventoryArray(const PartsCatalog &cat,
                                          const std::string &shipName,
                                          const PartDef &pd,
                                          const std::vector<SavePart> &saved);

/* The seat-array rules, world-free. `pd` is the CONTAINER's def: buildSeatParts
   passes the built capsule's, preflightSave looks it up in the catalog, and it
   is the same def either way -- which is the point. One implementation for both
   paths, so a cross-system load cannot switch systems and only then refuse
   (#302). The roster-id rule sits with the builder because only it holds the
   cast list; preflightSave has the same rule via refuseUnknownRosterId. */
static std::string validateSeatArray(const PartsCatalog &cat,
                                     const std::string &shipName,
                                     const PartDef &pd,
                                     const std::vector<SavePart> &saved) {
    if(saved.empty()) { return ""; }   // the overwhelmingly common case
    if(pd.crew_capacity <= 0) {
        return "load: '" + shipName + "' part '" + pd.name + "' holds "
               + std::to_string(saved.size())
               + " seat(s) but is not a capsule (crew_capacity 0)";
    }
    // a live board refuses a full capsule; a load must too
    if((int)saved.size() > pd.crew_capacity) {
        return "load: '" + shipName + "' capsule '" + pd.name + "' has "
               + std::to_string(saved.size()) + " seat(s), more than its "
               + std::to_string(pd.crew_capacity) + "-seat capacity";
    }
    /* Explicit seat_slot values must be in range and unique. addSeat would
       refuse the second claim of a slot only once the capsule is BUILT, which
       on a cross-system load is after the switch already tore the career down
       (#305). The capacity rule above cannot see this: two entries can name
       the same slot while the count still fits. */
    std::set<int> namedSlots;
    for(const SavePart &sp : saved) {
        if(sp.seat_slot < 0) { continue; }
        if(sp.seat_slot >= pd.crew_capacity) {
            return "load: '" + shipName + "' capsule '" + pd.name
                   + "' names seat slot " + std::to_string(sp.seat_slot)
                   + " but has only " + std::to_string(pd.crew_capacity)
                   + " seat(s)";
        }
        if(!namedSlots.insert(sp.seat_slot).second) {
            return "load: '" + shipName + "' capsule '" + pd.name
                   + "' has two seats naming slot " + std::to_string(sp.seat_slot);
        }
    }
    for(const SavePart &sp : saved) {
        const PartDef *sd = cat.find(sp.part);
        if(sd == nullptr) {
            return "load: '" + shipName + "' seat part '" + sp.part
                   + "' is not in the parts file";
        }
        /* A seat is a PERSON, and only a kerbal-type Part is one
           (Part::isContainedPerson). Anything else here is a hand-edited file,
           not a game state. */
        if(sd->type != "kerbal") {
            return "load: '" + shipName + "' seat part '" + sp.part + "' is a '"
                   + sd->type + "' part, not a kerbal seat";
        }
        /* The type check above makes a virtual def unreachable in practice -- a
           fuel_link marker carries no mass, so minting one asserts in
           make_part -- but nothing in the catalog says a marker cannot be
           kerbal-typed, so guard it here like the other three arrays. */
        if(std::string why = refuseVirtualPartDef(
               *sd, "'" + shipName + "' seat part '" + sp.part + "'");
           !why.empty()) {
            return why;
        }
        if(std::string why = refuseBadContents(
               sp.fuel, "'" + shipName + "' seat part '" + sp.part + "'");
           !why.empty()) {
            return why;
        }
        /* A seat cannot hold seats, so a nested array is corruption rather than
           a state the game can be in -- and dropping it silently would lose a
           person. */
        if(!sp.seats.empty()) {
            return "load: '" + shipName + "' seat part '" + sp.part + "' has "
                   + std::to_string(sp.seats.size()) + " seat(s) of its own";
        }
        // A suit carries pockets, and buildSeatParts fills them (saveSeatPart
        // writes them back), so the same inventory rules apply one level down.
        if(std::string why = validateInventoryArray(cat, shipName, *sd, sp.inventory);
           !why.empty()) {
            return why;
        }
    }
    return "";
}

/* The inventory-array rules, world-free, recursing through nested containers
   exactly as buildInventoryItems does. Deliberately NOT the uid rules: an item's
   uid never enters savedUidToPart, so refusing a repeated item uid here would
   reject saves that load today. */
static std::string validateInventoryArray(const PartsCatalog &cat,
                                          const std::string &shipName,
                                          const PartDef &pd,
                                          const std::vector<SavePart> &saved) {
    // a live add refuses a full container; a load must too
    if((int)saved.size() > pd.inventory_capacity) {
        return "load: '" + shipName + "' part '" + pd.name + "' holds "
               + std::to_string(saved.size()) + " inventory item(s), more than its "
               + std::to_string(pd.inventory_capacity) + "-slot capacity";
    }
    for(const SavePart &si : saved) {
        /* Seats belong to capsules, and buildSeatParts only ever runs for an
           ATTACHED part -- so a `seats` array on an inventory item (or on a
           nested container) has nowhere to be parked. Dropping it would lose a
           person without a word. */
        if(!si.seats.empty()) {
            return "load: '" + shipName + "' inventory item '" + si.part + "' holds "
                   + std::to_string(si.seats.size())
                   + " seat(s); only a capsule has seats";
        }
        const PartDef *ipd = cat.find(si.part);
        if(ipd == nullptr) {
            return "load: '" + shipName + "' inventory item '" + si.part
                   + "' is not in the parts file";
        }
        if(std::string why = refuseVirtualPartDef(
               *ipd, "'" + shipName + "' inventory item '" + si.part + "'");
           !why.empty()) {
            return why;
        }
        if(std::string why = refuseBadContents(
               si.fuel, "'" + shipName + "' inventory item '" + si.part + "'");
           !why.empty()) {
            return why;
        }
        /* A kerbal-type part is a person, not cargo. Parked anywhere other than
           a capsule it is a seat occupant in a non-capsule, which
           checkPartInvariants refuses -- and rebuildCompound asserts on that, so
           the save would abort the process. A hand-edited save is still just
           data: refuse it here, where refusing is an option. */
        if(ipd->type == "kerbal") {
            return "load: '" + shipName + "' inventory item '" + si.part
                   + "' is a crew part, not cargo";
        }
        if(std::string why = validateInventoryArray(cat, shipName, *ipd, si.inventory);
           !why.empty()) {
            return why;
        }
    }
    return "";
}

// Rebuild `saved` (and its nested items) as items of `container`. Throws on an
// unknown def or over-capacity; items wired before the throw hang off
// `container`, so the caller frees them with the owning vehicle.
void buildInventoryItems(Game &g, const std::vector<SavePart> &saved,
                         Part *container, const std::string &shipName) {
    /* Every rule but the wiring lives in validateInventoryArray, which
       preflightSave also runs before a cross-system switch (#302). */
    if(std::string why = validateInventoryArray(g.parts, shipName, *container->def,
                                                saved); !why.empty()) {
        throw std::runtime_error(why);
    }
    const PartsCatalog &cat = g.parts;
    for(size_t i = 0; i < saved.size(); i++) {
        const SavePart &si = saved[i];
        const PartDef *pd = cat.find(si.part);   // validated above
        Part *item = make_part(*pd, si.hull_margin,
                               &si.fuel, &si.experiments, si.id, g.partsshader);
        container->contents.push_back(item);
        item->container = container;
        item->owner = container->owner;   // the vehicle the container is on
        buildInventoryItems(g, si.inventory, item, shipName);
    }
}

/* One SavePart -> a suit Part: body + def + fuel + findings + the identity it
   OWNS (Part::kerbal). A capsule's seat occupant and a kerbal standing on the
   home pad are the same Part; only the hold edge differs, so each caller
   validates and wires its own. `rosterSrc` is the roster entry the save names,
   which the caller has already refused if the roster has no such entry: the
   roster owns the spelling, the skills and the shade, so there is no other
   identity a suit could be built with (#394). */
Part *makeSuitPart(Game &g, const SavePart &sp, const PartDef *pd,
                   const KerbalProfile &rosterSrc) {
    Part *suit = make_part(*pd, sp.hull_margin,
                           &sp.fuel, &sp.experiments, sp.id, g.partsshader);
    suit->kerbal = std::make_unique<KerbalProfile>(rosterSrc);
    return suit;
}

/* Rebuild `saved` as the seat occupants (part.h) of the capsule `cap`: suit
   Parts parked in `cap->seats` and owned by the capsule, so it frees them.
   No Kerbal vehicle exists until someone goes EVA (Game::kerbalEVA). Throws to
   refuse the load on a non-capsule, an over-full capsule, a non-kerbal part or a
   roster id the roster has no entry for: a hand-edited save is still just data,
   and refusing is an option HERE -- parking anything else in a capsule breaks
   checkPartInvariants, which rebuildCompound asserts on two calls later.
   Called before Vehicle::finalize, so the compound already carries the crew
   mass (Part::effectiveMass reads the seats edge). */
void buildSeatParts(Game &g, const std::vector<SavePart> &saved, Part *cap,
                    const std::string &shipName) {
    if(saved.empty()) { return; }   // the overwhelmingly common case
    /* The shape rules live in validateSeatArray, which preflightSave also runs
       before a cross-system switch (#302). What stays here needs the roster or
       the built capsule. */
    if(std::string why = validateSeatArray(g.parts, shipName, *cap->def, saved);
       !why.empty()) {
        throw std::runtime_error(why);
    }
    for(size_t i = 0; i < saved.size(); i++) {
        const SavePart &sp = saved[i];
        /* Identity lives in the roster, so naming one means finding it there:
           rebuilding past a missing entry would silently strip that person's
           skills and name. Same rule and same words as preflightSave (#302). */
        if(std::string why = refuseUnknownRosterId(g.roster, sp.seat_profile,
                                                  "'" + shipName + "' seat");
           !why.empty()) {
            throw std::runtime_error(why);
        }
        const KerbalProfile *found = g.roster.find(sp.seat_profile);
        assert(found != nullptr);   // validateSeatArray refused otherwise
        Part *suit = makeSuitPart(g, sp, g.parts.find(sp.part), *found);
        /* The seat edge before the pockets: buildInventoryItems copies the
           container's owner onto each item. A throw leaves everything wired into
           the capsule, which the caller's rollback frees with the ship. */
        if(!cap->addSeat(suit, (sp.seat_slot >= 0) ? (size_t)sp.seat_slot : (size_t)-1)) {
            delete suit;
            throw std::runtime_error("load: '" + shipName + "' capsule '"
                                     + cap->def->name + "' has no free seat for '"
                                     + sp.part + "'");
        }
        suit->owner = cap->owner;   // the vehicle the capsule rides
        buildInventoryItems(g, sp.inventory, suit, shipName);
        printf("[crew] loaded '%s' aboard '%s'\n",
               seatName(suit).c_str(), shipName.c_str());
    }
}

// Recursive count: the load summary prints the BUILT total, so a silently
// dropped nested item shows up as a smaller number. A seat occupant is crew,
// not cargo, so it is not counted -- but what its suit carries is.
size_t countPartInventory(Part *p) {
    size_t n = 0;
    for(Part *c : p->contents) {
        n += countPartInventory(c);
        n++;
    }
    for(Part *suit : p->seats) {
        if(suit != nullptr) { n += countPartInventory(suit); }
    }
    return n;
}

// ---- capture (Game -> SaveShip) --------------------------------------------

SaveShip saveShipFromVehicle(Vehicle *v,
                             const std::map<const Vehicle *, std::string> &slugs) {
    SaveShip s;
    s.name = v->displayName();
    s.defPath = v->defPath;
    s.is_crew = v->isEva();
    s.flog = v->flog;
    if(s.is_crew) {
        /* A Kerbal vehicle exists ONLY while walking (eva.h): a seated person is
           a seat on a capsule Part and is captured in that part's `seats`. */
        Kerbal *k = static_cast<Kerbal *>(v);
        assert(k->name.empty());   // displayName() owns the spelling
        s.profile_id = k->profileId();
        /* Writing 0 here would produce a save this file's own loader refuses, so
           catch it on the way out instead (#394). */
        assert(s.profile_id != 0 && "a walker wears no roster entry");
        s.pose.body = (v->m_parent != nullptr) ? v->m_parent->name : "";
        s.pose.rotating = v->frame->isRotFrame();
        s.pose.building = (v->frame->building != nullptr) ? v->frame->building->id : "";
        v->frameS(s.pose.pos, s.pose.rot);
        s.pose.vel = v->GetVel();
        s.pose.angvel = GetAngVelocity(v->hull);
        s.onRails = v->onRails;
        /* The pose holds the ATTITUDE the space law was chasing, but that law
           steers toward camera-facing + this offset every substep: without it
           the suit slews back to camera-facing on load (see Kerbal::applyEva). */
        s.view_yaw = k->viewYawOffset();
        s.ladder_uid = k->ladderGrip();
        // part 0 is the suit; without this a partly-burned tank re-seeds full
        if(!v->parts.empty()) {
            for(int r = 0; r < (int)ResourceType::Num; r++) {
                s.suit_fuel.push_back(v->parts[0]->resources.current[r]);
            }
            for(Part *c : v->parts[0]->contents) {
                s.suit_inventory.push_back(saveItemPart(c));
            }
            s.suit_experiments = v->parts[0]->experiments;
        }
        return s;
    }
    s.home = (v->home != nullptr) ? v->home->name : "";
    s.scenario = (v->scenario != nullptr) ? v->scenario->name : "";
    for(size_t i = 0; i < v->parts.size(); i++) {
        Part *p = v->parts[i];
        SavePart sp;
        sp.part = p->def->name;
        sp.uid = p->uid;
        sp.id = p->id;
        sp.parent = (p->parent != nullptr) ? p->parent->uid : 0;
        sp.stage = p->stage;
        sp.chute = p->chute;
        sp.trim = p->trimDeg;   // #492: as the pilot left it
        sp.pos = p->localPos;
        sp.rot = p->localRot;
        sp.hull_margin = p->body->hull_margin;
        /* #456: the SHAPE this part's pose was solved between. Recorded for
           every part of a vessel, not just the children: a child's pose was
           solved against its PARENT's shape, and the parent's own entry is the
           only place that records it. */
        sp.geom = geomFingerprintHex(p->def->geom_fingerprint);
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            sp.fuel.push_back(p->resources.current[r]);
        }
        sp.experiments = p->experiments;
        for(Part *c : p->contents) {
            sp.inventory.push_back(saveItemPart(c));
        }
        /* Seat occupants (part.h) ride in the part that holds them: a person
           is a seat on a capsule, not a vehicle of their own. */
        for(Part *suit : p->seats) {
            if(suit != nullptr) {
                sp.seats.push_back(saveSeatPart(suit));
            }
        }
        s.parts.push_back(sp);
    }
    for(size_t k = 0; k < v->fuelLinks.size(); k++) {
        SaveFuelLink lk;
        lk.from = v->fuelLinks[k].from->uid;
        lk.to = v->fuelLinks[k].to->uid;
        s.fuel_links.push_back(lk);
    }
    if(v->controller != nullptr) { s.controller = v->controller->uid; }

    // the pose in the ship's CURRENT frame
    s.pose.body = (v->m_parent != nullptr) ? v->m_parent->name : "";
    s.pose.rotating = v->frame->isRotFrame();
    s.pose.building = (v->frame->building != nullptr) ? v->frame->building->id : "";
    v->frameS(s.pose.pos, s.pose.rot);
    s.pose.vel = v->GetVel();
    s.pose.angvel = GetAngVelocity(v->hull);

    s.onRails = v->onRails;
    s.throttle = v->throttle();   // m_thrust is a per-tick "fired" flag
    s.active_stage = v->activeStage();
    s.total_stages = v->numStages();
    s.slew_request = (int)v->slewRequestMode();
    s.slew_free_dir = v->slewFreeDir();   // the aim travels with a SlewFree latch (#606)
    s.brakes_on = v->brakesOn;
    s.gear_stowed = v->gearStowed;   // #1305
    s.wheels_enabled = v->wheels_enabled;
    s.surfaces_enabled = v->surfaces_enabled;
    s.rcs_attitude_enabled = v->rcs_attitude_enabled;   // #595
    s.tvc_enabled = v->tvc_enabled;   // #768
    s.sas_turn_rate = v->sas_turn_rate;                 // #678
    s.rcs_thrust_frac = v->rcs_thrust_frac;             // #1067
    s.rcs_attitude_frac = v->rcs_attitude_frac;         // #1124

    for(size_t k = 0; k < v->seams.size(); k++) {
        SaveDock dk;
        dk.port = v->seams[k].port->uid;
        dk.root = v->seams[k].root->uid;
        dk.name = v->seams[k].name;
        /* The docked vessel's orders ride the seam (#657), so a save between the
           dock and the undock does not silently reset what comes back. */
        dk.wheels_enabled = v->seams[k].wheels_enabled;
        dk.surfaces_enabled = v->seams[k].surfaces_enabled;
        dk.rcs_attitude_enabled = v->seams[k].rcs_attitude_enabled;
        dk.tvc_enabled = v->seams[k].tvc_enabled;
        dk.sas_turn_rate = v->seams[k].sas_turn_rate;
        dk.rcs_thrust_frac = v->seams[k].rcs_thrust_frac;   // #1067
        dk.rcs_attitude_frac = v->seams[k].rcs_attitude_frac;   // #1124
        dk.gear_stowed = v->seams[k].gear_stowed;               // #1305
        s.docks.push_back(dk);
    }
    /* Every ship delete clears the other ships' dock intents first (game.cpp),
       so a non-null target is in Game::vehicles. Assert it: the slug map is
       keyed by pointer, so a recycled address would resolve to a VALID slug for
       the wrong ship, and the lenient fallback below would hide that. */
    assert(v->dockTargetShip == nullptr || slugs.count(v->dockTargetShip) != 0);
    /* A dock INTENT, not a seam: if the target somehow has no slug, dropping
       the intent loses nothing the player cannot re-target. */
    s.dock_target_ship = slugOf(slugs, v->dockTargetShip);
    s.dock_target_port = (v->dockTargetPort != nullptr) ? v->dockTargetPort->uid : 0;
    s.dock_arm_port = (v->dockArmPort != nullptr) ? v->dockArmPort->uid : 0;
    return s;
}

// ---- restore (SaveShip -> Game) --------------------------------------------

/* A save's body names resolve against the world they land in. A NON-EMPTY name
   the system lacks is a dangling reference -- the body was renamed or removed
   under the save -- and substituting a different body re-reads the saved
   position in the wrong frame. Reproduced: a ship parked 10 km above Minmus
   loads 540 km inside Kerbin and the game reports it as "flying low" (#303).
   Every other layer already refuses this (system.cpp's orbit and home lookups,
   buildings.cpp, --startship); the save layer was the one that papered over it.

   An EMPTY name is not dangling: the writer emits "" for a vehicle with no home
   or no SOI parent, so the caller keeps its fallback. */
static TerrainBody *resolveBody(const System &sys, const std::string &name,
                                const std::string &what, const char *field) {
    TerrainBody *b = sys.find(name);
    if(b == nullptr) {
        throw std::runtime_error("load: " + what + " has a " + field
                                 + " body '" + name
                                 + "' that is not in this system");
    }
    return b;
}

/* The frame a saved pose is expressed in (#850): a building's bubble when the
   pose names one, else the body's rot/inertial node. A building id the body no
   longer carries is refused loudly, not dropped at the body centre -- the
   #302 rule for references a save cannot resolve. */
static Frame *resolvePoseFrame(TerrainBody *pb, const SavePose &pose,
                               const std::string &who) {
    if(pose.building.empty()) {
        return pose.rotating ? pb->rot_frame : pb->frame;
    }
    for(StaticBuilding *sp : pb->pads) {
        if(sp->id == pose.building && sp->frame != nullptr) { return sp->frame; }
    }
    throw std::runtime_error("load: " + who + " has a pose in building '"
                             + pose.building + "' that " + pb->name
                             + " does not carry");
}

/* What one saved part adds to the mass of the Body it hangs off: its def's dry
   mass plus the contents THIS file names, plus everything parked inside it. The
   recursion is not decoration -- Part::effectiveMass (part.h) is the number the
   physics is handed, and it walks `contents` and `seats` exactly this way, so a
   ship's total has to cover the same tree. Sum only the attached parts and the
   #547 door is a lower bound: a capsule with legal-looking tanks and a 1e308
   suit in its couch still reaches the principal-axis solve as +inf. A nested
   entry whose def is no longer in the catalog adds nothing here and is refused
   by validateSeatArray / validateInventoryArray, which the caller runs next. */
static double savedSubtreeMass(const PartsCatalog &cat, const SavePart &sp) {
    double m = 0.0;
    if(const PartDef *pd = cat.find(sp.part)) { m += partSavedMass(pd->mass, sp.fuel); }
    for(const SavePart &seat : sp.seats) { m += savedSubtreeMass(cat, seat); }
    for(const SavePart &item : sp.inventory) { m += savedSubtreeMass(cat, item); }
    return m;
}

/* The save checks that need no world: a uid present, unique within the ship and
   across the whole save, every part name still in the catalog, every parent uid
   already seen (the writer emits parents before children), and every uid the ship
   references -- controller, fuel link, dock seam -- one of its own parts. Returns
   "" when the ship is loadable, else the reason in the same words the builders
   used to throw, so both paths refuse identically.

   buildShipFromSaveParts relies on this; preflightSave runs it over the whole
   save BEFORE a cross-system switch tears the running game down (#302).
   `note` (optional) takes the one sentence a ship whose geometry has moved (or
   predates the key) deserves; the caller that is actually loading prints it, so
   a path that preflights and then builds says it once rather than twice, and a
   load that later refuses a different ship never prints a promise it will not
   keep. `allowDrift` (--allow-part-geom-drift) downgrades a mismatch to that
   note: the shapes moved, the poses are what the save recorded, and the player
   asked to fly it. */
static std::string validateShipParts(const SaveShip &s, const PartsCatalog &cat,
                                     std::set<uint64_t> &saveUids,
                                     bool allowDrift,
                                     std::string *note = nullptr) {
    /* A hull ship with no parts is a hole, not an empty craft: every check below
       passes vacuously and buildShipFromSaveParts goes on to place a compound
       body that was never built -- Vehicle::placeShip feeds a null hull to
       setPosRot and the load segfaults (measured: exit 139, no message, stdout
       never flushed). It belongs HERE rather than in the parser: the crew branch
       of saveShipFromJson returns with parts empty by design (a person's suit
       comes from the def, never from this array), and a partless SaveShip is a
       normal thing for a unit test to poke at one layer below the loaders.
       preflightSave and buildShipFromSaveParts both call this, so the same-system
       boot --load path that runs no preflight is covered too (#306). */
    if(!s.is_crew && s.parts.empty()) {
        return "load: saved ship '" + s.name + "' has no parts";
    }
    std::set<uint64_t> prior;   // uids at earlier indices of THIS ship
    /* The uids that are somebody's parent. Together with a part's own parent
       field, that is the set of parts whose SHAPE a saved pose was solved
       between. The only thing it excludes is a ship with one part and no seam
       to anybody -- nothing was solved between two shapes, so retouching that
       part's mesh must not cost the save. (A walking kerbal is not that case:
       an is_crew ship never comes here at all, it goes to buildKerbalFromSave.) */
    std::set<uint64_t> parents;
    for(const SavePart &sp : s.parts) {
        if(sp.parent != 0) { parents.insert(sp.parent); }
    }
    /* Running launch mass of the ship this is building (#547). */
    double shipMass = 0.0;
    /* ... and the running pose spread of the same parts (#582), fed the masses the
       compound is actually handed (effectiveMass counts the tree under a part, and
       that tree rides at the part's own pose, so it belongs in this sum too). */
    SavedPoseSum pose;
    for(size_t i = 0; i < s.parts.size(); i++) {
        const SavePart &sp = s.parts[i];
        /* Refuse rather than guess: uid 0 is a save predating part identity,
           a repeated uid is a corrupt or hand-edited file. */
        if(sp.uid == 0) {
            return "load: saved ship '" + s.name + "' part '" + sp.id
                   + "' has no uid (save predates part identity)";
        }
        if(prior.count(sp.uid) != 0) {
            return "load: saved ship '" + s.name + "' has two parts with uid "
                   + std::to_string(sp.uid);
        }
        /* A hand-edited stage of a million is not a design decision, and it is not
           harmless. It does NOT cost anything in the staging preview -- that pass
           runs over a BuildShip in the VAB (gameui.cpp:4946), whose stages come from
           the ship-def loader, which bounds this same number. What a save's big stage
           does is quieter, and it starts with the counter: Vehicle::finalize() starts
           activeStage_ at the HIGHEST stage any part carries (vehicle.cpp:1650-1658),
           so an outlier label BECOMES the top of the sequence. Its decoupler or chute
           then fires on the FIRST stage press -- those gates are `p->stage == stage`
           (vehicle.cpp:3438, 1967) -- while the stages the ship was built with sit
           ~999,994 presses away, since advanceStage() steps the counter down one at a
           time (vehicle.cpp:1961). Meanwhile producedThrust() skips thrusters with
           `p->stage < as` (vehicle.cpp:1985), so the real engines make no thrust until
           the counter grinds down to them, while an outlier ENGINE is live from the
           frame the ship loads and can never be cut. The part popup prints the number
           too (gameui.cpp:2466). Same ceiling as the ship-def loader and the VAB stage
           box. The ship's OWN counters (active_stage / total_stages) are unbounded and
           unvalidated, which is #518. */
        if(std::string why = refuseSavedStage(sp.stage, kMaxStage); !why.empty()) {
            return "load: saved ship '" + s.name + "' part '" + sp.id + "' " + why;
        }
        const PartDef *spd = cat.find(sp.part);
        if(spd == nullptr) {
            return "load: saved ship '" + s.name + "' has a part '" + sp.part
                   + "' that is no longer in the parts file";
        } else if(std::string why = refuseVirtualPartDef(
                      *spd, "saved ship '" + s.name + "' part '" + sp.id + "'");
                  !why.empty()) {
            return why;
        }
        /* #456: a save keeps the SOLVED poses, never the attach edge that
           produced them, so nothing else can tell a still-true pose from one the
           parts file has since moved. a27bcd1 is the repro: the wing's mesh went
           2x2 -> 4x2 and its radius 1.0 -> 2.0, and every save written before it
           reloads with its wings 1 m inside the fuselage, +30 kg and +6 m2 of
           lift each, with nothing said. Refuse the ship -- the alternative is
           flying a vessel nobody built. */
        if(sp.parent != 0 || parents.count(sp.uid) != 0) {
            const std::string now = geomFingerprintHex(spd->geom_fingerprint);
            if(sp.geom.empty()) {
                /* Unverifiable rather than wrong: refuse nothing over it, or
                   every save predating this key would die, but say so once per
                   ship -- the next save from that game pins it, and until then
                   the player is one parts-file edit from a reshaped ship. */
                if(note != nullptr && note->empty()) {
                    *note = "saved ship '" + s.name + "' records no part"
                            " geometry, so a parts-file or mesh change since it"
                            " was written can rebuild it reshaped with nobody"
                            " told (it predates the check). Re-save it to pin"
                            " its geometry.";
                }
            } else if(sp.geom != now) {
                const std::string moved
                    = "saved ship '" + s.name + "' part '" + sp.id
                      + "' is the part '" + sp.part + "', whose geometry is not"
                      + " what this save recorded (it recorded " + sp.geom
                      + ", the parts file now says " + now + ")";
                if(!allowDrift) {
                    return "load: " + moved
                           + ". A save keeps solved part positions, so this ship"
                           + " would rebuild reshaped -- rebuild it in the VAB,"
                           + " or pass --allow-part-geom-drift to load it as it"
                           + " was saved and see what it flies like.";
                }
                if(note != nullptr && note->empty()) {
                    *note = moved
                            + ": loading it anyway (--allow-part-geom-drift),"
                            + " so its parts sit where the save put them against"
                            + " shapes that have since moved.";
                }
            }
        }
        if(std::string why = refuseBadContents(
               sp.fuel, "saved ship '" + s.name + "' part '" + sp.part + "'");
           !why.empty()) {
            return why;
        }
        /* Every part the file names is legal on its own -- the catalog refused an
           over-large capacity (#530), and refuseBadContents above refuses a negative
           or NaN amount -- but a ship is ONE Body and these ADD. Two tanks at 1e308
           give Bullet an infinite compound mass, and its principal-axis solve answers
           that with a NaN inertia tensor and NaN centre of mass (measured in #547):
           the ship would fly unrotatable rather than say so. So the total gets a door
           at the level the quantity is meaningful, in the same "no invented ceiling"
           style as that gate. The tree below the part counts too, because that is what
           the Body is handed (savedSubtreeMass). */
        const double subtree = savedSubtreeMass(cat, sp);
        shipMass += subtree;
        if(std::string why = refuseSavedShipMass(shipMass, sp.id); !why.empty()) {
            return "load: saved ship '" + s.name + "' " + why;
        }
        /* The same door for the poses (#582): a finite mass at an absurd distance
           passes the total above and still overflows what the principal-axis solve
           forms -- the tensor weighs a SQUARED offset, and `centre += pos * mass`
           overflows before that. SavedPoseSum spells the arithmetic; the part named
           is where the running sum tipped, exactly as above. */
        pose.add(sp.pos, subtree);
        if(std::string why = refuseSavedPose(pose, sp.id); !why.empty()) {
            return "load: saved ship '" + s.name + "' " + why;
        }
        if(i > 0 && prior.count(sp.parent) == 0) {
            return "load: saved ship '" + s.name + "' part '" + sp.id
                   + "' has an unknown parent uid " + std::to_string(sp.parent);
        }
        prior.insert(sp.uid);
        if(saveUids.insert(sp.uid).second == false) {
            return "load: two ships claim part uid " + std::to_string(sp.uid);
        }
    }
    /* References the ship resolves against its OWN uid set. The builders look
       these up the same way, so checking them here is free -- and it is what
       keeps a corrupt file from costing a career on the cross-system path. */
    if(s.controller != 0 && prior.count(s.controller) == 0) {
        return "load: saved ship '" + s.name + "' names a controller uid "
               + std::to_string(s.controller) + " it does not have";
    }
    /* The latched Autopilot mode is an enum and a save is hand-editable data. The
       loader clamps it as well (Vehicle::restoreSlewRequest), but the rule here is to
       refuse corruption where it is found rather than quietly load a state the game
       never wrote: a non-mode latches on wake, leaves the ship off the rails with
       nothing to aim at, and the player loses the ability to turn it. */
    if(!slewModeOk(s.slew_request)) {
        return "load: saved ship '" + s.name + "' latches autopilot mode "
               + std::to_string(s.slew_request) + ", which is not a mode";
    }
    /* #678's dial, from the same hand-editable source. The why and its NaN test live
       in refuseSavedSasRate (save.h) so a test can pin the sentence. */
    if(std::string why = refuseSavedSasRate(s.sas_turn_rate); !why.empty()) {
        return "load: saved ship '" + s.name + "' has " + why;
    }
    if(std::string why = refuseSavedRcsFrac(s.rcs_thrust_frac); !why.empty()) {
        return "load: saved ship '" + s.name + "' has " + why;   // #1067
    }
    if(std::string why = refuseSavedRcsAttFrac(s.rcs_attitude_frac); !why.empty()) {
        return "load: saved ship '" + s.name + "' has " + why;   // #1124
    }
    for(const SaveFuelLink &fl : s.fuel_links) {
        if(prior.count(fl.from) == 0 || prior.count(fl.to) == 0) {
            return "load: saved ship '" + s.name + "' has a fuel link between uids "
                   + std::to_string(fl.from) + " and " + std::to_string(fl.to)
                   + ", parts it does not have";
        }
    }
    for(const SaveDock &d : s.docks) {
        if(prior.count(d.port) == 0 || prior.count(d.root) == 0) {
            return "load: saved ship '" + s.name + "' has a dock seam ("
                   + std::to_string(d.port) + ", " + std::to_string(d.root)
                   + ") naming parts it does not have";
        }
        /* The seam carries a hull's orders (#657), so its dial faces the same test as
           the ship's above: the figure is copied onto the hull that leaves, and a
           poisoned one would poison that hull's laws from then on. Named by the same
           two uids as the check above -- a three-seam ship needs to say WHICH seam. */
        if(std::string why = refuseSavedSasRate(d.sas_turn_rate); !why.empty()) {
            return "load: saved ship '" + s.name + "' has a dock seam ("
                   + std::to_string(d.port) + ", " + std::to_string(d.root) + ") with " + why;
        }
        if(std::string why = refuseSavedRcsFrac(d.rcs_thrust_frac); !why.empty()) {
            return "load: saved ship '" + s.name + "' has a dock seam ("
                   + std::to_string(d.port) + ", " + std::to_string(d.root) + ") with " + why;
        }
        if(std::string why = refuseSavedRcsAttFrac(d.rcs_attitude_frac); !why.empty()) {
            return "load: saved ship '" + s.name + "' has a dock seam ("
                   + std::to_string(d.port) + ", " + std::to_string(d.root) + ") with " + why;
        }
    }
    return "";
}

/* The kerbal-def checks, world-free: what its suit holds, then that the def
   file exists and describes exactly one kerbal part. `def` (optional) takes the
   parsed def so the builder does not read the file twice. "" = fine.

   preflightSave runs this before a cross-system switch: a missing def used to
   throw only after the teardown, which cost the career (#302). */
static std::string validateKerbalDef(const SaveShip &s, const PartsCatalog &cat,
                                     ShipDef *def) {
    /* The suit's own tanks: buildKerbalFromSave copies suit_fuel straight into
       resources.current, so a negative amount is a negative-mass vehicle
       standing in the world (#389). */
    if(std::string why = refuseBadContents(s.suit_fuel,
                                           "saved kerbal '" + s.name + "'");
       !why.empty()) {
        return why;
    }
    ShipDef parsed;
    try {
        parsed = load_ship_def(resdir::path(s.defPath).c_str(), cat);
    } catch(const std::exception &e) {
        return e.what();
    }
    /* The same rule load_suit_def states for a suit, and it matters twice as
       much here: build_ship would happily build a four-part ship from a racer
       def and call the result a person. Its extra parts never reach the
       writer's suit_inventory, so they vanish on the next save, and
       Game::kerbalBoard asserts a kerbal has exactly one part the moment anyone
       boards. */
    if(parsed.parts.size() != 1) {
        return "load: kerbal '" + s.name + "' has def '" + s.defPath
               + "', which is not exactly one part (got "
               + std::to_string(parsed.parts.size()) + ")";
    }
    if(parsed.parts[0].def->type != "kerbal") {
        return "load: kerbal '" + s.name + "' has def '" + s.defPath
               + "', which is a '" + parsed.parts[0].def->type
               + "' part, not a kerbal";
    }
    /* A person is a ONE-part vehicle, so #547's total applies here too: the suit,
       what its tanks hold and what hangs in its pockets all land in one Body
       (buildKerbalFromSave), and the same principal-axis solve answers +inf with a
       NaN inertia. The pockets are rule-checked one level down by
       validateInventoryArray, which the caller runs after this returns. */
    double mass = partSavedMass(parsed.parts[0].def->mass, s.suit_fuel);
    std::string tip = parsed.parts[0].def->name;
    for(const SavePart &p : s.suit_inventory) {
        mass += savedSubtreeMass(cat, p);
        if(!std::isfinite(mass)) { tip = p.part; break; }
    }
    if(std::string why = refuseSavedShipMass(mass, tip); !why.empty()) {
        return "load: saved kerbal '" + s.name + "' " + why;
    }
    if(def != nullptr) { *def = std::move(parsed); }
    return "";
}

/* The crew-pool checks that need no world: a pool entry is a person standing on
   the pad, so it must be a known kerbal part carrying no seats of its own --
   the same rule buildSeatParts gives a seat (a non-kerbal here breaks
   checkPartInvariants; a nested seat array would silently lose a person). */
static std::string validateCrewPool(const std::vector<SavePart> &pool,
                                    const PartsCatalog &cat,
                                    const CrewRoster &roster) {
    for(const SavePart &sp : pool) {
        const PartDef *pd = cat.find(sp.part);
        if(pd == nullptr) {
            return "load: crew pool entry '" + sp.part
                   + "' is not in the parts file";
        }
        if(pd->type != "kerbal") {
            return "load: crew pool entry '" + sp.part + "' is a '" + pd->type
                   + "' part, not a kerbal";
        }
        if(std::string why = refuseBadContents(sp.fuel,
                                               "crew pool entry '" + sp.part + "'");
           !why.empty()) {
            return why;
        }
        if(!sp.seats.empty()) {
            return "load: crew pool entry '" + sp.part + "' has "
                   + std::to_string(sp.seats.size()) + " seat(s) of its own";
        }
        if(std::string why = refuseUnknownRosterId(roster, sp.seat_profile,
                                                  "crew pool entry '" + sp.part
                                                  + "'"); !why.empty()) {
            return why;
        }
        // What the suit carries: load_game fills its pockets with
        // buildInventoryItems under the name "crew pool", so same rules, same
        // words, one level down.
        if(std::string why = validateInventoryArray(cat, "crew pool", *pd,
                                                    sp.inventory); !why.empty()) {
            return why;
        }
    }
    return "";
}

// Parts are rebuilt from the SOLVED poses, not a re-derived attach spec: a
// docking seam's relative geometry is not recoverable from an attach spec.
// `savedUidToPart` (optional) is the caller's because it must span every ship
// file -- a dock target's port lives in another ship.
Vehicle *buildShipFromSaveParts(Game &g, const LoadWorld &w, const SaveShip &s,
                                std::map<uint64_t, Part *> *savedUidToPart,
                                std::vector<std::string> *notes) {
    const PartsCatalog &cat = g.parts;
    /* Validate before constructing: nothing to unwind, and the same walk is what
       preflightSave runs before a cross-system switch (#302). The geometry note
       is handed to the caller rather than printed here: a load builds every
       ship before it commits, and a "re-save it to pin its geometry" promise
       printed for ship A and then thrown over ship B describes a load that never
       happened. load_game says them once the world is really loaded. */
    std::set<uint64_t> saveUids;
    std::string geomNote;
    if(std::string why = validateShipParts(s, cat, saveUids,
                                           g.args.allow_part_geom_drift,
                                           &geomNote);
       !why.empty()) {
        throw std::runtime_error(why);
    }
    if(!geomNote.empty() && notes != nullptr) { notes->push_back(geomNote); }
    /* A bed name this build lacks reads as "no bed" (see resolveScenario), which
       is what a save with scenario "" already means -- but say it: the field is
       visible in the file, and a silently-vanishing bed name is the kind of thing
       that reads as a bug in the pose. */
    const ScenarioDef *scn = resolveScenario(s.scenario);
    if(!s.scenario.empty() && scn == nullptr && notes != nullptr) {
        notes->push_back("'" + s.name + "' names scenario '" + s.scenario
                         + "', which this build's bed table no longer has: "
                         "flying it where the save posed it");
    }
    Vehicle *v = new Vehicle;
    v->name = s.name;
    v->defPath = s.defPath;
    std::map<uint64_t, size_t> uidToIndex;
    std::map<uint64_t, Part *> uidToPart;   // controller / seams / fuel links
    for(size_t i = 0; i < s.parts.size(); i++) {
        const SavePart &sp = s.parts[i];
        const PartDef *pd = cat.find(sp.part);
        assert(pd != nullptr);   // validateShipParts refused it otherwise
        Part *p = make_part(*pd, sp.hull_margin,
                            &sp.fuel, &sp.experiments, sp.id, g.partsshader);
        // What only a save knows: where the part sits in the staging order and
        // whether its chute was deployed when the ship was saved.
        p->stage = sp.stage;
        p->chute = (sp.chute > 0) ? ChuteDeployed : ChuteStowed;
        /* And the trim the pilot had it at (#492) -- the live value, so a ship
           re-loaded from a save keeps its trimmed state even though the ship def it
           was built from never mentioned one. Clipped, not trusted: a save is player
           data (hand-edited, or written by a build with different parts), and the
           worst a wild number can do is hold a surface at full travel. clampTrim also
           drops a trim sitting on a part that cannot steer, which would otherwise be
           invisible, uneditable, and re-saved for ever. */
        p->trimDeg = pd->clampTrim(sp.trim);
        if(i == 0) {
            v->setRoot(p);
        } else {
            std::map<uint64_t, size_t>::const_iterator it = uidToIndex.find(sp.parent);
            assert(it != uidToIndex.end());   // validateShipParts refused it
            v->attach(p, it->second, sp.pos, sp.rot);
        }
        uidToIndex[sp.uid] = i;
        uidToPart[sp.uid] = p;
        if(savedUidToPart != nullptr
           && !savedUidToPart->insert(std::make_pair(sp.uid, p)).second) {
            /* This IS the cross-ship uid check on a same-system load: the
               validateShipParts call above gets a fresh set per ship, so its
               cross-ship half only bites in preflightSave, which that path never
               runs. The caller's map spans every ship, so it catches what the
               per-ship walk cannot. */
            delete v;   // ~Vehicle frees the parts, including p
            throw std::runtime_error("load: two ships claim part uid "
                                     + std::to_string(sp.uid));
        }
        // A refused item or seat frees through `delete v`: everything wired so
        // far hangs off p (items in its inventory, people in its seats) and goes
        // with it.
        try {
            buildInventoryItems(g, sp.inventory, p, s.name);
            buildSeatParts(g, sp.seats, p, s.name);
        } catch(const std::exception &) {
            delete v;
            throw;
        }
    }
    /* The tree is complete, so each attached part's shroud can be reported the
       way the def-spawn path reports its own (vehicle.cpp). A load that resolves
       no shroud loses a cylinder the player can see, and until #278's fold it
       resolved none at all -- silently. Hand-authored fixtures carry empty part
       ids, so the ship name goes on the line too, and it is flushed: a load that
       refuses further down (the controller check below) would otherwise take the
       line with it in a redirected run. */
    for(Part *p : v->parts) {
        if(p->shroud == nullptr) { continue; }
        printf("[shroud] %s: %s (%s over %s) ship='%s'\n", p->id.c_str(),
               v->hasChildBelow(p) ? "shrouded" : "bare",
               p->def->shroud.c_str(), p->def->mesh.c_str(), s.name.c_str());
        fflush(stdout);
    }
    /* A named controller missing from the ship is corruption: a silent
       fallback would fly the ship from the wrong part's axes. */
    if(s.controller != 0) {
        std::map<uint64_t, Part *>::const_iterator it = uidToPart.find(s.controller);
        if(it == uidToPart.end()) {
            delete v;
            throw std::runtime_error("load: saved ship '" + s.name
                                     + "' names a controller uid "
                                     + std::to_string(s.controller) + " it does not have");
        }
        v->controller = it->second;
    }
    for(size_t k = 0; k < s.fuel_links.size(); k++) {
        std::map<uint64_t, Part *>::const_iterator f = uidToPart.find(s.fuel_links[k].from);
        std::map<uint64_t, Part *>::const_iterator t = uidToPart.find(s.fuel_links[k].to);
        if(f == uidToPart.end() || t == uidToPart.end()) {
            delete v;
            throw std::runtime_error("load: saved ship '" + s.name + "' has a fuel link "
                                     "to an unknown part");
        }
        v->fuelLinks.push_back(Vehicle::FuelLink{ f->second, t->second });
    }
    /* The containment tree is complete here, so this is the last point where a
       bad one can still be REFUSED: finalize() -> rebuildCompound() asserts the
       same invariants, and an assert is not a refusal. A hand-edited save can
       nest parts deeper than checkContainmentTree's cap, or park a seat where no
       capsule is, and neither is reachable from the live game. The [part] lines
       already named the offender. */
    if(!v->checkPartInvariants()) {
        delete v;
        throw std::runtime_error("load: saved ship '" + s.name
                                 + "' has a broken containment tree (see [part] above)");
    }
    v->finalize();
    v->activeStage_ = s.active_stage;
    v->totalStages_ = s.total_stages;

    const std::string who = "saved ship '" + s.name + "'";
    /* An empty name is not dangling -- the writer emits "" for a vehicle with no
       home / no SOI parent -- but it is unreachable from a live save, so a load
       that lands here is a hand-authored file quietly re-parking the ship on
       another body. Say so (#303). */
    if(s.home.empty()) {
        printf("[load] '%s' saved no home body: using %s\n",
               s.name.c_str(), w.home->name.c_str());
        v->home = w.home;
    } else {
        v->home = resolveBody(w.sys, s.home, who, "home");
    }
    v->scenario = scn;
    // Vehicle::slot is deliberately NOT restored: the next placement recomputes it.
    v->sun = w.sun;
    // BEFORE setSoi, whose observe is then a no-op on the unchanged body.
    v->flog = s.flog;
    if(s.pose.body.empty()) {
        printf("[load] '%s' saved no pose body: placing around %s\n",
               s.name.c_str(), v->home->name.c_str());
    }
    TerrainBody *pb = s.pose.body.empty() ? v->home
                                          : resolveBody(w.sys, s.pose.body, who, "pose");
    v->setSoi(resolvePoseFrame(pb, s.pose, who), w.time);

    v->placeShip(s.pose.pos, s.pose.rot);
    v->setVelocity(s.pose.vel);
    SetAngVelocity(v->hull, s.pose.angvel);
    v->setThrottle(s.throttle);
    // The latch travels as the player's control state. (Parking itself no
    // longer depends on it: a ship parked on a platform rests at v=0 in the
    // building's bubble frame, #850.)
    v->brakesOn = s.brakes_on;
    /* The gear latch goes through its setter (#1305): a stowed hull's collision
       compound must be built WITHOUT the wheel shapes and with their mass folded onto
       the parts that carry them, so assigning the bit after finalize() would leave a
       hull that weighs the ship but still bumps on wheels nobody draws. */
    v->setGearStowed(s.gear_stowed);
    /* A SlewFree latch belongs to a mission law, and no law survives a load --
       Game::clearEphemeralState drops it (#612) -- so restoring the latch would
       give the hull a steering target with nothing behind it: it turns forever
       along the heading the mission last asked for, the SAS keys toggle a mode
       the player never set (nothing else latches SlewFree: the Autopilot window's
       rows and --autopilot's word list together name every mode except this one,
       and slewModeWords() leaves it out by construction), and a latched slew
       keeps a hull off rails for ever. Every other latch is the
       player's and travels. When an armed mission becomes saveable (#612 stage
       4), this is the line that changes -- and it must travel with the aim. */
    const SlewMode latched = (SlewMode)s.slew_request;
    v->restoreSlewRequest(latched == SlewFree ? SlewNone : latched);
    v->restoreSlewFreeDir(latched == SlewFree ? glm::dvec3(0.0)
                                              : s.slew_free_dir);   // #606
    v->wheels_enabled = s.wheels_enabled;
    v->surfaces_enabled = s.surfaces_enabled;   // #649's second door
    v->rcs_attitude_enabled = s.rcs_attitude_enabled;   // #595's third
    v->tvc_enabled = s.tvc_enabled;                     // #768's fourth
    v->sas_turn_rate = s.sas_turn_rate;                 // #678's dial
    v->rcs_thrust_frac = s.rcs_thrust_frac;             // #1067's
    v->rcs_attitude_frac = s.rcs_attitude_frac;         // #1124's

    /* Both parts of a seam must be present: skipping an unresolvable seam
       leaves the joint physically docked with no undock record, so the ship
       becomes permanently un-undockable. */
    for(size_t k = 0; k < s.docks.size(); k++) {
        std::map<uint64_t, Part *>::const_iterator portIt = uidToPart.find(s.docks[k].port);
        std::map<uint64_t, Part *>::const_iterator rootIt = uidToPart.find(s.docks[k].root);
        if(portIt == uidToPart.end() || rootIt == uidToPart.end()) {
            /* `v` has not been adopted into Game::vehicles yet (load_game
               commits the whole built list on success), so freeing it here
               strands nothing. */
            delete v;
            throw std::runtime_error("load: saved ship '" + s.name + "' has a dock seam ("
                                     + s.docks[k].name + ") naming a part it does not have");
        }
        /* Named designators: eight fields, five of them the same type, so a positional
           list here mis-assigns silently if a field is ever inserted in the middle.
           scene.cpp set the precedent. */
        v->seams.push_back(Vehicle::DockSeam{ .port = portIt->second, .root = rootIt->second,
                                              .name = s.docks[k].name,
                                              .wheels_enabled = s.docks[k].wheels_enabled,
                                              .surfaces_enabled = s.docks[k].surfaces_enabled,
                                              .rcs_attitude_enabled = s.docks[k].rcs_attitude_enabled,
                                              .tvc_enabled = s.docks[k].tvc_enabled,
                                              .sas_turn_rate = s.docks[k].sas_turn_rate,
                                              .rcs_thrust_frac = s.docks[k].rcs_thrust_frac,
                                              .rcs_attitude_frac = s.docks[k].rcs_attitude_frac,
                                              .gear_stowed = s.docks[k].gear_stowed });   // #1305
    }
    return v;
}

// build_ship's init() re-seeds the suit tank full, so the saved contents must
// be restored after it. A WALKING kerbal only -- a seated one is a `seats`
// element of its capsule's part entry, not a vehicle (part.h).
Kerbal *buildKerbalFromSave(Game &g, const LoadWorld &w, const SaveShip &s) {
    /* The roster is where identity lives, so a kerbal naming one must find it
       there: rebuilding past a missing entry would silently strip that person's
       skills and name. Checked before the build so a throw frees nothing but `k`
       itself. Same rule and same words as preflightSave (#302). */
    if(std::string why = refuseUnknownRosterId(g.roster, s.profile_id,
                                              "kerbal '" + s.name + "'");
       !why.empty()) {
        throw std::runtime_error(why);
    }
    const KerbalProfile *profile = g.roster.find(s.profile_id);
    assert(profile != nullptr);   // refuseUnknownRosterId above
    /* A ShipDef owns nothing, so throwing here frees nothing. The rule and its
       wording live in validateKerbalDef, which preflightSave also runs (#302). */
    ShipDef def;
    if(std::string why = validateKerbalDef(s, g.parts, &def); !why.empty()) {
        throw std::runtime_error(why);
    }
    Kerbal *k = new Kerbal;
    /* No name copy: the roster profile this kerbal wears owns the spelling, and
       Kerbal::displayName() reads it (eva.h). */
    k->defPath = s.defPath;
    k->scenario = nullptr;
    k->sun = w.sun;
    /* NOT home / frame / m_parent yet -- the saved pose decides them. `home`
       becomes the pose's own body below and setSoi sets frame + m_parent, so
       seeding all three to the save's home here was a store nothing between
       here and setSoi ever read (build_ship places off the hull AABBs and
       enterWorld only adds the shape). It read as meaningful and was not (#291). */
    /* build_ship can throw with parts attached; k is not in the load's
       `built` list yet, so the rollback would not free it. */
    try {
        // base 0 + no pad lift: the saved pose is applied below. Identity orient,
        // so the support vertical is frame S's own +Z (the pose is re-placed anyway).
        build_ship(k, def, g.partsshader, glm::dvec3(0.0), glm::dmat3(1.0), 0.0,
                   glm::dvec3(0.0, 0.0, 1.0));
    } catch(...) {
        delete k;
        throw;
    }
    /* Identity is owned by the suit Part (part.h), and it is the roster entry
       this kerbal names -- nothing else could mint a person (#394). */
    if(!k->parts.empty()) {
        k->parts[0]->kerbal = std::make_unique<KerbalProfile>(*profile);
    }
    // Only the contents -- effectiveMass() reads them from resources.current.
    if(!s.suit_fuel.empty() && !k->parts.empty()) {
        Part *suit = k->parts[0];
        for(size_t r = 0; r < s.suit_fuel.size() && r < (size_t)ResourceType::Num; r++) {
            suit->resources.current[r] = s.suit_fuel[r];
        }
    }
    if(!s.suit_experiments.empty() && !k->parts.empty()) {
        k->parts[0]->experiments = s.suit_experiments;
    }
    // The compound was built before the items existed: rebuild it.
    if(!s.suit_inventory.empty() && !k->parts.empty()) {
        try {
            buildInventoryItems(g, s.suit_inventory, k->parts[0], s.name);
        } catch(const std::exception &) {
            delete k;
            throw;
        }
        k->rebuildCompound();
    }
    // BEFORE either setSoi below, whose observe is then a no-op.
    k->flog = s.flog;
    k->restoreViewYaw(s.view_yaw);
    /* The ladder grip is remapped at the commit (the uid->Part map spans the
       whole save; parts are re-minted here, so the saved uid is not yet a live
       one). */
    /* Walking: the saved pose is the kerbal's own. A seated person is not a
       vehicle at all -- they are a `seats` element of their capsule (part.h),
       built by buildSeatParts. */
    TerrainBody *body = s.pose.body.empty()
        ? w.home
        : resolveBody(w.sys, s.pose.body, "saved kerbal '" + s.name + "'", "pose");
    k->home = body;
    k->setSoi(resolvePoseFrame(body, s.pose, "saved kerbal '" + s.name + "'"), w.time);
    k->placeShip(s.pose.pos, s.pose.rot);
    k->setVelocity(s.pose.vel);
    SetAngVelocity(k->hull, s.pose.angvel);
    /* NOT goOnRails here: the commit runs it after setTime + the heavy phase,
       because isGrounded reads terrain height and a build against an
       uninstalled system has no ground yet (#305). The save's `onRails` is
       restored in the commit's phase 2, like every ship. */
    /* The identity binding is the one fact about a loaded kerbal the vehicle
       list cannot show, so make it observable: a person who came back wearing
       the wrong roster entry is exactly what this line is there to catch. */
    printf("[crew] loaded '%s' on EVA\n", k->displayName().c_str());
    return k;
}

/* One roster entry, one wearer. A save that names one id twice LOADS -- both
   people print, both ride the compound -- and the duplicate only surfaces as a
   wrong pick or a shrink later. So refuse it here, where the ids are read.
   `pool` is the home pad's standing crew (save.json's crew_pool): they wear
   their ids too, and a pool entry clashing with another pool entry or with
   someone already in Game::vehicles is the same corruption. */
static void refuseDoubleClaim(const std::vector<Vehicle *> &built,
                              const std::vector<Part *> &pool) {
    std::set<uint64_t> worn;
    for(const Part *suit : pool) {
        if(suit == nullptr || suit->kerbal == nullptr) { continue; }
        if(std::string why = refuseDoubleClaimId(worn, suit->kerbal->id);
           !why.empty()) {
            throw std::runtime_error(why);
        }
    }
    for(const Vehicle *v : built) {
        if(v->isEva()) {
            if(std::string why = refuseDoubleClaimId(
                   worn, static_cast<const Kerbal *>(v)->profileId());
               !why.empty()) {
                throw std::runtime_error(why);
            }
            continue;
        }
        for(const Part *p : v->parts) {
            for(const Part *suit : p->seats) {
                if(suit == nullptr || suit->kerbal == nullptr) { continue; }
                if(std::string why = refuseDoubleClaimId(worn, suit->kerbal->id);
                   !why.empty()) {
                    throw std::runtime_error(why);
                }
            }
        }
    }
}

/* The roster swap in load_game belongs to its transaction. A load that refuses
   must leave the cast list the RUNNING world wears: the suits standing on the
   pad and the people in seats keep the profile ids they were minted with, so a
   roster that no longer names them makes the NEXT save one this very loader
   refuses ("crew pool entry names roster id N") -- a career the game wrote and
   cannot read. Restores the prior list on scope exit unless committed. */
struct RosterRollback {
    CrewRoster &roster;
    std::vector<KerbalProfile> prior;
    bool swapped = false;     // did this load actually replace the cast list?
    bool committed = false;

    explicit RosterRollback(CrewRoster &r) : roster(r), prior(r.profiles) { }
    void commit() { committed = true; }
    ~RosterRollback() {
        if(committed || !swapped) { return; }
        // Same voice as the other refusal diagnostics (Game::loadFrom): a
        // refused load says what it left alone.
        printf("[load] roster restored: %zu kerbal(s)\n", prior.size());
        fflush(stdout);
        roster.profiles = std::move(prior);
    }
};

/* The roster a load binds people to: the save's own when it carries one -- so a
   save stays itself after --kerbals is edited -- otherwise the running cast list
   (a save predating the roster). Every roster id the save names is looked up in
   THIS, so preflightSave must check against it too: checking the list standing
   now would refuse a save that merely disagrees with an edited data file, which
   is the exact thing a save carries its roster to survive (#302). */
CrewRoster rosterFromSave(const SaveMeta &meta, const CrewRoster &running) {
    if(meta.roster.empty()) { return running; }
    CrewRoster next;
    for(const SaveKerbal &sk : meta.roster) {
        KerbalProfile p;
        p.id = sk.id;
        p.name = sk.name;
        for(int r = 0; r < NumSkills; r++) { p.skill[r] = sk.skill[r]; }
        next.profiles.push_back(p);
    }
    return next;
}

} // namespace

// ---- the public entry points (declared in save.h) ---------------------------

void save_game(Game &g, const std::string &dir) {
    ensure_dir(dir);
    ensure_dir(dir + "/ships");
    SaveMeta meta;
    // the live system path; args.system_file is stale after a system swap
    meta.system = g.systemPath.empty() ? g.args.system_file : g.systemPath;
    meta.parts = g.args.parts_file;
    meta.experiments = g.args.experiments_file;
    meta.kerbals = g.args.kerbals_file;
    /* The roster travels in the save, so the people a save names are the people
       it saw -- editing kerbals.json afterwards cannot re-point an old save at
       different strangers. */
    for(const KerbalProfile &p : g.roster.profiles) {
        SaveKerbal sk;
        sk.id = p.id;
        sk.name = p.name;
        for(int r = 0; r < NumSkills; r++) { sk.skill[r] = p.skill[r]; }
        meta.roster.push_back(sk);
    }
    /* Unassigned kerbals standing on the home pad (the building pool). */
    if(StaticBuilding *home = homeCrewPad(g.sys)) {
        for(Part *suit : home->crew) {
            if(suit != nullptr) { meta.crew_pool.push_back(saveSeatPart(suit)); }
        }
    }
    meta.time = g.time;
    meta.time_accel = g.time_accel;
    meta.exhaust_scale = g.args.exhaust_scale;
    meta.hull_lift_scale = g.args.hull_lift_scale;
    meta.science_score = g.science.score;
    meta.recovered = g.science.recovered;
    meta.ascent_ask = g.ascent_ask;   // the Guidance window's fields, not a mission (#612 stage 2)
    meta.saved_at = nowString();

    /* The save's ships in slug order: every VEHICLE. A seated person is not in
       this list -- they are a `seats` element of their capsule's part entry
       (part.h), so a slug never names a person. Slugs follow spawn order, so a
       load that adopts in save order round-trips v0/v1/.. exactly. */
    const std::vector<Vehicle *> &vehicles = g.vehicles;
    /* Slugs for the WHOLE list first, before a single file is written: a
       ship's file references its dock target by slug, and the referent can sit
       later in the walk than the referrer. */
    std::map<const Vehicle *, std::string> slugs;
    for(size_t i = 0; i < vehicles.size(); i++) { slugs[vehicles[i]] = slug(i); }
    /* The active ship is a vehicle the player is flying, so it is in the list
       the walk just took. A miss means the two disagree, and "" would silently
       promote built.front() on the next load. */
    assert(g.ship == nullptr || slugs.count(g.ship) != 0);
    meta.active_ship = slugOf(slugs, g.ship);
    for(size_t i = 0; i < vehicles.size(); i++) {
        SaveShip s = saveShipFromVehicle(vehicles[i], slugs);
        meta.ships.push_back(slug(i));
        datadir::writeJson(dir + "/ships/" + slug(i) + ".json", saveShipToJson(s));
    }
    datadir::writeJson(dir + "/save.json", saveMetaToJson(meta));
    /* Drop ship files this game no longer has. A save directory is REUSED
       (quicksave rotation, Save-As), so a shrunk ship list leaves orphan
       ships/vN.json that nothing reads but that make the tree lie about its
       ships. No case pins the sweep yet (#309); a reused slot is where the
       stale file would show up. Done AFTER the writes, so a throw partway
       leaves the previous files alone rather than deleting first and writing
       half. */
    {
        namespace fs = std::filesystem;
        std::error_code ec;
        fs::directory_iterator it(dir + "/ships", ec), end;
        for(; !ec && it != end; it.increment(ec)) {
            const std::string ext = it->path().extension().string();
            /* A leftover <slug>.json.tmp is a writeJson that died between the
               write and the rename. Nothing ever reads it, so it is debris. */
            if(ext == ".tmp") {
                std::error_code rm;
                fs::remove(it->path(), rm);
                continue;
            }
            if(ext != ".json") { continue; }
            const std::string stem = it->path().stem().string();
            if(std::find(meta.ships.begin(), meta.ships.end(), stem)
               == meta.ships.end()) {
                std::error_code rm;
                fs::remove(it->path(), rm);
            }
        }
    }
    printf("Saved %zu ship(s) to %s (game '%s')\n", vehicles.size(), dir.c_str(),
           g.gameName.c_str());
}

/* True if the system has a VAB_LAUNCH_PAD. Checks the world_buildings list,
   not TerrainBody::pads, so it works on a system that is loaded but not yet
   installed (place_world_buildings is what fills pads -- and a cross-system
   preflight must not depend on it). Same data find_launch_site reads, one
   stage earlier. */
static bool systemHasCrewPad(const System &sys) {
    for(const WorldBuilding &w : sys.world_buildings) {
        if(w.hasFlag("VAB_LAUNCH_PAD")) { return true; }
    }
    return false;
}

/* Parse the whole save and run every check that can run before the world
   changes, building nothing. Deliberately the SAME parser, catalog, scenario
   table and validators the builders use, not a second set of rules: each check
   is one function that both paths call, so they cannot drift.

   `sys` is the system the ships will land in, so the body references check too --
   which is what keeps a dangling body name from costing the career behind the
   switch (#302), and from silently parking a ship inside the wrong body (#303).

   `roster` is here for the same reason: a save naming a roster entry the roster
   lacks used to be the builder's business only, so a CROSS-SYSTEM load of it
   switched systems -- tearing the running career down -- and only then refused.
   The ids are checked against the roster the LOAD will bind to (rosterFromSave),
   not the one standing now: a save carries its own cast list precisely so an
   edited --kerbals file cannot break it, and refusing that would be a new bug
   dressed up as a fix.

   What still throws only AFTER the switch is what genuinely needs a BUILT world:
   checkPartInvariants (the containment tree of a solved compound), Vehicle::
   addSeat refusing a slot the built capsule already used, and a part that parses
   but fails to build. Each costs a career on the cross-system path exactly as a
   dangling body name did, and each is a state the game cannot reach -- the rules
   above are the ones a hand-edited or older file hits. */
std::string preflightSave(const std::string &dir, const PartsCatalog &cat,
                          const System &sys, const CrewRoster &roster,
                          bool allowGeomDrift) {
    SaveMeta meta;
    try {
        meta = saveMetaFromJson(readJsonFile(dir + "/save.json"));
    } catch(const std::exception &e) {
        return e.what();
    }
    /* A standing cast needs somewhere to stand. load_game throws this once the
       ships are built, which on the cross-system path is after the switch
       already tore the running game down (#302). systemHasCrewPad, not
       homeCrewPad: the incoming system's pads are not placed yet. */
    if(!meta.crew_pool.empty() && !systemHasCrewPad(sys)) {
        return "load: the save has " + std::to_string(meta.crew_pool.size())
               + " kerbal(s) standing at the launch site, but this system has no "
               "VAB_LAUNCH_PAD to stand them on";
    }
    const CrewRoster bind = rosterFromSave(meta, roster);
    if(std::string why = validateCrewPool(meta.crew_pool, cat, bind);
       !why.empty()) {
        return why;
    }
    std::set<uint64_t> saveUids;   // spans every ship, as the load's map does
    /* Roster ids span every ship AND the pad's pool, so the set does too --
       refuseDoubleClaim checks the same rule over the built list, which is what
       a same-system load gets (#302). */
    std::set<uint64_t> claimed;
    for(const SavePart &sp : meta.crew_pool) {
        if(std::string why = refuseDoubleClaimId(claimed, sp.seat_profile);
           !why.empty()) {
            return why;
        }
    }
    for(size_t i = 0; i < meta.ships.size(); i++) {
        SaveShip s;
        try {
            s = saveShipFromJson(
                readJsonFile(dir + "/ships/" + meta.ships[i] + ".json"));
        } catch(const std::exception &e) {
            return e.what();
        }
        /* No note out of here: preflight is a pre-check, and the load that
           follows it says the sentence once (buildShipFromSaveParts →
           load_game). A cross-system switch that refuses here has not torn the
           running game down yet, which is the whole point of preflighting. */
        if(std::string why = validateShipParts(s, cat, saveUids, allowGeomDrift);
           !why.empty()) {
            return why;
        }
        if(s.is_crew) {
            ShipDef def;
            if(std::string why = validateKerbalDef(s, cat, &def); !why.empty()) {
                return why;
            }
            if(std::string why = refuseUnknownRosterId(bind, s.profile_id,
                                                      "kerbal '" + s.name + "'");
               !why.empty()) {
                return why;
            }
            if(std::string why = refuseDoubleClaimId(claimed, s.profile_id);
               !why.empty()) {
                return why;
            }
            /* A person's pockets hang off the one-part def validateKerbalDef
               just parsed -- buildKerbalFromSave fills them, and never reads the
               ship's `parts` array, which is why the walk below skips it. */
            if(!def.parts.empty()) {
                if(std::string why = validateInventoryArray(cat, s.name,
                                                           *def.parts[0].def,
                                                           s.suit_inventory);
                   !why.empty()) {
                    return why;
                }
            }
        } else {
            /* The seat and inventory rules the builders otherwise enforce only
               once a Part exists, from the same defs, plus the roster ids those
               builders look up (#302). */
            for(const SavePart &sp : s.parts) {
                const PartDef *pd = cat.find(sp.part);   // validateShipParts checked it
                if(std::string why = validateSeatArray(cat, s.name, *pd, sp.seats);
                   !why.empty()) {
                    return why;
                }
                if(std::string why = validateInventoryArray(cat, s.name, *pd,
                                                            sp.inventory);
                   !why.empty()) {
                    return why;
                }
                for(const SavePart &seat : sp.seats) {
                    if(std::string why = refuseUnknownRosterId(bind,
                                                              seat.seat_profile,
                                                              "'" + s.name
                                                              + "' seat");
                       !why.empty()) {
                        return why;
                    }
                    if(std::string why = refuseDoubleClaimId(claimed,
                                                            seat.seat_profile);
                       !why.empty()) {
                        return why;
                    }
                }
            }
        }
        /* No scenario check here: a bed name the table lacks is not a refusal
           (resolveScenario), and everything else about a scenario is inert once
           the save is being loaded rather than booted. */
        // The same rule and the same words the builders use. A crew file's
        // `home` is never read (saveShipFromJson returns before it), so "" there
        // is normal, not dangling.
        const std::string who = "saved ship '" + s.name + "'";
        try {
            if(!s.home.empty()) { resolveBody(sys, s.home, who, "home"); }
            if(!s.pose.body.empty()) {
                TerrainBody *pb = resolveBody(sys, s.pose.body, who, "pose");
                /* A bubble pose names a building (#850). The incoming system's
                   pads are not placed yet, so check the parsed instance list --
                   the same reference the placement will instantiate. */
                if(!s.pose.building.empty()) {
                    bool found = false;
                    for(const WorldBuilding &wb : sys.world_buildings) {
                        if(wb.body == pb->name && wb.id == s.pose.building) {
                            found = true;
                            break;
                        }
                    }
                    if(!found) {
                        return who + " has a pose in building '" + s.pose.building
                               + "' that " + pb->name + " does not carry";
                    }
                }
            }
        } catch(const std::exception &e) {
            return e.what();
        }
    }
    return "";
}

/* What a successful build produced, waiting to be installed. Nothing here is
   in the live world yet: on a cross-system load the incoming system is not
   even installed, so a refusal costs nothing (#305). Completes the opaque
   BuiltSave the header forward-declares.

   Owns the built vehicles and the pad's new pool. The destructor frees them,
   so a throw between a successful build and the commit cannot leak -- and
   discardSaveWorld is just `delete`. The roster swap rides along: a build
   that is never committed must put the running cast list back (the "career
   the game wrote and cannot read" failure). */
struct BuiltSave {
    SaveMeta meta;
    std::vector<SaveShip> saves;              // parsed, for the commit's phase 2
    std::vector<Vehicle *> vehicles;          // save order
    std::vector<Part *> pool;                 // the home pad's new standing cast
    std::map<std::string, Vehicle *> bySlug;
    std::map<uint64_t, Part *> savedUidToPart;
    std::string dir;
    /* #456: what the build wants said about part geometry once the load has
       actually happened -- per ship, in ship order. Printed by load_game, not
       here, because a build that throws over one ship discards them all. */
    std::vector<std::string> geomNotes;
    // Roster rollback (RosterRollback's job, deferred to the commit).
    CrewRoster *roster = nullptr;
    std::vector<KerbalProfile> rosterPrior;
    bool rosterSwapped = false;

    ~BuiltSave() {
        for(Vehicle *v : vehicles) { delete v; }
        for(Part *p : pool) { delete p; }
        if(rosterSwapped && roster != nullptr) {
            printf("[load] roster restored: %zu kerbal(s)\n", rosterPrior.size());
            fflush(stdout);
            roster->profiles = std::move(rosterPrior);
        }
    }
    void commitRoster() { rosterSwapped = false; }
};

/* Build the whole save against `w`. Throws on any rule -- including the three
   that used to fire only after a cross-system switch had already torn the
   running career down (checkPartInvariants, addSeat, make_part/build_ship).
   The live game is untouched except a roster swap that rolls back on throw.
   Does NOT move the clock: the commit does, so a refusal leaves it alone. */
BuiltSave *buildSaveWorld(Game &g, const LoadWorld &w, const std::string &dir) {
    /* A load replaces the world wholesale, so nothing from the old one may
       still be waiting to die: retire() parked these out of Game::vehicles,
       where the commit's delete would never find them. */
    g.sweepRetired();
    std::unique_ptr<BuiltSave> out(new BuiltSave);
    out->dir = dir;
    out->meta = saveMetaFromJson(readJsonFile(dir + "/save.json"));
    SaveMeta &meta = out->meta;
    /* The save's clock is the epoch the builders stamp setSoi with. The
       caller's w.time is only a hint (a cross-system load does not yet know
       the save's time when it prepares the target system). */
    LoadWorld ww{ w.sys, w.home, w.sun, meta.time };
    /* The save's roster REPLACES the --kerbals file's, so a save stays itself
       after the data file is edited; an absent roster (a save predating the
       roster) keeps the file's. Done before the ships are built, which resolves
       every kerbal's profile id against this.
       On SUCCESS the swap is permanent for the session: newGame and
       switchSystem do not re-read --kerbals, so a roster a save brought in stays
       in charge afterwards. On a REFUSAL BuiltSave's destructor rolls it back --
       the standing cast still wears the old ids. */
    out->roster = &g.roster;
    if(!meta.roster.empty()) {
        out->rosterPrior = g.roster.profiles;
        out->rosterSwapped = true;
        g.roster = rosterFromSave(meta, g.roster);
    }
    /* The building pool is the save's (format 4: crew_pool). Built OFF the pad
       and committed only once the whole load succeeds: a refused load must
       leave the running cast standing, exactly as it leaves the running ships.
       No fallback mint -- an empty pool is a spent cast, a legal state.
       The pad itself is resolved at commit: a cross-system build runs before
       place_world_buildings, so homeCrewPad is not meaningful yet. */
    if(!meta.crew_pool.empty() && !systemHasCrewPad(w.sys)) {
        throw std::runtime_error("load: the save has " + std::to_string(meta.crew_pool.size())
                                 + " kerbal(s) standing at the launch site, but this "
                                 + "system has no VAB_LAUNCH_PAD to stand them on");
    }

    for(size_t i = 0; i < meta.ships.size(); i++) {
        out->saves.push_back(saveShipFromJson(
            readJsonFile(dir + "/ships/" + meta.ships[i] + ".json")));
    }

    std::vector<Vehicle *> &built = out->vehicles;
    built.resize(out->saves.size(), nullptr);
    for(size_t i = 0; i < out->saves.size(); i++) {
        const SaveShip &s = out->saves[i];
        built[i] = s.is_crew
            ? buildKerbalFromSave(g, ww, s)
            : buildShipFromSaveParts(g, ww, s, &out->savedUidToPart,
                                     &out->geomNotes);
        out->bySlug[meta.ships[i]] = built[i];
    }
    /* The pad's cast is built in the same transaction as the ships: the
       ship-file parse above can throw too, and a pool built before it would
       leak. Building it here also lets refuseDoubleClaim see the ids these
       suits wear. The part / type / seats rule -- roster ids included --
       lives in validateCrewPool, which preflightSave also runs before a
       cross-system switch (#302), so the loop below can trust every id it
       reads. */
    if(std::string why = validateCrewPool(meta.crew_pool, g.parts, g.roster);
       !why.empty()) {
        throw std::runtime_error(why);
    }
    for(const SavePart &sp : meta.crew_pool) {
        const PartDef *pd = g.parts.find(sp.part);   // validated above
        const KerbalProfile *src = g.roster.find(sp.seat_profile);
        assert(src != nullptr);   // validateCrewPool refused otherwise
        Part *suit = makeSuitPart(g, sp, pd, *src);
        out->pool.push_back(suit);
        // What the suit carries rides home with it (saveSeatPart writes it).
        buildInventoryItems(g, sp.inventory, suit, "crew pool");
    }
    /* Needs the WHOLE built list, so it runs after the loop: two files can
       each load fine and still claim one roster entry between them. The
       pad's new pool wears ids too -- it is checked here and still
       uncommitted. */
    refuseDoubleClaim(built, out->pool);
    /* The build cannot refuse from here. The roster stays swapped until the
       commit adopts it -- BuiltSave's destructor rolls it back if the caller
       discards this (an install that throws after the build, say). */
    return out.release();
}

/* Adopt a successful build into the live game. Takes ownership of `b`.
   `fleetAlreadyGone` when installSystem already tore the old vehicles down
   (a cross-system load): resetWorld emptied Game::vehicles, so there is
   nothing left to delete. Moves the clock to the save's epoch and THEN parks
   the rails, because goOnRails captures the inertial state from the frame
   transforms as of that instant -- and isGrounded reads terrain, which a
   pre-install build cannot. */
void commitSaveWorld(Game &g, BuiltSave *bp, bool fleetAlreadyGone) {
    std::unique_ptr<BuiltSave> b(bp);
    SaveMeta &meta = b->meta;
    /* setTime, not a bare assignment: the clock jumps here and the load starts
       paused, so no tick re-derives the bodies' orbits/spin from the new epoch.
       AFTER the build: a refused load never moves it, so Game::loadFrom no
       longer needs its snapshot/restore (#301). */
    g.setTime(meta.time);
    g.time_accel = 0;
    // A save is not portable across exhaust scales, so the file wins over
    // Settings -- unless --exhaust-scale was given (cli_given beats files).
    if(!g.args.cli_given.exhaust_scale) {
        g.args.exhaust_scale = meta.exhaust_scale;
    }
    // Same rule for the hull-lift scale, and the same reason: R1's family opt-ins are
    // balance, and balance belongs to the save that was playing, not to whoever last
    // typed a flag. An old save has no key and restores the 1.0 default, i.e. exactly
    // what the catalogue authors.
    if(!g.args.cli_given.hull_lift_scale) {
        g.args.hull_lift_scale = meta.hull_lift_scale;
    }

    StaticBuilding *homePad = homeCrewPad(g.sys);
    if(homePad != nullptr) {
        for(Part *p : homePad->crew) { delete p; }
        homePad->crew = std::move(b->pool);
        if(!homePad->crew.empty()) {
            printf("[crew] %zu kerbal(s) standing at '%s' (from save)\n",
                   homePad->crew.size(), homePad->id.c_str());
        }
    } else {
        for(Part *p : b->pool) { delete p; }
    }
    b->pool.clear();

    // Success path only: a refused load must not clobber the running career
    // score / recovered log.
    g.science.setFrom(meta.science_score, meta.recovered);
    /* The Guidance window's ask travels with the career for the same reason the
       score does: it is the player's, not the world's, which is why
       clearEphemeralState already lets it survive a world change (game.cpp).
       A save that predates the key restores the default ask, exactly as an old
       save restores exhaust_scale. What does NOT travel is an ARMED law -- the
       phase machine and the hull it holds are stage 4, and the hull's SlewFree
       latch is dropped on load for that reason (see restoreSlewRequest above). */
    g.ascent_ask = meta.ascent_ask;

    /* Game identity comes from the save's location, adopted here so a REFUSED
       load leaves the running identity untouched. Only a game dir under a
       saves/ parent carries one: that is what keeps a Game Debug fixture load
       (e2e/fixtures/<slot>, save.h kFixtureRoot) from adopting an identity a
       later Save would write back into the repo. A root named saves/ at any
       depth counts -- deliberate, and the only root that should. */
    {
        namespace fs = std::filesystem;
        const fs::path gamedir = fs::path(b->dir).parent_path();
        if(gamedir.parent_path().filename() == "saves") {
            const std::string dn = gamedir.filename().string();
            if(!dn.empty()) {
                g.gameId = dn;
                g.gameName = gameDisplayName(dn);
            }
        }
    }
    /* The save's ships take over the container in SAVE order, which is what
       makes a load -> resave round trip keep its v0/v1/.. put. part_sels holds
       Part* into the old ships. */
    g.part_sels.clear();
    g.clearFlightSummary();  // a prior recover's summary is not this save's
    if(!fleetAlreadyGone) {
        for(Vehicle *v : g.vehicles) { delete v; }
    }
    g.vehicles = b->vehicles;
    /* Adopted: ~BuiltSave must not free them. Everything below reads the fleet
       from g.vehicles -- b->vehicles is empty from here. */
    b->vehicles.clear();
    b->commitRoster();
    g.ship = nullptr;
    g.kerbal = nullptr;
    g.lastShip = nullptr;
    g.focusBody = 0;

    /* Pose + gate the driven buildings at the loaded instant BEFORE the rails
       branch: a ship saved frozen on a platform deck needs the deck in the
       world for isGrounded to re-freeze it (#850). setTime clocked the frame
       tree; this clocks the collider poses the gate measures against. */
    g.driveBuildingPoses();
    g.gateBuildingColliders();

    /* Hulls that a saved kerbal is gripping, collected before the world-state
       loop parks anything. A host stays in the world whatever its own onRails
       flag says: resolveLadder() refuses a grip on an on-rails ship (#1073), so
       parking it clears the grip on the kerbal's first resolve and she loads as a
       pose frozen tens of metres up with no law running on it (#1162). Not only a
       hand-edited-file concern -- a save written before that fix has exactly this
       shape, because the old proximity pass parked the host out from under the
       suit on the tick she stepped out and the file recorded both parked. */
    std::vector<Vehicle *> gripHosts;
    for(const SaveShip &s : b->saves) {
        if(s.ladder_uid == 0) { continue; }
        const std::map<uint64_t, Part *>::const_iterator lp =
            b->savedUidToPart.find(s.ladder_uid);
        if(lp == b->savedUidToPart.end() || lp->second->owner == nullptr) { continue; }
        Vehicle *host = lp->second->owner;
        if(std::find(gripHosts.begin(), gripHosts.end(), host) == gripHosts.end()) {
            gripHosts.push_back(host);
        }
    }

    /* Phase 2: cross-references + world state. A dock INTENT naming a gone part
       stays lenient, unlike a dock SEAM (a dropped seam strands a real joint). */
    for(size_t i = 0; i < b->saves.size(); i++) {
        const SaveShip &s = b->saves[i];
        Vehicle *v = g.vehicles[i];
        if(!s.is_crew) {
            if(!s.dock_target_ship.empty()) {
                std::map<std::string, Vehicle *>::const_iterator t =
                    b->bySlug.find(s.dock_target_ship);
                if(t != b->bySlug.end() && t->second != v) {
                    /* A hull cannot be its own docking target; dockSituation() refuses that
                       pair (MyRails), so a file that says otherwise -- hand-edited, or from
                       a build that never checked -- must not arm intent the game will
                       contradict on screen all session. Same guard #1154 put on the other
                       restore path. */
                    v->dockTargetShip = t->second;
                    v->dockTargetPort = findSavedPart(b->savedUidToPart,
                                                      s.dock_target_port, t->second);
                }
            }
            v->dockArmPort = findSavedPart(b->savedUidToPart, s.dock_arm_port, v);
        }
        // A rebuilt kerbal wears the constructor's "standing" default until its
        // first tick, and the load starts paused: settle it from the pose.
        // BEFORE the rails branch -- goOnRails moves the pose into the body's
        // inertial node, and settleContact's terrain lookup wants the rotating
        // frame (railsTick converts for the same reason). enterWorld leaves the
        // pose where build put it, so either way it is valid here.
        if(v->isEva()) {
            Kerbal *k = static_cast<Kerbal *>(v);
            /* The grip travels as a SAVED uid; the load re-mints part uids, so
               remap through the save-wide map to the live one (#1073). A uid
               the map cannot resolve clears -- the kerbal loads free. */
            if(s.ladder_uid != 0) {
                const std::map<uint64_t, Part *>::const_iterator lp =
                    b->savedUidToPart.find(s.ladder_uid);
                k->restoreLadder(lp != b->savedUidToPart.end()
                                 ? lp->second->uid : 0);
            }
            k->settleContact(g.vehicles);
        }
        // build left the hull out of the world: this is the one place it is
        // added or parked. A non-rail-eligible ship stays live. Crew too --
        // a walking kerbal that was saved live is not on rails.
        if(s.onRails && std::find(gripHosts.begin(), gripHosts.end(), v)
                        == gripHosts.end()) {
            if(!v->goOnRails()) { v->enterWorld(); }
        } else {
            if(s.onRails) {   // the file said parked; a grip says otherwise
                printf("[crew] a kerbal grips a ladder on '%s': kept in the world\n",
                       v->displayName().c_str());
            }
            v->enterWorld();
        }
    }

    /* A grip whose ship sits LATER in the save order than the kerbal (an
       undock appends the new hull) could not resolve above -- its hull was not
       in the world yet, and the failed lookup CLEARED the uid. Every hull is
       now: re-remap from the save's own uid and re-derive. (Testing the live
       grip here would be dead code -- the clear already zeroed it.) A
       gripping kerbal is saved live, so the rotating-frame caveat above does
       not apply here. */
    for(size_t i = 0; i < b->saves.size(); i++) {
        Vehicle *v = g.vehicles[i];
        if(!v->isEva()) { continue; }
        const SaveShip &s = b->saves[i];
        Kerbal *k = static_cast<Kerbal *>(v);
        if(s.ladder_uid != 0 && k->evaMode() != EVA_LADDER) {
            const std::map<uint64_t, Part *>::const_iterator lp =
                b->savedUidToPart.find(s.ladder_uid);
            if(lp != b->savedUidToPart.end()) {
                k->restoreLadder(lp->second->uid);
                k->settleContact(g.vehicles);
            }
        }
    }

    // the active ship
    /* Three states, and the save says which one it is (#270):
       - a slug: fly that vessel. saveMetaFromJson refuses a slug the "ships"
         list has no entry for -- NOT preflightSave, which the boot --load and
         quickload paths never run -- so a recorded name always resolves.
       - "" (key present): a fleet with nothing flown -- exactly what
         recoverActive leaves, since it does no handoff. Honour it; picking a
         vessel here would open a game the file never described.
       - no key at all: a hand-edited or foreign file. Fall back to the first
         vessel in save order, which is what a fresh boot makes active. This used
         to be byName.begin(), i.e. the alphabetically first NAME -- a kerbal
         called 'Ash' beat a ship called 'racer'. */
    Vehicle *active = nullptr;
    std::string activeSlug;
    if(!meta.active_ship.empty()) {
        std::map<std::string, Vehicle *>::const_iterator it =
            b->bySlug.find(meta.active_ship);
        assert(it != b->bySlug.end());   // saveMetaFromJson refused it otherwise
        active = it->second;
        activeSlug = meta.active_ship;
    } else if(!meta.active_ship_recorded && !g.vehicles.empty()) {
        active = g.vehicles[0];   // save order, so the slug is ships[0]
        activeSlug = meta.ships[0];
    }
    g.ship = active;
    g.kerbal = (active != nullptr && active->isEva()) ? static_cast<Kerbal *>(active) : nullptr;
    g.lastShip = nullptr;
    // The save may enter OR leave the no-ship state.
    g.syncShipFocus();
    size_t invItems = 0;
    for(size_t i = 0; i < g.vehicles.size(); i++) {
        for(Part *p : g.vehicles[i]->parts) { invItems += countPartInventory(p); }
    }
    if(invItems > 0) {
        printf("Loaded %zu inventory item(s) with the ships\n", invItems);
    }
    /* Name alone cannot tell two same-named ships apart (212), so the slug
       rides along outside the parens: the load picks by slug, and this is what
       says WHICH one. Cases match "(active: <name>)" as a substring. */
    if(active != nullptr) {
        printf("Loaded game from %s (active: %s) [%s]\n", b->dir.c_str(),
               active->displayName().c_str(), activeSlug.c_str());
    } else {
        printf("Loaded game from %s (active: (none))\n", b->dir.c_str());
    }
    /* #456: the build collected one sentence per ship whose part geometry is
       unverifiable or has moved. They are said HERE, after the load succeeded,
       rather than as each ship was built: a build that refuses a later ship
       throws and discards the earlier ones, and a "re-save it to pin its
       geometry" promise printed for ship A would then describe a load that never
       happened. Toasted rather than printed: a player who never opens a console
       still has to learn their ship is one parts-file edit from a reshaped hull
       -- a stdout-only note is a note nobody reads. */
    /* The save names the parts file it was written against (save.json's
       "parts"), and nothing has read that name back: #389 made the RUNNING
       catalog authoritative. So --parts-file tmp/experiment.json + F5 stamps an
       experimental shape into the save, and the next default-catalog load
       refuses every part with a sentence that blames the meshes. Name both
       catalogs before that confusion starts (#456). */
    if(!meta.parts.empty() && meta.parts != g.args.parts_file) {
        g.toast("Load note: this save was written against the parts file %s;"
                " this game is using %s", meta.parts.c_str(),
                g.args.parts_file.c_str());
    }
    for(const std::string &n : b->geomNotes) {
        g.toast("Load note: %s", n.c_str());
    }
}

void load_game(Game &g, const std::string &dir) {
    /* Same-system entry (boot --load, and the in-game path after
       ensureSystemForSave already switched). Build against the live system,
       then commit. A cross-system load builds against the INCOMING system
       before installSystem, using these two halves directly (Game::loadFrom,
       #305). */
    SaveMeta meta = saveMetaFromJson(readJsonFile(dir + "/save.json"));
    LoadWorld w{ g.sys, g.home, g.sun, meta.time };
    BuiltSave *b = buildSaveWorld(g, w, dir);
    commitSaveWorld(g, b, false);
}

void discardSaveWorld(BuiltSave *b) {
    // ~BuiltSave frees the vehicles, the pool, and rolls the roster back.
    delete b;
}

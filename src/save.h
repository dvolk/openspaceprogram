#pragma once

// save.h -- saving + loading a running game (its ships + crew + clock).
// A save is a DIRECTORY: dir/save.json (global state + the ordered ship list)
// plus dir/ships/<slug>.json, one file per VEHICLE -- a vessel or a walking
// kerbal; a seated person is a `seats` element of its capsule's part entry,
// not a vehicle. Only the ships are authoritative -- the world re-derives
// from the analytic clock, and part mass is catalog data (#389). JSON
// (de)serialization is header-only; the Game-coupled capture/restore is save.cpp.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <nlohmann/json.hpp>
#include "shipdef.h"   // kPartHealthFull: one source for a part's undamaged default (#1554)

#include "crew.h"      // NumSkills (SaveKerbal mirrors a roster entry, see below)
#include "flightlog.h"   // FlightLog / FlightEvent (pure containers, no game types)
#include "guidance.h"    // AscentAsk (the Guidance window's fields, #612 stage 2)
#include "science.h"     // Experiment (science data on parts + the recover score)

struct Game;   // save_game / load_game take one; keeps game.h out of this header
struct System;         // system.h; only needed by reference below
struct TerrainBody;     // terrain.h; LoadWorld holds two
struct PartsCatalog;   // shipdef.h; only needed by reference below
struct CrewRoster;     // crew.h; only needed by reference below

/* Cross-part references are keyed by Part::uid, NOT the def-authored instance
   id: `id` is unique only within one ship def, and a docked ship carries two
   ships' parts in one list without renaming either.
   A saved uid is THIS SAVE's key, not a value to restore: on load the rebuilt
   Part keeps the fresh uid its constructor minted. */

/* The marker for a saved "stage" that is not a count the game can hold; see
   savePartFromJson. It is INT_MIN because stages run 1..kMaxStage, and the reader's
   window test is strict at the bottom, so even a hand-typed -2147483648 arrives as
   this marker rather than as a value that happens to look like it. */
inline constexpr int kStageOutOfRange = std::numeric_limits<int>::min();
static_assert(kStageOutOfRange < 1, "the stage marker must not be a legal stage");

// A part instance in a saved ship. Two meanings of 0: a part's own `uid` must be
// nonzero (0 = a save predating part identity, refused on load), while 0 in a
// *reference* is the legitimate "absent" default. `pos`/`rot` are ship-local
// (frame-S); `hull_margin` is the resolved collision margin (-1 = absent).
/* Mass is NOT saved (#389): nothing mutates a part's mass at runtime, so a
   saved mass was a copy of PartDef::mass, and on load that copy WON -- a
   rebalanced catalog left career ships frozen. `hull_margin` stays because the
   save is the only record of the per-ship choice. No format bump: dropping a
   written key cannot be misread in either direction. */

struct SavePart {
    std::string part;
    uint64_t uid = 0;        // the key every cross-part reference uses; 0 = absent
    std::string id;          // def-authored instance id; NOT unique across a merge
    uint64_t parent = 0;     // the parent's uid; 0 for the root
    int stage = 1;
    /* ChuteState (part.h): 0 = stowed (absent on older saves), 1 = deployed. */
    int chute = 0;
    /* Part::trimDeg (#492): the standing control-surface command in degrees, as the
       player left it. Absent = neutral, so a pre-trim save loads untrimmed rather
       than refused -- the same shape as `chute` above. */
    double trim = 0.0;
    /* Part::funcsOff / Part::health (#1554): which functions the player switched off
       and how much punishment the part took. Absent = all on and undamaged, so an
       older save loads as it did -- the same shape as `chute` and `trim` above. */
    int funcs_off = 0;
    int health = kPartHealthFull;
    glm::dvec3 pos = glm::dvec3(0.0);
    glm::dmat3 rot = glm::dmat3(1.0);
    double hull_margin = -1.0;
    /* The part def's geometry fingerprint as this build saved the ship, 16 hex
       digits (#456). A save keeps SOLVED poses, not the attach spec, so a part
       whose mesh or attach nodes moved would rebuild reshaped with nobody told;
       load compares and refuses. Absent = not recorded (a pre-check save, or a
       part with no pose to go wrong). */
    std::string geom;
    std::vector<double> fuel;   // one entry per ResourceType (Num)
    /* Science experiments on this part (v1 ships them only on kerbal suits).
       Empty = none. */
    std::vector<Experiment> experiments;
    /* Parts parked in this part's inventory; serialized depth-first. */
    std::vector<SavePart> inventory;
    /* Seat occupants (part.h): people parked in this part, NOT cargo. They live
       in their own array rather than `inventory` so the loader never has to
       decide by part type whether an entry is a person -- the shape says it.
       Only a capsule (crew_capacity > 0) may have any. */
    std::vector<SavePart> seats;
    /* Seat occupant only: the roster entry this person IS (CrewRoster::id). The
       roster is the cast, so a seat or walker naming 0 (or an unknown id) is
       refused on load, not rebuilt unnamed. The name is NOT saved beside it --
       the roster owns spelling/skills/shade, and a copy could only drift. */
    uint64_t seat_profile = 0;
    /* Seat occupant only: the slot index in the capsule's `seats` (stable for
       IVA). -1 = fill free slots in write order. */
    int seat_slot = -1;
};

// A one-way fuel link between two parts' fuel groups, by uid.
struct SaveFuelLink {
    uint64_t from = 0;
    uint64_t to = 0;
};

// A ship's pose in its CURRENT SOI frame. `body` is the SOI body's name,
// `rotating` whether that is the body's rotating surface frame. `building`,
// when set, is the id of the building whose SoI bubble frame the pose is in
// (#850) -- it wins over `rotating`, and the pose is building-local.
struct SavePose {
    std::string body;
    bool rotating = false;
    std::string building;
    glm::dvec3 pos = glm::dvec3(0.0);
    glm::dmat3 rot = glm::dmat3(1.0);
    glm::dvec3 vel = glm::dvec3(0.0);
    glm::dvec3 angvel = glm::dvec3(0.0);
};

// One dock seam; the last entry is the outermost dock (what undock selects).
struct SaveDock {
    uint64_t port = 0;      // this ship's port part uid
    uint64_t root = 0;      // the absorbed ship's root part uid
    /* The absorbed ship's display name, restored into Vehicle::DockSeam and
       used to name the ship undock splits off. Display text, NOT a reference:
       it names nothing in the save, so it needs no slug (#266). */
    std::string name;
    /* The absorbed vessel's orders, frozen at the dock (#657): they wait for the
       hull that leaves when this seam is cut, not the merged hull. All optional --
       absent reads as default. For a pre-#657 save that is a FALLBACK, not a
       restore: the probe's own figures were never recorded to recover. */
    bool wheels_enabled = true;
    bool surfaces_enabled = true;
    bool rcs_attitude_enabled = true;
    bool tvc_enabled = true;
    double sas_turn_rate = 0.0;   // 0 = unlimited, exactly as on the ship
    double rcs_thrust_frac = 1.0; // #1067's dial; absent = full authority
    double rcs_attitude_frac = 1.0; // #1124's second dial; absent = full authority
    /* The gear latch the absorbed hull was flying with (#1305). Same rule as the
       orders above: it does not apply to the merged hull, it waits for the hull that
       leaves when this seam is cut. Absent = down, which is also every save written
       before this row existed. */
    bool gear_stowed = false;
};

/* One roster entry as saved (save.json's "roster"). Identity only: WHO is where
   derives from the ships, so there is no assignment field to keep in step. The
   save carries the roster rather than re-reading --kerbals, so a save stays
   itself after the data file is edited. */
struct SaveKerbal {
    uint64_t id = 0;
    std::string name;
    int skill[NumSkills] = {3, 3, 3};
};

/* One ship file: a vessel (is_crew false) or a WALKING kerbal (is_crew true).
   A seated person is not one at all -- they are a `seats` element of
   their capsule's part entry (SavePart), because a seat is data on a Part, not a
   vehicle (part.h). */
struct SaveShip {
    std::string name;
    std::string defPath;
    bool is_crew = false;
    SavePose pose;
    /* The flight journal. Restored into Vehicle::flog BEFORE the load's setSoi,
       so setSoi's observe is a no-op on an unchanged body. */
    FlightLog flog;

    // ship (is_crew false)
    std::string home;         // home body name
    std::string scenario;     // scenario name ("" = none)
    std::vector<SavePart> parts;
    std::vector<SaveFuelLink> fuel_links;
    uint64_t controller = 0;  // part uid (0 = the default rule)
    bool onRails = false;     // coasting on the rails (ships; also a free kerbal)
    float throttle = 0.0f;
    int active_stage = 1;
    int total_stages = 1;
    int slew_request = 0;     // SlewMode (vehicle.h), range-checked on load
    /* The aim a latched SlewFree steers at (#606). It travels WITH the latch: a save
       that restored the mode without its vector would leave the ship latched onto a
       direction it no longer has. */
    glm::dvec3 slew_free_dir = glm::dvec3(0.0);
    /* The parking brake latch. It travels because speed cannot re-derive it: a
       ship resting on a balloon platform moves with the wind (~86 m/s in the
       rotating frame) yet is parked, and a runway ship can roll with brakes on.
       Absent = on (every spawn starts braked). */
    bool brakes_on = true;
    /* The landing-gear latch (#1305): a hull flying with its wheels folded into the
       hull keeps doing so across a save -- its drag and its mass distribution depend
       on the answer. Absent = gear down, which is what every save written before
       this row existed means. */
    bool gear_stowed = false;
    /* The wheels' enable mask (#425 D-2): a vessel that has been told not to spend
       its drums keeps that choice across a save, because it is a property of the
       vessel and not a control preference like the pilot-vs-SAS rule. Absent = on. */
    bool wheels_enabled = true;
    /* The control surfaces' same mask (#649), for the same reason: a vessel whose fins
       are switched off keeps that choice across a save. Absent = on. */
    bool surfaces_enabled = true;
    /* And the RCS ring's attitude door (#595): pointing the hull on hydrazine is the
       pilot's order, not the stage's, so it survives a save like the other two.
       Absent = on -- including for every save written before this row existed. */
    bool rcs_attitude_enabled = true;
    /* And the nozzle door (#768): telling the engines to stop steering is the pilot's
       order for THIS vessel, so it survives a save like the other three.
       Absent = on, including for every save written before this row existed. */
    bool tvc_enabled = true;
    /* #678's dial: the ceiling on how fast an attitude law may swing this hull, rad/s.
       0 = unlimited, which is also what a save from before this row existed means. */
    double sas_turn_rate = 0.0;
    /* #1067's dial: how hard this vessel's RCS keys may push, as a fraction of its
       ring. Absent = 1.0 (full authority), the pre-row save reading unchanged. */
    double rcs_thrust_frac = 1.0;
    /* #1124's dial: how much of the ring's leftover the hull may spend on POINTING,
       as a fraction. The other door on the same hardware -- #425's switch is on/off,
       this is the dimmer. Absent = 1.0, same reading rule as the keys' dial. */
    double rcs_attitude_frac = 1.0;
    std::vector<SaveDock> docks;
    /* The dock target is a SLUG (its own save file), its port a uid -- the
       load's uid->Part map spans every file. */
    std::string dock_target_ship;    // "" = no target
    uint64_t dock_target_port = 0;   // part uid on the target ship (0 = none)
    uint64_t dock_arm_port = 0;      // this ship's own port part uid (0 = none)

    // crew (is_crew true): a kerbal walking on its own two feet (eva.h). Its
    // suit is the one Part of its own vehicle, so the suit's state lives here;
    // a SEATED person's suit state lives in the capsule's `seats` entry.
    /* The roster entry this kerbal IS (CrewRoster::id). Every kerbal is a cast
       member, so 0 (or an id the roster has no entry for) is refused on load.
       The roster entry owns the spelling; this file's `name` is a label only,
       and the loader derives the display name from the profile (#394). */
    uint64_t profile_id = 0;
    /* Suit tank contents (kg per ResourceType); empty = the save predates the
       field. */
    std::vector<double> suit_fuel;
    /* The suit inventory, serialized depth-first like a part's `inventory`. */
    std::vector<SavePart> suit_inventory;
    /* The suit's experiments. */
    std::vector<Experiment> suit_experiments;
    /* The kerbal's QE yaw offset (Kerbal::viewYawOffset / restoreViewYaw, eva.h):
       accumulated, not re-derivable from the pose -- drop it and the space-mode
       attitude law slews the suit back to camera-facing on load. */
    double view_yaw = 0.0;
    /* The ladder grip (#1073): the grabbed part's uid (Kerbal::ladderGrip /
       restoreLadder, eva.h). 0 = not on a ladder; absent reads 0, so a
       pre-ladder save loads as a free floater. A uid the load cannot find
       (the part was staged away) clears on the first resolution. */
    uint64_t ladder_uid = 0;
};

/* The global save state (dir/save.json). `ships` is the ordered slug list in
   spawn order, and a SLUG is this save's key for a vehicle: it names
   the file that holds it (ships/<slug>.json), and every cross-vehicle reference
   -- active_ship, SaveShip::dock_target_ship -- is a slug. Display names are
   display only: two vehicles could share one and a load would still resolve each
   reference to the right one (#266). */
/* The format this build writes and reads. Bump on any change an older reader
   could MISREAD (a renamed or repurposed key); additive changes need nothing.
   2: cross-references hold a slug, not a display name. 3: a seated kerbal is a
   `seats` element of its capsule's part entry, not a ship file. 4: unassigned
   kerbals are a `crew_pool`; a seat writes name + profile id inline. */
static const int kSaveFormat = 4;

/* Is this a usable slug? A slug is interpolated into a path AND keys every
   cross-vehicle reference, so a hand-edited save.json gets both checks before
   either use: no path separators, no control characters (a NUL truncates the
   path at the C boundary), not "." / "..". Shared because save.json is read in
   three places and a guard in one is a hole in the other two. */
inline bool slugUsable(const std::string &s) {
    if(s.empty() || s == "." || s == "..") { return false; }
    for(char c : s) {
        const unsigned char u = (unsigned char)c;
        if(u < 0x20u || u == 0x7fu || c == '/' || c == '\\') { return false; }
    }
    return true;
}

/* A GAME name -- the tail of a game dir under saves/, "<stamp>-<name>". A
   blocklist, not a whitelist: names may hold spaces and accents, and only what
   breaks a directory name is refused. It lives here, not beside the widget that
   typed it (#269): the path helpers call these themselves, so no caller forgets. */
inline bool gameNameUsable(const std::string &n) {
    if(n.empty() || n == "." || n == "..") { return false; }
    for(unsigned char c : n) {
        if(c < 0x20 || c == 0x7f) { return false; }
        switch(c) {
            case '/': case '\\': case ':': case '*': case '?':
            case '"': case '<': case '>': case '|':
                return false;
        }
    }
    return true;
}

struct SaveMeta {
    int format = kSaveFormat;
    std::string saved_at;    // wall-clock (human-readable; not parsed back)
    /* The four paths below are PROVENANCE: written so a save says what tables
       made it; nothing reads the fields back, so editing those keys changes
       nothing. The exception is "system", which saveSystemFile re-reads raw and
       which DOES choose the world the save loads into (#302). */
    std::string system;      // the system file (res/systems/ksp_system.json)
    std::string parts;       // the parts catalog file (res/data/parts.json)
    std::string experiments; // the family table file (res/data/experiments.json)
    std::string kerbals;     // the roster file (res/data/kerbals.json)
    double time = 0.0;       // the analytic sim clock (s)
    int time_accel = 1;      // recorded for the round-trip; load starts paused
    /* SAVE SLUG of what you fly. "" is a MEANING, not an absence: written when
       the fleet has vessels and none is flown (what recoverActive leaves).
       `active_ship_recorded` keeps that apart from a file with no key at all
       (#270), where the loader picks the first vessel. */
    std::string active_ship;
    bool active_ship_recorded = true;
    /* Engine-performance difficulty: multiplies every engine's exhaust
       velocity. A save is not portable across scales. */
    float exhaust_scale = 1.0f;
    /* Hull-lift difficulty (roadmap 3.5's revert policy): multiplies every part's
       authored `body_lift`. 0 is a real setting -- wings-only -- so unlike exhaust_scale
       the clamp admits zero. A save is not portable across scales, same as exhaust. */
    float hull_lift_scale = 1.0f;
    /* #1553: what an impact costs in this career, chosen at new game. Absent (an
       older save) = both off, which is what that save played as. */
    bool impact_damage = false;
    bool impact_destroy = false;
    /* The career score + the append-only log of every bank (0/empty for a save
       that predates science). */
    int science_score = 0;
    std::vector<Experiment> recovered;
    /* The Guidance window's ask (#612 stage 2): fields the player typed for the
       NEXT mission, not a mission in flight. They are the player's, not the
       world's, so they travel across world changes and into NEW careers --
       deliberate, like exhaust_scale. An ask this system cannot satisfy reads
       as a red window with a greyed Go; nothing auto-arms. */
    AscentAsk ascent_ask;
    /* The crew roster as the save knew it (empty = a save predating the
       roster, which loads the --kerbals file instead). */
    std::vector<SaveKerbal> roster;
    /* Unassigned kerbals standing on the home pad (part.h: suit Parts waiting
       at the launch site). Empty = a spent cast (or a save predating the
       building pool, which lands on the same state): there is no fallback mint
       on load -- see the crew_pool note in load_game. */
    std::vector<SavePart> crew_pool;
    std::vector<std::string> ships;
};

// ---- pure JSON (de)serialization (inline: header-only, unit-testable) ----
/* Reads are permissive: an absent or unknown key keeps the struct's default, so
   a hand-edited file never crashes the load. What still refuses is anything that
   would DEFAULT A WHOLE COLLECTION OUT OF EXISTENCE -- a WRONG-SHAPED document
   or collection key says nothing of the kind, and defaulting it turns a corrupt
   file into a legal empty career. These live in the parsers, not preflightSave:
   a fact about one document must be said by every path that reads it, and the
   same-system boot --load path runs no preflight at all (#306). */

/* A present collection key of the wrong type is corruption, not an absent key:
   defaulting it away drops every vessel / cast member the save recorded and
   still reports a successful load. Returns an empty array for an absent key. */
inline const nlohmann::json &arrayField(const nlohmann::json &j,
                                        const char *key) {
    static const nlohmann::json kNone = nlohmann::json::array();
    if(!j.contains(key)) { return kNone; }
    if(!j[key].is_array()) {
        throw std::runtime_error(std::string("save: \"") + key
                                 + "\" must be an array, got "
                                 + j[key].type_name());
    }
    return j[key];
}

inline std::vector<double> mat3ToVec(const glm::dmat3 &m) {
    std::vector<double> v(9);
    for(int c = 0; c < 3; c++) {
        for(int r = 0; r < 3; r++) { v[c * 3 + r] = m[c][r]; }
    }
    return v;
}

inline glm::dmat3 mat3FromVec(const nlohmann::json &j) {
    if(!j.is_array() || j.size() != 9) { return glm::dmat3(1.0); }
    return glm::dmat3(j[0].get<double>(), j[1].get<double>(), j[2].get<double>(),
                      j[3].get<double>(), j[4].get<double>(), j[5].get<double>(),
                      j[6].get<double>(), j[7].get<double>(), j[8].get<double>());
}

inline glm::dvec3 vec3FromJson(const nlohmann::json &j) {
    if(!j.is_array() || j.size() != 3) { return glm::dvec3(0.0); }
    return glm::dvec3(j[0].get<double>(), j[1].get<double>(), j[2].get<double>());
}

/* A saved part uid: only a non-negative integer is accepted (a float truncates
   to a VALID key, a negative wraps past the "absent" sentinel); anything else
   reads as `absent`. */
inline uint64_t readUid(const nlohmann::json &j, const char *key, uint64_t absent = 0) {
    if(!j.contains(key)) { return absent; }
    const nlohmann::json &v = j.at(key);
    if(v.is_number_unsigned()) { return v.get<uint64_t>(); }
    if(v.is_number_integer()) {
        int64_t i = v.get<int64_t>();
        return i >= 0 ? (uint64_t)i : absent;
    }
    return absent;
}

inline nlohmann::json experimentToJson(const Experiment &e) {
    nlohmann::json j;
    j["type"]      = e.type;
    j["body"]      = e.body;
    j["situation"] = situationId(e.situation);
    j["biome"]     = e.biome;
    // provenance of one run (absent on pre-provenance saves -> defaults)
    j["ran_at"]       = e.ran_at;
    j["recovered_at"] = e.recovered_at;
    j["kerbal"]       = e.kerbal;
    j["ship"]         = e.ship;
    /* What the instrument read (#665), in Measurement's own order [Pa, K, m ASL,
       lon rad, lat rad] -- one array like "pos", because these are one reading
       at one instant. Written ONLY when there is a reading: 0 Pa (vacuum) is a
       value, never a sentinel. */
    if(e.meas.has) {
        j["meas"] = std::vector<double>({e.meas.pressure, e.meas.temperature,
                                         e.meas.alt_asl, e.meas.lon, e.meas.lat});
    }
    return j;
}

inline Experiment experimentFromJson(const nlohmann::json &j) {
    Experiment e;
    if(j.contains("type") && j["type"].is_string()) { e.type = j["type"].get<std::string>(); }
    if(j.contains("body") && j["body"].is_string()) { e.body = j["body"].get<std::string>(); }
    if(j.contains("situation") && j["situation"].is_string()) {
        e.situation = situationFromId(j["situation"].get<std::string>());
    }
    if(j.contains("biome") && j["biome"].is_string()) { e.biome = j["biome"].get<std::string>(); }
    if(j.contains("ran_at") && j["ran_at"].is_number()) { e.ran_at = j["ran_at"].get<double>(); }
    if(j.contains("recovered_at") && j["recovered_at"].is_number()) { e.recovered_at = j["recovered_at"].get<double>(); }
    if(j.contains("kerbal") && j["kerbal"].is_string()) { e.kerbal = j["kerbal"].get<std::string>(); }
    if(j.contains("ship") && j["ship"].is_string()) { e.ship = j["ship"].get<std::string>(); }
    /* The reading (see experimentToJson). Absent = no reading, both a pre-#665
       save and a family no instrument ran. A short or non-numeric array is the
       same: a part of a measurement is not a measurement. */
    if(j.contains("meas") && j["meas"].is_array() && j["meas"].size() >= 5) {
        const nlohmann::json &mj = j["meas"];
        double v[5] = {0.0, 0.0, 0.0, 0.0, 0.0};
        bool ok = true;
        for(size_t i = 0; i < 5; i++) {
            if(!mj[i].is_number()) { ok = false; break; }
            v[i] = mj[i].get<double>();
        }
        if(ok) {
            e.meas.has = true;
            e.meas.pressure = v[0];
            e.meas.temperature = v[1];
            e.meas.alt_asl = v[2];
            e.meas.lon = v[3];
            e.meas.lat = v[4];
        }
    }
    return e;
}

inline nlohmann::json experimentListToJson(const std::vector<Experiment> &v) {
    nlohmann::json a = nlohmann::json::array();
    for(const Experiment &e : v) { a.push_back(experimentToJson(e)); }
    return a;
}

inline std::vector<Experiment> experimentListFromJson(const nlohmann::json &j) {
    std::vector<Experiment> v;
    if(!j.is_array()) { return v; }
    for(auto &&ej : j) {
        if(ej.is_object()) { v.push_back(experimentFromJson(ej)); }
    }
    return v;
}

/* The bank log. The inverse is permissive: an older entry with a "count" field
   expands to that many entries. */
inline nlohmann::json recoveredListToJson(const std::vector<Experiment> &v) {
    return experimentListToJson(v);
}

inline std::vector<Experiment> recoveredListFromJson(const nlohmann::json &j) {
    std::vector<Experiment> v;
    if(!j.is_array()) { return v; }
    for(auto &&ej : j) {
        if(!ej.is_object()) { continue; }
        const Experiment e = experimentFromJson(ej);
        int n = 1;
        if(ej.contains("count") && ej["count"].is_number()) {
            const int c = ej["count"].get<int>();
            if(c > 1) { n = c; }   // old first/last-era entry: expand
        }
        for(int i = 0; i < n; ++i) { v.push_back(e); }
    }
    return v;
}

inline nlohmann::json savePartToJson(const SavePart &p) {
    nlohmann::json j;
    j["part"]   = p.part;
    j["uid"]    = p.uid;
    j["id"]     = p.id;
    if(p.parent != 0) { j["parent"] = p.parent; }
    j["stage"]  = p.stage;
    if(p.chute != 0) { j["chute"] = p.chute; }
    if(p.trim != 0.0) { j["trim"] = p.trim; }
    if(p.funcs_off != 0) { j["funcs_off"] = p.funcs_off; }
    if(p.health != kPartHealthFull) { j["health"] = p.health; }
    if(p.pos != glm::dvec3(0.0)) { j["pos"] = std::vector<double>({p.pos.x, p.pos.y, p.pos.z}); }
    if(p.rot != glm::dmat3(1.0)) { j["rot"] = mat3ToVec(p.rot); }
    if(p.hull_margin >= 0.0) { j["hull_margin"] = p.hull_margin; }
    if(!p.geom.empty()) { j["geom"] = p.geom; }
    j["fuel"]   = p.fuel;
    if(!p.experiments.empty()) { j["experiments"] = experimentListToJson(p.experiments); }
    if(!p.inventory.empty()) {
        nlohmann::json inv = nlohmann::json::array();
        for(auto &&sp : p.inventory) { inv.push_back(savePartToJson(sp)); }
        j["inventory"] = inv;
    }
    if(p.seat_profile != 0) { j["seat_profile"] = p.seat_profile; }
    if(p.seat_slot >= 0) { j["seat_slot"] = p.seat_slot; }
    if(!p.seats.empty()) {
        nlohmann::json ss = nlohmann::json::array();
        for(auto &&sp : p.seats) { ss.push_back(savePartToJson(sp)); }
        j["seats"] = ss;
    }
    return j;
}

inline SavePart savePartFromJson(const nlohmann::json &j) {
    SavePart p;
    if(j.contains("part") && j["part"].is_string()) { p.part = j["part"].get<std::string>(); }
    p.uid = readUid(j, "uid");
    if(j.contains("id") && j["id"].is_string()) { p.id = j["id"].get<std::string>(); }
    p.parent = readUid(j, "parent");
    /* Not permissive (geom is the other one): a written "stage" has to be a whole
       count an int can hold, or it becomes the marker and validateShipParts
       refuses the ship out loud (#496). A narrowed 4294967297 or an ignored
       quoted "2" lands a part in a stage it was not authored in, which
       vehicle.cpp acts out without comment. Absent stays permissive. */
    if(j.contains("stage")) {
        const nlohmann::json &sv = j["stage"];
        const double d = sv.is_number() ? sv.get<double>()
                                        : (double)kStageOutOfRange;
        p.stage = (std::isfinite(d) && d > (double)kStageOutOfRange
                   && d <= (double)std::numeric_limits<int>::max()
                   && d == std::floor(d))
                      ? (int)d
                      : kStageOutOfRange;
    }
    if(j.contains("chute") && j["chute"].is_number()) { p.chute = j["chute"].get<int>(); }
    if(j.contains("trim") && j["trim"].is_number()) { p.trim = j["trim"].get<double>(); }
    /* Same treatment as the ship-file parser (#1554): clamp, don't trust. An
       out-of-range health would trip checkPartInvariants; a negative switch set
       reads as nothing switched off, exactly as the ship file reads it. */
    if(j.contains("funcs_off") && j["funcs_off"].is_number()) {
        const double fv = j["funcs_off"].get<double>();
        p.funcs_off = (std::isfinite(fv) && fv >= 0.0
                       && fv <= (double)std::numeric_limits<int>::max()) ? (int)fv : 0;
    }
    if(j.contains("health") && j["health"].is_number()) {
        const double hv = j["health"].get<double>();
        p.health = !std::isfinite(hv) ? kPartHealthFull
                   : hv <= 0.0 ? 0
                   : hv >= (double)kPartHealthFull ? kPartHealthFull : (int)hv;
    }
    if(j.contains("pos") && j["pos"].is_array()) { p.pos = vec3FromJson(j["pos"]); }
    if(j.contains("rot") && j["rot"].is_array()) { p.rot = mat3FromVec(j["rot"]); }
    if(j.contains("hull_margin") && j["hull_margin"].is_number()) { p.hull_margin = j["hull_margin"].get<double>(); }
    /* NOT permissive, unlike the reads around it: a fingerprint that fails to
       read is exactly the key whose silent absence turns a #456 refusal back
       into a silent reshape, so a mis-typed one costs a sentence instead. An
       absent key stays permissive -- that is a save predating the check, and
       validateShipParts says so in its own words. */
    if(j.contains("geom")) {
        if(!j["geom"].is_string()) {
            throw std::runtime_error(std::string("save: part \"geom\" must be a ")
                                     + "fingerprint string, got "
                                     + j["geom"].type_name());
        }
        p.geom = j["geom"].get<std::string>();
    }
    if(j.contains("fuel") && j["fuel"].is_array()) {
        for(auto &&f : j["fuel"]) { if(f.is_number()) { p.fuel.push_back(f.get<double>()); } }
    }
    if(j.contains("experiments")) {
        p.experiments = experimentListFromJson(j["experiments"]);
    }
    if(j.contains("inventory") && j["inventory"].is_array()) {
        for(auto &&sp : j["inventory"]) { if(sp.is_object()) { p.inventory.push_back(savePartFromJson(sp)); } }
    }
    p.seat_profile = readUid(j, "seat_profile");
    if(j.contains("seat_slot") && j["seat_slot"].is_number_integer()) { p.seat_slot = j["seat_slot"].get<int>(); }
    if(j.contains("seats") && j["seats"].is_array()) {
        for(auto &&sp : j["seats"]) { if(sp.is_object()) { p.seats.push_back(savePartFromJson(sp)); } }
    }
    return p;
}

/* The stage verdict in words, next to the marker it names -- a test can pin the
   sentence (test_save.cpp does not link save.cpp's statics). The ceiling is a
   parameter because this header does not own it (shipdef.h's kMaxStage); the
   loader, the VAB stage box and validateShipParts pass the same one. */
inline std::string refuseSavedStage(int stage, int maxStage) {
    if(stage == kStageOutOfRange) {
        // Out of window either way, a fraction, or a number in quotes. No value to
        // quote back, which is the point: quoting it would invent one.
        return "has a \"stage\" that is not a whole number it can store";
    }
    if(stage < 1 || stage > maxStage) {
        return "has \"stage\" " + std::to_string(stage)
             + ", outside 1.." + std::to_string(maxStage);
    }
    return "";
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

/* The ship-TOTAL verdict (#547). The catalog refuses one part whose capacities
   overflow (#530), but a ship is the level where parts ADD: an infinite compound
   mass makes Bullet answer with a NaN inertia tensor and centre, so the ship
   flies unrotatable rather than tell anybody. The part named is where the
   running sum tipped, not the culprit. */
inline std::string refuseSavedShipMass(double total, const std::string &tipPart) {
    if(std::isfinite(total)) { return ""; }
    return "weighs more than the game can store (part '" + tipPart
           + "' takes the running total past it)";
}

/* Mass is not the only total the ONE Body is built from (#582): Bullet's
   principal-axis solve walks `centre += pos * mass` and then a tensor that
   SQUARES the offset, and a ship can pass refuseSavedShipMass and still
   overflow either -- same NaN garbage, hull loads unrotatable. These keep the
   walks in long double, whose range no finite-double pose times finite-double
   mass can leave, so the door asks "will the double arithmetic Bullet does
   fit?" rather than guessing a size of ship. */
struct SavedPoseSum {
    void add(const glm::dvec3 &pos, double mass) {
        const long double px = (long double)pos.x;
        const long double py = (long double)pos.y;
        const long double pz = (long double)pos.z;
        const long double m = (long double)mass;
        total += m;
        s[0] += m * px; s[1] += m * py; s[2] += m * pz;
        sq += m * (px * px + py * py + pz * pz);
        const long double ax = m * std::fabs(px);
        const long double ay = m * std::fabs(py);
        const long double az = m * std::fabs(pz);
        if(ax > m1) { m1 = ax; }
        if(ay > m1) { m1 = ay; }
        if(az > m1) { m1 = az; }
    }
    /* kg m, the biggest pos*mass Bullet multiplies and the biggest running centre
       numerator it adds -- bounded by the per-child products and their sum. */
    long double moment() const {
        long double r = m1;
        for(int k = 0; k < 3; k++) {
            const long double a = std::fabs(s[k]);
            if(a > r) { r = a; }
        }
        return r;
    }
    /* kg m^2 about the centre of mass: an upper bound on every tensor entry, so
       if this fits, the tensor loop cannot overflow. It can round to 0 or a hair
       under for a structure very far off the origin and small in itself -- the
       one case where Bullet survives too (its offsets are ABOUT the centre). */
    long double spread() const {
        if(total <= 0.0L) { return 0.0L; }
        const long double cx = s[0] / total;
        const long double cy = s[1] / total;
        const long double cz = s[2] / total;
        return sq - total * (cx * cx + cy * cy + cz * cz);
    }
    long double total = 0.0L;      // kg
    long double s[3] = {0.0L, 0.0L, 0.0L};   // kg m, centre numerator
    long double sq = 0.0L;         // kg m^2, about the ship origin
    long double m1 = 0.0L;         // kg m, biggest single pos*mass product
};

/* The pose half of #547's verdict, same reasoning: no invented ceiling, just that
   what the game's own double arithmetic cannot hold does not load. This only
   ever refuses a hand-edited or corrupt save. */
inline std::string refuseSavedPose(const SavedPoseSum &pose, const std::string &tipPart) {
    const long double limit = (long double)std::numeric_limits<double>::max();
    if(pose.moment() <= limit && pose.spread() <= limit) { return ""; }
    return "spans more distance than the game can store (part '" + tipPart
           + "' takes the running mass-times-distance sum past it)";
}

inline nlohmann::json savePoseToJson(const SavePose &p) {
    nlohmann::json j;
    j["body"]     = p.body;
    j["rotating"] = p.rotating;
    if(!p.building.empty()) { j["building"] = p.building; }
    j["pos"]      = std::vector<double>({p.pos.x, p.pos.y, p.pos.z});
    j["rot"]      = mat3ToVec(p.rot);
    j["vel"]      = std::vector<double>({p.vel.x, p.vel.y, p.vel.z});
    j["angvel"]   = std::vector<double>({p.angvel.x, p.angvel.y, p.angvel.z});
    return j;
}

inline SavePose savePoseFromJson(const nlohmann::json &j) {
    SavePose p;
    if(j.contains("body") && j["body"].is_string()) { p.body = j["body"].get<std::string>(); }
    if(j.contains("rotating") && j["rotating"].is_boolean()) { p.rotating = j["rotating"].get<bool>(); }
    if(j.contains("building") && j["building"].is_string()) { p.building = j["building"].get<std::string>(); }
    if(j.contains("pos") && j["pos"].is_array()) { p.pos = vec3FromJson(j["pos"]); }
    if(j.contains("rot") && j["rot"].is_array()) { p.rot = mat3FromVec(j["rot"]); }
    if(j.contains("vel") && j["vel"].is_array()) { p.vel = vec3FromJson(j["vel"]); }
    if(j.contains("angvel") && j["angvel"].is_array()) { p.angvel = vec3FromJson(j["angvel"]); }
    return p;
}

inline nlohmann::json saveFlogToJson(const FlightLog &f) {
    nlohmann::json j;
    j["started"]    = f.started;
    j["start_t"]    = f.start_t;
    j["start_body"] = f.start_body;
    j["last_body"]  = f.last_body;
    nlohmann::json evs = nlohmann::json::array();
    for(const FlightEvent &e : f.events) {
        nlohmann::json ej;
        ej["t"]     = e.t;
        ej["enter"] = e.enter;
        ej["body"]  = e.body;
        evs.push_back(ej);
    }
    j["events"] = evs;
    return j;
}

inline FlightLog saveFlogFromJson(const nlohmann::json &j) {
    FlightLog f;
    if(j.contains("started") && j["started"].is_boolean()) { f.started = j["started"].get<bool>(); }
    if(j.contains("start_t") && j["start_t"].is_number()) { f.start_t = j["start_t"].get<double>(); }
    if(j.contains("start_body") && j["start_body"].is_string()) { f.start_body = j["start_body"].get<std::string>(); }
    if(j.contains("last_body") && j["last_body"].is_string()) { f.last_body = j["last_body"].get<std::string>(); }
    if(j.contains("events") && j["events"].is_array()) {
        for(auto &&ej : j["events"]) {
            if(!ej.is_object()) { continue; }
            FlightEvent e;
            if(ej.contains("t") && ej["t"].is_number()) { e.t = ej["t"].get<double>(); }
            if(ej.contains("enter") && ej["enter"].is_boolean()) { e.enter = ej["enter"].get<bool>(); }
            if(ej.contains("body") && ej["body"].is_string()) { e.body = ej["body"].get<std::string>(); }
            f.events.push_back(e);
        }
    }
    return f;
}

inline nlohmann::json saveShipToJson(const SaveShip &s) {
    nlohmann::json j;
    j["name"]     = s.name;
    j["defPath"]  = s.defPath;
    j["is_crew"]  = s.is_crew;
    // Skipped when the journal never started.
    if(s.flog.started) { j["flog"] = saveFlogToJson(s.flog); }
    if(s.is_crew) {
        if(s.profile_id != 0) { j["profile_id"] = s.profile_id; }
        j["onRails"] = s.onRails;
        if(!s.suit_fuel.empty()) { j["suit_fuel"] = s.suit_fuel; }
        if(!s.suit_inventory.empty()) {
            nlohmann::json inv = nlohmann::json::array();
            for(auto &&sp : s.suit_inventory) { inv.push_back(savePartToJson(sp)); }
            j["suit_inventory"] = inv;
        }
        if(!s.suit_experiments.empty()) {
            j["suit_experiments"] = experimentListToJson(s.suit_experiments);
        }
        /* A walking kerbal is a vehicle of its own, so it has a pose and a
           camera. A seated person is not here at all (SavePart::seats). */
        j["pose"] = savePoseToJson(s.pose);
        j["view_yaw"] = s.view_yaw;
        if(s.ladder_uid != 0) { j["ladder_uid"] = s.ladder_uid; }
        return j;
    }
    j["home"]         = s.home;
    if(!s.scenario.empty()) { j["scenario"] = s.scenario; }
    nlohmann::json parts = nlohmann::json::array();
    for(auto &&p : s.parts) { parts.push_back(savePartToJson(p)); }
    j["parts"] = parts;
    if(!s.fuel_links.empty()) {
        nlohmann::json links = nlohmann::json::array();
        for(auto &&l : s.fuel_links) {
            nlohmann::json lj; lj["from"] = l.from; lj["to"] = l.to;
            links.push_back(lj);
        }
        j["fuel_links"] = links;
    }
    if(s.controller != 0) { j["controller"] = s.controller; }
    j["pose"]         = savePoseToJson(s.pose);
    j["onRails"]      = s.onRails;
    j["throttle"]     = s.throttle;
    j["active_stage"] = s.active_stage;
    j["total_stages"] = s.total_stages;
    j["slew_request"] = s.slew_request;
    if(s.slew_free_dir != glm::dvec3(0.0)) {
        j["slew_free_dir"] = std::vector<double>({s.slew_free_dir.x, s.slew_free_dir.y,
                                                  s.slew_free_dir.z});
    }
    j["brakes_on"] = s.brakes_on;
    j["gear_stowed"] = s.gear_stowed;   // #1305
    j["wheels_enabled"] = s.wheels_enabled;
    j["surfaces_enabled"] = s.surfaces_enabled;
    j["rcs_attitude_enabled"] = s.rcs_attitude_enabled;   // #595
    j["tvc_enabled"] = s.tvc_enabled;   // #768
    if(s.sas_turn_rate > 0.0) {
        // Absent = unlimited, so the common case costs nothing (#678).
        j["sas_turn_rate"] = s.sas_turn_rate;
    }
    if(s.rcs_thrust_frac != 1.0) {
        // Absent = full authority, same economy (#1067).
        j["rcs_thrust_frac"] = s.rcs_thrust_frac;
    }
    if(s.rcs_attitude_frac != 1.0) {
        // The pointing dial the same way (#1124).
        j["rcs_attitude_frac"] = s.rcs_attitude_frac;
    }
    if(!s.docks.empty()) {
        nlohmann::json docks = nlohmann::json::array();
        for(auto &&d : s.docks) {
            nlohmann::json dj; dj["port"] = d.port; dj["root"] = d.root; dj["name"] = d.name;
            /* The orders frozen at the dock (#657), written only when they are not the
               defaults: an ordinary seam stays three keys, and the exceptions are what
               a reader (and a hand-edit) sees. */
            if(!d.wheels_enabled || !d.surfaces_enabled || !d.rcs_attitude_enabled
               || !d.tvc_enabled || d.sas_turn_rate > 0.0 || d.rcs_thrust_frac != 1.0
               || d.rcs_attitude_frac != 1.0 || d.gear_stowed) {
                dj["wheels_enabled"] = d.wheels_enabled;
                dj["surfaces_enabled"] = d.surfaces_enabled;
                dj["rcs_attitude_enabled"] = d.rcs_attitude_enabled;
                dj["tvc_enabled"] = d.tvc_enabled;
                dj["sas_turn_rate"] = d.sas_turn_rate;
                dj["rcs_thrust_frac"] = d.rcs_thrust_frac;   // #1067
                dj["rcs_attitude_frac"] = d.rcs_attitude_frac;   // #1124
                dj["gear_stowed"] = d.gear_stowed;   // #1305
            }
            docks.push_back(dj);
        }
        j["docks"] = docks;
    }
    if(!s.dock_target_ship.empty()) { j["dock_target_ship"] = s.dock_target_ship; }
    if(s.dock_target_port != 0) { j["dock_target_port"] = s.dock_target_port; }
    if(s.dock_arm_port != 0) { j["dock_arm_port"] = s.dock_arm_port; }
    return j;
}

inline SaveShip saveShipFromJson(const nlohmann::json &j) {
    /* A ship file that is not an object reads as a vessel with no parts, and a
       partless vessel segfaults in buildShipFromSaveParts (setPosRot on a null
       hull). Refuse the document in the parser, where the boot --load path that
       skips preflightSave still sees it (#306). */
    if(!j.is_object()) {
        throw std::runtime_error(std::string("load: ship file must be a JSON "
                                             "object, got ") + j.type_name());
    }
    SaveShip s;
    if(j.contains("name") && j["name"].is_string()) { s.name = j["name"].get<std::string>(); }
    if(j.contains("defPath") && j["defPath"].is_string()) { s.defPath = j["defPath"].get<std::string>(); }
    if(j.contains("is_crew") && j["is_crew"].is_boolean()) { s.is_crew = j["is_crew"].get<bool>(); }
    /* Unknown keys are normally ignored, but not this one: seats live inside a
       capsule's PART entry, and a crew entry has no parts at all, so a top-level
       array is a person with nowhere to go. Parsing is the only layer that still
       sees it -- the builders get a SaveShip, where the array is already gone. */
    if(j.contains("seats")) {
        throw std::runtime_error("load: '" + s.name + "' has a top-level seats array; "
                                 "seats belong to a capsule's part entry");
    }
    // Absent (an old save) leaves flog default.
    if(j.contains("flog") && j["flog"].is_object()) { s.flog = saveFlogFromJson(j["flog"]); }
    if(s.is_crew) {
        // Absent leaves 0, which the loader refuses: every kerbal names one.
        s.profile_id = readUid(j, "profile_id");
        if(j.contains("pose") && j["pose"].is_object()) { s.pose = savePoseFromJson(j["pose"]); }
        if(j.contains("onRails") && j["onRails"].is_boolean()) { s.onRails = j["onRails"].get<bool>(); }
        if(j.contains("suit_fuel") && j["suit_fuel"].is_array()) {
            for(auto &&f : j["suit_fuel"]) { if(f.is_number()) { s.suit_fuel.push_back(f.get<double>()); } }
        }
        if(j.contains("suit_inventory") && j["suit_inventory"].is_array()) {
            for(auto &&sp : j["suit_inventory"]) { if(sp.is_object()) { s.suit_inventory.push_back(savePartFromJson(sp)); } }
        }
        if(j.contains("suit_experiments")) {
            s.suit_experiments = experimentListFromJson(j["suit_experiments"]);
        }
        // Absent leaves 0 = camera-facing.
        if(j.contains("view_yaw") && j["view_yaw"].is_number()) { s.view_yaw = j["view_yaw"].get<double>(); }
        // Absent leaves 0 = not on a ladder.
        s.ladder_uid = readUid(j, "ladder_uid");
        return s;
    }
    if(j.contains("home") && j["home"].is_string()) { s.home = j["home"].get<std::string>(); }
    if(j.contains("scenario") && j["scenario"].is_string()) { s.scenario = j["scenario"].get<std::string>(); }
    /* A junk parts entry is not a part to skip: skipping reports a successful
       load of a smaller ship than the file describes. (A ship with NO parts is
       refused by validateShipParts in save.cpp -- at this layer a partless
       SaveShip is a normal thing for a unit test to poke at.) */
    for(auto &&p : arrayField(j, "parts")) {
        if(!p.is_object()) {
            throw std::runtime_error(std::string("load: \"parts\" entry must be "
                                                 "an object, got ")
                                     + p.type_name());
        }
        s.parts.push_back(savePartFromJson(p));
    }
    if(j.contains("fuel_links") && j["fuel_links"].is_array()) {
        for(auto &&l : j["fuel_links"]) {
            if(!l.is_object()) { continue; }
            SaveFuelLink lk;
            lk.from = readUid(l, "from");
            lk.to = readUid(l, "to");
            s.fuel_links.push_back(lk);
        }
    }
    s.controller = readUid(j, "controller");
    if(j.contains("pose") && j["pose"].is_object()) { s.pose = savePoseFromJson(j["pose"]); }
    if(j.contains("onRails") && j["onRails"].is_boolean()) { s.onRails = j["onRails"].get<bool>(); }
    if(j.contains("throttle") && j["throttle"].is_number()) { s.throttle = j["throttle"].get<float>(); }
    if(j.contains("active_stage") && j["active_stage"].is_number()) { s.active_stage = j["active_stage"].get<int>(); }
    if(j.contains("total_stages") && j["total_stages"].is_number()) { s.total_stages = j["total_stages"].get<int>(); }
    if(j.contains("slew_request") && j["slew_request"].is_number()) { s.slew_request = j["slew_request"].get<int>(); }
    if(j.contains("slew_free_dir") && j["slew_free_dir"].is_array()) { s.slew_free_dir = vec3FromJson(j["slew_free_dir"]); }
    if(j.contains("brakes_on") && j["brakes_on"].is_boolean()) { s.brakes_on = j["brakes_on"].get<bool>(); }
    if(j.contains("gear_stowed") && j["gear_stowed"].is_boolean()) { s.gear_stowed = j["gear_stowed"].get<bool>(); }
    if(j.contains("wheels_enabled") && j["wheels_enabled"].is_boolean()) { s.wheels_enabled = j["wheels_enabled"].get<bool>(); }
    if(j.contains("surfaces_enabled") && j["surfaces_enabled"].is_boolean()) { s.surfaces_enabled = j["surfaces_enabled"].get<bool>(); }
    if(j.contains("rcs_attitude_enabled") && j["rcs_attitude_enabled"].is_boolean()) { s.rcs_attitude_enabled = j["rcs_attitude_enabled"].get<bool>(); }
    if(j.contains("tvc_enabled") && j["tvc_enabled"].is_boolean()) { s.tvc_enabled = j["tvc_enabled"].get<bool>(); }
    if(j.contains("sas_turn_rate") && j["sas_turn_rate"].is_number()) { s.sas_turn_rate = j["sas_turn_rate"].get<double>(); }
    if(j.contains("rcs_thrust_frac") && j["rcs_thrust_frac"].is_number()) { s.rcs_thrust_frac = j["rcs_thrust_frac"].get<double>(); }   // #1067
    if(j.contains("rcs_attitude_frac") && j["rcs_attitude_frac"].is_number()) { s.rcs_attitude_frac = j["rcs_attitude_frac"].get<double>(); }   // #1124
    if(j.contains("docks") && j["docks"].is_array()) {
        for(auto &&d : j["docks"]) {
            if(!d.is_object()) { continue; }
            SaveDock dk;
            dk.port = readUid(d, "port");
            dk.root = readUid(d, "root");
            if(d.contains("name") && d["name"].is_string()) { dk.name = d["name"].get<std::string>(); }
            /* The orders frozen at the dock (#657). Same optional-field rule as on the
               ship: absent or wrong-typed keeps the default, so a save from before
               #657 loads as "that seam changed nothing", which is what it did. */
            if(d.contains("wheels_enabled") && d["wheels_enabled"].is_boolean()) { dk.wheels_enabled = d["wheels_enabled"].get<bool>(); }
            if(d.contains("surfaces_enabled") && d["surfaces_enabled"].is_boolean()) { dk.surfaces_enabled = d["surfaces_enabled"].get<bool>(); }
            if(d.contains("rcs_attitude_enabled") && d["rcs_attitude_enabled"].is_boolean()) { dk.rcs_attitude_enabled = d["rcs_attitude_enabled"].get<bool>(); }
            if(d.contains("tvc_enabled") && d["tvc_enabled"].is_boolean()) { dk.tvc_enabled = d["tvc_enabled"].get<bool>(); }
            if(d.contains("sas_turn_rate") && d["sas_turn_rate"].is_number()) { dk.sas_turn_rate = d["sas_turn_rate"].get<double>(); }
            if(d.contains("rcs_thrust_frac") && d["rcs_thrust_frac"].is_number()) { dk.rcs_thrust_frac = d["rcs_thrust_frac"].get<double>(); }   // #1067
            if(d.contains("rcs_attitude_frac") && d["rcs_attitude_frac"].is_number()) { dk.rcs_attitude_frac = d["rcs_attitude_frac"].get<double>(); }   // #1124
            if(d.contains("gear_stowed") && d["gear_stowed"].is_boolean()) { dk.gear_stowed = d["gear_stowed"].get<bool>(); }   // #1305
            s.docks.push_back(dk);
        }
    }
    if(j.contains("dock_target_ship") && j["dock_target_ship"].is_string()) { s.dock_target_ship = j["dock_target_ship"].get<std::string>(); }
    s.dock_target_port = readUid(j, "dock_target_port");
    s.dock_arm_port = readUid(j, "dock_arm_port");
    return s;
}

inline nlohmann::json saveKerbalToJson(const SaveKerbal &k) {
    nlohmann::json j;
    j["id"]   = k.id;
    j["name"] = k.name;
    /* Written as named keys, not an array: a skill added later appends a name
       instead of shifting what index 1 means. */
    j["piloting"]    = k.skill[SkillPiloting];
    j["science"]     = k.skill[SkillScience];
    j["engineering"] = k.skill[SkillEngineering];
    return j;
}

/* Permissive like every other read: an absent skill keeps the default. A
   missing id or name is NOT permissive -- an entry the ships cannot point at
   would silently strip a kerbal's identity, so it throws and the load refuses.
   Out-of-range skills clamp rather than throw: a hand-edited 9 changes how a
   kerbal is suited, not whether the save is readable. */
inline SaveKerbal saveKerbalFromJson(const nlohmann::json &j, const char *ctx) {
    SaveKerbal k;
    k.id = readUid(j, "id");
    if(j.contains("name") && j["name"].is_string()) { k.name = j["name"].get<std::string>(); }
    if(k.id == 0 || k.name.empty()) {
        throw std::runtime_error(std::string("save: ") + ctx
                                 + "roster entry needs a positive \"id\" and a \"name\"");
    }
    static const char *kSkillKeys[NumSkills] = { "piloting", "science",
                                                 "engineering" };
    for(int s = 0; s < NumSkills; s++) {
        int v = 3;
        if(j.contains(kSkillKeys[s]) && j[kSkillKeys[s]].is_number_integer()) {
            v = j[kSkillKeys[s]].get<int>();
        }
        if(v < 1) { v = 1; }
        if(v > 5) { v = 5; }
        k.skill[s] = v;
    }
    return k;
}

inline nlohmann::json saveMetaToJson(const SaveMeta &m) {
    nlohmann::json j;
    j["format"]      = m.format;
    j["saved_at"]    = m.saved_at;
    j["system"]      = m.system;
    j["parts"]       = m.parts;
    if(!m.experiments.empty()) { j["experiments"] = m.experiments; }
    if(!m.kerbals.empty()) { j["kerbals"] = m.kerbals; }
    j["time"]        = m.time;
    j["time_accel"]  = m.time_accel;
    /* Always written: "" means "a fleet, none flown" (#270), so omitting it
       would lose the distinction this build can produce. */
    j["active_ship"] = m.active_ship;
    j["exhaust_scale"] = m.exhaust_scale;
    j["hull_lift_scale"] = m.hull_lift_scale;
    j["impact_damage"]  = m.impact_damage;    // #1553: written always, like the scales
    j["impact_destroy"] = m.impact_destroy;
    if(m.science_score != 0) { j["science_score"] = m.science_score; }
    if(!m.recovered.empty()) { j["recovered"] = recoveredListToJson(m.recovered); }
    /* The ask, in three states, and the writer keeps the first two honest.
       (1) NO KEY: the window was never touched (ADDITIVE key, nothing to bump).
       (2) THE KEY: the player's fields -- ask_inc is its own key since no
       inclination value is free to mean "none" (#610). (3) NEVER a non-finite
       number: a player can type "nan" (the field scans with %lf) and dump
       writes null, which reads back as the struct's DEFAULT -- silently
       RESTATING an ask nobody typed. A dirty ask is not saved at all. */
    if(std::isfinite(m.ascent_ask.peri_asl) && std::isfinite(m.ascent_ask.apo_asl)
       && std::isfinite(m.ascent_ask.inc_deg) && !(m.ascent_ask == AscentAsk())) {
        j["ascent_ask"] = {{"peri_asl", m.ascent_ask.peri_asl},
                           {"apo_asl",  m.ascent_ask.apo_asl},
                           {"ask_inc",  m.ascent_ask.ask_inc},
                           {"inc_deg",  m.ascent_ask.inc_deg}};
    }
    if(!m.roster.empty()) {
        nlohmann::json r = nlohmann::json::array();
        for(auto &&k : m.roster) { r.push_back(saveKerbalToJson(k)); }
        j["roster"] = r;
    }
    if(!m.crew_pool.empty()) {
        nlohmann::json pool = nlohmann::json::array();
        for(auto &&sp : m.crew_pool) { pool.push_back(savePartToJson(sp)); }
        j["crew_pool"] = pool;
    }
    j["ships"]       = m.ships;
    return j;
}

inline SaveMeta saveMetaFromJson(const nlohmann::json &j) {
    SaveMeta m;
    /* A document that is not an object has no keys, so EVERY read below keeps
       its default: the load reports a successful game with no fleet and the
       clock at 0 -- and a Save-as afterwards deletes ships/ files as orphans,
       the whole career. The format gate cannot catch it: json::contains is
       false for a non-object, so "format" looks merely absent. */
    if(!j.is_object()) {
        throw std::runtime_error(std::string("save: save.json must be a JSON "
                                             "object, got ") + j.type_name());
    }
    /* One of the reads that refuse rather than default. Every other read keeps
       the struct's default for an absent key, right for an ADDITIVE schema
       change and wrong for a RENAMED one: a foreign-format save would load as
       half-defaulted ships (a missing "pos" parks a ship at the body's centre,
       silently). No backward compatibility is promised; a present non-integer
       is refused too (1.5 would truncate into range). */
    if(j.contains("format")) {
        if(!j["format"].is_number_integer()) {
            throw std::runtime_error(std::string("save: \"format\" must be an "
                                     "integer, got ") + j["format"].type_name());
        }
        m.format = j["format"].get<int>();
    }
    if(m.format != kSaveFormat) {
        throw std::runtime_error("save: format " + std::to_string(m.format)
                                 + " is not this build's format "
                                 + std::to_string(kSaveFormat)
                                 + " (no save backward compatibility is promised)");
    }
    if(j.contains("saved_at") && j["saved_at"].is_string()) { m.saved_at = j["saved_at"].get<std::string>(); }
    if(j.contains("system") && j["system"].is_string()) { m.system = j["system"].get<std::string>(); }
    if(j.contains("parts") && j["parts"].is_string()) { m.parts = j["parts"].get<std::string>(); }
    if(j.contains("experiments") && j["experiments"].is_string()) {
        m.experiments = j["experiments"].get<std::string>();
    }
    if(j.contains("kerbals") && j["kerbals"].is_string()) {
        m.kerbals = j["kerbals"].get<std::string>();
    }
    if(j.contains("time") && j["time"].is_number()) { m.time = j["time"].get<double>(); }
    if(j.contains("time_accel") && j["time_accel"].is_number()) { m.time_accel = j["time_accel"].get<int>(); }
    /* Presence is the fact, not the value: an absent key means the file records
       nothing, "" means it records that nothing is flown (#270). A present
       WRONG type refuses rather than degrading into "" -- that state is
       reserved for a deliberate "nothing is flown". */
    m.active_ship_recorded = j.contains("active_ship");
    if(m.active_ship_recorded) {
        if(!j["active_ship"].is_string()) {
            throw std::runtime_error(std::string("save: save.json: active_ship "
                                     "must be a string, got ")
                                     + j["active_ship"].type_name());
        }
        m.active_ship = j["active_ship"].get<std::string>();
    }
    if(j.contains("exhaust_scale") && j["exhaust_scale"].is_number()) {
        // Clamp like the CLI range (0.5-5): a hand-edited 0 would zero every
        // engine's thrust.
        m.exhaust_scale = j["exhaust_scale"].get<float>();
        if(m.exhaust_scale < 0.5f) { m.exhaust_scale = 0.5f; }
        if(m.exhaust_scale > 5.0f) { m.exhaust_scale = 5.0f; }
    }
    if(j.contains("hull_lift_scale") && j["hull_lift_scale"].is_number()) {
        // 0 survives (wings-only is this knob's point) and non-finite falls back
        // to 1.0 -- garbage must not silently switch lift off. The top bounds the
        // MULTIPLIER, matching shipdef.cpp's +-3.0 on a def's own anchor.
        m.hull_lift_scale = j["hull_lift_scale"].get<float>();
        if(!(m.hull_lift_scale >= 0.0f)) {
            m.hull_lift_scale = (m.hull_lift_scale < 0.0f) ? 0.0f : 1.0f;
        }
        if(m.hull_lift_scale > 3.0f) { m.hull_lift_scale = 3.0f; }
    }
    /* #1553: a permission to break things, so anything that is not literally true
       reads as off -- a hand-edited "1" or "yes" must not start destroying hulls. */
    if(j.contains("impact_damage") && j["impact_damage"].is_boolean()) {
        m.impact_damage = j["impact_damage"].get<bool>();
    }
    if(j.contains("impact_destroy") && j["impact_destroy"].is_boolean()) {
        m.impact_destroy = j["impact_destroy"].get<bool>();
    }
    if(j.contains("science_score") && j["science_score"].is_number()) {
        m.science_score = j["science_score"].get<int>();
        if(m.science_score < 0) { m.science_score = 0; }   // a negative score is nonsense
    }
    if(j.contains("ascent_ask") && j["ascent_ask"].is_object()) {
        /* Permissive like every other additive read: a wrong type keeps the
           default rather than refusing. The apsides are NOT range-checked -- an
           ask is inert until Go arms it, and the arm-time guards (gameui.cpp)
           refuse the rest, each written so a NaN fails closed; a test_save pin
           keeps that absence deliberate. The inclination IS clamped: this is
           the one path that reaches the law without the window (--ascent arms;
           target() feeds radians(inc_deg) straight in). */
        const nlohmann::json &a = j["ascent_ask"];
        if(a.contains("peri_asl") && a["peri_asl"].is_number()) {
            m.ascent_ask.peri_asl = a["peri_asl"].get<double>();
        }
        if(a.contains("apo_asl") && a["apo_asl"].is_number()) {
            m.ascent_ask.apo_asl = a["apo_asl"].get<double>();
        }
        if(a.contains("ask_inc") && a["ask_inc"].is_boolean()) {
            m.ascent_ask.ask_inc = a["ask_inc"].get<bool>();
        }
        if(a.contains("inc_deg") && a["inc_deg"].is_number()) {
            m.ascent_ask.inc_deg = a["inc_deg"].get<double>();
        }
        m.ascent_ask.inc_deg = glm::clamp(m.ascent_ask.inc_deg, 0.0, 180.0);
    }
    if(j.contains("recovered")) {
        m.recovered = recoveredListFromJson(arrayField(j, "recovered"));
    }
    for(auto &&k : arrayField(j, "roster")) {
        /* A junk entry is a cast member the save recorded; skipping it would
           strip a person and still call the load a success. */
        if(!k.is_object()) {
            throw std::runtime_error(std::string("save: roster entry must be an "
                                                 "object, got ")
                                     + k.type_name());
        }
        SaveKerbal sk = saveKerbalFromJson(k, "save.json: ");
        /* A duplicate id would make find() pick one arbitrarily, and a
           duplicate name would make two kerbals indistinguishable in the
           ship list -- both are worse than a refused load. */
        for(const SaveKerbal &e : m.roster) {
            if(e.id == sk.id) {
                throw std::runtime_error("save: save.json: roster has two "
                                         "entries with id "
                                         + std::to_string(sk.id));
            }
            if(e.name == sk.name) {
                throw std::runtime_error("save: save.json: roster has two "
                                         "entries named " + sk.name);
            }
        }
        m.roster.push_back(sk);
    }
    for(auto &&sp : arrayField(j, "crew_pool")) {
        if(!sp.is_object()) {
            throw std::runtime_error(std::string("save: crew_pool entry must be "
                                                 "an object, got ")
                                     + sp.type_name());
        }
        m.crew_pool.push_back(savePartFromJson(sp));
    }
    for(auto &&s : arrayField(j, "ships")) {
        /* A non-string entry is not a vehicle to skip: skipping drops a
           ship file and the load reports success with fewer ships.
           Refuse, as the format gate above does. */
        if(!s.is_string()) {
            throw std::runtime_error(std::string("save: save.json: ships "
                                     "entry must be a string, got ")
                                     + s.type_name());
        }
        const std::string sh = s.get<std::string>();
        /* One key claimed twice puts the ambiguous-reference bug (#266)
           back in through the side door, so it gets the same treatment. */
        if(!slugUsable(sh)) {
            throw std::runtime_error("save: save.json: ships entry \"" + sh
                                     + "\" is not a usable file name");
        }
        for(const std::string &e : m.ships) {
            if(e == sh) {
                throw std::runtime_error("save: save.json: ships lists \""
                                         + sh + "\" twice");
            }
        }
        m.ships.push_back(sh);
    }
    /* Another document-level refusal, and why these live HERE rather than in
       preflightSave: boot --load of a same-system slot runs no preflight at
       all. A recorded slug the "ships" list lacks means a hand-edited file or
       a fleet that shrank under the save; the alternative was flying a
       DIFFERENT vessel than the save named, silently (#270). "" is not this
       rule: it records that nothing is flown. */
    if(!m.active_ship.empty()
       && std::find(m.ships.begin(), m.ships.end(), m.active_ship)
          == m.ships.end()) {
        throw std::runtime_error("save: save.json: flies \"" + m.active_ship
                                 + "\", which its \"ships\" list has no entry "
                                 "for");
    }
    return m;
}

/* The bodies the saved ships sit on, in save order: each ship file's
   pose.body, falling back to its home body. Unique, first-wins; empty if the
   save is missing or unreadable. */
inline std::vector<std::string> saveShipBodies(const std::string &dir) {
    std::vector<std::string> bodies;
    nlohmann::json meta;
    {
        std::ifstream f(dir + "/save.json");
        if(!f) { return bodies; }
        try { meta = nlohmann::json::parse(f, nullptr, true); }
        catch(const std::exception &) { return bodies; }
    }
    if(!meta.contains("ships") || !meta["ships"].is_array()) { return bodies; }
    for(auto &&slug : meta["ships"]) {
        /* This runs BEFORE saveMetaFromJson on both load paths (boot --load and
           a cross-system reload), so it cannot count on the ships list having
           been validated. Skip an unusable slug rather than throw: the whole
           function is a best-effort peek that must never fail a load. */
        if(!slug.is_string() || !slugUsable(slug.get<std::string>())) { continue; }
        nlohmann::json s;
        {
            std::ifstream f(dir + "/ships/" + slug.get<std::string>() + ".json");
            if(!f) { continue; }
            try { s = nlohmann::json::parse(f, nullptr, true); }
            catch(const std::exception &) { continue; }
        }
        std::string body;
        if(s.contains("pose") && s["pose"].is_object() &&
           s["pose"].contains("body") && s["pose"]["body"].is_string()) {
            body = s["pose"]["body"].get<std::string>();
        }
        if(body.empty() && s.contains("home") && s["home"].is_string()) {
            body = s["home"].get<std::string>();
        }
        if(!body.empty() &&
           std::find(bodies.begin(), bodies.end(), body) == bodies.end()) {
            bodies.push_back(body);
        }
    }
    return bodies;
}

// ---- the save-directory helpers (inline: pure file-system, no game state) --

// Non-throwing: a creation failure surfaces at the subsequent file write.
inline void ensure_dir(const std::string &dir) {
    if(dir.empty()) { return; }
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
}

// Sorted save names under base: subdirectories holding a save.json.
inline std::vector<std::string> list_saves(const std::string &base) {
    std::vector<std::string> names;
    namespace fs = std::filesystem;
    std::error_code ec;
    auto it = fs::directory_iterator(base, ec);
    if(ec) { return names; }   // base missing or not a directory
    for(const auto &entry : it) {
        const std::string name = entry.path().filename().string();
        if(name == "." || name == "..") { continue; }
        if(fs::is_directory(entry) && fs::exists(entry.path() / "save.json")) {
            names.push_back(name);
        }
    }
    std::sort(names.begin(), names.end());
    return names;
}

// ---- games: the <stamp>-<name> dir a game's saves live under -------------
/* A game is ONE thing in two forms: the running session (Game) and the
   saves/<stamp>-<name>/ dir its slots live under. gameName/gameId name the
   stored form of THAT game, not a second concept. Stamp-first so `ls` sorts
   chronologically; each start mints a fresh stamp. */

// The local-time stamp newGameDir prepends: YYYYMMDD_HHMMSS.
inline std::string gameStamp(time_t t) {
    struct tm m;
#if defined(_WIN32)
    localtime_s(&m, &t);   // mingw/MSVC Annex K; args reversed vs localtime_r
#else
    localtime_r(&t, &m);
#endif
    char buf[32];
    strftime(buf, sizeof buf, "%Y%m%d_%H%M%S", &m);
    return buf;
}

// A fresh <stamp>-<name> dir under base: the stamp bumps one second at a time
// while the dir exists; "" if 60 bumps do not clear it. A name that could escape
// base is refused here too (#269): this concatenates, so the rule lives here.
inline std::string newGameDir(const std::string &base, const std::string &name,
                              time_t now = time(nullptr)) {
    namespace fs = std::filesystem;
    if(!gameNameUsable(name)) { return ""; }
    for(int bump = 0; bump < 60; bump++) {
        const std::string dir = base + "/" + gameStamp(now + bump) + "-" + name;
        std::error_code ec;
        if(!fs::exists(dir, ec)) { return dir; }
    }
    return "";
}

// Display name of a game dir: strip exactly ONE leading <YYYYMMDD_HHMMSS>- so a
// name that itself starts with stamp-like digits still round-trips.
inline std::string gameDisplayName(const std::string &dirName) {
    static const size_t kStamp = 15;   // 8 digits + '_' + 6 digits
    // Need the stamp (0..14), a dash (15), and a non-empty name (16+).
    if(dirName.size() <= kStamp + 1 || dirName[kStamp] != '-') {
        return dirName;
    }
    for(size_t i = 0; i < kStamp; i++) {
        // Explicit '0'..'9', not std::isdigit (locale-dependent).
        const char c = dirName[i];
        if((i == 8) ? (c != '_') : (c < '0' || c > '9')) {
            return dirName;
        }
    }
    return dirName.substr(kStamp + 1);
}

// One listed game: `root`/`dirName` is where its slots live, `name` the display
// label (duplicates get their stamp appended).
struct GameEntry {
    std::string dirName;
    std::string name;
    std::string root;   // the base this game was found under
};

// What tells one game dir from another that shares its display name: a minted
// dir carries its own stamp, to the SECOND -- newGameDir breaks a name clash by
// bumping seconds, so a minute-granular label still reads identically. "" when
// the dir was hand-named and carries no stamp.
inline std::string gameDirStamp(const std::string &dirName) {
    if(dirName.size() <= 16 ||
       gameDisplayName(dirName).size() != dirName.size() - 16) {
        return "";
    }
    return dirName.substr(0, 4) + "-" + dirName.substr(4, 2) + "-" +
           dirName.substr(6, 2) + " " + dirName.substr(9, 2) + ":" +
           dirName.substr(11, 2) + ":" + dirName.substr(13, 2);
}

// The root a hand-named dir came from, as its last path element: the sheet's
// column is narrow and datadir::saves() is often absolute.
inline std::string gameRootLabel(const std::string &root) {
    const std::string leaf = std::filesystem::path(root).filename().string();
    return leaf.empty() ? root : leaf;
}

/* Duplicate labels get a suffix naming what makes them different. Count from
   dirName (immutable), not name: appending as we go would un-duplicate entries
   already labelled. One pass over the FULL list, so a cross-root collision is
   seen too; those disambiguate by ROOT, widened when two roots share a leaf. */
inline void stampDuplicateNames(std::vector<GameEntry> &games) {
    for(size_t i = 0; i < games.size(); i++) {
        const std::string orig = gameDisplayName(games[i].dirName);
        int n = 0;
        for(const GameEntry &e : games) {
            if(gameDisplayName(e.dirName) == orig) { n++; }
        }
        if(n <= 1) { continue; }

        std::string stamp = gameDirStamp(games[i].dirName);
        if(stamp.empty()) {
            stamp = gameRootLabel(games[i].root);
            for(const GameEntry &e : games) {
                if(&e == &games[i] || gameDisplayName(e.dirName) != orig) { continue; }
                if(!gameDirStamp(e.dirName).empty()) { continue; }
                if(gameRootLabel(e.root) == stamp) { stamp = games[i].root; break; }
            }
        }
        games[i].name += " (" + stamp + ")";
    }
}

/* Games under base, UNLABELLED: subdirectories holding at least one slot,
   sorted by dirName (chronological). A legacy flat save under base is NOT a
   game. Scanning is split from labelling because labelling must run once over
   the FINAL list: stamping per-base then again over the joined list double-
   suffixes an in-base duplicate. */
inline std::vector<GameEntry> scanGames(const std::string &base) {
    std::vector<GameEntry> games;
    namespace fs = std::filesystem;
    std::error_code ec;
    auto it = fs::directory_iterator(base, ec);
    if(ec) { return games; }   // base missing or not a directory
    for(const auto &entry : it) {
        if(!fs::is_directory(entry)) { continue; }
        const std::string dirName = entry.path().filename().string();
        if(list_saves(entry.path().string()).empty()) { continue; }
        games.push_back({dirName, gameDisplayName(dirName), base});
    }
    std::sort(games.begin(), games.end(),
              [](const GameEntry &a, const GameEntry &b) {
                  return a.dirName < b.dirName;
              });
    return games;
}

inline std::vector<GameEntry> list_games(const std::string &base) {
    std::vector<GameEntry> games = scanGames(base);
    stampDuplicateNames(games);
    return games;
}

/* Games under each base in turn: the Load sheet's save locations. The player's
   saves/ dir is always first; Game Debug adds trees (extra_save_roots). Each
   entry keeps its root, so a slot path is root/dirName/slot whichever root.
   Labels stamp across the WHOLE list; a repeated base is scanned once, else it
   contributes two entries sharing BOTH dirName and root -- labels nothing can
   separate. */
inline std::vector<GameEntry> list_games(const std::vector<std::string> &bases) {
    std::vector<GameEntry> games;
    std::vector<std::string> seen;
    for(const std::string &base : bases) {
        if(std::find(seen.begin(), seen.end(), base) != seen.end()) { continue; }
        seen.push_back(base);
        for(const GameEntry &e : scanGames(base)) { games.push_back(e); }
    }
    stampDuplicateNames(games);
    return games;
}

/* The e2e fixture saves, as a games base: fixtures live at
   e2e/fixtures/<slot>/save.json, so e2e/fixtures IS a game dir and "e2e" the
   base. cwd-relative on purpose: a fixture's save.json names its roster and
   crew defs cwd-relative too (resdir::path passes non-"res/" through). */
inline const std::string kFixtureRoot = "e2e";

// Resolve a bare slot name under base: base/<slot> (a legacy flat save)
// first, then the UNIQUE base/<game>/<slot>. "" when missing or ambiguous.
// "bare" is the contract, enforced (#269): a slot with a separator or control
// character is a path, not a name, and concatenating it walks out of base.
inline std::string find_slot(const std::string &base, const std::string &slot) {
    namespace fs = std::filesystem;
    if(!slugUsable(slot)) { return ""; }
    std::error_code ec;
    if(fs::exists(base + "/" + slot + "/save.json", ec)) {
        return base + "/" + slot;
    }
    std::string found;
    int n = 0;
    auto it = fs::directory_iterator(base, ec);
    if(ec) { return ""; }
    for(const auto &entry : it) {
        if(!fs::is_directory(entry)) { continue; }
        ec.clear();
        if(fs::exists(entry.path().string() + "/" + slot + "/save.json", ec)) {
            found = entry.path().string();
            n++;
        }
    }
    return n == 1 ? found + "/" + slot : "";
}

// The most recently WRITTEN save under base, as "<game dir>/<slot>"; "" when
// base holds none. Recency is the save.json mtime, NOT the game dir's start
// stamp. Ties break on the path, never on directory_iterator order. Game layout
// only: a legacy flat saves/<slot>/ is not offered.
inline std::string latestSave(const std::string &base) {
    namespace fs = std::filesystem;
    std::vector<std::pair<std::string, fs::file_time_type>> slots;
    std::error_code ec;
    auto it = fs::directory_iterator(base, ec);
    if(ec) { return ""; }   // base missing or not a directory
    for(const auto &entry : it) {
        if(!fs::is_directory(entry)) { continue; }
        const std::string game = entry.path().filename().string();
        for(const std::string &slot : list_saves(entry.path().string())) {
            // The FILE's mtime: a save overwrites save.json in place.
            const fs::path meta = entry.path() / slot / "save.json";
            ec.clear();
            const fs::file_time_type t = fs::last_write_time(meta, ec);
            if(ec) { continue; }   // stat failed: skip rather than throw
            slots.push_back({game + "/" + slot, t});
        }
    }
    if(slots.empty()) { return ""; }
    const auto newest = std::max_element(slots.begin(), slots.end(),
                                         [](const auto &a, const auto &b) {
                                             if(a.second != b.second) {
                                                 return a.second < b.second;
                                             }
                                             return a.first < b.first;
                                         });
    return newest->first;
}

// ---- quicksaves: a rotating pool of 100 slots in a game dir -------------
// quicksave-00 .. quicksave-99. F5 writes quicksave-<max NN + 1>, overwriting the
// oldest by mtime once full; F9 loads the newest. Age is mtime, not NN: after a
// wrap or a hand deletion the two orders diverge.
inline int quicksaveNN(const std::string &slot) {
    static const std::string kPfx = "quicksave-";
    if(slot.size() != kPfx.size() + 2) { return -1; }
    if(slot.compare(0, kPfx.size(), kPfx) != 0) { return -1; }
    const char a = slot[kPfx.size()], b = slot[kPfx.size() + 1];
    if(a < '0' || a > '9' || b < '0' || b > '9') { return -1; }
    return (a - '0') * 10 + (b - '0');
}
inline std::string quicksaveName(int nn) {
    if(nn < 0 || nn > 99) { return ""; }   // the pool is 00..99; "" = no slot
    char buf[16];
    std::snprintf(buf, sizeof buf, "quicksave-%02d", nn);
    return buf;
}

// The pool's live slots: name + its save.json last-write time (the FILE's mtime,
// not the slot dir's). Non-throwing.
inline std::vector<std::pair<std::string, std::filesystem::file_time_type>>
quicksaveSlots(const std::string &dir) {
    std::vector<std::pair<std::string, std::filesystem::file_time_type>> out;
    namespace fs = std::filesystem;
    std::error_code ec;
    auto it = fs::directory_iterator(dir, ec);
    if(ec) { return out; }   // dir missing or not a directory
    for(const auto &entry : it) {
        if(!fs::is_directory(entry)) { continue; }
        const std::string name = entry.path().filename().string();
        if(quicksaveNN(name) < 0) { continue; }
        const fs::path meta = entry.path() / "save.json";
        if(!fs::exists(meta, ec)) { continue; }
        ec.clear();
        const fs::file_time_type t = fs::last_write_time(meta, ec);
        if(ec) { continue; }   // stat failed: skip rather than throw
        out.push_back({name, t});
    }
    return out;
}

// Pool ordering: by mtime, ties broken on the slot number.
inline bool quicksaveOlder(
        const std::pair<std::string, std::filesystem::file_time_type> &a,
        const std::pair<std::string, std::filesystem::file_time_type> &b) {
    if(a.second != b.second) { return a.second < b.second; }
    return quicksaveNN(a.first) < quicksaveNN(b.first);
}

// The next quicksave slot: quicksave-<max NN + 1>, or the oldest live slot by
// mtime once the pool is full.
inline std::string nextQuicksave(const std::string &dir) {
    const auto slots = quicksaveSlots(dir);
    int maxNN = -1;
    for(const auto &s : slots) {
        const int nn = quicksaveNN(s.first);
        if(nn > maxNN) { maxNN = nn; }
    }
    std::string pick;
    if((int)slots.size() < 100 && maxNN + 1 < 100) {
        pick = quicksaveName(maxNN + 1);
    } else if(!slots.empty()) {
        const auto oldest =
            std::min_element(slots.begin(), slots.end(), quicksaveOlder);
        pick = quicksaveName(quicksaveNN(oldest->first));
    }
    return pick.empty() ? quicksaveName(0) : pick;
}

// The newest quicksave in dir by mtime ("" when it has none).
inline std::string latestQuicksave(const std::string &dir) {
    const auto slots = quicksaveSlots(dir);
    if(slots.empty()) { return ""; }
    const auto newest =
        std::max_element(slots.begin(), slots.end(), quicksaveOlder);
    return newest->first;
}

// Delete the save at dir (recursive, no shell). Refuses a path not strictly
// under base.
inline void delete_save(const std::string &dir, const std::string &base) {
    namespace fs = std::filesystem;
    const fs::path rel = fs::path(dir).lexically_relative(fs::path(base));
    const bool escapes = rel.empty() || rel == fs::path(".") ||
                         rel.has_root_path() ||
                         std::any_of(rel.begin(), rel.end(),
                                     [](const fs::path &e) { return e == ".."; });
    if(escapes) {
        throw std::runtime_error("delete_save: refusing to delete '" + dir
                                 + "' (not under '" + base + "/')");
    }
    std::error_code ec;
    fs::remove_all(dir, ec);
    if(ec) {
        throw std::runtime_error("delete_save: failed to delete '" + dir
                                 + "': " + ec.message());
    }
}

// Capture the live game state into dir (created if missing). Throws
// std::runtime_error naming the file on a write failure or an unresolvable ship.
void save_game(Game &g, const std::string &dir);

// Replace the live game state with the one in dir. CLI --load and the in-game
// Load menu. Same-system only: a cross-system load must build against the
// incoming system first (buildSaveWorld + commitSaveWorld, #305).
void load_game(Game &g, const std::string &dir);

/* The world a save's builders resolve against. Catalogs come from Game (they
   do not change with the system); the bodies do. A cross-system load builds
   against the INCOMING system while the running career is still intact, and
   only installs once every rule has passed (#305). */
struct LoadWorld {
    System &sys;
    TerrainBody *home;
    TerrainBody *sun;
    double time;   // the save's epoch
};

/* What a successful build produced, waiting to be installed. Nothing here is
   in the live world yet. */
struct BuiltSave;

/* Build the whole save against `w`. Throws on any rule -- including
   checkPartInvariants, addSeat and make_part/build_ship, which a cross-system
   load must refuse BEFORE the switch tears the career down. The live game is
   untouched except a roster swap that rolls back on throw. Does NOT move the
   clock: the commit does. Returns a heap BuiltSave the caller must either
   commitSaveWorld or delete. */
BuiltSave *buildSaveWorld(Game &g, const LoadWorld &w, const std::string &dir);

/* Adopt a successful build into the live game. Takes ownership of `b`.
   `fleetAlreadyGone` when installSystem already tore the old vehicles down
   (a cross-system load): resetWorld emptied World::vehicles. Moves the clock
   to the save's epoch and then parks the rails. */
void commitSaveWorld(Game &g, BuiltSave *b, bool fleetAlreadyGone);

/* Free a built save the caller decided not to commit (BuiltSave is opaque). */
void discardSaveWorld(BuiltSave *b);

/* Read and parse a save -- save.json plus every ship file -- and run everything
   worth refusing WITHOUT building anything. "" = looks loadable, else the reason
   in load_game's words (the validators are shared, not duplicated). A
   cross-system load switches systems before loading, and switchSystem tears the
   running game down, so anything worth refusing must be caught before that --
   against the target `sys` (loaded but not installed) and against `roster`: a
   save carrying its own is checked against its own, as the builders resolve it
   (#302). `allowGeomDrift` must be passed here too, or preflight refuses a load
   the build would have allowed (#456). */
std::string preflightSave(const std::string &dir, const PartsCatalog &cat,
                          const System &sys, const CrewRoster &roster,
                          bool allowGeomDrift);

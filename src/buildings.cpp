// buildings.cpp -- building catalog + world instances (see buildings.h).
#include "buildings.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <numbers>
#include <stdexcept>

#include "body.h"        // create_body
#include "buildingair.h" // air-relative drift rate
#include "equirect.h"    // equirectDir
#include "mesh.h"     // get_mesh
#include "physics.h"  // setPosRot
#include "resdir.h"   // resdir::path
#include "system.h"   // System
#include "terrain.h"  // TerrainBody, StaticBuilding
#include "texture.h"  // get_texture
#include "vehicle.h"  // faceAlong
#include "wheel.h"    // wheel::groundDist

const BuildingDef *BuildingsCatalog::find(const std::string &name) const {
    for(size_t i = 0; i < buildings.size(); i++) {
        if(buildings[i].name == name) { return &buildings[i]; }
    }
    return nullptr;
}

BuildingsCatalog load_buildings_catalog(const char *path) {
    std::ifstream f(path);
    if(!f.is_open()) {
        throw std::runtime_error(std::string("buildings: cannot open ") + path);
    }
    nlohmann::json doc;
    try {
        doc = nlohmann::json::parse(f, nullptr, true);
    } catch(const std::exception &e) {
        throw std::runtime_error(std::string("buildings: bad JSON in ") + path
                                 + std::string(": ") + e.what());
    }
    if(!doc.is_object() || !doc.contains("buildings") || !doc["buildings"].is_array()
       || doc["buildings"].empty()) {
        throw std::runtime_error(std::string("buildings: no buildings in ") + path);
    }

    BuildingsCatalog cat;
    const nlohmann::json &arr = doc["buildings"];
    for(size_t i = 0; i < arr.size(); i++) {
        const nlohmann::json &bv = arr[i];
        BuildingDef d;
        d.name = bv.value("name", std::string(""));
        if(d.name.empty()) {
            throw std::runtime_error(std::string("buildings: entry ")
                                     + std::to_string(i) + " of " + path
                                     + ": missing \"name\"");
        }
        const std::string ctx = "buildings: " + d.name + ": ";
        if(cat.find(d.name) != nullptr) {
            throw std::runtime_error(ctx + "duplicate building name");
        }
        d.display_name = bv.value("display_name", std::string(""));
        d.mesh = bv.value("mesh", std::string(""));
        d.texture = bv.value("texture", std::string(""));
        if(d.mesh.empty() || d.texture.empty()) {
            throw std::runtime_error(ctx + "missing \"mesh\"/\"texture\"");
        }
        if(bv.contains("collision_mesh")) {
            if(!bv["collision_mesh"].is_string()
               || bv["collision_mesh"].get<std::string>().empty()) {
                throw std::runtime_error(ctx + "\"collision_mesh\" must be a non-empty string");
            }
            d.collision_mesh = bv["collision_mesh"].get<std::string>();
        }
        cat.buildings.push_back(d);
    }
    return cat;
}

bool WorldBuilding::hasFlag(const std::string &f) const {
    for(size_t i = 0; i < flags.size(); i++) {
        if(flags[i] == f) { return true; }
    }
    return false;
}

std::string WorldBuilding::label(const BuildingsCatalog &cat) const {
    if(!display_name.empty()) { return display_name; }
    if(const BuildingDef *d = cat.find(type)) { return d->label(); }
    return type;
}

glm::dvec3 WorldBuilding::dir() const {
    const double lon = lon_deg * std::numbers::pi / 180.0;
    const double lat = lat_deg * std::numbers::pi / 180.0;
    return equirectDir(lon, lat);
}

/* #1315: how far a file may push a longitude. The spelling is KEPT (a pad may write
 * lon -44 or 316 for the same meridian and the dossier echoes whichever it wrote),
 * but only within one turn: dir() feeds it into cos/sin, so past that the number is
 * not a meridian anyone can read and the refusal is a typo rather than a paste. */
static void checkLonDeg(double lon, const std::string &ctx, const char *what) {
    if(!std::isfinite(lon) || lon < -360.0 || lon > 360.0) {
        std::string hint;
        if(std::isfinite(lon)) {
            char buf[64];
            std::snprintf(buf, sizeof buf, "%.4f", wrapLonDeg(lon));
            hint = std::string(" (wrapLonDeg would put it at ") + buf + ")";
        }
        throw std::runtime_error(ctx + std::string(what) + " must be in [-360, 360]" + hint);
    }
}

// One "world_buildings" array -> entries; `src` names the file for messages.
static std::vector<WorldBuilding> parse_building_array(const nlohmann::json &arr,
                                                       const std::string &src) {
    std::vector<WorldBuilding> out;
    for(size_t i = 0; i < arr.size(); i++) {
        const nlohmann::json &ev = arr[i];
        if(!ev.is_object()) {
            throw std::runtime_error(std::string("system: world_buildings entry ")
                                     + std::to_string(i) + " of " + src
                                     + " must be an object");
        }
        WorldBuilding w;
        w.id = ev.value("id", std::string(""));
        w.type = ev.value("type", std::string(""));
        w.display_name = ev.value("display_name", std::string(""));
        w.body = ev.value("body", std::string(""));
        const std::string ctx = "system: world_buildings[" + std::to_string(i)
                                + "] of " + src + ": ";
        if(w.id.empty()) { throw std::runtime_error(ctx + "missing \"id\""); }
        if(w.type.empty()) { throw std::runtime_error(ctx + "missing \"type\""); }
        if(w.body.empty()) { throw std::runtime_error(ctx + "missing \"body\""); }
        for(size_t k = 0; k < out.size(); k++) {
            if(out[k].id == w.id) {
                throw std::runtime_error(ctx + "duplicate id '" + w.id + "'");
            }
        }
        // Contextual errors: a bare .value() throws a type_error without the
        // file+field on a non-numeric value.
        auto optNum = [&](const nlohmann::json &obj, const char *key) -> double {
            if(!obj.contains(key)) { return 0.0; }
            if(!obj[key].is_number() || !std::isfinite(obj[key].get<double>())) {
                throw std::runtime_error(ctx + std::string("\"") + key
                                         + "\" must be a finite number");
            }
            return obj[key].get<double>();
        };
        if(ev.contains("orbit")) {
            /* Orbital placement: a circular-orbit authoring form that becomes a full
               Kepler state at placement. Mutually exclusive with air and surface. */
            if(ev.contains("lat_deg") || ev.contains("lon_deg") || ev.contains("air")) {
                throw std::runtime_error(ctx + "an orbital building must not also "
                                              "author \"lat_deg\"/\"lon_deg\"/\"air\"");
            }
            const nlohmann::json &ov = ev["orbit"];
            w.orbital = true;
            if(!ov.contains("alt_m") || !ov["alt_m"].is_number()
               || !std::isfinite(ov["alt_m"].get<double>())
               || ov["alt_m"].get<double>() <= 0.0) {
                throw std::runtime_error(ctx + "orbit needs a positive finite \"alt_m\"");
            }
            w.orb_alt_m = ov["alt_m"].get<double>();
            w.orb_inc_deg = optNum(ov, "inc_deg");
            w.orb_raan_deg = optNum(ov, "raan_deg");
            w.orb_phase_deg = optNum(ov, "phase_deg");
            if(ev.contains("attitude") && !ev["attitude"].is_string()) {
                throw std::runtime_error(ctx + "\"attitude\" must be a string");
            }
            w.att_mode = ev.value("attitude", std::string("body-fixed"));
            if(w.att_mode != "body-fixed" && w.att_mode != "sky-fixed") {
                throw std::runtime_error(ctx + "\"attitude\" must be \"body-fixed\" "
                                              "or \"sky-fixed\"");
            }
            if(ev.contains("spin")) {
                const nlohmann::json &sv = ev["spin"];
                w.spin_rate_deg_s = optNum(sv, "rate_deg_s");
                if(sv.contains("axis")) {
                    const nlohmann::json &av = sv["axis"];
                    if(!av.is_array() || av.size() != 3
                       || !av[0].is_number() || !av[1].is_number()
                       || !av[2].is_number()) {
                        throw std::runtime_error(ctx + "spin.axis must be [x, y, z] numbers");
                    }
                    w.spin_axis = glm::dvec3(av[0].get<double>(), av[1].get<double>(),
                                             av[2].get<double>());
                    if(glm::length(w.spin_axis) < 1e-9) {
                        throw std::runtime_error(ctx + "spin.axis must be nonzero");
                    }
                    w.spin_axis = glm::normalize(w.spin_axis);
                }
            }
        } else if(ev.contains("air")) {
            /* Air-relative placement (a balloon platform, buildingair.h). The body's
               atmosphere/wind check lives in validate_world_buildings. */
            if(ev.contains("lat_deg") || ev.contains("lon_deg")) {
                throw std::runtime_error(ctx + "an air building must not also "
                                              "author \"lat_deg\"/\"lon_deg\"");
            }
            if(ev.contains("attitude") || ev.contains("spin")) {
                throw std::runtime_error(ctx + "\"attitude\"/\"spin\" are orbital-only; "
                                              "an air platform holds its heading_deg");
            }
            const nlohmann::json &av = ev["air"];
            w.air = true;
            if(!av.contains("alt_m") || !av["alt_m"].is_number()
               || !std::isfinite(av["alt_m"].get<double>())
               || av["alt_m"].get<double>() <= 0.0) {
                throw std::runtime_error(ctx + "air needs a positive finite \"alt_m\"");
            }
            w.air_alt_m = av["alt_m"].get<double>();
            if(!av.contains("lat_deg")) {
                throw std::runtime_error(ctx + "air needs a \"lat_deg\"");
            }
            w.air_lat_deg = optNum(av, "lat_deg");
            // The drift rate divides by cos(lat): a polar platform is a singularity,
            // refused rather than clamped.
            if(w.air_lat_deg < -85.0 || w.air_lat_deg > 85.0) {
                throw std::runtime_error(ctx + "air \"lat_deg\" must be in [-85, 85]");
            }
            if(!av.contains("lon_deg")) {
                throw std::runtime_error(ctx + "air needs a \"lon_deg\"");
            }
            w.air_lon_deg = optNum(av, "lon_deg");
            checkLonDeg(w.air_lon_deg, ctx, "air \"lon_deg\"");
        } else {
            if(!ev.contains("lat_deg") || !ev["lat_deg"].is_number()
               || !ev.contains("lon_deg") || !ev["lon_deg"].is_number()
               || !std::isfinite(ev["lat_deg"].get<double>())
               || !std::isfinite(ev["lon_deg"].get<double>())) {
                throw std::runtime_error(ctx + "needs finite numeric \"lat_deg\"/\"lon_deg\"");
            }
            w.lat_deg = ev["lat_deg"].get<double>();
            // Kept as authored: only the magnitude is bounded (#1315), never the
            // spelling, since which one a pad file wrote is what the dossier echoes.
            w.lon_deg = ev["lon_deg"].get<double>();
            checkLonDeg(w.lon_deg, ctx, "\"lon_deg\"");
            if(w.lat_deg < -90.0 || w.lat_deg > 90.0) {
                throw std::runtime_error(ctx + "\"lat_deg\" must be in [-90, 90]");
            }
        }
        /* The SoI bubble of a driven building (#850); surface pads ignore it. */
        if(ev.contains("bubble_km")) {
            w.bubble_km = optNum(ev, "bubble_km");
            if(w.bubble_km <= 0.0) {
                throw std::runtime_error(ctx + "\"bubble_km\" must be positive");
            }
        }
        w.height_m = 5.0;
        w.heading_deg = 0.0;
        if(ev.contains("height_m")) {
            if(!ev["height_m"].is_number() || !std::isfinite(ev["height_m"].get<double>())) {
                throw std::runtime_error(ctx + "\"height_m\" must be a finite number");
            }
            w.height_m = ev["height_m"].get<double>();
        }
        if(ev.contains("heading_deg")) {
            // Finite: heading drives the air pose, so a NaN here is a NaN pose.
            if(!ev["heading_deg"].is_number() || !std::isfinite(ev["heading_deg"].get<double>())) {
                throw std::runtime_error(ctx + "\"heading_deg\" must be a finite number");
            }
            w.heading_deg = ev["heading_deg"].get<double>();
        }
        if(ev.contains("length_m")) {
            /* A deck extent, not a decoration: hsi::measure() puts the threshold an
               approach measures from at length_m/2, so a negative value would move it to
               the wrong end. */
            if(!ev["length_m"].is_number()
               || !std::isfinite(ev["length_m"].get<double>())
               || ev["length_m"].get<double>() < 0.0) {
                throw std::runtime_error(ctx + "\"length_m\" must be a finite"
                                               " non-negative number");
            }
            w.length_m = ev["length_m"].get<double>();
        }
        if(ev.contains("flags")) {
            if(!ev["flags"].is_array()) {
                throw std::runtime_error(ctx + "\"flags\" must be an array of strings");
            }
            for(const nlohmann::json &fv : ev["flags"]) {
                if(!fv.is_string() || fv.get<std::string>().empty()) {
                    throw std::runtime_error(ctx + "\"flags\" entries must be non-empty strings");
                }
                w.flags.push_back(fv.get<std::string>());
            }
        }
        out.push_back(w);
    }
    return out;
}

std::vector<WorldBuilding> parse_world_buildings(const nlohmann::json &doc,
                                                 const std::string &path) {
    if(!doc.contains("world_buildings")) { return {}; }
    const nlohmann::json &arr = doc["world_buildings"];
    if(!arr.is_array()) {
        throw std::runtime_error(std::string("system: \"world_buildings\" in ")
                                 + path + " must be an array");
    }
    return parse_building_array(arr, path);
}

/* One id names one building, across the WHOLE system (#890): the VAB picker,
   find_launch_site, each pad list and save.cpp's keys all resolve by id, so a second
   building with the same id silently shadows the first. ONE implementation for both
   writers, so their scopes cannot drift apart again. */
static void checkUniqueBuildingIds(const std::vector<WorldBuilding> &ws,
                                   const std::string &where) {
    for(size_t i = 0; i < ws.size(); i++) {
        for(size_t k = i + 1; k < ws.size(); k++) {
            if(ws[i].id != ws[k].id) { continue; }
            throw std::runtime_error(where + " building id '" + ws[i].id + "'");
        }
    }
}

std::vector<WorldBuilding> parse_world_buildings_all(
        const nlohmann::json &doc, const std::string &path) {
    std::vector<WorldBuilding> out;
    if(doc.contains("world_buildings_files")) {
        if(!doc["world_buildings_files"].is_array()) {
            throw std::runtime_error(std::string("system: \"world_buildings_files\" in ")
                                     + path + " must be an array of file names");
        }
        for(const nlohmann::json &fv : doc["world_buildings_files"]) {
            if(!fv.is_string() || fv.get<std::string>().empty()) {
                throw std::runtime_error(std::string("system: \"world_buildings_files\" entry of ")
                                         + path + " must be a non-empty file name");
            }
            const std::string name = fv.get<std::string>();
            std::ifstream f(resdir::path(name));
            if(!f.is_open()) {
                throw std::runtime_error("system: '" + path + "': cannot open"
                                         " world_buildings_files entry '" + name + "'");
            }
            nlohmann::json frag;
            try {
                frag = nlohmann::json::parse(f, nullptr, true);
            } catch(const std::exception &e) {
                throw std::runtime_error("system: '" + path + "': bad JSON in"
                                         " world_buildings_files entry '" + name
                                         + "': " + e.what());
            }
            // One level only: nesting turns a typo into an unbounded merge.
            if(frag.contains("world_buildings_files")) {
                throw std::runtime_error("system: '" + path + "': world buildings"
                                         " file '" + name + "' nests"
                                         " \"world_buildings_files\"");
            }
            if(!frag.contains("world_buildings")) {
                throw std::runtime_error("system: '" + path + "': world buildings"
                                         " file '" + name + "' has no"
                                         " \"world_buildings\" array");
            }
            const nlohmann::json &farr = frag["world_buildings"];
            if(!farr.is_array()) {
                throw std::runtime_error("system: \"world_buildings\" in '" + name
                                         + "' must be an array");
            }
            // An empty list is a typo: it would silently drop the site list.
            if(farr.empty()) {
                throw std::runtime_error("system: '" + path + "': world buildings"
                                         " file '" + name + "' names no pads");
            }
            for(const WorldBuilding &w : parse_building_array(farr, name)) {
                out.push_back(w);
            }
        }
    }
    // Fragments first: find_launch_site's default is the first VAB_LAUNCH_PAD
    // in this list, so the site file picks it.
    for(const WorldBuilding &w : parse_world_buildings(doc, path)) {
        out.push_back(w);
    }
    checkUniqueBuildingIds(out, "system: '" + path + "': duplicate world");
    return out;
}

glm::dmat3 buildingOrient(const glm::dvec3 &up, double heading_rad) {
    const glm::dmat3 base = faceAlong(up);
    const double c = std::cos(heading_rad), s = std::sin(heading_rad);
    // Spin about the building's local +Z (the up axis).
    return base * glm::dmat3(glm::dvec3(c, s, 0.0),
                             glm::dvec3(-s, c, 0.0),
                             glm::dvec3(0.0, 0.0, 1.0));
}

StripWind stripWind(const StaticBuilding &sb) {
    StripWind sw;
    /* A driven pose has no fixed deck axis to quote; a plain pad has an axis but no
       takeoff direction. Both dash in the UI -- a zero would read as "the strip points
       north" or "no wind". */
    if(sb.driven() || !sb.isRunway()) { return sw; }
    const glm::dvec3 up = sb.dir;
    const glm::dvec3 axis = sb.poseOrient[0];
    const glm::dvec3 east = equirectEast(up);
    const glm::dvec3 north = equirectNorth(up, east);
    double b = std::atan2(glm::dot(axis, east), glm::dot(axis, north))
             * 180.0 / std::numbers::pi;
    if(b < 0.0) { b += 360.0; }
    sw.bearing_deg = b;
    sw.strip = true;
    if(sb.parent == nullptr) { return sw; }
    const AtmosphereParams &atm = sb.parent->surface.atmosphere;
    if(!atm.has_wind()) { return sw; }
    double lon_deg = 0.0, lat_deg = 0.0;
    equirectLonLatDeg(up, lon_deg, lat_deg);
    // The DECK's altitude, not the body's mean radius: wind rows are keyed by altitude.
    const double alt = glm::length(sb.posePos) - sb.parent->seaLevelRadius();
    const glm::dvec3 w = windAt(atm.wind, alt, lat_deg, lon_deg);
    const glm::dvec3 horiz = east * w.x + north * w.y;   // windAt is (east, north, up)
    sw.along = glm::dot(horiz, axis);
    // Right hand of a pilot facing down the deck is nose x up, the same translation
    // [grndlog]'s arm= and Fright= make, so the named side matches the force paid.
    sw.across = glm::dot(horiz, glm::cross(axis, up));
    sw.wind_valid = true;
    return sw;
}

/* Everything place_world_buildings can reject, checked before anything is
   instantiated. A cross-system load runs this on the incoming system so a bad
   definition refuses BEFORE the switch tears the running game down (#302): a throw
   from inside the placement loop lands after the teardown. */
void validate_world_buildings(const System &sys, const BuildingsCatalog &cat) {
    for(const WorldBuilding &w : sys.world_buildings) {
        if(cat.find(w.type) == nullptr) {
            std::string avail;
            for(size_t i = 0; i < cat.buildings.size(); i++) {
                if(i) { avail += ", "; }
                avail += cat.buildings[i].name;
            }
            throw std::runtime_error("buildings: '" + w.id + "' has unknown type '"
                                     + w.type + "' (catalog has: " + avail + ")");
        }
        TerrainBody *hb = sys.find(w.body);
        if(hb == nullptr) {
            throw std::runtime_error("buildings: '" + w.id + "' names unknown body '"
                                     + w.body + "'");
        }
        /* An air platform needs air to float in AND a wind to ride: windAt asserts a
           non-empty table, and a render-only rim is not a drag regime. */
        if(w.air) {
            const AtmosphereParams &atm = hb->surface.atmosphere;
            if(!atm.physical() || !atm.has_wind()) {
                throw std::runtime_error("buildings: '" + w.id + "' is air-relative but "
                                         + w.body + " has no wind-bearing atmosphere");
            }
            if(w.air_alt_m >= atm.top()) {
                throw std::runtime_error("buildings: '" + w.id + "' floats at "
                                         + std::to_string(w.air_alt_m) + " m, above "
                                         + w.body + "'s air top");
            }
        }
        /* A driven building's bubble must stay clear of the terrain (#850): inside it
           the deck IS the ground, so one reaching the surface gives two in a frame. */
        if(w.air || w.orbital) {
            const double alt = w.air ? w.air_alt_m : w.orb_alt_m;
            if(alt - w.bubble_km * 1000.0 <= hb->reliefBound()) {
                throw std::runtime_error("buildings: '" + w.id + "' bubble (radius "
                                         + std::to_string(w.bubble_km) + " km) reaches "
                                         + w.body + "'s terrain -- raise the building "
                                         "or shrink \"bubble_km\"");
            }
        }
    }
    // Same rule parse enforces on a merged file: a caller can hand validate a list it
    // built itself (tests do exactly that) (#890).
    checkUniqueBuildingIds(sys.world_buildings, "buildings: duplicate world");
}

/* A driven building carries a frame node with a small SoI bubble (#850): a ship
   inside rides the building's rest frame. The node is a child of the pose frame (rot
   for air, inertial for orbital) and the building owns it. */
static void attach_bubble_frame(StaticBuilding *sp, TerrainBody *hb,
                                const WorldBuilding &w) {
    Frame *f = new Frame;
    f->name = w.id + " (bubble)";
    f->parent = sp->poseFrame();
    f->body = hb;
    f->rot_frame = hb->rot_frame;
    f->building = sp;
    f->soi = w.bubble_km * 1000.0;
    /* Same clock as the tree it joins, not the 0.0 default: a node minted into an
       already-running tree would otherwise fail moveToFrame's epoch assert when a
       wake hops a hull into it. load_system re-clocks the forest at t=0 after
       placement, which covers the startup route. */
    f->rail_time = sp->poseFrame()->rail_time;
    f->driven_tick = [sp](Frame *, double t) { sp->tickFrame(t); };
    f->parent->children.push_back(f);
    sp->frame = f;
    /* The tree is clocked at t=0 by load_system before placement; pre-fill the
       node so a paused spawn beside the building sees a valid frame. */
    sp->tickFrame(0.0);
}

/* The two driven branches land the same way: out of the world, pose evaluated at t=0,
   then the bubble node hung off that pose (#1418). The ground branch is deliberately
   NOT this -- a parked hull never moves and carries no bubble. */
static void attach_driven_building(StaticBuilding *sp, TerrainBody *hb,
                                   const WorldBuilding &w) {
    RemoveBody(sp->body);
    sp->tickPose(0.0);
    attach_bubble_frame(sp, hb, w);
}

std::string dedupBuildingName(std::vector<std::string> &taken,
                              const std::string &base) {
    std::string nm = base;
    int n = 2;
    while(true) {
        bool hit = false;
        for(const std::string &s : taken) {
            if(s == nm) { hit = true; break; }
        }
        if(!hit) { break; }
        nm = base + " #" + std::to_string(n);
        n++;
    }
    // Remembers what it handed out, so a caller cannot forget to record it.
    taken.push_back(nm);
    return nm;
}

void place_world_buildings(System &sys, const BuildingsCatalog &cat,
                           Shader *shader, TerrainBody *sun) {
    validate_world_buildings(sys, cat);
    /* One pass over world_buildings, in file order, is the whole rule: parse refuses a
       duplicate id across the merged list and the loop's id guard skips an
       already-placed building, so no label is asked for twice. */
    std::vector<std::string> taken;
    for(const WorldBuilding &w : sys.world_buildings) {
        const BuildingDef *def = cat.find(w.type);   // validated above
        TerrainBody *hb = sys.find(w.body);          // validated above
        /* Idempotent: installSystem places again after the switch (#850). */
        bool placed = false;
        for(const StaticBuilding *p : hb->pads) {
            if(p->id == w.id) { placed = true; break; }
        }
        if(placed) { continue; }
        Mesh *m = get_mesh(std::string("res/") + def->mesh);
        Texture *t = get_texture(std::string("res/") + def->texture);
        // The collider may be a subset of the visual; empty -> hull the visual.
        Mesh *cm = def->collision_mesh.empty()
                 ? nullptr : get_mesh(std::string("res/") + def->collision_mesh);
        StaticBuilding *sp = new StaticBuilding;
        sp->body = create_body(m, shader, t, 0, 0, 0, 0, cm);
        sp->parent = hb;
        sp->sun = sun;
        sp->id = w.id;
        const std::string base = w.label(cat);
        sp->display_name = dedupBuildingName(taken, base);
        if(sp->display_name != base) {
            /* `warning:`, not the throwing messages' `buildings:` prefix, so an author
               reading a load log can tell a rename from a refusal. Name the building
               that already owns the label -- the half the file's order hides. */
            std::string holder;
            for(const WorldBuilding &o : sys.world_buildings) {
                if(&o != &w && o.label(cat) == base) { holder = o.id; break; }
            }
            const std::string who = holder.empty()
                ? std::string("another building in this system")
                : "'" + holder + "'";
            printf("warning: building '%s' answers to \"%s\" -- \"%s\" is "
                   "already taken by %s\n", w.id.c_str(),
                   sp->display_name.c_str(), base.c_str(), who.c_str());
        }
        sp->flags = w.flags;
        // Deck extent, so a strip's approach measures to its threshold (#1246).
        sp->length_m = w.length_m;
        if(w.orbital) {
            // A space dock / station: a driven pose on a Kepler orbit in the body's
            // inertial frame.
            sp->orbital = true;
            const double d2r = std::numbers::pi / 180.0;
            const double r = hb->seaLevelRadius() + w.orb_alt_m;
            if(!buildingorbit::circularEpochState(r, w.orb_inc_deg * d2r,
                    w.orb_raan_deg * d2r, w.orb_phase_deg * d2r, hb->mu,
                    sp->epochPos, sp->epochVel)) {
                throw std::runtime_error("buildings: bad orbit for '" + w.id + "'");
            }
            sp->orbMu = hb->mu;
            sp->attMode = (w.att_mode == "sky-fixed")
                        ? buildingorbit::Mode::SkyFixed : buildingorbit::Mode::BodyFixed;
            sp->spinAxis = w.spin_axis;
            sp->spinRate = w.spin_rate_deg_s * d2r;
            // Immovable scenery: a mass-0 STATIC collider whose pose we drive each tick,
            // out of the world until the proximity gate adds it. Deliberately NOT
            // MakeKinematic: a teleported kinematic body did not block the ship in this
            // Bullet build.
            attach_driven_building(sp, hb, w);
        } else if(w.air) {
            /* A balloon platform: rides the zonal wind at its anchor, in the body's
               ROTATING frame. The drift rate is sampled ONCE here -- exact advection only
               for a steady zonal wind (buildingair.h). */
            sp->air = true;
            const double d2r = std::numbers::pi / 180.0;
            sp->airR = hb->seaLevelRadius() + w.air_alt_m;
            sp->airLat = w.air_lat_deg * d2r;
            sp->airLon0 = w.air_lon_deg;
            sp->airHeading = w.heading_deg * d2r;
            const glm::dvec3 wv = windAt(hb->surface.atmosphere.wind, w.air_alt_m,
                                         w.air_lat_deg, w.air_lon_deg);
            if(std::fabs(wv.y) > 1e-9 || std::fabs(wv.z) > 1e-9) {
                printf("warning: air building '%s': north/up wind ignored "
                       "(v1 drifts with the zonal component only)\n", w.id.c_str());
            }
            sp->airEast = wv.x;
            sp->airDriftRate = buildingair::driftRate(wv.x, sp->airR, sp->airLat);
            /* The deck keeps ordinary friction: a parked ship rides the platform's
               bubble (#850), where the deck IS static. */
            attach_driven_building(sp, hb, w);
        } else {
            const glm::dvec3 up = w.dir();
            sp->dir = up;
            sp->height_m = w.height_m;
            sp->heading_deg = w.heading_deg;
            const double heading = w.heading_deg * std::numbers::pi / 180.0;
            sp->posePos = sp->origin();
            sp->poseOrient = buildingOrient(up, heading);
            setPosRot(sp->body, sp->posePos, sp->poseOrient);
        }
        hb->pads.push_back(sp);
    }
}

StaticBuilding *find_launch_site(TerrainBody *body, const std::string &siteId) {
    if(body == nullptr) { return nullptr; }
    StaticBuilding *first = nullptr;
    for(auto *p : body->pads) {
        if(!p->hasFlag("VAB_LAUNCH_PAD")) { continue; }
        if(first == nullptr) { first = p; }
        if(!siteId.empty() && p->id == siteId) { return p; }
    }
    /* A named site that is missing, or is a building that is not a pad, is a
       config error rather than a request for the default. */
    return siteId.empty() ? first : nullptr;
}

/* --ground-line: both halves of Vehicle::groundContact, walked along a line instead of
   driven through a suspension. `ray=` is the collision world (a deck's hull, or
   nothing), `ana=` the analytic fall-through; they hand off at a collider outline. */
int groundLineProbe(System &sys, const std::string &spec) {
    // SITE,ALONG_M,AZ_DEG,LEN_M,STEP_M -- ALONG from where #1533 spawns a hull.
    const size_t c = spec.find(',');
    const std::string id = c == std::string::npos ? spec : spec.substr(0, c);
    double v[4] = {0.0, 0.0, 0.0, 0.0};
    const char *p = c == std::string::npos ? "" : spec.c_str() + c + 1;
    for(int i = 0; i < 4; i++) {
        char *e = nullptr;
        v[i] = std::strtod(p, &e);
        if(e == p || !std::isfinite(v[i])) {
            printf("error: --ground-line wants SITE,ALONG_M,AZ_DEG,LEN_M,STEP_M;"
                   " field %d of '%s'\n", i + 2, spec.c_str());
            return 1;
        }
        p = (*e == ',') ? e + 1 : e;
    }
    const double along = v[0], az = v[1], len = v[2], step = v[3];
    if(!(std::fabs(along) <= 10000.0 && step >= 0.05 && step <= 100.0
         && len >= 0.0 && len <= 10000.0)) {
        printf("error: --ground-line wants ALONG_M in [-10000, 10000],"
               " LEN_M in [0, 10000] and STEP_M in [0.05, 100]\n");
        return 1;
    }
    TerrainBody *hb = nullptr;
    StaticBuilding *site = nullptr;
    for(TerrainBody *b : sys.bodies) {
        if((site = find_launch_site(b, id)) != nullptr) { hb = b; break; }
    }
    if(site == nullptr) {
        printf("error: --ground-line has no VAB_LAUNCH_PAD named '%s' in this system\n",
               id.c_str());
        return 1;
    }
    if(site->driven()) {
        printf("error: --ground-line site '%s' is orbital or airborne: no deck to walk\n",
               id.c_str());
        return 1;
    }
    const glm::dvec3 start = site->spawnOrigin() + site->poseOrient[0] * along;
    /* One step before any ray: a pad's broadphase proxy is built from the transform it
       was ADDED with (#850), so a freshly placed deck is invisible to rays until the
       world has ticked once. This run exits after the sweep, so the step costs nothing. */
    physics_tick(0.001f);
    const glm::dvec3 up = glm::normalize(start);
    const glm::dvec3 east = equirectEast(up);
    const glm::dvec3 north = equirectNorth(up, east);
    // Compass azimuth, the same reading bedNoseDir takes (#1520).
    glm::dvec3 dir = north * std::cos(glm::radians(az)) + east * std::sin(glm::radians(az));
    dir -= up * glm::dot(dir, up);
    dir = glm::normalize(dir);
    const double sea = hb->seaLevelRadius();
    printf("[gline-cfg] site=%s body=%s along=%+.1f az=%.1f len=%.1f step=%.2f"
           " height_m=%.2f length_m=%.0f\n", id.c_str(), hb->name.c_str(), along, az,
           len, step, site->height_m, site->length_m);
    double prev = 0.0, worst = 0.0, worstAt = 0.0, dprev = 0.0;
    int misses = 0;
    bool havePrev = false;
    const double kBand = 14.0;   // deck + 6 m banks + margin, so no surface hides
    for(double d = 0.0; d <= len + 1e-9; d += step) {
        const glm::dvec3 rad = glm::normalize(start + dir * d);
        const double ana = (double)hb->GetTerrainHeight(glm::vec3(rad)) - sea;
        glm::dvec3 hit, nrm;
        const bool ray = groundRay(rad * (sea + ana + kBand),
                                   rad * (sea + ana - kBand), hit, nrm, nullptr);
        if(!ray) { misses++; }
        const double surf = ray ? glm::length(hit) - sea : ana;
        const double tilt = ray
            ? std::acos(std::clamp(glm::dot(glm::normalize(nrm), rad), -1.0, 1.0))
              * 180.0 / std::numbers::pi
            : 0.0;
        /* What a wheel standing at the ray's start would get: wheel.h::strutGround,
           the same call Vehicle::groundContact makes. Distances count DOWN from that
           start, where the analytic surface sits kBand - margin below (#1535). */
        const double wheel = ray
            ? ana + kBand - wheel::strutGround(kBand - (surf - ana),
                                               kBand - terrainMargin(), 1.0)
            : ana;
        if(havePrev && std::fabs(wheel - prev) > std::fabs(worst)) {
            worst = wheel - prev; worstAt = (d + dprev) * 0.5;
        }
        prev = wheel; dprev = d; havePrev = true;
        if(ray) {
            printf("[gline] d=%+8.2f ana=%+8.3f ray=%+8.3f over_ground=%+7.3f"
                   " wheel=%+8.3f tilt=%5.1f\n", d, ana, surf, surf - ana, wheel,
                   tilt);
        } else {
            printf("[gline] d=%+8.2f ana=%+8.3f ray=none wheel=%+8.3f\n",
                   d, ana, wheel);
        }
    }
    printf("[glinesum] site=%s az=%.1f along=%+.1f misses=%d maxstep=%+.3f at=%+.2f\n",
           id.c_str(), az, along, misses, worst, worstAt);
    return 0;
}

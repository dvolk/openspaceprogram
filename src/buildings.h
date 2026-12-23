// buildings.h -- building types (catalog) + world instances (system JSON).
//
// Catalog (res/data/buildings.json) is global; instances live in the system JSON
// under "world_buildings" and are placed onto TerrainBody::pads at load. lat/lon
// are DEGREES in the JSON and convert through equirectDir (radians). height_m is
// the ORIGIN above the terrain along local up; heading_deg spins about that up.
#pragma once

#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <nlohmann/json.hpp>

struct System;
class Shader;
struct TerrainBody;
class StaticBuilding;

// One building TYPE (catalog entry; instances reference it by name).
// Mesh paths are res-relative ("meshes/space_port.obj").
struct BuildingDef {
    std::string name;
    std::string display_name; // empty -> fall back to name
    std::string mesh;
    std::string texture;
    /* Optional collision mesh, when the visual one must not hull: a balloon
       platform's deck collides, its balloons don't. Empty -> hull the visual. */
    std::string collision_mesh;

    const std::string &label() const {
        return display_name.empty() ? name : display_name;
    }
};

struct BuildingsCatalog {
    std::vector<BuildingDef> buildings;
    const BuildingDef *find(const std::string &name) const;
};

// Parse + validate; throws std::runtime_error naming the file + field.
BuildingsCatalog load_buildings_catalog(const char *path);

// One world instance (the system JSON "world_buildings" entry).
struct WorldBuilding {
    std::string id;           // instance id: unique across the SYSTEM (#890) --
                              // placement, find_launch_site and the save's pose
                              // references all match on it. display_name is NOT
                              // unique; placement renames a clash (#883).
    std::string type;         // catalog name
    std::string display_name; // optional; empty -> catalog label
    std::string body;         // body name
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double height_m = 5.0;    // origin above terrain (space_port pad top)
    double heading_deg = 0.0; // spin about local up
    /* How far the deck runs along the building's long axis, metres, CENTRED on the
       origin; 0 = a point pad. A strip's origin is its MIDDLE, so an approach
       measures from the threshold at length_m/2 rather than from there (#1246). */
    double length_m = 0.0;
    std::vector<std::string> flags;

    /* Orbital placement (a dock / station): mutually exclusive with the surface
       lat/lon above. The circular spec is authoring sugar -- the engine propagates
       it as a Kepler conic (buildingorbit.h). Angles in DEGREES. */
    bool orbital = false;
    double orb_alt_m = 0.0;      // circular altitude above sea level
    double orb_inc_deg = 0.0;    // inclination
    double orb_raan_deg = 0.0;   // longitude of the ascending node
    double orb_phase_deg = 0.0;  // true anomaly at t = 0
    /* Attitude: "body-fixed" (nadir-pointing, tracks the orbit) or "sky-fixed"
       (constant inertial). An optional spin rides on top about a LOCAL axis. */
    std::string att_mode = "body-fixed";
    double spin_rate_deg_s = 0.0;
    glm::dvec3 spin_axis = glm::dvec3(0.0, 1.0, 0.0);

    /* Air-relative placement (a balloon platform): mutually exclusive with both
       the orbital spec and the surface lat/lon. Holds its lat/alt and drifts east
       with the zonal wind sampled at the anchor. Needs a wind table. */
    bool air = false;
    double air_alt_m = 0.0;     // above the sea-level datum
    double air_lat_deg = 0.0;   // held; |lat| <= 85 (the drift divides by cos lat)
    double air_lon_deg = 0.0;   // anchor longitude at t = 0

    /* The SoI bubble a DRIVEN building carries (#850): a frame node of this radius
       rides the building's pose, so a ship inside is at rest relative to it. Must
       stay clear of the terrain (validated). Surface pads get no node. */
    double bubble_km = 10.0;

    bool hasFlag(const std::string &f) const;
    // display_name, else the catalog label, else the type.
    std::string label(const BuildingsCatalog &cat) const;
    // Unit up direction in the body's rotating frame (equirect convention).
    glm::dvec3 dir() const;
};

// Parse the root "world_buildings" array (optional; empty if absent).
// Throws on bad/missing fields. `path` is for error messages.
std::vector<WorldBuilding> parse_world_buildings(const nlohmann::json &doc,
                                                 const std::string &path);

/* The inline array PLUS the fragments named by the root "world_buildings_files"
   array ("res/..." names resolve through resdir). Fragments may not nest.

   Fragment entries come FIRST, then the inline array: find_launch_site's default
   is the first VAB_LAUNCH_PAD in the merged list, so an inline pad can never
   pre-empt a site file's chosen default. Throws on a duplicate id. */
std::vector<WorldBuilding> parse_world_buildings_all(
    const nlohmann::json &doc, const std::string &path);

/* Building orientation: +Z along `up` (radial), then spun `heading` rad
   about that axis. Ship placement uses the same matrix so a headed pad
   carries its ships. */
glm::dmat3 buildingOrient(const glm::dvec3 &up, double heading_rad);

/* #1294: the two facts a pilot picks a runway with. NOT the authored heading_deg --
   that is a spin about local up off faceAlong's discrete axis pick, not a compass
   bearing (#1247). This bearing is derived from the pose the game actually stands
   the hull in, so it IS the hdg= the spawned hull prints. The wind pair is the site's
   own wind (the NARROWEST authored band covering the place, at the deck's altitude)
   resolved on that axis: +along is a TAILWIND, +across blows toward a pilot's RIGHT.
   `strip` is false with no deck axis (a pad, or a moving air/orbital pose);
   wind_valid is false with no wind to ask, and both dash in the UI, never 0 (#1294). */
struct StripWind {
    bool strip = false;
    bool wind_valid = false;
    double bearing_deg = 0.0;   // clockwise from local north [deg]
    double along = 0.0;         // m/s, + = tailwind
    double across = 0.0;        // m/s, + = toward the pilot's right
};
StripWind stripWind(const StaticBuilding &sb);

/* Two buildings in one system that answer to one label are ONE transfer target: the
   identity is {label, kind} with no body term (transferplanner.h:TargetRef), so
   clicking either row resolves the first, and rows are built from the body the hull
   is inside -- a same-named station around a DIFFERENT body takes over the selection
   when the hull crosses into that SoI (#883). Hence `taken` spans the SYSTEM.
   The rule matches a ship name on spawn (vehicle.h:dedupVehicleName): the first keeps
   the base, the rest get " #2", " #3". `taken` learns the name it returns. */
std::string dedupBuildingName(std::vector<std::string> &taken,
                              const std::string &base);

/* The checks place_world_buildings would throw on, without instantiating or needing
   physics. A cross-system load runs this on the incoming system so a bad definition
   refuses before the switch destroys the running game (#302). */
void validate_world_buildings(const System &sys, const BuildingsCatalog &cat);

/* Instantiate every world building on its body (TerrainBody::pads).
   `sys.world_buildings` must already be parsed; needs live physics
   (create_physics) and a part shader. Validates first (see above). */
void place_world_buildings(System &sys, const BuildingsCatalog &cat,
                           Shader *shader, TerrainBody *sun);

/* The body's launch site for `siteId`: that pad, if it carries one flagged
   "VAB_LAUNCH_PAD", else nullptr. An empty `siteId` asks for the default. */
StaticBuilding *find_launch_site(TerrainBody *body, const std::string &siteId);

/* --ground-line (#1535): walk a line across one site and print both ground answers a
   wheel gets, then leave. Returns the process exit code. */
int groundLineProbe(System &sys, const std::string &spec);

// system.h -- the loaded star system and its JSON loader.
#pragma once

#include <algorithm>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

#include "buildings.h"
#include "terrain.h"
#include "frame.h"
#include "shader.h"
#include "job.h"

// One debris belt (root "belts" array): a named annulus orbiting the STAR,
// inner/outer [m] from it. Same shape as a body's "surface.rings" band; name is
// documentation, the array's order is the draw order.
struct BeltParams {
    std::string name;
    double inner = 0.0;   // [m] from the star
    double outer = 0.0;   // [m] from the star
};

struct System {
    std::vector<TerrainBody *> bodies;
    TerrainBody *root;      // the star (frame-tree root)
    TerrainBody *home;      // calendar + default spawn body (JSON "home")

    // The star field: six cubemap face names in GL order (+X,-X,+Y,-Y,+Z,-Z),
    // derived by the loader from the JSON "skybox" directory -- the loader owns
    // the order, not the data. Required: every shipped system names its own sky.
    std::vector<std::string> skybox_faces;

    // Debris belts from the root "belts" array, drawn on the orbital maps.
    // Optional. Belts orbit the star's equator; a body's own annuli are
    // surface.rings, not this.
    std::vector<BeltParams> belts;

    // Root "world_buildings" array PLUS the fragments named by the root
    // "world_buildings_files" array (buildings.h merges them, fragments first).
    // Optional. place_world_buildings instantiates them onto TerrainBody::pads
    // once physics + a shader live.
    std::vector<WorldBuilding> world_buildings;

    // Read-only, so const: a caller validating a save against a system it does
    // not own yet (#302/#303) holds it by const reference.
    TerrainBody *find(const std::string &name) const {
        for(auto&& b : bodies) {
            if(b->name == name) { return b; }
        }
        return nullptr;
    }
};

// Read a star-system JSON (res/systems/) and build each TerrainBody with its
// inertial + rotating frame tree. Light phase only (surface params + frames +
// home); the heavy phase is postHeavyPhase. Caller must run create_physics()
// first. `progress` runs on the caller's thread after each body's light phase.
System load_system(const char *path, Shader *terrainshader, Shader *sunshader,
                   std::function<void(size_t i, size_t total,
                                      const std::string &name)> progress = nullptr);

// Geometric MEAN solar day (#201), never 2*pi/(spin-orb) (divides by ~0 near
// lock). Call at load: it walks frame chains, leaving them at t=T, so
// load_system re-runs UpdateOrbitRails(0) afterwards.
double measureSolarDay(Frame *root, TerrainBody *body, TerrainBody *sun);

/* #1642: one body's root build parked until the SIM clock reaches `after`, so a scripted
   run can force "a consumer looked first, the terrain landed later" the same way at --jobs
   12 or under --pin-steps, where the job runner would otherwise run it inline. */
struct HeldHeavy {
    TerrainBody *body;
    double after;      // [s] sim time before which the build is not posted
    bool posted = false;
};

// The heavy phase per body: `sync` builds synchronously (the player's bodies +
// the star), the rest stream in on the JobRunner. `held` bodies are parked in
// `pending` for the caller to post on its own clock. Defined in main.cpp.
void postHeavyPhase(System &sys, const std::vector<TerrainBody *> &sync,
                    JobRunner &jobs, Shader *atmosphereshader,
                    Shader *cloudshader, Shader *oceanshader,
                    Shader *ringshader, int cloudres,
                    const std::vector<HeldHeavy> &held = {},
                    std::vector<HeldHeavy> *pending = nullptr);

// Star-system slugs in `dir` (json stems, sorted); empty if missing/none.
inline std::vector<std::string> list_systems(const std::string &dir) {
    std::vector<std::string> names;
    namespace fs = std::filesystem;
    std::error_code ec;
    auto it = fs::directory_iterator(dir, ec);
    if(ec) { return names; }
    for(const auto &entry : it) {
        const fs::path &p = entry.path();
        if(p.extension() != ".json") { continue; }
        names.push_back(p.stem().string());
    }
    std::sort(names.begin(), names.end());
    return names;
}

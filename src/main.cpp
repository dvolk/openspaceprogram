// Open Space Program

#include <stdio.h>
#include <algorithm>
#include <cassert>
#include <cctype>
#include <chrono>
#include <ctime>
#include <cstdlib>
#include <filesystem>
#include <vector>
#include <string>
#include <cmath>
#include <numbers>
#include <fstream>
#include <map>
#include <set>

#include <SDL3/SDL.h>
#include <SDL3/SDL_keycode.h>

#define GLM_ENABLE_EXPERIMENTAL

#include <glm/gtc/noise.hpp>
#include <glm/gtx/norm.hpp>
#include <glm/gtx/projection.hpp>
#include <glm/gtx/vector_angle.hpp>
#include <glm/gtx/polar_coordinates.hpp>

#include "display.h"
#include "lookhist.h"   // lookBands: --look-hist's row (#1506)
#include "mesh.h"
#include "shader.h"
#include "camera.h"
#include "body.h"
#include "parsenum.h"   // parseNum: one number law for every dial the CLI sets
#include "physics.h"
#include "gldebug.h"
#include "frame.h"
#include "shipdef.h"
#include "constants.h"  // kRingMeshRadiusM: the ring meshes the plane overlay scales about the eye
#include "fmt.h"        // fmt_accel: --fleet-report's pad g, the dossier's readout
#include "staging.h"  // --fleet-report: the same staging table the VAB draws
#include "equirect.h"  // wrapLonDeg: a --startship lon is STORED wrapped
#include "crew.h"
#include <nlohmann/json.hpp>
#include "billboard.h"
#include "texture.h"
#include "skybox.h"
#include "postfx.h"
#include "ui.h"
#include "siminput.h"
#include "terrain.h"
#include "system.h"
#include "vehicle.h"
#include "part.h"
#include "radialtest.h"
#include "docktest.h"
#include "aerosweep.h"
#include "terrainaudit.h"
#include "buildings.h"
#include "game.h"
#include "events.h"
#include "tick.h"
#include "render.h"
#include "gameui.h"
#include "vab.h"
#include "save.h"
#include "question.h"
#include "scene.h"      // SceneId: the scene stack main drives
#include "datadir.h"
#include "resdir.h"
#include "console.h"

#include <assimp/Importer.hpp>
#include <assimp/scene.h>
#include <assimp/postprocess.h>

#include "cli.h"

#include "../middleware/imgui/imgui.h"
#include "../middleware/imgui/backends/imgui_impl_sdl3.h"
#include "../middleware/imgui/backends/imgui_impl_opengl3.h"
#include "../middleware/implot/implot.h"


/* ResourceType / ResourceContent / PartDef live in shipdef.h. */

// Pump the SDL queue during pre-loop load so a window-close is honoured
// promptly (poll_events() only runs in the main loop). True = quit asked.
static bool pumpLoadingQuit() {
    SDL_Event ev;
    while(SDL_PollEvent(&ev)) {
        ImGui_ImplSDL3_ProcessEvent(&ev);
        if(ev.type == SDL_EVENT_QUIT) { return true; }
    }
    return false;
}

// Centered "loading..." label on black, so the window never sits blank.
static void drawLoadingFrame(Renderer &display, ImFont *font, const char *text) {
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplSDL3_NewFrame();
    ImGui::NewFrame();

    display.Clear(0, 0, 0, 1);

    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImGui::GetIO().DisplaySize);
    ImGui::Begin("loading", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                 ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoSavedSettings |
                 ImGuiWindowFlags_NoBringToFrontOnFocus);
    ImGui::PushFont(font);
    const ImVec2 ts = ImGui::CalcTextSize(text);
    ImGui::SetCursorPos(ImVec2((ImGui::GetWindowWidth()  - ts.x) * 0.5f,
                               (ImGui::GetWindowHeight() - ts.y) * 0.5f));
    ImGui::TextUnformatted(text);
    ImGui::PopFont();
    ImGui::End();

    // Leave GL state as the main loop's ImGui pass expects (no bound program).
    glUseProgram(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    display.SwapBuffers();
}

// The deferred half of the heavy phase, so a held build posts exactly like a load-time one.
static void postBodyBuild(TerrainBody *b, JobRunner &jobs, const WorldShaders &world,
                          int cloudres) {
    const std::string label = std::string("Terrain (") + b->name + ")";
    // The worker body uses only `b` (BuildRootGeoms is pure); the rest
    // feed the main-thread continuation.
    jobs.post(label,
        [b, world, cloudres, &jobs]() -> std::function<void()> {
        auto r = b->BuildRootGeoms();   // worker: pure math
        return [b, r, world, cloudres, &jobs]() {
            b->Finish(r, world.atmosphere, world.cloud, cloudres,
                      world.ocean, world.ring, jobs);
        };
    });
}

// The heavy phase (max_height + root terrain + shells): `sync` builds inline
// (solid from frame one), the rest defer to the worker. The star is always sync,
// at most two planets are. A `held` body (#1642) is neither: the caller posts it.
void postHeavyPhase(System &sys, const std::vector<TerrainBody *> &sync,
                    JobRunner &jobs, const WorldShaders &world, int cloudres,
                    const std::vector<HeldHeavy> &held) {
    std::vector<TerrainBody *> isSync;
    isSync.push_back(sys.root);   // the star, always solid
    for(TerrainBody *b : sync) {
        if(b == nullptr || b == sys.root) { continue; }
        bool dup = false;
        for(TerrainBody *e : isSync) { if(e == b) { dup = true; break; } }
        if(!dup && isSync.size() < 3) { isSync.push_back(b); }
    }
    auto inSync = [&](TerrainBody *b) {
        for(TerrainBody *e : isSync) { if(e == b) { return true; } }
        return false;
    };
    auto heldBody = [&](TerrainBody *b) {
        for(const HeldHeavy &h : held) { if(h.body == b) { return true; } }
        return false;
    };
    {   // e2e anchor: sync is solid at frame one, held is solid at `after`
        std::string names;
        for(TerrainBody *e : isSync) { if(!names.empty()) { names += ", "; }
            names += e->name; }
        size_t holds = 0;
        for(TerrainBody *b : sys.bodies) { if(heldBody(b)) { holds++; } }
        printf("[heavy] sync: %s (%zu deferred, %zu held)\n", names.c_str(),
               sys.bodies.size() - isSync.size() - holds, holds);
        fflush(stdout);
    }
    for(TerrainBody *b : sys.bodies) {
        if(heldBody(b)) { continue; }
        if(inSync(b)) {
            b->Finish(b->BuildRootGeoms(), world.atmosphere, world.cloud,
                      cloudres, world.ocean, world.ring, jobs);
        } else {
            postBodyBuild(b, jobs, world, cloudres);
        }
    }
}


/* --terrain-hold-body NAME,AFTER_S (#1642) resolved against THIS system. False plus a named
   reason, the way every other dial says a name missed. A held sync body would leave the
   player's hull over an unbuilt planet, so that is refused rather than left to the docs. */
static bool resolveHeldBodies(const System &sys, const std::vector<TerrainBody *> &sync,
                              const std::vector<std::string> &specs, int generation,
                              std::vector<HeldHeavy> &held) {
    for(const std::string &spec : specs) {
        const size_t at = spec.find(',');
        if(at == std::string::npos) {
            printf("error: --terrain-hold-body wants NAME,AFTER_S: '%s'\n", spec.c_str());
            return false;
        }
        double after = 0.0;
        if(!parseNum(spec.substr(at + 1), &after) || !(after >= 0.0)) {
            printf("error: --terrain-hold-body AFTER_S is a non-negative number: '%s'\n",
                   spec.c_str());
            return false;
        }
        const std::string name = spec.substr(0, at);
        TerrainBody *b = sys.find(name);
        if(b == nullptr) {
            printf("error: --terrain-hold-body: no body '%s' in this system\n",
                   name.c_str());
            return false;
        }
        for(const HeldHeavy &e : held) {
            if(e.name == name) {
                printf("error: --terrain-hold-body names '%s' twice\n", name.c_str());
                return false;
            }
        }
        if(b == sys.root) {
            printf("error: --terrain-hold-body %s: the star is always solid\n",
                   name.c_str());
            return false;
        }
        for(TerrainBody *e : sync) {
            if(e == b) {
                printf("error: --terrain-hold-body %s: you start on it, so its ground is"
                       " built at load\n", name.c_str());
                return false;
            }
        }
        held.push_back(HeldHeavy{b, name, generation, after, false});
        printf("[heavy] %s: root build held until t=%.2fs\n", name.c_str(), after);
    }
    return true;
}

/* Split "name,def,body,scenario" plus OPTIONAL fields: the bare pad id (as every
   e2e ARGS line spells it) or named k=v pairs -- site=, lat=, lon=, alt=, speed=,
   heading=, pitch=, roll=, yaw=, aoa=, ahead=, side=, up=. Degrees, metres, metres
   ASL. False + `err` naming what is wrong. */
static bool splitStartship(const std::string &spec, DebugStartShip &out,
                           std::string &err) {
    std::vector<std::string> f;
    std::string cur;
    for(char c : spec) {
        if(c == ',') { f.push_back(cur); cur.clear(); }
        else { cur += c; }
    }
    f.push_back(cur);
    if(f.size() < 4) {
        err = "expected name,def,body,scenario[,site][,lat=..,lon=..][,alt=..]"
              "[,speed=..,heading=..,pitch=..,roll=..,yaw=..,aoa=..]";
        return false;
    }
    for(size_t k = 0; k < 4; k++) {
        if(f[k].empty()) {
            err = "field " + std::to_string(k + 1) + " is empty";
            return false;
        }
    }
    out.name = f[0];
    out.ship = f[1];
    out.body = f[2];
    out.scenario = f[3];
    bool got_site = false, got_lat = false, got_lon = false, got_alt = false;
    bool got_speed = false, got_hdg = false, got_pitch = false;
    bool got_roll = false, got_yaw = false, got_aoa = false;
    bool got_ahead = false, got_side = false, got_up = false;
    for(size_t k = 4; k < f.size(); k++) {
        const std::string &fld = f[k];
        const std::string at = "field " + std::to_string(k + 1) + " '" + fld + "': ";
        const size_t eq = fld.find('=');
        if(eq == std::string::npos) {
            // The bare form is the pad id, and only in the slot it has always sat
            // in; once a named param has been read, a bare word is a typo.
            if(k != 4 || got_site) {
                err = at + "not name=value (a bare field is the pad id, and only as "
                           "the fifth field when site= has not named one)";
                return false;
            }
            out.site = fld;
            got_site = true;
            continue;
        }
        const std::string key = fld.substr(0, eq);
        const std::string val = fld.substr(eq + 1);
        if(key.empty() || val.empty()) {
            err = at + "needs a name and a value";
            return false;
        }
        double num = 0.0;
        if(key == "site") {
            if(got_site) { err = at + "\"site\" given twice"; return false; }
            out.site = val;
            got_site = true;
        } else if(key == "lat" || key == "lon") {
            bool &got = key == "lat" ? got_lat : got_lon;
            if(got) { err = at + '"' + key + "\" given twice"; return false; }
            if(!parseNum(val, &num)) {
                err = at + '"' + key + "\" is not a number";
                return false;
            }
            if(key == "lat") {
                if(num < -90.0 || num > 90.0) {
                    err = at + "\"lat\" must be in [-90, 90]";
                    return false;
                }
                out.lat_deg = num;
            } else {
                // Wrap once, here, so the angle the spawn's trig sees and the number
                // the Spawn line echoes are the same number (wrapLonDeg, equirect.h).
                out.lon_deg = wrapLonDeg(num);
            }
            got = true;
        } else if(key == "alt") {
            // Metres, not a fraction: metres ASL is what the logs and maps print,
            // so the number asked is the number to check the run against. Above the
            // air top is legal (a bed in vacuum is #816's question); below the datum
            // is not -- the sea is not an altitude.
            if(got_alt) { err = at + "\"alt\" given twice"; return false; }
            if(!parseNum(val, &num)) {
                err = at + '"' + key + "\" is not a number";
                return false;
            }
            if(num <= 0.0) {
                err = at + "\"alt\" is in metres above mean sea level, so it must be "
                           "positive (not a fraction, and not underground)";
                return false;
            }
            out.alt_m = num;
            got_alt = true;
        } else if(key == "speed" || key == "heading" || key == "pitch"
               || key == "roll" || key == "yaw" || key == "aoa") {
            /* The bed's STATE (#1220, plus #1223's aoa=). Degrees and m/s like every
               number here. speed= is a magnitude (backwards is heading=/yaw=);
               pitch= is off the local horizon and aoa= off the flow, so past +-90
               either is a direction spelled in the wrong field. */
            bool &got = key == "speed" ? got_speed : key == "heading" ? got_hdg
                      : key == "pitch" ? got_pitch : key == "roll" ? got_roll
                      : key == "yaw" ? got_yaw : got_aoa;
            if(got) { err = at + '"' + key + "\" given twice"; return false; }
            if(!parseNum(val, &num)) {
                err = at + '"' + key + "\" is not a number";
                return false;
            }
            if(key == "speed" && num < 0.0) {
                err = at + "\"speed\" is a magnitude -- turn around with heading= or yaw="
                           " rather than asking for a negative one";
                return false;
            }
            if((key == "pitch" || key == "aoa") && (num < -90.0 || num > 90.0)) {
                err = at + '"' + key + "\" must be in [-90, 90] deg off the "
                           + (key == "pitch" ? "local horizon" : "flow")
                           + " -- past that the direction is a heading";
                return false;
            }
            if(key == "heading") {
                // Same reason lon is wrapped at the parse: the number the spawn's trig
                // sees and the number the Spawn line echoes must be one number.
                num = wrapLonDeg(num);
            } else if(key == "roll" || key == "yaw") {
                // Signed wrap: a bank or a sideslip keeps the way it was asked, and an
                // unwrapped 1e300 would land the hull somewhere arbitrary while clipping
                // the echo that is supposed to report it.
                num = wrapSignedDeg(num);
            }
            double DebugStartShip::*slot = key == "speed" ? &DebugStartShip::speed_mps
                                     : key == "heading" ? &DebugStartShip::heading_deg
                                     : key == "pitch" ? &DebugStartShip::pitch_deg
                                     : key == "roll" ? &DebugStartShip::roll_deg
                                     : key == "yaw" ? &DebugStartShip::yaw_deg
                                                    : &DebugStartShip::aoa_deg;
            (out.*(slot)) = num;
            got = true;
        } else if(key == "ahead" || key == "side" || key == "up") {
            /* Where to STAND the bed (#1251), metres along the bed's own axes: ahead
               along its velocity, up its radial, side = cross(up, ahead). Signed, and
               it moves the place, not the state (SpawnPlace::off_*_m). Unbounded here:
               what a bed can carry is answered in build_start_vehicles. */
            bool &got = key == "ahead" ? got_ahead : key == "side" ? got_side : got_up;
            if(got) { err = at + '"' + key + "\" given twice"; return false; }
            if(!parseNum(val, &num)) {
                err = at + '"' + key + "\" is not a number (metres, signed)";
                return false;
            }
            double DebugStartShip::*slot = key == "ahead" ? &DebugStartShip::off_ahead_m
                                     : key == "side" ? &DebugStartShip::off_side_m
                                                     : &DebugStartShip::off_up_m;
            (out.*(slot)) = num;
            got = true;
        } else {
            err = at + "unknown optional field \"" + key
                  + "\" (known: site, lat, lon, alt, speed, heading, pitch, roll, yaw,"
                  " aoa, ahead, side, up)";
            return false;
        }
    }
    // A lone coordinate is a typo, and the other half of the pair IS a place: flying
    // to lon 0 is not the same as not asking, so refuse instead of defaulting.
    if(got_lat != got_lon) {
        err = got_lat ? "lat needs lon" : "lon needs lat";
        return false;
    }
    return true;
}

/* Register the CLI headless hooks (cli.h). Only armed ones are registered; within
   a phase the registration order IS the firing order. Each act() runs at fire time,
   against that frame's state. These are observation dumps, not actions -- the
   actions are UI clicks now (tests/test_hooks.cpp pins the invariants). */
static void installHeadlessHooks(Game &game) {
    GameArgs &args = game.args;

    /* --atlas-dump: the System Atlas as text; reads the system, not the window, so
       it works from any scene. The e2e cover for the dossier's rows, which --ui-list
       reaches only through uiText (#601). */
    if(args.atlas_dump_ms >= 0) {
        game.addHook(kHookPreScene, args.atlas_dump_ms, nullptr,
                     [](Game &g) { dumpAtlas(g); });
    }
    /* --staff-dump: the Staff Lounge as text; reads the roster + world, not the
       window, so it works from any scene. */
    if(args.staff_dump_ms >= 0) {
        game.addHook(kHookPreScene, args.staff_dump_ms, nullptr,
                     [](Game &g) { dumpStaff(g); });
    }
    /* --stage-dump: the staging tree as text (#1009). Reads g.vab.build, or the
       active hull when the editor holds nothing, so it works from any scene.
       Pre-scene like the others: a label edit does not reorder the parts vector. */
    if(args.stage_dump_ms >= 0) {
        game.addHook(kHookPreScene, args.stage_dump_ms, nullptr,
                     [](Game &g) { dumpStageTree(g); });
    }
    /* --hub-cam-dump: the live camera pose in the home's ROTATING frame, i.e.
       exactly what surface.hub_camera authors (#1509). Post-refresh like
       --map-dump: the pose to copy is the one this frame drew. */
    if(args.hub_cam_dump_ms >= 0) {
        game.addHook(kHookPostRefresh, args.hub_cam_dump_ms, nullptr,
                     [](Game &g) {
            if(g.camera == nullptr || g.home == nullptr) { return; }
            Frame *rf = simWorld().ship ? simWorld().ship->frame : g.home->frame;
            Frame *rot = g.home->frame->getRotFrame();
            if(rf == nullptr || rot == nullptr) { return; }
            const glm::dmat3 o = glm::transpose(rot->GetOrientRelTo(rf));
            const glm::dvec3 p = o * (g.camera->pos
                                      - rot->GetPositionRelTo(rf));
            const glm::dvec3 f = o * g.camera->forward;
            const glm::dvec3 u = o * g.camera->up;
            printf("[hubcam] rot pos=%.4f,%.4f,%.4f fwd=%.9f,%.9f,%.9f"
                   " up=%.9f,%.9f,%.9f fov=%.1f\n",
                   p.x, p.y, p.z, f.x, f.y, f.z, u.x, u.y, u.z,
                   glm::degrees(g.camera->fov));
            fflush(stdout);
        });
    }
    /* --map-dump: the orbit map's plane basis per combo slot. Its phase is AFTER the
       state pass -- sc.refresh fills Game::hud.view, so dumping before it silently
       reports a plausible-but-wrong basis. Needs an active ship. */
    if(args.map_dump_ms >= 0) {
        game.addHook(kHookPostRefresh, args.map_dump_ms, nullptr,
                     [](Game &g) { dumpMapBasis(g); });
    }
}

/* --fleet-report: is anything in the fleet actually flyable? One pass over every
   shipped hull def, scored with the same computeStaging the VAB's Staging window
   draws. The verdicts are the BOOK, not the flight (no drag or gravity loss), so a
   hull can read solvent here and still sit on the pad -- that gap is the useful part. */
static int printFleetReport(const Game &game, const GameArgs &args,
                            const TerrainBody *home)
{
    assert(home != nullptr && home->g > 0.0);
    // The atlas's own "surface orbit" line, so the margin below is against the
    // number the player is already shown.
    const double floor = std::sqrt(home->mu / (double)home->radius);

    // res/ships/ is the shipped fleet; VAB scratch (res/ships/dev/) is not fleet.
    std::vector<std::pair<std::string, std::string>> hulls;   // filename, path
    const std::string ships = resdir::path("res/ships");
    for(auto &e: std::filesystem::directory_iterator(ships)) {
        if(e.path().extension() == ".json") {
            hulls.push_back({e.path().filename().string(), e.path().string()});
        }
    }
    std::sort(hulls.begin(), hulls.end(),
              [](auto &a, auto &b) { return a.first < b.first; });

    /* fmt_accel, not "%.2f": --transfer-target can point the report at one of the
       small moons in solar_system_full, where the pad g is under 0.01 and a fixed
       two decimals prints "0.00 m/s2" about a world a lander still answers to. */
    char padg[32];
    printf("=== fleet report: %zu hulls vs %s (pad g %s, surface orbit %.0f m/s",
           hulls.size(), home->name.c_str(), fmt_accel(home->g, padg, sizeof padg),
           floor);
    if(args.exhaust_scale != 1.0) { printf(", exhaust scale %.2f", args.exhaust_scale); }
    printf(") ===\n");
    printf("%-24s %5s %9s %8s %7s  %s\n",
           "hull", "parts", "wet kg", "dv m/s", "liftoff", "verdict");

    int broken = 0, no_engine = 0, grounded = 0, short_hull = 0, solvent = 0, flagged = 0;
    int refused = 0, restaged = 0, moved = 0, planned = 0, faults = 0;
    int linkHulls = 0, fuelDiff = 0, fuelFaults = 0;   // the #1031 switch, measured apart
    for(auto &[name, path]: hulls) {
        ShipDef def;
        try {
            def = load_ship_def(path.c_str(), game.parts);
        } catch(const std::exception &e) {
            printf("%-24s  --  %s\n", name.c_str(), e.what());
            broken++;
            continue;
        }
        const BuildShip build = BuildShip::fromShipDef(def);
        const auto rows = computeStaging(build, home->g, args.exhaust_scale);
        /* The wet figure (tanks full): dry mass plus every resource that weighs
           something, which is exactly what partLoadMass sums (#334 -- the EC skip
           lives in kResources, not in a local mask here). */
        double wet = 0.0, dv = 0.0;
        for(auto &p: build.parts) {
            if(p.def == nullptr) { continue; }
            wet += partLoadMass(*p.def);
        }
        for(auto &r: rows) { dv += r.deltaV; }
        const double liftoff = rows.empty() ? 0.0 : rows.front().minTWR;
        /* Rows come in FLIGHT order, so rows.front() is the pad burn. A sled with
           no rocket engine still gets a row -- with 0 engines in it -- so the
           engine test comes before the thrust test, or a probe reads as fat
           rather than as unpowered. */
        const char *verdict;
        if(rows.empty() || rows.front().engines == 0) {
            verdict = "no rocket engine"; no_engine++;
        } else if(liftoff < 1.0) {
            verdict = "GROUNDED: liftoff TWR < 1"; grounded++;
        } else if(dv < floor) {
            verdict = "lifts, cannot reach orbit"; short_hull++;
        } else { verdict = "solvent on paper"; solvent++; }
        printf("%-24s %5zu %9.1f %8.1f %7.2f  %s\n",
               name.c_str(), build.parts.size(), wet, dv, liftoff, verdict);
        for(auto &r: rows) {
            printf("    stage %2d: %8.1f -> %8.1f kg, dv %7.1f, TWR %.2f-%.2f, "
                   "%d engine%s%s\n",
                   r.stage, r.massStart, r.massEnd, r.deltaV, r.minTWR, r.maxTWR,
                   r.engines, r.engines == 1 ? "" : "s", r.drops ? ", drops" : "");
        }
        /* The ORDER verdict, next to the cost verdict above (#1010): a hull reads
           solvent on paper and can still be authored so half its presses do nothing.
           This is where that shows up without flying 32 of them. */
        std::vector<std::string> warns;
        validateStaging(build, warns);
        if(!warns.empty()) {
            flagged++;
            for(const std::string &w : warns) { printf("    %s\n", w.c_str()); }
        }

        /* And what numbering the STACK implies, next to what the author typed (#1012).
           On a copy: --fleet-report reads res/ships, it never rewrites one. A refusal
           is the report telling us autoStage's rule missed something, not that the
           hull is broken. */
        BuildShip trial = build;
        const StagingPlan plan = autoStage(trial);
        if(!plan.applied) {
            refused++;
            for(const std::string &n : plan.notes) { printf("    %s\n", n.c_str()); }
        } else {
            planned++;
            if(!plan.changes.empty()) { restaged++; moved += (int)plan.changes.size(); }
            for(const std::string &n : plan.notes) { printf("    %s\n", n.c_str()); }
            for(size_t k = 0; k < plan.changes.size(); k++) {
                if(k == 5) {
                    printf("    auto-stage: ... and %zu more part(s)\n", plan.changes.size() - k);
                    break;
                }
                const StagingChange &c = plan.changes[k];
                printf("    auto-stage: '%s' label %d -> %d\n", c.id.c_str(), c.from, c.to);
            }
            /* An applied plan should leave the checker nothing to say. Counted on
               every hull the plan APPLIES to and printed even at zero: "no hull broke
               it" and "it only ran on four hulls" are different claims. */
            std::vector<std::string> after;
            validateStaging(trial, after);
            faults += (int)after.size();
            for(const std::string &w : after) { printf("    auto-stage LEFT A FAULT: %s\n", w.c_str()); }
        }
        /* The same question with the chain ordering the cuts (#1031), asked only of the
           hulls that have links. Compared LABEL FOR LABEL, and reported as a difference:
           on this fleet the switch should be quiet, so a non-zero count is the finding. */
        if(!build.fuelLinks.empty()) {
            linkHulls++;
            BuildShip fuel = build;
            const StagingPlan fp = autoStage(fuel, true);
            bool same = fp.applied == plan.applied;
            if(same) {
                for(size_t k = 0; k < fuel.parts.size(); k++) {
                    if(fuel.parts[k].stage != trial.parts[k].stage) { same = false; break; }
                }
            }
            if(!same) {
                fuelDiff++;
                printf("    fuel link staging would number this hull differently: %d change(s) "
                       "against %d\n", (int)fp.changes.size(), (int)plan.changes.size());
            }
            std::vector<std::string> fwarn;
            validateStaging(fuel, fwarn);
            fuelFaults += (int)fwarn.size();
            for(const std::string &w : fwarn) { printf("    fuel plan LEFT A FAULT: %s\n", w.c_str()); }
            for(const std::string &n : fp.notes) { printf("    fuel plan: %s\n", n.c_str()); }
        }
    }
    printf("%d no engine, %d grounded (TWR < 1 at the pad), %d lift off but book "
           "less than the %.0f m/s floor, %d solvent on paper. dv is VACUUM and the "
           "floor ignores drag and gravity loss, so solvent here is necessary, not "
           "enough.\n",
           no_engine, grounded, short_hull, floor, solvent);
    /* Counted apart because it is a different question: the lines above ask whether a
       hull CAN fly, this asks whether the author numbered it the way they meant to
       (#1010). A hull can be solvent and still be mis-staged. Printed even at zero: a
       report that only speaks when it is unhappy cannot tell "clean" from "not checked". */
    printf("%d of %d hull(s) carry a staging-order warning above.\n", flagged, (int)hulls.size());
    /* The other question about the numbering, asked here because the fleet is the only
       big sample there is (#1012): would auto-staging change this hull, and if it
       refused, why. Printed even at zero, for the reason on the line above. */
    printf("%d of %d hull(s) would change under auto-staging (%d label(s) move), %d number as "
           "authored, %d refuse; %d hull(s) applied, %d fault(s) left behind.\n",
           restaged, (int)hulls.size(), moved, planned - restaged, refused, planned, faults);
    /* Printed even when nothing differs: a reader cannot tell a quiet #1031 switch
       from an unmeasured one without the reach count. The fault count rides along
       because "numbered the same" only reassures if it also left them legal. */
    printf("%d hull(s) carry fuel links; Fuel link staging would number %d of them "
           "differently and leave %d fault(s) (#1031).\n", linkHulls, fuelDiff, fuelFaults);
    if(broken > 0) { printf("%d def(s) failed to load.\n", broken); }
    return 0;
}

static void feedFrameClock(Game &g) {   // the frame clock's owed time, off tick (#1685 S4.7)
    /* --sim-steps (#472): a fixed accumulator per frame, not whatever the wall clock
       gives, so two runs of one case step identically. Off rails a frame owes
       --time-accel ticks, so the unit the scripted budget counts is the FRAME;
       wall-clock stepping is what makes a long flight irreproducible. */
    const bool scripted = g.clock.scripted;
    assert(scripted == (g.sim_steps_left >= 0));   // the loop-top fill mirrors the budget
    /* Warp buys TICKS, not coarser ones. Off rails one logic tick is one dt of sim at
       every rung, so a warp-10 frame runs 10 ticks and every once-per-tick pass --
       actuator solve, SAS, staging, proximity, ground contact -- keeps the
       --physics-hz rate it is tuned against (#1269). Rails warp keeps the old shape
       on purpose: one conic eval is cheap, and dt*time_accel at 10^7 is what makes
       the rails ladder reach the outer system. */
    const double feed = (simWorld().time_accel > 0 && simWorld().time_accel < kRailsWarp)
                          ? (double)simWorld().time_accel : 1.0;
    /* The dt product (#1685 P1 M2): this frame's owed sim time, in tick units --
       a fixed tick's worth under --sim-steps, the elapsed wall time otherwise. The
       substep loop in tick is the same for both; only what feeds it differs. */
    double frameOwe;
    if(scripted) {
        g.clock.frames_run++;   // the press/log clock's base: one per frame
        frameOwe = simWorld().dt * feed;
        simWorld().accumulator = frameOwe;   // a scripted frame is self-contained (#472)
    } else {
        const double newTime = (double)g.clock.frame_now_ms * 0.001;
        frameOwe = (newTime - g.clock.currentTime) * feed;
        g.clock.currentTime = newTime;
        simWorld().accumulator += frameOwe;

        /* Spiral-of-death clamp: at most 10 FRAMES of catch-up (10/physics_hz of
           wall-clock hitch tolerance, however many ticks those frames owe). A slower
           frame silently drops sim time, so price what it drops (#402). Off rails the
           accumulator is fed in SIM seconds, so a dropped slot is worth its face value;
           on rails feed is 1 and a slot is dt of WALL buying dt*time_accel of sim, so
           the leftover must be converted or the accounting under-reports by the warp
           factor (10^7 at max). main.cpp reports the total when --timeout drove the run. */
        const double cap = kMaxCatchUpFrames * simWorld().dt * feed;
        if(simWorld().accumulator > cap) {
            simWorld().sim_seconds_dropped += (simWorld().accumulator - cap) / simWorld().dt * simWorld().tickSim();
            simWorld().accumulator = cap;
        }
    }
    /* The head mutated frames_run + currentTime after fillInputs snapshotted the
       clock; re-copy wholesale so the tick's in.clock matches (covers the old sync). */
    g.inputs.clock = g.clock;
}

static void spendSimBudget(Game &g) {   // the --sim-steps budget spend, off tick (#1685 S4.7)
    /* --sim-steps (#472): spend the budget on FRAMES, then stop the main loop. A frame is
       one tick at warp 1 (--time-accel ticks per frame off rails above it), and a frame is
       the unit whose RUN length --sim-press and --orbit-interval are counted in. Counting
       ticks instead would silently shorten every warped case by its warp factor the moment
       warp started buying ticks rather than a coarser tick (#1269). */
    if(g.sim_steps_left >= 0) {
        g.sim_steps_left -= 1;
        /* The run's own screenshot is still encoding: re-arm the spent budget and
           wait one more frame, bounded so a wedged worker cannot hang the run.
           Without the re-arm the guard below stops being reached at all. #1541. */
        const bool hold = g.sim_steps_left <= 0 && g.shot_inflight &&
                          g.shot_exit_grace-- > 0;
        if(hold) { g.sim_steps_left = 0; }
        /* Post-tick readers (the schedClockMs hold-jobs check, render's log gates)
           see the spent budget: re-stamp scripted here, or the frozen loop-top
           value is one decrement stale on the exit frame. */
        g.clock.scripted = (g.sim_steps_left >= 0);
        if(g.sim_steps_left <= 0 && !hold) {
            /* sim_seconds_ran is what this run simulated, summed tick by tick: neither a
               load rewinding simWorld().time (which brings its own t0) nor warp at 1e5 can mislead
               it. Print both clocks: the sim clock alone says nothing to a run that
               reloaded. */
            g.sink.printf("Sim steps reached (%lld frames); the sim advanced %.2f s "
                   "(clock t = %.2f s); exiting main loop.\n",
                   g.args.sim_steps, simWorld().sim_seconds_ran, simWorld().time);
            /* A paused sim still spends frames and scripted presses, so every log row
               samples the same state. Warn over the WHOLE run -- a per-frame check would
               cry wolf for a run that paused on its last tick and miss one frozen for all
               of it. A case that means a paused sim (--time-accel 0 with logs to read)
               still sees this, so the message says which of the two it is. */
            if(!(simWorld().sim_seconds_ran > 0.0)) {
                g.sink.printf("WARNING: --sim-steps ran %lld frames and the sim never advanced "
                       "once (--time-accel 0? paused?) -- scripted input fired into a "
                       "frozen world and every log row sampled the same state. Unless "
                       "this case means a paused sim, it measured nothing.\n",
                       g.args.sim_steps);
            }
            fflush(stdout);
            g.running = false;
        }
    }
}

int main(int argc, char **argv)
{
    /* First, so --help/--version and the startup errors reach a shell on
       windows (console.h). */
    reattach_console();

    const auto prog_start = std::chrono::steady_clock::now();

    GameArgs args;
    int exit_code = 1;
    if(!parse_cli(argc, argv, args, &exit_code)) { return exit_code; }
    // Before any body builds: the leaf depth is read at AttachRoot, and the audit
    // probes read it too, so the override has to be set first.
    terrain_depth_override = args.terrain_depth;
    terrain_collider_depth = args.terrain_collider_depth;
    terrain_detail_mix = args.terrain_texture;
    terrain_skylight_gain = args.terrain_skylight;
    terrain_dusk_gain = args.terrain_dusk;
    sea_land_veto = !args.no_sea_veto;
    if(!args.terrain_micro.empty()) {
        // Read by the surface loader, which prints the policy it ended up with.
        terrain_micro_amplitude = (float)args.terrain_micro[0];
        if(args.terrain_micro.size() > 1) {
            terrain_micro_octaves = (int)args.terrain_micro[1];
        }
        if(args.terrain_micro.size() > 2) {
            terrain_micro_persistence = (float)args.terrain_micro[2];
        }
    }
    if(args.terrain_residual >= 0.0f) {
        terrain_residual_amplitude = args.terrain_residual;
    }
    if(args.terrain_relief_site >= 0.0f) {
        terrain_relief_site_margin = args.terrain_relief_site;
    }
    if(args.terrain_site_floor >= 0.0f) {
        terrain_site_floor = args.terrain_site_floor;
    }
    if(args.terrain_sea_shelf >= 0.0f) {
        terrain_sea_shelf_depth = args.terrain_sea_shelf;
    }
    if(args.terrain_colour_wash >= 0.0f) {
        terrain_colour_wash = args.terrain_colour_wash;
    }
    if(!args.terrain_pal_lat.empty()) {
        for(const double v : args.terrain_pal_lat) {
            if(!std::isfinite(v) || v < 0.0) {
                printf("error: --terrain-pal-lat wants a finite WEIGHT [0..1]"
                       " and a finite non-negative ALT [m ASL]\n");
                return 1;
            }
        }
        if(args.terrain_pal_lat[0] > 1.0) {
            printf("error: --terrain-pal-lat WEIGHT is a [0..1] share, got %g\n",
                   args.terrain_pal_lat[0]);
            return 1;
        }
        terrain_palette_lat_w = (float)args.terrain_pal_lat[0];
        if(args.terrain_pal_lat.size() > 1) {
            terrain_palette_lat_alt = (float)args.terrain_pal_lat[1];
        }
        if(args.terrain_pal_lat.size() > 2) {
            terrain_palette_lat_alt_polar = (float)args.terrain_pal_lat[2];
        }
    }
    // -1 is the only negative the dial means: 0 = no floor, >0 = that cut. A value in
    // between used to read as "not given", which is how a typo hides (#1634).
    if(!std::isfinite(args.terrain_pal_floor)
       || (args.terrain_pal_floor < 0.0f && args.terrain_pal_floor != -1.0f)) {
        printf("error: --terrain-pal-floor wants METRES: 0 = no floor, -1 = the law's own"
               " (the measured cut), or a positive height. Got %g\n",
               args.terrain_pal_floor);
        return 1;
    }
    if(args.terrain_pal_floor >= 0.0f) {
        terrain_palette_lat_floor = args.terrain_pal_floor;
    }
    /* A NaN GLINT reaches the shader as a NaN multiplier, and every water pixel
       reads NaN: the same trap --terrain-rough had, and the same finite gate. */
    if(!args.terrain_water.empty()) {
        for(const double v : args.terrain_water) {
            if(!std::isfinite(v) || v < 0.0) {
                printf("error: --terrain-water wants finite, non-negative GLINT"
                       " [WAVE] numbers\n");
                return 1;
            }
        }
        terrain_water_glint = (float)args.terrain_water[0];
        if(args.terrain_water.size() > 1) {
            terrain_water_wave = (float)args.terrain_water[1];
        }
    }
    /* CLI11's Range passes NaN, and every `>= 0` test above reads NaN as "unset",
       so a NaN dial would vanish rather than poison the height -- but the operator
       would never learn their number was dropped (#1579). */
    /* --terrain-rough is a VECTOR option, so it reaches here without CLI11's Range
       and without any finite check. A NaN REF becomes NaN metres of roughness in
       the sampler, and every height behind it reads NaN. */
    if(!args.terrain_rough.empty()) {
        for(const double v : args.terrain_rough) {
            if(!std::isfinite(v) || v < 0.0) {
                printf("error: --terrain-rough wants finite, non-negative REF"
                       " [FLOOR] [CAP] numbers\n");
                return 1;
            }
        }
        terrain_rough_ref = (float)args.terrain_rough[0];
        if(args.terrain_rough.size() > 1) {
            terrain_rough_floor = (float)args.terrain_rough[1];
        }
        if(args.terrain_rough.size() > 2) {
            terrain_rough_cap = (float)args.terrain_rough[2];
        }
    }
    if(std::isnan(args.terrain_relief_site) || std::isnan(args.terrain_site_floor)
       || std::isnan(args.terrain_sea_shelf) || std::isnan(args.terrain_colour_wash)) {
        printf("error: --terrain-relief-site, --terrain-site-floor,"
               " --terrain-sea-shelf and --terrain-colour-wash want a real number,"
               " not NaN\n");
        return 1;
    }
    /* The two dials are validated with the SAVE side's verdict rather than a second
       opinion: CLI11's Range lets NaN through, and a NaN dial is not cosmetic --
       rcsPlan's gate cannot see it, and one save round trip quietly restores FULL
       authority. The loader already refuses this value; refuse it at the door too. */
    if(std::string why = refuseSavedRcsFrac(args.rcs_frac); !why.empty()) {
        printf("error: %s\n", why.c_str());
        return 1;
    }
    /* #1124's dial through the same door: NaN arrives regardless, and the attitude
       rows would read it as zero authority while every readout prints NaN. The
       sentence names POINTING, not thrust. */
    if(std::string why = refuseSavedRcsAttFrac(args.rcs_att_frac); !why.empty()) {
        printf("error: %s\n", why.c_str());
        return 1;
    }
    if(std::string why = refuseSavedSasRate(args.sas_rate); !why.empty()) {
        printf("error: %s\n", why.c_str());
        return 1;
    }

    // saves/ + settings.json live in the per-OS data dir (datadir.h,
    // --data-dir overrides). Must run before the settings load.
    datadir::init(args.data_dir);

    // settings.json phase 1: these fields must reach window creation -- the
    // mode and size are fixed at creation. (MSAA is not: it is a property of
    // the scene target now, settable live.) CLI flags win field by field.
    load_settings_args(args);

    /* The glGetError drains (gldebug.h) are opt-in: --gl-debug turns them on with
       the debug callback, --gl-error-checks turns on ONLY the drains -- the only
       producer of the "GL_<ENUM> - file:line" lines the e2e GL_-forbidding cases
       assert on. Set before the Renderer so its own sites are covered. */
    set_gl_error_checks(args.gl_debug || args.gl_error_checks);

    Renderer display(args.screen_width, args.screen_height, args.window_mode,
                     args.msaa_samples, args.gl_debug, args.vsync);
    check_gl_error();
    /* resdir resolves res/ from the executable's directory (resdir.h). SDL owns the
       pointer; the first path() call freezes the root, so this sits ahead of every
       asset load below -- including the part catalog's geometry fingerprints
       (shipdef.cpp, #456; #1182 hashes corners but still opens the FILES). */
    resdir::setHint(SDL_GetBasePath());
    // The e2e world sits ahead of the hint: set both before the first path().
    if(!args.res_overlay.empty()) { resdir::setOverlay(args.res_overlay); }
    const Uint32 sim_win_id = SDL_GetWindowID(display.get_display());
    /* --sim-press: keycodes -> scancodes now SDL is up (the CLI parse ran before
       the video subsystem existed). */
    for(auto &p : args.sim_presses) {
        p.sc = SDL_GetScancodeFromKey(p.key, nullptr);
        if(p.sc == SDL_SCANCODE_UNKNOWN) {
            printf("warning: --sim-press key %d has no scancode in the "
                   "current keyboard layout: one-shot actions fire, held "
                   "commands for it do not\n", (int)p.key);
        }
    }
    ImGuiContext* ctx1 = ImGui::CreateContext();
    ImGui::SetCurrentContext(ctx1);
    // ImPlot keeps its own state per imgui context.
    ImPlot::CreateContext();
    ImGui_ImplSDL3_InitForOpenGL(display.get_display(), SDL_GL_GetCurrentContext());
    ImGui_ImplOpenGL3_Init("#version 430");
    check_gl_error();

    ImGuiIO& io = ImGui::GetIO();
    // No imgui.ini: a saved layout would clobber the per-frame layout.
    io.IniFilename = nullptr;
    // Normal and big faces are the same font, the big one at 2x.
    // GlyphExtraAdvanceX is letter tracking (map-label clearance is a
    // separate knob in gameui_map.cpp).
    const float glyph_extra_advance_x = 0.0f;
    ImFontConfig font_cfg;
    font_cfg.GlyphExtraAdvanceX = glyph_extra_advance_x;
    /* Check --font here: imgui answers a missing TTF with an assert + SIGABRT
       (#16). */
    {
        const std::string fontfile = resdir::path(args.font_path);
        if(!std::filesystem::exists(fontfile)) {
            printf("error: --font '%s' not found (looked for %s)\n",
                   args.font_path.c_str(), fontfile.c_str());
            return 1;
        }
    }
    io.Fonts->AddFontFromFileTTF(resdir::path(args.font_path).c_str(),
                                 args.font_size, &font_cfg);
    // Big face (2x) for the HUD + main menu.
    ImFont *bigger = io.Fonts->AddFontFromFileTTF(
        resdir::path(args.font_path).c_str(), 2.0f * args.font_size,
        &font_cfg);
    check_gl_error();

    // The presented frame persists through the init steps that don't present.
    if(pumpLoadingQuit()) { return 1; }
    drawLoadingFrame(display, bigger, "loading...");

    // start bullet; see physics.cpp
    create_physics();
    check_gl_error();
    /* Boot-assign the World's args-derived scalars (S4.5a/b: moved off Game).
       Defaults are the CLI defaults; set once from args, not UI-writable. */
    simWorld().dt = 1.0 / args.physics_hz;
    simWorld().orbit_log_interval_ms = gateIntervalMs(args.orbit_interval);
    simWorld().record_interval_ms = gateIntervalMs(args.record_interval);

    /* get_shader registry owns these: compiled once, shared, never deleted */
    Shader *partsshader = get_shader("res/shaders/partsShader",
                                     { "position", "uv", "normal" },
                                     uniformsOf(PartsU::NAMES));

    // Specified once in shader.cpp: switchSystem needs the same programs, and
    // get_shader's FIRST registration wins -- a second copy could silently
    // disagree about uniform indices.
    const WorldShaders world = get_world_shaders();

    Shader *skyboxshader = get_shader("res/shaders/skyboxShader",
                                      { "position" },
                                      uniformsOf(SkyboxU::NAMES));
    /* The cubemap sampler unit is program state, so pin it once here instead of
       resolving the location every frame. glUniform needs the program CURRENT: bind
       for the write and restore, or Mesa answers GL_INVALID_OPERATION (e2e
       14-postfx catches it). */
    {
        GLint prev_program = 0;
        glGetIntegerv(GL_CURRENT_PROGRAM, &prev_program);
        skyboxshader->Bind();
        skyboxshader->setUniform_i("skybox", 0);
        glUseProgram(prev_program);
    }
    // Skybox::Draw binds the texture to unit 0.

    Shader *lineshader = get_shader("res/shaders/lineShader2",
                                    { "position" },
                                    uniformsOf(Line2U::NAMES));

    PostFX *postfx = new PostFX;
    // Create every effect up front: no mid-frame shader compilation when
    // Settings toggles one.
    for(const std::string &name : PostFX::Available()) {
        postfx->AddEffect(name);
    }
    // Each --postfx value may itself be comma-separated.
    std::vector<std::string> fx_names;
    for(const std::string &spec : args.postfx_spec) {
        size_t start = 0;
        while(start <= spec.size()) {
            size_t comma = spec.find(',', start);
            std::string name = spec.substr(start, comma == std::string::npos
                                           ? std::string::npos
                                           : comma - start);
            size_t b = name.find_first_not_of(" \t");
            size_t e = name.find_last_not_of(" \t");
            name = (b == std::string::npos) ? "" : name.substr(b, e - b + 1);
            if(!name.empty()) {
                if(!postfx->SetEnabled(name, true)) {
                    printf("error: unknown --postfx effect '%s' (available: ",
                           name.c_str());
                    const std::vector<std::string> &avail = PostFX::Available();
                    for(size_t i = 0; i < avail.size(); i++) {
                        printf("%s%s", i ? ", " : "", avail[i].c_str());
                    }
                    printf(")\n");
                    return 1;
                }
                fx_names.push_back(name);
            }
            if(comma == std::string::npos) break;
            start = comma + 1;
        }
    }
    if(!fx_names.empty()) {
        printf("postfx: %s", fx_names[0].c_str());
        for(size_t i = 1; i < fx_names.size(); i++) {
            printf(" -> %s", fx_names[i].c_str());
        }
        printf("\n");
    }
    postfx->Resize(display.get_width(), display.get_height());

    // Redraws the "loading..." label after each body's LIGHT phase, throttled:
    // each draw ends in a SwapBuffers that blocks on vsync.
    auto last_loading_draw = std::chrono::steady_clock::time_point{};
    /* The progress callback has no cancel channel, so a quit request unwinds
       through the loader as its own type: distinct from a data error, but safe
       to throw (the loader already unwinds on bad data). */
    struct LoadingQuit {};
    System sys;
    try {
        sys = load_system(args.system_file.c_str(), world.terrain, world.sun,
            [&](size_t i, size_t total, const std::string &name) {
                if(pumpLoadingQuit()) { throw LoadingQuit{}; }
                auto now = std::chrono::steady_clock::now();
                if(now - last_loading_draw < std::chrono::milliseconds(100)
                   && i + 1 < total) {
                    return;   // not time for another frame yet
                }
                last_loading_draw = now;
                char buf[160];
                snprintf(buf, sizeof(buf), "loading %s  %zu / %zu",
                         name.c_str(), i + 1, total);
                drawLoadingFrame(display, bigger, buf);
            });
    } catch(const LoadingQuit &) {
        return 1;   // window closed mid-load, not an error
    } catch(const std::exception &e) {
        // The loader throws on data bugs: report and leave rather than let the
        // throw reach std::terminate.
        printf("error: %s\n", e.what());
        fflush(stdout);
        return 1;
    }
    TerrainBody *sun = sys.root;
    TerrainBody *home = sys.home;   // VAB launch body + title backdrop

    // The star field comes from the system JSON, so this precedes the boot
    // --load path, whose ensureSystemForSave may switch systems.
    Skybox skybox;
    skybox.init();
    skybox.load(sys.skybox_faces);

    /* Experiment family table (res/data/experiments.json). Loaded before the
       ships so the cross-check below has it. Reported like the roster's and the
       parts catalogue's: a data bug is a message, not std::terminate. */
    try {
        loadExperimentDefs(resdir::path(args.experiments_file).c_str());
    } catch(const std::exception &e) {
        printf("error: %s\n", e.what());
        fflush(stdout);
        return 1;
    }

    /* The kerbal roster (res/data/kerbals.json): the named people a capsule
       seat draws from. A data bug is reported like the system loader's rather
       than allowed to reach std::terminate. */
    CrewRoster roster;
    try {
        roster = load_crew_roster(resdir::path(args.kerbals_file).c_str());
    } catch(const std::exception &e) {
        printf("error: %s\n", e.what());
        fflush(stdout);
        return 1;
    }
    printf("Roster: %zu kerbal(s) from %s\n", roster.profiles.size(),
           args.kerbals_file.c_str());

    /* parts.json gives mass + behavior, the defs give stack order + offsets. Ships
       sharing a (body, scenario) get spaced apart. The catalog moves into the Game
       below. A data bug is reported like the roster's, not std::terminate (#1120 gave
       this loader new refusals). */
    PartsCatalog parts;
    try {
        parts = load_parts_catalog(resdir::path(args.parts_file).c_str());
    } catch(const std::exception &e) {
        printf("error: %s\n", e.what());
        fflush(stdout);
        return 1;
    }

    /* World buildings: placed once physics + the part shader are live, before
       any ship stands on a pad. Same rule as the other data files: a bad table
       is a reported error, not std::terminate. */
    BuildingsCatalog buildings;
    try {
        buildings = load_buildings_catalog(resdir::path("res/data/buildings.json").c_str());
    } catch(const std::exception &e) {
        printf("error: %s\n", e.what());
        fflush(stdout);
        return 1;
    }
    place_world_buildings(sys, buildings, partsshader, sun);

    /* A family with no def silently falls back to generic behavior -- a
       parts.json typo should not hide. The suit's family is hard-coded in
       game.cpp, so check it too. */
    for(const PartDef &p : parts.parts) {
        if(!p.experiment_family.empty() && defFor(p.experiment_family) == nullptr) {
            printf("warning: part '%s' has experiment_family '%s' with no def in %s\n",
                   p.name.c_str(), p.experiment_family.c_str(),
                   args.experiments_file.c_str());
        }
    }
    if(defFor("observation") == nullptr) {
        printf("warning: the kerbal suit's hard-coded family 'observation' has no def in %s\n",
               args.experiments_file.c_str());
    }

    // The running game: borrows the subsystems above, owns the runtime state.
    StdoutSink sink;   // the one log outlet (#1685 P1): rows go to stdout
    Game game(sink, display, postfx, roster, sys, sun, home, args, sim_win_id);
    /* Set before the first system install posts anything: --jobs-sync runs every job
       body on this thread, so a pinned run's bakes land on frames it counts (#1483). */
    if(args.jobs_sync) { game.jobs.setSync(true); }
    game.bigger = bigger;   // the UI pass draws with it
    game.skybox = &skybox;  // set before any boot --load can switch systems
    /* Set before anything mints a Part: mintCrewPool and the start ships build
       their render assets with it, and a null here gives a hull that renders as
       a crash rather than a missing shader. */
    game.partsshader = partsshader;
    game.parts = std::move(parts);   // mintCrewPool + the loaders build with it
    game.buildings = std::move(buildings);   // switchSystem re-places pads
    /* Unassigned kerbals stand on the home pad (the building pool). A --load
       replaces this with the save's crew_pool. */
    if(args.load_name.empty()) {
        game.mintCrewPool();
    }
    // Set before the boot --load so ensureSystemForSave sees it.
    game.systemPath = args.system_file;

    /* --aero-sweep measures the hull the world build poses. Under --load that build
       is skipped, so "--load X --aero-sweep" ran a normal game instead: no [asweep]
       line, exit 0, which reads like a polar that failed to print. Here the sweep IS
       the whole run, so refuse it by name. */
    if(args.aero_sweep && !args.load_name.empty()) {
        printf("error: --aero-sweep needs --startship: --load owns the ships, and the "
               "wind tunnel has nothing to measure out of a save\n");
        return 1;
    }
    /* --fleet-report: is the shipped fleet actually flyable? Print the table and
       leave -- it asks about the DEF files, not about a running game, so it runs
       before any load, terrain pregen or start ship exists. */
    if(args.fleet_report) {
        return printFleetReport(game, args, home);
    }

    /* A body pin that does not resolve is a typo, not a game state, so it is a hard
       error like --surfmap-body already is (#72). Called where each branch's system
       is final, so it never prints after the random-pick fallback it exists to
       prevent; pickTitleBody keeps that fallback for post-switch pins. */
    auto checkTitlePin = [&]() {
        if(args.title_body.empty() || sys.find(args.title_body) != nullptr) {
            return true;
        }
        printf("error: --title-body '%s' is not a body in %s\n",
               args.title_body.c_str(), game.systemPath.c_str());
        return false;
    };

    // Silent no-op with no device/assets. --audio-log must be set before
    // init(), where the trace prints.
    game.audio.setDebug(args.audio_log);
    if(game.audio.init()) {
        game.audio.setMusic("res/audio/ville_seppanen-1_g.ogg");
    }

    // settings.json phase 2: the Game + PostFX state, before apply_ui_style.
    game.load_settings();
    game.apply_ui_style();

    // --start-time: must happen before the ships spawn -- the orbit scenarios
    // read the home body's frame state. (--load overwrites it.)
    game.setTime(args.start_time);
    if(args.start_time > 0.0) {
        printf("Starting at sim time t = %.0f s\n", args.start_time);
    }

    // Aliases into game's members for the loop body below.
    Vehicle *&ship = simWorld().ship;
    int &time_accel = simWorld().time_accel;
    int &cam_speed = game.cam_speed;
    bool &poly_mode = game.poly_mode;
    bool &screenshot_requested = game.screenshot_requested;
    bool &running = game.running;

    std::vector<DebugStartShip> start_ships;
    if(!args.startships_file.empty()) {
        // file form: a JSON list (loadDebugStartShips validates the fields)
        try {
            start_ships =
                loadDebugStartShips(resdir::path(args.startships_file).c_str())
                    .ships;
        } catch(const std::exception &e) {
            printf("error: %s\n", e.what());
            return 1;
        }
    } else if(!args.startship.empty()) {
        // inline form: each --startship is "name,def,body,scenario[,site][,k=v]"
        for(size_t i = 0; i < args.startship.size(); i++) {
            DebugStartShip e;
            std::string err;
            if(!splitStartship(args.startship[i], e, err)) {
                printf("error: --startship #%zu '%s': %s\n",
                       i + 1, args.startship[i].c_str(), err.c_str());
                return 1;
            }
            start_ships.push_back(e);
        }
    }
    // Neither -> no start ships: boots to the title screen.

    /* Split the heavy phase: build the bodies the player is ON synchronously so
       the first frame is solid, defer the rest to the worker. The sync set is
       the player's bodies, NOT the system home -- see the branches below. */
    Vehicle *first = nullptr;
    /* #1642: parked root builds, pumped on the sim clock. These outlive the load, so each
       names the system generation it was resolved against. */
    std::vector<HeldHeavy> pending;
    if(!args.load_name.empty()) {
        // --load: the saved ships replace the built ones, each in the world state
        // it was saved in (live or railed). A bare slot name resolves under the
        // data dir's saves/ when the given path has no save.json.
        std::string load_dir = args.load_name;
        if(!std::filesystem::exists(load_dir + "/save.json")) {
            /* A name that could not be a slot is said so rather than answered with
               "no save named '../../x' under saves/" (#269). A path that EXISTS is
               still used verbatim -- what --load has always promised, and where the
               e2e fixtures live. */
            if(!slugUsable(args.load_name)) {
                printf("Load: '%s' is neither an existing save directory nor a "
                       "slot name (a slot holds no path separator and no "
                       "control characters)\n", args.load_name.c_str());
                return 1;
            }
            load_dir = find_slot(datadir::saves(), load_dir);
            if(load_dir.empty()) {
                printf("Load: no save named '%s' under %s (or ambiguous "
                       "across games)\n",
                       args.load_name.c_str(), datadir::saves().c_str());
                return 1;
            }
            printf("Load: using saves slot '%s'\n", load_dir.c_str());
        }
        // Honor the save's system: a solar save loaded into KSP must land on
        // Earth, not Kerbin. A switch runs its own heavy phase.
        bool switched = false;
        if(!game.ensureSystemForSave(load_dir, &switched)) {
            return 1;   // reason already printed + toasted by ensureSystemForSave
        }
        if(!checkTitlePin()) { return 1; }   // the system is final now
        if(!switched) {
            // Boot, not a runtime reload: sync the save's ship bodies present
            // in THIS system, plus home.
            std::vector<TerrainBody *> sync;
            for(const std::string &n : saveShipBodies(load_dir)) {
                if(TerrainBody *b = sys.find(n)) { sync.push_back(b); }
            }
            sync.push_back(home);
            if(!resolveHeldBodies(sys, sync, args.terrain_hold_body, game.body_generation,
                                  pending)) { return 1; }
            postHeavyPhase(sys, sync, game.jobs, world, args.cloud_mesh, pending);
        } else if(!args.terrain_hold_body.empty()) {
            // The switch runs its own heavy phase inside installSystem, which cannot see
            // this dial, so nothing is held (#1642). Said rather than left silent.
            printf("note: --terrain-hold-body ignored -- the loaded save switched the"
                   " system\n");
        }
        try {
            load_game(game, load_dir);
        } catch(const std::exception &e) {
            printf("Load failed: %s\n", e.what());
            return 1;
        }
        first = simWorld().ship;
        check_gl_error();
        ship = first;
        // switchSystem DELETED the old bodies, so the boot-time `sun`/`home`
        // locals dangle -- re-point at the live system.
        sun = game.sun;
        home = game.home;
        // switchSystem landed on the Title: a loaded save resumes in flight,
        // a shipless save at the hub.
        enterGameFloor(game);
    } else {
        if(!checkTitlePin()) { return 1; }   // before pickTitleBody's fallback
        std::vector<TerrainBody *> sync;
        if(!args.radial_test.empty() || !args.dock_test.empty()) {
            sync.push_back(home);   // the test ships sit here
        } else if(!start_ships.empty()) {
            for(const DebugStartShip &fe : start_ships) {
                sync.push_back(sys.find(fe.body));   // required, non-empty
            }   // postHeavyPhase dedupes the sync set and caps it at two
        } else {
            sync.push_back(game.pickTitleBody());   // the backdrop, below
            sync.push_back(home);   // the hub: the first launch leaves from it
        }
        if(!resolveHeldBodies(sys, sync, args.terrain_hold_body, game.body_generation,
                              pending)) { return 1; }
        postHeavyPhase(sys, sync, game.jobs, world, args.cloud_mesh, pending);

        if(!args.radial_test.empty()) {
            RadialTestShip rts = build_radial_test_ship(
                args.radial_test, game.parts, home, sun, partsshader);
            add_vehicle(game, rts.v, home, rts.sc);
            first = rts.v;
        } else if(!args.dock_test.empty()) {
            DockTestShips dts = build_dock_test_ships(
                args.dock_test, game.parts, home, sun, partsshader, sys);
            /* Both are already placed (the builder ran spawn_vehicle), so the null
               scenario means apply_scenarios skips them. The probe is active; the
               station rides on rails. */
            add_vehicle(game, dts.probe, home, nullptr);
            add_vehicle(game, dts.station, home, nullptr);
            first = dts.probe;
        } else {
            // A typo in any field throws deep in here: report it, don't core
            // dump.
            try {
                first = build_start_vehicles(game, start_ships);
            } catch(const std::exception &e) {
                printf("error: %s\n", e.what());
                return 1;
            }
        }
    }

    if(args.load_name.empty()) {
        check_gl_error();
        // Scenarios first (they position the ships), then park the idle ones --
        // both before the camera exists, so it focuses on the spawn.
        game.settleVehicles(first);
        /* The active ship: the first built. Assigned directly, not via
           select_vehicle: the camera does not exist yet. */
        ship = first;
        if(first != nullptr) {
            printf("[dbg-dv] getMass=%.2f kg  getDeltaV=%.1f m/s\n",
                   first->getMass(), first->getDeltaV());
        }
        /* --aero-sweep takes the hull here rather than at the other one-shot exits
           because it measures the ship the scenario built -- spawn, body and
           scenario altitude all included -- and needs nothing the sim adds later. */
        if(args.aero_sweep) {
            return runAeroSweep(game, args);
        }
        /* --ground-line walks a site's two ground answers and leaves. It runs HERE, not
           with the other one-shot exits, because it reads the collision world as a
           wheel's ray finds it: placed buildings, settled ships, loaded terrain. */
        if(!args.ground_line.empty()) {
            int rc = 0;
            for(const std::string &spec : args.ground_line) {
                rc |= groundLineProbe(sys, spec);
            }
            return rc;
        }
        /* --terrain-audit bills the whole corpus rather than one hull's ground, so it
           wants the same prerequisites: systems loaded, roots attached, ships settled. */
        if(args.terrain_audit) {
            return runTerrainAudit(sys);
        }
        if(!args.terrain_transect.empty()) {
            return runTerrainTransect(sys, args.terrain_transect);
        }
        if(!args.terrain_stats.empty()) {
            return runTerrainStats(sys, args.terrain_stats, args.surfmap_n);
        }
        if(!args.ground_colour.empty()) {
            return runGroundColour(sys, args.ground_colour);
        }
        if(!args.ground_mesh.empty()) {
            return runGroundMesh(sys, args.ground_mesh);
        }
        /* --autopilot: engage a slew mode (test hook for the Autopilot toggles).
           Engages through Command, the same door a click or Z/B uses, so it gets
           the same latch semantics (#424). The ship is fresh, so a toggle engages. */
        if(!args.autopilot.empty() && first != nullptr) {
            const SlewMode m = slewModeFromWord(args.autopilot.c_str());
            assert(m != SlewNone);   // CLI::IsMember accepts exactly slewModeWords()
            first->Command(ShipCmd(Sas, m), true);
            printf("Autopilot: %s engaged at startup\n", args.autopilot.c_str());
        }
        /* --sas-rate: #678's dial, set on the hull the same way the Systems window
           slider sets it, so a scripted run and a click cannot become two different
           controls. Stored in rad/s, with 0 = unlimited; deg/s is the human unit here,
           and the printf is what lets an e2e case pin the unit it was given. */
        if(args.sas_rate > 0.0 && first != nullptr) {
            first->sas_turn_rate = glm::radians(args.sas_rate);
            printf("SAS: turn rate capped at %.2f deg/s\n", args.sas_rate);
        }
        /* --rcs-frac: #1067's dial, on the hull the same way the Systems window's
           RCS translation limit sets it. A fraction of what this ring can contribute
           ALONG the asked direction (#1119); the printf spells the unit for e2e. */
        if(args.rcs_frac != 1.0 && first != nullptr) {
            first->rcs_thrust_frac = args.rcs_frac;
            printf("RCS: translation limited to %.0f%% of what the ring can do that way\n",
                   args.rcs_frac * 100.0);
        }
        /* --rcs-att-frac: #1124's second dial. The referent is the LEFTOVER, not the
           ring -- the keys spend first (#595's priority). Per-axis torque rather than
           one hull-wide figure, so the printf says which door it closed. */
        if(args.rcs_att_frac != 1.0 && first != nullptr) {
            first->rcs_attitude_frac = args.rcs_att_frac;
            printf("RCS: attitude limited to %.0f%% of what the ring leaves after the keys\n",
                   args.rcs_att_frac * 100.0);
        }

        /* --ascent: arm the ascent autopilot on the active ship. Parsed by hand
           because "100e3,45" is a mission description and a typo should name the
           field it tripped on. ALT asks BOTH apsides; INC is optional and sets the
           launch heading. Arms through the same Game::armAscent as a Go click (#612). */
        if(!args.ascent.empty() && first != nullptr) {
            const std::string &as = args.ascent;
            const size_t comma = as.find(',');
            const bool inc_given = comma != std::string::npos;
            double alt = 0.0, inc = 0.0;
            const std::string alt_txt = comma == std::string::npos ? as : as.substr(0, comma);
            // error:/exit 1, the door every other dial uses: these throws reached
            // terminate() because nothing in main catches them (#1639).
            if(!parseNum(alt_txt, &alt) || (inc_given && !parseNum(as.substr(comma + 1), &inc))
               || !(alt > 0.0) || (inc_given && !(inc >= 0.0 && inc <= 180.0))) {
                printf("error: --ascent wants ALTITUDE>0[,INCLINATION 0..180] in metres and"
                       " degrees, got \"%s\"\n", as.c_str());
                return 1;
            }
            AscentAsk &ask = game.ascent_ask;
            ask.peri_asl = ask.apo_asl = alt;
            /* Whether a plane was ASKED is the comma's business, not the number's:
               an inclination is 0..180, and reading a negative INC as the law's
               "unset" sentinel made a due-equator ask unsayable (#610 review). */
            ask.ask_inc = inc_given;
            if(inc_given) { ask.inc_deg = inc; }
            game.armAscent(first);
            const std::string inc_txt = inc_given
                ? " at inc " + std::to_string(inc) + " deg" : std::string();
            /* The air from the law, not re-derived here (#961): this line and the
               schedule the hull flies quote one sky. A deck launch reads what is
               ABOVE the deck -- a cloud platform says 60 km, not the body's 116 km
               (#962). */
            const AirFacts air = simWorld().ascent ? simWorld().ascent->airFacts() : AirFacts();
            char air_txt[80];
            if(air.overhead > 0.0) {
                snprintf(air_txt, sizeof(air_txt), "%.0f m of air overhead, %.0f kg/m^2",
                         air.overhead, air.column);
            } else {
                snprintf(air_txt, sizeof(air_txt), "no air overhead");
            }
            printf("Autopilot: ascent armed on '%s' -- %.6g m circular%s (body %s; %s)\n",
                   first->displayName().c_str(), alt, inc_txt.c_str(),
                   first->m_parent ? first->m_parent->name.c_str() : "?", air_txt);
        }
    } else if(!args.ascent.empty() || !args.autopilot.empty()
              || args.sas_rate > 0.0 || args.rcs_frac != 1.0
              || args.rcs_att_frac != 1.0) {
        /* The block above only runs for a freshly built world: a load owns the ships,
           their state and the saved ask -- and the hull it brings back already carries
           its own dials (save.h). That is invisible, so say it: "--load X --ascent Y"
           and the RCS/SAS dials are ignored, not silently swallowed. */
        printf("[cli] --ascent/--autopilot/--sas-rate/--rcs-frac/--rcs-att-frac ignored:"
               " --load owns the ships, their dials and the ask\n");
    }

    Mesh *engine_plume_mesh = get_mesh("res/meshes/engine_plume.obj");
    Texture *engine_plume_texture = get_texture("res/textures/engine_plume.png");

    Shader *billboardshader = get_shader("res/shaders/billboardshader",
                                         // the .vs reads these two; binding a third would
                                         // claim an attribute nothing consumes (#1529)
                                         { "position", "texcoord" },
                                         uniformsOf(BillboardU::NAMES));

    // Billboard icons opt out of mip chains: alpha cutouts bleed into the
    // neighbouring level when minified.
    Texture * front_indicator_texture = get_texture("res/textures/front_crosshair.png", false);
    Texture * prograde_indicator_texture = get_texture("res/textures/prograde_icon.png", false);
    Texture * retrograde_indicator_texture = get_texture("res/textures/retrograde_icon.png", false);
    Texture * radial_in_indicator_texture = get_texture("res/textures/radial_in_icon.png", false);
    Texture * radial_out_indicator_texture = get_texture("res/textures/radial_out_icon.png", false);
    Texture * normal_plus_indicator_texture = get_texture("res/textures/normal_plus_icon.png", false);
    Texture * normal_minus_indicator_texture = get_texture("res/textures/normal_minus_icon.png", false);
    // #1145/#1157: the transfer target's own mark.
    Texture * target_icon_texture = get_texture("res/textures/target_icon.png", false);

    // Marker hues: one per direction family, so the ring reads by colour.
    // billboardshader.fs tints with this uniform and ignores the texture RGB.
    // Prograde takes the orbit map's green (col_ship) so world and map agree.
    const glm::vec4 front_color       = glm::vec4(1.00f, 1.00f, 1.00f, 1.0f);
    const glm::vec4 prograde_color    = glm::vec4(0.20f, 0.80f, 0.40f, 1.0f);
    const glm::vec4 retrograde_color  = glm::vec4(1.00f, 0.25f, 0.25f, 1.0f);
    const glm::vec4 radial_color      = glm::vec4(0.75f, 0.35f, 1.00f, 1.0f);
    const glm::vec4 normal_color      = glm::vec4(0.30f, 0.55f, 1.00f, 1.0f);
    // The target's green, one constant for the billboard and the HSI card's place
    // mark (#1286, constants.h). The art is the third spelling: #55ee55 is authored
    // into target_icon.png and the shader throws it away. Not prograde_color on
    // purpose: a green square on a green diamond is a legibility problem.
    const glm::vec4 target_color      = glm::vec4(kTargetRgb255[0] / 255.0f,
                                                  kTargetRgb255[1] / 255.0f,
                                                  kTargetRgb255[2] / 255.0f, 1.0f);

    Billboard *front_indicator =
        mk_billboard(billboardshader, front_indicator_texture, 1.0, 1.0, front_color);
    Billboard *prograde_indicator =
        mk_billboard(billboardshader, prograde_indicator_texture, 1.0, 1.0, prograde_color);
    Billboard *retrograde_indicator =
        mk_billboard(billboardshader, retrograde_indicator_texture, 1.0, 1.0, retrograde_color);
    Billboard *radial_in_indicator =
        mk_billboard(billboardshader, radial_in_indicator_texture, 1.0, 1.0, radial_color);
    Billboard *radial_out_indicator =
        mk_billboard(billboardshader, radial_out_indicator_texture, 1.0, 1.0, radial_color);
    Billboard *normal_plus_indicator =
        mk_billboard(billboardshader, normal_plus_indicator_texture, 1.0, 1.0, normal_color);
    Billboard *normal_minus_indicator =
        mk_billboard(billboardshader, normal_minus_indicator_texture, 1.0, 1.0, normal_color);
    // Transfer burn direction: the prograde icon in amber, where the departure
    // burn should point. Not blue -- blue belongs to normal now.
    Billboard *burn_indicator =
        mk_billboard(billboardshader, prograde_indicator_texture, 1.0, 1.0,
                     glm::vec4(0.95f, 0.70f, 0.15f, 1.0f));
    // Target relative velocity, two cyan markers: prograde icon for you −
    // target, retrograde icon for target − you.
    const glm::vec4 relvelcolor = glm::vec4(0.15f, 0.85f, 1.0f, 1.0f);
    Billboard *relvel_indicator =
        mk_billboard(billboardshader, prograde_indicator_texture, 1.0, 1.0, relvelcolor);
    Billboard *relvel_retro_indicator =
        mk_billboard(billboardshader, retrograde_indicator_texture, 1.0, 1.0, relvelcolor);
    /* Air-relative prograde/retrograde (#498). Same diamond/X glyph as the conic pair,
       a distinct hue: in an atmosphere the two pairs point different ways, and the
       player must tell which prograde they are flying at. Not amber (transfer burn)
       and not cyan (relative velocity). */
    const glm::vec4 aircolor = glm::vec4(0.95f, 0.88f, 0.35f, 1.0f);
    Billboard *air_prograde_indicator =
        mk_billboard(billboardshader, prograde_indicator_texture, 1.0, 1.0, aircolor);
    Billboard *air_retrograde_indicator =
        mk_billboard(billboardshader, retrograde_indicator_texture, 1.0, 1.0, aircolor);
    /* #1145: the selected transfer target's own mark -- its square icon (#1157),
       1.0 x 1.0 like the rest, so the mark's screen size comes from Draw's
       sphere at indicator_dist and not from the art. */
    Billboard *target_indicator =
        mk_billboard(billboardshader, target_icon_texture, 1.0, 1.0, target_color);

    const float camFov = (float)glm::radians(args.camFovDeg);
    // The drawable size the Renderer actually got (the WM may have clamped it).
    const float camAspect = (float)display.get_width() / (float)display.get_height();
    /* 5 cm clears the controller's top face: with the eye on it, a part
       stacked above the pod was clipped out entirely. Reverse-Z on the scene
       target's float depth makes this free -- depth is zNear/d, so the far
       end keeps its 2^-24 *relative* precision at any zNear (#263). */
    const float camZNear = 0.05f;
    // Stored only: the projection is infinite-far, and no shader reads a far
    // limit (camera.cpp reverseZInfinitePerspective ignores zFar).
    const float camZFar = 1e13;

    // One camera, two modes (orbit + free); the terrain LOD reads the live one.
    const glm::dvec3 camFocus = ship ? ship->partPos(ship->controller)
                                     : home->frame->root_pos;
    Camera *cam = new Camera(camFocus, camFov, camAspect, camZNear, camZFar);
    cam->setViewport(display.get_width(), display.get_height());
    game.camera = cam;
    // Orbit-camera targets. Seeded BEFORE the --free-cam framing below so
    // that framing stays the last word. Boot seeds exactly once: [ship?] + current
    // bodies. A --load boot from a different system has already run switchSystem,
    // which rebuilds the list -- appending without clearing would double bodies (#298).
    game.focusTargets.clear();
    if(simWorld().ship != nullptr) {
        game.focusTargets.push_back({ "ship", nullptr });
    }
    for (TerrainBody *b : sys.bodies) {
        game.focusTargets.push_back({ b->name.c_str(), b });
    }
    /* The list is [ship?] + the current bodies, exactly once: a doubled list shows
       up only as a doubled focusBody index (#298). */
    printf("[cam] focus: %zu targets (%d body/bodies)\n",
           game.focusTargets.size(), (int)sys.bodies.size());
    fflush(stdout);
    if(ship == nullptr && args.load_name.empty()) {
        /* No vessel and no loaded game: the floor scene is the TITLE screen. The
           stack is seeded as the Title, so this is the one boot branch that logs
           no transition -- the print is its anchor. */
        enterTitle(game);
        game.parkTitleCamera();
        printf("[boot] no vessel: title screen\n");
        fflush(stdout);
    } else {
        /* A vessel or a loaded game takes the floor from the Title the stack is
           seeded with, so every boot says where it landed. On the --load route
           this re-affirms the landing above; setBaseScene logs only on a move. */
        enterGameFloor(game);
    }

    // --surfmap-body: pin the Surface Map's body. Applied AFTER the --load
    // branch so it resolves against the system the boot runs. Hard error on a
    // miss, not a silent fallback (#72).
    if(!args.surfmap_body.empty()) {
        if(TerrainBody *b = sys.find(args.surfmap_body)) {
            game.surfmap.body = b;
        } else {
            printf("error: --surfmap-body '%s' is not a body in %s\n",
                   args.surfmap_body.c_str(), game.systemPath.c_str());
            return 1;
        }
    }

    /* --surfmap-map: pin which PICTURE the map draws (#745). Resolved against the
       table in surfmap.h so the combo's names and the CLI's stay one spelling (#636);
       a miss is a hard error like --surfmap-body (#72). The level comes from the
       type's default, so the CLI cannot pick a level its picture does not offer. */
    if(!args.surfmap_map.empty()) {
        const int mt = surfMapTypeFromName(args.surfmap_map);
        if(mt < 0) {
            printf("error: --surfmap-map '%s' is not a map type. Options:\n", args.surfmap_map.c_str());
            for(int i = 0; i < kMapTypeCount; i++) {
                printf("  %s\n", kSurfMapTypes[i].name);
            }
            return 1;
        }
        game.surfmap.map_type = mt;
        game.surfmap.level = (int)kSurfMapTypes[mt].levels[0];
    }

    /* --atlas-hide (#1334): the same four Show: checkboxes the Atlas window draws,
       set from the command line. An unknown word is a hard error naming what it took
       (#72's rule): a flag that silently hid nothing answers a different question. */
    if(!args.atlas_hide.empty()) {
        std::string csv = args.atlas_hide;
        size_t at = 0;
        while(at <= csv.size()) {
            size_t comma = csv.find(',', at);
            std::string w = csv.substr(at, (comma == std::string::npos) ? comma
                                                                       : comma - at);
            if(w.empty()) {
                printf("error: --atlas-hide '%s' has an empty word\n", csv.c_str());
                return 1;
            }
            if(w == "moons") { game.atlasFilter.moons = false; }
            else if(w == "stations") { game.atlasFilter.stations = false; }
            else if(w == "runways") { game.atlasFilter.runways = false; }
            else if(w == "pads") { game.atlasFilter.pads = false; }
            else {
                printf("error: --atlas-hide '%s' is not a row class. Options:\n",
                       w.c_str());
                printf("  moons  stations  runways  pads\n");
                return 1;
            }
            if(comma == std::string::npos) { break; }
            at = comma + 1;
        }
    }

    if(args.use_free_cam) {
        // Default free pose = the orbit camera's current view, per-axis
        // overridable by --free-cam-pos/-fwd/-up.
        glm::dvec3 p = cam->GetPos();
        glm::dvec3 f = cam->GetForward();
        glm::dvec3 u = cam->up;
        if(args.free_cam_pos.size() == 3) {
            p = glm::dvec3(args.free_cam_pos[0], args.free_cam_pos[1], args.free_cam_pos[2]);
        }
        if(args.free_cam_fwd.size() == 3) {
            f = glm::dvec3(args.free_cam_fwd[0], args.free_cam_fwd[1], args.free_cam_fwd[2]);
        }
        if(args.free_cam_up.size() == 3) {
            u = glm::dvec3(args.free_cam_up[0], args.free_cam_up[1], args.free_cam_up[2]);
        }
        cam->setFreePose(p, f, u);
        /* --free-cam-llh is the same pose in terrain terms, and a terrain place
           needs a body transform, which only the paint pass has (camera.h). */
        cam->free_cam_llh_pending = args.free_cam_llh.size() == 3;
    }

    int screenshot_count = 0;
    SDL_SetWindowRelativeMouseMode(display.get_display(), false);

    // kRailsWarp: see world.h. A load starts paused (load_game sets 0); an
    // explicit --time-accel applies on both paths.
    if(args.load_name.empty() || args.cli_given.time_accel) {
        time_accel = args.initial_time_accel;
    }

    /* --time-accel is not bound by the warp ladder: clamp it, so a typo cannot
       dump an absurd amount of sim on one tick. */
    if(time_accel > kMaxWarp) {
        printf("Time accel %dx is above the warp ceiling; clamping to %dx\n",
               time_accel, kMaxWarp);
        time_accel = kMaxWarp;
    }

    /* Boot straight into rails warp: the active ship parks too (works on the pad
       -- the frozen mode), unless some ship is in the air, then clamp to the
       top physics warp. */
    if(time_accel >= kRailsWarp) {
        /* Pose + gate the driven buildings, then capture the spawns into their
           SoI frames: a ship spawned on a platform deck is grounded only once
           it rides the deck's bubble at rest AND the deck is in the world
           (#850). */
        simWorld().driveBuildingPoses();
        simWorld().gateBuildingColliders(game.args.prox_fly_on, game.args.prox_fly_off);
        for(auto *s : simWorld().vehicles) { s->switchFrames(simWorld().time); }
        bool all_eligible = true;
        for(auto *s : simWorld().vehicles) {
            if(!s->canRail()) {
                /* railRefusalReason, not a hardcoded atmosphere: a save can load
                   with a kerbal gripping a ladder, and a suit on a hatch is not
                   "in the atmosphere" (#1162). */
                printf("Rails warp refused at start: '%s' %s; "
                       "clamping time accel to 10\n", s->displayName().c_str(),
                       simWorld().railRefusalReason(s));
                all_eligible = false;
                break;
            }
        }
        if(all_eligible) {
            for(auto *s : simWorld().vehicles) { s->goOnRails(); }
        } else {
            time_accel = 10;
        }
    }
    cam_speed = 1;

    // Game owns the transfer planner: it holds sim-clock state, so the clock
    // hook can invalidate it.

    /* Reference overlays, all radius 1000 in the render frame's units, drawn with the
       line shader (render.cpp): XZ and XY rings (camera-centred) plus ticks at the XY
       ring's +/-X -- ticks, not a diameter: a line through the centre points AT the
       camera and projects to a point. +X is the ASCENDING side, colored to match map. */
    Mesh *ref_circle_xz = new Mesh;
    Mesh *ref_circle_xy = new Mesh;
    Mesh *ref_node_an = new Mesh;
    Mesh *ref_node_dn = new Mesh;
    {
        const float r = (float)kRingMeshRadiusM;
        const float tick = 40;
        const int n = 128;
        PosInterface xzinterface;
        PosInterface xyinterface;
        PosInterface aninterface;
        PosInterface dninterface;
        for(int i = 0; i < n; i++) {
            const double a = (2 * std::numbers::pi) * float(i)/float(n);
            xzinterface.positions.push_back(glm::vec3(r * cos(a), 0, r * sin(a)));
            xyinterface.positions.push_back(glm::vec3(r * cos(a), r * sin(a), 0));
        }
        // Span the ring's +Z, which the basis maps onto the plane normal: the
        // tick then sticks out of the ring line instead of hiding along it.
        aninterface.positions.push_back(glm::vec3(r, 0, -tick));
        aninterface.positions.push_back(glm::vec3(r, 0, tick));
        dninterface.positions.push_back(glm::vec3(-r, 0, -tick));
        dninterface.positions.push_back(glm::vec3(-r, 0, tick));
        ref_circle_xz->InitMesh(xzinterface);
        ref_circle_xy->InitMesh(xyinterface);
        ref_node_an->InitMesh(aninterface);
        ref_node_dn->InitMesh(dninterface);
    }

    /* --cam-gizmo: one unit segment along +X. Every gizmo axis is this mesh
       with the axis direction, its length and its place folded into the MVP,
       so the debug overlay needs no per-axis buffers (#876). */
    Mesh *cam_gizmo_seg = new Mesh;
    {
        PosInterface seg;
        seg.positions.push_back(glm::vec3(0.0f, 0.0f, 0.0f));
        seg.positions.push_back(glm::vec3(1.0f, 0.0f, 0.0f));
        cam_gizmo_seg->InitMesh(seg);
    }

    /* #1146: a 1 m square in its own XY plane, GL_LINE_LOOP. The docking approach
       ladder and #1345's runway gates are this mesh scaled; no per-square buffers. */
    Mesh *ladder_sq = new Mesh;
    {
        PosInterface sq;
        const float h = 0.5f;
        sq.positions.push_back(glm::vec3(-h, -h, 0.0f));
        sq.positions.push_back(glm::vec3(h, -h, 0.0f));
        sq.positions.push_back(glm::vec3(h, h, 0.0f));
        sq.positions.push_back(glm::vec3(-h, h, 0.0f));
        ladder_sq->InitMesh(sq);
    }

    game.skyboxshader = skyboxshader;
    game.lineshader = lineshader;
    // game.partsshader was set at boot, before anything minted a Part.
    game.engine_plume_mesh = engine_plume_mesh;
    game.engine_plume_texture = engine_plume_texture;
    game.ref_circle_xz = ref_circle_xz;
    game.ref_circle_xy = ref_circle_xy;
    game.ref_node_an = ref_node_an;
    game.ref_node_dn = ref_node_dn;
    game.cam_gizmo_seg = cam_gizmo_seg;
    game.ladder_sq = ladder_sq;
    game.front_indicator = front_indicator;
    game.prograde_indicator = prograde_indicator;
    game.retrograde_indicator = retrograde_indicator;
    game.radial_in_indicator = radial_in_indicator;
    game.radial_out_indicator = radial_out_indicator;
    game.normal_plus_indicator = normal_plus_indicator;
    game.normal_minus_indicator = normal_minus_indicator;
    game.burn_indicator = burn_indicator;
    game.relvel_indicator = relvel_indicator;
    game.relvel_retro_indicator = relvel_retro_indicator;
    game.air_prograde_indicator = air_prograde_indicator;
    game.air_retrograde_indicator = air_retrograde_indicator;
    game.target_indicator = target_indicator;

    // --timeout: wall-clock budget for the run (0 = run until closed).
    // events.cpp and the timeout check below both measure from this.
    game.loop_start_ms = SDL_GetTicks();

    /* --sim-steps: the same budget in FRAMES instead of wall seconds (#472). The
       scripted clock counts frames run (game.h), so nothing else needs a base;
       off rails each frame runs --time-accel of those ticks (#1269). */
    game.sim_steps_left = args.sim_steps;

    game.sky_dim = args.sky_dim;
    game.sky_dim_cone = args.sky_dim_cone;

    // Headless hooks: registered once from the CLI args; the loop polls the
    // phases (Game::fireHooks) and the bodies live next to the registration.
    installHeadlessHooks(game);
    if(args.map_plane >= 0) { game.map.plane = args.map_plane; }
    const double startup_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - prog_start).count();
    printf("Main loop starting: startup took %.3f s", startup_s);
    if(args.timeout_seconds > 0.0) {
        printf(" | auto-exit after %.1f s (wall clock)", args.timeout_seconds);
    }
    if(args.sim_steps >= 0) {
        printf(" | scripted: %lld frames, frame-clocked schedules", args.sim_steps);
        if(args.timeout_seconds > 0.0) {
            printf(" | NOTE --timeout %.1f s is wall clock and may cut the scripted "
                   "run short of its %lld frames", args.timeout_seconds, args.sim_steps);
        }
    }
    printf("\n");
    fflush(stdout);

    /* --frame-cap: budget per loop iteration (0 = uncapped). Under --sim-steps the
       frame rate IS the sim's rate (each frame owes its tick count, #1269), so a
       scripted run is uncapped unless it asked for a rate -- the slow frames are
       part of what it is measuring. */
    const bool scripted = (args.sim_steps >= 0);
    const int eff_frame_cap = (scripted && !args.cli_given.frame_cap) ? 0 : args.frame_cap;
    const int cap_ms = (eff_frame_cap > 0) ? (int)(1000.0 / (double)eff_frame_cap) : 0;
    if (cap_ms > 0) {
        printf("frame cap: %d fps\n", eff_frame_cap);
    } else {
        printf("frame cap: off (uncapped%s)\n",
               scripted ? " -- scripted: the frame count bounds the run" : "");
    }
    if(args.no_paint) {
        // Say it in the log: a run that draws nothing looks like a run that
        // drew black.
        printf("paint: off (--no-paint: no 3D pass; a screenshot or a --look-hist "
               "frame paints anyway)\n");
    }
    printf("logic tick: %.0f Hz (%.1f ms)\n",
           args.physics_hz, 1000.0 / args.physics_hz);
    /* A run that asked for a finer substep has to say what it actually got: the
       floor of 3 substeps and the kMaxSubSteps clamp both bite at the extremes, and
       a log that cannot name its own step is useless for the #1266 comparisons. */
    if(args.max_sub_step != 0.0 && time_accel > 0) {
        /* Which step this rung actually ticks: off rails one logic tick is
           1/physics_hz of sim at any --time-accel (#1269); on rails it carries the
           whole hop. The line names the number the run really ran on. */
        const bool onRails = (time_accel >= kRailsWarp);
        const double step = onRails ? (double)time_accel / args.physics_hz
                                    : 1.0 / args.physics_hz;
        const int n = substepCount(step, args.max_sub_step);
        printf("substep cap: %.4f ms -> %d per tick, %.3f ms each (tick %.1f ms%s)\n",
               args.max_sub_step * 1000.0, n, 1000.0 * step / n, step * 1000.0,
               onRails ? ", on rails" : "");
    }

    /* Scripted schedules are polled at the top of the frame, BEFORE that frame's
       ticks, so the last thing a run can act on is an event due at the clock of its
       (N-1)th frame. A press scheduled past that is a silent no-op that looks like
       physics -- name it at boot instead. */
    if(scripted) {
        const long long last_ms = (long long)scriptedClockMs(
            args.sim_steps - 1, 1.0 / args.physics_hz);
        int late = 0;
        for(const SimKeyPress &k : args.sim_presses) { if((long long)k.down_ms > last_ms) { late++; } }
        for(const SimMouseAction &m : args.sim_mouse_actions) { if((long long)m.time_ms > last_ms) { late++; } }
        for(const UiFocus &f : args.ui_focuses) { if((long long)f.at_ms > last_ms) { late++; } }
        for(const SimModeChange &m : args.sim_mode_changes) { if((long long)m.at_ms > last_ms) { late++; } }
        for(const UiClick &c : args.ui_clicks) { if((long long)c.at_ms > last_ms) { late++; } }
        for(const UiScroll &s : args.ui_scrolls) { if((long long)s.at_ms > last_ms) { late++; } }
        if(late > 0) {
            printf("NOTE: %d scripted input event(s) are scheduled after the last "
                   "pollable tick (%lld ms of run time with --sim-steps %lld at "
                   "%.0f Hz) and can never fire. Raise --sim-steps or move them "
                   "earlier.\n", late, last_ms, args.sim_steps, args.physics_hz);
            fflush(stdout);
        }
    }

    /* Two dials answer "is that hull far from me" (#943): --prox-fly-off parks a
       neighbour, --cull-radius deletes one that cannot be parked. Independent on
       purpose, but a cull inside the release radius makes proximity's hysteresis
       invisible -- name the consequence instead of blocking it. */
    if(args.cull_radius > 0.0 && args.cull_radius < args.prox_fly_off) {
        printf("NOTE: --cull-radius %.0f m is inside --prox-fly-off %.0f m, so an "
               "airborne hull the sim cannot park is cut loose before the proximity "
               "pass could ever release one. Fine if that is the point (a spent "
               "stage); otherwise raise --cull-radius.\n",
               args.cull_radius, args.prox_fly_off);
        fflush(stdout);
    }

    /* --idle-fps: idle instead of drawing when the window is occluded. Throttled,
       NOT skipped: the 3D pass re-poses the camera and runs the terrain LOD, so
       dropping a draw changes the sim (#212). Floor physics_hz/8 -- the 10-frame
       clamp loses sim time below it. Off under --sim-steps unless the case names it. */
    const bool idle_on = (args.idle_fps > 0) && (!scripted || args.cli_given.idle_fps);
    /* The floor is the clamp's, not the idle path's: only the wall-clock mode can
       lose ticks to a slow frame, so a scripted case's --idle-fps is taken as
       given. */
    const double idle_fps = scripted
        ? (double)args.idle_fps
        : std::max((double)args.idle_fps, args.physics_hz / 8.0);
    const int idle_ms = idle_on
        ? std::max(1, (int)(1000.0 / idle_fps)) : 0;
    if(idle_on) {
        printf("idle: %d ms/frame while the window is occluded/minimized",
               idle_ms);
        if(idle_fps > (double)args.idle_fps) {
            printf(" (--idle-fps %d raised to %.1f: the 10-frame catch-up "
                   "clamp at %.0f Hz allows no slower frame)",
                   args.idle_fps, idle_fps, args.physics_hz);
        }
        printf("\n");
    } else {
        printf("idle: off (%s)\n",
               scripted ? "--sim-steps; name --idle-fps to test the idle path"
                        : "--idle-fps 0");
    }

    // Per-frame phase timing. Pushed into Game::hud.perf_* EVERY frame; --perf
    // only gates the console output.
    const bool perf_on = args.perf;
    /* #676: the window a [perf] row reports. Run WALL seconds, not the log clock:
       a perf row averages what it measured on the same clock. That makes these the
       one family whose cadence follows the frame rate even under --sim-steps, so
       an e2e case asserts the SHAPE of a row, never a budget. */
    const double perf_gate_s = gateIntervalMs(args.perf_interval) / 1000.0;
    double p_events = 0.0, p_logic = 0.0, p_jobs = 0.0, p_refresh = 0.0,
           p_render = 0.0, p_present = 0.0, p_total = 0.0;                     // cumulative ms
    long long p_frames = 0, p_steps = 0;                                       // cumulative counts
    long long p_idled = 0;                                    // cumulative frames run hidden
    double w_events = 0.0, w_logic = 0.0, w_jobs = 0.0, w_refresh = 0.0,
           w_render = 0.0, w_present = 0.0, w_total = 0.0;                     // rolling-window ms
    double w_paint = 0.0, w_composite = 0.0, w_ui = 0.0, w_glui = 0.0,
           w_tail = 0.0;                                    // rolling-window render halves
    long long w_frames = 0, w_steps = 0, w_idled = 0;                          // rolling-window counts
    // This frame's marks: "refresh" = the 3D state pass (camera re-pose, terrain
    // LOD, g.hud.view), "render" = issuing GL draw commands, "present" = SwapBuffers
    // (blocks on vsync). Value-init: an indeterminate time_point makes
    // perf_ms() UB.
    std::chrono::steady_clock::time_point pf_iter{}, pf_a{}, pf_b{}, pf_c{},
                                        pf_refresh{}, pf_swap{}, pf_d{};
    /* render's halves, summary only (#666): paint = the 3D pass into the MSAA target;
       composite = postfx; ui = the imgui widget pass (CPU); imgui-gl = uploading and
       drawing that; tail = shot handling. They sum to render. */
    std::chrono::steady_clock::time_point pf_paint0{}, pf_paint1{}, pf_comp{},
                                        pf_ui{}, pf_glui{};
    double p_paint = 0.0, p_composite = 0.0, p_ui = 0.0, p_glui = 0.0,
           p_tail = 0.0;
    /* Frame-cost SPREAD and draw-call count: a mean hides the one 40 ms frame the
       player felt. Budget: the --frame-cap period when capped, else the logic tick
       (a frame slower than 1/dt is where #402's dropped sim time starts). `draws`
       is mesh-level GL draw calls (mesh.h::take_mesh_draws). */
    const double perf_budget_ms = (eff_frame_cap > 0)
        ? (1000.0 / (double)eff_frame_cap)
        : (1000.0 / (double)args.physics_hz);
    if(perf_on) {
        printf("perf: a frame over %.2f ms counts as late (--frame-cap %d at "
               "%.0f Hz logic)\n", perf_budget_ms, eff_frame_cap, args.physics_hz);
        if(args.perf_gpu) {
            printf("perf: --perf-gpu waits for the GPU at the end of the 3D pass, "
                   "so paint= is submit + draw; the wait costs frame rate by "
                   "design\n");
        }
    }
    double p_worst = 0.0, w_worst = 0.0;
    long long p_over = 0, w_over = 0;
    unsigned long long p_draws = 0, w_draws = 0;
    const std::chrono::steady_clock::time_point perf_loop_start =
        std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point perf_w_start = perf_loop_start;

    const auto perf_ms = [](std::chrono::steady_clock::time_point a,
                            std::chrono::steady_clock::time_point b) {
        return std::chrono::duration<double, std::milli>(b - a).count();
    };
    /* One [perf] row per gate (#676). Every number is a PER-FRAME average over
       the window; the window's extent is in the row (`win=`) because a wall-gated
       row does not get equal-length windows. Phases sum to `work` by construction,
       and `work` EXCLUDES the --frame-cap sleep, same law as the exit summary. */
    const auto perf_roll = [&]() {
        const auto now = std::chrono::steady_clock::now();
        const double dt = std::chrono::duration<double>(now - perf_w_start).count();
        if(dt < perf_gate_s || w_frames == 0) { return; }
        const double nf = (double)w_frames;
        /* A rate over zero ticks is not a number: a paused window prints "-", not
           0.0000 ms/tick, which would read as free logic. Same spelling as #678's
           w_cap, and run.py parses it as None rather than as 0.0. */
        char tick_rate[24];
        if(w_steps > 0) {
            snprintf(tick_rate, sizeof tick_rate, "%.4f", w_logic / (double)w_steps);
        } else {
            snprintf(tick_rate, sizeof tick_rate, "-");
        }
        printf("[perf] t=%.3fs win=%.3fs frames=%lld fps=%.1f work=%.4fms"
               " events=%.4fms logic=%.4fms jobs=%.4fms refresh=%.4fms"
               " render=%.4fms present=%.4fms paint=%.4fms composite=%.4fms"
               " ui=%.4fms imgui-gl=%.4fms tail=%.4fms"
               " ticks=%lld ms/tick=%s idled=%lld"
               " draws=%.2f worst=%.4fms over=%lld\n",
               std::chrono::duration<double>(now - perf_loop_start).count(),
               dt, w_frames, nf / dt, w_total / nf,
               w_events / nf, w_logic / nf, w_jobs / nf, w_refresh / nf,
               w_render / nf, w_present / nf,
               w_paint / nf, w_composite / nf, w_ui / nf, w_glui / nf, w_tail / nf,
               w_steps, tick_rate,
               w_idled,
               (double)w_draws / nf, w_worst, w_over);
        w_events = w_logic = w_jobs = w_refresh = w_render = w_present = 0.0;
        w_total = w_paint = w_composite = w_ui = w_glui = w_tail = 0.0;
        w_frames = 0; w_steps = 0; w_idled = 0;
        w_worst = 0.0; w_over = 0; w_draws = 0;
        perf_w_start = now;
    };
    const auto perf_summary = [&]() {
        if(p_frames == 0) { return; }
        const double wall = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - perf_loop_start).count();
        printf("\n=== perf summary (%lld frames over %.2f s, %.1f fps) ===\n",
               p_frames, wall, (wall > 0.0) ? (double)p_frames / wall : 0.0);
        const char *names[6] = {"events", "logic", "jobs", "refresh", "render",
                                "present"};
        const double vals[6] = {p_events, p_logic, p_jobs, p_refresh, p_render,
                                p_present};
        for(int i = 0; i < 6; i++) {
            printf("  %-7s avg %9.4f ms  (%5.1f%%)\n", names[i],
                   vals[i] / (double)p_frames,
                   (p_total > 0.0) ? (vals[i] * 100.0 / p_total) : 0.0);
        }
        printf("  %-7s avg %9.4f ms  (frame work only, EXCLUDES the "
               "--frame-cap sleep)\n", "total",
               p_total / (double)p_frames);
        /* The spread, not just the mean: a 1.5 ms average with a 40 ms worst
           frame is a stutter the player feels and the phase table cannot see. */
        printf("  worst frame %9.4f ms; %lld of %lld frames over the %.2f ms "
               "budget\n", p_worst, p_over, p_frames, perf_budget_ms);
        printf("  draws   avg %9.2f mesh draw calls per frame (terrain patches + "
               "parts + shells + markers)\n",
               (double)p_draws / (double)p_frames);
        if(p_idled > 0) {
            // No interval here: a --frame-cap slower than the idle budget paced
            // those frames.
            printf("  idled   %lld of those frames (window "
                   "occluded/minimized)\n", p_idled);
        }
        /* render is one phase, and on a scripted run nearly the whole frame
           (#666), so the summary breaks it down. "tail" is the render interval
           minus the four named ones. Read it as where GL BLOCKED, not what each
           pass costs: command submission is async. */
        if(p_render > 0.0) {
            const char *sn[5] = {"paint", "composite", "ui", "imgui-gl", "tail"};
            const double sv[5] = {p_paint, p_composite, p_ui, p_glui, p_tail};
            for(int i = 0; i < 5; i++) {
                printf("    %-9s avg %9.4f ms  (%5.1f%% of render)\n", sn[i],
                       sv[i] / (double)p_frames, sv[i] * 100.0 / p_render);
            }
        }
        printf("  (refresh = the 3D state pass: camera re-pose, terrain LOD,\n"
               "   g.hud.view; render = issuing GL draw commands; present =\n"
               "   SwapBuffers, which blocks on vsync -- display pacing,\n"
               "   not render cost)\n");
        if(p_steps > 0) {
            printf("  logic %lld ticks, %.4f ms/tick (the logic phase)\n",
                   p_steps, p_logic / (double)p_steps);
        }
    };

    /* main loop timing from
       http://gafferongames.com/game-physics/fix-your-timestep/
    */
    bool idled_last = false;   // so the [idle] line prints on transitions only
    bool hold_logged = false;  // the --hold-jobs span's two lines, once each (#748)
    /* --look-hist (#1506): the frames to weigh, spent as the loop reaches them. */
    std::vector<long long> look_frames = args.look_hist;
    std::sort(look_frames.begin(), look_frames.end());
    look_frames.erase(std::unique(look_frames.begin(), look_frames.end()),
                      look_frames.end());
    std::vector<unsigned char> look_px;   // scratch: one read per sample, not one alloc

    unsigned long long loop_frame = 0;
    while (running == true) {
        loop_frame++;
        const Uint32 iter_start_ms = SDL_GetTicks();
        /* The tick path's one clock (#1685 P1): the loop supplies the wall ms and
           freezes the budget flag / run base / dt for this frame. The tick tail
           re-stamps scripted when it spends the budget (post-tick readers). */
        game.clock.frame_now_ms = iter_start_ms;
        game.clock.scripted = (game.sim_steps_left >= 0);
        game.clock.loop_start_ms = game.loop_start_ms;
        game.clock.dt = simWorld().dt;
        pf_iter = std::chrono::steady_clock::now();

        /* Free the vehicles retired since the last frame (#297). One point per
           frame, before anything reads the world: a Vehicle* captured anywhere in
           the previous frame -- an imgui row, a planner target -- stays valid until
           that frame ends. */
        game.sweepRetired();
        /* World changes the UI queued while it drew (load / new game / quit to
           title) run here, not inside the widget that was clicked: a teardown
           deletes Vehicles immediately, so one run mid-draw frees what every
           later widget in that frame borrows (#304). */
        game.runWorldOps();

        /* Read visibility from the window flags every frame rather than latching
           SDL_EVENT_WINDOW_OCCLUDED / _MINIMIZED: a missed event cannot wedge the
           loop. --force-occluded is the headless stand-in. */
        const bool idling = idle_ms > 0
            && (display.isHidden()
                || (args.force_occluded_ms >= 0
                    && (int)(iter_start_ms - game.loop_start_ms)
                       >= args.force_occluded_ms));
        // Only the frame RATE changes. iter_cap_ms is a budget floor for the
        // iteration, not a period -- a blocking swap already fills it.
        const int iter_cap_ms = idling ? std::max(cap_ms, idle_ms) : cap_ms;
        if(idling != idled_last) {
            idled_last = idling;
            if(idling) {
                if(scripted) {
                    // Only reachable when the case named --idle-fps (see above).
                    // One scripted step is one frame, so this budget changes how
                    // long the run takes, never how much sim it runs.
                    printf("[idle] window hidden: %d ms/frame budget "
                           "(--sim-steps: one frame per step, so this slows the "
                           "run down rather than losing sim time)\n",
                           iter_cap_ms);
                } else {
                    // The ceiling this budget can hold, not a promise about
                    // --physics-hz.
                    printf("[idle] window hidden: %d ms/frame budget "
                           "(sim ceiling %.0f Hz at 10 frames of catch-up)\n",
                           iter_cap_ms,
                           1000.0 * kMaxCatchUpFrames / (double)iter_cap_ms);
                }
            } else {
                printf("[idle] window visible: drawing every frame\n");
            }
            fflush(stdout);
        }

        if(args.timeout_seconds > 0.0) {
            const double elapsed_s = (SDL_GetTicks() - game.loop_start_ms) * 0.001;
            if(elapsed_s >= args.timeout_seconds) {
                printf("Timeout reached (%.1f s); exiting main loop.\n", elapsed_s);
                if(scripted) {
                    // The NOTE at boot said this could happen; say what it cost.
                    printf("  %lld of %lld scripted frames never ran: --timeout is "
                           "wall clock.\n", game.sim_steps_left, args.sim_steps);
                } else {
                    /* #402: a wall-clock run at warp N asks for N x timeout of sim
                       time and gets less whenever frames outrun the catch-up cap,
                       by a machine-dependent factor. Without this line a case pinning
                       "sim seconds" measures a flight that never happened. */
                    printf("  the sim advanced %.1f s in %.1f s of wall clock.\n",
                           simWorld().sim_seconds_ran, elapsed_s);
                    if(simWorld().sim_seconds_dropped > 0.5) {
                        // Not red: the run completed and says how much of it the cap took. An
                        // alarm word here would make a loaded box look broken, and #1586-a's
                        // canary would go red for a machine reason rather than a code one.
                        printf("  [frame] caveat: the %d-frame catch-up cap (%.0f ms/frame at "
                               "%.0f Hz) discarded another %.1f s of sim time, so this "
                               "run fell short of its --timeout x --time-accel. Pin frames "
                               "with --sim-steps if the case measures sim seconds (#402).\n",
                               kMaxCatchUpFrames, 1000.0 * kMaxCatchUpFrames * simWorld().dt,
                               1.0 / simWorld().dt, simWorld().sim_seconds_dropped);
                    }
                }
                fflush(stdout);
                running = false;
            }
        }

        /*
          EVENTS
        */
        emit_sim_events(game);
        poll_events(game);
        // One gamepad read per frame, before the logic phase reads it. The dead
        // zone is a live setting, so it is fed on every frame.
        game.gamepad.setDeadzone(game.pad_deadzone);
        game.gamepad.poll();
        // Camera turntable + one-shot face buttons, per frame (not per tick).
        gamepadActions(game);
        pf_a = std::chrono::steady_clock::now();

        /*
          LOGIC
        */
        // The fixed-timestep loop lives in tick.cpp.
        /* Headless hooks first, then the LIVE scene's per-frame step. The
           bodies + registration order are in installHeadlessHooks. */
        game.fireHooks(kHookPreScene);
        game.syncObservation();   // the observation boundary (#1685 P1), before the tick
        game.fillInputs();        // the input product (#1685 S4.4), frozen for the tick
        feedFrameClock(game);     // the frame clock's owed time (#1685 S4.7), off tick
        {
            const SceneDef &sc = curScene(game);
            sc.update(game);
        }
        spendSimBudget(game);     // the --sim-steps budget spend (#1685 S4.7), off tick
        game.updateImpactFlash();   // adapter-side flash fade + apply (#1685 P1)
        /* Post-update hooks (none today; the phase stays for a future one). */
        game.fireHooks(kHookPostUpdate);
        pf_b = std::chrono::steady_clock::now();

        /* The crash-ending tail (#1685 B2): the sim set pendingEnding mid-step; run the
           scene switch + summary same frame, before the render block re-reads the scene. */
        game.runPendingEnding();

        /* Run the finished jobs' continuations BEFORE the UI reads the state they
           wrote. --hold-jobs (test hook, #748) skips this inside its span: the
           worker still runs the sweep, so the window draws the PREVIOUS picture
           while the state describes the new request. The span counts on the
           schedule clock the --ui-* hooks use. */
        const Uint32 sched_ms = game.schedClockMs();
        const bool held = game.args.hold_jobs_from_ms >= 0
                       && sched_ms >= (Uint32)game.args.hold_jobs_from_ms
                       && sched_ms < (Uint32)game.args.hold_jobs_to_ms;
        if(held) {
            if(!hold_logged) {
                printf("[holdjobs] at=%ums holding publication (busy=%d)\n",
                       sched_ms, (int)game.jobs.busy());
                fflush(stdout);
                hold_logged = true;
            }
        } else {
            if(hold_logged) {
                printf("[holdjobs] at=%ums released\n", sched_ms);
                fflush(stdout);
                hold_logged = false;
            }
            // #1642: a held body's root build posts on the SIM clock, so a scripted run
            // reaches it the same way at any --jobs width. Outside the --hold-jobs span:
            // posting is not publishing.
            for(HeldHeavy &h : pending) {
                if(h.posted || h.body == nullptr) { continue; }
                if(h.generation != game.body_generation) {
                    /* installSystem freed this body mid-run, so the hold dies with it.
                       `name` prints because `body` no longer can. */
                    printf("[heavy] %s: hold dropped -- the run switched systems\n",
                           h.name.c_str());
                    h.body = nullptr;
                    continue;
                }
                if(simWorld().time >= h.after) {
                    h.posted = true;
                    printf("[heavy] %s: held root build posts at t=%.2fs\n",
                           h.body->name.c_str(), simWorld().time);
                    postBodyBuild(h.body, game.jobs, world, args.cloud_mesh);
                }
            }
            game.jobs.poll();
        }
        // Engine hum: pilot scenes only. Gain is the throttle; the sound is ON
        // only while the ship actually produces thrust.
        {
            const SceneDef &sc = curScene(game);
            if(sc.pilot && ship != nullptr) {
                // Firing = an engine armed THIS tick. producedThrust() is the
                // POTENTIAL at the current throttle, so it would hum at the
                // default 100% with the thrust key never touched.
                bool firing = false;
                int armedN = 0;
                for(const Part *p : ship->parts) {
                    if(p->armedThrust > 0.0f) { firing = true; armedN++; }
                }
                static const bool audDbg = (getenv("AUDIO_DEBUG") != nullptr);
                static bool lastFiring = false;
                if(audDbg && firing != lastFiring) {
                    printf("[hook] firing %d -> %d (armed=%d, thrust=%.0f N, throttle=%.2f)\n",
                           (int)lastFiring, (int)firing, armedN,
                           ship->producedThrust(), (double)ship->throttle());
                    fflush(stdout);
                    lastFiring = firing;
                }
                // Match the engine loop to the device's sample rate so the
                // real-time callback never resamples.
                static const char *engineFile = nullptr;
                if(engineFile == nullptr) {
                    engineFile = (game.audio.deviceRate() == 48000)
                        ? "res/audio/rocket_engine.001.wav"
                        : "res/audio/rocket_engine_44k.wav";
                }
                game.audio.setLoop(engineFile, firing, ship->throttle());
            } else {
                game.audio.setLoop("", false, 0.0f);
            }
        }
        game.audio.update();
        pf_c = std::chrono::steady_clock::now();

        /*
          RENDERING

          Two halves (#212): the state pass (sc.refresh, unconditional, no draw
          calls -- camera re-pose, the terrain LOD that owns the ground's collision
          bodies, g.hud.view) and the paint pass. The noPaint scenes' F12 is wrong
          today: a paint gate must force a paint when screenshot_requested is set.
        */
        {
            // The scene cannot change inside the render block, so read it once.
            const SceneDef &sc = curScene(game);
            sc.refresh(game);
            pf_refresh = std::chrono::steady_clock::now();

            /* --map-dump: AFTER the state pass -- sc.refresh is what fills
               Game::hud.view (see installHeadlessHooks). */
            game.fireHooks(kHookPostRefresh);

            check_gl_error();
            ImGui_ImplOpenGL3_NewFrame();
            ImGui_ImplSDL3_NewFrame();
            ImGui::NewFrame();
            check_gl_error();

            /* --no-paint (#666): the 3D half only, and only when nothing is going
               to photograph it. The state pass and the imgui pass still run, so
               the tick, the world and every --ui-* tool behave exactly as painted
               -- only the pixels go away. A shot forces the paint. */
            const bool look_due = !look_frames.empty()
                                && loop_frame >= (unsigned long long)look_frames.front();
            const bool paint = !args.no_paint || screenshot_requested || look_due;
            if(paint) {
                if(poly_mode == true) {
                    glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
                    check_gl_error();
                }

                /* The 3D pass always has its own float-depth target (#263); the
                   window only ever receives the composite and the UI. The clear
                   must land inside the pair or it would wipe the window
                   instead. */
                pf_paint0 = std::chrono::steady_clock::now();
                display.BeginScene();
                // The VAB gets a studio backdrop (no skybox there); flight
                // clears to black.
                if(sc.backdrop == Backdrop::Studio) {
                    display.Clear(0.55f, 0.62f, 0.68f, 1.0f);
                } else {
                    display.Clear(0, 0, 0, 1);
                }
                sc.paint(game);
                display.EndScene();   // resolve MSAA -> the scene texture
                /* Wireframe is a view of the 3D pass, so it ends with that
                   pass: the composite is 2D, and in GL_LINE its quad would be
                   drawn as two edges and the window would keep the previous
                   frame. */
                if(poly_mode == true) {
                    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
                }
                /* --perf-gpu: pay for the GPU here, so the paint half says what the
                   frame cost to DRAW -- everything else timed is submission, and
                   the driver's queue hides the GPU's cost. The serialising wait
                   costs frame rate; that is the flag's price, not a bug. */
                if(args.perf_gpu) { glFinish(); }
                pf_paint1 = std::chrono::steady_clock::now();
                // Always covers the window: the effect chain, or a copy of the
                // scene when no effect is on.
                postfx->Composite(display.sceneTexture());
                /* --look-hist (#1506): here, not at the screenshot site, because imgui
                   has not drawn yet -- the witness is of the world, not of the windows
                   standing in it. Stamped after: an 8 MB read is not imgui's cost. */
                if(look_due) {
                    int lw = 0, lh = 0;
                    if(display.ReadFrameBGRA(look_px, lw, lh)) {
                        const LookBands lb = lookBands(look_px.data(), lw, lh);
                        std::printf("[lookhist] t=%.1fs %dx%d sky=%.2f ground=%.2f"
                                    " sd=%.2f above0=%.1f%%\n",
                                    simWorld().time, lw, lh, lb.sky, lb.ground, lb.sd,
                                    lb.above_black);
                    } else {
                        std::printf("[lookhist] t=%.1fs readback failed\n", simWorld().time);
                    }
                    look_frames.erase(look_frames.begin());
                }
                pf_comp = std::chrono::steady_clock::now();
            } else {
                // No 3D pass: hold the sub-phase marks together so --perf's
                // split reads 0 rather than a stale interval.
                pf_paint0 = pf_paint1 = pf_comp = std::chrono::steady_clock::now();
            }

            /*
              ImGui stuff below
            */

            glUseProgram(0);
            glBindBuffer(GL_ARRAY_BUFFER, 0);

            sc.drawUi(game);

            // Hard-impact red flash: background draw list, so under the windows.
            drawImpactFlash(game);

            // The pending question over every window: deliberately outside the
            // scene's widget set, so a card cannot be hidden by scene membership
            // or TAB.
            drawQuestion(game);

            // F4 force arrows: foreground draw list, so above the world
            // AND the windows (only the toasts below draw over them).
            drawForceOverlay(game);

            // Toasts: above everything, including the menu.
            drawToasts(game);

            ImGui::Render();
            /* The editor's left click runs here, not in vabUpdate: after
               Render, WantCaptureMouse describes the frame that just drew, so
               a click that imgui took cannot also place a part. See
               vabClickAfterUI. */
            if(sceneIs(game, SceneId::Vab)) { vabClickAfterUI(game); }
            pf_ui = std::chrono::steady_clock::now();
            ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
            pf_glui = std::chrono::steady_clock::now();

            if(screenshot_requested == true) {
                // A user feature, so shots live under the data dir. UTC stamp +
                // shot count: unique by construction.
                time_t now = ::time(nullptr);
                char stamp[40];
                strftime(stamp, sizeof(stamp), "%Y-%m-%dT%H-%M-%SZ", gmtime(&now));
                const std::string shot_dir = datadir::screenshots();
                {
                    std::error_code ec;   // non-throwing: a failure just fails the shot
                    std::filesystem::create_directories(shot_dir, ec);
                }
                char fname[256];
                snprintf(fname, sizeof(fname), "%s/osp_%s_%03d.png", shot_dir.c_str(),
                         stamp, screenshot_count + 1);   // 1-indexed (count = shots so far)
                /* F12 answers with a toast: a silent shot is indistinguishable
                   from a dead key. The toast never lands in a shot -- a shot frame
                   draws no toasts. The encode runs on a worker, so the toast reports
                   the outcome a frame or two later; the number is spent on request. */
                screenshot_count++;
                if(!display.SaveScreenshot(fname)) {
                    game.toast("Screenshot failed");
                } else {
                    game.shot_inflight = true;
                    game.shot_exit_grace = Game::kShotExitGraceFrames;
                }
                screenshot_requested = false;
            }

            // An encode finished since the last frame (renderer worker thread).
            switch(display.PollScreenshot()) {
                case Renderer::ShotState::Saved:  game.shot_inflight = false;
                                                  game.toast("Screenshot saved"); break;
                case Renderer::ShotState::Failed: game.shot_inflight = false;
                                                  game.toast("Screenshot failed"); break;
                case Renderer::ShotState::None:   break;
            }

            // SwapBuffers is where the vsync block lives.
            pf_swap = std::chrono::steady_clock::now();
            display.SwapBuffers();
            check_gl_error();
        }

        pf_d = std::chrono::steady_clock::now();
        const double f_events  = perf_ms(pf_iter, pf_a);
        const double f_logic   = perf_ms(pf_a, pf_b);
        const double f_jobs    = perf_ms(pf_b, pf_c);
        const double f_refresh = perf_ms(pf_c, pf_refresh);  // 3D state pass
        const double f_render  = perf_ms(pf_refresh, pf_swap);  // issue GL cmds
        const double f_present = perf_ms(pf_swap, pf_d);  // SwapBuffers (vsync)
        const double perf_t =
            std::chrono::duration<double>(pf_d - perf_loop_start).count();
        game.hud.perf_events.push(perf_t, f_events);
        game.hud.perf_logic.push(perf_t, f_logic);
        game.hud.perf_jobs.push(perf_t, f_jobs);
        game.hud.perf_refresh.push(perf_t, f_refresh);
        game.hud.perf_render.push(perf_t, f_render);
        game.hud.perf_present.push(perf_t, f_present);
        if(perf_on) {
            // One reading per phase, then into both totals: the run's (for the
            // exit summary) and the window's (for the [perf] row).
            const double f_work = perf_ms(pf_iter, pf_d);
            const double f_paint = perf_ms(pf_paint0, pf_paint1);
            const double f_comp = perf_ms(pf_paint1, pf_comp);
            const double f_ui = perf_ms(pf_comp, pf_ui);
            const double f_glui = perf_ms(pf_ui, pf_glui);
            const double f_tail = f_render - perf_ms(pf_paint0, pf_glui); // NewFrame, shots
            const unsigned long long f_draws = take_mesh_draws();
            p_events += f_events; p_logic += f_logic; p_jobs += f_jobs;
            p_refresh += f_refresh; p_render += f_render; p_present += f_present;
            p_total += f_work;
            p_paint += f_paint;
            p_composite += f_comp;
            p_ui += f_ui;
            p_glui += f_glui;
            p_tail += f_tail;
            p_frames++; p_steps += simWorld().logic_ticks;
            if(f_work > p_worst) { p_worst = f_work; }
            if(f_work > perf_budget_ms) { p_over++; }
            p_draws += f_draws;
            if(idling) { p_idled++; }
            w_events += f_events; w_logic += f_logic; w_jobs += f_jobs;
            w_refresh += f_refresh; w_render += f_render; w_present += f_present;
            w_total += f_work;
            w_paint += f_paint; w_composite += f_comp; w_ui += f_ui;
            w_glui += f_glui; w_tail += f_tail;
            w_frames++; w_steps += simWorld().logic_ticks;
            if(f_work > w_worst) { w_worst = f_work; }
            if(f_work > perf_budget_ms) { w_over++; }
            w_draws += f_draws;
            if(idling) { w_idled++; }
            perf_roll();
        }
        simWorld().logic_ticks = 0;   // tick() re-arms it next frame

        /* --frame-cap: burn the rest of the frame budget. Without it the iteration
           spins at full speed whenever the swap isn't vsync-gated. used_ms is
           sampled AFTER SwapBuffers, so a blocking swap counts against the budget;
           while the window is hidden this sleep IS the pacer. */
        if (iter_cap_ms > 0) {
            const Uint32 used_ms = SDL_GetTicks() - iter_start_ms;
            if (used_ms < (Uint32)iter_cap_ms) {
                SDL_Delay(iter_cap_ms - used_ms);
            }
        }
    }

    /* --look-hist (#1506): a frame the run never reached is missing data, not a law
       that passed. Same shape as the NOTE this file already makes for scripted input
       events that never fired. */
    if(!look_frames.empty()) {
        printf("NOTE --look-hist never reached");
        for(const long long f : look_frames) { printf(" %lld", f); }
        printf(": the run stopped at frame %llu.\n", loop_frame);
    }

    /* --record (#662): the trace closes with the run. One file per RUN, not per
       flight: the recorder's identity lives on Game, and a run that goes back to
       the title and starts again keeps writing the same trace. fclose is what
       makes the file readable the moment the process exits. */
    if(simWorld().rec.f != nullptr) {
        std::fclose(simWorld().rec.f);
        simWorld().rec.f = nullptr;
        /* ring= is the OTHER sink (#972): printed so the two agree on camera. It
           legitimately trails rows when a load cleared the ring while the file
           stayed open (Game::clearEphemeralState). */
        printf("record: %ld rows, ring=%d -> %s\n", simWorld().rec.rows,
               game.rec.ring.count, simWorld().rec.path.c_str());
        fflush(stdout);
    }

    if(perf_on) { perf_summary(); }

    for(const HeldHeavy &h : pending) {
        if(!h.posted && h.body != nullptr) {
            printf("[heavy] NOTE %s's held root build never posted: the run ended at"
                   " t=%.2fs\n", h.name.c_str(), simWorld().time);
        }
    }

    // Stop the worker BEFORE the bodies it may still hold (a job captures a
    // TerrainBody* and may be sampling it off-thread). The vehicles die BEFORE
    // the bodies -- a Vehicle holds m_parent and its frame, both body-owned.
    game.jobs.abort();

    game.sweepRetired();
    for(Vehicle *v : simWorld().vehicles) { delete v; }
    simWorld().vehicles.clear();

    for(auto&& body : sys.bodies) { delete body; }

    // Shaders + textures + plume mesh are registry-owned (get_*): they outlive
    // this scope and must NOT be deleted here.
    delete postfx;   // owns its own per-effect shaders (unique programs)

    delete front_indicator;
    delete prograde_indicator;
    delete retrograde_indicator;
    delete radial_in_indicator;
    delete radial_out_indicator;
    delete normal_plus_indicator;
    delete normal_minus_indicator;
    delete burn_indicator;
    delete relvel_indicator;
    delete relvel_retro_indicator;
    delete air_prograde_indicator;
    delete air_retrograde_indicator;
    delete target_indicator;

    /* Main-owned render objects: the camera and the reference-circle / gizmo /
       ladder meshes. NOT registry-owned (get_*), so unlike the shaders/textures
       above they are ours to free; the GL context is still live (display scope). */
    delete game.ref_circle_xz;
    delete game.ref_circle_xy;
    delete game.ref_node_an;
    delete game.ref_node_dn;
    delete game.cam_gizmo_seg;
    delete game.ladder_sq;
    delete game.camera;

    game.audio.shutdown();

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplSDL3_Shutdown();
    ImGui::DestroyContext();

    return 0;
}

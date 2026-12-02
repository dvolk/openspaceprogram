// Open Space Program

#include <stdio.h>
#include <algorithm>
#include <cassert>
#include <cctype>
#include <charconv>   // from_chars (parseNumber: locale-independent number parsing)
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
#include "mesh.h"
#include "shader.h"
#include "camera.h"
#include "body.h"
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
#include "radialtest.h"
#include "docktest.h"
#include "aerosweep.h"
#include "buildings.h"
#include "game.h"
#include "events.h"
#include "tick.h"
#include "render.h"
#include "gameui.h"
#include "vab.h"
#include "save.h"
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

// The heavy phase (max_height + root terrain + shells): `sync` builds inline
// (solid from frame one), the rest defer to the worker. The star is always sync,
// at most two planets are.
void postHeavyPhase(System &sys, const std::vector<TerrainBody *> &sync,
                    JobRunner &jobs, Shader *atmosphereshader,
                    Shader *cloudshader, Shader *oceanshader,
                    Shader *ringshader, int cloudres) {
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
    {   // e2e anchor: the sync set is solid from frame one
        std::string names;
        for(TerrainBody *e : isSync) { if(!names.empty()) { names += ", "; }
            names += e->name; }
        printf("[heavy] sync: %s (%zu deferred)\n", names.c_str(),
               sys.bodies.size() - isSync.size());
        fflush(stdout);
    }
    for(TerrainBody *b : sys.bodies) {
        if(inSync(b)) {
            b->Finish(b->BuildRootGeoms(), atmosphereshader, cloudshader,
                      cloudres, oceanshader, ringshader, jobs);
        } else {
            const std::string label = std::string("Terrain (") + b->name + ")";
            // The worker body uses only `b` (BuildRootGeoms is pure); the rest
            // feed the main-thread continuation.
            jobs.post(label,
                [b, atmosphereshader, cloudshader, cloudres, oceanshader,
                 ringshader, &jobs]() -> std::function<void()> {
                auto r = b->BuildRootGeoms();   // worker: pure math
                return [b, r, atmosphereshader, cloudshader, cloudres,
                        oceanshader, ringshader, &jobs]() {
                    b->Finish(r, atmosphereshader, cloudshader, cloudres,
                              oceanshader, ringshader, jobs);
                };
            });
        }
    }
}

// A finite decimal with nothing left over: "15.4" yes; "", "15.4x", " 15", "1e999" no.
// from_chars rather than strtod because a command-line number is the same number in
// every locale (strtod follows LC_NUMERIC, so a de_DE player's "-33.25" is "not a
// number"), and because it refuses leading space and hex floats.
static bool parseNumber(const std::string &s, double &val) {
    double v = 0.0;
    const std::from_chars_result res = std::from_chars(s.data(), s.data() + s.size(), v);
    if(res.ec != std::errc() || res.ptr != s.data() + s.size() || !std::isfinite(v)) {
        return false;
    }
    val = v;
    return true;
}

/* Split "name,def,body,scenario" plus any number of OPTIONAL fields: either the old
   bare pad id (every e2e ARGS line and the README spell it that way, so it stays) or
   named k=v pairs -- site=, lat=, lon=, alt=. Named because with four optional things a
   positional fifth, sixth, ... field is a guessing game, and a typo like latt= has to
   refuse rather than become a pad id.
   lat/lon are degrees and place an AIR bed over that map point (SpawnPlace,
   vehicle.h): both or neither, lat in [-90, 90] like a world_buildings entry, lon any
   finite angle (it wraps). alt is METRES ABOVE MEAN SEA LEVEL -- the datum every log's
   alt_asl and every map's "atmosphere top" speak -- not a fraction, and it re-heights a
   circular bed wherever the scenario got its height from. Only its own sign is checked
   here: whether the bed and the body can take that height is answered where the body is
   known (build_start_vehicles), so that message can name the shell it must sit under.
   False + `err` naming what is wrong. */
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
            if(!parseNumber(val, num)) {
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
            // Metres, not a fraction: a fraction of WHAT (the shell? the air top?) is a
            // second law, and the one the bed already uses. Metres ASL is what the logs
            // and the maps print, so the number asked is the number to check the run
            // against. Above the air top is legal (a bed in vacuum is a question #816 is
            // about); below the datum is not -- the sea is not an altitude.
            if(got_alt) { err = at + "\"alt\" given twice"; return false; }
            if(!parseNumber(val, num)) {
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
            /* The bed's STATE (#1220, plus #1223's aoa=). Degrees and metres per second,
               like every other number here: a fraction of something would be a second
               law. What the BED can take (a pad bed, an ellipse bed) is refused where the
               scenario is known; only what the NUMBER means is refused here. speed= is a
               magnitude, so backwards is heading=/yaw=; pitch= is measured off the local
               horizon and aoa= off the flow, so past +-90 either one is a direction
               spelled in the wrong field. */
            bool &got = key == "speed" ? got_speed : key == "heading" ? got_hdg
                      : key == "pitch" ? got_pitch : key == "roll" ? got_roll
                      : key == "yaw" ? got_yaw : got_aoa;
            if(got) { err = at + '"' + key + "\" given twice"; return false; }
            if(!parseNumber(val, num)) {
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
            /* Where to STAND the bed (#1251), metres along the axes of the bed itself:
               ahead is along the velocity the bed gives the hull, up is its radial, side
               is cross(up, ahead) -- the way orbit slots already spread, so `side=20` puts
               this ship where slot 1 would have stood. Signed, because "behind" and "below"
               are things you want to ask for; the hull keeps the bed's velocity, so this
               moves the place, not the state (SpawnPlace::off_*_m, vehicle.h). Unbounded
               here: what a bed can carry is a question about the BODY, so every refusal --
               the pad and ellipse beds, and the stood-off radius against the datum, the
               relief, the rotating-frame shell, the SOI and the air a load-keyed bed needs
               -- is in build_start_vehicles, where the message can still reach the player. */
            bool &got = key == "ahead" ? got_ahead : key == "side" ? got_side : got_up;
            if(got) { err = at + '"' + key + "\" given twice"; return false; }
            if(!parseNumber(val, num)) {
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

/* Register the CLI headless hooks (cli.h). Only armed ones are registered;
   within a phase the registration order IS the firing order. Each act() runs
   at fire time, against that frame's state. These are observation dumps, not
   actions -- the actions are UI clicks now (see tests/test_hooks.cpp for the
   invariants the old action hooks used to smuggle). */
static void installHeadlessHooks(Game &game) {
    GameArgs &args = game.args;

    /* --atlas-dump: the System Atlas as text; reads the system, not the
       window, so it works from any scene. The e2e cover for the dossier
       (its rows are plain imgui Text, which --ui-list reaches only through
       uiText -- #601). */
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
       active hull when the editor holds nothing, so it works from any scene and
       needs no window open. Pre-scene like the others: a scripted case clicks a
       stage control at one time and dumps at a later one, and the parts vector
       is not reordered by a label edit, so there is no ordering to get wrong. */
    if(args.stage_dump_ms >= 0) {
        game.addHook(kHookPreScene, args.stage_dump_ms, nullptr,
                     [](Game &g) { dumpStageTree(g); });
    }
    /* --map-dump: the orbit map's plane basis per combo slot. Its phase is
       AFTER the state pass -- sc.refresh is what fills Game::hud.view, so
       dumping before it silently reports a plausible-but-wrong basis. Needs
       an active ship. */
    if(args.map_dump_ms >= 0) {
        game.addHook(kHookPostRefresh, args.map_dump_ms, nullptr,
                     [](Game &g) { dumpMapBasis(g); });
    }
}

/* --fleet-report: is anything in the fleet actually flyable? One pass over every
   shipped hull def -- the same files --startship and the VAB load -- scored with
   the same computeStaging the VAB's Staging window draws. Before this, answering
   "how many hulls can get off the pad?" meant flying each one with --ascent-log
   and eyeballing `accel` against `g`, which is how long it takes to notice that a
   content change stranded the fleet. The verdicts are the BOOK, not the flight:
   delta-v is vacuum and the "surface orbit" floor is the atlas's own number
   (gameui.cpp), which ignores drag and gravity loss -- so a hull can read solvent
   here and still sit on the pad. That gap is the useful part: the table says which
   hulls cannot even lift off, and what margin the rest are carrying. */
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
        /* The ORDER verdict, next to the cost verdict above (#1010). A hull reads
           solvent on paper and can still be authored so that half its presses do
           nothing, or with a decoupler that can never separate; this is the one
           place every shipped hull gets walked, so it is where that shows up
           without flying 32 of them. */
        std::vector<std::string> warns;
        validateStaging(build, warns);
        if(!warns.empty()) {
            flagged++;
            for(const std::string &w : warns) { printf("    %s\n", w.c_str()); }
        }

        /* And what numbering the STACK implies, next to what the author typed (#1012). On a
           copy: --fleet-report reads res/ships, it never rewrites one. This is the measure of
           whether autoStage's rule matches how hulls really get numbered -- a refusal is the
           report telling us the rule missed something about that shape, not that the hull is
           broken. */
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
            /* An applied plan should leave the checker nothing to say -- the labels come out
               contiguous, no cut lands on the floor, and a cut that would take everything was
               refused above. Counted on every hull the plan APPLIES to and printed even at
               zero, because "no hull broke it" and "it only ran on four hulls" are different
               claims, and the second one is the honest description of this fleet today. */
            std::vector<std::string> after;
            validateStaging(trial, after);
            faults += (int)after.size();
            for(const std::string &w : after) { printf("    auto-stage LEFT A FAULT: %s\n", w.c_str()); }
        }
        /* The same question with the chain ordering the cuts (#1031), asked only of the hulls
           that have links to answer it. Compared LABEL FOR LABEL rather than by change count: a
           relabelling that moves the same number of parts is exactly what a change count hides,
           and this line exists to make the switch's reach visible rather than merely printed.
           The fuel plan gets the checker as well -- it is the newer ordering rule, so it is the
           one likelier to leave a fault, and the plain plan above already gets asked. Reported
           as a difference rather than a second wall of rows: on this fleet the switch should be
           quiet, so a non-zero count is the finding. */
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
    /* The other question about the numbering, asked here because the fleet is the only big
       sample there is (#1012): would auto-staging change this hull, and if it refused, why.
       The last two numbers are the reach of the invariant rather than a verdict -- a plan
       that applies must leave the checker quiet, and only the hulls the plan applies to get
       asked. Printed even at zero, for the same reason as the line above. */
    printf("%d of %d hull(s) would change under auto-staging (%d label(s) move), %d number as "
           "authored, %d refuse; %d hull(s) applied, %d fault(s) left behind.\n",
           restaged, (int)hulls.size(), moved, planned - restaged, refused, planned, faults);
    /* Printed even when nothing differs: "%d hull(s) carry links" is the reach of the #1031
       switch, and a reader cannot tell a quiet switch from an unmeasured one without it. The
       fault count rides along because the fuel plan is a second ordering rule over the same
       ladders, and "it numbered them the same" is only reassuring if it also left them legal. */
    printf("%d hull(s) carry fuel links; Fuel link staging would number %d of them "
           "differently and leave %d fault(s) (#1031).\n", linkHulls, fuelDiff, fuelFaults);
    if(broken > 0) { printf("%d def(s) failed to load.\n", broken); }
    return 0;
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
    /* The two dials are validated with the SAVE side's verdict rather than a second
       opinion. CLI11's Range / NonNegativeNumber are comparisons, so they catch 1.5,
       -0.2 and inf but let NaN through, and a NaN dial is not cosmetic: rcsPlan's
       `Fmax <= 0.0` gate cannot see it, so the hull's RCS keys die without a word,
       and a save written under it prints `null` -- which the reader's is_number()
       gate drops, so one round trip quietly restores FULL authority. The loader
       already refuses this value (save.h spells why); refusing it at the door that
       lets it in keeps the two doors saying one sentence. */
    if(std::string why = refuseSavedRcsFrac(args.rcs_frac); !why.empty()) {
        printf("error: %s\n", why.c_str());
        return 1;
    }
    /* #1124's dial through the same door, and it needs its own verdict: CLI11's
       Range is the comparison described above, so NaN arrives here regardless and
       the attitude rows would read it as zero authority (the !(left > 0.0) guard)
       while every readout prints NaN. The sentence names POINTING, not thrust. */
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
    /* resdir resolves res/ from the executable's directory (resdir.h). SDL owns
       the pointer; the first path() call freezes the root, so this sits ahead of
       every asset load below -- including the part catalog's geometry
       fingerprints, which read the mesh FILES (shipdef.cpp, #456; #1182 hashes
       their corners, but it still has to open them). */
    resdir::setHint(SDL_GetBasePath());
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
    // GlyphExtraAdvanceX is letter tracking (map-label clearance is a separate
    // knob in gameui.cpp).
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

    /* get_shader registry owns these: compiled once, shared, never deleted */
    Shader *partsshader = get_shader("res/shaders/partsShader",
                                     { "position", "uv", "normal" },
                                     { "MVP", "Normal", "lightDirection", "shadow",
                                       "alpha", "tint", "flatLight" });

    // Specified once in shader.cpp: switchSystem needs the same programs, and
    // get_shader's FIRST registration wins -- a second copy could silently
    // disagree about uniform indices.
    const WorldShaders world = get_world_shaders();

    Shader *skyboxshader = get_shader("res/shaders/skyboxShader",
                                      { "position" },
                                      { "projectionview", "gain", "skybox" });
    /* The cubemap sampler unit is program state, so pin it once here instead of
       resolving the location every frame (a linked sampler defaults to 0, so this
       buys explicitness, not a fix). glUniform needs the program CURRENT: bind for
       the write and restore, or Mesa answers GL_INVALID_OPERATION (e2e 14-postfx
       catches it). */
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
                                    { "MVP", "color" });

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

    /* parts.json gives mass + behavior, the defs give stack order + offsets.
       Ships sharing a (body, scenario) get spaced apart; each pad ship stands
       on its named site, else the body's default. The catalog moves into the
       Game below: everything that mints a Part or a ship reads it there. A
       data bug is reported like the roster's and the systems' rather than
       allowed to reach std::terminate (#1120 gave this loader new refusals). */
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
    Game game(display, postfx, roster, sys, sun, home, args, sim_win_id);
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
       is skipped and the ships come back from the save, so "--load X --aero-sweep"
       ran a normal game instead: no [asweep] line, exit 0, which reads like a polar
       that failed to print. main.cpp notes this same shape for --ascent/--autopilot
       further down; here the sweep IS the whole run, so refuse it by name. */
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

    /* A body pin that does not resolve is a typo, not a game state, so it is a
       hard error like --surfmap-body already is (#72). Called
       where each branch's system is final -- after ensureSystemForSave on the
       load path, before pickTitleBody on the boot path -- so it never prints
       after the random-pick fallback it exists to prevent. pickTitleBody keeps
       that fallback: it also runs after a switch that drops the pinned body,
       where exiting is not an option. */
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
    Vehicle *&ship = game.ship;
    int &time_accel = game.time_accel;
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
    if(!args.load_name.empty()) {
        // --load: the saved ships replace the built ones, each in the world
        // state it was saved in (live or railed).
        //
        // A bare slot name resolves under the data dir's saves/ when the given
        // path has no save.json.
        std::string load_dir = args.load_name;
        if(!std::filesystem::exists(load_dir + "/save.json")) {
            /* A name that could not be a slot is said so rather than answered with
               "no save named '../../x' under saves/" (#269): find_slot refuses it,
               and the old wording implied the save might be there somewhere. A path
               that EXISTS is still used verbatim above -- that is what --load's
               help has always promised, and where the e2e fixtures live. */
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
            postHeavyPhase(sys, sync, game.jobs, world.atmosphere, world.cloud,
                           world.ocean, world.ring, args.cloud_mesh);
        }
        try {
            load_game(game, load_dir);
        } catch(const std::exception &e) {
            printf("Load failed: %s\n", e.what());
            return 1;
        }
        first = game.ship;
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
        postHeavyPhase(sys, sync, game.jobs, world.atmosphere, world.cloud,
                       world.ocean, world.ring, args.cloud_mesh);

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
        /* --autopilot: engage a slew mode (test hook for the Autopilot toggles).
           It engages through Command, the same door a click or Z/B uses, so it gets
           the same latch semantics rather than a private spelling (#424). The ship
           is fresh, so a toggle engages. */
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
           RCS translation limit sets it. Stored as a fraction of what this ring
           can contribute ALONG the asked direction (#1119), so there is no
           hull-wide newton figure to print; the printf spells the unit so a case
           can pin what it asked for. */
        if(args.rcs_frac != 1.0 && first != nullptr) {
            first->rcs_thrust_frac = args.rcs_frac;
            printf("RCS: translation limited to %.0f%% of what the ring can do that way\n",
                   args.rcs_frac * 100.0);
        }
        /* --rcs-att-frac: #1124's second dial, named the way the Systems slider and the
           flag name it so one handle has one spelling in the player's ear. The referent
           is the LEFTOVER, not the ring -- the keys spend first (#595's priority) -- and
           it is per-axis torque rather than one hull-wide figure, so the printf says
           which of the two doors it closed and what sits underneath it. */
        if(args.rcs_att_frac != 1.0 && first != nullptr) {
            first->rcs_attitude_frac = args.rcs_att_frac;
            printf("RCS: attitude limited to %.0f%% of what the ring leaves after the keys\n",
                   args.rcs_att_frac * 100.0);
        }

        /* --ascent: arm the ascent autopilot on the active ship. Parsed by hand
           rather than through CLI11's numeric machinery because "100e3,45" is a
           mission description, and a typo should name the field it tripped on.
           ALT is the ask for BOTH apsides (a circular orbit at that altitude);
           INC is optional and sets the launch heading, not a plane change.
           It fills the same fields the Guidance window edits and arms through
           the same Game::armAscent, so a Go click and this flag cannot become
           two different missions (#612) -- and an e2e case can arm through the
           window instead of the flag. */
        if(!args.ascent.empty() && first != nullptr) {
            const std::string &as = args.ascent;
            const size_t comma = as.find(',');
            const bool inc_given = comma != std::string::npos;
            double alt = 0.0, inc = 0.0;
            try {
                alt = std::stod(comma == std::string::npos ? as : as.substr(0, comma));
                if(inc_given) { inc = std::stod(as.substr(comma + 1)); }
            } catch(const std::exception &) {
                throw std::runtime_error("--ascent wants ALTITUDE[,INCLINATION] in metres "
                                         "and degrees, got \"" + as + "\"");
            }
            if(!(alt > 0.0)) {
                throw std::runtime_error("--ascent altitude must be above the datum, got "
                                         + std::to_string(alt) + " m");
            }
            if(inc_given && !(inc >= 0.0 && inc <= 180.0)) {
                throw std::runtime_error("--ascent inclination is 0..180 deg, got "
                                         + std::to_string(inc));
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
               schedule the hull flies now quote one sky. A deck launch reads what is
               ABOVE the deck -- Venus's cloud platform says 60 km / 5300 kg/m^2, not
               the 116 km / 1.04e6 of the whole body (#962). */
            const AirFacts air = game.ascent ? game.ascent->airFacts() : AirFacts();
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
        /* The whole block above -- the start ships, --autopilot, --ascent and the
           two RCS dials plus the SAS ceiling -- only runs for a freshly built world,
           because a load owns the ships, their state and the saved ask. That is right,
           but it is invisible: "--load X --ascent Y" reads like a way to replay a saved
           approach at a different altitude and used to do nothing at all, quietly,
           exit 0. Same for --sas-rate/--rcs-frac/--rcs-att-frac: the hull a load brings
           back already carries its own dials (save.h), and overwriting them from the
           command line would make a save and a flag two answers to one question. */
        printf("[cli] --ascent/--autopilot/--sas-rate/--rcs-frac/--rcs-att-frac ignored:"
               " --load owns the ships, their dials and the ask\n");
    }

    Mesh *engine_plume_mesh = get_mesh("res/meshes/engine_plume.obj");
    Texture *engine_plume_texture = get_texture("res/textures/engine_plume.png");

    Shader *billboardshader = get_shader("res/shaders/billboardshader",
                                         { "position", "texcoord", "normal" },
                                         { "MVP", "color_uniform" });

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

    // Marker hues: one per direction family, so the ring around the ship reads by
    // colour. billboardshader.fs tints with this uniform and ignores the texture
    // RGB, so the colour lives here, not in the PNGs. Prograde takes the orbit
    // map's green (col_ship) so world and map agree.
    const glm::vec4 front_color       = glm::vec4(1.00f, 1.00f, 1.00f, 1.0f);
    const glm::vec4 prograde_color    = glm::vec4(0.20f, 0.80f, 0.40f, 1.0f);
    const glm::vec4 retrograde_color  = glm::vec4(1.00f, 0.25f, 0.25f, 1.0f);
    const glm::vec4 radial_color      = glm::vec4(0.75f, 0.35f, 1.00f, 1.0f);
    const glm::vec4 normal_color      = glm::vec4(0.30f, 0.55f, 1.00f, 1.0f);
    // The target's green, one constant for the billboard and the HSI card's place mark
    // (#1286, constants.h). The art is the third spelling: #55ee55 is authored into
    // target_icon.png and the shader throws that colour away, so the two move together by hand
    // if the art ever changes. It is not prograde_color on purpose: a green square sitting on a
    // green diamond is a legibility problem, and this is lighter and a ring rather than a
    // direction.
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
    /* Air-relative prograde/retrograde (#498). Same diamond/X glyph as the conic
       pair -- it IS the same kind of direction, just measured against the air
       instead of the conic -- and a distinct hue, because in an atmosphere the two
       pairs point different ways and a player has to be able to tell which of the
       two progrades they are flying at. Not amber (that is the transfer burn) and
       not cyan (relative velocity). */
    const glm::vec4 aircolor = glm::vec4(0.95f, 0.88f, 0.35f, 1.0f);
    Billboard *air_prograde_indicator =
        mk_billboard(billboardshader, prograde_indicator_texture, 1.0, 1.0, aircolor);
    Billboard *air_retrograde_indicator =
        mk_billboard(billboardshader, retrograde_indicator_texture, 1.0, 1.0, aircolor);
    /* #1145: the selected transfer target's own mark -- its square icon (#1157),
       1.0 x 1.0 like the rest, so the mark's screen size comes from Draw's 10 m
       sphere and not from the art. */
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
    // Orbit-camera targets. Seeded BEFORE the --vab / --free-cam framing below
    // so that framing stays the last word. Boot seeds the list exactly once, as
    // [ship?] + the current bodies. A --load boot from a DIFFERENT system has
    // already run switchSystem, which clears and rebuilds the list from the NEW
    // bodies (game.cpp:1028) -- Game::sys is a reference to main's `sys`, which
    // that switch reassigns -- so appending without clearing put every body in
    // twice and doubled every focusBody index (#298).
    game.focusTargets.clear();
    if(game.ship != nullptr) {
        game.focusTargets.push_back({ "ship", nullptr });
    }
    for (TerrainBody *b : sys.bodies) {
        game.focusTargets.push_back({ b->name.c_str(), b });
    }
    /* The list is [ship?] + the current bodies, exactly once. Worth a line: a
       doubled list shows up only as a doubled focusBody index (#298) -- the
       G-cycle that once walked these names and could mask it is gone (#1079). */
    printf("[cam] focus: %zu targets (%d body/bodies)\n",
           game.focusTargets.size(), (int)sys.bodies.size());
    fflush(stdout);
    if(ship == nullptr && args.load_name.empty()) {
        /* No vessel and no loaded game: the floor scene is the TITLE screen.
           Decided before the --vab entry below so an editor opened with nothing
           to fly sits on [title, vab]. The stack is seeded as the Title, so
           this is the one boot branch that logs no transition -- the print is
           its anchor. */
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

    /* --surfmap-map: pin which PICTURE the map draws (#745). Resolved against the table in
       surfmap.h rather than a list typed here, so the combo's names and the CLI's names stay
       one spelling (#636); a miss is a hard error naming what it took, like --surfmap-body
       (#72). The level comes from the type's own default, so the CLI cannot leave the map
       holding a level its picture does not offer. */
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

    /* --atlas-hide (#1334): the same four Show: checkboxes the Atlas window draws, set
       from the command line, so a case can pin a filtered atlas without scripting five
       clicks. An unknown word is a hard error naming what it took (#72's rule): a flag
       that silently hid nothing would answer a different question than the one asked. */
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
    }

    int screenshot_count = 0;
    SDL_SetWindowRelativeMouseMode(display.get_display(), false);

    // kRailsWarp: see game.h. A load starts paused (load_game sets 0); an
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
        game.driveBuildingPoses();
        game.gateBuildingColliders();
        for(auto *s : game.vehicles) { s->switchFrames(game.time); }
        bool all_eligible = true;
        for(auto *s : game.vehicles) {
            if(!s->canRail()) {
                /* railRefusalReason, not a hardcoded atmosphere: a save can load
                   with a kerbal gripping a ladder, and a suit on a hatch is not
                   "in the atmosphere" (#1162). */
                printf("Rails warp refused at start: '%s' %s; "
                       "clamping time accel to 10\n", s->displayName().c_str(),
                       game.railRefusalReason(s));
                all_eligible = false;
                break;
            }
        }
        if(all_eligible) {
            for(auto *s : game.vehicles) { s->goOnRails(); }
        } else {
            time_accel = 10;
        }
    }
    cam_speed = 1;

    // Game owns the transfer planner: it holds sim-clock state, so the clock
    // hook can invalidate it.

    /* Reference overlays, all radius 1000 in the render frame's units and drawn
       with the line shader (render.cpp): XZ (normal +Y, equatorial) and XY
       (normal +Z, meridian) for the render frame's own planes, plus two ticks at
       the XY ring's +/-X. The XY ring and the ticks are also the orbital-plane
       overlay's ring and node markers, which rotate them by a basis built from
       the orbit normal -- so the XY ring's normal (+Z) is the axis the basis maps
       onto the plane normal. The markers are ticks, not a diameter: a line
       through the ring's centre points AT the camera (the rings are camera-
       centred), so it projects to a point.
       Two tick meshes, not one, because the overlay pins its basis to the node
       line: +X is the ASCENDING side, -X the descending one, and the orbit map
       colors those two green and red -- so the overlay says the same thing in
       the same colors. */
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

    /* #1146: a 1 m square in its own XY plane, drawn GL_LINE_LOOP. The docking approach
       ladder is this mesh scaled to the rung edge and placed by the port's own basis, and
       #1345's runway approach gates are the same mesh scaled wide and tall by the gate step.
       Ten squares either way cost no per-square buffers -- the same shape as the gizmo
       segment above. */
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

    /* --frame-cap: budget per loop iteration (0 = uncapped). In the wall-clock
       mode the logic tick runs off its own accumulator, so this bounds the drawing
       only. Under --sim-steps each frame owes a fixed tick count -- one at warp 1,
       --time-accel off rails above it (#1269) -- so the frame rate IS the sim's
       rate: the 60 fps default would spread 840 frames over
       14 real seconds, and the idle throttle's 100 ms budget spread that same run
       over 85 s (measured). So a scripted run is uncapped unless it asked for a
       rate -- if a case names --frame-cap, the slow frames are part of what it is
       measuring. */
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
        printf("paint: off (--no-paint: no 3D pass; a screenshot frame "
               "paints anyway)\n");
    }
    printf("logic tick: %.0f Hz (%.1f ms)\n",
           args.physics_hz, 1000.0 / args.physics_hz);
    /* A run that asked for a finer substep has to say what it actually got: the
       floor of 3 substeps and the kMaxSubSteps clamp both bite at the extremes, and
       a log that cannot name its own step is useless for the #1266 comparisons. */
    if(args.max_sub_step != 0.0 && time_accel > 0) {
        /* Which step this rung actually ticks: off rails one logic tick is
           1/physics_hz of sim at any --time-accel (#1269), on rails it carries
           the whole hop. A cap below step/3 cannot be granted -- the floor of 3
           substeps wins -- so the line names the number the run really ran on. */
        const bool onRails = (time_accel >= kRailsWarp);
        const double step = onRails ? (double)time_accel / args.physics_hz
                                    : 1.0 / args.physics_hz;
        const int n = substepCount(step, args.max_sub_step);
        printf("substep cap: %.4f ms -> %d per tick, %.3f ms each (tick %.1f ms%s)\n",
               args.max_sub_step * 1000.0, n, 1000.0 * step / n, step * 1000.0,
               onRails ? ", on rails" : "");
    }

    /* Scripted schedules are polled at the top of the frame, BEFORE that frame's
       ticks, so the last thing a run can act on is an event due at the clock of
       its (N-1)th frame. A press scheduled past that is a silent no-op -- the case
       runs the full budget, the press never lands, and the difference looks like
       physics. Name it at boot instead. */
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
       purpose -- a cull inside the release radius is a real configuration, and the
       939 cases run one deliberately (5 km cull against a 10 km release, where a
       spent stage is cut loose rather than parked) -- so it is not refused. But it
       is easy to reach by accident, and then an airborne hull is deleted before the
       proximity pass ever had a chance to park it, which makes the hysteresis that
       makes proximity behave invisible. Name the consequence instead of blocking it. */
    if(args.cull_radius > 0.0 && args.cull_radius < args.prox_fly_off) {
        printf("NOTE: --cull-radius %.0f m is inside --prox-fly-off %.0f m, so an "
               "airborne hull the sim cannot park is cut loose before the proximity "
               "pass could ever release one. Fine if that is the point (a spent "
               "stage); otherwise raise --cull-radius.\n",
               args.cull_radius, args.prox_fly_off);
        fflush(stdout);
    }

    /* --idle-fps: while the window is occluded or minimized the loop idles
       instead of drawing into a swap that goes nowhere. Throttled, NOT skipped:
       the 3D pass is not only pixels -- sc.refresh re-poses the camera and runs
       the terrain LOD that owns the ground's collision bodies, so dropping a draw
       would change the simulation. #212 split that state from the paint so a
       later gate CAN drop pixels; --idle-fps does not use it. In the wall-clock
       mode the logic tick is untouched by this, so a minimized window still warps
       at full rate; only one-shot presses quantise to the idle interval.
       Floor: tick.cpp's spiral-of-death clamp takes at most 10 frames' worth of
       tick debt, so an idle frame slower than 10/dt silently loses sim time --
       hence the physics_hz/8 floor. This bounds IDLE_MS only: a --frame-cap
       slower than physics_hz/10 loses sim time hidden or not.
       Off under --sim-steps UNLESS THE CASE ASKS: there the frame budget only
       sets how fast the scripted frames go (each frame owes its tick count --
       one at warp 1, --time-accel off rails above it (#1269) -- and the frame
       count, not the clock, bounds the run), so the default idle
       100 ms budget would quietly run a case 6x slower for no benefit. A case that
       names --idle-fps wants the idle path itself under test (--force-occluded is
       its headless cover), so it gets it: the run just takes longer, never fewer
       ticks. */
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
    /* #676: the window a [perf] row reports. Run WALL seconds, not the log
       clock: a perf row is a frame reading, so the window it averages has to be
       measured on the same clock as what it averages. That makes these rows the
       one log family whose cadence deliberately follows the frame rate even
       under --sim-steps (game.h lists the pinn-able families; this is not one),
       which is why what an e2e case asserts is the SHAPE of a row -- phases
       summing to the frame, which holds on any machine -- and never a budget. */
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
    /* render's halves, summary only (#666): a scripted frame is ~95% render, so
       "the draw is expensive" is only actionable if it says WHICH draw. Paint =
       the 3D pass into the MSAA scene target; composite = postfx resolving it to
       the window; ui = the imgui widget pass (CPU: submission + ImDrawData);
       imgui-gl = uploading and drawing that; tail = shot handling and the rest.
       They sum to render. */
    std::chrono::steady_clock::time_point pf_paint0{}, pf_paint1{}, pf_comp{},
                                        pf_ui{}, pf_glui{};
    double p_paint = 0.0, p_composite = 0.0, p_ui = 0.0, p_glui = 0.0,
           p_tail = 0.0;
    /* Frame-cost SPREAD and draw-call count. A mean hides the one 40 ms frame
       the player actually felt, so each window also carries its worst frame and
       how many frames went over budget. The budget is the --frame-cap period
       when capped, else the logic tick: off-rails the sim wants one tick per
       frame, so a frame slower than 1/dt is where catch-up (and #402's dropped
       sim time) starts. `draws` is mesh-level GL draw calls per frame -- the
       number that scales with part count and with the terrain patch tree
       (mesh.h::take_mesh_draws). */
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
       the window, and the window's own extent is in the row (`win=`) because a
       wall-gated row does not get equal-length windows when the frame rate
       moves. Phases sum to `work` by construction -- the marks are contiguous --
       and render's five halves sum to `render`, which is the whole point of
       printing them: on a scripted frame render is nearly the frame, so "the
       draw is expensive" is only actionable if it says WHICH draw. `work`
       EXCLUDES the --frame-cap sleep, same law as the exit summary. */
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
        /* render is one phase, and on a scripted run it is nearly the whole
           frame (#666), so the summary breaks it down: which draw to go after.
           "tail" is the render interval minus the four named ones (imgui
           NewFrame, glError checks, the screenshot block). Read it as where GL
           BLOCKED, not what each pass costs: command submission is async, so
           the 3D pass is often charged to the imgui upload that follows it.
           Measured: a flight frame reports paint 0.22 ms and imgui-gl 2.50 ms,
           while --no-paint takes the whole render phase from 2.90 ms to
           0.079 ms. */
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
    while (running == true) {
        const Uint32 iter_start_ms = SDL_GetTicks();
        pf_iter = std::chrono::steady_clock::now();

        /* Free the vehicles retired since the last frame (#297). One point per
           frame, before anything reads the world: a Vehicle* captured anywhere
           in the previous frame -- an imgui row, a planner target, the
           successor ui_remove_vehicle picked before erasing -- stays valid until that
           frame ends, and nothing here can reach one that is already gone. */
        game.sweepRetired();
        /* World changes the UI queued while it drew (load / new game / quit to
           title) run here, not inside the widget that was clicked: a teardown
           deletes Vehicles immediately, so one run mid-draw frees what every
           later widget in that frame borrows (#304). */
        game.runWorldOps();

        /* Read visibility from the window flags every frame rather than latching
           SDL_EVENT_WINDOW_OCCLUDED / _MINIMIZED: a window that starts behind
           others is occluded from frame one, and a missed event cannot wedge the
           loop in either state. --force-occluded is the headless stand-in (a
           compositor never occludes an offscreen window). */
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
                       time and gets less whenever frames run slower than the
                       catch-up cap allows -- by a factor that depends on this
                       machine and on whatever else is running on it (measured: 99%
                       delivered alone, 61% under xvfb, and worse again with eight
                       such runs sharing a box). Without this line the run reports a
                       plausible wall timeout and the reader multiplies it out in
                       their head, so a case that pins "sim seconds" measures a
                       flight that never happened. */
                    printf("  the sim advanced %.1f s in %.1f s of wall clock.\n",
                           game.sim_seconds_ran, elapsed_s);
                    if(game.sim_seconds_dropped > 0.5) {
                        printf("  WARNING: the %d-frame catch-up cap (%.0f ms/frame at "
                               "%.0f Hz) discarded another %.1f s of sim time, so this "
                               "run fell short of its --timeout x --time-accel. Pin frames "
                               "with --sim-steps if the case measures sim seconds (#402).\n",
                               kMaxCatchUpFrames, 1000.0 * kMaxCatchUpFrames * game.dt,
                               1.0 / game.dt, game.sim_seconds_dropped);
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
        pf_a = std::chrono::steady_clock::now();

        /*
          LOGIC
        */
        // The fixed-timestep loop lives in tick.cpp.
        /* Headless hooks first, then the LIVE scene's per-frame step. The
           bodies + registration order are in installHeadlessHooks. */
        game.fireHooks(kHookPreScene);
        {
            const SceneDef &sc = curScene(game);
            sc.update(game);
        }
        /* Post-update hooks (none today; the phase stays for a future one). */
        game.fireHooks(kHookPostUpdate);
        pf_b = std::chrono::steady_clock::now();

        /* Run the finished jobs' continuations BEFORE the UI reads the state
           they wrote. --hold-jobs (test hook, #748) skips this inside its span: the
           worker still runs the sweep and its result waits in the runner, so the
           window keeps drawing the PREVIOUS picture while the state already describes
           the new request. That ~100 ms gap is where a half-updated readout lives --
           #745 fixed one (a body pick quoting the new body's authored number over the
           old body's pixels) and no case could sit inside it. The span counts on the
           schedule clock the --ui-* hooks use, so one case can name both. */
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

          Two halves (#212): the state pass (sc.refresh) and the paint pass
          (sc.paint). The state pass is unconditional and issues no draw calls
          (though the LOD does delete GL buffers): it re-poses the camera, runs
          the terrain LOD that owns the ground's Bullet collision bodies, and
          fills the g.hud.view snapshot the UI reads. Every scene runs it (the VAB
          without the LOD).
          Two scenes opt out of the paint (tracking, research: noPaint) because
          the map covers the world. That makes F12 wrong in them already:
          display.SaveScreenshot glReadPixels'es the back buffer, and the only
          thing in it is the clear colour plus imgui. A paint gate must force a
          paint when screenshot_requested is set.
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

            /* --no-paint (#666): the 3D half only, and only when nothing is
               going to photograph it. The state pass above still ran (camera
               re-pose, terrain LOD and its collision bodies, g.hud.view) and
               the imgui pass below still runs, so the tick, the world and every
               --ui-* / --pick-at tool behave exactly as painted -- only the
               pixels go away. A shot forces the paint, which is the caveat the
               noPaint scenes already carry (see above). */
            const bool paint = !args.no_paint || screenshot_requested;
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
                   frame cost to DRAW. Everything else the phases time is
                   submission: the driver queues the work and the CPU runs on, so
                   the GPU's own cost surfaces nowhere in the rows -- on a real
                   window it lands in the frame cap's sleep, offscreen it does not
                   even do that (--vsync 0 measures the same fps as vsync 1). The
                   serialising wait costs frame rate; that is the flag's price, not
                   a bug. */
                if(args.perf_gpu) { glFinish(); }
                pf_paint1 = std::chrono::steady_clock::now();
                // Always covers the window: the effect chain, or a copy of the
                // scene when no effect is on.
                postfx->Composite(display.sceneTexture());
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
                   from a dead key. The toast never lands in a shot -- a
                   screenshot frame draws no toasts, so a burst of shots cannot
                   photograph the previous one's message. The encode runs on a
                   worker thread, so the toast reports the outcome here, a
                   frame or two later (see PollScreenshot below). The number is
                   spent on the request: a queued name must not be handed out
                   again while its encode is still in flight. */
                screenshot_count++;
                if(!display.SaveScreenshot(fname)) {
                    game.toast("Screenshot failed");
                }
                screenshot_requested = false;
            }

            // An encode finished since the last frame (renderer worker thread).
            switch(display.PollScreenshot()) {
                case Renderer::ShotState::Saved:  game.toast("Screenshot saved"); break;
                case Renderer::ShotState::Failed: game.toast("Screenshot failed"); break;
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
            p_frames++; p_steps += game.logic_ticks;
            if(f_work > p_worst) { p_worst = f_work; }
            if(f_work > perf_budget_ms) { p_over++; }
            p_draws += f_draws;
            if(idling) { p_idled++; }
            w_events += f_events; w_logic += f_logic; w_jobs += f_jobs;
            w_refresh += f_refresh; w_render += f_render; w_present += f_present;
            w_total += f_work;
            w_paint += f_paint; w_composite += f_comp; w_ui += f_ui;
            w_glui += f_glui; w_tail += f_tail;
            w_frames++; w_steps += game.logic_ticks;
            if(f_work > w_worst) { w_worst = f_work; }
            if(f_work > perf_budget_ms) { w_over++; }
            w_draws += f_draws;
            if(idling) { w_idled++; }
            perf_roll();
        }
        game.logic_ticks = 0;   // tick() re-arms it next frame

        /* --frame-cap: burn the rest of the frame budget. Without it the iteration
           spins at full speed whenever the swap isn't vsync-gated -- the offscreen
           EGL path reports swap interval 1 and then never waits.
           used_ms is sampled AFTER SwapBuffers, so a blocking swap already counts
           against the budget. A cap BELOW a faster panel's retrace grid cannot be
           met by sleeping -- that needs a swap interval > 1 (--vsync N). While the
           window is hidden this sleep IS the pacer. */
        if (iter_cap_ms > 0) {
            const Uint32 used_ms = SDL_GetTicks() - iter_start_ms;
            if (used_ms < (Uint32)iter_cap_ms) {
                SDL_Delay(iter_cap_ms - used_ms);
            }
        }
    }

    /* --record (#662): the trace closes with the run. One file per RUN, not per
       flight: the recorder's identity lives on Game (staging and #297's retired
       halves would otherwise cut a file mid-flight), and a run that goes back to
       the title and starts again keeps writing the same trace. The row count is
       the run's own report of what it captured, and fclose is what makes the file
       readable the moment the process exits. */
    if(game.rec.f != nullptr) {
        std::fclose(game.rec.f);
        game.rec.f = nullptr;
        /* ring= is the OTHER sink (#972): the history buffer the Recorder window
           reads, printed here so the two agree on camera. Same gate, one sample,
           so an equal count is the cheap witness that a plot did not grow its own
           sampling path. It legitimately trails rows when a load cleared the ring
           while the file stayed open (Game::clearEphemeralState). */
        printf("record: %ld rows, ring=%d -> %s\n", game.rec.rows,
               game.rec.ring.count, game.rec.path.c_str());
        fflush(stdout);
    }

    if(perf_on) { perf_summary(); }

    // Stop the worker BEFORE the bodies it may still hold (a job captures a
    // TerrainBody* and may be sampling it off-thread). Pads are owned by the
    // bodies (TerrainBody::pads), freed below; the vehicles are owned by
    // Game::vehicles and must die BEFORE the bodies -- a Vehicle holds
    // m_parent and its frame, both owned by the body. resetToTitle /
    // switchSystem already ran resetWorld, which empties the list, so this is
    // a no-op on those paths.
    game.jobs.abort();

    game.sweepRetired();
    for(Vehicle *v : game.vehicles) { delete v; }
    game.vehicles.clear();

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

    game.audio.shutdown();

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplSDL3_Shutdown();
    ImGui::DestroyContext();

    return 0;
}

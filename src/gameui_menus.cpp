// gameui_menus.cpp -- the menu shell and the career-front screens.
// Split out of gameui.cpp (#1464): the shared menu shell every floor scene uses,
// the title/space-centre navigation, New Game, the flight summary, the README and
// the Save/Load sheet. All of it is buttons over Game's state; none of it draws
// the world.

#include "gameui.h"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <sstream>
#include <string>
#include <system_error>
#include <vector>

#include "calendar.h"     // CalTime in the flight summary's clock rows
#include "cli.h"          // GameArgs: which save the boot asked for
#include "datadir.h"      // the saves/ directory's location
#include "flightlog.h"    // the summary's mission-journal rows
#include "fmt.h"          // lowerCase: the Save/Load filter matches ASCII
#include "game.h"         // g.* everywhere: gameui.h only names Game, so this TU asks.
#include "gameui_share.h" // kStationRgba and the site row labels (#1464)
#include "impact.h"       // the two thresholds this sheet quotes rather than restates (#1553)
#include "resdir.h"       // resdir::path
#include "save.h"         // save_game / load_game / list_saves / delete_save
#include "scene.h"        // SceneId, SceneFrame, Backdrop
#include "science.h"      // the New Game sheet's science-start rows
#include "system.h"       // list_systems
#include "terrain.h"      // TerrainBody: the body a save slot names
#include "uiinput.h"      // uiCombo: a Combo --ui-click can otherwise not name (#251)
#include "uiwins.h"       // drawWin / the window ids
#include "vab.h"          // the editor ops the menu hands off to
#include "version.h"      // VERSION, printed under the title

#include "../middleware/imgui/imgui.h"
#include "../middleware/imgui/imgui_internal.h"

/* The main menu: one shared shell for every scene. Items are fixed-width buttons: the
   window is AlwaysAutoResize and imgui measures from the PREVIOUS frame's content, so
   a hand-centered Text item feeds back into the measurement.
   `isRoot` scenes force the menu open every frame -- TAB, "Reset windows" or a stray
   SetOpen must not leave a scene with no UI. */
static void drawMenuWindow(Game &g, Win win, bool isRoot, const char *heading,
                           void (*nav)(Game &, float),
                           void (*navBottom)(Game &, float) = nullptr,
                           TerrainBody *backdrop = nullptr) {
    if(isRoot) { setWinOpen(win, true); }
    drawWin(g, win, [&] {
        bool &running = g.running;
        // One width for the whole column: the widest label (the title, in the bigger font)
        // plus frame padding.
        ImGui::PushFont(g.bigger);
        const float bw = ImMax(240.0f,
                               ImGui::CalcTextSize("Open Space Program").x
                               + ImGui::GetStyle().FramePadding.x * 2.0f);
        ImGui::PopFont();
        // Alpha-0 button colors: reads as plain text but keeps the button's stable layout.
        const ImVec4 invisible = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
        auto text_button = [&](const char *label) {
            ImGui::PushStyleColor(ImGuiCol_Button, invisible);
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, invisible);
            ImGui::PushStyleColor(ImGuiCol_ButtonActive, invisible);
            ImGui::Button(label, ImVec2(bw, 0.0f));
            ImGui::PopStyleColor(3);
        };
        ImGui::PushFont(g.bigger);
        text_button(heading);
        if(nav) { nav(g, bw); }
        if(ImGui::Button("Save/Load", ImVec2(bw, 0.0f))) {
            setWinOpen(W_SaveLoad, !winOpen(W_SaveLoad));
        }
        if(ImGui::Button("Settings", ImVec2(bw, 0.0f))) {
            setWinOpen(W_Settings, !winOpen(W_Settings));
        }
        if(ImGui::Button("Controls", ImVec2(bw, 0.0f))) {
            setWinOpen(W_Controls, !winOpen(W_Controls));
        }
        // The scene's exits (hub: "Return to title"), just above the app's own.
        if(navBottom) { navBottom(g, bw); }
        /* Quitting discards everything since the last manual save (no autosave, no
           save-on-quit), so a live game is asked first; the title screen keeps one click. */
        if(ImGui::Button("Quit game", ImVec2(bw, 0.0f))) {
            if(!gameRunning(g)) {
                running = false;
            } else {
                g.ask("Quit the game?\n\nEverything since your last save is lost.",
                      {"Quit", "Stay"},
                      [&g](int choice) {
                    if(choice == 0) { g.running = false; }
                });
            }
        }
        ImGui::PopFont();
        // The build's git version (src/version.h, `make version`), grayed as a footer.
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.55f, 0.55f, 0.55f, 1.0f));
        text_button(VERSION);
        /* #1300: WHICH world the backdrop is a picture OF -- the name of the BODY,
           not a readout of the camera's live angle. */
        if(backdrop != nullptr) {
            char where[128];
            const int wn = snprintf(where, sizeof where, "(%s)", backdrop->name.c_str());
            // A cut name would print a body that is not in the system at all. Names are short
            // today; a system file is player-authored, so the bound is asserted, not assumed.
            assert(wn > 0 && wn < (int)sizeof where);
            text_button(where);
        }
        ImGui::PopStyleColor();
    });
}

/* The per-scene nav blocks. Each closes its own menu before the transition it starts. */
static void navTitle(Game &g, float bw) {
    /* "last" = newest save by WRITE time, not newest game dir (save.h:latestSave).
       Cached as a path, never a pointer: the slot can be deleted between frames. */
    static const double kRescanSec = 1.0;
    static double nextRescan = 0.0;
    static std::string last;
    if(ImGui::GetTime() >= nextRescan) {
        nextRescan = ImGui::GetTime() + kRescanSec;
        last = latestSave(datadir::saves());
    }
    // Above "New Game": resuming beats starting over when there is a save.
    if(!last.empty() && ImGui::Button("Load last save", ImVec2(bw, 0.0f))) {
        const size_t slash = last.find('/');   // latestSave: "<game>/<slot>"
        const std::string gameLabel = gameDisplayName(last.substr(0, slash));
        const std::string slot = last.substr(slash + 1);
        /* Deferred: the load tears the fleet down immediately, and this window is
           Root -- later widgets this frame would read the new world under a click
           that has not finished drawing (#304). Slot captured, not re-looked-up. */
        const std::string dir = datadir::saves() + "/" + last;
        g.requestWorldOp([&g, dir, gameLabel, slot] {
            if(g.loadFrom(dir)) {
                g.toast("Loaded %s / %s", gameLabel.c_str(), slot.c_str());
            }
        });
    }
    // Opens the New Game setup sheet (system + difficulty), not an immediate start.
    if(ImGui::Button("New Game", ImVec2(bw, 0.0f))) {
        setWinOpen(W_NewGame, true);
    }
    if(ImGui::Button("Readme", ImVec2(bw, 0.0f))) {
        setWinOpen(W_Readme, !winOpen(W_Readme));
    }
}
static void navSpaceCenter(Game &g, float bw) {
    if(ImGui::Button("VAB", ImVec2(bw, 0.0f))) {
        setWinOpen(W_SpaceCenterMenu, false);
        vabOpen(g);
    }
    // Open even with no ship yet (a new game before the first launch).
    if(ImGui::Button("Tracking Station", ImVec2(bw, 0.0f))) {
        setWinOpen(W_SpaceCenterMenu, false);
        pushScene(g, SceneId::TrackingStation);
    }
    // The Research Lab: archive of recovered experiments, another excursion.
    if(ImGui::Button("Research Lab", ImVec2(bw, 0.0f))) {
        setWinOpen(W_SpaceCenterMenu, false);
        pushScene(g, SceneId::ResearchLab);
    }
    // The Staff Lounge: the roster, and where everyone is, another excursion.
    if(ImGui::Button("Staff Lounge", ImVec2(bw, 0.0f))) {
        setWinOpen(W_SpaceCenterMenu, false);
        pushScene(g, SceneId::StaffLounge);
    }
    // Offered only when the hub sits ON TOP of a live flight; when the hub IS the floor
    // there is nothing to pop to.
    if(g.ship != nullptr && ImGui::Button("Resume Flight", ImVec2(bw, 0.0f))) {
        setWinOpen(W_SpaceCenterMenu, false);
        popScene(g);
    }
    /* Shown whenever there is a ship to recover, including a walking crew member:
       one rule, not two (#316). */
    if(g.ship != nullptr
       && ImGui::Button("Recover Vessel", ImVec2(bw, 0.0f))) {
        g.recoverActive();
    }
    // "Return to title" lives in navSpaceCenterExit. Esc in the hub never exits to the
    // title -- it only pops to the flight (hubKeyActions).
    ImGui::Spacing();
}

/* The hub's bottom nav row: the exits. The confirm lives on the card, not on the
   button -- an armed first click overflowed the button. */
static void navSpaceCenterExit(Game &g, float bw) {
    if(ImGui::Button("Return to title", ImVec2(bw, 0.0f))) {
        g.ask("Return to the title screen?\n\nThe current flight is left behind.",
              {"Return", "Stay"},
              [&g](int choice) {
            if(choice != 0) { return; }
            setWinOpen(W_SpaceCenterMenu, false);
            /* The card answers inside drawQuestion, after this frame's paint -- so
               the teardown waits for the top of the next frame (#304). */
            g.requestWorldOp([&g] { g.resetToTitle(); });
        });
    }
}

// The two menus: one shell, one heading + nav block each, both Root. Each hands the shell the
// body its scene frames as a backdrop (#1300): the title picks one per system, the hub stands
// over home.
void drawTitleMenu(Game &g) {
    drawMenuWindow(g, W_TitleMenu, true, "Open Space Program", navTitle, nullptr, g.titleBody);
}

void drawSpaceCenterMenu(Game &g) {
    drawMenuWindow(g, W_SpaceCenterMenu, true, "Space Center", navSpaceCenter,
                   navSpaceCenterExit, g.home);
}

/* The hub's top bar: home calendar clock, science recovered, vessels out (free
   kerbals included). Read-only. */
void drawSpaceCenterTopBar(Game &g) {
    drawWin(g, W_SpaceCenterTopBar, [&] {
        const Calendar &cal = g.sys.home ? g.sys.home->cal : Calendar{};
        char stamp[64];
        if(fmt_cal_time(cal, g.time, stamp, sizeof stamp)) {
            ImGui::TextUnformatted(stamp);
        } else {
            ImGui::Text("t=%.0f s", g.time);
        }
        ImGui::SameLine();
        ImGui::TextDisabled("|");
        ImGui::SameLine();
        ImGui::Text("Science: %d", g.science.score);
        ImGui::SameLine();
        ImGui::TextDisabled("|");
        ImGui::SameLine();
        ImGui::Text("Vessels: %d", (int)g.vehicles.size());
    });
}

// A save-slot name: whitelist to letters, digits, - _ . so it can never carry a
// path separator or be a dot-name. STRICTER than save.h's slugUsable on purpose
// (#269): the UI refuses bad names before the player types them into a filter.
static bool safeSlotName(const std::string &n) {
    if(n.empty() || n == "." || n == "..") { return false; }
    for(unsigned char c : n) {
        bool alnum = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                     (c >= '0' && c <= '9');
        if(!alnum && c != '-' && c != '_' && c != '.') { return false; }
    }
    return true;
}

// A game name is the tail of a game dir name under saves/ (<stamp>-<name>):
// save.h's gameNameUsable, which newGameDir now applies to itself as well (#269).

/* The New Game sheet's difficulty band. Narrower than the range --exhaust-scale
   and the save loader allow (0.5-5): past these the game stops being a game, and
   the CLI + hand-edited saves stay the door to the extremes. */
static constexpr float kExhaustUiMin = 0.8f;
static constexpr float kExhaustUiMax = 2.0f;
/* Hull-lift band, wider than the exhaust one: 0x IS the point (wings-only world,
   and the reason an opt-in can switch off without reverting its anchors). */
static constexpr float kHullLiftUiMin = 0.0f;
static constexpr float kHullLiftUiMax = 2.0f;

/* The New Game setup sheet: the game's name, which star system to load, and the
   exhaust-velocity scale (difficulty). The system list is a directory scan of
   res/systems, cached and re-read only when its mtime changes. */
void drawNewGame(Game &g) {
    // Selection + the scanned list persist across frames (and a close/reopen, so the last
    // pick sticks).
    static std::vector<std::string> systems;
    static bool scanned = false;
    static std::filesystem::file_time_type dirMtime;
    static int sysSel = 0;
    // The game's display name: the dir under saves/ it mints is <stamp>-<name>.
    static char nameBuf[256] = "game1";
    // The slider's draft value, committed to args.exhaust_scale only by Start: bound live,
    // it would survive Cancel / X and leak into settings.json via "Save settings".
    static float exhaustSel = 1.0f;
    // Same draft rule for the hull-lift scale: draft until Start.
    static float hullLiftSel = 1.0f;
    // #1553: the two impact-cost permissions, drafted until Start like the sliders.
    static bool damageSel = false;
    static bool destroySel = false;
    {
        std::error_code ec;
        const auto mtime = std::filesystem::last_write_time(
            resdir::path("res/systems"), ec);
        if(!ec && (!scanned || mtime != dirMtime)) {
            // Keep an in-progress pick across a rescan; only the FIRST scan seeds from the
            // running system (so Start is a no-op swap).
            const bool first = !scanned;
            std::string keep;
            if(!first && sysSel >= 0 && sysSel < (int)systems.size()) {
                keep = systems[(size_t)sysSel];
            }
            systems = list_systems(resdir::path("res/systems"));
            dirMtime = mtime;
            scanned = true;
            sysSel = 0;
            if(first) {
                const std::string &cur = g.systemPath.empty()
                                             ? g.args.system_file
                                             : g.systemPath;
                const size_t slash = cur.find_last_of('/');
                const std::string file =
                    (slash == std::string::npos) ? cur : cur.substr(slash + 1);
                keep = (file.size() > 5
                        && file.compare(file.size() - 5, 5, ".json") == 0)
                           ? file.substr(0, file.size() - 5)
                           : file;
            }
            for(size_t i = 0; i < systems.size(); i++) {
                if(systems[i] == keep) { sysSel = (int)i; break; }
            }
        }
    }
    if(sysSel >= (int)systems.size()) { sysSel = (int)systems.size() - 1; }
    if(sysSel < 0) { sysSel = 0; }

    drawWin(g, W_NewGame, [&] {
        // Re-seed the draft difficulty on every open, so Cancel / X discard the slider
        // edits. Clamped to the sheet's band: a --exhaust-scale 5 boot would
        // otherwise park the knob at 2.0 while Start committed 5.
        if(ImGui::IsWindowAppearing()) {
            exhaustSel = std::clamp(g.args.exhaust_scale, kExhaustUiMin, kExhaustUiMax);
            hullLiftSel = std::clamp(g.args.hull_lift_scale,
                                     kHullLiftUiMin, kHullLiftUiMax);
            damageSel = g.args.impact_damage;
            destroySel = g.args.impact_destroy;
        }
        /* One sentence, no option list: the sheet grows a difficulty row every now and
           then, and an enumeration of them goes stale first (#1556 has one queued). */
        ImGui::TextWrapped("Name the game, choose a system and the difficulty, then start.");
        ImGui::Spacing();

        /* The hint rides the label line, always shown: a row that only appears when the
           name goes bad makes the sheet taller mid-typing, and Start -- already at the
           dock node's bottom border -- slides under the chrome, which eats the click. */
        ImGui::Text("Game name");
        ImGui::SameLine();
        ImGui::TextDisabled("(no / \\ : * ? \" < > | or control chars)");
        ImGui::SetNextItemWidth(220);
        ImGui::InputText("##newgame_name", nameBuf, sizeof(nameBuf));
        ImGui::Spacing();

        ImGui::Text("System");
        ImGui::SetNextItemWidth(-1.0f);
        if(systems.empty()) {
            ImGui::TextDisabled("(none in res/systems)");
        } else if(uiBeginCombo("##newgame_system",
                                    systems[(size_t)sysSel].c_str())) {
            for(size_t i = 0; i < systems.size(); i++) {
                if(ImGui::Selectable(systems[i].c_str(), (int)i == sysSel)) {
                    sysSel = (int)i;
                }
            }
            ImGui::EndCombo();
        }

        ImGui::Spacing();
        ImGui::Text("Exhaust velocity scale (difficulty)");
        // Draft until Start (see exhaustSel above). Lower is harder (less thrust/delta-v).
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::SliderFloat("##newgame_exhaust", &exhaustSel,
                           kExhaustUiMin, kExhaustUiMax, "%.2fx");
        ImGui::TextDisabled("0.8x harder  ·  1.0x stock  ·  2.0x easier");
        ImGui::TextDisabled("Stored in the save file.");

        ImGui::Spacing();
        ImGui::Text("Hull lift scale (difficulty)");
        /* The hull's own normal force -- what a wingless hull flies on. Draft until
           Start, like the row above. */
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::SliderFloat("##newgame_hulllift", &hullLiftSel,
                           kHullLiftUiMin, kHullLiftUiMax, "%.2fx");
        ImGui::TextDisabled("0x wings only  ·  1x as authored  ·  2x hull-borne");
        ImGui::TextDisabled("Stored in the save file.");

        ImGui::Spacing();
        ImGui::Text("Impact costs (difficulty)");
        /* #1553: what a hard contact costs, chosen once per career. Off is what the
           game has always done -- the red flash and the [flash] line, nothing bent. */
        ImGui::Checkbox("Break the parts an impact hits##newgame_impact_damage",
                        &damageSel);
        /* uiTextDisabled, not TextDisabled: these two rows are the only place the sheet
           says what the ticks cost, so an e2e case can pin them without a printf. */
        uiTextDisabled("A contact at %.0f m/s or more zeroes those parts: the engine"
                       " goes cold, its nozzle stops steering, the part window says so.",
                       kHardImpactSpeed);
        ImGui::Checkbox("Destroy the ship on a hard impact##newgame_impact_destroy",
                        &destroySel);
        uiTextDisabled("Past %.0f m/s the mission ends: the vessel is gone, its science"
                       " is not banked, the crew walk home to the roster.",
                       kDestroyImpactSpeed);
        ImGui::TextDisabled("Stored in the save file.");

        ImGui::Spacing();
        if(ImGui::Button("Start", ImVec2(120.0f, 0.0f))) {
            if(systems.empty()) {
                g.toast("No systems in res/systems");
            } else if(!gameNameUsable(nameBuf)) {
                g.toast("Give the game a name (spaces are fine)");
            } else {
                const std::string path =
                    "res/systems/" + systems[(size_t)sysSel] + ".json";
                /* Deferred (#304): startNewGame tears the world down. The sheet's
                   statics still EXIST when this runs but hold whatever the next
                   frame's draw left in them -- copy the name and scales out. */
                const std::string gameName = nameBuf;
                const float exhaust = exhaustSel;   // static: copy, do not capture
                const float hullLift = hullLiftSel; // ... same reason, same window
                const bool damage = damageSel;      // #1553, same draft rule
                const bool destroy = destroySel;
                g.requestWorldOp([&g, gameName, path, exhaust, hullLift,
                                  damage, destroy] {
                    if(g.startNewGame(gameName, path, exhaust, hullLift,
                                      damage, destroy)) {
                        setWinOpen(W_NewGame, false);
                    }
                });
            }
        }
        ImGui::SameLine();
        if(ImGui::Button("Cancel", ImVec2(120.0f, 0.0f))) {
            setWinOpen(W_NewGame, false);
        }
    });
}

/* The Flight Summary (W_FlightSummary), opened by the hub's "Recover Vessel": the
   recovered vessel, the flight duration, and the SoI enter/leave journal. Transient;
   Space-Center-only. */
void drawFlightSummary(Game &g) {
    drawWin(g, W_FlightSummary, [&] {
        const Game::FlightSummary &fs = g.flightSummary;
        ImGui::PushFont(g.bigger);
        ImGui::TextUnformatted(fs.lost ? "Ship lost!" : "Flight complete!");
        ImGui::PopFont();
        ImGui::Spacing();
        /* #1553: the same window, one branch. A loss keeps the journal because that is true
           either way; what changes is that nothing was banked, and a hull with nobody in it
           does not get a sentence about crew walking home. */
        if(fs.lost) {
            ImGui::TextWrapped("The vessel came apart on impact. Its science is not "
                               "recovered.");
            if(fs.lostCrew > 0) {
                ImGui::TextWrapped("%d crew walked home to the roster.", fs.lostCrew);
            }
        } else {
            ImGui::TextWrapped("Congratulations — a successful flight. "
                               "The vessel and its crew are home.");
        }
        ImGui::Spacing();
        ImGui::Text("Vessel: %s", fs.shipName.c_str());
        const Calendar &cal = g.sys.home ? g.sys.home->cal : Calendar{};
        const double dt = fs.end_t - fs.log.start_t;
        char dur[32];
        fmt_cal_duration(cal, dt, dur, sizeof dur);
        ImGui::Text("Duration: %s", dur);
        char stamp[64];
        if(fmt_cal_time(cal, fs.log.start_t, stamp, sizeof stamp)) {
            ImGui::Text("Started:  %s", stamp);
            if(g.sys.home) {
                ImGui::SameLine();
                ImGui::TextDisabled("(%s)", g.sys.home->name.c_str());
            }
        }
        if(fmt_cal_time(cal, fs.end_t, stamp, sizeof stamp)) {
            ImGui::Text("%s: %s", fs.lost ? "Lost" : "Recovered", stamp);
        }
        if(fs.lost) {
            /* uiText, not Text: this is the one line that tells the player the findings
               are gone rather than banked, and a case should be able to name it. */
            uiText("Science: not recovered%s",
                   fs.lostExperiments > 0
                       ? " -- the findings aboard went down with the hull" : "");
            ImGui::TextDisabled("Impact at %.1f m/s", fs.lost_speed);
        } else if(fs.scienceGained > 0) {
            ImGui::Spacing();
            ImGui::Text("Science: +%d", fs.scienceGained);
            if(!fs.newExperiments.empty()) {
                ImGui::Indent();
                for(const Experiment &e : fs.newExperiments) {
                    ImGui::Text("new:   %s%s", experimentName(e).c_str(),
                                measured(e).c_str());
                }
                ImGui::Unindent();
            }
            if(fs.repeatScience > 0) {
                // Re-farmed experiments: scored down by diminishing returns.
                ImGui::TextDisabled("%d from repeats (already recovered)",
                                    fs.repeatScience);
            }
            ImGui::Text("Total science: %d", g.science.score);
        }
        ImGui::Spacing();
        if(fs.log.events.empty()) {
            ImGui::TextDisabled("No recorded events.");
        } else {
            ImGui::TextUnformatted("Events");
            ImGui::Indent();
            for(const FlightEvent &e : fs.log.events) {
                char ts[48];
                if(!fmt_cal_compact(cal, e.t, ts, sizeof ts)) {
                    snprintf(ts, sizeof ts, "t=%.0f", e.t);
                }
                ImGui::Text("%s  %s %s", ts,
                            e.enter ? "entered" : "left", e.body.c_str());
            }
            ImGui::Unindent();
        }
        ImGui::Spacing();
        if(ImGui::Button("OK", ImVec2(120.0f, 0.0f))) {
            setWinOpen(W_FlightSummary, false);
        }
    });
}

/* The title screen's README panel: the readme as plain text (no markdown renderer, so
   HTML image tags drop and heading / bold markers strip). First readable candidate wins. */
static const std::vector<std::string> &readmeLines() {
    static const std::vector<std::string> lines = [] {
        namespace fs = std::filesystem;
        const std::string root = resdir::root();
        const std::string cands[] = {
            root + "release/README.md",
            root + "README.md",
            root + "../doc/README.md",
        };
        std::string text;
        for(const std::string &p : cands) {
            std::ifstream f(p);
            if(!f) { continue; }
            std::ostringstream ss;
            ss << f.rdbuf();
            if(!ss.str().empty()) {
                text = ss.str();
                break;
            }
        }
        if(text.empty()) { text = "(README.md not found)\n"; }

        std::vector<std::string> out;
        std::istringstream in(text);
        std::string line;
        while(std::getline(in, line)) {
            if(!line.empty() && line.back() == '\r') { line.pop_back(); }
            // HTML image tags are not renderable here; drop the line.
            if(line.compare(0, 4, "<img") == 0) { continue; }
            size_t i = 0;
            while(i < line.size() && line[i] == '#') { i++; }
            if(i > 0 && i < line.size() && line[i] == ' ') {
                line.erase(0, i + 1);
            }
            for(size_t b; (b = line.find("**")) != std::string::npos; ) {
                line.erase(b, 2);
            }
            out.push_back(line);
        }
        return out;
    }();
    return lines;
}

void drawReadme(Game &g) {
    drawWin(g, W_Readme, [&] {
        // Scroll box: the readme is longer than a fitted panel.
        ImGui::BeginChild("readme_body", ImVec2(0.0f, 0.0f));
        for(const std::string &line : readmeLines()) {
            if(line.empty()) {
                ImGui::Spacing();
            } else {
                ImGui::TextWrapped("%s", line.c_str());
            }
        }
        ImGui::EndChild();
    });
}


/* Re-derive this frame's row from a NAME (#78): both columns are directory scans
   that re-sort under the open window, so an index-selection survives only by luck
   -- and the luck is a Load or Delete aimed at a save nobody picked. EMPTY key =
   nothing picked yet -> top row (quickload-by-Enter depends on it); a key not in
   the list this frame answers -1, which every button gates on. */
static int resolveSelection(const std::vector<std::string> &names, const std::string &key) {
    if(key.empty()) { return names.empty() ? -1 : 0; }
    for(size_t i = 0; i < names.size(); i++) {
        if(names[i] == key) { return (int)i; }
    }
    return -1;
}

/* A game dir's identity: the same display name can exist under two roots (the player's
   saves/ and a Game Debug fixture root) and hand-named dirs carry no stamp, so the key is
   root + dirName, not the label the row shows. */
static std::string gameKeyOf(const GameEntry &e) { return e.root + "/" + e.dirName; }

static int resolveGame(const std::vector<GameEntry> &games, const std::string &key) {
    if(key.empty()) { return games.empty() ? -1 : 0; }
    for(size_t i = 0; i < games.size(); i++) {
        if(gameKeyOf(games[i]) == key) { return (int)i; }
    }
    return -1;
}

void drawSaveLoad(Game &g) {
    // The slot name and the selections persist (static): so the player does not retype,
    // and Load/Delete act on the chosen row.
    static char nameBuf[256] = "save1";
    static char filterBuf[128] = "";
    static std::string gameKey;      // gameKeyOf() of the picked game
    static std::string slotKey;      // the picked slot's dir name
    static std::string prevGameKey;  // a game switch drops the slot selection
    /* Both lists are directory scans: refresh at ~1 Hz while the window is open. A save
       or delete resets the timer, so your own action shows on the next frame. */
    static const double kRescanSec = 1.0;
    static double nextRescan = 0.0;
    static std::vector<GameEntry> games;
    static std::vector<std::string> slots;

    drawWin(g, W_SaveLoad, [&] {
        const bool due = ImGui::GetTime() >= nextRescan;
        if(due) {
            nextRescan = ImGui::GetTime() + kRescanSec;
            // The player's saves/ always first, then the Game Debug additions.
            std::vector<std::string> roots{datadir::saves()};
            roots.insert(roots.end(), g.extra_save_roots.begin(),
                         g.extra_save_roots.end());
            games = list_games(roots);
        }
        /* Both selections resolved from their key every frame, not carried as an
           index: a re-scan re-sorts, and a clamp is how a wrong row gets loaded
           (#78). */
        const int gameSel = resolveGame(games, gameKey);
        const bool gameChanged = (gameKey != prevGameKey);
        if(gameChanged) {
            slotKey.clear();          // a game switch drops to the new game's top slot
            prevGameKey = gameKey;
        }
        if(gameSel >= 0 && (due || gameChanged)) {
            slots = list_saves(games[gameSel].root + "/" + games[gameSel].dirName);
        } else if(gameSel < 0 && !slots.empty()) {
            slots.clear();            // the picked game is gone: no slot column to show
        }
        const int slotSel = resolveSelection(slots, slotKey);

        // --- save-as: capture the live ships + crew + clock ----------------
        ImGui::TextWrapped(
            "Save the current game (%s) -- its ships, crew and clock -- "
            "into a slot of it.", g.gameName.c_str());
        ImGui::SetNextItemWidth(220);
        ImGui::InputText("##newslot", nameBuf, sizeof(nameBuf));
        ImGui::SameLine();
        // quicksave-NN is the F5 pool: a hand-saved slot under that name would join the
        // rotation and a wrap could clobber it.
        const bool nameOk = safeSlotName(nameBuf) && quicksaveNN(nameBuf) < 0;
        if(ImGui::Button("Save##saveload") && nameOk) {
            const std::string gamedir = g.ensureGameDir();
            if(gamedir.empty()) {
                g.toast("Save failed: no game directory");
            } else {
                const std::string dir = gamedir + "/" + nameBuf;
                try {
                    save_game(g, dir);
                    g.toast("Saved to %s/%s", g.gameName.c_str(), nameBuf);
                    nextRescan = 0.0;   // the new slot joins the list next frame
                } catch(const std::exception &e) {
                    g.toast("Save failed: %s", e.what());
                }
            }
        }
        if(!nameOk) {
            ImGui::SameLine();
            if(!safeSlotName(nameBuf)) {
                ImGui::TextDisabled("(name: letters, digits, - _ . only)");
            } else {
                ImGui::TextDisabled("(quicksave-NN is reserved for F5)");
            }
        }

        ImGui::Separator();

        // --- load / delete an existing game's slot --------------------------
        ImGui::Text("Existing games and their saves:");
        if(games.empty()) {
            ImGui::TextDisabled("(none yet)");
        } else {
            /* The slot column can hold 50 fixture saves or a 100-deep quicksave pool
               and imgui draws only what fits, so the filter narrows the column
               instead of scrolling it. `shown` holds INDICES INTO `slots`: the rows
               are a view, the selection is not. The games column is not filtered --
               it is short. */
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
            ImGui::InputText("##filter", filterBuf, sizeof filterBuf);
            const std::string needle = lowerCase(filterBuf);
            std::vector<int> shown;
            for(size_t i = 0; i < slots.size(); i++) {
                if(needle.empty()
                   || lowerCase(slots[i]).find(needle) != std::string::npos) {
                    shown.push_back((int)i);
                }
            }
            /* A filter that hides the selected row does NOT move the selection:
               parking it on the first match would let Load fire on a save nobody
               picked. The buttons gate on the selection being one of the rows on
               screen instead. */
            const bool selShown =
                std::find(shown.begin(), shown.end(), slotSel) != shown.end();

            // Two half-width columns (games | slots of the selected game).
            const float full = ImGui::GetContentRegionAvail().x;
            const float w = (full - ImGui::GetStyle().ItemSpacing.x) * 0.5f;
            ImGui::BeginChild("##games", ImVec2(w, 180.0f));
            for(size_t i = 0; i < games.size(); i++) {
                if(ImGui::Selectable(games[i].name.c_str(), (int)i == gameSel)) {
                    gameKey = gameKeyOf(games[i]);
                }
            }
            ImGui::EndChild();
            ImGui::SameLine();
            ImGui::BeginChild("##slots", ImVec2(w, 180.0f));
            if(slots.empty()) {
                ImGui::TextDisabled("(no saves in this game)");
            } else if(shown.empty()) {
                ImGui::TextDisabled("(none match \"%s\")", filterBuf);
            }
            for(int i : shown) {
                if(ImGui::Selectable(slots[i].c_str(), i == slotSel)) {
                    slotKey = slots[i];
                }
            }
            ImGui::EndChild();
            ImGui::Spacing();
            if(ImGui::Button("Load##saveload") && gameSel >= 0 && slotSel >= 0
               && selShown) {
                const std::string dir = games[gameSel].root + "/" +
                                      games[gameSel].dirName + "/" + slots[slotSel];
                const std::string gameName = games[gameSel].name;
                const std::string slotName = slots[slotSel];
                /* Deferred to the top of the next frame (#304): the load deletes
                   the fleet immediately, and this sheet is drawn last only by
                   convention. loadFrom adopts the game's identity. */
                g.requestWorldOp([&g, dir, gameName, slotName] {
                    if(g.loadFrom(dir)) {
                        g.toast("Loaded %s/%s", gameName.c_str(), slotName.c_str());
                        setWinOpen(W_SaveLoad, false);
                        // The sheet reopens on the list the player expects to
                        // see, not still narrowed to the save just loaded.
                        filterBuf[0] = '\0';
                    }
                });
            }
            ImGui::SameLine();
            /* Only the player's own saves/ is deletable: the fixture rows are
               git-tracked files other cases load, and one stray click would
               destroy a fixture nobody can put back by playing. */
            const bool deletable = gameSel >= 0
                                && games[gameSel].root == datadir::saves();
            if(!deletable) { ImGui::BeginDisabled(); }
            if(ImGui::Button("Delete##saveload") && gameSel >= 0 && slotSel >= 0
               && selShown && deletable) {
                const std::string root = games[gameSel].root;
                const std::string dir = root + "/" +
                                      games[gameSel].dirName + "/" + slots[slotSel];
                try {
                    delete_save(dir, root);
                    g.toast("Deleted %s/%s", games[gameSel].name.c_str(),
                            slots[slotSel].c_str());
                    slotKey.clear();  // the slot list shrank under the selection: fall
                                      // back to the top row rather than to whatever slot
                                      // slid into the dead index
                    nextRescan = 0.0;   // and the deleted row goes away next frame
                } catch(const std::exception &e) {
                    g.toast("Delete failed: %s", e.what());
                }
            }
            if(!deletable) {
                ImGui::EndDisabled();
                ImGui::SameLine();
                ImGui::TextDisabled("(not a saves/ dir)");
            }
            ImGui::SameLine();
            /* A refused load leaves the sheet open so another slot can be tried,
               but then it sits over the menu that would close it. */
            if(ImGui::Button("Close##saveload")) {
                setWinOpen(W_SaveLoad, false);
            }
        }
    });
}

// gameui_vab.cpp -- the Vehicle Assembly Building windows.
// Split out of gameui.cpp (#1464): the build editor's part window, its staging
// cache, and the build/launch controls. Editing ops stay in vab.cpp; this is the
// drawing and the widgets that ask for them.

#include "gameui.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <filesystem>
#include <format>
#include <functional>
#include <memory>
#include <string>
#include <system_error>
#include <unordered_map>
#include <utility>
#include <vector>

#include "game.h"         // g.* everywhere: gameui.h only names Game, so this TU asks.
#include "cli.h"          // GameArgs the VAB's launch controls read
#include "crew.h"         // the roster the seat dropdowns fill
#include "datadir.h"      // the saves/ directory the VAB's export rows name
#include "fmt.h"          // fmt_dist / fmt_time, lowerCase for the VAB filter
#include "gameui_share.h" // drawPartPhysique / shadeDot / lowerCase, shared with the
                          // flight cards and the Save/Load filter (#1464)
#include "keys.h"         // the slots the build's control rows name
#include "part.h"         // Part rows in the part window
#include "pick.h"         // vabPickPart's picked part
#include "resdir.h"       // resdir::path
#include "shipdef.h"      // list_vab_vehicle_defs
#include "staging.h"      // computeStaging
#include "system.h"       // list_systems
#include "terrain.h"      // TerrainBody: where a build is launched from
#include "uiinput.h"      // uiCombo: a Combo --ui-click can otherwise not name (#251)
#include "uiwins.h"       // drawWin / the window ids
#include "vab.h"          // the editor ops (drawVabUI)
#include "vehicle.h"      // Vehicle: the build's mass, staging and launch state

#include "../middleware/imgui/imgui.h"

/* The VAB part window: right-click a part in the 3D view (vabPickPart,
   events.cpp) and it says what that part IS. Choosing a seat in a capsule is
   what makes a launch fill NAMED seats instead of FIFO (VabState::seatAssigns).
   Read-only because the build tree carries no resource state and Vehicle::init
   tops every tank up at build: these are the numbers the ship launches with.
   Plain Begin/End placed once per open (#324: there is only one at a time, and
   opening resets partWinPlaced). Seat dropdowns go through uiBeginCombo so the
   suite can drive them (#251); --ui-focus aims the click (#311). */
void drawVabPartWindow(Game &g) {
    if(g.vab.partWinId.empty()) { return; }
    /* Not const: the placement buttons (#1047) write this part. Holding a pointer
       into g.vab.build.parts is safe for ONE reason -- this lookup runs every
       frame after the ops that swap that vector (detach/Delete live in the VAB
       panel above, vabPlace runs after the whole UI pass). Anything added here
       that mutates the vector from inside this window would dangle: re-derive
       from partWinId, never cache an index. */
    BuildPart *bp = nullptr;
    int bpIndex = -1;   // the same part by index, for the ops that take one (vabFlipPart)
    for(size_t i = 0; i < g.vab.build.parts.size(); i++) {
        if(g.vab.build.parts[i].id == g.vab.partWinId) {
            bp = &g.vab.build.parts[i];
            bpIndex = (int)i;
            break;
        }
    }
    if(bp == nullptr || bp->def == nullptr) {
        g.vab.partWinId.clear();   // the part was deleted or detached
        return;
    }
    const PartDef &def = *bp->def;

    /* The title is the catalog label with the build id as the hidden ## suffix,
       so two capsules of the same def are two windows and --ui-click names the
       one it means. */
    char name[256];
    snprintf(name, sizeof(name), "%s##%s", def.label().c_str(), bp->id.c_str());
    if(!g.vab.partWinPlaced) {
        /* Near the click, flipping sides when there is no room (as drawPartWindows).
           The size is an ESTIMATE -- imgui has not auto-fitted yet -- and the clamp
           after Begin is what keeps the card on screen. */
        const ImGuiViewport *vp = ImGui::GetMainViewport();
        const float maxw = 320.0f, maxh = 420.0f, gap = 12.0f;
        float x = (float)g.vab.partWinMx + gap;
        float y = (float)g.vab.partWinMy + gap;
        if(x + maxw > vp->WorkPos.x + vp->WorkSize.x) {
            x = (float)g.vab.partWinMx - gap - maxw;
        }
        if(y + maxh > vp->WorkPos.y + vp->WorkSize.y) {
            y = (float)g.vab.partWinMy - gap - maxh;
        }
        x = std::max(x, (float)vp->WorkPos.x);
        y = std::max(y, (float)vp->WorkPos.y);
        ImGui::SetNextWindowPos(ImVec2(x, y), ImGuiCond_Appearing);
        g.vab.partWinPlaced = true;
    }

    StaticBuilding *pad = homeCrewPad(g.sys);
    bool open = true;
    if(ImGui::Begin(name, &open, ImGuiWindowFlags_NoSavedSettings)) {
        /* Keep the card inside the work area, every frame: placement cannot know
           the width (the window auto-fits its widest Text row), and imgui's
           auto-fit clamp bounds SIZE, not position. A row outside the viewport
           stops existing for --ui-click, which clips. GetWindowSize is last
           frame's. */
        const ImGuiViewport *vp = ImGui::GetMainViewport();
        const ImVec2 pos = ImGui::GetWindowPos();
        const ImVec2 size = ImGui::GetWindowSize();
        float hx = vp->WorkPos.x + vp->WorkSize.x - size.x;
        float hy = vp->WorkPos.y + vp->WorkSize.y - size.y;
        if(hx < vp->WorkPos.x) { hx = vp->WorkPos.x; }   // wider than the screen
        if(hy < vp->WorkPos.y) { hy = vp->WorkPos.y; }
        if(pos.x < vp->WorkPos.x || pos.y < vp->WorkPos.y
           || pos.x > hx || pos.y > hy) {
            ImGui::SetWindowPos(ImVec2(std::min(std::max(pos.x, vp->WorkPos.x), hx),
                                       std::min(std::max(pos.y, vp->WorkPos.y), hy)));
        }
        ImGui::Text("%s (%s)", def.label().c_str(), bp->id.c_str());
        if(!def.type.empty()) { uiText("Type: %s", def.type.c_str()); }
        /* def->mass is DRY (staging.h); the second number is everything the tanks
           hold at launch (Vehicle::init tops them up), incl. inert load.
           partLoadMass is the same sum the loaders price, so this window cannot
           drift from what the ship weighs at the pad. */
        const double carried = partLoadMass(def) - def.mass;
        uiText("Mass: %.3fkg + %.3fkg at launch", def.mass, carried);
        drawPartPhysique(def);
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            if(def.capacity[r] <= 0.0) { continue; }
            uiText("Carries %.1f%s %s", def.capacity[r],
                   resourceUnit((ResourceType)r), resourceLabel((ResourceType)r));
        }
        if(def.crew_capacity > 0) {
            ImGui::Separator();
            uiText("%d staff at the launch pad",
                   pad != nullptr ? (int)pad->crew.size() : 0);
        }
        // A part with no seats runs none of this loop.
        for(int slot = 0; slot < def.crew_capacity; slot++) {
            uint64_t cur = 0;
            for(const VabState::SeatAssign &a : g.vab.seatAssigns) {
                if(a.partId == bp->id && a.slot == slot) { cur = a.profileId; }
            }
            const KerbalProfile *cp = cur != 0 ? g.roster.find(cur) : nullptr;
            char preview[128];
            snprintf(preview, sizeof(preview), "%s",
                     cp != nullptr ? cp->name.c_str() : "Empty");
            char lbl[64];
            snprintf(lbl, sizeof(lbl), "Seat %d##s%d", slot + 1, slot);
            ImGui::SetNextItemWidth(-1.0f);
            if(uiBeginCombo(lbl, preview)) {
                /* The shade dot needs a gutter of its own: a combo popup sizes to
                   its WIDEST row, so a dot on the row's right edge lands on that
                   row's last glyph. Widening the left padding moves the text, not
                   the label --ui-click addresses (#326). */
                const float dotr = ImGui::GetFontSize() * 0.28f;
                ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,
                                    ImVec2(dotr * 2.6f,
                                           ImGui::GetStyle().FramePadding.y));
                if(ImGui::Selectable("Empty", cur == 0)) {
                    vabAssignSeat(g, bp->id, slot, 0);
                }
                if(pad != nullptr) {
                    for(const Part *suit : pad->crew) {
                        /* Every pad suit wears a roster entry (crew.h), so its id
                           is always a legal key. id 0 belongs to "Empty" -- a
                           plan marker, not a person (#394). */
                        assert(suit->kerbal != nullptr && suit->kerbal->id != 0);
                        const KerbalProfile &kp = *suit->kerbal;
                        /* Already in another seat of THIS build: naming one person
                           twice makes the launch refuse, so grey it out. */
                        bool seated = false;
                        for(const VabState::SeatAssign &a : g.vab.seatAssigns) {
                            if(a.profileId == kp.id
                               && !(a.partId == bp->id && a.slot == slot)) {
                                seated = true;
                                break;
                            }
                        }
                        char item[160];
                        snprintf(item, sizeof(item), "%s%s", kp.name.c_str(),
                                 seated ? "  (seated)" : "");
                        if(seated) { ImGui::BeginDisabled(); }
                        if(ImGui::Selectable(item, kp.id == cur)) {
                            vabAssignSeat(g, bp->id, slot, kp.id);
                        }
                        if(seated) { ImGui::EndDisabled(); }
                        /* Drawn after Selectable, whose rect it needs: the dot sits
                           in the gutter the FramePadding push bought. */
                        const ImVec2 lo = ImGui::GetItemRectMin();
                        const ImVec2 hi = ImGui::GetItemRectMax();
                        shadeDot(ImGui::GetWindowDrawList(),
                                 ImVec2(lo.x + dotr, (lo.y + hi.y) * 0.5f),
                                 dotr, kp.complexion());
                    }
                }
                ImGui::PopStyleVar();   // the dot's FramePadding gutter
                ImGui::EndCombo();
            }
        }
        /* #1047: placement. "gap" is the authored "offset" along the attach axis;
           the shift is metres in the PARENT's frame (ShipPart::shift: its Z is the
           parent's stack axis, not the contact normal). Both land in the SOLVED
           pose, so a child's row moves by the same amount as its parent's.
           0.05 m a click, 0.5 m with Shift. The gap clamps at 0: the loader refuses
           a negative "offset". Rows print AFTER the buttons so on the click frame
           they describe the same pose, and go through uiText (#601). */
        if(bp->parent >= 0) {
            ImGui::Separator();
            /* The parent always precedes its child in construction order
               (recomputePoses asserts it), so indexing here is safe. */
            const BuildPart &par = g.vab.build.parts[(size_t)bp->parent];
            const double pstep = (ImGui::GetIO().KeyMods & ImGuiMod_Shift) ? 0.5 : 0.05;
            bool moved = false;
            if(ImGui::Button("gap-##pos")) { bp->offset = std::max(0.0, bp->offset - pstep); moved = true; }
            ImGui::SameLine();
            if(ImGui::Button("gap+##pos")) { bp->offset += pstep; moved = true; }
            ImGui::SameLine();
            if(ImGui::Button("x-##pos")) { bp->shift.x -= pstep; moved = true; }
            ImGui::SameLine();
            if(ImGui::Button("x+##pos")) { bp->shift.x += pstep; moved = true; }
            ImGui::SameLine();
            if(ImGui::Button("y-##pos")) { bp->shift.y -= pstep; moved = true; }
            ImGui::SameLine();
            if(ImGui::Button("y+##pos")) { bp->shift.y += pstep; moved = true; }
            ImGui::SameLine();
            if(ImGui::Button("z-##pos")) { bp->shift.z -= pstep; moved = true; }
            ImGui::SameLine();
            if(ImGui::Button("z+##pos")) { bp->shift.z += pstep; moved = true; }
            ImGui::SameLine();
            /* #1151: WHICH of this part's stack ends mates the parent's node -- a
               docking port onto a docking port wants the far end, nose to nose.
               A surface edge has no ends, so the button is registered but greyed
               (#601: the reason has to be visible to --ui-list). */
            if(bp->attach == AttachMode::Surface) {
                ImGui::BeginDisabled();
                ImGui::Button("flip##pos");
                ImGui::EndDisabled();
            } else if(ImGui::Button("flip##pos")) {
                vabFlipPart(g, bpIndex);
            }
            ImGui::SameLine();
            if(ImGui::Button("reset##pos")) {
                /* Back to what the DESIGN said, not to zero: "gap" is authored and
                   the editor has no undo. The baseline rides on the BuildPart, so
                   it survives re-picking the part. */
                if(bp->offset != bp->authoredOffset || bp->shift != bp->authoredShift) {
                    bp->offset = bp->authoredOffset;
                    bp->shift = bp->authoredShift;
                    moved = true;
                }
            }
            if(moved) {
                g.vab.build.recomputePoses();
                /* fflush: under the harness stdout is block-buffered and a case
                   tying this to a --ui-list dump needs order. The parent's ID goes
                   in because these are the parent's axes. */
                printf("[vab] placement %s in %s: gap %.2f m shift %+.2f %+.2f %+.2f m\n",
                       bp->id.c_str(), par.id.c_str(),
                       bp->offset, bp->shift.x, bp->shift.y, bp->shift.z);
                fflush(stdout);
            }
            /* After the buttons: a click both requests and solves in one frame, so
               printing the request first would show yesterday's request next to
               today's pose. */
            uiText("in %s: gap %.2f m  shift %+.2f %+.2f %+.2f m  step %.2f",
                   par.def != nullptr ? par.def->label().c_str() : par.id.c_str(),
                   bp->offset, bp->shift.x, bp->shift.y, bp->shift.z, pstep);
            uiText("on the ship: %+.2f %+.2f %+.2f m",
                   bp->localPos.x, bp->localPos.y, bp->localPos.z);
            /* The edge itself, in the ids the ship file will carry: top<->top turns
               this part end over end so the free ends face each other (#1151). */
            if(bp->attach != AttachMode::Surface) {
                uiText("edge: %s on %s <-> %s on this part",
                       bp->parentNode.c_str(), par.id.c_str(), bp->childNode.c_str());
            } else {
                uiTextDisabled("edge: surface -- no stack ends to choose");
            }
            /* #1151: what the half that LEAVES this seam is called ("undock_as" in
               the ship file). Only port-on-port can become a seam, so the field
               appears there and not on every part. */
            if(bp->def != nullptr && par.def != nullptr
               && bp->def->docking_port && par.def->docking_port) {
                if(g.vab.nameEditId != bp->id) {
                    g.vab.nameEditId = bp->id;
                    snprintf(g.vab.nameEdit, sizeof g.vab.nameEdit, "%s",
                             bp->undockAs.c_str());
                }
                if(ImGui::InputText("name the hull that leaves##pos", g.vab.nameEdit,
                                    sizeof g.vab.nameEdit)) {
                    bp->undockAs = g.vab.nameEdit;
                    printf("[vab] name the hull leaving '%s' as \"%s\"\n",
                           bp->id.c_str(), bp->undockAs.c_str());
                    fflush(stdout);
                }
                if(bp->undockAs.empty()) {
                    /* The fallback spelled out instead of waiting to surprise the
                       player in a toast. */
                    uiTextDisabled("blank leaves it as \"%s %s\"",
                                   g.vab.build.name.c_str(), bp->id.c_str());
                }
            }
        } else {
            /* Registered like the rows, not a plain imgui line: "why is there no
               placement block" is a fact a case can read (#601). */
            ImGui::Separator();
            uiTextDisabled("placement: root -- the ship frame is built on it");
        }
    }
    ImGui::End();
    if(!open) { g.vab.partWinId.clear(); }
}

/* One place invalidates the Staging cache (#293): the rows and the overlay's
   id->index map share one signature key, so they cannot disagree. The signature
   is passed in rather than computed: O(parts), memoised once per frame. */
static void ensureStagingCache(Game &g, uint64_t sig, double gLaunch) {
    if(g.vab.stagingSig == sig) { return; }
    g.vab.stagingSig = sig;
    g.vab.stagingRows = computeStaging(g.vab.build, gLaunch, g.args.exhaust_scale);
    /* Rows and groups describe the same build or neither does. (#1022 dropped
       validateStaging's verdicts from this key; the checker runs where read.) */
    g.vab.stagingGroups = stagingLabels(g.vab.build);
    g.vab.partIndex.clear();
    for(size_t i = 0; i < g.vab.build.parts.size(); i++) {
        // Last match wins, matching the overlay's old whole-vector scan. Part ids
        // are unique (nextBuildId, graftTree uniquifies), so this is form.
        g.vab.partIndex[g.vab.build.parts[i].id] = (int)i;
    }
}

/* The palette row's tag run, cut at a tag boundary (#1551): imgui clips mid-word, which reads
   as a broken label. Whole tags only, " ..." says the rest is off the edge, and the first tag
   is kept whatever the width -- an empty column reads "this part does nothing". */
static std::string fitTagRun(const std::string &tags, float avail) {
    std::string shown;
    bool dropped = false;
    for(size_t at = 0; at < tags.size(); ) {
        const size_t comma = tags.find(", ", at);
        const size_t end = comma == std::string::npos ? tags.size() : comma;
        const std::string trial = shown.empty()
            ? tags.substr(at, end - at) : shown + ", " + tags.substr(at, end - at);
        float need = ImGui::CalcTextSize(trial.c_str()).x;
        if(end < tags.size()) { need += ImGui::CalcTextSize(" ...").x; }
        if(need > avail && !shown.empty()) { dropped = true; break; }
        shown = trial;
        if(end >= tags.size()) { break; }
        at = end + 2;
    }
    return dropped ? shown + " ..." : shown;
}

void drawVabUI(Game &g) {
    /* Clear the ladder's hover tint above every gate: nothing in the ladder clears
       it once the window is gone, and it would strand on an index of a build that
       may change under it. */
    if(!g.ui_visible || !winOpen(W_Staging)) { g.vab.listHover = -1; }
    /* TAB: the two panels below are raw Begin calls, not in the window table, so
       this is their only gate. */
    if(!g.ui_visible) { return; }

    int hoveredLink = -1;   // the fuel-link list row under the mouse (overlay reads it)

    /* Free-port gizmos: a green dot at every unconsumed stack node, projected to window
       pixels (projectPixel). Drawn on the foreground layer so the far-side ports stay
       discoverable. */
    if(g.camera != nullptr) {
        ImDrawList *dl = ImGui::GetForegroundDrawList();
        /* One pass over parts covers every port: asking port by port was parts x
           nodes x parts and the largest per-frame cost in the VAB (#542). */
        g.vab.build.fillNodeTaken(g.vab.buildNodeTaken);
        for(size_t i = 0; i < g.vab.build.parts.size(); i++) {
            const BuildPart &bp = g.vab.build.parts[i];
            if(bp.def == nullptr) { continue; }
            for(size_t k = 0; k < bp.def->nodes.size(); k++) {
                const Node &n = bp.def->nodes[k];
                if(n.surface) { continue; }
                if(g.vab.buildNodeTaken[i] & (1ull << k)) { continue; }
                double px = 0, py = 0;
                if(!projectPixel(g, vabNodePos(g, (int)i, (int)k), px, py)) { continue; }
                const ImVec2 c((float)px, (float)py);
                dl->AddCircleFilled(c, 4.0f, IM_COL32(90, 230, 140, 210));
                dl->AddCircle(c, 4.0f, IM_COL32(15, 60, 30, 255), 0, 1.5f);
            }
        }
    }

    // g.vab.saveName holds a NAME, not a path. The load picker: stock res/ships,
    // the player's ships/, plus the dev tree under Game Debug. The roster is a set
    // of names, so which tree a row opens is shipDefFile's call. Cached, re-read
    // on mtime change or a flip.
    static std::vector<std::string> vehicleNames;
    static bool vehiclesScanned = false;   // a real mtime could be the epoch; don't rely on that
    static bool vehiclesScannedDev = false;  // the roster depends on the switch
    static std::vector<std::filesystem::file_time_type> rootMtime;
    {
        std::vector<std::string> roots{resdir::path("res/ships"),
                                       datadir::ships()};
        if(g.dev_vehicles) { roots.push_back(kFixtureVehicleRoot); }
        std::error_code ec;
        std::vector<std::filesystem::file_time_type> now;
        for(const std::string &r : roots) {
            const auto mt = std::filesystem::last_write_time(r, ec);
            now.push_back(ec ? std::filesystem::file_time_type{} : mt);
        }
        if(!vehiclesScanned || now != rootMtime
           || vehiclesScannedDev != g.dev_vehicles) {
            vehicleNames.clear();
            for(const std::string &r : roots) {
                for(const std::string &s : list_vab_vehicle_defs(r, g.dev_vehicles)) {
                    if(std::find(vehicleNames.begin(), vehicleNames.end(), s)
                       == vehicleNames.end()) {
                        vehicleNames.push_back(s);
                    }
                }
            }
            std::sort(vehicleNames.begin(), vehicleNames.end());
            rootMtime = now;
            vehiclesScanned = true;
            vehiclesScannedDev = g.dev_vehicles;
        }
    }
    static int loadSel = 0;
    if(loadSel >= (int)vehicleNames.size()) { loadSel = (int)vehicleNames.size() - 1; }
    if(loadSel < 0) { loadSel = 0;   }   // an empty list clamps to -1 above; keep valid
    /* Same needle the Load sheet's slot column uses: the roster is 40+ names and
       a combo popup draws only what fits, so a row below the fold is neither
       visible nor clickable. */
    static char vehFilter[128] = "";

    /* Top bar: a fixed top-center window mirroring the HUD, in two lines: Back to game /
       save name / Save / vehicle picker + Load / Clear, then the launch body + scenario
       dropdowns and LAUNCH. */
    drawWin(g, W_VabTopBar, [&] {
        if(ImGui::Button("Back to game##vab")) { vabClose(g); }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(140);
        ImGui::InputText("##savename", g.vab.saveName, sizeof(g.vab.saveName));
        ImGui::SameLine();
        if(ImGui::Button("Save")) { vabSave(g, g.vab.saveName); }
        // Load: replace the build with a named ship; vabLoad points the save name
        // at it, so a following Save round-trips it.
        if(!vehicleNames.empty()) {
            ImGui::SameLine();
            ImGui::SetNextItemWidth(110);
            ImGui::InputText("##vehfilter", vehFilter, sizeof vehFilter);
            ImGui::SameLine();
            const std::string needle = lowerCase(vehFilter);
            std::vector<int> shown;
            for(size_t i = 0; i < vehicleNames.size(); i++) {
                if(needle.empty()
                   || lowerCase(vehicleNames[i]).find(needle) != std::string::npos) {
                    shown.push_back((int)i);
                }
            }
            const bool selShown = std::find(shown.begin(), shown.end(), loadSel)
                               != shown.end();
            ImGui::SetNextItemWidth(160);
            const char *cur = vehicleNames[(size_t)loadSel].c_str();
            if(uiBeginCombo("##vabload", cur,
                            g.dev_vehicles ? ImGuiComboFlags_HeightLarge : 0)) {
                for(int i : shown) {
                    if(ImGui::Selectable(vehicleNames[(size_t)i].c_str(), i == loadSel)) {
                        loadSel = i;
                    }
                }
                if(shown.empty()) {
                    ImGui::TextDisabled("(none match \"%s\")", vehFilter);
                }
                ImGui::EndCombo();
            }
            ImGui::SameLine();
            /* A filter that hides the selected row does not move the selection
               (the Load sheet's rule): Load would otherwise fire on a ship
               nobody picked. */
            ImGui::BeginDisabled(!selShown);
            if(ImGui::Button("Load")) {
                vabLoad(g, vehicleNames[(size_t)loadSel].c_str());
            }
            ImGui::EndDisabled();
        } else {
            ImGui::SameLine();
            ImGui::TextDisabled("(no ships)");
        }
        // Clearing is destructive and the editor has no undo, so it asks first.
        // Disabled on an empty build: there is nothing to confirm.
        ImGui::SameLine();
        ImGui::BeginDisabled(g.vab.build.parts.empty());
        if(ImGui::Button("Clear")) {
            g.ask("Clear the workspace?\n\nEvery part in the build is removed. "
                  "There is no undo. Subassemblies are kept.",
                  {"Clear", "Cancel"},
                  [&g](int choice) {
                      if(choice == 0) { vabClearBuild(g); }
                  });
        }
        ImGui::SetItemTooltip("Remove every part from the build");
        ImGui::EndDisabled();

        // Line 2: where + how to launch (vabLaunch resolves both). Pad scenarios also pick a
        // launch SITE.
        ImGui::SetNextItemWidth(160);
        if(uiBeginCombo("##vabbody", g.vab.bodyName.c_str())) {
            for(size_t i = 0; i < g.sys.bodies.size(); i++) {
                const char *nm = g.sys.bodies[i]->name.c_str();
                if(ImGui::Selectable(nm, g.vab.bodyName == nm)) {
                    g.vab.bodyName = nm;
                    // A site id is only valid on one body; drop a stale pick.
                    g.vab.siteName.clear();
                }
            }
            ImGui::EndCombo();
        }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(160);
        if(uiBeginCombo("##vabscn", g.vab.scenarioName.c_str())) {
            for(size_t i = 0; i < scenario_count(); i++) {
                const char *nm = scenario_name_at(i);
                /* Dev beds are hidden without --dev-scenarios. A dev bed
                   cannot be re-picked: switching away drops it for good. */
                if(!g.args.dev_scenarios && scenario_dev_only_at(i)) { continue; }
                if(ImGui::Selectable(nm, g.vab.scenarioName == nm)) { g.vab.scenarioName = nm; }
            }
            ImGui::EndCombo();
        }
        // Launch site: only meaningful for pad scenarios. Body-filtered.
        {
            const ScenarioDef *scn = nullptr;
            try { scn = scenario_by_name(g.vab.scenarioName.empty() ? "pad"
                                         : g.vab.scenarioName); }
            catch(...) { scn = nullptr; }
            if(scn != nullptr && scn->on_pad) {
                TerrainBody *hb = g.home;
                if(!g.vab.bodyName.empty()) {
                    if(TerrainBody *b = g.sys.find(g.vab.bodyName)) { hb = b; }
                }
                std::string siteLabel = g.vab.siteName.empty() ? "(default)" : g.vab.siteName;
                if(hb != nullptr) {
                    for(auto *p : hb->pads) {
                        if(p->id == g.vab.siteName) { siteLabel = p->display_name; break; }
                    }
                }
                ImGui::SameLine();
                ImGui::SetNextItemWidth(160);
                // HeightLarge: the default popup is 8 rows and the site list is
                // longer -- e2e vab/1133-a counts the popup's rows (#1275).
                if(uiBeginCombo("##vabsite", siteLabel.c_str(),
                                ImGuiComboFlags_HeightLarge)) {
                    if(hb != nullptr) {
                        for(auto *p : hb->pads) {
                            if(!p->hasFlag("VAB_LAUNCH_PAD")) { continue; }
                            // Unique id: two pads may share a display name.
                            ImGui::PushID(p->id.c_str());
                            /* [runway] / [pad] (#1282): the tag pays here -- the
                               flag decides the spawn pose; siteName keeps p->id. */
                            const std::string row = siteRowLabel(*p);
                            if(ImGui::Selectable(row.c_str(),
                                                 g.vab.siteName == p->id)) {
                                g.vab.siteName = p->id;
                            }
                            ImGui::PopID();
                        }
                    }
                    ImGui::EndCombo();
                }
            }
        }
        ImGui::SameLine();
        if(ImGui::Button("LAUNCH")) { vabLaunch(g); }
    });

    /* The other raw window in this file, so the same rule as the Palette's: the seed is
       reference DPI and nothing else scales it, or the rows outgrow the frame (#1551). */
    ImGui::SetNextWindowPos(ImVec2(8.0f * g.ui_scale, 8.0f * g.ui_scale), ImGuiCond_Once);
    // Resizable: default size at creation, then the user owns the size.
    ImGui::SetNextWindowSize(ImVec2(340.0f * g.ui_scale, 410.0f * g.ui_scale),
                             ImGuiCond_FirstUseEver);
    ImGui::Begin("VAB", nullptr);
    ImGui::Text("Vehicle: %s (%d parts)", g.vab.build.name.c_str(),
                (int)g.vab.build.parts.size());
    /* #499: the stability of THIS ASSEMBLY, asked before it meets the air: the
       flight lift loop's own law (drag.h::LiftSlopeSum) at straight-ahead flow, so
       a tail mounted ahead of the wings fails at the bench. Crewed as the launch
       will be (each seat costs one pad suit). It cannot see stall droop or
       rotation -- only the flight number shows that. */
    {
        StaticBuilding *pad = homeCrewPad(g.sys);
        const Part *suit = (pad != nullptr && !pad->crew.empty())
                         ? pad->crew.front() : nullptr;
        const double occupant = (suit != nullptr && suit->def != nullptr)
                              ? partLoadMass(*suit->def) : 0.0;
        const BuildStability stab = buildStability(g.vab.build, occupant,
                                                   g.args.drag_cd,
                                                   g.args.hull_lift_scale);
        if(stab.valid) {
            /* Same +-0.005 verdict as the flight window's SM row (#1106): one law
               must not call the same margin "restoring" and "(neutral)". */
            uiText("Aero: CLa %.1f m2/rad  SM %+.2fm %s",
                        stab.slope, stab.margin,
                        stab.margin > 0.005
                            ? "restoring"
                            : (stab.margin < -0.005 ? "diverging" : "neutral"));
        } else {
            /* Dashed, not zeroed: LiftSlopeSum::usable refuses to quote where the
               average of a cancelled sum landed (#454's lie). Registered like the
               row above so the pair has one channel (#601). */
            uiTextDisabled("Aero: CLa %.1f m2/rad  SM -", stab.slope);
        }
        /* #1108: hull lift priced through the flight pass's own silhouette chain,
           so the pad and the flight answer with one law. The row stays because the
           split is the fact a builder cannot guess: an entirely-shadowed hull shows
           the air nothing, so two opted-in hulls can price as ONE (res/ships/
           two_hulls.json). The pad poses alpha 0, no wind, and projects parts on
           the pad -- not the parts in flight. */
        if(stab.hullParts > 0) {
            uiText("Aero: hulls %d of %d lift, CLa %.1f",
                   stab.hullSeen, stab.hullParts, stab.hullSlope);
        }
    }
    /* #644: the electrical counterpart of the Aero row -- buildPower() sums the
       same accessors powerTick() does (#575), so a term is never stated two ways.
       Rows stay near the Aero row's length: the window opens 340px and imgui
       clips rather than wraps. The presence test is Vehicle::ecSystemPresent's.
       One term has no watt spelling on the pad: a solar panel's watts are the hull's
       star sample, which the VAB does not have, so it shows as an aperture (#1050). */
    {
        const BuildPower pw = buildPower(g.vab.build);
        if(Vehicle::ecSystemPresent(pw.genW, pw.constW, pw.storeWh, pw.apertureM2)) {
            /* Whole watts: this is a build-time estimate, and quoting the debug block's
               decimals would only invite reading the two printings as one. */
            uiText("EC: gen %.0f W  const %.0f W  store %.0f Wh",
                   pw.genW, pw.constW, pw.storeWh);
            if(pw.apertureM2 > 0.0) {
                /* Says "no sun here" because both verdicts below are struck without it:
                   a panelled hull may well pay all of that in flight, and the pad cannot
                   know which way it will point. */
                uiText("EC: solar %.1f m^2 (no sun on the pad)", pw.apertureM2);
            }
            /* Rated, and saying so: #642's gate weighs the rating, while the bill is
               whatever the drums deliver, which no build screen can know. */
            uiText("EC: wheels %.0f W rated", pw.wheelRatingW);
            /* Verdicts, only when bad. First: the at-rest balance (a hull that
               commands nothing bills no drums, #647). Guarded at 1 W because the
               row prints whole watts -- a sub-watt drain would read "drains 0 W". */
            if(const double burn = pw.constW - pw.genW; burn >= 1.0) {
                uiText("EC: at rest drains %.0f W, %.0f h aboard", burn, pw.storeWh / burn);
            }
            /* Second: powerTick's own gate (gen must cover const + rated drums) at
               the worst the drums can ask. Over that line a hull still steers, on
               its store, until the brown-out latch closes it (#642, #654). */
            if(const double need = pw.constW + pw.wheelRatingW; pw.genW < need) {
                if(pw.storeWh > 0.0) {
                    uiText("EC: full drums need %.0f W, store runs them", need);
                } else {
                    uiText("EC: full drums need %.0f W, nothing stored", need);
                }
            }
        }
    }
    // Parts are selected by clicking them in the 3D view; the panel below acts on that
    // selection.
    if(g.vab.selected >= 0 && (size_t)g.vab.selected < g.vab.build.parts.size()) {
        ImGui::Separator();
        const int sel = g.vab.selected;
        BuildPart &bp = g.vab.build.parts[(size_t)sel];
        const char *selName = bp.def != nullptr ? bp.def->label().c_str() : "?";
        ImGui::Text("selected: %s (%s)", bp.id.c_str(), selName);
        /* THE ENGINE'S OWN SWITCHES (#1554): the two the in-flight part window carries,
           authored here so a hull comes with its engine config. They reach the delta-v
           table as they reach the laws: a cold engine is carried mass, not a burn. */
        if(bp.def != nullptr && bp.def->isThruster()) {
            bool on = funcSwitchedOn(bp.funcs_off, kFuncThrust);
            if(ImGui::Checkbox("Thrust##vab", &on)) { funcSwitch(bp.funcs_off, kFuncThrust, on); }
            const bool gimballed = bp.def->gimbal_max > 0.0;
            ImGui::BeginDisabled(!gimballed || !on);
            bool vec = funcSwitchedOn(bp.funcs_off, kFuncVector);
            if(ImGui::Checkbox("Thrust vectoring##vab", &vec)) {
                funcSwitch(bp.funcs_off, kFuncVector, vec);
            }
            ImGui::EndDisabled();
            if(!gimballed) { ImGui::TextDisabled("no gimbal on this engine"); }
            if(bp.health != kPartHealthFull) {
                ImGui::Text("Health: %d/%d", bp.health, kPartHealthFull);
            }
        }
        if(sel == 0) {
            ImGui::TextDisabled("root -- cannot rotate or delete");
        } else {
            const bool srf = (bp.attach == AttachMode::Surface);
            if(ImGui::Button("-5##rot")) { g.vab.build.rotatePart(sel, -5.0); }
            ImGui::SameLine();
            if(ImGui::Button("+5##rot")) { g.vab.build.rotatePart(sel, +5.0); }
            ImGui::SameLine();
            ImGui::Text("%s roll: %.0f deg", srf ? "surface" : "stack",
                        srf ? bp.roll : bp.angle);
            int st = bp.stage;
            ImGui::SetNextItemWidth(60);
            if(ImGui::InputInt("stage##sel", &st, 1, 1)) {
                /* Clamped at both ends: a label outside the ship's own sequence
                   becomes the top of its staging order (vehicle.cpp finalize).
                   #517 removed the cost reason for this ceiling, not the reason. */
                st = std::clamp(st, 1, kMaxStage);
                if(st != bp.stage) {
                    /* Recorded by ID, not `sel`: the ops under this box swap the
                       parts vector (#1013). `typed` makes a held arrow one undo. */
                    recordStagingEdit(g.vab.stagingUndo, {{sel, bp.id, bp.stage, st}}, true);
                    bp.stage = st;
                }
            }
            // The vab ops swap the parts vector (the bp reference dies with it).
            if(ImGui::Button("Detach subtree")) { vabDetachSelected(g); }
            ImGui::SameLine();
            if(ImGui::Button("Delete##sel")) { vabDeleteSelected(g); }
        }
    }
    ImGui::Separator();
    /* Fuel links: virtual from->to edges (no pose, no stage), added with a two-click 3D
       pick. */
    if(ImGui::Button(g.vab.linkMode ? "Cancel fuel link" : "Add fuel link")) {
        g.vab.linkMode = !g.vab.linkMode;
        g.vab.linkFromId.clear();
    }
    if(g.vab.linkMode) {
        if(g.vab.linkFromId.empty()) {
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.3f, 1.0f),
                               "click the SOURCE part (fuel flows out of it)");
        } else {
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.3f, 1.0f),
                               "%s feeds ... click the DESTINATION",
                               g.vab.linkFromId.c_str());
        }
    }
    for(size_t i = 0; i < g.vab.build.fuelLinks.size(); i++) {
        const BuildShip::FuelLink &fl = g.vab.build.fuelLinks[i];
        char label[256];
        snprintf(label, sizeof(label), "%s -> %s##fl%d", fl.from.c_str(),
                 fl.to.c_str(), (int)i);
        const bool sel = (g.vab.linkSel == (int)i);
        if(ImGui::Selectable(label, sel)) {
            g.vab.linkSel = sel ? -1 : (int)i;
            g.vab.selected = -1;
        }
        if(ImGui::IsItemHovered()) { hoveredLink = (int)i; }
    }
    if(g.vab.linkSel >= 0 && (size_t)g.vab.linkSel < g.vab.build.fuelLinks.size()) {
        if(ImGui::Button("Delete link")) { vabDeleteSelected(g); }
    }
    ImGui::Separator();
    /* Subassemblies: multi-part subtrees detached instead of deleted (Del); a lone part
       just deletes. Arming one places COPIES of the whole tree. */
    ImGui::Text("Subassemblies");
    int dropAsm = -1;
    for(size_t i = 0; i < g.vab.subassemblies.size(); i++) {
        const VabState::Subassembly &sa = g.vab.subassemblies[i];
        char label[256];
        snprintf(label, sizeof(label), "%s (%d parts)##asm%zu", sa.name.c_str(),
                 (int)sa.ship.parts.size(), i);
        const bool armed = (g.vab.armedAsm == (int)i);
        if(ImGui::Selectable(label, armed)) {
            if(armed) {
                g.vab.armedAsm = -1;
            } else {
                g.vab.armedAsm = (int)i;
                g.vab.armed.clear();      // exclusive with a catalog part
                g.vab.ghostRoll = 0.0;
            }
        }
        ImGui::SameLine();
        char xl[32];
        snprintf(xl, sizeof(xl), "x##asm%zu", i);
        if(ImGui::SmallButton(xl)) { dropAsm = (int)i; }
    }
    if(dropAsm >= 0) {   // erase AFTER the loop (indices drive the widgets)
        g.vab.subassemblies.erase(g.vab.subassemblies.begin() + dropAsm);
        if(g.vab.armedAsm == dropAsm) { g.vab.armedAsm = -1; }
        else if(g.vab.armedAsm > dropAsm) { g.vab.armedAsm--; }
    }
    if(g.vab.subassemblies.empty()) {
        ImGui::TextDisabled("select a part with children -> Detach (Del)");
    } else if(g.vab.armedAsm >= 0) {
        ImGui::TextColored(ImVec4(0.6f, 1.0f, 0.6f, 1.0f),
                           "placing copies -- hover a port/surface, LMB; Esc stops");
    }
    ImGui::End();

    // Palette: arm a catalog part, then hover the ship and LMB to place it (snaps to the
    // hovered stack port, or surface-attaches). Hover/ghost targeting comes from the 3D
    // pick, so list hover must not overwrite g.vab.hover.
    /* 300 wide, not the old 280: the row carries the part's behavior tags (#1551) and at
       280 the two-tag rows truncated. No wider: a bed at 1280x720 clicks the 3D view at
       x=960, and a panel whose left edge passes that point covers what the case aims at. */
    const float us = g.ui_scale;   // seed is reference DPI: a raw Begin, so no seed_scale
    ImGui::SetNextWindowPos(ImVec2(ImGui::GetIO().DisplaySize.x - 310.0f * us, 8.0f * us),
                            ImGuiCond_Once);
    // Resizable: default size at creation, then the user owns it. A negative child height
    // is an offset from the bottom edge. The list is reserved at its max so the window
    // needs no scrollbar.
    ImGui::SetNextWindowSize(ImVec2(300.0f * us,
                                    std::min(660.0f * us,     // capped: 660x2 leaves 1080
                                             ImGui::GetIO().DisplaySize.y - 16.0f)),
                             ImGuiCond_FirstUseEver);
    ImGui::Begin("Palette", nullptr);
    /* The child is the window minus the block below, so a row added there has to be counted
       here or it walks off the bottom -- the New Game sheet's bug (#1560). Counted at the live
       font, the armed part's wrapped tag run measured rather than assumed. */
    const bool asmArmed = g.vab.armedAsm >= 0
        && (size_t)g.vab.armedAsm < g.vab.subassemblies.size();
    const bool partArmed = !g.vab.armed.empty() && !asmArmed;
    float rows = 6.0f;    // Symmetry, its 8 buttons, two checkboxes, armed line, hint
    float tag_rows = 0.0f;
    if(partArmed) {
        const PartDef *ad = g.parts.find(g.vab.armed);
        if(ad != nullptr && !ad->behaviors.empty()) {
            tag_rows = std::ceil(ImGui::CalcTextSize(ad->behaviors.c_str(), nullptr, true,
                                                     ImGui::GetContentRegionAvail().x).y
                                 / ImGui::GetTextLineHeight());
        }
    }
    if(g.vab.ghostValid) { rows += 1.0f + (g.vab.symmetry > 1 ? 1.0f : 0.0f); }
    const float below = rows * std::max(ImGui::GetTextLineHeightWithSpacing(),
                                        ImGui::GetFrameHeightWithSpacing())
                      + tag_rows * ImGui::GetTextLineHeightWithSpacing()
                      + ImGui::GetStyle().ItemSpacing.y + 1.0f;
    /* A frame saved at a smaller DPI keeps that height across the DPI change, so grow it to
       what the content needs. Grow only, and not past the screen: a player's taller frame
       wins, and a shorter one cannot show the block whatever the game does with it. */
    const float need = ImGui::GetFrameHeight() + 2.0f * ImGui::GetStyle().WindowPadding.y
                     + below + 3.0f * ImGui::GetTextLineHeight();
    if(ImGui::GetWindowSize().y < need) {
        ImGui::SetWindowSize(ImVec2(ImGui::GetWindowSize().x,
                                    std::min(need, ImGui::GetIO().DisplaySize.y - 16.0f)));
    }
    ImGui::BeginChild("palette_parts", ImVec2(0.0f, -below), true);
    for(size_t i = 0; i < g.parts.parts.size(); i++) {
        const PartDef &pd = g.parts.parts[i];
        if(pd.fuel_link) { continue; }
        /* A kerbal is a person, not a component: it belongs to a seat or to the
           roster, never to a build. Offering it lets a player root a ship on one
           and reach a state the spawner refuses (a Kerbal vehicle is one part). */
        if(pd.type == "kerbal") { continue; }
        const bool armed = (g.vab.armed == pd.name);
        // Display name (falling back to the machine id); the ##id keeps the ImGui id unique.
        char lbl[256];
        snprintf(lbl, sizeof(lbl), "%s##%s",
                 pd.label().c_str(),
                 pd.name.c_str());
        if(ImGui::Selectable(lbl, armed)) {
            g.vab.armed = armed ? std::string("") : pd.name;
            g.vab.armedAsm = -1;     // exclusive with a subassembly
            g.vab.ghostRoll = 0.0;   // a fresh part starts unrolled
        }
        /* What it DOES, dim on the same row (#1551), derived from the def so it cannot
           disagree with the fields the laws read. Selectable draws its label at CursorPos
           with no frame inset, and SameLine(n) counts from the window edge: hence padding. */
        if(!pd.behaviors.empty()) {
            const float lx = ImGui::GetStyle().WindowPadding.x
                           + ImGui::CalcTextSize(pd.label().c_str()).x + 10.0f;
            ImGui::SameLine(lx);
            uiTextDisabled("%s",
                           fitTagRun(pd.behaviors,
                                     ImGui::GetContentRegionAvail().x).c_str());
        }
    }
    ImGui::EndChild();
    ImGui::Separator();
    /* The block's rows go through uiText*, not ImGui::Text: only the wrappers register a row
       with the harness (uiinput.cpp's registerTextRow), so a bed can name them. The fit itself
       is pinned by the [vab] line below, since --ui-list cannot see a frame edge. */
    // Radial symmetry for SURFACE placing: N copies ringing the hovered parent's long
    // axis. Stack ports are singletons, so it does not apply there.
    uiText("Symmetry");
    for(int n = 1; n <= 8; n++) {
        if(n > 1) { ImGui::SameLine(0, 3); }
        char lbl[12];
        snprintf(lbl, sizeof(lbl), "%d##sym", n);
        if(ImGui::Selectable(lbl, g.vab.symmetry == n, 0, ImVec2(21, 0))) {
            g.vab.symmetry = n;
        }
    }
    ImGui::Checkbox("Snap distance 10cm (Alt bypasses)", &g.vab.snapLen);
    ImGui::Checkbox("Snap angle 10deg (Alt bypasses)", &g.vab.snapAng);
    if(asmArmed || !g.vab.armed.empty()) {
        if(asmArmed) {
            uiText("armed: %s",
                   g.vab.subassemblies[(size_t)g.vab.armedAsm].name.c_str());
        } else {
            // g.vab.armed holds the catalog id; show its display name.
            const PartDef *ad = g.parts.find(g.vab.armed);
            uiText("armed: %s",
                   ad != nullptr ? ad->label().c_str() : g.vab.armed.c_str());
            /* The whole run, wrapped: the list row cuts it at the window edge and the
               tail is the part no player can guess (holds science, ladder). */
            if(ad != nullptr && !ad->behaviors.empty()) {
                ImGui::PushTextWrapPos(0.0f);
                uiTextDisabled("%s", ad->behaviors.c_str());
                ImGui::PopTextWrapPos();
            }
        }
        if(g.vab.ghostValid) {
            uiText("roll: %.0f deg (Q/E)", g.vab.ghostRollUsed);
            if(g.vab.symmetry > 1) {
                if(g.vab.ghostSurface) {
                    uiText("placing x%d around the parent axis",
                           1 + (int)g.vab.ghostClones.size());
                } else {
                    uiTextDisabled("stack port: symmetry n/a");
                }
            }
        }
        if(g.vab.build.parts.empty()) {
            uiTextDisabled("LMB: anchor the ROOT at the origin");
        } else {
            uiTextDisabled("hover a port/surface, LMB to place");
        }
    } else {
        uiTextDisabled("pick a part to arm");
    }
    /* Rows are counted, not guessed, so SUSTAINED overflow means the frame cannot grow: the
       screen is shorter than this DPI's rows. One frame is normal -- clicking a row arms a part
       after this frame's budget was read. --ui-list cannot see a frame edge, so this says so. */
    static int overFrames = 0;
    const float over = ImGui::GetItemRectMax().y
                     - (ImGui::GetWindowPos().y + ImGui::GetWindowSize().y);
    overFrames = over > 0.0f ? overFrames + 1 : 0;
    if(overFrames == 30) {
        printf("[vab] palette block sits %.0f px past its frame at ui_scale %.2f"
               " -- lower the DPI or drag the window taller\n", over, us);
    }
    ImGui::End();

    // The part dossier, if a part was right-clicked (vabPickPart).
    drawVabPartWindow(g);

    /* Staging table: one row per stage period (flight order), with vacuum delta-v and TWR
       against the SURFACE GRAVITY OF THE BODY THIS BUILD LAUNCHES FROM (fuel links
       honoured). The gravity follows the top bar's launch-body dropdown, not home: the
       min-TWR "cannot lift off" verdict belongs to the launch body. */
    /* The launch body, resolved outside the window: the cache refresh below needs
       gLaunch even when the Staging window is closed, because the fuel-link overlay
       draws either way. */
    TerrainBody *lbody = g.sys.home;
    if(!g.vab.bodyName.empty()) {
        if(TerrainBody *b = g.sys.find(g.vab.bodyName)) { lbody = b; }
    }
    /* No fallback gravity: the loader refuses a system whose home body is missing
       (system.cpp), so a null launch body is a bug here, not a world to print a
       made-up 9.81 for. */
    assert(lbody != nullptr);
    const double gLaunch = lbody != nullptr ? lbody->g : 0.0;
    /* One signature per frame, whichever reader asks first. Memoising is only sound
       while nothing between the two readers edits the build: the two whole-stack
       buttons sit above the cache call (they write before it takes the key), the
       ladder sets `ladderEdited` and the frame drops the memo (#1022 review). */
    uint64_t frameSig = 0;
    bool frameSigDone = false;
    auto frameSigOnce = [&]() {
        if(!frameSigDone) {
            frameSigDone = true;
            frameSig = stagingSignature(g.vab.build, gLaunch, g.args.exhaust_scale);
        }
        return frameSig;
    };
    /* The ladder (#1022): one rung per label, bottom-up the way the rocket stands --
       the FIRST press at the bottom rung. Drawn BEFORE the Delta-v table because
       draw order is call order (uiwins.h:21) and this window writes to the build,
       so it takes the frame's signature first. */
    bool ladderEdited = false;
    drawWin(g, W_Staging, [&] {
        /* Rows set this as the mouse passes them; clearing it at the top of the body is what
           stops a tint outliving the row it came from. */
        g.vab.listHover = -1;
        if(g.vab.build.parts.empty()) {
            ImGui::TextDisabled("empty build -- place a part");
            return;
        }
        /* The two whole-stack buttons (#1012, #1013): they answer a different
           question than the part's number box, and the undo covers both. */
        if(ImGui::Button("Auto-stage")) {
            StagingPlan plan = autoStage(g.vab.build, g.vab.fuelStaging, g.vab.stageFromScratch);
            /* A plan's note runs past 160 characters -- twice the screen in the
               toast font (#1027) -- so the banner says what happened and the note
               goes to the log under [autostage], NOT [toast] (which the e2e `toast`
               list reads as "what the player saw"). */
            auto logNotes = [&plan] {
                for(const std::string &n : plan.notes) { printf("[autostage] %s\n", n.c_str()); }
                fflush(stdout);
            };
            if(!plan.applied) {
                /* The build is untouched, so Undo still points at the player's own
                   last edit. Two verdicts: no decoupler is not broken, it is a
                   single stage. */
                if(plan.refusal == StagingPlan::Refusal::NoDecoupler) {
                    g.toast("Auto-stage: this ship has no decoupler to split");
                } else {
                    g.toast("Can't auto-stage this ship");
                }
                logNotes();
            } else if(plan.changes.empty()) {
                g.toast("Auto-stage: those labels already match the stack");
                logNotes();
            } else {
                /* The plan IS the undo record. Not `typed`: one Ctrl+Z must not take
                   back the player's own retype above it. */
                const int moved = (int)plan.changes.size();
                recordStagingEdit(g.vab.stagingUndo, std::move(plan.changes), false);
                g.toast("Auto-staged %d part%s from the stack -- Ctrl+Z to take it back",
                        moved, moved == 1 ? "" : "s");
                logNotes();
            }
        }
        ImGui::SameLine();
        /* The stack is read BEFORE the click: taking the last edit back empties it,
           and EndDisabled() would never run -- imgui asserts on that. */
        const bool canUndo = !g.vab.stagingUndo.empty();
        if(!canUndo) { ImGui::BeginDisabled(); }
        if(ImGui::Button("Undo staging")) { vabUndoStaging(g); }
        if(!canUndo) { ImGui::EndDisabled(); }
        ImGui::SameLine();
        /* The chord read out of the key map, not spelled out: the slot is rebindable. */
        {
            const auto &bb = g.binds.perSlot[(size_t)Slot::UndoStaging];
            ImGui::TextDisabled("%s", bb.empty() ? "(unbound)" : bindLabel(bb[0]).c_str());
        }
        /* Two switches under the buttons (#1035, #1031). Both always drawn: a
           control that appears and disappears is one the player cannot find. */
        bool scratch = g.vab.stageFromScratch;
        if(ImGui::Checkbox("Stage from scratch", &scratch)) { g.vab.stageFromScratch = scratch; }
        /* Where Auto-stage should read the press order from -- the fuel chain's drain order, or the
           part tree's depth. The link count beside it explains a switch that changes nothing on a
           single-chain ship. */
        bool fs = g.vab.fuelStaging;
        if(ImGui::Checkbox("Fuel link staging", &fs)) { g.vab.fuelStaging = fs; }
        ImGui::SameLine();
        const int nLinks = (int)g.vab.build.fuelLinks.size();
        ImGui::TextDisabled("%d fuel link%s", nLinks, nLinks == 1 ? "" : "s");
        ensureStagingCache(g, frameSigOnce(), gLaunch);
        const std::vector<StagingLabel> &grp = g.vab.stagingGroups;
        if(grp.empty()) { return; }
        /* The groups hold raw indices into parts -- the same tripwire as the overlay's
           partIndex memo (#527): count them BEFORE the loop, or the assert is a
           post-mortem, not a guard. */
        size_t grouped = 0;
        for(const StagingLabel &L : grp) { grouped += L.parts.size(); }
        assert(grouped == g.vab.build.parts.size());
        if(ImGui::BeginTable("staging_ladder", 3,
                             ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg
                             | ImGuiTableFlags_SizingStretchProp)) {
            /* No scroll bar, deliberately: a scrollable table registers rows under
               staging_ladder_<hash> ids, and a --ui-click path built on a hash
               breaks whenever the table changes shape. */
            ImGui::TableSetupColumn("Stage", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 26.0f);
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 26.0f);
            /* Ascending, so the first press lands on the bottom rung (#1022). */
            for(size_t gi = 0; gi < grp.size(); gi++) {
                const StagingLabel &L = grp[gi];
                char bid[64];
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                uiText("label %d", L.stage);
                ImGui::TableNextColumn();
                snprintf(bid, sizeof bid, "^##rung%d", L.stage);
                if(ImGui::SmallButton(bid)) {
                    vabStepStageRung(g, L.stage, -1);
                    ladderEdited = true;
                }
                ImGui::TableNextColumn();
                snprintf(bid, sizeof bid, "v##rung%d", L.stage);
                if(ImGui::SmallButton(bid)) {
                    vabStepStageRung(g, L.stage, +1);
                    ladderEdited = true;
                }
                for(size_t k = 0; k < L.parts.size(); k++) {
                    const int idx = L.parts[k];
                    const BuildPart &bp = g.vab.build.parts[(size_t)idx];
                    /* Only the parts that answer at a press; a label on anything else
                       fires nothing. Not inert at the ladder's ends (#1023). */
                    if(stageRoles(bp.def) == 0u) { continue; }
                    bool rowHover = false;
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    /* The display label; the id rides the REGISTRY only (uiTextId,
                       #1022) -- two rows of the same def would register identically. */
                    uiTextId(bp.def != nullptr ? bp.def->label().c_str() : "?",
                             bp.id.c_str());
                    if(ImGui::IsItemHovered()) { rowHover = true; }
                    ImGui::TableNextColumn();
                    snprintf(bid, sizeof bid, "^##%s", bp.id.c_str());
                    if(ImGui::SmallButton(bid)) {
                        vabStepStage(g, idx, -1);
                        ladderEdited = true;
                    }
                    if(ImGui::IsItemHovered()) { rowHover = true; }
                    ImGui::TableNextColumn();
                    snprintf(bid, sizeof bid, "v##%s", bp.id.c_str());
                    if(ImGui::SmallButton(bid)) {
                        vabStepStage(g, idx, +1);
                        ladderEdited = true;
                    }
                    /* The whole row, not just the name: the buttons are where the hand
                       is, and a tint that drops out there reads as a wrong part. */
                    if(ImGui::IsItemHovered()) { rowHover = true; }
                    if(rowHover) { g.vab.listHover = idx; }
                }
            }
            ImGui::EndTable();
        }
    });
    /* A step button writes AFTER this window takes the frame's key, so hand the
       change on instead of letting later readers reuse a pre-click signature. The
       ladder shows the rung the part left until next frame: cheaper than
       rebuilding the groups twice per click. */
    if(ladderEdited) { frameSigDone = false; }

    /* What each stage COSTS (#948). The labels themselves, the parts that answer at each
       and the verdicts on the ordering all moved out of this window (#1022, #1010): a
       read-out and an editor want different shapes. */
    drawWin(g, W_DeltaV, [&] {
        char gbuf[32];
        ImGui::Text("TWR on %s  (g = %s)",
                    lbody != nullptr ? lbody->name.c_str() : "?",
                    fmt_accel(gLaunch, gbuf, sizeof gbuf));
        if(g.vab.build.parts.empty()) {
            ImGui::TextDisabled("empty build -- place a part");
            return;
        }
        /* Recompute only when the build changed (#293): the burn sim is the most
           expensive thing in the editor. The signature hashes exactly what
           computeStaging reads, so an edit that cannot move a number (a rotate)
           correctly misses the cache refresh. */
        ensureStagingCache(g, frameSigOnce(), gLaunch);
        const std::vector<StageRow> &rows = g.vab.stagingRows;
        if(rows.empty()) {
            ImGui::TextDisabled("nothing to stage");
            return;
        }
        if(ImGui::BeginTable("staging_table", 5,
                             ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg
                             | ImGuiTableFlags_SizingStretchSame)) {
            ImGui::TableSetupColumn("Stage", ImGuiTableColumnFlags_WidthFixed, 48.0f);
            ImGui::TableSetupColumn("dv m/s", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("min TWR", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("max TWR", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("mass kg", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableHeadersRow();
            double totalDv = 0.0;
            /* Bottom-up: rows[] is FLIGHT order (rows[0] is the first press), so
               back-to-front puts the boosters at the bottom, the way the rocket
               stands (#1022). */
            for(size_t i = rows.size(); i-- > 0;) {
                const StageRow &r = rows[i];
                totalDv += r.deltaV;
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                /* The label cell registers, the numbers do not: a stage number is
                   the one cell unique per row, and plain Text is invisible to
                   --ui-list (uiinput.cpp). */
                uiText("%d%s", r.stage, r.drops ? "" : " *");
                ImGui::TableNextColumn();
                uiText("%.0f", r.deltaV);
                ImGui::TableNextColumn();
                if(r.minTWR > 0.0) {
                    // Red when the stack cannot lift off the pad.
                    if(r.minTWR < 1.0) {
                        ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.35f, 1.0f),
                                           "%.2f", r.minTWR);
                    } else {
                        ImGui::Text("%.2f", r.minTWR);
                    }
                } else {
                    ImGui::TextDisabled("--");
                }
                ImGui::TableNextColumn();
                if(r.maxTWR > 0.0) {
                    ImGui::Text("%.2f", r.maxTWR);
                } else {
                    ImGui::TextDisabled("--");
                }
                ImGui::TableNextColumn();
                ImGui::Text("%.0f -> %.0f", r.massStart, r.massEnd);
            }
            ImGui::EndTable();
            ImGui::Text("total dv: %.0f m/s", totalDv);
            ImGui::TextDisabled("* final burn (no separation)");
            /* The order verdicts (#1010) stayed in validateStaging, reached via
               --stage-dump / --fleet-report; the by-label view (#1011) is the
               Staging window now (#1022). */
        }
    });

    /* Fuel-link overlay lines (drawn last, foreground layer: always on top, no depth
       test). Flow reads from a dimmed source half, a bright destination half, an arrowhead. */
    if(g.camera != nullptr && !g.vab.build.fuelLinks.empty()) {
        /* Cached lookups, not a scan per link (#527): both arms resolve every link
           to the same pair of parts, which is what makes the comparison mean anything. */
        ensureStagingCache(g, frameSigOnce(), gLaunch);
        /* Memoised signature: sound only while nothing between the two readers
           edits the build. Tripwire: a stale key leaves indices past `parts`. */
        assert(g.vab.partIndex.size() == g.vab.build.parts.size());
        ImDrawList *dl = ImGui::GetForegroundDrawList();
        for(size_t i = 0; i < g.vab.build.fuelLinks.size(); i++) {
            const BuildShip::FuelLink &fl = g.vab.build.fuelLinks[i];
            const BuildPart *from = nullptr, *to = nullptr;
            std::unordered_map<std::string, int>::const_iterator kf = g.vab.partIndex.find(fl.from);
            std::unordered_map<std::string, int>::const_iterator kt = g.vab.partIndex.find(fl.to);
            if(kf != g.vab.partIndex.end()) { from = &g.vab.build.parts[(size_t)kf->second]; }
            if(kt != g.vab.partIndex.end()) { to = &g.vab.build.parts[(size_t)kt->second]; }
            if(from == nullptr || to == nullptr) { continue; }
            double ax = 0, ay = 0, bx = 0, by = 0;
            if(!projectPixel(g, from->localPos, ax, ay)) { continue; }
            if(!projectPixel(g, to->localPos, bx, by)) { continue; }
            const ImVec2 A((float)ax, (float)ay), B((float)bx, (float)by);
            const ImVec2 mid((A.x + B.x) * 0.5f, (A.y + B.y) * 0.5f);
            const float len = sqrtf((B.x - A.x) * (B.x - A.x)
                                    + (B.y - A.y) * (B.y - A.y));
            const bool hl = (g.vab.linkSel == (int)i) || (hoveredLink == (int)i);
            const ImU32 dimC = hl ? IM_COL32(120, 200, 255, 130)
                                  : IM_COL32(255, 190, 60, 80);
            const ImU32 litC = hl ? IM_COL32(150, 215, 255, 255)
                                  : IM_COL32(255, 200, 60, 220);
            const float th = hl ? 3.0f : 2.0f;
            dl->AddLine(A, mid, dimC, th);
            dl->AddLine(mid, B, litC, th);
            if(len > 24.0f) {
                const ImVec2 d((B.x - A.x) / len, (B.y - A.y) / len);
                const ImVec2 p(-d.y, d.x);
                dl->AddTriangleFilled(
                    ImVec2(mid.x + d.x * 10.0f, mid.y + d.y * 10.0f),
                    ImVec2(mid.x - d.x * 2.0f + p.x * 6.0f,
                           mid.y - d.y * 2.0f + p.y * 6.0f),
                    ImVec2(mid.x - d.x * 2.0f - p.x * 6.0f,
                           mid.y - d.y * 2.0f - p.y * 6.0f),
                    litC);
            }
        }
    }
}

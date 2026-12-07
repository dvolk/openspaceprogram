// The window table: one WinDef per imgui window (layout + scene membership).

#include "uiwins.h"

#include <algorithm>   // std::max

#include "game.h"    // Game
#include "scene.h"   // curScene

/* Designated array initializers ([W_Orbital] = ...) so an entry cannot drift
   from its enum value. C++20 standardises them for aggregates but not array
   indices, hence the -Wpedantic suppression. */

// The 2:1 map fills the content width (gameui.cpp), so height is derived from width
// here -- locking the ratio, not just a floor. The chrome row count below mirrors the
// body's rows -- keep in sync.
static void surfaceMapSize(ImGuiSizeCallbackData *d) {
    const ImGuiStyle &s = ImGui::GetStyle();
    const float frame = ImGui::GetFrameHeight();   // a framed row (the title bar too)
    const float text = ImGui::GetTextLineHeight();
    const float isp = s.ItemSpacing.y;
    const float map_h =
        std::max(0.0f, d->DesiredSize.x - 2.0f * s.WindowPadding.x) * 0.5f;
    d->DesiredSize.y = s.WindowPadding.y * 2.0f
        + frame                // title bar
        + 3.0f * (frame + isp) // body combo + button row + checkbox row
        + (map_h + isp)        // the map itself
        + (text + isp);        // caption row: cursor readout
}

/* A MAXIMUM on whatever size the window asks for, including a content fit: imgui
   applies constraints after auto-fit, so this is what turns an over-tall window's
   overflow into a scroll range instead of rows off the bottom (#116, #1395). */
static void capToWorkArea(ImGuiSizeCallbackData *d) {
    const ImGuiViewport *vp = ImGui::GetMainViewport();
    const float margin = ui::Manager::Get().margin.y;
    const float cap = vp->WorkSize.y - 2.0f * margin;
    if(d->DesiredSize.y > cap) { d->DesiredSize.y = cap; }
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
const WinDef kWins[W_Count] = {
    // --- shared across scenes ---------------------------------------------
    /* Opened from the title / hub menu only: mid-flight saving is F5/F9, and the
       VAB / tracking station route through the hub (#378). inList stays false so
       the Windows panel cannot become a second menu. */
    [W_Settings] = {
        .name = "Settings", .label = "Settings",
        /* Bounded seed, NOT #1395's fit: a content fit shrinks the control column, not
           just the dead band, and a content-width Dummy does not bring it back.
           capToWorkArea caps the overflow either way (#116, #1433). */
        .opts = { .slot = ui::Slot::BottomCenter,
                  .initial_size = ImVec2(600.0f, 1000.0f),
                  .size_cb = &capToWorkArea, .closable = true,
                  .default_open = false },
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Controls] = {
        .name = "Controls", .label = "Controls",
        // ~1760px of content (66 slot rows): content-fit would push rows below the
        // viewport, unreachable. Bounded + capped, so the wheel brings them back.
        .opts = { .slot = ui::Slot::BottomCenter,
                  .initial_size = ImVec2(600.0f, 1000.0f),
                  .size_cb = &capToWorkArea, .closable = true,
                  .default_open = false },
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Debug] = {
        .name = "Game Debug", .label = "Game Debug",
        /* Content-fit up to 620x760 + the work area: a bounded seed left a dead
           760px frame over the title/hub menus, and a cut width is not flagged by
           --ui-list (#1391, #1395). Full-height rows need the wheel (#1388).
           open_centered=false: F1 is available at the title and hub too, where the
           root menu owns the middle (measured: three of its rows, #1434). */
        .opts = { .slot = ui::Slot::TopCenter, .max_size = ImVec2(620.0f, 760.0f),
                  .size_cb = &capToWorkArea, .closable = true,
                  .default_open = false, .open_centered = false },
        // F1: diagnostics overlay AND dev-only options (save.h roots). In every
        // scene set: the fixture-save options are needed before a game exists.
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Telemetry] = {
        .name = "Telemetry", .label = "Telemetry",
        // 2x2 plot grid, each cell ~half this width (#1388). capToWorkArea matters
        // here: uncapped, the series combos clip at a short viewport with no scroll
        // range. MiddleLeft is only a fallback -- closed by default, ui.h re-slots it.
        .opts = { .slot = ui::Slot::MiddleLeft, .initial_size = ImVec2(880.0f, 620.0f),
                  .size_cb = &capToWorkArea,
                  .closable = true, .default_open = false },
        // F2: flight overlay.
        .role = WinRole::Persistent, .inList = false,
    },
    [W_SaveLoad] = {
        .name = "Save/Load", .label = "Save / Load",
        .opts = { .slot = ui::Slot::Center, .initial_size = ImVec2(646.0f, 360.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Transient, .inList = false,
    },

    // --- flight ----------------------------------------------------------
    [W_Hud] = {
        .name = "HUD", .label = "Top HUD",
        // Docked panel: fixed chrome; still re-fits on a relayout (F10).
        // Open by default: the only place the calendar clock is drawn in flight.
        .opts = { .slot = ui::Slot::TopCenter, .fixed = true,
                  .default_open = true, .flags = ImGuiWindowFlags_NoTitleBar },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Windows] = {
        .name = "Windows", .label = "Windows",
        .opts = { .slot = ui::Slot::MiddleRight, .fixed = true, .closable = true,
                  .flags = ImGuiWindowFlags_NoTitleBar },
        // Chrome: this IS the panel, so no row for itself. TAB still hides it.
        .role = WinRole::Chrome, .inList = false,
    },
    [W_Orbital] = {
        .name = "Orbital", .label = "Orbit Info",
        .opts = { .slot = ui::Slot::TopLeft, .closable = true },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Surface] = {
        .name = "Surface", .label = "Surface Info",
        .opts = { .slot = ui::Slot::TopLeft, .right_of = "Orbital", .closable = true },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Resources] = {
        .name = "Resources", .label = "Resources",
        // Bars have no width of their own: pin to a 7-resource column
        // (fixed_width is in font-size units, so it tracks DPI).
        .opts = { .slot = ui::Slot::TopRight, .fixed_width = 2.0f * 7.0f,
                  .closable = true },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_OrbitalMap] = {
        .name = "Orbital Map", .label = "Orbit Map",
        .opts = { .slot = ui::Slot::BottomLeft, .initial_size = ImVec2(480.0f, 480.0f),
                  .closable = true },   // the map fills the window
        .role = WinRole::Persistent, .inList = true,
    },
    [W_SurfaceMap] = {
        .name = "Surface Map", .label = "Surface Map",
        // Height is locked to the width by surfaceMapSize (2:1 map + chrome), so the
        // initial y below is only a seed -- it gets overridden. Keep the width here.
        .opts = { .slot = ui::Slot::Center, .initial_size = ImVec2(520.0f, 382.0f),
                  .size_cb = &surfaceMapSize,
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_VesselInfo] = {
        .name = "Vessel Info", .label = "Vessel Info",
        .opts = { .slot = ui::Slot::BottomRight, .closable = true },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Systems] = {
        .name = "Systems", .label = "Systems",
        // #649: state and switches -- what is on, what it costs, what refuses.
        // Per-axis actuator figures live in Game Debug, so the flight windows
        // answer different questions. Closed by default: a panel you consult,
        // not an instrument you scan.
        .opts = { .slot = ui::Slot::BottomRight, .left_of = "Vessel Info",
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_ShipList] = {
        .name = "Ship List", .label = "Ship List",
        .opts = { .slot = ui::Slot::TopCenter, .closable = true,
                  .default_open = false },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Autopilot] = {
        .name = "Autopilot", .label = "Autopilot",
        .opts = { .slot = ui::Slot::Center, .left_of = "Windows", .closable = true,
                  .default_open = false },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Guidance] = {
        // The mission side of the autopilot (#612): what to ask for, Go/Cancel,
        // and what the flying mission is doing about it. Named Guidance because
        // Autopilot already means the slew holds above.
        .name = "Guidance", .label = "Guidance",
        // Anchored left of the Autopilot window that owns it; content-fit so the
        // readout rows that come and go with the mission are not folded under a
        // scrollbar. Type sections are padded to one height (gameui.cpp, #612).
        .opts = { .slot = ui::Slot::Center, .left_of = "Autopilot",
                  .closable = true, .default_open = false },
        // No Windows-panel row: the Autopilot window's checkbox is the route in,
        // as the Target window's is for Porkchop.
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Target] = {
        // Named for what it selects, not for what it computes: the plan itself
        // is opt-in, and a target is also just something to look at on the map.
        .name = "Target", .label = "Target",
        // Not auto-fit: stays where the user puts it as the solution appears.
        .opts = { .slot = ui::Slot::Center, .initial_size = ImVec2(420.0f, 328.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Porkchop] = {
        .name = "Porkchop", .label = "Porkchop",
        // initial_size fits the full heatmap so the image is not clipped.
        .opts = { .slot = ui::Slot::Center, .initial_size = ImVec2(480.0f, 700.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Recorder] = {
        // The flight recorder's history (#972): one graph over the trace samples,
        // for reading a flight. Telemetry stays debug-only, so this is the window
        // a player opens.
        /* BottomCenter between the map and the readouts. right_of is not
           decoration: ui::Window CENTRES a closed-by-default window with no
           anchor (ui.h), so the slot alone would be a lie on first open. Drawn
           after drawUIMap, which makes the anchor real. */
        .name = "Recorder", .label = "Recorder",
        .opts = { .slot = ui::Slot::BottomCenter, .right_of = "Orbital Map",
                  .initial_size = ImVec2(560.0f, 340.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Dock] = {
        /* Docking panel (#1026): an approach dial -- docking here is a
           third-person camera and nothing else, so the ring IS the axis-cone
           limit drawn, with the closing speed printed under it. Declared size,
           not content fit: the fit is ONE-SHOT (ui.h) and would size to whatever
           rows happened to be up on the frame it appears; instrumentRadius()
           (gameui.cpp) scales the ring with the window. Closed by default; not
           in the Windows panel (#1253) -- its checkbox is the TARGET window's. */
        // Two windows, two checkboxes (#1253): the HLS readout grew into an
        // instrument that cannot share the approach dial's square.
        .name = "Docking", .label = "Docking",
        .opts = { .slot = ui::Slot::TopRight, .below = "Resources",
                  .initial_size = ImVec2(451.0f, 470.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Hsi] = {
        /* Heading-and-landing window (#1243), split off Docking in #1253.
           TopLeft under the Surface readouts: it and the TARGET window (where
           the strip is picked) are used together, so they must not cover each
           other -- unlike the Orbital Map below it, which is read in a different
           phase. Declared rather than content-fit: the fit is ONE-SHOT (ui.h)
           and the refusal rows vary the width. Closed by default; its switch is
           the TARGET window's, like Docking's (#1253). */
        .name = "HSI", .label = "HSI",
        .opts = { .slot = ui::Slot::TopLeft, .below = "Surface",
                  .initial_size = ImVec2(451.0f, 470.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = false,
    },
    // --- title -----------------------------------------------------------
    [W_TitleMenu] = {
        .name = "Title Menu", .label = "Title Menu",
        .opts = { .slot = ui::Slot::Center, .fixed = true, .default_open = true },
        .role = WinRole::Root, .inList = false,
    },
    [W_NewGame] = {
        .name = "New Game", .label = "New Game",
        // Docked right so the two do not stack. initial_size is DPI-scaled (ui.h
        // Manager::seed_scale); capToWorkArea keeps a huge DPI on-screen.
        .opts = { .slot = ui::Slot::Center, .right_of = "Title Menu",
                  .initial_size = ImVec2(400.0f, 380.0f),
                  .size_cb = &capToWorkArea,
                  .closable = true, .default_open = false },
        .role = WinRole::Transient, .inList = false,
    },
    [W_Readme] = {
        .name = "Readme", .label = "Readme",
        .opts = { .slot = ui::Slot::Center, .left_of = "Title Menu",
                  .initial_size = ImVec2(470.0f, 620.0f),
                  .closable = true, .default_open = true },
        .role = WinRole::Persistent, .inList = false,
    },

    // --- space center hub ------------------------------------------------
    [W_SpaceCenterMenu] = {
        .name = "Game Menu", .label = "Game Menu",
        .opts = { .slot = ui::Slot::Center, .fixed = true, .default_open = true },
        .role = WinRole::Root, .inList = false,
    },
    [W_FlightSummary] = {
        .name = "Flight Summary", .label = "Flight Summary",
        // Recover Vessel's dialog; docked right so it does not stack.
        .opts = { .slot = ui::Slot::Center, .right_of = "Game Menu",
                  .initial_size = ImVec2(475.0f, 355.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Transient, .inList = false,
    },

    [W_SpaceCenterTopBar] = {
        .name = "Space Center TopBar", .label = "Space Center TopBar",
        // TAB hides it; no row in the Windows panel.
        .opts = { .slot = ui::Slot::TopCenter, .fixed = true, .default_open = true,
                  .flags = ImGuiWindowFlags_NoTitleBar },
        .role = WinRole::Chrome, .inList = false,
    },

    // --- tracking station ------------------------------------------------
    [W_TrackingMap] = {
        .name = "Tracking Map", .label = "Tracking Map",
        // Root: the map IS the Tracking Station view. drawTrackingMap overrides
        // these options per frame.
        .opts = { .slot = ui::Slot::TopLeft, .fixed = true, .default_open = true,
                  .flags = ImGuiWindowFlags_NoDecoration },
        .role = WinRole::Root, .inList = false,
    },
    [W_TrackingShipList] = {
        .name = "Tracking Ship List", .label = "Tracking Ship List",
        .opts = { .slot = ui::Slot::TopRight, .closable = true,
                  .default_open = true },
        .role = WinRole::Persistent, .inList = false,
    },
    // --- research lab ----------------------------------------------------
    [W_ResearchLab] = {
        .name = "Research Lab", .label = "Research Lab",
        .opts = { .slot = ui::Slot::MiddleLeft, .initial_size = ImVec2(545.0f, 520.0f),
                  .default_open = true },
        .role = WinRole::Root, .inList = false,
    },
    [W_ResearchAtlas] = {
        .name = "System Atlas", .label = "System Atlas",
        // Same width as the lab; the slot anchor gives its vertical center.
        .opts = { .slot = ui::Slot::MiddleLeft, .right_of = "Research Lab",
                  .initial_size = ImVec2(545.0f, 520.0f),
                  .closable = true, .default_open = true },
        .role = WinRole::Persistent, .inList = false,
    },
    // --- staff lounge ----------------------------------------------------
    [W_StaffLounge] = {
        .name = "Staff Lounge", .label = "Staff Lounge",
        .opts = { .slot = ui::Slot::MiddleLeft, .initial_size = ImVec2(545.0f, 520.0f),
                  .default_open = true },
        .role = WinRole::Root, .inList = false,
    },
    // --- editor ----------------------------------------------------------
    [W_VabTopBar] = {
        .name = "VAB TopBar", .label = "VAB TopBar",
        // Core editor chrome, so open by default.
        .opts = { .slot = ui::Slot::TopCenter, .fixed = true, .default_open = true,
                  .flags = ImGuiWindowFlags_NoTitleBar },
        .role = WinRole::Chrome, .inList = false,
    },
    [W_Staging] = {
        .name = "Staging", .label = "Staging",
        /* Staging ladder (#1022): slim and tall so it reads as the rocket;
           BottomCenter keeps it clear of VAB, Palette and Delta-v. */
        .opts = { .slot = ui::Slot::BottomCenter, .initial_size = ImVec2(300.0f, 430.0f),
                  .closable = true, .default_open = true },
        .role = WinRole::Persistent, .inList = false,
    },
    [W_DeltaV] = {
        .name = "Delta-v table", .label = "Delta-v table",
        // Cost only (the ladder moved to W_Staging, #1022). 290, not 300: at 300
        // the chrome overlaps the raw VAB panel by 6 px at 1280x720.
        .opts = { .slot = ui::Slot::BottomLeft, .initial_size = ImVec2(460.0f, 290.0f),
                  .closable = true, .default_open = true },
        .role = WinRole::Persistent, .inList = false,
    },
};
#pragma GCC diagnostic pop

// --- the per-scene sets ----------------------------------------------------
// A window may be in several sets but has exactly one WinDef, so the sets
// cannot disagree about its layout.

static const Win kFlightWinIds[] = {
    W_Hud, W_Windows, W_Orbital, W_Surface, W_Resources, W_OrbitalMap,
    W_SurfaceMap, W_VesselInfo, W_Systems, W_ShipList, W_Autopilot, W_Guidance,
    W_Target,
    W_Porkchop,
    // #972: drawn in flight, unlike Telemetry (debug-only, F2).
    W_Recorder,
    // #1026: consulted while maneuvering.
    W_Dock,
    // #1253: its switch lives on the Target window, not the Windows panel.
    W_Hsi,
    W_Settings, W_Controls, W_Debug, W_Telemetry, W_SaveLoad,
};
// The set, not a guard in each window's body, is what hides the flight
// readouts here.
static const Win kTitleWinIds[] = {
    W_TitleMenu, W_Readme, W_NewGame, W_Settings, W_Controls, W_Debug,
    W_SaveLoad,
};
// The VAB has no menu of its own.
static const Win kVabWinIds[] = {
    W_VabTopBar, W_Staging, W_DeltaV, W_Settings, W_Controls, W_Debug, W_SaveLoad,
};
// No flight readouts -- the top bar is career state, not a vessel's.
static const Win kSpaceCenterWinIds[] = {
    W_SpaceCenterMenu, W_SpaceCenterTopBar, W_FlightSummary, W_Settings,
    W_Controls, W_Debug, W_SaveLoad,
};
// The map + ship list are copies of the flight windows, free to diverge.
static const Win kTrackingWinIds[] = {
    W_TrackingMap, W_TrackingShipList, W_Settings, W_Controls, W_Debug,
    W_SaveLoad,
};
static const Win kResearchWinIds[] = {
    W_ResearchLab, W_ResearchAtlas, W_Settings, W_Controls, W_Debug,
    W_SaveLoad,
};
static const Win kStaffLoungeWinIds[] = {
    W_StaffLounge, W_Settings, W_Controls, W_Debug, W_SaveLoad,
};

const WinSet kFlightWins = { kFlightWinIds, sizeof(kFlightWinIds) / sizeof(Win) };
const WinSet kTitleWins  = { kTitleWinIds,  sizeof(kTitleWinIds)  / sizeof(Win) };
const WinSet kVabWins    = { kVabWinIds,    sizeof(kVabWinIds)    / sizeof(Win) };
const WinSet kSpaceCenterWins = { kSpaceCenterWinIds,
                                  sizeof(kSpaceCenterWinIds) / sizeof(Win) };
const WinSet kTrackingWins = { kTrackingWinIds,
                               sizeof(kTrackingWinIds) / sizeof(Win) };
const WinSet kResearchWins = { kResearchWinIds,
                               sizeof(kResearchWinIds) / sizeof(Win) };
const WinSet kStaffLoungeWins = { kStaffLoungeWinIds,
                                  sizeof(kStaffLoungeWinIds) / sizeof(Win) };

bool winInScene(const Game &g, Win w) {
    const WinSet &set = curScene(g).wins;
    for(size_t i = 0; i < set.n; i++) {
        if(set.ids[i] == w) { return true; }
    }
    return false;
}

bool hiddenByTab(const Game &g, Win w) {
    return !g.ui_visible && kWins[w].role != WinRole::Root;
}

bool winOpen(Win w) { return ui::IsOpen(kWins[w].name); }

void setWinOpen(Win w, bool open) { ui::SetOpen(kWins[w].name, open); }

#include "uiwins.h"

#include <algorithm>   // std::max

#include "game.h"    // Game
#include "scene.h"   // curScene

/* Designated initializers ([W_Orbital] = ...) keep entries from drifting from
   the enum; the -Wpedantic suppression covers the array-index extension. */

// Height is derived from width (2:1 map); the chrome row count below mirrors
// the body's rows -- keep in sync.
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

/* The work-area clamp, now only for the ONE content-fit window: a fit is recomputed
   every frame, so it cannot latch the way it did on a seed (61e1ae7f). The Game Debug
   fit wants ~724 px, which otherwise walks off a 720-high screen (#116, #1395). */
static void capFitToWorkArea(ImGuiSizeCallbackData *d) {
    const ImGuiViewport *vp = ImGui::GetMainViewport();
    const float cap = vp->WorkSize.y - 2.0f * ui::Manager::Get().margin.y;
    if(d->DesiredSize.y > cap) { d->DesiredSize.y = cap; }
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
const WinDef kWins[W_Count] = {
    /* Opened from the title / hub menu only (mid-flight saving is F5/F9);
       inList stays false so the panel cannot become a second menu (#378). */
    [W_Settings] = {
        .name = "Settings", .label = "Settings",
        /* Bounded seed, NOT a content fit: a fit shrinks the control column and
           a Dummy does not bring it back (#1433). 700 fits the 720-high minimum
           resolution; a bigger screen is the player's drag, not our guess. */
        .opts = { .slot = ui::Slot::BottomCenter,
                  .initial_size = ImVec2(600.0f, 700.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Controls] = {
        .name = "Controls", .label = "Controls",
        // Content is taller than any screen: the seed is the scroll viewport
        // and the wheel reaches the rest (#116).
        .opts = { .slot = ui::Slot::BottomCenter,
                  .initial_size = ImVec2(600.0f, 700.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Debug] = {
        .name = "Game Debug", .label = "Game Debug",
        /* Content-fit up to 620x760, clamped to the work area (#1388, #1395): the
           fit wants ~724 px at scale 1 and more at a scaled DPI, which walks off a
           720 screen. open_centered=false: the root menu owns the middle. */
        .opts = { .slot = ui::Slot::TopCenter, .max_size = ImVec2(620.0f, 760.0f),
                  .size_cb = &capFitToWorkArea, .closable = true,
                  .default_open = false, .open_centered = false },
        // F1: diagnostics AND dev-only options; needed in every scene, before
        // a game exists.
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Telemetry] = {
        .name = "Telemetry", .label = "Telemetry",
        // 620 fits the series rows; the combos scroll if a viewport is shorter.
        // MiddleLeft is only a fallback; ui.h re-slots it.
        .opts = { .slot = ui::Slot::MiddleLeft, .initial_size = ImVec2(880.0f, 620.0f),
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

    [W_Hud] = {
        .name = "HUD", .label = "Top HUD",
        // Open by default: the only place the calendar clock is drawn in flight.
        .opts = { .slot = ui::Slot::TopCenter, .fixed = true,
                  .default_open = true, .flags = ImGuiWindowFlags_NoTitleBar },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Windows] = {
        .name = "Windows", .label = "Windows",
        .opts = { .slot = ui::Slot::MiddleRight, .fixed = true, .closable = true,
                  .flags = ImGuiWindowFlags_NoTitleBar },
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
        // (fixed_width is font-size units, so it tracks DPI).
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
        // surfaceMapSize locks height to width, so the initial y is only a seed.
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
        // #649: state and switches; per-axis actuator figures live in Game Debug.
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
        // The mission side of the autopilot (#612); named Guidance because
        // Autopilot already means the slew holds.
        .name = "Guidance", .label = "Guidance",
        // Anchored left of Autopilot; content-fit so readout rows are not
        // folded under a scrollbar (#612).
        .opts = { .slot = ui::Slot::Center, .left_of = "Autopilot",
                  .closable = true, .default_open = false },
        // No panel row: the Autopilot window's checkbox is the route in.
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Target] = {
        .name = "Target", .label = "Target",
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
        /* right_of is not decoration: ui::Window CENTRES a closed-by-default
           window with no anchor, so the slot alone would be a lie on first
           open; drawn after drawUIMap so the anchor is real (#972). */
        .name = "Recorder", .label = "Recorder",
        .opts = { .slot = ui::Slot::BottomCenter, .right_of = "Orbital Map",
                  .initial_size = ImVec2(560.0f, 340.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Dock] = {
        /* Declared size, not content fit: the fit is ONE-SHOT (ui.h) and would
           size to whatever rows happened to be up; instrumentRadius() scales
           the ring with the window. Its checkbox is the TARGET window's (#1253). */
        .name = "Docking", .label = "Docking",
        .opts = { .slot = ui::Slot::TopRight, .below = "Resources",
                  .initial_size = ImVec2(451.0f, 470.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Hsi] = {
        /* Bottom-left corner (#1604), sharing the Orbital Map's slot: the two are not
           opened together. open_centered=false is the load-bearing part -- an anchorless
           summoned window centres itself, and its switch lives on TARGET (#1253). */
        .name = "HSI", .label = "HSI",
        .opts = { .slot = ui::Slot::BottomLeft,
                  .initial_size = ImVec2(451.0f, 470.0f),
                  .closable = true, .default_open = false, .open_centered = false },
        .role = WinRole::Persistent, .inList = false,
    },
    [W_TitleMenu] = {
        .name = "Title Menu", .label = "Title Menu",
        .opts = { .slot = ui::Slot::Center, .fixed = true, .default_open = true },
        .role = WinRole::Root, .inList = false,
    },
    [W_NewGame] = {
        .name = "New Game", .label = "New Game",
        /* Docked right so it does not stack. 340 is the sheet measured at scale 1: a
           seed taller than the content leaves the slack as a dead half that swallows
           clicks (#1395), and a docked window does not scroll to earn it back (#1560). */
        .opts = { .slot = ui::Slot::Center, .right_of = "Title Menu",
                  .initial_size = ImVec2(400.0f, 340.0f),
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

    [W_SpaceCenterMenu] = {
        .name = "Game Menu", .label = "Game Menu",
        .opts = { .slot = ui::Slot::Center, .fixed = true, .default_open = true },
        .role = WinRole::Root, .inList = false,
    },
    [W_FlightSummary] = {
        .name = "Flight Summary", .label = "Flight Summary",
        .opts = { .slot = ui::Slot::Center, .right_of = "Game Menu",
                  .initial_size = ImVec2(475.0f, 355.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Transient, .inList = false,
    },

    [W_SpaceCenterTopBar] = {
        .name = "Space Center TopBar", .label = "Space Center TopBar",
        .opts = { .slot = ui::Slot::TopCenter, .fixed = true, .default_open = true,
                  .flags = ImGuiWindowFlags_NoTitleBar },
        .role = WinRole::Chrome, .inList = false,
    },

    [W_TrackingMap] = {
        .name = "Tracking Map", .label = "Tracking Map",
        // Root: the map IS the Tracking Station view; drawTrackingMap overrides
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
    [W_ResearchLab] = {
        .name = "Research Lab", .label = "Research Lab",
        .opts = { .slot = ui::Slot::MiddleLeft, .initial_size = ImVec2(545.0f, 520.0f),
                  .default_open = true },
        .role = WinRole::Root, .inList = false,
    },
    [W_ResearchAtlas] = {
        .name = "System Atlas", .label = "System Atlas",
        .opts = { .slot = ui::Slot::MiddleLeft, .right_of = "Research Lab",
                  .initial_size = ImVec2(545.0f, 520.0f),
                  .closable = true, .default_open = true },
        .role = WinRole::Persistent, .inList = false,
    },
    [W_StaffLounge] = {
        .name = "Staff Lounge", .label = "Staff Lounge",
        .opts = { .slot = ui::Slot::MiddleLeft, .initial_size = ImVec2(545.0f, 520.0f),
                  .default_open = true },
        .role = WinRole::Root, .inList = false,
    },
    [W_VabTopBar] = {
        .name = "VAB TopBar", .label = "VAB TopBar",
        .opts = { .slot = ui::Slot::TopCenter, .fixed = true, .default_open = true,
                  .flags = ImGuiWindowFlags_NoTitleBar },
        .role = WinRole::Chrome, .inList = false,
    },
    [W_Staging] = {
        .name = "Staging", .label = "Staging",
        .opts = { .slot = ui::Slot::BottomCenter, .initial_size = ImVec2(300.0f, 430.0f),
                  .closable = true, .default_open = true },
        .role = WinRole::Persistent, .inList = false,
    },
    [W_DeltaV] = {
        .name = "Delta-v table", .label = "Delta-v table",
        // 290, not 300: at 300 the chrome overlaps the raw VAB panel at 1280x720.
        .opts = { .slot = ui::Slot::BottomLeft, .initial_size = ImVec2(460.0f, 290.0f),
                  .closable = true, .default_open = true },
        .role = WinRole::Persistent, .inList = false,
    },
};
#pragma GCC diagnostic pop

// A window may be in several sets but has exactly one WinDef, so the sets
// cannot disagree about its layout.
static const Win kFlightWinIds[] = {
    W_Hud, W_Windows, W_Orbital, W_Surface, W_Resources, W_OrbitalMap,
    W_SurfaceMap, W_VesselInfo, W_Systems, W_ShipList, W_Autopilot, W_Guidance,
    W_Target,
    W_Porkchop,
    W_Recorder,
    W_Dock,
    W_Hsi,
    W_Settings, W_Controls, W_Debug, W_Telemetry, W_SaveLoad,
};
static const Win kTitleWinIds[] = {
    W_TitleMenu, W_Readme, W_NewGame, W_Settings, W_Controls, W_Debug,
    W_SaveLoad,
};
static const Win kVabWinIds[] = {
    W_VabTopBar, W_Staging, W_DeltaV, W_Settings, W_Controls, W_Debug, W_SaveLoad,
};
static const Win kSpaceCenterWinIds[] = {
    W_SpaceCenterMenu, W_SpaceCenterTopBar, W_FlightSummary, W_Settings,
    W_Controls, W_Debug, W_SaveLoad,
};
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

#pragma once

#include <cstddef>   // size_t
#include <utility>   // std::forward

#include "ui.h"

struct Game;

/* Bulk-op role. Root: scene identity, forced open every frame, excluded from
   TAB and the panel (closable alone does NOT give this). Chrome: hidden by TAB,
   no toggle or panel row. Transient: open state is the nav code's job.
   Persistent: TAB and panel toggle it. */
enum class WinRole : unsigned char { Root, Chrome, Transient, Persistent };

// Draw order is the call order of the gameui_* UI TUs (#1464).
enum Win : int {
    W_Settings, W_Controls, W_Debug, W_Telemetry, W_SaveLoad,
    W_Hud, W_Windows, W_Orbital, W_Surface, W_Resources, W_OrbitalMap,
    W_SurfaceMap, W_VesselInfo, W_Systems, W_ShipList, W_Autopilot, W_Guidance,
    W_Target, W_Porkchop, W_Recorder,
    W_Dock, W_Hsi,
    W_TitleMenu, W_NewGame, W_Readme,
    W_SpaceCenterMenu, W_FlightSummary, W_SpaceCenterTopBar,
    W_TrackingMap, W_TrackingShipList,
    W_ResearchLab, W_ResearchAtlas,
    W_StaffLounge,
    W_VabTopBar,
    W_Staging, W_DeltaV,
    W_Count
};

struct WinDef {
    /* The scripted path (--ui-click "Window/Label"), ui::IsOpen and the title
       bar use `name`; `label` is only the panel row, and the two differ for
       HUD / Orbital / Surface / Orbital Map / Save-Load (#1431). */
    const char *name;
    const char *label;    // the Windows-panel row (unused when !inList)
    ui::Options opts;
    WinRole role;
    bool inList;          // a checkbox row in the Windows panel
};

extern const WinDef kWins[W_Count];

struct WinSet { const Win *ids; size_t n; };

extern const WinSet kFlightWins, kTitleWins, kVabWins, kSpaceCenterWins,
    kTrackingWins, kResearchWins, kStaffLoungeWins;

bool winInScene(const Game &g, Win w);

/* TAB suppresses everything except a scene's Root window: a title screen whose
   only UI can be hidden is a dead end. Open state is untouched. */
bool hiddenByTab(const Game &g, Win w);

template<class F>
inline bool drawWin(const Game &g, Win w, F &&body) {
    if(!winInScene(g, w) || hiddenByTab(g, w)) { return false; }
    return ui::Window(kWins[w].name, kWins[w].opts, std::forward<F>(body));
}

template<class F>
inline bool drawWin(const Game &g, Win w, const ui::Options &opts, F &&body) {
    if(!winInScene(g, w) || hiddenByTab(g, w)) { return false; }
    return ui::Window(kWins[w].name, opts, std::forward<F>(body));
}

bool winOpen(Win w);
void setWinOpen(Win w, bool open);

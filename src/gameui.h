// gameui.h -- the ImGui UI pass: readout windows, orbital map, menus. Each
// window's doc lives with its definition in gameui.cpp; its role (Root /
// Chrome / Transient) lives in the window table (uiwins.cpp).
#pragma once

#include "game.h"

void drawUIReadouts(Game &g);
void drawPartWindows(Game &g);
void drawUIMap(Game &g);
// Its own entry point: it anchors on the map, so it must draw AFTER drawUIMap (#972).
void drawUIRecorder(Game &g);
/* Anchors under the resource bars, and its readout comes from Vehicle::dockSituation()
   -- the same pass the dock gate runs -- not from ShipView (#1026). */
void drawUIDock(Game &g);
/* Figures come from hsi::measure(), the pure answer tests/test_hsi.cpp pins (#1243). */
void drawUIHsi(Game &g);

void drawTitleMenu(Game &g);
void drawSpaceCenterMenu(Game &g);
void drawSpaceCenterTopBar(Game &g);
void drawNewGame(Game &g);
void drawFlightSummary(Game &g);
void drawReadme(Game &g);

void drawTrackingMap(Game &g);
void drawTrackingShipList(Game &g);

void drawResearchLab(Game &g);
void drawResearchAtlas(Game &g);
void dumpAtlas(Game &g);
void dumpMapBasis(Game &g);
void researchLabEnter(Game &g);

void drawStaffLounge(Game &g);
void dumpStaff(Game &g);

/* --stage-dump: every part of the VAB build (or, with no build, the active
   hull) with its stage label and what a press does to it (#1009). */
void dumpStageTree(Game &g);

// A load adopts the game's identity, so the next save lands in its dir.
void drawSaveLoad(Game &g);

void drawVabUI(Game &g);
void drawQuestion(Game &g);

// Toasts must float above every window.
void drawToasts(Game &g);

// F4 force overlay: thrust + RCS arrows on the active ship (foreground).
void drawForceOverlay(Game &g);

// gameui.h -- the ImGui UI pass: readout windows, orbital map, menus.
#pragma once

struct Game;

void drawUIReadouts(Game &g);
void drawPartWindows(Game &g);
void drawUIMap(Game &g);
// Anchors on the map: must draw AFTER drawUIMap (#972).
void drawUIRecorder(Game &g);
// Readout comes from Vehicle::dockSituation(), not ShipView (#1026).
void drawUIDock(Game &g);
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

void dumpStageTree(Game &g);

// A load adopts the game's identity, so the next save lands in its dir.
void drawSaveLoad(Game &g);

void drawVabUI(Game &g);
void drawQuestion(Game &g);

// Toasts must float above every window.
void drawToasts(Game &g);

// #1487: red hard-impact flash, over the scene but under the windows.
void drawImpactFlash(Game &g);

void drawForceOverlay(Game &g);

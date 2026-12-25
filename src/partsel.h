// partsel.h -- one open part window's selection state (#1685 S4.7b). Light: a
// Vehicle pointer + PODs, no SDL/GL. World borrows the list (dropPartWindowsFor
// drops them with the ship) and the part-window UI owns it; both reach the type
// through this, not the Game TU's heavy header.
#pragma once

#include <cstddef>   // size_t

class Vehicle;

// One open part window (right-clicked part); dropPartWindowsFor drops them
// with the ship.
struct PartSel {
    Vehicle *ship = nullptr;
    size_t part = 0;    // index into ship->parts
    double t = 0;       // sim seconds at selection
    int mx = 0, my = 0; // mouse at pick, window pixels (window placement)
    /* Window layout, written by drawPartWindows. Placement is NOT one-off:
       size is unknown until imgui auto-fits (two frames) and the window is
       AlwaysAutoResize, so a window placed clear can grow into its neighbour.
       ask* is where WE asked; any other Pos is the player's drag. */
    bool placed = false;
    float askX = 0, askY = 0;
    float winW = 0, winH = 0;
    bool userMoved = false;
    /* THE 2 Hz INSTRUMENT CADENCE (#734), per WINDOW rather than per program:
       a static in drawPartWindows would be SHARED by every open window and
       mismatch each other's identity, so the hold silently dies. Lives here so
       a held number dies with its window and its ship. */
    double nextRead = 0.0;    // wall seconds (ImGui::GetTime) of the next publish
    /* Worst LOADED frame since the last publish, as ONE sample rather than
       four maxima: q/Mach/AoA came from the same instant as the watts, so the
       published rows stay internally consistent. Frame-sampled -- see
       gameui.cpp. */
    double holdWatts = 0.0, holdQ = 0.0, holdMach = 0.0, holdAlpha = 0.0;
    /* Whether the held frame had an angle to hold (#732): a surface broadside
       bills peak watts with no usable lift frame, so the worst-loaded frame is
       where the angle goes missing -- the AoA cell prints a dash, q/Mach/watts
       carry on. */
    bool holdAngleOk = false;
    char flowRow[64] = "";    // the two published rows, formatted once per publish
    char wattsRow[64] = "";
    /* The hull Form rows (#1090) ride the same 2 Hz cadence but are NOT held
       here (#1114): the hull's flow is one ship-level figure, so the worst-frame
       window and published samples live on Vehicle::HullFlowPub -- per-card
       holds printed two q's for one hull. Only the last-drawn strings are kept. */
    char formRow[96] = "";
    char formFlowRow[64] = "";
    char formWattsRow[64] = "";
};

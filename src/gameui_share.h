// gameui_share.h -- what more than one gameui TU draws with.
// Split out for #1464: a helper lands here the day a second TU needs it, which is
// also the signal that the cluster boundary near it wants rethinking.
#pragma once

#include <string>

#include "../middleware/imgui/imgui.h"

class StaticBuilding;   // defined in terrain.h:655; CLASS, matching the tag (#1465)

// Cyan reads as neither your own conic (green) nor another hull (orange) (#872).
inline constexpr ImVec4 kStationRgba(0.35f, 0.78f, 0.86f, 1.0f);

/* Which way a wind row points: air velocity is GROUND-relative (#688), so "east" is
   the way the air crosses the ground, not the way a hull feels it. Octant names over
   a signed pair on purpose (#717): "east -32" makes the reader do a flip. */
const char *windToward(double east, double north);

/* What KIND of ground a site row names (#1282): the RUNWAY flag decides whether a
   spawned hull can roll off the deck, and a bare name does not say. Display text
   ONLY -- row identity stays the plain display_name selectors and saves match on. */
const char *siteKindTag(const StaticBuilding &p);
std::string siteRowLabel(const StaticBuilding &p);

// gameui_share.h -- what more than one gameui TU draws with.
// Split out for #1464: a helper lands here the day a second TU needs it, which is
// also the signal that the cluster boundary near it wants rethinking.
#pragma once

#include <string>

#include <glm/vec3.hpp>

#include "../middleware/imgui/imgui.h"

class StaticBuilding;   // defined in terrain.h:655; CLASS, matching the tag (#1465)
struct PartDef;         // shipdef.h: what the part cards print rows from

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

// Physical rows shared by the flight and VAB part cards; mass/contents stay
// with the callers (live Part vs def + launch fill).
void drawPartPhysique(const PartDef &def);

/* One complexion channel as an 8-bit byte. Rounds, not truncates: the framebuffer
   rounds too, so truncating prints a byte darker than the suit draws. */
int shade8(float v);

/* The dot that makes a roster row read as a person: suits are never drawn (#359).
   The outline is neutral ink, not a darkened fill: the fills run most of the
   colour wheel (crew.cpp). */
void shadeDot(ImDrawList *dl, const ImVec2 &c, float r, const glm::vec3 &comp);

/* Case-insensitive matching for the Save/Load and VAB name filters. Explicit ASCII,
   not std::tolower: the locale would make a typed needle disagree with the name on
   disk for anything outside ASCII. */
std::string lowerCase(const std::string &s);

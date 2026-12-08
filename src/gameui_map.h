// gameui_map.h -- what the orbit-map TU shares with the other windows that draw a
// conic. Split out for #1464: the readout strip (gameui.cpp) and the three map
// windows here sample the same rails, so they need one cache and one re-take.
#pragma once

#include <map>

#include "orbitsample.h"   // OrbitSampleCache

struct Game;

/* Cached orbit samplings keyed on the object's pointer; valid only while it is on a
   fixed Keplerian conic. One table, not one per window: two would sample the same
   conic twice a frame and could drift apart. See OrbitSampleCache.
   Keys are hull, body and pad pointers; nothing else owns one, so Game's live lists
   ARE the ownership and pruneOrbitCaches() below forgets the rest (#1471). */
extern std::map<const void *, OrbitSampleCache> orbit_caches;

/* Drop entries for hulls that are gone (#1471), once a frame from drawUIReadouts. Safe
   because a sampler consumes what it sampled inside its own call: no rail pointer may
   outlive that call. The Tracking scene draws its map BEFORE this runs, deliberately. */
void pruneOrbitCaches(Game &g);

/* g.hud.view is the state pass's snapshot and the imgui pass can switch ships
   mid-pass: later windows would read another ship's snapshot, or zeros (#235).
   Re-take on a mismatch. */
void syncShipView(Game &g);

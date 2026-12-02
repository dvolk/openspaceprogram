#pragma once

/* --aero-sweep: a wind tunnel over one shipped hull (roadmap R0 item 2). The
   model is posed and the AIR is what moves: one applyAeroForce() per
   (mach, beta, alpha) grid point, no flight dynamics and no Python harness.
   Returns the process exit code. */
struct GameArgs;
class Game;
int runAeroSweep(Game &game, const GameArgs &args);

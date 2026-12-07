#pragma once

/* --aero-sweep: a wind tunnel over one shipped hull. The model is posed and the
   AIR is what moves: one applyAeroForce() per (mach, beta, alpha) point, no
   flight dynamics. Returns the process exit code. */
struct GameArgs;
struct Game;
int runAeroSweep(Game &game, const GameArgs &args);

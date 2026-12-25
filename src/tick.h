// tick.h -- fixed-timestep logic tick (see tick.cpp). Forward declarations
// only: both entries take references, so the kernel header stays light and a
// TU that calls step() pulls the types itself (#1787 review nit).
#pragma once

struct World;
struct Inputs;
class Sink;
struct View;
struct Game;   // tick(Game&) -- the scene-table forwarder (defined in scene.cpp)

// The sim kernel (#1685 P1 S4.7): the fixed-timestep logic step, no Game&. dt is the
// one physics dt (w.dt must equal it); the loop feeds the accumulator, step spends it.
// A hull that dies this step lands in w.died -- the caller drains it (Game does, via
// sweepRetired); a headless caller must drain too, or World::retire's tripwire fires.
void step(World &w, const Inputs &in, double dt, Sink &sink, View &view);

// Game-facing entry: a thin forwarder onto step for the scene table's void(*)(Game&).
// Defined in scene.cpp so tick.cpp keeps no game.h (#1787).
void tick(Game &g);

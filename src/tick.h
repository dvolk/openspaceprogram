// tick.h -- fixed-timestep logic tick (see tick.cpp).
#pragma once

#include "game.h"   // Game

// The sim kernel (#1685 P1 S4.7): the fixed-timestep logic step, no Game&. dt is the
// one physics dt (w.dt must equal it); the loop feeds the accumulator, step spends it.
void step(World &w, const Inputs &in, double dt, Sink &sink, View &view);

// Game-facing entry: a thin forwarder onto step for the scene table's void(*)(Game&).
void tick(Game &g);

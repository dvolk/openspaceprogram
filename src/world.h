// world.h -- the world the sim kernel steps (#1685 P1). Pure ownership: no
// SDL, no Bullet, no GL -- a headless caller can hold one.
#pragma once

#include <memory>
#include <vector>

class PhysicsEngine;
class Vehicle;    // vehicle.h -- the list + ship pointers below are non-owning
struct Frame;     // frame.h   -- the static-content frame
struct Kerbal;    // eva.h     -- struct Kerbal : Vehicle

/* The sim's world, owned. UI/scene fields are deliberately NOT at home:
   tick() reads those today (architecture.md P1), and World is where they
   stop. */
struct World {
    std::unique_ptr<PhysicsEngine> physics;

    // --- the sim clock scalars (#1685 P1 S4.5), moved off Game --------------
    /* DEFAULTS ARE LAW: a bare declaration zero-initializes and the game boots
       PAUSED (time_accel 0). Carry each value verbatim from Game. */
    int time_accel = 1;
    double time = 0;              // the analytic sim clock (s), advanced by the tick
    double accumulator = 0.0;     // fixed-step debt
    long long logic_ticks = 0;    // counts TICKS, not Bullet substeps
    double sim_seconds_ran = 0.0;     // sum of tickSim(): what the run simulated
    /* #402: the sim time the 10-frame catch-up cap threw away. Non-zero means
       this run is shorter than --timeout x --time-accel asks for. */
    double sim_seconds_dropped = 0.0;

    /* The fleet (#1685 P1 S4.6 Band 1). DEFAULTS ARE LAW (S4.5): carry verbatim.
       vehicles is in spawn order -- hulls die BEFORE their bodies (resetWorld)
       or the tick follows freed memory; non-owning, Game's retire owns objects. */
    std::vector<Vehicle *> vehicles;

    // The player-controlled ship (every vessel is in vehicles above).
    Vehicle *ship = nullptr;
    // `kerbal` is the one most recently EVA'd (the V toggle-back); `lastShip`
    // the ship they came from.
    Kerbal *kerbal = nullptr;
    Vehicle *lastShip = nullptr;

    /* The frame the ONE Bullet world's static content (terrain leaves, building
       colliders) lives in: the active ship's frame, synced by syncWorldFrame()
       (#850). nullptr = no active ship yet. */
    Frame *worldFrame = nullptr;
};

/* The one world: a TU-local static in physics.cpp; this is the reach point for
   every other TU. The struct exists from static-init; create_physics() builds
   the engine (world.physics is null until then). */
World &simWorld();

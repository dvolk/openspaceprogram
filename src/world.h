// world.h -- the world the sim kernel steps (#1685 P1). Pure ownership: no
// SDL, no Bullet, no GL -- a headless caller can hold one.
#pragma once

#include <memory>

class PhysicsEngine;

/* The sim's world, owned. UI/scene fields are deliberately NOT at home:
   tick() reads those today (architecture.md P1), and World is where they
   stop. */
struct World {
    std::unique_ptr<PhysicsEngine> physics;
};

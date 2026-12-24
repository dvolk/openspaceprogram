//
// Headless kernel test (#1685 P1 M1): the physics world is an owned object
// that steps with no SDL_Init, no GL context, and no process global.
//
// PhysicsEngine's constructor used to build its GL debug drawer (shader +
// VAO), so constructing one without a context died; the drawer is now built
// on the first Draw() (physics.cpp), and nothing here draws. The engine is
// stack-constructed: no create_physics(), no `physics` global, no SDL_Init.
// This is the done-when for M1's "step a parked ship N ticks with no
// SDL_Init", at the kernel level.
//
// Pins:
//   * a parked hull (zero gravity, no forces) does not drift over N ticks --
//     the hull a pad holds still holds, with the world owned by the caller;
//   * a hull given a velocity integrates exactly v*dt per tick -- the world
//     steps, rather than quietly doing nothing;
//   * ~PhysicsEngine frees the drawer it built (a leak while it was a raw
//     pointer; not observable here -- a sanitizer's job -- but the ownership
//     is now explicit).
//
// Blind to: contacts, terrain, thrust, control -- one body, no forces beyond
// the initial velocity. Those live in the e2e flight beds, which boot the
// whole game; this bed exists so the kernel can be stepped WITHOUT them.
//
// Runs from the repo root:
//   make test   (or: ./build/tests/test_physics_kernel)

#include "btcommon.h"

#include <cmath>
#include <cstdio>
#include <deque>

#include <glm/glm.hpp>

#include "physics.h"
#include "vehicle.h"
#include "part.h"
#include "tchecks.h"

/* A hand-built ship, the test_power shape: `defs` must outlive the Vehicle
   (Part::def points into it), and a deque never reallocates. */
struct Ship {
    Vehicle *v;
    std::deque<PartDef> defs;
};

/* One box part: a Body owns the rigid body and the shape, the Part wraps
   both. Built exactly as test_power's fixtures, minus the EC fields. */
static Part *addBoxPart(Ship &s, double mass) {
    btBoxShape *shape = new btBoxShape(btVector3(1.0, 1.0, 1.0));
    btVector3 I;
    shape->calculateLocalInertia(mass, I);
    btRigidBody::btRigidBodyConstructionInfo ci(mass, 0, shape, I);
    Body *b = new Body;
    b->btBody = new btRigidBody(ci);
    b->shape = b->btBody->getCollisionShape();
    b->mass = mass;

    s.defs.push_back(PartDef{});
    Part *p = new Part;
    p->body = b;
    p->def = &s.defs.back();
    s.v->parts.push_back(p);
    return p;
}

int main() {
    printf("== physics kernel (#1685 P1): a parked ship, no SDL_Init ==\n");

    PhysicsEngine engine;   // owned here, GL-free ctor: the M1 change
    Ship s; s.v = new Vehicle;
    addBoxPart(s, 100.0);
    s.v->controller = s.v->parts[0];
    s.v->init();            // builds the hull compound; enterWorld() stays out
    CHECK_TRUE(s.v->hull != nullptr, "init() built a hull");

    /* Parked: zero gravity, no forces, two seconds of ticks must not move it.
       The hull starts off any collider, so nothing touches it either. */
    const glm::dvec3 p0 = GetPosition(s.v->hull);
    engine.AddBody(s.v->hull);
    for(int i = 0; i < 250; i++) { engine.tick(1.0f / 125.0f); }
    const glm::dvec3 p1 = GetPosition(s.v->hull);
    CHECK(glm::length(p1 - p0) < 1e-9, "parked hull does not drift over 2 s");
    CHECK(glm::length(GetVelocity(s.v->hull)) < 1e-9,
          "and gains no velocity from standing still");

    /* The world actually steps: one second at 1 m/s is one metre. Linear
       integration is exact, so the tolerance is float noise, not physics. */
    SetVelocity(s.v->hull, glm::dvec3(1.0, 0.0, 0.0));
    for(int i = 0; i < 125; i++) { engine.tick(1.0f / 125.0f); }
    CHECK_REL(GetPosition(s.v->hull).x - p1.x, 1.0, 1e-6,
              "1 s at 1 m/s travels 1 m: the world steps");

    /* Out of the world before the delete: ~Vehicle removes a hull whose
       broadphase handle is set, and the only world here is this engine's. */
    engine.RemoveBody(s.v->hull);
    s.v->onRails = true;
    delete s.v;

    printf("%d checks, %d red\n", g_checks, g_failures);
    return g_failures != 0;
}

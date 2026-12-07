#pragma once

#include <glm/glm.hpp>
#include <vector>

class Mesh;
struct Body;
class btDefaultCollisionConfiguration;
class btCollisionDispatcher;
class btBroadphaseInterface;
class btSequentialImpulseConstraintSolver;
class btDiscreteDynamicsWorld;
class btCollisionShape;
class btRigidBody;

class GLDebugDrawer;
class Camera;

class PhysicsEngine {
public:
    PhysicsEngine();
    ~PhysicsEngine();

    void tick(float timeStep);
    void RegisterObject(Body *body, glm::vec3 pos, glm::vec3 rot,
                        Mesh *collisionMesh = nullptr);
    void BuildHull(Body *body, Mesh *collisionMesh = nullptr);
    btRigidBody *AddTerrainCollision(Mesh *mesh, const glm::dvec3 &anchor);
    void RemoveTerrainCollision(btRigidBody *b);
    // Call BEFORE deleting the Body.
    void RemoveBody(Body *body);
    // Re-add a parked body's existing rigid body (inverse of RemoveBody).
    void AddBody(Body *body);
    bool BodyInContact(Body *body);
    bool groundRay(const glm::dvec3 &from, const glm::dvec3 &to,
                   glm::dvec3 &hit, glm::dvec3 &normal, const Body *skip,
                   Body **hitBody = nullptr);
    void Draw(const Camera * camera);

private:
    btDefaultCollisionConfiguration *collisionConfiguration;
    btCollisionDispatcher *dispatcher;
    btBroadphaseInterface *overlappingPairCache;
    btSequentialImpulseConstraintSolver *solver;
    btDiscreteDynamicsWorld *dynamicsWorld;
    GLDebugDrawer *debugDrawer;
};

btRigidBody *addTerrainCollision(Mesh *m, const glm::dvec3 &anchor);
void removeTerrainCollision(btRigidBody *b);

// Default convex-hull collision margin (m): OSP_HULL_MARGIN, else 0.
double hullMargin();
// Terrain triangle-mesh margin (m): OSP_TERRAIN_MARGIN, else 0; raw terrain only.
double terrainMargin();
double effectiveHullMargin(const Body *body);

// Coulomb friction of a hull that sets none of its own; Bullet's own 0.5
// default would be slipperier than its terrain.
inline constexpr double kDefaultHullFriction = 4.0;

void NeverSleep(Body *body);
void RemoveBody(Body *body);
void AddPhysicsBody(Body *body);

// Force applied at `rel`, an offset from the body's centre of mass.
void ApplyForce(Body *body, glm::dvec3 rel, glm::dvec3 force);
void ApplyCentralForce(Body *body, glm::dvec3 force);
void ApplyTorque(Body *body, glm::dvec3 torque);
// Everything this body's appliers have handed it SO FAR this substep --
// gravity, control, air -- since Bullet clears the accumulator when it
// integrates. The ground law reads it once per substep for its static hold
// (#1184): read it BEFORE the ground adds its share, or the hold cancels.
glm::dvec3 GetAccumulatedForce(Body *body);
// Local moment-of-inertia diagonal (kg m^2) at the body's current mass.
glm::dvec3 getInertiaDiag(Body *body);

// Mass presented to an impulse along unit `dir` at COM offset `rel` (a tire
// braking a slip needs it: linear mass ignores the pitch it drives, #770).
// Zero for an immovable body -- the OPPOSITE meaning to wheel::force's zero
// stopRate ("clamp off"), so never pass this answer straight in.
double impulseMass(Body *body, glm::dvec3 rel, glm::dvec3 dir);

void SetVelocity(Body *body, glm::dvec3 vel);
void SetAngVelocity(Body *body, glm::dvec3 vel);
// Teleports pose ONLY: velocities survive the teleport untouched
// (proceedToTransform is just setCenterOfMassTransform). Clear them
// explicitly if that is what you want.
void setPosRot(Body *body, glm::dvec3 pos, glm::dmat3 rot);
// Mark a mass-0 body kinematic (driven pose, immovable); unused in v1,
// reserved for the docking follow-up #848.
void MakeKinematic(Body *body);

glm::dvec3 GetPosition(Body *body);
glm::dvec3 GetVelocity(Body *body);
glm::dvec3 GetAngVelocity(Body *b);
glm::dmat3 GetOrient(Body *body);

bool BodyInContact(Body *body);

/* Override a body's Coulomb friction (the solver multiplies the pair's). */
void SetFriction(Body *b, double mu);

// Ray through the collision world (terrain, buildings, hulls); true on a hit,
// writing point + normal. `skip` is excluded -- a wheel does not ray onto its
// own hull. The hit is the MARGIN-INFLATED surface collision rests on.
// `hitBody` is nullptr for terrain (no Body).
bool groundRay(const glm::dvec3 &from, const glm::dvec3 &to,
               glm::dvec3 &hit, glm::dvec3 &normal, const Body *skip,
               Body **hitBody = nullptr);

void debug_draw(const Camera * camera);

/* Step the global physics world one substep. The caller re-applies the forces
   before EVERY call -- stepSimulation clears accumulated forces on exit. */
void physics_tick(float timeStep);

/* Create the global physics world. Must run before any Body is built with
   collision. */
void create_physics(void);

#pragma once

#include <vector>

#include <glm/glm.hpp>

#include "water.h"

// Bullet types are forward-declared only: this header stays free of Bullet
// includes. Complete types come from btcommon.h.
class btRigidBody;
class btCollisionShape;

class Camera;
class Mesh;
class Shader;
struct Texture;

/* Per-draw appearance overrides for the physics-free authoring path. */
struct DrawOpts {
    float alpha = 1.0f;                 // 1 = opaque, <1 = translucent ghost
    glm::vec3 tint = glm::vec3(1.0f);   // multiplies the lit color (selection)
    float flat = 0.0f;                  // 1 = uniform studio light (the VAB look)
};

/* Draw one part's render assets at an explicit model matrix -- NO rigid body
   required. xform: extra world transform applied before the camera view, for a
   body whose coordinates are not the view's frame. shadow: 1 = sunlit, 0 = the
   star is occluded; how dark that reads is the shader's call. */
void DrawModelAt(const Camera *camera, Mesh *mesh, Shader *shader, Texture *texture,
                 const glm::dmat4 &modelMat, glm::vec3 &sunlightVec, float shadow,
                 const glm::dmat4 &xform = glm::dmat4(1.0),
                 const DrawOpts &opts = DrawOpts());

struct Body {
    /* Render assets are SHARED (the get_mesh/get_texture registries own them) --
       ~Body must not free them. The hull body leaves them null. */
    Mesh *mesh = nullptr;
    Shader *shader = nullptr;
    Texture *texture = nullptr;

    /* collision convex-hull margin (m); -1 = not set -> physics default. A part
       that sets one also raises that pair's dock capture distance. */
    double hull_margin = -1.0;

    /* The rigid body, or null. A ship PART has no rigid body of its own -- the
       ship is one body (Vehicle::hull) and the part is a child of its compound
       shape. Bodies that ARE simulated (a space pad) have one. */
    btRigidBody *btBody = nullptr;

    /* The collision shape -- the convex hull of the part mesh. Owned HERE, not by
       the rigid body; freed after btBody, which points at it. */
    btCollisionShape *shape = nullptr;

    /* The collision hull's VERTICES (part-local frame), captured once at build time
       from body->shape. The ship's drag area is the UNION of drag.h's projected
       polygons, not their sum and not the hull of the merged vertices (#463). */
    std::vector<glm::dvec3> hullVerts;

    /* Displaced-volume hull for buoyancy and water drag (src/water.h): the same
       collision hull with faces, measured once at part build. */
    water::Hull waterHull;

    /* The shape's inertia diagonal per kilogram. Exactly LINEAR in mass for a fixed
       shape, so it is computed once. */
    glm::dvec3 inertiaPerKg = glm::dvec3(0.0);
    bool inertiaCached = false;

    double mass;

    glm::dmat4 model_matrix = glm::dmat4(1.0);

    ~Body();   // frees btBody/shape (physics.cpp: needs the complete
               // Bullet types; ordering constraints live there)

    /* The pose to draw at, read off this body's own rigid body (right for a space
       pad). A ship part's pose is derived from the hull instead. */
    void UpdateModelMatrix();

    /* A ship part's own look (a kerbal's complexion, crew.h) rides in opts, so the
       default-constructed DrawOpts stays the "nothing special" case. */
    void Draw(const Camera* camera, glm::vec3 & sunlightVec, float shadow,
              const glm::dmat4 &xform = glm::dmat4(1.0),
              const DrawOpts &opts = DrawOpts()) {
        UpdateModelMatrix();
        DrawAt(camera, sunlightVec, shadow, model_matrix, xform, opts);
    }

    /* Draw at an explicit model matrix, leaving model_matrix untouched. */
    void DrawAt(const Camera* camera, glm::vec3 & sunlightVec, float shadow,
                const glm::dmat4 &modelMat,
                const glm::dmat4 &xform = glm::dmat4(1.0),
                const DrawOpts &opts = DrawOpts()) {
        DrawModelAt(camera, mesh, shader, texture, modelMat, sunlightVec,
                    shadow, xform, opts);
    }
};

/* collisionMesh: hull THIS mesh instead of body->mesh (the visual one) -- a
   balloon platform's deck collides, its balloons don't. nullptr = body->mesh. */
void RegisterPhysicsBody(Body *body, glm::vec3 pos, glm::vec3 rot,
                         Mesh *collisionMesh = nullptr);
/* Build body->shape (the convex hull of its mesh) without a rigid body. */
void BuildPartHull(Body *body);
/* Pointer accessors (no complete Bullet type needed to assign or read). */
void setRigidBody(Body *b, btRigidBody *rb);
btRigidBody *getRigidBody(Body *b);
/* Read body->shape's hull vertices into body->hullVerts. Defined in physics.cpp
   (needs the complete shape type). */
void captureHullVerts(Body *body);
/* Build body->waterHull (convex hull faces + volume + centroid) from hullVerts. */
void captureWaterHull(Body *body);

Body *create_body(Mesh *mesh, Shader *shader, Texture *texture,
                  float x, float y, float z, float mass,
                  Mesh *collisionMesh = nullptr);

/* A ship part's Body: shared render assets + collision hull + mass, and
   NO rigid body -- the part is a child of the ship's compound. */
Body *create_part_body(Mesh *mesh, Shader *shader, Texture *texture,
                       float mass, double hull_margin);

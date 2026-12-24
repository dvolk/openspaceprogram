#include "btcommon.h"
#include <BulletCollision/CollisionShapes/btHeightfieldTerrainShape.h>
#include <LinearMath/btConvexHullComputer.h>

#define GLM_ENABLE_EXPERIMENTAL

#include <glm/gtx/transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <glm/gtc/quaternion.hpp>

#include <iostream>
#include <cstdlib>
#include <algorithm>

#include "physics.h"
#include "world.h"
#include "body.h"
#include "mesh.h"
#include "camera.h"
#include "shader.h"
#include "gldebug.h"

/* The one world (#1685 P1): owns the engine the free wrappers forward to.
   The wrappers are the transition seam -- kernel code and tests take an
   engine or World reference directly (tests/test_physics_kernel.cpp). */
static World world;

World &simWorld() { return world; }

/* Collision margins (m). A hull and its floor each carry one and the two SUM
   to the visible gap -- floor placement must read these, not bake a constant.
   Margin reaches mass properties too: hull inertia is a BOX over the inflated
   AABB, and calculateLocalInertia adds the margin a second time. */
static double envMargin(const char *name, double fallback) {
    const char *e = getenv(name);
    // A negative margin inverts the shape's AABB; the JSON paths reject it, so
    // the env knobs reject it too.
    if(e && e[0]) { return std::max(0.0, strtod(e, NULL)); }
    return fallback;
}

double hullMargin() { return envMargin("OSP_HULL_MARGIN", 0.0); }

double terrainMargin() { return envMargin("OSP_TERRAIN_MARGIN", 0.0); }

double effectiveHullMargin(const Body *body) {
    return (body->hull_margin >= 0.0) ? body->hull_margin : hullMargin();
}

class GLDebugDrawer : public btIDebugDraw {
    int m_debugMode;
    Shader *lineshader;
    GLuint m_vao;
    GLuint m_bufs[1];

public:
    std::vector<float> lineBuffer;

    /* Line vertices stored RELATIVE to this, subtracted in double in
       drawLine(): Bullet hands absolute coords and the buffer is float32, so
       subtract BEFORE narrowing (float32 at 1 AU is an ~18 km quantum). */
    glm::dvec3 renderOrigin = glm::dvec3(0.0);

    void init();
    void Draw(const Camera * camera);

    void drawLine(const btVector3& from, const btVector3& to, const btVector3& color);
    void reportErrorWarning(const char* warningString);

    /* TODO */
    void drawContactPoint(const btVector3& PointOnB, const btVector3& normalOnB, btScalar distance, int lifeTime, const btVector3& color) {}
    /* TODO */
    void draw3dText(const btVector3& location, const char* textString) {}

    void setDebugMode(int debugMode) { m_debugMode = debugMode; }
    int getDebugMode() const { return m_debugMode; }
};

void GLDebugDrawer::reportErrorWarning(const char* warningString) {
    printf("!!! BULLET: %s\n", warningString);
}

void GLDebugDrawer::Draw(const Camera * camera)
{
    const glm::mat4 view = camera->GetView();
    const glm::mat4 projection = camera->GetProjection();

    lineshader->Bind();
    check_gl_error();
    // Vertices are already render-frame relative: no origin shift here.
    lineshader->setUniform_mat4(LineU::VP, projection * view);
    check_gl_error();
    glBindVertexArray(m_vao);
    check_gl_error();
    glBindBuffer(GL_ARRAY_BUFFER, m_bufs[0]);
    check_gl_error();
    glBufferData(GL_ARRAY_BUFFER, sizeof(lineBuffer.data()[0]) * lineBuffer.size(), lineBuffer.data(), GL_STATIC_DRAW);
    check_gl_error();
    glEnableVertexAttribArray(0);
    check_gl_error();
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, 0);
    check_gl_error();
    glDrawArrays(GL_LINES, 0, lineBuffer.size() / 3);
    check_gl_error();
    glBindVertexArray(0);
    check_gl_error();
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    check_gl_error();
}

void GLDebugDrawer::init() {
    lineBuffer.reserve(512 * 1024);

    lineshader = get_shader("res/shaders/lineShader", { "pos" },
                            uniformsOf(LineU::NAMES));

    m_debugMode = DBG_DrawWireframe;

    glGenVertexArrays(1, &m_vao);
    check_gl_error();
    glGenBuffers(1, &m_bufs[0]);
    check_gl_error();
}

void GLDebugDrawer::drawLine(const btVector3& from, const btVector3& to, const btVector3& color) {
    const glm::dvec3 a(from.getX(), from.getY(), from.getZ());
    const glm::dvec3 b(to.getX(), to.getY(), to.getZ());
    const glm::vec3 ra(a - renderOrigin);
    const glm::vec3 rb(b - renderOrigin);
    lineBuffer.push_back(ra.x);
    lineBuffer.push_back(ra.y);
    lineBuffer.push_back(ra.z);
    lineBuffer.push_back(rb.x);
    lineBuffer.push_back(rb.y);
    lineBuffer.push_back(rb.z);
}

void debug_draw(const Camera * camera) {
    world.physics->Draw(camera);
}

void create_physics(void) {
    world.physics = std::make_unique<PhysicsEngine>();
}

void PhysicsEngine::Draw(const Camera * camera) {
    if(debugDrawer == nullptr) {
        debugDrawer = std::make_unique<GLDebugDrawer>();
        debugDrawer->init();   // init() sets the wireframe mode
        dynamicsWorld->setDebugDrawer(debugDrawer.get());
    }
    debugDrawer->lineBuffer.clear();
    // set BEFORE debugDrawWorld: drawLine subtracts it as the buffer fills
    debugDrawer->renderOrigin = camera->GetRenderOrigin();
    dynamicsWorld->debugDrawWorld();
    debugDrawer->Draw(camera);
}

PhysicsEngine::PhysicsEngine() {
    // %zu: size_t is unsigned long on linux, unsigned long long on windows.
    printf("sizeof(btScalar): %zu\n", sizeof(btScalar));
    assert(sizeof(btScalar) == 8);

    collisionConfiguration = new btDefaultCollisionConfiguration();
    dispatcher = new btCollisionDispatcher(collisionConfiguration);
    overlappingPairCache = new btDbvtBroadphase();
    solver = new btSequentialImpulseConstraintSolver;
    dynamicsWorld = new btDiscreteDynamicsWorld(dispatcher, overlappingPairCache, solver, collisionConfiguration);

    dynamicsWorld->setGravity(btVector3(0, 0, 0));
    dynamicsWorld->setApplySpeculativeContactRestitution(true);
    // The debug drawer is GL; Draw() builds it on first use, so constructing
    // an engine headlessly (no context) is legal (#1685 P1).
}

PhysicsEngine::~PhysicsEngine() {
    delete dynamicsWorld;
    delete solver;
    delete overlappingPairCache;
    delete dispatcher;
    delete collisionConfiguration;
}

void PhysicsEngine::tick(float timeStep) {
    /* Snapshot the point velocity of every simulated body before the solve: a
       contact's closing speed is gone by the time the manifold is readable.
       Static bodies are absent (zero velocity); kinematic ones carry their own. */
    prevVel.clear();
    auto &dyn = dynamicsWorld->getNonStaticRigidBodies();
    prevVel.reserve((size_t)dyn.size());
    for(int i = 0; i < dyn.size(); i++) {
        const btRigidBody *rb = dyn[i];
        const btVector3 &v = rb->getLinearVelocity();
        const btVector3 &w = rb->getAngularVelocity();
        const btVector3 &c = rb->getCenterOfMassPosition();
        prevVel.emplace_back(rb, PrevVel{glm::dvec3(v.x(), v.y(), v.z()),
                                         glm::dvec3(w.x(), w.y(), w.z()),
                                         glm::dvec3(c.x(), c.y(), c.z())});
    }
    auto byObj = [](const PrevEntry &a, const PrevEntry &b) { return a.first < b.first; };
    std::sort(prevVel.begin(), prevVel.end(), byObj);   // prevVelOf lower-bounds it

    dynamicsWorld->stepSimulation(timeStep, 1, timeStep);

    /* One record per contact POINT, not per manifold: a compound lands on several
       parts at once, and the damage model will need each. Speed reads the pre-step
       snapshot at the current point (substep travel is under threshold resolution). */
    contactImpacts.clear();
    auto prevVelOf = [this](const btCollisionObject *o) -> const PrevVel * {
        auto it = std::lower_bound(prevVel.begin(), prevVel.end(), o,
            [](const PrevEntry &e, const btCollisionObject *k) { return e.first < k; });
        return (it != prevVel.end() && it->first == o) ? &it->second : nullptr;
    };
    for(int mi = 0; mi < dispatcher->getNumManifolds(); mi++) {
        const btPersistentManifold *man = dispatcher->getManifoldByIndexInternal(mi);
        const btCollisionObject *o0 = man->getBody0();
        const btCollisionObject *o1 = man->getBody1();
        glm::dvec3 v0(0.0), w0(0.0), c0(0.0), v1(0.0), w1(0.0), c1(0.0);
        /* Absent from the snapshot = static = zero velocity. */
        if(const PrevVel *p = prevVelOf(o0)) {
            v0 = p->lin; w0 = p->ang; c0 = p->com;
        }
        if(const PrevVel *p = prevVelOf(o1)) {
            v1 = p->lin; w1 = p->ang; c1 = p->com;
        }
        for(int pi = 0; pi < man->getNumContacts(); pi++) {
            const btManifoldPoint &pt = man->getContactPoint(pi);
            /* No impulse = no contact this step (a speculative point that never
               closed). The support impulse at rest is tiny and its speed ~0. */
            if(!(pt.m_appliedImpulse > 0.0)) { continue; }
            const btVector3 &pa = pt.getPositionWorldOnA();
            const btVector3 &pb = pt.getPositionWorldOnB();
            const glm::dvec3 pointA(pa.x(), pa.y(), pa.z());
            const glm::dvec3 pointB(pb.x(), pb.y(), pb.z());
            const btVector3 &nb = pt.m_normalWorldOnB;
            const glm::dvec3 normal(nb.x(), nb.y(), nb.z());
            const glm::dvec3 va = v0 + glm::cross(w0, pointA - c0);
            const glm::dvec3 vb = v1 + glm::cross(w1, pointB - c1);
            /* normal points b -> a; a closing pair has a moving toward b, so
               the relative velocity dotted with it is negative. */
            const double speed = -glm::dot(va - vb, normal);
            if(!(speed > 0.0)) { continue; }
            ContactImpact ci;
            ci.a = o0;
            ci.b = o1;
            ci.pointA = pointA;
            ci.pointB = pointB;
            ci.normal = normal;
            ci.speed = speed;
            ci.impulse = (double)pt.m_appliedImpulse;
            ci.indexA = pt.m_index0;
            ci.indexB = pt.m_index1;
            contactImpacts.push_back(ci);
        }
    }
}

void PhysicsEngine::take_contact_impacts(std::vector<ContactImpact> &out) {
    out.insert(out.end(), contactImpacts.begin(), contactImpacts.end());
    contactImpacts.clear();
}

void physics_tick(float timeStep) {
    world.physics->tick(timeStep);
}

void take_contact_impacts(std::vector<ContactImpact> &out) {
    world.physics->take_contact_impacts(out);
}

btRigidBody *addTerrainCollision(Mesh *m, const glm::dvec3 &anchor) {
    return world.physics->AddTerrainCollision(m, anchor);
}

void removeTerrainCollision(btRigidBody *b) {
    world.physics->RemoveTerrainCollision(b);
}

int terrain_collision_count() {
    return world.physics != nullptr ? world.physics->terrainColliderCount() : 0;
}

void PhysicsEngine::RemoveTerrainCollision(btRigidBody *b) {
    dynamicsWorld->removeRigidBody(b);
    n_terrain_colliders--;
    // Bullet frees NONE of these (~btRigidBody is a no-op): free interface ->
    // shape -> motion state. ~GeoPatch frees the mesh after this, so the
    // pointers stay valid.
    btTriangleMeshShape *t =
        static_cast<btTriangleMeshShape *>(b->getCollisionShape());
    delete t->getMeshInterface();
    delete t;
    delete b->getMotionState();
}

btRigidBody *PhysicsEngine::AddTerrainCollision(Mesh *m,
                                                const glm::dvec3 &anchor) {
    btTransform startTransform;
    startTransform.setIdentity();
    // The patch mesh is baked relative to its anchor (terragen.h GridGeom):
    // placing the body there puts the triangles back in body-frame coords.
    startTransform.setOrigin(btVector3(anchor.x, anchor.y, anchor.z));

    // Terrain-only triangles: the skirt tail (numInnerIndices) is render-only
    // crack filler UNDER the surface -- in the BVH it would be a hidden
    // two-sided collision slab. 0 means no skirt.
    const unsigned int inner = m->numInnerIndices();
    const unsigned int num_tris = (inner != 0) ? inner / 3
                                               : m->num_indices / 3;
    btTriangleIndexVertexArray *mesh_interface
        = new btTriangleIndexVertexArray(num_tris,
                                         m->is,
                                         3*sizeof(int),
                                         m->num_vertices,
                                         m->vs,
                                         3*sizeof(double));

    btBvhTriangleMeshShape *terrain
        = new btBvhTriangleMeshShape(mesh_interface, true, true);
    terrain->setMargin((btScalar)terrainMargin());

    btDefaultMotionState* myMotionState =
        new btDefaultMotionState(startTransform);

    btVector3 localInertia(0.0f, 0.0f, 0.0f);

    btRigidBody::btRigidBodyConstructionInfo
        rbInfo(0, myMotionState, terrain, localInertia);

    btRigidBody *b = new btRigidBody(rbInfo);

    dynamicsWorld->addRigidBody(b);
    n_terrain_colliders++;

    return b;
}

void PhysicsEngine::RegisterObject(Body *body, glm::vec3 pos,
                                   glm::vec3 rot, Mesh *collisionMesh)
{
    btTransform startTransform;
    startTransform.setIdentity();

    BuildHull(body, collisionMesh);
    btCollisionShape *hull = body->shape;

    startTransform.setOrigin(btVector3(pos.x, pos.y, pos.z));
    btQuaternion euler_rot(rot.x, rot.y, rot.z);
    startTransform.setRotation(euler_rot);

    btDefaultMotionState* myMotionState =
        new btDefaultMotionState(startTransform);

    btVector3 localInertia(1.0f, 1.0f, 1.0f);

    if(body->mass != 0.0f) {
        hull->calculateLocalInertia(body->mass, localInertia);
    }

    btRigidBody::btRigidBodyConstructionInfo
        rbInfo(body->mass, myMotionState, hull, localInertia);

    rbInfo.m_friction = (btScalar)kDefaultHullFriction;

    btRigidBody *b = new btRigidBody(rbInfo);
    // Back-pointer for groundRay's hitBody; the Body owns this rigid body.
    b->setUserPointer(body);

    setRigidBody(body, b);
    dynamicsWorld->addRigidBody(b);
}

/* Convex hull of the body's mesh, stored on the Body (which owns it).
   collisionMesh overrides the visual mesh: hull only what should collide. */
void PhysicsEngine::BuildHull(Body *body, Mesh *collisionMesh) {
    Mesh *m = collisionMesh != nullptr ? collisionMesh : body->mesh;

    assert(m->vs != NULL);
    assert(m->num_vertices >= 3);

    // Bullet cannot collide concave-vs-concave: anything that moves must stay convex.
    btConvexHullShape *hull = new btConvexHullShape(m->vs, (int)m->num_vertices,
                                                    3 * sizeof(double));
    // Reduce to extreme vertices: geometrically identical, projectedArea sorts these every substep.
    hull->optimizeConvexHull();

    // The body carries its resolved margin (ship def > catalog, resolveHullMargin).
    const double margin = effectiveHullMargin(body);
    hull->setMargin(margin);
    body->shape = hull;
}

void BuildPartHull(Body *body) {
    world.physics->BuildHull(body);
}

/* Body's Bullet-side lifecycle, out of body.h so that header stays Bullet-free. */
Body::~Body() {
    if(btBody != nullptr) {
        // Bullet never frees the body's motion state (~btRigidBody is
        // a no-op) -- ours to free before the body that points at it.
        delete btBody->getMotionState();
    }
    delete btBody;
    delete shape;
    /* mesh/shader/texture are shared (the asset registries own them) --
       never freed here. The hull shape copied the mesh's vertices at build
       time, so it holds no pointer into the mesh. */
}

void Body::UpdateModelMatrix() {
    btBody->getCenterOfMassTransform().getOpenGLMatrix(&model_matrix[0][0]);
}

void captureHullVerts(Body *body) {
    /* The collision hull's vertices (part-local frame) for the projected-area
       drag (drag.h projectedArea). Read from body->shape -- the SAME shape the
       collision uses -- so the drag silhouette matches it by construction. */
    if(const btConvexHullShape *hull =
           static_cast<const btConvexHullShape *>(body->shape)) {
        const int n = hull->getNumVertices();
        body->hullVerts.reserve(n);
        for(int i = 0; i < n; i++) {
            btVector3 v;
            hull->getVertex(i, v);
            body->hullVerts.push_back(
                glm::dvec3(v.getX(), v.getY(), v.getZ()));
        }
    }
}

/* Buoyancy shape: the collision hull again, with faces, so water::clipBelow can
   cut it by the sea plane. Built once per part beside hullVerts. */
void captureWaterHull(Body *body) {
    body->waterHull = water::Hull{};
    const std::vector<glm::dvec3> &vs = body->hullVerts;
    if(vs.size() < 4) { return; }
    btConvexHullComputer computer;
    const btScalar shrink = computer.compute(&vs[0].x, (int)sizeof(glm::dvec3),
                                             (int)vs.size(), 0.0, 0.0);
    if(shrink < 0.0 || computer.faces.size() < 4) { return; }
    water::Hull &h = body->waterHull;
    const int nv = (int)computer.vertices.size();
    h.verts.resize((size_t)nv);
    glm::dvec3 inside(0.0);
    for(int i = 0; i < nv; i++) {
        const btVector3 &v = computer.vertices[i];
        h.verts[(size_t)i] = glm::dvec3(v.x(), v.y(), v.z());
        inside += h.verts[(size_t)i];
    }
    if(nv > 0) { inside /= (double)nv; }
    h.faceStart.push_back(0);
    for(int f = 0; f < computer.faces.size(); f++) {
        const btConvexHullComputer::Edge *e0 = &computer.edges[computer.faces[f]];
        const btConvexHullComputer::Edge *e = e0;
        std::vector<uint32_t> face;
        do {
            face.push_back((uint32_t)e->getSourceVertex());
            e = e->getNextEdgeOfFace();
        } while(e != e0 && face.size() <= (size_t)nv);
        if(face.size() < 3 || face.size() > (size_t)nv) {
            h = water::Hull{};
            return;
        }
        /* Faces must be CCW seen from outside: flip against the vertex mean. */
        glm::dvec3 nrm(0.0), fc(0.0);
        for(size_t i = 0; i < face.size(); i++) {
            const glm::dvec3 &a = h.verts[face[i]];
            const glm::dvec3 &b = h.verts[face[(i + 1) % face.size()]];
            nrm += glm::cross(a, b);
            fc += a;
        }
        fc /= (double)face.size();
        if(glm::dot(nrm, fc - inside) < 0.0) {
            std::reverse(face.begin(), face.end());
        }
        for(uint32_t idx : face) { h.faceVerts.push_back(idx); }
        h.faceStart.push_back((uint32_t)h.faceVerts.size());
    }
    if(!water::measure(h)) { h = water::Hull{}; }
}

struct AnyContactCallback : public btCollisionWorld::ContactResultCallback {
    bool any = false;
    btScalar addSingleResult(btManifoldPoint &,
                             const btCollisionObjectWrapper *, int, int,
                             const btCollisionObjectWrapper *, int, int) {
        any = true;
        return btScalar(0);
    }
};

bool PhysicsEngine::BodyInContact(Body *body) {
    AnyContactCallback cb;
    dynamicsWorld->contactTest(body->btBody, cb);
    return cb.any;
}

struct GroundRayCallback : public btCollisionWorld::ClosestRayResultCallback {
    const btCollisionObject *skip;
    GroundRayCallback(const btVector3 &from, const btVector3 &to,
                      const btCollisionObject *s)
        : ClosestRayResultCallback(from, to), skip(s) {}
    bool needsCollision(btBroadphaseProxy *proxy) const override {
        if(proxy->m_clientObject == skip) { return false; }
        return ClosestRayResultCallback::needsCollision(proxy);
    }
};

bool PhysicsEngine::groundRay(const glm::dvec3 &from, const glm::dvec3 &to,
                              glm::dvec3 &hit, glm::dvec3 &normal,
                              const Body *skip, Body **hitBody) {
    const btVector3 f(from.x, from.y, from.z), t(to.x, to.y, to.z);
    GroundRayCallback cb(f, t, skip != nullptr ? skip->btBody : nullptr);
    dynamicsWorld->rayTest(f, t, cb);
    if(!cb.hasHit()) { return false; }
    const btVector3 &hp = cb.m_hitPointWorld;
    const btVector3 &hn = cb.m_hitNormalWorld;
    hit = glm::dvec3(hp.getX(), hp.getY(), hp.getZ());
    normal = glm::dvec3(hn.getX(), hn.getY(), hn.getZ());
    if(hitBody != nullptr) {
        *hitBody = static_cast<Body *>(cb.m_collisionObject->getUserPointer());
    }
    return true;
}



double PhysicsEngine::hullExtentAlong(const Body *hull, const glm::dvec3 &dir) const {
    if(hull == nullptr || hull->btBody == nullptr) { return 0.0; }
    btVector3 lo, hi;
    btRigidBody *rb = hull->btBody;
    rb->getCollisionShape()->getAabb(rb->getCenterOfMassTransform(), lo, hi);
    const btVector3 c = rb->getCenterOfMassPosition();
    double ext = 0.0;
    for(int i = 0; i < 8; i++) {
        const double cx = ((i & 1) ? hi.getX() : lo.getX()) - c.getX();
        const double cy = ((i & 2) ? hi.getY() : lo.getY()) - c.getY();
        const double cz = ((i & 4) ? hi.getZ() : lo.getZ()) - c.getZ();
        const double d = cx * dir.x + cy * dir.y + cz * dir.z;
        if(d > ext) { ext = d; }
    }
    return ext;
}

void PhysicsEngine::RemoveBody(Body *body) {
    dynamicsWorld->removeRigidBody(body->btBody);
}

void RemoveBody(Body *body) {
    world.physics->RemoveBody(body);
}

void PhysicsEngine::AddBody(Body *body) {
    dynamicsWorld->addRigidBody(body->btBody);
}

void AddPhysicsBody(Body *body) {
    world.physics->AddBody(body);
}

void RegisterPhysicsBody(Body *body, glm::vec3 pos, glm::vec3 rot, Mesh *collisionMesh)
{
    world.physics->RegisterObject(body, pos, rot, collisionMesh);
}

void SetFriction(Body *b, double mu) {
    getRigidBody(b)->setFriction(mu);
}


void ApplyCentralForce(Body *body, glm::dvec3 force) {
    getRigidBody(body)->applyCentralForce(btVector3(force.x, force.y, force.z));
}

void ApplyForce(Body *body, glm::dvec3 rel, glm::dvec3 force) {
    // Bullet's signature is applyForce(force, rel_pos).
    getRigidBody(body)->applyForce(btVector3(force.x, force.y, force.z),
                                   btVector3(rel.x, rel.y, rel.z));
}

void ApplyTorque(Body *body, glm::dvec3 torque) {
    getRigidBody(body)->applyTorque(btVector3(torque.x, torque.y, torque.z));
}

glm::dvec3 GetAccumulatedForce(Body *body) {
    /* Contacts solve as impulses and never pass through this accumulator, so
       it says nothing about solver friction -- fine while the ground law's
       ride height keeps the hull off its own collision hull (src/wheel.h). */
    const btVector3 &f = getRigidBody(body)->getTotalForce();
    return glm::dvec3(f.getX(), f.getY(), f.getZ());
}

/* Read from the SHAPE, not a rigid body's stored props: a ship part has no
   rigid body. Per-kg figure cached on the Body (inertiaPerKg). */
glm::dvec3 getInertiaDiag(Body *body) {
    if(body->mass == 0.0 || body->shape == nullptr) {
        return glm::dvec3(1.0, 1.0, 1.0);   // RegisterObject's placeholder
    }
    if(!body->inertiaCached) {
        btVector3 i(0, 0, 0);
        body->shape->calculateLocalInertia(1.0, i);
        body->inertiaPerKg = glm::dvec3(i.getX(), i.getY(), i.getZ());
        body->inertiaCached = true;
    }
    return body->inertiaPerKg * body->mass;
}

double impulseMass(Body *body, glm::dvec3 rel, glm::dvec3 dir) {
    /* Cross term scales as |dir|^2: a non-unit dir is a different quantity,
       so assert rather than renormalise (a silent fix hides a bad basis). */
    assert(glm::dot(dir, dir) > 0.99 && glm::dot(dir, dir) < 1.01);
    btRigidBody *r = getRigidBody(body);
    const double invM = r->getInvMass();
    if(invM <= 0.0) { return 0.0; }
    const btVector3 rr(rel.x, rel.y, rel.z), dd(dir.x, dir.y, dir.z);
    const btVector3 c = rr.cross(dd);
    const btVector3 k = r->getInvInertiaTensorWorld() * c;
    return 1.0 / (invM + c.dot(k));     // invM > 0 alone makes the denominator > 0
}

glm::dvec3 GetPosition(Body *b) {
    const btVector3& pos = getRigidBody(b)->getCenterOfMassPosition();
    return glm::dvec3(pos.getX(), pos.getY(), pos.getZ());
}

glm::dvec3 GetVelocity(Body *b) {
    const btVector3& vel = getRigidBody(b)->getLinearVelocity();
    return glm::dvec3(vel.getX(), vel.getY(), vel.getZ());
}

glm::dvec3 GetAngVelocity(Body *b) {
    const btVector3& vel = getRigidBody(b)->getAngularVelocity();
    return glm::dvec3(vel.getX(), vel.getY(), vel.getZ());
}

glm::dmat3 GetOrient(Body *b) {
    // Bullet's basis matrix is row-major, glm::dmat3 column-major: a direct
    // element copy silently transposes. Go through a quaternion.
    btQuaternion q;
    getRigidBody(b)->getCenterOfMassTransform().getBasis().getRotation(q);
    // GLM's 4-scalar quaternion constructor is (w, x, y, z) -- w FIRST.
    glm::dquat gq(q.w(), q.x(), q.y(), q.z());
    return glm::mat3_cast(gq);
}

void SetVelocity(Body *b, glm::dvec3 vel) {
    btVector3 btvel = btVector3(vel.x, vel.y, vel.z);
    getRigidBody(b)->setLinearVelocity(btvel);
}

void SetAngVelocity(Body *b, glm::dvec3 vel) {
    btVector3 btvel = btVector3(vel.x, vel.y, vel.z);
    getRigidBody(b)->setAngularVelocity(btvel);
}

void setPosRot(Body *b, glm::dvec3 pos, glm::dmat3 rot)
{
    btTransform t;
    t.setIdentity();

    t.setOrigin(btVector3(pos.x, pos.y, pos.z));

    glm::dquat gq = glm::quat_cast(rot);
    // Bullet's quaternion constructor is (x, y, z, w); GLM components are by name.
    t.setRotation(btQuaternion(gq.x, gq.y, gq.z, gq.w));

    getRigidBody(b)->proceedToTransform(t);
}

double hullExtentAlong(const Body *hull, const glm::dvec3 &dir) {
    return world.physics != nullptr ? world.physics->hullExtentAlong(hull, dir) : 0.0;
}

/* UNUSED: a teleported kinematic body did NOT block the ship in this Bullet
   build, so orbital buildings stay STATIC colliders. Do not switch them to
   kinematic until that pass-through is fixed (docking follow-up #848). */
void MakeKinematic(Body *body) {
    btRigidBody *rb = getRigidBody(body);
    rb->setCollisionFlags(rb->getCollisionFlags()
                          | btCollisionObject::CF_KINEMATIC_OBJECT);
    rb->setActivationState(DISABLE_DEACTIVATION);
}

bool BodyInContact(Body *body) {
    return world.physics->BodyInContact(body);
}

bool groundRay(const glm::dvec3 &from, const glm::dvec3 &to,
               glm::dvec3 &hit, glm::dvec3 &normal, const Body *skip,
               Body **hitBody) {
    return world.physics->groundRay(from, to, hit, normal, skip, hitBody);
}





void NeverSleep(Body *body) {
    getRigidBody(body)->setSleepingThresholds(0.0, 0.0);
}

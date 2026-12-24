// terrain.cpp -- GeoPatch + TerrainBody method implementations (see terrain.h).
#include <numbers>
#include "terrain.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstdio>
#include <memory>
#include <vector>

// GeoPatch holds a btRigidBody* and deletes it in ~GeoPatch: the complete
// type is needed here.
#include "btcommon.h"
#include "physics.h"

#include <glm/gtc/quaternion.hpp>   // quat_cast: collision placement rotation
#include <glm/ext/matrix_clip_space.hpp>

#include "vehicle.h"   // Vehicle (Part::owner is a Vehicle*)
#include "part.h"      // Part (complete type: ~StaticBuilding deletes parked suits)
#include "buildingair.h"

// mesh + cloud texture are the body's; the shader is shared.
static void free_shell(TerrainBody::Shell *s) {
    if(s == nullptr) { return; }
    delete s->mesh;
    delete s->texture;
    delete s;
}

TerrainBody::~TerrainBody() {
    // No vehicles here: World::vehicles must already be empty, else a live
    // Vehicle holds this body's m_parent and frame.
    // Pads: registries own the render assets, so only the rigid Body goes.
    for(auto *p : pads) {
        RemoveBody(p->body);
        delete p->body;
        delete p;
    }
    pads.clear();
    for(int i = 0; i < 6; i++) { delete patches[i]; }
    free_shell(atmosphere);
    free_shell(clouds);
    free_shell(ocean);
    // The shared ring shader is registry-owned, not freed here.
    for(Mesh *m : ring_meshes) { delete m; }
    ring_meshes.clear();
    delete frame;
    delete rot_frame;
}

StaticBuilding::~StaticBuilding() {
    for(Part *p : crew) { delete p; }
    crew.clear();
    if(frame != nullptr) {
        // Pads are deleted BEFORE the body frames, so the parent is still
        // alive; detach before freeing (#850).
        if(frame->parent != nullptr) {
            auto &ch = frame->parent->children;
            ch.erase(std::remove(ch.begin(), ch.end(), frame), ch.end());
        }
        delete frame;
        frame = nullptr;
    }
}

/* ---- world-frame placement of collision content (#850) ------------------
   Terrain leaves are baked at rot-frame anchors, but the ONE Bullet world
   rides the active ship's frame (World::worldFrame); these apply rot -> world. */

static void placePatchCollision(GeoPatch *p, const glm::dmat3 &O, const glm::dvec3 &T) {
    if(p == nullptr) { return; }
    if(p->collision != nullptr) {
        btTransform t;
        t.setIdentity();
        const glm::dvec3 pos = O * p->anchor + T;
        t.setOrigin(btVector3(pos.x, pos.y, pos.z));
        const glm::dquat q = glm::quat_cast(O);
        t.setRotation(btQuaternion(q.x, q.y, q.z, q.w));
        // The same pose-only teleport setPosRot uses.
        p->collision->proceedToTransform(t);
    }
    for(int i = 0; i < 4; i++) { placePatchCollision(p->kids[i], O, T); }
}

void TerrainBody::collisionPlace(glm::dmat3 &O, glm::dvec3 &T) const {
    Frame *to = worldFrame ? worldFrame : rot_frame;
    if(rot_frame == nullptr || to == nullptr || to == rot_frame) {
        O = glm::dmat3(1.0);
        T = glm::dvec3(0.0);
        return;
    }
    O = rot_frame->GetOrientRelTo(to);
    T = rot_frame->GetPositionRelTo(to);
}

void TerrainBody::setWorldFrame(Frame *wf) {
    if(wf == worldFrame) { return; }
    worldFrame = wf;
    glm::dmat3 O; glm::dvec3 T;
    collisionPlace(O, T);
    for(int i = 0; i < 6; i++) { placePatchCollision(patches[i], O, T); }
}

glm::dvec3 StaticBuilding::origin() const {
    const double h = (double)parent->GetTerrainHeight(glm::vec3(dir));
    return dir * (h + height_m);
}

Frame *StaticBuilding::poseFrame() const {
    // A surface pad's pose is in the spin frame; an orbital building's is in the
    // body's inertial frame (where its Kepler conic lives).
    return orbital ? parent->frame->getNonRotFrame() : parent->frame->getRotFrame();
}

void StaticBuilding::writeColliderPose() {
    /* A ship that can touch the deck is inside the building's bubble, so a live
       deck is static at the origin of the building's OWN frame, not the active
       ship's (#850). Writing the pose directly also avoids composing posePos
       against the frame's per-TICK snapshot, which would jitter the deck. */
    if(live && frame != nullptr) {
        setPosRot(body, glm::dvec3(0.0), glm::dmat3(1.0));
        return;
    }
    setPosRot(body, posePos, poseOrient);   // out of the world: poseFrame coords
}

void StaticBuilding::tickPose(double time) {
    if(air) {
        // Wind-riding drift in the rotating frame, on the continuous ENU basis.
        const buildingair::Pose p = buildingair::poseAt(
            airR, airLat, airLon0, airDriftRate, airHeading, time);
        posePos = p.pos;
        poseOrient = p.orient;
        writeColliderPose();
        // Stays STATIC (buildings.cpp): in the bubble the deck is genuinely at
        // rest, so zero-velocity static bodies grip (#850).
        return;
    }
    if(!orbital) { return; }
    const buildingorbit::Pose p = buildingorbit::poseAt(
        epochPos, epochVel, orbMu, attMode, spinAxis, spinRate, time);
    posePos = p.pos;
    poseOrient = p.orient;
    // Same pose the draw uses, so collider and mesh cannot disagree.
    writeColliderPose();
}

void StaticBuilding::tickFrame(double time) {
    // The bubble node rides the SAME pure law as the collider pose, and the law
    // also supplies the velocity/acceleration/spin the frame math composes
    // (#850). Per-tick is enough: in the bubble the deck is STATIC.
    if(frame == nullptr) { return; }
    if(air) {
        const buildingair::State s = buildingair::stateAt(
            airR, airLat, airLon0, airDriftRate, airHeading, time);
        frame->SetDrivenState(s.pos, s.vel, s.accel, s.orient, s.omega_own);
    } else if(orbital) {
        const buildingorbit::State s = buildingorbit::stateAt(
            epochPos, epochVel, orbMu, attMode, spinAxis, spinRate, time);
        frame->SetDrivenState(s.pos, s.vel, s.accel, s.orient, s.omega_own);
    }
}

/* Body-fixed keys, quantised. A pad never moves and Kerbin carries the sun across
   0.017 deg of sky per sim second, so a 1e-4 rad key (~0.006 deg) re-marches a parked
   pad a few times a second while a driven building re-marches whenever it moves. */
float StaticBuilding::sunShadow() {
    assert(parent != nullptr && parent->frame != nullptr
           && "a pad with no body has no sun to be lit by");
    if(sun == nullptr || sun == parent) {
        shadowKnown = false;   // the march already answers "lit" for both; ask every time
        shadowElevDeg = NoHorizon;
        shadowSeen = ComputeTerrainShadow(parent, poseFrame(), posePos, sun);
        shadowMarched = true;
        return shadowSeen;
    }
    Frame *rot = parent->frame->getRotFrame();
    const glm::dmat3 toBody = glm::transpose(rot->root_orient);
    Frame *pf = poseFrame();
    const glm::dvec3 here = pf->root_orient * posePos + pf->root_pos;
    // Body-fixed numbers from two different bodies would alias: parent and sun are
    // assigned once, at placement (buildings.cpp), and never swapped.
    const glm::dvec3 off = toBody * (here - rot->root_pos);
    const glm::dvec3 toSun = toBody * (sun->frame->root_pos - here);
    const glm::dvec3 poseKey = glm::round(off * 4.0) * 0.25;
    const glm::dvec3 dirKey = glm::round(
        glm::normalize(toSun) * 1e4) * 1e-4;
    /* The star over this pad's OWN horizon, kept fresh even on a cache hit: a pad under a
       down sun that reads lit has a stale verdict and nowhere else to blame (#1479). The
       door law (#1416) gates the asin; a pad at its body's centre gets NoHorizon, not 0. */
    const double zen = glm::dot(glm::normalize(off), glm::normalize(toSun));
    shadowElevDeg = (zen >= -1.0 && zen <= 1.0) ? glm::degrees(asinUnit(zen)) : NoHorizon;
    if(shadowKnown && poseKey == shadowPose && dirKey == shadowDir) {
        shadowSeen = shadowVerdict;
        shadowMarched = false;
        return shadowVerdict;
    }
    shadowPose = poseKey;
    shadowDir = dirKey;
    shadowKnown = true;
    shadowVerdict = ComputeTerrainShadow(parent, pf, posePos, sun);
    shadowSeen = shadowVerdict;
    shadowMarched = true;
    return shadowVerdict;
}

PartEnv TerrainBody::partEnv(const Camera *camera, bool haze, double time) const {
    PartEnv env;
    const glm::dvec3 center = glm::dvec3(transform[3]);
    env.camRel = glm::vec3(camera->GetPos() - center);
    env.envOrigin = glm::vec3(camera->GetRenderOrigin() - center);
    env.bodyRot = glm::mat3(transform);
    env.hazeColor = surface.atmosphere.color;
    env.hazeParams = hazeParams(haze);
    env.skyParams = skyParams();
    env.seaColor = surface.sea_color;
    const bool mesh_sea = surface.has_sea && surface.ocean_mode == OceanMode::Mesh;
    env.waterRadius = mesh_sea ? (float)seaLevelRadius() : 0.0f;
    env.camAlt = mesh_sea ? (float)cameraSeaAltitude(camera) : 0.0f;
    env.camRender = glm::vec3(camera->GetPos() - camera->GetRenderOrigin());
    env.atmos = surface.atmosphere.physical() ? 1.0f : 0.0f;
    if(mesh_sea) {
        // Small offset from the sea point under renderOrigin: the shader's side test
        // cannot compare a 6.4e6 m float radius directly (0.5 m of ulp, #1708).
        const glm::dvec3 o = camera->GetRenderOrigin() - center;
        const double olen = glm::length(o);
        const glm::dvec3 up = olen > 0.0 ? o / olen : glm::dvec3(0.0, 1.0, 0.0);
        const glm::dvec3 seaPoint = center + up * (double)(float)waterSurfaceRadius();
        env.seaRef = glm::vec3(camera->GetRenderOrigin() - seaPoint);
    }
    const bool has_clouds = clouds != nullptr && clouds->texture != nullptr
                         && cloud_radius > 0.0f && clouds->coverage_ready;
    if(has_clouds) {
        const float drift = (float)(time * surface.clouds.drift)
                          / (float)(2.0 * glm::pi<double>() * surface.clouds.freq);
        env.cloudParams = glm::vec4(cloud_radius, drift, 0.65f, 0.0f);
        env.cloudTex = clouds->texture;
    }
    return env;
}

void StaticBuilding::Draw(const Camera *camera, const TerrainBody *current,
                          Frame *renderFrame, bool haze, double time) {
    if(current != parent) { return; }
    Frame *pf = poseFrame();
    const float shadow = sunShadow();
    const glm::dvec3 pad_root = pf->root_orient * posePos + pf->root_pos;
    glm::vec3 sunlightVec =
        glm::vec3(TerrainBody::LightDirFrom(pad_root, sun, renderFrame));
    // The pose lives in poseFrame, not the render frame: skipping this leaves a
    // pad spin-stale (#847) and puts an inertial building in the wrong place.
    const glm::dmat3 O = pf->GetOrientRelTo(renderFrame);
    const glm::dvec3 t = pf->GetPositionRelTo(renderFrame) + O * posePos;
    const glm::dmat4 model = glm::translate(glm::dmat4(1.0), t)
                           * glm::dmat4(O * poseOrient);
    // Site buildings keep the default "paint" finish (#1772), like hull paint.
    DrawModelAt(camera, body->mesh, body->shader, body->texture, model,
                sunlightVec, shadow, glm::dmat4(1.0), DrawOpts(),
                parent->partEnv(camera, haze, time));
}

GeoPatch::~GeoPatch() {
    body->alive.erase(this);
    delete kids[0];
    delete kids[1];
    delete kids[2];
    delete kids[3];
    if(collision != NULL) {
        removeTerrainCollision(collision);
        delete collision;
    }
    delete mesh;   // owned (procedural grid); the shader is shared
}

void GeoPatch::requestSubdivide(JobRunner &jobs, double px_width, bool sync) {
    // px_width doubles as the queue priority (job.h::post), so a subdivision
    // always outranks the one-shot jobs that post at 0.0.
    assert(px_width > 0.0 && "a subdivision request is past its LOD budget");
    subdivide_in_flight = true;
    TerrainBody *body = this->body;
    Shader *shader = body->shader;
    // Value snapshot: the worker never reads the main-thread-owned body.
    const TerrainParams tp = body->params();
    const glm::vec3 v0 = this->v0, v1 = this->v1, v2 = this->v2, v3 = this->v3;
    const int child_depth = depth + 1;
    GeoPatch *parent = this;

    /* --terrain-sync: build AND attach in the same frame, so the tree (and the
       Bullet hull on max-depth leaves) is a pure function of camera history --
       two scripted runs match under a parked hull (#1262). No alive/flag guards
       needed: nothing else can touch this patch before the attach. */
    if(sync) {
        buildKidsNow();   // clears subdivide_in_flight
        return;
    }

    jobs.post("Terrain", [body, shader, tp, v0, v1, v2, v3, child_depth, parent]()
              -> std::function<void()> {
        // Worker thread: pure math, no game state, GL or imgui. The shared_ptr
        // lets the result outlive this body.
        glm::vec3 quad[4][4];
        subdivideCorners(v0, v1, v2, v3, quad);
        std::shared_ptr<std::array<GridGeom, 4> > geoms =
            std::make_shared<std::array<GridGeom, 4> >();
        for(int q = 0; q < 4; q++) {
            // has_skirt: children are always depth >= 2.
            geoms->at(q) = buildGridGeom(tp, true, child_depth, quad[q][0],
                                         quad[q][1], quad[q][2], quad[q][3]);
        }
        // Main-thread continuation: attach the children (GL + collision)
        // or discard the grids.
        return [body, shader, child_depth, geoms, parent]() {
            // Drop the grids if a grandparent's collapse freed the subtree.
            // patchAlive is a POINTER check: it holds only because every
            // continuation lands inside one poll() and parents precede children.
            // Break that ordering and this needs a per-patch id.
            if(!body->patchAlive(parent) || !parent->subdivide_in_flight) {
                return;
            }
            glm::vec3 quad[4][4];
            subdivideCorners(parent->v0, parent->v1, parent->v2,
                             parent->v3, quad);
            // The flag check above is what makes this true: a takeover built the kids
            // inline and cleared the flag, so its grids were discarded instead.
            assert(parent->kids[0] == NULL);
            for(int q = 0; q < 4; q++) {
                parent->kids[q] = new GeoPatch(body, shader, child_depth,
                                               quad[q][0], quad[q][1],
                                               quad[q][2], quad[q][3],
                                               geoms->at(q));
            }
            parent->subdivide_in_flight = false;
        };
    }, px_width);
}

GeoPatch::GeoPatch(TerrainBody *body, Shader *shader, int depth, glm::vec3 v0, glm::vec3 v1, glm::vec3 v2, glm::vec3 v3, const GridGeom &geom) {
    this->shader = shader;   // shared (the body's terrain shader)
    mesh = nullptr;          // set below, once the grid is built
    kids[0] = NULL;
    kids[1] = NULL;
    kids[2] = NULL;
    kids[3] = NULL;
    this->body = body;
    this->depth = depth;
    this->v0 = v0;
    this->v1 = v1;
    this->v2 = v2;
    this->v3 = v3;
    this->anchor = geom.anchor;
    this->centroid = glm::normalize(v0 + v1 + v2 + v3);
    // Cached here: the height sample is a full noise evaluation, not per-frame.
    centroid_height = (double)body->GetTerrainHeight(centroid);
    // Mean of the four edge chords, NOT one edge: midpoint subdivision leaves
    // siblings unequal-edged and a single edge biases the LOD threshold.
    width_m = (double)body->radius * patchWidthUnit(v0, v1, v2, v3);
    relief_m = geom.relief_m;
    height_lo = geom.height_lo;
    aux_asl_hi = geom.aux_asl_hi;
    baked_mean = gridColourMean(geom);   // what a probe re-bakes against (#1638)
    // Exactly one depth carries the collision mesh, so parent and child never
    // both hold a hull. The level is the body's law depth capped by the visual
    // cap, not the cap itself, so a finer mesh leaves the ground where it was.
    bool has_collision = depth == body->collider_depth;
    // GridGeom (pure math) -> Mesh (GL upload): main thread only.
    std::vector<PosNorColVertex> pv(geom.verts.size());
    for(size_t i = 0; i < pv.size(); i++) {
        pv[i] = PosNorColVertex(geom.verts[i].pos, geom.verts[i].normal,
                                geom.verts[i].color, geom.verts[i].aux);
    }
    Mesh *grid_mesh = new Mesh;
    grid_mesh->FromData(pv.data(), (unsigned int)pv.size(),
                        geom.indices.data(), (unsigned int)geom.indices.size(),
                        has_collision, geom.num_inner);
    mesh = grid_mesh;   // owned by this patch
    if(has_collision == true) {
        collision = addTerrainCollision(grid_mesh, anchor);
        /* A leaf born while the world rides another frame (a bubble, an inertial
           coast) needs that frame's transform, not the rot anchor alone (#850). */
        glm::dmat3 O; glm::dvec3 T;
        body->collisionPlace(O, T);
        placePatchCollision(this, O, T);
    } else {
        collision = NULL;
    }
    body->alive.insert(this);
}

GridGeom GeoPatch::rebuildGeom() const {
    return buildGridGeom(body->params(), true, depth, v0, v1, v2, v3);
}

/* Which child the drill follows for u: first that holds it, else nearest centroid. A
   float32 corner can leave a direction in the parent and in none of the four, so the drill
   owes the hull a level, not a quadrant (#1570). One spelling for seedColumnTo and #1638. */
GeoPatch *GeoPatch::childHolding(const glm::dvec3 &u) const {
    GeoPatch *near = nullptr;
    double near_dot = -2.0;
    for(int q = 0; q < 4; q++) {
        if(kids[q] == nullptr) { continue; }
        if(kids[q]->holdsDir(u)) { return kids[q]; }
        const double d = glm::dot((glm::dvec3)kids[q]->centroid, u);
        if(d > near_dot) { near_dot = d; near = kids[q]; }
    }
    return near;
}

/* Conservative bounding-sphere frustum test (#120): sphere at the centroid, radius `rad`
   from the caller (2x mean edge chord), side + near planes only (reverse-Z infinite far).
   True = provably no pixel. Its premise (span <= 0.65w) is measured by [terrain] (#1687). */
static bool patchCulled(const GeoPatch *p, const TerrainBody *body,
                        const Camera *camera, double rad) {
    const glm::dvec3 wc = body->transform
        * glm::dvec4(p->centroid_height * (glm::dvec3)p->centroid, 1.0);
    const glm::dvec4 vs = camera->GetView()
                        * glm::dvec4(wc - camera->GetRenderOrigin(), 1.0);
    const double zv = -vs.z;                       // depth in front of camera
    const double mNear = zv - (double)camera->zNear + rad;
    const double mX = zv * camera->frustumSinX - std::fabs(vs.x) * camera->frustumCosX + rad;
    const double mY = zv * camera->frustumSinY - std::fabs(vs.y) * camera->frustumCosY + rad;
    if(mNear < 0) { return true; }
    if(mX < 0) { return true; }
    if(mY < 0) { return true; }
    return false;
}

void GeoPatch::Draw(const Camera* camera, GeoPass pass) {
    if(patchCulled(this, body, camera, width_m * 2.0)) {
        return;   // the whole subtree is off-frustum
    }
    if(kids[0] == NULL) {
        if(pass == GEO_LANDMASK
           && !landMaskMatters(aux_asl_hi, height_lo, width_m, body->seaLevelRadius(),
                               !body->cameraUnderwater(camera))) {
            return;   // the walk covers the globe; the coastline does not (#1704)
        }
        // Mesh is baked relative to `anchor`, so the per-patch MVP stays in
        // DOUBLE and the float32 uniform holds patch-scale numbers.
        const glm::dmat4 ModelView = camera->GetView()
            * glm::translate(-camera->GetRenderOrigin())
            * body->transform * glm::translate(anchor);
        shader->setUniform_mat4(TerrainU::MVP, camera->GetProjection()
                                   * glm::mat4(ModelView));
        shader->setUniform_vec3(TerrainU::Anchor, glm::vec3(anchor));
        if(pass == GEO_SKIRT) {
            // Depth-tests against the terrain, so only the cracks/limb show.
            mesh->DrawSkirt();
        }
        else {
            mesh->Draw();
            if(pass == GEO_LANDMASK) {
                // Same pixels the colour pass paints, cracks included: an
                // unmarked LOD crack would read as a line of sea (#1703).
                mesh->DrawSkirt();
            }
        }
    }
    else {
        kids[0]->Draw(camera, pass);
        kids[1]->Draw(camera, pass);
        kids[2]->Draw(camera, pass);
        kids[3]->Draw(camera, pass);
    }
}

/* ---- Sun shadow map (terrain cast shadows; docs/terrain.md Ground lighting) ---- */
static constexpr int kTerrainShadowSize = 2048;
static GLuint s_shadow_fbo = 0;
static GLuint s_shadow_tex = 0;

GLuint terrainShadowTexture() { return s_shadow_tex; }

static Shader *terrain_shadow_shader() {
    static Shader *s = get_shader("res/shaders/terrainShadow", { "position" },
                                  uniformsOf(ShadowU::NAMES));
    return s;
}

static bool terrain_shadow_target() {
    if(s_shadow_fbo != 0) { return true; }
    glGenTextures(1, &s_shadow_tex);
    glBindTexture(GL_TEXTURE_2D, s_shadow_tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F,
                 kTerrainShadowSize, kTerrainShadowSize, 0,
                 GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
    glGenFramebuffers(1, &s_shadow_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, s_shadow_fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT,
                           GL_TEXTURE_2D, s_shadow_tex, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    const bool ok = glCheckFramebufferStatus(GL_FRAMEBUFFER)
                 == GL_FRAMEBUFFER_COMPLETE;
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if(!ok) {
        fprintf(stderr, "terrain shadow: depth target incomplete\n");
        glDeleteFramebuffers(1, &s_shadow_fbo);
        glDeleteTextures(1, &s_shadow_tex);
        s_shadow_fbo = 0;
        s_shadow_tex = 0;
        return false;
    }
    return true;
}

void GeoPatch::DrawShadow(Shader *sh, const glm::dmat4 &vp,
                          double rv, double depth_half) {
    const glm::dvec4 cc = vp * glm::dvec4((glm::dvec3)centroid * centroid_height,
                                          1.0);
    const double rad = width_m * 2.0;
    const double rxy = rad / rv;
    const double rz = rad / depth_half;
    if(std::abs(cc.x) > 1.0 + rxy || std::abs(cc.y) > 1.0 + rxy
       || cc.z < -rz || cc.z > 1.0 + rz) {
        return;
    }
    if(kids[0] == nullptr) {
        const glm::dmat4 m = vp * glm::translate(glm::dmat4(1.0), anchor);
        sh->setUniform_mat4(ShadowU::MVP, glm::mat4(m));
        mesh->Draw();
    } else {
        for(auto *kid : kids) {
            if(kid) { kid->DrawShadow(sh, vp, rv, depth_half); }
        }
    }
}

bool TerrainBody::buildShadowMap(const Camera *camera,
                                 const glm::vec3 &lightWorld,
                                 glm::mat4 &shadowVPOut,
                                 glm::vec4 &shadowParamsOut) {
    if(!ready || !terrain_shadow_target()) { return false; }
    const glm::dmat3 R(transform);
    const glm::dvec3 centerW(transform[3]);
    const glm::dvec3 camRelW = camera->GetPos() - centerW;
    const double camDist = glm::length(camRelW);
    /* Only the body the camera is on / close around gets terrain cast shadows. */
    if(!(camDist > (double)radius) || camDist > (double)radius * 4.0) {
        return false;
    }
    const glm::dvec3 camB = glm::transpose(R) * camRelW;
    const glm::dvec3 up = glm::normalize(camB);
    const double alt = std::max(0.0, camDist - (double)radius);
    double relief = std::max((double)surface.max_height,
                             (double)surface.authoredPeak());
    if(!(relief > 0.0)) { relief = 1.0; }
    const double rv = std::clamp(alt * 3.0 + 15000.0, 15000.0,
                                 std::max(15000.0, 0.8 * (double)radius));
    const double depth_half = rv + relief + 100.0;
    glm::dvec3 L = glm::transpose(R) * (glm::dvec3)lightWorld;
    const double ll = glm::length(L);
    if(!(ll > 1e-9)) { return false; }
    L /= ll;
    const glm::dvec3 C = up * (double)radius;
    const glm::dvec3 upAxis = std::abs(glm::dot(L, up)) > 0.95
                            ? equirectEast(up) : up;
    const glm::dvec3 eye = C - L * depth_half;
    const glm::dmat4 view = glm::lookAt(eye, C, upAxis);
    /* Reverse-Z (depth 1 = sunward, clear 0) matches the scene's GEQUAL test;
       swapping near/far with orthoRH_ZO puts the sunward side at 1. */
    const glm::dmat4 proj = glm::orthoRH_ZO(-rv, rv, -rv, rv,
                                            2.1 * depth_half, 0.01);
    const glm::dmat4 vp = proj * view;

    GLint prev_fbo = 0, prev_vp[4] = {0, 0, 0, 0}, prev_cull = GL_BACK;
    GLint prev_depthfunc = GL_GEQUAL;
    GLfloat prev_clear_depth = 0.0f;
    GLboolean prev_mask[4] = {GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE};
    GLboolean prev_depthmask = GL_TRUE;
    const GLboolean prev_blend = glIsEnabled(GL_BLEND);
    const GLboolean prev_cull_enabled = glIsEnabled(GL_CULL_FACE);
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prev_fbo);
    glGetIntegerv(GL_VIEWPORT, prev_vp);
    glGetBooleanv(GL_COLOR_WRITEMASK, prev_mask);
    glGetBooleanv(GL_DEPTH_WRITEMASK, &prev_depthmask);
    glGetIntegerv(GL_CULL_FACE_MODE, &prev_cull);
    glGetIntegerv(GL_DEPTH_FUNC, &prev_depthfunc);
    glGetFloatv(GL_DEPTH_CLEAR_VALUE, &prev_clear_depth);

    glBindFramebuffer(GL_FRAMEBUFFER, s_shadow_fbo);
    glViewport(0, 0, kTerrainShadowSize, kTerrainShadowSize);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_GEQUAL);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glClearDepth(0.0);
    glClear(GL_DEPTH_BUFFER_BIT);
    Shader *sh = terrain_shadow_shader();
    sh->Bind();
    for(GeoPatch *root : patches) {
        if(root) { root->DrawShadow(sh, vp, rv, depth_half); }
    }

    glColorMask(prev_mask[0], prev_mask[1], prev_mask[2], prev_mask[3]);
    glDepthMask(prev_depthmask);
    if(prev_blend) { glEnable(GL_BLEND); } else { glDisable(GL_BLEND); }
    if(prev_cull_enabled) { glEnable(GL_CULL_FACE); } else { glDisable(GL_CULL_FACE); }
    glCullFace(prev_cull);
    glDepthFunc(prev_depthfunc);
    glClearDepth(prev_clear_depth);
    glBindFramebuffer(GL_FRAMEBUFFER, prev_fbo);
    glViewport(prev_vp[0], prev_vp[1], prev_vp[2], prev_vp[3]);

    shadowVPOut = glm::mat4(vp);
    const double texel = 2.0 * rv / (double)kTerrainShadowSize;
    const float bias = (float)((texel * 1.5) / (2.1 * depth_half));
    shadowParamsOut = glm::vec4(1.0f, bias,
                               (float)(1.0 / kTerrainShadowSize), 0.0f);
    return true;
}

/* True when the unit direction u falls inside this patch's corner quad on the
   sphere: the test footprintDist uses to call a patch "under the camera", and the
   seed uses to pick the child holding a hull. */
bool GeoPatch::holdsDir(const glm::dvec3 &u) const {
    const glm::dvec3 vs[4] = {(glm::dvec3)v0, (glm::dvec3)v1,
                              (glm::dvec3)v2, (glm::dvec3)v3};
    for(int i = 0; i < 4; i++) {
        const glm::dvec3 n = glm::cross(vs[i], vs[(i + 1) & 3]);
        if(glm::dot((glm::dvec3)centroid, n) * glm::dot(u, n) < 0.0) {
            return false;
        }
    }
    return true;
}

void GeoPatch::buildKidsNow() {
    assert(kids[0] == NULL);   // a patch is split once; the collapse frees it first
    glm::vec3 quad[4][4];
    subdivideCorners(v0, v1, v2, v3, quad);
    const TerrainParams tp = body->params();
    const int child_depth = depth + 1;
    for(int q = 0; q < 4; q++) {
        // has_skirt: children are always depth >= 2.
        const GridGeom geom = buildGridGeom(tp, true, child_depth,
                                            quad[q][0], quad[q][1],
                                            quad[q][2], quad[q][3]);
        kids[q] = new GeoPatch(body, shader, child_depth,
                               quad[q][0], quad[q][1], quad[q][2], quad[q][3],
                               geom);
    }
    // Owning the flag here is what makes the takeover safe: a queued continuation
    // rechecks it on this thread and finds nothing to attach.
    subdivide_in_flight = false;
}

/* #1570: the ground a hull stands on arrives when the one worker has spare
   instants, which fast-forward stretches to seconds of sim. One chain, in the asking
   frame, toward the level that carries it -- the ground, not the mesh. */
GeoPatch *GeoPatch::seedColumnTo(const glm::dvec3 &dir, int levels) {
    if(depth >= body->collider_depth) { return this; }
    if(kids[0] == NULL) {
        if(levels <= 0) { return this; }   // the caller's per-tick budget, not the tree's
        // Take over a column a queued job owns: buildKidsNow clears the flag, so the
        // continuation lands and discards its grids, as the collapse path already
        // did. Bailing here left an arriving hull with nothing under it (#1570).
        buildKidsNow();
        levels--;
    }
    GeoPatch *kid = childHolding(dir);
    assert(kid != NULL);   // kids[0] != NULL, so some centroid exists
    return kid->seedColumnTo(dir, levels);
}

/* Distance [m] to the nearest point of this patch's FOOTPRINT (#1573). The
   centroid read the 693 km face under a 400 m camera as 507 km away, so the
   first subdivision tracked viewport height rather than the camera being near. */
static double footprintDist(const GeoPatch *p, const glm::dvec3 &cam_bf) {
    const double r_cam = glm::length(cam_bf);
    if(r_cam <= 0.0) { return 0.0; }
    const glm::dvec3 u = cam_bf / r_cam;
    const glm::dvec3 vs[4] = {(glm::dvec3)p->v0, (glm::dvec3)p->v1,
                              (glm::dvec3)p->v2, (glm::dvec3)p->v3};
    if(p->holdsDir(u)) {   // the camera is over this patch: the gap is up
        return std::max(1.0, std::fabs(r_cam - p->centroid_height));
    }
    double best = -1.0;
    // Corners sit at the patch's mean surface radius: relief is noise against a
    // chord, and 4 height samples per patch per frame are not affordable. The ask
    // then errs by relief x width, and only flips past ~37 deg mean patch slope.
    for(int i = 0; i < 4; i++) {
        const glm::dvec3 a = p->centroid_height * vs[i];
        const glm::dvec3 ab = p->centroid_height * (vs[(i + 1) & 3] - vs[i]);
        const double t = glm::clamp(glm::dot(cam_bf - a, ab) / glm::dot(ab, ab),
                                    0.0, 1.0);
        const double d = glm::length(cam_bf - (a + t * ab));
        if(best < 0.0 || d < best) { best = d; }
    }
    return best;
}

void GeoPatch::Update(const glm::dvec3 &cam_bf, double px_per_rad,
                      int max_patch_px, JobRunner &jobs, bool sync) {
    // Nearest point of the footprint: see footprintDist (#1573). The budget is
    // in REAL px so it follows FOV, zoom and window size (lodPxPerRad).
    const double dist = footprintDist(this, cam_bf);
    const double px_width = lodPxWidth(width_m, dist, px_per_rad);

    if(depth < body->max_depth and px_width > (double)max_patch_px and
       kids[0] == NULL and !subdivide_in_flight) {
        // Posting order (not px_width ranking) spends the one worker on the
        // widest frontier patches and leaves the column under the camera
        // shallow -- where collision meshes are built. So the path to
        // max_depth is ~max_depth jobs, each outranking the frontier.
        requestSubdivide(jobs, px_width, sync);
    }
    else if(px_width < (double)max_patch_px * 0.5) {
        delete kids[0];
        delete kids[1];
        delete kids[2];
        delete kids[3];
        kids[0] = NULL;
        kids[1] = NULL;
        kids[2] = NULL;
        kids[3] = NULL;
        // A job may still be in flight: its continuation's flag check discards.
        subdivide_in_flight = false;
    }

    if(kids[0] != NULL) {
        kids[0]->Update(cam_bf, px_per_rad, max_patch_px, jobs, sync);
        kids[1]->Update(cam_bf, px_per_rad, max_patch_px, jobs, sync);
        kids[2]->Update(cam_bf, px_per_rad, max_patch_px, jobs, sync);
        kids[3]->Update(cam_bf, px_per_rad, max_patch_px, jobs, sync);
    }
}

float ComputeTerrainShadow(TerrainBody *planet, const Frame *posFrame,
                           const glm::dvec3 &posInFrame, TerrainBody *sun) {
    // One test point per object, hard lit/shadow: the height function is
    // analytic, so this works where no collision leaves exist.
    assert(planet != nullptr && planet->frame != nullptr);
    if(sun == nullptr) { return 1.0f; }

    // The star is the light source, so its own terrain can't shadow the ship.
    if(planet == sun) { return 1.0f; }

    // Universe (root) axes; root_orient carries the chain into body-fixed below.
    const glm::dvec3 pos = posFrame->root_orient * posInFrame + posFrame->root_pos;
    const glm::dvec3 sunPos = sun->frame->root_pos;
    const glm::dvec3 dir = glm::normalize(sunPos - pos);

    const glm::dvec3 center = planet->frame->root_pos;
    const glm::dvec3 d = pos - center; // center -> point

    /* Cheap reject: the ray misses the (mean-sea datum + relief) sphere. The datum is part
       of it (#406), and the relief is reliefBound() -- surface.max_height is the 1.0 default
       until BuildRootGeoms lands, which makes the sphere kilometres too small (#1478). */
    const double R = planet->seaLevelRadius() + planet->reliefBound();
    const ShadowChord ch = shadowChord(d, dir, R);
    if(!ch.march) { return 1.0f; }

    // March the chord against the height function (in the planet's ROTATING
    // frame -- convert each sample there).
    const glm::dmat3 toLocal = glm::transpose(planet->frame->getRotFrame()->root_orient);
    for (int i = 0; i < ch.steps; i++) {
        const glm::dvec3 q = pos + (ch.t0 + (i + 0.5) * ch.dt) * dir;
        const glm::dvec3 ql = toLocal * (q - center);
        const double r = glm::length(ql);
        if (r < 1.0) { continue; } // degenerate sample at the center
        if (r < planet->GetTerrainHeight(glm::vec3(ql / r))) {
            return 0.0f;   // partsShader.fs owns how dark a shadow reads
        }
    }
    return 1.0f;
}

// Winding is outward = front, so back-face culling keeps the near hemisphere.
Mesh *TerrainBody::create_atmosphere_mesh(float radius, int res) {
    Mesh *mesh = new Mesh;
    const int lat = res, lon = res;
    std::vector<PosNorColVertex> verts;
    verts.reserve((size_t(lat) + 1) * (size_t(lon) + 1));
    for(int i = 0; i <= lat; i++) {
        float theta = (float)i / lat * std::numbers::pi;              // 0..pi (pole->pole)
        for(int j = 0; j <= lon; j++) {
            float phi = (float)j / lon * 2.0f * std::numbers::pi;     // 0..2pi
            glm::vec3 dir = glm::vec3(
                std::sin(theta) * std::cos(phi),
                std::cos(theta),
                std::sin(theta) * std::sin(phi));
            // The color slot carries UNWRAPPED sphere params for the cloud deck
            // (continuous longitude across the seam). phi = atan2(z, x); surface
            // lon (equirect.h) is -phi (mod 2pi). Atmosphere shader ignores it.
            verts.push_back(PosNorColVertex(dir * radius, dir,
                glm::vec3(phi / (2.0f * (float)std::numbers::pi),
                          theta / (float)std::numbers::pi, 0.0f)));
        }
    }
    std::vector<unsigned int> idx;
    idx.reserve(size_t(lat) * size_t(lon) * 6);
    for(int i = 0; i < lat; i++) {
        for(int j = 0; j < lon; j++) {
            unsigned int first  = i * (lon + 1) + j;
            unsigned int second = (i + 1) * (lon + 1) + j;
            idx.push_back(first);  idx.push_back(first + 1);  idx.push_back(second);
            idx.push_back(second); idx.push_back(first + 1);  idx.push_back(second + 1);
        }
    }
    mesh->FromData(verts.data(), (unsigned int)verts.size(),
                   idx.data(), (unsigned int)idx.size(), true);
    return mesh;
}

// The sea's coverage proxy: xy are NDC corners, oceanShader.vs passes them through,
// so every pixel reaches oceanShader.fs, which decides where water is. CCW in NDC
// keeps the quad alive under the global BACK cull.
Mesh *TerrainBody::create_screen_quad() {
    Mesh *mesh = new Mesh;
    const glm::vec3 n(0.0f, 0.0f, 1.0f);
    const PosNorColVertex verts[4] = {
        PosNorColVertex(glm::vec3(-1.0f, -1.0f, 0.0f), n, glm::vec3(0.0f)),
        PosNorColVertex(glm::vec3( 1.0f, -1.0f, 0.0f), n, glm::vec3(0.0f)),
        PosNorColVertex(glm::vec3(-1.0f,  1.0f, 0.0f), n, glm::vec3(0.0f)),
        PosNorColVertex(glm::vec3( 1.0f,  1.0f, 0.0f), n, glm::vec3(0.0f)),
    };
    const unsigned int idx[6] = { 0, 1, 2, 2, 1, 3 };
    mesh->FromData(verts, 4, idx, 6, true);
    return mesh;
}

// +Y is the body's spin axis (tilt is folded into initial_orient, see load_system).
// Winding is CCW seen from +Y; DrawRings culls the far face so the underside shows.
Mesh *TerrainBody::create_ring_mesh(double inner, double outer, int res) {
    Mesh *mesh = new Mesh;
    const int seg = res;
    const glm::vec3 n(0.0f, 1.0f, 0.0f);
    std::vector<PosNorColVertex> verts;
    verts.reserve((size_t(seg) + 1) * 2);
    for(int j = 0; j <= seg; j++) {
        float phi = (float)j / seg * 2.0f * (float)std::numbers::pi;
        float c = std::cos(phi), s = std::sin(phi);
        verts.push_back(PosNorColVertex(
            glm::vec3((float)(inner * c), 0.0f, (float)(inner * s)),
            n, glm::vec3(0.0f)));
        verts.push_back(PosNorColVertex(
            glm::vec3((float)(outer * c), 0.0f, (float)(outer * s)),
            n, glm::vec3(0.0f)));
    }
    std::vector<unsigned int> idx;
    idx.reserve(size_t(seg) * 6);
    for(int j = 0; j < seg; j++) {
        unsigned int a = j * 2;             // inner  @ j
        unsigned int b = j * 2 + 1;         // outer  @ j
        unsigned int c = (j + 1) * 2;       // inner  @ j+1
        unsigned int d = (j + 1) * 2 + 1;   // outer  @ j+1
        // split on the (a,d) diagonal: both triangles wind CCW from +Y
        idx.push_back(a); idx.push_back(c); idx.push_back(d);
        idx.push_back(a); idx.push_back(d); idx.push_back(b);
    }
    // copyData=false: no collision is ever built from a ring.
    mesh->FromData(verts.data(), (unsigned int)verts.size(),
                   idx.data(), (unsigned int)idx.size(), false);
    return mesh;
}

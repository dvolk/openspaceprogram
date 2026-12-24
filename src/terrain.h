
// terrain.h -- GeoPatch (subdividable patch, the terrain LOD node) and
// TerrainBody. Pure terrain math (height, colour, grid, biomes) is terragen.h.

#pragma once

#include <numbers>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include "terragen.h"
#include "mesh.h"
#include "shader.h"
#include "texture.h"
#include "camera.h"
#include "frame.h"
#include "calendar.h"
#include "job.h"
#include "buildingorbit.h"   // orbital-building pose (pure math)
#include "body.h"            // PartEnv (the parts program's world lighting)
#include "worldstamp.h"      // the world-generation stamp (#1685 P0)

class btRigidBody;

/* Shared sun-depth map texture (created lazily by buildShadowMap). */
GLuint terrainShadowTexture();

// --terrain-texture: gain on both ground-texture carriers (albedo mix and the
// normal perturbation). 1 = shipped; 0 takes the texture out of the frame, so a
// screenshot pair prices how much of the ground read is texture vs shape.
inline float terrain_detail_mix = 1.0f;

/* --terrain-skylight: the #1498 gain, which is 0.35*(1-exp(-tau)) and lands at 0.094
   on Earth. Below the horizon that IS the ground's only light, so this dial prices
   how much a dusk look costs. <0 = the law, 0 = no skylight at all. */
inline float terrain_skylight_gain = -1.0f;

/* kDuskGain / --terrain-dusk: the ground's skylight ramp closes at sunAlt
   -skyParams.y while the dome stays lit to -0.25, so dusk ground is #000000 under a
   bright sky (#1589). This mixes it back toward the day level across that window. */
inline constexpr float kDuskGain = 1.0f;
inline float terrain_dusk_gain = -1.0f;

struct TerrainBody;
class Vehicle;
struct Body;
class StaticBuilding;
struct Part;

/* patchCulled's sphere sits on the patch's MEAN radius with r = 2 x width, so a drop
   is provable only while the patch's own height span stays under this fraction of its
   width -- the bound #120's comment calls UNPROVEN. --terrain-log measures it (#1687). */
static constexpr double kCullReliefWidth = 0.65;

// Patch-tree snapshot (--terrain-log). Read deep_off only when deepest > 0.
struct TerrainLodStats {
    int patches = 0;        // alive patches, every level
    int deepest = 0;        // the deepest leaf's depth
    int collision = 0;      // patches at the body's collider_depth: a level-
                            // complete run counts 4x its leaf count (#1576)
    double deep_off = 0;    // [m] camera -> nearest deepest leaf
    double cam_r = 0;       // [m] camera -> body centre
    int inflight = 0;       // patches whose subdivision job has not landed yet
    int camcol = -1;        // depth of the leaf UNDER cam_bf; below collider_depth
                            // means that point has no Bullet hull yet (#1682)
    int relief_over = 0;    // live patches spanning more than kCullReliefWidth x width
    double relief_ratio = 0;// worst such span/width over live patches (#1687)
};

// What a leaf patch draws in this traversal: its surface, the crack skirt, or
// both as the ocean shell's land veto.
enum GeoPass : unsigned char { GEO_SURFACE, GEO_SKIRT, GEO_LANDMASK };

// --no-sea-veto: skip the mark pass, so the shell's own exact-sphere depth
// decides where the coast is. Debug A/B for what the mark costs and hides.
inline bool sea_land_veto = true;

struct GeoPatch {
    TerrainBody *body;
    Mesh *mesh;      // OWNED
    Shader *shader;  // shared
    btRigidBody *collision;

    GeoPatch *kids[4];

    glm::vec3 centroid;
    glm::vec3 v0, v1, v2, v3;

    // Body-frame anchor [m] the vertices are baked against; Draw folds it in
    // double.
    glm::dvec3 anchor;

    int depth;

    // Per-patch constants, cached in the ctor and read every frame.
    double centroid_height;   // [m] terrain radius at centroid
    double width_m;           // [m] mean edge chord
    double relief_m;          // [m] height span of this patch's own grid (#1687)
    double height_lo;         // [m] mesh radius floor of that grid (#1704)
    float aux_asl_hi;         // [m] top of its aux.y span: the mask's own test (#1704)

    /* What this patch painted, as a mean vertex rgb (#1638). The colours live on the
       GPU after the upload, so this 12-byte digest is the CPU-side witness that a bake
       saw the measured fields (max_height, the biome cut) the body publishes. */
    glm::vec3 baked_mean = glm::vec3(0.0f);

    // Its continuation attaches or discards the children.
    bool subdivide_in_flight = false;

    GeoPatch(TerrainBody *body, Shader *shader, int depth,
             glm::vec3 v0, glm::vec3 v1, glm::vec3 v2, glm::vec3 v3,
             const GridGeom &geom);
    ~GeoPatch();

    // GEO_SKIRT draws only the skirt ring, which depth-tests against the terrain
    // drawn first. GEO_LANDMASK draws both with colour/depth writes off and the
    // seaMask branch of the shader on: it is the veto DrawOcean reads.
    void Draw(const Camera* camera, GeoPass pass);
    /* Depth-only pass into the sun shadow map (body-frame VP, ortho half-extents). */
    void DrawShadow(Shader *sh, const glm::dmat4 &vp, double rv, double depth_half);
    // cam_bf: camera in body-fixed axes (spin undone). max_patch_px: subdivide
    // above, collapse below half. sync builds in the asking frame, so the hull
    // a ship stands on depends on the sim, not the frame rate (#1262).
    void Update(const glm::dvec3 &cam_bf, double px_per_rad,
                int max_patch_px, JobRunner &jobs, bool sync = false);

    // The worker builds the children's GridGeoms; the continuation does the GL
    // upload + Bullet collision. px_width doubles as queue priority.
    void requestSubdivide(JobRunner &jobs, double px_width, bool sync = false);

    // Build the four children in the asking frame: what requestSubdivide's sync
    // path does, and what #1570's spawn seed reuses.
    void buildKidsNow();

    /* Drill the column holding `dir` (unit, in the tree's axes: the body's rotating
       frame) toward collider_depth, building at most `levels` of it, and return the
       patch it stops at -- at collider_depth when the budget allowed the whole way.
       Takes over a column a queued job owns. #1570. */
    GeoPatch *seedColumnTo(const glm::dvec3 &dir, int levels);

    // True when the unit direction u falls inside this patch's corner quad on the
    // sphere -- the test footprintDist uses to call a patch "under the camera".
    bool holdsDir(const glm::dvec3 &u) const;

    // Re-run this patch's bake from the body's params today; pair with baked_mean (#1638).
    GridGeom rebuildGeom() const;

    // Which built child the drill would follow for u -- the choice seedColumnTo and the
    // probes share so a walked column and a drilled one cannot drift (#1638).
    GeoPatch *childHolding(const glm::dvec3 &u) const;

    int CountChildren() {
        int ret = 1;
        for(auto&& kid : kids) {
            if(kid != NULL) {
                ret += kid->CountChildren();
            }
        }
        return ret;
    }
};

/* Body kind, from the system JSON's "type". */
enum class BodyType : unsigned char {
    Planet,       // default
    Star,         // light source; frame-tree root
    Moon,         // orbits a planet
    Asteroid,     // star-orbiting; the dossier-only distinction
    DwarfPlanet,  // round under its own gravity; dossier-only
    Comet,        // eccentric ice/dust rail; no coma or tail yet
};

struct TerrainBody {
    /* Every member is initialized deliberately: a body can be destroyed
       mid-load, so an uninitialized scalar is a live UB path (#227). */
    GeoPatch *patches[6] = { nullptr };
    Shader *shader = nullptr;   // shared, not owned
    /* Demand-built shell: the body owns mesh (and texture for clouds), shares
       the shader. All nulled because free_shell deletes unconditionally (#230). */
    struct Shell {
        Mesh *mesh = nullptr;       // owner
        Shader *shader = nullptr;   // shared
        Texture *texture = nullptr; // owner (clouds only)
        /* True once a cloud deck's baked coverage landed: until then the texture
           is a solid placeholder, and drawing or shadowing with it paints an
           opaque veil over the whole frame. */
        bool coverage_ready = false;
    };
    Shell *atmosphere = nullptr; // Fresnel rim (built on demand)
    float atm_radius = 0.0f;     // [m]; 0 = no atmosphere
    Shell *clouds = nullptr;     // cloud deck (built on demand)
    float cloud_radius = 0.0f;   // [m]; 0 = no clouds
    Shell *ocean = nullptr;      // ocean surface (built on demand)
    float ocean_radius = 0.0f;   // [m]; 0 = no ocean
    /* One flat annulus per band, in the equatorial plane; the body owns the
       meshes. */
    std::vector<Mesh *> ring_meshes;
    Shader *ring_shader = nullptr;
    float radius = 0.0f;   // [m]
    double mu = 0.0;       // [m^3/s^2]
    double g = 0.0;        // [m/s^2]
    /* The authored figure, double like mu: a float here is a second gravity
       law a rounding away from the first -- the SoI law reads this (#708). */
    double mass = 0.0;     // [kg]
    /* Mean-sea sphere radius (#404). Apsides are radii from the CENTRE, so
       altitude subtracts THIS, not `radius`. */
    double seaLevelRadius() const { return (double)radius + (double)surface.sea_level; }
    /* The water sphere PHYSICS rests on: the datum. The sea renderer draws the
       same sphere, so what floats and what paints cannot drift apart (#1585). */
    double waterSurfaceRadius() const { return seaLevelRadius(); }
    /* Camera height over the water sphere, doubles: |camRel| at 6.4e6 m carries
       0.5 m of ulp, and the sign decides both the paint skip and the shading law,
       so it is answered once on the CPU, never re-derived in a shader (#1708). */
    double cameraSeaAltitude(const Camera *camera) const {
        if(!surface.has_sea || surface.ocean_mode != OceanMode::Mesh) {
            return 1e18;   // no sea to be under
        }
        // The float the shaders solve their sphere with: a sign must never
        // disagree with the radius a fragment is measured against.
        const double datum = (double)(float)waterSurfaceRadius();
        return glm::length(camera->GetPos() - glm::dvec3(transform[3])) - datum;
    }
    /* The camera under this body's sea (Mesh mode only): what lets the paint pass
       hide the sky, deck and rings of the world the player is inside of. */
    bool cameraUnderwater(const Camera *camera) const {
        return cameraSeaAltitude(camera) < 0.0;
    }
    /* A place on this body at CLEAR metres above the ANALYTIC ground -- the
       surface the mesh reaches for, so a pinned pose does not slide when the mesh
       changes. Needs `transform`, so the paint pass calls it (--free-cam-llh). */
    void mapPointPose(double lon_deg, double lat_deg, double clear, glm::dvec3 &pos,
                      glm::dvec3 &up, glm::dvec3 &east, glm::dvec3 &north) const {
        constexpr double d2r = std::numbers::pi / 180.0;
        const glm::dvec3 d = equirectDir(wrapLonDeg(lon_deg) * d2r, lat_deg * d2r);
        const double r = (double)terrainHeight((glm::vec3)d, params()) + clear;
        const glm::dmat3 R(transform);
        const glm::dvec3 be = equirectEast(d);
        pos = glm::dvec3(transform * glm::dvec4(d * r, 1.0));
        up = R * d;
        east = R * be;
        north = R * equirectNorth(d, be);
    }
    /* Gravity at the DATUM sphere, not the mean radius, so a raised sea makes
       the air lighter (#697). One owner for base_p, datum density and
       dragAtm() (#960). */
    double airGravity() const { const double r = seaLevelRadius(); return mu / (r * r); }
    /* Science fields (system JSON, utils/sci_dist.py); transfer_dv is the
       approach leg [m/s]: home->planet, parent->moon. */
    double science_mult = 1.0;
    double transfer_dv = 0.0;
    std::string name;
    BodyType type = BodyType::Planet;
    /* A star has no classifiable surface; being the frame-tree root is parsed
       separately, not enforced. */
    bool isStar() const { return type == BodyType::Star; }
    /* [W] Derived ONCE at load from the authored temperature (solar.h, #687);
       0 for a non-star or unauthored temperature, which dashes the readout. */
    double star_luminosity = 0.0;
    /* Stars and banded gas giants have none (findings there leave the biome
       empty). */
    bool hasClassifiableSurface() const { return !isStar() && !surface.bands; }
    double seed = 0.0;   // noise-domain offset; 0 = legacy pattern
    int max_depth = 14;  // set by AttachRoot from the radius
    /* Depth holding the Bullet collider: the body's law depth clamped to the cap
       (#1576), one level, so parent and child never both hold a hull. */
    int collider_depth = 14;
    bool ready = false;  // root terrain attached; Draw/Update skip until then
    /* Bumped by AttachRoot; a hull's #1570 seed latch keys on it. Drawn from a
       global so two bodies never hand out the same value to one hull's latch. */
    int attach_seq = nextAttachSeq();
    static int nextAttachSeq() { static int s = 0; return ++s; }   // pre-incremented: never 0
    // ...which is what lets measureStamp()'s 0 mean "no walk yet" without colliding.
    /* What a picture must answer to: 0 until AttachRoot has measured this world, so a
       sheet taken before then is not stale-but-current, it is unbaked-ground (#1641). */
    int measureStamp() const { return ready ? attach_seq : 0; }
    /* The stamp of the world this body IS (#1685 P0): which generator (seed) and
       whether it has been measured (built). World-derived values carry this; the
       seam that owns a value asserts the stamp agrees on read. */
    WorldStamp stamp() const { return WorldStamp{seed, measureStamp()}; }
    Surface surface;
    Frame *frame = nullptr;       // owned; deleted by ~TerrainBody
    Frame *rot_frame = nullptr;
    /* Frame the Bullet leaves are expressed in (#850); nullptr = rot frame.
       Leaves are baked at rot-frame anchors, so this is the placement on top. */
    Frame *worldFrame = nullptr;
    void setWorldFrame(Frame *wf);
    /* rot -> world placement for a collision leaf; identity when the world rides
       this body's rot frame. */
    void collisionPlace(glm::dmat3 &O, glm::dvec3 &T) const;
    Calendar cal; // this body's day/year
    glm::dmat4 transform = glm::dmat4(1.0);
    glm::vec3 sunlightVec = glm::vec3(0.0f);   // written by Draw

    // In-flight jobs check their patch is still here (ctor inserts, dtor erases).
    std::set<GeoPatch*> alive;
    bool patchAlive(GeoPatch *p) const { return alive.count(p) > 0; }

    // Terrain math snapshot for the worker; writers must refresh the cache.
    const TerrainParams &params() const { return paramsCache_; }
    void refreshParamsCache() {
        paramsCache_.surface = surface;
        paramsCache_.radius = radius;
        paramsCache_.colour_func = colour_func;
    }
    TerrainParams paramsCache_;

    ~TerrainBody();   // terrain.cpp (needs the complete StaticBuilding)

    // Space pads only; vehicles live in World::vehicles.
    std::vector<StaticBuilding *> pads;

    COLOUR (*colour_func)(float v, float vmin, float vmax) = nullptr;

    double GetTerrainHeight(const glm::vec3& p) const {
        return terrainHeight(p, params());
    }
    /* [m above datum] Highest ground this body can have RIGHT NOW: what
       BuildRootGeoms measured, or the authored bound until it lands. Anything
       sizing a "could terrain be here" sphere wants this, not max_height. */
    double reliefBound() const {
        return ready ? (double)surface.max_height : (double)surface.authoredPeak();
    }
    // p: unit direction in the rotating frame; the exact per-vertex colour.
    glm::vec3 SurfaceColor(const glm::vec3& p) const {
        return terrainSurfaceColor(p, params());
    }

    // res = latitude = longitude rings.
    Mesh *create_atmosphere_mesh(float radius, int res);
    // NDC xy screen quad, CCW: the sea's coverage proxy (BuildOcean).
    Mesh *create_screen_quad();
    // Flat annulus in the local XZ plane (normal +Y); res = angular segments.
    Mesh *create_ring_mesh(double inner, double outer, int res);

    // CPU-bound on the worker, GL/Bullet on the main thread.
    struct RootGeoms {
        // Initialized: a field BuildRootGeoms forgets reads as zero, not
        // garbage (#230).
        int max_depth = 0;
        float max_height = 0.0f;
        float biome_mid_m = 0.0f;   // [m ASL] p75/p95 of the land walked below
        float biome_high_m = 0.0f;
        std::array<GridGeom, 6> geoms;
    };

    // The law lives in terragen.h (terrainLeafDepth) as pure math, so the unit test
    // can pin the law and the --terrain-depth override without a game-side build.
    static int depthForRadius(float r) { return terrainLeafDepth(r); }

    // Worker-safe (const, pure math): no GL, no Bullet, no body-state write.
    RootGeoms BuildRootGeoms() const {
        const int md = depthForRadius(radius);

        // Highest relief above sea level: sizes the palette ramp and shells.
        // The biome cuts want the opposite figure -- where the LAND is -- so the
        // spiral is walked for every solid body, a mapped one included (#1607).
        float maxh;
        std::vector<float> land;
        if (surface.bands) {
            maxh = 0.0f;   // gas giant: smooth sphere
        } else {
            const TerrainParams tp0 = params();
            const int N = 2048;
            const float golden = 2.39996322972865332f;   // golden angle
            float hi = -FLT_MAX;
            land.reserve(N);
            for (int i = 0; i < N; i++) {
                const float y = 1.0f - 2.0f * (i + 0.5f) / (float)N;
                const float rr = std::sqrt(std::max(0.0f, 1.0f - y * y));
                const glm::vec3 d(rr * std::cos(i * golden), y,
                                  rr * std::sin(i * golden));
                const float raw = (float)(terrainHeight(d, tp0) - (double)radius);
                hi = std::max(hi, raw);
                const float rel = raw - surface.sea_level;
                if(!surface.has_sea || rel > 0.0f) { land.push_back(rel); }
            }
            if (surface.heightmap) {
                // The true peak, not a point sample -- sampling saturates the
                // palette. Same law Surface::authoredPeak() uses.
                maxh = std::max(1.0f, (surface.authoredPeak() - surface.sea_level) * 1.05f);
            } else {
                const float bound = std::max(hi, surface.authoredPeak());
                maxh = std::max(1.0f, (bound - surface.sea_level) * 1.05f);
            }
        }
        // p75 / p95 of that land off the sorted walk: the spiral is area-uniform
        // like the census that consumes these (#1607). Below 32 samples the cuts
        // land on one sample, so that world claims no regions: all Lowland.
        float bmid = 0.0f, bhigh = 0.0f;
        if (land.size() >= 32) {
            std::sort(land.begin(), land.end());
            const double q = (double)(land.size() - 1);
            bmid = land[(size_t)(0.75 * q)];
            bhigh = land[(size_t)(0.95 * q)];
            assert(bmid <= bhigh && bhigh <= maxh);
        }

        // Bake with the computed max_height (the palette ramp reads it);
        // surface.max_height stays at its default until AttachRoot applies it.
        TerrainParams tp = params();
        tp.surface.max_height = maxh;
        // The root's vertices must see the cut its child patches will: the latitude law
        // floors its fade line at biome_high_m, so an unbaked cut repaints as you descend
        // (#1634). The midlands cut belongs to the labels alone, so it does not land here.
        tp.surface.biome_high_m = bhigh;
        const glm::vec3 p1 = glm::normalize(glm::vec3( 1, 1, 1));
        const glm::vec3 p2 = glm::normalize(glm::vec3(-1, 1, 1));
        const glm::vec3 p3 = glm::normalize(glm::vec3(-1,-1, 1));
        const glm::vec3 p4 = glm::normalize(glm::vec3( 1,-1, 1));
        const glm::vec3 p5 = glm::normalize(glm::vec3( 1, 1,-1));
        const glm::vec3 p6 = glm::normalize(glm::vec3(-1, 1,-1));
        const glm::vec3 p7 = glm::normalize(glm::vec3(-1,-1,-1));
        const glm::vec3 p8 = glm::normalize(glm::vec3( 1,-1,-1));

        RootGeoms r;
        r.max_depth = md;
        r.max_height = maxh;
        r.biome_mid_m = bmid;
        r.biome_high_m = bhigh;
        r.geoms[0] = buildGridGeom(tp, true, kRootGridDepth, p1, p2, p3, p4);
        r.geoms[1] = buildGridGeom(tp, true, kRootGridDepth, p4, p3, p7, p8);
        r.geoms[2] = buildGridGeom(tp, true, kRootGridDepth, p1, p4, p8, p5);
        r.geoms[3] = buildGridGeom(tp, true, kRootGridDepth, p2, p1, p5, p6);
        r.geoms[4] = buildGridGeom(tp, true, kRootGridDepth, p3, p2, p6, p7);
        r.geoms[5] = buildGridGeom(tp, true, kRootGridDepth, p8, p7, p6, p5);
        return r;
    }

    // Main thread: apply the worker-built root terrain and flip `ready`.
    void AttachRoot(const RootGeoms &r) {
        max_depth = r.max_depth;
        collider_depth = terrainColliderDepth(terrainColliderDepthLaw(radius),
                                              max_depth, terrain_collider_depth);
        surface.max_height = r.max_height;
        surface.biome_mid_m = r.biome_mid_m;
        surface.biome_high_m = r.biome_high_m;
        refreshParamsCache();   // the palette ramp reads max_height
        const glm::vec3 p1 = glm::normalize(glm::vec3( 1, 1, 1));
        const glm::vec3 p2 = glm::normalize(glm::vec3(-1, 1, 1));
        const glm::vec3 p3 = glm::normalize(glm::vec3(-1,-1, 1));
        const glm::vec3 p4 = glm::normalize(glm::vec3( 1,-1, 1));
        const glm::vec3 p5 = glm::normalize(glm::vec3( 1, 1,-1));
        const glm::vec3 p6 = glm::normalize(glm::vec3(-1, 1,-1));
        const glm::vec3 p7 = glm::normalize(glm::vec3(-1,-1,-1));
        const glm::vec3 p8 = glm::normalize(glm::vec3( 1,-1,-1));
        patches[0] = new GeoPatch(this, shader, kRootGridDepth, p1, p2, p3, p4, r.geoms[0]);
        patches[1] = new GeoPatch(this, shader, kRootGridDepth, p4, p3, p7, p8, r.geoms[1]);
        patches[2] = new GeoPatch(this, shader, kRootGridDepth, p1, p4, p8, p5, r.geoms[2]);
        patches[3] = new GeoPatch(this, shader, kRootGridDepth, p2, p1, p5, p6, r.geoms[3]);
        patches[4] = new GeoPatch(this, shader, kRootGridDepth, p3, p2, p6, p7, r.geoms[4]);
        patches[5] = new GeoPatch(this, shader, kRootGridDepth, p8, p7, p6, p5, r.geoms[5]);
        ready = true;
        attach_seq++;
    }

    /* Rim shell on demand: datum + max(peaks, cloud deck) + authored thickness
       (#719). NOT top(): the air top is an aero boundary well above the visible
       column, and atm_radius is what flips the sky shader on (docs/aero.md). */
    void BuildAtmosphere(Shader *atmosphereshader) {
        if(atmosphere != nullptr || !surface.atmosphere.enabled) return;
        double rim_floor = surface.max_height;
        if(surface.clouds.enabled && (double)surface.clouds.height > rim_floor)
            rim_floor = surface.clouds.height;
        float shell_radius = (float)(seaLevelRadius() + rim_floor + surface.atmosphere.thickness);
        if(shell_radius <= radius) shell_radius = radius * 1.02f;
        Mesh *m = create_atmosphere_mesh(shell_radius, 128);
        atmosphere = new Shell;
        atmosphere->mesh = m;
        atmosphere->shader = atmosphereshader;
        atmosphere->texture = nullptr;
        atm_radius = shell_radius;
    }

    // Cloud deck on demand; coverage is baked on the worker, with a solid
    // placeholder until the continuation uploads. Height is datum altitude, NOT
    // offset off the peaks (#719): air profile, winds and air top are all
    // authored off the datum.
    void BuildClouds(Shader *cloudshader, int res, JobRunner &jobs) {
        if(clouds != nullptr || !surface.clouds.enabled) return;
        float shell_radius = (float)seaLevelRadius() + surface.clouds.height;
        /* NOT surface.max_height: the measured figure only lands when the root
           geoms attach. */
        const float relief = surface.authoredPeak();
        if(surface.clouds.height < relief) {
            // An authoring slip, not terrain noise, so it is loud.
            printf("caveat: %s cloud deck sits %.0f m above the datum, under its "
                   "relief (%.0f m) -- author surface.clouds.height above the "
                   "relief (#719)\n", name.c_str(), (double)surface.clouds.height,
                   (double)relief);
        }
        if(shell_radius <= radius) shell_radius = radius * 1.02f;
        Mesh *m = create_atmosphere_mesh(shell_radius, res);
        const unsigned char solid = 255;
        clouds = new Shell;
        clouds->mesh = m;
        clouds->shader = cloudshader;
        clouds->texture = make_coverage_texture(1, 1, &solid, true);
        cloud_radius = shell_radius;

        // Bake layout MUST match cloudShader.vs and equirect.h: u = lon/2pi
        // (lon 0 at the LEFT edge), v north to south.
        const int W = kCloudBakeW, H = kCloudBakeH;
        // Snapshots for the worker (job.h: no game state, GL or imgui).
        const glm::mat3 rot = surface.seed_rot;
        const CloudParams cp = surface.clouds;
        Texture *tex = clouds->texture;
        Shell *const cl = clouds;
        const std::string label = std::string("Clouds (") + name + ")";
        jobs.post(label, [tex, rot, cp, label, W, H, cl]() -> std::function<void()> {
            std::vector<unsigned char> px((size_t)W * H);
            /* Layout tables from equirect.h (#825); a half-pixel slide is a deck
               that no longer matches (tests/test_surfmap.cpp). */
            const EquirectTrigCentres trig = equirectTrigCentres(W);
            const auto t_bake0 = std::chrono::steady_clock::now();
            for(int py = 0; py < H; py++) {
                const float lat = equirectCentreLat(py, H);
                const float cl = std::cos(lat), sl = std::sin(lat);
                for(int pxi = 0; pxi < W; pxi++) {
                    const glm::vec3 dir = equirectDirAt(trig, pxi, cl, sl);
                    px[(size_t)py * W + pxi] =
                        (unsigned char)(cloudCover(dir, rot, cp) * 255.0f
                                        + 0.5f);
                }
            }
            const double bake_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t_bake0).count();
            printf("%s: %dx%d bake_ms=%.1f\n", label.c_str(), W, H, bake_ms);
            // shared_ptr: std::function needs copyable captures.
            std::shared_ptr<std::vector<unsigned char> > ppx =
                std::make_shared<std::vector<unsigned char> >(std::move(px));
            return [tex, W, H, ppx, cl]() {
                upload_coverage_r8(tex, W, H, ppx->data());
                cl->coverage_ready = true;
            };
        });
    }

    /* Ocean on demand: one screen quad, because oceanShader.fs solves the surface
       per fragment and only needs coverage; a sea-level sphere left the camera
       outside its own chords below ~5 km on Earth (#1585). Mesh mode only. */
    void BuildOcean(Shader *oceanshader) {
        if(ocean != nullptr || !surface.has_sea
           || surface.ocean_mode != OceanMode::Mesh) return;
        ocean_radius = (float)seaLevelRadius();
        ocean = new Shell;
        ocean->mesh = create_screen_quad();
        ocean->shader = oceanshader;
        ocean->texture = nullptr;
    }

    // One annulus per band in surface.rings.
    void BuildRings(Shader *ringshader) {
        if(ring_shader != nullptr || surface.rings.empty()) return;
        ring_shader = ringshader;
        for(const RingParams &rp : surface.rings) {
            ring_meshes.push_back(create_ring_mesh(rp.inner, rp.outer, 128));
        }
    }

    // Main thread: the full heavy phase.
    void Finish(const RootGeoms &r, Shader *atmos, Shader *cloud, int cloudres,
                Shader *ocean, Shader *rings, JobRunner &jobs) {
        AttachRoot(r);
        BuildAtmosphere(atmos);
        BuildClouds(cloud, cloudres, jobs);
        // render.cpp orders the shells by the atmosphere radius: a deck above the dome
        // top would invert the blend. BuildAtmosphere folds clouds.height into its
        // rim_floor, so the dome encloses the deck; pin it against future edits (#1765).
        assert(atmosphere == nullptr || clouds == nullptr || atm_radius >= cloud_radius);
        BuildOcean(ocean);
        BuildRings(rings);
    }

    void DrawOcean(const Camera *camera, TerrainBody *sun,
                   Frame *renderFrame, double time, bool haze = true) {
        if(ocean == nullptr) return;
        assert(!camera->ortho);   // the FS rebuilds its ray from fov/aspect/tanHalf

        const glm::dvec3 center = glm::dvec3(transform[3]);

        ocean->shader->Bind();
        ocean->shader->setUniform_mat4(OceanU::Normal, glm::mat4(transform));
        ocean->shader->setUniform_vec3(OceanU::SeaColor, surface.sea_color);
        ocean->shader->setUniform_vec3(OceanU::LightDirection,
            glm::vec3(SunlightDir(this, sun, renderFrame)));
        ocean->shader->setUniform_vec1(OceanU::Time, (float)time);
        ocean->shader->setUniform_vec3(OceanU::CamRel, glm::vec3(camera->GetPos() - center));
        ocean->shader->setUniform_vec1(OceanU::OceanRadius, ocean_radius);
        /* Sea-sphere ray solve in the sub-camera frame (double on the CPU):
           body-scale float at 600 km loses ~0.1 m to cancellation (#1494). */
        {
            const glm::dmat3 toBody = glm::transpose(glm::dmat3(transform));
            const glm::dvec3 camB = toBody * (camera->GetPos() - center);
            const double camDist = glm::length(camB);
            const glm::dvec3 radialB = (camDist > 0.0)
                ? camB / camDist : glm::dvec3(0.0, 1.0, 0.0);
            const double tanY = std::tan((double)camera->fov * 0.5);
            ocean->shader->setUniform_vec1(OceanU::CamAlt,
                (float)(camDist - (double)ocean_radius));
            ocean->shader->setUniform_vec3(OceanU::CamRadial, glm::vec3(radialB));
            ocean->shader->setUniform_vec3(OceanU::CamFwd,
                glm::vec3(toBody * camera->GetForward()));
            ocean->shader->setUniform_vec3(OceanU::CamRight,
                glm::vec3(toBody * camera->right));
            ocean->shader->setUniform_vec3(OceanU::CamUp,
                glm::vec3(toBody * camera->up));
            ocean->shader->setUniform_vec2(OceanU::TanHalf,
                glm::vec2((float)(tanY * (double)camera->aspect), (float)tanY));
            ocean->shader->setUniform_vec2(OceanU::Viewport,
                glm::vec2((float)camera->viewport_w, (float)camera->viewport_h));
            ocean->shader->setUniform_vec1(OceanU::ZNear, camera->zNear);
        }
        ocean->shader->setUniform_vec3(OceanU::HazeColor, surface.atmosphere.color);
        ocean->shader->setUniform_vec4(OceanU::HazeParams, hazeParams(haze));
        // The sea mirrors the sky only where there is air to make one. NOT hazeParams.w:
        // --no-haze turns the fog off, not the dome the sea would be reflecting.
        ocean->shader->setUniform_vec1(OceanU::Atmos,
                                       surface.atmosphere.physical() ? 1.0f : 0.0f);
        assertSeaLook(surface);
        ocean->shader->setUniform_vec2(OceanU::SeaParams,
            glm::vec2(surface.sea_glint, surface.sea_waves));

        /* Cloud shadows on the water too: same baked deck and ray-sphere law as
           the terrain pass, so a deck crossing a coast darkens both sides. */
        const bool has_clouds = clouds != nullptr && clouds->texture != nullptr
                             && cloud_radius > 0.0f && clouds->coverage_ready;
        static Texture *fallback_tex = get_texture("res/textures/terrain_detail.png");
        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, has_clouds ? clouds->texture->id
                                                : fallback_tex->id);
        ocean->shader->setUniform_i(OceanU::CloudTex, 1);
        const float cloud_drift = has_clouds
            ? (float)(time * surface.clouds.drift)
              / (float)(2.0 * glm::pi<double>() * surface.clouds.freq)
            : 0.0f;
        ocean->shader->setUniform_vec4(OceanU::CloudParams, has_clouds
            ? glm::vec4(cloud_radius, cloud_drift, 0.65f, 0.0f)
            : glm::vec4(0.0f));
        glActiveTexture(GL_TEXTURE0);

        /* Land veto (#1703): mark the pixels where this body's ground sits above the
           datum, then paint the sea only where nothing claimed them. Cleared per
           body, so a moon's land cannot punch a hole in a planet's sea. */
        const bool veto = sea_land_veto && ready && surface.has_sea
                        && surface.ocean_mode == OceanMode::Mesh;
        if(veto) {
            glClearStencil(0);
            glClear(GL_STENCIL_BUFFER_BIT);
            glEnable(GL_STENCIL_TEST);
            glStencilFunc(GL_ALWAYS, 1, 0xFF);
            glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
            glStencilMask(0xFF);
            glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
            glDepthMask(GL_FALSE);   // the mask only depth-TESTs: buried land must not claim
            DrawLandMask(camera);
            glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
            glStencilFunc(GL_EQUAL, 0, 0xFF);
            glStencilMask(0x00);     // the sea reads the veto, never writes it
            /* DrawLandMask binds the terrain program to reach its aux.y. Bind the
               sea's own program back: the quad below belongs to it, and drawn with
               the seaMask branch it would discard every fragment (its aux is 0). */
            ocean->shader->Bind();
        }

        /* Depth test so land occludes, plus depth WRITE: clouds and the sky dome
           draw later with writes off, so a sea that writes nothing lets the dome's
           coarse-mesh horizon lay a wavy veil over the far water (#1494). */
        glDepthMask(GL_TRUE);
        // If DrawLandMask's program were still bound, the quad would discard (#1703).
        GLint boundShader = 0;
        glGetIntegerv(GL_CURRENT_PROGRAM, &boundShader);
        assert(boundShader == (GLint)ocean->shader->m_program);
        // An inherited blend would composite the sea over the pixel even at alpha 1 (#1716).
        assert(!glIsEnabled(GL_BLEND));
        ocean->mesh->Draw();
        if(veto) {
            glDisable(GL_STENCIL_TEST);
            glStencilMask(0xFF);
        }
    }

    // True when the camera is inside the atmosphere shell. render.cpp draws the dome
    // before the deck in that case: the deck sphere sits inside the dome sphere, so the
    // dome's surface is behind the deck everywhere along any view ray.
    bool CameraInAtmosphere(const Camera *camera) const {
        if(atmosphere == nullptr) return false;
        const glm::dvec3 center = glm::dvec3(transform[3]);
        return glm::length(camera->GetPos() - center) < (double)atm_radius;
    }

    void DrawAtmosphere(const Camera *camera, TerrainBody *sun, Frame *renderFrame) {
        if(atmosphere == nullptr) return;

        // Inside the shell: cull FRONT so the inner surface reads as the sky dome.
        // Same predicate render.cpp orders the shells by -- one definition, no desync.
        const glm::dvec3 center = glm::dvec3(transform[3]);
        const bool inside = CameraInAtmosphere(camera);

        const glm::dmat4 &View = camera->GetView();
        // double, then truncate; Normal/cameraPos stay in world coordinates.
        glm::dmat4 ModelView = View * glm::translate(-camera->GetRenderOrigin()) * transform;
        glm::mat4 ModelViewFloat = ModelView;
        const glm::mat4 &Projection = camera->GetProjection();
        const glm::mat4 &Model = transform;

        atmosphere->shader->Bind();
        atmosphere->shader->setUniform_mat4(AtmoU::MVP, Projection * ModelViewFloat);
        atmosphere->shader->setUniform_mat4(AtmoU::Normal, Model);            // world normal/pos
        atmosphere->shader->setUniform_vec3(AtmoU::CameraPos, glm::vec3(camera->GetPos()));
        atmosphere->shader->setUniform_vec3(AtmoU::Color, surface.atmosphere.color);
        atmosphere->shader->setUniform_vec1(AtmoU::Intensity, surface.atmosphere.intensity);
        atmosphere->shader->setUniform_vec1(AtmoU::Power, surface.atmosphere.power);
        // Light direction (sun -> planet), same value the terrain uses.
        atmosphere->shader->setUniform_vec3(AtmoU::LightDirection,
            glm::vec3(SunlightDir(this, sun, renderFrame)));
        atmosphere->shader->setUniform_vec1(AtmoU::Inside, inside ? 1.0f : 0.0f);
        atmosphere->shader->setUniform_vec3(AtmoU::PlanetCenter, glm::vec3(center));

        // Blend over what is behind; depth test on, depth write off.
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(false);
        if(inside) glCullFace(GL_FRONT);
        atmosphere->mesh->Draw();
        if(inside) glCullFace(GL_BACK);
        glDepthMask(true);
        glDisable(GL_BLEND);
    }

    void DrawClouds(const Camera *camera, TerrainBody *sun,
                    Frame *renderFrame, double time) {
        if(clouds == nullptr) return;
        // Unbaked coverage is a solid 255: the deck would paint as an opaque
        // veil over the whole frame until the bake lands.
        if(clouds->coverage_ready == false) return;

        // Same inside/outside flip as the atmosphere: cull FRONT under the deck.
        const glm::dvec3 center = glm::dvec3(transform[3]);
        const bool inside = glm::length(camera->GetPos() - center) < (double)cloud_radius;

        const glm::dmat4 &View = camera->GetView();
        // double, then truncate.
        glm::dmat4 ModelView = View * glm::translate(-camera->GetRenderOrigin()) * transform;
        glm::mat4 ModelViewFloat = ModelView;
        const glm::mat4 &Projection = camera->GetProjection();

        clouds->shader->Bind();
        clouds->shader->setUniform_mat4(CloudU::MVP, Projection * ModelViewFloat);
        clouds->shader->setUniform_mat4(CloudU::Normal, glm::mat4(transform));
        clouds->shader->setUniform_vec3(CloudU::CameraPos, glm::vec3(camera->GetPos()));
        clouds->shader->setUniform_vec3(CloudU::Color, surface.clouds.color);
        // Light direction (sun -> planet), same value the terrain uses.
        clouds->shader->setUniform_vec3(CloudU::LightDirection,
            glm::vec3(SunlightDir(this, sun, renderFrame)));
        // Drift as a horizontal UV offset (data drift is pattern units/s).
        clouds->shader->setUniform_vec1(CloudU::Drift,
            (float)(time * surface.clouds.drift)
            / (float)(2.0 * glm::pi<double>() * surface.clouds.freq));
        clouds->shader->setUniform_vec3(CloudU::PlanetCenter, glm::vec3(center));
        clouds->shader->setUniform_i(CloudU::CoverageTex, 0);   // coverage_tex -> unit 0
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, clouds->texture->id);

        // Depth test on, depth write off: the deck is a translucent shell, compositing
        // over what lies behind it rather than occluding it.
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(false);
        if(inside) glCullFace(GL_FRONT);
        clouds->mesh->Draw();
        if(inside) glCullFace(GL_BACK);
        glDepthMask(true);
        glDisable(GL_BLEND);
        glBindTexture(GL_TEXTURE_2D, 0);
    }

    // Over the opaque terrain; the depth buffer hides the far arc. Cull the far
    // face: uncullled, both coincident faces blend and the band reads too dark.
    void DrawRings(const Camera *camera, TerrainBody *sun, Frame *renderFrame) {
        if(ring_meshes.empty()) return;

        // Plane through the body centre, normal = the pole.
        const glm::dvec3 center = glm::dvec3(transform[3]);
        const glm::dvec3 pole = glm::dvec3(transform[1]);
        const bool below =
            glm::dot(camera->GetPos() - center, pole) < 0.0;

        const glm::dmat4 &View = camera->GetView();
        // double, then truncate.
        glm::dmat4 ModelView = View * glm::translate(-camera->GetRenderOrigin())
                               * transform;
        glm::mat4 ModelViewFloat = ModelView;
        const glm::mat4 &Projection = camera->GetProjection();
        const glm::vec3 sunDir =
            glm::vec3(SunlightDir(this, sun, renderFrame));

        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(false);
        if(below) glCullFace(GL_FRONT);
        for(size_t i = 0; i < ring_meshes.size(); i++) {
            ring_shader->Bind();
            ring_shader->setUniform_mat4(RingU::MVP, Projection * ModelViewFloat);
            ring_shader->setUniform_mat4(RingU::Normal, glm::mat4(transform));
            ring_shader->setUniform_vec3(RingU::LightDirection, sunDir);
            ring_shader->setUniform_vec1(RingU::Albedo, surface.rings[i].albedo);
            ring_shader->setUniform_vec1(RingU::Opacity, surface.rings[i].opacity);
            // Occluder for the sun-shadow test (body-local sphere at origin).
            ring_shader->setUniform_vec1(RingU::PlanetRadius, radius);
            ring_meshes[i]->Draw();
        }
        if(below) glCullFace(GL_BACK);
        glDepthMask(true);
        glDisable(GL_BLEND);
    }

    // Light direction (sun -> object) in renderFrame's axes; object_root is in
    // root coords. Uses the object's position so it stays defined when the SOI
    // body IS the star (normalize(0) = NaN).
    static glm::dvec3 LightDirFrom(const glm::dvec3 &object_root,
                                   TerrainBody *sun, Frame *renderFrame) {
        const glm::dvec3 d = object_root - sun->frame->root_pos; // sun -> object
        if(glm::length(d) < 1e-9) { return glm::dvec3(0, 1, 0); }
        return glm::normalize(d) * renderFrame->root_orient;
    }

    // The lit object is the SOI body's own centre.
    static glm::dvec3 SunlightDir(TerrainBody *planet, TerrainBody *sun,
                                  Frame *renderFrame) {
        return LightDirFrom(planet->frame->root_pos, sun, renderFrame);
    }

    // A layered body's H is its mean e-fold over the authored top.
    double hazeScaleHeight() const {
        const AtmosphereParams &a = surface.atmosphere;
        const double H = a.scale_height > 0.0 ? a.scale_height
                                              : a.top() / kAtmoScaleHeights;
        assert(H > 0.0);   // physical() + the loader's layers-need-height rule
        return H;
    }

    /* Haze (#1497): extinction from the PHYSICAL air column, so a rim-only body
       gets none. */
    glm::vec4 hazeParams(bool haze) const {
        const AtmosphereParams &a = surface.atmosphere;
        if(!haze || !a.physical()) { return glm::vec4(0.0f); }
        const double H = hazeScaleHeight();
        return glm::vec4((float)(a.sea_level_density * kHazeExtinction),
                         (float)(1.0 / H), (float)seaLevelRadius(), 1.0f);
    }

    /* Skylight (#1498): gain from the scattered fraction, twilight depth from
       tau itself (frac saturates too early to tell thick air from thin).
       Not haze-gated: fog is a view effect, this is lighting. */
    glm::vec3 skyParams() const {
        const AtmosphereParams &a = surface.atmosphere;
        if(!a.physical()) { return glm::vec3(0.0f); }
        const double tau = a.sea_level_density * kHazeExtinction * hazeScaleHeight();
        const float law = (float)(kSkyIrradiance * (1.0 - std::exp(-tau)));
        return glm::vec3(terrain_skylight_gain >= 0.0f ? terrain_skylight_gain
                                                       : law,
                         (float)(0.05 + 0.25 * std::min(tau, 1.0)),
                         terrain_dusk_gain >= 0.0f ? terrain_dusk_gain : kDuskGain);
    }

    /* World lighting for parts drawn on/near this body (#1770): the same skylight,
       haze, cloud-shadow and sea-murk numbers its own shader gets. */
    PartEnv partEnv(const Camera *camera, bool haze, double time) const;

    /* Renders the local body's terrain into the shared sun-depth map; returns the
       body-frame light VP, bias/texel params, and whether a map was produced. */
    bool buildShadowMap(const Camera *camera, const glm::vec3 &sunlightVec,
                        glm::mat4 &shadowVPOut, glm::vec4 &shadowParamsOut);

    /* Opaque terrain: one walk per pass, so the skirt pass redoes the cull and
       the per-leaf double MVP compose. skirt=false (--no-skirt A/B) prices it. */
    void Draw(const Camera* camera, TerrainBody *sun, Frame *renderFrame,
              bool skirt = true, bool haze = true, bool shadows = true,
              double time = 0.0) {
        if(!ready) return;
        sunlightVec = glm::vec3(SunlightDir(this, sun, renderFrame));
        glm::mat4 shadowVP(1.0f);
        glm::vec4 shadowParams(0.0f);
        const bool shadow_on = shadows && buildShadowMap(camera, sunlightVec,
                                                         shadowVP, shadowParams);

        // Body-constant uniforms once per pass; the MVP is per patch.
        shader->Bind();
        shader->setUniform_mat4(TerrainU::Normal, glm::mat4(transform));
        shader->setUniform_vec3(TerrainU::LightDirection, sunlightVec);
        shader->setUniform_vec3(TerrainU::CamRel,
            glm::vec3(camera->GetPos() - glm::dvec3(transform[3])));
        shader->setUniform_vec3(TerrainU::HazeColor, surface.atmosphere.color);
        shader->setUniform_vec4(TerrainU::HazeParams, hazeParams(haze));
        shader->setUniform_vec3(TerrainU::SkyParams, skyParams());
        shader->setUniform_vec1(TerrainU::DetailMix, terrain_detail_mix);
        // Only a Flat sea: a Mesh body already draws its own shell with these
        // effects, and layering both would double the water (#1585). Both read the
        // body's authored pair; each path still shapes its own glint lobe (#1594).
        const bool water = surface.has_sea && surface.ocean_mode == OceanMode::Flat
                         && (surface.sea_glint > 0.0f || surface.sea_waves > 0.0f);
        assertSeaLook(surface);
        shader->setUniform_vec4(TerrainU::WaterParams, water
            ? glm::vec4((float)seaLevelRadius(), surface.sea_glint,
                        surface.sea_waves, 1.0f)
            : glm::vec4(0.0f));
        shader->setUniform_vec1(TerrainU::WaterTime, (float)time);

        /* Per-pixel colour law uniforms (terrainShader.fs): ramp stops as arrays,
           scalar inputs packed into vec4s. */
        std::array<glm::vec4, kMaxPaletteStops> pal{}, pal_lat{};
        const int pal_n = (int)std::min(surface.palette.size(),
                                        (size_t)kMaxPaletteStops);
        const int pal_lat_n = (int)std::min(surface.palette_lat.size(),
                                            (size_t)kMaxPaletteStops);
        for(int i = 0; i < pal_n; i++) {
            pal[i] = glm::vec4(surface.palette[i].t, surface.palette[i].color);
        }
        for(int i = 0; i < pal_lat_n; i++) {
            pal_lat[i] = glm::vec4(surface.palette_lat[i].t,
                                   surface.palette_lat[i].color);
        }
        shader->setUniform_vec4Array(TerrainU::Palette, pal.data(), kMaxPaletteStops);
        shader->setUniform_vec4Array(TerrainU::PaletteLat, pal_lat.data(),
                                     kMaxPaletteStops);
        shader->setUniform_i(TerrainU::PaletteCount, pal_n);
        shader->setUniform_i(TerrainU::PaletteLatCount, pal_lat_n);
        shader->setUniform_vec4(TerrainU::ColourParams,
            glm::vec4(surface.max_height, (float)seaLevelRadius(),
                      surface.colour_wash, surface.palette_lat_w));
        shader->setUniform_vec4(TerrainU::ColourParams2,
            glm::vec4(surface.palette_lat_alt, surface.palette_lat_alt_polar,
                      surface.palette_lat_floor, surface.biome_high_m));
        const bool flat_sea = surface.has_sea
                            && surface.ocean_mode == OceanMode::Flat;
        shader->setUniform_vec4(TerrainU::ColourParams3,
            glm::vec4((float)surface.band_count,
                      surface.bands ? 1.0f : 0.0f,
                      flat_sea ? 1.0f : 0.0f,
                      surface.has_sea ? 1.0f : 0.0f));
        shader->setUniform_vec3(TerrainU::SeaColour, surface.sea_color);
        shader->setUniform_vec1(TerrainU::SeaShelf,
                                surface.sea_shelf_depth);
        shader->setUniform_vec1(TerrainU::TerraceStep,
                                surface.terrace_step);
        shader->setUniform_vec1(TerrainU::PlanetRadius, (float)radius);
        shader->setUniform_vec1(TerrainU::SeaMask, 0.0f);
        /* The sea as a VOLUME for light: this radius is what a segment absorbs
           through, so a body with no mesh sea never does (#1494). Which side of it
           the camera sits on is camAlt, from doubles, beside it (#1708). */
        shader->setUniform_vec1(TerrainU::WaterRadius,
            surface.has_sea && surface.ocean_mode == OceanMode::Mesh
                ? (float)seaLevelRadius() : 0.0f);
        shader->setUniform_vec1(TerrainU::CamAlt,
                                (float)cameraSeaAltitude(camera));

        static Texture *detail_tex = get_texture("res/textures/terrain_detail.png");
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, detail_tex->id);

        /* Cloud shadows: same baked deck and sun-ray sphere test as the terrain
           pass, so a deck crossing a coast darkens both sides. */
        const bool has_clouds = clouds != nullptr && clouds->texture != nullptr
                             && cloud_radius > 0.0f && clouds->coverage_ready;
        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, has_clouds ? clouds->texture->id : detail_tex->id);
        shader->setUniform_i(TerrainU::CloudTex, 1);
        const float cloud_drift = has_clouds
            ? (float)(time * surface.clouds.drift)
              / (float)(2.0 * glm::pi<double>() * surface.clouds.freq)
            : 0.0f;
        shader->setUniform_vec4(TerrainU::CloudParams, has_clouds
            ? glm::vec4(cloud_radius, cloud_drift, 0.65f, 0.0f)
            : glm::vec4(0.0f));

        glActiveTexture(GL_TEXTURE2);
        glBindTexture(GL_TEXTURE_2D, shadow_on ? terrainShadowTexture()
                                                : detail_tex->id);
        shader->setUniform_i(TerrainU::ShadowTex, 2);
        shader->setUniform_mat4(TerrainU::ShadowVP, shadowVP);
        shader->setUniform_vec4(TerrainU::ShadowParams, shadowParams);
        glActiveTexture(GL_TEXTURE0);

        // Skirt pass fills LOD cracks between depths (and the limb).
        for(auto&& patch : patches) {
            patch->Draw(camera, GEO_SURFACE);
        }
        if(skirt) {
            for(auto&& patch : patches) {
                patch->Draw(camera, GEO_SKIRT);
            }
        }
    }

    /* The land veto (docs/terrain.md "Sea mask veto"): mark the pixels this body's
       ground holds above the datum so the sea cannot water them over a coarse cell
       (#1703). Same program and MVP math as Draw, so the mark lands on painted land. */
    void DrawLandMask(const Camera *camera) {
        if(!ready || !surface.has_sea
           || surface.ocean_mode != OceanMode::Mesh) { return; }
        shader->Bind();
        shader->setUniform_vec1(TerrainU::SeaMask, 1.0f);
        for(auto&& patch : patches) {
            patch->Draw(camera, GEO_LANDMASK);
        }
    }

    // The camera in this body's FIXED axes (spin undone).
    glm::dvec3 CameraInBodyFrame(const Camera *camera) const {
        return cameraInBodyFrame(transform, camera->GetPos());
    }

    void Update(const Camera* camera, int max_patch_px, JobRunner &jobs,
                bool sync = false) {
        if(!ready) return;
        const glm::dvec3 cam_bf = CameraInBodyFrame(camera);
        // Once, not per patch: the screen scale depends only on the camera.
        const double px_per_rad = lodPxPerRad(camera->viewport_h, camera->fov);
        for(auto&& patch : patches) {
            patch->Update(cam_bf, px_per_rad, max_patch_px, jobs, sync);
        }
    }

    /* #1570: the ground under a hull is the one thing this tree owes physics, and
       the worker reaches it by wall-clock luck. Drill that column inline, taking
       over a column a queued job owns, and spend at most `level_budget` levels of
       it: the whole column measured 176 ms in one frame at touchdown. Main thread:
       a patch uploads its mesh. */
    struct SeedReport {
        int levels = 0;    // levels built this call
        bool reached = false;   // the column now carries a collider
    };
    SeedReport SeedColumnUnder(glm::dvec3 posInTreeAxes, int level_budget) {
        SeedReport rep;
        if(!ready || level_budget <= 0) return rep;
        const double r = glm::length(posInTreeAxes);
        if(r < 1.0) return rep;
        const glm::dvec3 u = posInTreeAxes / r;
        const size_t before = alive.size();
        GeoPatch *stop = nullptr;
        for(GeoPatch *root : patches) {
            if(root != nullptr && root->holdsDir(u)) {
                stop = root->seedColumnTo(u, level_budget);
                break;
            }
        }
        assert(stop != nullptr);   // the six roots tile the sphere
        const size_t after = alive.size();
        assert(after >= before);   // a drill only ever adds patches
        rep.levels = (int)((after - before) / 4);   // builds come in fours
        rep.reached = stop->depth >= collider_depth;
        /* Short of the level only if this call spent budget getting there: a call
           that built nothing and did not reach is the seam hole #1570 closed. */
        assert(rep.reached || rep.levels > 0);
        return rep;
    }

    // LOD telemetry (--terrain-log): the live tree relative to the camera.
    TerrainLodStats lodStats(const glm::dvec3 &cam_bf) const {
        TerrainLodStats s;
        s.cam_r = glm::length(cam_bf);
        for(const GeoPatch *p : alive) {
            s.patches++;
            if(p->subdivide_in_flight) { s.inflight++; }
            // Counted before the leaf skip: --terrain-collider-depth puts the
            // collider on a patch that HAS kids, and skipping it reports a hull
            // standing on nothing (#1576).
            if(p->collision != NULL) { s.collision++; }
            if(p->width_m > 1.0) {
                const double ratio = p->relief_m / p->width_m;
                if(ratio > kCullReliefWidth) { s.relief_over++; }
                if(ratio > s.relief_ratio) { s.relief_ratio = ratio; }
            }
            if(p->kids[0] != NULL) { continue; }   // leaves carry the detail
            const double off = glm::length(
                cam_bf - p->centroid_height * (glm::dvec3)p->centroid);
            if(p->depth > s.deepest) { s.deepest = p->depth; s.deep_off = off; }
            else if(p->depth == s.deepest and off < s.deep_off) { s.deep_off = off; }
        }
        s.camcol = s.cam_r > 1.0 ? columnUnder(cam_bf / s.cam_r).depth : -1;
        return s;
    }

    /* The column the drill would follow for `u` (unit, tree axes). `deepest` says the tree
       got deep SOMEWHERE; this says HERE, and `collider=false` means that point rides the
       analytic field with no Bullet hull anywhere on its path (#1682). */
    struct ColumnProbe {
        int depth = -1;          // leaf depth under u; -1 outside the six roots
        bool collider = false;   // some patch on that path carries a collision hull
    };
    ColumnProbe columnUnder(const glm::dvec3 &u) const {
        ColumnProbe probe;
        for(const GeoPatch *root : patches) {
            if(root == nullptr || !root->holdsDir(u)) { continue; }
            const GeoPatch *p = root;
            for(;;) {
                if(p->collision != nullptr) { probe.collider = true; }
                const GeoPatch *n = p->kids[0] != nullptr ? p->childHolding(u) : nullptr;
                if(n == nullptr) { break; }
                p = n;
            }
            probe.depth = p->depth;
            return probe;
        }
        return probe;   // outside the six roots: no column to walk
    }

    int CountPatches() {
        if(!ready) return 0;
        int ret = 0;
        for(auto&& patch : patches) {
            ret += patch->CountChildren();
        }
        return ret;
    }
};

/* Hard lit/shadow: 1.0 = sunlit, 0.0 = shadowed. Only `planet` is tested, so a
   third body crossing the sun never shadows the ship. */
float ComputeTerrainShadow(TerrainBody *planet, const Frame *posFrame,
                           const glm::dvec3 &posInFrame, TerrainBody *sun);

// A world building (space pad), owned by its body. Render assets are
// registry-owned, so ~TerrainBody only frees the rigid Body.
class StaticBuilding {
public:
    TerrainBody *parent = nullptr;
    TerrainBody *sun = nullptr; // the star (light source)
    Body *body = nullptr;

    std::string id;           // unique on the body
    std::string display_name; // for the VAB site picker
    std::vector<std::string> flags;
    glm::dvec3 dir = glm::dvec3(0.0, 1.0, 0.0); // unit up, rotating frame
    double height_m = 5.0;    // origin above terrain
    double heading_deg = 0.0; // spin about local up
    // Deck extent along poseOrient[0], centred; 0 = point pad (#1246).
    double length_m = 0.0;
    std::vector<Part *> crew;   // suits standing here (owned); home pads only

    /* Orbital building (dock / station): the pose is DRIVEN from a Kepler orbit
       in the body's inertial frame, refreshed by tickPose as a pure function of
       the clock, so loads and warp reproduce it. */
    bool orbital = false;
    glm::dvec3 epochPos = glm::dvec3(0.0);   // orbit state at t=0, inertial frame
    glm::dvec3 epochVel = glm::dvec3(0.0);
    double orbMu = 0.0;                      // the body's mu
    buildingorbit::Mode attMode = buildingorbit::Mode::BodyFixed;
    glm::dvec3 spinAxis = glm::dvec3(0.0, 1.0, 0.0);  // local axis
    double spinRate = 0.0;                   // rad/s about spinAxis
    /* Air-relative building (balloon): the pose is DRIVEN by zonal drift in the
       rotating frame on the continuous ENU basis (buildingair.h). */
    bool air = false;
    double airR = 0.0;          // sea-level radius + alt [m]
    double airLat = 0.0;        // held latitude [rad]
    double airLon0 = 0.0;       // anchor longitude at t=0 [deg]
    double airDriftRate = 0.0;  // zonal drift [rad/s]
    double airHeading = 0.0;    // deck heading about up [rad]
    double airEast = 0.0;       // sampled zonal wind [m/s]

    glm::dvec3 posePos = glm::dvec3(0.0);    // current pose, in poseFrame()
    glm::dmat3 poseOrient = glm::dmat3(1.0);
    bool live = false;                       // driven: collider present?
    bool driven() const { return orbital || air; }
    void tickPose(double time);              // driven: recompute + set body pose
    Frame *poseFrame() const;                // inertial if orbital, else spin frame
    void writeColliderPose();                // static at its bubble origin (#850)

    /* SoI bubble frame (#850): a child of poseFrame() that rides the pose, so a
       ship inside is at rest relative to the building. Owned; null for a pad. */
    Frame *frame = nullptr;
    void tickFrame(double time);             // drive the node from the pose law

    // Owns `crew` raw: a copy would free each suit twice.
    StaticBuilding() = default;
    StaticBuilding(const StaticBuilding &) = delete;
    StaticBuilding &operator=(const StaticBuilding &) = delete;
    StaticBuilding(StaticBuilding &&) = delete;
    StaticBuilding &operator=(StaticBuilding &&) = delete;
    // Out-of-line: this header only forward declares Part, and delete on an
    // incomplete type frees WITHOUT ~Part.
    ~StaticBuilding();

    bool hasFlag(const std::string &f) const {
        for(size_t i = 0; i < flags.size(); i++) {
            if(flags[i] == f) { return true; }
        }
        return false;
    }
    // The authored RUNWAY flag: a deck to roll along, not a point pad. Data
    // decides how a hull spawns, not display_name.
    bool isRunway() const { return hasFlag("RUNWAY"); }
    // Building origin in the rotating frame.
    glm::dvec3 origin() const;

    /* A strip's authored origin is its MIDDLE (#1246), so a runway stands a hull 10%
       in from the end its long axis points away from, leaving 90% of the deck ahead
       of the nose (#1533). A point pad (length_m 0) answers its own origin. */
    static constexpr double kRunwaySpawnFrac = 0.10;
    glm::dvec3 spawnOrigin() const {
        return origin() + poseOrient[0] * (kRunwaySpawnFrac - 0.5) * length_m;
    }

    /* A bare march costs ~60 us of terrain samples while the answer moves 0.017 deg/s of
       Kerbin sky (#1457: 99% of march time sits here). Key it on pose + sun direction. */
    float sunShadow();

    /* What the DRAW path's sunShadow() last answered (#1479), so --pad-shadow-log can pin
       the cache without driving it from the sim clock. elev is the star over this pad's
       own horizon, in [-90, 90] or NoHorizon; a stale verdict sits beside its own cause. */
    static constexpr double NoHorizon = -1.0e9;
    float shadowSeen = 1.0f;
    bool shadowMarched = false;
    double shadowElevDeg = NoHorizon;

    void Draw(const Camera* camera, const TerrainBody *current, Frame *renderFrame,
              bool haze, double time);

private:
    glm::dvec3 shadowPose = glm::dvec3(0.0);   // quantised key, body-fixed [m]
    glm::dvec3 shadowDir = glm::dvec3(0.0);    // quantised key, body-fixed unit
    float shadowVerdict = 1.0f;
    bool shadowKnown = false;
};

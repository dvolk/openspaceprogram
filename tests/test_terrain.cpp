// test_terrain.cpp -- unit tests for the pure terrain core (src/terragen.h,
// glm + STL only): the height model (bounds, band-limit fade, the sea-floor
// clamp by ocean mode), the surface color (palette, gas-giant bands, sea
// paint), the grid builder (vertex/index counts, band-limited on-surface
// vertices, the anchor-relative bake -- patch-scale vertex data with a
// sub-cm double round trip -- index range, the skirt ring dropped below
// the terrain), and the patch-tree LOD maths
// (the size measure, the projected-pixel measure, the body-frame camera).
// Links camera.o (no GL / Bullet / imgui) so the LOD's pixel measure is
// pinned against the projection matrix the renderer really builds
// -- the game-side half (GL upload, collision, the patch tree) stays in
// terrain.cpp and is exercised by the e2e battery (--terrain-log).

#include "terragen.h"

#include "camera.h"

#include <array>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include <glm/gtc/matrix_transform.hpp>   // translate / rotate (the LOD frame test)

static int g_failures = 0;

static void check(bool cond, const char *what) {
    if(!cond) {
        std::printf("FAIL %s\n", what);
        ++g_failures;
    }
}

static bool finite_v(const glm::vec3 &v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

// A spread of unit directions (the axes, the octants, some in between).
static std::vector<glm::vec3> sampleDirs() {
    std::vector<glm::vec3> d;
    d.push_back(glm::vec3(1, 0, 0));
    d.push_back(glm::vec3(-1, 0, 0));
    d.push_back(glm::vec3(0, 1, 0));
    d.push_back(glm::vec3(0, -1, 0));
    d.push_back(glm::vec3(0, 0, 1));
    d.push_back(glm::vec3(0, 0, -1));
    d.push_back(glm::normalize(glm::vec3(1, 1, 1)));
    d.push_back(glm::normalize(glm::vec3(-1, 1, 1)));
    d.push_back(glm::normalize(glm::vec3(1, -1, 1)));
    d.push_back(glm::normalize(glm::vec3(1, 1, -1)));
    d.push_back(glm::normalize(glm::vec3(0.3, 0.4, 0.9)));
    d.push_back(glm::normalize(glm::vec3(-0.7, 0.2, 0.5)));
    return d;
}

// Kerbin-like params (close to what load_system builds for the home body).
static TerrainParams kerbin() {
    TerrainParams t;
    t.radius = 600000.0f;
    t.surface.amplitude = 2500.0f;
    t.surface.octaves = 12;
    t.surface.persistence = 0.5f;
    t.surface.frequency = 1.0f;
    t.surface.has_sea = false;
    t.surface.sea_level = 0.0f;
    t.surface.max_height = 2500.0f;
    t.colour_func = &GetColourEarth;
    return t;
}

// The true (spherical) area of a patch quad on the UNIT sphere (Van
// Oosterom-Strackee fan from the centroid). DOUBLE throughout: at max_depth
// the corners are ~5e-4 apart and a float32 cross product is noise.
static double sphericalArea(const glm::vec3 q[4]) {
    const glm::dvec3 p0(q[0]), p1(q[1]), p2(q[2]), p3(q[3]);
    const glm::dvec3 c = glm::normalize(p0 + p1 + p2 + p3);
    const glm::dvec3 v[5] = { c, p0, p1, p2, p3 };
    double a = 0.0;
    for(int i = 0; i < 4; i++) {
        const glm::dvec3 &u = v[0], &w = v[1 + i], &x = v[1 + (i + 1) % 4];
        const double num = std::fabs(glm::dot(u, glm::cross(w, x)));
        const double den = 1.0 + glm::dot(u, w) + glm::dot(w, x) + glm::dot(x, u);
        a += 2.0 * std::atan2(num, den);
    }
    return a;
}

// The old size measure, for comparison: one arbitrary edge chord (v0-v3).
static double edge03(const glm::vec3 q[4]) {
    return glm::length(glm::dvec3(q[0]) - glm::dvec3(q[3]));
}

int main() {
    const std::vector<glm::vec3> dirs = sampleDirs();

    // 0. A hand-built snapshot starts at sentinels, not stack garbage (#227):
    //    the loader can bail mid-body, and the async job copies these values.
    //    The const is the guard -- a const object whose default constructor
    //    leaves any member unset is ill-formed, so a future member without an
    //    initializer stops the build. The checks just name the sentinels.
    {
        const TerrainParams t;
        check(t.radius == 0.0f, "TerrainParams radius defaults to 0");
        check(t.colour_func == nullptr, "TerrainParams colour_func defaults to null");
        // A half-filled palette stop is read per vertex by the colour path,
        // and GLM does not zero by default (#230).
        const PaletteStop ps;
        check(ps.t == 0.0f, "PaletteStop t defaults to 0");
        check(glm::length(ps.color) == 0.0f, "PaletteStop color defaults to black");
    }

    // 1. The height: finite everywhere, relief bounded by the amplitude
    //    (the model normalizes its max to exactly amplitude).
    {
        const TerrainParams t = kerbin();
        bool ok = true;
        for(const auto &p : dirs) {
            const float h = terrainHeight(p, t);
            if(!std::isfinite(h)) { ok = false; break; }
            if(std::fabs(h - t.radius) > t.surface.amplitude * 1.01f) { ok = false; break; }
        }
        check(ok, "height: finite and bounded by the amplitude");
    }

    // 2. The sea floor by ocean mode: "mesh" keeps the true relief below
    //    sea level (the shell sphere paints the water); "flat" clamps the
    //    floor to sea level, so the terrain itself IS the sea.
    {
        TerrainParams t = kerbin();
        t.surface.has_sea = true;
        t.surface.sea_level = 10000.0f;   // above the max relief
        bool ok = true;
        for(const auto &p : dirs) {
            const float h = terrainHeight(p, t);
            if(!std::isfinite(h)) { ok = false; break; }
            // Heights must NOT be clamped to sea_level -- the terrain
            // renders its true relief (well below 10000 here).
            if(std::fabs(h - (t.radius + 10000.0f)) < 1.0f) { ok = false; break; }
        }
        check(ok, "sea floor: mesh ocean is NOT clamped to sea level");

        t.surface.ocean_mode = OceanMode::Flat;
        ok = true;
        for(const auto &p : dirs) {
            const float h = terrainHeight(p, t);
            // With the sea level ABOVE the max relief, every point sits
            // exactly on the flat sea floor.
            if(!std::isfinite(h)
               || std::fabs(h - (t.radius + 10000.0f)) > 1e-3f) {
                ok = false; break;
            }
        }
        check(ok, "sea floor: flat ocean clamps the height to sea level");

        // A real coastline: the sea level INSIDE the relief range. Under Flat
        // a basin goes exactly flat and the land keeps exactly its mesh
        // height -- nothing is left at an intermediate height. The all-sea
        // case above cannot see this, so a clamp applied unconditionally (or
        // not at all) still passes it.
        t.surface.sea_level = 800.0f;
        ok = true;
        int n_land = 0, n_sea = 0;
        for(const auto &p : dirs) {
            t.surface.ocean_mode = OceanMode::Mesh;
            const float hm = terrainHeight(p, t);
            t.surface.ocean_mode = OceanMode::Flat;
            const float hf = terrainHeight(p, t);
            if(!std::isfinite(hm) || !std::isfinite(hf)) { ok = false; break; }
            if(hm <= t.radius + t.surface.sea_level) {
                n_sea++;
                if(std::fabs(hf - (t.radius + t.surface.sea_level)) > 1e-3f) {
                    ok = false; break;
                }
            } else {
                n_land++;
                if(std::fabs(hf - hm) > 1e-3f) { ok = false; break; }
            }
        }
        check(ok && n_land > 0 && n_sea > 0,
              "sea floor: flat ocean clamps basins and leaves land alone");
    }

    // 3. The band-limit fade: a finer grid (smaller cell angle) keeps at
    //    least as many octaves; a max-depth-sized cell keeps them all.
    {
        const TerrainParams t = kerbin();
        const float coarse = terrainGridFade(1e-2f, 1.0f);
        const float fine   = terrainGridFade(1e-5f, 1.0f);
        check(fine > coarse, "fade: finer grid keeps more octaves");
        // Kerbin max-depth leaf cell (~5 m): every octave survives, so
        // the walked surface and the analytic one agree where landed.
        const float leaf = terrainGridFade(5.0f / t.radius, 1.0f);
        check(leaf >= (float)t.surface.octaves,
              "fade: max-depth cells keep every octave");
    }

    // 4. The surface color: finite and in a sane range for a body with
    //    the type-based (GetColourEarth) fallback.
    {
        const TerrainParams t = kerbin();
        bool ok = true;
        for(const auto &p : dirs) {
            const glm::vec3 c = terrainSurfaceColor(p, t);
            if(!finite_v(c)) { ok = false; break; }
            if(c.x < -1e-6f || c.y < -1e-6f || c.z < -1e-6f) { ok = false; break; }
            if(c.x > 1.0f + 1e-6f || c.y > 1.0f + 1e-6f || c.z > 1.0f + 1e-6f) { ok = false; break; }
        }
        check(ok, "color: finite and in [0,1]");
    }

    // 5. Sea color by ocean mode: "mesh" leaves the below-sea terrain its
    //    palette color (the shell paints the water); "flat" paints the
    //    clamped floor with sea_color.
    {
        TerrainParams t = kerbin();
        t.surface.has_sea = true;
        t.surface.sea_level = 10000.0f;   // above the max relief
        t.surface.sea_color = glm::vec3(0.1f, 0.2f, 0.9f);
        bool ok = true;
        for(const auto &p : dirs) {
            const glm::vec3 c = terrainSurfaceColor(p, t);
            // The color must NOT be the sea color -- terrain keeps its
            // palette/type-based color; the ocean shell paints the water.
            if(glm::distance(c, t.surface.sea_color) < 1e-6f) { ok = false; break; }
            if(!finite_v(c)) { ok = false; break; }
        }
        check(ok, "sea color: mesh ocean is NOT painted with sea_color");

        t.surface.ocean_mode = OceanMode::Flat;
        ok = true;
        for(const auto &p : dirs) {
            // Every sample is below sea level here, so the whole surface
            // is the flat sea: exactly sea_color, no palette, no jitter.
            if(glm::distance(terrainSurfaceColor(p, t), t.surface.sea_color)
               > 1e-6f) { ok = false; break; }
        }
        check(ok, "sea color: flat ocean paints the floor with sea_color");

        // The same coastline as the height check: above sea level the paint
        // reverts to the palette, so the sea edge is where the land starts.
        t.surface.sea_level = 800.0f;
        int n_land = 0, n_sea = 0;
        for(const auto &p : dirs) {
            const glm::vec3 c = terrainSurfaceColor(p, t);
            if(glm::distance(c, t.surface.sea_color) < 1e-6f) {
                n_sea++;
            } else {
                n_land++;
            }
        }
        check(n_land > 0 && n_sea > 0,
              "sea color: flat ocean paints basins only");
    }

    // 6. Gas giant (bands): a smooth sphere, color by latitude band.
    {
        TerrainParams t = kerbin();
        t.surface.bands = true;
        t.surface.band_count = 9;
        t.surface.palette.push_back(PaletteStop{0.0f, glm::vec3(0.1f, 0.1f, 0.3f)});
        t.surface.palette.push_back(PaletteStop{1.0f, glm::vec3(0.9f, 0.8f, 0.6f)});
        bool ok = true;
        for(const auto &p : dirs) {
            const float h = terrainHeight(p, t);
            if(!std::isfinite(h) || std::fabs(h - t.radius) > 1e-6f) { ok = false; break; }
        }
        check(ok, "bands: height == radius");
        // With 9 bands the equator sits at a band center (light) and the
        // poles at band edges (dark) -- the two must differ.
        const glm::vec3 eq = terrainSurfaceColor(glm::vec3(0, 1, 0), t);
        const glm::vec3 pole = terrainSurfaceColor(glm::vec3(0, 0, 1), t);
        check(finite_v(eq) && finite_v(pole), "bands: colors finite");
        check(glm::distance(eq, pole) > 0.1f, "bands: equator != pole color");
    }

    // 6b. The latitude ramp (#1599): a climate colour for the low country, with the
    //     height ramp ruling again above palette_lat_alt. Weight 0 must be exactly the
    //     shipped colour, or the dial is not a dial.
    {
        TerrainParams t = kerbin();
        t.surface.has_sea = false;
        t.surface.max_height = 4000.0f;
        t.surface.palette.push_back(PaletteStop{0.0f, glm::vec3(0.2f, 0.4f, 0.2f)});
        t.surface.palette.push_back(PaletteStop{1.0f, glm::vec3(0.9f, 0.9f, 0.9f)});
        // Highest point on the equator, so the premise below does not rot with the
        // generator's coastline.
        glm::vec3 eq(1, 0, 0);
        for(int i = 0; i < 64; i++) {
            const float a = glm::two_pi<float>() * (float)i / 64.0f;
            const glm::vec3 d(std::cos(a), 0.0f, std::sin(a));
            if(terrainHeight(d, t) > terrainHeight(eq, t)) { eq = d; }
        }
        const glm::vec3 pol(0, 1, 0);
        const glm::vec3 eq_h = terrainSurfaceColor(eq, t);
        t.surface.palette_lat.push_back(PaletteStop{0.0f, glm::vec3(0.8f, 0.2f, 0.2f)});
        t.surface.palette_lat.push_back(PaletteStop{1.0f, glm::vec3(0.2f, 0.2f, 0.8f)});
        check(glm::distance(terrainSurfaceColor(eq, t), eq_h) < 1e-6f,
              "palette lat: a ramp with no weight changes nothing");
        t.surface.palette_lat_w = 1.0f;
        check(glm::distance(terrainSurfaceColor(eq, t), eq_h) > 0.1f,
              "palette lat: the low country takes the climate colour");
        check(glm::distance(terrainSurfaceColor(eq, t), terrainSurfaceColor(pol, t)) > 0.3f,
              "palette lat: equator and pole differ");
        // Above palette_lat_alt the height ramp rules: 1 m is below every hill here.
        t.surface.palette_lat_alt = 1.0f;
        check(terrainHeight(eq, t) - t.seaLevelRadius() > 10.0,
              "palette lat: the test point actually stands above the fade");
        check(glm::distance(terrainSurfaceColor(eq, t), eq_h) < 1e-6f,
              "palette lat: past the fade altitude the height colour returns");
        /* Half way up the fade both ramps speak, so the colour is their midpoint to the
           digit: a weight folded into the wrong term leaves the endpoints alone and
           only this sees it. */
        t.surface.palette_lat_alt = 2.0f * (terrainHeight(eq, t) - t.seaLevelRadius());
        const glm::vec3 half = terrainSurfaceColor(eq, t);
        const glm::vec3 climate_eq(0.8f, 0.2f, 0.2f);   // palette_lat's t=0 stop
        check(glm::distance(half, 0.5f * (eq_h + climate_eq)) < 1e-4f,
              "palette lat: mid-fade blends the two ramps evenly");
        /* The fade line climbs with latitude, or an ice sheet above it keeps the height
           ramp's green while the biome law calls it polar (#1633). latk^4, so a temperate
           peak stays the height ramp's: that exponent is what the Alps check below is for. */
        {
            TerrainParams f = kerbin();
            f.surface.has_sea = false;
            f.surface.max_height = 8000.0f;
            f.surface.palette.push_back(PaletteStop{0.0f, glm::vec3(0.2f, 0.4f, 0.2f)});
            // Earth-shaped: green to |lat| 40s, pale only past |lat| 67. A grey ramp that
            // fades all the way in reads as an ICE latitude at |lat| 45 (#1634).
            f.surface.palette_lat.push_back(PaletteStop{0.0f, glm::vec3(0.2f, 0.4f, 0.2f)});
            f.surface.palette_lat.push_back(PaletteStop{0.60f, glm::vec3(0.3f, 0.42f, 0.2f)});
            f.surface.palette_lat.push_back(PaletteStop{0.92f, glm::vec3(0.62f, 0.64f, 0.62f)});
            f.surface.palette_lat.push_back(PaletteStop{1.0f, glm::vec3(0.86f, 0.88f, 0.92f)});
            f.surface.palette_lat_w = 0.8f;
            f.surface.palette_lat_alt = 1500.0f;
            float lo = 0.0f, hi = 0.0f;
            paletteLatWeight(f.surface, 0.0f, 0.0f, &lo);
            paletteLatWeight(f.surface, 0.5f, 0.0f, &hi);
            check(lo == 1500.0f && hi == 1500.0f, "polar fade: no rise means a flat line");
            f.surface.palette_lat_alt_polar = 8000.0f;
            paletteLatWeight(f.surface, 0.0f, 0.0f, &lo);
            paletteLatWeight(f.surface, 0.5f, 0.0f, &hi);
            check(lo == 1500.0f, "polar fade: the rise leaves the equator alone");
            check(hi > 1500.0f && hi < 2500.0f, "polar fade: the climb stays temperate");
            paletteLatWeight(f.surface, 1.0f, 0.0f, &hi);
            check(hi == 8000.0f, "polar fade: the pole gets the authored number");
            check(paletteLatWeight(f.surface, 1.0f, 3000.0f) > 0.4f
                  && paletteLatWeight(f.surface, 1.0f, 3000.0f) < 0.6f,
                  "polar fade: a polar 3 km sheet keeps its climate colour");
            check(paletteLatWeight(f.surface, 0.4f, 3000.0f) == 0.0f,
                  "polar fade: a tropical 3 km hill stays the height ramp's");
            /* |lat| 45: a square lifted the line to 4750 m and painted the Alps with
               temperate green at 3.4 km. The fourth power is what keeps that honest. */
            check(paletteLatWeight(f.surface, 0.70710678f, 3400.0f) == 0.0f,
                  "polar fade: a 3.4 km slope at |lat| 45 is still rock, not green");
            /* The line cannot sit under the height at which the biome buckets stop naming a
               climate for this ground: the cursor said desert, the paint said grass. */
            f.surface.biome_high_m = 2500.0f;
            paletteLatWeight(f.surface, 0.4f, 0.0f, &lo);
            check(lo == 2500.0f, "biome floor: the cut lifts the tropical line");
            check(paletteLatWeight(f.surface, 0.4f, 2000.0f) > 0.1f,
                  "biome floor: a 2 km dry plateau reads the climate ramp");
            paletteLatWeight(f.surface, 1.0f, 0.0f, &hi);
            check(hi == 8000.0f, "biome floor: a higher authored line stands");
            f.surface.palette_lat_floor = 0.0f;
            paletteLatWeight(f.surface, 0.4f, 0.0f, &lo);
            check(lo > 1600.0f && lo < 1700.0f,
                  "biome floor: pinning 0 is the pre-#1634 arm, cut and all");
            f.surface.palette_lat_floor = -1.0f;
            /* `polar` is the one bucket with no ceiling: the law names ice at any height,
               so an ice latitude floors the line at the top of the terrain instead, and an
               author who leaves the pole flat cannot put grass on a 3.5 km ice sheet. */
            f.surface.palette_lat_alt_polar = 1500.0f;
            paletteLatWeight(f.surface, 0.966f, 0.0f, &hi);
            check(hi == 8000.0f, "ice floor: an ice latitude runs to the terrain top");
            check(paletteLatWeight(f.surface, 0.966f, 3500.0f) > 0.1f,
                  "ice floor: 3.5 km under an ice word reads the climate ramp");
            paletteLatWeight(f.surface, 0.6f, 0.0f, &lo);
            check(lo == 2500.0f, "ice floor: the cut still rules the temperate band");
            f.surface.palette_lat_alt_polar = 0.0f;
            /* The painter follows the line, and the parts the probe reads rebuild it. */
            const glm::vec3 pol(0, 1, 0), eqp(1, 0, 0);
            const double h3 = f.seaLevelRadius() + 3000.0;
            ColourTrace tr;
            const glm::vec3 ice = terrainSurfaceColorH(pol, f, h3, -1.0f, &tr);
            const glm::vec3 hill = terrainSurfaceColorH(eqp, f, h3);
            check(glm::distance(ice, glm::mix(tr.height_color, tr.lat_color, tr.lat_w))
                      < 1e-5f,
                  "trace: the probe's parts rebuild the painted colour");
            check(tr.lat_w > 0.4f, "trace: a polar 3 km sheet reads the climate ramp");
            // The rise measured with the floor held out of the way: dial it in and an ice
            // latitude needs no rise at all, the law runs the line to the terrain top.
            f.surface.palette_lat_floor = 0.0f;
            f.surface.palette_lat_alt_polar = 0.0f;
            check(glm::distance(ice, terrainSurfaceColorH(pol, f, h3)) > 0.05f,
                  "polar fade: the paint follows the line");
            check(glm::distance(hill, terrainSurfaceColorH(eqp, f, h3)) < 1e-6f,
                  "polar fade: a tropical hill sees no rise in the paint");
            f.surface.palette_lat_floor = -1.0f;
            check(glm::distance(ice, terrainSurfaceColorH(pol, f, h3)) < 1e-6f,
                  "ice floor: an ice latitude reads ice with or without the rise");
        }
        /* The key is |sin(latitude)|, not signed latitude: mirror a point through the
           equator with the height ramp flat, and the colour has to follow. */
        TerrainParams k = kerbin();
        k.surface.has_sea = false;
        k.surface.max_height = 4000.0f;
        k.surface.palette.push_back(PaletteStop{0.0f, glm::vec3(0.5f, 0.5f, 0.5f)});
        k.surface.palette_lat.push_back(PaletteStop{0.0f, glm::vec3(0.9f, 0.1f, 0.1f)});
        k.surface.palette_lat.push_back(PaletteStop{1.0f, glm::vec3(0.1f, 0.1f, 0.9f)});
        k.surface.palette_lat_w = 1.0f;
        const glm::vec3 n_a = glm::normalize(glm::vec3(0.3f, 0.6f, -0.5f));
        const glm::vec3 n_b = glm::normalize(glm::vec3(0.3f, -0.6f, 0.5f));
        const glm::vec3 n_eq = glm::normalize(glm::vec3(0.95f, -0.02f, 0.1f));
        check(glm::distance(terrainSurfaceColor(n_a, k), terrainSurfaceColor(n_b, k)) < 1e-6f,
              "palette lat: the key is symmetric about the equator");
        check(glm::distance(terrainSurfaceColor(n_eq, k), terrainSurfaceColor(n_a, k)) > 0.3f,
              "palette lat: latitude, not direction, drives the key");
        // A Flat sea paints its own sea whatever the climate ramp says.
        t.surface.palette_lat_alt = 0.0f;
        t.surface.has_sea = true;
        t.surface.sea_level = 3000.0f;
        t.surface.ocean_mode = OceanMode::Flat;
        bool all_sea = true;
        for(const auto &p : dirs) {
            if(terrainHeight(p, t) <= t.seaLevelRadius()
               && glm::distance(terrainSurfaceColor(p, t), t.surface.sea_color) > 1e-4f) {
                all_sea = false;
                break;
            }
        }
        check(all_sea, "palette lat: the sea keeps its own colour");
    }

    // A root-style patch quad (the same corners TerrainBody::Create uses).
    const glm::vec3 p1 = glm::normalize(glm::vec3( 1, 1, 1));
    const glm::vec3 p2 = glm::normalize(glm::vec3(-1, 1, 1));
    const glm::vec3 p3 = glm::normalize(glm::vec3(-1,-1, 1));
    const glm::vec3 p4 = glm::normalize(glm::vec3( 1,-1, 1));

    // 7. The grid without a skirt (has_skirt=false -- no live caller,
    //    roots and children both build skirted; kept as the num_inner == 0
    //    convention check): 49x49 vertices, 48x48 quads, every vertex on
    //    the BAND-LIMITED height field (the same fade the builder computes
    //    for the quad, with the anchor added back in double), indices in
    //    range.
    {
        const TerrainParams t = kerbin();
        const GridGeom g = buildGridGeom(t, false, 1, p1, p2, p3, p4);
        check(g.verts.size() == 49 * 49, "grid: 49x49 vertices (no skirt)");
        check(g.indices.size() == 48 * 48 * 6, "grid: 48x48 quads * 6 (no skirt)");
        check(g.num_inner == 0, "grid: no skirt -> num_inner == 0");
        const float fade = terrainDepthFade(1, 49, t.surface.frequency);
        check(fade > 0.0f && fade < (float)t.surface.octaves,
              "grid: a root patch band-limits (partial octave set)");
        bool ok = true;
        for(const auto &v : g.verts) {
            if(!finite_v(v.pos) || !finite_v(v.normal) || !finite_v(v.color)) { ok = false; break; }
            const glm::dvec3 w = glm::dvec3(v.pos) + g.anchor;
            const glm::vec3 d = glm::normalize(glm::vec3(w));
            const float h = terrainHeightFade(d, t, fade);
            if(std::fabs(glm::length(w) - (double)h) > (double)h * 1e-4) { ok = false; break; }
        }
        check(ok, "grid: vertices on the band-limited height field");
        // The anchor: the quad's sphere centroid at (about) terrain radius.
        const glm::dvec3 cdir = glm::normalize(glm::dvec3(p1) + glm::dvec3(p2)
                                             + glm::dvec3(p3) + glm::dvec3(p4));
        bool anchor_ok = std::isfinite(g.anchor.x) && std::isfinite(g.anchor.y)
                      && std::isfinite(g.anchor.z);
        anchor_ok = anchor_ok
            && glm::dot(glm::normalize(g.anchor), cdir) > 0.999
            && std::fabs(glm::length(g.anchor) - (double)t.radius)
               < (double)t.surface.amplitude * 1.01;
        check(anchor_ok, "grid: anchor at the patch centroid, radius scale");
        bool idx_ok = true;
        for(const unsigned int ix : g.indices) {
            if(ix >= g.verts.size()) { idx_ok = false; break; }
        }
        check(idx_ok, "grid: indices in range");
    }

    // 7b. The anchor-relative bake (the float32 jitter fix): a deep patch's
    //     vertex data is PATCH-scale, not radius-scale, and adding the
    //     anchor back in double recovers the body-frame surface point to
    //     well under a centimetre-scale quantum. A body-centred float bake
    //     quantized at ULP(radius) (~6 cm on Kerbin, ~70 cm on Jool), which
    //     made the terrain swim around the launch pad as the camera moved.
    {
        const TerrainParams t = kerbin();
        const int depth = 9;
        // Corners of a REAL depth-9 patch: the first child of the root
        // face, subdivided down (the midpoint scheme subdivideCorners uses).
        glm::vec3 q0 = p1, q1 = p2, q2 = p3, q3 = p4;
        for(int lvl = 1; lvl < depth; lvl++) {
            const glm::vec3 v01 = glm::normalize(q0 + q1);
            const glm::vec3 v30 = glm::normalize(q3 + q0);
            const glm::vec3 cn  = glm::normalize(q0 + q1 + q2 + q3);
            q1 = v01; q2 = cn; q3 = v30;   // q0 stays: child quad[0]
        }
        const GridGeom g = buildGridGeom(t, true, depth, q0, q1, q2, q3);
        const float fade = terrainDepthFade(depth, 49, t.surface.frequency);
        // Patch extent bound: the root-face edge angle / 2^(depth-1) times
        // the radius (the lateral half-span), plus the full relief swing
        // (the anchor sits at the centroid's height).
        const double extent = (double)t.radius * 1.2310 / (1 << (depth - 1))
                              + 2.0 * (double)t.surface.amplitude;
        bool small = true;
        for(const auto &v : g.verts) {
            if((double)glm::length(v.pos) > extent) { small = false; break; }
        }
        check(small, "anchor: vertex data is patch-scale, not radius-scale");
        // Round trip: re-derive the baker's own direction + height (the double
        // spelling now, #1567); the anchored vertex must sit within float-at-patch-
        // scale rounding of it -- sub-mm, where a body-centred bake is off by ~6 cm.
        const float frac = 1.0f / 48.0f;
        bool precise = true;
        for(int i = 1; i <= 49 && precise; i++) {
            for(int j = 1; j <= 49; j++) {
                const TerrVert &v = g.verts[(size_t)j + (size_t)i * 51];
                const glm::dvec3 d = terrainSpherePointD(q0, q1, q2, q3,
                                                         (i - 1) * (double)frac,
                                                         (j - 1) * (double)frac);
                const double h = terrainHeightFade((glm::vec3)d, t, fade);
                const glm::dvec3 w = glm::dvec3(v.pos) + g.anchor;
                if(glm::length(w - d * h) > 1e-2) { precise = false; break; }
            }
        }
        check(precise, "anchor: round trip to the height field is sub-cm");
    }

    // 7c. The bake's storage quantum (#1567). 7b re-derived the baker's OWN float
    //     direction, so a rounded one cancelled on both sides; bands make the height
    //     exactly the radius, so the gap has nowhere to hide (~5 deg at 5 m cells).
    {
        TerrainParams t = kerbin();
        t.radius = 6371000.0f;              // Earth: the body where it was visible
        t.surface.bands = true;             // height() == radius, exactly and no noise
        t.surface.band_count = 9;
        t.surface.palette.push_back(PaletteStop{0.0f, glm::vec3(0.1f, 0.1f, 0.3f)});
        t.surface.palette.push_back(PaletteStop{1.0f, glm::vec3(0.9f, 0.8f, 0.6f)});
        glm::vec3 q0 = p1, q1 = p2, q2 = p3, q3 = p4;
        for(int lvl = 1; lvl < 12; lvl++) {     // down to a real max-depth patch
            const glm::vec3 v01 = glm::normalize(q0 + q1);
            const glm::vec3 v30 = glm::normalize(q3 + q0);
            const glm::vec3 cn  = glm::normalize(q0 + q1 + q2 + q3);
            q1 = v01; q2 = cn; q3 = v30;
        }
        const GridGeom g = buildGridGeom(t, false, 12, q0, q1, q2, q3);
        double worst = 0.0;
        for(const auto &v : g.verts) {
            worst = std::max(worst, std::fabs(glm::length(glm::dvec3(v.pos)
                                                       + g.anchor) - (double)t.radius));
        }
        // 1e-3 m is ~4 ULP of a float32 pos at a depth-12 Earth patch's own span
        // (~3.8 km, ULP 2.4e-4 m). The quantum this refuses is 0.5 m: ULP(radius).
        check(worst < 1e-3, "bake: a constant height stays flat, not at the quantum");
    }

    // 8. The grid WITH a skirt (a child patch): 51x51 vertices, the inner
    //    quads first (num_inner), and the skirt ring strictly below the
    //    lowest terrain vertex.
    {
        const TerrainParams t = kerbin();
        const GridGeom g = buildGridGeom(t, true, 2, p1, p2, p3, p4);
        const int edge = 51;
        check(g.verts.size() == (size_t)edge * edge, "skirt: 51x51 vertices");
        check(g.indices.size() == 50 * 50 * 6, "skirt: 50x50 quads * 6");
        check(g.num_inner == 48 * 48 * 6, "skirt: inner index count");
        float skirt_max = 0.0f;
        float inner_min = HUGE_VALF;
        for(int i = 0; i < edge; i++) {
            for(int j = 0; j < edge; j++) {
                // radius = the anchored position added back in double
                const float r = (float)glm::length(
                    glm::dvec3(g.verts[(size_t)j + (size_t)i * edge].pos)
                    + g.anchor);
                if(i >= 1 && i <= 49 && j >= 1 && j <= 49) {
                    inner_min = std::min(inner_min, r);
                } else {
                    skirt_max = std::max(skirt_max, r);
                }
            }
        }
        check(skirt_max < inner_min, "skirt: ring dropped below the terrain");
        // Each ring vertex copies the normal/color of the ADJACENT inner
        // edge vertex (the seam it fills), so the skirt shades exactly
        // like the terrain boundary -- a ring that copied one corner's
        // shading painted a faint line along that edge.
        bool seam_ok = true;
        for(int j = 1; j <= 49 && seam_ok; j++) {
            const TerrVert &l = g.verts[(size_t)j + (size_t)0 * edge];
            const TerrVert &r = g.verts[(size_t)j + (size_t)50 * edge];
            const TerrVert &li = g.verts[(size_t)j + (size_t)1 * edge];
            const TerrVert &ri = g.verts[(size_t)j + (size_t)49 * edge];
            seam_ok = (l.normal == li.normal && l.color == li.color)
                   && (r.normal == ri.normal && r.color == ri.color);
        }
        for(int i = 1; i <= 49 && seam_ok; i++) {
            const TerrVert &top = g.verts[(size_t)0 + (size_t)i * edge];
            const TerrVert &bot = g.verts[(size_t)50 + (size_t)i * edge];
            const TerrVert &ti = g.verts[(size_t)1 + (size_t)i * edge];
            const TerrVert &bi = g.verts[(size_t)49 + (size_t)i * edge];
            seam_ok = (top.normal == ti.normal && top.color == ti.color)
                   && (bot.normal == bi.normal && bot.color == bi.color);
        }
        check(seam_ok, "skirt: ring vertices copy the adjacent edge's normal/color");
    }

    // 9. The cloud deck coverage (baked into the deck texture at load):
    //    in [0,1], varies across the surface (not a constant), and the
    //    coverage parameter shifts the mean monotonically (more
    //    coverage -> more cloud).
    {
        CloudParams c;
        c.coverage = 0.6f;
        c.freq = 10.0f;
        bool ok = true, varied = false;
        float first = -1.0f;
        for(const auto &p : dirs) {
            const float v = cloudCover(p, glm::mat3(1.0f), c);
            if(!std::isfinite(v) || v < -1e-6f || v > 1.0f + 1e-6f) { ok = false; break; }
            if(first < 0.0f) { first = v; }
            else if(std::fabs(v - first) > 1e-3f) { varied = true; }
        }
        check(ok, "clouds: coverage finite and in [0,1]");
        check(varied, "clouds: the pattern varies across the surface");
        // A spread of directions (Fibonacci, like load_system's max_height):
        // the higher coverage setting must average more cloud.
        float mean_lo = 0.0f, mean_hi = 0.0f;
        const int N = 256;
        CloudParams lo = c; lo.coverage = 0.2f;
        CloudParams hi = c; hi.coverage = 0.9f;
        for(int i = 0; i < N; i++) {
            const float y = 1.0f - 2.0f * (i + 0.5f) / (float)N;
            const float rr = std::sqrt(std::max(0.0f, 1.0f - y * y));
            const glm::vec3 d(rr * std::cos(i * 2.39996322972865332f), y,
                              rr * std::sin(i * 2.39996322972865332f));
            mean_lo += cloudCover(d, glm::mat3(1.0f), lo);
            mean_hi += cloudCover(d, glm::mat3(1.0f), hi);
        }
        check(mean_hi > mean_lo, "clouds: more coverage -> more cloud");
        // Determinism: the same direction/params give the same value
        // (the bake and any re-bake must agree).
        check(cloudCover(dirs[3], glm::mat3(1.0f), c)
              == cloudCover(dirs[3], glm::mat3(1.0f), c),
              "clouds: deterministic");
    }

    // 10. The LOD's projected-pixel measure, against camera.cpp's actual projection:
    //     a size-m object square-on at dist covers exactly lodPxWidth pixels, both
    //     axes, across the FOV range. The old measure rescaled 0.65..1.38 over fov.
    {
        const double dist = 5000.0, size = 1000.0;
        bool ok = true;
        // Heights whose product with every aspect below is a whole pixel
        // count, and rounded (a truncated viewport_w would leak the aspect
        // back in through the pixel scale).
        for(const int vh : {720, 1080, 1440}) {
            for(const float aspect : {1.0f, 16.0f / 9.0f, 21.0f / 9.0f}) {
                for(const float fovdeg : {20.0f, 60.0f, 100.0f}) {
                    const float fov = (float)glm::radians(fovdeg);
                    Camera cam(glm::dvec3(0.0), fov, aspect, 1.0f, 1e13f);
                    cam.setViewport((int)llround((double)vh * aspect), vh);
                    const glm::mat4 P = cam.GetProjection();
                    // view space: the object at -dist, centred on the axis.
                    auto px = [&](double x, double y) {
                        const glm::vec4 c = P * glm::vec4((float)x, (float)y,
                                                          (float)-dist, 1.0f);
                        const glm::vec3 ndc = glm::vec3(c) / c.w;
                        return glm::dvec2((ndc.x * 0.5 + 0.5) * cam.viewport_w,
                                          (0.5 - ndc.y * 0.5) * cam.viewport_h);
                    };
                    // `want` has no aspect in it, so this loop IS the
                    // aspect-cancellation check: the same fov + viewport
                    // height must give the same px at 1:1, 16:9 and 21:9.
                    const double want = lodPxWidth(size, dist,
                                                   lodPxPerRad(vh, fov));
                    const glm::dvec2 l = px(-size * 0.5, 0), r = px(size * 0.5, 0);
                    const glm::dvec2 b = px(0, -size * 0.5), t = px(0, size * 0.5);
                    if(std::fabs(std::fabs(r.x - l.x) - want) > want * 1e-4) { ok = false; }
                    if(std::fabs(std::fabs(t.y - b.y) - want) > want * 1e-4) { ok = false; }
                }
            }
        }
        check(ok, "lod px: matches the real projection, both axes, all aspects/fovs");
        // Halving the viewport halves the measure; doubling the fov does not
        // double it (tan, not the angle) -- the budget is in px, so it tracks
        // resolution exactly and FOV correctly.
        const double p60 = lodPxPerRad(1080, (float)glm::radians(60.0));
        check(p60 > 900.0 && p60 < 950.0,
              "lod px: 1080p at 60 deg vertical fov is ~935 px/rad");
        check(std::fabs(lodPxPerRad(540, (float)glm::radians(60.0)) - p60 * 0.5) < 1e-9,
              "lod px: scales linearly with the viewport height");
        check(lodPxPerRad(1080, (float)glm::radians(120.0)) < p60 * 2.0,
              "lod px: wider fov -> fewer px per rad (tan, not linear)");
    }

    // 11. The LOD's SIZE measure: patchWidthUnit must track sqrt(spherical area) to
    //     a few percent at every depth, symmetric in corner labelling. An edge chord
    //     is neither: equal-area siblings measured 26% apart -- a coarse patch, a late one.
    {
        // The four children of the root face: equal area, unequal v0-v3.
        glm::vec3 quad[4][4];
        subdivideCorners(p1, p2, p3, p4, quad);
        double wmin = 1e30, wmax = 0, emin = 1e30, emax = 0;
        for(int q = 0; q < 4; q++) {
            const double w = patchWidthUnit(quad[q][0], quad[q][1],
                                            quad[q][2], quad[q][3]);
            const double e = edge03(quad[q]);
            wmin = std::min(wmin, w); wmax = std::max(wmax, w);
            emin = std::min(emin, e); emax = std::max(emax, e);
        }
        check(wmax / wmin < 1.001, "lod size: one parent's four children measure equal");
        check(emax / emin > 1.2, "lod size: ...while a single edge chord does not (the old bias)");
        // Corner-labelling symmetry: cycling and reversing the quad must not
        // change the measure (a patch's LOD cannot depend on which corner the
        // subdivision happened to call v0).
        {
            const glm::vec3 q[4] = { quad[1][0], quad[1][1], quad[1][2], quad[1][3] };
            const double base = patchWidthUnit(q[0], q[1], q[2], q[3]);
            bool sym = true;
            for(int s = 0; s < 4; s++) {
                if(std::fabs(patchWidthUnit(q[s], q[(s+1)%4], q[(s+2)%4], q[(s+3)%4]) - base) > 1e-12) { sym = false; }
            }
            if(std::fabs(patchWidthUnit(q[0], q[3], q[2], q[1]) - base) > 1e-12) { sym = false; }
            check(sym, "lod size: symmetric under cycling/reversing the corners");
        }
        // Tracks the true linear size all the way down the tree (to depth 12,
        // a Kerbin-sized body's max_depth): the ratio's spread stays under
        // 10% at every depth -- measured 1.00 at depth 2, 1.063 at 6, 1.071
        // saturating from depth 8 -- where a single edge chord swings 28%.
        // Each level is subsampled to <= 1024 quads so the walk stays bounded
        // (the stats are taken over the level BEFORE the stride).
        const int max_walk_depth = 12;
        std::vector<std::array<glm::vec3, 4> > level = { { { p1, p2, p3, p4 } } };
        std::vector<double> means;   // the mean measure, one per depth
        bool tracks = true, chord_worse = false;
        for(int depth = 1; depth <= max_walk_depth && tracks; depth++) {
            std::vector<std::array<glm::vec3, 4> > next;
            double rmin = 1e30, rmax = 0, cmin = 1e30, cmax = 0, sum = 0;
            for(const auto &q : level) {
                glm::vec3 kids[4][4];
                subdivideCorners(q[0], q[1], q[2], q[3], kids);
                for(int k = 0; k < 4; k++) { next.push_back({ { kids[k][0], kids[k][1], kids[k][2], kids[k][3] } }); }
                const double lin = std::sqrt(sphericalArea(q.data()));
                const double w = patchWidthUnit(q[0], q[1], q[2], q[3]);
                const double r = w / lin;
                const double c = edge03(q.data()) / lin;
                sum += w;
                rmin = std::min(rmin, r); rmax = std::max(rmax, r);
                cmin = std::min(cmin, c); cmax = std::max(cmax, c);
            }
            means.push_back(sum / (double)level.size());
            if(rmax / rmin > 1.10) { tracks = false; }
            if(depth >= 3 && cmax / cmin > 1.2) { chord_worse = true; }
            if(next.size() > 1024) {
                // Deterministic UNBIASED subsample (xorshift64 over the index
                // range). A fixed stride would follow the quadtree ordering
                // and sample one region of the face, which skews the spread.
                std::vector<std::array<glm::vec3, 4> > picked;
                picked.reserve(1024);
                uint64_t s = 0x2545F4914F6CDD1Dull;
                while(picked.size() < 1024) {
                    s ^= s << 13; s ^= s >> 7; s ^= s << 17;
                    picked.push_back(next[(size_t)(s % next.size())]);
                }
                next.swap(picked);
            }
            level.swap(next);
        }
        check(tracks, "lod size: mean edge chord tracks sqrt(area) within 10% to max_depth");
        check(chord_worse, "lod size: ...a single edge chord does not (the old measure)");
        // Halves per level (the tree's scale invariant: one level = half the
        // size, which is what makes max_depth a metre-scale statement). The
        // root -> child step is the exception (0.59: a cube-face corner chord
        // is 2/sqrt(3) while its children's are ~1), so check from depth 2.
        bool halves = true;
        for(size_t i = 2; i < means.size(); i++) {
            const double r = means[i] / means[i - 1];
            if(r < 0.45 || r > 0.55) { halves = false; }
        }
        check(halves, "lod size: one subdivision halves the measure below the root");
    }

    // 11b. How far a real patch is from the cell the DEPTH LAW implies there.
    // The audit rows and utils/terrain_audit.py both cut a band at 2 x cell, so
    // this ratio is the error bar on every "what the mesh renders" figure.
    {
        const glm::vec3 p1 = glm::normalize(glm::vec3( 1, 1, 1));
        const glm::vec3 p2 = glm::normalize(glm::vec3(-1, 1, 1));
        const glm::vec3 p3 = glm::normalize(glm::vec3(-1,-1, 1));
        const glm::vec3 p4 = glm::normalize(glm::vec3( 1,-1, 1));
        std::vector<std::array<glm::vec3, 4> > level = { { { p1, p2, p3, p4 } } };
        double pin_lo = 0.0, pin_hi = 0.0, pin_mean = 0.0, pin_below = 0.0;
        const int pin_depth = 10;
        for(int depth = 2; depth <= pin_depth; depth++) {
            const double nom = terrainNominalPatchChord(depth, 1.0);   // unit sphere
            std::vector<std::array<glm::vec3, 4> > next;
            next.reserve(level.size() * 4);
            double mn = 1e30, mx = 0.0, sum = 0.0;
            size_t below = 0;
            for(const auto &q : level) {
                glm::vec3 kids[4][4];
                subdivideCorners(q[0], q[1], q[2], q[3], kids);
                for(int k = 0; k < 4; k++) {
                    const double w = patchWidthUnit(kids[k][0], kids[k][1],
                                                   kids[k][2], kids[k][3]);
                    const double r = w / nom;
                    mn = std::min(mn, r); mx = std::max(mx, r); sum += r;
                    if(r < 1.13) below++;
                    next.push_back({ { kids[k][0], kids[k][1],
                                       kids[k][2], kids[k][3] } });
                }
            }
            std::printf("  cell law vs real patch: depth %2d, %7zu patches,"
                        " min %.4f mean %.4f max %.4f below1.13 %.3f\n",
                        depth, next.size(), mn, sum / (double)next.size(), mx,
                        (double)below / (double)next.size());
            if(depth == pin_depth) {
                pin_lo = mn; pin_hi = mx; pin_mean = sum / (double)next.size();
                pin_below = (double)below / (double)next.size();
            }
            level.swap(next);
        }
        // Cube-face corners keep the law's cell; face centres run 28% wider.
        check(pin_lo > 1.0005 && pin_lo < 1.0015,
              "cell law: the finest md patch IS the law's cell (not 13% finer)");
        check(pin_hi > 1.27 && pin_hi < 1.29, "cell law: the coarsest md patch is 1.28x");
        check(pin_mean > 1.15 && pin_mean < 1.22, "cell law: the md mean is ~1.18x");
        check(pin_below > 0.15 && pin_below < 0.35, "cell law: a quarter of a face is fine");
    }

    // 11c. The skirt wall down a real branch of the tree: the wall's size comes from
    //      the patch's corner angle, which float32 stops resolving deep, and a zero
    //      wall means LOD cracks. Ring vertex vs boundary vertex = the wall's depth.
    {
        const TerrainParams t = kerbin();
        const int edge = 51;
        glm::vec3 q0 = p1, q1 = p2, q2 = p3, q3 = p4;   // the depth-1 root face
        for(int depth = 1; depth <= 16; depth++) {
            if(depth > 1) {   // one step down one branch, by the game's own cut
                glm::vec3 kid[4][4];
                subdivideCorners(q0, q1, q2, q3, kid);
                q0 = kid[0][0]; q1 = kid[0][1]; q2 = kid[0][2]; q3 = kid[0][3];
            }
            const GridGeom g = buildGridGeom(t, true, depth, q0, q1, q2, q3);
            const double cell = (double)patchWidthUnit(q0, q1, q2, q3)
                              * (double)t.radius / (double)(kGridVerts - 1);
            double drop = 0.0;
            for(int j = 1; j <= 49; j++) {
                const glm::dvec3 w_edge = glm::dvec3(g.verts[(size_t)j + (size_t)1 * edge].pos)
                                        + g.anchor;
                const glm::dvec3 w_ring = glm::dvec3(g.verts[(size_t)j + (size_t)0 * edge].pos)
                                        + g.anchor;
                drop += (double)glm::length(w_edge) - (double)glm::length(w_ring);
            }
            drop /= 49.0;
            std::printf("  skirt wall: depth %2d, cell %9.3f m, wall drop %9.3f m"
                        "  (%.1f%% of a cell)\n",
                        depth, cell, drop, 100.0 * drop / cell);
            check(drop > 0.9 * cell && drop < 1.1 * cell,
                  "skirt: the wall stays one cell deep at every depth");
        }
    }

    // 11c2. Same-depth patches share grid vertices, so any offset needs one verdict
    //       per shared vertex: siblings mirror-match, cross-face cousins do not. Also
    //       pins the mesh truthful -- no chord-sag lift (#1703). 1 m: float32 pos.
    {
        const int gn = 49;                 // kGridVerts, skirtless
        struct BV { glm::dvec3 dir; double r; };
        struct Seam {
            int shared = 0, lifted = 0, nz = 0;
            double worst = 0.0, worst_lifted = 0.0;
            double w_ra = 0.0, w_rb = 0.0, w_h = 0.0;   // the worst pair, for the print
        };
        auto sea_body = [](float sea_level) {
            TerrainParams t = kerbin();
            t.surface.has_sea = true;
            t.surface.sea_level = sea_level;
            t.surface.ocean_mode = OceanMode::Mesh;
            return t;
        };
        auto bverts = [&](const GridGeom &g) {
            std::vector<BV> v;
            for(int i = 0; i < gn; i++) {
                for(int j = 0; j < gn; j++) {
                    if(i && i != gn - 1 && j && j != gn - 1) continue;
                    const glm::dvec3 w = glm::dvec3(g.verts[(size_t)j + (size_t)gn * i].pos)
                                       + g.anchor;
                    v.push_back({ glm::normalize(w), glm::length(w) });
                }
            }
            return v;
        };
        auto compare = [&](const TerrainParams &t, int depth, const glm::vec3 qa[4],
                           const glm::vec3 qb[4], Seam &s) {
            const float fade = terrainDepthFade(depth, kGridVerts, t.surface.frequency);
            const GridGeom ga = buildGridGeom(t, false, depth, qa[0], qa[1], qa[2], qa[3]);
            const GridGeom gb = buildGridGeom(t, false, depth, qb[0], qb[1], qb[2], qb[3]);
            const std::vector<BV> va = bverts(ga), vb = bverts(gb);
            for(const BV &a : va) {
                const BV *best = nullptr;
                double bd = 1e30;
                for(const BV &b : vb) {
                    const double d = 1.0 - glm::dot(a.dir, b.dir);
                    if(d < bd) { bd = d; best = &b; }
                }
                if(!best || bd > 1e-11) { continue; }          // not the same vertex
                s.shared++;
                const double gap = std::fabs(a.r - best->r);
                if(gap > 1e-12) { s.nz++; }
                if(gap > s.worst) {
                    s.worst = gap;
                    s.w_ra = a.r; s.w_rb = best->r;
                    s.w_h = terrainHeightFade((glm::vec3)a.dir, t, fade);
                }
                // The lift a vertex carries is its radius minus the field's own height
                // there; only lifted pairs can disagree by a sag.
                if(std::fabs(a.r - terrainHeightFade((glm::vec3)a.dir, t, fade)) > 1.0) {
                    s.lifted++;
                    s.worst_lifted = std::max(s.worst_lifted, gap);
                }
            }
        };
        auto walk_siblings = [&](float sea_level, int branches, int depth_hi, Seam &acc) {
            const TerrainParams t = sea_body(sea_level);
            for(int branch = 0; branch < branches; branch++) {
                glm::vec3 q[4] = { p1, p2, p3, p4 };
                {   // step down the chosen branch, so branches see different ground
                    glm::vec3 kid[4][4];
                    subdivideCorners(q[0], q[1], q[2], q[3], kid);
                    for(int k = 0; k < 4; k++) { q[k] = kid[branch][k]; }
                }
                for(int depth = 2; depth <= depth_hi; depth++) {
                    glm::vec3 kid[4][4];
                    subdivideCorners(q[0], q[1], q[2], q[3], kid);
                    for(int x = 0; x < 4; x++) {
                        for(int y = x + 1; y < 4; y++) {
                            compare(t, depth, kid[x], kid[y], acc);
                        }
                    }
                    q[0] = kid[0][0]; q[1] = kid[0][1];
                    q[2] = kid[0][2]; q[3] = kid[0][3];
                }
            }
        };
        Seam sib;
        walk_siblings(800.0f, 3, 5, sib);
        std::printf("  lift seam (siblings): %d shared, %d lifted, %d with a gap, worst"
                    " %.4f m (%.4f m among lifted)\n",
                    sib.shared, sib.lifted, sib.nz, sib.worst, sib.worst_lifted);
        check(sib.shared > 0, "lift seam: siblings do share grid vertices on this body");
        check(sib.lifted == 0, "lift: no vertex of a mesh-sea grid carries a lift");
        check(sib.worst < 1.0, "lift seam: siblings agree on a shared vertex (#1703)");

        // Cousins: +z and +x faces share the edge through (1,+-1,1). Subdivide both the
        // same number of levels and compare the children that meet on that edge.
        const glm::vec3 fB[4] = { glm::normalize(glm::vec3( 1, 1, 1)),
                                  glm::normalize(glm::vec3( 1, 1,-1)),
                                  glm::normalize(glm::vec3( 1,-1,-1)),
                                  glm::normalize(glm::vec3( 1,-1, 1)) };
        Seam cou;
        for(float sl = -2000.0f; sl <= 2000.0f; sl += 250.0f) {
            const TerrainParams t = sea_body(sl);
            glm::vec3 a[4] = { p1, p2, p3, p4 };
            glm::vec3 b[4] = { fB[0], fB[1], fB[2], fB[3] };
            for(int depth = 1; depth <= 4; depth++) {
                glm::vec3 ka[4][4], kb[4][4];
                subdivideCorners(a[0], a[1], a[2], a[3], ka);
                subdivideCorners(b[0], b[1], b[2], b[3], kb);
                bool stepped = false;
                for(int x = 0; x < 4; x++) {
                    for(int y = 0; y < 4; y++) {
                        int sh = 0;   // two shared corners = they meet along an edge
                        for(int u = 0; u < 4; u++) {
                            for(int v = 0; v < 4; v++) {
                                if(glm::dot(ka[x][u], kb[y][v]) > 0.999999) { sh++; }
                            }
                        }
                        if(sh < 2) { continue; }
                        compare(t, depth, ka[x], kb[y], cou);
                        if(!stepped) {         // follow one boundary chain down the tree
                            for(int k = 0; k < 4; k++) { a[k] = ka[x][k]; b[k] = kb[y][k]; }
                            stepped = true;
                        }
                    }
                }
                if(!stepped) { break; }
            }
        }
        std::printf("  lift seam (cousins, cross-face): %d shared, %d lifted, worst %.4f m"
                    " (%.4f m among lifted)\n",
                    cou.shared, cou.lifted, cou.worst, cou.worst_lifted);
        std::printf("    worst pair: A r %.1f  B r %.1f  field %.1f  -> lift A %.1f m,"
                    " lift B %.1f m\n",
                    cou.w_ra, cou.w_rb, cou.w_h, cou.w_ra - cou.w_h, cou.w_rb - cou.w_h);
        check(cou.shared > 0, "lift seam: cross-face patches do share vertices");
        check(cou.lifted == 0, "lift: no cross-face vertex carries a lift either");
        check(cou.worst < 1.0, "lift seam: cousins agree on a shared vertex (#1703)");
    }

    // 11d. The leaf-depth law, and the probe that moves it: the cap is a cost policy
    //      now, so measuring a deeper leaf has to be possible without editing the law.
    {
        check(terrainLeafDepth(600.0e3f) == 14, "md law: Kerbin gets the level its own formula says");
        check(terrainLeafDepth(100.0e3f) == 11, "md law: 6x smaller, 3 levels down");
        check(terrainLeafDepth(38.0f) == 8, "md law: an asteroid sits on the floor");
        terrain_depth_override = 16;
        check(terrainLeafDepth(600.0e3f) == 16, "md: --terrain-depth pins the law");
        check(terrainLeafDepthLaw(600.0e3f) == 14,
              "md law: the override moves the cap, never what the law says");
        terrain_depth_override = 0;
        check(terrainLeafDepth(600.0e3f) == 14, "md: and leaving it alone restores it");
        /* One surface: the hull rides the level the leaves cap at. The 12 clamp that used
           to sit here left the ground coarser than the picture and cost the #1688 #1692
           #1693 #1694 family -- docs/terrain-quality.md. */
        check(terrainColliderDepthLaw(600.0e3f) == terrainLeafDepthLaw(600.0e3f),
              "collider law: Kerbin's ground is the level its leaves cap at (#1355)");
        check(terrainColliderDepthLaw(38.0f) == 8, "collider law: the floor is shared with the mesh");
    }

    // 11e. Where the hull lives. The collision rule is one line of math, and both
    //      its failure modes are silent: a level the visual tree never builds, and
    //      a dial that over-reaches. docs/ground-contact.md 2.
    {
        check(terrainColliderDepth(12, 12, 0) == 12,
              "collider law: unset dial ships at the collider law, which the mesh cap no longer sets");
        check(terrainColliderDepth(12, 16, 0) == 12,
              "collider law: --terrain-depth alone does not move the ground (#1576)");
        check(terrainColliderDepth(12, 16, 14) == 14,
              "collider law: a dial sets the level below a deeper cap");
        check(terrainColliderDepth(12, 12, 16) == 12,
              "collider law: an over-asked dial clamps to the cap, not to no ground");
        check(terrainColliderDepth(12, 10, 0) == 10,
              "collider law: a cap below the law pulls the ground down with it");
    }

    // 11f2. The roughness prefactor (#1580): the map's own local peak-to-peak, so
    //         one authored amplitude can stop being a lie across a 0..2700 m world.
    {
        Surface s;
        s.relief_rough_ref = 1000.0f;
        s.relief_rough_floor = 0.15f;
        s.relief_rough_cap = 3.0f;
        check(terrainRoughScale(500.0f, s) == 0.5f,
              "rough law: proportional in the middle");
        check(terrainRoughScale(0.0f, s) == 0.15f,
              "rough law: the floor keeps some detail on flat map");
        check(terrainRoughScale(9000.0f, s) == 3.0f,
              "rough law: the cap bounds it where the map is savage");
        s.relief_rough_ref = 0.0f;
        check(terrainRoughScale(500.0f, s) == 1.0f,
              "rough law: ref 0 is the shipped constant, untouched");

        // The field itself, on a map with one spike: the window is square in TEXELS
        // and wraps longitude, so the spike must show up 2 texels away in every
        // direction and across the seam, but not 3.
        Heightmap hm;
        hm.w = 8;
        hm.h = 8;
        hm.m.assign((size_t)hm.w * hm.h, 0);
        hm.m[(size_t)4 * hm.w + 1] = 500;      // row 4, just off the seam column
        hm.buildRoughness();
        check(hm.hasRoughness(), "rough field: built");
        check(hm.roughPercentile(true, 1.0) == 500.0f,
              "rough field: the peak-to-peak is the spike");
        const glm::vec3 east(1.0f, 0.0f, 0.0f);    // lon 0, lat 0 -> col 0, row 4
        const float at_seam = hm.sampleRough(east);
        check(at_seam > 0.0f, "rough field: the window wraps the antimeridian");
        const glm::vec3 far = glm::normalize(
            glm::vec3(std::cos(3.0f * 2.0f * std::numbers::pi / (float)hm.w), 0.0f,
                      std::sin(3.0f * 2.0f * std::numbers::pi / (float)hm.w)));
        check(hm.sampleRough(far) == 0.0f,
              "rough field: three texels off, the spike is out of the window");
    }

    // 11f. The authored-site exemption on its own (#1579): it is the only thing
    //      between a near-field band and a runway, and until now nothing pinned
    //      its shape -- the survey is the only caller, and it never runs here.
    {
        const double R = 600.0e3;
        Surface s;
        s.relief_site_margin = 3000.0f;
        const glm::vec3 q(1.0f, 0.0f, 0.0f);        // the site's deck direction
        s.relief_sites.push_back(ReliefSite{q, 800.0f});
        check(terrainSiteMask(glm::vec3(0.0f, 1.0f, 0.0f), s, R) == 1.0f,
              "site mask: past the margin the relief stands full");
        check(terrainSiteMask(q, s, R) == 0.0f,
              "site mask: inside the core the ground stays flat");
        // Halfway up the ramp by CHORD, which is what terrainSiteMask measures; a
        // rotation angle would need the 2*sin(theta/2) conversion it skips.
        const double outer = s.relief_site_margin / R, core = 800.0 / R;
        const double want = core + 0.5 * (outer - core);
        const double th = 2.0 * std::asin(want / 2.0);
        const glm::vec3 mid((float)std::cos(th), (float)std::sin(th), 0.0f);
        const float m = terrainSiteMask(mid, s, R);
        check(m > 0.49f && m < 0.51f, "site mask: the ramp reads half at its middle");
        s.relief_sites.clear();
        check(terrainSiteMask(q, s, R) == 1.0f,
              "site mask: a margin with no sites exempts nothing");
    }

    // 11g. The near-field band's ceiling is how far the map stands above the datum
    //      (#1566). Uncapped, a 400 m band over an 18 m texel puts most of the ground
    //      under the sea, and a Flat sea clamps that into a bathtub.
    {
        Surface s;
        s.micro_amplitude = 400.0f;
        check(terrainMicroAmp(s, 3000.0f) == 400.0f,
              "base level: tall land gets the band whole");
        check(terrainMicroAmp(s, 19.0f) == 19.0f,
              "base level: low land gets its own height, not the band's");
        check(terrainMicroAmp(s, 0.0f) == 0.0f,
              "base level: at the datum there is no land, and no shelf to lift (#1581)");
        check(terrainMicroAmp(s, -4000.0f) == 0.0f,
              "base level: no band under the sea floor");
        s.sea_level = 800.0f;
        check(terrainMicroAmp(s, 900.0f) == 100.0f,
              "base level: measured from the datum, not from zero");

        TerrainParams t = kerbin();
        t.radius = 6000.0e3f;
        auto hm = std::make_shared<Heightmap>();
        hm->w = 16;
        hm->h = 8;
        hm->m.assign((size_t)hm->w * hm->h, 18);   // a 80 km texel standing 18 m
        hm->recomputeRange();
        hm->buildRoughness();                      // a plain: rough 0 -> the floor applies
        t.surface.heightmap = hm;
        t.surface.has_sea = true;
        t.surface.ocean_mode = OceanMode::Flat;
        t.surface.detail_amplitude = 0.0f;
        t.surface.octaves = 9;
        t.surface.micro_amplitude = 400.0f;
        t.surface.micro_octaves = 6;
        t.surface.relief_rough_ref = 300.0f;
        float lo = 1e30f, hi = -1e30f;
        for(int i = 0; i < 400; i++) {
            const double z = 1.0 - 2.0 * (i + 0.5) / 400.0;
            const double r = std::sqrt(std::max(0.0, 1.0 - z * z));
            const double phi = i * 2.39996323;     // golden angle, so no lon/lat fold
            const glm::vec3 p((float)(r * std::cos(phi)), (float)z,
                              (float)(r * std::sin(phi)));
            const float h = terrainHeight(p, t) - t.seaLevelRadius();
            lo = std::min(lo, h);
            hi = std::max(hi, h);
        }
        // Uncapped, the floor sits AT the datum (the clamp, not the law) and the ceiling
        // near 78 m. Capped, an 18 m texel holds 15..21 m: relief it can keep.
        check(lo > 5.0f && hi < 40.0f,
              "base level: field floor and ceiling come from the land, not the band");
    }
    // 11h. The two bands SHARE one ceiling, and capping each term separately still
    //      crosses it when both dip at once: the Flat-sea clamp then pinned 14.58% of
    //      Earth's land samples AT the datum, four airfields among them (#1601, #1602).
    {
        Surface s;
        s.has_sea = true;
        check(terrainBandHead(s, 9.0f) == 9.0f,
              "band head: a 9 m texel owns 9 m, not the band's 250");
        check(terrainBandHead(s, -31.0f) == 0.0f,
              "band head: the sea floor owns nothing to lift it through the sea");
        s.sea_level = 500.0f;
        check(terrainBandHead(s, 620.0f) == 120.0f,
              "band head: measured from the datum, not from zero");
        /* One headroom expression, spelled once (#1610): the band's ceiling is the shared
           head with the part's own amplitude on top. Re-split the two and this grid goes
           red instead of the law drifting between the copies. */
        s.micro_amplitude = 400.0f;
        for(const float h : {-4000.0f, -31.0f, 0.0f, 9.0f, 620.0f, 3000.0f}) {
            check(terrainMicroAmp(s, h) == std::min(s.micro_amplitude, terrainBandHead(s, h)),
                  "band head: both near-field terms spend the same headroom at every h");
        }
        s.has_sea = false;
        /* The one body of the fork (#1617): with no sea the band is unbounded and the
           micro term is not. Pin the difference so it is a documented fork, not an
           unvisited one -- unbounded micro there means ground nothing can clamp. */
        for(const float h : {-31.0f, 3000.0f}) {
            check(terrainBandHead(s, h) == FLT_MAX,
                  "band head: a world with no sea has no datum to cross");
            check(terrainMicroAmp(s, h) == std::min(s.micro_amplitude,
                                                    std::max(0.0f, h - s.sea_level)),
                  "band head: the no-sea fork bounds the band only, not the micro term");
        }
    }
    {
        TerrainParams t = kerbin();
        t.radius = 6000.0e3f;
        auto hm = std::make_shared<Heightmap>();
        hm->w = 16;
        hm->h = 8;
        hm->m.assign((size_t)hm->w * hm->h, 9);    // an 80 km texel standing 9 m
        hm->recomputeRange();
        hm->buildRoughness();
        t.surface.heightmap = hm;
        t.surface.has_sea = true;
        t.surface.ocean_mode = OceanMode::Flat;
        t.surface.octaves = 9;
        t.surface.detail_amplitude = 250.0f;       // Earth's residual
        t.surface.micro_amplitude = 400.0f;
        t.surface.micro_octaves = 6;
        t.surface.relief_rough_ref = 300.0f;
        float lo = 1e30f, hi = -1e30f;
        for(int i = 0; i < 400; i++) {
            const double z = 1.0 - 2.0 * (i + 0.5) / 400.0;
            const double r = std::sqrt(std::max(0.0, 1.0 - z * z));
            const double phi = i * 2.39996323;
            const glm::vec3 p((float)(r * std::cos(phi)), (float)z,
                              (float)(r * std::sin(phi)));
            const float h = terrainHeight(p, t) - t.seaLevelRadius();
            lo = std::min(lo, h);
            hi = std::max(hi, h);
        }
        // Shared ceiling: the field cannot leave the map's side of the datum, and a 9 m
        // texel cannot stand more than 9 m above it however loud the bands are.
        check(lo >= 0.0f && hi <= 18.0f + 0.001f,
              "band head: 250 m residual + 400 m band cannot cross a 9 m texel's datum");
    }
    // 11i. An authored place stands above the sea where a coarse cell cannot say so:
    //      the datum ceiling (#1602) took heathrow, schiphol, jfk and changi under
    //      water, because their map texels read exactly AT the datum.
    {
        TerrainParams t = kerbin();
        t.radius = 6000.0e3f;
        auto hm = std::make_shared<Heightmap>();
        hm->w = 16;
        hm->h = 8;
        hm->m.assign((size_t)hm->w * hm->h, 0);    // the cell is at the datum
        hm->recomputeRange();
        hm->buildRoughness();
        t.surface.heightmap = hm;
        t.surface.has_sea = true;
        t.surface.ocean_mode = OceanMode::Flat;
        t.surface.octaves = 9;
        t.surface.detail_amplitude = 0.0f;   // the floor alone, so this block fails on
        t.surface.micro_amplitude = 0.0f;    // the floor and not on the band law
        t.surface.micro_octaves = 6;
        t.surface.relief_site_margin = 3000.0f;
        const glm::vec3 site = glm::normalize(glm::vec3(1.0f, 0.1f, 0.0f));
        t.surface.relief_sites.push_back(ReliefSite{site, 1300.0f});
        const glm::vec3 away = glm::normalize(glm::vec3(-1.0f, 0.1f, 0.0f));
        t.surface.relief_site_floor = 15.0f;
        const float on = terrainHeight(site, t) - t.seaLevelRadius();
        const float off = terrainHeight(away, t) - t.seaLevelRadius();
        check(on >= 15.0f - 0.01f, "site floor: the deck stands its 15 m up");
        check(off < 15.0f, "site floor: nothing far from an authored site gets one");
        t.surface.relief_site_floor = 0.0f;
        check(terrainHeight(site, t) - t.seaLevelRadius() < 0.01f,
              "site floor: 0 leaves the map to decide alone");
    }

    // 12. The LOD's camera position must be in BODY-FIXED axes: `transform`
    //     carries the body's spin, so subtracting only its translation measures
    //     distance to a phantom camera rotated away by the spin (up to 2*|p|).
    {
        // The local body seen from an INERTIAL render frame (any ship above
        // the rotating frame's SOI): transform is the pure spin, no
        // translation. Camera 100 km ASL over a 600 km body, spun 37 deg
        // about Y and tilted 11 deg about X -- the shape render.cpp builds.
        const glm::dmat4 T =
            glm::rotate(glm::dmat4(1.0), glm::radians(37.0), glm::dvec3(0, 1, 0))
            * glm::rotate(glm::dmat4(1.0), glm::radians(11.0), glm::dvec3(1, 0, 0));
        const glm::dvec3 cam_rf = 700000.0 * glm::normalize(glm::dvec3(1.0, 0.05, 0.05));
        const glm::dvec3 p_bf = 600000.0 * glm::normalize(glm::dvec3(0.98, 0.15, 0.1));
        const glm::dvec3 cam_bf = cameraInBodyFrame(T, cam_rf);
        // Round trip: the body-frame camera maps back to the render-frame one.
        const glm::dvec3 back = glm::dmat3(T) * cam_bf + glm::dvec3(T[3]);
        check(glm::length(back - cam_rf) < 1e-6, "lod frame: body-frame camera round trips");
        // The invariant the LOD needs: a patch centroid at p_bf is DRAWN at
        // R*p_bf, so the distance the LOD uses must equal the distance to
        // where the patch actually is on screen.
        const double want = glm::length(cam_rf - (glm::dmat3(T) * p_bf + glm::dvec3(T[3])));
        const double got = glm::length(cam_bf - p_bf);
        check(std::fabs(got - want) < 1e-6, "lod frame: distance matches the drawn patch");
        // ...which the translation-only form gets wrong by hundreds of km
        // here (it would read 124 km instead of 378 km): the detail lands at
        // the wrong longitude and the ground under the camera stays coarse.
        // This is the assertion that pins the bug the fix is for.
        const double stale = glm::length((cam_rf - glm::dvec3(T[3])) - p_bf);
        check(std::fabs(stale - want) > 100000.0,
              "lod frame: translation-only (the old code) is 100s of km wrong");
        // A body that is also OFFSET in the render frame (every non-local
        // body): the same invariant, translation and spin together.
        const glm::dmat4 T2 = glm::translate(glm::dvec3(3.0e7, -1.2e7, 4.5e7)) * T;
        const glm::dvec3 cam2(3.01e7, -1.19e7, 4.51e7);
        const glm::dvec3 cb2 = cameraInBodyFrame(T2, cam2);
        const double want2 = glm::length(cam2 - (glm::dmat3(T2) * p_bf + glm::dvec3(T2[3])));
        check(std::fabs(glm::length(cb2 - p_bf) - want2) < 1e-6,
              "lod frame: offset + spinning body round trips too");
        // Identity rotation (a landed ship: its render frame IS the body's
        // spin frame) must reduce to the plain translation subtract.
        const glm::dmat4 Ti = glm::translate(glm::dvec3(1.0, 2.0, 3.0));
        check(glm::length(cameraInBodyFrame(Ti, cam_rf) - (cam_rf - glm::dvec3(1.0, 2.0, 3.0))) < 1e-9,
              "lod frame: identity spin reduces to subtracting the position");
    }

    // 13. Biome classification.
    //     biomeFromAltitude takes altitude ABOVE SEA LEVEL [m], latk and the body's
    //     Surface: <= 0 with a sea is Ocean; the solid biomes cut at the
    //     measured percentiles biome_mid_m / biome_high_m, and a latitude ramp
    //     names (#1607); unmeasured (0) is all lowland; banded is None.
    {
        Surface oceanic = kerbin().surface;
        oceanic.has_sea = true;
        oceanic.biome_mid_m = 1250.0f;   // what a walk of this field would say
        oceanic.biome_high_m = 2000.0f;
        Surface dry = oceanic;
        dry.has_sea = false;                  // a basin is land, not sea
        Surface unmeasured = dry;             // pre-AttachRoot (Surface's default)
        unmeasured.biome_mid_m = unmeasured.biome_high_m = 0.0f;
        Surface banded = dry;
        banded.bands = true;                  // a gas giant

        check(biomeFromAltitude(-50.0, 0.0f, oceanic) == Biome::Ocean, "biome: below sea is ocean");
        check(biomeFromAltitude(0.0, 0.0f, oceanic) == Biome::Ocean, "biome: at sea level is ocean");
        check(biomeFromAltitude(0.0, 0.0f, dry) == Biome::Lowland, "biome: dry body at sea level is lowland");
        check(biomeFromAltitude(-50.0, 0.0f, dry) == Biome::Lowland, "biome: dry body's basin is lowland");

        check(biomeFromAltitude(0.1, 0.0f, oceanic) == Biome::Lowland,
              "biome: just above sea level is lowland");
        check(biomeFromAltitude(1250.0 - 1.0, 0.0f, oceanic) == Biome::Lowland,
              "biome: just under the mid cut is lowland");
        check(biomeFromAltitude(1250.0, 0.0f, oceanic) == Biome::Midlands,
              "biome: at the mid cut is midlands");
        check(biomeFromAltitude(2000.0 - 1.0, 0.0f, oceanic) == Biome::Midlands,
              "biome: just under the high cut is midlands");
        check(biomeFromAltitude(2000.0, 0.0f, oceanic) == Biome::Mountain,
              "biome: at the high cut is mountain");
        check(biomeFromAltitude(9000.0, 0.0f, oceanic) == Biome::Mountain,
              "biome: above the range is still mountain");

        // The cuts are the land's, not the ceiling's: two bodies with the same
        // max_height classify one height two ways, which 0.5/0.8 of max_height
        // cannot express (#1607).
        Surface jagged = oceanic;
        jagged.max_height = 7278.0f;      // Earth's measured ceiling
        jagged.biome_mid_m = 1750.0f;     // p75 of its land
        jagged.biome_high_m = 3400.0f;    // p95 of its land
        Surface plateau = jagged;
        plateau.biome_mid_m = 3000.0f;
        plateau.biome_high_m = 5000.0f;
        check(biomeFromAltitude(2500.0, 0.0f, jagged) == Biome::Midlands,
              "biome: a cut is the land's percentile, not a share of max_height");
        check(biomeFromAltitude(2500.0, 0.0f, plateau) == Biome::Lowland,
              "biome: the same ceiling with higher cuts answers lowland");

        // The third argument is latk = |sin(geographic lat)|, the key the ground
        // colour already ramps on; where that ramp exists it NAMES the ground too
        // (#1607). Stops below are Earth's authored ramp, in coarse form.
        Surface ramped = oceanic;
        ramped.palette_lat_w = 0.8f;
        ramped.palette_lat.push_back(PaletteStop{0.0f, glm::vec3(0.13f, 0.34f, 0.13f)});
        ramped.palette_lat.push_back(PaletteStop{0.42f, glm::vec3(0.62f, 0.55f, 0.36f)});
        ramped.palette_lat.push_back(PaletteStop{1.0f, glm::vec3(0.86f, 0.88f, 0.92f)});
        check(climateFromLatk(0.05f, dry) == Biome::None,
              "biome: no latitude ramp, so no climate word at any latitude");
        check(climateFromLatk(0.05f, ramped) == Biome::None, "biome: the ramp's green middle says nothing");
        check(climateFromLatk(0.42f, ramped) == Biome::Desert, "biome: the ramp's tan stop is desert");
        check(climateFromLatk(1.0f, ramped) == Biome::Polar, "biome: the ramp's pale end is polar");
        check(biomeFromAltitude(1500.0, 0.42f, ramped) == Biome::Desert,
              "biome: a dry latitude under the rock ceiling is desert, not midlands");
        check(biomeFromAltitude(2500.0, 0.42f, ramped) == Biome::Mountain,
              "biome: the rock ceiling still owns a dry latitude, as it owns its colour");
        check(biomeFromAltitude(2500.0, 1.0f, ramped) == Biome::Polar,
              "biome: an ice sheet stands above the high cut and is still polar");

        check(biomeFromAltitude(100.0, 0.0f, banded) == Biome::None, "biome: banded body has none");
        // Unmeasured is all lowland. It used to scale off max_height's 1.0f
        // default, so a pre-AttachRoot sample read mountain (#1607).
        check(biomeFromAltitude(100.0, 0.0f, unmeasured) == Biome::Lowland,
              "biome: unmeasured is lowland, not the default max_height's mountain");

        // biomeAt: the same decision on a real height field -- must agree
        // with biomeFromAltitude fed terrainHeight minus the sea-level datum.
        TerrainParams kp = kerbin();
        const double alt = (double)terrainHeight({0.0, 0.0, 1.0}, kp)
                         - kp.seaLevelRadius();
        kp.surface.biome_mid_m = 0.0f;         // so a land sample answers midlands
        kp.surface.biome_high_m = 1.0e9f;      // rather than the all-lowland default
        check(biomeAt({0.0, 0.0, 1.0}, kp) == biomeFromAltitude(alt, 0.0f, kp.surface),
              "biome: biomeAt matches the altitude-based decision");
        TerrainParams banded_body = kp;
        banded_body.surface = banded;
        check(biomeAt({0.0, 0.0, 1.0}, banded_body) == Biome::None,
              "biome: biomeAt sees the banded surface too");

        check(std::string(biomeName(Biome::Ocean)) == "ocean", "biome: name ocean");
        check(std::string(biomeName(Biome::Lowland)) == "lowlands", "biome: name lowlands");
        check(std::string(biomeName(Biome::Midlands)) == "midlands", "biome: name midlands");
        check(std::string(biomeName(Biome::Mountain)) == "mountains", "biome: name mountains");
        check(std::string(biomeName(Biome::Desert)) == "desert", "biome: name desert");
        check(std::string(biomeName(Biome::Polar)) == "polar", "biome: name polar");
        check(std::string(biomeName(Biome::None)) == "none", "biome: name none");
    }

    // 14. The atmosphere top. An authored height wins; without one the top
    //     derives from scale_height * kAtmoScaleHeights (the e^-10 density
    //     altitude), so a body with a drag model still gets a hard edge of
    //     space; a body with neither has no top. (The cutoff airDensity
    //     applies at that altitude is pinned in test_drag.cpp.)
    {
        AtmosphereParams a;
        // A hand-built air sets the runtime density directly; a system FILE authors
        // sea_level_pressure and the loader resolves this from it (#739).
        a.sea_level_density = 1.225;
        a.scale_height = 5500.0;              // an exponential body, height unauthored
        check(a.top() == 5500.0 * kAtmoScaleHeights,
              "atmo: an unauthored height derives scale_height * 10");
        a.height = 70000.0;                   // an authored top (Kerbin's number until #686)
        check(a.top() == 70000.0,
              "atmo: an authored height wins over the derivation");
        AtmosphereParams none;                // no drag model at all
        check(none.top() == 0.0, "atmo: no atmosphere has no top");
    }

    // 15. The ocean mode string (system JSON "surface.ocean"). The shipped
    //     spellings parse; anything else is a data bug, since a typo would
    //     silently swap the renderer.
    {
        check(parseOceanMode("mesh", "Kerbin") == OceanMode::Mesh,
              "ocean: \"mesh\" parses");
        check(parseOceanMode("flat", "Earth") == OceanMode::Flat,
              "ocean: \"flat\" parses");
        bool threw = false;
        try { parseOceanMode("Mesh", "Kerbin"); }   // case matters
        catch(const std::runtime_error &) { threw = true; }
        check(threw, "ocean: an unknown mode is rejected");
        check(std::string(oceanModeName(OceanMode::Mesh)) == "mesh"
              && std::string(oceanModeName(OceanMode::Flat)) == "flat",
              "ocean: mode names round-trip through the parser");
        // The default is the shell: a body that says nothing about its sea
        // keeps waves and reflections (only the big ones opt out).
        check(Surface().ocean_mode == OceanMode::Mesh, "ocean: default is mesh");

        // A flat sea floor still classifies as Ocean. The clamp puts it
        // exactly AT sea level, so biomeAt's `alt <= 0` cut is load-bearing:
        // a `<` there would reclassify a whole planet's ocean as lowland and
        // silently re-key ocean science.
        TerrainParams fl = kerbin();
        fl.surface.has_sea = true;
        fl.surface.sea_level = 800.0f;
        fl.surface.ocean_mode = OceanMode::Flat;
        bool any_sea = false;
        bool biome_ok = true;
        for(const auto &p : dirs) {
            fl.surface.ocean_mode = OceanMode::Mesh;
            const bool below = terrainHeight(p, fl) <= fl.seaLevelRadius();
            fl.surface.ocean_mode = OceanMode::Flat;
            if(!below) continue;
            any_sea = true;
            if(biomeAt(p, fl) != Biome::Ocean) { biome_ok = false; break; }
        }
        check(biome_ok && any_sea, "ocean: a flat sea floor is still ocean");
    }

    // Heightmap (optional authored macro relief). Synthetic HM16 so the
    // tests do not need the GEBCO bake; loadHeightmap is pinned against a
    // file we write here.
    {
        // 4x3 grid, game layout (lon 0 left, north up). Distinct values so
        // a transpose/roll would fail the samples below.
        auto hm = std::make_shared<Heightmap>();
        hm->w = 4;
        hm->h = 3;
        hm->m = {
            10, 20, 30, 40,     // north row
            50, 60, 70, 80,     // equator
            90, 100, 110, 120,  // south row
        };
        hm->recomputeRange();
        check(hm->minMetres() == 10.0f && hm->maxMetres() == 120.0f,
              "heightmap: sample range covers the authored min/max");
        // Directions via equirect.h: lon 0 = +X, lon 90 = -Z, north = +Y.
        // Columns sit at lon 0/90/180/270 (u = 0..3); rows at lat +90/0/-90.
        // Poles have no unique longitude, so pin off-pole cells; Catmull-Rom
        // at lat 45 reads 27.5 / 72.5 with the clamped far tap.
        auto dir_at = [](float lon_deg, float lat_deg) {
            return equirectDir(glm::radians(lon_deg), glm::radians(lat_deg));
        };
        check(std::fabs(hm->sample(dir_at(0, 45)) - 27.5f) < 0.5f,
              "heightmap: lon 0 lat 45 mixes north/equator (10,50)");
        check(std::fabs(hm->sample(dir_at(0, 0)) - 50.0f) < 0.5f,
              "heightmap: lon 0 equator = column 0");
        check(std::fabs(hm->sample(dir_at(90, 0)) - 60.0f) < 0.5f,
              "heightmap: lon 90 equator = column 1");
        check(std::fabs(hm->sample(dir_at(180, 0)) - 70.0f) < 0.5f,
              "heightmap: lon 180 equator = column 2");
        check(std::fabs(hm->sample(dir_at(270, 0)) - 80.0f) < 0.5f,
              "heightmap: lon 270 equator = column 3");
        check(std::fabs(hm->sample(dir_at(0, -45)) - 72.5f) < 0.5f,
              "heightmap: lon 0 lat -45 mixes equator/south (50,90)");
        // Continuity across the prime-meridian column wrap (lon near 360).
        const float a = hm->sample(dir_at(359.0f, 0.0f));
        const float b = hm->sample(dir_at(1.0f, 0.0f));
        check(std::fabs(a - b) < 20.0f, "heightmap: u wraps without a seam jump");

        // Composition: heightmap is the base, detail_amplitude adds noise.
        TerrainParams t = kerbin();
        t.radius = 6000000.0f;
        t.surface.heightmap = hm;
        t.surface.detail_amplitude = 0.0f;
        t.surface.octaves = 9;
        const glm::vec3 p = glm::normalize(glm::vec3(0, 0.2f, 1));
        const float h0 = terrainHeight(p, t);
        check(std::fabs(h0 - (t.radius + hm->sample(p))) < 1.0f,
              "heightmap: detail 0 => terrainHeight is map metres");
        t.surface.detail_amplitude = 200.0f;
        const float h1 = terrainHeight(p, t);
        check(std::isfinite(h1) && std::fabs(h1 - h0) > 1.0f,
              "heightmap: fine noise residual is added on top");
        // Residual scales with detail_amplitude (not surface.amplitude).
        {
            const glm::vec3 q = (t.surface.seed_rot * p) * t.surface.frequency
                              + terrain_noise_off;
            const float expect = terrainFbmOctaves(q, 2, t.surface.octaves,
                                                   t.surface.persistence,
                                                   1e30f) * 200.0f;
            check(std::fabs((h1 - h0) - expect) < 1.0f,
                  "heightmap: residual is detail_amplitude * FBM");
        }
        // amplitude is ignored on a heightmap body (no continents FBM scale).
        t.surface.detail_amplitude = 0.0f;
        t.surface.amplitude = 25000.0f;
        check(std::fabs(terrainHeight(p, t) - (t.radius + hm->sample(p))) < 1.0f,
              "heightmap: surface.amplitude does not scale the map");

        // Flat sea clamps the map's negative floor (bathymetry ready for a
        // future Mesh shell, invisible under Flat).
        t.surface.detail_amplitude = 0.0f;
        t.surface.has_sea = true;
        t.surface.sea_level = 0.0f;
        t.surface.ocean_mode = OceanMode::Flat;
        // Force a deep sample: south-east of the synthetic map (~90..120 m).
        // Put sea_level above it instead so the clamp is obvious.
        t.surface.sea_level = 100.0f;
        const glm::vec3 deep = glm::normalize(glm::vec3(0, -0.5f, 1));
        check(std::fabs(terrainHeight(deep, t) - (t.radius + 100.0f)) < 1e-3f,
              "heightmap: flat sea clamps below-sea map values");

        // HM16 round-trip through the loader.
        {
            const char *path = "tmp/test_hm16.i16";
            std::FILE *f = std::fopen(path, "wb");
            check(f != nullptr, "heightmap: can write a temp HM16");
            if(f) {
                std::fwrite("HM16", 1, 4, f);
                const uint32_t hdr[3] = { 4, 3, 1 };
                std::fwrite(hdr, 4, 3, f);
                for(int16_t v : hm->m) { std::fwrite(&v, 2, 1, f); }
                std::fclose(f);
                bool ok = false;
                try {
                    auto loaded = loadHeightmap(path);
                    ok = loaded && loaded->w == 4 && loaded->h == 3
                         && loaded->m == hm->m;
                } catch(const std::exception &) { ok = false; }
                check(ok, "heightmap: HM16 load round-trips");
            }
            bool threw = false;
            try { loadHeightmap("tmp/does_not_exist_hm16.i16"); }
            catch(const std::runtime_error &) { threw = true; }
            check(threw, "heightmap: a missing file is an error, not a fallback");

            // Loader corruption: bad magic, unknown format, bad size,
            // truncated samples. Each must throw (never silently fallback).
            auto write_raw = [](const char *path, const void *data, size_t n) {
                std::FILE *f = std::fopen(path, "wb");
                if(!f) { return false; }
                std::fwrite(data, 1, n, f);
                std::fclose(f);
                return true;
            };
            auto expect_throw = [&](const char *path, const char *what) {
                bool t = false;
                try { loadHeightmap(path); }
                catch(const std::runtime_error &) { t = true; }
                check(t, what);
            };
            {
                const char bad_magic[16] = { 'X','M','1','6', 4,0,0,0,
                                             3,0,0,0, 1,0,0,0 };
                write_raw("tmp/test_hm16_badmagic.i16", bad_magic, 16);
                expect_throw("tmp/test_hm16_badmagic.i16",
                             "heightmap: bad magic is rejected");
            }
            {
                unsigned char buf[16 + 4 * 3 * 2] = { 0 };
                std::memcpy(buf, "HM16", 4);
                buf[4] = 4; buf[8] = 3; buf[12] = 2;   // format 2
                write_raw("tmp/test_hm16_badfmt.i16", buf, sizeof buf);
                expect_throw("tmp/test_hm16_badfmt.i16",
                             "heightmap: unknown format is rejected");
            }
            {
                unsigned char buf[16] = { 0 };
                std::memcpy(buf, "HM16", 4);
                buf[4] = 1; buf[8] = 1; buf[12] = 1;   // 1x1: too small
                write_raw("tmp/test_hm16_badsize.i16", buf, 16);
                expect_throw("tmp/test_hm16_badsize.i16",
                             "heightmap: bad size is rejected");
            }
            {
                unsigned char buf[16 + 4] = { 0 };   // 4x3 needs 24 sample bytes
                std::memcpy(buf, "HM16", 4);
                buf[4] = 4; buf[8] = 3; buf[12] = 1;
                write_raw("tmp/test_hm16_trunc.i16", buf, sizeof buf);
                expect_throw("tmp/test_hm16_trunc.i16",
                             "heightmap: truncated samples are rejected");
            }
        }
    }

    /* THE HEIGHT NUMBERS, pinned to the float. The relief is one law that the mesh,
       the collision shape, the biome bands and the surface map all read, and it is
       built from two FBM ranges that OVERLAP on octaves 2..5 (continents [0,6),
       mountains [2,octaves)). The shared-octave sampler in terragen.h replaced a
       spelling that evaluated those octaves twice; it is bit-identical, and these
       literals are what it answered BEFORE that change (captured from the pre-sharing
       header at -O2 -march=x86-64-v2 and printed at 9 digits, which round-trips a
       float). A rewrite that moves a decimal here redraws every world in the game, so
       that has to be a decision and not a refactor artefact.
       Compared to within 8 ulp rather than to the bit: the last one or two bits move
       legally with the instruction set (a -march=x86-64-v3 build contracts the multiply
       and add into an FMA and 30 of these 36 shift by 1-2 ulp), while a change to the
       octave weighting moves them by PERCENT. */
    auto nearRelief = [](float got, double want, const char *what) {
        const float w = (float)want;
        const float tol = 8.0f * std::numeric_limits<float>::epsilon()
                        * (w != 0.0f ? std::fabs(w) : 1.0f);
        /* A bit-exact pin the reader cannot re-measure is a pin they will delete, so
           say what the generator answers now and by how many ulp. */
        if(std::fabs(got - w) > tol) {
            printf("  %s: answers %.9g, pinned %.9g (%.1f ulp)\n", what, (double)got,
                   want, std::fabs(got - w) / tol * 8.0);
        }
        check(std::fabs(got - w) <= tol, what);
    };
    {
        Surface s;
        s.octaves = 9;
        s.frequency = 3.0f;
        s.persistence = 0.5f;
        s.amplitude = 2500.0f;
        s.seed_rot = glm::mat3(1.0f);
        TerrainParams t;
        t.surface = s;
        t.radius = 200000.0f;

        const std::array<glm::vec3, 6> d = {{
            glm::vec3(0.0f, 1.0f, 0.0f),
            glm::vec3(1.0f, 0.0f, 0.0f),
            glm::vec3(0.60f, 0.35f, -0.72f),
            glm::vec3(-0.45f, -0.80f, 0.40f),
            glm::vec3(0.11f, -0.99f, 0.05f),
            glm::vec3(0.95f, 0.02f, 0.31f),
        }};
        // fade 1000 = no band limit (a root patch), then three band-limited fades:
        // mid-detail, at the mountain cut-off, and below it. The fades are the part a
        // rewrite gets wrong, because `fade` decides where each range STOPS as well as
        // how hard it pulls.
        // Re-pinned 2026-12-20 off the terrain look run (bed06f35..b1930a8d, #1647): four of
        // the six sample directions moved 14-25%, the two that read negative did not move at all.
        const std::array<double, 6> full = {{ -230.037506, 134.949463, 825.697266,
                                              39.7058792, -179.608185, 121.431404 }};
        const std::array<double, 6> f328 = {{ -257.493835, 227.384399, 721.430054,
                                              27.9478264, -217.666092, 167.959641 }};
        const std::array<double, 6> f150 = {{ -306.587555, 74.7819366, 149.22995,
                                              101.799744, -346.076019, 75.8430557 }};
        const std::array<double, 6> f040 = {{ -164.581085, 42.6886635, 34.7242851,
                                              122.95089, -240.751389, 59.9923668 }};
        for(size_t i = 0; i < d.size(); i++) {
            nearRelief(terrainRelief(d[i], t, 1000.0f), full[i],
                       "relief pin: octaves 9 at full detail");
            nearRelief(terrainRelief(d[i], t, 3.28f), f328[i],
                       "relief pin: octaves 9 band-limited at fade 3.28");
            nearRelief(terrainRelief(d[i], t, 1.5f), f150[i],
                       "relief pin: octaves 9 band-limited at fade 1.5 (mountains off)");
            nearRelief(terrainRelief(d[i], t, 0.4f), f040[i],
                       "relief pin: octaves 9 band-limited at fade 0.4 (one octave)");
        }
        // Two more octave counts, so a change that only moves the overlap range
        // (octaves <= 6 has no mountain range at all) cannot slip through. o6 moved
        // with the same terrain run as full/f328; o2 did not.
        Surface s6 = s; s6.octaves = 6;
        TerrainParams t6; t6.surface = s6; t6.radius = 600000.0f;
        const std::array<double, 6> o6 = {{ -234.058319, 127.778694, 827.610352,
                                            45.4279938, -166.757629, 118.897667 }};
        Surface s2 = s; s2.octaves = 2;
        TerrainParams t2; t2.surface = s2; t2.radius = 60000.0f;
        const std::array<double, 6> o2 = {{ -338.873322, 78.4160995, 240.586075,
                                            -1.31865907, -290.89975, 51.6988182 }};
        for(size_t i = 0; i < d.size(); i++) {
            nearRelief(terrainRelief(d[i], t6, 1000.0f), o6[i],
                       "relief pin: octaves 6 (continents only)");
            nearRelief(terrainRelief(d[i], t2, 1000.0f), o2[i],
                       "relief pin: octaves 2 (no mountain term)");
        }
    }

    /* Surface::authoredPeak(): the peak the two load-time warnings read (a cloud deck
       under its own relief, a sea datum above it) and a mapped body's max_height. An
       authored map peaks at its own highest metre plus the residual the generator adds,
       NOT at surface.amplitude -- terragen.h:terrainRelief returns the map's metres and
       never scales them by amplitude, so Earth's authored 8 km amplitude is a height that
       world does not have (its map stops at 6.3 km). A warning that quoted the amplitude
       would hide a deck under mountains that are not there. */
    {
        Surface s;
        s.amplitude = 8000.0f;
        check(s.authoredPeak() == 8000.0f,
              "a procedural surface peaks at its amplitude");
        auto hm = std::make_shared<Heightmap>();
        hm->w = 3;
        hm->h = 2;
        hm->m = { 100, -40, 5000, 20, -30, 7 };
        hm->recomputeRange();
        Surface ms;
        ms.amplitude = 8000.0f;
        ms.heightmap = hm;
        ms.detail_amplitude = 250.0f;
        check(ms.authoredPeak() == 5250.0f,
              "a mapped surface peaks at its map + residual, not its amplitude");
        ms.detail_amplitude = -10.0f;   // nonsense; it must not lower the peak
        check(ms.authoredPeak() == 5000.0f,
              "a negative residual cannot lower the authored peak");
        /* A banded gas giant has no ground at all: terrainHeightFade answers the datum
           sphere and BuildRootGeoms sizes its shells from 0 m, so a peak here would be a
           mountain the world cannot have -- and a deck a few km down gets warned about as
           sitting under it. */
        Surface bs;
        bs.amplitude = 2500.0f;
        bs.bands = true;
        check(bs.authoredPeak() == 0.0f,
              "a banded gas giant has no peak to hide a deck under");
    }

    /* shadowChord() (#1482): the shadow march's sphere test, its chord and its sample
       count, pinned outside the body draw that owns them. Every degenerate answer fails
       LIT, and the R the caller passes is what decides them. */
    {
        const double R = 600000.0;
        check(!shadowChord(glm::dvec3(0.0, 601000.0, 0.0),
                           glm::dvec3(0.0, 1.0, 0.0), R).march,
              "a star at the point's own zenith marches nothing");
        check(!shadowChord(glm::dvec3(0.0, 700000.0, 0.0),
                           glm::dvec3(1.0, 0.0, 0.0), R).march,
              "a ray clear of the sphere marches nothing");
        ShadowChord thru = shadowChord(glm::dvec3(0.0, 601000.0, 0.0),
                                       glm::dvec3(0.0, -1.0, 0.0), R);
        check(thru.march && thru.steps == 128, "a 1.2 Mm chord caps at 128 samples");
        check(thru.dt == 1200000.0 / 128.0, "dt spans the chord exactly");
        check(shadowChord(glm::dvec3(0.0, 10.0, 0.0),
                          glm::normalize(glm::dvec3(1.0, -0.05, 0.0)), 10.0).steps == 8,
              "a short chord still takes its 8 samples");
        ShadowChord ctr = shadowChord(glm::dvec3(0.0), glm::dvec3(0.0, 1.0, 0.0), R);
        check(ctr.march && ctr.t0 == 0.0, "inside the sphere the chord starts at the point");
        const double nan = std::numeric_limits<double>::quiet_NaN();
        check(!shadowChord(glm::dvec3(0.0, 601000.0, 0.0),
                           glm::dvec3(nan, nan, nan), R).march,
              "a NaN sun direction marches nothing (#1480)");
        check(!shadowChord(glm::dvec3(nan, nan, nan),
                           glm::dvec3(0.0, -1.0, 0.0), R).march,
              "a NaN point marches nothing (#1480)");
        /* One grazing ray, two spheres: the 1.0 default a deferred body answers before
           BuildRootGeoms lands rejects it, its authored peak marches it. That is a pad
           reading sunlit through a mountain (#1478) -- so the caller asks reliefBound(). */
        const glm::dvec3 d(0.0, 601000.0, 0.0);
        const glm::dvec3 grazing = glm::normalize(glm::dvec3(1.0, 0.001, 0.0));
        check(!shadowChord(d, grazing, 600001.0).march,
              "the 1.0 m default sphere rejects a ray real relief would march");
        ShadowChord relief = shadowChord(d, grazing, 603000.0);
        check(relief.march && relief.steps == 128, "the authored sphere marches that ray");
    }

    /* The octave cap (terragen.h kMaxTerrainOctaves): refused by the loader, and
       truncated here so a hand-built Surface cannot overrun the sampler's octave
       store. Octave ~90 runs at noise scale 2^91, which the float simplex answers with
       NaN, so an unbounded surface.octaves used to load silently and hand that NaN to
       every height, palette stop and collision shape on the body. */
    {
        Surface s;
        s.octaves = 400;
        s.frequency = 3.0f;
        s.persistence = 0.5f;
        s.amplitude = 2500.0f;
        s.seed_rot = glm::mat3(1.0f);
        TerrainParams wild; wild.surface = s; wild.radius = 200000.0f;
        Surface capped = s; capped.octaves = kMaxTerrainOctaves;
        TerrainParams tc; tc.surface = capped; tc.radius = 200000.0f;
        const std::vector<glm::vec3> dirs = sampleDirs();
        for(const glm::vec3 &d : dirs) {
            const float got = terrainRelief(d, wild, 1000.0f);
            check(std::isfinite(got),
                  "a wild octave count still answers a finite height");
            check(got == terrainRelief(d, tc, 1000.0f),
                  "a wild octave count truncates to the cap rather than dropping relief");
        }
        /* The cap also covers a mapped body's residual: that loop walks the same octave
           scales, and it used to read s.octaves straight, so an authored map with a wild
           count answered NaN at every point -- the same failure the loader now refuses,
           reachable from C++ alone. */
        auto hmcap = std::make_shared<Heightmap>();
        hmcap->w = 3;
        hmcap->h = 2;
        hmcap->m = { 100, -40, 5000, 20, -30, 7 };
        hmcap->recomputeRange();
        Surface ms2 = s;
        ms2.heightmap = hmcap;
        ms2.detail_amplitude = 250.0f;
        TerrainParams mwild; mwild.surface = ms2; mwild.radius = 200000.0f;
        Surface mcap = ms2; mcap.octaves = kMaxTerrainOctaves;
        TerrainParams mtc; mtc.surface = mcap; mtc.radius = 200000.0f;
        for(const glm::vec3 &d : dirs) {
            const float got = terrainRelief(d, mwild, 1000.0f);
            check(std::isfinite(got),
                  "a wild octave count cannot NaN a mapped body's height");
            check(got == terrainRelief(d, mtc, 1000.0f),
                  "a mapped body's residual truncates to the cap too");
        }
    }

    /* The sea-mask cull (#1704) reads two brackets off the bake, so the bake owes
       exactly what its vertices carry. The floor bracket is camera-sided: under the
       datum the sea wins its own depth test, so the veto is what keeps land visible. */
    {
        const double R = 6000000.0;   // a body radius, metres
        const bool dry = true;        // the camera is outside the sea sphere
        check(!landMaskMatters(-500.0f, R - 500.0, 1000.0, R, dry),
              "mask cull: a floor under the datum marks nothing");
        check(!landMaskMatters(0.0f, R + 10.0, 1000.0, R, dry),
              "mask cull: aux.y == 0 discards, so there is nothing to mark");
        check(landMaskMatters(0.01f, R + 10.0, 1000.0, R, dry),
              "mask cull: a hair of ASL still marks the coast");
        check(landMaskMatters(3000.0f, R + 1000.0, 1000.0, R, dry),
              "mask cull: one patch of slack is not yet clear of the sphere");
        check(!landMaskMatters(3000.0f, R + 1001.0, 1000.0, R, dry),
              "mask cull: land clear of the sphere needs no veto");
        check(landMaskMatters(3000.0f, R + 1001.0, 1000.0, R, false),
              "mask cull: from the seabed the same land is still worth marking");
        check(!landMaskMatters(-500.0f, R - 500.0, 1000.0, R, false),
              "mask cull: aux.y never rises, so the sea wins fair and square");

        TerrainParams t = kerbin();
        t.surface.has_sea = true;
        t.surface.sea_level = 800.0f;
        t.surface.ocean_mode = OceanMode::Mesh;   // the only mode the veto runs in
        const double sea_r = (double)t.seaLevelRadius();
        const glm::vec3 q1 = glm::normalize(glm::vec3( 1, 1, 1));
        const glm::vec3 q2 = glm::normalize(glm::vec3(-1, 1, 1));
        const glm::vec3 q3 = glm::normalize(glm::vec3(-1,-1, 1));
        const glm::vec3 q4 = glm::normalize(glm::vec3( 1,-1, 1));
        const double w = patchWidthUnit(q1, q2, q3, q4) * (double)t.radius;
        const GridGeom g = buildGridGeom(t, true, 1, q1, q2, q3, q4);
        const int edge = 49 + 2;   // the skirt ring: one cell all round
        double r_lo = DBL_MAX;
        bool aux_src = true;
        for(int i = 1; i < 50; i++) {
            for(int j = 1; j < 50; j++) {
                const TerrVert &v = g.verts[(size_t)j + (size_t)edge * (size_t)i];
                const glm::dvec3 wv = glm::dvec3(v.pos) + g.anchor;
                r_lo = std::min(r_lo, glm::length(wv));
                const double full = terrainHeight(glm::normalize(glm::vec3(wv)), t);
                aux_src = aux_src && std::fabs((double)v.aux.y - (full - sea_r)) < 1.0;
            }
        }
        float aux_all = -FLT_MAX;
        for(const TerrVert &v : g.verts) { aux_all = std::max(aux_all, v.aux.y); }
        check(g.aux_asl_hi == aux_all,
              "mask cull: the aux bracket covers the skirt too (it copies the edge)");
        check(std::fabs(g.height_lo - r_lo) < 1e-6 * t.radius,
              "mask cull: the radius floor is the inner grid's own minimum");
        // width_m is the whole slack because the skirt is the only thing outside the
        // inner grid, and it falls one cell: patch_w * surface_r / (size-1).
        double r_any = DBL_MAX;
        for(const TerrVert &v : g.verts) {
            r_any = std::min(r_any, glm::length(glm::dvec3(v.pos) + g.anchor));
        }
        check(r_any >= g.height_lo - w,
              "mask cull: one patch of slack covers the skirt's drop");
        check(aux_src, "mask cull: aux.y is the full-detail ASL, not the mesh height");
        check(g.aux_asl_hi > 0.0f && g.height_lo < sea_r + w,
              "mask cull: a drowned root patch keeps its veto on aux.y");
        check(!landMaskMatters(g.aux_asl_hi, sea_r + w + 1.0, w, sea_r, dry),
              "mask cull: the same bake clears the reject once the mesh is high and dry");
    }

    if(g_failures == 0) {
        std::printf("test_terrain: all checks passed\n");
        return 0;
    }
    std::printf("test_terrain: %d check(s) failed\n", g_failures);
    return 1;
}

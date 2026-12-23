// terragen.h -- terrain generation as pure math (glm + STL only: no GL, no Bullet,
// no game state), so tests can pin it. The game-side half is terrain.h.
// Relief = amplitude/2.28 * (0.7*continents + 1.4*mask*belt*mountains
//        + 0.18*hills - valleys/glacial carve) + optional craters/volcanoes [m]
// on the UNIT SPHERE; buildGridGeom() band-limits octaves shorter than ~2 cells.

#pragma once

#include <algorithm>
#include <cassert>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/constants.hpp>
#include <glm/gtc/noise.hpp>

#include "atmo.h"       // AtmoLayer: the authored altitude/temperature levels
#include "constants.h"  // kAtmoScaleHeights
#include "equirect.h"   // equirectLonLat / equirectPixel
#include "authored.h"   // the "not authored" sentinels for albedo/temperature/even_share (#726, #729)
#include "groundtemp.h" // the surface swing's law: the surface swing's authored knob (#724 C)

typedef struct {
    float r, g, b;
} COLOUR;

// One stop on a body's land-color ramp: elevation fraction t in [0,1].
// Fields initialized (#230): an unset color is read per vertex.
struct PaletteStop {
    float t = 0.0f;
    glm::vec3 color = glm::vec3(0.0f);
};

/* The fragment shader evaluates the ramp per pixel from uniform arrays; the loader
   refuses a ramp longer than this so a stop cannot be silently dropped. */
inline constexpr int kMaxPaletteStops = 16;

/* [0,1] ramp over authored stops: the colour between its neighbours, and their end
   colour beyond the ends. A linear scan: a body's ramp is a handful of stops. */
inline glm::vec3 paletteAt(const std::vector<PaletteStop> &stops, float t) {
    if (stops.empty()) {
        return glm::vec3(1.0f);
    }
    if (t <= stops.front().t) {
        return stops.front().color;
    }
    if (t >= stops.back().t) {
        return stops.back().color;
    }
    for (size_t i = 1; i < stops.size(); i++) {
        if (t <= stops[i].t) {
            const float f = (t - stops[i-1].t) / (stops[i].t - stops[i-1].t);
            return glm::mix(stops[i-1].color, stops[i].color, f);
        }
    }
    return glm::vec3(1.0f);
}

/* How a body's sea renders (system JSON "surface.ocean"; default "mesh").
   Mesh: true relief everywhere, an opaque shell at sea_level paints the
   water. Flat: the terrain is clamped to sea_level -- scale-proof, for a body
   whose flat faces would otherwise sit below the sea-level sphere. */
enum class OceanMode : unsigned char {
    Mesh,
    Flat,
};

// A switch, not a ternary: a new mode must not silently report "mesh".
inline const char *oceanModeName(OceanMode m) {
    switch(m) {
    case OceanMode::Mesh: return "mesh";
    case OceanMode::Flat: return "flat";
    }
    assert(!"ocean mode has no name");
    return "?";
}

// Throws on an unrecognised value: a typo must not silently swap the renderer.
inline OceanMode parseOceanMode(const std::string &v, const std::string &body) {
    if(v == "mesh") return OceanMode::Mesh;
    if(v == "flat") return OceanMode::Flat;
    throw std::runtime_error("system: '" + body + "': unknown \"ocean\" mode \""
                             + v + "\" (expected \"mesh\" or \"flat\")");
}

/* Per-body atmosphere (optional "surface.atmosphere"), in two independent halves:
   the RENDER half (a Fresnel limb-glow shell) and the PHYSICAL half that src/drag.h
   integrates. A body may have either alone. */
struct AtmosphereParams {
    bool enabled = false;
    glm::vec3 color = glm::vec3(0.3f, 0.5f, 1.0f);  // rim tint (N2/O2 blue)
    float thickness = 0.0f;  // RENDER ONLY: rim band, over the peaks or the deck (#719)
    float power = 3.0f;       // Fresnel falloff (higher = tighter rim)
    float intensity = 1.0f;   // overall alpha scale
    /* Physical half (src/drag.h): rho = sea_level_density * exp(-Z / scale_height)
       above the sea-level datum, Z a geopotential depth (#683), FLAT at or below
       the datum (#245), zero at top(). 0 density = no drag.
       The FILE authors sea_level_pressure; density is RESOLVED from it at load
       (#739), so a warmer datum T0 does not create air (#724). alt is measured
       from the DATUM (radius + surface.sea_level), and relief is SIGNED about
       radius, so sea_level 0 still leaves sea beds under it. */
    double sea_level_pressure = 0.0;  // [Pa] AT THE DATUM -- what the file authors
    double sea_level_density = 0.0;   // kg/m^3 AT THE DATUM, RESOLVED from p0 at load
    double scale_height = 0.0;       // [m]; the density /e-fold altitude
    /* #724 rung D: weight [0,1] of how far the air nearest the ground follows the
       GROUND's temperature; the coupling's weight falls off with the air's own
       thickness. Absent = kFollowUnauthored = no coupling at all.
       NOT the ground model's anchor (that is airDatum_K): an air whose
       temperature feeds its own ground's anchor is a loop, not a model. */
    double air_follow = kFollowUnauthored;
    double height = 0.0;  // hard top [m above sea level]; authored, 0 = top() derives
    /* What the air is made of: a body states the MIX (#630) and the three scalars
       below are what it RESOLVES to (system.cpp via atmo.h:resolveMix). No
       composition authored = atmo.h:dryAirMix. oxidizer_share is the one thing a
       player acts on: drag.h:jetBurnCap bills every air-breathing engine on it.
       molar_mass is kg/mol, NOT g/mol, and the derived temperature is LINEAR in
       it; gamma is cp/cv and only the sound speed uses it. */
    std::vector<MixFraction> composition;
    double molar_mass = kAirMolarMass;   // RESOLVED at load, not authored
    double gamma = kAirGamma;            // RESOLVED at load, not authored
    /* kg of burnable oxidizer per kg of this air [0..1]. RESOLVED at load. */
    double oxidizer_share = dryAirOxidizerShare();

    /* Altitude/temperature LEVELS (#552 A4), "atmosphere.layers": non-empty, they
       REPLACE the one-exponential scale_height profile. Level 0's base_p IS the
       authored sea_level_pressure (#739); every base_p above it is resolved at
       load. A layered body must author `height` -- system.cpp refuses one
       without it. */
    std::vector<AtmoLayer> layers;

    /* How the air MOVES (#688): WindLevel rows of {alt, east, north} [m/s]
       RELATIVE TO THE GROUND, in the local horizontal basis (equirect.h). Absent
       = still air. It enters the flow at ONE call, Vehicle::airRelativeVel.
       NOT the same as CloudParams::drift below, which is a deck creep in PATTERN
       units and never sampled from this table (#714). */
    std::vector<WindLevel> wind;
    bool has_wind() const { return !wind.empty(); }

    /* WHERE those rows came from (#775). Empty = authored. "rhines" = the author
       gave a vertical COLUMN and the loader expanded it into latitude bands from
       the body's spin -- the dossier must not echo a generated belt as if a
       spacecraft measured it. */
    std::string wind_gen_law;
    int wind_gen_bands = 0;
    double wind_gen_ro = 0.0;
    double wind_gen_jet_deg = 0.0;
    /* Belts per hemisphere the Rhines scale ASKED for, before the 64-row budget.
       When it exceeds what was delivered, the atlas must not blame the spin for
       the count the player is looking at (#775). */
    int wind_gen_asked = 0;

    /* "Is there a PHYSICAL atmosphere here?" -- one place for the aero pass, the
       rails gate and the readout, so they cannot answer differently. A render rim
       alone does not count. */
    bool physical() const {
        return sea_level_density > 0.0
            && (scale_height > 0.0 || !layers.empty());
    }

    /* Authored height, else scale_height * kAtmoScaleHeights. One home so drag and
       "is this in space?" cannot disagree. */
    double top() const {
        if(height > 0.0) { return height; }
        return scale_height > 0.0 ? scale_height * kAtmoScaleHeights : 0.0;
    }
};

/* Per-body cloud deck (optional "surface.clouds"): one shell at `height` metres
   above the SEA-LEVEL datum -- the same axis the air profile, the wind rows and
   the air top are authored on (#719). Coverage is a seeded FBM (cloudCover),
   baked at load into an equirectangular map the shader fetches. */
struct CloudParams {
    bool enabled = false;
    float height = 2500.0f;   // [m] above the sea-level datum (NOT above the peaks)
    glm::vec3 color = glm::vec3(1.0f, 1.0f, 1.0f);  // cloud tint (white)
    float coverage = 0.6f;    // 0..1: how much of the deck is cloudy
    float freq = 10.0f;       // pattern scale (unit-sphere noise coords)
    float drift = 0.0f;       // [pattern units/s] wind: pattern creep vs ground
};

/* The coverage deck's bake size (#825): the finest cover the deck can ever show --
   --cloud-mesh changes the shell's tessellation, never this. It sits next to the
   params because equirect.h's tables and tests/test_surfmap.cpp speak this grid. */
inline constexpr int kCloudBakeW = 2048, kCloudBakeH = 1024;

/* One ring band ("surface.rings"): a flat annulus in the equatorial plane.
   inner/outer [m] from the body centre; thickness [m] is visual-only. */
struct RingParams {
    std::string name;
    double inner = 0.0;    // [m] from body centre
    double outer = 0.0;    // [m] from body centre
    double thickness = 0.0;// [m] band width
    float albedo = 0.5f;   // band brightness
    float opacity = 0.8f;  // 0..1 band transparency
};

// Catmull-Rom cubic weights for taps at -1, 0, 1, 2 and fractional t in [0,1].
inline void terrainCubicWeights(float t, float w[4]) {
    const float t2 = t * t, t3 = t2 * t;
    w[0] = 0.5f * (-t + 2.0f * t2 - t3);
    w[1] = 0.5f * (2.0f - 5.0f * t2 + 3.0f * t3);
    w[2] = 0.5f * (t + 4.0f * t2 - 3.0f * t3);
    w[3] = 0.5f * (-t2 + t3);
}

/* Authored equirectangular elevation (metres vs sea level), shared across
   TerrainParams snapshots and worker threads (ptr copied by value, samples
   immutable). Absent = procedural FBM. */
struct Heightmap {
    int w = 0, h = 0;
    std::vector<int16_t> m;   // metres vs sea level, row-major, row 0 = north

    // Exact sample range (for max_height / palette); cached by recomputeRange().
    float minMetres() const { return range_.first; }
    float maxMetres() const { return range_.second; }
    void recomputeRange() const {
        if(m.empty()) { range_ = { 0.0f, 0.0f }; return; }
        const auto mm = std::minmax_element(m.begin(), m.end());
        range_ = { (float)*mm.first, (float)*mm.second };
    }

    /* [m] The map's own local peak-to-peak over a (2r+1)^2 texel window (#1580),
       the key one band amplitude cannot be. Built at LOAD, never lazily: the map
       is shared across bodies and the tree builds on worker threads. */
    void buildRoughness(int r = 2) const;
    bool hasRoughness() const { return !rough_.empty(); }
    // [m] Field summaries, filled with the field. LAND means map metres above the
    // file's own sea datum (0), which is what a prefactor gets chosen against.
    float roughPercentile(bool land, double q) const;
    float sampleRough(const glm::vec3 &p) const;

    /* Clamped Catmull-Rom sample at a unit direction in the body's ROTATING frame.
       Longitude wraps, latitude clamps at the poles. Bicubic smooths texel-grid
       creases; clamping to the cell kills overshoot moats along coasts. */
    float sample(const glm::vec3 &p) const {
        assert(w >= 2 && h >= 2 && (int)m.size() == w * h);
        if(w < 2 || h < 2) { return 0.0f; }
        float u, v;
        if(!pixelUV(p, u, v)) { return 0.0f; }
        const int i0 = ((int)u % w + w) % w;
        const int j0 = std::min((int)std::floor(v), h - 2);
        float wu[4], wv[4];
        terrainCubicWeights(u - std::floor(u), wu);
        terrainCubicWeights(v - (float)j0, wv);
        int iw[4], jw[4];
        for(int k = 0; k < 4; k++) {
            iw[k] = ((i0 + k - 1) % w + w) % w;
            jw[k] = std::clamp(j0 + k - 1, 0, h - 1);
        }
        float acc = 0.0f;
        for(int b = 0; b < 4; b++) {
            const size_t row = (size_t)jw[b] * w;
            float rsum = 0.0f;
            for(int a = 0; a < 4; a++) { rsum += (float)m[row + iw[a]] * wu[a]; }
            acc += rsum * wv[b];
        }
        const float lo = std::min({(float)m[(size_t)j0 * w + iw[1]],
                                   (float)m[(size_t)j0 * w + iw[2]],
                                   (float)m[(size_t)(j0 + 1) * w + iw[1]],
                                   (float)m[(size_t)(j0 + 1) * w + iw[2]]});
        const float hi = std::max({(float)m[(size_t)j0 * w + iw[1]],
                                   (float)m[(size_t)j0 * w + iw[2]],
                                   (float)m[(size_t)(j0 + 1) * w + iw[1]],
                                   (float)m[(size_t)(j0 + 1) * w + iw[2]]});
        return std::clamp(acc, lo, hi);
    }

    /* Pixel coordinates of a unit direction, in the map's own convention. Shared
       by the height and roughness samples so the wrap and the pole clamp cannot
       drift apart. */
    bool pixelUV(const glm::vec3 &p, float &u, float &v) const {
        /* equirectLonLat does not normalize, so a non-finite p makes (int)u /
           (int)v undefined -- memory unsafety, not a wrong height. */
        assert(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)
               && p.x * p.x + p.y * p.y + p.z * p.z > 0.0f);
        if(!(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))) {
            return false;
        }
        float lon, lat;
        equirectLonLat(p, lon, lat);
        equirectPixel(lon, lat, w, h, u, v);
        v = glm::clamp(v, 0.0f, (float)h - 1.000001f);
        return true;
    }

private:
    // Filled by recomputeRange().
    mutable std::pair<float, float> range_ = { 0.0f, 0.0f };
    // [m] Local peak-to-peak per texel, filled by buildRoughness(). Mutable for
    // the same reason range_ is: one shared map, filled once at load.
    mutable std::vector<uint16_t> rough_;
    mutable std::vector<uint32_t> rough_hist_, rough_hist_land_;
};

/* Separable min/max over a rolling row ring: 10 reads/texel, not (2r+1)^2. Lon
   wraps (a map seam is not a cliff); lat clamps, like sample(). Rows live in the
   ring mod (2r+1) -- one window spans at most that many consecutive rows. */
inline void Heightmap::buildRoughness(int r) const {
    if(rough_.size() == (size_t)w * h) { return; }
    assert(w >= 3 && h >= 3);
    rough_.assign((size_t)w * h, 0);
    const int span = 2 * r + 1;
    std::vector<int16_t> lo((size_t)span * w), hi((size_t)span * w);
    // p50/p90 for the loader line, exact rather than sampled: 65536 possible p2p
    // values, so the histogram is the cheap honest answer.
    rough_hist_.assign(65536, 0);
    rough_hist_land_.assign(65536, 0);
    for(int j = 0; j < h; j++) {
        const int16_t *row = &m[(size_t)j * w];
        int16_t *rlo = &lo[(size_t)(j % span) * w];
        int16_t *rhi = &hi[(size_t)(j % span) * w];
        for(int i = 0; i < w; i++) {
            int16_t mn = row[i], mx = row[i];
            for(int k = -r; k <= r; k++) {
                if(k == 0) { continue; }
                const int ii = ((i + k) % w + w) % w;
                mn = std::min(mn, row[ii]);
                mx = std::max(mx, row[ii]);
            }
            rlo[i] = mn;
            rhi[i] = mx;
        }
        const int c = j - r;                 // the window this row completes
        if(c < 0) { continue; }
        for(int i = 0; i < w; i++) {
            int16_t mn = INT16_MAX, mx = INT16_MIN;
            for(int k = -r; k <= r; k++) {
                const int jj = std::clamp(c + k, 0, h - 1);
                mn = std::min(mn, lo[(size_t)(jj % span) * w + i]);
                mx = std::max(mx, hi[(size_t)(jj % span) * w + i]);
            }
            const uint16_t p2p = (uint16_t)std::max(0, (int)mx - (int)mn);
            rough_[(size_t)c * w + i] = p2p;
            rough_hist_[p2p]++;
            if(m[(size_t)c * w + i] > 0) { rough_hist_land_[p2p]++; }
        }
    }
}

// q in [0,1] over the field (or its land-only subset); 0 without a field.
inline float Heightmap::roughPercentile(bool land, double q) const {
    const std::vector<uint32_t> &h = land ? rough_hist_land_ : rough_hist_;
    if(h.empty()) { return 0.0f; }
    uint64_t total = 0;
    for(const uint32_t n : h) { total += n; }
    if(total == 0) { return 0.0f; }
    const uint64_t want = (uint64_t)((double)total * glm::clamp(q, 0.0, 1.0));
    if(q >= 1.0) {                       // the max is the last occupied bin, and
        for(size_t v = h.size(); v-- > 0;) {   // `run > want` can never fire here
            if(h[v]) { return (float)v; }
        }
        return 0.0f;
    }
    uint64_t run = 0;
    for(size_t v = 0; v < h.size(); v++) {
        run += h[v];
        if(run > want) { return (float)v; }
    }
    return 0.0f;
}

// Catmull-Rom over the roughness field, same pixel math as the height sample.
inline float Heightmap::sampleRough(const glm::vec3 &p) const {
    if(rough_.empty() || w < 2 || h < 2) { return 0.0f; }
    float u, v;
    if(!pixelUV(p, u, v)) { return 0.0f; }
    const int i0 = ((int)u % w + w) % w;
    const int j0 = std::min((int)std::floor(v), h - 2);
    float wu[4], wv[4];
    terrainCubicWeights(u - std::floor(u), wu);
    terrainCubicWeights(v - (float)j0, wv);
    int iw[4], jw[4];
    for(int k = 0; k < 4; k++) {
        iw[k] = ((i0 + k - 1) % w + w) % w;
        jw[k] = std::clamp(j0 + k - 1, 0, h - 1);
    }
    float acc = 0.0f;
    for(int b = 0; b < 4; b++) {
        const size_t row = (size_t)jw[b] * w;
        float rsum = 0.0f;
        for(int a = 0; a < 4; a++) {
            rsum += (float)rough_[row + iw[a]] * wu[a];
        }
        acc += rsum * wv[b];
    }
    return std::max(0.0f, acc);
}

// Throws on a bad file: a named heightmap is data, no silent fallback to noise.
inline std::shared_ptr<const Heightmap> loadHeightmap(const std::string &path) {
    std::ifstream f(path, std::ios::binary);
    if(!f.is_open()) {
        throw std::runtime_error("heightmap: cannot open " + path
                                 + " (bake with utils/heightmaps/gen_earth_hm.py)");
    }
    char magic[4];
    uint32_t w = 0, h = 0, fmt = 0;
    f.read(magic, 4);
    f.read(reinterpret_cast<char *>(&w), 4);
    f.read(reinterpret_cast<char *>(&h), 4);
    f.read(reinterpret_cast<char *>(&fmt), 4);
    if(!f || std::memcmp(magic, "HM16", 4) != 0) {
        throw std::runtime_error("heightmap: " + path + " is not an HM16 file");
    }
    if(fmt != 1) {
        throw std::runtime_error("heightmap: " + path
                                 + ": unknown format " + std::to_string(fmt));
    }
    if(w < 2 || h < 2 || w > 65536 || h > 65536) {
        throw std::runtime_error("heightmap: " + path + ": bad size");
    }
    auto hm = std::make_shared<Heightmap>();
    hm->w = (int)w;
    hm->h = (int)h;
    hm->m.resize((size_t)w * (size_t)h);
    f.read(reinterpret_cast<char *>(hm->m.data()),
           (std::streamsize)(hm->m.size() * sizeof(int16_t)));
    if(!f) {
        throw std::runtime_error("heightmap: " + path + ": truncated samples");
    }
    hm->recomputeRange();
    return hm;
}

// Per-body terrain + color parameters (the optional "surface" JSON block).
// The albedo/temperature/even-share fields below share ONE spelling of "nobody
// sourced this", in src/authored.h.

/* [K] The datum temperature of the air sitting on this body's ground, or 0.0 when
   there is no air (level 0 is the ground level by construction). The order of
   authority with Surface::temperature is groundtemp.h:groundAnchor_K(). */
/* That same number is BOTH the ground model's anchor and the air's live ground-level
   temperature, so an air tracking the ground while the ground is anchored on the air
   is a loop. Keep the anchor resolution on AUTHORED numbers; give the live air its
   own path. */
inline double airDatum_K(const AtmosphereParams &at) {
    if(!at.enabled || at.layers.empty()) { return 0.0; }
    return at.layers.front().base_T;
}

/* [K] What this body's OWN authored profile is worth at `alt` [m above the sea-level
   datum], against the profile's value AT the datum: 0 at or below the datum (the
   column is flat there, #245), holding at the top above it, 0 for a layerless
   column. The lapse is K per unit of this SAME height coordinate. */
inline double airProfileOffset_K(const std::vector<AtmoLayer> &L, double top_m, double alt_m) {
    // The !(x > 0.0) shape on purpose (angmath.h): a NaN altitude answers 0 rather
    // than walking into the lapse as a NaN ground temperature.
    if(L.empty() || !(alt_m > 0.0)) { return 0.0; }
    double a = alt_m;
    if(top_m > 0.0 && a > top_m) { a = top_m; }
    size_t i = 0;
    while(i + 1 < L.size() && L[i + 1].base_alt <= a) { i++; }
    const double at = levelTemperature(L[i], a), datum = levelTemperature(L[0], 0.0);
    assert(std::isfinite(at) && std::isfinite(datum));
    return at - datum;
}

/* The same, gated on the air being PHYSICAL: a rim-only body (Io, Triton) has no
   column to lapse through. Same gate as surfmap.h:windLayerFor. */
inline double airProfileOffset_K(const AtmosphereParams &at, double alt_m) {
    if(!at.physical()) { return 0.0; }
    return airProfileOffset_K(at.layers, at.top(), alt_m);
}

/* [K] The coldest and warmest airProfileOffset_K takes over an elevation interval.
   The term is piecewise linear, so its extremes sit only at the ends, the datum,
   the air top, or a level base strictly inside -- sampling those is exact, no grid
   walk. "Coldest is on the highest ground" fails under an inversion, so surfmap.h's
   palette (#828) and system.cpp's summit guard both price this. */
inline void airProfileOffsetRange_K(const std::vector<AtmoLayer> &L, double top_m,
                                    double alt_lo, double alt_hi,
                                    double &off_lo, double &off_hi) {
    assert(alt_lo <= alt_hi);
    off_lo = off_hi = airProfileOffset_K(L, top_m, alt_lo);
    auto note = [&](double alt) {
        const double off = airProfileOffset_K(L, top_m, alt);
        if(off < off_lo) { off_lo = off; }
        if(off > off_hi) { off_hi = off; }
    };
    note(alt_hi);                                            // both ends, always
    if(alt_lo < 0.0 && alt_hi > 0.0) { note(0.0); }          // the term clamps to 0 here
    if(top_m > alt_lo && top_m < alt_hi) { note(top_m); }    // and stops changing here
    for(const AtmoLayer &Ly : L) {
        if(Ly.base_alt > alt_lo && Ly.base_alt < alt_hi) { note(Ly.base_alt); }
    }
    assert(off_lo <= off_hi);
}

/* An authored site's relief exemption: flat inside `core`, full at the surface's
   relief_site_margin. The core is there because a ramp bills in RELIEF, not in
   metres: half of a 45 m band is still 20 m across a 2 km deck (#1579). */
struct ReliefSite {
    glm::vec3 dir;   // unit direction, rotating frame
    float core;      // [m] ground held flat to here
    float map_h = 0.0f;     // [m] map height at dir; blended across the ramp
    bool map_flat = false;  // true when map_h is valid (a mapped body)
};

/* How the loader sizes a core: an apron past the deck's own half-length, then a
   clamp short of relief_site_margin so the ramp has somewhere to ramp (#1579). */
constexpr float kSiteCoreApronM = 300.0f;
constexpr float kSiteCoreMarginFrac = 0.9f;

/* Impact craters ("surface.craters"): a seeded catalogue built once at load,
   evaluated analytically in terrainRelief (bowl + rim + optional peak, in
   metres), and faded by LOD wavelength so sharp rims never alias. */
struct CraterParams {
    int count = 0;
    float min_radius = 0.0f;    // [m]
    float max_radius = 0.0f;    // [m]
    float size_power = 2.2f;    // cumulative N(>r) ~ r^-size_power
    float depth = 0.26f;        // bowl depth / crater radius
    float rim = 0.22f;          // rim height / bowl depth
    float rim_width = 0.50f;    // outer ejecta decay / crater radius
    float peak = 0.55f;         // central peak height / bowl depth (large only)
    float peak_radius = 0.32f;  // central peak extent / crater radius
};

struct CraterField {
    struct Crater {
        glm::vec3 center = glm::vec3(0.0f);
        float r_chord = 0.0f;    // crater radius as chord on the unit sphere
        float depth_m = 0.0f;
        float rim_m = 0.0f;
        float peak_m = 0.0f;
        int32_t next = -1;       // next crater in this level's cell chain
    };
    struct CellEntry {
        int32_t x = 0, y = 0, z = 0;
        uint32_t head = 0xFFFFFFFFu;   // 0xFFFFFFFF = empty cell
    };
    struct Level {
        float cell = 0.0f;           // hash cell edge in unit-chord space
        float max_influence = 0.0f;  // max chord reach including rim
        float max_r_chord = 0.0f;    // for skipping levels fully below LOD fade
        uint32_t table_mask = 0;
        std::vector<CellEntry> table;
    };
    CraterParams params;
    std::vector<Crater> craters;
    std::vector<Level> levels;
    float max_depth = 0.0f;
    float max_lift = 0.0f;
};

inline uint64_t craterHash64(uint64_t x) {
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31);
}

inline uint64_t craterCellHash(int32_t x, int32_t y, int32_t z) {
    return craterHash64((uint64_t)(uint32_t)x * 0x9E3779B97F4A7C15ULL
                        ^ craterHash64((uint64_t)(uint32_t)y + 0x632BE59BD9B4E019ULL)
                        ^ craterHash64((uint64_t)(uint32_t)z + 0x8CB92BA72F3D8DD7ULL));
}

struct CraterRng {
    uint64_t s = 0;
    explicit CraterRng(uint64_t seed) : s(seed) {}
    uint32_t nextU32() {
        s += 0x9E3779B97F4A7C15ULL;
        return (uint32_t)craterHash64(s);
    }
    float next01() { return (float)(nextU32() >> 8) * (1.0f / 16777216.0f); }
};

inline std::shared_ptr<const CraterField> buildCraterField(
        double body_seed, const CraterParams &cp, float body_radius) {
    if(cp.count <= 0 || !(body_radius > 0.0f)
       || !(cp.min_radius > 0.0f) || !(cp.max_radius > cp.min_radius)) {
        return nullptr;
    }
    auto field = std::make_shared<CraterField>();
    field->params = cp;
    const double rmin = (double)cp.min_radius;
    const double rmax = (double)cp.max_radius;
    const double alpha = std::max(0.05, (double)cp.size_power);
    const double a_min = std::pow(rmin, -alpha);
    const double a_max = std::pow(rmax, -alpha);
    const int nlevels = std::clamp(
        (int)std::ceil(std::log(rmax / rmin) / std::log(4.0)), 1, 10);
    const double level_step = std::log(4.0);
    const int64_t iseed = (int64_t)std::llround(body_seed);
    CraterRng rng(craterHash64((uint64_t)iseed * 0x9E3779B97F4A7C15ULL
                               ^ 0x51A7C0DE9E3779B9ULL));
    field->craters.reserve((size_t)cp.count);
    std::vector<std::vector<int>> buckets((size_t)nlevels);
    for(int i = 0; i < cp.count; i++) {
        const double u = rng.next01();
        const double inv = a_min - u * (a_min - a_max);
        double rm = std::pow(std::max(inv, 1e-300), -1.0 / alpha);
        rm = std::clamp(rm, rmin, rmax);
        const double z = 2.0 * (double)rng.next01() - 1.0;
        const double phi = 2.0 * glm::pi<double>() * (double)rng.next01();
        const double rr = std::sqrt(std::max(0.0, 1.0 - z * z));
        const glm::vec3 c((float)(rr * std::cos(phi)), (float)z,
                          (float)(rr * std::sin(phi)));
        const double theta = std::min(rm / (double)body_radius,
                                      glm::pi<double>() * 0.95);
        CraterField::Crater cr;
        cr.center = c;
        cr.r_chord = (float)(2.0 * std::sin(theta * 0.5));
        cr.depth_m = (float)(cp.depth * rm);
        cr.rim_m = cr.depth_m * cp.rim;
        cr.peak_m = cr.depth_m * cp.peak
                  * glm::smoothstep(0.30f, 0.75f, (float)(rm / rmax));
        const int li = std::clamp(
            (int)std::floor(std::log(rmax / rm) / level_step), 0, nlevels - 1);
        buckets[(size_t)li].push_back((int)field->craters.size());
        field->max_depth = std::max(field->max_depth, cr.depth_m);
        field->max_lift = std::max(field->max_lift,
                                   std::max(cr.rim_m, cr.peak_m - cr.depth_m));
        field->craters.push_back(cr);
    }
    for(int l = 0; l < nlevels; l++) {
        const std::vector<int> &ids = buckets[(size_t)l];
        if(ids.empty()) { continue; }
        CraterField::Level lv;
        for(int idx : ids) {
            const CraterField::Crater &c = field->craters[(size_t)idx];
            lv.max_influence = std::max(lv.max_influence,
                                        c.r_chord * (1.0f + cp.rim_width));
            lv.max_r_chord = std::max(lv.max_r_chord, c.r_chord);
        }
        lv.cell = std::max(4.0f * lv.max_influence, 1e-5f);
        size_t cap = 8;
        while(cap < ids.size() * 2) { cap <<= 1; }
        lv.table_mask = (uint32_t)cap - 1;
        lv.table.assign(cap, CraterField::CellEntry{});
        for(int idx : ids) {
            CraterField::Crater &c = field->craters[(size_t)idx];
            const int32_t ix = (int32_t)std::floor(c.center.x / lv.cell);
            const int32_t iy = (int32_t)std::floor(c.center.y / lv.cell);
            const int32_t iz = (int32_t)std::floor(c.center.z / lv.cell);
            uint32_t h = (uint32_t)craterCellHash(ix, iy, iz) & lv.table_mask;
            while(lv.table[h].head != 0xFFFFFFFFu
                  && !(lv.table[h].x == ix && lv.table[h].y == iy
                       && lv.table[h].z == iz)) {
                h = (h + 1) & lv.table_mask;
            }
            if(lv.table[h].head == 0xFFFFFFFFu) {
                lv.table[h].x = ix;
                lv.table[h].y = iy;
                lv.table[h].z = iz;
            }
            c.next = (int32_t)lv.table[h].head;
            lv.table[h].head = (uint32_t)idx;
        }
        field->levels.push_back(std::move(lv));
    }
    return field;
}

inline const CraterField::CellEntry *craterFindCell(
        const CraterField::Level &lv, int32_t x, int32_t y, int32_t z) {
    uint32_t h = (uint32_t)craterCellHash(x, y, z) & lv.table_mask;
    for(;;) {
        const CraterField::CellEntry &e = lv.table[h];
        if(e.head == 0xFFFFFFFFu) { return nullptr; }
        if(e.x == x && e.y == y && e.z == z) { return &e; }
        h = (h + 1) & lv.table_mask;
    }
}

/* Volcanic cones ("surface.volcanoes"): seeded radial edifices added in metres
   in terrainRelief. `shape` > 1 = concave stratovolcano flanks, < 1 = shield
   with a basal scarp; `caldera` > 0 cuts a quadratic summit bowl. */
struct VolcanoParams {
    int count = 0;
    float radius = 0.0f;        // [m] nominal base radius (varied per cone)
    float height = 0.0f;        // [m] nominal summit lift above local ground
    float caldera = 0.14f;      // caldera radius / cone radius; 0 = pointed
    float caldera_depth = 0.35f;// caldera floor drop / cone height
    float shape = 1.6f;         // flank exponent
};

struct VolcanoField {
    struct Cone {
        glm::vec3 center = glm::vec3(0.0f);
        float theta_reach = 0.0f; // angular base radius [rad]
        float r_chord = 0.0f;     // chord radius on the unit sphere (LOD fade)
        float cos_reach = 0.0f;   // cos(theta_reach), for a dot fast-reject
        float height_m = 0.0f;
    };
    VolcanoParams params;
    std::vector<Cone> cones;
    float max_height = 0.0f;
    float max_radius = 0.0f;
};

inline std::shared_ptr<const VolcanoField> buildVolcanoField(
        double body_seed, const VolcanoParams &vp, float body_radius) {
    if(vp.count <= 0 || !(body_radius > 0.0f) || !(vp.radius > 0.0f)
       || !(vp.height > 0.0f)) {
        return nullptr;
    }
    auto field = std::make_shared<VolcanoField>();
    field->params = vp;
    const int64_t iseed = (int64_t)std::llround(body_seed);
    CraterRng rng(craterHash64((uint64_t)iseed * 0x9E3779B97F4A7C15ULL
                               ^ 0x7A1C0A5E3B2D9F11ULL));
    field->cones.reserve((size_t)vp.count);
    for(int i = 0; i < vp.count; i++) {
        const double z = 2.0 * (double)rng.next01() - 1.0;
        const double phi = 2.0 * glm::pi<double>() * (double)rng.next01();
        const double rr = std::sqrt(std::max(0.0, 1.0 - z * z));
        VolcanoField::Cone c;
        c.center = glm::vec3((float)(rr * std::cos(phi)), (float)z,
                             (float)(rr * std::sin(phi)));
        const float radius_m = vp.radius * (0.75f + 0.5f * rng.next01());
        c.height_m = vp.height * (0.75f + 0.5f * rng.next01());
        const double max_theta = glm::pi<double>() * 0.95;
        c.theta_reach = (float)std::min((double)radius_m
                                        / (double)body_radius, max_theta);
        c.r_chord = 2.0f * std::sin(0.5f * c.theta_reach);
        c.cos_reach = (float)std::cos((double)c.theta_reach);
        field->max_height = std::max(field->max_height, c.height_m);
        field->max_radius = std::max(field->max_radius, radius_m);
        field->cones.push_back(c);
    }
    return field;
}

struct Surface {
    float amplitude = 2500.0f;   // [m] tallest relief above the base radius
    /* noise octaves: continents 0..5, mountains 2..N-1. Default 15 reaches the
       mesh's eye band (~16 m wavelength on Kerbin) at leaf depth 14; a mapped
       body authors 9 because its residual is a macro correction (Earth). */
    int octaves = 15;
    float persistence = 0.5f;    // octave amplitude falloff
    float frequency = 1.0f;      // feature-size multiplier (unit-sphere noise)
    /* Authored macro relief ("surface.heightmap"): replaces the continents FBM;
       `detail_amplitude` [m] is the fine residual on top. No mountain fold. */
    std::shared_ptr<const Heightmap> heightmap;
    /* Impact-crater catalogue ("surface.craters"); null = none. Built at load,
       read-only so terrainRelief stays a pure function. */
    std::shared_ptr<const CraterField> craters;
    /* Analytic drainage ("surface.valleys"): carved depth as a fraction of the
       relief scale, number of nested octave levels, noise scale and width in
       noise units (smaller = narrower channels). */
    float valley_depth = 0.0f;
    int valley_levels = 4;
    float valley_scale = 2.0f;
    float valley_width = 0.25f;
    /* Warped soft terracing ("surface.terrace"): step height [m], blend strength
       [0..1], phase warp [steps]; 0 = smooth. */
    float terrace_step = 0.0f;
    float terrace_strength = 0.7f;
    float terrace_warp = 0.35f;
    /* Coastal shelf ("surface.shelf"): height scale [m] over which relief is
       eased toward the sea line, and blend strength [0..1]; 0 = off. */
    float shelf_height = 0.0f;
    float shelf_strength = 1.0f;
    float shelf_floor_m = 0.5f;   // pre-shelf floor ASL that lands 0.5 m dry after easing
    /* Wind-aligned dune field ("surface.dunes"): amplitude [m], crest spacing
       [m], and the body-fixed wind axis whose meridians dunes run across. */
    float dune_height = 0.0f;
    float dune_wavelength = 350.0f;
    glm::vec3 dune_axis = glm::vec3(1.0f, 0.0f, 0.0f);
    /* Volcanic cones ("surface.volcanoes"); null = none. Built at load, read-only. */
    std::shared_ptr<const VolcanoField> volcanoes;
    /* Alpine glacial carving ("surface.glacial"): U-profile troughs and cirques
       carved only above `snowline` [m ASL]. 0 depth = off. */
    float glacial_depth = 0.0f;
    int glacial_levels = 3;
    float glacial_scale = 2.0f;
    float glacial_width = 0.30f;
    float glacial_snowline = 1200.0f;
    float detail_amplitude = 250.0f;
    /* Share [0,1] of the heightmap residual built from ridged multifractal
       noise (sharp crests on rough terrain) instead of plain fBm; 0 = off. */
    float detail_ridged = 0.0f;
    /* [m] Radius around an authored site at which the FBM terms return to full
       size. Decouples "the world has shape" from "the shipped strips grade": on
       Earth the sites ARE the lowlands, so height above the datum cannot (#1579). */
    float relief_site_margin = 0.0f;
    /* [m ASL] Floor the ground holds inside an authored site's core: a map cell can
       be AT the datum where an airfield stands, and the datum ceiling (#1602) would
       then leave the runway in the sea. 0 = the map decides alone. */
    float relief_site_floor = 0.0f;
    /* Unit directions of this body's authored sites (rotating frame), filled at
       load ONLY when relief_site_margin > 0. */
    std::vector<ReliefSite> relief_sites;
    /* [m] Local map roughness at which the near-field band reaches FULL size:
       the band scales by clamp(rough/ref, floor, cap) instead of being one
       constant over a 0..2700 m world (#1580). ref 0 = the constant, authored. */
    float relief_rough_ref = 0.0f;
    float relief_rough_floor = 0.0f;   // [0,1] band share kept where the map is flat
    float relief_rough_cap = 1.0f;     // [>=floor] band share where the map is rough
    /* [m] Relief at octaves ABOVE surface.octaves, for a mapped body: a 5400x2700
       map is 7.4 km texels interpolated, so it carries nothing between that and the
       float quantum (#1279) while its mesh could draw far finer. 0 = no change. */
    float micro_amplitude = 0.0f;
    int micro_octaves = 6;          // count above surface.octaves
    float micro_persistence = 0.6f;
    bool has_sea = false;
    float sea_level = 0.0f;      // [m] above base radius; floor is flat here
    /* [kg/m^3] Water density for buoyancy and water drag (src/water.h). Default
       is fresh water; Earth authors seawater (1025). Mesh seas only. */
    float sea_density = 1000.0f;
    glm::vec3 sea_color = glm::vec3(0.1f, 0.1f, 0.8f);
    /* [m] Bathymetry tint: 0 = every water pixel paints sea_color flat. Above 0,
       water this deep or shallower lightens toward the shore, so the height clamp
       that makes the sea a plane stops also erasing how deep it is. */
    float sea_shelf_depth = 0.0f;
    OceanMode ocean_mode = OceanMode::Mesh;  // how the sea renders (see above)
    /* How the sea SHIMMERS, authored like its colour (#1585). Both paths read the
       pair, and the wave unit is common/water.glsl's: 1.0 = the 0.035 m/m slope the
       shell was tuned to, so 0,0 is a painted plane and 1,1 is each path's look. */
    float sea_glint = 1.0f;
    float sea_waves = 1.0f;
    /* Hub overlook (#1509): "surface.hub_camera" present = surface mode, absent
       = the globe turntable. Pose params are in the body's ROTATING frame (glued
       to the ground); absent pieces fall back to the default overlook. */
    struct HubCamView {
        bool surface = false;
        bool has_pos = false, has_fwd = false, has_up = false;
        glm::dvec3 pos = glm::dvec3(0.0), fwd = glm::dvec3(0.0), up = glm::dvec3(0.0);
        double fov = 60.0;
    };
    HubCamView hub_camera;
    std::vector<PaletteStop> palette;  // empty => type-based default palette
    /* A second ramp keyed on |sin(latitude)|, blended over the height colour and faded
       out by `palette_lat_alt` m ASL -- a line that rises to `palette_lat_alt_polar` at
       the pole so an ice sheet keeps its colour (#1599, #1633). */
    std::vector<PaletteStop> palette_lat;
    float palette_lat_w = 0.0f;      // [0,1] share from latitude; 0 = height only
    float palette_lat_alt = 0.0f;    // [m ASL] the height ramp rules above this
    float palette_lat_alt_polar = 0.0f;   // [m ASL] that line at |lat| 90; 0 = flat
    /* [m ASL] What stands UNDER that line: the law floors it at `biome_high_m`, the height
       where the biome buckets stop naming a climate for this ground (#1634). Not authored:
       --terrain-pal-floor resolves onto it at load; -1 = the measured floor stands. */
    float palette_lat_floor = -1.0f;
    /* The share of this body's colour that washes toward that colour's own grey, on
       BOTH colour paths -- palette land and banded giants (#1623). Not authored:
       --terrain-colour-wash resolves onto it at load, like every other dial. */
    float colour_wash = 0.5f;
    float max_height = 1.0f;     // [m] highest relief above sea level,
                                 // measured by TerrainBody::BuildRootGeoms
    /* [m above the datum] The highest ground this surface can have BEFORE the
       measurement exists -- the load-time warnings' figure (`max_height` is the
       measured one). An authored map's own peak plus its residual (terrainRelief
       never scales map metres by `amplitude`); a procedural body answers
       `amplitude`, which runs conservative; a banded giant answers 0. */
    float authoredPeak() const {
        if(bands) {
            return 0.0f;
        }
        if(heightmap) {
            return heightmap->maxMetres()
                 + std::max(0.0f, detail_amplitude + micro_amplitude)
                 + (craters ? craters->max_lift : 0.0f)
                 + (volcanoes ? volcanoes->max_height : 0.0f);
        }
        return amplitude + (craters ? craters->max_lift : 0.0f)
             + (volcanoes ? 1.08f * volcanoes->max_height : 0.0f)
             + std::max(0.0f, dune_height)
             + 0.404f * std::max(0.0f, terrace_step)
             * std::clamp(terrace_strength, 0.0f, 1.0f);
    }
    /* [m ASL] Where the biome buckets sit, measured from a walk of this body's own
       ground (TerrainBody::BuildRootGeoms). 0 = never measured, which is all lowland. */
    float biome_mid_m = 0.0f;
    float biome_high_m = 0.0f;

    /* Does this ground have a height term in the temperature law (#793)? One
       predicate for the map sweep, its cursor, the underfoot readout and a hull's
       air coupling, so they cannot spell the gate differently. An airless body
       answers FALSE -- the right physics, not a gap. */
    bool reliefOn() const {
        if(bands || !atmosphere.physical()) { return false; }
        for(const AtmoLayer &L : atmosphere.layers) {
            if(L.lapse != 0.0) { return true; }
        }
        return false;
    }

    /* [K] The #793 relief term for ground standing `asl` [m above the datum]: the
       air profile's value there against its value at the datum, or 0.0 when
       reliefOn() says there is no height term. */
    double relief_K(double asl_m) const {
        return reliefOn() ? airProfileOffset_K(atmosphere, asl_m) : 0.0;
    }
    /* Per-body noise orientation (load_system from "seed"). A rotation, not an
       additive offset: offsetting the sample point tiles the surface in lattice
       stripes (float quantization at high octaves). */
    glm::mat3 seed_rot = glm::mat3(1.0f);
    bool bands = false;          // gas giant: smooth sphere, latitude bands
    int band_count = 9;          // stripes pole to pole (odd => bright equator)
    /* #687: `temperature` is the body's OWN authored surface temperature [K]; on a
       star it is the photospheric T behind the system's insolation (solar.h).
       Absent is kThermalUnauthored, NOT 0.0 -- 0 K on a star means "the system is
       dark" instead of "we do not know" (#729). `bond_albedo` is the share of
       starlight reflected [0,1), distinct from RingParams::albedo's visual
       brightness next door. Both are double: a star's T is raised to the fourth. */
    double temperature = kThermalUnauthored;  // [K]; -1 = not authored, never 0 K
    /* Where that temperature came from, when it is not a reading -- e.g. "SOLVED
       from the stated range 95.00-390.00 K, not a stated mean". A figure and its
       provenance travel together or one of them goes stale (#687, #722); empty
       where the source states an average outright. */
    std::string temperature_src;
    double bond_albedo = kAlbedoUnauthored;   // Bond albedo [0,1); -1 = not authored
    /* How that albedo was obtained, when it is not a reading: a fact sheet may state a
       VISUAL GEOMETRIC albedo, so the number alone cannot say which kind of figure
       it is (#687, #749). Empty where the source states a Bond albedo outright. */
    std::string albedo_src;
    /* #724 rung C: the EVEN SHARE of the surface swing's law -- how much of the
       body's own emission is spread evenly rather than falling where the star
       lights it. Absent is kEvenShareUnauthored, NOT 1.0 (#726/#727). The law is
       src/groundtemp.h. */
    double even_share = kEvenShareUnauthored;
    /* How that knob was priced, in the generator's own words ("fitted from the night
       end", "DEFAULT airless floor"); empty when the file does not say. */
    std::string even_share_src;
    /* #794: the ground's PHASE LAG in radians of phase (one rotation = 2 pi), NOT
       hours. Absent = no lag; a stated 0.0 is a fact and is legal. The law is
       src/groundtemp.h; the loader refuses anything past authored.h's
       kLagTauMaxPhase and requires lag_tau_src beside any active tau. */
    double lag_tau = kLagTauUnauthored;
    /* Where that lag came from. Unconditional because the UNIT is what a reader
       cannot recover from a bare number (#687). */
    std::string lag_tau_src;
    AtmosphereParams atmosphere; // optional rim; enabled => the JSON block exists
    CloudParams clouds;          // optional deck; enabled => body has clouds
    std::vector<RingParams> rings;  // optional; flat annuli in the equator

    COLOUR PaletteColor(float t) const {
        const glm::vec3 c = paletteAt(palette, t);
        return { c.x, c.y, c.z };
    }

    // Gas-giant color at unit direction p: a triangle wave through the
    // palette (first stop = dark, last = light).
    COLOUR BandColor(const glm::vec3& p) const {
        float y = glm::clamp(p.y, -1.0f, 1.0f);
        float u = 0.5f + 0.5f * y;           // 0 = south pole, 1 = north
        float x = u * (float)band_count;
        float v = 1.0f - std::fabs(2.0f * (x - std::floor(x)) - 1.0f);
        return PaletteColor(v);
    }
};

/* Summed crater displacement [m] at unit direction p: each radius level's
   neighbouring hash cells, skipping levels below the LOD wavelength; individual
   craters fade with that same wavelength so sharp rims do not alias. */
inline float terrainCraterDelta(const Surface &s, const glm::vec3 &p,
                                float fade) {
    const CraterField *cf = s.craters.get();
    if(!cf || cf->craters.empty()) { return 0.0f; }
    const float lambda = (fade < 90.0f)
        ? std::exp2(-fade) / std::max(s.frequency, 0.01f) : 0.0f;
    const float fadeLo = 0.5f * lambda;
    const float fadeHi = 1.5f * lambda;
    float delta = 0.0f;
    for(const CraterField::Level &lv : cf->levels) {
        if(lambda > 0.0f && lv.max_r_chord <= fadeLo) { continue; }
        const float inv = 1.0f / lv.cell;
        const int32_t x0 = (int32_t)std::floor((p.x - lv.max_influence) * inv);
        const int32_t x1 = (int32_t)std::floor((p.x + lv.max_influence) * inv);
        const int32_t y0 = (int32_t)std::floor((p.y - lv.max_influence) * inv);
        const int32_t y1 = (int32_t)std::floor((p.y + lv.max_influence) * inv);
        const int32_t z0 = (int32_t)std::floor((p.z - lv.max_influence) * inv);
        const int32_t z1 = (int32_t)std::floor((p.z + lv.max_influence) * inv);
        for(int32_t ix = x0; ix <= x1; ix++) {
            for(int32_t iy = y0; iy <= y1; iy++) {
                for(int32_t iz = z0; iz <= z1; iz++) {
                    const CraterField::CellEntry *cell =
                        craterFindCell(lv, ix, iy, iz);
                    if(!cell) { continue; }
                    for(uint32_t ci = cell->head; ci != 0xFFFFFFFFu;
                        ci = (uint32_t)cf->craters[ci].next) {
                        const CraterField::Crater &c = cf->craters[ci];
                        const glm::vec3 d = p - c.center;
                        const float dc = glm::dot(d, d);
                        const float rr = c.r_chord * (1.0f + cf->params.rim_width);
                        if(dc >= rr * rr) { continue; }
                        const float w = (lambda > 0.0f)
                            ? glm::smoothstep(fadeLo, fadeHi, c.r_chord) : 1.0f;
                        if(!(w > 0.0f)) { continue; }
                        const float x = std::sqrt(dc) / c.r_chord;
                        float prof;
                        if(x < 1.0f) {
                            const float x2 = x * x;
                            prof = -c.depth_m * (1.0f - x2) + c.rim_m * x2 * x2;
                            if(c.peak_m > 0.0f && x < cf->params.peak_radius) {
                                const float u = x / cf->params.peak_radius;
                                const float q = 1.0f - u * u;
                                prof += c.peak_m * q * q;
                            }
                        } else {
                            const float t = (x - 1.0f) / cf->params.rim_width;
                            const float q = 1.0f - t * t;
                            prof = c.rim_m * q * q;
                        }
                        delta += prof * w;
                    }
                }
            }
        }
    }
    return glm::clamp(delta, -cf->max_depth, cf->max_lift);
}

/* Metres added by the volcano cones at p. Same chord-radius LOD fade as craters;
   nz[2..3] bulge the contour radius and nz[4] scales the profile, both fading
   to zero at summit and base so the outline stays watertight. */
inline float terrainVolcanoDelta(const Surface &s, const glm::vec3 &p,
                                 float fade, const float *nz, int nrun) {
    const VolcanoField *vf = s.volcanoes.get();
    if(!vf || vf->cones.empty()) { return 0.0f; }
    const float lambda = (fade < 90.0f)
        ? std::exp2(-fade) / std::max(s.frequency, 0.01f) : 0.0f;
    const float fadeLo = 0.5f * lambda;
    const float fadeHi = 1.5f * lambda;
    const VolcanoParams &vp = vf->params;
    const float cr = std::clamp(vp.caldera, 0.0f, 0.8f);
    const float cd = std::clamp(vp.caldera_depth, 0.0f, 1.0f);
    const float shape = std::max(vp.shape, 0.1f);
    float lift = 0.0f;
    for(const VolcanoField::Cone &c : vf->cones) {
        const float dc = glm::dot(p, c.center);
        if(dc <= c.cos_reach) { continue; }
        const float w = (lambda > 0.0f)
            ? glm::smoothstep(fadeLo, fadeHi, c.r_chord) : 1.0f;
        if(!(w > 0.0f)) { continue; }
        const float theta = std::acos(glm::clamp(dc, -1.0f, 1.0f));
        float x = theta / std::max(c.theta_reach, 1e-5f);
        if(nz && nrun > 3) {
            const float bulge = 0.16f * (x * (1.0f - x) * 4.0f)
                              * (0.6f * nz[2] + 0.4f * nz[3]);
            x = glm::clamp(x + bulge, 0.0f, 1.0f);
        }
        float prof;
        if(cr > 0.0f && x < cr) {
            const float u = x / cr;
            prof = (1.0f - cd) + cd * u * u;
        } else {
            const float y = (cr > 0.0f)
                ? (x - cr) / std::max(1.0f - cr, 1e-4f) : x;
            prof = std::pow(std::max(0.0f, 1.0f - y), shape);
        }
        if(nz && nrun > 4) { prof *= 1.0f + 0.08f * nz[4]; }
        lift += c.height_m * prof * w;
    }
    return lift;
}

/* Where a ray from a point towards the star could meet a body's solid sphere, and how
   coarsely the shadow march samples that span. Pure, so the march's degenerate answers can
   be pinned without a body draw (#1482); a miss answers march=false and the caller fails LIT. */
struct ShadowChord {
    bool march;      // false: nothing along this ray can occlude the star
    double t0, t1;   // [m] along dir: the forward part of the chord
    int steps;       // terrain samples across it
    double dt;       // [m] between samples
};

/* `R` is the datum sphere, so it wants sea-level radius PLUS relief; and the relief wants
   TerrainBody::reliefBound(), never surface.max_height alone: that field is its 1.0 default
   until BuildRootGeoms lands, and the sphere is then kilometres too small. */
inline ShadowChord shadowChord(const glm::dvec3 &d, const glm::dvec3 &dir, double R) {
    const double b = glm::dot(d, dir);
    const double c = glm::dot(d, d) - R * R;
    const double disc = b * b - c;
    /* !(disc > 0), not disc <= 0: a NaN disc (a coincident point, or a NaN star) slips past
       a <= test and into the int cast below, where gcc at -O2 runs the march on a count that
       prints INT_MIN (#1480). Fail lit, as every other guard on this path does. */
    if(!(disc > 0.0)) { return {false, 0.0, 0.0, 0, 0.0}; }
    const double s = std::sqrt(disc);
    double t0 = -b - s;
    const double t1 = -b + s;
    if(t0 < 0.0) { t0 = 0.0; }   // inside the sphere: the march starts at the point itself
    if(t0 >= t1) { return {false, t0, t1, 0, 0.0}; }
    const int steps = (int)glm::clamp((t1 - t0) / 100.0, 8.0, 128.0);
    return {true, t0, t1, steps, (t1 - t0) / (double)steps};
}

/* Cloud deck coverage: a port of the deck shader's FBM (value noise, 4 octaves).
   DIRECTION ONLY, so the equirectangular bake has no seam. */
inline float cloudFract(float x) { return x - std::floor(x); }

inline float cloudHash13(const glm::vec3 &q) {
    glm::vec3 p = q * 0.3183099f;
    p = glm::vec3(cloudFract(p.x), cloudFract(p.y), cloudFract(p.z));
    const float d = p.x * (p.z + 19.19f) + p.y * (p.y + 19.19f)
                  + p.z * (p.x + 19.19f);
    return cloudFract((p.x + p.y + 2.0f * d) * (p.z + d));
}

inline float cloudValueNoise(const glm::vec3 &q) {
    const glm::vec3 i = glm::floor(q);
    glm::vec3 f = q - i;
    f = f * f * (3.0f - 2.0f * f);
    const float a = cloudHash13(i + glm::vec3(0.0f, 0.0f, 0.0f));
    const float b = cloudHash13(i + glm::vec3(1.0f, 0.0f, 0.0f));
    const float c = cloudHash13(i + glm::vec3(0.0f, 1.0f, 0.0f));
    const float d = cloudHash13(i + glm::vec3(1.0f, 1.0f, 0.0f));
    const float e = cloudHash13(i + glm::vec3(0.0f, 0.0f, 1.0f));
    const float g = cloudHash13(i + glm::vec3(1.0f, 0.0f, 1.0f));
    const float h = cloudHash13(i + glm::vec3(0.0f, 1.0f, 1.0f));
    const float n = cloudHash13(i + glm::vec3(1.0f, 1.0f, 1.0f));
    const float ab = a + (b - a) * f.x, cd = c + (d - c) * f.x;
    const float ag = e + (g - e) * f.x, hn = h + (n - h) * f.x;
    const float xy = ab + (cd - ab) * f.y, zn = ag + (hn - ag) * f.y;
    return xy + (zn - xy) * f.z;
}

inline float cloudFbm(const glm::vec3 &q) {
    float v = 0.0f, amp = 0.5f;
    glm::vec3 p = q;
    for (int i = 0; i < 4; i++) {
        v += amp * cloudValueNoise(p);
        p = p * 2.03f + glm::vec3(11.7f, 7.3f, 5.9f);
        amp *= 0.5f;
    }
    return v;
}

// Deck coverage at a unit direction (body frame): 0 = clear, 1 = cloud.
// The threshold slides with `coverage`.
inline float cloudCover(const glm::vec3 &dir, const glm::mat3 &seedRot,
                        const CloudParams &c) {
    const float n = cloudFbm(seedRot * (dir * c.freq));
    const float T = 0.78f + (0.38f - 0.78f) * c.coverage;
    const float x = (n - (T - 0.12f)) / 0.24f;   // the T +/- 0.12 smoothstep
    const float t = glm::clamp(x, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

/* Everything the height/color functions and the grid builder need from a body, as
   VALUES: the async terrain job snapshots one for the worker. Members are
   initialized so a hand-built one reads 0/nullptr, not stack garbage (#227). */
struct TerrainParams {
    Surface surface;
    float radius = 0.0f;
    COLOUR (*colour_func)(float, float, float) = nullptr;
    /* The mean-sea sphere [m] (#404), the datum every altitude is measured from.
       Deliberately double: a float add would drop the metres we print. Worker
       math reads this snapshot; bodies read TerrainBody's live-field twin. */
    double seaLevelRadius() const { return (double)radius + (double)surface.sea_level; }
};

// ---------------------------------------------------------------------------
// The noise: octaves of 3-D simplex on the unit sphere. Octave i runs at noise
// scale 2^(i+1); the first `base_octaves` are continents, the rest mountains.
// ---------------------------------------------------------------------------

/* [octaves] The most the height model resolves and the loader's ceiling for
   surface.octaves. The mesh fade at the live leaf depth is ~14-16 on Kerbin, and
   past ~18 the float direction no longer resolves the octave's noise coordinate;
   past ~90 the octave's float scale overflows glm::simplex into NaN. */
inline constexpr int kMaxTerrainOctaves = 24;

/* glm::simplex ranks its skew-space components with step(): exactly axis-aligned
   inputs tie, and a 1-ulp perturbation then flips the corner ranking (a value
   jump). A fixed off-axis offset avoids the ties. */
static const glm::vec3 terrain_noise_off(0.173f, 0.291f, 0.417f);

// One octave loop over [first, last): amplitudes fall by persistence; `fade` ramps
// octave i's weight 1 -> 0 as i goes fade-1 -> fade.
inline float terrainFbmOctaves(const glm::vec3& q, int first, int last,
                               float persistence, float fade) {
    float sum = 0.0f, norm = 0.0f, amp = 1.0f;
    glm::vec3 p = q * 2.0f;   // octave 0 scale = 2
    for (int i = 0; i < last; i++, p *= 2.0f, amp *= persistence) {
        if (i < first) { continue; }
        const float w = glm::clamp(fade - (float)i, 0.0f, 1.0f);
        if (w <= 0.0f) { break; }
        sum += amp * w * glm::simplex(p);
        norm += amp;
    }
    return (norm > 0.0f) ? sum / norm : 0.0f;   // [-1, 1]
}

/* --terrain-micro: prices a mapped body's near-field band before it is authored.
   The loader applies it and prints what it used -- a policy a run hides is worse
   than no policy. <0 = not given. */
inline float terrain_micro_amplitude = -1.0f;
inline int terrain_micro_octaves = 0;
inline float terrain_micro_persistence = -1.0f;

/* --terrain-residual: price another surface.detail_amplitude before it is authored.
   This is the LONG end of a mapped body's field, where a 2 km deck cannot feel the
   difference; #1575 priced the short end. <0 = not given. */
inline float terrain_residual_amplitude = -1.0f;

/* --terrain-relief-site: the authored-site margin above, without re-authoring the
   body: the radius inside which the near-field band vanishes around each
   world_buildings entry (#1579). <0 = not given. */
inline float terrain_relief_site_margin = -1.0f;

/* --terrain-sea-shelf: the bathymetry tint without re-authoring the body (#1584).
   DEPTH [m] is where the darkening bottoms out; shallower water sits between.
   <0 = dial not given, 0 = off as shipped. */
inline float terrain_sea_shelf_depth = -1.0f;

/* --terrain-water (#1585): override a body's authored surface.sea_glint /
   surface.sea_waves. -1 = dial not given; resolved onto every sea body below, so the
   Flat path and the Mesh shell read one pair. */
inline float terrain_water_glint = -1.0f;
inline float terrain_water_wave = -1.0f;
inline int sea_look_bodies = 0;   // seas the --terrain-water dial actually landed on

/* The pair is range-checked once at load; it leaves C++ only into a shader, where
   an out-of-range value is a blown specular lobe or a normal that is mostly wave.
   Assert at the handoff, since pixels are a slow place to discover it. */
inline void assertSeaLook(const Surface &s) {
    assert(s.sea_glint >= 0.0f && s.sea_glint <= 10.0f
           && s.sea_waves >= 0.0f && s.sea_waves <= 10.0f);
}

/* How many bodies each dial above actually landed on. The load summary says so: a
   dial that changes nothing reads as a broken idea, not as a dial that found
   nothing to act on. */
inline int terrain_micro_landed = 0;
inline int terrain_residual_landed = 0;
inline int shelf_tint_bodies = 0;

/* --terrain-pal-lat WEIGHT [ALT] [POLAR_ALT]: the latitude ramp's share, the altitude
   [m ASL] where the height ramp rules again, and where that line stands at |lat| 90.
   <0 = dial not given. Resolved onto the body at load, like every terrain dial. */
inline float terrain_palette_lat_w = -1.0f;
inline float terrain_palette_lat_alt = -1.0f;
inline float terrain_palette_lat_alt_polar = -1.0f;
/* --terrain-pal-floor METRES: what stands under that line. Absent = the body's measured
   biome cut (#1634); 0 = no floor (the pre-#1634 arm); >0 pins it. <0 = not given. */
inline float terrain_palette_lat_floor = -1.0f;
inline int palette_lat_bodies = 0;  // bodies whose ramp the dial reached

/* --terrain-colour-wash: overrides every body's Surface::colour_wash. <0 = dial not
   given. Resolved onto the body at load, like every other terrain dial: the surfmap
   worker colours from a snapshot of params(), so a live per-pixel read would race it. */
inline float terrain_colour_wash = -1.0f;
inline int colour_wash_bodies = 0;  // bodies the dial reached

/* --terrain-rough (#1580): the roughness prefactor without re-authoring. REF is
   the local map roughness [m] at which the band reaches full size; FLOOR and CAP
   are the band's shares at the flat and rough ends. <0 = as authored. */
inline float terrain_rough_ref = -1.0f;
inline float terrain_rough_floor = -1.0f;
inline float terrain_rough_cap = -1.0f;
inline int terrain_rough_landed = 0;

/* --terrain-site-floor: the authored-site floor without re-authoring (#1602). */
inline float terrain_site_floor = -1.0f;

inline int relief_site_bodies = 0;   // bodies whose map can carry the margin
inline int site_floor_bodies = 0;    // ... and whose sites got a floor
inline int relief_site_active = 0;   // ... and whose near-field band is on

/* load_system runs again on every system switch, so each load answers for itself:
   without this a later system that gave a dial nothing to act on stays silent. */
inline void resetDialLandingCounts() {
    terrain_micro_landed = terrain_residual_landed = shelf_tint_bodies = 0;
    palette_lat_bodies = 0;
    terrain_rough_landed = relief_site_bodies = relief_site_active = 0;
    site_floor_bodies = 0;
    sea_look_bodies = 0;
    colour_wash_bodies = 0;
}

/* The band's local prefactor (#1580): `rough` [m] is the map's own peak-to-peak
   under the sample, and the band is a share of its authored amplitude. ref 0 = the
   constant, which is what ships. */
inline float terrainRoughScale(float rough, const Surface &s) {
    if(s.relief_rough_ref <= 0.0f) { return 1.0f; }
    return std::clamp(rough / s.relief_rough_ref, s.relief_rough_floor,
                      s.relief_rough_cap);
}

/* How much of the residual is ridged at this map roughness: none on flat land,
   full `detail_ridged` on massifs (roughness 0.6..2.0 x relief_rough_ref). */
inline float terrainRidgeWeight(const Surface &s, float rough) {
    if(s.detail_ridged <= 0.0f) { return 0.0f; }
    if(s.relief_rough_ref <= 0.0f) { return s.detail_ridged; }
    return s.detail_ridged * glm::smoothstep(0.6f * s.relief_rough_ref,
                                             2.0f * s.relief_rough_ref, rough);
}

/* Ridged multifractal normalised to the same zero-mean [-1,1]-ish scale as
   plain simplex fBm (measured mean 0.46, std 0.19 vs std 0.22). */
inline float terrainRidgeSignal(float ridged) {
    return (ridged - 0.46f) * 1.14f;
}

struct TerrainDetailOctaves {
    float plain = 0.0f;
    float ridged = 0.46f;
};

/* One simplex pass over [first,last) giving both the plain fBm and the ridged
   multifractal (weight feedback feeds high octaves to crests). */
inline TerrainDetailOctaves terrainDetailOctaves(const glm::vec3 &q, int first,
                                                 int last, float persistence,
                                                 float fade) {
    TerrainDetailOctaves out;
    float psum = 0.0f, pnorm = 0.0f;
    float rsum = 0.0f, rnorm = 0.0f, weight = 1.0f, amp = 1.0f;
    glm::vec3 p = q * 2.0f;
    for(int i = 0; i < last; i++, p *= 2.0f, amp *= persistence) {
        if(i < first) { continue; }
        const float w = glm::clamp(fade - (float)i, 0.0f, 1.0f);
        if(!(w > 0.0f)) { break; }
        const float n = glm::simplex(p);
        psum += amp * w * n;
        pnorm += amp;
        float r = glm::clamp(1.0f - std::fabs(n), 0.0f, 1.0f);
        r *= r;
        const float fw = amp * w;
        rsum += fw * r * weight;
        rnorm += fw;
        weight = glm::clamp(r * 2.0f, 0.0f, 1.0f);
    }
    out.plain = (pnorm > 0.0f) ? psum / pnorm : 0.0f;
    out.ridged = (rnorm > 0.0f) ? rsum / rnorm : 0.46f;
    return out;
}

// [m] How far the MAP alone lets ground stand above the datum. One expression on
// purpose (#1610): both near-field terms spend this budget, and a second copy of it
// is a law that updates in one place and drifts in the other.
inline float mapHeadroom(const Surface &s, float map_h) {
    return std::max(0.0f, map_h - s.sea_level);
}

// [m] Ceiling of the near-field band at a point: the land standing above the datum.
// A Flat sea CLAMPS the field at sea_level, so an uncapped band bathtubs low land
// (Los Angeles, 19 m on the map, filled with sea at 400 m). Sea-mode-agnostic (#1581).
inline float terrainMicroAmp(const Surface &s, float map_h) {
    return std::min(s.micro_amplitude, mapHeadroom(s, map_h));
}

/* [m] Ceiling the two near-field bands SHARE: how far the ground stands above the
   datum on the map alone, because the Flat-sea clamp asks the SUMMED field. Budget it
   ACROSS both terms (#1601, #1602): per-term caps cross, clamping the sum re-pins it. */
inline float terrainBandHead(const Surface &s, float map_h) {
    if (!s.has_sea) { return FLT_MAX; }
    return mapHeadroom(s, map_h);
}

// [0,1] How much FBM relief stands at p given the authored sites: the minimum over
// them, so ground between two sites gets the quieter of the two ramps. See
// ReliefSite above for the core and the chord-not-acos choice.
inline float terrainSiteMask(const glm::vec3& p, const Surface &s, double radius,
                             float *flat_map_h = nullptr) {
    if(s.relief_site_margin <= 0.0f || s.relief_sites.empty()) { return 1.0f; }
    const float rr = (float)radius;
    const float outer = s.relief_site_margin / rr;
    float m = 1.0f;
    const ReliefSite *best = nullptr;
    for (const ReliefSite &q : s.relief_sites) {
        const glm::vec3 d = p - q.dir;
        const float chord2 = glm::dot(d, d);
        if (chord2 >= outer * outer) { continue; }
        const float core = q.core / rr;
        // The loader clamps core to kSiteCoreMarginFrac x margin, so this is a
        // guard for that invariant, not a path; per-site zero, not global.
        assert(core <= outer);
        if (core >= outer) { m = 0.0f; best = &q; break; }
        const float u = std::clamp((std::sqrt(chord2) - core) / (outer - core),
                                   0.0f, 1.0f);
        const float sm = u * u * (3.0f - 2.0f * u);
        if (sm < m) { m = sm; best = &q; }
        if (m <= 0.0f) { break; }
    }
    if(flat_map_h && best && best->map_flat) {
        *flat_map_h = glm::mix(best->map_h, *flat_map_h, m);
    }
    return m;
}

/* Shelf easing of one offset r [m] from sea level, and the inverse for a dry
   floor margin so valley/terrace clamps are not pushed under the sea again. */
inline float shelfOffset(float r, float height, float strength) {
    if (height <= 0.0f || strength <= 0.0f) { return r; }
    const float a = std::fabs(r);
    const float target = a * (1.0f - std::exp(-a / height));
    return r + (std::copysign(target, r) - r) * strength;
}

inline float shelfRawMargin(float target, float height, float strength) {
    if (height <= 0.0f || strength <= 0.0f) { return target; }
    float lo = target, hi = target;
    while(shelfOffset(hi, height, strength) < target) { hi *= 2.0f; }
    for (int i = 0; i < 32; i++) {
        const float mid = 0.5f * (lo + hi);
        if (shelfOffset(mid, height, strength) < target) { lo = mid; }
        else { hi = mid; }
    }
    return 0.5f * (lo + hi);
}

// Signed relief [m] relative to the base radius at unit direction p (before the
// sea-floor clamp). Heightmap body: authored metres + a fine residual, no fold.
inline float terrainRelief(const glm::vec3& p, const TerrainParams& t,
                           float fade, float feature_fade = -1.0f) {
    const Surface &s = t.surface;
    if (feature_fade < 0.0f) { feature_fade = fade; }
    const glm::vec3 q = (s.seed_rot * p) * s.frequency + terrain_noise_off;
    /* Capped here as well as in the loader, so a hand-built Surface (a test, a
       future editor) cannot overrun the octave store below. Applies to the
       heightmap's residual too: it walks the same octave scales. */
    const int octaves = std::min(s.octaves, kMaxTerrainOctaves);

    if (s.heightmap) {
        float map_h = s.heightmap->sample(p);
        const float siteMask = terrainSiteMask(p, s, t.radius, &map_h);
        float h = map_h;
        float head = terrainBandHead(s, map_h);
        const float rough = s.heightmap->hasRoughness()
            ? s.heightmap->sampleRough(p) : 0.0f;
        const float roughScale = terrainRoughScale(rough, s);
        const float ridgeW = terrainRidgeWeight(s, rough);
        if (s.detail_amplitude > 0.0f && octaves > 2) {
            const float damp = std::min(s.detail_amplitude, head)
                             * roughScale * siteMask;
            head = std::max(0.0f, head - damp);
            const TerrainDetailOctaves d = terrainDetailOctaves(
                q, 2, octaves, s.persistence, fade);
            const float sig = glm::mix(d.plain, terrainRidgeSignal(d.ridged), ridgeW);
            h += sig * damp;
        }
        /* The band the map's texels cannot carry (#1566). The datum gate IS the
           shared headroom cap above: at map_h <= sea_level the head is 0, so the
           band cannot lift a shelf through the sea (#1581) nor pin land to it. */
        if (s.micro_amplitude > 0.0f && s.micro_octaves > 0) {
            float amp = std::min(terrainMicroAmp(s, map_h), head);   // what the residual left
            if(amp > 0.0f) {   // ~70% of a wide Earth slice sits AT the datum
                /* One constant over a world that runs 0..2700 m of 30 km roughness is
                   #1580: 250 m is a dune field on a plain and invisible on a massif. */
                amp *= roughScale * siteMask;
                if(amp > 0.0f) {
                    const TerrainDetailOctaves m = terrainDetailOctaves(
                        q, octaves,
                        octaves + std::min(s.micro_octaves,
                                            kMaxTerrainOctaves - octaves),
                        s.micro_persistence, fade);
                    const float sig = glm::mix(m.plain, terrainRidgeSignal(m.ridged), ridgeW);
                    h += sig * amp;
                }
            }
        }
        /* An authored place stands above the sea even where a map cell cannot say
           so. Ramped by the same core mask that keeps the bands off runways, so the
           pad is flat under the runway and blends out over the apron. */
        if (s.relief_site_floor > 0.0f && !s.relief_sites.empty()) {
            const float inside = 1.0f - siteMask;
            if (inside > 0.0f) {
                h = std::max(h, s.sea_level + s.relief_site_floor * inside);
            }
        }
        if (s.craters) { h += terrainCraterDelta(s, p, feature_fade) * siteMask; }
        if (s.volcanoes) {
            h += terrainVolcanoDelta(s, p, feature_fade, nullptr, 0) * siteMask;
        }
        return h;
    }

    const int base_octaves = std::min(octaves, 6);

    /* Domain warp: three low-frequency channels offset the sample point so
       coastlines and ridgelines meander instead of closing into round blobs.
       Pure function of p (no fade), so every depth resolves it and edges agree. */
    const glm::vec3 wq = q * 0.65f;
    const glm::vec3 w(
        glm::simplex(wq + glm::vec3(13.7f, 4.1f, 7.9f)),
        glm::simplex(wq + glm::vec3(2.3f, 17.1f, 5.5f)),
        glm::simplex(wq + glm::vec3(9.4f, 3.8f, 21.7f)));
    const glm::vec3 qw = q + w * 0.35f;

    /* ONE simplex per octave, then two weighted sums over it: the continents range
       [0, base_octaves) and the mountain range [2, octaves) overlap on 2..5.
       `fade` cuts both ranges at the same octave, so one run length serves both. */
    int nrun = 0;
    for (int i = 0; i < octaves; i++) {
        if (!(fade > (float)i)) { break; }
        nrun = i + 1;
    }
    float nz[kMaxTerrainOctaves], am[kMaxTerrainOctaves], wv[kMaxTerrainOctaves];
    glm::vec3 pp = qw * 2.0f;   // octave 0 scale = 2
    float amp = 1.0f;
    for (int i = 0; i < nrun; i++, pp *= 2.0f, amp *= s.persistence) {
        nz[i] = glm::simplex(pp);
        am[i] = amp;
        wv[i] = glm::clamp(fade - (float)i, 0.0f, 1.0f);
    }
    float sum = 0.0f, norm = 0.0f;
    const int ncont = std::min(base_octaves, nrun);
    for (int i = 0; i < ncont; i++) {
        sum += am[i] * wv[i] * nz[i];
        norm += am[i];
    }
    const float continents = (norm > 0.0f) ? sum / norm : 0.0f;
    float h = 0.7f * continents;
    if (octaves > 2) {
        const float mask = glm::smoothstep(0.0f, 0.6f, continents);
        /* Orogenic belts (read only when the mountain loop runs, so nz[0..2]
           exist): octave 0's zero contour selects chains, nz[1] adds saddles,
           nz[2] gives the local uplift proxy for roughness and ridge skew. */
        float belt = 1.0f, skew = 0.5f, crest = 1.0f;
        if (nrun > 2) {
            const float ridge0 = 1.0f - std::fabs(nz[0]);
            const float along = 0.55f
                              + 0.45f * glm::smoothstep(-0.35f, 0.45f, nz[1]);
            belt = glm::smoothstep(0.15f, 0.60f, ridge0) * along;
            skew = glm::smoothstep(-0.5f, 0.5f, nz[1]);
            crest = glm::clamp(1.0f - std::fabs(nz[2]), 0.0f, 1.0f);
        }
        /* Broad massif from the summed-fBm fold, sharp crests from the ridged
           multifractal ((1 - |n|)^2, weight feeds high octaves to crests).
           Pure ridged read as wrinkled dunes: it has no uplift. */
        float msum = 0.0f, mnorm = 0.0f;
        float rsum = 0.0f, rnorm = 0.0f, weight = 1.0f;
        const float sPos = 0.72f + 0.56f * skew;   // > 1 narrows/stiffens a flank
        const float sNeg = 1.28f - 0.56f * skew;
        const float altW = glm::smoothstep(-0.05f, 0.5f, continents);
        for (int i = 2; i < nrun; i++) {
            const float fadeW = am[i] * wv[i];
            msum += fadeW * nz[i];
            mnorm += am[i];
            /* High ridged octaves stay full on crests and thin out in basins/floors:
               roughness follows local uplift, not a uniform amplitude. */
            const float roughW = (i >= 4)
                ? (0.30f + 0.50f * crest + 0.20f * altW)
                : 1.0f;
            /* Asymmetric ridge profile: the same ridge is steep on one flank and
               a gentle dip slope on the other. */
            const float n = nz[i] * (nz[i] >= 0.0f ? sPos : sNeg);
            float r = std::clamp(1.0f - std::fabs(n), 0.0f, 1.0f);
            r *= r;
            rsum += fadeW * roughW * r * weight;
            rnorm += fadeW;
            weight = glm::clamp(r * 2.0f, 0.0f, 1.0f);
        }
        const float fold = (mnorm > 0.0f) ? 1.0f - glm::pow(msum / mnorm, 2.0f) : 0.0f;
        const float ridges = (rnorm > 0.0f) ? rsum / rnorm : 0.0f;
        /* Bounded to 1 so the model still normalizes its max to `amplitude`
           (0.7*1 + 1.4*1 + 0.18*1 = 2.28). */
        float mountains = std::min(1.0f, 0.55f * fold + 1.05f * ridges);
        /* Soft valley floors: quadratic near zero flattens catchments/alluvial
           bottoms into broad floors; peaks stay at 1 (f(m) <= m, f(1) = 1). */
        const float kSoft = 0.10f;
        if (mountains > 0.0f) {
            mountains = mountains * mountains * (1.0f + kSoft)
                      / (mountains + kSoft);
        }
        h += 1.4f * mask * belt * mountains;
    }
    /* Plain fBm over octaves 4..N: rolling 1-30 km detail so lowlands are not
       the smooth 6-octave continent field alone. Rounded, never ridged. */
    if (nrun > 4) {
        float hsum = 0.0f, hnorm = 0.0f;
        for (int i = 4; i < nrun; i++) {
            hsum += am[i] * wv[i] * nz[i];
            hnorm += am[i];
        }
        const float hills = (hnorm > 0.0f) ? hsum / hnorm : 0.0f;
        const float hillsMask = 0.35f
            + 0.65f * glm::smoothstep(-0.1f, 0.45f, continents);
        h += 0.18f * hillsMask * hills;
    }
    /* Analytic drainage: independent simplex creases (1-|n|/w)^2 at
       persistence-weighted levels form a converging channel network; it carves
       the relief and is gated above sea level (docs/terrain.md section 3). */
    if (s.valley_depth > 0.0f && nrun > 2) {
        const int maxl = std::clamp(s.valley_levels, 1, kMaxTerrainOctaves);
        const float scale = std::max(s.valley_scale, 0.05f);
        const float log2scale = std::log2(scale);
        const float vw = std::max(s.valley_width, 0.05f);
        const glm::vec3 vq = qw * scale + glm::vec3(37.1f, 11.7f, 23.3f);
        glm::vec3 vp = vq * 8.0f;
        float vsum = 0.0f, amp = 1.0f;
        for (int k = 0; k < maxl; k++, vp *= 2.0f, amp *= s.persistence) {
            const float eff = (float)(k + 2) + log2scale;
            const float w = glm::clamp(feature_fade - eff, 0.0f, 1.0f);
            if (!(w > 0.0f)) { break; }
            const float n = glm::simplex(vp);
            float r = glm::clamp(1.0f - std::fabs(n) / vw, 0.0f, 1.0f);
            r *= r;
            vsum += w * amp * r;
        }
        const float p = s.persistence;
        const float vnorm = (std::fabs(1.0f - p) > 1e-4f)
            ? (1.0f - std::pow(p, (float)maxl)) / (1.0f - p) : (float)maxl;
        const float v = (vnorm > 0.0f) ? vsum / vnorm : 0.0f;
        const float land = glm::smoothstep(-0.05f, 0.20f, continents);
        float carve = s.valley_depth * land * v;
        if (s.has_sea) {
            const float amp_scale = s.amplitude / 2.28f;
            const float relief_m = h * amp_scale;
            const float room_m = std::max(0.0f, relief_m
                                                - (s.sea_level + s.shelf_floor_m));
            carve *= glm::smoothstep(0.0f, 80.0f, room_m);
            carve = std::min(carve, room_m / amp_scale);
        }
        h -= carve;
    }
    /* Alpine glacial carve: U-profile troughs (flat floor, steep walls) cut into
       the same crease network, but only above the snowline so upper slopes and
       basin heads become cirques and u-shaped valleys. */
    if (s.glacial_depth > 0.0f && nrun > 2) {
        const float amp_scale = s.amplitude / 2.28f;
        const float alt_m = h * amp_scale - s.sea_level;
        const float line = std::max(s.glacial_snowline, 1.0f);
        const float ramp = std::max(0.30f * line, 150.0f);
        const float gate = glm::smoothstep(line, line + ramp, alt_m);
        if (gate > 0.0f) {
            const int maxl = std::clamp(s.glacial_levels, 1, kMaxTerrainOctaves);
            const float scale = std::max(s.glacial_scale, 0.05f);
            const float log2scale = std::log2(scale);
            const float gw = std::max(s.glacial_width, 0.05f);
            const glm::vec3 gq = qw * scale + glm::vec3(61.3f, 29.7f, 5.1f);
            glm::vec3 gp = gq * 8.0f;
            float gsum = 0.0f, amp = 1.0f;
            for (int k = 0; k < maxl; k++, gp *= 2.0f, amp *= s.persistence) {
                const float eff = (float)(k + 2) + log2scale;
                const float w = glm::clamp(feature_fade - eff, 0.0f, 1.0f);
                if (!(w > 0.0f)) { break; }
                const float n = glm::simplex(gp);
                const float x = glm::clamp(std::fabs(n) / gw, 0.0f, 1.0f);
                const float r = 1.0f - x * x;
                gsum += w * amp * r;
            }
            const float p = s.persistence;
            const float gnorm = (std::fabs(1.0f - p) > 1e-4f)
                ? (1.0f - std::pow(p, (float)maxl)) / (1.0f - p) : (float)maxl;
            const float g = (gnorm > 0.0f) ? gsum / gnorm : 0.0f;
            float carve = s.glacial_depth * gate * g;
            if (s.has_sea) {
                const float room_m = std::max(0.0f,
                                              alt_m - s.shelf_floor_m);
                carve *= glm::smoothstep(0.0f, 80.0f, room_m);
                carve = std::min(carve, room_m / amp_scale);
            }
            h -= carve;
        }
    }
    /* Cliffs/mesas: quantize the relief into warped benches with steep risers;
       fade by step/cell so coarse LOD patches stay smooth and never alias. */
    if (s.terrace_step > 0.0f && nrun > 0) {
        assert(s.amplitude > 0.0f);
        const float amp_scale = s.amplitude / 2.28f;
        const float step_h = s.terrace_step / amp_scale;
        const float cell_m = (float)t.radius
            / (2.0f * std::max(s.frequency, 0.01f) * std::exp2(feature_fade + 1.0f));
        const float res = s.terrace_step / std::max(cell_m, 1e-3f);
        const float fadeT = glm::smoothstep(1.5f, 4.0f, res);
        if (fadeT > 0.0f) {
            const float warpN = (nrun > 1) ? (0.7f * nz[0] + 0.3f * nz[1]) : nz[0];
            const float W = step_h * s.terrace_warp * warpN;
            const float u = (h + W) / step_h;
            const float fl = std::floor(u);
            const float tprof = glm::smoothstep(0.40f, 0.60f, u - fl);
            float ht = (fl + tprof) * step_h - W;
            float mask = 1.0f;
            if (s.has_sea) {
                const float floor_h = (s.sea_level + s.shelf_floor_m) / amp_scale;
                mask = glm::smoothstep(0.0f, step_h, h - floor_h);
                ht = std::max(ht, floor_h);
            }
            h = glm::mix(h, ht, s.terrace_strength * fadeT * mask);
        }
    }
    /* Dunes: asymmetric ridges on low ground in patchy fields, band-limited
       by wavelength/cell so the ripple fades out on coarse patches. */
    if (s.dune_height > 0.0f && nrun > 0) {
        const float amp_scale = s.amplitude / 2.28f;
        const float cell_m = (float)t.radius
            / (2.0f * std::max(s.frequency, 0.01f) * std::exp2(feature_fade + 1.0f));
        const float res = s.dune_wavelength / std::max(cell_m, 1e-3f);
        const float fadeD = glm::smoothstep(2.0f, 6.0f, res);
        if (fadeD > 0.0f) {
            const float theta = std::acos(glm::clamp(
                glm::dot(p, s.dune_axis), -1.0f, 1.0f));
            float cycles = theta * (float)t.radius
                         / std::max(s.dune_wavelength, 1.0f);
            const float wn = (nrun > 5) ? (0.6f * nz[4] + 0.4f * nz[5])
                           : (nrun > 1) ? nz[1] : nz[0];
            cycles += 0.8f * wn;
            const float f = cycles - std::floor(cycles);
            const float crestVar = (nrun > 6) ? (0.75f + 0.25f * nz[6]) : 1.0f;
            const float prof = glm::smoothstep(0.0f, 0.72f, f)
                             * (1.0f - glm::smoothstep(0.72f, 1.0f, f))
                             * crestVar;
            const float low = 1.0f - glm::smoothstep(0.22f, 0.50f, h);
            const float patch = (nrun > 2)
                ? glm::smoothstep(-0.35f, 0.15f, 0.55f * nz[1] + 0.45f * nz[2])
                : 1.0f;
            h += (s.dune_height / amp_scale) * prof * low * patch * fadeD;
        }
    }
    float relief = h * (s.amplitude / 2.28f);
    if (s.volcanoes) {
        relief += terrainVolcanoDelta(s, p, feature_fade, nz, nrun);
    }
    if (s.craters) { relief += terrainCraterDelta(s, p, feature_fade); }
    if (s.shelf_height > 0.0f && s.has_sea) {
        relief = s.sea_level + shelfOffset(relief - s.sea_level,
                                           s.shelf_height, s.shelf_strength);
    }
    return relief;
}

/* Height (m, from the body center) at a unit direction, band-limited by `fade`.
   A Flat-sea body clamps its sea floor to sea_level: the clamp IS the sea, so
   physics, spawning and rendering agree. A Mesh-sea body keeps true relief.
   DOUBLE: float at 6.371e6 m has 0.5 m ULP, which rounds the relief away before
   any anchor subtraction can recover it (#1567). */
inline double terrainHeightFade(const glm::vec3& p, const TerrainParams& t,
                               float fade, float feature_fade = -1.0f) {
    const Surface &s = t.surface;
    if (s.bands) {
        return (double)t.radius;
    }
    float relief = terrainRelief(p, t, fade, feature_fade);
    if (s.ocean_mode == OceanMode::Flat && s.has_sea && relief < s.sea_level) {
        relief = s.sea_level;
    }
    return (double)t.radius + (double)relief;
}

/* terrainHeight's fade IS this surface's octave ceiling, so a term authored ABOVE
   surface.octaves (micro) is dead data unless the ceiling follows it: the mesh at
   depth would draw metres that physics, the surfmap and the bake never query. */
inline int terrainOctaveCeil(const Surface &s) {
    const int oct = std::min(s.octaves, kMaxTerrainOctaves);
    if(s.heightmap && s.micro_amplitude > 0.0f && s.micro_octaves > 0) {
        return std::min(oct + s.micro_octaves, kMaxTerrainOctaves);
    }
    return oct;
}

/* Full-detail height (every octave): what physics, spawning, shadows and the
   surface map query. The octave ceiling bounds the noise; local features
   (craters, volcanoes, dunes, terraces) fade at the law leaf depth so they
   agree with the rendered/collider mesh. Defined after the depth helpers. */
inline double terrainHeight(const glm::vec3& p, const TerrainParams& t);

/* One Flat-sea colour for both the 3D bake and the atlas picture (#1584).
   One-sided: the tint only darkens with depth. It was written against datum-shoal
   cells painting bright plateaus; the bake now lifts every cell off the datum. */
inline float seaShelfFactor(const Surface &s, const glm::vec3 &dir) {
    if (s.sea_shelf_depth <= 0.0f || !s.heightmap) { return 1.0f; }
    const float depth = std::max(0.0f, s.sea_level - s.heightmap->sample(dir));
    return 1.0f - 0.45f * std::clamp(depth / s.sea_shelf_depth, 0.0f, 1.0f);
}

inline glm::vec3 seaColorAt(const Surface &s, const glm::vec3 &dir) {
    return s.sea_color * seaShelfFactor(s, dir);
}

/* The chroma mix both colour paths apply. `2W*(sum/6)` is `W*mean`, so W = 0.5 keeps
   each colour's brightness and costs only its chroma -- which is why no mean-albedo
   check ever noticed, and why #1623 had to bill the colour histogram instead. */
inline glm::vec3 colourWash(const COLOUR &c, float W) {
    const float brightness = (c.r + c.g + c.b) / 6;
    return (1.0f - W) * glm::vec3(c.r, c.g, c.b)
         + (2.0f * W) * glm::vec3(brightness, brightness, brightness);
}

// What stands under the fade line. Defined below, next to the biome law it reads (#1634).
inline float paletteLatFloorM(const Surface &s, float latk);

/* How much of the latitude ramp paints this ground: the authored weight at the sea, none
   at the fade line. That line rises as latk^4 toward palette_lat_alt_polar and never below
   paletteLatFloorM() -- the biome law's own ceiling (#1599, #1633, #1634). */
inline float paletteLatWeight(const Surface &s, float latk, float asl,
                              float *fade_top = nullptr) {
    if(s.palette_lat.empty() || s.palette_lat_w <= 0.0f) { return 0.0f; }
    if(s.palette_lat_alt <= 0.0f) { return s.palette_lat_w; }   // no fade line: always blends
    const float k2 = latk * latk;
    const float rise = s.palette_lat_alt_polar > 0.0f
        ? s.palette_lat_alt + (s.palette_lat_alt_polar - s.palette_lat_alt) * k2 * k2
        : s.palette_lat_alt;
    const float top = std::max(rise, paletteLatFloorM(s, latk));
    if(fade_top) { *fade_top = top; }
    return s.palette_lat_w * (1.0f - std::clamp(asl / top, 0.0f, 1.0f));
}

/* --ground-colour reads which law painted a point. An out-param rather than a second
   copy of the arithmetic, so the probe cannot drift from the law it inspects (#1633). */
struct ColourTrace {
    float tt = -1.0f;        // [0,1] the height palette key; -1 = no authored palette
    float lat_w = 0.0f;      // latitude ramp's blend weight here
    glm::vec3 height_color{};  // before the latitude blend
    glm::vec3 lat_color{};     // what the latitude ramp would say
    bool sea = false;        // below the datum: sea colour (Flat) or sea-toned floor
};

/* The surface color at a unit direction in the body's rotating frame: the exact
   per-vertex color the grid bakes. Height is FULL detail even on coarse grids (a
   fade would shift palette bands between LOD depths); only the color JITTER is
   band-limited. The H spelling's `height` MUST be what terrainHeight(p, t)
   answers -- the sea test and the palette both key on it (#841). */
inline glm::vec3 terrainSurfaceColorH(const glm::vec3& p, const TerrainParams& t,
                                      double height, float jitter_scale = -1.0f,
                                      ColourTrace *trace = nullptr) {
    const Surface &s = t.surface;
    if (s.bands) {
        return colourWash(s.BandColor(p), s.colour_wash);
    }

    // color jitter so wide palette bands don't look flat
    if (jitter_scale <= 0.0f) {
        jitter_scale = t.radius;
    }
    const float jitter =
        glm::simplex((s.seed_rot * p) * jitter_scale + terrain_noise_off) * 50.0f;
    /* Regional drift: two coarse octaves on the palette key (fixed in body space,
       depth-independent) so a flat lowland reads as patches of nearby colours rather
       than one band. A share of max_height, so it scales with the body's relief. */
    const float drift =
        (glm::simplex((s.seed_rot * p) * 64.0f + 1.7f * terrain_noise_off) * 0.050f
         + glm::simplex((s.seed_rot * p) * 192.0f - 0.9f * terrain_noise_off) * 0.020f)
        * std::max(1.0f, s.max_height);
    const float h = (float)height + jitter + drift;

    COLOUR c;
    float tt = -1.0f;
    if (s.palette.empty()) {
        // no palette: the type-based default from load_system
        assert(t.colour_func != nullptr);
        c = (*t.colour_func)(h, t.radius - 1, t.radius + 3000);
    } else {
        const float sea_r = (float)t.seaLevelRadius();
        tt = (h - sea_r) / s.max_height;
        c = s.PaletteColor(tt);
    }

    // One wash for both colour paths, so the dial cannot miss one of them (#1623).
    glm::vec3 color = colourWash(c, s.colour_wash);

    /* Height says snow or rock; latitude says desert, steppe, forest, tundra. On a
       body whose map is geographic, latitude is free (same frame as the texels), so
       the low country -- where the height ramp has nothing to say -- gets a colour. */
    if (trace) { trace->tt = tt; trace->height_color = color; }
    if (!s.palette_lat.empty() && s.palette_lat_w > 0.0f) {
        // |sin(geographic latitude)| == |unit y|, the key BandColor uses, so there is
        // no asin() for the sea to pay and then throw away.
        const float latk = std::clamp(std::fabs(p.y), 0.0f, 1.0f);
        const float w = paletteLatWeight(s, latk,
                                         (float)height - (float)t.seaLevelRadius());
        if (w > 0.0f) {
            const glm::vec3 latc = paletteAt(s.palette_lat, latk);
            color = glm::mix(color, latc, w);
            if (trace) { trace->lat_w = w; trace->lat_color = latc; }
        } else if (trace) {
            // The ramp's promise where the fade line has already let go of this ground.
            trace->lat_color = paletteAt(s.palette_lat, latk);
        }
    }

    /* Below the datum the body paints its own sea: Flat takes seaColorAt (the
       clamp IS the sea), Mesh darkens the floor the shell blends over (#1703).
       Full height detail here, while the clamp runs band-limited, is #193's fix. */
    if (s.has_sea && height <= (float)t.seaLevelRadius()) {
        if (s.ocean_mode == OceanMode::Flat) {
            color = seaColorAt(s, p);
        } else {
            // Mesh sea: the shell blends over the floor, so paint it sea-toned.
            const float depth = std::clamp(
                ((float)t.seaLevelRadius() - (float)height)
                / std::max(s.max_height, 1.0f), 0.0f, 1.0f);
            color = glm::mix(s.sea_color, s.sea_color * 0.25f, depth);
        }
        if (trace) { trace->sea = true; }
    }
    return color;
}

/* Same picture, measuring its own height. */
inline glm::vec3 terrainSurfaceColor(const glm::vec3& p, const TerrainParams& t,
                                     float jitter_scale = -1.0f) {
    return terrainSurfaceColorH(p, t, terrainHeight(p, t), jitter_scale);
}

/* Slope/curvature overlay shared by the bake and probes: `slope` = 1 - cos(tilt),
   `concavity` = (4-neighbour mean - h)/step (>0 in a pit). Steep ground desaturates
   toward rock; concave ground loses AO. */
inline glm::vec3 terrainMaterialColor(const glm::vec3 &base, float slope,
                                      float concavity) {
    const float luma = glm::dot(base, glm::vec3(0.299f, 0.587f, 0.114f));
    const glm::vec3 rock = glm::mix(base, glm::vec3(luma), 0.62f) * 0.80f
                         + glm::vec3(0.035f, 0.030f, 0.025f);
    const float rock_w = glm::smoothstep(0.045f, 0.18f, slope);
    const float ao = 1.0f
        - 0.40f * glm::clamp(concavity * 1.2f, 0.0f, 1.0f);
    return glm::clamp(glm::mix(base, rock, rock_w) * ao,
                      glm::vec3(0.0f), glm::vec3(1.0f));
}

/* Slope and concavity at one direction from the full-detail field, for the
   probes. The mesh measures the same two from its own band-limited grid cells
   (buildGridGeom), so the two agree to the cell, not to the bit. */
inline void terrainMaterialAt(const glm::vec3 &p, const TerrainParams &t,
                              double height, float &slope, float &concavity) {
    slope = 0.0f;
    concavity = 0.0f;
    if(!(t.radius > 0.0f)) { return; }
    const glm::vec3 up = glm::normalize(p);
    const glm::vec3 ref = std::fabs(up.y) < 0.9f
        ? glm::vec3(0.0f, 1.0f, 0.0f) : glm::vec3(1.0f, 0.0f, 0.0f);
    const glm::vec3 t1 = glm::normalize(glm::cross(up, ref));
    const glm::vec3 t2 = glm::cross(up, t1);
    const float eps = glm::clamp(2.0f / t.radius, 1e-5f, 1e-2f);
    auto H = [&](float a, float b) {
        return terrainHeight(glm::normalize(up + t1 * a + t2 * b), t);
    };
    const double xp = H(eps, 0.0f), xm = H(-eps, 0.0f);
    const double yp = H(0.0f, eps), ym = H(0.0f, -eps);
    const double step = (double)t.radius * (double)eps;
    const float gx = (float)((xp - xm) / (2.0 * step));
    const float gy = (float)((yp - ym) / (2.0 * step));
    const float g2 = gx * gx + gy * gy;
    slope = 1.0f - 1.0f / std::sqrt(1.0f + g2);
    concavity = (float)((0.25 * (xp + xm + yp + ym) - height) / step);
}

// ---------------------------------------------------------------------------
// Biomes: named regions of a body's own land, cut at percentiles of it (#1607).
// SOLID bodies only (#52); classify only a body you know is ready (#54).
// ---------------------------------------------------------------------------

enum class Biome : unsigned char {
    None,      // banded gas giant: no solid surface to stand on
    Ocean,
    Lowland,
    Midlands,
    Mountain,
    Desert,    // the latitude ramp's dry stop (#1607)
    Polar,     // ... and its ice stop
};

/* What the body's OWN latitude colour ramp says the ground is, at latk = |sin(lat]| (#1607).
   Read at the ramp's full weight, not at the height-faded blend the painter uses, so a belt's
   word holds at any height -- which is where the plateau disagreement of #1633 lives. */
inline Biome climateFromLatk(float latk, const Surface &s) {
    if(s.palette_lat.empty() || s.palette_lat_w <= 0.0f) { return Biome::None; }
    const glm::vec3 c = paletteAt(s.palette_lat, std::clamp(latk, 0.0f, 1.0f));
    if(c.x > 0.55f && c.y > 0.55f && std::fabs(c.x - c.y) < 0.08f
       && std::fabs(c.y - c.z) < 0.08f) { return Biome::Polar; }   // bright, colourless
    if(c.x > 0.45f && c.x > c.y && c.y >= c.z && c.x - c.z > 0.18f) { return Biome::Desert; }
    return Biome::None;
}

/* The floor under the latitude ramp's fade line (#1634): the p95 cut at which the buckets
   above stop naming a climate, or the top of the terrain where they say `polar`, which has
   no ceiling. The why is in "Colour" in docs/terrain.md. */
inline float paletteLatFloorM(const Surface &s, float latk) {
    if(s.palette_lat_floor >= 0.0f) { return s.palette_lat_floor; }   // pinned; 0 = none
    if(climateFromLatk(latk, s) == Biome::Polar) { return s.max_height; }
    return s.biome_high_m;
}

/* Altitude above SEA level [m] (negative = below). Dry bodies have no ocean. The
   buckets cut at percentiles of the land a body has, not fractions of max_height:
   that ceiling left Earth's mountains at 0.04% of the surface (#1607). */
inline Biome biomeFromAltitude(double alt, float latk, const Surface &s) {
    if(s.bands) { return Biome::None; }
    if(s.has_sea && alt <= 0.0) { return Biome::Ocean; }
    if(s.biome_high_m <= 0.0f) { return Biome::Lowland; }
    const Biome cl = climateFromLatk(latk, s);
    // An ice sheet stands ABOVE the p95 cut and is still ice; a dry latitude under a
    // rock ceiling is rock, which is what the height ramp paints there.
    if(cl == Biome::Polar) { return Biome::Polar; }
    if(alt >= (double)s.biome_high_m) { return Biome::Mountain; }
    if(cl == Biome::Desert) { return Biome::Desert; }
    if(alt >= (double)s.biome_mid_m) { return Biome::Midlands; }
    return Biome::Lowland;
}

// Biome at a unit direction in the body's rotating frame (full-detail height).
inline Biome biomeAt(const glm::vec3 &p, const TerrainParams &t) {
    const double alt = (double)terrainHeight(p, t) - t.seaLevelRadius();
    // The same key the colour ramps on: |sin(geographic lat)| == |unit y|.
    return biomeFromAltitude(alt, std::clamp(std::fabs(p.y), 0.0f, 1.0f), t.surface);
}

// The biome's display name (the UI readouts).
inline const char *biomeName(Biome b) {
    switch(b) {
    case Biome::Ocean:    return "ocean";
    case Biome::Lowland:  return "lowlands";
    case Biome::Midlands: return "midlands";
    case Biome::Mountain: return "mountains";
    case Biome::Desert:   return "desert";
    case Biome::Polar:    return "polar";
    default:              return "none";
    }
}

// Elevation palette samplers, one per body type (load_system assigns colour_func).
inline COLOUR GetColourMoon(float v, float vmin, float vmax) {
    return { 0.5, 0.5, 0.5 };
}

inline COLOUR GetColourSun(float v, float vmin, float vmax) {
    return { 1.0, 1.0, 0.0 };
}

inline COLOUR GetColourEarth(float v, float vmin, float vmax)
{
    COLOUR c = {1.0,1.0,1.0}; // white
    float dv;

    if (v < vmin)
        v = vmin;
    if (v > vmax)
        v = vmax;
    dv = vmax - vmin;

    const int factor = 3;

    if (v < (vmin + 0.25 * dv)) {
        c.r = 0;
        c.g = factor * (v - vmin) / dv;
    } else if (v < (vmin + 0.5 * dv)) {
        c.r = 0;
        c.b = 1 + factor * (vmin + 0.25 * dv - v) / dv;
    } else if (v < (vmin + 0.75 * dv)) {
        c.r = factor * (v - vmin - 0.5 * dv) / dv;
        c.b = 0;
    } else {
        c.g = 1 + 2 * (vmin + 0.75 * dv - v) / dv;
        c.b = 0;
    }

    return(c);
}

/* A patch's characteristic size on the UNIT sphere (x radius = metres): the mean
   of its four edge chords. Corner-symmetric because the midpoint scheme leaves
   unequal edges, which biased the LOD threshold between siblings. */
inline double patchWidthUnit(const glm::vec3 &v0, const glm::vec3 &v1,
                             const glm::vec3 &v2, const glm::vec3 &v3) {
    return 0.25 * ((double)glm::length(v1 - v0) + (double)glm::length(v2 - v1)
                 + (double)glm::length(v3 - v2) + (double)glm::length(v0 - v3));
}

// ---------------------------------------------------------------------------
// The patch grid
// ---------------------------------------------------------------------------

// Bilinear point on the quad (v0, v1, v2, v3) at (x, y) in [0,1]^2, normalized
// onto the sphere. Tolerates x/y slightly outside [0,1]: the heightfield there is
// the same analytic function the neighbour patch bakes, so seam normals match.
inline glm::vec3 terrainSpherePoint(const glm::vec3& v0, const glm::vec3& v1,
                                    const glm::vec3& v2, const glm::vec3& v3,
                                    const float x, const float y)
{
    return glm::normalize(v0 +
                          x * (1.0f - y) * (v1 - v0) +
                          x * y * (v2 - v0) +
                          (1.0f - x) * y * (v3 - v0));
}

/* Double spelling of the same bilinear+normalize, for the bake. Float32 here rounds
   the DIRECTION, and a direction's ULP times the radius is 0.4 m on Earth (#1567). */
inline glm::dvec3 terrainSpherePointD(const glm::vec3& v0, const glm::vec3& v1,
                                      const glm::vec3& v2, const glm::vec3& v3,
                                      const double x, const double y)
{
    const glm::dvec3 a(v0), b(v1), c(v2), e(v3);
    return glm::normalize(a + x * (1.0 - y) * (b - a)
                        + x * y * (c - a) + (1.0 - x) * y * (e - a));
}

// The octave fade for one grid cell: keep wavelengths >= 2 cells (Nyquist),
// boundary octave partially weighted. A zero/tiny cell = "resolve everything".
inline float terrainGridFade(float cell_angle, float frequency) {
    if (!(cell_angle > 0.0f) || !std::isfinite(cell_angle)) {
        return 1e30f;
    }
    return std::log2(1.0f / (2.0f * cell_angle * frequency)) - 1.0f;
}

/* The nominal cell angle of every patch at a subdivision depth: the root cube-face
   edge (acos 1/3) halved per level, over the grid's cells. One spelling, so the
   audit can report the same cell the fade law reads. */
inline float terrainDepthCellAngle(int depth, int grid_size) {
    const float root_angle = 1.2309594f;   // acos(1/3), root cube-face edge
    return root_angle / (float)(1 << (depth - 1)) / (float)(grid_size - 1);
}

/* The fade for every patch at a subdivision depth. Heights must be a pure function
   of (position, depth) or neighbours disagree on a shared edge, hence the nominal
   cell angle rather than the patch's own. */
inline float terrainDepthFade(int depth, int grid_size, float frequency) {
    return terrainGridFade(terrainDepthCellAngle(depth, grid_size), frequency);
}

/* Patch grid edge, and the depth a body's ROOT patches sit at: buildGridGeom() and
   BuildRootGeoms() must agree on both, so neither spells them as a bare literal. */
constexpr int kGridVerts = 49;
constexpr int kRootGridDepth = 1;

// --terrain-depth: pin every body's leaf depth past the cap, so what a deeper leaf
// buys and costs is measured rather than argued (#1568). 0 = the law below.
inline int terrain_depth_override = 0;

/* --terrain-collider-depth: the depth that holds the Bullet mesh, separate from the
   visual cap (#1576). 0 = the body's law depth, which is how it ships. */
inline int terrain_collider_depth = 0;

/* The leaf depth a body of this radius gets: one extra level per radius doubling. The
   formula's own value at 600 km is 14; the [8,14] cap is a cost cap, not the numerical one
   the skirt used to need -- per-level cost and payoff are in terrain-quality 4.6. */
inline int terrainLeafDepthLaw(float radius) {
    int md = 14 + (int)llround(std::log2((double)radius / 600.0e3));
    if (md < 8) { md = 8; }
    if (md > 14) { md = 14; }
    return md;
}

inline float terrainLawFeatureFade(float radius, const Surface &s) {
    return terrainDepthFade(terrainLeafDepthLaw(radius), kGridVerts,
                            s.frequency);
}

inline double terrainHeight(const glm::vec3& p, const TerrainParams& t) {
    return terrainHeightFade(p, t, (float)terrainOctaveCeil(t.surface),
                             terrainLawFeatureFade(t.radius, t.surface));
}

/* One surface: the hull rides the level the leaves cap at, so Bullet and the analytic
   ground laws cannot disagree. The 12 clamp this replaces left the ground coarser than
   the picture and cost #1688 #1692 #1693 #1694; counts and cost in docs/terrain-quality.md. */
inline int terrainColliderDepthLaw(float radius) {
    return terrainLeafDepthLaw(radius);
}

// --terrain-depth moves the cap; the collider does not follow it (#1576).
inline int terrainLeafDepth(float radius) {
    if(terrain_depth_override > 0) { return terrain_depth_override; }
    return terrainLeafDepthLaw(radius);
}

/* The depth carrying the Bullet hull: the dial, else the LAW depth, so a deeper
   --terrain-depth measures mesh without moving the ground a hull stands on (#1576).
   The clamp guards an over-ask, which would else read as zero ground. */
inline int terrainColliderDepth(int law_depth, int cap_depth, int dial) {
    return dial > 0 ? std::min(dial, cap_depth) : std::min(law_depth, cap_depth);
}

/* The patch CHORD that a depth's nominal cell implies: kGridVerts-1 cells across,
   spelled as a chord because that is the unit GeoPatch::width_m bills in. The probe
   and the unit test pinning real-vs-nominal patch size both need it. */
inline double terrainNominalPatchChord(int depth, double radius) {
    const double arc = (double)terrainDepthCellAngle(depth, kGridVerts)
                     * (kGridVerts - 1);
    return 2.0 * std::sin(arc * 0.5) * radius;
}

// One terrain-grid vertex (the GL-free half of Mesh's PosNorColVertex).
// aux: (palette key tt, full height ASL [m], concavity, sea shelf factor) for
// the fragment-shader colour law; color stays the baked probe/fallback colour.
struct TerrVert {
    glm::vec3 pos;
    glm::vec3 normal;
    glm::vec3 color;
    glm::vec4 aux = glm::vec4(0.0f);

    TerrVert() {}
    TerrVert(const glm::vec3& p, const glm::vec3& n, const glm::vec3& c)
        : pos(p), normal(n), color(c) {}
};

/* The grid a GeoPatch draws: size x size terrain vertices (or (size+2)^2 with the
   skirt ring) + indices. num_inner != 0 => the first num_inner indices are the
   terrain, the tail the skirt.
   Positions are ANCHOR-RELATIVE (`anchor` subtracted, added back in double only):
   a body-centred float32 vertex rounds at ULP(radius). */
struct GridGeom {
    std::vector<TerrVert> verts;
    std::vector<unsigned int> indices;
    unsigned int num_inner = 0;
    glm::dvec3 anchor = glm::dvec3(0.0);   // body-frame [m]; verts are relative
    /* [m] max-min band-limited height across the INNER grid. A cull sphere centred on the
       patch's mean radius has to carry this or relief pokes out of it (#1687). */
    double relief_m = 0.0;
    /* [m] the mesh radius floor and the top of the aux.y span, across the INNER grid.
       aux.y keeps full-detail relief while the mesh band-limits it, so the sea-mask
       cull (#1704) cannot live off one height. */
    double height_lo = 0.0;
    float aux_asl_hi = 0.0f;
};

/* Can the land veto (#1703) change a pixel this patch draws? aux.y is what the mask
   discards on, so the vertex max is the fragment max. The floor test is camera-sided:
   under the datum the sea wins its own depth test, so the mask is all that remains. */
inline bool landMaskMatters(float aux_asl_hi, double height_lo, double width_m,
                            double sea_r, bool cam_outside_sea)
{
    if(aux_asl_hi <= 0.0f) { return false; }
    if(cam_outside_sea && height_lo > sea_r + width_m) { return false; }
    return true;
}

// The colour digest #1638 pairs: a patch stores this as it bakes and a probe
// re-bakes and recomputes it, same order and accumulation, so only a params
// difference between the two paths can separate them.
inline glm::vec3 gridColourMean(const GridGeom &g) {
    double rs = 0.0, gs = 0.0, bs = 0.0;
    for(const TerrVert &v : g.verts) { rs += v.color.r; gs += v.color.g; bs += v.color.b; }
    if(g.verts.empty()) { return glm::vec3(0.0f); }
    const double n = (double)g.verts.size();
    return glm::vec3((float)(rs / n), (float)(gs / n), (float)(bs / n));
}

/* The patch grid (pure math; the GeoPatch ctor does the GL upload + Bullet
   collision). The skirt ring is one grid cell OUTSIDE the patch boundary, hiding
   cracks between neighbours at different depths; with backface culling it only
   rasterises at the limb. Every patch gets one, roots included. */
inline GridGeom buildGridGeom(const TerrainParams& t, bool has_skirt,
                              int depth, glm::vec3 p1, glm::vec3 p2,
                              glm::vec3 p3, glm::vec3 p4)
{
    GridGeom geom;
    // Grid size sets the on-screen triangle density; the patch COUNT comes from the
    // --terrain-px LOD budget.
    const int size = kGridVerts;
    const int off = has_skirt ? 1 : 0;
    const int edge = size + 2 * off;
    const float frac = 1.0f / (size - 1);

    // Sized for the skirted grid; a skirtless caller uses the first edge*edge.
    geom.verts.resize((size_t)edge * (size_t)edge);
    // Exact reserve: no geometric growth on the worker thread.
    geom.indices.reserve((size_t)(has_skirt ? edge - 1 : size - 1)
                         * (size_t)(has_skirt ? edge - 1 : size - 1) * 6);

    /* Band-limit the heightfield to this grid: the fade is the same on every patch
       at this depth, so seam heights and normals agree. Same for the color jitter. */
    const float fade = terrainDepthFade(depth, size, t.surface.frequency);
    const float jitter_scale =
        std::min(t.radius / 16.0f, std::pow(2.0f, fade - 2.0f));
    auto height_at = [&](const glm::vec3 &d) {
        // The field's query takes a float direction: <=0.4 m of lateral displacement
        // on Earth. Left float, since TerrVert::dir is float whatever the sample does.
        return terrainHeightFade(d, t, fade);
    };
    /* Vertices stay truthful: no chord-sag lift. The coast comes from aux.y's zero
       contour, not from pushing coarse land over the sea sphere -- the lift cost the
       coastal lowlands and could not be per-cell without cracking seams (#1703). */

    // The patch anchor (see GridGeom): quad centroid at the band-limited height.
    const glm::dvec3 cdir = glm::normalize(glm::dvec3(p1) + glm::dvec3(p2)
                                         + glm::dvec3(p3) + glm::dvec3(p4));
    const glm::dvec3 anchor = cdir * height_at(glm::vec3(cdir));
    geom.anchor = anchor;
    auto anchored = [&](const glm::dvec3 &d, double h) {
        return glm::vec3(d * h - anchor);
    };

    /* Directions and band-limited heights kept for the normal + material pass:
       slope and concavity come from these cells, so same-depth neighbours agree. */
    std::vector<glm::vec3> dirs((size_t)size * size);
    std::vector<double> cell_h((size_t)size * size);
    double h_lo = 0.0, h_hi = 0.0;
    for (int i = 0; i < size; i++) {
        for (int j = 0; j < size; j++) {
            const glm::dvec3 dd = terrainSpherePointD(p1, p2, p3, p4,
                                                      i * (double)frac,
                                                      j * (double)frac);
            const glm::vec3 d = (glm::vec3)dd;
            const double height = height_at(d);
            dirs[(size_t)i * size + j] = d;
            cell_h[(size_t)i * size + j] = height;
            if(i == 0 && j == 0) { h_lo = height; h_hi = height; }
            else {
                h_lo = std::min(h_lo, height);
                h_hi = std::max(h_hi, height);
            }
            geom.verts[(size_t)(j + off) + (size_t)edge * (i + off)] =
                TerrVert(anchored(dd, height), d, glm::vec3(0.0f));
        }
    }
    geom.relief_m = h_hi - h_lo;
    geom.height_lo = h_lo;

    /* Normals + material: central differences. Stencils past the patch sample the
       band-limited heightfield one cell outside -- same-depth neighbours use the
       same fade, so seam normals and material colours match. */
    auto pos_at = [&](float u, float v) {
        const glm::dvec3 d = terrainSpherePointD(p1, p2, p3, p4, u, v);
        return anchored(d, height_at((glm::vec3)d));
    };
    auto h_cell = [&](int pi, int pj) -> double {
        if (pi >= 0 && pi < size && pj >= 0 && pj < size) {
            return cell_h[(size_t)pi * size + pj];
        }
        const glm::dvec3 dd = terrainSpherePointD(p1, p2, p3, p4,
                                                  pi * (double)frac,
                                                  pj * (double)frac);
        return height_at((glm::vec3)dd);
    };
    const double cell_m = std::max(1e-6, patchWidthUnit(p1, p2, p3, p4)
                                          * (double)t.radius / (double)(size - 1));
    const Surface &surf = t.surface;
    const float sea_r = (float)t.seaLevelRadius();
    float asl_hi = 0.0f;   // what the mask's discard actually reads
    for (int i = off; i < off + size; i++) {
        for (int j = off; j < off + size; j++) {
            const int pi = i - off, pj = j - off;
            // x along j, y along i: the cross product sign matters for lighting
            const glm::vec3 x1 = (j - 1 >= off)
                ? geom.verts[(size_t)(j-1) + (size_t)i*edge].pos
                : pos_at((i - off) * frac, (j - 1 - off) * frac);
            const glm::vec3 x2 = (j + 1 < off + size)
                ? geom.verts[(size_t)(j+1) + (size_t)i*edge].pos
                : pos_at((i - off) * frac, (j + 1 - off) * frac);
            const glm::vec3 y1 = (i - 1 >= off)
                ? geom.verts[(size_t)j + (size_t)(i-1)*edge].pos
                : pos_at((i - 1 - off) * frac, (j - off) * frac);
            const glm::vec3 y2 = (i + 1 < off + size)
                ? geom.verts[(size_t)j + (size_t)(i+1)*edge].pos
                : pos_at((i + 1 - off) * frac, (j - off) * frac);
            const glm::vec3 n = glm::normalize(glm::cross(x2-x1, y2-y1));
            geom.verts[(size_t)j + (size_t)edge * (size_t)i].normal = -n;

            const float gx = (float)((h_cell(pi, pj + 1) - h_cell(pi, pj - 1))
                                     / (2.0 * cell_m));
            const float gy = (float)((h_cell(pi + 1, pj) - h_cell(pi - 1, pj))
                                     / (2.0 * cell_m));
            const float slope = 1.0f - 1.0f / std::sqrt(1.0f + gx * gx + gy * gy);
            const double h0 = cell_h[(size_t)pi * size + pj];
            const float concavity =
                (float)((0.25 * (h_cell(pi - 1, pj) + h_cell(pi + 1, pj)
                                 + h_cell(pi, pj - 1) + h_cell(pi, pj + 1))
                         - h0) / cell_m);
            const glm::vec3 d = dirs[(size_t)pi * size + pj];
            const double full_h = terrainHeight(d, t);
            /* aux.y must be the SIGNED height above sea level so the sea mask's
               zero contour cuts through coast triangles; Flat sea clamps the
               geometry to 0 and would turn the coast into the triangle grid. */
            float asl = (float)(full_h - (double)sea_r);
            if(surf.ocean_mode == OceanMode::Flat && surf.has_sea && !surf.bands) {
                asl = (float)((double)terrainRelief(
                                  d, t, (float)terrainOctaveCeil(surf),
                                  terrainLawFeatureFade(t.radius, surf))
                              - (double)surf.sea_level);
            }
            ColourTrace ctr;
            const glm::vec3 base = terrainSurfaceColorH(d, t, full_h,
                                                        jitter_scale, &ctr);
            const bool sea = surf.ocean_mode == OceanMode::Flat && surf.has_sea
                          && full_h <= (double)sea_r;
            const float shelf = sea ? seaShelfFactor(surf, d) : 1.0f;
            TerrVert &v = geom.verts[(size_t)j + (size_t)edge * (size_t)i];
            v.color = terrainMaterialColor(base, slope, concavity);
            v.aux = glm::vec4(ctr.tt, asl, concavity, shelf);
            if(pi == 0 && pj == 0) { asl_hi = asl; }
            else { asl_hi = std::max(asl_hi, asl); }
        }
    }
    geom.aux_asl_hi = asl_hi;

    /* Skirt ring: a 45° wall from the patch boundary, one grid cell on both legs,
       the flare hiding under the neighbouring surface. Normal/colour copy the
       adjacent edge vertex, hence this runs AFTER the normal pass. */
    if (has_skirt) {
        /* One cell of THIS patch, sized the way GeoPatch::width_m sizes itself; the
           acos(dot) spelling read zero -- docs/terrain.md 4, test 11c. */
        const double patch_w = patchWidthUnit(p1, p2, p3, p4);
        // Midpoint subdivision in float32 stops producing distinct corners deep in the
        // tree; that is what made the old wall vanish, so bill the assert here rather
        // than render a 0-wide skirt again.
        assert(patch_w > 0.0);
        auto skirt_vertex = [&](int i, int j, float u, float v, int si, int sj) {
            const TerrVert &src = geom.verts[(size_t)sj + (size_t)edge * (size_t)si];
            // Edge direction + radius recomputed analytically: src.pos is
            // anchor-relative, so its length is no longer the radius.
            const glm::dvec3 d_edge = terrainSpherePointD(p1, p2, p3, p4,
                                                          (si - off) * (double)frac,
                                                          (sj - off) * (double)frac);
            const double h_edge = height_at((glm::vec3)d_edge);
            // Outward edge tangent: one cell past the boundary, radial removed.
            const glm::dvec3 d_out = terrainSpherePointD(p1, p2, p3, p4, u, v);
            glm::dvec3 tang = d_out - d_edge;
            tang -= d_edge * glm::dot(tang, d_edge);
            tang = glm::normalize(tang);
            const float one_cell = (float)(patch_w * h_edge / (double)(size - 1));
            const float flare = one_cell;   // patch-proportional length
            const float drop = flare;       // 45° wall
            const glm::vec3 pos = anchored(d_edge, h_edge)
                                + (float)flare * (glm::vec3)tang
                                - drop * (glm::vec3)d_edge;
            geom.verts[(size_t)j + (size_t)edge * (size_t)i] =
                TerrVert(pos, src.normal, src.color);
            geom.verts[(size_t)j + (size_t)edge * (size_t)i].aux = src.aux;
        };
        for (int j = off; j < off + size; j++) {
            skirt_vertex(off - 1, j, -frac, (j - off)*frac, off, j);
            skirt_vertex(off + size, j, 1.0f + frac, (j - off)*frac, off + size - 1, j);
        }
        for (int i = off; i < off + size; i++) {
            skirt_vertex(i, off - 1, (i - off)*frac, -frac, i, off);
            skirt_vertex(i, off + size, (i - off)*frac, 1.0f + frac, i, off + size - 1);
        }
        // corners: duplicate the neighbouring skirt vertex
        geom.verts[(size_t)(off - 1) + (size_t)edge * (off - 1)] = geom.verts[(size_t)off + (size_t)edge * (off - 1)];
        geom.verts[(size_t)(off + size) + (size_t)edge * (off - 1)] = geom.verts[(size_t)(off + size - 1) + (size_t)edge * (off - 1)];
        geom.verts[(size_t)(off - 1) + (size_t)edge * (off + size)] = geom.verts[(size_t)off + (size_t)edge * (off + size)];
        geom.verts[(size_t)(off + size) + (size_t)edge * (off + size)] = geom.verts[(size_t)(off + size - 1) + (size_t)edge * (off + size)];
    }

    // Inner terrain quads first, then the skirt-ring quads: DrawSkirt() renders
    // only the tail, after the terrain has written depth.
    unsigned int i = 0;
    for (int y = off; y < off + size - 1; y++) {
        for (int x = off; x < off + size - 1; x++) {
            geom.indices.push_back((unsigned int)((y + 1) * edge + x + 1));
            geom.indices.push_back((unsigned int)(y * edge + x + 1));
            geom.indices.push_back((unsigned int)(y * edge + x));

            geom.indices.push_back((unsigned int)((y + 1) * edge + x));
            geom.indices.push_back((unsigned int)((y + 1) * edge + x + 1));
            geom.indices.push_back((unsigned int)(y * edge + x));
            i++;   // one quad (6 indices) per step
        }
    }
    geom.num_inner = has_skirt ? i * 6 : 0;
    if (has_skirt) {
        for (int y = 0; y < edge - 1; y++) {
            for (int x = 0; x < edge - 1; x++) {
                if (x >= off && x < off + size - 1 && y >= off && y < off + size - 1) {
                    continue;
                }
                geom.indices.push_back((unsigned int)((y + 1) * edge + x + 1));
                geom.indices.push_back((unsigned int)(y * edge + x + 1));
                geom.indices.push_back((unsigned int)(y * edge + x));

                geom.indices.push_back((unsigned int)((y + 1) * edge + x));
                geom.indices.push_back((unsigned int)((y + 1) * edge + x + 1));
                geom.indices.push_back((unsigned int)(y * edge + x));
            }
        }
    }

    return geom;
}

// ---------------------------------------------------------------------------
// The patch tree: subdivision geometry + the LOD measure (pure math, so tests can
// pin the numbers every subdivide/collapse decision is made from).
// ---------------------------------------------------------------------------

// The four children's corner quads: edge midpoints + the shared center cn,
// renormalized onto the unit sphere.
inline void subdivideCorners(const glm::vec3 &v0, const glm::vec3 &v1,
                             const glm::vec3 &v2, const glm::vec3 &v3,
                             glm::vec3 quad[4][4]) {
    const glm::vec3 v01 = glm::normalize(v0+v1);
    const glm::vec3 v12 = glm::normalize(v1+v2);
    const glm::vec3 v23 = glm::normalize(v2+v3);
    const glm::vec3 v30 = glm::normalize(v3+v0);
    const glm::vec3 cn  = glm::normalize(v0+v1+v2+v3);

    quad[0][0] = v0;  quad[0][1] = v01; quad[0][2] = cn;  quad[0][3] = v30;
    quad[1][0] = v01; quad[1][1] = v1;  quad[1][2] = v12; quad[1][3] = cn;
    quad[2][0] = cn;  quad[2][1] = v12; quad[2][2] = v2;  quad[2][3] = v23;
    quad[3][0] = v30; quad[3][1] = cn;  quad[3][2] = v23; quad[3][3] = v3;
}

/* Screen pixels per radian of a perspective camera whose fov is VERTICAL
   (camera.cpp's projection). A square patch subtends the same angle on both axes,
   so the aspect cancels: it must NOT appear here. */
inline double lodPxPerRad(int viewport_h, float fov_vertical) {
    return 0.5 * (double)viewport_h / std::tan((double)fov_vertical * 0.5);
}

/* The patch's projected screen extent [px]. Exact, not small-angle:
   tan(theta/2) == (width_m/2)/dist. Residual second-order error: curvature/tilt
   errs toward subdividing, slant range to the centroid errs against it off-axis. */
inline double lodPxWidth(double width_m, double dist, double px_per_rad) {
    return (width_m / dist) * px_per_rad;
}

/* The camera position in BODY-FIXED axes: `transform` carries the body's SPIN,
   and the patch corners/centroid are body-fixed, so a render-frame camera would
   measure to a phantom camera rotated away by the spin. */
inline glm::dvec3 cameraInBodyFrame(const glm::dmat4 &transform,
                                    const glm::dvec3 &cam_rf) {
    const glm::dmat3 rot(transform);
    return glm::transpose(rot) * (cam_rf - glm::dvec3(transform[3]));
}

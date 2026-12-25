// system.cpp -- the JSON star-system loader (see system.h).
#include "system.h"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <numbers>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>

#include <nlohmann/json.hpp>

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/transform.hpp>  // glm::rotate (updateChain)

#include "equirect.h"  // the (lon, lat) <-> direction convention
#include "insolation.h"  // starFromBody / subsolarLonLat: one star direction (#724)
#include "constants.h"  // kAirMolarMass / kAirGamma (the atmosphere defaults)
#include "orbit.h"  // railStateFromElements
#include "resdir.h"
#include "bodylimits.h"  // the derived shell + SOI laws + the ordering asserts
#include "solar.h"  // starLuminosity: the star's output, from its authored T (#687)
#include "vehicle.h"  // dragAtm: the one place a body's air becomes a profile (#687 audit)
#include "drag.h"     // airTemperature: the law for the air's own datum temperature

namespace {
// Advance just the parent chain of `f` to time t: the solar-day measure must not walk
// the whole forest. The root_* composition is the BODY-chain spelling -- it omits the
// parent-spin transport term Frame::UpdateRootRelative carries, zero for every body
// frame. A building node goes through its own law (#850).
void updateChain(Frame *f, double t) {
    if(f == nullptr) { return; }
    updateChain(f->parent, t);
    if(f->driven_tick) {
        f->driven_tick(f, t);
        f->rail_time = t;
        return;
    }
    if(f->parent != nullptr && !f->rotating) {
        if(f->orb_ang_speed != 0) {
            propagateKepler(f->orbit_pos0, f->orbit_vel0, f->parent_mu,
                            t, f->pos, f->vel);
        }
        f->root_pos = f->parent->root_orient * f->orient * f->pos
                    + f->parent->root_pos;
        f->root_vel = f->parent->root_orient * f->orient * f->vel
                    + f->parent->root_vel;
        f->root_orient = f->parent->root_orient * f->orient;
    } else if(f->rotating) {
        const double ang = std::fmod(f->rot_ang_speed * t, 2.0 * std::numbers::pi);
        f->orient = f->initial_orient * glm::dmat3(glm::rotate(ang, f->spin_axis));
        if(f->parent != nullptr) {
            f->root_pos = f->parent->root_orient * f->orient * f->pos
                        + f->parent->root_pos;
            f->root_vel = f->parent->root_orient * f->orient * f->vel
                        + f->parent->root_vel;
            f->root_orient = f->parent->root_orient * f->orient;
        }
    } else if(f->parent == nullptr) {
        // root: root_pos/root_orient stay at their load-time values
    }
    f->rail_time = t;
}

// Direction TOWARD the star in `body`'s rotating frame, at time t; false when there is
// no terminator. The frame arithmetic lives in insolation.h -- what this adds is the
// advance (the calendar asks what the frames hold at a time; the map bakes whatever
// they hold). getRotFrame() is not nullable, so only the two frames are guarded.
bool subsolarLonAt(TerrainBody *body, TerrainBody *sun,
                   double t, double &lon) {
    if(sun == nullptr || body == sun || body->frame == nullptr
       || sun->frame == nullptr) {
        return false;
    }
    updateChain(body->frame->getRotFrame(), t);
    updateChain(sun->frame, t);
    const StarFromBody sv = starFromBody(body->frame->root_pos,
                                         sun->frame->root_pos,
                                         body->frame->getRotFrame()->root_orient);
    if(!sv.valid) { return false; }
    double lat = 0.0;
    subsolarLonLat(sv, lon, lat);
    return true;
}

// Wrap to (-pi, pi].
double wrapPi(double a) {
    const double pi = std::numbers::pi;
    a = std::fmod(a + pi, 2.0 * pi);
    if(a < 0.0) { a += 2.0 * pi; }
    return a - pi;
}

} // namespace

double measureSolarDay(Frame *root, TerrainBody *body, TerrainBody *sun) {
    const double twopi = 2.0 * std::numbers::pi;
    const double sidereal =
        (body && body->rot_frame && body->rot_frame->rot_ang_speed > 0.0)
        ? twopi / body->rot_frame->rot_ang_speed
        : 0.0;
    if(sidereal <= 0.0 || body->frame == nullptr) { return 0.0; }

    // Probe over the HELIOCENTRIC year (the frame that directly orbits the
    // star), not the body's own period: a moon's local orbit does not close the
    // sun, so the answer wobbles with epoch. Not the first-return at t=0 either
    // (that walks the equation of time).
    Frame *helio = body->frame;
    while(helio->parent != nullptr && helio->parent->parent != nullptr) {
        helio = helio->parent;
    }
    double t_probe = sidereal;   // no solar orbit: the sun is fixed
    if(helio->orb_ang_speed > 0.0) {
        t_probe = twopi / helio->orb_ang_speed;
    }

    double lon0 = 0.0;
    if(!subsolarLonAt(body, sun, 0.0, lon0)) {
        return sidereal;   // no sun: solar day == sidereal
    }

    // Fine enough that the spin alone cannot alias across pi; the cap keeps a
    // long year cheap.
    const int n = (int)std::min(8192.0,
                     std::max(64.0, std::ceil(8.0 * t_probe / sidereal)));
    double lon_prev = lon0;
    double sweep = 0.0;
    for(int i = 1; i <= n; i++) {
        double lon = 0.0;
        const double t = t_probe * (double)i / (double)n;
        if(!subsolarLonAt(body, sun, t, lon)) { return sidereal; }
        sweep += wrapPi(lon - lon_prev);
        lon_prev = lon;
    }

    // |sweep| = 2pi * solar days per probe. A tiny sweep means the body is
    // locked to the sun: fall back to the sidereal day.
    if(std::fabs(sweep) < 1e-6) { return sidereal; }
    return t_probe * twopi / std::fabs(sweep);
}

/* A checked [r, g, b] triple (sea_color, atmosphere.color, clouds.color): the caller
   checked the array shape, this checks the elements. A channel outside [0..1] is a
   colour no shader can show; the message names body, key and channel -- the three
   things an author needs (#515's rule: nlohmann's own type_error names none). */
static glm::vec3 rgbFrom(const nlohmann::json &c, const std::string &body,
                         const std::string &what) {
    glm::vec3 out(0.0f);
    for(int ch = 0; ch < 3; ch++) {
        const double v = c[ch].is_number() ? c[ch].get<double>()
                                           : std::numeric_limits<double>::quiet_NaN();
        if(!(v >= 0.0 && v <= 1.0)) {
            throw std::runtime_error("system: '" + body + "': " + what
                                     + " channel " + std::to_string(ch)
                                     + " must be a finite number [0..1]");
        }
        out[ch] = (float)v;
    }
    return out;
}

/* The optional BLOCKS below are read behind a `contains(key) && <shape>()` guard, which
   used to make a wrong shape indistinguishable from no block at all: `"surface": "Mun"`
   deleted a planet's sea datum, air, palette and clouds and the world loaded as a bare
   rock with no line anywhere (#762). Absent is an author's choice; PRESENT-and-wrong is
   a typo, so refuse, naming body, key path and the JSON type found. Two entry points
   (expectObjectBlock / expectArrayBlock) rather than a shape flag: the call site says
   what the block is. */
[[noreturn]] static void refuseBlockShape(const nlohmann::json &v,
                                          const std::string &body,
                                          const std::string &key,
                                          const char *want) {
    throw std::runtime_error("system: '" + body + "': \"" + key + "\" is "
                             + v.type_name() + ", not an " + want
                             + " -- delete the key to leave the block out (#762)");
}
static void expectObjectBlock(const nlohmann::json &v, const std::string &body,
                              const std::string &key) {
    if(v.is_object()) { return; }
    refuseBlockShape(v, body, key, "object");
}
static void expectArrayBlock(const nlohmann::json &v, const std::string &body,
                             const std::string &key) {
    if(v.is_array()) { return; }
    refuseBlockShape(v, body, key, "array");
}

/* The KEY whitelist #760 asked for. A key this loader never reads is a key that does
   nothing, and the likeliest way to write one is a typo: `"surace"` costs a world its
   sea, air, palette and clouds; `"rotaiting"` gives it a day that never ends; every one
   loads green. Absent is an author's choice; PRESENT-and-unread refuses, naming body,
   key path and the keys that ARE read. An author's COMMENT key starts with `_` and
   stays free at every level. One table rather than a list per call site, so "not legal
   HERE" can name the level where it IS legal. Adding a key means adding it here AND
   reading it below; both are needed, and that is the point. */
static const char *const kRootKeys[]
    = { "bodies", "home", "soi_law", "skybox", "belts", "world_buildings",
        "world_buildings_files", "epoch_year", "epoch_utc", "note" };
static const char *const kBeltKeys[] = { "name", "inner", "outer" };
static const char *const kBodyKeys[]
    = { "name", "type", "radius", "mass", "science_mult", "transfer_dv", "seed",
        "has_sea", "orbits", "surface", "inertial", "rotating" };
static const char *const kSurfaceKeys[]
    = { "amplitude", "octaves", "persistence", "frequency", "detail_amplitude",
        "detail_ridged", "micro_amplitude", "micro_octaves", "micro_persistence",
        "relief_site_margin", "relief_site_floor",
        "relief_rough_ref",
        "relief_rough_floor", "relief_rough_cap",
        "heightmap", "palette", "palette_lat", "palette_lat_w",
        "palette_lat_alt", "palette_lat_alt_polar",
        "sea_level", "sea_color", "sea_density", "sea_shelf_depth",
        "sea_glint", "sea_waves", "ocean", "bands",
        "band_count", "temperature", "temperature_src", "albedo", "albedo_src",
        "even_share", "even_share_src", "lag_tau", "lag_tau_src", "atmosphere",
        "clouds", "rings", "hub_camera", "craters", "valleys", "terrace",
        "shelf", "dunes", "volcanoes", "glacial" };
static const char *const kHubCamKeys[] = { "pos", "fwd", "up", "fov" };
static const char *const kCraterKeys[]
    = { "count", "min_radius", "max_radius", "size_power", "depth", "rim",
        "rim_width", "peak", "peak_radius" };
static const char *const kValleyKeys[]
    = { "depth", "levels", "scale", "width" };
static const char *const kTerraceKeys[] = { "step", "strength", "warp" };
static const char *const kShelfKeys[] = { "height", "strength" };
static const char *const kDuneKeys[]
    = { "height", "wavelength", "wind_lon", "wind_lat" };
static const char *const kVolcanoKeys[]
    = { "count", "radius", "height", "caldera", "caldera_depth", "shape" };
static const char *const kGlacialKeys[]
    = { "depth", "levels", "scale", "width", "snowline" };
static const char *const kAtmoKeys[]
    = { "color", "thickness", "power", "intensity", "sea_level_pressure",
        "scale_height", "height", "air_follow", "composition", "layers", "wind",
        "wind_gen" };
static const char *const kGasKeys[] = { "gas", "fraction" };
static const char *const kLayerKeys[] = { "alt", "lapse", "T" };
static const char *const kCloudKeys[] = { "color", "height", "coverage", "freq",
                                          "drift" };
static const char *const kRingKeys[] = { "name", "inner", "outer", "thickness",
                                         "albedo", "opacity" };
static const char *const kInertialKeys[]
    = { "soi", "pos", "orb_incl", "lon_asc_node", "arg_peri", "true_anomaly0",
        "ecc", "orb_ang_speed", "incl_ref" };
static const char *const kRotatingKeys[] = { "rot_ang_speed", "axial_tilt",
                                             "tilt_azimuth", "spin_phase0" };

struct KeyLevel {
    const char *path;                 // how the message names this level
    const char *const *keys;
    size_t n;
};
static const KeyLevel kRootLevel{ "<file>", kRootKeys, std::size(kRootKeys) };
static const KeyLevel kBeltLevel{ "belts entry", kBeltKeys, std::size(kBeltKeys) };
static const KeyLevel kBodyLevel{ "body", kBodyKeys, std::size(kBodyKeys) };
static const KeyLevel kSurfaceLevel{ "surface", kSurfaceKeys,
                                     std::size(kSurfaceKeys) };
static const KeyLevel kAtmoLevel{ "surface.atmosphere", kAtmoKeys,
                                  std::size(kAtmoKeys) };
static const KeyLevel kGasLevel{ "surface.atmosphere.composition entry", kGasKeys,
                                 std::size(kGasKeys) };
static const KeyLevel kLayerLevel{ "surface.atmosphere.layers entry", kLayerKeys,
                                   std::size(kLayerKeys) };
static const KeyLevel kCloudLevel{ "surface.clouds", kCloudKeys,
                                   std::size(kCloudKeys) };
static const KeyLevel kRingLevel{ "surface.rings entry", kRingKeys,
                                  std::size(kRingKeys) };
static const KeyLevel kHubCamLevel{ "surface.hub_camera", kHubCamKeys,
                                    std::size(kHubCamKeys) };
static const KeyLevel kCraterLevel{ "surface.craters", kCraterKeys,
                                    std::size(kCraterKeys) };
static const KeyLevel kValleyLevel{ "surface.valleys", kValleyKeys,
                                    std::size(kValleyKeys) };
static const KeyLevel kTerraceLevel{ "surface.terrace", kTerraceKeys,
                                     std::size(kTerraceKeys) };
static const KeyLevel kShelfLevel{ "surface.shelf", kShelfKeys,
                                   std::size(kShelfKeys) };
static const KeyLevel kDuneLevel{ "surface.dunes", kDuneKeys,
                                  std::size(kDuneKeys) };
static const KeyLevel kVolcanoLevel{ "surface.volcanoes", kVolcanoKeys,
                                     std::size(kVolcanoKeys) };
static const KeyLevel kGlacialLevel{ "surface.glacial", kGlacialKeys,
                                     std::size(kGlacialKeys) };
static const KeyLevel kInertialLevel{ "inertial", kInertialKeys,
                                      std::size(kInertialKeys) };
static const KeyLevel kRotatingLevel{ "rotating", kRotatingKeys,
                                      std::size(kRotatingKeys) };
static const KeyLevel *const kAllLevels[] = {
    &kRootLevel, &kBeltLevel, &kBodyLevel, &kSurfaceLevel, &kAtmoLevel,
    &kGasLevel, &kLayerLevel, &kCloudLevel, &kRingLevel, &kHubCamLevel,
    &kCraterLevel, &kValleyLevel, &kTerraceLevel, &kShelfLevel, &kDuneLevel,
    &kVolcanoLevel, &kGlacialLevel, &kInertialLevel, &kRotatingLevel,
};

/* Levenshtein, unrolled over a fixed row: these are short author-written words and the
   cap keeps the helper allocation-free. Only "within two keystrokes" is worth quoting. */
static size_t keyDistance(const std::string &a, const std::string &b) {
    constexpr size_t kCap = 40;
    if(a.size() > kCap || b.size() > kCap) { return kCap + 1; }
    size_t prev[kCap + 1], cur[kCap + 1];
    for(size_t j = 0; j <= b.size(); j++) { prev[j] = j; }
    for(size_t i = 1; i <= a.size(); i++) {
        cur[0] = i;
        for(size_t j = 1; j <= b.size(); j++) {
            const size_t sub = prev[j - 1] + (a[i - 1] == b[j - 1] ? 0 : 1);
            cur[j] = std::min(std::min(prev[j] + 1, cur[j - 1] + 1), sub);
        }
        for(size_t j = 0; j <= b.size(); j++) { prev[j] = cur[j]; }
    }
    return prev[b.size()];
}

static std::string keyList(const KeyLevel &lvl) {
    std::string out;
    for(size_t i = 0; i < lvl.n; i++) {
        if(i) { out += ", "; }
        out += lvl.keys[i];
    }
    return out;
}

static void expectKnownKeys(const nlohmann::json &o, const KeyLevel &lvl,
                            const std::string &who) {
    for(const auto &kv : o.items()) {
        const std::string &k = kv.key();
        if(!k.empty() && k[0] == '_') { continue; }
        bool known = false;
        for(size_t i = 0; i < lvl.n; i++) {
            if(k == lvl.keys[i]) { known = true; break; }
        }
        if(known) { continue; }
        /* A key that is legal SOMEWHERE else is a misplaced block, not a misspelling, and
           "(known: ...)" alone would make an author hunt the nesting. Where several levels
           read a key, quote the DEEPEST one: "clouds" is legal at both surface and
           surface.clouds, and the second is the sentence an author of a deck needs. */
        std::string elsewhere;
        for(const KeyLevel *other : kAllLevels) {
            if(other == &lvl) { continue; }
            for(size_t i = 0; i < other->n; i++) {
                if(k == other->keys[i] && elsewhere.size() < std::strlen(other->path)) {
                    elsewhere = other->path;
                    break;
                }
            }
        }
        if(!elsewhere.empty()) {
            throw std::runtime_error("system: '" + who + "': \"" + k + "\" belongs under "
                                     + elsewhere + ", not " + lvl.path + " (#771)");
        }
        std::string guess;
        size_t best = 3;
        for(size_t i = 0; i < lvl.n; i++) {
            const size_t d = keyDistance(k, lvl.keys[i]);
            if(d < best) { best = d; guess = lvl.keys[i]; }
        }
        throw std::runtime_error("system: '" + who + "': \"" + k + "\" under " + lvl.path
                                 + " is not a key this loader reads (known: "
                                 + keyList(lvl) + ")"
                                 + (guess.empty() ? std::string()
                                                  : " -- did you mean \"" + guess + "\"?")
                                 + " (#771)");
    }
}

/* A BLOCK with no rows at all, for the two blocks that SET THEIR OWN `enabled` flag
   before reading anything: `"atmosphere": {}` gives a sky shell with no air behind it
   (#726's rim-without-air shape) and `"clouds": {}` a deck painted from defaults, so
   for these two `{}` is NOT the author's "no". `surface`, `inertial` and `rotating`
   are deliberately NOT refused: with no rows they land on exactly the values an absent
   block lands on (#771). */
static void expectBlockRows(const nlohmann::json &o, const std::string &who,
                            const char *path, const char *rows) {
    if(!o.empty()) { return; }
    throw std::runtime_error("system: '" + who + "': \"" + path
                             + "\" is an empty block -- it configures nothing, and"
                               " deleting the key is not the same as writing it. Delete"
                               " the key to leave the block out, or author "
                             + rows + " (#771)");
}

/* A numeric LEAF inside one of those blocks. Absent stays the default; present-but-not-
   a-number names body, key path and the JSON type found -- nlohmann's own message names
   nothing (#515's complaint). No leaf in the file escapes with a message that names
   nothing. */
static std::string leafPath(const std::string &path, const char *key) {
    return path.empty() ? std::string(key) : path + "." + key;
}
static double numLeaf(const nlohmann::json &o, const char *key,
                      const std::string &body, const std::string &path,
                      double dflt) {
    if(!o.contains(key)) { return dflt; }
    const nlohmann::json &v = o[key];
    if(!v.is_number()) {
        throw std::runtime_error("system: '" + body + "': \"" + leafPath(path, key)
                                 + "\" is " + std::string(v.type_name())
                                 + ", not a number (#515)");
    }
    return v.get<double>();
}

/* The same for a flag. `"has_sea": "true"` is the likeliest typo of this shape, and it
   used to abort the load with a line that named neither the body nor the key. */
static bool boolLeaf(const nlohmann::json &o, const char *key,
                     const std::string &body, const std::string &path,
                     bool dflt) {
    if(!o.contains(key)) { return dflt; }
    const nlohmann::json &v = o[key];
    if(!v.is_boolean()) {
        throw std::runtime_error("system: '" + body + "': \"" + leafPath(path, key)
                                 + "\" is " + std::string(v.type_name())
                                 + ", not true or false (#515)");
    }
    return v.get<bool>();
}

/* Do two wind rows' bands cover any place in common (#767)? Both axes are half-open
   upward, so bands that only TOUCH -- Jupiter's published "<30" and ">30" pair -- are
   disjoint. lon is a start plus an eastward width, so the test turns one band by a full
   circle and asks twice on each side. */
static bool windBandsOverlap(const WindLevel &A, const WindLevel &B) {
    if(A.lat1 <= B.lat0 || B.lat1 <= A.lat0) { return false; }
    if(windRowSpanDeg(A) >= 360.0 || windRowSpanDeg(B) >= 360.0) { return true; }
    for(int shift = -1; shift <= 1; shift++) {
        const double b0 = B.lon0 + 360.0 * (double)shift;
        const double b1 = B.lon1 + 360.0 * (double)shift;
        if(A.lon1 > b0 && b1 > A.lon0) { return true; }
    }
    return false;
}

/* Do these rows answer for EVERY place on the body (#767)? atmo.h's lookup asserts an
   answer exists, so the loader has to promise one -- a table of bands alone leaves gaps
   (the poles, the space between two belts). Cut the sphere along every latitude the
   rows mention; in each slice, the rows that span the whole slice must cover every
   longitude. Rows are capped at 64, so the cubic form costs nothing at load. */
static bool windBandsCoverSphere(const std::vector<WindLevel> &rows) {
    struct Interval { double a, b; };
    std::vector<double> lats = {-90.0, 90.0};
    for(const WindLevel &W : rows) {
        if(W.lat0 > -90.0 && W.lat0 < 90.0) { lats.push_back(W.lat0); }
        if(W.lat1 > -90.0 && W.lat1 < 90.0) { lats.push_back(W.lat1); }
    }
    std::sort(lats.begin(), lats.end());
    lats.erase(std::unique(lats.begin(), lats.end()), lats.end());
    for(size_t s = 0; s + 1 < lats.size(); s++) {
        const double a = lats[s], b = lats[s + 1];
        std::vector<Interval> lons;
        for(const WindLevel &W : rows) {
            // The slice's ends are row boundaries, so "spans the slice" is exact even
            // though the bands themselves are half-open.
            if(W.lat0 <= a && W.lat1 >= b) { lons.push_back({W.lon0, W.lon1}); }
        }
        if(lons.empty()) { return false; }
        bool full = false;
        for(size_t i = 0; i < lons.size() && !full; i++) {
            /* Walk east from this interval's own start, taking each band's copies one
               turn either side. A cover of the circle has to cross the start of any
               interval in it, so trying each start in turn is enough -- and a band of
               width 360 reaches its own start + 360 by itself. */
            double reach = lons[i].b;
            for(int step = 0; step < (int)lons.size() && reach < lons[i].a + 360.0; step++) {
                double best = reach;
                for(const Interval &iv : lons) {
                    for(int k = -1; k <= 1; k++) {
                        const double s0 = iv.a + 360.0 * (double)k;
                        const double e0 = iv.b + 360.0 * (double)k;
                        if(s0 <= reach && e0 > best) { best = e0; }
                    }
                }
                if(best == reach) { break; }   // stuck: this slice has a hole
                reach = best;
            }
            if(reach >= lons[i].a + 360.0) { full = true; }
        }
        if(!full) { return false; }
    }
    return true;
}

System load_system(const char *path, Shader *terrainshader, Shader *sunshader,
                   std::function<void(size_t i, size_t total,
                                      const std::string &name)> progress) {
    // `path` is the logical name for logs/e2e; only the open sees the resolved
    // path (resdir.h).
    std::ifstream f(resdir::path(path));
    if(!f.is_open()) {
        throw std::runtime_error(std::string("system: cannot open ") + path);
    }
    nlohmann::json doc;
    try {
        doc = nlohmann::json::parse(f, nullptr, true);
    } catch(const std::exception &e) {
        throw std::runtime_error(std::string("system: bad JSON in ") + path
                                 + std::string(": ") + e.what());
    }

    if(!doc.is_object() || !doc.contains("bodies") || !doc["bodies"].is_array()
       || doc["bodies"].empty()) {
        throw std::runtime_error(std::string("system: no bodies in ") + path);
    }
    expectKnownKeys(doc, kRootLevel, path);
    resetDialLandingCounts();
    const nlohmann::json &bodies = doc["bodies"];
    const std::string home_name = doc.value("home", std::string(""));

    // Which SOI law derives the inertial spheres (bodylimits.h). Default
    // patched_conic; solar_system*.json author "hill".
    const SoiLaw law =
        soiLawFromName(doc.value("soi_law", std::string("patched_conic")));

    const double G = 6.674e-11;

    System sys;
    sys.root = nullptr;
    sys.home = nullptr;
    // Delete partially-created bodies on a throw mid-build (return commits).
    struct BodyCleanup {
        std::vector<TerrainBody *> *b;
        bool commit;
        BodyCleanup(std::vector<TerrainBody *> &b_) : b(&b_), commit(false) {}
        ~BodyCleanup() { if(!commit && b) { for(TerrainBody *x : *b) { delete x; } } }
    } cleanup{ sys.bodies };

    // --- the star field (JSON "skybox": a directory of skybox_px/...png) ---
    static constexpr const char *kFaceSuffs[6]
        = { "px", "nx", "py", "ny", "pz", "nz" };
    if(!doc.contains("skybox")) {
        throw std::runtime_error(std::string("system: no \"skybox\" in ") + path
                + " -- name a directory holding skybox_px/nx/py/ny/pz/nz.png, "
                "e.g. \"res/skybox/v1\"");
    }
    const nlohmann::json &sb = doc["skybox"];
    if(!sb.is_string() || sb.get<std::string>().empty()) {
        throw std::runtime_error(std::string("system: \"skybox\" must be a "
                "directory name, e.g. \"res/skybox/v1\""));
    }
    std::string dir = sb.get<std::string>();
    if(dir.back() == '/') { dir.pop_back(); }
    // resdir::path is what Skybox::load opens with, so check and open agree.
    for(const char *suff : kFaceSuffs) {
        std::string face = dir + "/skybox_" + suff + ".png";
        std::error_code ec;
        if(!std::filesystem::exists(resdir::path(face), ec)) {
            throw std::runtime_error("system: \"skybox\" face '" + face
                                     + "' does not exist");
        }
        sys.skybox_faces.push_back(face);
    }

    // --- debris belts (JSON "belts") --------------------------------------
    // Strict, like the rings below and the body blocks (#762): a dropped belt is
    // invisible in-game, so a typo must fail the load.
    if(doc.contains("belts")) {
        const nlohmann::json &bl = doc["belts"];
        if(!bl.is_array()) {
            throw std::runtime_error(std::string("system: \"belts\" in ") + path
                    + " must be an array of {\"name\", \"inner\", \"outer\"}");
        }
        for(const nlohmann::json &bv : bl) {
            if(!bv.is_object() || !bv.contains("name")
               || !bv["name"].is_string() || bv["name"].get<std::string>().empty()) {
                throw std::runtime_error(std::string("system: \"belts\" entry in ")
                        + path + " needs a non-empty \"name\"");
            }
            BeltParams bp;
            bp.name = bv["name"].get<std::string>();
            expectKnownKeys(bv, kBeltLevel, bp.name);
            if(!bv.contains("inner") || !bv["inner"].is_number()
               || !bv.contains("outer") || !bv["outer"].is_number()) {
                throw std::runtime_error("system: belt '" + bp.name
                        + "' needs numeric \"inner\" and \"outer\" [m]");
            }
            bp.inner = bv["inner"].get<double>();
            bp.outer = bv["outer"].get<double>();
            if(bp.inner <= 0.0 || bp.outer <= bp.inner) {
                throw std::runtime_error("system: belt '" + bp.name + "' needs"
                        " 0 < inner < outer (got " + std::to_string(bp.inner)
                        + ", " + std::to_string(bp.outer) + ")");
            }
            sys.belts.push_back(bp);
        }
    }

    // --- world buildings (JSON "world_buildings" + "world_buildings_files") --
    // Instances only; place_world_buildings (buildings.h) makes them pads.
    sys.world_buildings = parse_world_buildings_all(doc, path);

    // railAz / planeOrient (the rail-longitude and orbital-plane rotations)
    // live in orbit.h now -- shared with orbital buildings. Convention notes
    // there (#146, #147).

    // --- pass 1: create every body and its frames --------------------------
    for(size_t i = 0; i < bodies.size(); i++) {
        const nlohmann::json &bv = bodies[i];

        // Member initializers cover every owner pointer, so the body is
        // destructible from here on with nothing set yet (#227).
        TerrainBody *body = new TerrainBody;
        // Register before any throw below, so BodyCleanup + ~TerrainBody can
        // leak nothing on a mid-build throw.
        sys.bodies.push_back(body);

        /* A name is an address in this game: find() answers with the FIRST match, and
           pads, beds, saves, scenario rails and the atlas all name bodies that way --
           a duplicate name re-roots a save onto the wrong world, and an empty one
           matches nothing. It has to be a STRING: .value() on a numeric name leaked
           nlohmann's type_error, which names no body and no key (#515). */
        if(!bv.contains("name")) {
            throw std::runtime_error("system: body " + std::to_string(i + 1)
                                     + " authors no \"name\"");
        }
        if(!bv["name"].is_string()) {
            throw std::runtime_error("system: body " + std::to_string(i + 1)
                                     + ": \"name\" must be a string");
        }
        body->name = bv["name"].get<std::string>();
        if(body->name.empty()) {
            throw std::runtime_error("system: body " + std::to_string(i + 1)
                                     + " authors an empty \"name\"");
        }
        for(const TerrainBody *other : sys.bodies) {
            if(other != body && other->name == body->name) {
                throw std::runtime_error("system: duplicate body name '" + body->name
                                         + "' (body " + std::to_string(i + 1) + ") --"
                                           " find() answers with the first, so the second"
                                           " is unreachable by name");
            }
        }
        /* Checked here so every later .value("orbits", "") read is safe: a number or an
           object under "orbits" otherwise reaches nlohmann's type_error, which names
           neither the body nor the key (#515). */
        if(bv.contains("orbits") && !bv["orbits"].is_string()) {
            throw std::runtime_error("system: '" + body->name + "': \"orbits\" must be"
                                     " the name of another body (a string)");
        }
        if(bv.contains("type") && !bv["type"].is_string()) {
            throw std::runtime_error("system: '" + body->name + "': \"type\" must be"
                                     " \"star\", \"moon\" or \"planet\"");
        }
        const std::string type = bv.value("type", std::string("planet"));
        /* "planet" is the default because most bodies are one; an UNRECOGNISED spelling
           is a typo, not a planet. A mistyped "Star" silently turns the sun's
           luminosity off while "gas giant" hands a giant a walkable ground -- same
           refuse-a-wrong-name policy as "soi_law", "ocean" and the wind keys. */
        if(type == "star")        { body->type = BodyType::Star; }
        else if(type == "moon")   { body->type = BodyType::Moon; }
        else if(type == "planet") { body->type = BodyType::Planet; }
        else if(type == "asteroid") { body->type = BodyType::Asteroid; }
        else if(type == "dwarf_planet") { body->type = BodyType::DwarfPlanet; }
        else if(type == "comet") { body->type = BodyType::Comet; }
        else {
            throw std::runtime_error("system: '" + body->name
                                     + "': unknown \"type\" \"" + type
                                     + "\" (expected \"star\", \"moon\", \"planet\","
                                       " \"asteroid\", \"dwarf_planet\" or \"comet\")");
        }
        /* "radius" and "mass" are REQUIRED: they used to default (600000 m, 5e22 kg),
           which was merely untidy until #708 made gravity these two read at r -- a
           forgotten mass row is a world whose air is weighed in a field no row of the
           file states. The message names the body instead of nlohmann's type_error
           (#515); the SIGN is checked just below. */
        if(!bv.contains("radius") || !bv["radius"].is_number()) {
            throw std::runtime_error("system: '" + body->name + "': \"radius\" is"
                                     " required, a number [m] -- the game derives"
                                     " surface gravity from it (#708)");
        }
        if(!bv.contains("mass") || !bv["mass"].is_number()) {
            throw std::runtime_error("system: '" + body->name + "': \"mass\" is"
                                     " required, a number [kg] -- the game derives"
                                     " surface gravity from it (#708)");
        }
        const double radius = bv["radius"].get<double>();
        const double mass   = bv["mass"].get<double>();
        /* A radius and a mass with a SIGN, checked rather than defaulted: a negative
           radius inverts every datum test above it (a legal positive sea_level suddenly
           reads as "below the centre") and inverts the shells built from it, and a star
           authored that way dies on solar.h's assert instead of naming itself. */
        if(!std::isfinite(radius) || radius <= 0.0) {
            char rbuf[32];
            std::snprintf(rbuf, sizeof rbuf, "%g", radius);
            throw std::runtime_error("system: '" + body->name + "': \"radius\" " + rbuf
                                     + " must be a finite number > 0 [m]");
        }
        if(!(radius < (double)std::numeric_limits<float>::max())) {
            throw std::runtime_error("system: '" + body->name + "': \"radius\" is too"
                                     " large for the float the game stores it in");
        }
        if(!std::isfinite(mass) || mass <= 0.0) {
            char mbuf[32];
            std::snprintf(mbuf, sizeof mbuf, "%g", mass);
            throw std::runtime_error("system: '" + body->name + "': \"mass\" " + mbuf
                                     + " must be a finite number > 0 [kg]");
        }
        body->radius       = (float)radius;
        body->mass         = mass;   // double, like mu: one gravity law (#708)
        /* Surface gravity is DERIVED, never authored (#708): the game has one gravity
           law -- point mass, `mu` two lines below -- so g at the mean radius is that
           fact read at r, not a second fact. Authoring it stated one field twice, and
           the two only part company where it hurts: the air column is weighed in g
           (#683) while a hull in that air is pulled by mu. An authored "g" refuses
           rather than being ignored (the same policy as an unknown wind key, #688);
           the fact sheets' gravity row is cross-checked by
           utils/atmo_units.py:check_scraped_gravity before a generated file is
           written. */
        if(bv.contains("g")) {
            throw std::runtime_error("system: '" + body->name + "': \"g\" is not a"
                                     " body key any more -- surface gravity is"
                                     " G*mass/radius^2 and the loader derives it (#708)");
        }
        body->mu           = G * mass;
        body->g            = body->mu / (radius * radius);
        // Required: defaulting it to 1.0 would silently under-value the body.
        if(!bv.contains("science_mult") || !bv["science_mult"].is_number()) {
            throw std::runtime_error("system: '" + body->name
                                     + "': missing numeric \"science_mult\"");
        }
        body->science_mult = bv["science_mult"].get<double>();
        if(!(body->science_mult > 0.0) || !std::isfinite(body->science_mult)) {
            throw std::runtime_error("system: '" + body->name
                                     + "': science_mult must be finite and > 0");
        }
        body->transfer_dv = numLeaf(bv, "transfer_dv", body->name, "", 0.0);
        body->seed         = numLeaf(bv, "seed", body->name, "", 0.0);
        /* Bound it, not just finiteness: the wind generator (#775) folds the seed into an
           integer hash, and llround of an out-of-range double is undefined rather than
           weird. Every shipped seed is a small whole number. */
        if(!std::isfinite(body->seed) || std::fabs(body->seed) > 1e15) {
            throw std::runtime_error("system: '" + body->name
                                     + "': seed must be finite and within +-1e15");
        }

        /* Legacy flat fields act as defaults for the surface parameters. */
        Surface &s = body->surface;
        /* The wash is not an authored key, so the dial is the only way in. Resolved
           here rather than read per pixel: the surfmap worker colours from a COPY of
           params(), and a live global read would race it (#1623). */
        if(terrain_colour_wash >= 0.0f) {
            s.colour_wash = terrain_colour_wash;
            colour_wash_bodies++;
        }
        s.has_sea = boolLeaf(bv, "has_sea", body->name, "", false);
        /* dd2f5c65 rewrote the height model and deleted the last reads of the terrain
           height exponent; the rows stayed in the files (only ever 1 or 3) and read
           like a knob that stopped working (#723). It was a knob on a model that no
           longer exists, so there is nothing to re-author. Refusing rather than
           ignoring is the same policy as atmosphere.sea_level_density below (#739): a
           retired key is worse than an unknown one, because a reader trusts it. */
        if(bv.contains("power_scaler")) {
            throw std::runtime_error("system: '" + body->name + "': \"power_scaler\""
                                     " is not a body key any more -- it scaled the"
                                     " terrain height distribution, and that model was"
                                     " rewritten. Delete the row; surface.amplitude and"
                                     " surface.octaves are what shape terrain now (#723)");
        }
        /* Every OTHER body key: the whitelist (#771), run after the two retired rows above
           so those keep their longer model-history messages. */
        expectKnownKeys(bv, kBodyLevel, body->name);

        if(bv.contains("surface")) {
            expectObjectBlock(bv["surface"], body->name, "surface");
            const nlohmann::json &sv = bv["surface"];
            /* The nested spelling of the same retired key, and the more dangerous of the
               two: `power` is still a LIVE key one level down, in surface.atmosphere
               (the atmosphere rim's Fresnel falloff), so a bare surface row reads like a
               plausible atmosphere/shader knob while doing nothing at all. */
            if(sv.contains("power")) {
                throw std::runtime_error("system: '" + body->name + "': \"power\" is"
                                         " not a surface key any more -- it was the"
                                         " terrain height exponent, and that model was"
                                         " rewritten. Delete the row. The live \"power\""
                                         " is inside surface.atmosphere, and"
                                         " surface.amplitude / surface.octaves are what"
                                         " shape terrain (#723)");
            }
            expectKnownKeys(sv, kSurfaceLevel, body->name);
            s.amplitude   = numLeaf(sv, "amplitude", body->name, "surface",
                                    s.amplitude);
            if(!std::isfinite(s.amplitude) || s.amplitude <= 0.0) {
                throw std::runtime_error("system: '" + body->name
                    + "': surface.amplitude must be a finite number > 0");
            }
            /* A COUNT with a hard ceiling, checked rather than defaulted: the mesh
               fade reaches ~16 octaves, past ~18 the float direction loses the
               octave coordinate, and octave ~90's scale overflows into NaN. */
            if(sv.contains("octaves")) {
                if(!sv["octaves"].is_number()
                   || !std::isfinite(sv["octaves"].get<double>())
                   || std::floor(sv["octaves"].get<double>())
                      != sv["octaves"].get<double>()
                   || sv["octaves"].get<double>() < 0.0
                   || sv["octaves"].get<double>() > (double)kMaxTerrainOctaves) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': surface.octaves must be a whole number"
                                               " of octaves from 0 to "
                                             + std::to_string(kMaxTerrainOctaves)
                                             + " (the height model resolves about 13)");
                }
                s.octaves = sv["octaves"].get<int>();
            }
            s.persistence = numLeaf(sv, "persistence", body->name, "surface",
                                    s.persistence);
            s.frequency   = numLeaf(sv, "frequency", body->name, "surface",
                                    s.frequency);
            if(!std::isfinite(s.persistence) || s.persistence <= 0.0
               || s.persistence > 1.0) {
                throw std::runtime_error("system: '" + body->name
                    + "': surface.persistence must be finite and in (0, 1]");
            }
            if(!std::isfinite(s.frequency) || s.frequency <= 0.0) {
                throw std::runtime_error("system: '" + body->name
                    + "': surface.frequency must be a finite number > 0");
            }
            /* #687: the surface's thermal numbers, authored only where a source states
               them. PRESENT-but-silly is a data bug, not a fallback: a negative
               temperature is a typo a T^4 would hide, and an albedo outside 0..1 asks
               a body to reflect more light than falls on it. ABSENT means "nobody
               sourced this" and has its OWN spelling that is not any legal value
               (kAlbedoUnauthored / kThermalUnauthored, -1; authored.h #726/#729),
               because 0.0 is a READING in both cases -- so the bound excludes the
               sentinel AND 0.0: a file can never author its own absence. A star
               authoring no temperature is guarded at the one site that would divide
               by it, below. The bound is a typo filter, not physics: 1e6 K admits any
               plausible sun and rejects a decimal-point mistake, and the load-time
               `solar` audit below catches a 10x error inside it (1361 W/m^2 is a
               number a reader knows). */
            if(sv.contains("temperature")) {
                if(!sv["temperature"].is_number()) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.temperature\" must"
                                             " be a number [K]");
                }
                const double tK = sv["temperature"].get<double>();
                if(!std::isfinite(tK) || tK <= 0.0 || tK > 1e6) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.temperature\"="
                                             + std::to_string(tK)
                                             + " K is not in (0, 1e6]: 0 K is an "
                                             "absence, not a temperature (omit the key)");
                }
                s.temperature = tK;
            }
            /* Provenance travels with the figure it describes (#687), and this one earns
               its keep: utils/make_solar_system.py solves an anchor when a page states a
               RANGE and no mean (the Moon, Pluto), and without this string the dossier would
               call a solved number a stated one. */
            if(sv.contains("temperature_src")) {
                if(!sv["temperature_src"].is_string()) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.temperature_src\" must be a"
                                               " string");
                }
                s.temperature_src = sv["temperature_src"].get<std::string>();
            }
            if(!s.temperature_src.empty() && !thermalAuthored(s.temperature)) {
                throw std::runtime_error("system: '" + body->name
                                         + "': surface.temperature_src explains a ground"
                                           " temperature that surface.temperature does not"
                                           " author");
            }
            /* The provenance string is free text, and two readouts print it through FIXED
               buffers that assert instead of truncating (atlasDossier's `char v[128]`,
               --solar-log's `char src_s[128]`), so the bound lives here, where a refusal
               can name the field. 110 leaves both buffers room at the widest number the
               loader admits. A double quote is refused too: --solar-log frames the field
               with quotes and e2e reads it back as a quoted run, so one inside the string
               takes the row -- and every CHECK on it -- away. */
            if(s.temperature_src.size() > 110) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.temperature_src\" is "
                                         + std::to_string(s.temperature_src.size())
                                         + " chars, over the 110 the readouts can print"
                                           " (the dossier's value column and --solar-log's"
                                           " quoted underfoot_src are fixed buffers that"
                                           " assert rather than truncate)");
            }
            if(s.temperature_src.find('"') != std::string::npos) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.temperature_src\" may not contain"
                                           " a double quote -- --solar-log prints it inside"
                                           " a quoted field");
            }
            /* The JSON key is "albedo" and it is the BOND albedo (terragen.h).
               RingParams::albedo is a different thing -- a ring's visual brightness --
               and lives in a different block; the two must never be confused by a
               reader who sees `albedo` twice in one body. */
            if(sv.contains("albedo")) {
                if(!sv["albedo"].is_number()) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.albedo\" must be a"
                                             " number [0..1]");
                }
                const double a = sv["albedo"].get<double>();
                if(!std::isfinite(a) || a < 0.0 || a >= 1.0) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.albedo\"="
                                             + std::to_string(a)
                                             + " must be in [0, 1)");
                }
                s.bond_albedo = a;
            }
            /* Provenance travels with the figure it describes, and only with one (#687). */
            if(sv.contains("albedo_src")) {
                if(!sv["albedo_src"].is_string()) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.albedo_src\" must be a string");
                }
                s.albedo_src = sv["albedo_src"].get<std::string>();
            }
            if(!s.albedo_src.empty() && !albedoAuthored(s.bond_albedo)) {
                throw std::runtime_error("system: '" + body->name
                                         + "': surface.albedo_src explains an albedo that "
                                           "surface.albedo does not author");
            }
            /* #724 rung C: the ground's swing knob, authored only where a source states a
               night/day pair (utils/ground_model.py fits it and prints the residual). The
               range is [0,1] and the absence is a sentinel, not 1.0 -- a body that states no
               pair must not read as Venus's stated no-range (#726). */
            if(sv.contains("even_share")) {
                if(!sv["even_share"].is_number()) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.even_share\" must be a"
                                             " number [0..1]");
                }
                const double f = sv["even_share"].get<double>();
                if(!std::isfinite(f) || f < 0.0 || f > 1.0) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.even_share\"="
                                             + std::to_string(f)
                                             + " must be in [0, 1]");
                }
                s.even_share = f;
            }
            /* Provenance travels with the knob it describes (#687). Optional, and a number
               here would be the file trying to explain a figure with a figure. */
            if(sv.contains("even_share_src")) {
                if(!sv["even_share_src"].is_string()) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.even_share_src\" must be a"
                                             " string");
                }
                s.even_share_src = sv["even_share_src"].get<std::string>();
            }
            if(!s.even_share_src.empty() && !evenShareAuthored(s.even_share)) {
                throw std::runtime_error("system: '" + body->name
                                         + "': surface.even_share_src explains a knob that "
                                           "surface.even_share does not author");
            }
            /* #794: the ground's phase lag, in RADIANS OF PHASE, bounded by authored.h's
               kLagTauMaxPhase (authored.h carries the measured reason the bound moved off
               one rotation). The units trap is guarded outright: every ACTIVE lag must
               carry lag_tau_src, whatever its size. Absent = no lag (the sentinel), NOT a
               default. */
            if(sv.contains("lag_tau")) {
                if(!sv["lag_tau"].is_number()) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.lag_tau\" must be a number"
                                               " [radians of phase]");
                }
                const double lt = sv["lag_tau"].get<double>();
                if(!std::isfinite(lt) || lt < 0.0 || lt > kLagTauMaxPhase) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.lag_tau\"="
                                             + std::to_string(lt)
                                             + " must be in [0, " + std::to_string(kLagTauMaxPhase)
                                             + "] radians of phase (not hours -- convert with the"
                                               " body's mean solar day)");
                }
                s.lag_tau = lt;
            }
            if(sv.contains("lag_tau_src")) {
                if(!sv["lag_tau_src"].is_string()) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.lag_tau_src\" must be a string");
                }
                s.lag_tau_src = sv["lag_tau_src"].get<std::string>();
            }
            if(!s.lag_tau_src.empty() && !lagTauAuthored(s.lag_tau)) {
                throw std::runtime_error("system: '" + body->name
                                         + "': surface.lag_tau_src explains a knob that "
                                           "surface.lag_tau does not author");
            }
            /* The units guard authored.h describes, applied to every authored lag: radians
               of phase is not a unit any fact page states, and a typed `14` is inside the
               numeric range and would answer an afternoon nobody claimed. A stated 0.0 is
               exempt: it says this ground peaks at noon, a shape claim, not a response
               time. */
            if(lagTauActive(s.lag_tau) && s.lag_tau_src.empty()) {
                throw std::runtime_error("system: '" + body->name
                                         + "': a surface.lag_tau needs surface.lag_tau_src --"
                                           " radians of phase is not a unit a fact page states,"
                                           " and typed hours look exactly like one");
            }
            if(sv.contains("sea_level")) {
                if(!sv["sea_level"].is_number()) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.sea_level\" must be a number"
                                               " [m, measured off the mean radius]");
                }
                const double sl = sv["sea_level"].get<double>();
                /* The datum has to stay OUTSIDE the centre: seaLevelRadius() is what every
                   altitude in the game measures from, and a datum at or below the centre
                   makes the near-field shell enclose nothing and hands the air column's
                   1/r^2 weight a negative radius. A NEGATIVE sea_level is legitimate (a
                   basin below the datum). The test is on the FLOATS seaLevelRadius()
                   actually adds, not the doubles in the file: a big radius narrows on the
                   way in, and 2.6e9 m with a -2.5999999e9 datum narrows to a datum AT the
                   centre. */
                if(!std::isfinite(sl) || !((float)sl > -(float)radius)) {
                    char sbuf[32], rbuf[32];
                    std::snprintf(sbuf, sizeof sbuf, "%g", sl);
                    std::snprintf(rbuf, sizeof rbuf, "%g", radius);
                    throw std::runtime_error("system: '" + body->name
                                             + "': surface.sea_level=" + sbuf
                                             + " puts the mean-sea datum at or below the"
                                               " body's centre (radius " + rbuf + " m)");
                }
                s.has_sea = true;
                s.sea_level = (float)sl;
            }
            if(sv.contains("sea_color") && sv["sea_color"].is_array()
               && sv["sea_color"].size() >= 3) {
                s.sea_color = rgbFrom(sv["sea_color"], body->name,
                                      "surface.sea_color");
            }
            if(sv.contains("sea_density")) {
                if(!sv["sea_density"].is_number()) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.sea_density\" must be"
                                               " a number [kg/m^3]");
                }
                const double sd = sv["sea_density"].get<double>();
                const float sdf = (float)sd;
                if(!std::isfinite(sd) || !(sd > 0.0)
                   || !std::isfinite(sdf) || !(sdf > 0.0f)) {
                    char sbuf[32];
                    std::snprintf(sbuf, sizeof sbuf, "%g", sd);
                    throw std::runtime_error("system: '" + body->name
                                             + "': surface.sea_density=" + sbuf
                                             + " must be a finite > 0 kg/m^3"
                                               " in float");
                }
                if(!s.has_sea) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.sea_density\" needs a"
                                               " sea (\"has_sea\" or"
                                               " \"surface.sea_level\")");
                }
                s.sea_density = (float)sd;
            }
            // How the sea renders (terragen.h OceanMode). Absent = "mesh". A
            // renderer named with no sea is a data bug: the key does nothing.
            if(sv.contains("ocean")) {
                if(!sv["ocean"].is_string()) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"ocean\" must be a string");
                }
                if(!s.has_sea) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"ocean\" needs a sea"
                                             " (\"has_sea\" or"
                                             " \"surface.sea_level\")");
                }
                s.ocean_mode = parseOceanMode(sv["ocean"].get<std::string>(),
                                              body->name);
            }
            /* The sea's shimmer, authored beside its colour (#1585): both renderers
               read the pair, so a body has ONE sea however it draws it. The unit is
               common/water.glsl's -- waves 1.0 = the 0.035 m/m slope the shell got. */
            s.sea_glint = (float)numLeaf(sv, "sea_glint", body->name, "surface",
                                         s.sea_glint);
            s.sea_waves = (float)numLeaf(sv, "sea_waves", body->name, "surface",
                                         s.sea_waves);
            if(!(s.sea_glint >= 0.0f && s.sea_glint <= 10.0f)) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.sea_glint\" must be a number"
                                           " in [0, 10] (0 = no sun glint)");
            }
            if(!(s.sea_waves >= 0.0f && s.sea_waves <= 10.0f)) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.sea_waves\" must be a number"
                                           " in [0, 10] (0 = a painted plane; 10 is"
                                           " ~0.35 m/m, past a storm sea)");
            }
            if(!s.has_sea
               && (sv.contains("sea_glint") || sv.contains("sea_waves"))) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.sea_glint\"/\"sea_waves\""
                                           " with no sea does nothing -- they move"
                                           " water's shading (#1585)");
            }
            if(s.has_sea) {
                if(terrain_water_glint >= 0.0f) { s.sea_glint = terrain_water_glint; }
                if(terrain_water_wave >= 0.0f) { s.sea_waves = terrain_water_wave; }
                if(terrain_water_glint >= 0.0f
                   || terrain_water_wave >= 0.0f) { sea_look_bodies++; }
            }
            /* #1509: presence is the mode switch (surface overlook vs the globe
               turntable). Pose pieces are optional; scene.cpp fills absent ones
               from the default overlook. Metres/dirs in the ROTATING frame. */
            if(sv.contains("hub_camera")) {
                if(!sv["hub_camera"].is_object()) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.hub_camera\" must be an"
                                               " object ({pos, fwd, up, fov})");
                }
                const nlohmann::json &hv = sv["hub_camera"];
                s.hub_camera.surface = true;
                auto vec3 = [&](const char *key, glm::dvec3 &out, bool &has) {
                    if(!hv.contains(key)) { return; }
                    const nlohmann::json &a = hv[key];
                    if(!a.is_array() || a.size() != 3) {
                        throw std::runtime_error("system: '" + body->name
                                                 + "': surface.hub_camera." + key
                                                 + " must be [x, y, z]");
                    }
                    glm::dvec3 v(0.0);
                    for(int i = 0; i < 3; i++) {
                        if(!a[i].is_number()
                           || !std::isfinite(a[i].get<double>())) {
                            throw std::runtime_error("system: '" + body->name
                                                     + "': surface.hub_camera." + key
                                                     + " must be three finite numbers");
                        }
                        v[i] = a[i].get<double>();
                    }
                    out = v;
                    has = true;
                };
                vec3("pos", s.hub_camera.pos, s.hub_camera.has_pos);
                vec3("fwd", s.hub_camera.fwd, s.hub_camera.has_fwd);
                vec3("up", s.hub_camera.up, s.hub_camera.has_up);
                /* Inside the base sphere there is no ground to overlook: refuse at
                   load, not at the enter-time assert (release keeps asserts). */
                if(s.hub_camera.has_pos
                   && glm::length(s.hub_camera.pos) < (double)radius) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': surface.hub_camera.pos is inside"
                                               " the body (radius "
                                             + std::to_string(radius) + " m)");
                }
                if(s.hub_camera.has_fwd && glm::length(s.hub_camera.fwd) < 1e-9) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': surface.hub_camera.fwd is zero");
                }
                if(s.hub_camera.has_up && glm::length(s.hub_camera.up) < 1e-9) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': surface.hub_camera.up is zero");
                }
                if(hv.contains("fov")) {
                    if(!hv["fov"].is_number()) {
                        throw std::runtime_error("system: '" + body->name
                                                 + "': surface.hub_camera.fov must be"
                                                   " a number [deg]");
                    }
                    const double f = hv["fov"].get<double>();
                    if(!std::isfinite(f) || f < 10.0 || f > 120.0) {
                        throw std::runtime_error("system: '" + body->name
                                                 + "': surface.hub_camera.fov="
                                                 + std::to_string(f)
                                                 + " outside [10, 120] deg");
                    }
                    s.hub_camera.fov = f;
                }
            }
            /* Checked rather than read, and refused rather than `continue`d: a dropped
               stop is a colour the ground never gets, and nlohmann's type_error names
               no body, no stop and no key (#515). Two ramps share this shape. */
            auto readStops = [&](const char *key, std::vector<PaletteStop> &out) {
                if(!sv.contains(key) || !sv[key].is_array()) {
                    return;
                }
                out.clear();
                int stop_no = 0;
                for(const nlohmann::json &stop : sv[key]) {
                    ++stop_no;
                    const std::string at = " stop " + std::to_string(stop_no)
                                         + std::string(" of surface.") + key;
                    /* Checked rather than read, and refused rather than `continue`d: a
                       dropped stop is a colour the ground never gets, and a mistyped
                       element otherwise aborts with nlohmann's type_error, which names no
                       body, no stop and no key (#515). */
                    if(!stop.is_array() || stop.size() < 2 || !stop[1].is_array()
                       || stop[1].size() < 3) {
                        throw std::runtime_error("system: '" + body->name + "'" + at
                                                 + " must be [alt fraction, [r, g, b]]");
                    }
                    if(!stop[0].is_number()
                       || !(stop[0].get<double>() >= 0.0 && stop[0].get<double>() <= 1.0)) {
                        throw std::runtime_error("system: '" + body->name + "'" + at
                                                 + " needs a finite altitude fraction"
                                                   " [0..1] first");
                    }
                    PaletteStop ps;
                    ps.t = (float)stop[0].get<double>();
                    ps.color = rgbFrom(stop[1], body->name, at + "'s colour");
                    out.push_back(ps);
                }
                std::sort(out.begin(), out.end(),
                          [](const PaletteStop &a, const PaletteStop &b) {
                              return a.t < b.t;
                          });
                if((int)out.size() > kMaxPaletteStops) {
                    throw std::runtime_error("system: '" + body->name + "': surface."
                                             + key + " has " + std::to_string(out.size())
                                             + " stops; the shader carries at most "
                                             + std::to_string(kMaxPaletteStops));
                }
            };
            readStops("palette", s.palette);
            readStops("palette_lat", s.palette_lat);
            if(sv.contains("palette_lat_w")) {
                if(!sv["palette_lat_w"].is_number()
                   || !std::isfinite(sv["palette_lat_w"].get<double>())
                   || !(sv["palette_lat_w"].get<double>() >= 0.0
                        && sv["palette_lat_w"].get<double>() <= 1.0)) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.palette_lat_w\" needs a"
                                               " finite [0..1] weight");
                }
                s.palette_lat_w = (float)sv["palette_lat_w"].get<double>();
            }
            if(sv.contains("palette_lat_alt")) {
                if(!sv["palette_lat_alt"].is_number()
                   || !std::isfinite(sv["palette_lat_alt"].get<double>())
                   || !(sv["palette_lat_alt"].get<double>() >= 0.0)) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.palette_lat_alt\" needs a"
                                               " finite altitude [m ASL], 0 = none");
                }
                s.palette_lat_alt = (float)sv["palette_lat_alt"].get<double>();
            }
            if(sv.contains("palette_lat_alt_polar")) {
                if(!sv["palette_lat_alt_polar"].is_number()
                   || !std::isfinite(sv["palette_lat_alt_polar"].get<double>())
                   || !(sv["palette_lat_alt_polar"].get<double>() >= 0.0)) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.palette_lat_alt_polar\" needs a"
                                               " finite altitude [m ASL], 0 = flat");
                }
                s.palette_lat_alt_polar = (float)sv["palette_lat_alt_polar"].get<double>();
            }
            // --terrain-pal-lat lands at load, like every other terrain dial.
            bool lat_billed = false;
            if(terrain_palette_lat_w >= 0.0f && !s.palette_lat.empty()) {
                s.palette_lat_w = terrain_palette_lat_w;
                if(terrain_palette_lat_alt >= 0.0f) {
                    s.palette_lat_alt = terrain_palette_lat_alt;
                }
                if(terrain_palette_lat_alt_polar >= 0.0f) {
                    s.palette_lat_alt_polar = terrain_palette_lat_alt_polar;
                }
                palette_lat_bodies++;
                lat_billed = true;
                printf("[terrain] %s: latitude ramp over %d stops, weight %.2f,"
                       " height ramp above %.0f m ASL, %.0f at the pole\n",
                       body->name.c_str(), (int)s.palette_lat.size(),
                       s.palette_lat_w, s.palette_lat_alt, s.palette_lat_alt_polar);
            }
            // --terrain-pal-floor pins what stands under that line; absent, the body's
            // measured biome cut does (#1634).
            // A ramp dialled to weight 0 has nothing to floor, and one body is one
            // billing: the counter is the witness that a dial hit nothing at all (#1634).
            if(terrain_palette_lat_floor >= 0.0f && !s.palette_lat.empty()
               && s.palette_lat_w > 0.0f) {
                s.palette_lat_floor = terrain_palette_lat_floor;
                if(!lat_billed) { palette_lat_bodies++; }
                printf("[terrain] %s: latitude fade line floored at %.0f m ASL\n",
                       body->name.c_str(), s.palette_lat_floor);
            }
            /* Weight or fade without stops is a knob pointed at nothing: the colour path
               asks the stops first, so it silently changes nothing. Refused like the sea
               shelf refuses its own dead combinations (#1584), and refused AFTER the dial
               lands, so the dial cannot create what a body file is refused for either. */
            if((s.palette_lat_w > 0.0f || s.palette_lat_alt > 0.0f
                || s.palette_lat_alt_polar > 0.0f)
               && s.palette_lat.empty()) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.palette_lat_w\" and"
                                           " \"palette_lat_alt\" with no"
                                           " \"surface.palette_lat\" stops to blend"
                                           " (#1599)");
            }
            if(s.palette_lat_alt_polar > 0.0f && s.palette_lat_alt <= 0.0f) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.palette_lat_alt_polar\" raises a fade"
                                           " line that \"palette_lat_alt\" left at none (#1633)");
            }
            if(s.palette_lat_alt_polar > 0.0f && s.palette_lat_alt_polar < s.palette_lat_alt) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.palette_lat_alt_polar\" sits below the"
                                           " line \"palette_lat_alt\" already drew (#1633)");
            }
            // Optional authored macro relief (terragen.h Heightmap): a missing
            // or bad file is a data bug, not a silent fallback.
            if(sv.contains("heightmap")) {
                if(!sv["heightmap"].is_string()
                   || sv["heightmap"].get<std::string>().empty()) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"heightmap\" must be a "
                                               "file path");
                }
                s.heightmap = loadHeightmap(
                    resdir::path(sv["heightmap"].get<std::string>()));
            }
            /* Bathymetry tint (#1584): a Flat sea is a plane painted one constant
               colour. Colour only -- the height clamp stays, so physics and
               spawning keep agreeing. Read after the map: it is the map's floor. */
            s.sea_shelf_depth = (float)numLeaf(sv, "sea_shelf_depth", body->name,
                                               "surface", s.sea_shelf_depth);
            if(s.sea_shelf_depth < 0.0f) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.sea_shelf_depth\" must be"
                                           " >= 0 (0 = paint it flat)");
            }
            if(s.sea_shelf_depth > 0.0f && !s.has_sea) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.sea_shelf_depth\" with no"
                                           " sea of its own does nothing -- the tint"
                                           " paints water (#1584)");
            }
            if(s.sea_shelf_depth > 0.0f && s.ocean_mode != OceanMode::Flat) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.sea_shelf_depth\" on a"
                                           " \"ocean\": \"mesh\" world does nothing"
                                           " -- the shell paints the water, not the"
                                           " ground under it");
            }
            if(s.sea_shelf_depth > 0.0f && !s.heightmap) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.sea_shelf_depth\" needs a"
                                           " \"heightmap\": a procedural body has no"
                                           " floor under its sea to read (#1584)");
            }
            if(terrain_sea_shelf_depth >= 0.0f && s.has_sea && s.heightmap
               && s.ocean_mode == OceanMode::Flat) {
                s.sea_shelf_depth = terrain_sea_shelf_depth;
                shelf_tint_bodies++;
            }
            if(s.sea_shelf_depth > 0.0f) {
                printf("[terrain] %s: sea colour spans the map's floor over %.0f m"
                       " of depth; the sea stays a plane, this is colour only"
                       " (#1584)\n", body->name.c_str(), s.sea_shelf_depth);
            }
            s.detail_amplitude = numLeaf(sv, "detail_amplitude", body->name, "surface",
                                         s.detail_amplitude);
            if(terrain_residual_amplitude >= 0.0f
               && s.detail_amplitude != terrain_residual_amplitude) {
                s.detail_amplitude = terrain_residual_amplitude;
                terrain_residual_landed++;
                printf("[terrain] %s: residual amplitude set to +%.0f m"
                       " (--terrain-residual)\n", body->name.c_str(),
                       s.detail_amplitude);
            }
            s.detail_ridged = (float)numLeaf(sv, "detail_ridged", body->name,
                                             "surface", s.detail_ridged);
            if(s.detail_ridged < 0.0f || s.detail_ridged > 1.0f) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.detail_ridged\" must be in [0, 1]");
            }
            if(s.detail_ridged > 0.0f && !s.heightmap) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.detail_ridged\" needs a"
                                           " \"heightmap\"");
            }
            if(s.detail_ridged > 0.0f) {
                printf("[terrain] %s: residual ridged share %.2f\n",
                       body->name.c_str(), s.detail_ridged);
            }
            s.micro_amplitude = (float)numLeaf(sv, "micro_amplitude", body->name,
                                               "surface", s.micro_amplitude);
            s.relief_site_margin = (float)numLeaf(sv, "relief_site_margin",
                                                  body->name, "surface",
                                                  s.relief_site_margin);
            if(s.relief_site_margin < 0.0f) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.relief_site_margin\" must be"
                                           " 0 (no exemption) or a radius in metres");
            }
            /* A margin past half the body is not an exemption, it is the world.
               The dial clamps to this; an authored value is refused by it. */
            const float site_cap = std::min(100000.0f, 0.5f * body->radius);
            if(terrain_relief_site_margin >= 0.0f) {
                /* The dial rides the near-field band, which only a mapped body has
                   (#1579); a system-wide dial lands nowhere if none does. */
                if(s.heightmap) { relief_site_bodies++; }
                s.relief_site_margin = s.heightmap
                                     ? std::min(terrain_relief_site_margin, site_cap)
                                     : 0.0f;
            }
            if(s.relief_site_margin > 0.0f) {
                if(s.relief_site_margin > site_cap) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.relief_site_margin\""
                                               " above 100 km, or half the body's"
                                               " radius, masks the world, not the"
                                               " sites");
                }
                if(!s.heightmap) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.relief_site_margin\""
                                               " needs a \"heightmap\": it gates the"
                                               " near-field band that only a mapped"
                                               " body has (#1579, #1581)");
                }

                for(const WorldBuilding &wb : sys.world_buildings) {
                    // `air` anchors on air_lat/air_lon and drifts with the wind:
                    // wb.dir() there reads lat 0 lon 0, a disc in the open sea.
                    if(wb.body != body->name || wb.orbital || wb.air) { continue; }
                    // The flat core is the deck itself plus an apron; the ramp to
                    // full relief runs out to relief_site_margin (#1579).
                    const float core = std::min((float)wb.length_m * 0.5f
                                                    + kSiteCoreApronM,
                                                kSiteCoreMarginFrac
                                                    * s.relief_site_margin);
                    ReliefSite rs;
                    rs.dir = glm::vec3(wb.dir());
                    rs.core = core;
                    if(s.heightmap) {
                        rs.map_h = s.heightmap->sample(rs.dir);
                        rs.map_flat = true;
                    }
                    s.relief_sites.push_back(rs);
                }
                if(s.relief_sites.empty()) {
                    printf("[terrain] %s: relief_site_margin set but the body has no"
                           " surface world_buildings, so there is nothing to exempt"
                           " (#1579)\n", body->name.c_str());
                }
            }
            /* A map cell can read AT the datum where a real airfield stands, and
               the band ceiling (#1602) would then leave four runways in the sea. Read
               after the sites: the floor rides their cores, not the map's luck. */
            s.relief_site_floor = (float)numLeaf(sv, "relief_site_floor", body->name,
                                                 "surface", s.relief_site_floor);
            if(s.relief_site_floor < 0.0f) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.relief_site_floor\" must be"
                                           " 0 (the map decides alone) or metres above"
                                           " the datum");
            }
            // Authored data is validated BEFORE the dial, which used to zero a floor
            // standing on cores that do not exist and silence the refusal below (#1602).
            if(s.relief_site_floor > 0.0f && s.relief_sites.empty()) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.relief_site_floor\" stands on"
                                           " the sites' cores, so it needs"
                                           " \"relief_site_margin\" and surface"
                                           " world_buildings (#1602)");
            }
            if(terrain_site_floor >= 0.0f) {
                if(!s.relief_sites.empty()) { site_floor_bodies++; }
                s.relief_site_floor = s.relief_sites.empty()
                                    ? 0.0f : terrain_site_floor;
            }
            if(s.relief_site_floor > 0.0f) {
                printf("[terrain] %s: %d authored sites stand at least %.0f m above"
                       " the datum\n", body->name.c_str(),
                       (int)s.relief_sites.size(), s.relief_site_floor);
            }
            s.micro_octaves = (int)numLeaf(sv, "micro_octaves", body->name, "surface",
                                           (double)s.micro_octaves);
            s.micro_persistence = (float)numLeaf(sv, "micro_persistence", body->name,
                                                 "surface", s.micro_persistence);
            /* --terrain-micro prices MAPPED bodies, so it lands only where there is
               a texel floor: the Sun has a surface block, and reaching it would be
               the refusal below on the CLI's own account. */
            if(terrain_micro_amplitude >= 0.0f && s.heightmap) {
                s.micro_amplitude = terrain_micro_amplitude;
                terrain_micro_landed++;
                if(terrain_micro_octaves > 0) { s.micro_octaves = terrain_micro_octaves; }
                if(terrain_micro_persistence > 0.0f) {
                    s.micro_persistence = terrain_micro_persistence;
                }
            }
            /* #1580: the band's prefactor read off the map itself. Built HERE, at
               load: one map is shared across bodies and the tree builds on workers,
               so a sampler must never be the first to ask for the field. */
            s.relief_rough_ref = (float)numLeaf(sv, "relief_rough_ref", body->name,
                                                "surface", s.relief_rough_ref);
            s.relief_rough_floor = (float)numLeaf(sv, "relief_rough_floor",
                                                  body->name, "surface",
                                                  s.relief_rough_floor);
            s.relief_rough_cap = (float)numLeaf(sv, "relief_rough_cap", body->name,
                                                "surface", s.relief_rough_cap);
            /* The dial lands only where a map can carry it: it is a system-wide
               ask, and one asteroid with no heightmap must not deny a boot. */
            if(terrain_rough_ref >= 0.0f && s.heightmap) {
                s.relief_rough_ref = terrain_rough_ref;
                if(terrain_rough_floor >= 0.0f) {
                    s.relief_rough_floor = terrain_rough_floor;
                }
                if(terrain_rough_cap >= 0.0f) { s.relief_rough_cap = terrain_rough_cap; }
            }
            if(s.relief_rough_ref > 0.0f) {
                if(!s.heightmap) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.relief_rough_ref\" needs"
                                               " a \"heightmap\": the prefactor IS the"
                                               " map's own local roughness (#1580)");
                }
                if(s.relief_rough_floor > s.relief_rough_cap) {
                    throw std::runtime_error("system: '" + body->name
                                             + "': \"surface.relief_rough_floor\" above"
                                               " \"relief_rough_cap\" empties the band"
                                               " at every texel (#1580)");
                }
                const bool micro_on = s.micro_amplitude > 0.0f
                                   && s.micro_octaves > 0;
                const bool detail_on = s.detail_amplitude > 0.0f
                                    && s.octaves > 2;
                if(micro_on || detail_on) {
                    const auto t0 = std::chrono::steady_clock::now();
                    s.heightmap->buildRoughness();
                    const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t0).count();
                    printf("[terrain] %s: residual bands scaled by the map's own"
                           " roughness: full at %.0f m, floored at %.2fx, capped at"
                           " %.2fx (field %dx%d uint16 = %.1f MB in %.0f ms; land"
                           " roughness p50=%.0f p90=%.0f max=%.0f m, all texels"
                           " p50=%.0f -- pick REF against those, #1580)\n",
                           body->name.c_str(), s.relief_rough_ref,
                           s.relief_rough_floor, s.relief_rough_cap,
                           s.heightmap->w, s.heightmap->h,
                           (double)s.heightmap->w * s.heightmap->h * 2.0 / 1e6, ms,
                           s.heightmap->roughPercentile(true, 0.5),
                           s.heightmap->roughPercentile(true, 0.9),
                           s.heightmap->roughPercentile(true, 1.0),
                           s.heightmap->roughPercentile(false, 0.5));
                    terrain_rough_landed++;
                } else {
                    printf("[terrain] %s: relief_rough_ref set but no residual band"
                           " is on, so the prefactor changes nothing (#1580)\n",
                           body->name.c_str());
                }
            }
            /* The site list reports AFTER the micro dial: the exemption only shapes
               the near-field band, so before the dial lands the report is a guess
               and would call a priced run inert (#1581). */
            if(s.relief_site_margin > 0.0f && !s.relief_sites.empty()) {
                if(s.micro_amplitude > 0.0f && s.micro_octaves > 0) {
                    printf("[terrain] %s: near-field band flat within %.0f m of %d"
                           " authored sites (#1579)\n", body->name.c_str(),
                           s.relief_site_margin, (int)s.relief_sites.size());
                    relief_site_active++;
                } else {
                    printf("[terrain] %s: %d sites exempt but the near-field band is"
                           " off, so the exemption changes nothing\n",
                           body->name.c_str(), (int)s.relief_sites.size());
                }
            }
            /* micro_* is read only in terrainRelief's heightmap branch, so on a
               procedural body it is an unobservable knob -- the silence #195 billed
               for detail_amplitude. */
            if(s.micro_amplitude > 0.0f && !s.heightmap) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.micro_amplitude\" needs a"
                                           " \"heightmap\" -- a procedural body has"
                                           " no texel floor for it to lift off (#1566)");
            }
            if(s.micro_amplitude > 0.0f && (s.micro_octaves < 1 || s.micro_octaves > 8)) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.micro_octaves\" must be 1..8"
                                           " (kMaxTerrainOctaves bounds the store)");
            }
            if(s.micro_amplitude > 0.0f) {
                /* Name the last octave that RUNS: the term is [octaves,
                   octaves + micro_octaves), so a half-open print names a term index the
                   generator never reaches (#1566). */
                printf("[terrain] %s: near-field relief +%.0f m over octaves %d..%d, "
                       "pers %.2f, rough ref %.0f m\n", body->name.c_str(),
                       s.micro_amplitude, s.octaves,
                       s.octaves + s.micro_octaves - 1, s.micro_persistence,
                       s.relief_rough_ref);
            }
            s.bands = boolLeaf(sv, "bands", body->name, "surface", false);
            /* A banded world has no radiating skin, so a lag there has nothing to slow --
               and the map WOULD honour it silently (surfmap.h lets a banded world paint a
               temperature at the 1 bar level), so the failure is a dossier row calling a
               phantom lag `level lag`. Refuse it; a giant's weather lag wants its own law.
               Checked against lagTauAuthored, not lagTauActive: a STATED 0.0 on a giant is
               the loudest version of the same claim (#727). */
            if(s.bands && (!s.palette_lat.empty() || s.palette_lat_w > 0.0f)) {
                throw std::runtime_error("system: '" + body->name
                                         + "': a latitude palette"
                                           " (\"surface.palette_lat\" /"
                                           " \"palette_lat_w\") on a banded world --"
                                           " a giant paints its bands, not a height"
                                           " ramp. Drop the ramp or drop \"bands\"");
            }
            if(s.bands && lagTauAuthored(s.lag_tau)) {
                throw std::runtime_error("system: '" + body->name
                                         + "': \"surface.lag_tau\" on a banded world -- a"
                                           " column is not a radiating skin, so this lag has"
                                           " nothing to slow. Drop the lag or drop \"bands\"");
            }
            /* And a lag needs the law it slows: lag_tau is the response knob of the SAME
               one-knob law that even_share prices (groundtemp.h), so with no share there
               is nothing for it to act on -- the map, the air coupling and the atlas all
               refuse, while --solar-log (#837) would still print the number. An
               unobservable knob is the silence those readouts exist to close. */
            if(lagTauAuthored(s.lag_tau) && !evenShareAuthored(s.even_share)) {
                throw std::runtime_error("system: '" + body->name
                                         + "': a \"surface.lag_tau\" needs a"
                                           " \"surface.even_share\" -- radians of phase slow"
                                           " the day/night law, and this body states none");
            }
            /* A SEA DATUM ON A BANDED WORLD (#843), refused for the same reason the lag
               above is: a giant has no ground for a sea line to stand above. Four readers
               disagree about what such a datum MEANS -- the Surface Map says "no sea,
               it's a giant" (#841), the 3-D ocean shell is built for any has_sea body
               with no bands check (terrain.h), the atlas prints its sea row straight from
               surface.has_sea, and biomeFromAltitude returns Biome::None for a banded
               body before it ever looks at has_sea. Refusing at the load makes the
               disagreement unreachable. */
            if(s.bands && s.has_sea) {
                throw std::runtime_error("system: '" + body->name
                                         + "': a sea datum (\"has_sea\" or"
                                           " \"surface.sea_level\") on a banded world --"
                                           " a gas giant has no ground for a sea line to"
                                           " stand above, and the map, the ocean shell,"
                                           " the biome and the atlas each read it"
                                           " differently. Drop the datum or drop"
                                           " \"bands\" (#843)");
            }
            if(sv.contains("band_count") && sv["band_count"].is_number_integer()) {
                s.band_count = std::max(1, sv["band_count"].get<int>());
            }
            /* A sea datum standing at or above the highest ground is not a place: the
               Flat-sea clamp makes the whole globe a sphere at the datum and max_height
               collapses to its 1 m floor, so the palette ramp and the sky's rim floor
               lose their relief -- all silently. Printed rather than refused because the
               relief here is only an estimate (#719's deck-under-the-relief precedent).
               Reads AFTER `bands`, because a gas giant has no ground for a datum to
               stand above. */
            if(!s.bands && s.has_sea && s.sea_level != 0.0f) {
                const float peak = s.authoredPeak();
                if(peak - s.sea_level <= 0.0f) {
                    char pb[32], sb[32];
                    std::snprintf(pb, sizeof pb, "%g", (double)peak);
                    std::snprintf(sb, sizeof sb, "%g", (double)s.sea_level);
                    printf("caveat: %s's mean-sea datum stands at %s m, at or above its "
                           "highest ground (%s m) -- every point on this body is under "
                           "the sea, and its palette and sky shells have no relief to "
                           "read\n", body->name.c_str(), sb, pb);
                }
            }
            if(sv.contains("atmosphere")) {
                expectObjectBlock(sv["atmosphere"], body->name, "surface.atmosphere");
                const nlohmann::json &av = sv["atmosphere"];
                /* `{}` is not the author's "no" here: it sets `enabled` and leaves a rim
                   with no air behind it -- the shape #726 exists to keep apart. */
                expectBlockRows(av, body->name, "surface.atmosphere",
                                "a profile -- sea_level_pressure with scale_height, or a"
                                " layers table");
                s.atmosphere.enabled = true;
                if(av.contains("color") && av["color"].is_array()
                   && av["color"].size() >= 3) {
                    s.atmosphere.color = rgbFrom(av["color"], body->name,
                                                 "surface.atmosphere.color");
                }
                // thickness omitted => a visible rim at ~2% of the radius
                s.atmosphere.thickness = (float)numLeaf(av, "thickness", body->name,
                                                        "surface.atmosphere",
                                                        body->radius * 0.02);
                s.atmosphere.power = (float)numLeaf(av, "power", body->name,
                                                    "surface.atmosphere", 3.0);
                s.atmosphere.intensity = (float)numLeaf(av, "intensity", body->name,
                                                        "surface.atmosphere", 1.0);
                // Physical drag (src/drag.h): both optional, 0 = no drag. A rim
                // can exist without these, and vice versa.
                /* #739: what a file AUTHORS about its air is the weight of the column at
                   the datum, in Pa; the density every law in drag.h reads is resolved
                   from it below, once the gas and this sphere's g are known. Authoring
                   density meant p0 = rho0 (R/M) T0, so a warmer datum invented weight --
                   the wrong sign for anything diurnal or seasonal (#724). */
                if(av.contains("sea_level_density")) {
                    throw std::runtime_error(
                        "system: " + body->name + ": atmosphere.sea_level_density is"
                        " not authored any more -- state atmosphere.sea_level_pressure"
                        " [Pa] at the datum instead (#739). On an exponential column"
                        " p0 = density * g * scale_height; beside a layer table p0 is"
                        " level 0's base_p, so density = p0 M / (R base_T).");
                }
                s.atmosphere.sea_level_pressure =
                    numLeaf(av, "sea_level_pressure", body->name,
                            "surface.atmosphere", 0.0);
                s.atmosphere.scale_height =
                    numLeaf(av, "scale_height", body->name, "surface.atmosphere", 0.0);
                /* #724 rung D: "air_follow" [0,1] -- how far the air nearest the ground
                   follows the ground's temperature. Absent means no coupling (the profile
                   is exactly what the file authored). Authoring 0.0 is allowed and means
                   the OPPOSITE claim -- which is why the sentinel is negative and the
                   loader refuses to author it (#726). */
                if(av.contains("air_follow")) {
                    const double k = numLeaf(av, "air_follow", body->name,
                                             "surface.atmosphere", 0.0);
                    if(!std::isfinite(k) || k < 0.0 || k > 1.0) {
                        throw std::runtime_error("system: '" + body->name
                                                 + "': \"surface.atmosphere.air_follow\"="
                                                 + std::to_string(k)
                                                 + " is not in [0, 1]");
                    }
                    s.atmosphere.air_follow = k;
                }
                // The hard top (above it: vacuum). 0 => top() derives
                // scale_height * 10.
                s.atmosphere.height = numLeaf(av, "height", body->name,
                                              "surface.atmosphere", 0.0);
                /* What the air is made of (#552 A4b, #630): "composition" as
                   [{gas, fraction}, ...], by MOLE. The three scalars the law reads --
                   molar_mass, gamma, oxidizer_share -- are what that mix RESOLVES to
                   (atmo.h:resolveMix), so they are not authorable: typing one beside the
                   mix states one fact twice and the two then drift apart. A body with no
                   composition keeps dry Earth air (constants.h). */
                if(av.contains("molar_mass") || av.contains("gamma")) {
                    throw std::runtime_error(
                        "system: " + body->name + ": atmosphere.molar_mass /"
                        " atmosphere.gamma are derived from"
                        " atmosphere.composition -- a list of { gas, fraction }"
                        " (N2, O2, CO2, H2, He, CH4, H2O, Ar). Author the mix.");
                }
                /* A published standard atmosphere states its rows at GEOPOTENTIAL heights;
                   the conversion happens where such a table is written
                   (utils/atmo_units.py) and the marker is dropped, because a system file
                   speaks GEOMETRIC metres like every other altitude in it (#690). A file
                   still carrying the key claims a unit this loader will not apply --
                   refuse rather than ignore. */
                if(av.contains("heights")) {
                    throw std::runtime_error(
                        "system: " + body->name + ": atmosphere.heights is a generator"
                        " marker, not a system-file key -- convert the table to GEOMETRIC"
                        " metres (z = R Z / (R - Z), each lapse by dZ/dz across its span)"
                        " and drop the key (#690)");
                }
                if(av.contains("composition")) {
                    if(!av["composition"].is_array()) {
                        throw std::runtime_error(
                            "system: " + body->name + ": atmosphere.composition must"
                            " be an array of { gas, fraction } objects");
                    }
                    /* The whole sky is a handful of gases (Earth's dry air is four,
                       Titan's three), so a long list is a generator bug rather than
                       an atmosphere -- and it is the one cap that keeps a mix cheap
                       to read at load. */
                    if(av["composition"].size() > 16) {
                        throw std::runtime_error(
                            "system: " + body->name + ": atmosphere.composition has"
                            " too many gases (16 max)");
                    }
                    int gi = 0;
                    for(const nlohmann::json &gm : av["composition"]) {
                        ++gi;
                        if(!gm.is_object()) {
                            throw std::runtime_error(
                                "system: " + body->name + ": atmosphere.composition"
                                " entry " + std::to_string(gi) + " must be an object"
                                " of { gas, fraction }");
                        }
                        expectKnownKeys(gm, kGasLevel, body->name);
                        /* Checked rather than read with .value(): a mistyped entry would
                           otherwise throw nlohmann's type_error with a message that names
                           neither the body nor the key. */
                        if(!gm.contains("gas") || !gm["gas"].is_string()) {
                            throw std::runtime_error(
                                "system: " + body->name + ": atmosphere.composition"
                                " entry " + std::to_string(gi) + " needs a gas name"
                                " (N2, O2, CO2, H2, He, CH4, H2O, Ar)");
                        }
                        const std::string gname = gm["gas"].get<std::string>();
                        const GasSpecies *gs = gasSpecies(gname);
                        if(gs == nullptr) {
                            throw std::runtime_error(
                                "system: " + body->name + ": atmosphere.composition"
                                " entry " + std::to_string(gi) + " names an unknown"
                                " gas '" + gname + "' (expected: N2, O2, CO2, H2,"
                                " He, CH4, H2O, Ar)");
                        }
                        if(!gm.contains("fraction") || !gm["fraction"].is_number()) {
                            throw std::runtime_error(
                                "system: " + body->name + ": atmosphere.composition "
                                + gname + " needs a numeric fraction (by mole; the"
                                " list need not sum to 1)");
                        }
                        MixFraction mf;
                        mf.gas = gs;
                        mf.fraction = gm["fraction"].get<double>();
                        s.atmosphere.composition.push_back(mf);
                    }
                    /* An authored-but-empty list is not the same as omitting the
                       key: omitting it says "dry air, the default", while "[]" says
                       "this body's air is made of nothing" and would otherwise be
                       indistinguishable from the first. */
                    if(s.atmosphere.composition.empty()) {
                        throw std::runtime_error(
                            "system: " + body->name + ": atmosphere.composition names"
                            " no gas (leave the key out for the dry-air default)");
                    }
                }
                /* Resolve the mix into the scalars, defaulting to dry air's mix.
                   Doing it HERE is what keeps the three reads (T, p, a) and the jet
                   gate on one statement of the gas: the level table below is then
                   integrated with the same Rs the mix implies. */
                {
                    std::vector<MixFraction> mix = s.atmosphere.composition;
                    if(mix.empty()) {
                        int n = 0;
                        const MixFraction *air = dryAirMix(n);
                        mix.assign(air, air + n);
                    }
                    std::string why;
                    if(!resolveMix(mix, s.atmosphere.molar_mass, s.atmosphere.gamma,
                                   s.atmosphere.oxidizer_share, why)) {
                        throw std::runtime_error(
                            "system: " + body->name + ": atmosphere.composition --"
                            " " + why);
                    }
                }
                /* The altitude/temperature LEVELS (#552 A4): [{alt, T, lapse}, ...].
                   base_p above level 0 is NOT authorable -- resolveAtmoLevels integrates each level
                   from the sea-level anchor below it, so a file cannot state a
                   pressure that contradicts its own density (atmo.h). */
                if(av.contains("layers")) {
                    if(!av["layers"].is_array()) {
                        throw std::runtime_error(
                            "system: " + body->name + ": atmosphere.layers must be"
                            " an array of { alt, T, lapse } objects");
                    }
                    for(const nlohmann::json &lv : av["layers"]) {
                        if(!lv.is_object()) {
                            throw std::runtime_error(
                                "system: " + body->name + ": atmosphere.layers"
                                " entries must be objects");
                        }
                        expectKnownKeys(lv, kLayerLevel, body->name);
                        AtmoLayer L;
                        L.base_alt = numLeaf(lv, "alt", body->name,
                                             "surface.atmosphere.layers", 0.0);
                        L.base_T = numLeaf(lv, "T", body->name,
                                           "surface.atmosphere.layers", 0.0);
                        L.lapse = numLeaf(lv, "lapse", body->name,
                                          "surface.atmosphere.layers", 0.0);
                        s.atmosphere.layers.push_back(L);
                    }
                }
                /* How the air MOVES (#688): [{alt, east, north}, ...], atmo.h:WindLevel.
                   A row is the air's OWN velocity RELATIVE TO THE GROUND at that
                   geometric altitude -- never inertial, or every spinning body would
                   author its spin into every row and a datum would change with the clock;
                   airRelativeVel adds the co-rotation beside this, in the one place the
                   flow is composed. Unknown keys are refused: {"easts": 5} reads as "no
                   wind", the one silent outcome an author would never see. */
                if(av.contains("wind")) {
                    if(!av["wind"].is_array()) {
                        throw std::runtime_error(
                            "system: " + body->name + ": atmosphere.wind must be"
                            " an array of { alt, east, north } objects");
                    }
                    if(av["wind"].empty()) {
                        throw std::runtime_error(
                            "system: " + body->name + ": atmosphere.wind is empty"
                            " -- omit the key for air that stands still");
                    }
                    /* THE GENERATOR (#775): "wind_gen": "rhines" means the rows below are
                       a vertical COLUMN and the loader expands them into latitude bands
                       from the body's own spin. Read here but APPLIED after the rotating
                       block, because the spin is what the scaling needs. The bands out
                       are ordinary WindLevel rows and pass every check below -- the
                       generator is a row factory, not a second law of wind. */
                    if(av.contains("wind_gen")) {
                        if(!av["wind_gen"].is_string()) {
                            throw std::runtime_error(
                                "system: " + body->name + ": atmosphere.wind_gen must be"
                                " the name of a generator -- \"rhines\"");
                        }
                        s.atmosphere.wind_gen_law = av["wind_gen"].get<std::string>();
                        if(s.atmosphere.wind_gen_law != "rhines") {
                            throw std::runtime_error(
                                "system: " + body->name + ": atmosphere.wind_gen \""
                                + s.atmosphere.wind_gen_law + "\" is not a generator"
                                " -- the only one is \"rhines\" (atmo.h:windGenerate, #775)");
                        }
                    }
                    /* windAt() scans the rows linearly once per air-relative read per
                       hull, so an unbounded table is a loop on the aero path -- same
                       reason (and same cap) as atmosphere.layers above. */
                    if(av["wind"].size() > kWindMaxRows) {
                        throw std::runtime_error(
                            "system: " + body->name + ": atmosphere.wind has too"
                            " many rows (64 max)");
                    }
                    static const char *const kWindKeys[] =
                        {"alt", "east", "north", "up", "lat", "lon"};
                    int row_no = 0;
                    for(const nlohmann::json &wv : av["wind"]) {
                        ++row_no;
                        const std::string at = " row " + std::to_string(row_no) + ": ";
                        if(!wv.is_object()) {
                            throw std::runtime_error(
                                "system: " + body->name + ": atmosphere.wind"
                                + at + "must be an object");
                        }
                        /* An unknown key is a typo, and a typo here reads as "no wind"
                           (the same net --startships got in #709). A MISSING key is the
                           same trap from the other side: {"alt": 100} would load as a
                           row of calm air. So the required keys, named, or refuse. */
                        for(const auto &kv : wv.items()) {
                            bool known = false;
                            for(const char *k : kWindKeys) {
                                if(kv.key() == k) { known = true; break; }
                            }
                            if(!known) {
                                throw std::runtime_error(
                                    "system: " + body->name + ": atmosphere.wind"
                                    + at + "unknown field \"" + kv.key() + "\""
                                    " (known: alt, east, north, up, lat, lon)");
                            }
                        }
                        WindLevel W;
                        /* alt/east/north are required. up, lat and lon are optional
                           (#767): up defaults to 0 because nothing in utils/rss/html
                           publishes a vertical wind, and lat/lon default to the whole
                           sphere, which is what every table authored before #767 means. */
                        static const char *const kWindRequired[] =
                            {"alt", "east", "north"};
                        for(const char *k : kWindRequired) {
                            if(!wv.contains(k)) {
                                throw std::runtime_error(
                                    "system: " + body->name + ": atmosphere.wind"
                                    + at + "needs \"alt\", \"east\" and \"north\""
                                    " (missing \"" + k + "\")");
                            }
                            /* Checked before the read: nlohmann throws its own type
                               error, which names no body, no row and no field. */
                            if(!wv[k].is_number()) {
                                throw std::runtime_error(
                                    "system: " + body->name + ": atmosphere.wind"
                                    + at + "\"" + k + "\" must be a number");
                            }
                        }
                        W.alt = wv["alt"].get<double>();
                        W.east = wv["east"].get<double>();
                        W.north = wv["north"].get<double>();
                        if(wv.contains("up")) {
                            if(!wv["up"].is_number()) {
                                throw std::runtime_error(
                                    "system: " + body->name + ": atmosphere.wind"
                                    + at + "\"up\" must be a number");
                            }
                            W.up = wv["up"].get<double>();
                        }
                        /* A band is a pair of DEGREES, half-open UPWARD like every other
                           row edge (atmo.h:WindLevel), so Jupiter's published "<30" /
                           ">30" pair tiles with no overlap and no gap. lon is stored as
                           a start plus an EASTWARD width: a band crossing the
                           antimeridian is one row, and the whole sphere is width 360. */
                        if(wv.contains("lat")) {
                            const nlohmann::json &lb = wv["lat"];
                            if(!lb.is_array() || lb.size() != 2
                               || !lb[0].is_number() || !lb[1].is_number()) {
                                throw std::runtime_error(
                                    "system: " + body->name + ": atmosphere.wind"
                                    + at + "\"lat\" must be 2 numbers"
                                    " [deg, deg] -- e.g. [-30, 30]");
                            }
                            W.lat0 = lb[0].get<double>();
                            W.lat1 = lb[1].get<double>();
                            if(!(W.lat0 >= -90.0 && W.lat1 <= 90.0 && W.lat0 < W.lat1)) {
                                throw std::runtime_error(
                                    "system: " + body->name + ": atmosphere.wind"
                                    + at + "\"lat\" [" + std::to_string(W.lat0) + ", "
                                    + std::to_string(W.lat1) + "] needs low < high, both"
                                    " in [-90, 90]");
                            }
                        }
                        if(wv.contains("lon")) {
                            const nlohmann::json &ob = wv["lon"];
                            if(!ob.is_array() || ob.size() != 2
                               || !ob[0].is_number() || !ob[1].is_number()) {
                                throw std::runtime_error(
                                    "system: " + body->name + ": atmosphere.wind"
                                    + at + "\"lon\" must be 2 numbers"
                                    " [deg east-start, deg east-end]");
                            }
                            const double a = ob[0].get<double>();
                            const double b = ob[1].get<double>();
                            if(!std::isfinite(a) || !std::isfinite(b)) {
                                throw std::runtime_error(
                                    "system: " + body->name + ": atmosphere.wind"
                                    + at + "\"lon\" must be finite degrees");
                            }
                            W.lon0 = wrapLonDeg(a);   // equirect.h: one wrap, at the parse
                            /* The width is eastward, so a reversed pair is a band that
                               goes nearly all the way round -- [20, 10] is 350 deg wide.
                               That is legal and worth saying. NOT legal is a span over a
                               whole turn: fmod would fold it into a smaller band and the
                               row would answer somewhere the author never pointed at.
                               Exactly 360 is the whole sphere spelled out. */
                            const double raw = b - a;
                            if(!(raw <= 360.0)) {
                                throw std::runtime_error(
                                    "system: " + body->name + ": atmosphere.wind"
                                    + at + "\"lon\" spans more than a whole turn"
                                    " -- a band is at most 360 deg wide, eastward"
                                    " from its start");
                            }
                            double width = std::fmod(raw, 360.0);
                            if(raw == 360.0) { width = 360.0; }
                            if(width < 0.0) { width += 360.0; }
                            if(width == 0.0) {
                                throw std::runtime_error(
                                    "system: " + body->name + ": atmosphere.wind"
                                    + at + "\"lon\" spans nothing -- omit the key for"
                                    " a row that answers for the whole sphere");
                            }
                            W.lon1 = W.lon0 + width;
                        }
                        /* Bounds BEFORE the table rules: the rise and overlap checks only
                           compare rows, so a NaN alt would otherwise produce a "does not
                           rise" message for a row with no altitude at all. Wind feeds a
                           Mach number, a dynamic pressure and every aero force, so it must
                           be finite and bounded PER COMPONENT (atmo.h:kWindMaxSpeed). The
                           alt has no range on purpose: below the datum is legal on a
                           raised-sea world (#245), and above the air the top() check
                           refuses the row by name. */
                        if(!std::isfinite(W.alt)
                           || !(std::isfinite(W.east) && std::isfinite(W.north))
                           || !(std::fabs(W.east) <= kWindMaxSpeed)
                           || !(std::fabs(W.north) <= kWindMaxSpeed)) {
                            throw std::runtime_error(
                                "system: " + body->name + ": atmosphere.wind"
                                + at + "needs finite numeric alt/east/north, and a"
                                " wind within +/-"
                                + std::to_string((int)kWindMaxSpeed)
                                + " m/s in each of east and north");
                        }
                        /* The rising component gets its own, much tighter, bound
                           (#767 again): the horizontal net sits above the fastest wind
                           anyone has published, so it cannot catch a vertical decimal
                           point. atmo.h:kWindMaxRise says why 100 and not 1000. */
                        if(!std::isfinite(W.up) || !(std::fabs(W.up) <= kWindMaxRise)) {
                            throw std::runtime_error(
                                "system: " + body->name + ": atmosphere.wind"
                                + at + "\"up\" must be finite and within +/-"
                                + std::to_string((int)kWindMaxRise)
                                + " m/s (a published large-scale updraft is a cm/s;"
                                " see atmo.h)");
                        }
                        /* Rows must RISE, strictly, WITHIN THEIR BAND (#767). Two rows at
                           one altitude are exactly what a latitude pair is: the same air
                           at the same height over two places. Across bands the order is
                           the author's, so a base column and then the bands reads fine. */
                        for(const WindLevel &P : s.atmosphere.wind) {
                            if(!windSameBand(P, W)) { continue; }
                            if(!(W.alt > P.alt)) {
                                throw std::runtime_error(
                                    "system: " + body->name + ": atmosphere.wind"
                                    + at + "\"alt\" does not rise above the row before"
                                    " it in the same band (rows must be listed"
                                    " bottom-up)");
                            }
                        }
                        /* Two rows at the SAME altitude may not answer for the same place
                           -- which one wins would be a rule, not a fact. Different
                           altitudes are fine: a base profile and an override, and
                           atmo.h's lookup picks the row nearest below and above, which
                           are unambiguous once no two rows share a place at one alt. */
                        for(const WindLevel &P : s.atmosphere.wind) {
                            if(P.alt == W.alt && windBandsOverlap(P, W)) {
                                throw std::runtime_error(
                                    "system: " + body->name + ": atmosphere.wind"
                                    + at + "answers for the same place at the same alt"
                                    " as an earlier row (give one of them a different"
                                    " alt or a disjoint band)");
                            }
                        }
                        /* Two DIFFERENT bands of EQUAL size that overlap have no winner
                           either (#795): atmo.h's lookup hands a place to the NARROWEST
                           covering band with an EXACT comparison, so an equal pair is
                           neither narrower nor skipped -- both stay in play and the
                           place gets an interpolation between two rows never written as
                           one profile, the sawtooth the narrowness rule exists to kill.
                           The size is a lat/lon product, so the tie is easy to hit by
                           accident. Same-band rows are exempt (a profile rising through
                           one band is what the merge is FOR), and the comparison is ==,
                           not a tolerance. */
                        for(const WindLevel &P : s.atmosphere.wind) {
                            if(windSameBand(P, W)) { continue; }
                            if(!windBandsOverlap(P, W)) { continue; }
                            if(windBandAreaDeg2(P) != windBandAreaDeg2(W)) { continue; }
                            char wbuf[96], pbuf[96];
                            std::snprintf(wbuf, sizeof wbuf, "lat[%g, %g) lon[%g, %g)",
                                          W.lat0, W.lat1, W.lon0, W.lon1);
                            std::snprintf(pbuf, sizeof pbuf, "lat[%g, %g) lon[%g, %g)",
                                          P.lat0, P.lat1, P.lon0, P.lon1);
                            throw std::runtime_error(
                                "system: " + body->name + ": atmosphere.wind" + at
                                + "band " + wbuf + " is the same size as the earlier"
                                + " band " + pbuf + " and overlaps it, so neither is"
                                + " narrower and nothing decides which one answers over"
                                + " the overlap (make one smaller, or move one to a"
                                + " disjoint band) (#795)");
                        }
                        s.atmosphere.wind.push_back(W);
                    }
                    /* A generator row is a COLUMN. A body that hands wind_gen a row with
                       its own lat/lon is asking for two laws over the same ground, so
                       refuse rather than decide which one wins. */
                    if(!s.atmosphere.wind_gen_law.empty()) {
                        for(const WindLevel &W : s.atmosphere.wind) {
                            if(W.lat0 != -90.0 || W.lat1 != 90.0 || windRowSpanDeg(W) < 360.0) {
                                throw std::runtime_error(
                                    "system: " + body->name + ": atmosphere.wind_gen"
                                    " generates the lat/lon bands, so its rows must not"
                                    " carry their own \"lat\"/\"lon\" -- drop them and"
                                    " let the generator place them (#775)");
                            }
                        }
                    }
                    /* Every place on the body needs an answer, and atmo.h's lookup asserts
                       it. A table of bands alone leaves the gaps -- the poles, the space
                       between two belts -- undefined, so the rows must COVER the sphere:
                       split it along every latitude the rows mention; in each slice the
                       spanning rows must cover every longitude. */
                    if(!windBandsCoverSphere(s.atmosphere.wind)) {
                        throw std::runtime_error(
                            "system: " + body->name + ": atmosphere.wind leaves places"
                            " on the body with no row -- the lat/lon bands must cover"
                            " the whole sphere (a band pair like [-90,-30], [-30,30],"
                            " [30,90] tiles it; a row with no lat/lon covers it by"
                            " itself) (#767)");
                    }
                }
                /* wind_gen without a column to expand is a key doing nothing, which is
                   the silent outcome this loader refuses everywhere (#688). */
                if(av.contains("wind_gen") && !av.contains("wind")) {
                    throw std::runtime_error(
                        "system: " + body->name + ": atmosphere.wind_gen needs"
                        " atmosphere.wind -- the generator expands a column of"
                        " {alt, east, north} rows into latitude bands, and there is"
                        " nothing here to expand (#775)");
                }
                /* A mistyped WIND key is the quiet kind of typo: "windgen" loads as a
                   body with no generator, flies with the column unbanded, and says
                   nothing. The whole-block net (#771, just below) stays redundant with
                   this on purpose: this names the wind FAMILY, which is the sentence an
                   author of a wind row wants. */
                for(const auto &kv : av.items()) {
                    const std::string k = kv.key();
                    if(k.rfind("wind", 0) == 0 && k != "wind" && k != "wind_gen") {
                        throw std::runtime_error(
                            "system: " + body->name + ": atmosphere." + k
                            + " is not a wind key -- the wind family is \"wind\" (the"
                              " rows) and \"wind_gen\" (the generator over them)");
                    }
                }
                /* The rest of the block's keys. Run here, after the retired rows above
                   (sea_level_density #739, molar_mass/gamma #630, heights #690) and after
                   the wind family, so each keeps its own dated message. */
                expectKnownKeys(av, kAtmoLevel, body->name);
                /* THE ANCHOR (#739). p0 is authored; rho0 -- the number airDensity,
                   airPressure's equation of state and the dossier all read -- is what it
                   implies through the gas and this sphere's g. An exponential column needs
                   NO gas constant to invert: its datum T is g H M / R (drag.h:airTemperature)
                   and p0 = rho0 (R/M) T0, so M cancels and rho0 = p0 / (g H). A layer table
                   inverts through its own datum ideal gas. Both use TerrainBody::airGravity()
                   -- the SAME field dragAtm() hands drag.h per hull (#697) -- so the datum
                   cannot step. Garbage is left to refuse below rather than divided
                   through. */
                const double air_g = body->airGravity();
                if(s.atmosphere.sea_level_pressure > 0.0) {
                    if(!s.atmosphere.layers.empty()) {
                        if(s.atmosphere.layers[0].base_T > 0.0) {
                            s.atmosphere.sea_level_density =
                                s.atmosphere.sea_level_pressure
                                * s.atmosphere.molar_mass
                                / kGasR
                                / s.atmosphere.layers[0].base_T;
                        }
                    } else if(s.atmosphere.scale_height > 0.0 && air_g > 0.0) {
                        s.atmosphere.sea_level_density =
                            s.atmosphere.sea_level_pressure
                            / (air_g * s.atmosphere.scale_height);
                    }
                }
                // Air needs a profile: one exponential or a level table, and not both
                // (render-only rim = neither). A rim can exist without either.
                if(!s.atmosphere.layers.empty()) {
                    /* A layer table IS the density profile, so a scale_height beside it
                       would ask which one rho() follows, and it needs an authored top: the
                       last level's ceiling IS that top. != rather than > because a
                       NEGATIVE scale_height beside a table is a dead number in the file
                       that nothing reads and nobody would notice. */
                    if(!(s.atmosphere.sea_level_pressure > 0.0)
                       || !(s.atmosphere.height > 0.0)
                       || s.atmosphere.scale_height != 0.0) {
                        throw std::runtime_error(
                            "system: " + body->name + ": atmosphere.layers needs"
                            " sea_level_pressure and height, and no scale_height");
                    }
                    /* atmoLevel() scans the table linearly, once per aero sample per hull
                       (drag.h), and no real profile is anywhere near this long -- the 1976
                       standard atmosphere uses seven levels to 85 km. A table past the
                       cap is a generator bug; refusing beats a thousand-compare loop on
                       every aero sample on that body. */
                    if(s.atmosphere.layers.size() > 64) {
                        throw std::runtime_error(
                            "system: " + body->name + ": atmosphere.layers has too"
                            " many levels (64 max)");
                    }
                } else if(s.atmosphere.sea_level_pressure < 0.0
                          || s.atmosphere.scale_height < 0.0
                          || (s.atmosphere.sea_level_pressure > 0.0)
                             != (s.atmosphere.scale_height > 0.0)) {
                    /* Both or neither -- and neither may be negative. A -4000 in a
                       vacuum body reads as "no air" either way, which is precisely why
                       it would otherwise survive a decade of nobody looking. */
                    throw std::runtime_error(
                        "system: " + body->name + ": atmosphere needs "
                        "sea_level_pressure and scale_height (or neither)");
                }
                /* Wind needs air to move, and air that ends: a render-only rim has no air
                   at all, and a row above top() sits in the vacuum the same file declared.
                   windAt() HOLDS the last row above the table, so the top row itself is
                   fine. "Highest" is a max, not back(): since #767 each band rises on its
                   own, so back() would be neither the top nor an error. */
                if(!s.atmosphere.wind.empty()) {
                    if(!s.atmosphere.physical()) {
                        throw std::runtime_error(
                            "system: " + body->name + ": atmosphere.wind needs"
                            " physical air to move (sea_level_pressure with"
                            " scale_height or layers) -- a render rim has none");
                    }
                    double highest_row = s.atmosphere.wind.front().alt;
                    for(const WindLevel &W : s.atmosphere.wind) {
                        if(W.alt > highest_row) { highest_row = W.alt; }
                    }
                    if(!(highest_row <= s.atmosphere.top())) {
                        throw std::runtime_error(
                            "system: " + body->name + ": atmosphere.wind's highest"
                            " row is above the air's top ("
                            + std::to_string((long long)s.atmosphere.top())
                            + " m) -- nothing can reach it");
                    }
                }
                /* The resolved gas feeds a divide and a sqrt, and g feeds all three
                   thermodynamic reads, so a bad one is a LOAD error rather than a NaN air
                   reaching a Mach number several steps later. The !(a && b) shape is
                   NaN-closed the way src/angmath.h requires. Since #630 the two gas
                   numbers are not authored, so this is the species table's own invariant:
                   every gas has a real molar mass (M < 1 kg/mol is the g/mol typo guard)
                   and a gamma inside [1, 2]. If it trips, the fix is in atmo.h:gasSpecies. */
                if(s.atmosphere.sea_level_pressure > 0.0) {
                    if(!(s.atmosphere.molar_mass > 0.0
                         && s.atmosphere.molar_mass < 1.0)
                       || !(s.atmosphere.gamma >= 1.0 && s.atmosphere.gamma <= 2.0)) {
                        throw std::runtime_error(
                            "system: " + body->name + ": atmosphere.composition"
                            " resolves to a molar mass or gamma no gas in the"
                            " species table gives (atmo.h:gasSpecies)");
                    }
                }
                /* Now the level table can be integrated: it needs the gas (Rs), the body's
                   g, an anchored first level and a top, and must stay above 0 K all the
                   way up (atmo.h's invariants). Filling base_p here -- and nowhere else
                   -- is what keeps rho, p and T one column of air: the datum density is
                   EXACTLY the anchor's. The sea-level radius rides along (#683) and the g
                   on that same sphere (#697) -- the SAME one the aero pass reads through
                   dragAtm() -- or the air steps at every level seam. */
                if(!s.atmosphere.layers.empty()
                   && !resolveAtmoLevels(s.atmosphere.layers,
                                         s.atmosphere.sea_level_pressure,
                                         s.atmosphere.molar_mass, air_g,
                                         s.atmosphere.top(), body->seaLevelRadius())) {
                    throw std::runtime_error(
                        "system: " + body->name + ": atmosphere.layers must start at"
                        " alt 0, rise strictly to below height, keep T continuous"
                        " across each level seam and above 0 K, stay stably"
                        " stratified, and keep no warming level's lapse aimed at the"
                        " body's own gravity falloff (atmo.h:resolveAtmoLevels)");
                }
                /* #793: the ground's height term is THIS profile read at the terrain's
                   elevation, so a file whose relief asks for more than the ground's own
                   night end makes the law answer a negative kelvin at the summit -- two
                   authored numbers that do not fit, not a cold mountain. The readouts
                   assert this while baking, so refuse it here by name rather than aborting
                   in front of a player. Only the two rungs that need no star are checked. */
                if(s.reliefOn() && evenShareAuthored(s.even_share)) {
                    const double anchor = groundAnchor_K(s.temperature,
                                                         airDatum_K(s.atmosphere), 0.0);
                    if(anchor > 0.0) {
                        const double peak = (double)s.authoredPeak();
                        const double night = groundTemperature(anchor, s.even_share, 0.0);
                        /* The COLDEST term anywhere in the terrain's reach, not the one on
                           the highest ground: a warming level based below the peak puts
                           that cold mid-slope, and the bake asserts against the colder
                           number (#828; terragen.h:airProfileOffsetRange_K is the one kink
                           sampling both readouts use). Below the datum the term is 0, so
                           [0, peak] answers the same interval whatever the noise's floor
                           turns out to be. */
                        double off_lo = 0.0, off_hi = 0.0;
                        airProfileOffsetRange_K(s.atmosphere.layers, s.atmosphere.top(),
                                                0.0, peak, off_lo, off_hi);
                        const double at_peak = s.relief_K(peak);
                        if(night + off_lo < 0.0) {
                            throw std::runtime_error(
                                "system: " + body->name + ": surface relief asks for "
                                + std::to_string(off_lo) + " K somewhere across its "
                                + std::to_string(peak) + " m of ground"
                                + (off_lo < at_peak
                                       ? " (the coldest term sits mid-slope, under a warming"
                                         " level; the peak itself asks for only "
                                       + std::to_string(at_peak) + " K)"
                                       : "")
                                + ", which is deeper than the ground's own night end ("
                                + std::to_string(night) + " K) -- a summit would read below 0 K."
                                " Lower surface.amplitude, or state a larger surface.even_share");
                        }
                    }
                }
            }
            if(sv.contains("clouds")) {
                expectObjectBlock(sv["clouds"], body->name, "surface.clouds");
                const nlohmann::json &cv = sv["clouds"];
                /* `{}` sets `enabled` and paints a deck the file never asked for. */
                expectBlockRows(cv, body->name, "surface.clouds",
                                "at least coverage (and height, if it is not at the"
                                " default)");
                expectKnownKeys(cv, kCloudLevel, body->name);
                s.clouds.enabled = true;
                if(cv.contains("color") && cv["color"].is_array()
                   && cv["color"].size() >= 3) {
                    s.clouds.color = rgbFrom(cv["color"], body->name,
                                             "surface.clouds.color");
                }
                /* Absent means a sensible default; PRESENT-and-wrong is a typo, and these
                   four feed a texture baked at load and two shader uniforms. coverage is a
                   FRACTION of the globe (1.5 makes every pixel cloud), freq is a noise
                   scale that also divides the deck's drift offset (above ~1000 is below
                   the deck's own sampling), and height sits on the sea-level datum (#719). */
                auto cnum = [&](const char *key, float dflt, double lo, double hi) {
                    if(!cv.contains(key)) { return dflt; }
                    const double v = cv[key].is_number() ? cv[key].get<double>()
                                                       : std::numeric_limits<double>::quiet_NaN();
                    if(!std::isfinite(v) || v < lo || v > hi) {
                        char lb[32], hb[32];
                        std::snprintf(lb, sizeof lb, "%g", lo);
                        std::snprintf(hb, sizeof hb, "%g", hi);
                        throw std::runtime_error("system: '" + body->name
                                                 + "': surface.clouds." + key
                                                 + " must be a finite number in ["
                                                 + lb + ", " + hb + "]");
                    }
                    return (float)v;
                };
                s.clouds.height = cnum("height", 2500.0f, 0.0, 1.0e6);
                s.clouds.coverage = cnum("coverage", 0.6f, 0.0, 1.0);
                s.clouds.freq = cnum("freq", 10.0f, 0.01, 1000.0);
                s.clouds.drift = cnum("drift", 0.0f, -1.0, 1.0);
            }
            if(sv.contains("craters")) {
                expectObjectBlock(sv["craters"], body->name, "surface.craters");
                if(s.bands) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.craters needs a solid surface"
                          " (bands ignore it)");
                }
                const nlohmann::json &cv = sv["craters"];
                expectKnownKeys(cv, kCraterLevel, body->name);
                auto qnum = [&](const char *key, double dflt, double lo,
                                double hi, bool required) {
                    if(!cv.contains(key)) {
                        if(required) {
                            throw std::runtime_error("system: '" + body->name
                                + "': surface.craters needs numeric \"" + key + "\"");
                        }
                        return dflt;
                    }
                    const double v = cv[key].is_number() ? cv[key].get<double>()
                                                         : std::numeric_limits<double>::quiet_NaN();
                    if(!std::isfinite(v) || v < lo || v > hi) {
                        char lb[32], hb[32];
                        std::snprintf(lb, sizeof lb, "%g", lo);
                        std::snprintf(hb, sizeof hb, "%g", hi);
                        throw std::runtime_error("system: '" + body->name
                            + "': surface.craters \"" + key
                            + "\" must be a finite number in [" + lb + ", " + hb + "]");
                    }
                    return v;
                };
                CraterParams cp;
                const double count = qnum("count", 0.0, 1.0, 200000.0, true);
                if(std::floor(count) != count) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.craters \"count\" must be a whole number");
                }
                cp.count = (int)count;
                cp.min_radius = (float)qnum("min_radius", 0.0, 1.0, 1.0e7, true);
                cp.max_radius = (float)qnum("max_radius", 0.0, 1.0, 1.0e7, true);
                if(!(cp.max_radius > cp.min_radius)) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.craters needs max_radius > min_radius");
                }
                if(cp.max_radius > 0.5f * body->radius) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.craters max_radius must be <= 0.5 x body radius");
                }
                cp.size_power = (float)qnum("size_power", cp.size_power, 0.2, 8.0, false);
                cp.depth = (float)qnum("depth", cp.depth, 0.0, 1.0, false);
                cp.rim = (float)qnum("rim", cp.rim, 0.0, 2.0, false);
                cp.rim_width = (float)qnum("rim_width", cp.rim_width, 0.05, 2.0, false);
                cp.peak = (float)qnum("peak", cp.peak, 0.0, 1.5, false);
                cp.peak_radius = (float)qnum("peak_radius", cp.peak_radius,
                                             0.05, 0.95, false);
                s.craters = buildCraterField(body->seed, cp, body->radius);
                if(!s.craters) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.craters generated no catalogue");
                }
                printf("[terrain] %s: %d craters %.0f..%.0f m, %zu levels,"
                       " max depth %.0f m / rim %.0f m\n",
                       body->name.c_str(), cp.count, cp.min_radius,
                       cp.max_radius, s.craters->levels.size(),
                       s.craters->max_depth, s.craters->max_lift);
            }
            if(sv.contains("valleys")) {
                expectObjectBlock(sv["valleys"], body->name, "surface.valleys");
                if(s.heightmap || s.bands) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.valleys needs a procedural surface"
                          " (heightmap/bands ignore it)");
                }
                const nlohmann::json &vv = sv["valleys"];
                expectKnownKeys(vv, kValleyLevel, body->name);
                auto vnum = [&](const char *key, double dflt, double lo,
                                double hi) {
                    if(!vv.contains(key)) { return dflt; }
                    const double v = vv[key].is_number() ? vv[key].get<double>()
                                                         : std::numeric_limits<double>::quiet_NaN();
                    if(!std::isfinite(v) || v < lo || v > hi) {
                        char lb[32], hb[32];
                        std::snprintf(lb, sizeof lb, "%g", lo);
                        std::snprintf(hb, sizeof hb, "%g", hi);
                        throw std::runtime_error("system: '" + body->name
                            + "': surface.valleys \"" + key
                            + "\" must be a finite number in [" + lb + ", " + hb + "]");
                    }
                    return v;
                };
                s.valley_depth = (float)vnum("depth", s.valley_depth, 0.0, 2.0);
                s.valley_levels = (int)vnum("levels", s.valley_levels, 1.0, 8.0);
                s.valley_scale = (float)vnum("scale", s.valley_scale, 0.05, 16.0);
                s.valley_width = (float)vnum("width", s.valley_width, 0.05, 1.0);
                printf("[terrain] %s: valleys depth %.3f levels %d scale %.2f width %.2f\n",
                       body->name.c_str(), s.valley_depth, s.valley_levels,
                       s.valley_scale, s.valley_width);
            }
            if(sv.contains("terrace")) {
                expectObjectBlock(sv["terrace"], body->name, "surface.terrace");
                if(s.heightmap || s.bands) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.terrace needs a procedural surface"
                          " (heightmap/bands ignore it)");
                }
                const nlohmann::json &tv = sv["terrace"];
                expectKnownKeys(tv, kTerraceLevel, body->name);
                auto tnum = [&](const char *key, double dflt, double lo,
                                double hi) {
                    if(!tv.contains(key)) { return dflt; }
                    const double v = tv[key].is_number() ? tv[key].get<double>()
                                                         : std::numeric_limits<double>::quiet_NaN();
                    if(!std::isfinite(v) || v < lo || v > hi) {
                        char lb[32], hb[32];
                        std::snprintf(lb, sizeof lb, "%g", lo);
                        std::snprintf(hb, sizeof hb, "%g", hi);
                        throw std::runtime_error("system: '" + body->name
                            + "': surface.terrace \"" + key
                            + "\" must be a finite number in [" + lb + ", " + hb + "]");
                    }
                    return v;
                };
                s.terrace_step = (float)tnum("step", 0.0, 0.0, 20000.0);
                s.terrace_strength = (float)tnum("strength", s.terrace_strength, 0.0, 1.0);
                s.terrace_warp = (float)tnum("warp", s.terrace_warp, 0.0, 2.0);
                if(s.terrace_step > 4.0f * s.amplitude) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.terrace step must be <= 4 x surface.amplitude");
                }
                printf("[terrain] %s: terrace step %.0f m strength %.2f warp %.2f\n",
                       body->name.c_str(), s.terrace_step, s.terrace_strength,
                       s.terrace_warp);
            }
            if(sv.contains("shelf")) {
                expectObjectBlock(sv["shelf"], body->name, "surface.shelf");
                if(s.heightmap || s.bands) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.shelf needs a procedural surface"
                          " (heightmap/bands ignore it)");
                }
                const nlohmann::json &sh = sv["shelf"];
                expectKnownKeys(sh, kShelfLevel, body->name);
                auto snum = [&](const char *key, double dflt, double lo,
                                double hi) {
                    if(!sh.contains(key)) { return dflt; }
                    const double v = sh[key].is_number() ? sh[key].get<double>()
                                                         : std::numeric_limits<double>::quiet_NaN();
                    if(!std::isfinite(v) || v < lo || v > hi) {
                        char lb[32], hb[32];
                        std::snprintf(lb, sizeof lb, "%g", lo);
                        std::snprintf(hb, sizeof hb, "%g", hi);
                        throw std::runtime_error("system: '" + body->name
                            + "': surface.shelf \"" + key
                            + "\" must be a finite number in [" + lb + ", " + hb + "]");
                    }
                    return v;
                };
                s.shelf_height = (float)snum("height", 0.0, 1.0, 5000.0);
                s.shelf_strength = (float)snum("strength", s.shelf_strength, 0.0, 1.0);
                if(s.shelf_height > 0.0f && !s.has_sea) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.shelf needs a sea (has_sea)");
                }
                if(s.shelf_height > 0.0f) {
                    s.shelf_floor_m = shelfRawMargin(0.5f, s.shelf_height,
                                                     s.shelf_strength);
                }
                printf("[terrain] %s: shelf height %.0f m strength %.2f\n",
                       body->name.c_str(), s.shelf_height, s.shelf_strength);
            }
            if(sv.contains("dunes")) {
                expectObjectBlock(sv["dunes"], body->name, "surface.dunes");
                if(s.heightmap || s.bands) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.dunes needs a procedural surface"
                          " (heightmap/bands ignore it)");
                }
                if(s.has_sea) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.dunes needs a dry surface (has_sea)");
                }
                const nlohmann::json &du = sv["dunes"];
                expectKnownKeys(du, kDuneLevel, body->name);
                auto dnum = [&](const char *key, double dflt, double lo,
                                double hi) {
                    if(!du.contains(key)) { return dflt; }
                    const double v = du[key].is_number() ? du[key].get<double>()
                                                         : std::numeric_limits<double>::quiet_NaN();
                    if(!std::isfinite(v) || v < lo || v > hi) {
                        char lb[32], hb[32];
                        std::snprintf(lb, sizeof lb, "%g", lo);
                        std::snprintf(hb, sizeof hb, "%g", hi);
                        throw std::runtime_error("system: '" + body->name
                            + "': surface.dunes \"" + key
                            + "\" must be a finite number in [" + lb + ", " + hb + "]");
                    }
                    return v;
                };
                s.dune_height = (float)dnum("height", 0.0, 0.5, 1000.0);
                s.dune_wavelength = (float)dnum("wavelength", 350.0, 5.0, 100000.0);
                const double wlon = dnum("wind_lon", 0.0, -360.0, 360.0);
                const double wlat = dnum("wind_lat", 0.0, -90.0, 90.0);
                // std::numbers::pi, not M_PI: mingw's math.h does not define it.
                s.dune_axis = equirectDir((float)(wlon * std::numbers::pi / 180.0),
                                          (float)(wlat * std::numbers::pi / 180.0));
                printf("[terrain] %s: dunes height %.1f m wavelength %.0f m"
                       " wind %.1f,%.1f\n",
                       body->name.c_str(), s.dune_height, s.dune_wavelength,
                       wlon, wlat);
            }
            if(sv.contains("volcanoes")) {
                expectObjectBlock(sv["volcanoes"], body->name, "surface.volcanoes");
                if(s.bands) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.volcanoes needs a solid surface"
                          " (bands ignore it)");
                }
                const nlohmann::json &vo = sv["volcanoes"];
                expectKnownKeys(vo, kVolcanoLevel, body->name);
                auto vnum = [&](const char *key, double dflt, double lo,
                                double hi, bool required) {
                    if(!vo.contains(key)) {
                        if(required) {
                            throw std::runtime_error("system: '" + body->name
                                + "': surface.volcanoes needs numeric \"" + key + "\"");
                        }
                        return dflt;
                    }
                    const double v = vo[key].is_number() ? vo[key].get<double>()
                                                         : std::numeric_limits<double>::quiet_NaN();
                    if(!std::isfinite(v) || v < lo || v > hi) {
                        char lb[32], hb[32];
                        std::snprintf(lb, sizeof lb, "%g", lo);
                        std::snprintf(hb, sizeof hb, "%g", hi);
                        throw std::runtime_error("system: '" + body->name
                            + "': surface.volcanoes \"" + key
                            + "\" must be a finite number in [" + lb + ", " + hb + "]");
                    }
                    return v;
                };
                VolcanoParams vp;
                const double count = vnum("count", 0.0, 1.0, 64.0, true);
                if(std::floor(count) != count) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.volcanoes \"count\" must be a whole number");
                }
                vp.count = (int)count;
                vp.radius = (float)vnum("radius", 0.0, 100.0, 1.0e7, true);
                vp.height = (float)vnum("height", 0.0, 1.0, 50000.0, true);
                if(vp.radius > 0.5f * body->radius) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.volcanoes radius must be <= 0.5 x body radius");
                }
                vp.caldera = (float)vnum("caldera", vp.caldera, 0.0, 0.8, false);
                vp.caldera_depth = (float)vnum("caldera_depth",
                                               vp.caldera_depth, 0.0, 1.0, false);
                vp.shape = (float)vnum("shape", vp.shape, 0.3, 4.0, false);
                s.volcanoes = buildVolcanoField(body->seed, vp, body->radius);
                if(!s.volcanoes) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.volcanoes generated no cones");
                }
                printf("[terrain] %s: %d volcanoes radius %.0f m height %.0f m"
                       " caldera %.2f shape %.2f\n",
                       body->name.c_str(), vp.count, vp.radius, vp.height,
                       vp.caldera, vp.shape);
            }
            if(sv.contains("glacial")) {
                expectObjectBlock(sv["glacial"], body->name, "surface.glacial");
                if(s.heightmap || s.bands) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.glacial needs a procedural surface"
                          " (heightmap/bands ignore it)");
                }
                if(s.octaves <= 2) {
                    throw std::runtime_error("system: '" + body->name
                        + "': surface.glacial needs surface.octaves > 2");
                }
                const nlohmann::json &gl = sv["glacial"];
                expectKnownKeys(gl, kGlacialLevel, body->name);
                auto gnum = [&](const char *key, double dflt, double lo,
                                double hi) {
                    if(!gl.contains(key)) { return dflt; }
                    const double v = gl[key].is_number() ? gl[key].get<double>()
                                                         : std::numeric_limits<double>::quiet_NaN();
                    if(!std::isfinite(v) || v < lo || v > hi) {
                        char lb[32], hb[32];
                        std::snprintf(lb, sizeof lb, "%g", lo);
                        std::snprintf(hb, sizeof hb, "%g", hi);
                        throw std::runtime_error("system: '" + body->name
                            + "': surface.glacial \"" + key
                            + "\" must be a finite number in [" + lb + ", " + hb + "]");
                    }
                    return v;
                };
                s.glacial_depth = (float)gnum("depth", 0.0, 0.0, 2.0);
                s.glacial_levels = (int)gnum("levels", s.glacial_levels, 1.0, 8.0);
                s.glacial_scale = (float)gnum("scale", s.glacial_scale, 0.05, 16.0);
                s.glacial_width = (float)gnum("width", s.glacial_width, 0.05, 1.0);
                s.glacial_snowline = (float)gnum("snowline",
                                                 s.glacial_snowline, 1.0, 50000.0);
                printf("[terrain] %s: glacial depth %.3f levels %d scale %.2f"
                       " width %.2f snowline %.0f m\n",
                       body->name.c_str(), s.glacial_depth, s.glacial_levels,
                       s.glacial_scale, s.glacial_width, s.glacial_snowline);
            }
            if(sv.contains("rings")) {
                expectArrayBlock(sv["rings"], body->name, "surface.rings");
                int band_no = 0;
                for(const nlohmann::json &rv : sv["rings"]) {
                    ++band_no;
                    const std::string at = " band " + std::to_string(band_no)
                                         + " of surface.rings";
                    /* Refused, not skipped -- the policy the belts above state, and the one
                       #762 extended to whole blocks. A band that fails a check is a ring
                       that is simply not there, and a mistyped number is the likeliest way
                       to lose one: Saturn's B-ring at "outer": "117500000" rendered as
                       nothing, with no line saying why. */
                    if(!rv.is_object()) {
                        throw std::runtime_error("system: '" + body->name + "'" + at
                                                 + " must be an object");
                    }
                    expectKnownKeys(rv, kRingLevel, body->name);
                    RingParams rp;
                    if(rv.contains("name") && !rv["name"].is_string()) {
                        throw std::runtime_error("system: '" + body->name + "'" + at
                                                 + " has a non-string \"name\"");
                    }
                    rp.name = rv.value("name", std::string(""));
                    if(!rv.contains("inner") || !rv["inner"].is_number()
                       || !rv.contains("outer") || !rv["outer"].is_number()) {
                        throw std::runtime_error("system: '" + body->name + "'" + at
                                                 + " needs numeric \"inner\" and"
                                                   " \"outer\" [m from the centre]");
                    }
                    rp.inner = rv["inner"].get<double>();
                    rp.outer = rv["outer"].get<double>();
                    if(!(rp.inner >= 0.0) || !(rp.outer > rp.inner)) {
                        char ib[32], ob[32];
                        std::snprintf(ib, sizeof ib, "%g", rp.inner);
                        std::snprintf(ob, sizeof ob, "%g", rp.outer);
                        throw std::runtime_error("system: '" + body->name + "'" + at
                                                 + " needs 0 <= inner < outer (got "
                                                 + ib + ", " + ob + ")");
                    }
                    auto rnum = [&](const char *key, double dflt, double lo, double hi) {
                        if(!rv.contains(key)) { return dflt; }
                        const double v = rv[key].is_number() ? rv[key].get<double>()
                                                           : std::numeric_limits<double>::quiet_NaN();
                        if(!std::isfinite(v) || v < lo || v > hi) {
                            throw std::runtime_error("system: '" + body->name + "'" + at
                                                     + " \"" + key + "\" must be a finite"
                                                     + " number in [" + std::to_string((long long)lo)
                                                     + ", " + std::to_string((long long)hi) + "]");
                        }
                        return v;
                    };
                    rp.thickness = rnum("thickness", 0.0, 0.0, 1.0e9);
                    rp.albedo = (float)rnum("albedo", 0.5, 0.0, 1.0);
                    rp.opacity = (float)rnum("opacity", 0.8, 0.0, 1.0);
                    s.rings.push_back(rp);
                }
            }
        }
        // Per-body noise orientation: two irrational-angle turns so
        // neighbouring seeds land on uncorrelated surfaces.
        {
            const double a = body->seed * 2.39996322972865332;   // golden angle
            const double b = a * 1.618033988749895;
            const double ca = std::cos(a), sa = std::sin(a);
            const double cb = std::cos(b), sb = std::sin(b);
            const glm::dmat3 ry(ca, 0.0, -sa,  0.0, 1.0, 0.0,  sa, 0.0, ca);
            const glm::dmat3 rx(1.0, 0.0, 0.0,  0.0, cb, sb,  0.0, -sb, cb);
            s.seed_rot = glm::mat3(ry * rx);
        }

        // max_height + root terrain are the heavy phase (deferred to the
        // worker so the title can appear first).

        switch(body->type) {
        case BodyType::Star:
            body->shader = sunshader;
            body->colour_func = GetColourSun;
            break;
        case BodyType::Moon:
            body->shader = terrainshader;
            body->colour_func = GetColourMoon;
            break;
        case BodyType::Asteroid:
        case BodyType::DwarfPlanet:
        case BodyType::Comet:
            /* Airless rock, so the moon's colour path -- the palette in surface decides
               the colour anyway; a planet's path knows about sea and cloud, an asteroid
               never does. A comet nucleus has no coma or tail modelled yet, so it draws
               like the rock it is. */
            body->shader = terrainshader;
            body->colour_func = GetColourMoon;
            break;
        case BodyType::Planet:
            body->shader = terrainshader;
            body->colour_func = GetColourEarth;
            break;
        }

        // --- inertial (non-rotating) frame ---------------------------------
        Frame *f = new Frame;
        body->frame = f;                   // owned by body from here on
        f->name  = body->name + " (inertial)";
        f->body  = body;
        f->parent = nullptr;                 // wired in pass 2
        f->children.clear();
        f->rotating = false;
        f->pos = glm::dvec3(0, 0, 0);
        // GLM 1.0.0+: default-constructed matrices are zero, not identity.
        f->initial_orient = glm::dmat3(1.0);
        f->orient = glm::dmat3(1.0);
        f->vel = glm::dvec3(0);
        f->orb_ang_speed = 0;
        f->rot_ang_speed = 0;
        f->spin_axis = glm::dvec3(0, 1, 0);   // inertial frame does not spin
        f->soi = 1e6;
        f->root_pos = glm::dvec3(0);
        f->root_vel = glm::dvec3(0);
        f->root_orient = glm::dmat3(1.0);

        if(bv.contains("inertial")) {
            expectObjectBlock(bv["inertial"], body->name, "inertial");
            const nlohmann::json &in = bv["inertial"];
            expectKnownKeys(in, kInertialLevel, body->name);
            f->soi = numLeaf(in, "soi", body->name, "inertial", 1e6);
            /* A pos that is present but not exactly 3 numbers used to be SKIPPED: the
               body sat at its parent's origin and nothing said so, which is the same
               silent-deletion class as #762's wrong-typed block. Refuse it instead. */
            if(in.contains("pos")) {
                const nlohmann::json &pos = in["pos"];
                const bool ok = pos.is_array() && pos.size() == 3
                             && pos[0].is_number() && pos[1].is_number()
                             && pos[2].is_number();
                if(!ok) {
                    throw std::runtime_error("system: '" + body->name
                            + "': \"inertial.pos\" must be 3 numbers, got "
                            + (pos.is_array()
                              ? std::string("array of ") + std::to_string(pos.size())
                              : std::string(pos.type_name()))
                            + " -- delete the key to park the body at its parent's "
                            "origin (#762)");
                }
                f->pos = glm::dvec3(pos[0].get<double>(),
                                    pos[1].get<double>(),
                                    pos[2].get<double>());
            }
            f->orb_ang_speed = numLeaf(in, "orb_ang_speed", body->name, "inertial", 0.0);
            // Rates are magnitudes; the ORBITAL sense lives in orb_incl
            // (> 90 deg flips the plane normal). A negative rate would
            // double-encode and silently load prograde (a = cbrt(mu/w^2) drops
            // the sign) (#139).
            if(f->orb_ang_speed < 0.0) {
                throw std::runtime_error("system: '" + body->name
                        + "' has negative orb_ang_speed; encode retrograde "
                        "orbits with orb_incl > pi/2, not a negative rate");
            }
            // Optional orbital plane orientation (radians): orient =
            // R_Y(+raan) * R_X(i) maps the local orbital plane into the
            // parent frame.
            const double orb_incl = numLeaf(in, "orb_incl", body->name, "inertial", 0.0);
            const double lon_asc_node = numLeaf(in, "lon_asc_node", body->name,
                                      "inertial", 0.0);
            // #147: what orb_incl/lon_asc_node are REFERRED to. "orbit"
            // (default): the parent's orbital plane, composed here. "equator":
            // the parent's equator (the sheets' convention for regular moons);
            // composed in pass 2, where the axial tilt is resolved.
            const std::string incl_ref =
                in.value("incl_ref", std::string("orbit"));
            if(incl_ref != "orbit" && incl_ref != "equator") {
                throw std::runtime_error("system: '" + body->name
                        + "': inertial.incl_ref must be \"orbit\" or "
                        "\"equator\", got \"" + incl_ref + "\"");
            }
            if(incl_ref != "orbit" && !bv.contains("orbits")) {
                throw std::runtime_error("system: '" + body->name
                        + "': inertial.incl_ref needs a parent (no "
                        "\"orbits\" field)");
            }
            if(incl_ref == "orbit") {
                f->orient = planeOrient(orb_incl, lon_asc_node);
            }
        }

        // --- rotating (near-body) frame -------------------------------------
        // Every body gets one; SOI is DERIVED (shellEdge, authored rotating.soi
        // ignored). No "rotating" => a zero-spin DUMMY frame keeps switching working.
        const double shell = shellEdge(s.atmosphere.top());
        Frame *rf = new Frame;
        body->rot_frame = rf;              // owned by body from here on
        rf->name  = body->name + " (rotational)";
        rf->body  = body;
        rf->parent = f;                    // child of its own inertial frame
        rf->children.clear();
        rf->rotating = true;
        rf->pos = glm::dvec3(0, 0, 0);
        rf->initial_orient = glm::dmat3(1.0);
        rf->orient = glm::dmat3(1.0);
        rf->vel = glm::dvec3(0);
        rf->orb_ang_speed = 0;
        rf->spin_axis = glm::dvec3(0, 1, 0);   // no axial tilt by default
        rf->root_pos = glm::dvec3(0);
        rf->root_vel = glm::dvec3(0);
        rf->root_orient = glm::dmat3(1.0);
        // Datum + shell, in ONE expression, off the same float radius physics
        // uses: soi - seaLevelRadius() is then exactly shellEdge() for every body,
        // which is what science.h's orbit cut and bodylimits.h's asserts read.
        rf->soi = body->seaLevelRadius() + shell;
        if(bv.contains("rotating")) {
            expectObjectBlock(bv["rotating"], body->name, "rotating");
            const nlohmann::json &rot = bv["rotating"];
            expectKnownKeys(rot, kRotatingLevel, body->name);
            rf->rot_ang_speed = numLeaf(rot, "rot_ang_speed", body->name,
                                  "rotating", 0.0);
            // Same policy as orb_ang_speed: the SPIN sense lives in axial_tilt
            // (> 90 deg). A negative rate double-flips and breaks the calendar
            // (D -> 0 gate), so reject it (#139).
            if(rf->rot_ang_speed < 0.0) {
                throw std::runtime_error("system: '" + body->name
                        + "' has negative rot_ang_speed; encode retrograde "
                        "spin with axial_tilt > pi/2, not a negative rate");
            }
            // Optional axial tilt (rad): lean the pole toward +X, folded into
            // initial_orient. Spin stays about +Y so the pole IS the spin axis --
            // tilting spin_axis instead makes bands/rings precess once per rotation.
            const double axial_tilt = numLeaf(rot, "axial_tilt", body->name, "rotating", 0.0);
            // #141 rail-longitude angles: tilt_azimuth = where the pole leans
            // (0 = +X); spin_phase0 = epoch spin about +Y, the rail longitude of
            // surface lon 0 untilted (degrades past 90 deg of tilt).
            const double tilt_az = numLeaf(rot, "tilt_azimuth", body->name, "rotating", 0.0);
            const double phase0 = numLeaf(rot, "spin_phase0", body->name, "rotating", 0.0);
            if(axial_tilt != 0.0 || tilt_az != 0.0 || phase0 != 0.0) {
                const double ct = std::cos(axial_tilt), st = std::sin(axial_tilt);
                glm::dmat3 m(glm::dvec3(ct, -st, 0.0),
                             glm::dvec3(st,  ct, 0.0),
                             glm::dvec3(0.0, 0.0, 1.0));
                if(tilt_az != 0.0) {
                    m = railAz(tilt_az) * m;
                }
                // #147: the tilt part alone (no spin phase) is the body's
                // equator frame; equator-referred child rails hang under it
                // (pass 2), NOT under initial_orient.
                rf->equator_orient = m;
                if(phase0 != 0.0) {
                    m = m * railAz(phase0);
                }
                rf->initial_orient = m;
            }
        } else {
            rf->rot_ang_speed = 0.0;        // dummy: does not spin
        }
        f->rot_frame = rf;
        f->children.push_back(rf);

        /* APPLY THE WIND GENERATOR (#775), here and not in the atmosphere block, because
           the scaling is Ro = U / (2 Omega R) and this is the first point in the body's
           parse where Omega is known. What comes back is ordinary WindLevel rows, so
           windAt never learns a generator exists. The coverage law and the row budget
           run on the OUTPUT: a generator that emits a gap or past the budget refuses
           the file instead of painting a hole in the map. */
        if(!body->surface.atmosphere.wind_gen_law.empty()) {
            WindGenInfo gi;
            const size_t anchors = body->surface.atmosphere.wind.size();
            body->surface.atmosphere.wind = windGenerate(
                body->surface.atmosphere.wind, rf->rot_ang_speed,
                body->seaLevelRadius(), windGenSeed(body->name, body->seed), gi);
            body->surface.atmosphere.wind_gen_bands = gi.bands;
            body->surface.atmosphere.wind_gen_ro = gi.ro;
            body->surface.atmosphere.wind_gen_jet_deg = gi.jet_deg;
            body->surface.atmosphere.wind_gen_asked = gi.asked;
            if(body->surface.atmosphere.wind.size() > kWindMaxRows) {
                throw std::runtime_error(
                    "system: '" + body->name + "': wind_gen \""
                    + body->surface.atmosphere.wind_gen_law + "\" produced "
                    + std::to_string(body->surface.atmosphere.wind.size())
                    + " rows, over the 64 a linear windAt scan may hold -- that is a"
                      " generator bug, not an authoring one (#775)");
            }
            if(!windBandsCoverSphere(body->surface.atmosphere.wind)) {
                throw std::runtime_error(
                    "system: '" + body->name + "': wind_gen \""
                    + body->surface.atmosphere.wind_gen_law + "\" produced bands that"
                    " leave part of the body uncovered -- that is a generator bug, not"
                    " an authoring one (#775)");
            }
            /* A column this crowded leaves no room for even the three bands a belt needs,
               so wind_gen would sit there doing nothing while the author asked for belts
               -- same register as the other keys-that-do-nothing refusals in this file. */
            if(gi.clamped && gi.bands <= 1) {
                throw std::runtime_error(
                    "system: '" + body->name + "': wind_gen \""
                    + body->surface.atmosphere.wind_gen_law + "\" over " + std::to_string(anchors)
                    + " anchor rows cannot fit a single belt inside the 64-row budget"
                      " (3 rows per anchor minimum) -- author the belts, or thin the"
                      " column (#775)");
            }
            /* The author asked for one thing and the budget granted another; a silent
               reduction reads as "this body has 5 belts" in the dossier. */
            if(gi.clamped) {
                printf("caveat: %s: wind_gen's Rhines scale asked for %d belts per"
                       " hemisphere and the 64-row budget kept %d (%zu anchors)\n",
                       body->name.c_str(), gi.asked, (gi.bands - 1) / 2, anchors);
            }
        }

        body->refreshParamsCache();   // surface/radius/colour_func are final

        // Per-body progress so the caller can draw a "loading..." frame.
        if(progress) { progress(i, bodies.size(), body->name); }
    }

    // --- pass 2: wire the parent/child frame tree --------------------------
    // bv["inertial"] was shape-checked in pass 1 (#762), so the bare reads below
    // can only mean ABSENT -- keep that ordering. epoch: the root's authored
    // universe bound; 0 = not authored -> tripwire skipped.
    double root_soi_bound = 0.0;
    for(const nlohmann::json &bv : bodies) {
        if(bv.value("orbits", std::string("")).empty()) {
            root_soi_bound = bv.value("inertial", nlohmann::json::object())
                                 .value("soi", 0.0);
        }
    }
    for(size_t i = 0; i < sys.bodies.size(); i++) {
        TerrainBody *body = sys.bodies[i];
        const nlohmann::json &bv = bodies[i];
        const std::string parent_name = bv.value("orbits", std::string(""));
        if(parent_name.empty()) {
            // The star: root of the frame tree.
            if(sys.root != nullptr) {
                throw std::runtime_error("system: more than one root body");
            }
            sys.root = body;
        } else {
            TerrainBody *parent = sys.find(parent_name);
            if(parent == nullptr) {
                throw std::runtime_error("system: '" + body->name
                                         + "' orbits unknown body '"
                                         + parent_name + "'");
            }
            // A self-orbit makes the body its own child frame and recurses any
            // tree walk; the ring case (A<->B and longer) is refused just below,
            // where the whole chain can be walked.
            if(parent == body) {
                throw std::runtime_error("system: '" + body->name
                                         + "' cannot orbit itself");
            }
            /* A cycle has to die HERE: self-orbit was refused but the ring one was not,
               so Mun<->Minmus loaded and the first walk up a parent chain never came
               back (one core at 100 %, ignoring --timeout and SIGTERM). Walking the
               new parent's own chain to the root and refusing if it passes through
               this body catches a ring of any length, for one short walk per link. */
            for(Frame *up = parent->frame; up != nullptr; up = up->parent) {
                if(up == body->frame) {
                    throw std::runtime_error("system: '" + body->name + "' orbits '"
                                             + parent->name + "', which already orbits"
                                               " back to it -- the \"orbits\" chain has"
                                               " to end at the root");
                }
            }
            body->frame->parent = parent->frame;
            parent->frame->children.push_back(body->frame);

            // #147: equator-referred moon rails. orient = the parent's EQUATOR
            // frame * R_Y(+raan) * R_X(i): the moon's plane tips WITH the
            // parent's axis. Use equator_orient (tilt only, no spin phase) --
            // full initial_orient node-locks the rail to the prime meridian.
            {
                const nlohmann::json &ine =
                    bv.value("inertial", nlohmann::json::object());
                if(ine.value("incl_ref", std::string("orbit")) == "equator") {
                    // Pass 1 composes equator_orient before pass 2 reads it, so
                    // bodies-array order does not matter.
                    assert(parent->rot_frame && parent->rot_frame->rotating);
                    body->frame->orient =
                        parent->rot_frame->equator_orient
                        * planeOrient(ine.value("orb_incl", 0.0),
                                      ine.value("lon_asc_node", 0.0));
                }
            }

            Frame *f = body->frame;
            const double mu = parent->mu;
            const double w = f->orb_ang_speed;
            // Semi-major axis from the mean angular rate (Kepler III).
            const double a = (w != 0.0) ? cbrt(mu / (w * w)) : 0.0;
            // #140 tripwire (the magnitude twin of the rate-sign guard): a tiny
            // w*w underflows and a becomes inf (NaN rails), or lands absurdly
            // far. railStateFromElements only rejects a <= 0.
            if(w != 0.0 && !std::isfinite(a)) {
                throw std::runtime_error("system: '" + body->name
                        + "': orb_ang_speed too small to place an orbit "
                        "(semi-major axis overflows to infinity)");
            }
            if(w != 0.0 && root_soi_bound > 0.0 && a > root_soi_bound) {
                char ab[32], sb[32];
                std::snprintf(ab, sizeof ab, "%g", a);
                std::snprintf(sb, sizeof sb, "%g", root_soi_bound);
                throw std::runtime_error("system: '" + body->name
                        + "': orbit (semi-major axis " + ab + " m) exceeds "
                        "the universe bound " + sb + " m; orb_ang_speed is "
                        "too small");
            }

            // DERIVED inertial SOI (bodylimits.h): clear of the near-body
            // shell's hysteresis band and wide enough to contain the spawn bed.
            // Authored inertial.soi is ignored here.
            f->soi = inertialSoi(soiByLaw(law, a, body->mass, parent->mass),
                                 body->rot_frame->soi,
                                 shellEdge(body->surface.atmosphere.top()));

            // Epoch orbital state for the Kepler rail: e, arg_peri and the
            // epoch true anomaly default to the circular orbit through pos.
            if(w != 0.0) {
                const nlohmann::json &in =
                    bv.value("inertial", nlohmann::json::object());
                const double e = numLeaf(in, "ecc", body->name, "inertial", 0.0);
                const double arg_peri = numLeaf(in, "arg_peri", body->name,
                                            "inertial", 0.0);
                const double nu0 = in.contains("true_anomaly0")
                    ? numLeaf(in, "true_anomaly0", body->name, "inertial", 0.0)
                    : atan2(-f->pos.z, f->pos.x) - arg_peri;
                // The pos fallback keeps only the DIRECTION: the rail puts the
                // body at the conic's own radius, so an eccentric orbit written
                // by position silently loses it (#175). Throws, not asserts.
                if(!in.contains("true_anomaly0") && e != 0.0) {
                    throw std::runtime_error(
                        "system: '" + body->name + "' authors nonzero ecc with no"
                        " true_anomaly0: the epoch falls back to the DIRECTION of"
                        " inertial.pos (zero when pos is omitted), so the radius"
                        " is not the authored one -- author true_anomaly0");
                }
                if(!railStateFromElements(a, e, arg_peri, nu0, mu,
                                          f->orbit_pos0, f->orbit_vel0)) {
                    throw std::runtime_error("system: bad orbital elements "
                                             "for '" + body->name + "'");
                }
                f->parent_mu = mu;
                f->pos = f->orbit_pos0;
                f->vel = f->orbit_vel0;
            }
        }
    }

    if(sys.root == nullptr) {
        throw std::runtime_error("system: no root (star) body found");
    }

    // The ordering the game needs (bodylimits.h). Derived values cannot fail
    // these; this is the tripwire for future edits.
    for(TerrainBody *b : sys.bodies) {
        validateBodyLimits(b->name, b->seaLevelRadius(),
                           b->surface.atmosphere.top(),
                           b->rot_frame->soi, b->frame->soi);
    }

    // --- resolve the home planet (the calendar + default spawn body) ------
    if(!home_name.empty()) {
        sys.home = sys.find(home_name);
        if(sys.home == nullptr) {
            throw std::runtime_error("system: home body '" + home_name
                                     + "' not found");
        }
    } else if(sys.bodies.size() > 1) {
        // No explicit home: default to the first non-star body.
        for(size_t i = 0; i < sys.bodies.size(); i++) {
            if(sys.bodies[i] != sys.root) { sys.home = sys.bodies[i]; break; }
        }
    }

    // --- calendars ----------------------------------------------------------
    // Per-body calendar: SOLAR day (#201) x orbital period, year snapped to whole
    // days (midnight boundaries). Stars get an invalid calendar. epoch_year = the
    // displayed year at t == 0; solar systems author 2000 (J2000-referenced phases).
    const int epoch_year = doc.value("epoch_year", 1);
    // #202: optional proleptic-Gregorian civil calendar; the system's t=0 is
    // this civil epoch. The CLOCK runs a fixed 86400 s civil day; the measured
    // solar day goes to solar_day_seconds (calendar.h).
    long civil_epoch_days = 0;
    double civil_epoch_sod = 0.0;   // seconds-of-day at t=0
    bool use_civil = false;
    if(doc.contains("epoch_utc") && doc["epoch_utc"].is_string()) {
        const std::string s = doc["epoch_utc"].get<std::string>();
        int y = 0, mo = 1, d = 1, hh = 0, mi = 0, se = 0;
        const int nf = std::sscanf(s.c_str(), "%d-%d-%dT%d:%d:%d",
                                   &y, &mo, &d, &hh, &mi, &se);
        const int nd = std::sscanf(s.c_str(), "%d-%d-%d", &y, &mo, &d);
        const bool ok = (nf == 6 || nd == 3)
            && mo >= 1 && mo <= 12
            && d >= 1 && d <= civil_month_days(y, mo)
            && hh >= 0 && hh <= 23 && mi >= 0 && mi <= 59
            && se >= 0 && se <= 59;
        if(!ok) {
            throw std::runtime_error(
                std::string("system: bad epoch_utc '") + s
                + "' (want YYYY-MM-DD or YYYY-MM-DDTHH:MM:SSZ)");
        }
        civil_epoch_days = days_from_civil(y, (unsigned)mo, (unsigned)d);
        if(nf == 6) {
            civil_epoch_sod = (double)hh * 3600.0 + (double)mi * 60.0 + (double)se;
        }
        use_civil = true;
    }
    // Every body shares one sun (the star). Civil (#202) is the HOME clock
    // only; every other body keeps its own derived day.
    for(size_t i = 0; i < sys.bodies.size(); i++) {
        TerrainBody *b = sys.bodies[i];
        const double D = measureSolarDay(sys.root->frame, b, sys.root);
        const double Y = (b->frame && b->frame->orb_ang_speed > 0.0)
                       ? 2.0 * std::numbers::pi / b->frame->orb_ang_speed : 0.0;
        if(use_civil && b == sys.home) {
            b->cal = Calendar::makeCivil(civil_epoch_days, civil_epoch_sod, Y, D);
        } else {
            b->cal = Calendar::make(D, Y, epoch_year);
        }
    }

    /* #687: the star's output, derived ONCE here from its authored surface.temperature
       so nothing downstream re-derives it (solar.h owns the law). Only a star lights
       anything: a fixture that puts surface.temperature on a PLANET root would otherwise
       light its whole system, so the derivation is gated on isStar() and the mistake is
       printed rather than carried. A star with no authored temperature lights nothing,
       said out loud. */
    /* #729: starLuminosity asserts a non-negative temperature (its fourth power is what
       lights the system), so the sentinel must never reach it. That is the whole guard --
       one rung, and the dark-sun warning below still fires. */
    if(sys.root->isStar() && thermalAuthored(sys.root->surface.temperature)) {
        sys.root->star_luminosity = starLuminosity(sys.root->radius,
                                                   sys.root->surface.temperature);
    } else if(!sys.root->isStar() && thermalAuthored(sys.root->surface.temperature)) {
        printf("[solar] WARNING: the frame-tree root '%s' is not a star yet authors "
               "surface.temperature; nothing in this system receives insolation.\n",
               sys.root->name.c_str());
    }
    /* Name the cause that is actually true, and print it once. The plain "authors no
       surface.temperature" line was FALSE for the commonest way a system ends up dark:
       a root that is NOT a star and DOES author a temperature -- the two lines read
       together contradicted each other and sent an author hunting the wrong key. */
    const bool starred = sys.root->isStar();
    const bool stated = thermalAuthored(sys.root->surface.temperature);
    if(sys.root->star_luminosity <= 0.0 && (starred || !stated)) {
        /* Three different causes, one sentence each; the (starred && stated) case is a
           star that DID author its temperature and whose output still derives to 0, so
           the "does not author" wording would blame the wrong key. */
        const char *why = !starred
            ? " (it is not a star, and it authors no surface.temperature either)"
            : (stated ? " -- its authored surface.temperature and radius derive a"
                        " luminosity of 0"
                      : " (a star's output is derived from its authored"
                        " surface.temperature, which this one does not author)");
        printf("[solar] caveat: no body in this system receives any insolation: the"
               " frame-tree root '%s' has no derived luminosity%s.\n",
               sys.root->name.c_str(), why);
    }

    /* #687: the same audit for the ground. A system file can state the ground's
       temperature twice -- once as the surface field (what a ground radiometer and a
       part's skin START at), once as the air's datum temperature (what the column above
       weighs). When the generators read ONE published row for both the line says so;
       when the two rows differ the difference is PRINTED -- some do (Jupiter's sheet
       disagrees with itself). It prints rather than WARNINGs because a warning the
       shipped catalogue trips on every load is a warning nobody reads. */
    for(TerrainBody *b : sys.bodies) {
        /* What the air's datum temperature IS, by the only law that defines it:
           drag.h:airTemperature at alt 0 -- the first level's base_T for a layered
           profile, g H M / R for a scale-height body (#686). Quoting the authored field
           instead would be a different number on half the catalogue. */
        const double airT = airTemperature(dragAtm(b->surface.atmosphere, *b), 0.0);
        const double groundT = b->surface.temperature;
        if(!(airT > 0.0) && !thermalAuthored(groundT)) {
            continue;   // nothing sourced: the readouts dash, and say nothing here
        }
        char surface_s[24], air[24], note[64];
        if(thermalAuthored(groundT)) {
            std::snprintf(surface_s, sizeof surface_s, "%11.2f K", groundT);
        } else {
            std::snprintf(surface_s, sizeof surface_s, "          - ");
        }
        if(airT > 0.0) {
            std::snprintf(air, sizeof air, "%11.2f K", airT);
        } else {
            std::snprintf(air, sizeof air, "          - ");
        }
        if(thermalAuthored(groundT) && airT > 0.0) {
            const double dT = groundT - airT;
            if(std::fabs(dT) < 0.5) {
                std::snprintf(note, sizeof note,
                              "  (one published row states both)");
            } else {
                std::snprintf(note, sizeof note,
                              "  (two rows, %.2f K apart)", dT);
            }
        } else {
            note[0] = '\0';
        }
        /* On a star this line's "surface" is its photosphere -- the number the whole
           system's light comes from, which is exactly why the line is worth printing
           for the star too. The readouts that mean a GROUND dash for a star instead
           (tick.cpp's --solar-log does). */
        printf("         thermal  %-13s albedo %6s surface %s air base %s%s\n",
               b->name.c_str(),
               albedoAuthored(b->surface.bond_albedo) ? "authored" : "  -   ",
               surface_s, air, note);
    }

    // Recompute root-relative frame values before the first render.
    sys.root->frame->UpdateOrbitRails(0.0);

    /* #687: read the whole insolation chain back as one number a reader KNOWS. The
       star's temperature is a single authored figure, so no internal check can see it
       move (the #684/#686 meta-law); this is the load-time twin of the generator's
       --check. Kerbin and Earth both expect ~1361 W/m^2 at their own rails, so a
       decimal-point mistake in a star's temperature -- which a [0, 1e6] K bound
       admits -- shows up here as a home world sitting in 13,610,000 W/m^2 of light. */
    if(sys.root->star_luminosity > 0.0 && sys.home && sys.home->frame) {
        const SunSample ss = sunSample(sys.root->star_luminosity,
                                       sys.root->frame->root_pos,
                                       sys.home->frame->root_pos);
        printf("         solar    %-13s L %14.4g W; home %-9s reads %10.1f W/m2 at "
               "%.4g m\n",
               sys.root->name.c_str(), sys.root->star_luminosity,
               sys.home->name.c_str(), ss.flux, ss.dist_m);
    }

    printf("Loaded system '%s': %zu bodies (home=%s, belts=%zu, buildings=%zu)\n",
           path, sys.bodies.size(),
           sys.home ? sys.home->name.c_str() : "(none)", sys.belts.size(),
           sys.world_buildings.size());
    /* A relief dial that lands nowhere looks like a failed idea rather than a dial
       with nothing to act on -- say which it was (#1574 priced it, #1578 hit it). */
    if(terrain_colour_wash >= 0.0f) {
        printf("[terrain] --terrain-colour-wash %.2f on %zu bodies: every colour keeps"
               " its brightness and loses chroma; the shipped value is 0.50 (#1623)\n",
               terrain_colour_wash, sys.bodies.size());
    }
    if(terrain_micro_amplitude >= 0.0f && terrain_micro_landed == 0) {
        printf("[terrain] --terrain-micro applied to NO body: none of them has a"
               " heightmap (the band lifts off the texel floor)\n");
    }
    if(terrain_residual_amplitude >= 0.0f && terrain_residual_landed == 0) {
        printf("[terrain] --terrain-residual applied to NO body: none of them has"
               " a surface block\n");
    }
    if(terrain_rough_ref >= 0.0f && terrain_rough_landed == 0) {
        printf("[terrain] --terrain-rough applied to NO body: none of them has a"
               " near-field band on a heightmap to scale (#1580)\n");
    }
    if(terrain_relief_site_margin >= 0.0f && relief_site_bodies == 0) {
        printf("[terrain] --terrain-relief-site applied to NO body: none of them has"
               " a heightmap, so there is no near-field band to gate (#1579)\n");
    }
    if(terrain_site_floor >= 0.0f && site_floor_bodies == 0) {
        printf("[terrain] --terrain-site-floor applied to NO body: none of them has"
               " authored sites whose cores could stand on it (#1602)\n");
    }
    if(relief_site_bodies > 0 && relief_site_active == 0) {
        printf("[terrain] relief_site_margin is set but the near-field band is off"
               " on every body, so it changes nothing (#1581)\n");
    }
    if(terrain_sea_shelf_depth > 0.0f && shelf_tint_bodies == 0) {
        printf("[terrain] --terrain-sea-shelf applied to NO body: none of them has"
               " a flat sea on a heightmap, which is the only floor this can read"
               " (#1584)\n");
    }
    if((terrain_palette_lat_w >= 0.0f || terrain_palette_lat_alt >= 0.0f
        || terrain_palette_lat_alt_polar >= 0.0f || terrain_palette_lat_floor >= 0.0f)
       && palette_lat_bodies == 0) {
        printf("[terrain] --terrain-pal-lat / --terrain-pal-floor applied to NO body:"
               " none of them authors a surface.palette_lat ramp to blend over its"
               " height colours (#1599, #1634)\n");
    }
    if((terrain_water_glint >= 0.0f || terrain_water_wave >= 0.0f)
       && sea_look_bodies == 0) {
        printf("[terrain] --terrain-water applied to NO body: none of them has a"
               " sea, flat or mesh, for it to shimmer (#1585)\n");
    }

    cleanup.commit = true;   // build complete: the caller now owns the bodies
    return sys;
}

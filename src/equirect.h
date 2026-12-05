#pragma once
// equirect.h -- the game's ONE equirectangular (lon, lat) <-> direction
// convention over a body's ROTATING frame, and the shared map layout.
// Everything that maps a surface direction to a map column (or back) MUST
// go through these: no local atan2 / sin/cos lon formulas.
//
// Axes: north = +Y, lon 0 = +X (the rail longitude zero, #146/#200),
// lon +pi/2 = -Z (east). Forward is (cos lat cos lon, sin lat, -cos lat
// sin lon); inverse lon = atan2(-z, x) unwrapped to [0, 2pi). Surface lon 0
// is the prime meridian, so map, HUD and rail azimuths share one.
//
// Map layout: lon 0 at the LEFT edge (column 0), north up (row 0). Poles-on-
// rows grids scale v by h-1; a tileable bake samples pixel CENTRES over H.
// create_atmosphere_mesh carries unwrapped phi = atan2(z, x) in its colour
// slot, and surface lon is -phi (mod 2pi).

#include <cassert>
#include <cmath>
#include <limits>
#include <numbers>
#include <vector>

#include <glm/glm.hpp>

#include "angmath.h"   // asinUnit: the bounded-ratio spelling (#622)

/* "No coordinate was given", for the DEGREES spelling the authored coordinates
   below use (a pad's lat_deg/lon_deg, a start ship's lat/lon). NaN, not a number
   outside the range: every pair in [-90,90] x (any angle) is a real place. NaN never
   equals itself, so test it with isnan(), never `!= kNoCoord`. */
inline constexpr double kNoCoord = std::numeric_limits<double>::quiet_NaN();

/* The lon half of the authored-coordinate law: wrap once, AT THE PARSE, into
   [0, 360). That is what makes the angle the trig sees and the number a readout
   echoes the SAME number; an echo that fmod'd afterwards would print a tidy place
   the ship is not at. Same law as equirectLonLat, which unwraps to [0, 2pi). */
inline double wrapLonDeg(double lon_deg) {
    const double w = std::fmod(lon_deg, 360.0);
    return w < 0.0 ? w + 360.0 : w;
}

/* The signed sibling, for an angle typed as a TURN: a bank or sideslip keeps which way it was
   asked, so roll=370 echoes +10 and -77.7 stays negative. Same law as lon's otherwise: wrap at
   the parse, so the angle the trig sees and the echoed number are ONE number. */
inline double wrapSignedDeg(double deg) {
    const double w = std::fmod(deg, 360.0);
    return w > 180.0 ? w - 360.0 : (w <= -180.0 ? w + 360.0 : w);
}

// (lon, lat) -> unit direction. lon 0 = +X, +pi/2 = -Z, north = +Y.
inline glm::dvec3 equirectDir(double lon, double lat) {
    const double cl = std::cos(lat);
    return glm::dvec3(cl * std::cos(lon), std::sin(lat), -cl * std::sin(lon));
}

inline glm::vec3 equirectDir(float lon, float lat) {
    const float cl = std::cos(lat);
    return glm::vec3(cl * std::cos(lon), std::sin(lat), -cl * std::sin(lon));
}

// Unit direction -> (lon, lat), lon unwrapped to [0, 2pi).
inline void equirectLonLat(const glm::dvec3 &d, double &lon, double &lat) {
    lat = asinUnit(d.y);
    lon = std::atan2(-d.z, d.x);
    if(lon < 0.0) { lon += 2.0 * std::numbers::pi; }
}

/* The same inverse in the DEGREES spelling an authored table is keyed by (a wind row's band
   #767, a pad's lat_deg/lon_deg), spelled once so a file's key and a direction's unwrap cannot
   drift apart. wrapLonDeg() runs AFTER the scale: 2*pi rounds to a 360 no half-open band
   covers, and a place outside every band is not a place. */
inline void equirectLonLatDeg(const glm::dvec3 &d, double &lon_deg, double &lat_deg) {
    double lon = 0.0, lat = 0.0;
    equirectLonLat(d, lon, lat);
    constexpr double rad2deg = 180.0 / std::numbers::pi;
    lon_deg = wrapLonDeg(lon * rad2deg);
    lat_deg = lat * rad2deg;
}

/* Local horizontal unit vectors at a surface direction, in equirectDir's rotating-frame
   axes: east along INCREASING lon, north along increasing lat. This is the only place that
   basis is spelled (#688). EXACTLY at a pole east falls back to lon 0's east: arbitrary,
   but never NaN and never off the horizontal plane. */
inline glm::dvec3 equirectEast(const glm::dvec3 &up) {
    const glm::dvec3 e(up.z, 0.0, -up.x);
    const double l2 = glm::dot(e, e);
    if(l2 < 1e-24) { return glm::dvec3(0.0, 0.0, -1.0); }   // a pole: lon 0's east
    return e * (1.0 / std::sqrt(l2));
}

inline glm::dvec3 equirectNorth(const glm::dvec3 &up, const glm::dvec3 &east) {
    return glm::cross(up, east);
}

/* THE SURFACE MAP'S VELOCITY ARROW (#1283). A ground-relative horizontal velocity (east and
   north in m/s, the basis above) becomes an offset in IMAGE space, where the picture puts east
   at +x and north at -y -- the same distortion the map itself paints. The scale is a fixed
   pixels-per-m/s, deliberately NOT the window's zoom: panning in must not make the hull faster.
   BELOW deadMps there is no arrow at all, and that is NOT the minPx rule: a parked hull's
   rotating-frame speed is jitter, not motion, and drawing it points a bearing at nothing. */
struct SurfArrow { double dx, dy, len; };
inline SurfArrow surfTrackArrow(double vEast, double vNorth, double pxPerMps,
                                double deadMps, double minPx, double maxPx) {
    const double speed = std::hypot(vEast, vNorth);
    if(speed <= deadMps || pxPerMps <= 0.0) { return {0.0, 0.0, 0.0}; }
    double len = speed * pxPerMps;
    if(minPx > 0.0 && len < minPx) { len = minPx; }
    if(maxPx > 0.0 && len > maxPx) { len = maxPx; }
    const double s = len / speed;
    return {vEast * s, -vNorth * s, len};
}

/* A COMPASS BEARING IN IMAGE SPACE (#1321). Same convention as the arrow above and the same
   spelling as [surfinfo]'s hdg=: degrees, 0 = north, 90 = east. A bearing and not a velocity
   because the arrow's deadband refuses to draw one off physics jitter, while a parked hull on a
   windy body still has a nose that moves. */
inline glm::dvec2 surfBearingImage(double bearingDeg) {
    const double r = bearingDeg * std::numbers::pi / 180.0;
    return {std::sin(r), -std::cos(r)};
}

inline void equirectLonLat(const glm::vec3 &d, float &lon, float &lat) {
    lat = std::asin(glm::clamp(d.y, -1.0f, 1.0f));
    lon = std::atan2(-d.z, d.x);
    if(lon < 0.0f) { lon += 2.0f * std::numbers::pi_v<float>; }
}

// Fractional pixel (u, v) of a w x h poles-on-rows map (surfmap /
// heightmap): u = lon/2pi * w (lon 0 at column 0), v = (pi/2 - lat)/pi
// * (h-1) (row 0 = north pole, row h-1 = south).
inline void equirectPixel(double lon, double lat, int w, int h,
                          double &u, double &v) {
    assert(w >= 2 && h >= 2);
    u = lon / (2.0 * std::numbers::pi) * (double)w;
    v = (std::numbers::pi * 0.5 - lat) / std::numbers::pi * (double)(h - 1);
}

inline void equirectPixel(float lon, float lat, int w, int h,
                          float &u, float &v) {
    assert(w >= 2 && h >= 2);
    u = lon / (2.0f * std::numbers::pi_v<float>) * (float)w;
    v = (std::numbers::pi_v<float> * 0.5f - lat) / std::numbers::pi_v<float>
      * (float)(h - 1);
}

/* The map WINDOW's overlay layout, spelled once (#845): a CONTINUOUS fraction of the image,
   (u, v) in [0,1], not a pixel index -- a baked picture is drawn edge to edge. Everything the
   Surface Map draws over its bake (ship dot, graticule, site markers, the cursor inverse) goes
   through this pair so they agree to the pixel. Deliberately NOT the bake's law nor the
   tileable centre layout: a marker on a screen is a different question from a grid sample. */
inline void equirectOverlayPixel(double lon, double lat, double &u, double &v) {
    u = lon / (2.0 * std::numbers::pi);
    v = (std::numbers::pi * 0.5 - lat) / std::numbers::pi;
}

/* The inverse: a fraction of the drawn image -> the direction the overlay points at. Nothing
   clamps, so a panned-off mouse stays visibly off the map rather than reading a wrapped
   coordinate; the caller decides whether the point is on the map at all. */
inline void equirectOverlayLonLat(double u, double v, double &lon, double &lat) {
    lon = u * 2.0 * std::numbers::pi;
    lat = std::numbers::pi * 0.5 - v * std::numbers::pi;
}

/* [rad] The worst angular distance between the overlay law above and the poles-on-rows bake
   law: the dot, the graticule and the cursor sit at most half a row away from the colour under
   them, worst at the two ends (tests/test_surfmap.cpp pins it over every row, #845). */
inline double equirectOverlayGap(int h) {
    assert(h >= 2);
    return std::numbers::pi / (2.0 * (double)h);
}

/* Row j's latitude on a w x h poles-on-rows grid [rad]. Spelled once because both grid
   lookups below need it and the #802 pin in tests/test_surfmap.cpp compares their bits.
   The SOUTH endpoint is pinned rather than computed: an unpinned last row lands a hair off
   -pi/2, which makes cos NEGATIVE and mirrors the whole row to the antipodal meridian (#844). */
inline double equirectRowLat(int j, int h) {
    assert(h >= 2 && j >= 0 && j < h);
    if(j == h - 1) { return -std::numbers::pi * 0.5; }
    return std::numbers::pi * 0.5 - std::numbers::pi * (double)j / (double)(h - 1);
}

/* Pixel (i, j) -> unit direction on a w x h poles-on-rows map (the grid sample at i, j --
   NOT the pixel centre). Two spellings of one lookup, on purpose: this one derives lon/lat
   from the indices, and is the reference the tables below are pinned against as well as what
   a one-off lookup wants; the EquirectTrig overload answers the same question with no
   transcendental, which is what a full-map sweep wants. Nothing in src/ calls this form any
   more -- every sweep builds tables -- so the tests are what keep it from drifting. */
inline glm::dvec3 equirectDirAt(int i, int j, int w, int h) {
    assert(w >= 2 && h >= 2);
    const double lon = 2.0 * std::numbers::pi * (double)i / (double)w;
    const double lat = equirectRowLat(j, h);
    return equirectDir(lon, lat);
}

/* The same grid's trig, paid for once per COLUMN and once per ROW instead of once per pixel
   (#802). The tables live HERE because the grid law is this file's, and a sweep with its own
   hoisted tables would be a second spelling free to drift. The directions equirectDirAt builds
   are BIT-FOR-BIT the ones here; pinned in tests/test_surfmap.cpp.
   POLES-ON-ROWS only: a tileable bake that samples pixel CENTRES wants EquirectTrigCentres. */
struct EquirectTrig {
    std::vector<double> cos_lon, sin_lon;   // [w], indexed by column
    std::vector<double> cos_lat, sin_lat;   // [h], indexed by row
    /* [rad] The grid's OWN angles, not only their trig. Kept here rather than in the sweep that
       needs them (the lagged ground's hour angle, #794) so a lag cannot be defined against a
       grid the engine does not paint. */
    std::vector<double> lon, lat;
    /* [deg] The same grid's PLACES in the degrees spelling an authored table is keyed by (#824,
       #767's wind bands): longitude per COLUMN, latitude per ROW, built by running
       equirectLonLatDeg on this file's own forward law.
       lat_deg is BIT-FOR-BIT what the per-pixel inverse answers; lon_deg is NOT -- scaling two
       doubles rounds differently per row, so the old per-pixel spelling answered the same column
       differently in different rows. A pixel within ~1e-13 deg of an authored longitude band edge
       can therefore pick the other band. Pinned in tests/test_surfmap.cpp. */
    std::vector<double> lon_deg, lat_deg;
};

/* equirectDirAt for a grid whose trig is already in hand: same direction, no transcendentals.
   Bounds ASSERTED rather than assumed: past-the-end indexing answers a plausible heap neighbour,
   i.e. silently wrong pixels rather than a crash.
   Defined ABOVE equirectTrig because that builder calls it, so the latitude a wind row is keyed
   by is literally the latitude the sweep paints that row at. */
inline glm::dvec3 equirectDirAt(const EquirectTrig &t, int i, int j) {
    assert(i >= 0 && i < (int)t.cos_lon.size()
       && j >= 0 && j < (int)t.cos_lat.size());
    const double cl = t.cos_lat[(size_t)j];
    return glm::dvec3(cl * t.cos_lon[(size_t)i], t.sin_lat[(size_t)j],
                      -cl * t.sin_lon[(size_t)i]);
}

inline EquirectTrig equirectTrig(int w, int h) {
    assert(w >= 2 && h >= 2);
    EquirectTrig t;
    t.cos_lon.resize((size_t)w);
    t.sin_lon.resize((size_t)w);
    t.cos_lat.resize((size_t)h);
    t.sin_lat.resize((size_t)h);
    t.lon.resize((size_t)w);
    t.lat.resize((size_t)h);
    t.lon_deg.resize((size_t)w);
    t.lat_deg.resize((size_t)h);
    for(int i = 0; i < w; i++) {
        const double lon = 2.0 * std::numbers::pi * (double)i / (double)w;
        t.lon[(size_t)i] = lon;
        t.cos_lon[(size_t)i] = std::cos(lon);
        t.sin_lon[(size_t)i] = std::sin(lon);
        // The column's OWN place: the forward law at lat 0, inverted.
        double ld = 0.0, ad = 0.0;
        equirectLonLatDeg(equirectDir(lon, 0.0), ld, ad);
        t.lon_deg[(size_t)i] = ld;
    }
    for(int j = 0; j < h; j++) {
        const double lat = equirectRowLat(j, h);
        t.lat[(size_t)j] = lat;
        t.cos_lat[(size_t)j] = std::cos(lat);
        t.sin_lat[(size_t)j] = std::sin(lat);
        /* The row's OWN place: this grid's column 0, by the same function a pixel uses. */
        double ld = 0.0, ad = 0.0;
        equirectLonLatDeg(equirectDirAt(t, 0, j), ld, ad);
        t.lat_deg[(size_t)j] = ad;
    }
    return t;
}

/* The TILEABLE layout at the top of this file, spelled once (#825): pixel CENTRES with v
   scaled by H, so row 0 sits a half-row south of the pole. A separate TYPE rather than a flag
   on EquirectTrig: the two answer DIFFERENT directions for the same (i, j), and handing the
   deck the wrong table would slide it half a pixel with nothing in the log to show it.
   FLOAT because the bake and cloudShader.vs are float. */
struct EquirectTrigCentres {
    std::vector<float> cos_lon, sin_lon;   // [W], the column's centre
};

/* The centre formulas themselves: this is what the tileable grid IS. */
inline float equirectCentreLon(int i, int W) {
    assert(W >= 1 && i >= 0 && i < W);
    return ((float)i + 0.5f) / (float)W * 2.0f * (float)std::numbers::pi;
}

inline float equirectCentreLat(int j, int H) {
    assert(H >= 1 && j >= 0 && j < H);
    return (0.5f - ((float)j + 0.5f) / (float)H) * (float)std::numbers::pi;
}

/* The column trig, once per COLUMN. There is deliberately NO per-row table: measured, it is
   never faster, because kept in registers the row's cos/sin are already free. The bake's own
   bake_ms= print (terrain.h) is where to watch the cost -- the FBM noise, not this, dominates. */
inline EquirectTrigCentres equirectTrigCentres(int W) {
    assert(W >= 1);
    EquirectTrigCentres t;
    t.cos_lon.resize((size_t)W);
    t.sin_lon.resize((size_t)W);
    for(int i = 0; i < W; i++) {
        const float lon = equirectCentreLon(i, W);
        t.cos_lon[(size_t)i] = std::cos(lon);
        t.sin_lon[(size_t)i] = std::sin(lon);
    }
    return t;
}

/* equirectDir(lon, lat) at a centre-sampled column, with the ROW's cos/sin latitude handed in
   (see above: that is the shape the bake measures fast). Bit-for-bit equirectDir at the same
   centre, pinned in tests/test_surfmap.cpp -- not because the deck could show a one-ulp
   difference (the coverage map is R8, and the mip-filtered shell averages 255 steps anyway),
   but because a perf rewrite is exactly the change that silently re-baselines pixels, and a
   half-pixel slide against cloudShader.vs is a bug no log would show.
   Bounds asserted like the other overload: past-the-end vector indexing answers a plausible
   heap neighbour. The handed row trig is asserted unit-length for a narrower reason: cos_lat and
   sin_lat are two bare floats, so handing this the row's INDICES compiles clean and paints a
   non-unit direction; cl*cl+sl*sl is 1 to within float rounding, and catching a swapped pair is
   out of reach -- that one is what the pin is for. */
inline glm::vec3 equirectDirAt(const EquirectTrigCentres &t, int i,
                               float cos_lat, float sin_lat) {
    assert(i >= 0 && i < (int)t.cos_lon.size());
    assert(std::fabs(cos_lat * cos_lat + sin_lat * sin_lat - 1.0f) < 1e-4f);
    return glm::vec3(cos_lat * t.cos_lon[(size_t)i], sin_lat,
                     -cos_lat * t.sin_lon[(size_t)i]);
}

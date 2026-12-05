// atmo.h -- an atmosphere's three facts: what its air is MADE of (gasSpecies, resolveMix),
// how it STACKS with altitude (AtmoLayer, levelPressure) and how it MOVES (WindLevel,
// windAt, #688). WHAT IS HERE IS LEVEL-LOCAL; deciding WHICH level an altitude falls in is
// drag.h's call, where a body's table, its top and its flat floor live.

#pragma once

#include <algorithm>
#include <cassert>   // the header must be includable on its own
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

#include <glm/glm.hpp>  // windAt returns (east, north, up) as one dvec3

#include "constants.h"  // kGasR, for the hydrostatic integration below
#include "equirect.h"   // wrapLonDeg: the ONE lon-wrap law, which a wind band is keyed by

/* One level of an altitude-temperature profile: from `base_alt` up to the next level's
   base_alt (or the air top for the last one), T(alt) = base_T + lapse * (alt - base_alt)
   [K], lapse in K/m. A level LAPSES -- it is NOT a constant-T slab, and lapse 0 is the only
   isothermal one. Why one scale_height cannot also state T: the TRIO LOCK, docs/aero.md. */
// Load invariants, refused by system.cpp: level 0 based at the sea-level DATUM (terrain.h:
// seaLevelRadius), air below it FLAT (#245); base_alt strictly increasing and the last level
// BELOW the body's air `top`; T > 0 at each level's ceiling; a seam within kAtmoSeamTol;
// lapse above -g / Rs; no warming lapse landing within kAtmoPoleTol.
struct AtmoLayer {
    /* [m above the sea-level datum], GEOMETRIC, and a `lapse` is K per that SAME coordinate.
       Published standards state their rows at GEOPOTENTIAL heights, so such a table is
       converted before it is written (utils/make_solar_system.py, heights: "geopotential",
       #690) and its gradient arrives as a CHORD across the span the level lapses through. */
    double base_alt = 0.0;
    double base_T = 0.0;     // [K] at base_alt
    double lapse = 0.0;      // [K/m]; 0 = isothermal level
    double base_p = 0.0;     // [Pa] at base_alt; RESOLVED at load, not authored
};

/* T [K] at alt inside level L. Zero means unusable (a NaN altitude, or a lapse the
   loader did not already refuse), and every caller fails CLOSED on it. */
inline double levelTemperature(const AtmoLayer &L, double alt) {
    const double T = L.base_T + L.lapse * (alt - L.base_alt);
    return (T > 0.0) ? T : 0.0;
}

/* THE AIR'S OWN MOTION (#688). A wind is a VELOCITY, never a force term: the flow at a
   surface is `v_ship - v_air`, so Mach, the jet gate and the air-relative prograde marker
   all read it for free. One row per altitude, because the honest picture is a PROFILE and
   not a number. The loader refuses an unsorted band, a table past kWindMaxRows and any
   COMPONENT past kWindMaxSpeed -- per axis, so a row may total that * sqrt2. */
/* `alt` is GEOMETRIC metres above the sea-level datum and east/north/up [m/s] are equirect.h's
   local horizontal basis, the ground's own frame: RELATIVE TO THE GROUND. The co-rotation is
   not in them and must not be, or every spinning body would author its own spin into every
   row and the datum would change with the clock. docs/aero.md "Wind". */
struct WindLevel {
    double alt = 0.0;    // [m above the sea-level datum], GEOMETRIC
    double east = 0.0;   // [m/s] toward increasing lon, relative to the ground
    double north = 0.0;  // [m/s] toward increasing lat, relative to the ground
    /* The RISING half (#767): [m/s] along the local up, so positive is the air climbing
       past the ground. The general circulation is a closed cell and that vertical leg is
       what a wind table could not say; nothing published has one, so no body authors it
       yet -- the axis is here so that when a source arrives it lands in a row, not in a
       new law. Not decorative: a downdraft moves a hull's apparent wind, and with it
       alpha, lift and the descent rate. */
    double up = 0.0;
    /* WHERE the row answers (#767), in DEGREES: lat in [lat0, lat1), lon in [lon0, lon1),
       both HALF-OPEN UPWARD (+90 included so the row that reaches the pole owns it) and
       defaulting to the whole sphere. lon is a start plus an EASTWARD width, so a band may
       cross the antimeridian; the loader refuses two rows answering one place at one alt. */
    double lat0 = -90.0;
    double lat1 = 90.0;
    double lon0 = 0.0;    // [deg), wrapped at load
    double lon1 = 360.0;  // lon0 + eastward width, so in (lon0, lon0 + 360]
};

inline double windRowSpanDeg(const WindLevel &W) {
    return W.lon1 - W.lon0;   // wrapped at load into (0, 360]
}

/* The row budget: windAt() scans the table linearly once per air-relative read per hull,
   so an unbounded table is a loop on the aero path. Named because two places spend it --
   the loader refuses past it, and the generator (#775) budgets its belts against it. */
inline constexpr size_t kWindMaxRows = 64;

/* How much of the body a row answers for [deg^2] -- the specificity windAt() selects by.
   Only ever compared, never read as a number, so the lat/lon product is fine: a belt is
   narrower than the column it overrides on both axes at once. */
inline double windBandAreaDeg2(const WindLevel &W) {
    return (W.lat1 - W.lat0) * windRowSpanDeg(W);
}

/* Do these two rows answer for exactly the same patch of the body (#767)? Spelled once
   because the loader's "rise within your band" rule, its "no two rows answer one place at
   one alt" rule and surfmap.h's per-band ramp walk all need the same question. */
inline bool windSameBand(const WindLevel &A, const WindLevel &B) {
    return A.lat0 == B.lat0 && A.lat1 == B.lat1 && A.lon0 == B.lon0 && A.lon1 == B.lon1;
}

/* Does this row answer for the place (lat, lon), given in DEGREES? The lon test rotates the
   point east into the band's own start rather than splitting the band, so a band across the
   antimeridian is one row. lon is wrapped HERE because the surface map's right-hand edge and
   equirect.h's inverse both land a hair outside [0, 360), and a 360 no band covers is lon 0. */
inline bool windRowCovers(const WindLevel &W, double lat_deg, double lon_deg) {
    if(lon_deg < 0.0 || lon_deg >= 360.0) { lon_deg = wrapLonDeg(lon_deg); }
    if(lat_deg < W.lat0) { return false; }
    if(lat_deg >= W.lat1 && !(W.lat1 == 90.0 && lat_deg == 90.0)) { return false; }
    if(windRowSpanDeg(W) >= 360.0) { return true; }
    const double L = lon_deg < W.lon0 ? lon_deg + 360.0 : lon_deg;
    return L >= W.lon0 && L < W.lon1;
}

/* Loosest bound that still catches a mistyped row. Every published sheet in utils/rss/html
   is weighed against the authored rows by check_fact_wind (utils/make_solar_system.py), so
   this is only the net under that, and its number is the corpus's own ceiling: Neptune's
   sheet says 0-580 m/s (#766). A row AT the cap is not weather -- nothing downstream caps
   what that impulse does, that hole is #716 -- so raise this bound with a published number,
   not to admit an authoring choice. */
inline constexpr double kWindMaxSpeed = 1000.0;   // m/s, per horizontal component

/* The same kind of net for the RISING component, and it has to be a DIFFERENT number: the
   horizontal bound sits above the published ceiling, so it cannot catch a vertical decimal
   point, and nothing publishes an updraft over a cm/s. Raise it with a published number,
   not with a row. */
inline constexpr double kWindMaxRise = 100.0;     // m/s, up/down

/* ── THE GENERATOR (#775): a ROW FACTORY, not a second law of wind ─────────────────
   Its output is ordinary WindLevel rows, so windAt, the surface sweep and [surfinfo] grew
   no branch, and system.cpp re-runs the coverage law and the row budget on it. check_fact_wind
   allows it only where a body's sheet gives a bare speed range and says nothing about
   latitude structure -- a generated field inside a bound the page set would be a lie. */

/* Rossby number: the flow's own inertia over the planet's rotation. At or above 1 the
   spin never gets a vote. A non-spinning body is infinity, not a divide by zero. */
inline double windRossby(double U, double rot_ang_speed, double radius) {
    if(rot_ang_speed <= 0.0 || radius <= 0.0) {
        return std::numeric_limits<double>::infinity();
    }
    return U / (2.0 * rot_ang_speed * radius);
}

/* The Rhines scale at one latitude, in DEGREES of latitude along a meridian. No spin or
   no wind gives the whole sphere, which is the same answer as "no jets". */
inline double windRhinesDeg(double U, double rot_ang_speed, double radius, double lat_deg) {
    if(U <= 0.0 || rot_ang_speed <= 0.0 || radius <= 0.0) { return 180.0; }
    const double beta = 2.0 * rot_ang_speed
                      * std::cos(lat_deg * std::numbers::pi / 180.0) / radius;
    return std::sqrt(U / beta) / radius * (180.0 / std::numbers::pi);
}

/* What the generator decided, for the dossier and --check to echo rather than re-derive. */
struct WindGenInfo {
    int bands = 0;         // latitude bands emitted (1 == the column, unchanged)
    double ro = 0.0;       // Rossby number at the column's fastest row
    double jet_deg = 0.0;  // Rhines scale at 30 deg, in degrees of latitude
    int asked = 0;         // belts per hemisphere the Rhines scale asked for, before clamps
    bool clamped = false;  // the 64-row budget cut that count
};

/* How weak the POLEWARD-most belt may be, as a fraction of the strongest jet. The decay is
   normalized across whatever belt count the Rhines scale asked for, so the outermost belt
   lands exactly on this floor at ANY count -- a fixed per-belt decay caps the count
   instead. Tuning, not a law: #775's table is what the fraction is tuned against. */
inline constexpr double kWindGenFloor = 0.10;

/* How far a band edge may wander from an even spacing, as a fraction of the spacing.
   Belts in every published picture are unevenly spaced; an exact grid reads as fake. */
inline constexpr double kWindGenJitter = 0.15;

/* splitmix64. Deterministic, exact in integer arithmetic, no RNG state and no clock, so
   one body seed generates one belt layout on every platform and in every test run. */
inline uint64_t windGenHash(uint64_t seed, int k) {
    uint64_t z = seed + 0x9E3779B97F4A7C15ull + 0x517C1CE1ull * (uint64_t)k;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}

/* The generator's seed for ONE body: FNV-1a over its name, mixed with the body's own seed.
   The name matters because two bodies can share a seed and a spin -- in a system built from
   a template that is the normal case -- and identical belts would read as one world copied.
   Out of the loader so a test can pin that without building a whole system. */
inline uint64_t windGenSeed(const std::string &name, double body_seed) {
    uint64_t h = 1469598103934665603ull;
    for(const char c : name) { h ^= (uint64_t)(unsigned char)c; h *= 1099511628211ull; }
    return windGenHash(h ^ (uint64_t)std::llround(body_seed), 0);
}

/* Expand a column of whole-sphere anchors into latitude bands. U is the FASTEST horizontal
   speed in the column, not its average; a column with no horizontal wind comes back exactly
   as authored. The OUTPUT must satisfy the loader's own laws: bands tile [-90, 90] with no
   gap or overlap, one row per anchor per band, the anchors' alt order inside every band. */
inline std::vector<WindLevel> windGenerate(const std::vector<WindLevel> &anchors,
                                           double rot_ang_speed, double radius,
                                           uint64_t seed, WindGenInfo &info) {
    assert(!anchors.empty());
    /* system.cpp does NOT re-run its row-value checks on a generated table: the anchors
       were checked at parse time, and amp = pow(kWindGenFloor, j/nb) with j in [0, nb]
       cannot raise an amplitude above 1. Asserted next to the constants, not assumed. */
    assert(kWindGenFloor > 0.0 && kWindGenFloor <= 1.0);
    assert(kWindGenJitter >= 0.0 && kWindGenJitter < 0.5);   // edge ordering, below
    for(const WindLevel &A : anchors) {
        assert(A.lat0 == -90.0 && A.lat1 == 90.0);   // anchors are columns, not bands
    }
    double U = 0.0;
    for(const WindLevel &A : anchors) { U = std::max(U, std::hypot(A.east, A.north)); }
    info.ro = windRossby(U, rot_ang_speed, radius);
    info.jet_deg = windRhinesDeg(U, rot_ang_speed, radius, 30.0);
    info.asked = 0;
    info.clamped = false;
    if(U <= 0.0) {
        info.bands = 1;                              // calm air: nothing to band
        return anchors;
    }

    /* Belts per hemisphere the Rhines scale asks for, FLOORed: half a Rhines scale across a
       whole hemisphere is zero belts, which is also why there is no separate Rossby gate
       (above Ro ~2.14 the ask is already none). Pre-cap the ask at one belt per ROW before
       the cast -- an underflowing Rhines scale would otherwise turn the division into an
       out-of-range int. */
    const double want = 90.0 / info.jet_deg;
    int nb = want > (double)kWindMaxRows ? (int)kWindMaxRows : (int)std::floor(want);
    info.asked = nb;
    const int room = (int)(kWindMaxRows / anchors.size());
    if(2 * nb + 1 > room) { nb = (room - 1) / 2; info.clamped = true; }

    /* Nothing else answers back: the amplitude is normalized OVER the belt count, so
       dropping the faint outer belts to save rows would either leave a hole in the coverage
       the loader insists on or quietly relabel the count. */
    if(nb <= 0) {
        info.bands = 1;
        return anchors;
    }

    /* Even division of the hemisphere, then jitter. Edges sit at (k + 0.5) * w from the
       equator so that ONE band straddles lat 0 rather than an edge landing on it. */
    const double w = 90.0 / (double)nb;
    std::vector<double> edge((size_t)nb);
    for(int k = 0; k < nb; k++) {
        const double u = (double)(windGenHash(seed, k) >> 11) / 9007199254740992.0;
        edge[(size_t)k] = (k + 0.5) * w + (u * 2.0 - 1.0) * kWindGenJitter * w;
    }
    /* Edges cannot cross and cannot reach a pole, and that is arithmetic rather than
       something this function has to enforce: consecutive nominal edges are w apart while
       the jitter spans only 2 * kWindGenJitter * w (hence the < 0.5 assert above), and the
       row budget bounds nb. Asserted, not repaired: a band with lat0 >= lat1 is the
       generator's bug, and quietly nudging an edge would hide it. */
    assert(edge[0] > 0.0 && edge[(size_t)nb - 1] < 90.0);
    for(int k = 1; k < nb; k++) { assert(edge[(size_t)k] > edge[(size_t)k - 1]); }

    // -90, -e[nb-1], ... , -e[0], e[0], ... , e[nb-1], 90  ->  2*nb+1 bands, band nb is
    // the equatorial one, so a band's distance from the equator is |band - nb|.
    std::vector<double> E;
    E.reserve((size_t)(2 * nb + 2));
    E.push_back(-90.0);
    for(int k = nb - 1; k >= 0; k--) { E.push_back(-edge[(size_t)k]); }
    for(int k = 0; k < nb; k++) { E.push_back(edge[(size_t)k]); }
    E.push_back(90.0);

    std::vector<WindLevel> out;
    out.reserve(anchors.size() * (size_t)(2 * nb + 1));
    for(int b = 0; b <= 2 * nb; b++) {
        const int j = std::abs(b - nb);
        const double amp = std::pow(kWindGenFloor, (double)j / (double)nb);
        assert(amp <= 1.0);   // <= 1 is the claim system.cpp leans on; see above
        // The mirror about the equator is PER COMPONENT: east symmetric, north ANTI-symmetric
        // (same north in both hemispheres drags mass across the equator, a source at one band
        // edge and a sink at the other), up alternating with the belts. The band straddling
        // lat 0 keeps the anchors' own signs -- inside one there is no antisymmetry to give.
        const double sign = (j % 2 == 0) ? 1.0 : -1.0;
        const double hemi = (b < nb) ? -1.0 : 1.0;   // the mirror, for the meridional leg
        for(const WindLevel &A : anchors) {
            WindLevel W = A;
            W.lat0 = E[(size_t)b];
            W.lat1 = E[(size_t)b + 1];
            W.lon0 = 0.0;
            W.lon1 = 360.0;
            W.east = A.east * amp * sign;
            W.north = A.north * amp * sign * hemi;
            W.up = A.up * amp * sign;
            out.push_back(W);
        }
    }
    assert(!out.empty());
    info.bands = (int)out.size() / (int)anchors.size();
    return out;
}

/* The air's velocity at (alt, lat, lon), returned as (east, north, up) [m/s] -- equirect.h's
   local horizontal basis plus the radial. lat/lon in DEGREES. There is no alt-only spelling
   on purpose: with banded rows "what is the wind at 11 km" has no answer until someone says
   where. The NARROWEST band covering the place answers, LINEAR in alt within it, the nearest
   end held outside the band's rows. */
inline glm::dvec3 windAt(const std::vector<WindLevel> &W, double alt,
                         double lat_deg, double lon_deg) {
    assert(!W.empty());   // the caller's gate, AtmosphereParams::has_wind(), is the law
    /* A place that is not a place gets no answer. Returning the nearest row instead
       would put a confident real wind under a hull whose position is NaN, and the
       NaN would then be a force several steps later with nothing left to trace. */
    assert(std::isfinite(alt) && std::isfinite(lat_deg) && std::isfinite(lon_deg));
    const WindLevel *lo = nullptr, *hi = nullptr;
    double best = 0.0;   // the narrowest band so far that covers this place
    for(const WindLevel &Wl : W) {
        if(!windRowCovers(Wl, lat_deg, lon_deg)) { continue; }
        /* This comparison has exactly one tie shape: two DIFFERENT bands of equal area both
           covering the place. There is no winner -- neither clears the pair, so lo and hi
           can come from different bands and the place would be interpolated between rows
           that were never written as one profile -- so the loader refuses that authoring
           rather than shipping it here (#795), and the == below is exact because exact
           equality is the case it promised to keep out. */
        const double area = windBandAreaDeg2(Wl);
        if(best > 0.0) {
            if(area > best) { continue; }
            if(area < best) { lo = nullptr; hi = nullptr; }
        }
        best = area;
        /* The loader refuses two rows at one alt whose bands overlap, so "nearest below"
           and "nearest above" are the whole rule and there is no tie to break. */
        if(Wl.alt <= alt && (lo == nullptr || Wl.alt > lo->alt)) { lo = &Wl; }
        if(Wl.alt >= alt && (hi == nullptr || Wl.alt < hi->alt)) { hi = &Wl; }
    }
    /* Outside the table the nearest end is HELD: the air thinning out and the air standing
       still are different claims. Either end can be missing, so borrow the other one before
       asserting. */
    if(lo == nullptr) { lo = hi; }
    if(hi == nullptr) { hi = lo; }
    assert(lo && hi);   // the loader requires the bands to cover the whole sphere
    if(lo == hi || lo->alt == hi->alt) {
        return glm::dvec3(lo->east, lo->north, lo->up);
    }
    const double f = (alt - lo->alt) / (hi->alt - lo->alt);
    return glm::dvec3(lo->east + f * (hi->east - lo->east),
                      lo->north + f * (hi->north - lo->north),
                      lo->up + f * (hi->up - lo->up));
}

/* The weight of a column in the field the hull actually falls in (#683): `g` is the field
   at the DATUM, but a hull is pulled by g radius^2 / (radius + z)^2, whose integral in metres
   of the datum's g is what this returns -- geopotential depth. radius <= 0 asks for the
   UNIFORM field, which is what a hand-built DragAtmosphere with no world gets. */
inline double geopotentialDepth(double radius, double z) {
    if(!(radius > 0.0)) { return z; }
    assert(radius + z > 0.0);   // callers floor at the datum; they do not divide by it
    return radius * z / (radius + z);
}

/* p [Pa] at alt inside level L, from hydrostatics and the ideal gas law with T linear in h,
   integrated over u = radius + z. T is authored per GEOMETRIC metre, so do NOT convert alt
   to geopotential height before the level maths -- test_gravity_falloff pins this form. A
   flipped SIGN never contradicts itself: the density comes off p, so it describes Venus. */
inline double levelPressure(const AtmoLayer &L, double alt, double g, double Rs,
                            double radius) {
    const double dh = alt - L.base_alt;
    if(L.lapse == 0.0) {
        const double depth = geopotentialDepth(radius, alt)
                           - geopotentialDepth(radius, L.base_alt);
        return L.base_p * std::exp(-g * depth / (Rs * L.base_T));
    }
    // T > 0 is what makes log1p's argument > -1 and the log below's argument > 0;
    // a lapse steep enough to walk T through zero (which the loader refuses) would
    // produce a NaN here instead.
    if(!(levelTemperature(L, alt) > 0.0)) { return 0.0; }
    if(!(radius > 0.0)) {   // uniform field -- the textbook form
        return L.base_p * std::exp(-(g / (L.lapse * Rs))
                                   * std::log1p(L.lapse * dh / L.base_T));
    }
    const double u = radius + alt, u_b = radius + L.base_alt;
    const double C = L.base_T - L.lapse * u_b;
    const double k = g * radius * radius / Rs;
    const double F_u = -1.0 / (C * u)
                     + (L.lapse / (C * C)) * std::log(levelTemperature(L, alt) / u);
    const double F_b = -1.0 / (C * u_b) + (L.lapse / (C * C)) * std::log(L.base_T / u_b);
    return L.base_p * std::exp(-k * (F_u - F_b));
}

/* How far a level's authored base_T may sit from the temperature the level above leaves
   off at [K]. Not physics -- a data-acceptance tolerance: a hand-written profile rounds its
   boundary temperatures, and this is the slack that takes. */
inline constexpr double kAtmoSeamTol = 0.5;

/* How close to degenerate a level's lapse may come to the field's own falloff [K]. C =
   base_T - lapse(radius + base_alt) is the distance between the two poles of the column
   integral -- the planet's CENTRE and where this level's T hits 0 K -- and at C = 0 they
   coincide and levelPressure divides by it. Only a WARMING level can aim at it; refused. */
inline constexpr double kAtmoPoleTol = 1.0;

/* The field a body's air is weighed IN: mu / seaLevelRadius()^2 (#683, #697, #708), derived
   by the loader rather than typed. The column's falloff and a hull's fall share ONE field only
   if the air's g is that field at the datum, so a typed one makes a barometer that disagrees
   with a ballistic arc; both readers spell it the same way, so a profile cannot step mid-air. */

/* Fill in each level's base_p by integrating the level ABOVE it down to this level's base_alt;
   level 0's IS the file's authored `sea_level_pressure` (#739), so the column's weight is stated
   once. `radius` is the sea-level radius of the SAME TerrainBody the g came from -- a different
   one steps the air at every seam. 0 integrates uniform; false means a broken invariant. */
inline bool resolveAtmoLevels(std::vector<AtmoLayer> &L, double sea_level_pressure,
                              double molar_mass, double g, double top,
                              double radius) {
    if(L.empty() || !(sea_level_pressure > 0.0) || !(molar_mass > 0.0)
       || !(g > 0.0) || !(top > 0.0)) { return false; }
    if(!(L[0].base_alt == 0.0)) { return false; }    // the profile is anchored at the datum
    if(!(L.back().base_alt < top)) { return false; } // the last level needs air above it to lapse through
    const double Rs = kGasR / molar_mass;
    for(size_t i = 0; i < L.size(); ++i) {
        if(i > 0 && !(L[i].base_alt > L[i - 1].base_alt)) { return false; }
        if(!(L[i].base_T > 0.0)) { return false; }
        // d(rho)/dh = -(rho / T)(g / Rs + lapse), so the air gets DENSER with
        // altitude once lapse reaches -g / Rs. Refused: real air overturns long
        // before that (the convective limit is g / cp, stricter still), so a table
        // that does it is an authoring mistake rather than a hostile world.
        if(L[i].lapse <= -g / Rs) { return false; }
        const double ceiling = std::min((i + 1 < L.size()) ? L[i + 1].base_alt : top, top);
        if(ceiling > L[i].base_alt && levelTemperature(L[i], ceiling) <= 0.0) {
            return false;   // this lapse walks T through zero inside the air
        }
        // The seam. base_p is resolved rather than authored so the column cannot step at
        // a boundary, and T is the OTHER half of that statement -- it is what rho divides
        // by, so a level based on the wrong temperature is a density cliff the pressure
        // curve never shows. kAtmoSeamTol is the slack a hand-written profile gets.
        if(i > 0
           && std::fabs(levelTemperature(L[i - 1], L[i].base_alt) - L[i].base_T)
              > kAtmoSeamTol) {
            return false;
        }
        // The other divide-by-zero in the column (kAtmoPoleTol's note above). Only a
        // WARMING level can hit it: a cooling one has C = base_T + |lapse| u_b, which
        // is at least base_T away from zero.
        if(L[i].lapse > 0.0 && radius > 0.0
           && std::fabs(L[i].base_T - L[i].lapse * (radius + L[i].base_alt))
              < kAtmoPoleTol) {
            return false;
        }
        if(i == 0) {
            // The anchor: the pressure the file authored, at the sphere the altitudes
            // measure from. rho at that point is this divided by the level's own
            // temperature (system.cpp resolves it into sea_level_density), so p and
            // rho describe one column and the file cannot state a weight twice.
            L[0].base_p = sea_level_pressure;
        } else {
            L[i].base_p = levelPressure(L[i - 1], L[i].base_alt, g, Rs, radius);
            if(!(L[i].base_p > 0.0)) { return false; }
        }
    }
    return true;
}

/* WHAT THE AIR IS MADE OF (#552 A4b, #630): a file authors a MIX and the loader derives
   molar_mass and gamma, one statement and no second number to contradict it. Each gas carries
   ONE value at the temperatures OUR air sits at (CO2 1.30, H2/He at room temperature), since a
   gas's gamma moves well before any body here gets cold. */
struct GasSpecies {
    const char *name;    // what a system file types, and what the atlas prints
    double molar_mass;   // [kg/mol]
    double gamma;        // cp/cv
    bool oxidizer;       // can a turbine burn against this gas? (O2, today)
};

inline const GasSpecies *gasSpecies(const std::string &name) {
    static const GasSpecies table[] = {
        {"N2",  0.0280134, 1.40,  false},
        {"O2",  0.0319988, 1.40,  true },
        {"CO2", 0.0440095, 1.30,  false},
        {"H2",  0.00201588, 1.40, false},   // a fuel, not an oxidizer
        {"He",  0.0040026, 1.667, false},
        {"CH4", 0.0160425, 1.32,  false},
        {"H2O", 0.0180153, 1.33,  false},
        {"Ar",  0.039948,  1.667, false},
    };
    for(const GasSpecies &g : table) {
        if(name == g.name) { return &g; }
    }
    return nullptr;
}

/* One line of a body's authored mix: a gas and how much of the air is that gas, by
   MOLE (`fraction`). The pointer is into gasSpecies()'s static table, so a mix is
   cheap to carry and cannot name a gas the table does not know -- system.cpp turns
   the file's strings into this, and refuses a name the table does not have. */
struct MixFraction {
    const GasSpecies *gas = nullptr;
    double fraction = 0.0;   // mole fraction as authored; need not sum to 1
};

/* The air a body gets when its file says nothing: dry Earth air, oxygen and all.
   This is the mix behind constants.h's kAirMolarMass / kAirGamma defaults -- the
   numbers there are this mix's consequences, kept because hand-written test systems
   state a scale height and nothing else. */
inline const MixFraction *dryAirMix(int &count) {
    static const MixFraction air[] = {
        {gasSpecies("N2"),  0.78084},
        {gasSpecies("O2"),  0.20946},
        {gasSpecies("Ar"),  0.00934},
        {gasSpecies("CO2"), 0.00033},
    };
    count = (int)(sizeof air / sizeof air[0]);
    return air;
}

/* Resolve a mix into molar_mass [kg/mol], gamma and oxidizer_share. gamma comes from the
   MOLE-WEIGHTED molar heat capacity, never from an average of the gammas -- heat capacities
   add, ratios do not. oxidizer_share is a MASS fraction (an intake swallows a volume and pays
   in kg) while the mix is authored in MOLE fractions; fractions need not sum to 1. */
inline bool resolveMix(const std::vector<MixFraction> &mix, double &molar_mass,
                       double &gamma, double &oxidizer_share, std::string &why) {
    if(mix.empty()) { why = "the mix is empty"; return false; }
    double total = 0.0;
    for(const MixFraction &m : mix) {
        if(m.gas == nullptr) { why = "a gas name is not in the species table"; return false; }
        // !(x >= 0) catches a negative fraction AND a NaN. A JSON file cannot hand us
        // +inf -- its reader refuses an out-of-range literal outright, pinned in
        // test_scenarios -- but a mix built in code can, and a huge-but-finite set of them
        // can overflow the total to inf, which lands on the zero-molar-mass refusal below.
        if(!(m.fraction >= 0.0)) { why = "a fraction is negative or NaN"; return false; }
        total += m.fraction;
    }
    if(!(total > 0.0)) { why = "every fraction is zero"; return false; }
    double cp = 0.0, oxMolar = 0.0;
    molar_mass = 0.0;
    for(const MixFraction &m : mix) {
        const double x = m.fraction / total;
        molar_mass += x * m.gas->molar_mass;
        cp += x * (kGasR * m.gas->gamma / (m.gas->gamma - 1.0));
        if(m.gas->oxidizer) { oxMolar += x * m.gas->molar_mass; }
    }
    if(!(molar_mass > 0.0)) { why = "the resolved molar mass is zero"; return false; }
    // cp > R for any gas (cp - cv = R, and cv > 0), so this divide is safe once
    // every fraction and gamma in [1, 2] has passed the checks above.
    gamma = cp / (cp - kGasR);
    oxidizer_share = oxMolar / molar_mass;
    return true;
}

/* The same mix resolved from the default dry air, so the reference an intake is
   rated against comes from the ONE table rather than from a typed constant that has
   to be re-derived whenever the table moves (drag.h:jetBurnCap). */
inline double dryAirOxidizerShare() {
    static const double share = [] {
        int n = 0;
        const MixFraction *air = dryAirMix(n);
        std::vector<MixFraction> v(air, air + n);
        double m = 0.0, g = 0.0, ox = 0.0;
        std::string why;
        return resolveMix(v, m, g, ox, why) ? ox : 0.0;
    }();
    return share;
}

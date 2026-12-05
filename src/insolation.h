#pragma once
/* insolation.h -- ONE answer to "where is the star from this body, and what does its
   light do at this place" (#724 slice 0).

   WHAT THIS IS. Geometry only: a unit direction to the star, and the cosine/elevation at a
   zenith. The FLUX stays in solar.h, and the cosine and elevation here ARE solar.h's
   cosIncidence and sunElevation rather than new ones -- a part's sun-facing skin and a named
   place must not hold two versions of one sun.

   FRAMES, because this is where the bug would live. A direction's COMPONENTS are not
   frame-invariant -- that is what starFromBody()'s transpose is for. What IS invariant is the
   DOT PRODUCT, and only when both vectors are in the same frame. starFromBody() hands back the
   body's ROTATING frame, which is where equirect.h's (lon, lat) live; a caller holding a
   root-axes pair may fill StarFromBody itself and stay in root axes, but both vectors must
   move together, never one.

   WHAT THIS IS *NOT*. No atmosphere, extinction or eclipse -- solar.h owns that law. No
   temperature: a cosine is not a ground temperature. NOT the renderer's light vector:
   terrain.h:LightDirFrom is star -> object in the render frame's axes for a shader --
   opposite sign, different frame, different degenerate fallback. */

#include <cassert>
#include <cmath>

#include <glm/glm.hpp>

#include "equirect.h"   // the (lon, lat) <-> direction convention
#include "solar.h"      // kSunMinDistance_m, cosIncidence, sunElevation

/* [m] A zenith shorter than this is not a horizon: a hull at a body's exact centre has no
   local vertical, and dividing noise by noise would answer with a confident direction.
   Deliberately NOT kSunMinDistance_m -- "how far may I be from a star" and "how short may a
   direction be" are two questions that would drift apart the moment one moves. */
inline constexpr double kNoHorizon_m = 1e-9;

/* Where the star is, as seen from a body's centre: a unit direction, and whether there is a
   direction to name at all. The distance is NOT carried -- solar.h's SunSample reports it. */
struct StarFromBody {
    glm::dvec3 to_sun = glm::dvec3(0.0);   // unit; same frame as the caller's zenith
    bool valid = false;
};

/* Root positions plus the body frame's root_orient -> the unit direction from the body's
   CENTRE to the star, in the body's ROTATING frame (comparable with equirectDir).
   `body_root_orient` maps rotating axes -> root axes, hence the transpose. Invalid when body
   and star are at one point, and callers dash. The floor is solar.h's kSunMinDistance_m so
   the flux and the direction cannot disagree about what counts as a distance (#707). */
inline StarFromBody starFromBody(const glm::dvec3 &body_root,
                                 const glm::dvec3 &sun_root,
                                 const glm::dmat3 &body_root_orient) {
    StarFromBody sv;
    const glm::dvec3 d = sun_root - body_root;
    const double len = glm::length(d);
    if(len <= kSunMinDistance_m) { return sv; }
    sv.to_sun = glm::transpose(body_root_orient) * (d * (1.0 / len));
    sv.valid = true;
    return sv;
}

/* The place where the star stands at the zenith: the row the calendar prints, the hour the
   clock is built from, and the anchor a seasonal law is written against. `lat` is the
   declination and stays inside [-axial_tilt, +axial_tilt] while the rails share one plane --
   give a rail an inclination and the bound becomes tilt + inclination. Requires a valid sv:
   answering (0, 0) would report the equator at the prime meridian for a body with no star. */
inline void subsolarLonLat(const glm::dvec3 &to_sun, double &lon, double &lat) {
    // Normalised here rather than at every caller: a direction is a bearing, and a
    // hand-filled struct may not be unit.
    const double l2 = glm::dot(to_sun, to_sun);
    assert(l2 > 0.0);   // a zero direction has no bearing; the caller dashes instead
    glm::dvec3 d = to_sun;
    d *= 1.0 / std::sqrt(l2);
    equirectLonLat(d, lon, lat);
    assert(std::isfinite(lon) && std::isfinite(lat));
}

inline void subsolarLonLat(const StarFromBody &sv, double &lon, double &lat) {
    assert(sv.valid);
    subsolarLonLat(sv.to_sun, lon, lat);
}

/* What the star's light does at one zenith. `zenith` is the local vertical in the SAME frame
   as sv.to_sun, and may be unnormalised. cos_inc is solar.h's floor, while elev keeps its
   sign so a readout can tell dusk from night. valid is false with no star or no zenith, and
   the caller dashes both columns (#727). "Is it day" is not a field: cos_inc > 0 says it. */
struct SkyAtZenith {
    double cos_inc = 0.0;    // [1]
    double elev_rad = 0.0;   // [rad] + overhead, - below the horizon
    bool valid = false;
};

inline SkyAtZenith skyAtZenith(const StarFromBody &sv, const glm::dvec3 &zenith) {
    SkyAtZenith sk;
    if(!sv.valid) { return sk; }
    const double len = glm::length(zenith);
    if(len <= kNoHorizon_m) { return sk; }   // no horizon: invalid, not asin(0)
    const glm::dvec3 up = zenith * (1.0 / len);
    sk.valid = true;
    sk.cos_inc = cosIncidence(up, sv.to_sun);
    sk.elev_rad = sunElevation(up, sv.to_sun);
    return sk;
}

/* The same question for a named place. Note equirect.h's argument order: lon first.
   tests/test_solar.cpp calls it, so the wrapper is exercised rather than dead weight. */
inline SkyAtZenith skyAtPlace(const StarFromBody &sv, double lon, double lat) {
    return skyAtZenith(sv, equirectDir(lon, lat));
}

/* [s since local midnight] What a clock reads at the body's prime meridian, from the subsolar
   longitude: that point is local noon, and east-positive longitude (#200) means every degree
   east of it is later. Kept geometric (#202), so it is exactly the quantity the terminator
   and the solar log agree with.
   The FACE IS 24 HOURS FOR EVERY BODY -- the 15 deg/hour is 360/24, the dial's own graduation,
   not a rotation rate: on Kerbin one dial hour is ~15 sim minutes. A display convention with
   a pinned case (e2e ui/741), not physics. */
inline int solarSecOfDay(double subsolar_lon) {
    double sod = 12.0 - glm::degrees(subsolar_lon) / 15.0;
    while(sod < 0.0) { sod += 24.0; }
    while(sod >= 24.0) { sod -= 24.0; }
    int sec = static_cast<int>(std::lround(sod * 3600.0));
    if(sec >= 86400) { sec = 86399; }
    return sec;
}

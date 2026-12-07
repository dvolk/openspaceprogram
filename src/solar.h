#pragma once
/* solar.h -- the star's flux, in ONE place (#687). Pure data plus arithmetic: no
   bodies, no frames, no globals, so a unit test can pin it without a world loaded.

   THE LAW. A star is a sphere radiating as a black body, so its output is
       L = 4 pi R^2 sigma T^4                     [W]
   and the flux crossing a sphere of radius d around it is
       S(d) = L / (4 pi d^2) = sigma T^4 (R/d)^2  [W/m^2]
   Authoring T (one number per star, on surface.temperature) is therefore authoring L, and
   the flux at every body follows from the orbit the file already states.

   WHAT THIS IS *NOT*.
    * NO EXTINCTION. S is top-of-atmosphere; an atmosphere absorbing sunlight is its own
      law with its own optical depth.
    * NO ECLIPSE. A body behind a body still receives full S: this is the star's side
      of the answer only. Vehicle::syncInsolation (#1050) asks terrain.cpp's march
      whether something is between the hull and the star, and that record (sunlit())
      is what gates anything that spends the sky. sunSample() alone is how a panel
      charges through an orbital night.
    * NO ALBEDO PHYSICS. Albedo is a per-body authored number that enters only
      blackbodyTemperature below; it does not warm or cool anything yet.
    * NO REDISTRIBUTION model beyond the factor 4 in blackbodyTemperature -- the
      global-mean convention (intercept pi r^2, radiate 4 pi r^2). A substellar point or
      a night-side floor is a different convention with a different factor.

   THE META-LAW (#684/#686): a star's T is ONE authored number, so no internal check can
   see it go wrong. The second statement lives in utils/make_solar_system.py --check,
   which weighs our derived S against the fact sheets (#685). */

#include <algorithm>   // max
#include <cassert>
#include <cmath>
#include <numbers>

#include <glm/glm.hpp>

#include "authored.h"   // albedoAuthored: an absence never reaches the laws below

/* CODATA 2018, exact-in-SI digits. Named so no call site writes the literal (#707). */
inline constexpr double kStefanBoltzmann = 5.670374419e-8;   // [W / m^2 K^4]

/* [m] Below this, "how far from the star" has no answer worth a number. ONE floor, so
   solarFlux and sunSample cannot disagree about what counts as a distance. */
inline constexpr double kSunMinDistance_m = 1e-9;

/* [W] A star's total output from its own radius and effective temperature. T = 0 is
   legal and means "no star"; a negative T is a typo, and T^4 would hide it. */
inline double starLuminosity(double radius_m, double temp_K) {
    assert(radius_m >= 0.0 && std::isfinite(radius_m));
    assert(temp_K >= 0.0 && std::isfinite(temp_K));
    if(radius_m <= 0.0 || temp_K <= 0.0) { return 0.0; }
    const double t2 = temp_K * temp_K;
    return 4.0 * std::numbers::pi * radius_m * radius_m
         * kStefanBoltzmann * t2 * t2;
}

/* [W/m^2] Flux crossing a sphere of radius dist_m. 0 means "no star to receive",
   which the callers print as a dash, not as a temperature of 0 K. */
inline double solarFlux(double luminosity_W, double dist_m) {
    assert(std::isfinite(luminosity_W) && std::isfinite(dist_m));
    if(luminosity_W <= 0.0 || dist_m <= kSunMinDistance_m) { return 0.0; }
    return luminosity_W / (4.0 * std::numbers::pi * dist_m * dist_m);
}

/* [1] The cosine of the angle between a surface normal and the beam, floored at 0: a night
   side collects nothing, and a negative cosine must not read as the surface being lit from
   behind. n and to_sun are assumed unit. Spelled here, not inline in incidentFlux, because
   insolation.h needs the same floor and must not re-derive it. */
inline double cosIncidence(const glm::dvec3 &n, const glm::dvec3 &to_sun) {
    return std::max(0.0, glm::dot(n, to_sun));
}

/* [W/m^2] On a flat surface with unit normal n, lit by a source in unit
   direction to_sun. */
inline double incidentFlux(double flux, const glm::dvec3 &n,
                           const glm::dvec3 &to_sun) {
    if(flux <= 0.0) { return 0.0; }
    return flux * cosIncidence(n, to_sun);
}

/* [K] The global-mean black-body temperature of a fast rotator at flux S with Bond
   albedo albedo: absorbed pi r^2 S (1-A), emitted 4 pi r^2 sigma T^4. It is NOT a surface
   temperature. albedo < 1 asserts: A >= 1 absorbs nothing, which is an authoring error,
   not a cold planet. */
inline double blackbodyTemperature(double flux, double albedo) {
    assert(albedo >= 0.0 && albedo < 1.0);
    if(flux <= 0.0) { return 0.0; }
    const double emit = flux * (1.0 - albedo) / 4.0;
    return std::pow(emit / kStefanBoltzmann, 0.25);
}

/* [K] The airless global-mean temperature this light and this albedo imply, answering 0.0
   for "cannot be derived" (an unauthored albedo, or no light) so a caller never feeds the
   sentinel into the assert above and never prints 0 K for an absence (#727). */
inline double derivedBlackbody_K(double flux, double albedo) {
    return (albedoAuthored(albedo) && flux > 0.0)
        ? blackbodyTemperature(flux, albedo) : 0.0;
}

/* One sample of the star's light at one point, in universe-root (== star) axes.
   `to_sun` is the unit direction FROM the point TO the star, and is (0,0,0) when the point
   is at the star -- then flux/distance print as dashes rather than infinity. */
struct SunSample {
    double dist_m = 0.0;
    double flux = 0.0;              // [W/m^2], normal to the beam
    glm::dvec3 to_sun = glm::dvec3(0.0);
    bool valid = false;
};

inline SunSample sunSample(double star_luminosity, const glm::dvec3 &star_root,
                           const glm::dvec3 &point_root) {
    SunSample ss;
    const glm::dvec3 d = point_root - star_root;
    ss.dist_m = glm::length(d);
    if(star_luminosity <= 0.0 || ss.dist_m <= kSunMinDistance_m) { return ss; }
    ss.to_sun = d * (-1.0 / ss.dist_m);
    ss.flux = solarFlux(star_luminosity, ss.dist_m);
    ss.valid = true;
    return ss;
}

/* [rad] A source's elevation above the local horizon: +pi/2 overhead, a negative
   reading night. Clamped, so a non-unit up cannot make asin return NaN. */
inline double sunElevation(const glm::dvec3 &up, const glm::dvec3 &to_sun) {
    const double s = std::clamp(glm::dot(up, to_sun), -1.0, 1.0);
    return std::asin(s);
}

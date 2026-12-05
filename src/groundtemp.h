#pragma once
/* groundtemp.h -- the ground's temperature under this star, on ONE knob (#724 rung C).

    T(lat, lon, t) = T0 * [ f + (1 - f) * 4 * cos_inc ] ^ (1/4)

   WHAT IT IS FOR. A body has ONE authored Surface::temperature; this turns that number into a
   field the star's light moves, without moving its mean.

   WHY THE ANCHOR IS EXACT RATHER THAN A FUDGE TERM. Averaging T^4 over the sphere, the lit
   hemisphere's integral of cos over solid angle is pi against the sphere's 4 pi, so
   <cos_inc> = 1/4 exactly and

       <T^4> = T0^4 * ( f + (1 - f) * 4 * <cos_inc> ) = T0^4      for EVERY f.

   The surface radiates exactly the power the star delivers whatever the swing; the swing lives
   entirely in the day/night shape. tests/test_groundtemp.cpp and utils/ground_model.py both pin
   this. The conserved mean is the RADIATION mean <T^4>^(1/4) -- the arithmetic mean of T is NOT
   conserved, and it is area-weighted, so an equirectangular pixel average without the cos(lat)
   weight sits lower still.

   THE KNOB f, [1]: the EVEN SHARE -- what fraction of the surface's own emission is spread evenly
   instead of falling where the star lights it. f = 1 is a uniform surface, f = 0 is local
   radiative balance (an airless rock: subsolar 4^(1/4) T0). The two ends are not free dials --
   the anchor forces (T_day/T0)^4 = 4 - 3 (T_night/T0)^4, which is what makes a corpus that
   states both ends of a swing a TEST of this model. utils/ground_model.py does that fitting and
   refuses the pairs that refuse to fit.

   THE LAW IS SPELLED TWICE, ON PURPOSE: utils/ground_model.py holds it for the generators that
   author f, and tests/test_groundtemp.cpp pins this header against those numbers, the only way
   two spellings of one law can be caught drifting (#636).

   WHAT THIS IS *NOT*. NOT an air temperature (what a hull flies through is still atmo.h's datum
   plus lapse profile). NOT thermal inertia, regolith or heat flow -- an airless body's night end
   goes toward 0 K here and the authored f damps that empirically rather than explaining it. NOT
   a greenhouse: the gap between an air's authored datum and the black-body its sunlight implies
   (#738) is untouched. No eclipse, no extinction, no albedo physics of its own: cos_inc comes
   from solar.h's floored cosine. */

#include <algorithm>
#include <cassert>
#include <cmath>
#include <numbers>
#include <string>

#include <glm/glm.hpp>

#include "authored.h"   // kEvenShareUnauthored, kThermalUnauthored + the authored?() pairs
#include "equirect.h"   // equirectLonLat: the rotating-frame (lon, lat) a phase lag is measured in
#include "insolation.h" // subsolarLonLat: the ONE reading of "where this body's noon is"

/* Absence for the knob is spelled in src/authored.h (kEvenShareUnauthored,
   evenShareAuthored). There is NO default: an unpriced knob DASHES the ground, and the swing is
   a claim only where a source's night/day pair priced it (#727/#726/#729). */

/* [K] The surface temperature at one place. `cos_inc` is solar.h's floored cosine of the
   star's elevation (so [0,1]: 1 at the subsolar point, 0 anywhere in night), and
   `even_share` must be authored. Passing an anchor of 0 is a caller bug, not a cold world:
   every anchor path (groundtemp's own groundAnchor_K) says "dash" instead. */
inline double groundTemperature(double anchor_K, double even_share, double cos_inc) {
    assert(anchor_K > 0.0 && std::isfinite(anchor_K));
    assert(evenShareAuthored(even_share) && even_share <= 1.0);
    assert(cos_inc >= 0.0 && cos_inc <= 1.0 + 1e-9);
    const double c = std::min(1.0, std::max(0.0, cos_inc));
    const double shape = even_share + (1.0 - even_share) * 4.0 * c;
    /* The quarter root is two square roots, not a general pow (#802): the law's hottest call,
       once per map-bake pixel, and the asserts above leave `shape` in [0, 4 - 3f + eps] so
       there is no domain case for pow to guard. NOT bit-for-bit pow -- utils/ground_model.py
       still writes ** 0.25 and the two agree to within 1 ulp. */
    return anchor_K * std::sqrt(std::sqrt(shape));
}

/* [K] The same ground at a site that STANDS at a height. `profile_offset_K` is
   terragen.h:airProfileOffset_K at that height: 0 at the sea-level datum, negative above it
   wherever the body's own air profile lapses, 0 with no physical air or no relief.

   AN OFFSET OUTSIDE THE BRACKET, NOT A TERM INSIDE IT. The bracket is the star and the anchor
   theorem comes from it averaging to 1; a height does not swing with the star and is not 0 at
   midnight, so folding it in would break the identity while dressing as insolation. Sitting
   outside the fourth root keeps both claims readable: the anchor is the ground AT THE DATUM, and
   a summit is that ground less what the file's lapse says the height costs.

   WHAT THAT COSTS, PRINTED RATHER THAN FOLDED AWAY. The relief term's mean over real terrain is
   NOT zero, so a relief-aware map's T^4 mean lands below the anchor -- --surfmap-log prints
   `datum_mean4=` beside `temp_mean4=` so the gap stays visible. Folding it back would need the
   mean of a PROCEDURAL heightfield and would break every anchor provenance this repo prints.

   It moves both ends together, so the SWING is untouched. It changes no air temperature -- the
   air already had this lapse (drag.h), which is why rung D must NOT also apply it to the AIR.
   `profile_offset_K` is sampled at the GROUND's elevation, never at the height of the hull
   asking. */
inline double groundTemperatureAt(double anchor_K, double even_share, double cos_inc,
                                  double profile_offset_K) {
    assert(std::isfinite(profile_offset_K));
    const double T = groundTemperature(anchor_K, even_share, cos_inc) + profile_offset_K;
    /* A ground BELOW 0 K is not a cold place, it is authored data that does not fit. 0 K itself
       stays legal: even_share 0 at midnight makes `shape` exactly 0. tests/test_groundtemp.cpp
       walks every shipped body's peak height against this. */
    assert(T >= 0.0);
    return T;
}

/* ---------------------------------------------------------------------------------------------
   #794: THE SAME LAW WITH THE SKIN ALLOWED TO LAG THE LIGHT.

   The law above is INSTANTANEOUS: the hottest place is always on the subsolar meridian. Real
   surfaces peak in the afternoon. Along a latitude, with the star's hour angle `h` (longitude
   from the subsolar meridian, EAST positive so h grows with time) and the instantaneous forcing
   g(h) = max(a + b cos h, 0), a = sin lat sin dec, b = cos lat cos dec, the lagged skin is the
   periodic steady state of

       tau dy/dh + y = g(h),      tau in PHASE RADIANS (one rotation = 2 pi)

   "h grows with time" is a convention, not a fact about the maths: it holds because the engine
   encodes a retrograde body as a tilt past pi/2 with a non-negative rot_ang_speed (system.cpp
   refuses a negative one), so a surface point's longitude always increases. tests/test_groundtemp.cpp
   pins the SPATIAL half and the RK4 cross-check catches a flipped sign INSIDE this header, but
   cos h is even in h -- only the map wiring can pin that h grows with time, and a flipped sign
   there puts the hottest ground on the wrong hemisphere's evening side.

   The anchor still holds: averaged over one rotation the derivative averages to zero, so
   <y> = <g> for EVERY tau and <T^4> = T0^4 exactly as before. The lag flattens the swing's SHAPE
   but not the power radiated.

   THE CLOSED FORM (no time stepping). With the lit arc |h| <= h0, h0 = acos(-a/b), and the
   particular solution yp(h) = a + b(cos h + tau sin h)/(1 + tau^2):
       lit    y = yp(h) + C e^{-h/tau}
       night  y = N e^{-(h_n - h0)/tau},     h_n = phase since sunset, in [h0, 2 pi - h0]
   with kset = yp(h0), crise = yp(-h0) = tau(a*tau +/- b sin h0)/(1 + tau^2). NOTE the +/-: the
   two ends of the day arc are NOT symmetric once dec != 0 -- the symmetric shortcut is exact only
   at equinox and puts heat where the model has none.

   NUMERICS. Continuity at both terminators fixes C:
       x = e^{-h0/tau},  z = e^{-(2 pi - h0)/tau},  u = e^{-(2 pi - 2 h0)/tau},  q = x*z
       C = (kset z - crise x) / (1 - q)      N = kset + C x
   Every exponential in the builder must have a NON-POSITIVE argument: the lit term's e^{-h/tau}
   is positive-exponent on the morning half and overflows once h0/tau > ~709. Folding it as
   x * e^{-(h0 - h)/tau} looks like the dodge but is a DIFFERENT function and breaks continuity at
   sunrise without tripping an assert, so each half evaluates from its own terminator-anchored
   constant:
       hom_noon = C                                (its value at h = 0)
       hom_rise = (kset u - crise) / (1 - q)       (= C e^{+h0/tau}, never forming it)

   WHAT THIS IS STILL *NOT*. The flattening and the shift are ONE dial -- damping 1/sqrt(1+tau^2),
   peak atan(tau) after noon -- so a body cannot be smoothed without being dragged into the
   afternoon. That coupling is why the pass refuses Eeloo (a share doing an atmosphere's spreading
   would be charged twice) and skips worlds WITH air: a column is not a radiating skin. Not heat
   flow, not a subsurface profile, not a weather system.

   y is a unit-mass positive filter of g, and g <= max(a + b) = cos(lat - dec) <= 1, so y stays in
   [0,1] and lands in the same currency as cos_inc. Its parameter is still named cos_inc; a lagged
   value is not a cosine, and this is the sentence that says so.

   WHO READS IT: surfmap.cpp's lagged pre-pass and its cursor, tick.cpp's --solar-log underfoot_T=,
   and vehicle.cpp's air coupling -- all through groundForcingLagged() below, so the air's forcing
   and a pixel's colour are one quantity. The atlas's `ground swing` row is deliberately NOT
   lagged: its two ends are what the one knob forces, which keeps #724/#735's identity closing.
   --------------------------------------------------------------------------------------------- */

/* One latitude's lagged answer, built once per latitude and evaluated per longitude: everything
   latitude-only (a, b, the terminator, the exponentials, 1/(1+tau^2)) is resolved in the builder
   and at() is what runs once per map column (#802). */
struct GroundLagRow {
    enum Mode : unsigned char {
        kInstant = 0,     // tau absent or 0: the unlagged forcing (today's ground)
        kDayNight = 1,    // an arc of day and an arc of night
        kPolarDay = 2,    // lit for the whole rotation
        kPolarNight = 3   // dark for the whole rotation
    };
    Mode mode = kInstant;
    double tau = 0.0;      // [phase rad]
    double a = 0.0;        // forcing g(h) = a + b cos h
    double b = 0.0;
    double h0 = 0.0;
    /* [rad] Half the day arc: |h| <= h0 is lit. Filled in EVERY mode -- pi when lit all rotation,
       0 when dark all rotation -- so a reader can use it as "where this latitude's sun rises and
       sets" without a mode switch. */
    double inv_den = 1.0;  // 1/(1 + tau^2), hoisted: at() runs once per map column
    double hom_noon = 0.0; // the lit arc's homogeneous term at h = 0
    double hom_rise = 0.0; // ... at sunrise (h = -h0), so e^{+h0/tau} is never formed
    double night_at_sunset = 0.0;  // the night decay's value AT sunset (continuous with the day)

    /* [1] The lagged forcing at hour angle `h` [rad, any real -- wrapped here]. */
    double at(double h) const {
        /* A row is not meant to be assembled by hand, but a sweep will copy these fields between
           structs, and a kDayNight row with tau 0 answers -nan rather than failing. */
        assert(mode != kDayNight || (tau > 0.0 && std::isfinite(tau)));
        const double w = std::remainder(h, 2.0 * std::numbers::pi);   // [-pi, pi]
        if(mode == kPolarNight) { return 0.0; }
        if(mode == kInstant)    { return std::max(a + b * std::cos(w), 0.0); }
        double v;
        if(mode == kPolarDay) {
            // The forcing never breaks, so this is the smooth answer and its peak sits exactly
            // atan(tau) of phase east of noon.
            v = a + b * (std::cos(w) + tau * std::sin(w)) * inv_den;
        } else if(w >= 0.0 && w <= h0) {
            // The particular solution only where there IS a day: a night column would pay two
            // transcendentals and a divide otherwise, per column of a bake.
            const double yp = a + b * (std::cos(w) + tau * std::sin(w)) * inv_den;
            v = yp + hom_noon * std::exp(-w / tau);
        } else if(w < 0.0 && w >= -h0) {
            const double yp = a + b * (std::cos(w) + tau * std::sin(w)) * inv_den;
            v = yp + hom_rise * std::exp(-(w + h0) / tau);
        } else {
            const double hn = (w > 0.0) ? w : w + 2.0 * std::numbers::pi;  // since sunset
            v = night_at_sunset * std::exp(-(hn - h0) / tau);
        }
        /* Round-off, and the reason only the LOW end is clamped: within ~1e-8 rad of a row that
           is dark all rotation, h0 collapses and the homogeneous terms cancel the particular
           solution below zero, which groundTemperature() asserts against. The high side never
           overshoots 1; tests/test_groundtemp.cpp sweeps for a negative column. */
        return v > 0.0 ? v : 0.0;
    }
};

/* [1] Build one latitude's row. `lat` and `dec` are RADIANS within [-pi/2, pi/2]. `tau` is the
   authored lag in phase radians or kLagTauUnauthored; either non-positive answer takes the
   kInstant branch, which is the unlagged forcing and so cannot change a picture. */
inline GroundLagRow groundLagRow(double lat, double dec, double tau) {
    assert(std::isfinite(lat) && std::isfinite(dec));
    /* Handing DEGREES to a radians function is the exact mistake this knob exists to catch, and
       unasserted it answers a plausible-looking row: groundLagRow(45.0, -23.44, .42) is quietly a
       "polar day". Same doctrine as groundTemperature() asserting its cosine. */
    assert(std::fabs(lat) <= 0.5 * std::numbers::pi + 1e-9
           && std::fabs(dec) <= 0.5 * std::numbers::pi + 1e-9);
    /* The sentinel is a legal argument on purpose: a bake walks the whole system and passes the
       field it finds. Any OTHER negative, or a NaN, is a bug upstream. The ceiling is NOT a
       physics statement -- the closed form keeps working far past one rotation -- it is a unit-bug
       guard: past ~1e17 every column answers NaN. */
    assert(tau == kLagTauUnauthored || (tau >= 0.0 && tau <= kLagTauRowCeil));
    GroundLagRow r;
    r.a = std::sin(lat) * std::sin(dec);
    r.b = std::cos(lat) * std::cos(dec);
    r.h0 = (r.a >= r.b) ? std::numbers::pi
         : (r.a <= -r.b) ? 0.0 : std::acos(-r.a / r.b);
    if(!lagTauActive(tau)) { return r; }
    r.tau = tau;
    r.inv_den = 1.0 / (1.0 + tau * tau);
    if(r.a >= r.b) { r.mode = GroundLagRow::kPolarDay; return r; }
    if(r.a <= -r.b) { r.mode = GroundLagRow::kPolarNight; return r; }
    r.mode = GroundLagRow::kDayNight;
    const double kset = tau * (r.a * tau + r.b * std::sin(r.h0)) * r.inv_den;   // yp at sunset
    const double crise = tau * (r.a * tau - r.b * std::sin(r.h0)) * r.inv_den;  // ... at sunrise
    const double x = std::exp(-r.h0 / tau);
    const double z = std::exp(-(2.0 * std::numbers::pi - r.h0) / tau);
    const double u = std::exp(-2.0 * (std::numbers::pi - r.h0) / tau);
    const double both = 1.0 - x * z;
    assert(both > 0.0);     // x*z = e^{-2 pi/tau}; see the tau ceiling on the argument above
    r.hom_noon = (kset * z - crise * x) / both;
    r.hom_rise = (kset * u - crise) / both;
    r.night_at_sunset = kset + r.hom_noon * x;
    assert(std::isfinite(r.hom_noon) && std::isfinite(r.hom_rise)
           && std::isfinite(r.night_at_sunset));
    return r;
}

/* [1] The forcing the ground law is fed at ONE place and ONE instant, for a body that authored a
   phase lag (#829): the alternative is three callers each spelling "hour angle" differently, which
   is how a lagged world ends up answering two temperatures at one instant.

   FRAMES. BOTH directions must be in the body's ROTATING frame: (lon, lat) live there and so does
   the meridian a lag is measured from. A root-axes pair gives the SAME cosine (the dot is
   frame-invariant) and a completely different HOUR ANGLE, which is the half that decides whether
   it is afternoon. `starFromBody()` wants ROOT positions; `frame->GetOrientRelTo(rot_frame)`
   wants a vector already in `frame`'s own axes, so a root-axes pair through it silently drops
   that frame's rail orientation.

   Normalises, because a direction is a bearing. Asserts an AUTHORED lag: a caller with no tau
   should pass the cosine it already measured. COST: this builds a whole row for ONE place at ONE
   instant -- what a cursor and a flight log want, and what a map sweep must NOT do (#802). */
inline double groundForcingLagged(double tau, glm::dvec3 zenith, glm::dvec3 to_sun) {
    assert(lagTauActive(tau));
    const double zl2 = glm::dot(zenith, zenith);
    assert(zl2 > 0.0);   // no vertical: the caller dashes the column
    zenith *= 1.0 / std::sqrt(zl2);
    double lon = 0.0, lat = 0.0, lon_ss = 0.0, dec = 0.0;
    equirectLonLat(zenith, lon, lat);          // the place, in the grid the map paints
    subsolarLonLat(to_sun, lon_ss, dec);       // ... and this instant's noon (asserts a star)
    return groundLagRow(lat, dec, tau).at(lon - lon_ss);
}

/* [K] The air at one altitude when the air nearest the ground is allowed to follow the
   ground it sits on (#724 rung D):

       T_air(alt) = T_profile(alt) + k * w(alt) * (T_ground - T_profile(alt))

   `k` is the body's authored follow (AtmosphereParams::air_follow, [0,1]); `w` is the weight this
   altitude gets, taken by the caller as the air's own pressure fraction p(alt)/p(0) -- "the air
   follows the ground where the air is thick", one fewer invented number than a boundary-layer
   depth.

   WHAT THIS IS NOT. Not an energy balance: nothing conserves heat, moves it between layers, or
   has a time constant. `T_ground` comes from groundTemperature() off an ANCHORED reading -- never
   from this function's output, which would be the loop #724's review flagged. */
inline double followAirTemperature(double profile_T, double ground_T, double k, double w) {
    assert(followAuthored(k) && k <= 1.0);
    assert(w >= 0.0 && w <= 1.0);
    assert(profile_T > 0.0 && ground_T > 0.0);
    return profile_T + k * w * (ground_T - profile_T);
}

/* [1] The weight an altitude gets in the law above: the air's own pressure fraction. Takes
   0.0 for "no air here" (including above the profile's top) so the caller can pass whatever
   drag.h:airPressure answers and get "no coupling" out of a vacuum for free. */
inline double followWeight(double p_at, double p_sea_level) {
    if(!(p_sea_level > 0.0) || !(p_at >= 0.0)) { return 0.0; }   // fail closed, drag.h's doctrine
    const double w = p_at / p_sea_level;
    return w < 0.0 ? 0.0 : (w > 1.0 ? 1.0 : w);
}

/* [K] The air at one hull, composed: the profile moved toward the ground under the hull. This is
   the entry point callers should use, because every "nothing to couple" case answers the PROFILE
   rather than asserting: no knob, no weight (vacuum, or above the top), no authored swing, no
   anchor -- and a ground that answers 0.0, which is the bare rock's own night end rather than a
   bug. That last one is why the composition lives here: a loader-legal pair of knobs
   (even_share 0.0 and air_follow 0.5) would hand followAirTemperature's assert a 0 K ground.
   `relief_K` is the GROUND's own height term (#793) and goes on the ground, NOT on the air: the
   lapse is already in profile_T, and putting it on both sides is the double count #793 warns
   about. In flight over ground this pass does not sample, the hull's own height is used, which
   errs by the relief under it -- the cheaper side of a terrain query every substep. */
inline double coupledAirTemperature(double profile_T, double anchor_K, double even_share,
                                    double follow, double w, double cos_inc,
                                    double relief_K) {
    if(!(profile_T > 0.0) || !followActive(follow) || !(w > 0.0)
       || !evenShareAuthored(even_share) || !(anchor_K > 0.0)) { return profile_T; }
    const double ground_T = groundTemperatureAt(anchor_K, even_share, cos_inc, relief_K);
    if(!(ground_T > 0.0)) { return profile_T; }
    return followAirTemperature(profile_T, ground_T, follow, w);
}

/* [K] Which temperature this body's ground swings around, in the corpus's own order of
   authority; pass the field's own sentinel for any rung that is absent (kThermalUnauthored for
   a stated ground, 0.0 for a derived black-body), so a blank never reads as 0 K.
     1. a stated ground temperature (Surface::temperature);
     2. the datum of the air sitting on that ground -- after #625 that datum IS the published
        surface temperature, so reading it is the same statement under a different key and
        never a new number (which is how most of the shipped system is anchored);
     3. the black-body the starlight and this body's albedo imply (solar.h, #687), which is
        DERIVED and every readout that uses it has to say so (#722 keeps that visible).
   0.0 means none of the three, and the caller dashes. */
/* WHICH rung answers, so a readout can name its source without restating the order (#636). The
   rank IS the order above. */
enum GroundAnchorRung {
    kAnchorNone = 0,      // nothing prices this world's ground
    kAnchorStated = 1,    // a source states a surface temperature
    kAnchorAirDatum = 2,  // the datum of the air sitting on that ground (#625's column)
    kAnchorDerived = 3    // DERIVED from sunlight + albedo: an estimate, and says so (#722)
};
inline GroundAnchorRung groundAnchorRung(double stated_T, double air_base_T,
                                         double derived_bb) {
    if(thermalAuthored(stated_T)) { return kAnchorStated; }
    if(air_base_T > 0.0) { return kAnchorAirDatum; }
    if(derived_bb > 0.0) { return kAnchorDerived; }
    return kAnchorNone;
}

// [K] The anchor the rung picks, or 0.0 when the rung is "nothing" -- and the caller dashes.
inline double groundAnchor_K(double stated_T, double air_base_T, double derived_bb) {
    switch(groundAnchorRung(stated_T, air_base_T, derived_bb)) {
        case kAnchorStated:   return stated_T;
        case kAnchorAirDatum:  return air_base_T;
        case kAnchorDerived:   return derived_bb;
        default:               return 0.0;
    }
}

/* A readout's source word. "DERIVED" is capitalised on purpose: #722's rule is that a
   computed figure announces itself at the readout, so it must not read like a measurement. */
inline const char *groundAnchorRungName(GroundAnchorRung r) {
    switch(r) {
        case kAnchorStated:   return "stated ground temperature";
        case kAnchorAirDatum: return "the air's datum";
        case kAnchorDerived:  return "DERIVED: sun + albedo";
        default:               return "no anchor";
    }
}

/* [std::string] What a readout should CALL this body's anchor. The file's own provenance string
   wins when it carries one: the generators SOLVE an anchor when a page states a range and no
   mean, and calling that "stated ground temperature" would credit the corpus with a number it
   never stated (#722). Takes the string rather than a Surface to stay out of the loader's way. */
inline std::string groundAnchorSource(GroundAnchorRung r, const std::string &temperature_src) {
    return temperature_src.empty() ? std::string(groundAnchorRungName(r)) : temperature_src;
}

/* The same source in the length a CURSOR row has (#858): which rung priced the ground in one
   word. Same order of authority as groundAnchorSource -- the generators write their marker as the
   FIRST word, so taking that word keeps a solved anchor from reading as a stated one. DERIVED
   stays capitals; a computed figure has to look computed. */
inline const char *groundAnchorRungShort(GroundAnchorRung r,
                                         const std::string &temperature_src) {
    if(temperature_src.rfind("SOLVED", 0) == 0) { return "SOLVED"; }
    if(temperature_src.rfind("INVENTED", 0) == 0) { return "INVENTED"; }
    switch(r) {
        case kAnchorStated:   return "stated";
        case kAnchorAirDatum: return "air datum";
        case kAnchorDerived:  return "DERIVED";
        default:               return "";
    }
}

#pragma once

// drag.h -- the atmospheric-drag law as pure math (glm + <cmath> only), so tests/ can pin it
// without the render chain; the readout helpers at the end are display arithmetic, not law.
// Absent an authored wind the air rests in the body's ROTATING frame, so the ship's frame
// velocity IS the air-relative one; any other frame goes through Vehicle::airRelativeVel.

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>  // controlSurfaceVisualRot

#include "atmo.h"       // AtmoLayer: a body's authored altitude/temperature levels
#include "constants.h"  // kRhoFloor

/* The physical half of a body's atmosphere (render half: AtmosphereParams,
   terragen.h). Both zero means "no drag". */
struct DragAtmosphere {
    double sea_level_density = 0.0;  // kg/m^3 at alt 0; 0 = no drag
    double scale_height = 0.0;       // [m]; density /e-fold altitude
    /* The hard top [m above sea level]: at or above it the air is vacuum.
       0 = no cutoff (the exponential tail runs down to kRhoFloor). */
    double height = 0.0;
    /* Thermodynamics inputs (terragen.h:AtmosphereParams authors them;
       vehicle.cpp:dragAtm is the one place they are copied). gravity has NO default
       world: an atmosphere that does not name its planet reads 0 K / 0 Pa / 0 m/s,
       the loud answer -- inheriting Earth's 9.81 is the plausible wrong one. */
    double gravity = 0.0;              // [m/s^2] at the body's sea-level DATUM
    /* Sea-level DATUM radius [m] this air sits on -- terrain.h:seaLevelRadius(), the
       same sphere airDensity's `alt` is measured from. The column is weighed in the
       field the hull actually falls in, g(z) = gravity radius^2/(radius+z)^2 (#683).
       0 = integrate a UNIFORM field: the honest reading of a hand-built atmosphere
       that does not name its planet. */
    double radius = 0.0;
    double molar_mass = kAirMolarMass; // [kg/mol]
    double gamma = kAirGamma;          // cp/cv
    /* Kilograms of oxidizer per kilogram of air, off the body's authored composition
       (atmo.h:resolveMix, #630). It lives here, beside the other facts about THIS air,
       because a caller reading density under a hull already holds the profile it came
       from -- fetching the share off TerrainBody by hand lets the two halves describe
       different worlds (#637). Defaults to dry air as molar_mass and gamma do. */
    double oxidizer_share = dryAirOxidizerShare();
    /* The layer table (#552 A4), when the body has one: a pointer INTO the body's own
       AtmosphereParams, so this stays a cheap copy -- the aero pass builds one per hull
       per substep and a vector here would allocate on every one. Non-null means the
       profile IS the levels and not scale_height. */
    const AtmoLayer *layers = nullptr;
    int layer_count = 0;
    DragAtmosphere() {}
    DragAtmosphere(double rho0, double H, double top = 0.0)
        : sea_level_density(rho0), scale_height(H), height(top) {}
};

/* Which level `alt` falls in: the last one whose base_alt is at or below it, or -1
   for at/below the datum, where the profile stays FLAT (#245). A LINEAR scan on
   purpose: a table holds a handful of levels and the profile is read once per hull per
   substep (applyAeroForce samples it at the COM, not per part), so a binary search over
   seven entries cannot pay for its own branches. */
inline int atmoLevel(const DragAtmosphere &a, double alt) {
    if(a.layers == nullptr || a.layer_count <= 0) { return -1; }
    if(alt <= a.layers[0].base_alt) { return -1; }
    int i = 0;
    for(int k = 1; k < a.layer_count; ++k) {
        if(a.layers[k].base_alt > alt) { break; }
        i = k;
    }
    return i;
}


/* rho(alt) = sea_level_density · exp(−Z(alt) / scale_height) [kg/m^3], alt in m above the
   sea-level DATUM; Z is the geopotential depth in the body's own field, or just alt with no
   radius. At `height` the air stops dead; at/below the datum it is FLAT (#245), never the
   exponential continued down. A layer table answers from the levels: rho = p / (Rs T). */
inline double airDensity(const DragAtmosphere &a, double alt) {
    if(!(a.sea_level_density > 0.0)) { return 0.0; }
    if(a.layers != nullptr) {
        if(!(a.gravity > 0.0) || a.layer_count <= 0) { return 0.0; }
        if(a.height > 0.0 && alt >= a.height) { return 0.0; }
        const int i = atmoLevel(a, alt);
        if(i < 0) { return a.sea_level_density; }   // flat at/below the datum
        assert(a.molar_mass > 0.0);  // system.cpp refuses air with a bad molar mass
        const double Rs = kGasR / a.molar_mass;
        const double T = levelTemperature(a.layers[i], alt);
        if(!(T > 0.0)) { return 0.0; }
        const double p = levelPressure(a.layers[i], alt, a.gravity, Rs, a.radius);
        return p / (Rs * T);
    }
    if(!(a.scale_height > 0.0)) { return 0.0; }
    if(alt <= 0.0) { return a.sea_level_density; }
    if(a.height > 0.0 && alt >= a.height) { return 0.0; }
    return a.sea_level_density * std::exp(-geopotentialDepth(a.radius, alt)
                                          / a.scale_height);
}

/* THE AIR'S THERMODYNAMICS (#552 A2); the laws and their dated reasons live in docs/aero.md.
   One exponential IS an isothermal atmosphere, so rho0 / scale_height plus g already assert T,
   p and a, and only T reads molar_mass. THE THREE ARE LOCKED (#739): H = Rs T0 / g belongs to
   the body -- the FILE authors p0, the loader resolves rho0, and none of it travels. */
/* The exponent is the body's OWN-field geopotential depth, while everything OUTSIDE the column
   still measures `alt` geometrically (the vacuum check, the science bands, the shell, spawn
   beds, atlas). ALL THREE STOP AT `height`, layered or not (#543): above the air top there is
   no air to have a temperature in, and a nonzero sound speed is a Mach number over nothing. */
/* Guards fail CLOSED as !(x > 0.0): every relational test against NaN is false, so `x <= 0.0`
   lets a NaN out the other side. `alt` is unguarded -- it comes from a live position, where a
   NaN is a broken hull, not a bad def. */
inline double airTemperature(const DragAtmosphere &a, double alt) {
    if(!(a.sea_level_density > 0.0) || !(a.gravity > 0.0)) { return 0.0; }
    assert(a.molar_mass > 0.0);
    if(a.layers != nullptr) {
        if(a.layer_count <= 0) { return 0.0; }
        if(a.height > 0.0 && alt >= a.height) { return 0.0; }
        const int i = atmoLevel(a, alt);
        // FLAT at the datum's own values at/below it, exactly as airDensity() is flat
        // at sea_level_density (#245): extrapolating level 0's lapse down would make
        // p = rho Rs T false at the boundary the two functions share.
        if(i < 0) { return a.layers[0].base_T; }
        return levelTemperature(a.layers[i], alt);
    }
    if(!(a.scale_height > 0.0)) { return 0.0; }
    if(a.height > 0.0 && alt >= a.height) { return 0.0; }   // vacuum, layered or not
    return a.gravity * a.scale_height * a.molar_mass / kGasR;
}

/* [m/s^2] -- the field a hull in this air is actually pulled by (#683): the datum g
   thinned by the same inverse-square the column above is weighed in, whose integral
   is atmo.h:geopotentialDepth. A profile with no datum radius thins not at all, which
   is the same "uniform field" reading airDensity uses there. */
inline double airGravity(const DragAtmosphere &a, double alt) {
    if(a.radius <= 0.0) { return a.gravity; }
    const double s = a.radius / (a.radius + alt);
    return a.gravity * s * s;
}

/* [Pa], alt in m above the sea-level DATUM -- the same alt airDensity takes. */
inline double airPressure(const DragAtmosphere &a, double alt) {
    if(!(a.gravity > 0.0)) { return 0.0; }
    if(a.layers != nullptr) {
        /* p and rho come out of the SAME integration here (this is the branch where
           the law is p-first: p = hydrostatics, rho = p / (Rs T)), so the two
           cannot drift into describing different columns of air. */
        if(!(a.sea_level_density > 0.0) || a.layer_count <= 0) { return 0.0; }
        if(a.height > 0.0 && alt >= a.height) { return 0.0; }
        const int i = atmoLevel(a, alt);
        assert(a.molar_mass > 0.0);
        // Flat at the datum's own pressure, the same floor airDensity() hands out.
        // Since #739 p0 is the AUTHORED figure and the loader resolves the datum
        // density as p0 M / (R T0), so rho Rs T == p holds exactly across that boundary.
        if(i < 0) { return a.layers[0].base_p; }
        return levelPressure(a.layers[i], alt, a.gravity, kGasR / a.molar_mass,
                             a.radius);
    }
    if(!(a.scale_height > 0.0) || !(a.sea_level_density > 0.0)) { return 0.0; }
    /* Not the column -- the equation of state. p = rho Rs T with the T this profile
       implies (the line above), so it holds at every altitude whether the field is
       uniform or falling off: the falloff moves rho, and rho carries it (#683). */
    return airDensity(a, alt) * a.gravity * a.scale_height;
}

/* [m/s] a = sqrt(gamma Rs T): the same law keyed on TEMPERATURE rather than on an
   altitude. Two consumers must share it -- the profile's own sound speed below, and a
   hull whose air the ground under it warmed or cooled (#724 rung D): a readout showing
   one temperature while Mach divides by another's sound speed is #687's complaint.
   T <= 0 means no air at this altitude and answers 0.0, as every other no-air answer here does. */
inline double soundSpeedFromT(const DragAtmosphere &a, double T) {
    if(!(T > 0.0)) { return 0.0; }
    assert(a.gamma >= 1.0 && a.molar_mass > 0.0);
    return std::sqrt(a.gamma * (kGasR / a.molar_mass) * T);
}

/* [m/s] -- the speed the Mach number is a ratio to, at `alt` (#543 divides by this,
   which is why it is asked for at the altitude it applies to and not once per body).
   Constant on an isothermal body; a layer table is what makes it vary. Above `height` it
   is 0 on either profile: no air left to carry sound, so Mach has nothing to be a ratio to. */
inline double airSoundSpeed(const DragAtmosphere &a, double alt) {
    if(!(a.sea_level_density > 0.0) || !(a.gravity > 0.0)) { return 0.0; }
    assert(a.gamma >= 1.0);  // system.cpp refuses an authored gamma below 1
    if(a.layers != nullptr) {
        return soundSpeedFromT(a, airTemperature(a, alt));
    }
    if(!(a.scale_height > 0.0)) { return 0.0; }
    if(a.height > 0.0 && alt >= a.height) { return 0.0; }   // vacuum, layered or not
    /* The exponential branch's temperature IS g H M / R (airTemperature above), so
       sqrt(gamma Rs T) IS sqrt(gamma g H) -- the trio lock (docs/aero.md). Written out
       here rather than imported, so a coupled temperature and the Mach number that
       divides by it can never come from two different laws (#687). */
    return std::sqrt(a.gamma * a.gravity * a.scale_height);
}


/* F = −v̂ · ½ · rho(alt) · cd · area · |v_rel|²   (area [m^2], v_rel [m/s]).
   Zero for any degenerate input so callers need no guards. */
inline glm::dvec3 dragForce(const DragAtmosphere &a, double cd, double area,
                            double alt, const glm::dvec3 &v_rel) {
    const double rho = airDensity(a, alt);
    const double v = glm::length(v_rel);
    if(rho <= 0.0 || v <= 0.0 || cd <= 0.0 || area <= 0.0) {
        return glm::dvec3(0.0);
    }
    return -glm::normalize(v_rel) * (0.5 * rho * cd * area * v * v);
}

/* The aerodynamic flow frame: v_rel decomposed against the body axes (x right, y up, z nose).
   ALPHA is the CONVENTIONAL one (+ = nose above the flight path), which every downstream law
   assumes; the flow comes AT the nose, so v_rel points BACKWARD and the up term is negated.
   `right` must be the PILOT's right: faceAlong()'s +X is the pilot's LEFT and mirrors Beta. */
struct AeroFrame {
    double v = 0.0;         // speed |v_rel|
    double alpha = 0.0;     // angle of attack, rad; + = nose above flight path
    double beta = 0.0;      // sideslip, rad; + = flow arriving from the pilot's right
    bool valid = false;     // false when v=0 or the nose axis is degenerate
    /* False when the flow lies within kBetaIllCondDeg of the hull's UP axis: beta's two
       atan2 arguments are the flow's nose and right components and both vanish together
       there, so beta reports the integrator's jitter rather than a yaw the flow has.
       alpha stays a fact at that point. See constants.h:kBetaIllCondDeg (#787). */
    bool betaValid = false;
};

inline AeroFrame aeroFrame(const glm::dvec3 &v_rel,
                           const glm::dvec3 &right, const glm::dvec3 &up,
                           const glm::dvec3 &nose) {
    AeroFrame f;
    const double v = glm::length(v_rel);
    if(v <= 0.0 || glm::length(nose) <= 0.0) { return f; }
    f.v = v;
    const double dn = glm::dot(v_rel, nose);
    const double dr = glm::dot(v_rel, right);
    f.alpha = std::atan2(-glm::dot(v_rel, up), dn);
    f.beta  = std::atan2(dr, dn);
    /* |dn, dr| is the flow's projection onto the nose-right plane as a fraction of the
       flow itself: sin of its angle off up. Under that cone the pair is the flow's own
       noise, so beta has no answer even when v is large. test_drag.cpp pins the literal
       against constants.h:kBetaIllCondSin. */
    const double cond = kBetaIllCondSin;
    f.betaValid = (dn * dn + dr * dr) >= (cond * v) * (cond * v);
    f.valid = true;
    return f;
}

/* The inverse of those two angles: the unit flow direction that aeroFrame() would report
   as (alpha, beta). Pass the SAME `right` axis that built them -- a key from one axis and
   a rebuild from the other samples the mirror image. Ambiguous only at the corner where
   both reach +-90, where the direction is built from two infinite tangents; SilhouetteMemo
   keeps its chart inside +-75 for that reason. Zero for a degenerate frame. */
inline glm::dvec3 flowDirection(double alpha, double beta,
                                const glm::dvec3 &right, const glm::dvec3 &up,
                                const glm::dvec3 &nose) {
    if(glm::length(nose) <= 0.0) { return glm::dvec3(0.0); }
    // Taking dot(v, nose) = 1 fixes the scale, leaving the two tangents as the
    // other components; normalizing then undoes the choice.
    const glm::dvec3 v = nose + right * std::tan(beta) - up * std::tan(alpha);
    const double len = glm::length(v);
    return (len > 0.0) ? v / len : glm::dvec3(0.0);
}

/* Lift direction: the ship's up axis with its flow component removed
   (perpendicular to v_rel, on the ship's "up" side). */
inline glm::dvec3 liftDirection(const glm::dvec3 &v_rel,
                                const glm::dvec3 &right,
                                const glm::dvec3 &nose) {
    const double v = glm::length(v_rel);
    if(v <= 0.0 || glm::length(nose) <= 0.0 || glm::length(right) <= 0.0) {
        return glm::dvec3(0.0);
    }
    const glm::dvec3 up   = glm::cross(nose, right);   // the ship's +Y
    const glm::dvec3 vhat = v_rel / v;
    const glm::dvec3 l    = up - glm::dot(up, vhat) * vhat;  // up, out of flow
    const double len = glm::length(l);
    if(len <= 0.0) { return glm::dvec3(0.0); }
    return l / len;
}

/* THE SLOPE BELONGS TO THE AIR, NOT THE PART (#543 A5): one continuous function of Mach. Below
   kTransonicMach, Prandtl-Glauert cl / sqrt(1 - M^2) from M = 0, where it is exactly 1, so
   there is no threshold to choose; above kSupersonicMach, 4 / sqrt(M^2 - 1) per radian for a
   FLAT 2-D SECTION, where the AUTHORED cl stops mattering -- a second number, not a min(). */
/* Between them the two theories do not meet, so the band joins them with a straight line in
   ABSOLUTE slope, continuous at both edges; A5b's waveCd reuses these same edges. Call sites
   correct the slope ONCE per surface and pass it as `cl`, so rate damping carries no constant. */
inline constexpr double kTransonicMach = 0.75;
inline constexpr double kSupersonicMach = 1.25;

/* HOW FAR ACROSS THE BAND a Mach number is, written ONCE: three laws join across it --
   liftSlopeMach (#543 A5), waveCd (A5b) and the body cd anchors (#635) -- and each of
   them used to spell the ramp inline. 0 at or below the low edge, 1 at or above the high
   edge, straight between. NaN pays 0 (the !(mach > lo) shape), so no law mixing by this
   ever invents a number out of a nonsense Mach. */
inline double regimeMix(double mach) {
    if(!(mach > kTransonicMach)) { return 0.0; }
    if(mach >= kSupersonicMach) { return 1.0; }
    return (mach - kTransonicMach) / (kSupersonicMach - kTransonicMach);
}

inline double liftSlopeMach(double cl, double mach) {
    if(!(cl > 0.0) || !(mach > 0.0)) { return cl; }   // no lift, no air, no correction
    if(mach <= kTransonicMach) { return cl / std::sqrt(1.0 - mach * mach); }
    const double subSlope = cl / std::sqrt(1.0 - kTransonicMach * kTransonicMach);
    const double supSlope = 4.0 / std::sqrt(kSupersonicMach * kSupersonicMach - 1.0);
    if(mach < kSupersonicMach) {
        // Weights, not `sub + (sup - sub) * t`: with a non-finite authored cl the
        // difference form answers NaN out of inf - inf, where this one stays inf.
        const double t = regimeMix(mach);
        return subSlope * (1.0 - t) + supSlope * t;
    }
    return 4.0 / std::sqrt(mach * mach - 1.0);
}

/* THE SAME BAND BILLS WAVE DRAG (#543 A5b): what the air charges for a section's THICKNESS,
   between the same two edges as liftSlopeMach so the halves cannot disagree about where the
   regime starts. Ackeret, thin 2-D SECTION, zero lift, DECAYING with speed: an ABSOLUTE cd of
   4 (t/c)^2 / sqrt(M^2 - 1), zero subsonically. The join runs short where the real curve humps. */
/* Added to the TWO CHORDWISE anchors ONLY: the broadside and spanwise edge shares are not
   sections meeting the flow chordwise, and Ackeret's LIFT half is already charged by inducedCd.
   Never a blunt body's cd -- #635 answered that with a second authored anchor set. t/c comes
   off the mesh box, capped at kWaveThicknessLimit; call sites correct ONCE and pass the cd. */
inline constexpr double kWaveThicknessLimit = 0.3;

inline double waveCd(double thicknessToChord, double mach) {
    if(!(thicknessToChord > 0.0) || !(mach > kTransonicMach)) { return 0.0; }
    const double tc = (thicknessToChord < kWaveThicknessLimit)
                    ? thicknessToChord : kWaveThicknessLimit;
    // The join's high edge IS the M 1.25 Ackeret value, so the two branches meet.
    const double supEdge = 4.0 * tc * tc / std::sqrt(kSupersonicMach * kSupersonicMach - 1.0);
    if(mach < kSupersonicMach) {
        return supEdge * regimeMix(mach);
    }
    return 4.0 * tc * tc / std::sqrt(mach * mach - 1.0);
}

/* CL(α) of a symmetric section, soft stall: linear to the stall angle, then a cosine
   droop to zero by 2·stallAngle. A = 0 disables the stall. CL stays continuous (no force
   jump). `cl` is the slope PER RADIAN AT THE FLOW'S MACH -- get it from liftSlopeMach().
   The stall angle is the one part of the curve A5 did NOT make compressible (#633, pinned
   in test_drag.cpp): do not "fix" it with a cap on the peak, since the droop is a cosine
   of that same slope and a cap would break the continuity the curve has today. */
inline double liftCurve(double cl, double alpha, double stallAngle) {
    if(cl <= 0.0) { return 0.0; }
    const double a = std::fabs(alpha);
    const double A = stallAngle;
    double c;
    if(A <= 0.0 || a <= A) {
        c = cl * a;                                          // linear (up to stall)
    } else {
        const double t = (a - A) / A;                        // 0 at A, 1 at 2A
        c = (t >= 1.0) ? 0.0 : cl * A * std::cos(t * std::numbers::pi * 0.5);  // droop
    }
    return (alpha < 0.0) ? -c : c;                           // sign follows α
}

/* The lift force on one part: L = q · S · CL(α) · liftDir. */
inline glm::dvec3 liftForce(double q, double S, double cl, double alpha,
                            const glm::dvec3 &liftDir, double stallAngle = 0.0) {
    if(q <= 0.0 || S <= 0.0 || cl <= 0.0) { return glm::dvec3(0.0); }
    return liftDir * (q * S * liftCurve(cl, alpha, stallAngle));
}

/* THE NEUTRAL POINT (#454): where an alpha change puts the CHANGE in lift, not where the lift
   is. Feed it one surface at a time from the lift loop, then read point()/margin(). `q` is
   absent on purpose -- it cancels out of the lever, leaving m^2/rad and m^3/rad. Only
   lift-slope-makers belong: surfaces, and hulls opting in with body_lift. */
/* A CONTROL surface is absent on purpose: its force is a deflection term, not a d(alpha) term,
   so it moves no margin HERE (it can still weathervane a hull into sideslip). Nor does the
   hull's FORM drag: that restores by weathervaning, the CpL= lever. Induced= stays out too, so
   near the top of the polar the true margin sits a little further aft than the printed one. */
struct LiftSlopeSum {
    double dl = 0.0;    // sum dL/dalpha . liftAxis        -- m^2/rad
    double dlabs = 0.0; // the same surfaces, unsigned     -- m^2/rad
    double dm = 0.0;    // sum (ri x dL/dalpha) . latAxis  -- m^3/rad
    void add(const glm::dvec3 &dLdA, const glm::dvec3 &ri,
             const glm::dvec3 &liftAxis, const glm::dvec3 &latAxis) {
        // Both axes have to be unit or the metres of point()/margin() stop being
        // metres: dl and dm would carry different scale factors and their ratio would
        // still print as a plausible lever.
        assert(std::abs(glm::dot(liftAxis, liftAxis) - 1.0) < 1e-9);
        assert(std::abs(glm::dot(latAxis, latAxis) - 1.0) < 1e-9);
        const double c = glm::dot(dLdA, liftAxis);
        dl += c;
        dlabs += std::fabs(c);
        dm += glm::dot(glm::cross(ri, dLdA), latAxis);
    }
    /* Merge a whole sub-sum (#1106): the hull parts accumulate on their own beside the
       silhouette pass and join the pair here, so the same agreement dash fires when a
       hull's slope disagrees with the wings' instead of the pair quietly averaging a
       cancelled sum. dlabs is what makes that honest: it grew by the hull's magnitude. */
    void add(const LiftSlopeSum &o) {
        dl += o.dl;
        dlabs += o.dlabs;
        dm += o.dm;
    }
    /* Quote the pair or dash it -- never a lever out of a cancelled sum. Dash when nothing is
       lifting (dlabs ~0) or when surfaces DISAGREE (|dl| a small difference of large numbers).
       The 0.1 is AGREEMENT, not magnitude: an airframe that has just stopped resisting must
       not read as MORE stable, while everything drooping TOGETHER keeps quoting. */
    bool usable() const {
        return std::isfinite(dl) && std::isfinite(dm) && dlabs > 1e-9
            && std::fabs(dl) >= 0.1 * dlabs;
    }
    /* How much lift an alpha change buys at all, m^2/rad (CL·A per radian; multiply by q for
       the force). Print it NEXT TO the margin: if every surface droops together the margin
       does not move while the stiffness collapses. Along the SHIP's up axis, so it carries a
       cos(alpha) dip -- right for pitch stiffness, and a steady-airframe CLa is not constant. */
    double slope() const { return dl; }
    /* Metres along the nose axis from the pivot, + = ahead of it. From the root frame's
       right x up = nose (so nose x up = -right), a lift increment L' at offset x·nose
       makes moment -x·L' about the lateral axis, hence M' = -x·L'. */
    double point() const { return -dm / dl; }
    /* The STATIC MARGIN: how far behind the pivot that lift change sits, so + = raising
       the nose makes more lift BEHIND the COM, which pushes the nose back down =
       restoring. Negative means an airframe that diverges on its own. It is a WEIGHTED
       AVERAGE in metres, so it does not compare between airframes of different size --
       compare it against a chord for a figure of merit. */
    double margin() const { return dm / dl; }
};

/* One surface's OWN view of the flow (#453): alpha and liftDir in the PART's frame (+X left),
   so an incidence, dihedral or upside-down mount lifts the way it is bolted -- but only angles
   a MOUNT can express, since attachSurface cannot sweep a chord in plan view. A 180 deg nose
   turn flips alpha and liftDir together, so the force equals the ship-wide frame's. */
struct PartAero {
    double alpha = 0.0;                 // rad, this part's own angle of attack
    glm::dvec3 liftDir = glm::dvec3(0.0);   // unit, this part's own; zero if unusable
    bool valid = false;                 // false -> no usable frame or no lift axis
};

inline PartAero partAero(const glm::dmat3 &partRot, const glm::dvec3 &v_rel) {
    PartAero pa;
    const AeroFrame fr = aeroFrame(v_rel, partRot[0], partRot[1], partRot[2]);
    if(!fr.valid) { return pa; }
    pa.liftDir = liftDirection(v_rel, partRot[0], partRot[2]);
    /* Negated on purpose: a NaN flow gives a NaN axis, and `dot <= 0` is FALSE for
       NaN, so the plain form certifies a garbage frame as usable (vehicle.cpp's
       kAoAFlowFloor comment has been saying as much). Asking for a positive squared
       length refuses both the zero residue and the NaN one. */
    if(!(glm::dot(pa.liftDir, pa.liftDir) > 0.0)) { return pa; }
    pa.alpha = fr.alpha;
    pa.valid = true;
    return pa;
}

/* d(SURFACE lift)/d(SHIP alpha) per unit q, m^2/rad along its own lift axis -- the increment
   #454's neutral point is made of. Taken by TILTING THE FLOW and asking the surface's own law,
   so nothing here decides which way a mount faces: weighting by slope*area*dot(liftDir,up)
   cancels a clock-0/180 twin pair EXACTLY, and a surface inside the droop must answer NEGATIVELY. */
/* The tilt's SIGN only sets which way the slope prints (margin() is their ratio); its AXIS is
   not free -- about the ship's lift axis it is yaw. CENTERED +-eps/2, since liftCurve's stall
   peak is a kink a forward difference would miss, and only the MAGNITUDE is differentiated.
   Pass the loop's PartAero rather than resampling; `cl` is the slope at the flow's Mach. */
inline glm::dvec3 liftSlopePerQ(const PartAero &here, const glm::dmat3 &partRot,
                                const glm::dvec3 &flow, double S, double cl,
                                double stallAngle, const glm::dvec3 &latAxis,
                                double eps = 1e-3) {
    if(!here.valid) { return glm::dvec3(0.0); }
    const PartAero lo = partAero(partRot, glm::angleAxis(-eps * 0.5, latAxis) * flow);
    const PartAero hi = partAero(partRot, glm::angleAxis(eps * 0.5, latAxis) * flow);
    if(!lo.valid || !hi.valid) { return glm::dvec3(0.0); }
    const double dcl = (liftCurve(cl, hi.alpha, stallAngle)
                      - liftCurve(cl, lo.alpha, stallAngle)) / eps;
    return here.liftDir * (S * dcl);
}

/* THE FLOW A SURFACE STANDS IN (#483): vrel + w x r at the part's own offset, with q following
   THAT flow -- a rotating airframe has no single q. This is the ONE composition of the two:
   the lift loop, the control loop and the chute harness must not each re-inline it and drift,
   and the test pins production rather than a copy. `w` must be in the frame of `vrel` and hull. */
struct LocalFlow {
    glm::dvec3 vp;   // the flow at this surface
    double q;        // 0.5 * rho * |vp|^2 -- this surface's dynamic pressure
    double vp2;      // |vp|^2
};

inline LocalFlow localFlow(const glm::dvec3 &vrel, const glm::dvec3 &w,
                           const glm::dvec3 &r, double rho) {
    const glm::dvec3 vp = vrel + glm::cross(w, r);
    /* glm::dot, not glm::length2: in the vendored glm, length2 is a gtx/norm.hpp extra
       that drag.h does not (and should not) pull in. Same expression, same number. */
    const double vp2 = glm::dot(vp, vp);
    return { vp, 0.5 * rho * vp2, vp2 };
}

/* The Mach the flow at one point stands in. One spelling so a call site cannot divide
   by a different sound speed than its neighbour did: `invAirA` is 1 / a at the hull's
   COM (vehicle.cpp), and a LocalFlow carries |v|^2 AT THE SURFACE (#483), which is the
   speed that surface's slope correction (#543 A5) and its wave drag (A5b) use. */
inline double flowMach(const LocalFlow &lf, double invAirA) {
    return std::sqrt(lf.vp2) * invAirA;
}

/* The 2-D cross product (z-component) of (b-a) x (c-a). */
inline double cross2(const glm::dvec2 &a, const glm::dvec2 &b,
                     const glm::dvec2 &c) {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

/* The plane perpendicular to a view direction, as an orthonormal 2-D basis.
   Project a WHOLE ship through ONE of these when its parts' silhouettes are to
   be combined: if every part picks its own basis from its own direction, the
   polygons land in different planes and cannot be unioned (#463). */
struct FlowPlane {
    glm::dvec3 u{0.0}, w{0.0};
    bool valid = false;
};

inline FlowPlane flowPlane(const glm::dvec3 &dir) {
    const double len = glm::length(dir);
    if(len <= 0.0) { return FlowPlane(); }
    const glm::dvec3 d = dir / len;
    const glm::dvec3 ref = (std::fabs(d.x) < 0.9) ? glm::dvec3(1, 0, 0)
                                                  : glm::dvec3(0, 1, 0);
    FlowPlane pl;
    pl.u = glm::normalize(glm::cross(d, ref));
    pl.w = glm::cross(d, pl.u);
    pl.valid = true;
    return pl;
}

/* The silhouette POLYGON of a convex-hull vertex set seen edge-on: the hull of the projected
   vertices IS the silhouette, so this stays right for a NON-convex mesh. `out` is caller-owned
   scratch (per part per substep), CCW and empty for a degenerate projection. CONVEX by
   construction, which is the assumption unionProjectedArea's slab argument makes. */
inline void projectHull(const std::vector<glm::dvec3> &hullVerts,
                        const FlowPlane &pl, std::vector<glm::dvec2> &out) {
    out.clear();
    if(!pl.valid || hullVerts.size() < 3) { return; }
    out.reserve(hullVerts.size());
    for(const glm::dvec3 &v : hullVerts) {
        out.push_back(glm::dvec2(glm::dot(v, pl.u), glm::dot(v, pl.w)));
    }
    // Andrew's monotone chain: convex hull of the projected points (CCW,
    // collinear dropped). glm::dvec2 has no operator<, hence the explicit
    // x-then-y comparator.
    std::sort(out.begin(), out.end(),
              [](const glm::dvec2 &a, const glm::dvec2 &b) {
                  return (a.x < b.x) || (a.x == b.x && a.y < b.y);
              });
    static thread_local std::vector<glm::dvec2> h;
    h.clear();
    for(size_t i = 0; i < out.size(); i++) {
        while(h.size() >= 2
              && cross2(h[h.size() - 2], h[h.size() - 1], out[i]) <= 0.0) {
            h.pop_back();
        }
        h.push_back(out[i]);
    }
    const size_t lowerSize = h.size() + 1;
    for(int i = (int)out.size() - 1; i >= 0; i--) {
        while(h.size() >= lowerSize
              && cross2(h[h.size() - 2], h[h.size() - 1], out[i]) <= 0.0) {
            h.pop_back();
        }
        h.push_back(out[i]);
    }
    h.pop_back();                              // drop the duplicated start point
    out.swap(h);                               // out keeps the hull, h the buffer
}

/* One PART's silhouette in a flow plane shared by the whole ship: its collision verts
   through its MOUNT (rotation and position) into that one 2-D basis. A part's area alone
   is translation-invariant, but two parts' polygons being unioned is not (#463), so this
   is the only projection a ship should use. */
inline void projectPartHull(const std::vector<glm::dvec3> &hullVerts,
                            const glm::dmat3 &localRot, const glm::dvec3 &localPos,
                            const FlowPlane &pl, std::vector<glm::dvec2> &out) {
    // Rotating the basis into the part costs two mat3-vec multiplies and keeps the ship's
    // basis shared; the alternative rotates every vert. dmat3 throughout: Part::localRot
    // is a dmat3, and narrowing it costs the projected coords ~1e-7 relative.
    const glm::dmat3 toLocal = glm::transpose(localRot);
    projectHull(hullVerts, FlowPlane{toLocal * pl.u, toLocal * pl.w, pl.valid}, out);
    const glm::dvec2 off{glm::dot(localPos, pl.u), glm::dot(localPos, pl.w)};
    for(glm::dvec2 &q : out) { q += off; }
}

/* Shoelace area of a simple polygon (either winding). Zero for a degenerate
   (fewer than three points, or collinear) one. */
inline double polygonArea2(const std::vector<glm::dvec2> &poly) {
    if(poly.size() < 3) { return 0.0; }
    double a = 0.0;
    for(size_t i = 0; i < poly.size(); i++) {
        const size_t j = (i + 1) % poly.size();
        a += poly[i].x * poly[j].y - poly[j].x * poly[i].y;
    }
    return 0.5 * std::fabs(a);
}

/* The centroid of a simple polygon, either winding, from the same shoelace sum as
   polygonArea2. Exact for a polygon (not a sample) -- NOT the vertex mean, which only
   coincides with it for point-symmetric rings and triangles. `origin` is subtracted from
   every vertex before the sums: mathematically a no-op, but a part's silhouette can sit
   hundreds of metres from the plane's origin, where the moment sums would cancel to ~1e-6 m
   of noise. Degenerate for a collinear or too-few-vertex ring, where `c` is left as passed in. */
inline void polygonCentroid2(const std::vector<glm::dvec2> &poly, glm::dvec2 &c,
                             const glm::dvec2 &origin = glm::dvec2(0.0)) {
    if(poly.size() < 3) { return; }
    double a2 = 0.0, mx = 0.0, my = 0.0;
    for(size_t i = 0; i < poly.size(); i++) {
        const glm::dvec2 p = poly[i] - origin;
        const glm::dvec2 q = poly[(i + 1) % poly.size()] - origin;
        const double cr = p.x * q.y - q.x * p.y;
        a2 += cr;
        mx += (p.x + q.x) * cr;
        my += (p.y + q.y) * cr;
    }
    if(a2 == 0.0) { return; }
    c = origin + glm::dvec2(mx, my) / (3.0 * a2);
}

/* WHERE a part's drag pushes relative to its own mount: the centroid of its projected
   silhouette, measured IN THE SAME PLANE as the mount's own projection, so the answer is a free
   2-D vector (#512); zero for a point-symmetric hull or a degenerate polygon. The along-FLOW
   component stays with the mount and is unrecoverable, which #486's local-flow charging feels. */
/* Joining that offset to a point: off2 lives in pl's 2-D basis, which is a SHIP-LOCAL
   plane, while partPosS is in the frame the ship pose lives in. So the offset goes through
   pl's basis AND through sRot -- the plane basis is not the ship's axes and sRot is not
   optional. Exposed as a function for that reason: identity-aligned unit pins cannot see
   this composition. */
inline glm::dvec3 silhouetteCpPointS(const glm::dmat3 &sRot, const glm::dvec3 &partPosS,
                                     const glm::dvec2 &off2, const FlowPlane &pl) {
    return partPosS + sRot * (off2.x * pl.u + off2.y * pl.w);
}

inline glm::dvec2 silhouetteCpOffset2(const std::vector<glm::dvec2> &poly,
                                      const glm::dvec2 &mount2) {
    if(poly.size() < 3) { return glm::dvec2(0.0); }
    glm::dvec2 c = mount2;
    polygonCentroid2(poly, c, mount2);   // relative to the mount, so no cancellation
    return c - mount2;
}

/* The projected (silhouette) area of ONE body seen along `dir`, from its CONVEX
   HULL vertices. */
inline double projectedArea(const std::vector<glm::dvec3> &hullVerts,
                            const glm::dvec3 &dir) {
    static thread_local std::vector<glm::dvec2> poly;
    projectHull(hullVerts, flowPlane(dir), poly);
    return polygonArea2(poly);
}

/* The area of the UNION of a set of convex polygons -- the honest silhouette of a ship made of
   separated solids (#463). Convex-hulling every part's vertices together instead draws a skin
   over the gaps. Costs edge-pair work per direction: cache-node time, never the substep loop. */

/* One slab's cut of ONE polygon, keeping which polygon it came from (#945). The
   merged measure the union wants does not care; crediting a strip of the
   silhouette to the part the air actually meets is the whole of that question. */
struct SilhouetteBand {
    double lo, hi;
    size_t poly;
};

/* The slab walk's scratch is ONE walk's, not a stack: a callback that walks slabs
   again clears the outer walk mid-stride. Nothing nests today, so this is a contract,
   not a bug fix -- the assert is the whole law and the guard is its memory (#1409). */
inline bool &silhouetteWalkBusy() { static thread_local bool busy = false; return busy; }
struct SilhouetteWalkGuard {
    SilhouetteWalkGuard() { assert(!silhouetteWalkBusy()); silhouetteWalkBusy() = true; }
    ~SilhouetteWalkGuard() { silhouetteWalkBusy() = false; }
};

/* The vertical decomposition of CONVEX polygons (projectHull's contract), walked one slab at a
   time: atSlab sees the cuts at that slab's MIDPOINT. Breakpoints are every vertex x and every
   polygon-pair edge crossing, so within a slab no edges cross and the midpoint rule is EXACT,
   not a sample. Scratch is thread_local; `bands` is reused per slab, so do not keep it. */
template <class AtSlab>
inline void forEachSilhouetteSlab(const std::vector<std::vector<glm::dvec2>> &polys,
                                 AtSlab &&atSlab) {
    struct Span { size_t poly; double lo, hi, ylo, yhi; };
    const SilhouetteWalkGuard walkGuard;
    static thread_local std::vector<Span> spans;
    static thread_local std::vector<double> xs;
    static thread_local std::vector<SilhouetteBand> bands;
    spans.clear();
    xs.clear();
    for(size_t i = 0; i < polys.size(); i++) {
        if(polys[i].size() < 3) { continue; }
        Span sp{i, polys[i][0].x, polys[i][0].x, polys[i][0].y, polys[i][0].y};
        for(const glm::dvec2 &v : polys[i]) {
            if(v.x < sp.lo) { sp.lo = v.x; }
            if(v.x > sp.hi) { sp.hi = v.x; }
            if(v.y < sp.ylo) { sp.ylo = v.y; }
            if(v.y > sp.yhi) { sp.yhi = v.y; }
        }
        spans.push_back(sp);
        for(const glm::dvec2 &v : polys[i]) { xs.push_back(v.x); }
    }
    if(spans.empty()) { return; }
    // Polygon-pair edge crossings: the only places the merged measure can change
    // curvature. The x-range tests reject most pairs of a ship's hulls cheaply.
    for(size_t a = 0; a < spans.size(); a++) {
        for(size_t b = a + 1; b < spans.size(); b++) {
            /* A crossing point lies on an edge of BOTH polygons, so its y is inside both
               y ranges; strictly disjoint ranges therefore have none, and the pair dies
               here instead of running the edge double loop. Kept STRICT at a touching y:
               such a pair cannot contribute a crossing either (a shared vertex, whose x
               is already a breakpoint, or a parallel pair the den == 0 test rejects).
               Verified bit-for-bit against the unpruned walk (#949). */
            if(spans[a].yhi < spans[b].ylo || spans[b].yhi < spans[a].ylo) { continue; }
            const std::vector<glm::dvec2> &pa = polys[spans[a].poly];
            const std::vector<glm::dvec2> &pb = polys[spans[b].poly];
            const double xlo = std::max(spans[a].lo, spans[b].lo);
            const double xhi = std::min(spans[a].hi, spans[b].hi);
            if(!(xlo < xhi)) { continue; }
            for(size_t i = 0; i < pa.size(); i++) {
                const glm::dvec2 &p = pa[i], &q = pa[(i + 1) % pa.size()];
                const double alo = std::min(p.x, q.x), ahi = std::max(p.x, q.x);
                if(ahi <= xlo || alo >= xhi) { continue; }
                for(size_t j = 0; j < pb.size(); j++) {
                    const glm::dvec2 &r = pb[j], &s = pb[(j + 1) % pb.size()];
                    // Prune against THIS edge's x-range, not just the two
                    // polygons' overlap -- an order of magnitude more pairs die here.
                    if(std::max(r.x, s.x) <= alo || std::min(r.x, s.x) >= ahi) { continue; }
                    const double d1x = q.x - p.x, d1y = q.y - p.y;
                    const double d2x = s.x - r.x, d2y = s.y - r.y;
                    const double den = d1x * d2y - d1y * d2x;
                    if(den == 0.0) { continue; }      // parallel: no crossing
                    const double t = ((r.x - p.x) * d2y - (r.y - p.y) * d2x) / den;
                    if(t < 0.0 || t > 1.0) { continue; }
                    const double u = ((r.x - p.x) * d1y - (r.y - p.y) * d1x) / den;
                    if(u < 0.0 || u > 1.0) { continue; }
                    xs.push_back(p.x + t * d1x);
                }
            }
        }
    }
    std::sort(xs.begin(), xs.end());
    // Unique to a relative epsilon: every vertex x is already in the list exactly, so this
    // only merges a crossing that landed a rounding hair off an endpoint. Scaled by the
    // coordinate magnitude rather than the ship's span, so a small part's own breakpoints
    // cannot be swallowed by the ship being large next to it.
    const double scale = std::max(std::fabs(xs.front()), std::fabs(xs.back()));
    const double eps = 1e-12 * (scale > 1.0 ? scale : 1.0);
    size_t n = 0;
    for(size_t i = 0; i < xs.size(); i++) {
        if(n == 0 || xs[i] - xs[n - 1] > eps) { xs[n++] = xs[i]; }
    }
    for(size_t k = 0; k + 1 < n; k++) {
        const double x0 = xs[k], x1 = xs[k + 1];
        if(!(x1 > x0)) { continue; }
        const double xm = 0.5 * (x0 + x1);
        // Where the vertical line at xm cuts each polygon that spans it.
        bands.clear();
        for(const Span &sp : spans) {
            if(xm < sp.lo || xm > sp.hi) { continue; }
            const std::vector<glm::dvec2> &poly = polys[sp.poly];
            double lo = 0.0, hi = 0.0;
            bool hit = false;
            for(size_t i = 0; i < poly.size(); i++) {
                const glm::dvec2 &p = poly[i], &q = poly[(i + 1) % poly.size()];
                // Half-open so a vertex shared by two edges counts once. An edge lying ON
                // xm cannot reach here: xm is a slab MIDPOINT and every vertex x is a
                // breakpoint, so a straddling edge has p.x != q.x and the divide is safe.
                if((p.x <= xm && q.x > xm) || (q.x <= xm && p.x > xm)) {
                    const double t = (xm - p.x) / (q.x - p.x);
                    const double y = p.y + t * (q.y - p.y);
                    if(!hit) { lo = hi = y; hit = true; }
                    else {
                        if(y < lo) { lo = y; }
                        if(y > hi) { hi = y; }
                    }
                }
            }
            if(hit && hi > lo) { bands.push_back({lo, hi, sp.poly}); }
        }
        if(bands.empty()) { continue; }
        atSlab(x0, x1, bands);
    }
}

inline double unionProjectedArea(const std::vector<std::vector<glm::dvec2>> &polys) {
    double area = 0.0;
    forEachSilhouetteSlab(polys, [&](double x0, double x1,
                                     std::vector<SilhouetteBand> &bands) {
        std::sort(bands.begin(), bands.end(),
                  [](const SilhouetteBand &a, const SilhouetteBand &b) {
                      return a.lo < b.lo || (a.lo == b.lo && a.hi < b.hi);
                  });
        double measure = 0.0;
        double clo = bands[0].lo, chi = bands[0].hi;
        for(size_t i = 1; i < bands.size(); i++) {
            if(bands[i].lo > chi) {
                measure += chi - clo;
                clo = bands[i].lo;
                chi = bands[i].hi;
            } else if(bands[i].hi > chi) {
                chi = bands[i].hi;
            }
        }
        measure += chi - clo;
        area += measure * (x1 - x0);
    });
    return area;
}

/* Everything one silhouette owes the air, measured on ONE area (#945): the force pays on the
   UNION, so each strip is credited to exactly ONE part -- the upwind-most band covering it --
   which makes the credits a partition of the union, SUM(visible) == the union's area by
   construction, and the cd and cp means ride the area the force is billed on. */
/* `depth` is how far upwind the part reaches (a CHOICE where two interleave, so the credit
   flips as the ship yaws); `cp` is in the COMPOUND's own axes, never the flow plane's, whose
   reference axis swaps at |d.x| < 0.9. `visible`/`visCd`/`visCdSup` must arrive sized AND
   zeroed: credits are ADDED, never written, and each column's sum is its bill's area or cdNum. */
struct SilhouettePart {
    double cd = 0.0;      // the part's cd at its SUBSONIC anchors, blended by attitude
    double cdSup = 0.0;   // #635: the same blend at the SUPERSONIC anchors
    double depth = 0.0;
    glm::dvec3 cp = glm::dvec3(0.0);
};

struct SilhouetteBill {
    double area = 0.0;
    double cdNum = 0.0;              // SUM visible_i * cd_i
    double cdNumSup = 0.0;           // SUM visible_i * cdSup_i (#635)
    glm::dvec3 cpNum = glm::dvec3(0.0);   // SUM visible_i * cp_i
};

inline SilhouetteBill silhouetteBill(const std::vector<std::vector<glm::dvec2>> &polys,
                                    const std::vector<SilhouettePart> &atts,
                                    std::vector<double> *visible = nullptr,
                                    std::vector<double> *visCd = nullptr,
                                    std::vector<double> *visCdSup = nullptr) {
    assert(atts.size() == polys.size());
    if(visible) { assert(visible->size() == polys.size()); }
    if(visCd) { assert(visCd->size() == polys.size()); }
    if(visCdSup) { assert(visCdSup->size() == polys.size()); }
    SilhouetteBill b;
    static thread_local std::vector<size_t> order;
    static thread_local std::vector<double> ys;
    forEachSilhouetteSlab(polys, [&](double x0, double x1,
                                     std::vector<SilhouetteBand> &bands) {
        const double dx = x1 - x0;
        // Upwind-most first: the first band that covers an interval keeps it.
        order.resize(bands.size());
        for(size_t i = 0; i < bands.size(); i++) { order[i] = i; }
        std::sort(order.begin(), order.end(), [&](size_t a, size_t z) {
            const double da = atts[bands[a].poly].depth;
            const double dz = atts[bands[z].poly].depth;
            if(da != dz) { return da > dz; }
            /* Equal depth -- a duplicated part on one mount, mirrored twins sharing a
               station -- has no upwind-most answer, and std::sort is not stable, so without
               a tie-break the winner can change between slabs and between builds: a cd that
               moves with the optimizer is unpinable. One band per polygon per slab, so
               `poly` is a total order here. */
            return bands[a].poly < bands[z].poly;
        });
        ys.clear();
        ys.reserve(bands.size() * 2);
        for(const SilhouetteBand &bd : bands) { ys.push_back(bd.lo); ys.push_back(bd.hi); }
        std::sort(ys.begin(), ys.end());
        size_t n = 0;
        for(size_t i = 0; i < ys.size(); i++) {
            if(n == 0 || ys[i] != ys[n - 1]) { ys[n++] = ys[i]; }
        }
        for(size_t k = 0; k + 1 < n; k++) {
            const double y0 = ys[k], y1 = ys[k + 1];
            if(!(y1 > y0)) { continue; }
            /* The interval's MIDPOINT decides who covers it, for the same reason the slab
               midpoint does: every band endpoint is in `ys`, so a band either spans this
               whole interval or does not overlap it -- and it survives two endpoints that
               differ by a rounding hair (such a strip is worth ~1e-16 m^2 either way). */
            const double ym = 0.5 * (y0 + y1);
            for(size_t oi = 0; oi < order.size(); oi++) {
                const SilhouetteBand &bd = bands[order[oi]];
                if(ym < bd.lo || ym > bd.hi) { continue; }
                const double w = (y1 - y0) * dx;
                const SilhouettePart &pa = atts[bd.poly];
                b.area += w;
                b.cdNum += w * pa.cd;
                b.cdNumSup += w * pa.cdSup;
                b.cpNum += w * pa.cp;
                if(visible) { (*visible)[bd.poly] += w; }
                if(visCd) { (*visCd)[bd.poly] += w * pa.cd; }
                if(visCdSup) { (*visCdSup)[bd.poly] += w * pa.cdSup; }
                break;
            }
        }
    });
    return b;
}

/* The silhouette BILL is a function of the flow DIRECTION only (#945): speed and density
   multiply the force, never its shape, so the union is worth computing once per direction and
   not per substep. Nodes fill lazily on first use; a generation counter invalidates them all.
   A MISS is never wrong but is not free: the substep pays its exact pass PLUS node passes. */
/* A HIT answers the coefficient and the cp too, and those are RATIOS of interpolations:
   wherever the union's area jumps across a cell, the coefficient jumps harder (#473). */
struct SilhouetteMemo {
    // 5 deg nodes over +-75 deg in both angles. kFoldHalf is the atan2 chart's own bound:
    // both angles enter a direction through tan(), whose period folds directions from
    // behind onto this chart (see fold). The cached range stops short of it on purpose --
    // see the note on kHalf.
    static constexpr int kSteps = 31;
    static constexpr double kFoldHalf = std::numbers::pi_v<double> / 2.0;
    // The angles parameterise a direction as tan(alpha), tan(beta), which blows up at 90 deg:
    // cells near the rim span an enormous slice of direction space, and blending across them
    // is ambiguous. This range exists to REFUSE the rim, not to buy resolution -- widening to
    // +-90 keeps the same 5 deg cells and the same error.
    static constexpr double kHalf = 75.0 * std::numbers::pi_v<double> / 180.0;
    static constexpr double kStep = (2.0 * kHalf) / (kSteps - 1);
    static_assert(kHalf <= kFoldHalf, "the chart may not exceed the fold's own chart");

    /* The bill at a node, at full precision: the coefficient and the cp are QUOTIENTS of
       two cached numbers, and a float numerator leaves ~1e-7 on cd/A even where the answer
       is exact by construction. tests/test_aerosweep.cpp pins lastDragCd == 0.35 at 1e-12
       through this table, and float cdNum died that pin (#945). */
    std::vector<double> area;  // [m^2]; node (i, j) at j * kSteps + i
    std::vector<double> cdNum; // SUM visible_i * cd_i at that node
    /* #635: the same bill at the parts' SUPERSONIC cd anchors. The chart is keyed on flow
       DIRECTION and Mach is not a direction -- a table per Mach would refill on every
       substep of an accelerating ship -- so the node keeps one number per ANCHOR SET and
       the caller joins them by regimeMix(mach), linear because partCd's join is linear in
       the anchors and the strip credits are linear in the areas. A part with no authored
       supersonic anchors has cdSup == cd, so the join is the identity for that part. */
    std::vector<double> cdNumSup;
    /* SUM visible_i * cpLocal_i, in the COMPOUND's own axes -- not the node's flow
       plane. Two neighbouring nodes build their plane bases from different reference
       axes once |d.x| crosses 0.9 (flowPlane), so plane coordinates cannot be blended
       across nodes; the compound frame is the one frame every node shares. */
    std::array<std::vector<double>, 3> cpNum;
    std::vector<uint32_t> stamp; // the generation the node was filled at
    uint32_t gen = 0;            // bump to invalidate every node at once
    /* THE PARTITION, per filled node (#1090): which part each strip went to and what it was
       billed at. At every node their sums are exactly that node's area and cdNum, and bilinear
       blending preserves both, so per-part numbers exist on a HIT too -- the force law never
       reads them, the part window's Form row does. Slot order is fixed for a generation. */
    std::vector<std::vector<double>> partVis;
    std::vector<std::vector<double>> partVisCd;
    /* #635: the same credits at the supersonic anchors, so a chart HIT can hand the
       Form row the cd the FORCE is paying rather than the subsonic one. Σ this column
       == cdNumSup at every node, by the same construction as partVisCd == cdNum. */
    std::vector<std::vector<double>> partVisCdSup;
    /* The third column (#947): each part's OWN projected area at that node, not a slice of
       the union -- visible/ownProj is the fraction of a part's shadow the air still reaches.
       The crossflow normal law needs that cancellation tight: an analytic box estimate would
       disagree by the cap term and double-bill every exposed part. */
    /* The fourth, fifth and sixth (#1106): the part's CREDIT times its own projected centroid,
       one column per compound-frame component, so the blend stays linear and SUM_t vis_t x
       cp_t == cpNum exactly at every node. The along-flow component is unrecoverable by a
       projection (#512): this is the centroid in the flow plane, placed on the mount. */
    std::array<std::vector<std::vector<double>>, 3> partCp;
    std::vector<std::vector<double>> partProj;

    void reset() {
        area.assign(kSteps * kSteps, 0.0);
        cdNum.assign(kSteps * kSteps, 0.0);
        cdNumSup.assign(kSteps * kSteps, 0.0);
        for(std::vector<double> &c : cpNum) { c.assign(kSteps * kSteps, 0.0); }
        stamp.assign(kSteps * kSteps, 0u);
        partVis.clear();
        partVisCd.clear();
        partVisCdSup.clear();
        partProj.clear();
        for(std::vector<std::vector<double>> &c : partCp) { c.clear(); }
        gen = 1;                   // 0 means "never filled"
    }
    /* Free the table. A ship that stops having parts stops having a silhouette: a node
       outliving its hull would report an area for a body that is not there. Frees the
       buffer on purpose -- called when a ship is absorbed, and the shell may live on. */
    void clear() {
        std::vector<double>().swap(area);
        std::vector<double>().swap(cdNum);
        std::vector<double>().swap(cdNumSup);
        for(std::vector<double> &c : cpNum) { std::vector<double>().swap(c); }
        std::vector<uint32_t>().swap(stamp);
        std::vector<std::vector<double>>().swap(partVis);
        std::vector<std::vector<double>>().swap(partVisCd);
        std::vector<std::vector<double>>().swap(partVisCdSup);
        std::vector<std::vector<double>>().swap(partProj);
        for(std::vector<std::vector<double>> &c : partCp) {
            std::vector<std::vector<double>>().swap(c);
        }
        gen = 0;
    }
    // Geometry changed: nothing in the table is trustworthy. No allocation here -- a parked
    // or orbital ship that never flies in a direction should not pay for a table it never
    // consults (fillAround allocates on first use).
    void invalidate() {
        gen++;
        if(gen == 0) { gen = 1; }   // skip 0: it means "never filled"
    }
    bool empty() const { return area.empty(); }

    static double alphaAt(int i) { return -kHalf + i * kStep; }
    static double betaAt(int j) { return -kHalf + j * kStep; }

    /* Both angles come from atan2 over the SAME denominator, so a flow from behind lands past
       +-90 in BOTH. They only ever build a direction through tan() (period 180), so wrapping
       each under ITS OWN sign by +-180 names the same flow line -- exactly, not approximately.
       NOT 180 - alpha, which would mirror the ship; the clamps insure hand-fed pairs only. */
    static void fold(double &alpha, double &beta) {
        if(alpha > kFoldHalf) { alpha -= std::numbers::pi; }
        else if(alpha < -kFoldHalf) { alpha += std::numbers::pi; }
        if(beta > kFoldHalf) { beta -= std::numbers::pi; }
        else if(beta < -kFoldHalf) { beta += std::numbers::pi; }
        if(alpha > kFoldHalf) { alpha = kFoldHalf; }
        else if(alpha < -kFoldHalf) { alpha = -kFoldHalf; }
        if(beta > kFoldHalf) { beta = kFoldHalf; }
        else if(beta < -kFoldHalf) { beta = -kFoldHalf; }
    }

    // The cell index whose lower corner is at or below `angle` (angle folded).
    static int cellOf(double angle) {
        int i = (int)std::floor((angle + kHalf) / kStep);
        if(i < 0) { i = 0; }
        if(i > kSteps - 2) { i = kSteps - 2; }
        return i;
    }
    static double weight(double angle, int i0) {
        const double f = (angle + kHalf) / kStep - i0;
        if(f < 0.0) { return 0.0; }
        if(f > 1.0) { return 1.0; }
        return f;
    }
    // Inside the cached range (both angles already folded).
    static bool charted(double alpha, double beta) {
        return std::fabs(alpha) <= kHalf && std::fabs(beta) <= kHalf;
    }

    /* A hit: all four corners of the cell were filled at this generation, so bilinear
       between them -- for every entry of the bill, not just the area. Anything else (no
       table, a NaN angle, a direction outside the cached range, a corner not yet filled)
       is a MISS and leaves `out` alone. `vis`/`visCd`/`visCdSup`/`proj`/`cp`, when given,
       get the BLENDED partition columns under the same per-slot weights (#1090, #947,
       #1106, #635): their sums equal the blended area and cdNum by the same linearity. */
    bool lookup(double alpha, double beta, SilhouetteBill &out,
                std::vector<double> *vis = nullptr,
                std::vector<double> *visCd = nullptr,
                std::vector<double> *proj = nullptr,
                std::vector<glm::dvec3> *cp = nullptr,
                std::vector<double> *visCdSup = nullptr) const {
        if(area.empty() || !std::isfinite(alpha) || !std::isfinite(beta)) { return false; }
        fold(alpha, beta);
        if(!charted(alpha, beta)) { return false; }
        const size_t k00 = (size_t)cellOf(beta) * kSteps + cellOf(alpha);
        if(stamp[k00] != gen || stamp[k00 + 1] != gen
           || stamp[k00 + kSteps] != gen || stamp[k00 + kSteps + 1] != gen) {
            return false;
        }
        const int i0 = cellOf(alpha), j0 = cellOf(beta);
        const double wa = weight(alpha, i0), wb = weight(beta, j0);
        const auto bl = [&](const std::vector<double> &v) {
            const double a00 = v[k00], a10 = v[k00 + 1];
            const double a01 = v[k00 + kSteps], a11 = v[k00 + kSteps + 1];
            return (a00 * (1.0 - wa) + a10 * wa) * (1.0 - wb)
                 + (a01 * (1.0 - wa) + a11 * wa) * wb;
        };
        // The same bilinear weights one slot deep into a per-node partition.
        const auto bl2 = [&](const std::vector<std::vector<double>> &tbl, size_t t) {
            const std::vector<double> &c00 = tbl[k00], &c10 = tbl[k00 + 1];
            const std::vector<double> &c01 = tbl[k00 + kSteps], &c11 = tbl[k00 + kSteps + 1];
            return (c00[t] * (1.0 - wa) + c10[t] * wa) * (1.0 - wb)
                 + (c01[t] * (1.0 - wa) + c11[t] * wa) * wb;
        };
        out.area = bl(area);
        out.cdNum = bl(cdNum);
        out.cdNumSup = bl(cdNumSup);
        out.cpNum = glm::dvec3(bl(cpNum[0]), bl(cpNum[1]), bl(cpNum[2]));
        if(vis != nullptr || visCd != nullptr || proj != nullptr || cp != nullptr
           || visCdSup != nullptr) {
            /* One part, one slot, at all four corners of this generation's cell --
               a size that disagrees is a stale column under a live stamp, i.e. a
               bug, and blending it would invent an area no part ever paid. */
            const size_t n0 = partVis[k00].size();
            assert(n0 == partVis[k00 + 1].size() && n0 == partVis[k00 + kSteps].size()
                   && n0 == partVis[k00 + kSteps + 1].size()
                   && "partition columns must agree across a generation's cell");
            if(vis != nullptr) {
                vis->resize(n0);
                for(size_t t = 0; t < n0; t++) {
                    (*vis)[t] = bl2(partVis, t);
                }
            }
            if(visCd != nullptr) {
                const size_t n1 = partVisCd[k00].size();
                assert(n1 == partVisCd[k00 + 1].size()
                       && n1 == partVisCd[k00 + kSteps].size()
                       && n1 == partVisCd[k00 + kSteps + 1].size()
                       && "credit columns must agree across a generation's cell");
                visCd->resize(n1);
                for(size_t t = 0; t < n1; t++) {
                    (*visCd)[t] = bl2(partVisCd, t);
                }
            }
            if(visCdSup != nullptr) {
                const size_t n1s = partVisCdSup[k00].size();
                assert(n1s == partVisCdSup[k00 + 1].size()
                       && n1s == partVisCdSup[k00 + kSteps].size()
                       && n1s == partVisCdSup[k00 + kSteps + 1].size()
                       && "credit columns must agree across a generation's cell");
                visCdSup->resize(n1s);
                for(size_t t = 0; t < n1s; t++) {
                    (*visCdSup)[t] = bl2(partVisCdSup, t);
                }
            }
            if(proj != nullptr) {
                const size_t n2 = partProj[k00].size();
                assert(n2 == partProj[k00 + 1].size()
                       && n2 == partProj[k00 + kSteps].size()
                       && n2 == partProj[k00 + kSteps + 1].size()
                       && "shadow columns must agree across a generation's cell");
                proj->resize(n2);
                for(size_t t = 0; t < n2; t++) {
                    (*proj)[t] = bl2(partProj, t);
                }
            }
            if(cp != nullptr) {
                const size_t n3 = partCp[0][k00].size();
                for(int c = 0; c < 3; c++) {
                    assert(n3 == partCp[c][k00 + 1].size()
                           && n3 == partCp[c][k00 + kSteps].size()
                           && n3 == partCp[c][k00 + kSteps + 1].size()
                           && "cp product columns must agree across a generation's cell");
                }
                cp->resize(n3);
                for(size_t t = 0; t < n3; t++) {
                    (*cp)[t] = glm::dvec3(bl2(partCp[0], t), bl2(partCp[1], t),
                                          bl2(partCp[2], t));
                }
            }
        }
        return true;
    }
    // The area alone, for callers (and pins) that only care about the shape.
    bool lookup(double alpha, double beta, double &out) const {
        SilhouetteBill b;
        if(!lookup(alpha, beta, b)) { return false; }
        out = b.area;
        return true;
    }

    /* Fill this cell's missing corners, at most `budget` of them -- the caller spreads the cost
       over substeps. `exact` computes the bill AND its partition columns, sizing and filling
       them in its own polys order. Returns how many nodes filled; a direction outside the
       cached range fills nothing, and the caller's exact bill answers it instead. */
    template <class ExactFn>
    int fillAround(double alpha, double beta, int budget, ExactFn exact) {
        if(budget <= 0 || !std::isfinite(alpha) || !std::isfinite(beta)) { return 0; }
        fold(alpha, beta);
        if(!charted(alpha, beta)) { return 0; }
        /* The table appears the first time a ship actually asks for a direction.
           A ship that never flies in one never pays for it (50 kB of scalars each). */
        if(area.empty()) {
            reset();
        }
        if(partVis.size() != area.size()) {
            partVis.assign(area.size(), std::vector<double>());
            partVisCd.assign(area.size(), std::vector<double>());
            partVisCdSup.assign(area.size(), std::vector<double>());
            partProj.assign(area.size(), std::vector<double>());
            for(std::vector<std::vector<double>> &c : partCp) {
                c.assign(area.size(), std::vector<double>());
            }
        }
        const int i0 = cellOf(alpha), j0 = cellOf(beta);
        int filled = 0;
        for(int dj = 0; dj <= 1; dj++) {
            for(int di = 0; di <= 1; di++) {
                if(budget <= 0) { return filled; }
                const int i = i0 + di, j = j0 + dj;
                const size_t k = (size_t)j * kSteps + i;
                if(stamp[k] == gen) { continue; }
                std::vector<double> pv, pcd, ppj, pcdsup;
                std::vector<glm::dvec3> pcp;
                const SilhouetteBill nb = exact(alphaAt(i), betaAt(j), pv, pcd,
                                                ppj, pcp, pcdsup);
                area[k] = nb.area;
                cdNum[k] = nb.cdNum;
                cdNumSup[k] = nb.cdNumSup;
                cpNum[0][k] = nb.cpNum.x;
                cpNum[1][k] = nb.cpNum.y;
                cpNum[2][k] = nb.cpNum.z;
                partVis[k] = std::move(pv);
                partVisCd[k] = std::move(pcd);
                partVisCdSup[k] = std::move(pcdsup);
                partProj[k] = std::move(ppj);
                partCp[0][k].resize(pcp.size());
                partCp[1][k].resize(pcp.size());
                partCp[2][k].resize(pcp.size());
                for(size_t t = 0; t < pcp.size(); t++) {
                    partCp[0][k][t] = pcp[t].x;
                    partCp[1][k][t] = pcp[t].y;
                    partCp[2][k][t] = pcp[t].z;
                }
                stamp[k] = gen;
                filled++;
                budget--;
            }
        }
        return filled;
    }
};

/* The drag that LIFT costs (#462): cd = CL^2 / (pi e AR), AR = span^2 / planform area.
   `span` must be the SPAN, not the thickness -- callers pass PartDef::meshSpanHalf() -- and it
   is the SPAN OF THE LIFTING SYSTEM, not of one panel: AR is the width of the vortex sheet, so
   two co-planar panels bolted together are one wing, not two. */
inline double inducedCd(double cl, double span, double area, double oswald = 0.8) {
    if(!(area > 0.0) || !(span > 0.0) || !(oswald > 0.0)) { return 0.0; }
    const double ar = (span * span) / area;
    if(!(ar > 0.0)) { return 0.0; }
    return (cl * cl) / (std::numbers::pi * oswald * ar);
}

/* ONE LIFTING PANE (#556): a surface's planform, placed in the airframe. The axes are the
   part's span and chord carried into ship frame (PartDef::meshSpanAxis(), localRot[2]),
   `spanHalf`/`chordHalf` off the same mesh box #457/#559 use, and `area` the planform the
   author declared. The lift law's own numbers (cl, stall_angle) stay with the part, because
   two panels of one wing can legitimately differ. */
struct LiftingPane {
    glm::dvec3 spanAxis = glm::dvec3(1.0, 0.0, 0.0);
    glm::dvec3 chordAxis = glm::dvec3(0.0, 0.0, 1.0);
    glm::dvec3 mount = glm::dvec3(0.0);   // ship frame
    double spanHalf = 0.0;
    double chordHalf = 0.0;
    double area = 0.0;
};

/* ONE LIFTING SYSTEM (#556): the wing the panes make together. `span` is the projected
   width of their union along the airframe's lateral axis, `area` the sum of their planforms;
   AR = span^2/area is the number both the lift slope and the induced bill want. `span` is
   the width of the lifting MATERIAL this model knows about -- a gap bridged by a fuselage
   merges the panels into one system but is not counted as span, because the fuselage's own
   share of the planform is not in `area` either: b and S stay self-consistent. */
struct LiftingSystem {
    double span = 0.0;
    double area = 0.0;      // panes' planforms: lift_area OR control_area
    /* The part of `area` that is a LIFTING planform. 0 means the system is only steering
       surfaces -- a freestanding fin -- which is the case that must make its own side force
       from sideslip (#454's other half). A flap sitting on a wing is in a system with
       liftArea > 0: the wing already lifts from that angle, so the flap must not. */
    double liftArea = 0.0;
    double oswald = 0.8;   // the shipped value; per-part e would feed min() here
    int members = 0;
};

/* A lateral band occupied by a NON-LIFTING part -- a fuselage, a tank, a stack -- and
   therefore where a wing panel can continue through structure the catalogue does not model
   as lifting: the fact read at the fuselage's own width instead of authored as a number. */
struct LiftingBridge {
    double lo = 0.0;
    double hi = 0.0;
};

/* GROUP CO-PLANAR PANELS INTO WINGS (#556). Two panes are one wing when, in ship frame, their
   spans run along the LATERAL axis and their chords fore/aft (both within kLiftAlignCos, on the
   PROJECTION, so a dihedral panel still groups and a fin never joins), and their span intervals
   overlap, touch within kLiftTouch or are bridged, with chord intervals that overlap or touch. */
/* Returns one system index per pane, and fills `systems` in the order the systems were first
   met. Runs where the geometry cache is rebuilt, not per substep. */
inline std::vector<int> classifyLiftingSystems(const std::vector<LiftingPane> &panes,
                                               const std::vector<LiftingBridge> &bridges,
                                               const glm::dvec3 &lateral,
                                               const glm::dvec3 &foreAft,
                                               std::vector<LiftingSystem> &systems) {
    /* cos 20 deg. Wide enough for a dihedral panel or a few degrees of sweep,
       narrow enough that a fin (90 deg off) never joins a wing. */
    constexpr double kLiftAlignCos = 0.9396926207859084;
    /* 1 cm: float error in a mount, or the hairline a builder leaves between two panels
       meant to touch. Plus 2% of the panels' own half-extent, which is what a DIHEDRAL break
       costs in projection. So the rule is "touching, within the sagitta of the tilt we
       already allow" -- and a deliberately visible slot still reads as two wings. */
    constexpr double kLiftTouch = 0.01;
    constexpr double kLiftTouchFrac = 0.02;

    const size_t n = panes.size();
    systems.clear();
    std::vector<int> id(n, -1);
    if(n == 0) { return id; }

    std::vector<size_t> parent(n);
    for(size_t i = 0; i < n; i++) { parent[i] = i; }
    const auto find = [&](size_t i) {
        while(parent[i] != i) { i = parent[i] = parent[parent[i]]; }
        return i;
    };
    const auto join = [&](size_t a, size_t b) {
        const size_t ra = find(a), rb = find(b);
        if(ra != rb) { parent[rb] = ra; }
    };
    struct Interval { double lo, hi; };
    /* Both helpers normalise the axis: PartDef rotations are unit by construction,
       but a test (or a future caller) may hand in a scaled direction, and a span is
       a length -- it must not scale with the vector it was measured along. */
    const auto interval = [](const LiftingPane &p, const glm::dvec3 &axis,
                             bool span) {
        const double L = glm::length(axis);
        const glm::dvec3 a = (L > 0.0) ? axis / L : glm::dvec3(0.0);
        const glm::dvec3 dir = span ? p.spanAxis : p.chordAxis;
        const double half = span ? p.spanHalf : p.chordHalf;
        const double c = glm::dot(p.mount, a);
        const double h = std::fabs(glm::dot(dir, a)) * half;
        return Interval{c - h, c + h};
    };
    const auto touches = [](Interval x, Interval y, double hx, double hy) {
        const double gap = kLiftTouch + kLiftTouchFrac * (hx + hy);
        return !(x.hi + gap < y.lo || y.hi + gap < x.lo);
    };
    /* The gap between two intervals (empty when they overlap), and whether some
       non-lifting part spans it. Min/max rather than ordering the pair: a caller
       never promises x is inboard of y. */
    const auto bridged = [&bridges](Interval x, Interval y) {
        const double lo = std::min(x.hi, y.hi);
        const double hi = std::max(x.lo, y.lo);
        if(!(hi > lo)) { return false; }   // no gap to bridge
        for(const LiftingBridge &b : bridges) {
            if(b.lo <= lo + kLiftTouch && b.hi >= hi - kLiftTouch) { return true; }
        }
        return false;
    };
    const auto aligned = [](const glm::dvec3 &v, const glm::dvec3 &axis) {
        const double L = glm::length(v) * glm::length(axis);
        return L > 0.0 && std::fabs(glm::dot(v, axis)) / L >= kLiftAlignCos;
    };

    for(size_t i = 0; i < n; i++) {
        const LiftingPane &a = panes[i];
        /* A pane whose span does not run across the airframe is not part of any wing -- a
           vertical fin, a canard mounted on its edge. It is still its own system (the
           induced bill has to charge it), it just never merges. */
        const bool aLateral = aligned(a.spanAxis, lateral) && aligned(a.chordAxis, foreAft);
        for(size_t j = i + 1; j < n; j++) {
            const LiftingPane &b = panes[j];
            const bool bLateral = aligned(b.spanAxis, lateral) && aligned(b.chordAxis, foreAft);
            if(!aLateral || !bLateral) { continue; }
            const Interval spanA = interval(a, lateral, true);
            const Interval spanB = interval(b, lateral, true);
            if(!touches(spanA, spanB, a.spanHalf, b.spanHalf)
               && !bridged(spanA, spanB)) {
                continue;
            }
            if(!touches(interval(a, foreAft, false), interval(b, foreAft, false),
                        a.chordHalf, b.chordHalf)) {
                continue;
            }
            join(i, j);
        }
    }

    /* Aggregate each root: area sum, and the span as the UNION of the projected intervals,
       so a hairline gap inside a merged wing is not counted as lift. The projection axis is
       the SYSTEM's: the airframe's lateral axis for a wing, and the panel's OWN span axis for
       anything that never merges -- a vertical fin's lateral projection is zero and would
       wrongly cancel its induced drag. */
    std::vector<size_t> rootToSystem(n, SIZE_MAX);
    std::vector<glm::dvec3> sysAxis;
    for(size_t i = 0; i < n; i++) {
        const size_t r = find(i);
        if(rootToSystem[r] == SIZE_MAX) {
            rootToSystem[r] = systems.size();
            systems.push_back(LiftingSystem{});
            const bool isLateral = aligned(panes[i].spanAxis, lateral) &&
                                   aligned(panes[i].chordAxis, foreAft);
            sysAxis.push_back(isLateral ? lateral : panes[i].spanAxis);
        }
        const int s = (int)rootToSystem[r];
        id[i] = s;
        systems[s].area += panes[i].area;
        systems[s].members++;
    }
    std::vector<std::vector<Interval>> spans(systems.size());
    for(size_t i = 0; i < n; i++) {
        spans[(size_t)id[i]].push_back(interval(panes[i], sysAxis[(size_t)id[i]], true));
    }
    for(size_t s = 0; s < spans.size(); s++) {
        std::vector<Interval> &v = spans[s];
        std::sort(v.begin(), v.end(),
                  [](Interval x, Interval y) { return x.lo < y.lo; });
        double total = 0.0;
        double lo = 0.0, hi = 0.0;
        bool open = false;
        for(Interval iv : v) {
            if(!open) { lo = iv.lo; hi = iv.hi; open = true; continue; }
            if(iv.lo <= hi) {
                hi = std::max(hi, iv.hi);
            } else {
                total += hi - lo;
                lo = iv.lo;
                hi = iv.hi;
            }
        }
        if(open) { total += hi - lo; }
        systems[s].span = total;
    }
    return id;
}

/* Which parts the hull's silhouette union may charge for the air it stops: a part declaring an
   aerodynamic AREA is a SURFACE, never body, and pays its own bill at its own place -- BODY pays
   partCd on its MESH projected against the flow, SURFACE its declared PLANFORM times its own
   shape drag. One or the other, never both; #551 wants THAT split gone, not this one. */
inline bool isAeroSurface(double liftArea, double controlArea) {
    return liftArea > 0.0 || controlArea > 0.0;
}

/* The per-part DRAG COEFFICIENT as the part faces the flow: a blend of the three
   declared anchors (nose / side / base) by c = cos(nose axis, flow):
     cd(c) = drag_side·(1−c²) + drag_forward·(max(c,0)²) + drag_backward·(max(−c,0)²)
   Convex blend: hits each anchor exactly, stays within the part's min..max cd. */
inline double partCd(double cdForward, double cdSide, double cdBackward,
                     double cosAxisFlow) {
    double c = cosAxisFlow;
    if(c > 1.0) { c = 1.0; }
    else if(c < -1.0) { c = -1.0; }
    const double c2 = c * c;
    const double cw = (c > 0.0) ? c2 : 0.0;   // forward weight (nose-in)
    const double bw = (c < 0.0) ? c2 : 0.0;   // backward weight (base-in)
    return cdSide * (1.0 - c2) + cdForward * cw + cdBackward * bw;
}

/* A BODY's cd at one regime: the orientation blend run on each regime's anchors, joined by
   regimeMix. LINEAR in the anchors, so the silhouette cache can keep two numbers per node and
   blend them here -- its chart is keyed on flow DIRECTION, and Mach is not a direction.
   NO LIVE CALLER: the force path joins the BILLS with mixAnchor; keep the two in step. */
inline double partCd(double cdForward, double cdSide, double cdBackward,
                     double cdFwdSup, double cdSideSup, double cdBackSup,
                     double cosAxisFlow, double mix) {
    const double sub = partCd(cdForward, cdSide, cdBackward, cosAxisFlow);
    if(!(mix > 0.0)) { return sub; }
    const double sup = partCd(cdFwdSup, cdSideSup, cdBackSup, cosAxisFlow);
    // Weights, not `sub + (sup - sub) * mix`, for the reason liftSlopeMach gives
    // above: a non-finite anchor answers NaN out of inf - inf where this stays inf.
    return (mix >= 1.0) ? sup : sub * (1.0 - mix) + sup * mix;
}

/* One ANCHOR (not a whole orientation blend) across the same join. #947's crossflow bills
   the broadside anchor directly -- it has no cos(axis,flow) to blend by, the sin already
   lives in sideStripCdA. The guards at the ends keep a non-finite anchor out of a
   0-weight multiplication. */
inline double mixAnchor(double mix, double sub, double sup) {
    if(!(mix > 0.0)) { return sub; }
    if(mix >= 1.0) { return sup; }
    return sub * (1.0 - mix) + sup * mix;
}

/* #947: the part's SIDE-STRIP area, 4 hz (hy |d.x| + hx |d.y|) -- the lateral face pairs only,
   WITHOUT the axial caps, the flow direction read in the part's own axes. The sin kernel is IN
   the geometry, so a law reading this must not multiply another sin(alpha). Known cost, filed:
   a round body's bounding square over-bills when the flow cuts the section diagonally. */
inline double sideStripCdA(double hx, double hy, double hz, const glm::dvec3 &dhatPart) {
    /* The siblings refuse inputs that are not geometry; this one took the extents on
       faith (#1410). A negative extent is a code bug (the catalog refuses one); a zero
       extent is a flat panel that still bills its faces, so zero is not refused. */
    assert(hx >= 0.0 && hy >= 0.0 && hz >= 0.0);
    return 4.0 * hz * (hy * std::fabs(dhatPart.x) + hx * std::fabs(dhatPart.y));
}

/* #1097: the BODY LIFT kernel per unit q and drag_cd, on the part's own upwind silhouette:
   cl x visible x cos(a), `visible` the silhouette partition's exposed area, cos(a) = axisW .
   uhat with uhat the part's LOCAL velocity. The push is ⊥ FLOW toward the leeward side the
   axis tilts away from, and invariant to the axis's orientation -- only cl's sign picks it. */
/* Unlike #947's crossflow (⊥ AXIS): the two gate on complementary fractions of one polygon but
   bill different areas, so a half-shielded opted-in part takes both. Not a surface law -- it
   never enters Induced or the surface power sum; its SLOPE joins CLa/SM, its FORCE never joins
   the surface lift systems. */
inline double bodyLiftCdA(double cl, double cosA, double visible) {
    return cl * cosA * visible;
}

/* The body-lift FORCE VECTOR per unit q (#1106): â x (drag_cd x bodyLiftCdA), the one
   spelling of the direction half of the law. Production multiplies this by the part's own q;
   the stability fold finite-differences THIS against a tilted flow, so the slope can never
   drift from the force. `bcda` and `sinA` come out beside it because the log's BodyCdA=
   column bills bcda x sinA and re-deriving either would be a second spelling. */
struct BodyLiftF {
    glm::dvec3 fperq = glm::dvec3(0.0);  // force per unit q, along â
    double bcda = 0.0;                   // drag_cd x bodyLiftCdA (the sin NOT in it)
    double sinA = 0.0;                   // |â|
};
inline BodyLiftF bodyLiftForce(double cl, double visible, double drag_cd,
                               const glm::dvec3 &axisW, const glm::dvec3 &uhat) {
    const double cosA = glm::dot(axisW, uhat);
    BodyLiftF bl;
    bl.bcda = drag_cd * bodyLiftCdA(cl, cosA, visible);
    const glm::dvec3 ahat = axisW - uhat * cosA;
    bl.sinA = glm::length(ahat);
    bl.fperq = ahat * bl.bcda;
    return bl;
}

/* #1106: d(body-lift force)/d(hull alpha) per unit q -- ask the law, don't derive it: rotating
   the FLOW by +/- eps/2 about the ship's lateral axis is the alpha change a hull pitches
   through, the part's axis stays put, eps the same 1e-3 rad as the surfaces'. */
/* Two first-order terms are deliberately FROZEN, neither small in general: d(visible)/d(alpha)
   -- answering it needs a full projection per part at both tilted flows, and re-blending the
   memo at a tilted alpha would let the derivative depend on which chart cells are filled, which
   #1090 forbids -- and d(cp)/d(alpha) x F. The fold is FROZEN geometry's slope, not exact. */
inline glm::dvec3 bodyLiftSlopePerQ(double cl, double visible, double drag_cd,
                                    const glm::dvec3 &axisW, const glm::dvec3 &uhat,
                                    const glm::dvec3 &latAxis, double eps = 1e-3) {
    const glm::dvec3 uHi = glm::angleAxis(eps * 0.5, latAxis) * uhat;
    const glm::dvec3 uLo = glm::angleAxis(-eps * 0.5, latAxis) * uhat;
    return (bodyLiftForce(cl, visible, drag_cd, axisW, uHi).fperq
          - bodyLiftForce(cl, visible, drag_cd, axisW, uLo).fperq) / eps;
}

/* The shape drag of one SURFACE part (#455, split by #559): three areas -- chordwise the
   section's PROFILE cd on the planform (partCd's nose/base convention), out of plane the
   planform as a flat plate, spanwise the plate's EDGE. The weights are squared cosines against
   chord, normal and span, so they sum to 1: no share of the flow is charged twice or missed. */
inline double surfaceFormCdA(double planform, double edgeArea,
                             double cdForward, double cdSide, double cdBackward,
                             double cosChordFlow, double cosNormalFlow) {
    if(!(planform > 0.0)) { return 0.0; }
    double c = cosChordFlow;
    double n = cosNormalFlow;
    if(c > 1.0) { c = 1.0; } else if(c < -1.0) { c = -1.0; }
    if(n > 1.0) { n = 1.0; } else if(n < -1.0) { n = -1.0; }
    const double c2 = c * c;
    const double n2 = n * n;
    double s2 = 1.0 - c2 - n2;              // the spanwise share, by the identity
    if(!(s2 > 0.0)) { s2 = 0.0; }
    const double wf = (c > 0.0) ? c2 : 0.0;
    const double wb = (c < 0.0) ? c2 : 0.0;
    const double edge = (edgeArea > 0.0) ? edgeArea : 0.0;
    return planform * (cdForward * wf + cdBackward * wb + cdSide * n2)
         + edge * cdSide * s2;
}

/* The force on one DEFLECTED control surface: the lift law with the DEFLECTION in place of
   alpha, through the same liftCurve. `cl` is the slope at the flow's MACH; the steering moment
   is NOT here (it comes from applying this force AT the surface). `stallAngle` has no default,
   so no new call site can ask for the un-stalled law by omission. */
/* Peak authority is at stall_angle and the force is GONE by twice that, so the loader refuses a
   travel stop at or past 2x the stall angle -- past the zero the last of the stick's throw pulls
   the wrong way. A stall_angle ABOVE the stop is legal and leaves the surface linear over its
   travel, and that is the case no loader check can catch. */
inline glm::dvec3 controlForce(double q, double S, double cl, double delta,
                               const glm::dvec3 &dir, double stallAngle) {
    if(q <= 0.0 || S <= 0.0 || cl <= 0.0 || delta == 0.0) { return glm::dvec3(0.0); }
    return dir * (q * S * liftCurve(cl, delta, stallAngle));
}

/* The control-surface DEFLECTION EFFECTIVENESS: the part's dedicated cl_control
   if set (>0), else its lift-curve slope cl. */
inline double controlCl(double cl, double clControl) {
    return (clControl > 0.0) ? clControl : cl;
}

/* The CONTROL COMMAND (#492): travel in units of FULL travel (-1..+1) for a stick plus a
   standing trim, clamped to +-1 -- a surface cannot travel past its own stop. Trim joins the
   COMMAND, not the mount, so controlDeflectionSign's per-instance sign makes one number work
   for a mirrored pair or a canard. Zero command is exactly zero: the caller skips on that. */
inline double controlCommandFrac(double stick, double trimFrac) {
    const double c = stick + trimFrac;
    return (c > 1.0) ? 1.0 : (c < -1.0) ? -1.0 : c;
}

/* The jet INTAKE GATE: the [0,1] share of rated airflow at this ABSOLUTE density, measured
   against the machine's rating condition (kAirSeaLevelDensity), NOT the body's own sea level.
   Denser clamps at 1; NaN, zero or negative fails CLOSED. The oxidizer share is NOT here --
   composition bounds the burn in kg/s, and a fuel pump is not limited by air. */
inline double jetIntakeGate(double rho) {
    if(!(rho > 0.0)) { return 0.0; }            // NaN or vacuum fails closed
    return (rho >= kAirSeaLevelDensity) ? 1.0 : rho / kAirSeaLevelDensity;
}

/* The air a duct this size actually moves [kg/s]. An ideal actuator disc sits in a stream
   passing it at the AVERAGE of the flight speed and the wake speed behind it (momentum
   theory: v_at_disc = (v + w)/2), and that one factor is what makes the mass flow, the
   momentum it carries and the kinetic energy handed to it close on each other EXACTLY. */
inline double jetAirRate(double v, double w, double rho, double A) {
    if(!(rho > 0.0) || !(A > 0.0)) { return 0.0; }
    const double lo = (v > 0.0) ? v : 0.0;
    const double hi = (w > lo) ? w : lo;
    return 0.5 * rho * A * (lo + hi);
}

/* The momentum that stream carries [N]: mdot (w - v), i.e. 1/2 rho A (w^2 - v^2). This is
   the engine's WHOLE push -- there is no second, unflowed force in the law (#1233). It also
   says what an authored nozzle means: thrust falls to zero as v approaches w, and an exhaust
   slower than the hull cannot push at all. */
inline double jetStreamThrust(double v, double w, double rho, double A) {
    if(!(rho > 0.0) || !(A > 0.0)) { return 0.0; }
    const double lo = (v > 0.0) ? v : 0.0;
    const double hi = (w > lo) ? w : lo;
    return 0.5 * rho * A * (hi * hi - lo * lo);
}

/* What that push costs [W]: thrust times the air's speed AT THE DISC, which is the same
   money as the stream's kinetic-energy rate -- T(v+w)/2 = 1/4 rho A (w-v)(w+v)^2. Read
   backwards it is the burn, and it is why a jet drinks at speed: every newton costs
   (v+w)/2 joules. */
inline double jetStreamPower(double T, double v, double w) {
    const double lo = (v > 0.0) ? v : 0.0;
    return T * 0.5 * (lo + ((w > lo) ? w : lo));
}

/* The wake speed a POWER ceiling affords: 1/4 rho A (w - v)(w + v)^2 = P, i.e. u^3 - 2 v u^2 -
   4P/(rho A) = 0 in u = w + v, monotone above u = 2v. Seeded at the v = 0 root so Newton comes
   down onto it rather than overshooting into the u < 2v branch, where the equation lies. */
inline double powerWakeSpeed(double v, double rho, double A, double P) {
    const double lo = (v > 0.0) ? v : 0.0;
    // A NaN or endless P is broken part data, not a sky. Fail CLOSED here rather than let Newton
    // return NaN and have every `ceiling < w` comparison treat it as "not binding": that is a
    // ceiling -- and an engine -- that silently disappears.
    if(!(P > 0.0) || !std::isfinite(P)) { return lo; }
    if(!(rho > 0.0) || !(A > 0.0)) { return lo; }
    const double k = 4.0 * P / (rho * A);
    double u = 2.0 * lo + std::cbrt(k);
    for(int i = 0; i < 24; i++) {
        const double f = u * u * u - 2.0 * lo * u * u - k;
        const double df = 3.0 * u * u - 4.0 * lo * u;
        if(!(df > 0.0)) { break; }                  // at the floor already: no flow to give
        double next = u - f / df;
        if(next < 2.0 * lo) { next = 2.0 * lo; }
        if(std::fabs(next - u) <= 1e-12 * u) { u = next; break; }
        u = next;
    }
    return u - lo;
}

/* The wake speed the FUEL LINE affords: the same cubic priced in watts, the burner's Q * pump.
   Named separately because the jet's ceiling list reads in fuel, not in power (#1206). */
inline double jetPumpWakeSpeed(double v, double rho, double A, double pump) {
    return powerWakeSpeed(v, rho, A, kJetFuelHeatPerKg * pump);
}

/* The wake speed the air's own CHEMISTRY affords. When the oxidizer binds, the mass flow
   cancels out of the energy balance and what is left closes in one line: setting the burn
   the air can support (mdot * share / 3.48 kg of fuel per kg of air) equal to the burn the
   stream costs (T(v+w)/(2Q)), then dividing by mdot, leaves
       w = sqrt(v^2 + 2 Q * oxidizer_share / kStoichO2PerKgJetfuel)
   A sky with no oxidizer (share 0) is a hole in the hull at any speed. */
inline double jetChemistryWakeSpeed(double v, double oxidizer_share) {
    const double lo = (v > 0.0) ? v : 0.0;
    if(!(oxidizer_share > 0.0)) { return lo; }
    return std::sqrt(lo * lo + 2.0 * kJetFuelHeatPerKg * oxidizer_share /
                     kStoichO2PerKgJetfuel);
}

/* The most the burner can burn [kg/s]: what the pump offers, capped by the oxidizer in the
   air the engine is swallowing -- air * oxidizer_share / kStoichO2PerKgJetfuel. So an engine
   in a thin oxidizing sky RUNS, at a fraction of its pump, because of the chemistry rather
   than a factor in [0,1]; a sky with no oxidizer gets nothing. oxidizer_share comes off the
   body's authored composition (atmo.h:resolveMix). Fails CLOSED on a NaN or non-positive
   share, air rate or pump. */
inline double jetBurnCap(double airRate, double oxidizer_share, double pumpRate) {
    if(!(airRate > 0.0) || !(pumpRate > 0.0) || !(oxidizer_share > 0.0)) { return 0.0; }
    const double stoich = airRate * oxidizer_share / kStoichO2PerKgJetfuel;
    return (pumpRate < stoich) ? pumpRate : stoich;
}

/* What one air-breathing engine does this instant -- thrust, fuel and wake speed in ONE call.
   Push and drain travel together: any drift between them is a free engine (#1206). ONE stream
   at ONE wake speed w, the SMALLEST of four ceilings wins -- nozzle v_e, the machine's
   jet_fan_thrust, the sky's oxidizer, the fuel line's pump -- and the burn is then T (v+w)/(2 Q). */
/* Past v = v_e the engine makes nothing, so an air-breathing route to orbit needs v_e authored
   past the speed it is flown at. Deliberately left out, each an open ticket rather than a
   silence here: the burnt mass inside mdot, the inlet's thermal choke and spillage (#1207), and
   the reverse case as drag -- past v_e it should brake the hull, today it just stops pushing. */

/* WHICH CEILING WON. The four ceilings above answer "how fast does the stream leave"; this
   answers the player's question instead -- why is this engine making what it is making,
   which #1207 asked for as a readout. One assignment per ceiling, and no force changes. */
enum JetBound : unsigned char {
    kJetBoundUnasked = 0,  // no drain tick has reached this engine since it spawned
    kJetBoundNoAir,        // no air, no duct or no nozzle: nothing can flow through
    kJetBoundCaught,       // the hull is at or past exhaust_velocity (see below)
    kJetBoundNozzle,       // exhaust_velocity binds
    kJetBoundMachine,      // jet_fan_thrust, gated by the intake density
    kJetBoundSky,          // the air's oxidizer
    kJetBoundFuelLine,     // propellant_rate
};
inline const char *jetBoundName(int b) {
    switch(b) {
        case kJetBoundNoAir:     return "no air";
        case kJetBoundCaught:    return "hull past the nozzle";
        case kJetBoundNozzle:    return "nozzle";
        case kJetBoundMachine:   return "fan";
        case kJetBoundSky:       return "air's oxidizer";
        case kJetBoundFuelLine:  return "fuel line";
        default:                 return "-";
    }
}
struct JetS {
    double thrust = 0.0;   // [N] along the mount
    double burn = 0.0;     // [kg/s] of jetfuel spent this instant
    double wake = 0.0;     // [m/s] the stream leaves at; 0 when nothing flows
    double air = 0.0;      // [kg/s] of air the duct moves; 0 when nothing flows
    unsigned char bound = kJetBoundUnasked;   // JetBound: which ceiling answered
};
inline JetS jetEngine(double v, double rho, double oxidizer_share,
                      double T_fan, double pump, double v_e, double A) {
    JetS s;
    const double d = jetIntakeGate(rho);
    if(d <= 0.0 || !(A > 0.0) || !(v_e > 0.0) || !std::isfinite(rho)) {
        s.bound = kJetBoundNoAir;
        return s;                                    // no air, no duct, no nozzle
    }
    const double speed = (v < 0.0) ? 0.0 : v;
    if(speed >= v_e) {
        s.bound = kJetBoundCaught;
        s.wake = speed;                              // the stream is not moving relative
        s.air = rho * A * speed;                     // to the hull: the mouth is a hole
        return s;                                    // in the hull, and the law stops here
    }
    double w = v_e;                                            // 1. the nozzle's promise
    unsigned char bound = kJetBoundNozzle;
    const double fanW = std::sqrt(speed * speed + 2.0 * T_fan * d / (rho * A));
    if(fanW < w) { w = fanW; bound = kJetBoundMachine; }       // 2. the machine's own limit
    const double chemW = jetChemistryWakeSpeed(speed, oxidizer_share);
    if(chemW < w) { w = chemW; bound = kJetBoundSky; }         // 3. the sky's chemistry
    const double pumpW = jetPumpWakeSpeed(speed, rho, A, pump);
    if(pumpW < w) { w = pumpW; bound = kJetBoundFuelLine; }    // 4. the fuel line
    const double T = jetStreamThrust(speed, w, rho, A);
    s.wake = w;
    s.air = jetAirRate(speed, w, rho, A);
    s.bound = bound;
    s.thrust = (T > 0.0) ? T : 0.0;      // NaN from a broken ceiling fails closed, not through
    s.burn = jetStreamPower(s.thrust, speed, w) / kJetFuelHeatPerKg;
    return s;
}
inline double jetThrust(double v, double rho, double oxidizer_share,
                        double T_fan, double m_f, double v_e, double A) {
    return jetEngine(v, rho, oxidizer_share, T_fan, m_f, v_e, A).thrust;
}

/* The same engine under the same air, asked through the profile (#637): the oxidizer
   share comes from the profile the density came from, so thrust and fuel flow cannot be
   metered against two different worlds. */
inline JetS jetEngine(double v, double rho, const DragAtmosphere &a,
                      double T_fan, double pump, double v_e, double A) {
    return jetEngine(v, rho, a.oxidizer_share, T_fan, pump, v_e, A);
}
inline double jetThrust(double v, double rho, const DragAtmosphere &a,
                        double T_fan, double m_f, double v_e, double A) {
    return jetEngine(v, rho, a, T_fan, m_f, v_e, A).thrust;
}

/* A PROPELLER is the jet's stream with the fire taken out (#1605): T = 1/2 rho A (w^2 - v^2) off a
   disc of area A, and the shaft paying the stream's kinetic-energy rate T (v+w)/2. Neither ceiling
   asks what the air is MADE of -- a sky with no oxidizer is a hole in a jet, a runway for this. */
enum PropellerBound : unsigned char {
    kPropBoundUnasked = 0,   // no drain tick has reached this part since it spawned
    kPropBoundNoAir,         // no air or no disc: nothing can flow through
    kPropBoundMachine,       // the authored static thrust, gated by the air's density
    kPropBoundShaft,         // the watts the shaft can turn
};
inline const char *propellerBoundName(int b) {
    switch(b) {
        case kPropBoundNoAir:   return "no air";
        case kPropBoundMachine: return "blades";
        case kPropBoundShaft:   return "shaft power";
        default:                return "-";
    }
}
struct PropellerS {
    double thrust = 0.0;   // [N] along the mount
    double wake = 0.0;     // [m/s] the stream leaves at; 0 when nothing flows
    double air = 0.0;      // [kg/s] of air the disc moves
    double watts = 0.0;    // [W] the shaft spends; 0 when nothing flows
    unsigned char bound = kPropBoundUnasked;
};
/* T_rated is the static thrust the blades put up in RATED air (kAirSeaLevelDensity, the same
   rating condition an intake gate uses); P_shaft the watts the motor can turn. The machine ceiling
   is the same fan gate the jet uses, so a part's two numbers cannot drift apart by construction. */
inline PropellerS propeller(double v, double rho, double T_rated, double P_shaft, double A) {
    PropellerS s;
    const double d = jetIntakeGate(rho);
    if(d <= 0.0 || !(A > 0.0) || !std::isfinite(rho)) { s.bound = kPropBoundNoAir; return s; }
    const double speed = (v < 0.0) ? 0.0 : v;
    // The rating seeds the wake, so a negative or NaN one (a throttle, a damage multiplier) would
    // make w NaN and NO ceiling could rescue it: NaN < w is false. A jet cannot fail this way --
    // its seed is the loader-validated exhaust_velocity.
    const double rated = (T_rated > 0.0) ? T_rated : 0.0;
    double w = std::sqrt(speed * speed + 2.0 * rated * d / (rho * A));
    unsigned char bound = kPropBoundMachine;
    const double shaftW = powerWakeSpeed(speed, rho, A, P_shaft);
    if(shaftW < w) { w = shaftW; bound = kPropBoundShaft; }
    const double T = jetStreamThrust(speed, w, rho, A);
    s.wake = w;
    s.air = jetAirRate(speed, w, rho, A);
    s.thrust = (T > 0.0) ? T : 0.0;      // NaN from a broken ceiling fails closed, not through
    s.watts = jetStreamPower(s.thrust, speed, w);
    s.bound = bound;
    return s;
}
inline double propellerThrust(double v, double rho, double T_rated, double P_shaft, double A) {
    return propeller(v, rho, T_rated, P_shaft, A).thrust;
}

/* THE DRAWN DISC (#1619). PropellerS has no tachometer -- an rpm would need a blade pitch the
   momentum model does not carry -- so this is the painter's cue that the shaft is loaded.
   Vehicle::Draw integrates the angle from it; no force, hull or save anywhere reads it. */
namespace propspin {
/* Under the strobe floor on purpose: a 2-blade disc repeats every half turn, so a 60 Hz frame
   aliases anything past 15 rev/s into a disc that looks like it runs backwards. */
constexpr double kFullRevPerSec = 8.0;    // 48 deg of travel a frame reads as a fast turn
constexpr double kStrobeRevPerSec = 15.0;
constexpr double kSpoolTau = 0.4;         // [s] of blade inertia: coast to a stop, don't snap
static_assert(kFullRevPerSec < kStrobeRevPerSec, "a drawn disc must not strobe");
/* The most a single painted frame may turn the mesh: what the floor above allows a 60 Hz
   frame, which is half the 2-blade pattern. frameDt is wall clock, so boot, a stall or a
   slow machine can hand over seconds -- and past this bound the pattern aliases anyway. */
constexpr double kMaxStepRad = kStrobeRevPerSec * 2.0 * 3.14159265358979323846 / 60.0;

// watts over the shaft rating, clamped. Negated compares so a NaN reads as "no demand".
inline double demandFrac(double watts, double shaft_rating) {
    if(!(shaft_rating > 0.0) || !(watts > 0.0)) { return 0.0; }
    const double d = watts / shaft_rating;
    return (d < 1.0) ? d : 1.0;
}
/* First-order approach to the target rate: lands on it, and no dt overshoots -- a cue the
   player reads as inertia must not flicker past the demand that set it. */
inline double rateTo(double now, double target, double dt) {
    if(!(dt > 0.0)) { return now; }
    return now + (target - now) * (1.0 - std::exp(-dt / kSpoolTau));
}
}

/* Deflection SIGN for a surface at `ri` (rel. to COM): torque is ri x F, so a tail and a canard
   need OPPOSITE deflections for the same torque; `targetSign` is the wheel's sign for a positive
   stick (pitch/yaw -1, roll +1). Takes the MOUNT, never the live flow (#495) -- handed liftDir
   the leverage flips mid-flight. Requires a proper rotation; a reflected mount inverts it. */
inline double controlRigLever(const glm::dvec3 &ri, const glm::dmat3 &mount,
                              const glm::dvec3 &aboutAxis) {
    return glm::dot(glm::cross(ri, mount[1]), aboutAxis);
}

inline double controlDeflectionSign(double rigLever, double targetSign = -1.0) {
    return (rigLever >= 0.0) ? targetSign : -targetSign;
}

/* HOW FAR A COMMAND TAKES one surface, in rad, and whether at all: `cmdFrac` is the signed
   command fraction (stick + trim, clamped +-1), `maxDefl` the travel stop. An unusable flow
   frame (pa.valid) asks for NO travel -- there is no force to point. */
/* A ZERO-ALPHA push line through the pivot (lever ~0) also asks for NO travel: the rig cannot
   say which way it would push, so the airframe would pay a moment of an unasked-for sign, and
   such a surface bills no control force and no induced bill. The cutoff |lever|^2 <=
   1e-12*|ri|^2 is SCALED on the mount distance, never an absolute floor. */
inline double controlDeflection(const PartAero &pa, const glm::dvec3 &ri,
                                const glm::dmat3 &mount, const glm::dvec3 &aboutAxis,
                                double targetSign, double cmdFrac, double maxDefl) {
    if(!pa.valid) { return 0.0; }
    const double lever = controlRigLever(ri, mount, aboutAxis);
    /* Negated so a NaN fails CLOSED: `lever*lever <= k` is false when lever or ri is
       NaN, which would hand full travel to a rig whose geometry is garbage. The
       squared form keeps the sqrt off the hot path, and ri == 0 (a steering part on
       the COM) lands on the degenerate side either way, which is the answer we want. */
    if(!(lever * lever > 1e-12 * glm::dot(ri, ri))) { return 0.0; }
    return controlDeflectionSign(lever, targetSign) * cmdFrac * maxDefl;
}

/* #1219: a hinge has a TRAVEL TIME -- where the surface IS, not where controlDeflection wants
   it. The step is clamped to the remaining distance, so arrival is exact and never overshoots.
   `rate <= 0` (an authored hinge that cannot move) and `h <= 0` (a degenerate substep) hold the
   position: guards, since the loader refuses a control surface with no rate. */
inline double hingeSlew(double current, double target, double rate, double h) {
    if(!(h > 0.0) || !(rate > 0.0)) { return current; }
    const double step = rate * h;
    const double d = target - current;
    if(d > step) { return current + step; }
    if(d < -step) { return current - step; }
    return target;
}

/* #426: the surface as an ACTUATOR ROW (actuators.h): the torque one radian of COMMAND buys,
   N m/rad, = ri x pushDir * q * S * cl. Same SIGN and same degeneracy test as controlDeflection
   -- on the lever PROJECTED on aboutAxis, not the raw cross -- so an uncommandable rig buys no
   authority; and a zero row keeps actuators.h's share division finite. */
/* The caller does the flow-seeing (q > 0, --drag-cd): built from the mount alone this cannot see
   partAero's frame. Two budget-not-delivery simplifications: LINEAR cl, and the COM's q rather
   than the surface's local flow. The row is the raw cross product, not projected -- only the
   SENSE is the authored axis's, so a plate at 45 deg clock levers pitch and yaw at once. */
inline glm::dvec3 surfaceTorquePerRadian(double q, double S, double cl,
                                         const glm::dvec3 &ri,
                                         const glm::dvec3 &pushDir,
                                         const glm::dvec3 &aboutAxis,
                                         double targetSign = -1.0) {
    if(q <= 0.0 || S <= 0.0 || cl <= 0.0) { return glm::dvec3(0.0); }
    const double lever = glm::dot(glm::cross(ri, pushDir), aboutAxis);
    if(!(lever * lever > 1e-12 * glm::dot(ri, ri))) { return glm::dvec3(0.0); }
    return controlDeflectionSign(lever, targetSign) * glm::cross(ri, pushDir)
         * (q * S * cl);
}

/* Which ship axis a control-surface readout is quoted against (#495): both answers are how the
   part is bolted on, so they are asked in the BODY frame and are per-part constants -- in the
   world frame they would flip with attitude. Tie-break goes to UP; rigSign (the mount's push
   along that axis) is used ONLY where the wind offers no sign at all. */
struct SurfaceReadout {
    bool axisUp;        // quote against the ship's up (true) or its right (false)
    double rigSign;     // the mount's own push along that axis (a build fact)
};

inline SurfaceReadout surfaceReadoutFrame(const glm::dvec3 &rigPush,
                                          const glm::dvec3 &bodyUp,
                                          const glm::dvec3 &bodyRight) {
    const double du = glm::dot(rigPush, bodyUp), dr = glm::dot(rigPush, bodyRight);
    const bool axisUp = std::fabs(du) >= std::fabs(dr);
    return { axisUp, axisUp ? du : dr };
}

/* #485: a surface's alpha (deg) signed into SHIP terms for a READOUT -- display arithmetic only.
   WHICH AXIS is the MOUNT's (surfaceReadoutFrame); WHICH WAY ALONG it is the WIND's, from the
   surface's own live force -- sign it off the rig and it disagrees with the force the law bills.
   A mirrored fin pair reads alike either way: its alpha and its liftDir flip together. */
inline double surfaceAlphaDegForReadout(const PartAero &pa, const SurfaceReadout &rf,
                                        const glm::dvec3 &up, const glm::dvec3 &right) {
    /* No precondition, and deliberately so: the flight-pass callers stamp Part::aeroAngleValid
       from the SAME pa.valid, so what this answers for a refused frame is discarded, not
       displayed. It cannot tell that frame from a fin that genuinely sits at zero -- both
       answer 0 -- which is why the refusal is the flag and never a sentinel in the number
       (#732). */
    const double along = glm::dot(pa.liftDir, rf.axisUp ? up : right);
    /* along == 0: the live force has no component along the quoted axis, so the wind offers no
       sign -- fall back to the rig's own (rigSign, alpha), which keeps a mirrored pair agreeing.
       Returning 0.0 would invent an angle. Not controlDeflection's gate: that is a build-fact
       lever about the pivot and never fires on a v-tail half. */
    if(along == 0.0) { return (rf.rigSign >= 0.0 ? 1.0 : -1.0) * glm::degrees(pa.alpha); }
    return (along > 0.0 ? 1.0 : -1.0) * glm::degrees(pa.alpha);
}

/* One formatter per #1058 for the four incidence readouts (#732): a plate broadside to the flow
   has NO incidence, so the answer is a dash -- surfaceAlphaDegForReadout() still answers a bare
   0.0 for that frame -- and a non-finite number is not an angle either. The printer, not the
   parser, is where garbage stops. (Hull-level aoa=/beta= print raw, #408.) */
/* kAlphaCellChars is the COLUMN, not the buffer, and a printf width never truncates a %s:
   alpha is an atan2, so it sits in [-180, 180] and "+180.0" is the widest token there is. The
   assert is on the length snprintf WANTED, so a clipped buffer is visible too. Call sites pass 8. */
constexpr int kAlphaCellChars = 6;

inline int formatAlphaDeg(char *buf, size_t n, bool valid, double deg) {
    const int want = valid && std::isfinite(deg)
                   ? std::snprintf(buf, n, "%+.1f", deg)
                   : std::snprintf(buf, n, "-");
    assert(want > 0 && want <= kAlphaCellChars && (size_t)want < n);
    return want;
}

/* Visual hinge (Vehicle::Draw only): the mesh is a plate -- span +X, normal +Y, chord +Z -- so
   the hinge axis is partRot[0] whatever axis the surface steers, and t = -defl tips it the way
   its own force pushes (#453). ControlAxisParams::aboutAxis is NOT the hinge axis; a v-tail
   hinges on its own slanted span, which a ship-frame hinge could not express. */
inline glm::dquat controlSurfaceVisualRot(double defl, const glm::dmat3 &partRot) {
    return glm::angleAxis(-defl, partRot[0]);
}

// hsi.h -- the heading-and-landing situation for a ground target (#1243).
// A localizer and a glidescope are one frame and five projections, so the answer
// lives here as PURE math: Runway and measure() take vectors and hand back
// vectors -- no Game, no hull, no pad, no Bullet -- so tests/test_hsi.cpp links
// nothing but itself. hsi.cpp is the thin end that fills a Runway from a
// building's pose law and a hull's COM state.
//
// THE FRAME. Everything below is the body's ROTATING frame. A surface pad does
// not move in it; a balloon platform does, which is why closing and sink use the
// RELATIVE velocity rather than the hull's.
//
// MEASURED FROM. A deck is a SEGMENT, not a point: height_m sits at the ORIGIN
// (a strip's middle) and length_m says how far the deck runs, so measure() lays
// its ruler on the threshold of the end being approached (#1246). A pad that
// authors no length is a point.
#pragma once

#include <algorithm>  // min: the deck's reference point clamps to its threshold
#include <cassert>
#include <cmath>
#include <numbers>

#include <glm/glm.hpp>

#include "equirect.h"  // equirectEast/North, wrapSignedDeg: the one lon/lat law
#include "orbit.h"     // projectVecOntoPlane, wrapAngleToPositive

class Vehicle;
class StaticBuilding;
struct Frame;   // frame.h: only named as the frame Approach reports (approach(), hsi.cpp)

namespace hsi {

/* The strip as its building describes it. `axis` is the building's long axis
   (buildings.h's buildingOrient spins local +X about local up). It is a LINE, not
   a direction to fly: which END is approached is measure()'s decision. */
struct Runway {
    glm::dvec3 origin = glm::dvec3(0.0);
    glm::dvec3 vel = glm::dvec3(0.0);   // the deck's own motion (0 on the ground)
    glm::dvec3 up = glm::dvec3(0.0, 1.0, 0.0);
    glm::dvec3 axis = glm::dvec3(1.0, 0.0, 0.0);
    /* Half the deck's length along `axis` (m); 0 for a pad that is a point. The origin
       sits at a strip's CENTRE, so the threshold is this far along the axis (#1246). */
    double half = 0.0;
    /* Does this site have a constant-angle funnel? A RUNWAY-flagged pad does; a
       space-port pad does not -- a rocket comes down a curve, and a printed "below
       the 3 deg path" for it would be advice nobody authored. */
    bool funnel = false;
};

/* The funnel, degrees. A real-world habit, not a law of this game -- nothing in the
   physics reads it; named so the printed figure and a test pin cannot disagree. */
inline constexpr double kGlideDeg = 3.0;
/* Half-width of the on-course band, degrees. Same habit, same reason. */
inline constexpr double kCourseDeg = 2.0;
/* How far off the deck's abeam line a hull must be before the instrument names WHICH
   end of the strip it is landing on (#1287). Tied to kCourseDeg: the same "a hair"
   the localizer declines to resolve -- on a 650 km leg that hair is 22 km wide and
   the choice used to flip mid-approach. Inside it nothing may be presented on an end. */
inline constexpr double kEndChoiceDeg = kCourseDeg;
/* What bends the glidescope needle to the edge of its box: degrees OF DEVIATION from
   the authored path, an instrument scale -- NOT kGlideDeg. The path's own 3 deg as
   full scale would leave the bar pinned for the whole approach; ~1 deg is the
   real-world order. Nothing in the physics reads it. */
inline constexpr double kGlideCdiDeg = 1.0;
/* THE FUNNEL HAS A REACH (#1341): an authored funnel is a tangent plane, which
   stands off the sphere by rho(1 - cos theta) -- past a range the bar would be
   wrong by more than it can show (#1255's claim, turned onto the frame). So the
   funnel answers only while the stand-off stays inside one full bar scale AT THIS
   DISTANCE: `sag <= along * tan(kGlideCdiDeg)` -- a ratio, not a distance. Off the
   axis `along` shrinks while the stand-off does not, so an abeam hull is refused at
   almost any range; inside the deck's length `along` is 0 and it is refused
   outright, on the kMeasureFloorM "no ruler here" floor. No constant of its own:
   kGlideCdiDeg already is the scale. */
/* Below this ground speed the ground track has no direction to compare against the
   strip: trackErrDeg would be the contact solver's jitter. 1 m/s is far under any
   airframe's stall and far above a parked hull's jitter. */
inline constexpr double kTrackFloorMps = 1.0;
/* Within this of the DECK there is no ruler to read: the strip's own scale is larger than
   the distance, and along/across would be noise wearing instrument clothes. */
inline constexpr double kMeasureFloorM = 1.0;
/* The horizontal component of the line to the deck must clear this before that line
   gets a BEARING: kMeasureFloorM is a 3-D distance, so a hull 120 m up with a few
   metres aside clears it while its horizontal component is all lateral offset. The
   floor bounds how much ANGLE position slop buys (at 10 m, half a metre swings the
   bearing 3 deg). Latch-vs-snap past it is #1292. */
inline constexpr double kBearFloorM = 10.0;

struct Read {
    /* Order is the order situation() asks them, so a refusal says the first true thing
       rather than whichever check happened to be written first. */
    enum Why : unsigned char {
        NoTarget,   // nothing picked to fly toward
        OtherBody,  // that strip is on a world this hull is not on
        Orbital,    // the target is an orbital building: no local horizon, so that approach is docking's
        AtDeck,     // within kMeasureFloorM of the deck, at its nearest point
        Measured,   // every figure below means something
    };
    Why why = NoTarget;

    double dist = 0.0;    // m, straight line to the deck (its nearest point)
    /* m, the same range along the body's curved surface instead of through it: a
       straight line on a sphere goes THROUGH the ground, and the two separate as the
       central angle opens (#1285). `dist` stays the chord for the arithmetic that
       wants a line (the reach test #1341, the wedge, the picker); shownRangeM()
       prints the larger. Taken on the DECK's sphere -- the ground figure a map
       would give -- and groundClosing carries the same radius ratio, so the eta
       does not care which sphere a range is written on. */
    double arcM = 0.0;
    double along = 0.0;   // m out along the strip from the threshold being flown to; 0
                          // inside the deck's length. NOT deckRuler()'s end-test figure:
                          // that one is about the deck's CENTRE (this + up to `half`),
                          // so re-deriving the #1287 wedge from a logged along= lies.
    double across = 0.0;  // m off that line; + = the RIGHT of a pilot flying in to land
    double above = 0.0;   // m above the deck plane
    /* m, half the strip's authored length -- the site's own scale, and the only
       non-arbitrary answer to "is this hull ON the strip?". A metre-scale floor
       cannot tell a skiff parked on a 900 m runway from a hull far off it (both
       measure along ~ 0); funnelToken() makes that call. */
    double half = 0.0;

    /* The way to the deck (#1286): the bearing FROM THIS HULL to the very point `dist=`
       measures to, 0 = north, 90 = east in equirect.h's basis. The course needle says
       which way a landing is FLOWN; this answers where the field IS -- the two can
       be ~90 deg apart on a long leg. MEASURED AT THE HULL, not at the deck: rotating-
       frame verticals are not parallel, and over 650 km meridian convergence is ~7 deg.
       Projecting the chord onto the hull's horizontal plane IS the great circle's
       initial bearing, so one figure serves an approach and a long crossing. */
    double bearDeg = 0.0;
    /* Does that bearing have a direction? Over the deck the place is BELOW and an
       azimuth out of the horizontal component would be contact-solver jitter;
       kBearFloorM is that floor, across the HULL's plane. The mark is absent there,
       the way the crab dot is absent below kTrackFloorMps. */
    bool placeOk = false;

    double closing = 0.0; // m/s, + = the distance shrinking
    /* m/s, + = the ARC above shrinking: the velocity along the great circle out to the
       deck, on the deck's radius (the sphere arcM is written on). Deliberately not
       closing (#1285): a chord through a sphere closes more slowly than the ship
       flies, so dist/closing names a wrong arrival on a long leg. etaSeconds pairs it
       with shownRangeM(). Two things zero it: a hull covering no ground, and (with
       placeOk) inside kBearFloorM of the deck's vertical -- the last ten metres of an
       approach dash the eta, per #1287's "nothing to say" call. */
    double groundClosing = 0.0;
    double sink = 0.0;    // m/s, + = descending toward the deck plane

    /* The localizer needle: angle between the strip's extended centreline and the line
       out to this hull, + = hull right of it. The angular form of across; kCourseDeg is
       the band. */
    double offCourseDeg = 0.0;
    /* How high the strip's path sits above the horizon from here -- distance-free on an
       authored funnel. Past kGlideCdiDeg's reach it stops describing the ground. */
    double pathDeg = 0.0;
    /* m above (+) the deck's tangent plane, measured along the extension line. The raw
       figure -- whether the card acts on it is glideOk's decision, taken next to it. */
    double glideErr = 0.0;
    /* Does the strip's funnel answer this hull? False for a site with no authored
       funnel; for a placeable hull also inside the deck's length (no extension line
       yet) and past the plane's reach (#1341, by kGlideCdiDeg). A proximity refusal
       keeps the site's own verdict. glideErr stays the tangent-plane figure either
       way; the card draws a bar only on answering rows. */
    bool glideOk = false;
    /* The ground track against straight-in at this end: + = tracking right of the
       landing direction. `tracking` is false when there is no ground track (a parked
       hull). */
    double trackErrDeg = 0.0;
    /* The ground track itself, 0 = north, 90 = east, in the HULL's horizontal plane
       (bearDeg's basis), NOT landHdgDeg's (#1289): the card's compass turns with the
       hull's heading, so a crab marker has to sit at an absolute bearing. Where the
       two frames diverge that difference is convergence, not sideslip. */
    double trackDeg = 0.0;
    bool tracking = false;

    /* Carried out of the Runway: does this site have an authored funnel? The card
       draws a flag rather than a needle without one. Only ever true from measure():
       a refusal Read never looked at a building. */
    bool funnel = false;

    /* The heading flown landing on the end being approached: 0 = north, 90 = east,
       in equirect.h's basis as the HUD's Hdg row. `designation` is the two-digit
       number on top of it (#1243's runway/space-port complication). */
    double landHdgDeg = 0.0;
    int designation = 0;   // 01..36; 0 when there is no strip to name, or no end to name (#1287)
    /* Was the end chosen on a measurable difference, or is the hull within
       kEndChoiceDeg of the abeam line (#1287)? The end is still PICKED -- along, across
       and the gates need one -- but nothing may be PRESENTED on it, and no surface may
       paint an angle off `course` while endOk is false. [hsi] prints end= for readers. */
    bool endOk = true;

    /* Unit vector from the deck origin out toward this hull along the strip: the approach
       corridor. A hull landing travels -course. Painters read it, never pick an end. */
    glm::dvec3 course = glm::dvec3(0.0);
};

/* Which end of the deck this hull stands off, and where its ruler starts. One function
   because two callers need the SAME answer: measure() and the ladder's gates (#1345).
   `axis` goes in as the deck's long axis, comes out as the direction toward the hull
   (Read::course). The return is Read::endOk: an end is picked either way, but inside
   kEndChoiceDeg of the abeam line the pick must not be shown (#1287). */
inline bool deckRuler(const Runway &rw, const glm::dvec3 &rel,
                      glm::dvec3 &axis, glm::dvec3 &ref) {
    const double along0 = glm::dot(rel, axis);
    /* Compared against the range to the deck's MIDDLE rather than to the threshold, because
       that is the figure the choice does not depend on: which end is nearer is the thing in
       question, so the yardstick cannot be the answer to it. */
    const bool endOk = std::fabs(along0)
                    >= glm::length(rel) * std::sin(kEndChoiceDeg * (std::numbers::pi / 180.0));
    double out = along0;
    if(out < 0.0) { axis = -axis; out = -out; }
    /* The ruler starts at the DECK, not at the origin a strip is centred on (#1246).
       Inside the deck's length the reference walks with the hull, keeping dist and
       along non-negative and the angles from folding past abeam. */
    ref = rw.origin + axis * std::min(out, rw.half);
    return endOk;
}

/* #1341's reach test, in ONE spelling: does the deck's tangent plane still answer for a
   hull this far out? The plane stands rho(1 - cos theta) above the ground and the bar
   shows one full scale at along * tan(kGlideCdiDeg): a RATIO, not a distance. The along
   floor is not decoration -- at 0 the criterion degenerates to a curvature residual.
   The card's bar and the ladder (#1345) both ask this, not their own copies. */
inline bool planeReaches(const glm::dvec3 &ref, const glm::dvec3 &hullPos,
                         double along, double above) {
    if(!(along > kMeasureFloorM)) return false;
    const double sag = (glm::length(hullPos) - glm::length(ref)) - above;
    return sag <= along * std::tan(kGlideCdiDeg * (std::numbers::pi / 180.0));
}

/* One answer for one hull and one strip, all in the body's rotating frame. */
inline Read measure(const Runway &rw, const glm::dvec3 &hullPos, const glm::dvec3 &hullVel) {
    constexpr double r2d = 180.0 / std::numbers::pi;
    constexpr double d2r = std::numbers::pi / 180.0;
    Read r;
    /* Carried straight through: whether the glidescope bar is a measurement or a flag is
       a fact about the SITE, so it is set before the early return. The reach rule at the
       bottom overwrites it for any hull it can place. */
    r.funnel = rw.funnel;
    r.glideOk = rw.funnel;
    r.half = rw.half;
    const glm::dvec3 up = glm::normalize(rw.up);
    glm::dvec3 axis = glm::normalize(rw.axis);
    /* buildingOrient spins about up and buildingair builds from an ENU basis, so the
       deck's long axis is horizontal by construction. If this ever fires, a caller
       handed over a basis it did not derive from a building. */
    assert(std::fabs(glm::dot(axis, up)) < 1e-9);

    const glm::dvec3 rel = hullPos - rw.origin;
    glm::dvec3 ref;
    r.endOk = deckRuler(rw, rel, axis, ref);
    r.course = axis;
    const glm::dvec3 relRef = hullPos - ref;
    r.dist = glm::length(relRef);
    if(!(r.dist > kMeasureFloorM)) {
        r.why = Read::AtDeck;
        return r;
    }

    /* atan2(cross, dot) rather than acos(dot): acos throws away every significant digit
       as the angle closes on 0, and this figure is read at 100 m as well as at 17 Mm.
       The radius is the DECK's (the map's figure); see Read::arcM. */
    const double hullR = glm::length(hullPos);
    const double deckR = glm::length(ref);
    /* Neither radius can be zero in any world the loader builds; if this fires, the
       caller handed over a pose from a frame this function does not speak. */
    assert(hullR > 0.0 && deckR > 0.0);
    const glm::dvec3 nHull = hullPos / hullR;
    const glm::dvec3 nRef = ref / deckR;
    r.arcM = std::atan2(glm::length(glm::cross(nHull, nRef)), glm::dot(nHull, nRef)) * deckR;

    /* A pilot flying -course has their right hand at cross(-course, up), which by
       anti-commutativity is cross(up, course). */
    const glm::dvec3 right = glm::cross(up, axis);
    r.along = glm::dot(relRef, axis);
    r.across = glm::dot(rel, right);
    r.above = glm::dot(rel, up);

    /* In the HULL's horizontal plane, not the deck's -- see Read::bearDeg for why the two
       planes differ by meridian convergence over long legs. */
    const glm::dvec3 upHere = glm::normalize(hullPos);
    const glm::dvec3 eastHere = equirectEast(upHere);
    const glm::dvec3 northHere = equirectNorth(upHere, eastHere);
    const glm::dvec3 toward = projectVecOntoPlane(ref - hullPos, upHere);
    const double towardLen = glm::length(toward);
    r.placeOk = towardLen > kBearFloorM;
    if(r.placeOk) {
        r.bearDeg = wrapAngleToPositive(
            std::atan2(glm::dot(toward, eastHere), glm::dot(toward, northHere))) * r2d;
    }

    /* Relative to the DECK, so a hull sitting still on a drifting air platform reads
       closing 0 rather than the wind. */
    const glm::dvec3 relVel = hullVel - rw.vel;
    /* Deck figures on purpose (#1289): closing and sink belong to the strip and are not
       drawn on the rose; the ground track below is a mark ON that rose. */
    r.closing = -glm::dot(relVel, relRef / r.dist);
    r.sink = -glm::dot(relVel, up);
    /* The rate along the ground, on the great-circle line bearDeg is taken from, so the
       distance and its rate belong to one path. TWO terms, because two things move:
       (deckR/hullR) * a, the hull's speed along the circle AT THE HULL carried onto the
       deck's sphere, plus b, the deck's own speed AT THE DECK (0 on a ground strip; a
       drifting platform's read through the hull's direction is wrong by an angle-growing
       amount). Vertical motion is not in a: `toward` is horizontal, so a hull dropping
       straight in shrinks its slant range and not its ground distance. */
    double gclose = 0.0;
    if(r.placeOk) {
        gclose = deckR * glm::dot(hullVel, toward) / (towardLen * hullR);
        /* The deck's term: in the DECK's horizontal plane, looking back along the chord
           toward the hull, same 10 m floor -- inside it there is no direction to resolve. */
        const glm::dvec3 backToHull = projectVecOntoPlane(hullPos - ref, nRef);
        const double backLen = glm::length(backToHull);
        if(backLen > kBearFloorM) { gclose += glm::dot(rw.vel, backToHull) / backLen; }
    }
    r.groundClosing = gclose;

    r.offCourseDeg = std::atan2(r.across, r.along) * r2d;
    r.pathDeg = std::atan2(r.above, r.along) * r2d;
    if(rw.funnel) {
        r.glideErr = r.above - r.along * std::tan(kGlideDeg * d2r);
        /* The verdict on whether the raw figure means anything at this range; it lives in
           planeReaches() so the gate ladder (#1345) refuses on the same grounds. */
        r.glideOk = planeReaches(ref, hullPos, r.along, r.above);
    }

    const glm::dvec3 east = equirectEast(up);
    const glm::dvec3 north = equirectNorth(up, east);
    /* Landing on this end means flying -course, so that is the heading the designation
       numbers; lround of [0,360) can only reach 36 or 0, and 0 IS the same strip as 36. */
    r.landHdgDeg = wrapAngleToPositive(
        std::atan2(-glm::dot(axis, east), -glm::dot(axis, north))) * r2d;
    const int num = (int)std::lround(r.landHdgDeg / 10.0);
    // A runway's number names the END being landed on: no measurable end, no number (#1287).
    r.designation = r.endOk ? (num == 0 ? 36 : num) : 0;

    /* The track goes in the HULL's plane because that is where the rose is drawn (#1289,
       see Read::trackDeg); landHdgDeg stays in the deck's plane -- a runway's heading is a
       property of the runway, not of the viewer. */
    const glm::dvec3 hor = projectVecOntoPlane(relVel, upHere);
    r.tracking = glm::length(hor) >= kTrackFloorMps;
    if(r.tracking) {
        const double trk = wrapAngleToPositive(
            std::atan2(glm::dot(hor, eastHere), glm::dot(hor, northHere)));
        r.trackDeg = trk * r2d;
        r.trackErrDeg = wrapSignedDeg((trk - glm::radians(r.landHdgDeg)) * r2d);
    }
    r.why = Read::Measured;
    return r;
}

/* ---- The approach ladder (#1345) -------------------------------------------------
   Squares along the funnel so the line to fly is in the world, not only a needle
   on the card -- the docking ladder (#1146) at aircraft scale. The step is NOT a
   constant: a 1/2/5 decimal ladder, so the self-similarity is in the RATIO
   (gateStep() leaves the hull level with a gate from the 4th to the 10th at every
   range) and crossing a rung rescales it 2-2.5x. Placed by the funnel's own
   plane, so gates and the bar come from one law and refuse together (#1341).
   Nothing here is physics: no landing rule reads these numbers. */
inline constexpr int kGateCount = 10;
/* The finest step (m): the ladder goes up by 1/2/5 from here, derived rather than
   written out because how far it must go is a property of the BODY -- the funnel's
   reach scales with the planet, and a fixed table would mis-ladder it. */
inline constexpr double kGateMinStep = 100.0;

/* The smallest 1/2/5 step whose kGateCount gates reach `out`. Multipliers walk 2,
   2.5, 2 so the rungs are exact binary multiples of the floor -- no log() ulp. */
inline double gateStep(double out) {
    static constexpr double kMul[] = {2.0, 2.5, 2.0};
    double step = kGateMinStep;
    for(int rung = 0; kGateCount * step < out; rung++) step *= kMul[rung % 3];
    return step;
}

struct GateLadder {
    /* False when there is no path to lay gates on: no authored funnel (a space-port
       pad), a hull over the deck's own length (#1246), past the plane's reach (#1341,
       asked of planeReaches() so it cannot diverge from the bar), or no measurable end
       (#1287). Laid even when the card says the hull is nowhere ON the path -- the
       gates say where it is, the bar how far off you are. It will NOT lay gates on
       ground the card refuses to describe. */
    bool valid = false;
    double step = 0.0;      // m between gate centres, measured along the path
    double wide = 0.0;      // m, horizontal
    double tall = 0.0;      // m, vertical; deliberately smaller than wide
    /* How many the painter lays out, 0..kGateCount. A gate is drawn while the funnel
       REACHES it, not merely within the rung: past the reach (#1341) the tangent plane
       has stopped answering, and cutting there keeps ladder and bar one instrument. */
    int count = 0;
    /* All in the body's rotating frame, like everything else in this header. Gate n sits at
       base + dir * (step * n) for n = 1..kGateCount -- the first one a step out from the
       threshold, so no gate lies inside the strip's own geometry. */
    glm::dvec3 base = glm::dvec3(0.0);   // the threshold the ladder hangs off
    glm::dvec3 dir = glm::dvec3(0.0);    // up the funnel: unit, kGlideDeg above the deck
    glm::dvec3 ru = glm::dvec3(0.0);     // across the strip, horizontal: the wide axis
    glm::dvec3 rv = glm::dvec3(0.0);     // up, tilted back by the funnel: the tall axis
    /* Which gate the hull is level with, 1..kGateCount, or 0 when level with none:
       inside half a step of the threshold, or beyond the cut where the rung asks for a
       gate gateLadder() declined. The painter lights it, the rest faint (#1146). */
    int nearGate = 0;
};

inline GateLadder gateLadder(const Runway &rw, const glm::dvec3 &hullPos) {
    GateLadder L;
    if(!rw.funnel) return L;
    const glm::dvec3 up = glm::normalize(rw.up);
    glm::dvec3 axis = glm::normalize(rw.axis);
    glm::dvec3 ref;
    /* No measurable end to hang a funnel off (#1287): #1345's rule is that the ladder
       and the bar either both answer or neither does. */
    if(!deckRuler(rw, hullPos - rw.origin, axis, ref)) return L;
    /* `along` and `above` the same way measure() computes them, so the ladder's step and
       the card's figures are measured off the same threshold. */
    const double along = glm::dot(hullPos - ref, axis);
    const double above = glm::dot(hullPos - ref, up);
    if(!planeReaches(ref, hullPos, along, above)) return L;

    /* The rung is counted on the funnel's own slanted line, not the instrument's
       `along`: both spellings draw, but only the slant agrees with where the gates lie. */
    const double t = std::tan(kGlideDeg * (std::numbers::pi / 180.0));
    const glm::dvec3 path = glm::normalize(axis + up * t);
    const double out = glm::dot(hullPos - ref, path);
    const double step = gateStep(out);
    const glm::dvec3 across = glm::normalize(glm::cross(up, axis));
    L.valid = true;
    L.step = step;
    L.wide = step * 0.2;
    L.tall = step * 0.1;
    L.base = ref;
    L.dir = path;
    L.ru = across;
    L.rv = glm::normalize(glm::cross(path, across));

    /* Gates are cut where the plane stops answering for THEMSELVES, judged gate by gate:
       the reach limits each point's OWN along, and a gate beyond the hull has a larger
       one. Its own height barely moves the inequality -- the cut is about range along the
       deck, not the slant. */
    for(int gate = 1; gate <= kGateCount; gate++) {
        const glm::dvec3 gp = ref + path * (step * gate);
        if(!planeReaches(ref, gp, glm::dot(gp - ref, axis), glm::dot(gp - ref, up))) break;
        L.count = gate;
    }
    const int n = (int)std::lround(out / step);
    /* Assert rather than clamp: a clamp would turn a rung-selection bug into a gate that
       simply never lights. Outside [1, L.count] the hull is level with none (nothing
       lights an absent square). */
    assert(n <= kGateCount);
    L.nearGate = (n >= 1 && n <= L.count) ? n : 0;
    return L;
}

/* The card's two needles (#1253): each deviation as a fraction of its box's half-width,
   1.0 = bar on the edge (clamped there). Here, not in the painter, so the scales of
   kCourseDeg/kGlideCdiDeg stay testable and the sign convention cannot mirror silently:
   a bar sits on the side you steer TOWARD (hull right of the centreline -> bar LEFT,
   hull above the path -> bar BELOW). */
inline double deflectLat(const Read &r) { return -r.offCourseDeg / kCourseDeg; }
inline double deflectGlide(const Read &r) { return (r.pathDeg - kGlideDeg) / kGlideCdiDeg; }
inline double needleLat(const Read &r) { return std::clamp(deflectLat(r), -1.0, 1.0); }
inline double needleGlide(const Read &r) { return std::clamp(deflectGlide(r), -1.0, 1.0); }

/* Off scale (#1255): the bar is on its box's edge because it was CLAMPED there, not
   because the error is that size -- on a real CDI full-scale deflection is itself the
   signal. chevronCount is the whole mark law (0 = no mark, n = n chevrons outside the
   box); [hsi] logs oslax=/osgly= and osln=/osgn= so a case pins the mark, not pixels.
   Strictly past full scale: at exactly 1.0 the bar is legitimately on the edge.
   PRECONDITION: about the two angles only -- a Read that measured no strip still
   carries pathDeg 0, which reads off-scale; gate on the verdict first. */
/* One chevron per doubling of the error past full scale (log, not one-per-scale:
   63 deg off is 31.5 localizer scales), capped at 4 -- what the card has room for
   before the cardinal letters, and a dragged-smaller window fits fewer (the painter
   caps too). The count lives HERE, not the painter, so tests/test_hsi.cpp pins it. */
inline int chevronCount(double deflection) {
    const double d = std::fabs(deflection);
    if(d <= 1.0) { return 0; }
    return std::min(4, 1 + (int)std::floor(std::log2(d)));
}

/* #1272: where the off-scale mark lets go. Entering stays at chevronCount's own edge;
   leaving happens a tenth back inside it -- a band, so the mark does not blink at
   the control loop's period while hand-flying ON the edge. A fraction of the scale,
   not an angle: one law serves both axes. */
inline constexpr double kOffScaleReleaseFrac = 0.9;

/* #1272: the mark's memory, in a struct the card owns -- chevronCount answers "how
   off scale is THIS reading" frame by frame and must stay latch-free; the instrument
   is what remembers. Deliberately not a filter: leaving the band changes the mark on
   the frame it arrives, and the count keeps following deflection. */
struct OffScale {
    bool out = false;
    void reset() { out = false; }
    /* While latched but no longer past the line, the count floors at one: the claim
       is "past the edge", and one is the smallest honest version of it. */
    int mark(double defl) {
        const double d = std::fabs(defl);
        if(!out) { out = d > 1.0; }
        else if(d <= kOffScaleReleaseFrac) { out = false; }
        if(!out) { return 0; }
        return std::max(1, chevronCount(defl));
    }
};

/* The game-side entry (#1243): resolve one building's pose law and one hull's COM
   state into measure()'s frame, and answer the two questions only the world can.
   Defined in hsi.cpp, where StaticBuilding and Vehicle are complete. */
Read situation(Vehicle *hull, const StaticBuilding *pad, double time);

/* Same call for a caller that needs the STRIP, not only the verdict: a painter that
   rebuilt the Runway or the hull state would be drawing a different airfield from the
   one the card reads. One call, so gates and bar share a site by construction. */
struct Approach {
    Runway rw;
    Read read;
    GateLadder gates;
    /* The frame rw.origin and hullPos are written in (the body's spin frame, hsi.cpp).
       The painter lifts through this rather than picking a frame of its own. */
    Frame *frame = nullptr;
    glm::dvec3 hullPos = glm::dvec3(0.0);
};
Approach approach(Vehicle *hull, const StaticBuilding *pad, double time);

/* Which of the two ranges the card shows (#1285): the larger, which is the chord on
   every approach and the ground figure past where the straight line stops being a
   route. The two cross EQUAL, so the corner has no jump; the log carries both. */
inline bool arcLonger(const Read &r) { return r.arcM > r.dist; }
inline double shownRangeM(const Read &r) { return arcLonger(r) ? r.arcM : r.dist; }

/* ETA in sim seconds (#1347): the distance the card shows over the rate THAT distance is
   shrinking -- "if this keeps up." Refuses with < 0: no reading, or a hull not closing
   (floor kTrackFloorMps again -- below it the ETA is the reading's jitter over a range).
   The pair follows shownRangeM, never chosen twice (#1285).
   Known wart: the two RATES disagree where the two ranges cross -- closing is the arc
   rate times cos(gamma) to first order -- so a steep approach steps the estimate at the
   corner while the DISTANCE does not. #1351 carries it. */
inline double etaSeconds(const Read &r) {
    if(r.why != Read::Measured) { return -1.0; }
    const bool ground = arcLonger(r);
    const double rate = ground ? r.groundClosing : r.closing;
    // Negated comparison on purpose: a NaN rate fails >= and refuses too, which is what
    // makes the comment above true rather than nearly true.
    if(!(rate >= kTrackFloorMps)) { return -1.0; }
    return (ground ? r.arcM : r.dist) / rate;
}

/* The three-way answer to "is there a glidescope here", said once for the card's funnel=
   column and the gate ladder's (#1341). It is not part of whyToken(): a strip can be a real
   strip that the hull is simply too far out for, which is not one of Read::Why's verdicts
   about how the hull and the site are paired. */
inline const char *funnelToken(const Read &r) {
    if(!r.funnel) return "none";
    /* "Out of reach" is planeReaches()'s FAR end; its NEAR end (along <= floor) is a
       different refusal, and `along` cannot tell them apart -- it sits at ~0 both for a
       skiff parked on its own runway and for a hull km out abeam (and wobbles around the
       floor between runs). What separates them is dist against the strip's own scale:
       r.dist > r.half. The 3-D dist makes the boundary a sphere of radius half around
       the near point, not a deck footprint -- deliberate: past that height the bar is
       pegged either way. */
    if(r.why == Read::Measured && !r.glideOk && r.dist > r.half) return "outofreach";
    return "authored";
}

/* Whether this row may claim an END (#1287), in the word the [hsi] and [gatehud] rows
   share. `why=measured end=abeam` is an ordinary row: range, place, closing and ETA
   still answer; the end-dependent figures (number, side, ladder) refuse. */
inline const char *endToken(const Read &r) { return r.endOk ? "chosen" : "abeam"; }

/* How a verdict is SAID: one table for the token a test greps and the sentence a
   pilot reads -- two spellings of one refusal go stale in opposite places. */
inline const char *whyToken(Read::Why w) {
    switch(w) {
        case Read::NoTarget:   return "notarget";
        case Read::OtherBody:  return "otherbody";
        case Read::Orbital:    return "orbital";
        case Read::AtDeck:     return "ondeck";
        case Read::Measured:   return "measured";
    }
    assert(false);
    return "?";
}
inline const char *whySentence(Read::Why w) {
    switch(w) {
        case Read::NoTarget:   return "no landing target picked";
        case Read::OtherBody:  return "that strip is on another world";
        case Read::Orbital:    return "that target is in orbit: docking is the approach for it";
        case Read::AtDeck:     return "you are standing on the strip";
        case Read::Measured:   return "on approach";
    }
    assert(false);
    return "?";
}

}  // namespace hsi

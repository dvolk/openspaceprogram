// hsi.h -- the heading-and-landing situation for a ground target (#1243).
//
// A localizer and a glidescope are one frame and five projections, so the answer
// lives here as PURE math: Runway and measure() take vectors and hand back
// vectors -- no Game, no hull, no pad, no Bullet -- so tests/test_hsi.cpp links
// nothing but itself and pins the exact figures a pilot reads (the buildingair.h
// and losses.h pattern). hsi.cpp is the thin end: it fills a Runway from a
// building's pose law and a hull's COM state, and says the two things only the
// world can tell (which body, orbital or not).
//
// WHY IT IS A ROW IN THE TARGET WINDOW. A ground building is a TransferPlanner row
// of kind GROUND, selected in the TARGET window beside a body, a ship or a station
// (#1243). It used to carry its own picker next to the readout, on the argument that
// XferTarget is a PLAN-ABLE row -- targetState() owes the solver a conic, and a pad
// standing on the ground has none, which is why flight/873-c used to pin pads OUT of
// that list on purpose. That argument died inside the same ticket: planning is off
// unless someone asks, and a row then only owes a STATE -- and standing on a spinning
// body is a state, which targetState() lifts through the rotating frame exactly as
// #946 does for anything welded to the ground. One selection also cannot disagree with
// itself, which two were free to. What is unplannable is stated once, in
// XferTarget::plannable(), and answered at every consumer: no solve, no swept grid, no
// target plane, and the TARGET window says so in words rather than going quiet.
//
// THE FRAME. Everything below is the body's ROTATING frame: where a surface pad
// stands, where an air platform rides the wind, and where the HUD reads its own
// Hdg/lat/lon rows (render.cpp's surf_pos/surf_vel). A surface pad does not move in
// that frame; a balloon platform does, by the wind, which is why closing and sink
// use the RELATIVE velocity rather than the hull's.
//
// MEASURED FROM. A deck is a SEGMENT, not a point. buildings.h puts height_m at the
// building ORIGIN, which for a long strip is its middle, and length_m says how far the
// deck runs along its axis from there; measure() therefore lays its ruler on the
// threshold of the end being approached -- the point of that segment nearest the hull --
// so dist, along, the localizer needle and the glidescope all start where the deck does,
// and a hull parked at the far end of a 900 m strip reads standing on it rather than 900
// m out (#1246, measured on ksc_runway). A pad that authors no length is a point, and
// every figure here reduces to what it was before.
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
   (buildings.h: buildingOrient spins local +X about local up; vehicle.cpp:1214
   stands a hull nose along it). It is a LINE, not a direction to fly: which END the
   approach comes in from is the hull's business, decided in measure() the way a real
   approach takes the threshold nearest you. */
struct Runway {
    glm::dvec3 origin = glm::dvec3(0.0);
    glm::dvec3 vel = glm::dvec3(0.0);   // the deck's own motion (0 on the ground)
    glm::dvec3 up = glm::dvec3(0.0, 1.0, 0.0);
    glm::dvec3 axis = glm::dvec3(1.0, 0.0, 0.0);
    /* Half the deck's length along `axis` (m); 0 for a pad that is a point. The origin
       sits at a strip's CENTRE, so the threshold an approach flies to is this far along
       the axis from it (#1246). */
    double half = 0.0;
    /* Does this site have a constant-angle funnel to compare against? A RUNWAY-flagged
       pad does. A space-port pad does not: a rocket comes down a curve, and printing
       "212 m below the 3 deg path" for it would be advice nobody authored. */
    bool funnel = false;
};

/* The funnel, in degrees, for a site that has one. The real-world habit rather than a
   law of this game -- nothing in the physics reads it -- named here so the figure the
   window prints and a test pins cannot disagree about what "on the path" means (the
   kDockRung* pattern in vehicle.h). */
inline constexpr double kGlideDeg = 3.0;
/* Half-width of the on-course band, degrees. Same habit, same reason. */
inline constexpr double kCourseDeg = 2.0;
/* How far off the deck's abeam line a hull has to be before the instrument will say WHICH
   end of the strip it is landing on (#1287). Tied to kCourseDeg on purpose: it is the same
   "a hair" the localizer already declines to resolve. Inside it the sign of `out` decides the
   runway number, which side of the centreline the bar sits on, and which threshold the gate
   ladder hangs off -- and on a 650 km leg that hair is 22 km wide, so the coin flip is not a
   rounding detail: Heathrow -> Frankfurt starts 0.2 deg from the line and used to change its
   mind (RWY 20 -> 02, bar teleporting to the other edge of its box) 45 km in. Saying "I am
   not landing on an end yet" is the answer that does not move. */
inline constexpr double kEndChoiceDeg = kCourseDeg;
/* What bends the glidescope needle to the edge of its box: degrees OF DEVIATION from the
   authored path, an instrument scale rather than another angle of the approach. It is NOT
   kGlideDeg. Reusing the path's own 3 deg as the full scale means the bar only reaches the
   edge at twice the glide path, which on this game's numbers -- a hull starts an approach
   thousands of metres over the funnel -- leaves the needle pinned for the whole flight. A
   real glidescope's full-scale deviation is under a degree; 1 deg is that order, and keeps
   the last part of an approach legible. Nothing in the physics reads it. */
inline constexpr double kGlideCdiDeg = 1.0;
/* THE FUNNEL HAS A REACH (#1341). An authored funnel is a tangent plane laid through the
   threshold, and a tangent plane stands off a spherical surface rather than hugging it: at the
   hull's angular distance from the deck, the plane is rho(1 - cos theta) ABOVE the ground the
   hull is over. Near the deck that is centimetres; over the 653 km of Heathrow -> Frankfurt it
   is 33.5 km, which is how a hull at 8000 m got logged 25.6 km below a runway -- 63 deg under
   its own approach line, bar pegged, four chevrons shouting about it. No sum was wrong; the
   frame stops answering at some range.
   The ruler to ask that with is the bar's own. kGlideCdiDeg IS a full-scale deflection, so the
   funnel answers while the plane's stand-off stays inside one full scale AT THIS DISTANCE:
   `sag <= along * tan(kGlideCdiDeg)`. Note that is a ratio, not a distance. Straight out the
   threshold's end it crosses at along ~ 2 R kGlideCdiDeg(in radians) -- 21 km at Kerbin, 222 km
   at Earth, and the 653 km leg far outside it -- but off the axis `along` shrinks while the
   stand-off does not, so a hull abeam the threshold is refused at almost any range:
   flight/1286-a's bed sits 7.7 km from ksc_runway and loses the bar. That is the answer rather
   than a side effect, because at abeam the path angle is near +-90 deg and the bar there is
   already a pegged needle with a stack on the end of it; a real glidescope's coverage volume
   stops well short of it too. And inside the deck's own length `along` is 0 by construction,
   where the criterion would otherwise hang on the sign of a difference between two ~600 km
   lengths, so it is refused outright, on the same "no ruler here" floor (kMeasureFloorM) that
   measure() already applies to the distance.
   This is #1255's claim -- an error bigger than the ruler should say so -- turned from the
   figure onto the frame: past here the bar would be wrong by more than the bar can show. No
   constant of its own, because kGlideCdiDeg already is the scale. */
/* Below this horizontal speed the ground track has no direction to compare against the
   strip, so trackErrDeg would be the contact solver's jitter rather than a heading. The
   game asks this question twice elsewhere -- kAoAFlowFloor for a flow, kConicSpeedFloor
   for a plane -- and neither fits: this is about a pilot turning toward a line, and 1 m/s
   is well under any airframe's stall while staying far above a parked hull's jitter. */
inline constexpr double kTrackFloorMps = 1.0;
/* Within this of the DECK there is no ruler to read: the strip's own scale is larger than
   the distance, and along/across would be noise wearing instrument clothes. */
inline constexpr double kMeasureFloorM = 1.0;
/* The horizontal component of the line to the deck must clear this before that line gets
   a BEARING. kMeasureFloorM cannot serve: it is a 3-D distance from the deck, and a hull
   120 m above the reference point and a few metres aside clears it easily, while its
   horizontal component is nothing but a lateral offset -- measured, such a hull gets a mark
   pointing straight across the centreline. What a floor can bound is how much ANGLE some
   given position slop buys: at exactly 10 m of horizontal, half a metre of slop swings the
   printed bearing 3 deg, where a 1 m floor lets the same slop swing it 27. Past the floor
   the mark does change side when the hull does, because out there that is genuinely which
   side the place is on -- whether it should latch rather than snap is #1292, the same
   question #1272 asks of the off-scale chevrons. */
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
    /* m, the same range measured along the body's curved surface instead of through it. A
       straight line on a sphere goes THROUGH the ground, and the two separate as the central
       angle opens: Heathrow -> Sydney is 12.40 Mm of chord against 17.01 Mm of arc, 27 %
       apart, because the fields stand 153 deg of central angle from each other (#1285) -- the
       complaint that started this. `dist` stays the straight line for the arithmetic that
       wants a line: the tangent-plane reach test (#1341), the wedge, the picker.
       Neither figure is the distance to go everywhere: the chord is wrong on a long leg (it
       runs under the Atlantic), the arc is wrong when the hull is above the field (measured:
       2.36 km of ground under a hull with 6.17 km of sky to fly). shownRangeM() prints the
       larger, which is the chord on every approach and the ground figure past where the
       straight line stops being a route.
       Taken on the DECK's sphere, so it is the ground figure a map would give: the hull's own
       sphere would make the airfield 0.17 % farther away every time the pilot climbs 1 km,
       which is a question nobody asked. groundClosing below carries the same radius ratio, so
       the eta does not care which sphere a range is written on. At approach scale all three
       spellings round alike: 2 km out on a 3 deg path reads 1999.7 m of ground, 2002.8 m of
       slant, 2.00 km on the card. */
    double arcM = 0.0;
    double along = 0.0;   // m out along the strip from the threshold being flown to;
                          // 0 once the hull is inside the deck's length. NOT the figure
                          // deckRuler()'s end test compares: that one is taken about the
                          // deck's CENTRE and is this much plus up to `half` (450 m on every
                          // shipped runway), so re-deriving the #1287 wedge from a logged
                          // along= lands ~half a deck the wrong side of the edge.
    double across = 0.0;  // m off that line; + = the RIGHT of a pilot flying in to land
    double above = 0.0;   // m above the deck plane
    /* m, half the strip's authored length -- the site's own scale, carried through because
       it is the only non-arbitrary answer to "is this hull ON the strip rather than far off
       it?". kMeasureFloorM cannot serve: it is a metre, and a parked skiff 2 m over a 900 m
       runway and a hull 7.6 km away with the deck abeam both lose the ruler's span (both
       measure along ~ 0) while only the first is standing on the thing it is pointed at.
       funnelToken() is where that distinction is made. */
    double half = 0.0;

    /* The way to the deck (#1286): the bearing FROM THIS HULL to the very point `dist=`
       measures to, 0 = north, 90 = east, in equirect.h's basis like every other angle
       here. It is the angular spelling of the same line `dist=` lengths, and it answers
       the question the course needle does NOT. The needle says which way a landing at the
       approached end is FLOWN, and a pilot who reads that as "where the airport is" is far
       out: on Heathrow -> Frankfurt the card prints a needle of 196.6 with the field lying
       at 100.7, 96 deg apart -- both figures printed on every measured tick of
       flight/1291-a, which flies that leg at 8 km rather than quoting it. (A hull parked at
       the Heathrow spawn 1.5 km back along the leg lies at 99.9; the field's bearing moves
       with the hull, which is the point.) A real HSI carries both needles; this one carried
       only the first, and its one mark that did point at the place was a world-space
       billboard off the instrument (#1157).
       MEASURED AT THE HULL, not at the deck. Rotating-frame positions are body-centred
       (frame.h), and two ground points' verticals are not parallel: over the 650 km of
       Heathrow -> Frankfurt the two horizontal planes differ by ~7 deg of meridian
       convergence, and 7 deg held for that crossing arrives 80 km to the side. The rose
       turns by the heading render.cpp reads AT THE HULL, so the mark that has to agree with
       the nose is measured in the hull's plane. Doing it there costs nothing at approach
       scale and buys the long one: projecting the chord onto the hull's horizontal plane IS
       the great circle's initial bearing, both lying in the plane through the body's centre
       and the two points, so one figure serves a 4 km approach and a 650 km crossing. */
    double bearDeg = 0.0;
    /* Does that bearing have a direction at all? Over the deck -- or over the stretch of it
       the ruler is standing on -- the place is BELOW, and an azimuth taken out of the
       horizontal component would be the contact solver's jitter: kBearFloorM is that floor,
       taken across the HULL's horizontal plane -- the plane this bearing lives in -- rather
       than through it. The mark is absent there, the way the crab dot is absent below
       kTrackFloorMps: a lozenge parked at north would claim a direction that is not there. */
    bool placeOk = false;

    double closing = 0.0; // m/s, + = the distance shrinking
    /* m/s, + = the ARC above shrinking: the velocity's component along the great circle out
       to the deck, carried onto the deck's radius because that is the sphere arcM is written
       on (measure() derives both terms; a drifting deck's own motion rides unscaled).
       Deliberately not closing (#1285): a chord through a sphere closes more slowly than
       the ship flies, so at 153 deg of central angle 230 m/s of airspeed closes the chord at ~70 m/s and dist/closing names
       an arrival 49.8 h out for a leg that takes 20.5 h -- measured, not argued. Along the
       ground it is the honest 20.5. At approach scale the pair agree to the descent angle
       (0.14 % on a 3 deg path). It pairs with arcM rather than standing alone: etaSeconds
       divides the range shownRangeM() picks by the rate OF that range, so the ground pair is
       in play exactly when the arc is the longer of the two.
       Two things zero it, and only one of them is about covering no ground: a hull that
       covers none -- parked, or abeam on a long leg -- and, with placeOk, any hull inside
       kBearFloorM of the deck's own vertical, where the bearing has no direction to resolve
       a velocity onto. The second one bites over the last ten metres of an approach: the
       corner dashes there (eta --) where a hull 11 m out reads 2.2 s, because at that range
       arcM exceeds dist by a float's worth of dust and so the ground pair is the shown one.
       #1287's call that the card has nothing to say standing on its own strip covers it. */
    double groundClosing = 0.0;
    double sink = 0.0;    // m/s, + = descending toward the deck plane

    /* The localizer needle: the angle between the strip's extended centreline and the
       line out to this hull, + = the hull sits right of it. It is the angular form of
       across, and the one that means anything at range -- kCourseDeg is the band. */
    double offCourseDeg = 0.0;
    /* How high the strip's path sits above the horizon as seen from here. On a 3 deg funnel
       this reads 3.0 the whole way in while the plane reaches, which is what makes it
       distance-free and why a glidescope is drawn this way rather than as a height. Past the
       reach at kGlideCdiDeg it is still the plane's own angle; it has just stopped saying
       anything about the ground the hull is over. */
    double pathDeg = 0.0;
    /* m above (+) the deck's tangent plane, measured along the extension line. The raw
       figure -- whether the card acts on it is glideOk's decision, taken next to it. */
    double glideErr = 0.0;
    /* Does the strip's funnel answer this hull? A site that authors no funnel never does. For
       a hull the ruler can place, it also goes false inside the deck's length (there is no
       extension line yet to be off the path of) and past the plane's reach -- the range at
       which that plane stands one full scale of the glidescope bar off the ground it is over
       (#1341, by kGlideCdiDeg). A row that refused for proximity keeps the site's own verdict,
       since the reach rule never ran on it. glideErr stays the tangent-plane figure either
       way: it measures a plane, not a flight path. The card draws a bar on the answering rows
       and says the axis is blank on the rest. */
    bool glideOk = false;
    /* The ground track against straight-in at this end: + = tracking to the right of
       the direction of flight that landing here takes. False when there is no ground
       track to speak of, which is the state a parked hull is in. */
    double trackErrDeg = 0.0;
    /* The ground track itself, 0 = north, 90 = east, in the HULL's horizontal plane -- the
       rose's basis, like bearDeg, and NOT the same one landHdgDeg is written in (#1289).
       trackErrDeg is that number against the strip; the HSI card wants the absolute one,
       because its compass turns with the hull's heading and a crab marker has to sit at a
       bearing, not at an offset from a line the card does not draw. Where the two frames
       diverge -- degrees over a 650 km mid-latitude leg, thousandths at Kerbin approach --
       so does that pair of figures, and that is convergence rather than sideslip. */
    double trackDeg = 0.0;
    bool tracking = false;

    /* Carried out of the Runway: does this site have an authored funnel at all. The
       card's glidescope needle is meaningless without one (a space-port pad authors no
       constant-angle path -- see Runway::funnel), so it draws flagged rather than flat.
       Only ever true from measure(): situation() answers NoTarget / Orbital / OtherBody
       before it has looked at a building, and those Reads carry the default false, which
       is right -- there is no site to have authored anything. */
    bool funnel = false;

    /* The heading flown when landing on the end being approached: 0 = north, 90 = east,
       read in equirect.h's basis exactly as the HUD's Hdg row is. `designation` is the
       two-digit habit on top of it -- the number that carries the direction so the panel
       does not have to imply it (#1243's runway/space-port complication). */
    double landHdgDeg = 0.0;
    int designation = 0;   // 01..36; 0 when there is no strip to name, or no end to name (#1287)
    /* Was the end above chosen on a measurable difference, or is this hull sitting within
       hsi::kEndChoiceDeg of the deck's abeam line, where the two ends are closer together
       than the card's own course hair (#1287)? The end still gets picked -- along, across
       and the gates need one to be arithmetic about -- but nothing may be PRESENTED on it:
       no runway number, no localizer side, no row of gates. On a 650 km leg the choice used
       to flip 45 km in and teleport the bar; a refused answer is the one that does not move.
       What is still PRINTED, and what to make of it: landHdgDeg, across and offCourseDeg all
       follow the picked end (across = dot(rel, cross(up, course))), so through the refused
       stretch their signs walk with an end the card will not name -- measured on flight/
       1287-a's crossing, across= goes +3997 to -4062 and off= +90.00 to -90.00 mid-wedge.
       They are the strip's measurements and this file keeps measuring; what stops is the
       DRAWING, and no shipped surface paints an angle off `course` while endOk is false. A
       reader of [hsi] has end= to tell them which stretch they are in. */
    bool endOk = true;

    /* Unit vector from the deck origin out toward this hull along the strip, i.e. the
       approach corridor. A hull flying IN to land travels -course. Everything above is
       resolved on this; a painter drawing the localizer later reads it rather than
       picking an end for itself. */
    glm::dvec3 course = glm::dvec3(0.0);
};

/* Which end of the deck this hull stands off, and where its ruler starts. One function
   because two callers need the SAME answer: measure(), and the approach ladder's gates
   (#1345), which must hang off the threshold the instrument is already measuring to rather
   than pick an end for themselves. `axis` goes in as the deck's long axis and comes out as
   the direction from the deck out toward the hull (Read::course).
   It also answers "was there anything to choose?" (the return, and Read::endOk): an end is
   picked either way, because the figures need one, but inside kEndChoiceDeg of the deck's
   abeam line the pick is finer than the card's own hair and must not be shown (#1287). */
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
    /* The ruler starts at the deck, not at the origin a strip is centred on: ksc_runway's
       middle sits 450 m inside its own deck, so measuring to the origin tells a hull 500 m
       from the threshold that it is 950 m out (#1246). Inside the deck's length the
       reference point walks with the hull instead, which keeps dist and along from going
       negative and the angles from folding past abeam. */
    ref = rw.origin + axis * std::min(out, rw.half);
    return endOk;
}

/* #1341's reach test, in ONE spelling: does the deck's tangent plane still answer for a
   hull this far out? `above` is the hull's height above the plane through `ref`, `along`
   its distance down the strip's length axis. The plane stands rho(1 - cos theta) ABOVE the
   ground this hull is over, and one full scale of the glidescope bar at this range is
   along * tan(kGlideCdiDeg); once the plane's stand-off exceeds that, the bar would be
   wrong by more than it can show. It is a RATIO, not a distance: the same hull that is
   inside a full scale dead ahead is outside one 12 km abeam.
   The floor on along is not decoration: at along 0 the criterion degenerates into "is this
   hull's curvature residual <= 0", which answers a hull hovering 5 km straight above the
   threshold as if it were on a 3 deg path. pathDeg is 90 deg there -- there is no extension
   line to be off the path of, so the rule declines rather than comparing a curvature
   remainder against zero.
   The card's bar and the gate ladder (#1345) either both exist or neither does, so both ask
   this instead of each keeping its own copy of the inequality. */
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
    /* Carried straight through: the card needs to know whether the glidescope bar is a
       measurement or a flag, and that is a fact about the site rather than about the
       hull. Set before the early return, since a hull standing on the deck still wants to
       be told what kind of site it is standing on -- glideOk with it, so a row that refused
       for proximity does not report its strip's funnel as being out of reach. The reach
       rule at the bottom of this function overwrites it for any hull it can place. */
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

    /* Read::arcM: the range along the surface, which is the one a hull can travel. atan2 of
       cross over dot rather than acos(dot): acos throws away every significant digit as the
       angle closes on 0, and this figure is read at 100 m as well as at 17 Mm.
       The radius is the DECK's, so this is the map's figure -- the distance on the ground
       from under the hull out to the threshold. Not the hull's own sphere: on this file's
       600 km test body a climb of 1 km would otherwise push the airfield 0.17 % farther
       away (10.7x less on Earth, but the same fiction), and a distance that answers a
       question the pilot did not ask is worse than one that answers it approximately. The
       eta does not care which radius is chosen, because groundClosing below is written on
       the same sphere and the ratio cancels: what is being divided is an angle over an
       angular rate. For an AIR platform the deck rides at its own altitude, so the figure is
       the distance along that altitude's sphere -- 0.93 % longer than the ground under a
       deck authored 56 km up -- which is the deck's own truth rather than the map's. */
    const double hullR = glm::length(hullPos);
    const double deckR = glm::length(ref);
    /* Both are radii of divisions below, and neither can be zero in any world the loader
       builds: hullPos is a body-centred position and ref is a deck point. If this fires, a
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

    /* Read::bearDeg: the same line as an azimuth a pilot can steer at. In the HULL's
       horizontal plane, so its own vertical -- which for a rotating-frame position is the
       position normalised -- not the deck's, and so not the plane `along`/`across`/`above`
       above are resolved in. At 4 km the two planes differ by two thousandths of a degree;
       over the 650 km of Heathrow -> Frankfurt they are 7 apart, which is the difference
       between a mark that leads to the field and one that leads 80 km past it. */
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
    /* Deck figures, on purpose (#1289). closing is the rate of change of the RANGE TO THE
       DECK and sink is the rate through the DECK'S plane: both belong to the strip, and
       neither is drawn on the rose. The ground track below is the opposite case -- it is a
       mark on a rose that turns with the hull -- and that difference is the line this whole
       file has to keep drawing. */
    r.closing = -glm::dot(relVel, relRef / r.dist);
    r.sink = -glm::dot(relVel, up);
    /* The rate along the ground, on the line the rose already points at. `toward` is the
       great circle's initial bearing out to the deck -- the same vector bearDeg is taken
       from, so the distance and its rate belong to one path rather than to two.
       TWO terms, because two things move. Differentiating theta = angle(nHull, nRef): the
       sin(theta) that falls out of d(dot)/dt cancels the one that falls out of
       d(arccos)/dt, leaving d(arcM)/dt = -((deckR / hullR) * a + b), so the closing rate is
       (deckR / hullR) * a + b. a is the hull's speed along the great circle AT THE HULL,
       which needs the radius ratio because the arc is written on the deck's sphere; b is the
       deck's own speed along it AT THE DECK, which needs no carrying because it already
       lives there. A strip bolted to the ground authors rw.vel of 0 (hsi.cpp) and only a
       runs, which is why this reads as one term on every Kerbin and Earth row. On a drifting
       air platform (buildingair.h) the deck's direction is not the hull's, and reading the
       drift through the hull's direction is wrong by an amount that grows with the angle: at
       720 km of ground on this file's 600 km body a platform crossing at 86.29 m/s
       contributes +30.9 m/s that way against +86.0 through its own, so the corner would trade
       an 8,376 s leg for a 23,307 s one. test_hsi pins the rate by DIFFING the arc, and pins
       the hovering state -- where the arc holds and the one-term version claims 11.1 m/s of
       phantom opening -- at zero.
       Vertical motion is not in a: `toward` is horizontal by construction, so a hull
       dropping straight in shrinks its slant range and not its ground distance. */
    double gclose = 0.0;
    if(r.placeOk) {
        gclose = deckR * glm::dot(hullVel, toward) / (towardLen * hullR);
        /* The deck's term is taken in the DECK's horizontal plane, looking back along the
           chord toward the hull -- the same construction toward uses at the hull, and the
           same 10 m floor: inside it there is no direction to resolve a drift onto. */
        const glm::dvec3 backToHull = projectVecOntoPlane(hullPos - ref, nRef);
        const double backLen = glm::length(backToHull);
        if(backLen > kBearFloorM) { gclose += glm::dot(rw.vel, backToHull) / backLen; }
    }
    r.groundClosing = gclose;

    r.offCourseDeg = std::atan2(r.across, r.along) * r2d;
    r.pathDeg = std::atan2(r.above, r.along) * r2d;
    if(rw.funnel) {
        r.glideErr = r.above - r.along * std::tan(kGlideDeg * d2r);
        /* The raw figure above is printed either way; this is the verdict on whether it
           means anything at this range, and it lives in planeReaches() because the gate
           ladder (#1345) has to refuse on exactly the same grounds. */
        r.glideOk = planeReaches(ref, hullPos, r.along, r.above);
    }

    const glm::dvec3 east = equirectEast(up);
    const glm::dvec3 north = equirectNorth(up, east);
    /* Landing on this end means flying -course, so that is the heading the designation
       numbers. lround of a heading in [0,360) can only reach 36 or 0, and 0 degrees of
       the compass is the same strip as 36. */
    r.landHdgDeg = wrapAngleToPositive(
        std::atan2(-glm::dot(axis, east), -glm::dot(axis, north))) * r2d;
    const int num = (int)std::lround(r.landHdgDeg / 10.0);
    /* A runway's number names the END being landed on, so with no measurable end there is no
       number -- 0 is already what this field means by "nothing to name" (#1287). */
    r.designation = r.endOk ? (num == 0 ? 36 : num) : 0;

    /* The ground track goes in the HULL's plane, like bearDeg above, because that is where
       it is drawn: the rose turns by g.hud.view.heading, which render.cpp reads at the hull,
       and the crab dot rides it at 0.78 of the radius. Resolved in the DECK's plane instead
       -- which is what this did until #1289 -- the dot sits meridian-convergence degrees
       away from where the hull is actually going over the ground: 0.002 deg on a 4 km Kerbin
       approach, ~7 deg over the 650 km of Heathrow -> Frankfurt, where the card is now the
       instrument for the leg rather than the landing (#1286). landHdgDeg stays in the deck's
       plane just above: a runway's heading is a property of the runway, not of whoever is
       looking at it, so trackErrDeg is the hull's track against the deck's heading, which is
       what "crab against the extension line" means on a sphere. */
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
   Squares laid along the funnel so the line to fly is somewhere in the world rather than
   only a needle on the card. The docking ladder (#1146) does this for a port 20 m away; an
   airfield needs the same shape at the scale an aircraft covers in seconds, which is why the
   step is not a constant: the same ten gates that are 100 m apart on short final are 1 km
   apart for a hull 10 km out. The step comes off a short decimal ladder so it changes in
   visible jumps rather than sliding every frame, and the gates are sized off it -- 1/5 across
   by 1/10 tall, wider than tall because an airframe is. What that buys is self-similarity in
   the RATIO, not in angular size: gateStep() leaves the hull level with a gate from the 4th to
   the 10th of its own ladder at every range (pinned in tests/test_hsi.cpp), so the pattern --
   a gate at your position, ten of them, the last one at the covering range -- is the same
   object from 1 km out to the reach. It is emphatically NOT a constant subtense: the gate you
   are level with is the one you fly through, and crossing a rung visibly rescales the whole
   ladder by 2-2.5x. That is the honest cost of a ruler whose units are metres.
   Placed by the funnel: the deck's tangent plane rising at kGlideDeg from the threshold the
   ruler is already standing on. So a gate cannot describe a path other than the one
   measure() reports a glidescope error against, and the two markings of "the path" -- the
   bar on the card and the gates in the world -- come from one law. That includes refusing
   together: past the plane's reach (#1341) the 3 deg line is not a thing to fly, so there
   is nothing to lay gates along, and a ladder drawn there would contradict the card.
   Nothing here is physics. No landing rule reads these numbers, exactly as no docking rule
   reads the rungs; they are an aid, named here so the painter and a test cannot disagree
   about what a gate is. */
inline constexpr int kGateCount = 10;
/* The finest step, metres: the spacing the ticket asked for on short final. The ladder goes
   up from there by 1/2/5 -- 100, 200, 500, 1 km, 2 km, 5 km, ... -- and is derived rather
   than written out, because how far it has to go is a property of the BODY: the funnel stops
   answering at 2(R+h)tan(kGlideCdiDeg), which is 21 km at Kerbin's 600 km and 222 km on
   Earth's 6371 km. A fixed table would have to know the largest planet in the system, and
   would lay a 2 km ladder across a 200 km funnel. */
inline constexpr double kGateMinStep = 100.0;

/* The smallest 1/2/5 step whose kGateCount gates reach `out` metres down the funnel. The
   multipliers walk 2, 2.5, 2 so the rungs are exactly 1, 2, 5, 10, 20, 50 times the floor --
   exact in binary, and there is no log() to be off by an ulp at a boundary the player will
   never sit on. */
inline double gateStep(double out) {
    static constexpr double kMul[] = {2.0, 2.5, 2.0};
    double step = kGateMinStep;
    for(int rung = 0; kGateCount * step < out; rung++) step *= kMul[rung % 3];
    return step;
}

struct GateLadder {
    /* False when there is no path to lay gates on: a site that authors no funnel (a
       space-port pad -- a rocket comes down a curve, #1341's argument), a hull over the
       deck's own length, where there is no extension line yet (#1246, kMeasureFloorM), a
       hull further out than the plane reaches -- the same refusal that strikes out the
       glidescope bar (#1341), asked of planeReaches() so the two cannot diverge -- or a hull
       for which the strip has no measurable end (#1287: the gates would hang off a threshold
       the card refuses to name).
       Laid whenever the strip authors a funnel and the hull is measurable against it -- even
       when the card is shouting that the hull is nowhere ON it. Measured: a hull 23 km out
       and 70 km up has its glidescope bar pinned at the bottom of its box with four
       off-scale chevrons, and the ladder still lays four gates. That is the split of labour,
       not an oversight: the gates say where the 3 deg path is, the bar says how far off it
       you are, and a hull nowhere near the path is when seeing it is worth most. What the
       ladder will NOT do is lay gates on ground the card refuses to describe. */
    bool valid = false;
    double step = 0.0;      // m between gate centres, measured along the path
    double wide = 0.0;      // m, horizontal
    double tall = 0.0;      // m, vertical; deliberately smaller than wide
    /* How many of them the painter lays out, 0..kGateCount. A gate is drawn while the
       funnel reaches it, not merely while it is within the rung: the rung covers the hull,
       so when the range crosses one of its jumps the far gates stand OUT beyond the hull,
       and there the tangent plane has already stopped answering (#1341). Cutting the ladder
       there keeps it the same instrument as the bar -- ten squares of which the last four
       describe a path the card beside them denies is a path is not the aid the ticket asked
       for. */
    int count = 0;
    /* All in the body's rotating frame, like everything else in this header. Gate n sits at
       base + dir * (step * n) for n = 1..kGateCount -- the first one a step out from the
       threshold, so no gate lies inside the strip's own geometry. */
    glm::dvec3 base = glm::dvec3(0.0);   // the threshold the ladder hangs off
    glm::dvec3 dir = glm::dvec3(0.0);    // up the funnel: unit, kGlideDeg above the deck
    glm::dvec3 ru = glm::dvec3(0.0);     // across the strip, horizontal: the wide axis
    glm::dvec3 rv = glm::dvec3(0.0);     // up, tilted back by the funnel: the tall axis
    /* Which gate this hull is level with, 1..kGateCount, or 0 when it is level with none:
       inside half a step of the threshold (the rung is chosen to reach past the hull, so the
       first gate is ahead of it), OR beyond the cut -- a hull whose own gate stands on
       refused ground, where the rung asks for a gate that gateLadder() declined to lay. The
       painter lights that one and leaves the rest faint, the docking ladder's convention
       (#1146). */
    int nearGate = 0;
};

inline GateLadder gateLadder(const Runway &rw, const glm::dvec3 &hullPos) {
    GateLadder L;
    if(!rw.funnel) return L;
    const glm::dvec3 up = glm::normalize(rw.up);
    glm::dvec3 axis = glm::normalize(rw.axis);
    glm::dvec3 ref;
    /* No measurable end to hang a funnel off (#1287). The gates would stand on a threshold
       the card refuses to name, and #1345's whole rule is that the ladder and the bar either
       both answer or neither does. */
    if(!deckRuler(rw, hullPos - rw.origin, axis, ref)) return L;
    /* `along` and `above` the same way measure() computes them, so the ladder's step and
       the card's figures are measured off the same threshold. */
    const double along = glm::dot(hullPos - ref, axis);
    const double above = glm::dot(hullPos - ref, up);
    if(!planeReaches(ref, hullPos, along, above)) return L;

    /* The funnel's own direction, and the hull's distance ALONG IT rather than the
       instrument's `along`. Gates lie on the slanted line, so the rung the hull is out to is
       counted on that line: a hull 5 km up and 1 km out is along 1000, which would put it at
       gate 10 of a 100 m ladder, while its distance down the funnel is 1260 m and it is
       gate 6 of a 200 m one. Both spellings draw; only one agrees with the gates. */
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

    /* Lay the gates out only as far as the plane answers for THEMSELVES. The rung covers the
       hull, so the gates beyond the hull are there to be counted past, and past the reach
       (#1341) the 3 deg line is no longer a thing to fly -- the card strikes the bar out
       there, so a square standing on ground the instrument beside it refuses is the illusion
       rather than the aid. Judged gate by gate rather than off the hull because the reach is a
       limit on the point's OWN `along` -- 2(R+h)tan(kGlideCdiDeg) -- and a gate beyond the
       hull has a larger one than the hull does. A gate's own height barely moves that
       inequality (probed at 18 km of along: sag 269.9 m at deck level, 269.5 m 1 km up,
       263.4 m 15 km up -- the same verdict throughout), so the cut is about range along the
       deck, not about the line slanting down towards it. A hull 6 km up answers for itself at
       20.9 km while the gate at 25 km does not. */
    for(int gate = 1; gate <= kGateCount; gate++) {
        const glm::dvec3 gp = ref + path * (step * gate);
        if(!planeReaches(ref, gp, glm::dot(gp - ref, axis), glm::dot(gp - ref, up))) break;
        L.count = gate;
    }
    const int n = (int)std::lround(out / step);
    /* n cannot exceed kGateCount: gateStep() picks the rung that covers `out`, so the far
       gate is at or beyond it. Assert rather than clamp -- a clamp would turn a rung-selection
       bug into a gate that simply never lights. The lower half is ordinary: inside half a step
       of the threshold the hull is level with none of them, and `<= L.count` for the same
       reason the painter is told how many to draw -- nothing lights a square that is absent. */
    assert(n <= kGateCount);
    L.nearGate = (n >= 1 && n <= L.count) ? n : 0;
    return L;
}

/* The card's two needles (#1253): each deviation as a fraction of its box's half-width,
   where 1.0 puts the bar ON the edge of the box and the value clamps there. They live HERE
   rather than in the painter for two reasons. The two scales are the whole point of
   kCourseDeg and kGlideCdiDeg, and a draw call in gameui.cpp is out of reach of
   tests/test_hsi.cpp -- with the deflection in that file, kGlideCdiDeg could be set back to
   kGlideDeg and every test would stay green (measured: every tick of the only flight that
   exercises the bar reads 52 deg up, so the bar is clamped and the scale is invisible).
   And the signs fold to FLY TO THE NEEDLE here: a bar sits on the side you steer TOWARD, so
   a hull right of the centreline (offCourseDeg > 0, hsi.h's right-hand rule) draws its bar
   LEFT of centre, and a hull above the authored path draws its bar BELOW centre. That is the
   instrument's convention, not a fact about the geometry, and it is the kind of thing that
   mirrors silently -- so it gets a name and both directions get pinned. */
inline double deflectLat(const Read &r) { return -r.offCourseDeg / kCourseDeg; }
inline double deflectGlide(const Read &r) { return (r.pathDeg - kGlideDeg) / kGlideCdiDeg; }
inline double needleLat(const Read &r) { return std::clamp(deflectLat(r), -1.0, 1.0); }
inline double needleGlide(const Read &r) { return std::clamp(deflectGlide(r), -1.0, 1.0); }

/* Off scale (#1255): the bar is sitting on its box's edge because it was CLAMPED
   there, not because the error is that size. The box is the ruler, so a needle that
   is 2 deg off and one that is 63 deg off draw the same picture -- on a real CDI
   full-scale deflection is itself the signal (the needle pegs, or an off-scale flag
   comes out), and here it was just a slightly thicker box edge. chevronCount is the
   whole mark law: zero means the card draws no mark, and a number is how many
   chevrons go outside the box. [hsi] logs the decision as oslax=/osgly= (the
   outermost chevron's apex) and osln=/osgn= (how many went up) so a case can pin the
   mark rather than the pixels.
   Strictly past full scale: at exactly 1.0 the bar is legitimately on the edge, and
   the chevrons mean "past the edge", which is the one thing the box itself cannot
   say.
   Off-scale on the glidescope is the common case, not the exotic one: a hull that
   starts above a 3 deg funnel is past it for the whole approach (flight/1243-b reads
   cdig=+1.00 on every tick), so the mark has to be cheap to look at or it is noise.
   PRECONDITION: this answers about the two angles, nothing else. A Read that measured
   no strip (why != Measured) still carries pathDeg 0, which is 3 deg off the funnel and
   so reads off-scale -- the card is safe because it only asks where a bar exists, and a
   caller that asks on its own has to gate on the verdict first. */
/* One chevron per doubling of the error past full scale: 1 for barely past the edge,
   2 at 2 full scales, 3 at 4, 4 at 8 and beyond. Log rather than one-per-full-scale
   because 63 deg off is 31.5 scales of localizer and the mark is a glance, not a plot.
   Capped at 4 because that is what the card has room for: the deviation box's edge is
   at 0.30 of the radius and the cardinal letters ride at 0.62, so a fourth mark still
   has air before them and a fifth would be a rung nothing can display. A window the
   player dragged smaller fits fewer, and the painter caps to that as well. The count
   lives HERE rather than in the painter for the same reason needleLat does: a draw
   call in gameui.cpp is out of reach of tests/test_hsi.cpp. */
inline int chevronCount(double deflection) {
    const double d = std::fabs(deflection);
    if(d <= 1.0) { return 0; }
    return std::min(4, 1 + (int)std::floor(std::log2(d)));
}

/* #1272: where the off-scale mark lets go. Entering stays exactly chevronCount's own
   edge (past one full scale); leaving happens a tenth back inside it. The band is a
   fraction of the scale, not an angle, so one law serves both axes: 0.2 deg of course
   error on a 2 deg localizer, 0.1 deg on a 1 deg glidescope. That is also the width of
   what a pilot actually does -- hand-flying the line means sitting ON the edge, and
   without a band the mark appears and vanishes at whatever the control loop's period
   is, which is the worst case: a mark that blinks pulls the eye to the card edge
   every cycle while telling the pilot nothing new. */
inline constexpr double kOffScaleReleaseFrac = 0.9;

/* #1272: the mark's memory. The state lives HERE, in a struct the card owns, rather
   than inside chevronCount, because chevronCount answers a different question -- "how
   off scale is THIS reading" -- and has to keep answering it frame by frame (the tests
   pin that a reading at the line is not off scale, and a latched law could not). The
   instrument is what remembers. It is deliberately not a filter: a reading that really
   leaves the band changes the mark on the frame it arrives, and the count keeps
   following deflection, so the mark cannot freeze at four chevrons while the needle
   comes home. */
struct OffScale {
    bool out = false;
    void reset() { out = false; }
    /* Chevrons to draw for one deflection. While latched but no longer past the line,
       the count floors at one: the mark's whole claim is "past the edge", and one is
       the smallest honest version of that claim. Holding the previous count instead
       would shout four scales of error at a needle sitting on the line. */
    int mark(double defl) {
        const double d = std::fabs(defl);
        if(!out) { out = d > 1.0; }
        else if(d <= kOffScaleReleaseFrac) { out = false; }
        if(!out) { return 0; }
        return std::max(1, chevronCount(defl));
    }
};

/* The game-side entry (#1243): resolve one building's pose law and one hull's COM
   state into the frame measure() wants, and answer the two questions only the world
   can -- is the strip on the body this hull is on, and is it standing on the ground at
   all. Defined in hsi.cpp, where StaticBuilding and Vehicle are complete; everything
   above stays free of both so the unit test links nothing but itself. */
Read situation(Vehicle *hull, const StaticBuilding *pad, double time);

/* The same call for a caller that needs the STRIP, not only the verdict. The approach-gate
   ladder (#1345) is laid from a Runway and the hull's position, and a painter that rebuilt
   either -- the deck's end, an air platform's drift, the hull's state in the spin frame --
   would be drawing a different airfield from the one the card is reading. One call, so the
   gates and the bar are about the same site by construction. */
struct Approach {
    Runway rw;
    Read read;
    GateLadder gates;
    /* The frame rw.origin and hullPos are written in -- the body's spin frame (hsi.cpp). A
       painter works in the render frame and lifts through this rather than picking a frame of
       its own, which is the one way this file's answers can be quietly in the wrong place. */
    Frame *frame = nullptr;
    glm::dvec3 hullPos = glm::dvec3(0.0);
};
Approach approach(Vehicle *hull, const StaticBuilding *pad, double time);

/* Which of the two ranges the card shows (#1285). Each answers a different question, and
   the smaller one always understates what the pilot has to do: the chord goes THROUGH the
   planet once the leg is long enough (Heathrow -> Sydney, 12.40 Mm of it against 17.01 Mm
   of ground), and the arc ignores the descent once the hull is above the field (measured on
   flight/1347-a's dive: 2.36 km of ground under a hull with 6.17 km of sky to fly). So the
   card prints the larger, which is the chord on every approach -- byte for byte what it
   printed before #1285 -- and the ground figure past where the straight line stops being a
   route. On Earth the two cross at 406 km of ground distance at 2 km up, 737 km at 6.6 km and
   951 km at 11 km -- flight/1291-a's 650 km Heathrow -> Frankfurt leg is on the chord side of
   that, 650.2 km of line against 650.0 km of ground -- and they cross EQUAL, so the corner has
   no jump in it; the log carries both and a case can re-derive the choice. */
inline bool arcLonger(const Read &r) { return r.arcM > r.dist; }
inline double shownRangeM(const Read &r) { return arcLonger(r) ? r.arcM : r.dist; }

/* ETA in sim seconds (#1347): the distance the card shows over the rate THAT distance is
   shrinking -- "if this keeps up", which is all a card that knows one speed and one distance
   can honestly say. Refuses with < 0 when there is no such number: no reading, or a hull that
   is not closing. The floor is kTrackFloorMps again because a closing under it is the
   reading's own jitter divided into a range, and the forty-hour ETA that prints out of it
   is a precision the card has no business claiming.
   The pair follows shownRangeM rather than being chosen twice (#1285): on an approach that
   is dist over closing, exactly as #1347 shipped it, and on a leg long enough for the chord
   to run under the planet it is the ground distance over the rate along the ground. What the old pair
   did at 153 deg of central angle was divide 12.40 Mm of chord by the 70 m/s that chord
   closes at and call the arrival 49.8 h out for a 20.5 h leg.
   What does NOT hold: that the two RATES agree where the two ranges cross. They agree only to
   first order in the PATH angle -- closing is the arc rate times cos(gamma), roughly -- so on
   a shallow approach they match (0.23 % at 3 deg, measured on Earth at 6.6 km up where the
   ranges cross at 737 km) and on a steep one the corner steps by 3.7 % at 30 deg, 11 % at 60
   deg, 38 % at 80 deg, with nothing else on the card changing. The DISTANCE has no step (the
   ranges cross equal, above); the estimate does, and it is a wart, not a measurement: at that
   point the hull is neither following the ground nor flying the line. #1351 carries it. */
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
    /* "Out of reach" is the FAR end of planeReaches(): a funnel this strip authored, and a
       tangent plane whose own error now exceeds one full scale of the bar (#1341). The NEAR
       end of the same guard is not that sentence, and the two ends are not separable from
       `along`: planeReaches() refuses at along <= kMeasureFloorM, and along sits at ~0 both
       for a skiff parked 2 m over its own runway (render/1345-c) and for a hull 7.6 km away
       with the deck abeam -- flight/1286-a's bed prints along=0.6 on the row where it crosses
       the threshold's end. Both draw the same struck-out bar, so this is a word for a log
       rather than a mark on the card, but it is the wrong word in opposite directions: "out of
       reach" tells a pilot parked on a strip that the strip has gone away (1345-c caught that
       first version), and "authored" tells a pilot 7 km out that the funnel is answering --
       which flight/1286-a did catch, once: on that bed `along` reads 2.4 m in one run and
       0.6 m in the next, so a word keyed off it goes red or green by where the flight happens
       to end, against a floor of 1.0. That is the other reason `along` cannot be the
       discriminator. What does separate them is distance to the deck against the strip's own
       scale -- 7.6 km or 2 m, on any run. Note that it
       is the 3-D dist, so the boundary is a sphere of radius half around the near point rather
       than a footprint of the deck: a hull 460 m straight above ksc_runway's threshold counts
       as off it. That is deliberate -- past that height the bar is pegged for the same reason
       a far hull's is -- but it is why the word is half a length and not a length. */
    if(r.why == Read::Measured && !r.glideOk && r.dist > r.half) return "outofreach";
    return "authored";
}

/* Whether this row may claim an END at all (#1287), in the word the [hsi] and [gatehud] rows
   share: "chosen" when one threshold is nearer by more than hsi::kEndChoiceDeg's hair,
   "abeam" when it is not. `why=measured end=abeam` is an ordinary row: the range, the place
   mark, the closing and the ETA all still answer -- it is the end-dependent figures (the
   runway number, the side of the centreline, the gate ladder) that refuse. */
inline const char *endToken(const Read &r) { return r.endOk ? "chosen" : "abeam"; }

/* How a verdict is SAID, one table for the token a test greps and the sentence a pilot
   reads (the kDockWhy pattern in vehicle.cpp: two spellings of one refusal is how a
   verdict ends up empty in one place and stale in the other). */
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

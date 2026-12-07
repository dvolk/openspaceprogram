// test_hsi -- the pure heading-and-landing situation math (src/hsi.h, #1243).
// No Bullet, no GL, no Game: the figures the HSI window prints come out of
// hsi::measure(), and this pins them against hand-computed geometry on the SAME
// compass equirect.h gives the HUD's Hdg row (atan2(east, north) from north, as in
// render.cpp:325). The thin end that fills a Runway from a StaticBuilding and a
// hull state lives in hsi.cpp and is covered by the e2e case, which is what pins
// the shipped ksc_runway's actual heading.
//
// Build & run (from repo root): make test_hsi   (or: make test)

#include <cmath>
#include <cstdio>
#include <cstring>
#include <numbers>

#include <glm/glm.hpp>

#include "equirect.h"
#include "hsi.h"
#include "hsi_offscale.h"  // chevronCount, kOffScaleReleaseFrac: the off-scale mark law (#1272)
#include "tchecks.h"

using namespace hsi;

namespace {

const double d2r = std::numbers::pi / 180.0;

/* A strip laid out like the shipped one: a long axis at a named compass azimuth,
   at Kerbin's equator. heading_deg is spun about local up by buildingOrient, and
   which compass azimuth that lands on depends on faceAlong's pick at the site
   (the note in res/data/ksp_launch_sites.json), so the azimuth here is named
   rather than derived -- the chain from a building def to a heading is the e2e's
   job. */
struct Place {
    glm::dvec3 up, east, north;
};

const Place kEquator = []{
    Place p;
    p.up = equirectDir(270.03819 * d2r, 0.34377 * d2r);   // KSC's longitude
    p.east = equirectEast(p.up);
    p.north = equirectNorth(p.up, p.east);
    return p;
}();

/* Unit horizontal direction at a compass azimuth: 0 = north, 90 = east. The
   inverse of what measure() reports, so the tests can state a heading. */
glm::dvec3 azVec(const Place &p, double azDeg) {
    return std::sin(azDeg * d2r) * p.east + std::cos(azDeg * d2r) * p.north;
}

Runway strip(const Place &p, double azDeg, bool funnel = true) {
    Runway rw;
    rw.origin = p.up * 600000.0;   // a radius under the strip; only offsets matter
    rw.up = p.up;
    rw.axis = azVec(p, azDeg);
    rw.funnel = funnel;
    return rw;
}

glm::dvec3 at(const Runway &rw, double along, double up_m = 0.0, double right_m = 0.0) {
    return rw.origin + rw.axis * along + rw.up * up_m
         + glm::cross(rw.up, rw.axis) * right_m;
}

}  // namespace

int main() {
    const Place P = kEquator;
    const Runway rw = strip(P, 95.0);
    const glm::dvec3 up = rw.up;

    printf("== which end, and what it is called ==\n");
    {
        /* Standing off the end whose azimuth is 95 means landing TOWARDS 275 --
           a runway number is the direction of flight it takes, not the direction
           the strip points (#1243's complication: a rocket lands onto a strip and
           an airplane flies along it, so the panel has to name the flight). */
        const Read r = measure(rw, at(rw, 3000.0), glm::dvec3(0.0));
        CHECK_TRUE(r.why == Read::Measured, "3 km along the axis is measurable");
        CHECK_NEAR(r.landHdgDeg, 275.0, 1e-6, "approaching that end means flying 275");
        CHECK_TRUE(r.designation == 28, "275 rounds to 28");
        const Read w = measure(rw, at(rw, -3000.0), glm::dvec3(0.0));
        CHECK_NEAR(w.landHdgDeg, 95.0, 1e-6, "the other end is flown the other way");
        CHECK_TRUE(w.designation == 10, "95 rounds to 10");
        CHECK_NEAR(glm::length(r.course - rw.axis), 0.0, 1e-12,
                   "course points at the hull, so landing flies -course");
        CHECK_NEAR(glm::length(w.course + rw.axis), 0.0, 1e-12,
                   "and flips with the end");
    }

    printf("== straight in on the funnel ==\n");
    {
        /* 3000 m out along the strip, 157.1 m up: atan(157.1/3000) = 3.0 deg, so the
           path reads the authored funnel and the error reads nothing. */
        const Read r = measure(rw, at(rw, 3000.0, 157.1), glm::dvec3(0.0));
        CHECK_NEAR(r.along, 3000.0, 1e-6, "along is the strip distance");
        CHECK_NEAR(r.above, 157.1, 1e-6, "above is height over the deck plane");
        CHECK_NEAR(r.across, 0.0, 1e-9, "on the centreline");
        CHECK_NEAR(r.pathDeg, 3.0, 0.01, "the strip sits 3 deg up: on the funnel");
        CHECK_NEAR(r.glideErr, 0.0, 1.0, "no funnel error");
        CHECK_NEAR(r.offCourseDeg, 0.0, 1e-6, "no localizer deflection");
        CHECK_NEAR(r.dist, std::sqrt(3000.0 * 3000.0 + 157.1 * 157.1), 1e-6,
                   "dist is the straight line, not the strip distance");
    }

    printf("== high, and off to one side ==\n");
    {
        /* 3000 m out, 300 m up, 100 m to the pilot's right. Right = cross(up,
           course), which is north-ish for a strip at 95 deg, so the offset reads
           POSITIVE -- and the needle carries the same sign rather than a screen-
           relative one. */
        const Read r = measure(rw, at(rw, 3000.0, 300.0, 100.0), glm::dvec3(0.0));
        CHECK_NEAR(r.across, 100.0, 1e-6, "across is metres off the centreline, signed right (+)");
        CHECK_NEAR(r.offCourseDeg, std::atan2(100.0, 3000.0) / d2r, 1e-9,
                   "the needle is the angle form of across");
        CHECK(r.offCourseDeg > 0.0, "so a right offset deflects right");
        CHECK_NEAR(r.pathDeg, std::atan2(300.0, 3000.0) / d2r, 1e-9, "300/3000 is 5.7 deg");
        CHECK_NEAR(r.glideErr, 300.0 - 3000.0 * std::tan(kGlideDeg * d2r), 1e-6,
                   "the funnel error is metres above the 3 deg line");
        CHECK(r.glideErr > 140.0, "so 300 m up at 3 km is well high");
    }

    printf("== the other end mirrors the signs ==\n");
    {
        const Read r = measure(rw, at(rw, -3000.0, 300.0, 100.0), glm::dvec3(0.0));
        CHECK_NEAR(r.along, 3000.0, 1e-6, "along is never negative");
        /* at() offsets by the UNFLIPPED axis's right, so the same offset lands on the
           other side of the centreline once measure() picks the far end. */
        CHECK_NEAR(r.across, -100.0, 1e-6, "the same offset is LEFT from the other end");
        CHECK(r.offCourseDeg < 0.0, "and the needle flips with it");
    }

    printf("== the card's needles: scale, clamp, which side ==\n");
    {
        /* needleLat/needleGlide are the two deflections the HSI card draws (#1253). They
           live in hsi.h rather than beside the AddLine they feed so these facts have a test
           at all: a draw call is out of reach here. Both are fractions of the deviation
           box's half-width, so +-1 is the bar ON the edge of its box. The asks are laid out
           on hand-written Reads because the two functions only read the two angles --
           measure()'s own angles are pinned above, and against a hand-stated angle a scale
           can be pinned as an exact number instead of a tolerance. */
        const auto atOff = [](double offDeg) { Read r; r.offCourseDeg = offDeg; return r; };
        const auto atPath = [](double pathDeg) { Read r; r.pathDeg = pathDeg; return r; };

        // FLY TO THE NEEDLE: the bar sits on the side you steer TOWARD, so a hull right of
        // the centreline draws its bar LEFT of centre. A mirror here tells a pilot to steer
        // away from the strip, and every other figure on the card stays plausible.
        CHECK_NEAR(needleLat(atOff(1.0)), -0.5, 1e-12, "1 deg right of centre = half a box LEFT");
        CHECK_NEAR(needleLat(atOff(-1.0)), 0.5, 1e-12, "and the other side mirrors it");
        CHECK_NEAR(needleLat(atOff(0.0)), 0.0, 1e-12, "on the line, on the line");
        // kCourseDeg IS the full scale, as a number: 2 deg off puts the bar on the edge.
        CHECK_NEAR(needleLat(atOff(kCourseDeg)), -1.0, 1e-12, "2 deg = the edge of the box");
        CHECK_NEAR(needleLat(atOff(45.0)), -1.0, 1e-12, "and past it the bar pins, it does not run");
        CHECK_NEAR(needleLat(atOff(-45.0)), 1.0, 1e-12, "in either direction");

        /* The glidescope's full scale is kGlideCdiDeg -- degrees OF DEVIATION from the
           authored path -- and NOT kGlideDeg, the path's own angle. Pinned as bare numbers
           because that is the whole reason a second constant exists: with the path's 3 deg
           as the scale, the row below would read 0.1667 rather than 0.5, and on an approach
           that begins thousands of metres over the funnel the bar sits pinned at the edge of
           its box with no readable part of the flight left (measured on flight/1243-b: every
           tick of that approach reads ~52 deg up). */
        CHECK_NEAR(needleGlide(atPath(kGlideDeg)), 0.0, 1e-12, "on the authored path: centred");
        CHECK_NEAR(needleGlide(atPath(3.5)), 0.5, 1e-12, "1 deg of scale: half up = half a box");
        CHECK_NEAR(needleGlide(atPath(2.5)), -0.5, 1e-12,
                   "under the path draws the bar ABOVE centre, to fly up onto it");
        CHECK_NEAR(needleGlide(atPath(4.0)), 1.0, 1e-12, "1 deg over = the bottom of the box");
        CHECK_NEAR(needleGlide(atPath(52.0)), 1.0, 1e-12, "far over it still ends at the edge");
        CHECK_TRUE(kGlideCdiDeg < kGlideDeg,
                   "a deviation scale cannot be the path's own angle");

        // The law, applied to a real measurement rather than a hand-stated angle: the same
        // 2 deg full scale, off the across= pinned above. Literal 2.0, not kCourseDeg.
        const Read r = measure(rw, at(rw, 3000.0, 300.0, 100.0), glm::dvec3(0.0));
        CHECK(needleLat(r) < 0.0, "a hull right of the centreline, deflected left");
        CHECK_NEAR(needleLat(r), -r.offCourseDeg / 2.0, 1e-12, "measured row, same scale");
        const Read hi = measure(rw, at(rw, 3000.0, 3000.0 * std::tan(3.5 * d2r)),
                                glm::dvec3(0.0));
        CHECK_NEAR(needleGlide(hi), 0.5, 1e-6, "measured 3.5 deg path: half a box below centre");
    }

    printf("== past the edge of the ruler (#1255) ==\n");
    {
        /* The box IS the ruler, which is right up until a needle is more than full scale
           off: 2 deg and 63 deg then draw the same bar on the same edge, and the card says
           nothing about which one it is. deflectLat/deflectGlide are the same fractions
           before the clamp, so the clamp's own reach is visible, and chevronCount is the
           mark law behind the chevrons the card draws outside the box -- zero for no mark,
           a number for how many -- and behind [hsi]'s oslax=/osln=, which is how a case
           sees the mark. */
        const auto atOff = [](double offDeg) { Read r; r.offCourseDeg = offDeg; return r; };
        const auto atPath = [](double pathDeg) { Read r; r.pathDeg = pathDeg; return r; };

        // The sentence the clamped numbers cannot say. These two Reads draw IDENTICALLY and
        // are told apart here, which is the whole fix.
        CHECK_NEAR(needleLat(atOff(kCourseDeg)), needleLat(atOff(63.0)), 0.0,
                   "2 deg off and 63 deg off put the bar in the same pixel");
        CHECK_TRUE(chevronCount(deflectLat(atOff(kCourseDeg))) == 0,
                   "2 deg is full scale, not past it");
        CHECK_TRUE(chevronCount(deflectLat(atOff(63.0))) > 0, "63 is");
        CHECK_TRUE(chevronCount(deflectLat(atOff(kCourseDeg + 0.001))) > 0,
                   "the line is full scale, not a band");

        // The ladder: one chevron per doubling of the error past full scale, and no mark
        // at or inside full scale. One for barely past the edge, two at 2 scales, three at
        // 4, four at 8 and beyond -- log rather than one-per-scale because 63 deg off is
        // 31.5 scales, and capped at four because that is what fits between the deviation
        // box (0.30 of the card radius) and the cardinal letters (0.62).
        CHECK_TRUE(chevronCount(1.0) == 0 && chevronCount(0.99) == 0,
                   "full scale or inside it draws no mark");
        CHECK_TRUE(chevronCount(1.001) == 1, "barely past: one");
        CHECK_TRUE(chevronCount(1.99) == 1, "under 2: one");
        CHECK_TRUE(chevronCount(2.0) == 2, "2 scales: two");
        CHECK_TRUE(chevronCount(3.99) == 2, "under 4: two");
        CHECK_TRUE(chevronCount(4.0) == 3, "4 scales: three");
        CHECK_TRUE(chevronCount(7.99) == 3, "under 8: three");
        CHECK_TRUE(chevronCount(8.0) == 4, "8 scales: four");
        CHECK_TRUE(chevronCount(16.0) == 4 && chevronCount(31.5) == 4 && chevronCount(49.0) == 4,
                   "past the cap: still four, never more");
        // The count follows the bar's sign, not the angle's: the same law for the other
        // side of each axis, and no mark when the axis is inside its scale.
        CHECK_TRUE(chevronCount(deflectLat(atOff(63.0))) == 4, "hull right: bar negative but counted");
        CHECK_TRUE(chevronCount(deflectLat(atOff(-63.0))) == 4, "hull left: bar positive, counted");
        CHECK_TRUE(chevronCount(deflectLat(atOff(0.2))) == 0, "inside the scale: no mark");

        // Which side the mark goes on follows the bar it explains. The side survives the
        // clamp -- only the size of the error is lost, which is what the chevron restores.
        // (A HULL left of the centreline deflects its BAR right of centre, and needleLat is
        // the bar: these signs are the bar's, per the [hsi] convention #1253 settled.)
        CHECK(needleLat(atOff(-63.0)) > 0.0 && deflectLat(atOff(-63.0)) > 0.0,
              "hull left of centre: bar and deflection both positive, i.e. both right");
        CHECK(needleLat(atOff(63.0)) < 0.0 && deflectLat(atOff(63.0)) < 0.0,
              "hull right: both negative, so the side is not the thing the clamp eats");
        CHECK_NEAR(std::fabs(deflectLat(atOff(63.0))), 31.5, 1e-12,
                   "31.5 full scales of error, of which the box draws one");

        // One axis can be past its ruler while the other is comfortably inside it. That is
        // an ordinary approach, not a corner case: flight/1243-b sits ~52 deg over a 3 deg
        // funnel with its localizer near centred for every tick of the flight. Its bar reads
        // exactly 1.0 -- pinned above, twice -- which is the point: the bar cannot say more,
        // so the mark has to be a separate decision.
        CHECK(chevronCount(deflectLat(atOff(0.2))) == 0
              && chevronCount(deflectGlide(atPath(52.0))) == 4,
              "centred left-right and pegged up-down, which is what that approach looks like");
        CHECK(chevronCount(deflectGlide(atPath(kGlideDeg))) == 0, "on the path: no mark");
        CHECK(chevronCount(deflectGlide(atPath(kGlideDeg + kGlideCdiDeg + 0.001))) == 1,
              "one past the scale: one mark");
        CHECK(chevronCount(deflectGlide(atPath(-10.0))) > 0,
              "under the path goes past it too, other side");
        CHECK(needleGlide(atPath(-10.0)) < 0.0, "and the mark follows the bar, not the sign of the angle");
    }

    printf("== the mark holds still (#1272) ==\n");
    {
        /* chevronCount above answers "past the edge?" from one reading, which is exactly
           why a card driven by it blinks: a pilot hand-flying the localizer sits ON the
           edge -- KSC's full scale is 2 deg of course error, and holding a line that
           well is what the instrument is FOR -- so the mark appears and vanishes at the
           control loop's period. OffScale is the card's memory of the law: out past one
           full scale, released a tenth back inside, and in between it holds.
           The band lives in its own struct rather than inside chevronCount so that the
           raw law keeps being testable as asked above -- "the line is full scale, not a
           band" is still true of chevronCount, and a latched version could not say it. */
        const auto atOff = [](double offDeg) { Read r; r.offCourseDeg = offDeg; return r; };
        const auto atPath = [](double pathDeg) { Read r; r.pathDeg = pathDeg; return r; };
        auto defl = [&](double offDeg) { return deflectLat(atOff(offDeg)); };

        OffScale lat;
        CHECK(lat.mark(defl(kCourseDeg)) == 0, "at the line: nothing has come out");
        CHECK(lat.mark(defl(kCourseDeg + 0.001)) == 1, "past it: one chevron");
        /* The fix, in one line: back ON the line -- where the old card would drop the mark
           -- and the held answer keeps it. The count floors at one, not at the previous
           four, because the mark's claim is "past the edge" and one is the smallest
           honest version of that claim at a needle sitting on the line. */
        CHECK(lat.mark(defl(kCourseDeg)) == 1, "held: the band keeps the mark out");
        CHECK(lat.mark(defl(kCourseDeg * 0.95)) == 1, "0.95 scales: still held");
        CHECK(lat.out, "and the latch knows it is out");
        CHECK(lat.mark(defl(kCourseDeg * 0.9 - 0.001)) == 0, "a tenth inside: let go");
        CHECK(!lat.out, "released");
        /* The band has to be a band, not a stuck mark: a big error counts in full, and
           an approach that really comes home turns the mark off in the frames it does. */
        lat.reset();
        CHECK(lat.mark(defl(63.0)) == 4, "31.5 scales of error: four, latch or no latch");
        CHECK(lat.mark(defl(10.0)) == 3, "and the count keeps following the error");
        CHECK(lat.mark(defl(2.0)) == 1, "back at full scale: held at one");
        CHECK(lat.mark(defl(0.4)) == 0, "inside the band: off, and it stays off");
        CHECK(lat.mark(defl(0.4)) == 0, "no mark on a frame that never went past");
        /* Dither across the edge, which is what a hand-flown line actually does. Unguarded,
           that sequence shows the mark on every other frame; the band shows it on all of
           them, and the release at 0.9 is what stops it latching forever. */
        lat.reset();
        int shown = 0, absent = 0;
        for(int i = 0; i < 40; i++) {
            const double deg = (i & 1) ? kCourseDeg - 0.02 : kCourseDeg + 0.02;
            if(lat.mark(defl(deg)) > 0) { shown++; } else { absent++; }
        }
        /* Without the band this is 20 shown / 20 absent -- a mark blinking at the frame
           rate beside the card edge. With it, the one mark that came out stays out. */
        CHECK(shown == 40 && absent == 0, "dithering on the edge: one steady mark");
        lat.reset();
        shown = absent = 0;
        for(int i = 0; i < 40; i++) {
            const double deg = (i & 1) ? kCourseDeg * 1.2 : kCourseDeg * 0.5;
            if(lat.mark(defl(deg)) > 0) { shown++; } else { absent++; }
        }
        CHECK(shown == 20 && absent == 20,
              "a real swing across the band still moves the mark -- this is not a filter");
        /* The other axis obeys the same law on its own scale: the band is a fraction of
           full scale, so 0.1 deg on a 1 deg glidescope, not a copy of the localizer's. */
        OffScale glide;
        CHECK(glide.mark(deflectGlide(atPath(kGlideDeg + kGlideCdiDeg + 0.001))) == 1,
              "glidescope: out past its own scale");
        CHECK(glide.mark(deflectGlide(atPath(kGlideDeg + kGlideCdiDeg * 0.95))) == 1, "held");
        CHECK(glide.mark(deflectGlide(atPath(kGlideDeg + kGlideCdiDeg * 0.9 - 0.001))) == 0,
              "released, on the glidescope's scale rather than the localizer's");
        CHECK(!glide.out, "and the two axes latch independently");
    }

    printf("== a deck is a segment, not a point ==\n");
    {
        /* The site's origin stands at the MIDDLE of a long strip (height_m is the
           origin above terrain, and runway.obj is x +-450), so a ruler laid from the
           origin tells a hull 500 m from the threshold that it is 950 m out (#1246). */
        Runway rwy = strip(P, 95.0);
        rwy.half = 450.0;
        const Read a = measure(rwy, at(rwy, 950.0, 157.1), glm::dvec3(0.0));
        CHECK_NEAR(a.along, 500.0, 1e-6, "along starts at the threshold, not the middle");
        CHECK_NEAR(a.dist, std::sqrt(500.0 * 500.0 + 157.1 * 157.1), 1e-6,
                   "and so does the straight line");
        CHECK_NEAR(a.pathDeg, std::atan2(157.1, 500.0) / d2r, 1e-9,
                   "the glidescope stands at the threshold too");
        CHECK_NEAR(a.glideErr, 157.1 - 500.0 * std::tan(kGlideDeg * d2r), 1e-6,
                   "so does the funnel error");
        /* Inside the deck's own length the reference point walks with the hull, so the
           readout never goes negative and the angles never fold past abeam. */
        const Read b = measure(rwy, at(rwy, 200.0, 30.0), glm::dvec3(0.0));
        CHECK_NEAR(b.along, 0.0, 1e-12, "inside the deck there is nothing out in front");
        CHECK_NEAR(b.dist, 30.0, 1e-6, "and dist is the drop to the deck");
        CHECK_NEAR(b.pathDeg, 90.0, 1e-6, "the deck is below, not ahead");
        /* Standing anywhere on it is standing on it, whatever the origin says -- which
           is the state a point-pad ruler got wrong at the far end of a strip. */
        CHECK_TRUE(measure(rwy, at(rwy, 450.0, 0.2), glm::dvec3(0.0)).why == Read::AtDeck,
                   "on the deck at the far threshold: refused");
        // The end chosen is still the hull's side, threshold and all.
        const Read w = measure(rwy, at(rwy, -950.0), glm::dvec3(0.0));
        CHECK_NEAR(w.along, 500.0, 1e-6, "the other end has its own threshold");
        CHECK_NEAR(w.landHdgDeg, 95.0, 1e-6, "and is flown the other way");
        // A pad that authors no length is a point, and nothing above moved it.
        const Read p0 = measure(rw, at(rw, 950.0, 157.1), glm::dvec3(0.0));
        CHECK_NEAR(p0.along, 950.0, 1e-6, "half = 0 keeps the point-pad ruler");
    }

    printf("== closing and sink are deck-relative ==\n");
    {
        const glm::dvec3 pos = at(rw, 3000.0, 300.0);
        // Flying in along the strip at 100 m/s and dropping at 5: +100 closing, +5 sink.
        const Read r = measure(rw, pos, -rw.axis * 100.0 - up * 5.0);
        CHECK_NEAR(r.closing, 100.0, 0.05, "closing on the deck");
        CHECK_NEAR(r.sink, 5.0, 1e-9, "sinking");
        // The same hull flying away reads negative.
        const Read a = measure(rw, pos, rw.axis * 100.0 + up * 5.0);
        CHECK(a.closing < -99.0, "receding");
        CHECK(a.sink < -4.9, "climbing");
        /* A deck that moves: a hull riding the wind with a balloon platform is at rest
           relative to its strip, whatever the rotating frame says (buildingair.h puts
           an air platform's pose law in that same frame). */
        Runway air = rw;
        air.vel = P.east * 86.29;
        const Read s = measure(air, pos, P.east * 86.29);
        CHECK_NEAR(s.closing, 0.0, 1e-9, "deck velocity cancels");
        CHECK_NEAR(s.sink, 0.0, 1e-9, "and so does the sink");
        CHECK_TRUE(not s.tracking, "with no motion there is no ground track");
    }

    printf("== the ground track against the strip ==\n");
    {
        const glm::dvec3 pos = at(rw, 3000.0, 300.0);
        // Dead straight in: the track equals the landing heading, so 0 error.
        const Read r = measure(rw, pos, -rw.axis * 100.0);
        CHECK_TRUE(r.tracking, "100 m/s of ground speed has a direction");
        /* 1e-2, not 1e-6, and the gap is the thing itself: the track is read in the hull's
           plane (#1289) while landHdgDeg is the strip's own, and at 3 km on the 600 km body
           this fixture stands the two planes 0.29 deg apart, which moves this azimuth by
           0.0017 deg -- measured, not guessed, and pinned at degrees in the big-body block
           below where the same choice is what a pilot reads. */
        CHECK_NEAR(r.trackErrDeg, 0.0, 1e-2, "tracking the centreline");
        /* The same figure as a bearing, which is what the card plots the crab dot at:
           straight in means the dot sits exactly on the strip's own heading, and a card
           that used trackErrDeg for it would put the dot at the top of the rose no
           matter where the strip was. */
        CHECK_NEAR(r.trackDeg, r.landHdgDeg, 1e-2, "straight in: the track IS the landing heading");
        /* Turned 10 deg to the right of straight-in. Built on the perpendicular so
           the ask is exact rather than tan-close. */
        const glm::dvec3 right = glm::cross(rw.up, rw.axis);
        const glm::dvec3 trk = -rw.axis * std::cos(10.0 * d2r)
                            + right * std::sin(10.0 * d2r);
        const Read t = measure(rw, pos, trk * 100.0);
        CHECK_NEAR(t.trackErrDeg, 10.0, 1e-2, "10 deg right of straight-in");
        CHECK_NEAR(t.trackDeg, t.landHdgDeg + 10.0, 1e-2, "and the bearing agrees with the error");
        // A parked hull has jitter, not a heading.
        const Read q = measure(rw, pos, P.east * 0.4);
        CHECK_TRUE(not q.tracking, "below the floor there is no track to report");
    }

    printf("== the way to the place (#1286) ==\n");
    {
        /* bearDeg is the direction the deck LIES, which the card now draws -- and it is a
           different fact from landHdgDeg, the direction a landing at the approached end is
           FLOWN. A player who read the card's yellow stroke as "where the airport is" got
           Heathrow -> Frankfurt wrong by 97 deg, so the marks that answer the two questions
           have to be pinned apart. The strip here runs azimuth 95, and `right` is
           cross(up, axis) at azimuth 5 (the across= block above pins that handedness). */
        const Read in = measure(rw, at(rw, 3000.0), glm::dvec3(0.0));
        /* 275, the reciprocal of the strip's azimuth 95 -- to a hundredth, not to a
           millionth. bearDeg is taken in the HULL's plane and landHdgDeg in the deck's, and
           over 3 km out at KSC's lat 0.34 those two frames are 0.0016 deg apart (convergency
           is delta-lon times sin-lat, and 3 km of Kerbin is 0.29 deg of longitude). The
           block below is where that gap is pinned rather than tolerated; here it is why the
           tolerance is 0.01 and not 1e-6. */
        CHECK_NEAR(in.bearDeg, 275.0, 0.01, "3 km out along the axis, the deck lies 275");
        CHECK_NEAR(in.bearDeg, in.landHdgDeg, 0.01,
                   "flying straight in, the way there and the way a landing is flown agree");

        /* Abeam is where the two come apart: 3 km off the SIDE of the strip, 10 m along it.
           The deck lies 185 (the reciprocal of `right`'s azimuth 5, pulled round by the 10 m
           of along-offset), while a landing at the end measure() chose is flown at 275. The
           card that had one mark drew one of these and a pilot took it for the other. */
        const Read abeam = measure(rw, at(rw, 10.0, 0.0, 3000.0), glm::dvec3(0.0));
        CHECK_NEAR(abeam.bearDeg, 185.19, 0.05, "the deck lies back the way `right` came");
        CHECK_NEAR(abeam.landHdgDeg, 275.0, 1e-6, "while a landing here is flown along the strip");
        CHECK_NEAR(std::fabs(wrapSignedDeg(abeam.bearDeg - abeam.landHdgDeg)), 89.81, 0.05,
                   "the two marks are near enough perpendicular, which is the bug");

        /* The ruler walks to the THRESHOLD, so the mark points at the end being flown and
           not at the middle the site is centred on: 950 m out along a 900 m strip and 1000 m
           to the side gives -(axis*500 + right*1000) once the reference has walked 450 m
           inward, against -(axis*950 + right*1000) if it had stayed put. 211.6 or 228.6 --
           17 deg apart, which is a lot of heading to be off by at 1 km. */
        Runway rwy = strip(P, 95.0);
        rwy.half = 450.0;
        const Read thr = measure(rwy, at(rwy, 950.0, 0.0, 1000.0), glm::dvec3(0.0));
        CHECK_NEAR(thr.bearDeg, 275.0 - std::atan2(1000.0, 500.0) / d2r, 0.05,
                   "the mark is the way to the threshold, not to the strip's middle");

        /* Over the deck there is no way to it: the place is BELOW, and an azimuth taken out
           of the horizontal component is jitter. The mark is absent rather than parked at
           north, the way the crab dot is absent below kTrackFloorMps. */
        const Read over = measure(rwy, at(rwy, 0.0, 100.0), glm::dvec3(0.0));
        CHECK_TRUE(over.why == Read::Measured, "100 m over the middle is still measurable");
        CHECK_TRUE(!over.placeOk, "and still has no bearing: the deck is underfoot");

        /* The floor sits on the HORIZONTAL, not on the 3-D distance. A hull 120 m above the
           reference point and 5 m off the centreline is measurable, and its line to the deck
           is 120 m long -- which is why kMeasureFloorM lets it through. As a bearing that 5
           m is a lateral offset: the mark would sit hard right of the strip and hard left of
           it on the next pass, for an airport that has not moved. kBearFloorM keeps an offset
           that size off the rose, and the 30 m hull below keeps the floor from being set
           somewhere silly above it. */
        const Read high = measure(rwy, at(rwy, 0.0, 120.0, 5.0), glm::dvec3(0.0));
        CHECK_TRUE(high.why == Read::Measured, "120 m up and 5 m aside is still a reading");
        CHECK_TRUE(high.dist > 100.0, "and it clears the DISTANCE floor ten times over");
        CHECK_TRUE(!high.placeOk, "but its HORIZONTAL is 5 m, which is not a direction");
        /* And a real offset gets its mark back: 30 m off the centreline at deck level, in the
           direction the strip's `right` side came from. */
        const Read aside = measure(rwy, at(rwy, 0.0, 0.0, 30.0), glm::dvec3(0.0));
        CHECK_TRUE(aside.placeOk, "30 m aside is a direction");
        CHECK_NEAR(aside.bearDeg, 185.0, 0.05, "and it points back at the deck, off the strip");
        CHECK_TRUE(measure(rwy, at(rwy, 3000.0, 157.1), glm::dvec3(0.0)).placeOk,
                   "out on approach it does");
    }

    printf("== that bearing is taken at the HULL, not at the deck ==\n");
    {
        /* Rotating-frame positions are body-centred, so a ground point's vertical is its own
           radius and two ground points' horizontal planes are not parallel. At lat 51 over
           the 650 km of Heathrow -> Frankfurt the two differ by ~7 deg of meridian
           convergence: a mark drawn from the DECK's plane leads a pilot 80 km past the field
           while looking exactly right on the card.
           No Kerbin test can see this. KSC sits at lat 0.34, where sin(lat) is 0.006, so
           convergency is 0.0022 deg on a 4 km approach and still only 0.41 deg at 650 km --
           the planet here has to be a big one and the two points far apart, which is also
           the case the mark was added for. */
        constexpr double R = 6371000.0;
        const double lon1 = -0.45 * d2r, lat1 = 51.47 * d2r;   // the hull: Heathrow
        const double lon2 = 8.57 * d2r, lat2 = 50.03 * d2r;    // the deck: Frankfurt
        const glm::dvec3 upD = equirectDir(lon2, lat2);
        const glm::dvec3 hp = equirectDir(lon1, lat1) * R;      // the hull's own place
        Runway far;
        far.origin = upD * R;
        far.up = upD;
        far.axis = equirectEast(upD);      // a strip running east-west; its own line is not
                                           // what is under test, only its place
        far.funnel = false;
        const Read r = measure(far, hp, glm::dvec3(0.0));
        CHECK_TRUE(r.why == Read::Measured && r.placeOk, "a 650 km reading is a reading");

        /* The textbook initial bearing of the great circle between the two, written out here
           rather than read back from measure(), so the pin is a second opinion over the same
           sphere rather than the same formula twice. */
        const double expect = wrapAngleToPositive(std::atan2(
            std::sin(lon2 - lon1) * std::cos(lat2),
            std::cos(lat1) * std::sin(lat2)
              - std::sin(lat1) * std::cos(lat2) * std::cos(lon2 - lon1))) / d2r;
        CHECK_NEAR(r.bearDeg, expect, 1e-6, "the mark is a great circle's initial bearing");

        /* And the deck's plane -- which is the plane along/across/above are resolved in --
           is NOT within that tolerance. Spelled out so the pin above cannot be passing by
           luck: on this pair the two answers differ by degrees, and the one the rose needs
           is the one measure() gives. */
        const glm::dvec3 eastD = equirectEast(upD), northD = equirectNorth(upD, eastD);
        const glm::dvec3 atDeck = projectVecOntoPlane(far.origin - hp, upD);
        const double deckFrame = wrapAngleToPositive(
            std::atan2(glm::dot(atDeck, eastD), glm::dot(atDeck, northD))) / d2r;
        CHECK(std::fabs(wrapSignedDeg(r.bearDeg - deckFrame)) > 3.0,
              "measuring at the deck is degrees wrong here, and the test would say so");
        CHECK_NEAR(r.dist, glm::length(hp - far.origin), 1e-6,
                   "and it is the same straight line the card's DME prints");
    }

    printf("== the ground track is taken at the HULL too (#1289) ==\n");
    {
        /* The crab dot rides the rose, and the rose turns by g.hud.view.heading, which
           render.cpp reads AT THE HULL. So the track has to be an azimuth in the hull's own
           horizontal plane -- the argument #1286 settled for bearDeg, applied to the other
           mark on the same card. Until this it was resolved in the DECK's plane, which at
           Kerbin's lat 0.34 is the same plane to 0.002 deg and at Heathrow -> Frankfurt is
           ~7 away. Same fixture, same reason: no Kerbin test can see the difference. */
        constexpr double R = 6371000.0;
        const double lon1 = -0.45 * d2r, lat1 = 51.47 * d2r;   // the hull: Heathrow
        const double lon2 = 8.57 * d2r, lat2 = 50.03 * d2r;    // the deck: Frankfurt
        const glm::dvec3 upD = equirectDir(lon2, lat2);
        const glm::dvec3 hp = equirectDir(lon1, lat1) * R;
        Runway far;
        far.origin = upD * R;
        far.up = upD;
        far.axis = equirectEast(upD);      // east-west at the deck; only its place matters
        far.funnel = false;

        const glm::dvec3 upH = glm::normalize(hp);
        const glm::dvec3 eastH = equirectEast(upH), northH = equirectNorth(upH, eastH);
        const glm::dvec3 eastD = equirectEast(upD), northD = equirectNorth(upD, eastD);
        /* Hand-built tracks, stated as bearings rather than read back out of measure(), so
           the answer does not come from the formula under test. */
        const auto deckAz = [&](glm::dvec3 v) {
            const glm::dvec3 p = projectVecOntoPlane(v, upD);
            return wrapAngleToPositive(std::atan2(glm::dot(p, eastD), glm::dot(p, northD))) / d2r;
        };

        /* Due east AS THE HULL MEANS IT. That velocity is not level at the deck, which is
           the whole point: the two frames disagree by degrees here. */
        const Read e = measure(far, hp, eastH * 100.0);
        CHECK_TRUE(e.tracking, "100 m/s over the ground has a direction");
        CHECK_NEAR(e.trackDeg, 90.0, 1e-9, "the hull's own east reads 090 on the rose");
        CHECK(std::fabs(wrapSignedDeg(deckAz(eastH * 100.0) - 90.0)) > 3.0,
              "the deck's plane says something else by degrees, so the pin above has teeth");
        /* Due north, the other way round, and wrapped the way the card wants it. */
        const Read n = measure(far, hp, northH * 100.0);
        CHECK_NEAR(std::fabs(wrapSignedDeg(n.trackDeg)), 0.0, 1e-9, "the hull's own north is 360/0");
        /* The two marks on the card have to agree with each other: a hull flying AT the
           place puts its drift dot on the place mark. bearDeg and trackDeg are computed by
           different lines of measure(), so this is a real cross-check rather than one number
           printed twice -- and it is the claim the pilot actually relies on at range. */
        const Read st = measure(far, hp, glm::dvec3(0.0));
        const glm::dvec3 toward = glm::normalize(projectVecOntoPlane(far.origin - hp, upH));
        const Read fly = measure(far, hp, toward * 100.0);
        CHECK_NEAR(fly.trackDeg, st.bearDeg, 1e-9, "flying the mark puts the dot on the mark");
        CHECK(std::fabs(wrapSignedDeg(deckAz(toward * 100.0) - st.bearDeg)) > 3.0,
              "and in the deck's frame that same hull would read its dot off the mark");
        /* A runway's heading stays the DECK'S, which is the half of this the issue asks to
           keep: runway 27 is a property of the strip, not of who is looking at it, so the
           crab figure is the hull's track against the deck's heading. The end under test is
           the west one -- the hull stands off Heathrow, which is west of Frankfurt -- so
           landing on it means flying east, which is 090 in the deck's own basis. */
        CHECK_NEAR(fly.landHdgDeg, 90.0, 1e-9, "east-west at the deck is 09, in the deck's plane");
        const double axisHullFrame = wrapAngleToPositive(std::atan2(
            -glm::dot(far.axis, eastH), -glm::dot(far.axis, northH))) / d2r;
        CHECK(std::fabs(wrapSignedDeg(fly.landHdgDeg - axisHullFrame)) > 3.0,
              "reading the strip's axis in the hull's plane would be degrees wrong");
        /* Which leaves a figure worth naming: a hull flying straight AT the field still reads
           degrees of crab here, because it is comparing a hull-frame track with a deck-frame
           heading across 650 km of curved ground. That is convergency, not sideslip, and it
           is the price of the runway's heading being the strip's own. */
        CHECK(std::fabs(fly.trackErrDeg) > 3.0,
              "straight at the field, still degrees of crab: the convergency, on purpose");
        /* closing and sink stay deck figures (#1289 asks for this to be written down, so it
           is pinned as well as commented): a hull level AT THE HULL is not level through the
           deck's plane, and the readout says the deck's answer -- which over this range is
           metres per second, not nothing. */
        CHECK_NEAR(e.sink, -glm::dot(eastH * 100.0, upD), 1e-9, "sink is through the deck's plane");
        CHECK(std::fabs(e.sink) > 1.0, "and that is not a rounding: a tangent plane is not a sphere");
    }

    printf("== refusals ==\n");
    {
        const Read d = measure(rw, rw.origin + up * 0.2, glm::dvec3(0.0));
        CHECK_TRUE(d.why == Read::AtDeck, "on the deck: no ruler to read");
        CHECK_NEAR(d.along, 0.0, 1e-12, "and no figures behind the refusal");
        /* Refusing for proximity is not a verdict about the funnel. The reach rule never ran
           on this row, so glideOk keeps the site's own answer and the card's funnel= says
           "authored" for the runway it is standing on rather than the lie that a perfectly
           ordinary strip had stopped reaching it. */
        CHECK_TRUE(d.glideOk == rw.funnel, "a hull on the deck is not told the funnel is out of reach");
        // Just over the floor is measurable, and the boundary is one answer either way.
        CHECK_TRUE(measure(rw, rw.origin + rw.axis * kMeasureFloorM * 1.01,
                           glm::dvec3(0.0)).why == Read::Measured,
                   "past the floor it measures");
    }

    printf("== a site with no funnel says nothing about a path ==\n");
    {
        const Runway pad = strip(P, 95.0, false);   // a space-port pad: a rocket comes down a curve
        const Read r = measure(pad, at(pad, 3000.0, 300.0), glm::dvec3(0.0));
        CHECK_NEAR(r.glideErr, 0.0, 1e-12, "no funnel authored, no funnel error printed");
        CHECK_NEAR(r.pathDeg, 5.71, 0.01, "while the distance-free angle still reads");
        /* The card flags its glidescope bar rather than parking it mid-box, and that
           needs the site's answer in Read -- not hasFlag() asked again on the way to the
           screen, which is how two spellings of one fact start disagreeing. */
        CHECK_TRUE(not r.funnel, "the refusal carried out of the Runway");
        CHECK_TRUE(not r.glideOk, "and a site with no funnel has no reach either");
        CHECK_TRUE(measure(strip(P, 95.0), at(pad, 3000.0, 300.0), glm::dvec3(0.0)).funnel,
                   "and the authored funnel carries out the same way");
    }

    printf("== the funnel's reach: a tangent plane stops answering (#1341) ==\n");
    {
        /* A 3 deg funnel is a plane laid through the threshold. Everything measure() says
           about "above the path" is therefore said IN THAT PLANE, which is fine for a few km
           and a fiction at a few hundred: a plane tangent to a sphere stands off it rather
           than hugging it, rising rho(1 - cos theta) ABOVE the ground it is over, so a hull
           that holds the plane's height is quietly climbing away from the surface. By the
           653 km of Heathrow -> Frankfurt the plane is 33.5 km in the air -- which is where
           flight/1291-a's row got `above=-25609`, `cdig=-1.00`, `osgn=4` for a hull standing
           8000 m up. The rule measure() applies is the bar's own ruler: answer while the
           plane's error stays inside ONE full-scale deflection at this distance,
           `along * tan(kGlideCdiDeg)`.
           Nothing here asks the code what its boundary is. On a tangent placement (at()) the
           error is a^2 / 2(R+h) and the full scale is a*t, t = tan(kGlideCdiDeg), so the edge
           solves to a* = 2(R+h)t / (1 - t^2) -- worked out by hand below: 20973 m at Kerbin's
           600 km and 222.5 km on Earth's 6371 km, for a hull ON the centreline. It is a ratio
           on along, not a distance, so a hull to one side runs out of bar sooner. */
        constexpr double R = 600000.0;
        const double t = std::tan(kGlideCdiDeg * d2r);
        const double h = 600.0;
        const double aStar = 2.0 * (R + h) * t / (1.0 - t * t);
        CHECK_NEAR(aStar, 20973.4, 0.2, "the boundary this law puts on Kerbin");
        const Runway ks = strip(P, 95.0);
        CHECK_TRUE(measure(ks, at(ks, 3000.0, h), glm::dvec3(0.0)).glideOk,
                   "an ordinary approach keeps its bar");
        CHECK_TRUE(measure(ks, at(ks, aStar * 0.98, h), glm::dvec3(0.0)).glideOk,
                   "just inside the edge, answered");
        CHECK_TRUE(not measure(ks, at(ks, aStar * 1.02, h), glm::dvec3(0.0)).glideOk,
                   "just outside it, refused");
        /* 24 km is refused, and would be ANSWERED if the reach used the funnel's own 3 deg
           rather than the bar's 1 deg scale -- kGlideCdiDeg's whole reason to exist. */
        CHECK_TRUE(not measure(ks, at(ks, 24000.0, h), glm::dvec3(0.0)).glideOk,
                   "24 km out is a bar wrong by more than it can show");
        /* Where the refusal comes from, recomputed out of the numbers this fixture was built
           from rather than out of the vectors measure() keeps: a hull 24 km along a horizontal
           axis and h above a deck at R + h stands sqrt((R+h)^2 + 24000^2) off the body's
           centre, so its radial height exceeds the deck's by 479.3 m. above= reads h exactly,
           so the plane stands 479.3 m ABOVE the ground it is over. Same geometry through
           different arithmetic; what that buys is the sign and the size, which is what the
           whole rule turns on. */
        const glm::dvec3 hull = at(ks, 24000.0, h);
        const Read off24 = measure(ks, hull, glm::dvec3(0.0));
        const double rho = std::sqrt((R + h) * (R + h) + 24000.0 * 24000.0);
        CHECK_NEAR((rho - R) - off24.above, 479.3, 0.1,
                   "the plane stands 479 m off the ground at 24 km, not nothing");
        CHECK_NEAR(rho * (1.0 - (R + h) / rho), (rho - R) - off24.above, 1e-9,
                   "and rho(1 - cos theta) is that same stand-off taken by angle");
        /* A hull flying the plane's height at 24 km is 1079 m off the ground, and the card
           says nothing about it: 479 m of plane against a full scale of 419 m, so out there
           the bar is the less accurate altimeter of the two. */
        CHECK(rho - (R + h) > 24000.0 * t, "more than one full scale of the bar, so refused");

        /* A shipped strip has a deck to stand on, and the ruler starts at its THRESHOLD
           (#1246), so the same algebra moves the edge: a* is the half=0 answer, and a strip of
           half-length h* brings it in by 2*h* -- 20073 m rather than 20973 at ksc_runway's 450,
           measured 20073.2 on the law. The (|ref| - |origin|) term inside the stand-off is a
           further 0.17 m of stand-off, about 10 m of edge: pinned below, at the thinnest margin
           in this file, because "just measure it from the origin" is otherwise an invisible
           simplification rather than a change anybody can see. */
        {
            Runway deck = ks;
            deck.half = 450.0;                       // ksc_runway's own length
            const double deckStar = aStar - 900.0;
            CHECK_NEAR(deckStar, 20073.4, 0.5, "the edge a 900 m strip puts on Kerbin");
            CHECK_TRUE(measure(deck, at(deck, deckStar * 0.98 + 450.0, h), glm::dvec3(0.0)).glideOk,
                       "just inside it, answered");
            CHECK_TRUE(not measure(deck, at(deck, deckStar * 1.02 + 450.0, h), glm::dvec3(0.0)).glideOk,
                       "just outside it, refused");
            CHECK_TRUE(measure(ks, at(ks, deckStar * 1.02, h), glm::dvec3(0.0)).glideOk,
                       "the same along answers on a point strip: the deck is the difference");
            CHECK_TRUE(measure(deck, at(deck, 20070.0 + 450.0, h), glm::dvec3(0.0)).glideOk,
                       "3 m short of the edge, and only because the ruler starts at the threshold");
            /* Inside the deck's length the reference point walks with the hull, so along is 0
               there by construction and the ratio has no denominator at all. */
            CHECK_TRUE(not measure(deck, at(deck, 200.0, 300.0, 5000.0), glm::dvec3(0.0)).glideOk,
                       "200 m in from the middle of a 900 m deck: no extension line, no answer");
        }
        /* Off the centreline the rule is a ratio on along, not a distance: the stand-off
           follows the hull's GROUND distance while the full scale is only along * t. The same
           20 km of along, measured two ways -- dead ahead the plane stands 333 m off the
           ground against a full scale of 349 m, so it answers; 12 km to one side it stands
           453 m off against the same 349 m, so it does not. Being abeam a strip has always
           meant a pegged glidescope (pathDeg is near +-90 there), and this is the rule saying
           so instead of drawing one. flight/1286-a's bed is this case. */
        CHECK_TRUE(measure(ks, at(ks, 20000.0, h, 0.0), glm::dvec3(0.0)).glideOk,
                   "20 km dead ahead: 333 m of plane, 349 m of scale, answered");
        CHECK_TRUE(not measure(ks, at(ks, 20000.0, h, 12000.0), glm::dvec3(0.0)).glideOk,
                   "the same along with 12 km of cross-track: refused");
        /* And the floor's teeth, stated as the case it refuses: a hull 5 km straight UP from
           the middle of the strip is dead on the localizer and its curvature residual is 0,
           so the bare ratio would answer it -- as if hovering over a runway counted as flying
           a 3 deg path. pathDeg reads 90 deg there, which is the tell that there is no line. */
        CHECK_NEAR(measure(ks, at(ks, 0.0, 5000.0), glm::dvec3(0.0)).pathDeg, 90.0, 1e-9,
                   "straight up over the strip, not down a funnel");
        CHECK_TRUE(not measure(ks, at(ks, 0.0, 5000.0), glm::dvec3(0.0)).glideOk,
                   "and the rule declines rather than comparing 0 against 0");
        /* The floor's teeth, at the range where the bare ratio WOULD answer: 0.5 m out along
           the extension line and 5 km up puts the hull 2e-7 m off the plane against a full
           scale of 0.009 m, so the comparison comes out "on the path" on numbers that are all
           rounding. Under kMeasureFloorM the strip has no ruler at all, and an instrument that
           answers from rounding is worse than one that says it cannot look. */
        CHECK_TRUE(not measure(ks, at(ks, 0.5, 5000.0), glm::dvec3(0.0)).glideOk,
                   "half a metre along is under the ruler, not on the path");
        CHECK_TRUE(measure(ks, at(ks, 2000.0, 5000.0), glm::dvec3(0.0)).glideOk,
                   "and 2 km along, same height, is a real answer about the same plane");

        /* The reach scales with the body, which a fixed distance in the code would not. Same
           Earth fixture as the two frame tests: 100 km on that planet answered, 300 km and
           anything cross-country refused. */
        constexpr double RE = 6371000.0;
        const glm::dvec3 upD = equirectDir(8.57 * d2r, 50.03 * d2r);   // Frankfurt
        Runway em;
        em.origin = upD * RE;
        em.up = upD;
        em.axis = equirectEast(upD);
        em.funnel = true;
        CHECK_TRUE(measure(em, em.origin + em.axis * 100000.0 + upD * 300.0,
                           glm::dvec3(0.0)).glideOk,
                   "100 km out on Earth is still an answer");
        CHECK_TRUE(not measure(em, em.origin + em.axis * 300000.0 + upD * 300.0,
                               glm::dvec3(0.0)).glideOk,
                   "300 km out is not");
        const glm::dvec3 heathrow = equirectDir(-0.45 * d2r, 51.47 * d2r) * RE;
        const Read r653 = measure(em, heathrow, glm::dvec3(0.0));
        CHECK_TRUE(r653.why == Read::Measured && not r653.glideOk,
                   "and a 653 km leg -- the distance this ticket was filed at -- is refused");
        /* Not the game's figure for that leg: this hull sits at the deck's own radius, so the
           raw tangent-plane error here is tens of km, larger than flight/1291-a's -25.6 km for
           a hull at 8000 m. What is pinned is that the Read keeps the number while refusing to
           draw a bar out of it. */
        CHECK(std::fabs(r653.glideErr) > 20000.0,
              "the raw figure stays in the Read, huge, because it measures a plane");
    }

    printf("== the approach ladder hangs off the funnel (#1345) ==\n");
    {
        /* Ten squares laid along the funnel, the docking ladder's shape at the scale an
           aircraft covers in seconds. What this section pins is that they are a MEASUREMENT
           rather than a decoration: each gate sits on the same 3 deg line the card draws a
           glidescope error against, each is inside the reach #1341 put on that line, and the
           step comes off a short decimal ladder so it jumps rather than sliding every frame.
           The placement never asks gateLadder() what it thinks -- the gates are checked
           against measure(), which is the instrument's own law. */
        const Runway ks = strip(P, 95.0);
        Runway deck = ks; deck.half = 450.0;   // like the shipped ksc_runway
        const double tg = std::tan(kGlideDeg * d2r);
        auto onPath = [&](double s) {
            return ks.origin + glm::normalize(ks.axis + ks.up * tg) * s;
        };

        printf("-- what refuses --\n");
        Runway pad = ks; pad.funnel = false;
        CHECK_TRUE(not gateLadder(pad, at(pad, 3000.0, 300.0)).valid,
                   "a space-port pad authors no funnel: a rocket comes down a curve");
        CHECK_TRUE(not gateLadder(deck, at(deck, 200.0, 300.0)).valid,
                   "over the deck's own length there is no extension line to lay gates on");
        CHECK_TRUE(not gateLadder(ks, at(ks, 0.0, 300.0, 3000.0)).valid,
                   "3 km abeam, the ruler has nothing to measure out along");
        /* The bar and the gates ask ONE question (planeReaches), so a hull the card strikes
           out cannot get a ladder. Diverging here would put a physical path in the world that
           the instrument in the same frame calls a fiction. */
        const glm::dvec3 far = at(ks, 24000.0, 600.0);
        CHECK_TRUE(not measure(ks, far, glm::dvec3(0.0)).glideOk
                && not gateLadder(ks, far).valid,
                   "24 km out: no bar and no gates, from the same refusal");
        /* The boundary itself, at the metre the deck fixture flips on: 20073 m out from
           ksc_runway's threshold is the crossing of a 1 deg scale with a tangent plane that
           stands 349 m off the ground there. */
        CHECK_TRUE(gateLadder(deck, at(deck, 20073.0 + deck.half, 600.0)).valid,
                   "20073 m out the ladder is still laid");
        CHECK_TRUE(not gateLadder(deck, at(deck, 20074.0 + deck.half, 600.0)).valid,
                   "one metre further it is not, at the same boundary the bar strikes out");

        printf("-- the step is a ladder, not a slide --\n");
        /* Straddled by a metre rather than landed on the boundary: which way an exact
           multiple goes is decided by the last bit of the dot product, and in the field a
           hull is never exactly on a rung. What is pinned is the rung either side of it. */
        CHECK_NEAR(gateLadder(ks, onPath(999.0)).step, 100.0, 1e-9,
                   "1 km out: ten 100 m gates, the spacing the ticket asked for");
        CHECK_NEAR(gateLadder(ks, onPath(1001.0)).step, 200.0, 1e-9,
                   "one metre further jumps the whole step");
        CHECK_NEAR(gateLadder(ks, onPath(1999.0)).step, 200.0, 1e-9, "2 km: 200 m");
        CHECK_NEAR(gateLadder(ks, onPath(2001.0)).step, 500.0, 1e-9, "and past it, 500 m");
        CHECK_NEAR(gateLadder(ks, onPath(4999.0)).step, 500.0, 1e-9, "5 km: 500 m");
        CHECK_NEAR(gateLadder(ks, onPath(5001.0)).step, 1000.0, 1e-9, "and past it, 1 km");
        CHECK_NEAR(gateLadder(ks, onPath(9999.0)).step, 1000.0, 1e-9, "10 km: 1 km");
        CHECK_NEAR(gateLadder(ks, onPath(10001.0)).step, 2000.0, 1e-9, "and past it, 2 km");
        CHECK_NEAR(gateLadder(ks, onPath(19999.0)).step, 2000.0, 1e-9,
                   "the top of the ladder, which is also about as far as the funnel answers");
        /* Halfway between two rungs the ladder holds still, which is the whole reason for
           kGateSteps: a step that tracked the range would resize ten squares every frame. */
        CHECK_NEAR(gateLadder(ks, onPath(600.0)).step,
                   gateLadder(ks, onPath(999.0)).step, 0.0,
                   "and it does not slide between the jumps");

        printf("-- sized off the step, wider than tall --\n");
        const GateLadder L = gateLadder(ks, onPath(3000.0));
        CHECK_NEAR(L.wide, L.step * 0.2, 1e-9, "1/5 of the step across");
        CHECK_NEAR(L.tall, L.step * 0.1, 1e-9, "1/10 of the step tall");
        CHECK_TRUE(L.wide > L.tall,
                   "wider than taller, because an airframe is (the ticket's note)");
        CHECK_NEAR(gateLadder(ks, onPath(999.0)).wide, 20.0, 1e-9,
                   "on short final that is a 20 m square, the ticket's 10m/20m");
        /* Not "reach == 10 * step" (that was an assignment, not a law): the rung is CHOSEN
           to cover the hull, and that covering is what makes n <= kGateCount true below. */
        CHECK_TRUE(kGateCount * L.step >= 3000.0, "the rung covers the hull it was sized for");

        printf("-- the hull is always mid-ladder, never at its tail --\n");
        /* The one self-similarity the ladder really has: because gateStep() takes the
           SMALLEST rung that covers, the rung below would have fallen short, so out/step is
           always in (4, 10] -- the hull is level with a gate from the 4th to the 10th of its
           own ten, at 1 km out or at the reach. Angular size is NOT invariant (the near gate
           is around you, the far one is a mark); this ratio is. */
        for(const double hull_s : {1001.0, 1999.0, 5001.0, 9999.0, 19999.0}) {
            const GateLadder M = gateLadder(ks, onPath(hull_s));
            CHECK_TRUE(M.valid && M.count == kGateCount, "a full ladder at this range");
            CHECK_TRUE(M.nearGate >= 4 && M.nearGate <= kGateCount,
                       "the rung keeps the hull between its 4th and 10th gate");
        }

        printf("-- every gate lies on the path the card reports --\n");
        for(const double hull_s : {3000.0, 19999.0}) {
            const GateLadder G = gateLadder(ks, onPath(hull_s));
            CHECK_TRUE(G.valid, "a hull on the ladder gets one");
            CHECK_TRUE(G.count == kGateCount, "and at these ranges all ten of them");
            for(int n = 1; n <= G.count; n++) {
                const Read g = measure(ks, G.base + G.dir * (G.step * n), glm::dvec3(0.0));
                CHECK(g.why == Read::Measured, "a gate is not over the deck");
                CHECK_NEAR(g.glideErr, 0.0, 1e-6, "gate n sits ON the 3 deg line");
                CHECK_NEAR(g.across, 0.0, 1e-6, "and on the centreline");
                CHECK_TRUE(g.glideOk, "and on ground the card still agrees about");
                CHECK_NEAR(g.dist, G.step * n, 1e-6, "gate n is n steps from the threshold");
            }
        }
        /* Where the rung jumps, the ladder is cut short instead of marching past the reach.
           A hull 20.9 km out and 600 m up is still inside a Kerbin funnel's last metre, and
           the rung that covers it is 5 km -- whose FIFTH gate would sit 25 km out, 1.3 km up,
           where the plane has long stopped answering. Ten squares of which six describe no
           path is the same lie as drawing the bar. */
        const GateLadder cut = gateLadder(ks, at(ks, 20900.0, 600.0));
        CHECK_TRUE(cut.valid && cut.step == 5000.0, "the rung at the end of the funnel");
        CHECK_TRUE(cut.count == 4, "and only four of its ten gates get laid");
        CHECK_TRUE(cut.nearGate == 4, "with the hull level with the last one that is");
        CHECK_TRUE(not measure(ks, cut.base + cut.dir * (cut.step * (cut.count + 1)),
                               glm::dvec3(0.0)).glideOk,
                   "and the gate it left out is one the card refuses");
        CHECK_TRUE(measure(ks, cut.base + cut.dir * (cut.step * cut.count),
                           glm::dvec3(0.0)).glideOk,
                   "while the last one it kept is not");
        /* The clamp's teeth, in the one state that needs them. A hull 70 km up and 23 km out
           is INSIDE the reach this funnel offers -- 2(R+h)tan(kGlideCdiDeg) grows with the
           hull's own height -- while the fifth gate, sitting 1.3 km up on the line, is far
           outside the reach its own height buys. The rung says "level with gate 5"; gate 5 was
           cut; so the card lights nothing rather than lighting a square that is absent. */
        const GateLadder high = gateLadder(ks, at(ks, 23000.0, 70000.0));
        CHECK_TRUE(high.valid && high.step == 5000.0 && high.count == 4,
                   "high and far: a ladder, but a short one");
        CHECK_TRUE(high.nearGate == 0,
                   "and it lights nothing, because the hull's own gate is beyond the cut");

        printf("-- the ladder hangs off the threshold, either end --\n");
        CHECK_NEAR(glm::length(gateLadder(ks, at(ks, 3000.0, 300.0)).base - ks.origin),
                   0.0, 1e-9, "a point pad's ladder starts at the pad");
        const GateLadder Ld = gateLadder(deck, at(deck, 3450.0, 300.0));
        CHECK_NEAR(glm::length(Ld.base - deck.origin), 450.0, 1e-6,
                   "a strip's starts at the THRESHOLD, not the middle it is centred on (#1246)");
        const GateLadder Ln = gateLadder(deck, at(deck, -3450.0, 300.0));
        CHECK_NEAR(glm::length(Ln.base - deck.origin), 450.0, 1e-6,
                   "and off the other end, the other threshold");
        CHECK_TRUE(glm::dot(Ln.dir, deck.axis) < 0.0,
                   "with the gates running out toward the hull, not down the strip's name");

        printf("-- the basis the painter draws with --\n");
        CHECK_NEAR(glm::length(L.dir), 1.0, 1e-12, "dir is a direction, not a distance");
        CHECK_NEAR(glm::dot(L.dir, L.ru), 0.0, 1e-12, "dir and ru square");
        CHECK_NEAR(glm::dot(L.dir, L.rv), 0.0, 1e-12, "dir and rv square");
        CHECK_NEAR(glm::dot(L.ru, L.rv), 0.0, 1e-12, "ru and rv square");
        CHECK_NEAR(glm::dot(L.ru, ks.up), 0.0, 1e-12, "ru stays horizontal: the wide axis");
        /* A square does not care which way its wide axis points, so this is the one basis
           direction the draw cannot show wrong. It is pinned anyway: the sign is the same
           right-hand rule the card's cross-track uses, and a painter that later puts
           something asymmetric on the gate -- a number, a barb -- inherits it. */
        CHECK_TRUE(glm::dot(L.ru, glm::cross(ks.up, ks.axis)) > 0.0,
                   "ru points right for a pilot flying IN to land, as Read::across does");
        CHECK_NEAR(glm::dot(L.dir, ks.up), std::sin(kGlideDeg * d2r), 1e-12,
                   "and the ladder rises at the funnel's 3 deg, not one the painter picked");

        printf("-- which gate the hull is level with --\n");
        CHECK_TRUE(gateLadder(ks, onPath(20.0)).nearGate == 0,
                   "20 m out: the first gate is a whole step from the threshold");
        CHECK_TRUE(gateLadder(ks, onPath(540.0)).nearGate == 5, "540 m out: gate 5");
        CHECK_TRUE(gateLadder(ks, onPath(999.0)).nearGate == 10, "the far gate at its own range");
        CHECK_TRUE(gateLadder(ks, onPath(19999.0)).nearGate == 10,
                   "and at the top of the ladder the hull is still level with gate 10");
        /* Measured DOWN THE LADDER, not by the instrument's `along`. A hull 5 km up and 1 km
           out is along 1000, which would put it at gate 10 of a 100 m ladder; its distance
           along the slanted line is 1260 m, so it is level with gate 6 of a 200 m one. Both
           figures are pinned here because the wrong spelling is invisible in a draw call. */
        const GateLadder hi = gateLadder(ks, at(ks, 1000.0, 5000.0));
        CHECK_NEAR(hi.step, 200.0, 1e-9, "a hull 5 km up is out to 1260 m of ladder, not 1000 m");
        CHECK_TRUE(hi.nearGate == 6, "and level with gate 6, not gate 10");

        /* And the ladder scales with the BODY, not with a constant someone typed. A table
           topped at 2 km covers Kerbin's 21 km of funnel and then lays that same 2 km grid
           across Earth's 222 km, where it is a stub. */
        constexpr double RE = 6371000.0;
        const glm::dvec3 upE = equirectDir(8.57 * d2r, 50.03 * d2r);   // Frankfurt
        Runway em;
        em.origin = upE * RE;
        em.up = upE;
        em.axis = equirectEast(upE);
        em.funnel = true;
        const GateLadder Le = gateLadder(em, em.origin + glm::normalize(em.axis + em.up * tg) * 30000.0);
        CHECK_TRUE(Le.valid, "30 km out on Earth is inside that planet's funnel");
        CHECK_NEAR(Le.step, 5000.0, 1e-9, "so it gets a 5 km ladder, not Kerbin's 2 km top");
        CHECK_TRUE(Le.nearGate == 6, "with the hull level with gate 6 of it");
        CHECK_TRUE(Le.count == kGateCount, "and all ten of them stand inside that funnel");
        for(int n = 1; n <= Le.count; n++)
            CHECK_TRUE(measure(em, Le.base + Le.dir * (Le.step * n), glm::dvec3(0.0)).glideOk,
                       "and every gate of that ladder is ground the card answers for");
    }

    printf("== the designation habit wraps ==\n");
    {
        const Runway ns = strip(P, 90.0);   // due east-west
        CHECK_TRUE(measure(ns, at(ns, 2000.0), glm::dvec3(0.0)).designation == 27,
                   "flying west is 27");
        CHECK_TRUE(measure(ns, at(ns, -2000.0), glm::dvec3(0.0)).designation == 9,
                   "flying east is 09");
        const Runway tilt = strip(P, 85.0);
        CHECK_TRUE(measure(tilt, at(tilt, 2000.0), glm::dvec3(0.0)).designation == 27,
                   "265 rounds to 27");
        CHECK_TRUE(measure(tilt, at(tilt, -2000.0), glm::dvec3(0.0)).designation == 9,
                   "85 rounds to 9");
        const Runway far = strip(P, 175.0);
        const Read r = measure(far, at(far, 2000.0), glm::dvec3(0.0));
        CHECK_NEAR(r.landHdgDeg, 355.0, 1e-6, "the far turn of the strip");
        CHECK_TRUE(r.designation == 36, "355 rounds to 36, not 0");
    }

    printf("== the verdict words are one table ==\n");
    {
        CHECK_TRUE(std::strcmp(whyToken(Read::NoTarget), "notarget") == 0, "token");
        CHECK_TRUE(std::strlen(whySentence(Read::Orbital)) > 10,
                   "a refusal a pilot can read");
        CHECK(kGlideDeg > 0.0 and kCourseDeg > 0.0 and kTrackFloorMps > 0.0,
              "the ruler constants are usable");
        /* funnel= is one table too: the card's row and the approach gates' [gatehud] row
           (#1345) say the same three words about the same strip. */
        const Runway ks2 = strip(P, 95.0);
        Runway pad2 = ks2; pad2.funnel = false;
        Runway deck2 = ks2; deck2.half = 450.0;
        CHECK_TRUE(std::strcmp(funnelToken(measure(pad2, at(pad2, 3000.0, 300.0),
                                                   glm::dvec3(0.0))), "none") == 0,
                   "a site that authors no funnel");
        CHECK_TRUE(std::strcmp(funnelToken(measure(ks2, at(ks2, 3000.0, 300.0),
                                                   glm::dvec3(0.0))), "authored") == 0,
                   "a funnel this hull lies inside the reach of");
        CHECK_TRUE(std::strcmp(funnelToken(measure(ks2, at(ks2, 24000.0, 600.0),
                                                   glm::dvec3(0.0))), "outofreach") == 0,
                   "a funnel whose plane stopped answering");
        const Read onDeck = measure(deck2, deck2.origin + deck2.axis * 100.0
                                          + deck2.up * 0.5, glm::dvec3(0.0));
        CHECK_TRUE(onDeck.why == Read::AtDeck, "a hull standing on the deck");
        CHECK_TRUE(std::strcmp(funnelToken(onDeck), "authored") == 0,
                   "is not told its own strip is out of reach");
        /* The state the game actually prints for a parked skiff: its centre of mass is a
           couple of metres above the deck, so its distance to the deck clears
           kMeasureFloorM and it IS measured -- but deckRuler() put the reference point under
           it, so along is 0 and planeReaches()'s floor fires. That is the NEAR end of the
           same guard, and the word for it is not "outofreach": the strip has not gone away,
           the ruler has simply run out of span. (e2e render/1345-c watches this row live.) */
        const Read overDeck = measure(deck2, deck2.origin + deck2.up * 2.0, glm::dvec3(0.0));
        CHECK_TRUE(overDeck.why == Read::Measured, "a hull 2 m over its own strip");
        CHECK_TRUE(overDeck.along <= kMeasureFloorM, "with no span left along the deck");
        CHECK_TRUE(!overDeck.glideOk, "and so no glidescope answer to draw");
        CHECK_TRUE(std::strcmp(funnelToken(overDeck), "authored") == 0,
                   "still says the strip has a funnel");
        /* The state that trades words with the parked one, and the reason the boundary is
           the strip's SCALE rather than what `along` happens to say: 1286-a's bed sits with
           the deck abeam -- 5.3 km off its centreline, 5.4 km up, just past the near end
           (out 450.6 on a half-length of 450), which is why along is 0.6: the reference
           point is the nearest deck point, and from there the ruler has no span left,
           exactly as it has none over the deck. This one IS out of reach -- the glidescope
           plane is centimetres tall where the hull is. dist= over half= is the pair that
           tells these two apart. */
        const Read abeam = measure(deck2, at(deck2, 450.6, 5444.0, 5267.5), glm::dvec3(0.0));
        CHECK_NEAR(abeam.along, 0.6, 0.05, "abeam leaves no span along the deck either");
        CHECK_NEAR(abeam.dist, 7575.2, 0.5, "and it is 7.6 km from the strip");
        CHECK_TRUE(abeam.dist > deck2.half, "far away, not standing on it");
        CHECK_TRUE(!abeam.glideOk, "the plane does not answer here");
        CHECK_TRUE(std::strcmp(funnelToken(abeam), "outofreach") == 0,
                   "so this one IS out of reach");
        CHECK_NEAR(overDeck.half, 450.0, 1e-9, "the strip's scale rides in the Read");
        /* The scale is what decides, so a deck that has none has nothing to be within.
           measure() cannot build such a Runway from the shipped data; this says the rule
           still refuses rather than defaulting to "authored". */
        Read noScale = abeam;
        noScale.half = 0.0;
        CHECK_TRUE(std::strcmp(funnelToken(noScale), "outofreach") == 0,
                   "no scale means nothing was reached, not everything");
    }

    printf("== an end exists only where the choice is measurable (#1287) ==\n");
    {
        /* Which end of the strip to measure from is picked by the sign of `out`, and on a
           crossing-country leg that sign can hang on a fifth of a degree. Heathrow ->
           Frankfurt (650 km) starts 0.2 deg off the deck's abeam line, so the card used to
           name RWY 20 and then RWY 02, 45 km in, with the localizer bar teleporting to the
           other edge of its box between. hsi::kEndChoiceDeg -- the same hair kCourseDeg gives
           the localizer -- is where the instrument stops choosing. */
        const Read ahead = measure(rw, at(rw, 3000.0), glm::dvec3(0.0));
        CHECK_TRUE(ahead.endOk, "3 km dead ahead has an end to land on");
        CHECK_TRUE(ahead.designation == 28, "and it is still the end this file always named");

        const Read abreast = measure(rw, at(rw, 0.0, 0.0, 3000.0), glm::dvec3(0.0));
        CHECK_TRUE(!abreast.endOk, "3 km abeam has no measurable end");
        CHECK_TRUE(abreast.designation == 0, "so there is no runway number to print");
        CHECK_TRUE(abreast.why == Read::Measured, "...while the range still measures");

        /* Both sides of that crossing on a 650 km leg, at the ticket's own numbers (out =
           -3163 m at Heathrow, +871 m 45 km along). These two rows used to name different
           runways; now neither names one, which is the answer that cannot flip. */
        const Read fromHeath = measure(rw, at(rw, -3163.0, 0.0, 650000.0), glm::dvec3(0.0));
        const Read fortyFive = measure(rw, at(rw, 871.0, 0.0, 650000.0), glm::dvec3(0.0));
        CHECK_TRUE(!fromHeath.endOk && !fortyFive.endOk,
                   "neither side of the crossing is off the abeam line far enough to name");
        CHECK_TRUE(fromHeath.designation == 0 && fortyFive.designation == 0,
                   "and there is nothing left to flip");

        /* The boundary itself: 19 m of `out` at 600 m across is inside the hair on this
           fixture's 600 km body, 22 m is outside it (the edge is 20.9 m). */
        const Read inside = measure(rw, at(rw, 19.0, 0.0, 600.0), glm::dvec3(0.0));
        const Read outside = measure(rw, at(rw, 22.0, 0.0, 600.0), glm::dvec3(0.0));
        CHECK_TRUE(!inside.endOk, "19 m of out at 600 m across is a coin flip");
        CHECK_TRUE(outside.endOk, "22 m of out at the same crossing is a choice");
        CHECK_TRUE(outside.designation == 28, "and it is named again");

        /* The gate ladder asks the same question, and this refusal is NOT the reach rule
           dressed up: planeReaches() says yes at that hull (0.30 m of sag against the 0.33 m
           a 19 m along allows), so what stops ten squares being laid is the end. Laying them
           off a threshold the card will not name is the pairing #1345 exists to prevent.
           (The half=0 fixture is what makes the two separable -- a shipped 450 m half leaves
           an abreast hull no along at all, which is why the #1345 block's "over the deck's own
           length" case at :779 refuses through the reach floor and is NOT a pin for this.) */
        CHECK_TRUE(planeReaches(rw.origin, at(rw, 19.0, 0.0, 600.0), 19.0, 0.0),
                   "the plane reaches the hull whose end is unmeasurable");
        CHECK_TRUE(!gateLadder(rw, at(rw, 19.0, 0.0, 600.0)).valid,
                   "and the ladder refuses it anyway");
        CHECK_TRUE(gateLadder(rw, at(rw, 22.0, 0.0, 600.0)).valid,
                   "while the chosen end lays its gates");
        CHECK_TRUE(std::strcmp(endToken(abreast), "abeam") == 0, "the word a case greps");
        CHECK_TRUE(std::strcmp(endToken(outside), "chosen") == 0, "and its opposite");
    }

    printf("== the range has two spellings, and only one of them is flyable ==\n");
    {
        /* #1285. dist is the straight line, which on a sphere goes through the ground; the
           card prints arcM, which is the distance a hull travelling over the surface has to
           cover. They are the same figure to a nanometre at approach scale and 37 % apart at
           153 deg of central angle, so this pins both ends of that range rather than one and
           a hand-wave. R is strip()'s own radius: rw.origin sits at 600 km from the centre. */
        constexpr double R = 600000.0;
        const double nearAng = std::atan(20.0 / R);          // 20 m along the strip
        const Read shortR = measure(rw, at(rw, 20.0), rw.axis * -5.0);
        CHECK_NEAR(shortR.dist, 20.0, 1e-9, "the chord, 20 m out");
        /* atan2 rather than acos, and this is where that shows: the angle is 3.3e-5 rad, the
           arc falls 7.4e-9 m short of the chord, and acos would not have been good to the
           whole of its own last digit at this size. */
        CHECK_NEAR(shortR.arcM, R * nearAng, 1e-9, "the arc, 7 nm short of the chord");
        CHECK_TRUE(std::fabs(shortR.arcM - shortR.dist) < 1e-6,
                   "at approach scale the two ARE the same instrument reading");
        CHECK_NEAR(shownRangeM(shortR), shortR.dist, 1e-12, "and the card shows the line");

        /* 153 deg of central angle -- the Heathrow -> Sydney case from #1285, on this file's
           600 km sphere so the numbers fit a double without an Earth dependency. Placed on the
           sphere itself, along the strip's great circle, rather than by the local frame's
           at(), which is a tangent construction and would not stay on the surface. */
        const double ang = 153.0 * d2r;
        const glm::dvec3 farPos = std::cos(ang) * rw.origin + std::sin(ang) * rw.axis * R;
        const Read farR = measure(rw, farPos, glm::dvec3(0.0));
        CHECK_NEAR(farR.dist, 2.0 * R * std::sin(ang / 2.0), 1e-6,
                   "the chord runs under the surface: 1.167 Mm of it");
        CHECK_NEAR(farR.arcM, R * ang, 1e-6, "and the surface path is 1.602 Mm");
        CHECK_TRUE(farR.arcM > farR.dist * 1.37 && farR.arcM < farR.dist * 1.38,
                   "37 % apart, which is the whole complaint in one number");
        /* The arc rides on the DECK's sphere, not the hull's: 6.6 km up and 100 km out, the
           two spheres say 98.03 km and 100.45 km, 2.4 % apart, and a distance that grew
           because the pilot climbed is a distance that answers a question nobody asked. The
           eta does not care, because groundClosing below carries the same ratio and cancels. */
        const glm::dvec3 high = rw.up * (R + 6600.0) + rw.axis * 100000.0;
        const Read highR = measure(rw, high, glm::dvec3(0.0));
        const double highAng = std::atan2(100000.0, R + 6600.0);
        CHECK_NEAR(highR.arcM, R * highAng, 1e-6, "98.03 km of ground under the hull's track");
        CHECK_NEAR(glm::length(high) * highAng - highR.arcM, 2416.02, 0.05,
                   "the hull's own sphere would say 100.45 km, by decision");

        /* groundClosing: the rate along that path, which is NOT closing. A hull flying the
           great circle in at 230 m/s has all of it along the ground and only 230 cos(ang/2)
           of it shortening the chord. */
        const glm::dvec3 inToDeck = std::sin(ang) * rw.up - std::cos(ang) * rw.axis;
        const Read runIn = measure(rw, farPos, inToDeck * 230.0);
        CHECK_NEAR(runIn.groundClosing, 230.0, 1e-9, "all 230 m/s along the ground path");
        CHECK_NEAR(runIn.closing, 230.0 * std::cos(ang / 2.0), 1e-9,
                   "of which the chord notices 53.7 m/s");
        CHECK_NEAR(etaSeconds(runIn), R * ang / 230.0, 1e-6,
                   "1.602 Mm at 230 m/s: 6966 s, where dist/closing said 21,714 s");
        const Read runOut = measure(rw, farPos, -inToDeck * 230.0);
        CHECK_TRUE(runOut.groundClosing < 0.0, "out again, and the arc grows");
        /* Straight down: the ground distance does not move at all, and the ETA still answers
           -- because at this range the card shows the LINE, and the line closes. The velocity
           is along the LOCAL vertical (the hull's own up), not the deck's: 1 km off the deck
           those two are 0.1 deg apart, and a hull "dropping straight down" along the deck's
           vertical is actually scraping sideways across this one's ground. */
        const glm::dvec3 hDown = rw.up * (R + 2000.0) + rw.axis * 1000.0;
        const Read down = measure(rw, hDown, -(hDown / glm::length(hDown)) * 20.0);
        CHECK_TRUE(down.closing > 17.0, "the slant range shrinks nearly 18 of its 20 m/s");
        CHECK_NEAR(down.groundClosing, 0.0, 1e-9, "the ground distance does not move at all");
        CHECK_TRUE(!arcLonger(down), "and 2.2 km out the line is still the longer range");
        CHECK_NEAR(shownRangeM(down), down.dist, 1e-12, "so the card shows the line here");
        CHECK_NEAR(etaSeconds(down), down.dist / down.closing, 1e-9,
                   "and its ETA runs on the line, descent and all");
        /* The same hull put 153 deg out instead, descending along its own vertical: there the
           arc is the shown range, its ground rate is 0, and the ETA refuses -- which is the
           honest answer for a hull that is not travelling the path that figure measures. */
        const glm::dvec3 farUp = std::cos(ang) * (rw.origin + rw.up * 2000.0)
                               + std::sin(ang) * rw.axis * R;
        const Read farDown = measure(rw, farUp, -(farUp / glm::length(farUp)) * 20.0);
        CHECK_TRUE(arcLonger(farDown), "1.17 Mm out, the ground is the shown range");
        CHECK_NEAR(farDown.groundClosing, 0.0, 1e-9, "and this hull covers none of it");
        CHECK_TRUE(etaSeconds(farDown) < 0.0, "so there is no arrival time to print");
        /* No bearing means no path to be closing along: a hull on the deck's vertical covers
           ground at 50 m/s and the azimuth to the deck has no direction to resolve it onto
           (placeOk), so the ground rate refuses with it rather than guessing a heading. */
        const Read over = measure(rw, rw.up * (R + 500.0), rw.axis * 50.0);
        CHECK_TRUE(over.why == Read::Measured && !over.placeOk,
                   "measured, and still no direction out to the deck");
        CHECK_NEAR(over.groundClosing, 0.0, 1e-12, "and so is the rate along it");
        CHECK_TRUE(etaSeconds(over) < 0.0, "no ETA from a hull flying over the threshold");

        /* A deck that MOVES (#1285 review). An air platform drifts through the spin frame and
           drags the arc's far end with it, so the arc's rate has two terms and the deck's is
           NOT scaled by the radii -- it already lives on that sphere. The oracle here is the
           definition rather than the formula: advance hull and deck by dt and diff the arc they
           report (closing is minus that derivative). Reading the drift through the HULL's
           direction instead of the deck's -- which is what one term does -- bills +74.82 m/s
           parked and +164.07 flying in at 300 km against these +85.96 and +175.22, and at
           720 km of ground it is +30.89 where the arc's own rate is +85.96. */
        {
            Runway air = rw;
            air.vel = P.east * 86.29;
            const double th = 0.5;                       // 300 km of ground on a 600 km body
            const glm::dvec3 nAt = std::cos(th) * rw.up + std::sin(th) * rw.axis;
            const glm::dvec3 airPos = nAt * (R + 5000.0);
            const glm::dvec3 inV = (std::sin(th) * rw.up - std::cos(th) * rw.axis) * 90.0;
            const double dt = 0.01;
            auto closingOf = [&](const glm::dvec3 &v) {
                auto arcAt = [&](double shift) {
                    Runway adv = air;
                    adv.origin = air.origin + air.vel * shift;
                    return measure(adv, airPos + v * shift, v).arcM;
                };
                return (arcAt(-dt) - arcAt(dt)) / (2 * dt);
            };
            const Read fly = measure(air, airPos, inV);
            CHECK_NEAR(fly.groundClosing, closingOf(inV), 1e-4,
                       "flying in over a drifting deck: the rate IS the arc's derivative");
            CHECK_NEAR(fly.groundClosing, 175.2178, 1e-3, "and the value, stated once");
            const Read parked = measure(air, airPos, glm::dvec3(0.0));
            CHECK_NEAR(parked.groundClosing, closingOf(glm::dvec3(0.0)), 1e-4,
                       "a hull standing still: the deck's own 86.29 m/s closes the arc");
            CHECK_NEAR(parked.groundClosing, 85.9616, 1e-3, "which is nearly all of the drift");
            /* And the state a pilot would call hovering: a hull that keeps station over the
               platform shares its angular rate, so its LINEAR speed is 86.93 rather than the
               deck's 86.29 (it rides 5 km higher), and the arc between them is fixed. The chord
               says 0 (#1289) and the arc says 0 -- to 1e-9 of the 300 km between them. The
               single-term version answers -11.15 m/s here: a hull sitting motionless above a
               platform, told the ground distance to it is opening at 11 m/s, which is also a
               refused ETA where 300 km / 86 m/s has an answer. */
            const glm::dvec3 omega = glm::cross(rw.origin, air.vel) / (R * R);
            const glm::dvec3 coRot = glm::cross(omega, airPos);
            const Read with = measure(air, airPos, coRot);
            CHECK_NEAR(with.closing, 0.0, 1e-9, "keeping station: the chord holds");
            CHECK_NEAR(with.groundClosing, 0.0, 1e-9, "and so does the arc, unscaled-deck-term and all");
        }

        /* arcM rides on deckRuler()'s reference point, not on the origin a strip is centred on
           -- the #1246 rule, which every other figure in this file is careful about and which
           nothing here was pinning: a hull 50 m past a 900 m strip's threshold would read
           "500 m" in the distance corner while along= says 50. */
        {
            Runway deck = rw;
            deck.half = 450.0;
            const Read lip = measure(deck, at(deck, 500.0, 2.0), -deck.axis * 5.0);
            CHECK_NEAR(lip.dist, 50.0400, 1e-3, "50 m past the threshold, not 500 (#1246)");
            CHECK_NEAR(lip.arcM, 49.9983176, 1e-5, "and the arc goes to the same point");
            CHECK(lip.arcM < 60.0, "the deck's middle would say 500.0 m of ground");
        }

        /* Where the two ranges cross, on a body with an Earth radius -- the crossover sits at
           737.10 km of ground there, which is the figure shownRangeM()'s comment quotes and the
           flights are measured against; on strip()'s 600 km sphere it lands at 225.6 km, so the
           same test on rw would pin a number nobody reads. 737.0 km of ground at 6.6 km up is
           the line; 737.2 km is the ground; the printed figure moves 199.88 m for the 200 m of
           travel, so there is no step in the corner. A dead band in arcLonger() (say
           arcM > dist * 1.05, which survives flight/1285-a and 1347-a both because neither sits
           near the crossover) fails here and fails the 60 deg row below. */
        {
            constexpr double RE = 6371000.0;
            Runway earth;
            earth.origin = P.up * RE;
            earth.up = P.up;
            earth.axis = azVec(P, 95.0);
            earth.funnel = false;
            const double gnd1 = 737000.0, gnd2 = 737200.0;
            const auto inAt = [&](double gnd) {
                const double a = gnd / RE;
                return measure(earth, (std::cos(a) * P.up + std::sin(a) * earth.axis) * (RE + 6600.0),
                               glm::dvec3(0.0));
            };
            const Read c1 = inAt(gnd1), c2 = inAt(gnd2);
            CHECK_TRUE(!arcLonger(c1), "737.0 km of ground: the line is still longer");
            CHECK_NEAR(c1.dist, 737000.1177, 1e-3, "by 0.12 m of a 737 km leg");
            CHECK_TRUE(arcLonger(c2), "737.2 km: the ground has taken over");
            CHECK_NEAR(c2.arcM, gnd2, 1e-6, "on the deck's sphere, to the millimetre");
            CHECK_NEAR(shownRangeM(c2) - shownRangeM(c1), 200.0, 1.0,
                       "and the corner does not step across the flip");
            /* 60 deg of central angle: the ground is 4.7 % longer, well inside the 5 % a dead
               band would swallow, and the ETA runs on the ground pair -- 6,672 km at 230 m/s. */
            const double th60 = 60.0 * d2r;
            const glm::dvec3 n60 = std::cos(th60) * P.up + std::sin(th60) * earth.axis;
            const glm::dvec3 v60 = (std::sin(th60) * P.up - std::cos(th60) * earth.axis) * 230.0;
            const Read far = measure(earth, n60 * (RE + 6600.0), v60);
            CHECK_NEAR(far.dist, 6374302.5626, 1e-3, "the chord cuts 297 km out of the leg");
            CHECK_NEAR(far.arcM, RE * th60, 1e-3, "1.047 rad of ground: 6,671.7 km");
            CHECK_NEAR(far.arcM / far.dist, 1.046655, 1e-4, "4.7 % apart -- a dead band's prey");
            CHECK_NEAR(far.groundClosing, 230.0 * RE / (RE + 6600.0), 1e-9,
                       "along the ground, carried down off the hull's sphere: 229.76 of 230");
            CHECK_NEAR(etaSeconds(far), th60 * (RE + 6600.0) / 230.0, 1e-6,
                       "the angle over the hull's angular rate: 29,037 s, not arc over 230");
        }

        /* The bearing floor reaches the corner: inside kBearFloorM of the deck's vertical there
           is no azimuth, so groundClosing zeroes and the ETA dashes -- over the last ten metres
           of an approach, where the arc exceeds the chord by float dust (1e-10 m) and is
           therefore the shown pair. Both hulls go ON the sphere here: at()'s flat construction
           lifts a hull a hair off it, and at this size that is the whole question of which pair
           the corner picks. Documented at the field; pinned here so it stays a decision. */
        {
            const auto onDeck = [&](double ground) {
                const double a = ground / R;
                return std::cos(a) * rw.origin + std::sin(a) * rw.axis * R;
            };
            const auto inAt = [&](double ground) {
                const double a = ground / R;
                return (std::sin(a) * rw.up - std::cos(a) * rw.axis) * 5.0;
            };
            const Read lip = measure(rw, onDeck(11.0), inAt(11.0));
            CHECK_TRUE(lip.placeOk && arcLonger(lip), "11 m out, on the ground side of the pair");
            CHECK_NEAR(etaSeconds(lip), 2.2, 1e-3, "and the corner says 2.2 s");
            const Read on = measure(rw, onDeck(9.5), inAt(9.5));
            CHECK_TRUE(!on.placeOk && on.groundClosing == 0.0 && on.closing > 4.9,
                       "9.5 m out: still closing, still no direction to close ALONG");
            CHECK_TRUE(etaSeconds(on) < 0.0, "so no arrival time, as on the deck itself");
        }
    }

    printf("== the ETA is a trend, and it refuses when there is no trend ==\n");
    {
        /* The corner figure #1347 asks for: the range the card shows over the rate THAT range
           is shrinking, and nothing else. 3 km out coming in at 100 m/s is 30 s -- stated as
           a number, not as a quotient of two fields, so the fields cannot trade places and
           stay green. #1285 does not move this row: 2999.975 m of ground against 3000.0 m of
           line means the line is the shown range, and the corner is dist over closing exactly
           as it was. What moves is the 153 deg row above, where the ground is longer by 37 %
           and the old pair divided a 6,966 s leg into a 21,714 s estimate. */
        const Read in = measure(rw, at(rw, 3000.0), -rw.axis * 100.0);
        CHECK_NEAR(in.dist, 3000.0, 1e-9, "3 km out, straight line");
        CHECK_NEAR(in.closing, 100.0, 1e-9, "coming in at 100 on that line");
        CHECK_NEAR(in.arcM, 600000.0 * std::atan(0.005), 1e-9,
                   "2999.975 m of ground, from the sphere rather than measure()");
        CHECK_NEAR(in.groundClosing, 100.0 * std::cos(std::atan(0.005)) * (600000.0 / std::sqrt(600000.0 * 600000.0 + 9.0e6)), 1e-9,
                   "99.9975 m/s of it along that ground");
        CHECK_TRUE(!arcLonger(in), "and 3 km in, the line is what the corner shows");
        CHECK_NEAR(etaSeconds(in), 30.0, 1e-9, "so 30 s to go");

        /* A trend needs a rate. A hull crossing at 90 m/s with the deck abeam is the
           fastest thing in this file and has no ETA at all, because closing is 0 and the
           card would be dividing by the reading's own noise. */
        const Read past = measure(rw, at(rw, 3000.0), glm::cross(up, rw.axis) * 90.0);
        CHECK_NEAR(past.closing, 0.0, 1e-9, "90 m/s, none of it toward the deck");
        CHECK_NEAR(past.groundClosing, 0.0, 1e-12, "and none of it along the path to the deck");
        CHECK_TRUE(etaSeconds(past) < 0.0, "no closing, no ETA");

        const Read away = measure(rw, at(rw, 3000.0), rw.axis * 100.0);
        CHECK_NEAR(away.groundClosing, -in.groundClosing, 1e-12, "opening the path at 100 m/s");
        CHECK_TRUE(etaSeconds(away) < 0.0, "flying away is not an arrival time");

        /* kTrackFloorMps is the floor again: under it the card would print a forty-hour
           ETA out of jitter, which is a precision the estimate never had. It is the floor of
           whichever rate the corner is dividing, so both regimes get pinned: the line's here,
           where a hull coming down the axis at exactly the floor answers on the nose, and the
           ground's on a Read built by hand, since no hull sits exactly on either floor. */
        const Read crawl = measure(rw, at(rw, 3000.0), -rw.axis * (kTrackFloorMps - 0.1));
        CHECK_NEAR(crawl.closing, kTrackFloorMps - 0.1, 1e-9, "0.9 m/s of closing");
        CHECK_TRUE(etaSeconds(crawl) < 0.0, "under the floor: refused");
        const Read onFloor = measure(rw, at(rw, 3000.0), -rw.axis * kTrackFloorMps);
        CHECK_NEAR(onFloor.closing, kTrackFloorMps, 1e-9, "exactly on the floor");
        CHECK_NEAR(etaSeconds(onFloor), 3000.0, 1e-6, "on the floor: 3000 s");
        Read atFloor, underFloor;
        atFloor.why = Read::Measured;     atFloor.dist = 1000.0;   atFloor.arcM = 5000.0;
        atFloor.groundClosing = kTrackFloorMps;      atFloor.closing = 1000.0;
        underFloor.why = Read::Measured;  underFloor.dist = 1000.0;  underFloor.arcM = 5000.0;
        underFloor.groundClosing = kTrackFloorMps - 0.001;  underFloor.closing = 1000.0;
        CHECK_NEAR(etaSeconds(atFloor), 5000.0, 1e-9,
                   "the ground regime divides the arc by the ground rate, floor and all");
        CHECK_TRUE(etaSeconds(underFloor) < 0.0,
                   "and the ground floor refuses, however fast the line is closing");

        /* The range is the surface path, not the 3-D line: a hull aimed straight at the
           threshold from up and out arrives when its line runs out -- 3354.1 m at 100 m/s,
           33.54 s -- while the ground under it has 2992.5 m left and is being covered at
           89.0 m/s, which says 33.63 s. The line answer is exact for a hull that could fly
           it; the ground answer is the one that survives a planet in the way, and it is a
           hair longer here because the descent is spending range that the ground cannot. */
        const double sl = 3000.0, sh = 1500.0;
        const glm::dvec3 hp = at(rw, sl, sh);
        const glm::dvec3 aim = (rw.origin - hp) / glm::length(rw.origin - hp);
        /* The range is the larger of the two, and on a slant that is the line: a hull aimed
           straight at the threshold from up and out arrives when its line runs out -- 3354.1 m
           at 100 m/s, 33.54 s -- and the 2992.5 m of ground under that approach is the smaller
           figure, so it is neither shown nor divided. The ground fields still carry their own
           honest values, because the log prints both and a case cannot tell a live figure from
           a stale one. */
        const Read slant = measure(rw, hp, aim * 100.0);
        CHECK_NEAR(slant.dist, std::sqrt(sl * sl + sh * sh), 1e-6, "the slant range");
        CHECK_NEAR(slant.arcM, 600000.0 * std::atan2(3000.0, 601500.0), 1e-6,
                   "2992.5 m of ground to the deck");
        CHECK_NEAR(slant.groundClosing, 89.0, 0.1, "89 of the 100 m/s is along the ground");
        CHECK_TRUE(!arcLonger(slant), "and the descent makes the line the longer range");
        CHECK_NEAR(etaSeconds(slant), std::sqrt(sl * sl + sh * sh) / 100.0, 1e-6,
                   "so the corner is the time down that line");

        /* A strip this file refused to measure is not estimated either: the hull is on top
           of the deck, and 0 m over a sinking rate is not an arrival a pilot can use. */
        const Read deck = measure(rw, rw.origin + up * 0.5, -up * 10.0);
        CHECK_TRUE(deck.why == Read::AtDeck, "standing on the deck");
        CHECK_NEAR(deck.closing, 0.0, 1e-12, "a refusal never computes a closing rate");
        CHECK_TRUE(etaSeconds(deck) < 0.0, "no ETA from a hull on top of it");
        /* ...and the gate on the verdict is not decoration, it is a guard on a Read that
           carries figures without having measured anything. measure() cannot produce one --
           every refusal returns before closing is written -- so this states it directly. */
        Read unmeasured;
        unmeasured.why = Read::NoTarget;
        unmeasured.dist = 3000.0;
        unmeasured.arcM = 3000.0;
        unmeasured.closing = 100.0;
        unmeasured.groundClosing = 100.0;
        CHECK_TRUE(etaSeconds(unmeasured) < 0.0, "figures without a measurement are not an ETA");
        /* A NaN rate is not "not closing", and a guard written as `rate < floor` lets it
           through into a division. etaSeconds negates the comparison for exactly this reason,
           and these two rows keep it negated in BOTH regimes -- the line's rate and the
           ground's -- since the guard now sits on whichever rate the corner divides. Each row
           fills the other rate with a healthy number, so it fails for its NaN rather than for
           a field it never set. */
        Read bogusGround;
        bogusGround.why = Read::Measured;
        bogusGround.dist = 3000.0;
        bogusGround.arcM = 9000.0;       // the ground is the shown range
        bogusGround.closing = 100.0;
        bogusGround.groundClosing = std::nan("");
        CHECK_TRUE(etaSeconds(bogusGround) < 0.0, "a NaN ground rate is refused, not divided by");
        Read bogusLine;
        bogusLine.why = Read::Measured;
        bogusLine.dist = 9000.0;         // and the line is the shown range here
        bogusLine.arcM = 3000.0;
        bogusLine.closing = std::nan("");
        bogusLine.groundClosing = 100.0;
        CHECK_TRUE(etaSeconds(bogusLine) < 0.0, "and the same for a NaN line rate");
    }

    printf("test_hsi: %d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}

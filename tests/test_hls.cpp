// test_hls -- the pure heading-and-landing situation math (src/hls.h, #1243).
// No Bullet, no GL, no Game: the figures the Dock/HLS panel prints come out of
// hls::measure(), and this pins them against hand-computed geometry on the SAME
// compass equirect.h gives the HUD's Hdg row (atan2(east, north) from north, as in
// render.cpp:325). The thin end that fills a Runway from a StaticBuilding and a
// hull state lives in hls.cpp and is covered by the e2e case, which is what pins
// the shipped ksc_runway's actual heading.
//
// Build & run (from repo root): make test_hls   (or: make test)

#include <cmath>
#include <cstdio>
#include <cstring>
#include <numbers>

#include <glm/glm.hpp>

#include "equirect.h"
#include "hls.h"
#include "tchecks.h"

using namespace hls;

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
        CHECK_NEAR(r.trackErrDeg, 0.0, 1e-6, "tracking the centreline");
        /* Turned 10 deg to the right of straight-in. Built on the perpendicular so
           the ask is exact rather than tan-close. */
        const glm::dvec3 right = glm::cross(rw.up, rw.axis);
        const glm::dvec3 trk = -rw.axis * std::cos(10.0 * d2r)
                            + right * std::sin(10.0 * d2r);
        const Read t = measure(rw, pos, trk * 100.0);
        CHECK_NEAR(t.trackErrDeg, 10.0, 1e-6, "10 deg right of straight-in");
        // A parked hull has jitter, not a heading.
        const Read q = measure(rw, pos, P.east * 0.4);
        CHECK_TRUE(not q.tracking, "below the floor there is no track to report");
    }

    printf("== refusals ==\n");
    {
        const Read d = measure(rw, rw.origin + up * 0.2, glm::dvec3(0.0));
        CHECK_TRUE(d.why == Read::AtDeck, "on the deck: no ruler to read");
        CHECK_NEAR(d.along, 0.0, 1e-12, "and no figures behind the refusal");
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
    }

    printf("test_hls: %d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}

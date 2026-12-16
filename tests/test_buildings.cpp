// test_buildings.cpp -- the building catalog + system world_buildings
// (src/buildings.cpp, src/system.cpp).
//
// Pinned here:
//   - res/data/buildings.json parses (at least the space_port type),
//   - world instances: id/type/body/lat/lon required; degrees -> equirectDir;
//     height_m/heading_deg defaults; flags; duplicate ids throw,
//   - "world_buildings_files" fragments: merge order, missing/nested/empty
//     files and cross-source duplicate ids all throw,
//   - the shipped Earth site table (res/data/earth_launch_sites.json) reaches
//     the solar systems, in order, with Baikonur as the default,
//   - every shipped system's DEFAULT site (its first VAB_LAUNCH_PAD) is a
//     real pad rather than the pole, and its site fragment reaches it,
//   - buildingOrient: +Z along up, heading spins about that axis,
//   - a default-constructed TerrainBody is destructible: every owner pointer
//     null and every loader-filled scalar 0 (#227),
//   - every shipped system carries at least one VAB_LAUNCH_PAD on its home,
//   - no two launch decks on one body overlap -- measured as the deck boxes, not
//     as a distance between their centres, which a long strip defeats (#1275),
//   - every pad's lat/lon round-trips through the equirect projection the
//     Surface Map marks sites with,
//   - every pad's deck actually reaches the ground under its footprint, and a
//     strip's deck+bank footprint clears the highest ground while its bank
//     bottom reaches the lowest -- the banks are what let a wheel leave the
//     deck without a kerb (#1261), and the relief budget bounds how tall a
//     causeway the deck may stand on (#1496),
//   - where the shipped fictional system's pad decks stand above their body's
//     sea-level datum, because comments elsewhere quote those numbers as if
//     they were authored (#983),
//   - no two buildings in one system answer to the same label, and no shipped
//     world needs the placement-time rename that keeps labels unique (#883).
//
// This binary is also the site survey the strip rule above grades against, so
// the number a new airfield is chosen by and the number that check enforces are
// the same walk over the same loaded terrain (see the --survey block below):
//
//   build/<arch>/tests/test_buildings --survey Kerbin --near 0.29,270.29,250
//   build/<arch>/tests/test_buildings --survey Earth --at 50.0333,8.5706,112
//   build/<arch>/tests/test_buildings --survey Earth --authored
//
// The first asks "find me somewhere flat near here"; the second asks "does THIS
// coordinate work, at THIS heading" (#1281) and grades that point alone; the
// third grades every strip the shipped table carries, which is the question a
// generator change asks: did the world I ship keep its runways. --micro
// AMP,NOCT,PERS puts a candidate near-field band into the terrain first, so a
// policy can be priced against the siting rule before anyone authors it (#1574).
//
// Run it without --survey and it is a plain test; with it, the survey runs from
// inside the shipped-system loop, since that is where the loaded terrain is, and
// every check above still runs. From the repo root either way: it reads res/.

#include "buildings.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <numbers>
#include <set>
#include <optional>
#include <chrono>
#include <stdexcept>
#include <thread>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <nlohmann/json.hpp>

#include "equirect.h"
#include "atmo.h"      // WindLevel: the authored rows stripWind resolves for #1294
#include "system.h"
#include "terrain.h"
#include "terragen.h"   // the terrain_micro_* bench dials --micro writes
#include "tchecks.h"
#include "tload.h"

static bool expect_throw(const std::function<void()> &fn) {
    try { fn(); }
    catch(const std::runtime_error &) { return true; }
    return false;
}

static bool vnear(const glm::dvec3 &a, const glm::dvec3 &b, double eps = 1e-9) {
    return glm::length(a - b) < eps;
}

static nlohmann::json read_json(const char *path) {
    std::ifstream f(path);
    if(!f.is_open()) { throw std::runtime_error(std::string("open ") + path); }
    return nlohmann::json::parse(f, nullptr, true);
}

/* One walk over a deck footprint, answering both questions about it on the same
   lattice: the ground's own height range under the footprint (gmin/gmax, metres
   from the body centre), and the range of how far the deck's top face stands
   above that ground (lo/hi). They are not one number: the deck is a flat
   tangent plane, so it falls off its own sphere by s^2 / (2R) -- 0.85 m at the
   corner of the shipped 2000 m strip's deck+bank box -- and that spread rides on
   the ground's own unevenness. ksc_runway's ground spans 1.94 m while its
   deck-to-ground step spans 2.79 m. The two are not a clean sum either: range(f + g) is at most
   range(f) + range(g), and the survey prints sites where the step comes out
   BELOW the ground range, so the sag is a floor that separates the quantities,
   not a term to add by hand -- deckSagFloor() below charges it to the body.
   `height_m` is measured above the ground sampled at `up`, the way placement
   measures it (src/buildings.h:63); the lo..hi range is invariant in it to
   ~1e-3 m (the sag couples to height at sag*h/R, and the FLOAT direction
   GetTerrainHeight takes quantizes sample points to ~cm, so a height shift
   flips rounding boundaries), so a screen at height 0 and a grading at the
   authored height decide the same sites. Pass nullptr for whatever a caller
   does not need.
   `veto` (#1314) is the survey's cheap way out of a hopeless placement. Both
   figures it watches are RUNNING EXTREMES, so they can only get worse as samples
   are added: the lowest ground in the plot (against the sea floor) and the
   clearance spread (against the strip budget). Once one is past its line the
   placement cannot be authored no matter what the remaining samples say, so the
   scan stops there -- on a body that is mostly ocean or mostly mountains that is
   most of the ~2000 noise evaluations a 2000 x 60 m deck+bank plot asks for on
   the screen lattice. A vetoed scan
   leaves partial stats behind on purpose: the caller's answer is already false.
   Passing nullptr -- every building check does -- keeps the full scan, because
   those callers REPORT these numbers rather than gating on them. Returns false
   only when a veto fired. */
/* What a sweep paid, counted while it runs (#1314): an author pricing a bigger
   --near radius needs samples-per-placement, and the only honest figure for a
   sweep with the veto armed is the one it actually spent. */
struct SurveyCost {
    long samples = 0;   // terrainHeight() calls
    long vetoes = 0;    // plots the veto stopped early
    SurveyCost &operator+=(const SurveyCost &b) {   // #1339 sums per-thread tallies
        samples += b.samples; vetoes += b.vetoes; return *this;
    }
};

/* Which gate a plot failed, and by how much (#1281). A sweep throws plots away
   and never asks; an author grading one coordinate by hand needs the number, or
   the only way to find out is to loosen --budget until something passes. */
struct GateReport {
    const char *name = nullptr;   // "over budget", "off grade", "under water", ...
    double got = 0.0;             // what this plot measured against it
    double want = 0.0;            // the ceiling it crossed
    bool readPlot = false;        // false when a veto stopped the scan early
};

struct ScanVeto {
    double seaGroundMax = 0.0;   // reject once any ground sits at or under this ASL
    double spreadMax = 0.0;      // reject once (hi - lo) exceeds this
    SurveyCost *cost = nullptr;  // optional tally of what the sweep paid (#1314)
    GateReport *rep = nullptr;   // #1281: which gate decided it, and by how much
};

static bool footprintStats(const TerrainBody *hb, const glm::dvec3 &up,
                           double height_m, const glm::dmat3 &orient,
                           double halfX, double yMin, double yMax, double step,
                           double *gmin, double *gmax, double *lo, double *hi,
                           const ScanVeto *veto = nullptr) {
    const double g0 = (double)hb->GetTerrainHeight(glm::vec3(up));
    const glm::dvec3 org = up * (height_m + g0);
    if(gmin) { *gmin = 1e30; }
    if(gmax) { *gmax = -1e30; }
    if(lo) { *lo = 1e30; }
    if(hi) { *hi = -1e30; }
    const bool vetoSea = veto != nullptr && hb->surface.has_sea;
    const bool vetoSpread = veto != nullptr && hi != nullptr && lo != nullptr;
    for(double u = -halfX; u <= halfX + 1e-9; u += step) {
        for(double v = yMin; v <= yMax + 1e-9; v += step) {
            // A point on the deck plane: its radius IS the deck height there,
            // so the difference is how far the deck sits above that ground.
            const glm::dvec3 q = org + orient * glm::dvec3(u, v, 0.0);
            const double g = (double)hb->GetTerrainHeight(
                                 glm::vec3(glm::normalize(q)));
            const double clear = glm::length(q) - g;
            if(veto && veto->cost) { veto->cost->samples++; }
            if(gmin && g < *gmin) { *gmin = g; }
            if(gmax && g > *gmax) { *gmax = g; }
            if(lo && clear < *lo) { *lo = clear; }
            if(hi && clear > *hi) { *hi = clear; }
            if(vetoSea && g - (double)hb->seaLevelRadius() <= veto->seaGroundMax) {
                if(veto->cost) { veto->cost->vetoes++; }
                if(veto->rep) {
                    veto->rep->name = "under water";
                    veto->rep->got = g - (double)hb->seaLevelRadius();
                    veto->rep->want = veto->seaGroundMax;
                }
                return false;
            }
            if(vetoSpread && *hi - *lo > veto->spreadMax) {
                if(veto->cost) { veto->cost->vetoes++; }
                if(veto->rep) {
                    veto->rep->name = "over budget";
                    veto->rep->got = *hi - *lo;
                    veto->rep->want = veto->spreadMax;
                }
                return false;
            }
        }
    }
    return true;
}

/* How much of a deck's clearance spread is the flat slab rather than the ground.
   A tangent plane falls away from its own sphere by (x^2 + y^2) / (2R) across
   the footprint: 0.85 m at the corner of the shipped strip's deck+bank box on
   Kerbin, 2.6 m on Mun, 8.5 m on Minmus. A real strip is built along the ground, so that much is
   an artefact of modelling a deck as a slab. The strip rule is charged the floor
   and graded on what is left, otherwise "flat enough" is unmeetable on a small
   body no matter how smooth its ground is -- and the budget would silently mean a
   different allowance per body. */
static double deckSagFloor(const TerrainBody *hb, double halfX, double halfY) {
    return (halfX * halfX + halfY * halfY) / (2.0 * (double)hb->radius);
}

/* The shipped runway mesh (res/meshes/runway.obj, utils/art/gen_runway.py):
   a flat 2000 x 60 m deck on a 6 m slab whose sides bank out at 30 deg, so the
   bottom face is depth/tan(bank) = 10.39 m wider on every side. The grounding
   rule grades deck+bank as ONE footprint: the deck plane must clear the highest
   ground in it and the bank bottom must reach the lowest, so a wheel leaving
   the deck rolls down a skirt that is buried everywhere instead of stepping off
   a kerb (#1261, #1496). The mesh pin below reads these back from the OBJ. */
static constexpr double kRunwayLen = 2000.0;
static constexpr double kRunwayWid = 60.0;
static constexpr double kRunwayDepth = 6.0;
static constexpr double kRunwayBankDeg = 30.0;
static const double kBankReach =
    kRunwayDepth / std::tan(kRunwayBankDeg * std::numbers::pi / 180.0);

/* How close two decks on one body actually come, in metres, measuring the boxes
   rather than the deck centres. The centre version is the wrong shape for a long
   strip: a pad 200 m from a 2000 m strip's CENTRE is 800 m INSIDE its deck, and a
   centre floor of a few hundred metres passes it. Returns the worst (largest) of the four
   2D separating-axis gaps of the two oriented footprints, so a negative number
   means the boxes overlap and a positive one is a lower bound on the real gap.
   Same boxes as check_pad_grounding: the runway's deck+bank footprint (the banks
   are driveable ground, part of the structure); space_port.obj x +-13, y -41..15,
   which is off-centre in y by -13 -- a pad's deck does not extend equally fore and
   aft of its lat/lon, and a rule that ignores that says a pad is 13 m where it is
   not.
   Tangent-plane maths, not geodesic: this rule bites over hundreds of metres, where
   chord and arc agree to a metre (see the pair loop's comment) and the two tangent
   planes differ by less than the margin the rule asks for. */
static double deckGapM(const WorldBuilding &a, const WorldBuilding &b,
                       const TerrainBody *hb) {
    auto boxOf = [](const WorldBuilding &w, double &cy, double &hx, double &hy) {
        if(w.type == "runway") {
            cy = 0.0; hx = kRunwayLen / 2.0 + kBankReach;
            hy = kRunwayWid / 2.0 + kBankReach;
        }
        else { cy = -13.0; hx = 13.0; hy = 28.0; }
    };
    double cay = 0.0, cby = 0.0, hax = 0.0, hay = 0.0, hbx = 0.0, hby = 0.0;
    boxOf(a, cay, hax, hay);
    boxOf(b, cby, hbx, hby);
    const glm::dmat3 oa =
        buildingOrient(a.dir(), a.heading_deg * std::numbers::pi / 180.0);
    const glm::dmat3 ob =
        buildingOrient(b.dir(), b.heading_deg * std::numbers::pi / 180.0);
    // Separation of the two box CENTRES: the chord between the authored deck
    // centres, plus each box's own y offset in its own frame (see the y -41..15
    // note above: the pad's centre is 13 m behind its authored point).
    const glm::dvec3 w = (b.dir() - a.dir()) * (double)hb->radius
                       + ob * glm::dvec3(0.0, cby, 0.0)
                       - oa * glm::dvec3(0.0, cay, 0.0);
    double gap = -1e30;
    for(int side = 0; side < 2; side++) {
        for(int k = 0; k < 2; k++) {
            const glm::dvec3 ax = (side == 0 ? oa : ob)[k];
            const double supA = hax * std::fabs(glm::dot(oa[0], ax))
                              + hay * std::fabs(glm::dot(oa[1], ax));
            const double supB = hbx * std::fabs(glm::dot(ob[0], ax))
                              + hby * std::fabs(glm::dot(ob[1], ax));
            gap = std::max(gap, std::fabs(glm::dot(w, ax)) - supA - supB);
        }
    }
    return gap;
}

/* A strip is rolled on, not merely stood on. Before #1496 the deck was a bare
   slab and the ground had to be flat to ~1 m across it or a wheel met a kerb at
   the outline (#1261). The banked mesh removes that step -- the skirt reaches
   slabDepth below the deck everywhere -- so relief is now absorbed by raising
   height_m until the deck clears the highest ground, and the budget bounds how
   tall a causeway that makes: 4 m of ground plus the flat-deck floor
   (deckSagFloor, 0.85 m at this span on Kerbin) and the 0.5 m proud height still
   fits inside the 6 m slab with margin. The slab band in
   check_pad_grounding is the physical backstop; this is the authoring quality on
   top. A pad is not graded this way: its 26 m footprint has no long edge for a
   wheel to run off, so the budget is only the strip rule. */
static constexpr double kStripStepBudget = 4.0;

/* A strip is not laid on water: the lowest ground under the plot has to stand
   this clear of sea level (#1275's sites all sit on dry ground). Named because
   the survey's veto (ScanVeto) and this gate have to agree -- a veto set to a
   different number than the gate would drop placements the gate would take. */
static constexpr double kStripMinAsl = 5.0;

/* A pad deck is a flat tangent-plane slab; the ground under it is not. That
   is why the building is buried at all: height_m lifts the deck clear of the
   surface sampled at the pad's own dir, and the mesh's own depth carries it
   down through whatever the relief does across the rest of the footprint.
   Pinned so a terrain-noise tweak or a moved pad cannot leave a corner of the
   deck floating over a dip, or bury the deck inside a hill (a pad ship would
   spawn in the ground). Footprint and depth are the building mesh's box, top
   face at the origin: space_port.obj is x -12.99..12.99, y -41.11..15.00,
   z -10..0; runway.obj (utils/art/gen_runway.py) is a 2000 x 60 m deck on a 6 m
   slab banked out at 30 deg, graded here over deck+bank (kRunway* above; the
   mesh pin reads the OBJ). Returns whether this site
   was graded as a strip, so the caller can fail when a system has none to
   grade (#1133's rule: a pin that matches nothing passes silently). `deckStep`,
   when given, takes the deck's step across its own footprint so the caller can
   ask whether the survey would have measured the same thing; `stripGround` takes
   the ground's share of that step -- the figure the budget and the site notes
   quote -- which only a strip has. */
static bool check_pad_grounding(const std::string &logical,
                                const WorldBuilding &w, TerrainBody *hb,
                                double *deckStep = nullptr,
                                double *stripGround = nullptr) {
    double halfX = 13.0, yMin = -41.0, yMax = 15.0, slabDepth = 10.0;
    if(w.type == "runway") {
        halfX = kRunwayLen / 2.0 + kBankReach;
        yMin = -(kRunwayWid / 2.0 + kBankReach);
        yMax = -yMin;
        slabDepth = kRunwayDepth;
    }
    /* The game decides "is this a strip" from the RUNWAY flag (vehicle.cpp:1229
       stands a hull nose-along-deck, hsi.cpp:26 gives it a glideslope funnel)
       while this file takes the footprint box from the TYPE. If they disagree,
       the game drives on a deck the pin never measured -- a runway type without
       the flag gets graded over the pad box, and a flagged pad gets strip rules
       over a 26 m box that cannot show a step. So they must agree by rule. */
    if(w.hasFlag("RUNWAY") != (w.type == "runway")) {
        printf("FAIL %s: site '%s' is type '%s' with RUNWAY flag %s -- the game "
               "reads the flag (vehicle.cpp:1229, hsi.cpp:26) and this test "
               "measures the footprint from the type, so they have to agree\n",
               logical.c_str(), w.id.c_str(), w.type.c_str(),
               w.hasFlag("RUNWAY") ? "set" : "absent");
        g_failures++;
    }
    const glm::dvec3 up = w.dir();
    const glm::dmat3 orient =
        buildingOrient(up, w.heading_deg * std::numbers::pi / 180.0);
    double lo = 1e30, hi = -1e30;
    footprintStats(hb, up, w.height_m, orient, halfX, yMin, yMax, 2.0,
                   nullptr, nullptr, &lo, &hi);
    if(deckStep) { *deckStep = hi - lo; }
    if(w.hasFlag("RUNWAY")) {
        const double sag = deckSagFloor(hb, halfX, (yMax - yMin) / 2.0);
        const double ground = std::max(0.0, hi - lo - sag);
        if(stripGround) { *stripGround = ground; }
        /* Print a strip only when the ground under it is worth reading. Earth's
           twenty rows used to all grade 0.00 m, which was 80 rows of nothing a
           run (#1000 is about exactly this); this line is now where their range
           lives -- no test asserts it, so it cannot go stale on a generator move.
           The gate is "any ground at all", not "half the budget": a fraction
           hides the small-but-real cases. ksc_runway's 0.54 m of ground cleared
           the old 0.5 threshold by 0.04, and a slightly calmer site would have
           been silent while still not being flat. A quiet line now means the
           footprint really is level. */
        if(ground > 0.0) {
            printf("[stripfit] %-28s %-8s %-18s step=%.2f m (deck floor %.2f + "
                   "ground %.2f) budget=%.2f m (deck %.2f..%.2f m above ground)\n",
                   logical.c_str(), w.body.c_str(), w.id.c_str(), hi - lo, sag,
                   ground, kStripStepBudget, lo, hi);
        }
        if(ground > kStripStepBudget) {
            printf("FAIL %s: strip '%s' deck steps %.2f m from one end of its "
                   "footprint to the other, %.2f m of ground over the %.2f m a "
                   "strip may have once its %.2f m flat-deck floor is charged"
                   " -- the banks cannot bury that much relief inside the slab"
                   " (#1496)\n",
                   logical.c_str(), w.id.c_str(), hi - lo, ground,
                   kStripStepBudget, sag);
            g_failures++;
        }
    }
    if(lo <= 0.0) {
        printf("FAIL %s: pad '%s' deck sits %g m BELOW the ground across its "
               "footprint (a pad ship would spawn inside the terrain)\n",
               logical.c_str(), w.id.c_str(), -lo);
        g_failures++;
    }
    if(hi >= slabDepth) {
        printf("FAIL %s: pad '%s' deck sits %g m above the lowest ground on "
               "its footprint, past the %g m slab -- a corner floats\n",
               logical.c_str(), w.id.c_str(), hi, slabDepth);
        g_failures++;
    }
    return w.hasFlag("RUNWAY");
}

/* A pad deck's height above the body's sea-level DATUM: height_m lifts the deck
   clear of the surface sampled at the pad's own dir, and seaLevelRadius() is the
   sphere the air column and the ocean shell are weighed against (#850). So this is
   the DECK's own altitude; a hull parked on it rides a few metres higher still,
   because build_ship shifts it by the support margin (vehicle.cpp:209) -- which is
   why an in-game spawn at moho_pad reads ~130 m while the deck is 125.9. The
   number is not authored anywhere: it is generated terrain, so it moves when the
   noise does. #983: comments quoted Moho's pad at 911 m while this build puts the
   deck at 125.9 m. */
static double padDeckAsl(const WorldBuilding &w, const TerrainBody *hb) {
    const glm::dvec3 up = w.dir();
    return w.height_m + (double)hb->GetTerrainHeight(glm::vec3(up))
           - hb->seaLevelRadius();
}

// --- site survey (test CLI, #1277) ---------------------------------------
// Screens a body for runway-strip sites with check_pad_grounding's own rule;
// a candidate only takes a --limit slot once the shipped 2 m check has graded
// it. Usage, lattices and measured timings: docs/survey.md.
struct SurveyAsk {
    double lat = 0.0, lon = 0.0, heading = 0.0;
    bool fixedHeading = false;
};

struct SurveyOpts {
    std::string body;
    double len = kRunwayLen, wid = kRunwayWid;
    double budget = kStripStepBudget;
    /* m off the best-fit grade along the strip. The banks absorb a grade's
       wiggle the way they absorb relief (#1496), so this is a smoothness
       preference, not the old kerb guard; the budget is the real gate. 2.0
       clears every shipped strip (worst is ksc at 1.47) with margin. */
    double grade = 2.0;
    double azstep = 0.0;       // 0 = the default for the mode
    int limit = 12;
    bool near = false;
    double alat = 0.0, alon = 0.0, arad_km = 250.0;
    /* #1281: "--at" points, asked by the author instead of offered by the
       lattice. heading is only honoured when fixedHeading is set -- otherwise the
       azimuth search runs as it does for a sweep and the flattest answer wins. */
    std::vector<SurveyAsk> at;
    /* Grade the rows the shipped system carries instead of asking points: the
       question a generator change asks is "did the world I ship keep its
       strips", and no sweep of candidates answers that. */
    bool authored = false;
    /* #1339: threads for a lattice sweep. Default 1: this tool runs beside the
       desktop it was typed on, and taking every core of a 16-core box to save an
       author twenty seconds is a trade they did not agree to. */
    double gridDeg = 0.0;   // 0 = let the radius pick the lattice (#1340)
    int jobs = 1;
};

// The screen lattice. Below a footprint of about 3 x this, scoreStrip has too
// few centreline samples to fit a grade at all, so the CLI refuses smaller.
static constexpr double kScreenStep = 10.0;

// The lattice check_pad_grounding reads, and the one every printed figure comes
// from (#1277). Named because two call sites claim they are the same question.
static constexpr double kCheckStep = 2.0;

struct SurveySite {
    double lat = 0.0, lon = 0.0, heading = 0.0, height_m = 0.0;
    double step = 0.0;        // deck-to-ground range, as the check measures it
    double floor_m = 0.0;     // how much of that is the flat slab, not ground
    double uneven = 0.0;      // step - floor: what the budget is about
    double lo = 0.0;          // that deck's smallest clearance over its plot
    double ground_span = 0.0; // the ground's own range, for the print only
    double dev = 0.0;         // m off the best-fit grade along the length
    double min_asl = 0.0;     // lowest ground under the footprint, m above sea
    double dist_km = 0.0;     // cached for the sort and the print
};

// Great-circle distance between two lat/lon, km.
static double groundKm(double lat1, double lon1, double lat2, double lon2,
                       double radius) {
    const glm::dvec3 a = equirectDir(glm::radians(lon1), glm::radians(lat1));
    const glm::dvec3 b = equirectDir(glm::radians(lon2), glm::radians(lat2));
    return radius * std::acos(std::clamp(glm::dot(a, b), -1.0, 1.0)) / 1000.0;
}

/* What a heading_deg MEANS on the ground, in degrees from local east toward
   local north. It is not a compass bearing: heading spins the deck frame built
   by faceAlong(), whose base axis is a discrete pick (src/vehicle.cpp:458), so
   the same heading 5 reads as 5 deg north of east at lon 270 and 95 deg --
   within 5 deg of due north -- at lon 45. Printing only the authored number
   invites an author to read a runway designation ("strip 27") into a value that
   carries none. A strip is flown both ways, so the figure folds into [0, 180). */
static double azimuthFromEast(const glm::dvec3 &up, double heading_deg) {
    const glm::dmat3 orient =
        buildingOrient(up, heading_deg * std::numbers::pi / 180.0);
    const glm::dvec3 east = equirectEast(up);
    const glm::dvec3 north = equirectNorth(up, east);
    double az = std::fmod(std::atan2(glm::dot(orient[0], north),
                                     glm::dot(orient[0], east))
                          * 180.0 / std::numbers::pi, 180.0);
    if(az < 0.0) { az += 180.0; }
    // A strip lying exactly east-west can land on 180 - 1e-15, which prints as
    // "180 deg from east" and reads as a north-south heading.
    if(az > 180.0 - 1e-9) { az = 0.0; }
    return az;
}

// Score one candidate on the `step` lattice: deck step, worst departure from a
// best-fit grade, lowest ground, and the 0.5 m-proud height_m (#1261). Screening
// at height 0 decides what the authored height decides. False = unauthorable.
static bool scoreStrip(const TerrainBody *hb, const SurveyOpts &o,
                       double lat, double lon, double heading, SurveySite &s,
                       double step, SurveyCost *cost = nullptr,
                       GateReport *rep = nullptr) {
    if(rep) { *rep = GateReport(); }
    const glm::dvec3 up = equirectDir(glm::radians(lon), glm::radians(lat));
    const glm::dmat3 orient =
        buildingOrient(up, heading * std::numbers::pi / 180.0);
    const double g0 = (double)hb->GetTerrainHeight(glm::vec3(up));
    // Deck+bank, the same footprint check_pad_grounding grades: --size names the
    // flat deck, the banks reach kBankReach past it on every side.
    const double hx = o.len / 2.0 + kBankReach, hw = o.wid / 2.0 + kBankReach;
    double gmin = 1e30, gmax = -1e30, lo = 1e30, hi = -1e30;
    /* #1314: most of a whole-body sweep is ground nothing can be built on, and
       the two gates that catch it -- the sea floor and the step budget -- are
       decided by running extremes. Both are armed here rather than in
       footprintStats so the veto and the gates below stay one argument. */
    const double floor_m = deckSagFloor(hb, hx, hw);
    ScanVeto veto;
    veto.seaGroundMax = kStripMinAsl;
    veto.spreadMax = o.budget + floor_m;
    veto.cost = cost;
    veto.rep = rep;
    if(!footprintStats(hb, up, 0.0, orient, hx, -hw, hw, step,
                       &gmin, &gmax, &lo, &hi, &veto)) {
        return false;
    }
    /* Past this point the plot was read end to end, so whatever gate rejects it
       below has every figure to show; a veto stopped the scan early and does not. */
    if(rep) { rep->readPlot = true; }
    /* Least-squares grade along the centreline, then the worst departure from
       it. A strip may run at a constant grade uphill and a wheel rolling it
       never knows; what this bounds is the wiggle on top of that grade. It says
       nothing about cross-track relief, which reaches the survey through the
       step instead -- spelled out because "grade" invites reading the other
       question into it. */
    std::vector<double> us, zs;
    double su = 0, sz = 0, suu = 0, suz = 0;
    for(double u = -hx; u <= hx + 1e-9; u += step) {
        const double g = (double)hb->GetTerrainHeight(glm::vec3(
            glm::normalize(up * g0 + orient * glm::dvec3(u, 0.0, 0.0))));
        us.push_back(u);
        zs.push_back(g);
        su += u; sz += g; suu += u * u; suz += u * g;
    }
    // parseSurveyArgs refuses a footprint narrower than the lattice that samples
    // it, so the fit is always well posed here.
    assert(zs.size() >= 2);
    const size_t n = zs.size();
    const double grade = ((double)n * suz - su * sz) / ((double)n * suu - su * su);
    const double icpt = (sz - grade * su) / (double)n;
    double dev = 0;
    for(size_t i = 0; i < n; i++) {
        dev = std::max(dev, std::fabs(zs[i] - (icpt + grade * us[i])));
    }
    s.lat = lat; s.lon = lon; s.heading = heading;
    s.step = hi - lo;
    s.floor_m = floor_m;
    // The floor estimates the deck's share of the step, so on ground that is
    // flat to within the estimate the subtraction can come out a hair under
    // zero. A strip cannot be flatter than flat.
    s.uneven = std::max(0.0, s.step - s.floor_m);
    s.lo = lo;
    s.ground_span = gmax - gmin;
    s.dev = dev;
    s.min_asl = gmin - hb->seaLevelRadius();
    s.height_m = (gmax - g0) + 0.5;
    // Every one of these has to be a number before it is compared: a bare <=
    // reads a NaN as a pass, which is how #604 put it for CHECKs here.
    if(!std::isfinite(s.uneven) || !std::isfinite(dev)
       || !std::isfinite(s.min_asl)) {
        if(rep) { rep->name = "not a number"; }
        return false;
    }
    /* Named one at a time rather than folded into one expression: a sweep does
       not care why a plot went away, but an author asking about a single
       coordinate (#1281) needs which gate said no and by how much. */
    if(s.uneven > o.budget) {
        if(rep) { rep->name = "over budget"; rep->got = s.uneven; rep->want = o.budget; }
        return false;
    }
    if(dev > o.grade) {
        if(rep) { rep->name = "off grade"; rep->got = dev; rep->want = o.grade; }
        return false;
    }
    if(hb->surface.has_sea && s.min_asl <= kStripMinAsl) {
        if(rep) { rep->name = "under water"; rep->got = s.min_asl; rep->want = kStripMinAsl; }
        return false;
    }
    return true;
}

/* Several shipped files can define the same body with the same terrain -- Earth
   is in four -- and surveying identical ground four times only multiplies the
   output and the runtime. Bodies agree when every terrain parameter, the
   heightmap they sample and the seed rotation that orients the noise all agree,
   which is what the survey reads; anything else and the second sweep is a
   different world, so it runs. */
static std::string terrainSignature(const TerrainBody *hb) {
    const Surface &s = hb->surface;
    char b[96];
    std::string k;
    std::snprintf(b, sizeof b, "r%.0f a%.5g d%.5g p%.5g f%.5g o%d sea%.2f sea%d hm%d %dx%d",
                  (double)hb->radius, (double)s.amplitude,
                  (double)s.detail_amplitude, (double)s.persistence,
                  (double)s.frequency, (int)s.octaves, (double)s.sea_level,
                  s.has_sea ? 1 : 0, s.heightmap ? 1 : 0,
                  s.heightmap ? s.heightmap->w : 0,
                  s.heightmap ? s.heightmap->h : 0);
    k += b;
    for(int c = 0; c < 3; c++) {
        for(int r = 0; r < 3; r++) {
            std::snprintf(b, sizeof b, " %.7f", (double)s.seed_rot[c][r]);
            k += b;
        }
    }
    return k;
}

/* The 4 dp spelling a world_buildings row carries, and the number a survey line
   prints. Format then re-read rather than rounding the binary: the author pastes
   what was printed, so the measured point has to be that point, and a binary
   round-half can land on a different value than %.4f prints. */
static double snapDeg4(double deg) {
    char b[32];
    std::snprintf(b, sizeof b, "%.4f", deg);
    return std::stod(b);
}

/* One site, in the form an author pastes and the form the shipped check measures
   it in. Shared by the lattice sweep and --at (#1281) so the two can never grow
   two different answers to print. `asked` marks a point the author named rather
   than one the lattice offered, for which "how far from the anchor" is not a
   question. */
static void printSiteRow(const SurveySite &s, const SurveyOpts &o, size_t idx,
                         double alat, double alon, bool asked) {
    const glm::dvec3 up = equirectDir(glm::radians(s.lon), glm::radians(s.lat));
    // Paste-ready except for the name: two pasted sites that both fall back
    // to the catalog label "Runway" trip the label-uniqueness check below
    // (#883), and a site called site_7 is not a place a player is told
    // about. A pad-sized box gets a pad's line, because pasting a 56 m
    // "runway" with a length_m the HSI would bill an approach against is a
    // wrong object, not a short one.
    const bool padBox = o.len <= 120.0 && o.wid <= 120.0;
    if(padBox) {
        printf("[survey] {\"id\": \"pad_%zu\", \"type\": \"space_port\", "
               "\"body\": \"%s\", \"lat_deg\": %.4f, \"lon_deg\": %.4f, "
               "\"height_m\": %.2f, \"heading_deg\": %.2f, "
               "\"display_name\": \"Launch pad %zu\", \"flags\": "
               "[\"VAB_LAUNCH_PAD\"]}\n", idx + 1, o.body.c_str(), s.lat,
               s.lon, s.height_m, s.heading, idx + 1);
    } else {
        printf("[survey] {\"id\": \"site_%zu\", \"type\": \"runway\", \"body\": "
               "\"%s\", \"lat_deg\": %.4f, \"lon_deg\": %.4f, \"height_m\": "
               "%.2f, \"heading_deg\": %.2f, \"length_m\": %.0f, \"display_name\":"
               " \"Runway site %zu\", \"flags\": [\"VAB_LAUNCH_PAD\", "
               "\"RUNWAY\"]}\n", idx + 1, o.body.c_str(), s.lat, s.lon,
               s.height_m, s.heading, o.len, idx + 1);
    }
    char from[80];
    if(asked) {
        std::snprintf(from, sizeof from, "asked for by hand");
    } else {
        std::snprintf(from, sizeof from, "%.1f km from %.4f/%.4f", s.dist_km,
                      alat, alon);
    }
    printf("           %.2f m of ground for the budget (deck steps %.2f m, "
           "of which %.2f m is its flat-deck floor; the ground's own range "
           "is %.2f m)  grade dev %.2f m  lowest ground %.1f m ASL  deck "
           "%.2f..%.2f m above the ground it was authored for  %s  heading "
           "%.0f deg means %.0f deg from east\n",
           s.uneven, s.step, s.floor_m, s.ground_span, s.dev, s.min_asl,
           s.lo + s.height_m, s.lo + s.height_m + s.step, from,
           s.heading, azimuthFromEast(up, s.heading));
}

/* #1340: the ends of one lattice axis, counted in whole steps of an anchored grid.
   A lattice point is a multiple of `step` -- here the first at or above lo and the
   last at or below hi -- so it does not depend on where the sweep was asked to look,
   nor on which row of it is walking. That is what lets two sweeps of one region at
   different radii SHARE points instead of sliding a fraction of a step past each
   other: a radius change then adds points at the rim, and a site an author already
   picked stays on the lattice the next, wider, sweep will visit. */
static long gridFirst(double lo, double step) { return (long)std::ceil(lo / step - 1e-9); }
static long gridLast(double hi, double step) { return (long)std::floor(hi / step + 1e-9); }

/* The lattice one sweep walks (#1340). A lattice point is a whole multiple of the
   step, so the parallels and meridians belong to the body and not to the box the
   author asked for: widen --near and the points already inside stay exactly where
   they were, only the rim grows. The walk used to start at the edge of that box --
   latlo, and alon - lonspan for each row -- and lonspan depends on both the radius
   and the row's cos(lat), so a radius change slid every column by a fraction of the
   step. Measured on Kerbin at lat 20 between a 300 km and a 900 km sweep: the first
   column moves 0.842 deg, 8.3 km of ground, which is most of the 1.146 deg step, so
   of the 19 columns the two sweeps had in range NOT ONE was a place both sampled.
   Integer counters rather than `latp += step`, because a 6000-column row drifts in
   the addition and the lattice IS the point. */
struct SurveyGrid {
    /* How many degrees of longitude one of this grid's rows spans. A row's span
       comes from that row's own cos(lat): one span for the whole box either cuts
       the polar rows (the floor that used to do it surveyed ~1/10 of a 60 km disk
       near lat 88) or sweeps useless degrees of empty space at the equator. */
    double lonSpan(double lat) const {
        const double clat = std::max(0.02, std::cos(lat * std::numbers::pi / 180.0));
        return std::min(180.0, near ? arad_km / degKm / clat : 180.0);
    }

    bool near;
    double alat, alon, arad_km;   // what --near draws its circle around
    double bodyR, degKm;
    double step, latlo, lathi;
    long mlo, mhi;                // the lattice rows walked: mhi - mlo + 1 == rows
    long rows, colsWidest;        // the price: rows x the widest row in the box
};

/* The columns of one row: the multiples of step within lonspan degrees of the
   anchor, cut to exactly one turn when the span reaches a turn. The cut matters:
   a whole-body row asks for alon +- 180, and when the anchor is itself a multiple
   of the step that window holds 360/step + 1 columns, because -180 and +180 are
   the same meridian. Mun's sweep walked 85 of its 15385 points twice and scored
   them twice (15385 lattice points against 15300 distinct ones, #1340). A half-open
   turn loses nothing: a column beyond +-180 was never a place on the map. */
static void rowCols(const SurveyGrid &g, double lonspan, long &nFirst, long &nLast) {
    nFirst = gridFirst(g.alon - lonspan, g.step);
    nLast = gridLast(g.alon + lonspan, g.step);
    if(lonspan >= 180.0 - 1e-9) {
        nLast = nFirst + (long)std::llround(360.0 / g.step) - 1;
    }
}

static SurveyGrid surveyGrid(bool near, double alat, double alon,
                             double arad_km, double bodyR) {
    SurveyGrid g;
    g.near = near;
    g.alat = alat; g.alon = alon; g.arad_km = arad_km;
    g.bodyR = bodyR; g.degKm = bodyR * std::numbers::pi / 180.0 / 1000.0;
    // 25 grid steps across the requested radius: fine enough to find a plateau,
    // coarse enough that a 250 km box stays a minute of work.
    g.step = near ? std::max(0.03, arad_km / g.degKm / 25.0) : 2.0;
    /* A whole-body sweep stops 5 deg short of the poles: at a pole the row/lon box
       degenerates and a strip there is a polar-orbit question, not a runway one.
       Noted because polar_pad sits at 88.8 deg, so a sweep will never propose
       anything like it. */
    g.latlo = near ? std::max(-85.0, alat - arad_km / g.degKm) : -85.0;
    g.lathi = near ? std::min(85.0, alat + arad_km / g.degKm) : 85.0;
    // The row range is counted once, here, so the price quoted before a sweep and
    // the rows the sweep walks cannot drift apart (#1339 derived them a second time
    // inside runSweep and nothing anywhere said they were the same numbers).
    g.mlo = gridFirst(g.latlo, g.step);
    g.mhi = gridLast(g.lathi, g.step);
    g.rows = g.mhi - g.mlo + 1;
    // The widest row any row gets is the poleward edge of the box.
    long nFirst = 0, nLast = -1;
    rowCols(g, g.lonSpan(g.latlo), nFirst, nLast);
    g.colsWidest = nLast - nFirst + 1;
    return g;
}

/* Same box, another step (#1340). The automatic step is derived from the radius,
   so widening --near replaces the lattice instead of growing it: 300 km and 400 km
   around KSC share 124 of their 1986 points, because 400/25 km is not a whole
   number of 300/25 km. Asking for the same --grid twice is what makes "widen and
   keep the places already searched" true. Row and column counts are recomputed for
   the new step rather than carried over. */
static SurveyGrid gridAtStep(const SurveyGrid &g, double step) {
    SurveyGrid h = g;
    h.step = step;
    h.mlo = gridFirst(h.latlo, h.step);
    h.mhi = gridLast(h.lathi, h.step);
    h.rows = h.mhi - h.mlo + 1;
    long nFirst = 0, nLast = -1;
    rowCols(h, h.lonSpan(h.latlo), nFirst, nLast);
    h.colsWidest = nLast - nFirst + 1;
    return h;
}

/* Walk the grid. Each point is snapped to the 4 dp an author pastes (#1278) and
   wrapped to one meridian (#1315), and --near means the circle rather than the box
   that holds it, so points outside the radius are never measured. `dist_km` is the
   distance to the anchor, which is what the circle test needs anyway. */
static long surveyWalk(const SurveyGrid &g, long mFrom, long mTo,
                       const std::function<void(double lat, double lon,
                                                double dist_km)> &visit) {
    long visited = 0;
    for(long m = mFrom; m <= mTo; m++) {
        const double lat = snapDeg4(m * g.step);
        long nFirst = 0, nLast = -1;
        rowCols(g, g.lonSpan(lat), nFirst, nLast);
        for(long n = nFirst; n <= nLast; n++) {
            /* A whole-body sweep's lattice runs alon +- 180, so a candidate west of
               the anchor arrives past a turn (Kerbin's anchor 270.2865 once printed
               422.2865). Both spellings give the same dir() and the same ground;
               only one of them reads as a meridian in a pad file (#1315). */
            const double lon = wrapLonDeg(snapDeg4(n * g.step));
            const double dist = groundKm(g.alat, g.alon, lat, lon, g.bodyR);
            // --near means a radius, not the lat/lon square that boxes it in: at
            // 250 km a corner is 350 km out, and "within 250 km of the space port"
            // is the question #1275 asks. A property of the grid point, so it runs
            // once per point rather than once per azimuth.
            if(g.near && dist > g.arad_km) { continue; }
            visit(lat, lon, dist);
            visited++;
        }
    }
    return visited;
}

// The whole grid, which is what a sweep asked for by name walks.
static long surveyWalk(const SurveyGrid &g,
                       const std::function<void(double lat, double lon,
                                                double dist_km)> &visit) {
    return surveyWalk(g, gridFirst(g.latlo, g.step), gridLast(g.lathi, g.step),
                      visit);
}

/* What a lattice sweep measured, before anything is printed or filtered. A
   lattice point is independent: scoreStrip reads the body's noise and writes only
   its own SurveySite, so the ROW range splits across threads and the pieces
   concatenate back in row order -- which is what keeps the sort and the spacing
   filter that run after them asking the same question whoever ran them. Rows
   rather than points, because a row's column count comes from its own cos(lat)
   and a point split would have to know every row's span up front. The #1314
   tally is a counter, not a measurement, so it is per thread and summed; the body
   is read through const GetTerrainHeight, which is pure noise over params() and
   writes nothing (#1339). */
struct SweepResult {
    std::vector<SurveySite> found;
    long visited = 0;   // lattice points inside the requested circle
    long tried = 0;     // placements: points x azimuths
    SurveyCost cost;
    int parts = 1;      // row ranges actually run
};

static void walkRange(const TerrainBody *hb, const SurveyOpts &o,
                      const SurveyGrid &g, double azstep,
                      long rowFrom, long rowTo, SweepResult &out) {
    out.visited += surveyWalk(g, rowFrom, rowTo,
                              [&](double lat, double lon, double dist) {
        for(double az = 0; az < 180.0; az += azstep) {
            SurveySite s;
            out.tried++;
            if(scoreStrip(hb, o, lat, lon, az, s, kScreenStep, &out.cost)) {
                s.dist_km = dist;
                out.found.push_back(s);
            }
        }
    });
}

/* [first,last] ranges splitting `count` items from `from` across --jobs: none empty,
   none overlapping, none missed, in order, never more parts than items nor than
   this box has cores (asking for 64 threads on 16 is a way of saying "as fast as it
   goes", not a demand for 64). Splitting the lattice's rows and splitting a
   candidate list are the same problem, so #1339 and #1344 share this and its pins. */
static std::vector<std::pair<long, long>> indexRanges(long from, long count, int jobs) {
    std::vector<std::pair<long, long>> ranges;
    if(count <= 0) { return ranges; }
    long parts = std::min<long>(std::max(1, jobs), count);
    const unsigned hw = std::thread::hardware_concurrency();
    if(hw > 0) { parts = std::min<long>(parts, hw); }
    ranges.reserve((size_t)parts);
    for(long q = 0; q < parts; q++) {
        const long r0 = from + count * q / parts;
        const long r1 = from + count * (q + 1) / parts - 1;
        if(r1 >= r0) { ranges.emplace_back(r0, r1); }
    }
    return ranges;
}

/* A scope guard joins when its scope ends, so the threads and the guard have to live
   in a block that ends BEFORE anything reads what they wrote. #1339's first version
   joined at function scope -- after the merge -- and a threaded sweep came back with
   0 lattice points; the 1-job-vs-5-job equality pin went red on it. */
struct JoinThreads {
    std::vector<std::thread> &th;
    ~JoinThreads() {
        for(std::thread &t : th) { if(t.joinable()) { t.join(); } }
    }
};

/* Do each of the n items, on as many threads as the caller's partition allowed, and
   finish the rest on the calling thread if the box refuses to start another one. The
   guard matters on that path: a vector of joinable std::threads destroys into
   std::terminate, which would throw away the run (#1339). */
static void runIndexed(size_t n, const std::function<void(size_t q)> &each) {
    std::vector<std::thread> th;
    th.reserve(n);
    JoinThreads joiner{th};
    for(size_t q = 0; q < n; q++) {
        try {
            th.emplace_back([&, q] { each(q); });
        } catch(const std::system_error &) {
            for(size_t r = q; r < n; r++) { each(r); }   // the rest, on this thread
            break;
        }
    }
}

/* The row ranges --jobs splits a lattice across: whole rows, no row in two ranges,
   no row missed, in row order. On its own because the sweep and the pins have to
   agree on one formula -- while this lived only inside runSweep, the pin that was
   supposed to check the seam restated the arithmetic and stayed green against every
   mutation of the code it covered. An ask too small to hold a lattice point
   (rows <= 0, #1340) and jobs larger than the row count both come out sane rather
   than out of range. */
static std::vector<std::pair<long, long>> sweepRanges(const SurveyGrid &g, int jobs) {
    return indexRanges(g.mlo, g.mhi - g.mlo + 1, jobs);
}

static SweepResult runSweep(const TerrainBody *hb, const SurveyOpts &o,
                            const SurveyGrid &g, double azstep) {
    assert(g.mhi - g.mlo + 1 == g.rows);   // one grid, not one price and another walk
    const std::vector<std::pair<long, long>> ranges = sweepRanges(g, o.jobs);
    SweepResult all;
    if(ranges.size() <= 1) {
        walkRange(hb, o, g, azstep, g.mlo, g.mhi, all);
        return all;
    }
    std::vector<SweepResult> piece(ranges.size());
    runIndexed(ranges.size(), [&](size_t q) {
        walkRange(hb, o, g, azstep, ranges[q].first, ranges[q].second, piece[q]);
    });
    // Concatenated in row order, so a threaded sweep hands the sort below the
    // same list a single job hands it and the two cannot print different answers.
    for(SweepResult &q : piece) {
        all.found.insert(all.found.end(), q.found.begin(), q.found.end());
        all.visited += q.visited;
        all.tried += q.tried;
        all.cost += q.cost;
    }
    all.parts = (int)ranges.size();
    return all;
}

/* What a sweep's candidates did when the 2 m lattice re-graded them, counted apart
   from the sweep (#1339 review). The re-grade samples about 1.3e5 times a plot
   against the screen lattice's 2.2e3, so while it counted into the sweep's SurveyCost
   the printed figure "samples per plot measured" was a blend of two rulers: a
   whole-body Kerbin sweep quoted 27 per plot where the sweep itself spent 13, and
   Duna quoted 354.6 while 96 per cent of its plots stopped at their first veto. The
   veto is what that figure prices the next sweep with, so it is the sweep's own
   figure or nothing. On its own also because the spacing filter that runs in the same
   loop was then invisible to --jobs: on Eve and Duna that pass is bigger than the
   half --jobs sped up. */
struct ExactPass {
    std::vector<SurveySite> picks;
    long pass = 0, rejected = 0, tooClose = 0;
    SurveyCost cost;   // the 2 m lattice's, not the sweep's
    int parts = 1;     // candidate ranges actually run
};

/* Grade every candidate, then apply the spacing filter to the graded list. The
   filter has to see the sites already taken, so it stays one walk in sort order;
   grading has no such dependency and is the expensive half of the tool: 7212
   samples a candidate against the sweep's 455 a plot, which on Duna was 63.7 s of
   one core sitting behind a 2.5 s sweep, and on Eve 27.3 s behind 1.6 s. Grading
   splits the candidate list the way #1339 splits the lattice rows, on the same
   partition helper and the same join guard; the counts, the picks and their order
   are then identical whoever ran them, which is pinned rather than hoped (#1344). */
static ExactPass reGradeCandidates(const TerrainBody *hb, const SurveyOpts &o,
                                   const std::vector<SurveySite> &found,
                                   double spacing) {
    ExactPass ex;
    const std::vector<std::pair<long, long>> ranges =
        indexRanges(0, (long)found.size(), o.jobs);
    std::vector<SurveySite> graded(found.size());
    std::vector<unsigned char> ok(found.size(), 0);
    std::vector<SurveyCost> cost(ranges.size());
    runIndexed(ranges.size(), [&](size_t q) {
        for(long i = ranges[q].first; i <= ranges[q].second; i++) {
            const SurveySite &c = found[(size_t)i];
            SurveySite s = c;
            if(scoreStrip(hb, o, c.lat, c.lon, c.heading, s, kCheckStep,
                          &cost[q])) {
                graded[(size_t)i] = s;
                ok[(size_t)i] = 1;
            }
        }
    });
    for(const SurveyCost &c : cost) { ex.cost += c; }
    ex.parts = ranges.empty() ? 1 : (int)ranges.size();
    for(size_t i = 0; i < found.size(); i++) {
        if(!ok[i]) { ex.rejected++; continue; }
        ex.pass++;
        bool far = true;
        for(const SurveySite &p : ex.picks) {
            if(groundKm(p.lat, p.lon, graded[i].lat, graded[i].lon, hb->radius) < spacing) {
                far = false;
                break;
            }
        }
        if(!far) { ex.tooClose++; continue; }
        if((int)ex.picks.size() < o.limit) { ex.picks.push_back(graded[i]); }
    }
    return ex;
}

static long runSurvey(const System &sys, const std::string &logical,
                      const SurveyOpts &o) {
    TerrainBody *hb = sys.find(o.body);
    assert(hb != nullptr);   // the caller checks, and lists bodies if not
    // parseSurveyArgs refuses a polar --near for the same reason runSurvey would.
    assert(!o.near || std::fabs(o.alat) <= 75.0);
    // Distance is quoted from the body's default launch site: an airfield is
    // chosen relative to where the player already is.
    double alat = o.alat, alon = o.alon;
    if(!o.near) {
        for(const WorldBuilding &w : sys.world_buildings) {
            if(w.body == o.body && !w.orbital && !w.air
               && w.hasFlag("VAB_LAUNCH_PAD")) {
                alat = w.lat_deg; alon = w.lon_deg;
                break;
            }
        }
    }
    // The lattice this sweep samples: one step (25 across the asked radius) fixes
    // the parallels and meridians, and the price line and the walk below read both
    // from it, so a sweep cannot quote one grid and walk another (#1340).
    SurveyGrid grid = surveyGrid(o.near, alat, alon, o.arad_km, hb->radius);
    // --grid DEG pins the lattice instead of letting the radius pick it. The auto
    // step is radius/25, so a 300 km sweep and a 400 km sweep around one anchor do
    // NOT share their lattice (124 of 1986 points); the same --grid twice does,
    // which is what lets an author widen a search without moving the ground under
    // a site they already picked (#1340).
    if(o.gridDeg > 0.0) { grid = gridAtStep(grid, o.gridDeg); }
    const double step = grid.step;
    const double azstep = o.azstep > 0.0 ? o.azstep : (o.near ? 10.0 : 15.0);
    // Sites closer together than this are the same plateau measured twice. Kept
    // inside the asked-for radius, or a 4 km box prints "at least 5 km apart"
    // while being too small to hold two sites at that spacing.
    const double spacing = o.near ? std::min(o.arad_km,
                                             std::max(o.arad_km / 20.0, 5.0))
                                  : 10.0;
    const double sag = deckSagFloor(hb, o.len / 2.0 + kBankReach,
                                    o.wid / 2.0 + kBankReach);
    printf("[survey] %s body %s strip %gx%g m budget %.2f m of ground (deck "
           "steps up to %.2f m including its %.2f m flat-deck floor) grade dev "
           "<= %.2f m grid %.2f deg az %.0f deg%s\n", logical.c_str(),
           o.body.c_str(), o.len, o.wid, o.budget, o.budget + sag, sag, o.grade,
           step, azstep, o.near ? "" : " (whole body)");
    if(hb->surface.heightmap) {
        const auto &hm = *hb->surface.heightmap;
        // Says what the answer cannot be: on a mapped body the survey can only
        // see relief the map samples carry, so "flat" here is a resolution
        // statement as much as a ground statement.
        printf("[survey] %s is mapped at %dx%d: ground finer than %.0f x %.0f km "
               "is interpolated between map samples, not modelled, so every dry "
               "spot reads flat at strip scale (#1279).\n", o.body.c_str(),
               hm.w, hm.h,
               2.0 * std::numbers::pi * hb->radius / (double)hm.w / 1000.0,
               std::numbers::pi * hb->radius / (double)hm.h / 1000.0);
    }
    if(o.len != kRunwayLen || o.wid != kRunwayWid) {
        printf("[survey] note: the strip check grades a runway as its %.0fx%.0f m "
               "deck plus %.1f m of bank on every side (runway.obj) and this asked "
               "for %.0fx%.0f, so these sites are not what check_pad_grounding "
               "will measure.\n",
               kRunwayLen, kRunwayWid, kBankReach, o.len, o.wid);
        if(o.len <= 120.0 && o.wid <= 120.0) {
            printf("[survey] that box is pad-sized: a pad is graded by the slab "
                   "band, not the step budget, and its deck is 26x56 m of type "
                   "space_port, so the lines below are launch-pad candidates "
                   "screened for flatness.\n");
        }
    }

    /* Each lattice point is snapped to the 4 dp a row is authored and printed at
       before anything measures it. The height both halves read is a float at the
       body's radius -- terrainHeight() answers `radius + relief` in float, and at
       6.371e6 m one float step IS 0.5 m -- so moving a site a few metres can jump
       one of its samples half a metre, which is more than a tenth of the budget
       and plenty to move a candidate across it. An Earth sweep quoted 0.02 m of
       ground for a site whose pasted 4-dp row check_pad_grounding measured at
       0.51 m. Grading the number the author pastes is what keeps the survey and
       the shipped check asking one question. A consequence for anyone choosing a
       --budget on a mapped body: its samples only come in half-metre steps, so
       any budget below 0.5 m selects the same sites there (#1278). */
    /* Price it BEFORE it runs (#1314). An author waiting two minutes to learn a
       sweep was pointless has no way to narrow --near, so the sweep says what it
       is about to spend: the lattice is rows x columns x azimuths, and each plot
       asks a screen grid plus the centreline fit. For --near the columns are the
       widest any row in the box gets (a row's span is arad/cos(lat), so the
       poleward edge sets it, and one turn is the ceiling), and the radius test
       drops grid points that miss the circle without ever measuring them -- so
       this is what the sweep could spend, not what it will. Both figures come
       from the same SurveyGrid the walk below uses (#1340), so the price cannot
       quote a grid the sweep does not walk. */
    const long plotX = (long)((o.len + 2.0 * kBankReach) / kScreenStep) + 1;
    const long plotY = (long)((o.wid + 2.0 * kBankReach) / kScreenStep) + 1;
    const long perPlot = plotX * plotY + plotX;   // screen grid + centreline fit
    {
        const long azs = (long)std::ceil(180.0 / azstep);
        if(o.jobs > 1) {
            const long got = (long)sweepRanges(grid, o.jobs).size();
            const long asked = std::min<long>(o.jobs, grid.rows);
            printf("[survey] --jobs %d runs %ld: %s\n", o.jobs, got,
                   got < asked ? "this box has this many cores"
                   : o.jobs > grid.rows ? "the lattice has only this many rows to split"
                                        : "one range of lattice rows each");
        }
        const double whole = (double)grid.rows * (double)grid.colsWidest * (double)azs;
        printf("[survey] at most %ld x %ld x %ld = %.4g placements, %ld ground "
               "samples each: %.3g noise evaluations, ~%.0f s on one core if "
               "nothing were ever rejected. A rejected plot stops at the sample "
               "that decides it, so what it really spent prints with the "
               "results.\n",
               grid.rows, grid.colsWidest, azs, whole, perPlot,
               whole * (double)perPlot, whole * (double)perPlot * 1.3e-6);
    }
    /* The walk itself, on the grid priced above. A lattice point is a whole
       multiple of the step, which is what makes two sweeps of one region at
       different radii sample the SAME places -- see surveyGrid for why the walk
       used to start at the box edge instead, and what that cost an author
       iterating on --near (#1340). --jobs splits the row range; the pieces come
       back in row order, so the sort and the spacing filter below cannot tell how
       many threads ran the sweep (#1339). */
    const auto sweepStart = std::chrono::steady_clock::now();
    SweepResult sw = runSweep(hb, o, grid, azstep);
    const double sweepSec = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - sweepStart).count();
    std::vector<SurveySite> found = std::move(sw.found);
    const long visited = sw.visited;
    const long tried = sw.tried;
    const SurveyCost cost = sw.cost;
    /* A lattice box can hold points and the sweep still measure nothing: the step
       is derived from the radius, so a ring narrower than about half a step has no
       multiple of it inside the circle, and a box too narrow to hold one has none
       inside the box either. Either way the author sees "0 lattice points, 0
       placements: 0 clear" after a header that promised a few, with nothing telling
       them the ask was smaller than the tool's ruler (#1340). */
    if(visited == 0) {
        printf("[survey] nothing to measure: the %g km ask is %.4f deg wide and the "
               "lattice step is %.4f deg (%.3g km), so the %ld x %ld box around it "
               "holds no point that is both a multiple of the step and inside the "
               "radius. --grid %.4f for a lattice the ask does hold, or --at "
               "LAT,LON for one place (#1281).\n",
               o.arad_km, o.arad_km / grid.degKm, grid.step, grid.step * grid.degKm,
               grid.rows, grid.colsWidest,
               std::max(0.0005, o.arad_km / grid.degKm / 25.0));
        return 0;
    }
    if(sw.parts > 1) {
        printf("[survey] %d jobs: the lattice rows split %d ways and were "
               "concatenated back in row order, so the list below does not depend "
               "on how many threads ran it (#1339).\n", o.jobs, sw.parts);
    }
    /* Flattest first, then nearest. Unevenness decides whether a strip can be
       authored at all, so it leads; within a quarter-metre band of it the player
       reaches the close one, so distance breaks the tie. A bare flatness sort
       answers "where is the flattest rock" and returns sites 250 km out when one
       3 km away is 0.2 m bumpier. The band is a cliff by construction -- 0.249
       and 0.251 land on either side of it -- and it is a tie-break between sites
       that already clear the budget, not a grading. It ranks on the screen
       figure, so an exact re-measure can shuffle near-neighbours in the final
       list; the printed figures are the exact ones either way. */
    std::sort(found.begin(), found.end(), [&](const SurveySite &a,
                                              const SurveySite &b) {
        const long ba = (long)(a.uneven / 0.25), bb = (long)(b.uneven / 0.25);
        if(ba != bb) { return ba < bb; }
        return a.dist_km < b.dist_km;
    });
    /* Every candidate is re-graded on the 2 m lattice check_pad_grounding reads,
       through the same call with the same gates, so what is printed is that
       check's figure and the two lattices cannot drift into two different
       quantities. The screen steps over a bump between samples, so a candidate
       that clears 10 m can fail 2 m. All three outcomes are counted: a candidate
       dropped for spacing was never measured, and folding it into "failed the
       lattice" would credit the lattice with rejections it did not make. */
    const auto exactStart = std::chrono::steady_clock::now();
    const ExactPass ex = reGradeCandidates(hb, o, found, spacing);
    const double exactSec = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - exactStart).count();
    printf("[survey] %ld lattice points, %ld placements: %zu clear the budget on "
           "the %g m screen; of "
           "those %zu also clear it on the 2 m lattice the check reads, %zu fail "
           "that lattice, %zu sit within %.0f km of a site already taken; "
           "printing %zu\n", visited, tried, found.size(), kScreenStep, ex.pass,
           ex.rejected, ex.tooClose, spacing, ex.picks.size());
    /* What the sweep actually spent (#1314), next to the price printed before it
       started: the gap between the two is the veto working, and samples-per-plot
       is the figure that prices the next sweep without running it. The seconds
       are measured, so the "~N s if nothing were ever rejected" quote above can
       be checked against what this sweep took, and --jobs' speed-up is a figure
       on the screen rather than a hope (#1339). */
    printf("[survey] cost: %.2f s on %d job%s, %ld ground samples, %.1f per plot "
           "measured (a full lattice asks %ld); %ld of %ld plots stopped at a "
           "sample that decided them, so ~%.3g evaluations never ran\n",
           sweepSec, sw.parts, sw.parts == 1 ? "" : "s",
           cost.samples, tried ? (double)cost.samples / (double)tried : 0.0,
           tried * perPlot, cost.vetoes, tried,
           (double)(tried * perPlot - cost.samples));
    if(ex.pass + ex.rejected > 0) {
        printf("[survey] exact: %.2f s on %d job%s, %ld samples re-grading %zu "
               "candidates on the %g m lattice, %.0f per candidate -- not counted "
               "above, where the figures are the %g m sweep's alone (%zu of these "
               "%zu stopped at a veto)\n",
               exactSec, ex.parts, ex.parts == 1 ? "" : "s",
               ex.cost.samples, found.size(), kCheckStep,
               (double)ex.cost.samples / (double)(ex.pass + ex.rejected),
               kScreenStep, cost.vetoes, tried);
    }
    for(size_t k = 0; k < ex.picks.size(); k++) {
        printSiteRow(ex.picks[k], o, k, alat, alon, false);
    }
    return ex.pass;
}

// Parsed once, from argv; empty body means the survey was not asked for.
/* #1281: "does THIS coordinate work?" A lattice sweep can only offer its own
   points -- the nearest one to a real airfield is half a grid step away, and a
   site picked off an atlas pin is on no lattice at all -- so an author could not
   grade the coordinate they actually wanted, let alone the field's own runway
   alignment (which is why every row in the airfields table carries the survey's
   bearing instead). One point through the same scorer, on the lattice the shipped
   check reads, and the GATE that said no: a sweep throws a plot away without
   saying why, and for a single asked point a bare "no" is not an answer.

   With no heading given, the azimuth search runs as it does in a sweep and the
   flattest answer wins; with one, that heading is the only question. */
struct AskResult {
    bool ok = false;
    SurveySite site;          // the best pass, else the best bearing that got measured
    GateReport rep;           // why the best failure failed; rep.name is null on a pass
    int bearings = 0;         // headings asked
    int bearingsOk = 0;
};

static AskResult gradePoint(const TerrainBody *hb, const SurveyOpts &o,
                            const SurveyAsk &ask) {
    const double lat = snapDeg4(ask.lat);
    const double lon = wrapLonDeg(snapDeg4(ask.lon));   // #1315: same meridian, one spelling
    const double azstep = o.azstep > 0.0 ? o.azstep : 10.0;
    std::vector<double> heads;
    if(ask.fixedHeading) {
        heads.push_back(ask.heading);
    } else {
        for(double h = 0.0; h < 180.0; h += azstep) { heads.push_back(h); }
    }
    AskResult r;
    double bestKey = 0.0, worstKey = 0.0;
    for(double h : heads) {
        SurveySite s;
        GateReport rep;
        r.bearings++;
        if(scoreStrip(hb, o, lat, lon, h, s, kCheckStep, nullptr, &rep)) {
            r.bearingsOk++;
            // Flattest ground, and among equals the straightest grade.
            const double key = s.uneven + s.dev * 1e-3;
            if(!r.ok || key < bestKey) {
                r.ok = true;
                bestKey = key;
                r.site = s;
                r.rep = rep;   // readPlot is set: a pass read the whole plot
            }
            continue;
        }
        if(r.ok) { continue; }   // one bearing answers the question; keep the pass
        /* Keep the least bad bearing that ran its plot to the end, since that is
           the closest the author got and it has every figure. A veto-only failure
           has the gate and nothing else, so it only counts when nothing better
           exists. */
        if(rep.readPlot && (!r.rep.readPlot || s.uneven + s.dev * 1e-3 < worstKey)) {
            worstKey = s.uneven + s.dev * 1e-3;
            r.site = s;
            r.rep = rep;
        } else if(!r.rep.name) {
            r.rep = rep;
        }
    }
    return r;
}

static long runAsk(const System &sys, const std::string &logical,
                   const SurveyOpts &o) {
    TerrainBody *hb = sys.find(o.body);
    assert(hb != nullptr);   // the caller checks, and lists bodies if not
    const double sag = deckSagFloor(hb, o.len / 2.0 + kBankReach,
                                    o.wid / 2.0 + kBankReach);
    printf("[survey] %s body %s strip %gx%g m budget %.2f m of ground (deck "
           "steps up to %.2f m including its %.2f m flat-deck floor) grade dev "
           "<= %.2f m -- asked points, each graded on the %g m lattice the "
           "shipped check reads\n", logical.c_str(), o.body.c_str(), o.len,
           o.wid, o.budget, o.budget + sag, sag, o.grade, kCheckStep);
    if(o.jobs != 1) {
        printf("[survey] --jobs %d does nothing here: an ask grades the places you "
               "named, there is no lattice to split (#1281).\n", o.jobs);
    }
    long passes = 0;
    for(size_t k = 0; k < o.at.size(); k++) {
        const SurveyAsk &ask = o.at[k];
        const AskResult r = gradePoint(hb, o, ask);
        const double lat = snapDeg4(ask.lat), lon = wrapLonDeg(snapDeg4(ask.lon));
        if(r.ok) {
            passes++;
            printf("[survey] --at %.4f/%.4f: yes -- %d of %d bearings clear%s\n",
                   lat, lon, r.bearingsOk, r.bearings,
                   ask.fixedHeading ? " (the asked heading is the only one asked)"
                                    : ", flattest printed");
            printSiteRow(r.site, o, k, lat, lon, true);
            continue;
        }
        const char *g = r.rep.name ? r.rep.name : "rejected";
        if(r.rep.readPlot) {
            printf("[survey] --at %.4f/%.4f: no -- %s: %.2f m of ground for the "
                   "%.2f m the strip may step (deck steps %.2f m, of which %.2f m "
                   "is its flat-deck floor), grade dev %.2f m of %.2f m, lowest "
                   "ground %.1f m ASL; %d of %d bearings clear\n",
                   lat, lon, g, r.site.uneven, o.budget, r.site.step,
                   r.site.floor_m, r.site.dev, o.grade, r.site.min_asl,
                   r.bearingsOk, r.bearings);
        } else {
            // A veto decided this before the plot was read, so the only figures
            // are the ones that tripped the gate.
            printf("[survey] --at %.4f/%.4f: no -- %s: %.2f against a %.2f ceiling, "
                   "and the scan stopped at that sample; %d of %d bearings clear\n",
                   lat, lon, g, r.rep.got, r.rep.want, r.bearingsOk, r.bearings);
        }
    }
    return passes;
}

/* [m] The texel a direction lands on, un-interpolated. Docs quote texels where this file
   quotes samples, and over a coastline the two part by hundreds of metres (#1608). */
static int nearestTexel(const Heightmap &hm, const glm::vec3 &p) {
    float u, v;
    if(!hm.pixelUV(p, u, v)) { return 0; }
    const int i = ((int)std::lround(u) % hm.w + hm.w) % hm.w;
    const int j = std::clamp((int)std::lround(v), 0, hm.h - 1);
    return (int)hm.m[(size_t)j * hm.w + i];
}

/* #1608: one pin cannot see what the site floor does -- its ask is ABSOLUTE (datum +
   relief_site_floor), so a deep map error makes the flat patch WIDER, not taller. Ring the
   site to the margin and count where that ask outcrops the map. */
struct GroundBill { int samples = 0, dry = 0; double deep = 1e300; };
static GroundBill billApron(const Surface &sf, const glm::dvec3 &dir, double margin,
                            double radius) {
    GroundBill b;
    const glm::dvec3 ax = std::fabs(dir.x) < 0.9 ? glm::dvec3(1, 0, 0) : glm::dvec3(0, 1, 0);
    const glm::dvec3 e1 = glm::normalize(glm::cross(dir, ax));
    const glm::dvec3 e2 = glm::normalize(glm::cross(dir, e1));
    for(int a = 0; a < 8; a++) {
        const double th = (std::numbers::pi / 4.0) * (double)a;
        const glm::dvec3 away = std::cos(th) * e1 + std::sin(th) * e2;
        for(int k = 1; k <= 4; k++) {
            /* Ring CENTRES, not the margin edge: terrainSiteMask answers 0 at chord >= outer
               and a hair inside it, so a ring on the boundary can print a 1e-4 m ask and count
               as an outcrop. 0.5 m is far above that noise, far below the 15 m floor. */
            const double reach = margin * ((double)k - 0.5) / 4.0;
            const glm::vec3 p = glm::normalize(dir + (reach / radius) * away);
            const double mapAsl = (double)sf.heightmap->sample(p) - (double)sf.sea_level;
            b.samples++;
            if(mapAsl < b.deep) { b.deep = mapAsl; }
            const double ask = (double)sf.relief_site_floor
                             * (1.0 - (double)terrainSiteMask(p, sf, radius));
            if(ask - std::max(mapAsl, 0.0) > 0.5) { b.dry++; }
        }
    }
    return b;
}

/* The shipped table itself, graded: does the world we ship still hold its strips
   after a generator change? Each row is asked at the heading it carries (what a
   player gets) and with the azimuth search (a bad place vs a bad heading). */
static long runAuthored(const System &sys, const std::string &logical,
                        const SurveyOpts &o) {
    TerrainBody *hb = sys.find(o.body);
    assert(hb != nullptr);   // the caller checks, and lists bodies if not
    const double sag = deckSagFloor(hb, o.len / 2.0 + kBankReach,
                                    o.wid / 2.0 + kBankReach);
    printf("[survey] %s body %s strip %gx%g m budget %.2f m of ground (deck "
           "steps up to %.2f m including its %.2f m flat-deck floor) -- every "
           "shipped strip on this body\n", logical.c_str(), o.body.c_str(),
           o.len, o.wid, o.budget, o.budget + sag, sag);
    /* #1608: the site floor is ONE number per body while the map error it corrects is per
       row, and one pin cannot see either. What each column means, and the numbers it came
       with, are in docs/survey.md. */
    const Surface &sf = hb->surface;
    const bool mapped = (bool)sf.heightmap;
    if(mapped) {
        printf("[survey] %s ground: site floor %.0f m above the datum over a %.0f m margin"
               " -- map=/tex= heightmap, floor= the law's ask, ana= drawn, gen= ana-map,"
               " deep= lowest map in the margin, dry= ring samples it outcrops, m asl\n",
               logical.c_str(), (double)sf.relief_site_floor,
               (double)sf.relief_site_margin);
    }
    long rows = 0, pads = 0, own = 0, any = 0;
    long under = 0, island = 0;    // map at/under the datum; floor outcrops most of its apron
    double worstGen = 0.0, worstDry = 0.0;   // biggest invented step; driest apron
    std::string worstDryId;
    for(const WorldBuilding &wb : sys.world_buildings) {
        if(wb.body != o.body || wb.orbital || wb.air) { continue; }
        if(mapped) {
            const glm::vec3 d = glm::vec3(wb.dir());
            const double mapAsl = (double)sf.heightmap->sample(d) - (double)sf.sea_level;
            const double anaAsl = hb->GetTerrainHeight(d) - hb->seaLevelRadius();
            const float inside = 1.0f - terrainSiteMask(d, sf, (double)hb->radius);
            const double floorAsl = (double)sf.relief_site_floor * inside;
            if(mapAsl <= 0.0) { under++; }
            if(anaAsl - mapAsl > worstGen) { worstGen = anaAsl - mapAsl; }
            const GroundBill gb = billApron(sf, wb.dir(), (double)sf.relief_site_margin,
                                            (double)hb->radius);
            if(gb.dry * 2 > gb.samples) { island++; }
            if(gb.samples > 0 && (double)gb.dry / (double)gb.samples > worstDry) {
                worstDry = (double)gb.dry / (double)gb.samples;
                worstDryId = wb.id;
            }
            printf("[survey] --ground %-18s %9.4f/%9.4f %s map=%8.1f tex=%6d floor=%7.1f"
                   " ana=%8.1f gen=%7.1f deep=%8.1f dry=%d/%d\n",
                   wb.id.c_str(), snapDeg4(wb.lat_deg), wrapLonDeg(snapDeg4(wb.lon_deg)),
                   std::find(wb.flags.begin(), wb.flags.end(), "RUNWAY")
                       == wb.flags.end() ? "pad " : "strip",
                   mapAsl, nearestTexel(*sf.heightmap, d), floorAsl, anaAsl,
                   anaAsl - mapAsl, gb.deep, gb.dry, gb.samples);
        }
        if(std::find(wb.flags.begin(), wb.flags.end(), "RUNWAY")
           == wb.flags.end()) {
            pads++;   // a pad is graded by the slab band, not this budget
            continue;
        }
        rows++;
        // Grade the deck the row SHIPS, not the --size default: a 1500 m strip
        // graded at 2000 m reports a figure the game never asked for.
        SurveyOpts ro = o;
        if(wb.length_m > 0.0) { ro.len = wb.length_m; }
        SurveyAsk ask;
        ask.lat = wb.lat_deg;
        ask.lon = wb.lon_deg;
        ask.heading = wb.heading_deg;
        ask.fixedHeading = true;
        const AskResult a = gradePoint(hb, ro, ask);
        ask.fixedHeading = false;
        const AskResult b = gradePoint(hb, ro, ask);
        if(a.ok) { own++; }
        if(b.ok) { any++; }
        const std::string gate = a.ok ? std::string("-")
                                      : std::string(a.rep.name ? a.rep.name
                                                               : "rejected");
        printf("[survey] --authored %-18s %9.4f/%9.4f %4.0fx%-4.0f hdg %6.1f | "
               "its heading: %-3s %6.2f m (%s) | any heading: %-3s %6.2f m, "
               "%d of %d clear\n",
               wb.id.c_str(), snapDeg4(wb.lat_deg), wrapLonDeg(snapDeg4(wb.lon_deg)),
               ro.len, ro.wid, wb.heading_deg, a.ok ? "yes" : "no", a.site.uneven,
               gate.c_str(), b.ok ? "yes" : "no", b.site.uneven, b.bearingsOk,
               b.bearings);
    }
    printf("[survey] --authored %s: %ld of %ld strips grade at their own "
           "heading, %ld at some heading (%ld rows are pads, not strips)\n",
           o.body.c_str(), own, rows, any, pads);
    if(mapped) {
        printf("[survey] --authored %s ground: %ld of %ld rows lie at or under the datum ON"
               " THE MAP; %ld stand where the floor outcrops most of its own apron (worst"
               " %s, %.0f%% of the ring); the generator stands up to %.1f m above the map"
               " (#1608)\n", o.body.c_str(), under, rows + pads, island,
               worstDryId.c_str(), 100.0 * worstDry, worstGen);
    }
    return own;
}

static SurveyOpts g_survey;

/* Reads `want` numbers from argv into v: one per argv entry, or several in one
   entry separated by commas ("--near 51.47,-0.454,100" and "--near 51.47 -0.454
   100" both work). Fewer than `want` means an argument error, and so does a
   surplus field or a token stod cannot read whole -- including one that throws,
   which would otherwise abort the test binary instead of exiting 1. */
static std::vector<double> takeNums(int argc, char **argv, int &i, int want) {
    std::vector<double> v;
    while(i + 1 < argc && (int)v.size() < want) {
        const std::string tok = argv[++i];
        // A following flag is the end of THIS flag's numbers, not a bad number:
        // "--micro 45 --grid 2" reads as micro=45, grid=2. Only a token that
        // isn't a flag and isn't a number is a typo.
        if(tok.rfind("--", 0) == 0) { --i; break; }
        size_t pos = 0;
        while(pos <= tok.size() && (int)v.size() < want) {
            const size_t comma = tok.find(',', pos);
            const std::string part = tok.substr(
                pos, comma == std::string::npos ? std::string::npos
                                                : comma - pos);
            if(part.empty()) { return {}; }
            try {
                size_t eaten = 0;
                const double d = std::stod(part, &eaten);
                if(eaten != part.size() || !std::isfinite(d)) { return {}; }
                v.push_back(d);
            } catch(const std::exception &) {
                return {};
            }
            if(comma == std::string::npos) { break; }
            // A field left over after the flag got its numbers is a typo, not
            // a free pass: "--budget 1,2" must not quietly read as "--budget 1".
            if((int)v.size() == want) { return {}; }
            pos = comma + 1;
        }
    }
    return v;
}

/* --at LAT,LON[,HEADING] (#1281). One argv entry, comma-split, 2 or 3 numbers --
   not spread across entries the way takeNums allows, because the heading is
   optional and "--at 50.03 8.57 112" cannot say which of 8.57 and 112 is the
   longitude. Same strictness as takeNums about a token stod cannot read whole. */
static bool parseAtSpec(const std::string &tok, SurveyAsk &ask) {
    std::vector<double> v;
    size_t pos = 0;
    while(pos <= tok.size()) {
        const size_t comma = tok.find(',', pos);
        const std::string part = tok.substr(
            pos, comma == std::string::npos ? std::string::npos : comma - pos);
        if(part.empty()) { return false; }
        try {
            size_t eaten = 0;
            const double d = std::stod(part, &eaten);
            if(eaten != part.size() || !std::isfinite(d)) { return false; }
            v.push_back(d);
        } catch(const std::exception &) {
            return false;
        }
        if(comma == std::string::npos) { break; }
        pos = comma + 1;
    }
    if(v.size() < 2 || v.size() > 3) { return false; }
    ask.lat = v[0];
    ask.lon = v[1];
    if(v.size() == 3) { ask.heading = v[2]; ask.fixedHeading = true; }
    /* A pole is not a place. Longitude gets two turns of slack rather than the
       one the loader allows a pad (#1315): the survey printed unwrapped numbers
       until that fix, so an author pasting a coordinate out of an old sweep is
       asking a real question -- gradePoint wraps it and prints the canonical row.
       Past two turns, no spelling is recoverable. */
    return std::fabs(ask.lat) <= 90.0 && std::fabs(ask.lon) <= 720.0;
}

static bool parseSurveyArgs(int argc, char **argv) {
    for(int i = 3; i < argc; i++) {
        const std::string a = argv[i];
        if(a == "--at") {
            if(i + 1 >= argc) { return false; }
            SurveyAsk ask;
            if(!parseAtSpec(argv[++i], ask)) { return false; }
            // Manners, not physics: each ask is a thousand terrain samples, and
            // a shell loop that feeds one a million coordinates is a hang that
            // prints nothing at all.
            if(g_survey.at.size() >= 256) { return false; }
            g_survey.at.push_back(ask);
            continue;
        }
        if(a == "--authored") { g_survey.authored = true; continue; }
        if(a == "--micro") {
            /* AMP,NOCT,PERS: the same globals the game's --terrain-micro sets, so
               the siting rule can price a generator policy before anyone authors
               it -- a band that drowns twenty runways is not a look decision.
               1-3 values, like the game's own, so a dial typed for osp works here
               too (omitted fields keep the authored octaves/persistence). */
            const std::vector<double> v = takeNums(argc, argv, i, 3);
            if((int)v.size() < 1 || v[0] < 0.0 || v[0] > 2000.0
               || ((int)v.size() > 1 && (v[1] < 1.0 || v[1] > 8.0))
               || ((int)v.size() > 2 && (v[2] <= 0.0 || v[2] > 1.0))) {
                return false;
            }
            terrain_micro_amplitude = (float)v[0];
            if((int)v.size() > 1) { terrain_micro_octaves = (int)v[1]; }
            if((int)v.size() > 2) { terrain_micro_persistence = (float)v[2]; }
            continue;
        }
        if(a == "--residual") {
            // The long end of the same field: what surface.detail_amplitude is
            // on this body, replaced -- so a wavelength choice can be priced
            // against the strip rule rather than argued from a picture.
            const std::vector<double> v = takeNums(argc, argv, i, 1);
            if((int)v.size() < 1 || v[0] < 0.0 || v[0] > 4000.0) {
                return false;
            }
            terrain_residual_amplitude = (float)v[0];
            continue;
        }
        if(a == "--relief-margin") {
            // Ramps both FBM terms in over N metres of MAP height instead of
            // everywhere, which is what makes a big residual survivable for a
            // coastal deck (#1578). 0 = everywhere, as authored.
            const std::vector<double> v = takeNums(argc, argv, i, 1);
            if((int)v.size() < 1 || v[0] < 0.0 || v[0] > 20000.0) { return false; }
            terrain_relief_margin = (float)v[0];
            continue;
        }
        if(a == "--relief-site") {
            // Radius inside which the FBM terms vanish around each authored site
            // (#1579) -- the mask that can coexist with a near-field band, unlike
            // the datum mask, because Earth's sites are not the only lowlands.
            const std::vector<double> v = takeNums(argc, argv, i, 1);
            if((int)v.size() < 1 || v[0] < 0.0 || v[0] > 100000.0) { return false; }
            terrain_relief_site_margin = (float)v[0];
            continue;
        }
        const int want = a == "--size" ? 2 : a == "--near" ? 3 : 1;
        if(a != "--size" && a != "--near" && a != "--budget"
           && a != "--limit" && a != "--grade" && a != "--az-step"
           && a != "--grid" && a != "--jobs") {
            return false;
        }
        const std::vector<double> v = takeNums(argc, argv, i, want);
        if((int)v.size() < want) { return false; }
        if(a == "--size") { g_survey.len = v[0]; g_survey.wid = v[1]; }
        if(a == "--budget") { g_survey.budget = v[0]; }
        if(a == "--grade") { g_survey.grade = v[0]; }
        if(a == "--az-step") { g_survey.azstep = v[0]; }
        if(a == "--limit") {
            /* 3.7 and 1e30 are both typos: one rounds to a count nobody asked
               for, the other is UB to cast. */
            if(v[0] != std::floor(v[0]) || v[0] < 1.0 || v[0] > 100000.0) {
                return false;
            }
            g_survey.limit = (int)v[0];
        }
        if(a == "--grid") {
            /* Degrees, and bounded: below the 2 m check lattice or above a 20 deg
               world the author meant something else (#1340). */
            if(v[0] < 0.001 || v[0] > 20.0) { return false; }
            g_survey.gridDeg = v[0];
        }
        if(a == "--jobs") {
            /* A thread count is a count, not a measurement: 1.5 jobs and 1e9 jobs
               are both typos, and the ceiling is manners on a shared machine. */
            if(v[0] != std::floor(v[0]) || v[0] < 1.0 || v[0] > 64.0) { return false; }
            g_survey.jobs = (int)v[0];
        }
        if(a == "--near") {
            g_survey.near = true;
            g_survey.alat = v[0]; g_survey.alon = v[1]; g_survey.arad_km = v[2];
        }
    }
    /* The footprint has to be wider than the screen lattice that measures it: at
       a 5 m strip the screen takes one sample, the grade fit divides by zero and
       every NaN comparison below quietly becomes a pass. The upper bounds are not
       physics but manners -- --size 1e7,30 or --az-step 0.001 turns the sweep
       into a hang that prints nothing at all. */
    return g_survey.len >= 3.0 * kScreenStep && g_survey.wid >= kScreenStep
           && g_survey.len <= 20000.0 && g_survey.wid <= 2000.0
           && g_survey.budget > 0.0 && g_survey.grade >= 0.0
           && (g_survey.azstep == 0.0
               || (g_survey.azstep >= 0.5 && g_survey.azstep <= 90.0))
           && g_survey.limit > 0 && g_survey.arad_km > 0.0   // jobs: checked inline
           && g_survey.arad_km <= 20000.0
           && std::fabs(g_survey.alon) <= 360.0
           // One point list or the shipped table, never both: which one answers
           // the question changes what the exit code means.
           && !(g_survey.authored && (!g_survey.at.empty() || g_survey.near));
}

int main(int argc, char **argv) {
    if(argc > 1) {
        if(std::string(argv[1]) != "--survey") {
            printf("usage: %s [--survey BODY [--size LEN,WID] "
                   "[--near LAT,LON,RADIUS_KM] [--at LAT,LON[,HEADING]] "
                   "[--budget M] [--grade M] [--az-step DEG] [--grid DEG] "
                   "[--jobs N] [--limit N] [--authored] [--micro AMP,NOCT,PERS]"
                   " [--residual AMP] [--relief-margin M] [--relief-site M]]\n",
                   argv[0]);
            return 1;
        }
        if(argc < 3) {
            printf("--survey needs a body name\n");
            return 1;
        }
        g_survey.body = argv[2];
        if(!parseSurveyArgs(argc, argv)) {
            printf("bad --survey arguments\n");
            return 1;
        }
        /* A polar --near anchor is refused rather than answered: within 15 deg of
           a pole, degrees of longitude stop being distance, the radius box
           degenerates, and rows past 90 deg mirror rows already swept. Answering
           a tenth of the asked-for area is worse than saying no. */
        if(g_survey.near && std::fabs(g_survey.alat) > 75.0) {
            printf("survey: --near at lat %.2f is refused -- within 15 deg of a "
                   "pole, degrees of longitude are not distance and the radius "
                   "cannot be boxed. Sweep the body, or move the anchor.\n",
                   g_survey.alat);
            return 1;
        }
    }
    // --- catalog ---------------------------------------------------------
    BuildingsCatalog cat = load_buildings_catalog("res/data/buildings.json");
    CHECK(cat.buildings.size() >= 1);
    CHECK(cat.find("space_port") != nullptr);
    CHECK(cat.find("nope") == nullptr);
    {
        const BuildingDef *d = cat.find("space_port");
        CHECK(d != nullptr);
        if(d) {
            CHECK(!d->mesh.empty());
            CHECK(!d->texture.empty());
            CHECK(d->label() == d->display_name || d->display_name.empty());
        }
    }
    CHECK(expect_throw([]() { load_buildings_catalog("res/no_such_buildings.json"); }));

    /* The runway box the grounding rule grades is the MESH's box: read it back
       from runway.obj so a regenerated deck cannot drift from the constants the
       check, the survey and deckGapM share (#1275: nothing tied length_m to the
       mesh). Deck verts sit at z=0; the banked bottom is kRunwayDepth below and
       kBankReach wider on every side. */
    {
        std::ifstream f("res/meshes/runway.obj");
        CHECK(f.is_open());
        double deckHX = 0, deckHY = 0, botHX = 0, botHY = 0, depth = 0;
        std::string line;
        while(std::getline(f, line)) {
            if(line.rfind("v ", 0) != 0) { continue; }
            double x, y, z;
            if(std::sscanf(line.c_str(), "v %lf %lf %lf", &x, &y, &z) != 3) {
                continue;
            }
            if(z == 0.0) {
                deckHX = std::max(deckHX, std::fabs(x));
                deckHY = std::max(deckHY, std::fabs(y));
            } else {
                botHX = std::max(botHX, std::fabs(x));
                botHY = std::max(botHY, std::fabs(y));
                depth = std::max(depth, -z);
            }
        }
        CHECK(std::fabs(deckHX - kRunwayLen / 2.0) < 1e-3);
        CHECK(std::fabs(deckHY - kRunwayWid / 2.0) < 1e-3);
        CHECK(std::fabs(depth - kRunwayDepth) < 1e-3);
        CHECK(std::fabs((botHX - deckHX) - kBankReach) < 1e-3);
        CHECK(std::fabs((botHY - deckHY) - kBankReach) < 1e-3);
    }

    // --- instance parse --------------------------------------------------
    {
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "a", "type": "space_port", "body": "Earth",
                 "lat_deg": 10.0, "lon_deg": 20.0,
                 "height_m": 7.5, "heading_deg": 45.0, "length_m": 900.0,
                 "flags": ["VAB_LAUNCH_PAD"]}
            ]})");
        std::vector<WorldBuilding> ws = parse_world_buildings(doc, "mem");
        CHECK(ws.size() == 1);
        CHECK(ws[0].id == "a");
        CHECK(ws[0].hasFlag("VAB_LAUNCH_PAD"));
        CHECK(!ws[0].hasFlag("NOPE"));
        CHECK(ws[0].height_m == 7.5);
        CHECK(ws[0].heading_deg == 45.0);
        CHECK(ws[0].length_m == 900.0);
        // degrees -> equirectDir(radians)
        const glm::dvec3 want = equirectDir(20.0 * std::numbers::pi / 180.0,
                                            10.0 * std::numbers::pi / 180.0);
        CHECK(vnear(ws[0].dir(), want));
    }
    {
        // defaults: height_m 5, heading 0, no length (a point pad), no flags
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "a", "type": "t", "body": "B", "lat_deg": 0, "lon_deg": 0}
            ]})");
        std::vector<WorldBuilding> ws = parse_world_buildings(doc, "mem");
        CHECK(ws.size() == 1);
        CHECK(ws[0].height_m == 5.0);
        CHECK(ws[0].heading_deg == 0.0);
        CHECK(ws[0].length_m == 0.0);
        CHECK(ws[0].flags.empty());
    }
    {
        /* A deck span is a ruler, so a negative one is refused rather than folded:
           length_m/2 along the axis is where the threshold an approach measures from
           stands, and a negative value would put it past the far end (#1246). */
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "a", "type": "t", "body": "B", "lat_deg": 0, "lon_deg": 0,
                 "length_m": -100}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
    }
    CHECK(parse_world_buildings(nlohmann::json::object(), "mem").empty());
    {
        nlohmann::json doc = nlohmann::json::parse(R"({"world_buildings": {}})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
    }
    {
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [{"id": "x", "type": "t", "body": "B"}]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); })); // no lat/lon
    }
    {
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "x", "type": "t", "body": "B", "lat_deg": 91, "lon_deg": 0}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
    }
    {
        /* #1315: longitude is the one degree value a file may write past a turn.
           dir() runs it through cos/sin, so -44.4175 and 315.5825 name one
           meridian and both are legitimate spellings -- Earth's west sites use the
           negative one, the rest of the catalog runs 0..360. One turn either way
           is the window the shipped-table pin keeps too; beyond it the number stops
           naming a place. 422.2865 is what the whole-body survey lattice used to
           print for 62.2865 (a paste, not a decision), and 1e12 leaves cos() with
           no digits to say which meridian was meant at all. */
        auto lonRow = [](double lon) {
            return nlohmann::json::parse(std::string(R"({"world_buildings":[{"id":"x","type":"t","body":"B",)"
                                                     "\"lat_deg\": -0.0954, \"lon_deg\": "
                                                     + std::to_string(lon) + "}]}" ));
        };
        for(double lon : { -0.4375, -44.4175, 0.0, 270.2865, 315.5825, -360.0, 360.0 }) {
            CHECK(parse_world_buildings(lonRow(lon), "mem").size() == 1);
        }
        for(double lon : { 360.0001, 422.2865, -361.0, 1e12 }) {
            CHECK(expect_throw([&]() { parse_world_buildings(lonRow(lon), "mem"); }));
        }
        /* The bound is a spelling rule, not a position rule: two rows that name
           one meridian have to stand in one place. */
        {
            const std::vector<WorldBuilding> w = parse_world_buildings(lonRow(315.5825), "mem");
            const std::vector<WorldBuilding> v = parse_world_buildings(lonRow(-44.4175), "mem");
            CHECK(w.size() == 1 && v.size() == 1);
            CHECK(vnear(w[0].dir(), v[0].dir()));
        }
    }
    {
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "x", "type": "t", "body": "B", "lat_deg": 0, "lon_deg": 0},
                {"id": "x", "type": "t", "body": "B", "lat_deg": 0, "lon_deg": 1}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
    }

    // --- orbital instance parse ------------------------------------------
    {
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "st", "type": "station", "body": "Kerbin",
                 "orbit": {"alt_m": 400000, "inc_deg": 51.6, "raan_deg": 10,
                           "phase_deg": 90},
                 "attitude": "body-fixed",
                 "spin": {"rate_deg_s": 2.0, "axis": [0, 0, 1]},
                 "flags": ["ORBITAL"]}
            ]})");
        std::vector<WorldBuilding> ws = parse_world_buildings(doc, "mem");
        CHECK(ws.size() == 1);
        CHECK(ws[0].orbital);
        CHECK(ws[0].orb_alt_m == 400000.0);
        CHECK(ws[0].orb_inc_deg == 51.6);
        CHECK(ws[0].orb_phase_deg == 90.0);
        CHECK(ws[0].att_mode == "body-fixed");
        CHECK(ws[0].spin_rate_deg_s == 2.0);
        CHECK(vnear(ws[0].spin_axis, glm::dvec3(0, 0, 1)));
    }
    {
        // defaults: attitude body-fixed, no spin, inc/raan/phase 0
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "st", "type": "station", "body": "Kerbin",
                 "orbit": {"alt_m": 300000}}
            ]})");
        std::vector<WorldBuilding> ws = parse_world_buildings(doc, "mem");
        CHECK(ws.size() == 1 && ws[0].orbital);
        CHECK(ws[0].att_mode == "body-fixed");
        CHECK(ws[0].spin_rate_deg_s == 0.0);
        CHECK(ws[0].orb_inc_deg == 0.0);
    }
    {   // orbital XOR surface lat/lon
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "st", "type": "station", "body": "Kerbin",
                 "orbit": {"alt_m": 300000}, "lat_deg": 0, "lon_deg": 0}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
    }
    {   // missing alt_m
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "st", "type": "station", "body": "Kerbin", "orbit": {}}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
    }
    {   // non-positive alt_m
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "st", "type": "station", "body": "Kerbin",
                 "orbit": {"alt_m": -5}}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
    }
    {   // bad attitude
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "st", "type": "station", "body": "Kerbin",
                 "orbit": {"alt_m": 300000}, "attitude": "sideways"}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
    }
    {   // zero spin axis
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "st", "type": "station", "body": "Kerbin",
                 "orbit": {"alt_m": 300000},
                 "spin": {"rate_deg_s": 1, "axis": [0, 0, 0]}}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
    }
    {   // non-numeric angle: a contextual runtime_error, not a json type_error
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "st", "type": "station", "body": "Kerbin",
                 "orbit": {"alt_m": 300000, "inc_deg": "lots"}}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
    }

    // --- air instance parse (balloon platforms) ---------------------------
    {
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "bp", "type": "balloon_platform", "body": "Venus",
                 "air": {"alt_m": 56000, "lat_deg": 10, "lon_deg": 0},
                 "heading_deg": 180,
                 "flags": ["VAB_LAUNCH_PAD", "AIR_PLATFORM"]}
            ]})");
        std::vector<WorldBuilding> ws = parse_world_buildings(doc, "mem");
        CHECK(ws.size() == 1);
        CHECK(ws[0].air && !ws[0].orbital);
        CHECK(ws[0].air_alt_m == 56000.0);
        CHECK(ws[0].air_lat_deg == 10.0);
        CHECK(ws[0].air_lon_deg == 0.0);
        CHECK(ws[0].heading_deg == 180.0);
        CHECK(ws[0].hasFlag("AIR_PLATFORM"));
    }
    {   // air XOR surface lat/lon
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "bp", "type": "balloon_platform", "body": "Venus",
                 "air": {"alt_m": 56000, "lat_deg": 10, "lon_deg": 0},
                 "lat_deg": 0, "lon_deg": 0}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
    }
    {   // air XOR orbit
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "bp", "type": "balloon_platform", "body": "Venus",
                 "air": {"alt_m": 56000, "lat_deg": 10, "lon_deg": 0},
                 "orbit": {"alt_m": 300000}}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
    }
    {   // missing / non-positive alt_m
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "bp", "type": "balloon_platform", "body": "Venus",
                 "air": {"lat_deg": 10, "lon_deg": 0}}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
        nlohmann::json doc2 = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "bp", "type": "balloon_platform", "body": "Venus",
                 "air": {"alt_m": 0, "lat_deg": 10, "lon_deg": 0}}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc2, "mem"); }));
    }
    {   // missing lat_deg / lon_deg
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "bp", "type": "balloon_platform", "body": "Venus",
                 "air": {"alt_m": 56000, "lon_deg": 0}}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
        nlohmann::json doc2 = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "bp", "type": "balloon_platform", "body": "Venus",
                 "air": {"alt_m": 56000, "lat_deg": 10}}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc2, "mem"); }));
    }
    {   // polar platform: the drift divides by cos(lat), refused not clamped
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "bp", "type": "balloon_platform", "body": "Venus",
                 "air": {"alt_m": 56000, "lat_deg": 89, "lon_deg": 0}}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
    }
    {   // non-numeric lat: contextual runtime_error, not a json type_error
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "bp", "type": "balloon_platform", "body": "Venus",
                 "air": {"alt_m": 56000, "lat_deg": "north", "lon_deg": 0}}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
    }
    {   // attitude/spin are orbital-only; an air platform holds heading_deg
        nlohmann::json doc = nlohmann::json::parse(R"({
            "world_buildings": [
                {"id": "bp", "type": "balloon_platform", "body": "Venus",
                 "air": {"alt_m": 56000, "lat_deg": 10, "lon_deg": 0},
                 "attitude": "body-fixed"}
            ]})");
        CHECK(expect_throw([&]() { parse_world_buildings(doc, "mem"); }));
    }
    {   // the catalog entry carries the deck-only collision mesh
        const BuildingDef *bp = cat.find("balloon_platform");
        CHECK(bp != nullptr);
        if(bp != nullptr) {
            CHECK(bp->collision_mesh == "meshes/balloon_platform_deck.obj");
        }
    }

    // --- air placement validation (needs a real system's bodies) ----------
    {
        System sys;
        if(load_shipped("res/systems/solar_system.json", sys)) {
            auto airOn = [&](const char *body, double alt) {
                WorldBuilding w;
                w.id = "probe"; w.type = "balloon_platform"; w.body = body;
                w.air = true; w.air_alt_m = alt;
                w.air_lat_deg = 10.0; w.air_lon_deg = 0.0;
                return w;
            };
            const std::vector<WorldBuilding> saved = sys.world_buildings;
            // Venus has wind-bearing air up to 116 km: 56 km is a valid float.
            sys.world_buildings = {airOn("Venus", 56000)};
            bool ok = true;
            try { validate_world_buildings(sys, cat); }
            catch(const std::exception &) { ok = false; }
            CHECK(ok);
            // Above the air top: vacuum, nothing to float in.
            sys.world_buildings = {airOn("Venus", 120000)};
            CHECK(expect_throw([&]() { validate_world_buildings(sys, cat); }));
            // The Moon has no atmosphere at all.
            sys.world_buildings = {airOn("Moon", 56000)};
            CHECK(expect_throw([&]() { validate_world_buildings(sys, cat); }));
            // Pluto has physical air but NO wind table: windAt would assert.
            sys.world_buildings = {airOn("Pluto", 5000)};
            CHECK(expect_throw([&]() { validate_world_buildings(sys, cat); }));
            sys.world_buildings = saved;
        }
    }

    /* --- one id, one building, across the whole SYSTEM (#890) -------------
       What is pinned is the SCOPE, not that a clash is refused. validate_world_buildings
       used to carry its own copy of the rule, scoped per body, so two sites sharing an id
       on two different worlds were legal there and illegal at parse. Nothing reaches
       validate from load_system without passing parse first, so the extra term could only
       fire on a hand-built list -- which is where it disagreed with buildings.h's "unique
       across the SYSTEM", and how a comment about ids ended up wrong twice. */
    {
        System sys;
        if(load_shipped("res/systems/solar_system.json", sys)) {
            auto site = [](const char *id, const char *body) {
                WorldBuilding w; w.id = id; w.type = "runway"; w.body = body;
                return w;
            };
            sys.world_buildings = {site("baikonur", "Mars"), site("baikonur", "Venus")};
            CHECK(expect_throw([&]() { validate_world_buildings(sys, cat); }));
            sys.world_buildings = {site("baikonur", "Mars"), site("vostochny", "Venus")};
            bool clean = true;
            try { validate_world_buildings(sys, cat); }
            catch(const std::exception &) { clean = false; }
            CHECK(clean);
        }
    }

    // --- world_buildings_files: named fragments merge in ------------------
    /* One number, two places that need it: the parse of the solar system's
       merged table and the load of every solar variant. Both tables are
       hand-authored data no generator writes, so an exact count is what makes a
       fragment that stops loading a failure rather than a smaller pass (#1133).
       14 Earth launch ranges + 20 airfields + Venus's cloud platform. */
    static constexpr size_t kSolarSiteRows = 35;
    {
        // The shipped Earth table reaches the solar systems in full, and the
        // table's own order survives: its first VAB_LAUNCH_PAD IS the game's
        // default site (find_launch_site's fallback).
        const std::string p = "res/systems/solar_system.json";
        std::vector<WorldBuilding> ws = parse_world_buildings_all(read_json(p.c_str()), p);
        CHECK(ws.size() == kSolarSiteRows);
        CHECK(!ws.empty() && ws[0].id == "baikonur");
        // Fragment order is the default-site rule, so the airfields table joining
        // Earth has to come AFTER the launch table rather than ahead of it.
        CHECK(ws.size() > 14 && ws[14].id == "heathrow");
        // The table's own coordinates survive the parse (lon is east-positive,
        // so a west site is negative -- equirectDir takes either spelling).
        for(const WorldBuilding &w : ws) {
            if(w.id != "alcantara") { continue; }
            CHECK(w.lat_deg == -2.3394 && w.lon_deg == -44.4175);
            CHECK(vnear(w.dir(), equirectDir(-44.4175 * std::numbers::pi / 180.0,
                                             -2.3394 * std::numbers::pi / 180.0)));
        }
    }
    {
        /* Merge order, said directly instead of borrowed from shipped data: no GENERATED
           system carries an inline pad since #1063 deleted Kerbin's polar one, so the rule
           the polar pad used to demonstrate -- a fragment's pads come BEFORE the system's
           own "world_buildings", which is what keeps the table's first VAB_LAUNCH_PAD as
           the default site -- had no witness left. Build the shape rather than ship a pad
           for it. The inline pass is NOT dead code, though: res/systems/lag_playground.json
           and res/systems/wind_playground.json hand-author inline VAB_LAUNCH_PAD rows, so
           removing it would break those two playgrounds and neither this block nor the
           shipped-system loop above would notice. */
        nlohmann::json frag_only;
        frag_only["world_buildings_files"] = { "res/data/earth_launch_sites.json" };
        const size_t nfrag = parse_world_buildings_all(frag_only, "mem").size();
        nlohmann::json doc;
        doc["world_buildings_files"] = { "res/data/earth_launch_sites.json" };
        doc["world_buildings"] = { nlohmann::json{
            {"id", "inline_pad"}, {"type", "space_port"},
            {"display_name", "Inline pad"}, {"body", "Earth"},
            {"lat_deg", 10.0}, {"lon_deg", 10.0}, {"height_m", 5.0},
            {"flags", nlohmann::json::array({"VAB_LAUNCH_PAD"})},
        } };
        std::vector<WorldBuilding> ws = parse_world_buildings_all(doc, "mem");
        /* Positional rather than an absolute count: the inline row lands after EVERY
           fragment row, so this holds when someone adds a launch range to
           earth_launch_sites.json and reddens when the merge order flips. The front CHECK
           is the player-visible half -- the table, not an inline entry, owns the default
           site. */
        CHECK(ws.size() == nfrag + 1);
        CHECK(ws.front().id == "baikonur");  // the table still owns the default
        CHECK(ws[nfrag].id == "inline_pad");
    }
    CHECK(expect_throw([]() {
        nlohmann::json doc = nlohmann::json::parse(
            R"({"world_buildings_files": ["res/no_such_sites.json"]})");
        parse_world_buildings_all(doc, "mem");
    }));
    {
        // A fragment names pads, not more fragments.
        std::filesystem::create_directories("tmp");
        const std::string nest = "tmp/test_buildings_nest.json";
        std::ofstream(nest)
            << R"({"world_buildings_files": ["res/data/earth_launch_sites.json"]})";
        nlohmann::json doc;
        doc["world_buildings_files"] = { nest };
        CHECK(expect_throw([&]() { parse_world_buildings_all(doc, "mem"); }));
        std::remove(nest.c_str());
    }
    {
        // A named file with no pads at all is a typo, whether the key is
        // missing or the array is empty: either way the system loses its whole
        // site list, since no shipped system has an inline pad to fall back on
        // any more (#1063).
        std::filesystem::create_directories("tmp");
        const std::string bare = "tmp/test_buildings_bare.json";
        const std::string empty = "tmp/test_buildings_empty.json";
        std::ofstream(bare) << R"({"note": "no world_buildings here"})";
        std::ofstream(empty) << R"({"world_buildings": []})";
        for(const std::string &f : { bare, empty }) {
            nlohmann::json doc;
            doc["world_buildings_files"] = { f };
            CHECK(expect_throw([&]() { parse_world_buildings_all(doc, "mem"); }));
        }
        std::remove(bare.c_str());
        std::remove(empty.c_str());
    }
    {
        // An id used by a fragment AND the inline array would shadow one of
        // them in the VAB picker.
        nlohmann::json doc;
        doc["world_buildings_files"] = { "res/data/earth_launch_sites.json" };
        doc["world_buildings"] = nlohmann::json::array({
            { {"id", "baikonur"}, {"type", "space_port"}, {"body", "Earth"},
              {"lat_deg", 0.0}, {"lon_deg", 0.0} }
        });
        CHECK(expect_throw([&]() { parse_world_buildings_all(doc, "mem"); }));
    }

    // --- the survey's 4 dp snap (#1277) -------------------------------
    {
        /* snapDeg4 is what the survey-vs-check fix IS, and runSurvey only runs
           under --survey, so without this the fix has no witness at all: the
           lattice has to be measured at the number a row prints, because the
           height both paths read is a float at the body's radius and one float
           step at Earth is 0.5 m. Format then re-read, never a binary round --
           an author pastes what was printed, so that spelling is the site. */
        CHECK(snapDeg4(51.37264) == 51.3726);
        CHECK(snapDeg4(-0.43751) == -0.4375);
        CHECK(snapDeg4(snapDeg4(37.41372)) == snapDeg4(37.41372));
    }

    // --- what a survey row prints as its longitude (#1315) --------------
    {
        /* A whole-body lattice runs alon +- 180 and a --near row runs
           arad/cos(lat), so a candidate west of the anchor arrives past a turn
           (Kerbin's anchor 270.2865 once printed 422.2865). The row has to name
           the meridian, and the radius filter that decides the row exists has to
           be blind to the spelling -- the two are one place on the ground. */
        CHECK(std::fabs(wrapLonDeg(snapDeg4(422.2865)) - 62.2865) < 1e-9);
        CHECK(std::fabs(wrapLonDeg(snapDeg4(-0.4375)) - 359.5625) < 1e-9);
        const double R = 600000.0;   // Kerbin
        CHECK(std::fabs(groundKm(0.0, 350.0, 0.0, 10.0, R)
                        - groundKm(0.0, 350.0, 0.0, 370.0, R)) < 1e-9);
        CHECK(std::fabs(groundKm(-57.3, 270.2865, -57.3, 376.7, R)
                        - groundKm(-57.3, 270.2865, -57.3, 16.7, R)) < 1e-9);
    }

    // --- where the lattice points are (#1340) --------------------------
    {
        /* The survey's unit is its own radius / 25 samples of a degree, so a 900
           km sweep of one anchor is exactly 3 steps of a 300 km sweep of it. The
           narrow sweep's places should therefore be a SUBSET of the wide sweep's,
           and the only thing that decides whether they are is where the counting
           starts. The walk used to start at the edge of the box it was asked for
           -- latlo, and alon - lonspan for each row -- and lonspan depends on the
           radius AND that row's cos(lat), so widening the ring slid every point by
           a fraction of the step. Measured on Kerbin at lat 20: a row's first
           column lands 0.842 deg away between those two sweeps, 8.3 km of ground
           and 0.73 of the step; between 100 km and 300 km, 0.380 deg = 3.9 km.
           So an author widening --near to look harder got a DIFFERENT set of
           candidate places rather than more of the same ones, and a site they had
           already pasted could be off the lattice of the sweep checking it. */
        const double Rk = 600000.0;
        const SurveyGrid g300 = surveyGrid(true, 0.34377, 270.2865, 300.0, Rk);
        const SurveyGrid g900 = surveyGrid(true, 0.34377, 270.2865, 900.0, Rk);
        CHECK(std::fabs(g900.step - 3.0 * g300.step) < 1e-12,
              "a 3x ring is a 3x step: 3.438 vs 1.146 deg");
        // A lattice point keyed by the 4 dp the survey prints it at, which is the
        // identity an author pastes (#1278) -- so this is the equality that matters.
        auto key = [](double lat, double lon) {
            return std::llround(lat * 1e4) * 10000000LL
                 + std::llround(lon * 1e4);
        };
        std::set<long long> fineWide;
        long fineN = 0;
        // The 900 km box sampled at the 300 km unit. gridAtStep, not a step
        // assignment: the row and column counts cached in the grid are its step's
        // too, and a hand-edited one would price and walk two different lattices.
        const SurveyGrid wideBoxFine = gridAtStep(g900, g300.step);
        surveyWalk(wideBoxFine, [&](double lat, double lon, double) {
            fineWide.insert(key(lat, lon)); fineN++;
        });
        CHECK(fineN > 10000, "the wide box at the fine unit visits 21072 points");

        // Widening the ring at one step ADDS points: every place the narrow sweep
        // sampled is a place the wider sweep samples too.
        long narrowN = 0, kept = 0;
        std::set<long long> pts300;
        surveyWalk(g300, [&](double lat, double lon, double) {
            narrowN++;
            pts300.insert(key(lat, lon));
            if(fineWide.count(key(lat, lon))) kept++;
        });
        CHECK(narrowN > 1000, "the 300 km sweep visits 1986 of them");
        CHECK(kept == narrowN, "and the wider sweep walks every one of them");

        // And the two radii agree about the ground they share. The wide sweep uses
        // a coarser unit (3x), but every wide-sweep point that falls inside the
        // 300 km circle is a point the 300 km sweep already visited -- so widening
        // is not a new look at the middle, it is only a look at the rim. Anchored
        // at the box edge instead, this is where it breaks: the wide box clamps at
        // 85 deg, and that clamp becomes the phase of all its rows.
        long inside = 0, onNarrow = 0;
        surveyWalk(g900, [&](double lat, double lon, double dist) {
            if(dist > g300.arad_km) { return; }
            inside++;
            if(pts300.count(key(lat, lon))) onNarrow++;
        });
        CHECK(inside > 50, "the two sweeps share 222 points of ground");
        CHECK(onNarrow == inside, "and they are looking at the same places there");
        // The printed price is rows x the widest row x azimuths, so the ceiling
        // has to be a ceiling over what the walk visits. Pinned on the numbers
        // themselves: narrowN <= rows * colsWidest is true by construction here (the
        // circle only removes points), so it said nothing about a price block that
        // counted rows a different way from the walk (#1339 did exactly that).
        CHECK(g300.rows == 50 && g300.colsWidest == 57,
              "the price quotes 50 rows x 57 columns at lat 20 on Kerbin");
        CHECK(g300.mhi - g300.mlo + 1 == g300.rows,
              "and the rows it quotes are the rows the walk loops over");
        CHECK(narrowN <= g300.rows * g300.colsWidest, "the price line cannot under-quote the walk");

        // The same two grids walked the old way -- from each box's own edge,
        // spelled here so the subset pin above is visibly not vacuous. The 900 km
        // box clamps at 85 deg, and that clamp became the phase of every row.
        auto boxEdge = [&](const SurveyGrid &g, std::set<long long> &pts) {
            for(double latp = g.latlo; latp <= g.lathi + 1e-9; latp += g.step) {
                const double lat = snapDeg4(latp);
                const double clat = std::max(0.02, std::cos(lat * std::numbers::pi / 180.0));
                const double lonspan = std::min(180.0, g.arad_km / g.degKm / clat);
                for(double lonp = g.alon - lonspan; lonp <= g.alon + lonspan + 1e-9;
                    lonp += g.step)
                    pts.insert(key(lat, wrapLonDeg(snapDeg4(lonp))));
            }
        };
        std::set<long long> oldNarrow, oldWide;
        boxEdge(g300, oldNarrow);
        boxEdge(g900, oldWide);
        long oldShared = 0;
        for(long long k : oldNarrow) if(oldWide.count(k)) oldShared++;
        CHECK(oldNarrow.size() > 1000, "the old narrow box walked 2697 points");
        CHECK(oldShared == 0, "and not one of them (of 2697) was a point the old wide sweep walked");

        // Columns must stop at ONE turn: -180 and +180 are the same meridian, so a
        // +-180 window on a multiple-of-step anchor scores 85 of Mun's points
        // twice -- 15385 walked against 15300 distinct (#1340).
        {
            const SurveyGrid wb = surveyGrid(false, 0.0, 0.0, 0.0, Rk);
            CHECK(wb.step == 2.0 && wb.rows == 85, "whole-body: 2 deg rows to 84 deg");
            CHECK(wb.colsWidest == 180, "and 180 columns, not 181");
            std::set<long long> seenPt;
            long walked = 0, twice = 0;
            surveyWalk(wb, [&](double lat, double lon, double) {
                walked++;
                if(!seenPt.insert(key(lat, lon)).second) { twice++; }
            });
            CHECK(walked == 15300, "the whole-body lattice is 85 x 180 = 15300 points");
            CHECK(twice == 0, "and no place on it is walked, let alone scored, twice");
        }

        // --grid: the flag that makes widening keep the places already searched.
        // The automatic step is the radius / 25, so two nearby radii do NOT share a
        // lattice -- 300 km and 400 km around KSC have 124 points in common out of
        // 1986, which is the same complaint #1340 was about, one floor down. Ask for
        // one step and the containment is exact.
        {
            const SurveyGrid g400 = surveyGrid(true, 0.34377, 270.2865, 400.0, Rk);
            const SurveyGrid g400f = gridAtStep(g400, g300.step);
            CHECK(g400.step != g300.step, "400 km picks its own unit: 1.528 vs 1.146");
            long sharedAuto = 0;
            std::set<long long> pts400;
            surveyWalk(g400, [&](double lat, double lon, double) {
                pts400.insert(key(lat, lon));
            });
            for(long long k : pts300) if(pts400.count(k)) sharedAuto++;
            CHECK(sharedAuto == 124, "at their own steps, 124 of 1986 points agree");
            long keptFixed = 0, fixedN = 0;
            surveyWalk(g400f, [&](double lat, double lon, double) {
                fixedN++;
                if(pts300.count(key(lat, lon))) keptFixed++;
            });
            CHECK(keptFixed == narrowN, "at one --grid, every point of the 300 km sweep is in the 400 km sweep");
            CHECK(fixedN == 3564 && fixedN > narrowN, "and it adds 1578 points of rim, not a new look at the middle");
            CHECK(g400f.rows == 67 && g400f.colsWidest == 85,
                  "at one step the box grows too: 50 x 57 becomes 67 x 85");
        }

        // Row ranges, the seam --jobs splits on (#1339): a partition of the rows
        // has to cover the grid exactly -- no row walked twice, none skipped --
        // because the merged list's order is what the sort and the spacing filter
        // downstream see. Pinned on sweepRanges itself now, the function the sweep
        // actually calls: while the formula lived only inside runSweep this pin
        // restated it and stayed green against every change to the partition.
        {
            const std::vector<std::pair<long, long>> r5 = sweepRanges(g300, 5);
            CHECK(r5.size() == 5, "five jobs, five ranges");
            CHECK(r5.front().first == g300.mlo && r5.back().second == g300.mhi,
                  "the ranges start at the first row and end at the last");
            bool seam = true;
            for(size_t q = 1; q < r5.size(); q++) {
                if(r5[q].first != r5[q - 1].second + 1) { seam = false; }
            }
            CHECK(seam, "each range begins where the one before it ended");
            long rowsCovered = 0;
            for(const std::pair<long, long> &rg : r5) { rowsCovered += rg.second - rg.first + 1; }
            CHECK(rowsCovered == g300.rows, "and between them they cover all 50 rows once");
            // jobs beyond the row count and a grid with no rows both have to come
            // back sane rather than out of range.
            CHECK(sweepRanges(g300, 100000).size() <= (size_t)g300.rows,
                  "more jobs than rows asks for rows, not more");
            const SurveyGrid tight = surveyGrid(true, 0.34377, 270.2865, 0.2, Rk);
            CHECK(tight.rows > 0 && sweepRanges(tight, 4).size() >= 1,
                  "a 200 m ask still partitions into ranges");
            SurveyGrid none = g300; none.mhi = none.mlo - 1;   // no rows at all
            CHECK(sweepRanges(none, 4).empty(), "a grid with no rows partitions into nothing");

            // The same helper splits the candidate list for the 2 m pass (#1344), so
            // it is pinned on items too: seven candidates over three jobs, an empty
            // list, and asking for more jobs than there are candidates.
            const std::vector<std::pair<long, long>> it3 = indexRanges(0, 7, 3);
            CHECK(it3.size() == 3, "three jobs, three candidate ranges");
            bool itSeam = it3.front().first == 0 && it3.back().second == 6;
            long itCover = 0;
            for(size_t q = 1; q < it3.size() && itSeam; q++) {
                if(it3[q].first != it3[q - 1].second + 1) { itSeam = false; }
            }
            for(const std::pair<long, long> &rg : it3) { itCover += rg.second - rg.first + 1; }
            CHECK(itSeam && itCover == 7, "all seven candidates, each exactly once");
            CHECK(indexRanges(0, 0, 4).empty(), "no candidates, no ranges");
            CHECK(indexRanges(0, 2, 9).size() == 2, "nine jobs over two candidates asks for two");
        }
        auto rangePoints = [&](long a, long b) {
            long n = 0;
            surveyWalk(g300, a, b, [&](double, double, double) { n++; });
            return n;
        };
        const long whole = rangePoints(g300.mlo, g300.mhi);
        CHECK(whole == narrowN, "the row range is the whole walk the sweep does");
        CHECK(rangePoints(g300.mlo, g300.mlo) + rangePoints(g300.mlo + 1, g300.mhi) == whole,
              "one row off the front, counted once");
        CHECK(rangePoints(g300.mhi + 1, g300.mhi) == 0, "an empty range walks nothing");
    }

    // --- --jobs N (#1339) ---------------------------------------------
    {
        /* Threads are an offer, not a demand: the count has to be a count, and
           the tool runs beside the desktop that typed it, so the ceiling is
           manners. parseSurveyArgs writes the global, so the sweep someone else
           asked for is saved and put back around this. */
        const SurveyOpts keep = g_survey;
        auto parse = [&](std::initializer_list<const char *> words) {
            std::vector<std::string> hold;
            hold.emplace_back("test_buildings");
            hold.emplace_back("--survey");
            hold.emplace_back("Kerbin");
            for(const char *w : words) { hold.emplace_back(w); }
            std::vector<char *> argv;
            for(auto &w : hold) { argv.push_back(&w[0]); }
            g_survey = SurveyOpts();
            const bool ok = parseSurveyArgs((int)argv.size(), argv.data());
            const SurveyOpts got = g_survey;
            g_survey = keep;
            return ok ? std::optional<SurveyOpts>(got) : std::optional<SurveyOpts>();
        };
        const std::optional<SurveyOpts> j4 = parse({"--jobs", "4"});
        CHECK(j4 && j4->jobs == 4);
        const std::optional<SurveyOpts> j1 = parse({});
        CHECK(j1 && j1->jobs == 1, "the default is one thread");
        CHECK(!parse({"--jobs", "0"}));         // no jobs at all
        CHECK(!parse({"--jobs", "1.5"}));       // half a thread
        CHECK(!parse({"--jobs", "65"}));        // past the manners ceiling
        CHECK(!parse({"--jobs", "nine"}));
        CHECK(!parse({"--jobs"}));              // nothing to take
        CHECK(parse({"--jobs", "64"}));         // the ceiling itself

        /* --grid DEG, the other flag the same reasoning produced (#1340): the
           automatic step is the radius / 25, so widening --near changes the ruler as
           well as the ground, and the only way to ask two sweeps to agree about the
           places they searched is to name the ruler. Bounded the same way -- a step
           under the 2 m lattice the shipped check reads, or coarser than a 20 deg
           world, is a typo rather than a lattice. */
        const std::optional<SurveyOpts> gd = parse({"--grid", "0.2292"});
        CHECK(gd && gd->gridDeg == 0.2292, "--grid 0.2292 is the 300 km unit on Kerbin");
        CHECK(j1 && j1->gridDeg == 0.0, "by default the radius picks the lattice");
        CHECK(!parse({"--grid", "0"}));         // "no lattice" is the default, not a step
        CHECK(!parse({"--grid", "0.0001"}));    // finer than the check lattice measures
        CHECK(!parse({"--grid", "25"}));        // coarser than a body
        CHECK(!parse({"--grid", "wide"}));
        CHECK(!parse({"--grid"}));
        CHECK(parse({"--grid", "2"}));
        CHECK(parse({"--near", "0.34377,270.2865,0.2", "--grid", "0.005"}),
              "a 200 m ask becomes answerable once the lattice is named");
    }

    // --- --at LAT,LON[,HEADING] (#1281) --------------------------------
    {
        /* The ask form is the only way to grade a coordinate the lattice never
           offered, so its arity is the whole contract: two numbers are a point,
           three are a point and a bearing, and anything else is a typo that would
           otherwise read as a different place. */
        auto ask = [](const char *spec) {
            SurveyAsk a;
            return parseAtSpec(spec, a) ? std::optional<SurveyAsk>(a)
                                        : std::optional<SurveyAsk>();
        };
        const std::optional<SurveyAsk> p = ask("50.0333,8.5706");
        CHECK(p.has_value() && p->lat == 50.0333 && p->lon == 8.5706
              && !p->fixedHeading);
        const std::optional<SurveyAsk> h = ask("50.0333,8.5706,112");
        CHECK(h.has_value() && h->fixedHeading && h->heading == 112.0);
        const std::optional<SurveyAsk> w = ask("-0.4375,-44.4175");   // west, spelled negative
        CHECK(w.has_value() && w->lat == -0.4375 && w->lon == -44.4175);
        CHECK(ask("0,422.2865").has_value());   // an old sweep's number; printed as 62.2865
        CHECK(!ask("0,721"));                   // no spelling recovers this
        CHECK(!ask("50.0333"));                 // no longitude
        CHECK(!ask("50.0333,8.5706,112,7"));    // a fourth number
        CHECK(!ask("50.0333,,8.5706"));         // an empty field
        CHECK(!ask("nope,8.5706"));
        CHECK(!ask("50.0333,8.5706.5"));        // stod reads part of the token
        CHECK(!ask("91,0"));                    // past a pole
    }

    // --- buildingOrient --------------------------------------------------
    {
        const glm::dvec3 up = glm::normalize(glm::dvec3(0.0, 1.0, 0.0));
        const glm::dmat3 m0 = buildingOrient(up, 0.0);
        // +Z along up (columns are the local axes in the parent frame)
        CHECK(vnear(glm::dvec3(m0[2]), up, 1e-12));
        // heading spins about up: local X rotates
        const glm::dmat3 m90 = buildingOrient(up, std::numbers::pi / 2.0);
        CHECK(vnear(glm::dvec3(m90[2]), up, 1e-12));
        // m90's X should be m0's Y (or -Y) for a +90 deg spin about Z
        CHECK(vnear(glm::dvec3(m90[0]), glm::dvec3(m0[1]), 1e-9)
              || vnear(glm::dvec3(m90[0]), -glm::dvec3(m0[1]), 1e-9));
    }

    // --- a body nothing has built yet --------------------------------------
    /* #227: ~TerrainBody deletes patches[]/frame/rot_frame unconditionally and
       load_system registers each body before the first throw it can hit, so a
       half-built body is ALWAYS destructed. With uninitialized members that
       was a free() of stack garbage and this binary aborted.
       The const IS the pin: a const object whose default constructor leaves
       any member unset is ill-formed, so the compiler rejects the line the
       moment anyone adds a member without an initializer. The CHECKs below
       only document which sentinel is meant to be which -- a fresh stack slot
       can pass them by luck, so they are not the guard. */
    {
        const TerrainBody tb;
        CHECK(tb.shader == nullptr);
        CHECK(tb.frame == nullptr);
        CHECK(tb.rot_frame == nullptr);
        for(int i = 0; i < 6; i++) { CHECK(tb.patches[i] == nullptr); }
        CHECK(tb.atmosphere == nullptr && tb.clouds == nullptr
              && tb.ocean == nullptr);
        CHECK(tb.radius == 0.0f);
        CHECK(tb.mu == 0.0);
        CHECK(tb.g == 0.0);
        CHECK(tb.mass == 0.0f);
        CHECK(tb.colour_func == nullptr);
        CHECK(glm::length(tb.sunlightVec) == 0.0f);
        CHECK(!tb.ready);
    }   // ~TerrainBody on a never-attached body must not abort

    /* Same rule for the value types the body hands around (#230): free_shell
       deletes Shell::mesh and ::texture unconditionally (the shader is shared
       and never freed), and RootGeoms crosses to the main thread as a value.
       const makes the compiler reject either the moment a member is added
       without an initializer.
       These two and the TerrainBody above live HERE, not in test_terrain,
       because that binary is deliberately the GL/Bullet-free pure core
       (terragen.h + camera.o): ~TerrainBody is out-of-line in terrain.cpp and
       terrain.h needs Mesh/Texture/Shader. test_buildings is the test that
       links terrain.o, so it is also the only place a half-built body's
       destruction runs -- if ~TerrainBody ever grows a loop over a container,
       the abort lands here, and that is the #227 invariant failing loudly
       rather than a stray crash. */
    {
        const TerrainBody::Shell sh;
        CHECK(sh.mesh == nullptr && sh.shader == nullptr && sh.texture == nullptr);
        const TerrainBody::RootGeoms rg;
        CHECK(rg.max_depth == 0 && rg.max_height == 0.0f);
    }

    // --- find_launch_site ------------------------------------------------
    {
        TerrainBody tb;
        auto mk = [&](const char *id, std::vector<std::string> flags) {
            StaticBuilding *p = new StaticBuilding;
            p->id = id;
            p->display_name = id;
            p->flags = std::move(flags);
            p->parent = &tb;
            tb.pads.push_back(p);
        };
        mk("scenic", {"NOT_A_PAD"});
        mk("main", {"VAB_LAUNCH_PAD"});
        mk("second", {"VAB_LAUNCH_PAD"});
        CHECK(find_launch_site(&tb, "")->id == "main");        // default = first
        CHECK(find_launch_site(&tb, "second")->id == "second");  // any named pad
        CHECK(find_launch_site(&tb, "scenic") == nullptr);     // not a pad
        CHECK(find_launch_site(&tb, "nope") == nullptr);
        CHECK(find_launch_site(nullptr, "") == nullptr);
        for(auto *p : tb.pads) { delete p; }
        tb.pads.clear();
    }

    // --- shipped systems carry a home launch pad --------------------------
    // A --survey run asks every shipped file that carries the body: Kerbin is
    // in ksp_system and solar_system, Earth in four, and each is a separate
    // world with its own terrain block. Which file answered is printed per run.
    std::vector<std::string> surveyHomes;
    std::map<std::string, std::string> surveySwept;   // terrain sig -> file
    bool surveyBodySeen = false;
    long surveySites = 0;
    // The threading proof below needs a loaded Kerbin, so it lives inside the
    // per-system loop. Counted here because a loop that stopped visiting that file
    // would take the proof with it and leave the run green.
    int latticeThreadPins = 0;
    for(const auto &entry : std::filesystem::directory_iterator("res/systems")) {
        if(entry.path().extension() != ".json") { continue; }
        const std::string path = entry.path().string();
        // load_system wants the logical "res/..." name for logs
        const std::string logical = "res/systems/" + entry.path().filename().string();
        System sys;
        try {
            sys = load_system(logical.c_str(), nullptr, nullptr);
        } catch(const std::exception &e) {
            printf("FAIL %s: load threw: %s\n", logical.c_str(), e.what());
            g_failures++;
            continue;
        }
        CHECK(sys.world_buildings.size() >= 1);
        /* Every solar_system variant names the same site files, so each must carry
           the whole set: the >= 1 above and homePad below would both pass on a
           single pad if a variant lost the reference. */
        if(logical.find("solar_system") != std::string::npos) {
            CHECK(sys.world_buildings.size() == kSolarSiteRows);
        }
        // The fictional systems name a site fragment too (#226). EXACT counts: a
        // fragment that stops loading must fail, not pass smaller. The two hand-
        // authored playgrounds add an inline pad and stay OUT: counts move with tables.
        if(logical == "res/systems/ksp_system.json") {
            CHECK(sys.world_buildings.size() == 15);
        }
        if(logical == "res/systems/old_system.json") {
            CHECK(sys.world_buildings.size() == 1);
        }
        bool homePad = false;
        // Sites the strip rule actually measured this file (see the pin below).
        int gradedStrips = 0;
        // Of those, the ones res/data/earth_airfields.json put on Earth, counted
        // for the fragment-load pin below.
        int earthStrips = 0;
        /* Pad decks the prose quotes (#983), and the accounting that makes the pin
           hard to lose. They are GENERATED -- terrain height at the pad's own dir
           plus its authored height_m -- so nothing else watches them, and "moho_pad
           stands 911 m" sat in comments while this build put its deck at 126 m. A
           noise or coordinate change now fails HERE with the new value printed just
           above it. The seen[] half is the point of writing it this way: matching
           ids alone leaves a renamed or deleted pad pinning NOTHING, and the test
           still says OK (proven: renaming moho_pad to moho_site in a scratch copy
           of the data left this test green). polar_pad is in here at 50.1 m -- the
           dry deck #1007 moved it to from under Kerbin's sea, and the deck #1133
           brought the pad back onto. #1063 deleted the pad and took this pin with
           it, which is the right behaviour for an id no system has and the wrong
           one for a pad that comes back: the number has to be re-measured, not
           remembered, so a terrain change under it during those two weeks would
           fail here rather than quietly inherit a stale figure. */
        struct PadWant { const char *id; double asl; double len; };
        static const PadWant kWant[] = {
            {"main_space_port", 180.0, 0.0},
            // The runway's span is authored, not implied by its mesh: hsi::measure()
            // puts the threshold an approach measures from at length_m/2 along the
            // axis, and the mesh pin above ties that to the deck runway.obj draws
            // (#1246, #1496).
            {"ksc_runway", 162.9, 2000.0},
            {"polar_pad", 50.1, 0.0},
            /* #1275's mountain pad is Kerbin's highest deck and the site table's
               note quotes its altitude, so that is the figure this holds. */
            {"mountain_pad", 4145.8, 0.0},
            {"moho_pad", 125.9, 0.0},
            {"duna_pad", 65.0, 0.0},
        };
        const bool pinHere = logical == "res/systems/ksp_system.json";
        bool seen[sizeof(kWant) / sizeof(kWant[0])] = {};
        /* The same trick for the per-strip ground figures the site table's note
           quotes (#1275 lists one figure per Kerbin strip, and #1261 quotes
           ksc_runway's in its own comment). They print every run in [stripfit], so
           a reader assumes they are measured facts; until now nothing refused when
           one moved, which is exactly the #983 failure this file already fixes for
           deck altitudes. Tolerance is tighter than the 2 m the ASL pins allow
           because these are quoted to 0.01 m and the figure IS the reason a site
           was chosen -- 0.05 m is below the print's resolution but well above the
           1e-9 a lattice change shows up as, so a re-graded site still goes red. */
        struct StripWant { const char *id; double ground; };
        static const StripWant kStripWant[] = {
            // Re-pinned after #1567: terrainHeight() answers double now, so the strip
            // survey no longer samples a height quantized at ULP(radius) (0.031 m on
            // Kerbin). Only the runway moved past the 0.05 m band, by 0.06 m.
            {"ksc_runway", 1.88},
            {"north_airstrip", 1.92},
            {"south_airstrip", 1.81},
            {"equator_airstrip", 0.87},
            {"highland_airstrip", 1.56},
            {"antipodal_airstrip", 3.78},
        };
        bool seenStrip[sizeof(kStripWant) / sizeof(kStripWant[0])] = {};
        for(const WorldBuilding &w : sys.world_buildings) {
            TerrainBody *wb = sys.find(w.body);
            if(wb == nullptr) {
                printf("FAIL %s: '%s' names unknown body '%s'\n",
                       logical.c_str(), w.id.c_str(), w.body.c_str());
                g_failures++;
            }
            if(sys.home != nullptr && w.body == sys.home->name
               && w.hasFlag("VAB_LAUNCH_PAD")) {
                homePad = true;
            }
            // type must resolve against the real catalog
            if(cat.find(w.type) == nullptr) {
                printf("FAIL %s: '%s' has unknown type '%s'\n",
                       logical.c_str(), w.id.c_str(), w.type.c_str());
                g_failures++;
            }
            /* The Surface Map projects a site as equirectLonLat(p->dir), the
               inverse of the equirectDir that built dir from these degrees.
               Pin the round-trip: a convention slip (lon sign, degrees vs
               radians, rotating vs non-rotating frame) would put a marker on
               the far side of the planet, and nothing else watches it. The
               half that bites is the wrap: Earth's west-negative sites are
               authored as negative lon and project back one turn later
               (alcantara -44.4175 -> 315.5825). The pole pad used to be the
               other interesting one -- cos(90 deg) is ~6e-17, not 0, so its
               longitude survived atan2 rather than landing on an arbitrary
               meridian -- and no shipped pad sits at a pole: #1007 moved
               the one that did off lat 90, #1063 took it out, and #1133 put
               polar_pad back at 88.8 deg rather than 90.
               Driven buildings (orbital, air) have no fixed surface lat/lon:
               skip the projection and the deck-grounding check for them -- an
               air entry carries lat/lon but floats 56 km up, not on the ground. */
            if(!w.orbital && !w.air) {
                double rlon, rlat;
                equirectLonLat(w.dir(), rlon, rlat);
                const double rlat_deg = rlat * 180.0 / std::numbers::pi;
                // lon unwraps to [0, 2pi), so a west-negative authoring is
                // the same meridian one turn away.
                double rlon_deg = rlon * 180.0 / std::numbers::pi
                                - w.lon_deg;
                if(rlon_deg > 180.0) { rlon_deg -= 360.0; }
                if(rlon_deg < -180.0) { rlon_deg += 360.0; }
                if(!std::isfinite(rlat_deg) || !std::isfinite(rlon_deg)
                   || std::fabs(rlat_deg - w.lat_deg) > 1e-9
                   || std::fabs(rlon_deg) > 1e-9) {
                    printf("FAIL %s: pad '%s' projects to lat %.10f lon "
                           "%.10f but is authored %.10f/%.10f\n",
                           logical.c_str(), w.id.c_str(), rlat_deg,
                           rlon * 180.0 / std::numbers::pi,
                           w.lat_deg, w.lon_deg);
                    g_failures++;
                }
            }
            /* Every shipped surface site is expressed at the 4 dp a survey row
               carries, with two named exceptions. Be clear about what that IS: a
               precision rule, not membership in some grid. A coordinate at 4 dp is
               not proof the point lies on the lattice a given --near sweep sampled
               (#1314 is about that lattice being the answer's shape); it is proof
               the author pasted what a tool printed instead of typing a spot by
               hand. 1e-4 deg is 67 m on Kerbin, so the gap between 4 dp and 6 dp is
               a different patch of ground -- the drift #1277 was about. This used to
               live inside the RUNWAY branch, which quietly exempted the #1275 pads
               even though the same tool sited them; it now covers every surface row
               on any body. The exemptions are hand-authored predecessors that
               predate the survey tool and are pinned by their own degree CHECKs. */
            static const char *kHandAuthored[] = {
                "moho_pad", "duna_pad",
            };
            if(!w.orbital && !w.air
               && std::find(std::begin(kHandAuthored), std::end(kHandAuthored),
                            std::string(w.id)) == std::end(kHandAuthored)
               && (snapDeg4(w.lat_deg) != w.lat_deg
                   || snapDeg4(w.lon_deg) != w.lon_deg)) {
                printf("FAIL %s: site '%s' is authored at %.6f/%.6f, not the 4 dp "
                       "every other shipped site carries -- paste the row the survey "
                       "printed, or add the id to kHandAuthored and say why (#1277)\n",
                       logical.c_str(), w.id.c_str(), w.lat_deg, w.lon_deg);
                g_failures++;
            }
            /* ... and inside one turn of the meridian. #1315: the survey prints a
               candidate west of the anchor as lon 422.2865 rather than 62.2865,
               which round-trips to the same dir() and so loads green. Degrees past
               360 in a shipped table are a paste of an unwrapped number, and the
               next reader cannot tell a wrap from a typo. Half-open on purpose:
               Earth authors its west sites negative (alcantara -44.4175) and the
               rest of the catalog runs 0..360, so the only rule BOTH satisfy is one
               turn either way. */
            if(!w.orbital && !w.air && (w.lon_deg < -180.0 || w.lon_deg >= 360.0)) {
                printf("FAIL %s: site '%s' authors lon %.6f, outside [-180, 360) -- "
                       "unwrap it (#1315)\n",
                       logical.c_str(), w.id.c_str(), w.lon_deg);
                g_failures++;
            }
            // ... and the deck it puts on that body reaches the ground
            if(!w.orbital && !w.air && wb != nullptr) {
                /* length_m is the deck the mesh actually draws: the HSI bills an
                   approach against half of it, so a row whose span disagrees with
                   runway.obj measures a threshold that is not there (#1275). */
                if(w.type == "runway" && w.length_m != kRunwayLen) {
                    printf("FAIL %s: strip '%s' authors length_m %.1f but the mesh "
                           "deck is %.0f m -- regenerate the mesh or fix the row "
                           "(#1496)\n",
                           logical.c_str(), w.id.c_str(), w.length_m, kRunwayLen);
                    g_failures++;
                }
                double deckStep = 0.0, stripGround = 0.0;
                if(check_pad_grounding(logical, w, wb, &deckStep, &stripGround)) {
                    gradedStrips++;
                    if(w.body == "Earth") { earthStrips++; }
                    /* The survey and the check are supposed to be ONE question
                       (#1277), and that claim is only worth what a pin makes it.
                       Grade the same authored row through the survey's own scorer
                       and refuse if the two halves report different ground. They
                       measure one footprint only because the survey's box and the
                       default deck's box are the same deck+bank, the scorer runs on
                       the 2 m lattice the survey re-grades its picks with, and
                       dir() and equirectDir() agree; change any of that -- a
                       lattice step, the survey's box, the heading convention --
                       and authors pick sites by a number the shipped check never
                       measured. scoreStrip's true/false is deliberately not
                       consulted: it fills s.step before its authoring gates
                       (budget, grade dev, dry ground), and those are the survey's
                       taste for NEW candidates, not the bar this row already
                       cleared -- the only question here is whether the two paths
                       see the same ground. */
                    if(w.type == "runway" && w.hasFlag("RUNWAY")) {
                        SurveyOpts so;   // defaults: the deck+bank box the check uses
                        SurveySite ss;
                        scoreStrip(wb, so, w.lat_deg, w.lon_deg, w.heading_deg,
                                   ss, kCheckStep);
                        /* 1e-3 m, not 1e-6: the check grades at the authored
                           height_m and the scorer at 0, and GetTerrainHeight
                           takes a FLOAT direction -- one ulp of it is ~3.6 cm of
                           ground on Kerbin, so the height-shifted sample points
                           flip rounding boundaries and the two walks differ by
                           up to a few 1e-4 m of sampled relief. Convention or
                           lattice drift moves samples by metres, which this
                           still catches. */
                        if(!std::isfinite(ss.step) ||
                           std::fabs(ss.step - deckStep) > 1e-3) {
                            printf("FAIL %s: strip '%s' steps %.4f m as shipped but "
                                   "%.4f m through the survey's scorer -- one site, "
                                   "two questions (#1277)\n",
                                   logical.c_str(), w.id.c_str(), deckStep, ss.step);
                            g_failures++;
                        }
                        /* #1281: and the ask path has to land on the same figure.
                           An author typing a shipped row's own coordinates and
                           bearing gets that row's ground, not a lattice
                           neighbour's -- which is the whole promise of --at. Only
                           for rows already authored at 4 dp: the hand-authored
                           predecessors carry a 5th decimal, and snapping it asks a
                           point a metre away, which on a mapped body is a different
                           sample. */
                        if(snapDeg4(w.lat_deg) == w.lat_deg
                           && snapDeg4(w.lon_deg) == w.lon_deg) {
                            SurveyAsk ask;
                            ask.lat = w.lat_deg;
                            ask.lon = w.lon_deg;
                            ask.heading = w.heading_deg;
                            ask.fixedHeading = true;
                            const AskResult ar = gradePoint(wb, so, ask);
                            // Same float-direction noise floor as the scorer pin.
                            if(!ar.rep.readPlot || !std::isfinite(ar.site.step)
                               || std::fabs(ar.site.step - deckStep) > 1e-3) {
                                printf("FAIL %s: strip '%s' steps %.4f m as shipped but "
                                       "%s through --at -- the author's question and the "
                                       "shipped answer are different questions (#1281)\n",
                                       logical.c_str(), w.id.c_str(), deckStep,
                                       ar.rep.readPlot ? (std::to_string(ar.site.step) + " m").c_str()
                                                       : "nothing (a veto stopped the scan)");
                                g_failures++;
                            }
                        }
                        for(size_t k = 0; k < sizeof(kStripWant)
                                                   / sizeof(kStripWant[0]); k++) {
                            if(!pinHere || w.id != kStripWant[k].id) { continue; }
                            seenStrip[k] = true;
                            if(std::fabs(stripGround - kStripWant[k].ground) > 0.05) {
                                printf("FAIL %s: strip '%s' has %.2f m of ground "
                                       "across its footprint, not the %.2f m the site "
                                       "note quotes -- re-pick the site or fix the "
                                       "note (#1275)\n",
                                       logical.c_str(), w.id.c_str(), stripGround,
                                       kStripWant[k].ground);
                                g_failures++;
                            }
                            /* And the survey has to agree that a strip the game
                               ships is buildable: if --at says no to a row the
                               shipped check accepts, the tool and the table are
                               answering different questions, and an author
                               following the tool would move a working strip (#1281). */
                            SurveyAsk ask;
                            ask.lat = w.lat_deg;
                            ask.lon = w.lon_deg;
                            ask.heading = w.heading_deg;
                            ask.fixedHeading = true;
                            const AskResult ar = gradePoint(wb, so, ask);
                            if(!ar.ok) {
                                printf("FAIL %s: --at refuses the shipped strip '%s' "
                                       "(%.4f/%.4f heading %.2f): %s -- the tool would "
                                       "send an author somewhere the game does not "
                                       "have (#1281)\n",
                                       logical.c_str(), w.id.c_str(), w.lat_deg,
                                       w.lon_deg, w.heading_deg,
                                       ar.rep.name ? ar.rep.name : "no gate named");
                                g_failures++;
                            }
                            /* And an ask measures the point a row can carry, not
                               the number typed: six decimals land on their 4 dp
                               spelling, and a longitude one turn over lands on the
                               meridian -- both for free from the snap and wrap the
                               sweep already runs on its own lattice. */
                            SurveyAsk spun;
                            spun.lat = w.lat_deg + 1e-6;
                            spun.lon = w.lon_deg + 360.0;
                            spun.heading = w.heading_deg;
                            spun.fixedHeading = true;
                            const AskResult fr = gradePoint(wb, so, spun);
                            if(fr.site.lat != snapDeg4(w.lat_deg + 1e-6)
                               || fr.site.lon
                                  != wrapLonDeg(snapDeg4(w.lon_deg + 360.0))) {
                                printf("FAIL %s: --at on '%s' graded %.6f/%.6f rather "
                                       "than the 4 dp row a file could carry (#1281)\n",
                                       logical.c_str(), w.id.c_str(), fr.site.lat,
                                       fr.site.lon);
                                g_failures++;
                            }
                        }
                    }
                }
                /* The number, printed where it earns its keep: the pinned pads, so
                   a stale one sits on the line above its own failure, and any deck
                   under its body's sea level -- the state #1007 moved three shipped
                   pads out of, and a permanent line beats a one-off audit if it ever
                   comes back. All 63 of them every run is noise the suite does not
                   need (#1000 was about exactly this). */
                const double asl = padDeckAsl(w, wb);
                bool pinned = false;
                for(size_t k = 0; k < sizeof(kWant) / sizeof(kWant[0]); k++) {
                    if(pinHere && w.id == kWant[k].id) {
                        seen[k] = true;
                        pinned = true;
                    }
                }
                if(pinned || asl < 0.0) {
                    printf("[padalt] %-28s %-8s %-18s deck_asl=%.1f%s\n",
                           logical.c_str(), w.body.c_str(), w.id.c_str(), asl,
                           asl < 0.0 ? "  BELOW SEA LEVEL" : "");
                }
                /* And the refusing half. A deck under its own sea is not a physics
                   problem -- no term reads the ocean, so the hull sits on the sea
                   floor and works -- it is the player standing a launch pad where
                   they can see water over it, and landing "back at the pad" into a
                   sea with no splash. So a site the VAB offers must clear the water
                   line. Scoped to VAB pads on a body that HAS a sea: a scenic
                   building under water is a designer's business, and orbital and air
                   entries never reach here. check_pad_grounding cannot see this --
                   it weighs the deck against the terrain under the footprint, which
                   a pad is built to sit on, submerged or not. */
                if(asl < 0.0 && wb->surface.has_sea && w.hasFlag("VAB_LAUNCH_PAD")) {
                    printf("FAIL %s: pad '%s' deck sits %.1f m BELOW %s's sea level "
                           "-- a hull on it stands under the ocean shell; move it to "
                           "dry ground (#1007)\n",
                           logical.c_str(), w.id.c_str(), -asl, w.body.c_str());
                    g_failures++;
                }
                if(!pinHere) { continue; }
                for(const auto &e : kWant) {
                    if(w.id != e.id) { continue; }
                    if(std::fabs(asl - e.asl) > 2.0) {
                        printf("FAIL %s: pad '%s' deck is at %.1f m above "
                               "the datum, not the %.1f m the prose quotes "
                               "-- fix the comment or re-measure the pin\n",
                               logical.c_str(), w.id.c_str(), asl, e.asl);
                        g_failures++;
                    }
                    if(w.length_m != e.len) {
                        printf("FAIL %s: site '%s' authors length_m %.1f, not "
                               "%.1f -- the HSI measures its approach from "
                               "half of that (#1246)\n",
                               logical.c_str(), w.id.c_str(), w.length_m, e.len);
                        g_failures++;
                    }
                }
            }
        }
        // The survey reads the loaded body, so it runs inside this loop rather
        // than loading a system of its own. A body can be carried by more than
        // one shipped file (Kerbin is in ksp_system and solar_system, Earth in
        // four), and each is a separate world, so every file that has it gets
        // asked -- unless its terrain is byte-identical to one already swept.
        if(!g_survey.body.empty()) {
            if(sys.home != nullptr) {
                surveyHomes.push_back(logical + " home " + sys.home->name);
            }
            TerrainBody *hb = sys.find(g_survey.body);
            if(hb != nullptr) {
                surveyBodySeen = true;
                const std::string sig = terrainSignature(hb);
                const auto seenIt = surveySwept.find(sig);
                if(seenIt != surveySwept.end()) {
                    printf("[survey] %s body %s: same terrain as %s, already "
                           "swept\n", logical.c_str(), g_survey.body.c_str(),
                           seenIt->second.c_str());
                } else {
                    surveySwept[sig] = logical;
                    /* --at answers the coordinates an author named and sweeps
                       nothing: "does this point work, and at this heading" is a
                       different question from "find me somewhere flat", and
                       answering the first with a 600 km sweep is not an answer. */
                    if(g_survey.authored) {
                        surveySites += runAuthored(sys, logical, g_survey);
                    } else if(g_survey.at.empty()) {
                        surveySites += runSurvey(sys, logical, g_survey);
                    } else {
                        surveySites += runAsk(sys, logical, g_survey);
                    }
                }
            }
        }
        /* Every pinned id has to have been SEEN, or the pin above compared nothing.
           The same rule covers the discriminator itself: the want list is keyed to
           this one file because main_space_port also exists on Eerbon (at 26.0 m,
           not the -166.5 m #1007 found it at), so without it the test would fail
           for the wrong reason -- and if the file
           were renamed, both this pin and the ksp-specific counts above would go
           away silently. */
        if(pinHere) {
            for(size_t k = 0; k < sizeof(kWant) / sizeof(kWant[0]); k++) {
                if(!seen[k]) {
                    printf("FAIL %s: no pad '%s' to pin -- renamed, removed, or no "
                           "longer a surface building, so the pin and the prose it "
                           "protects silently vanished\n",
                           logical.c_str(), kWant[k].id);
                    g_failures++;
                }
            }
            for(size_t k = 0; k < sizeof(kStripWant) / sizeof(kStripWant[0]); k++) {
                if(!seenStrip[k]) {
                    printf("FAIL %s: no strip '%s' to pin -- renamed, retyped as a "
                           "pad, or lost its RUNWAY flag, so the ground figure the "
                           "site note quotes stopped being checked\n",
                           logical.c_str(), kStripWant[k].id);
                    g_failures++;
                }
            }
        }
        /* The same rule as seen[] applied to the strip: a RUNWAY site is the
           only thing the step budget measures, and this file ships one. If it
           stops being a strip -- retyped to a pad, its flag dropped, moved onto
           a body with no terrain -- the budget grades nothing and the test still
           says OK, which is how #1133's pad stayed hidden for two weeks. */
        /* #1339: threading the lattice is only safe if it is invisible. One grid,
           Kerbin, walked one job and five: the same points, the same placements,
           the same candidates with the same figures in the same order, and the
           same #1314 tally -- so --jobs moves the wall clock and nothing else.
           A row's column count comes from its own cos(lat), so the pieces are
           uneven work; row order in the merge is what makes this true at all. */
        if(logical == "res/systems/ksp_system.json") {
            if(TerrainBody *kb = sys.find("Kerbin")) {
                SurveyOpts t;
                t.body = "Kerbin";
                t.near = true;
                t.alat = 0.34377; t.alon = 270.2865;   // KSC
                t.arad_km = 60.0; t.azstep = 30.0;
                const SurveyGrid tg = surveyGrid(true, t.alat, t.alon,
                                                 t.arad_km, kb->radius);
                t.jobs = 1;
                const SweepResult one = runSweep(kb, t, tg, t.azstep);
                t.jobs = 5;
                const SweepResult five = runSweep(kb, t, tg, t.azstep);
                latticeThreadPins++;
                CHECK(one.parts == 1 && five.parts == 5, "the rows really did split");
                CHECK(one.visited > 200 && one.visited == five.visited,
                      "same lattice points either way");
                CHECK(one.found.size() > 8, "and the grid offered candidates to compare");
                CHECK(one.tried == five.tried, "same placements");
                CHECK(one.cost.samples == five.cost.samples
                      && one.cost.vetoes == five.cost.vetoes,
                      "the tally sums the same however it is split");
                bool same = one.found.size() == five.found.size();
                for(size_t q = 0; same && q < one.found.size(); q++) {
                    const SurveySite &x = one.found[q];
                    const SurveySite &y = five.found[q];
                    same = x.lat == y.lat && x.lon == y.lon
                        && x.heading == y.heading && x.uneven == y.uneven
                        && x.dist_km == y.dist_km;
                }
                CHECK(same, "same candidates, same figures, same order");

                /* The 2 m re-grade spends against its own tally (#1339 review).
                   While it counted into the sweep's, the printed "samples per plot
                   measured" blended two rulers: on a whole-body Kerbin sweep the
                   sweep spent 1.28e6 samples and the line quoted 2.0e6 -- the 723633
                   of the exact pass folded in -- so the figure an author prices the
                   next sweep with was 57 per cent too high. */
                const long sweepSamples = five.cost.samples;
                // jobs is still 5 from the sweep above, so say 1 here: comparing
                // two threaded runs against each other proves nothing.
                t.jobs = 1;
                const ExactPass ex1 = reGradeCandidates(kb, t, one.found, 5.0);
                CHECK(five.cost.samples == sweepSamples,
                      "re-grading cannot spend a sample against the sweep's tally");
                CHECK(ex1.cost.samples > 0, "and it has figures of its own to print");
                CHECK(ex1.pass + ex1.rejected == (long)one.found.size(),
                      "every candidate is re-graded exactly once");
                CHECK((int)ex1.picks.size() <= t.limit, "and no more than --limit are kept");
                CHECK(reGradeCandidates(kb, t, one.found, 1e9).picks.size() == 1,
                      "a spacing nothing clears leaves one site, not none");

                /* #1344: the 2 m pass now splits the candidate list too, which is
                   only free if it is invisible -- same counts, same tally, same picks
                   with the same figures in the same order, against a ONE-job baseline,
                   with both halves of the parts witness (one range when asked for one,
                   five when asked for five). Summing only the first range's SurveyCost,
                   which is the mistake a careless merge makes, shows up in the tally
                   check and nowhere else. */
                t.jobs = 5;
                const ExactPass ex5 = reGradeCandidates(kb, t, one.found, 5.0);
                t.jobs = 1;
                CHECK(ex1.parts == 1 && ex5.parts == 5,
                      "one job grades in one range, five jobs in five");
                CHECK(ex1.pass == ex5.pass && ex1.rejected == ex5.rejected
                      && ex1.tooClose == ex5.tooClose,
                      "same three counts however the grading is split");
                CHECK(ex1.cost.samples == ex5.cost.samples,
                      "and the same 2 m tally, summed per range not shared");
                bool picksSame = ex1.picks.size() == ex5.picks.size()
                              && ex1.picks.size() > 4;
                for(size_t q = 0; picksSame && q < ex1.picks.size(); q++) {
                    const SurveySite &x = ex1.picks[q];
                    const SurveySite &y = ex5.picks[q];
                    picksSame = x.lat == y.lat && x.lon == y.lon
                             && x.heading == y.heading && x.uneven == y.uneven
                             && x.dist_km == y.dist_km;
                }
                CHECK(picksSame, "same sites, same figures, same order");

                /* And the kept sites follow the sorted candidate list. The spacing
                   filter is order-dependent -- each candidate is compared with the
                   sites already taken -- so a filter that walked the list the other
                   way picks DIFFERENT sites while going on to agree with itself at
                   every job count. Self-equality cannot see that; the sort can. */
                {
                    long lastIdx = -1;
                    bool inSortOrder = !ex1.picks.empty();
                    for(const SurveySite &pk : ex1.picks) {
                        long idx = -1;
                        for(size_t q = 0; q < one.found.size(); q++) {
                            const SurveySite &c = one.found[q];
                            if(c.lat == pk.lat && c.lon == pk.lon
                               && c.heading == pk.heading) { idx = (long)q; break; }
                        }
                        if(idx <= lastIdx) { inSortOrder = false; break; }
                        lastIdx = idx;
                    }
                    CHECK(inSortOrder,
                          "the kept sites come out in the sorted list's order, not "
                          "re-picked walking the other way");
                }
            }
        }
        if(logical == "res/systems/ksp_system.json" && gradedStrips == 0) {
            printf("FAIL %s: nothing was graded as a strip, so the deck-step rule "
                   "is measuring no site here (#1277)\n", logical.c_str());
            g_failures++;
        }
        /* The same rule for the second strip table: Earth's twenty airfields are
           only worth having if they load. A dropped "world_buildings_files" entry
           or a fragment that fails to parse would take the whole set out and leave
           every other pin here still green -- the count is what makes the fragment
           itself a test subject, and it is why the deck-step rule bites on Earth
           rather than only on Kerbin. */
        if(logical.find("solar_system") != std::string::npos) {
            CHECK(earthStrips == 20);
            /* #1579's exemption, graded where its strips are graded: the site list
               is what holds Earth's authored runways inside their step budget under
               a near-field band, and nothing in this file watched the list itself. */
            const float amp_keep = terrain_micro_amplitude;
            const float mar_keep = terrain_relief_site_margin;
            const int landed_keep = terrain_micro_landed;
            /* Grade at what SHIPS, not a dialled 45 m. This pins the DATA: deleting
               the band takes the strip bill to 24/80 and the margin to 63/80, but
               retuning either stays green -- the site core is wider than a runway. */
            terrain_micro_amplitude = -1.0f;
            terrain_micro_landed = 0;
            terrain_relief_site_margin = -1.0f;
            {
                System band;
                if(load_shipped(logical.c_str(), band)) {
                    TerrainBody *earth = band.find("Earth");
                    CHECK(earth != nullptr);
                    if(earth != nullptr) {
                        CHECK(earth->surface.micro_amplitude > 0.0f);
                        CHECK(earth->surface.relief_site_margin > 0.0f);
                        /* Counted with the loader's own filter, so the two can never
                           disagree silently -- an `air` platform, an orbital dock --
                           and flatten a disc where no building stands (#1579). */
                        size_t earth_rows = 0;
                        for(const WorldBuilding &w : band.world_buildings) {
                            if(w.body == "Earth" && !w.orbital && !w.air) {
                                earth_rows++;
                            }
                        }
                        CHECK(earth->surface.relief_sites.size() == earth_rows);
                    }
                    int over = 0, graded = 0;
                    for(const WorldBuilding &w : band.world_buildings) {
                        if(w.body != "Earth") { continue; }
                        double step = 0.0, ground = 0.0;
                        TerrainBody *hb = band.find(w.body);
                        if(hb != nullptr
                           && check_pad_grounding(logical, w, hb, &step, &ground)) {
                            graded++;
                            if(ground > kStripStepBudget) { over++; }
                        }
                    }
                    CHECK(graded == earthStrips);
                    CHECK(over == 0);
                }
            }
            terrain_micro_amplitude = amp_keep;
            terrain_relief_site_margin = mar_keep;
            terrain_micro_landed = landed_keep;
        }
        /* A body's DEFAULT site is the first VAB_LAUNCH_PAD ON THAT BODY
           (find_launch_site filters by body, and so does the VAB dropdown),
           with fragments merged before a system's inline pads -- so on the
           home world this is exactly what the "(default)" entry and a bare
           LAUNCH mean. Nothing ships an inline pad since #1063, so the merge
           order that keeps an inline pad out of this race is pinned on its own
           above, with a synthetic list. */
        const WorldBuilding *dflt = nullptr;
        if(sys.home != nullptr) {
            for(const WorldBuilding &w : sys.world_buildings) {
                if(w.body == sys.home->name && w.hasFlag("VAB_LAUNCH_PAD")) {
                    dflt = &w;
                    break;
                }
            }
        }
        CHECK(dflt != nullptr);
        if(dflt != nullptr) {
            if(logical.find("solar_system") != std::string::npos) {
                CHECK(dflt->id == "baikonur");
            } else if(logical == "res/systems/ksp_system.json"
                      || logical == "res/systems/old_system.json") {
                CHECK(dflt->id == "main_space_port");
                /* The fictional systems' tables are hand-authored data no
                   generator writes, so nothing else watches their numbers:
                   pin the home pad's spot, as alcantara does for Earth's.
                   Eerbon's degrees are NOT Kerbin's copied over: the same spot
                   on Eerbon's own noise put its deck 166 m under that world's
                   sea, so it moved to the nearest dry flat ground (#1007). */
                if(logical == "res/systems/ksp_system.json") {
                    CHECK(dflt->lat_deg == -1.0122 && dflt->lon_deg == 268.8318);
                } else {
                    CHECK(dflt->lat_deg == -1.9135 && dflt->lon_deg == 267.8);
                }
            }
            /* A demo file names its own pad. res/systems is also what the in-game
               picker lists, so it can hold a world invented to show a mechanism off
               (wind_playground.json, #767/#775); pinning a catalogue pad's id and
               degrees there would be a rule about data nobody ships. What still
               holds for ANY listable system is above: it loads, the default site is
               on home, is a VAB pad, and projects back to the
               degrees it was authored with. */
        }
        /* Two decks on one body must not sit on each other. The old version asked
           only how far apart the deck CENTRES were, which is the wrong question for
           a long strip: a pad 200 m from a 2000 m strip's CENTRE is 800 m INSIDE its
           deck, and a 200 m centre floor waved that through. Ask the boxes (deckGapM),
           which is what a player sees -- two launch aprons sharing ground. The 20 m
           floor is this comment's own old figure for pad ships standing apart at one
           complex: a guard against a copy-paste coordinate slip, not a planning
           distance. What the shipped data actually does: Kerbin's north_airstrip and
           north_pad are 434 m between centres -- the figure the old rule saw -- and
           their deck+bank boxes clear each other by 292.5 m, which the [deckpair]
           line below prints rather than leaving this comment to remember it. The closest Earth
           pair is 337 km (heathrow to charles de Gaulle), not the "679 km" this
           comment used to claim. #1275 is where the question got sharp enough to
           notice. */
        for(size_t i = 0; i < sys.world_buildings.size(); i++) {
            for(size_t k = i + 1; k < sys.world_buildings.size(); k++) {
                const WorldBuilding &a = sys.world_buildings[i];
                const WorldBuilding &b = sys.world_buildings[k];
                if(a.body != b.body) { continue; }
                // Driven buildings have no fixed surface dir; their separation
                // is an orbit/drift question, not a deck-overlap one.
                if(a.orbital || b.orbital || a.air || b.air) { continue; }
                TerrainBody *wb = sys.find(a.body);
                if(wb == nullptr) { continue; }
                const double gap = deckGapM(a, b, wb);
                if(gap < 20.0) {
                    // Arc, not chord: the chord (glm::length(a.dir() - b.dir()) *
                    // radius) agrees to a metre over these separations, and the
                    // survey above already computes the arc, so share one helper.
                    const double m = groundKm(a.lat_deg, a.lon_deg, b.lat_deg,
                                              b.lon_deg, wb->radius) * 1000.0;
                    printf("FAIL %s: decks '%s' and '%s' on %s come within %g m of "
                           "each other (%g m between their centres) -- two launch "
                           "decks cannot share the same ground\n",
                           logical.c_str(), a.id.c_str(), b.id.c_str(),
                           a.body.c_str(), gap, m);
                    g_failures++;
                } else if(gap < 1000.0) {
                    /* A pair of decks closer than a kilometre is worth a line, for
                       the same reason [stripfit] prints: the shipped Kerbin north
                       pair is close enough that a reader wants the real clearance,
                       and quoting it here beats quoting a centre distance that says
                       something else. Pairs under the floor print their own FAIL
                       above, so this never doubles up. */
                    printf("[deckpair] %-28s %-8s %-18s / %-18s gap=%.1f m (centres "
                           "%.1f m apart)\n", logical.c_str(), a.body.c_str(),
                           a.id.c_str(), b.id.c_str(), gap,
                           groundKm(a.lat_deg, a.lon_deg, b.lat_deg, b.lon_deg,
                                    wb->radius) * 1000.0);
                }
            }
        }
        /* A building's label is its transfer-target identity (#883): the Target
           window and --transfer-target match {label, kind}, and that identity has
           no body term, so two buildings in one system answering to one label are
           ONE target -- the combo lists two rows and clicking either resolves the
           first, and once the hull crosses an SoI a same-named station around the
           NEW body inherits the selection. Placement renames a collision the way
           spawn renames a ship; this pins that no SHIPPED world needs the rename,
           so what a player reads is what the author typed. Exact-string, because
           that is what the planner compares: a near-duplicate ("Kerbin Station"
           beside "Kerbin station") is a readable ambiguity in the combo rather
           than a wrong target, so it is not failed here. */
        {
            std::vector<std::string> taken;
            for(const WorldBuilding &w : sys.world_buildings) {
                const std::string base = w.label(cat);
                if(dedupBuildingName(taken, base) != base) {
                    printf("FAIL %s: '%s' and another building in this system "
                           "both answer to \"%s\"\n",
                           logical.c_str(), w.id.c_str(), base.c_str());
                    g_failures++;
                }
            }
        }
        if(!homePad) {
            printf("FAIL %s: no VAB_LAUNCH_PAD on home '%s'\n",
                   logical.c_str(), sys.home ? sys.home->name.c_str() : "(none)");
            g_failures++;
        }
    }

    CHECK(latticeThreadPins == 1,
          "the --jobs equality proof ran once, on the file that ships Kerbin -- at "
          "zero, threading is unproven and the run still says OK");

    /* A survey that graded nothing is a tool that quietly stopped working. A
       renamed body, a terrain block the loader started ignoring, or a budget no
       strip could ever meet all look like a clean run with no output, and a
       typo'd body name is indistinguishable from that -- so both get a message
       and a non-zero exit, plus the list of what IS there. A whole-body sweep
       that comes back empty is pinned as a failure; --near legitimately can,
       since a 1 km radius over hills has no answer to give. */
    if(!g_survey.body.empty()) {
        if(!surveyBodySeen) {
            /* Bounded on purpose: res/systems carries every moon and rock the
               solar files define, so printing all 300 body names buries the
               answer. The homes are where a site is actually wanted. */
            printf("survey: no body '%s' in res/systems. Systems there: \n",
                   g_survey.body.c_str());
            for(const std::string &h : surveyHomes) {
                printf("  %s\n", h.c_str());
            }
            printf("  (every body a file defines is in its own bodies block)\n");
            return 1;
        }
        if(surveySites == 0 && !g_survey.near && !g_survey.authored) {
            /* Sweeping a whole body and grading nothing is the tool going quiet
               on a question it used to answer: a terrain block it stopped
               reading, a budget nobody could meet, a strip length the body's own
               curvature refuses. Each one looks like a clean run, so it exits
               non-zero and names what to look at. */
            printf("FAIL: --survey %s graded no %gx%g m site anywhere in the "
                   "body, once the flat-deck floor printed above is charged "
                   "against its %.2f m budget -- either this body cannot hold a "
                   "strip that long or the budget is wrong (#1277)\n",
                   g_survey.body.c_str(), g_survey.len, g_survey.wid,
                   g_survey.budget);
            g_failures++;
        }
    }

    // --- dedupBuildingName ------------------------------------------------
    /* The rule placement applies (#883), spelled out because it is a RENAME of
       authored data and so has to stay exactly the rule ship names already use
       (vehicle.cpp:dedupVehicleName): the first ask gets the base name, later
       ones " #2", " #3". What it deliberately does NOT do is parse a suffix it
       put there itself: asking for "Science outpost #2" when that is taken
       answers " #2 #2", just as a ship named "X #2" renames to "X #2 #2".
       Consistency with the ship rule is worth more here than tidiness. The list
       is flat across the whole system because TargetRef has no body term: a name
       used around Kerbin is taken around Mun too. */
    {
        std::vector<std::string> taken;
        CHECK(dedupBuildingName(taken, "Science outpost") == "Science outpost");
        CHECK(dedupBuildingName(taken, "Science outpost") == "Science outpost #2");
        CHECK(dedupBuildingName(taken, "Science outpost") == "Science outpost #3");
        CHECK(dedupBuildingName(taken, "Other outpost") == "Other outpost");
        // It records what it handed out: a caller that has to remember to do
        // that itself can forget, and the collision is back with no signal.
        CHECK(taken.size() == 4);
        CHECK(dedupBuildingName(taken, "Science outpost #2")
              == "Science outpost #2 #2");
        CHECK(dedupBuildingName(taken, "Science outpost #2")
              == "Science outpost #2 #3");
    }

    // --- stripWind: what the atlas's site row says about a strip (#1294) ----
    /* The authored heading_deg is NOT a compass bearing (the earth_airfields note,
       #1279), so the number a player is handed has to come from the pose the spawn
       really stands the hull in. Hand-built here at lon 0 / lat 0, where faceAlong's
       discrete axis pick is derivable on paper: up = (1,0,0) is least-aligned with
       refs[1], so x = +Y and y = z x x = +Z; equirect.h's local basis there is
       east = (0,0,-1), north = (0,1,0), so faceAlong's x IS local north and its y is
       local WEST. poseOrient[0] = north cos h + y sin h, so the bearing is EXACTLY
       360 - h. Swap east for north anywhere in the chain and this reads 90 - h
       instead; drop the negate in the crosswind and the UI sends every pilot for the
       wind that is actually coming at them from the other side. */
    {
        TerrainBody tb;
        tb.radius = 600000.0f;
        tb.surface.sea_level = 0.0f;
        WindLevel sea;   sea.alt = 0.0;      sea.east = 6.0;
        WindLevel aloft; aloft.alt = 2000.0; aloft.east = 2.0; aloft.up = 1.5;
        tb.surface.atmosphere.wind.push_back(sea);
        tb.surface.atmosphere.wind.push_back(aloft);
        /* StaticBuilding owns a Body and may own a SoI frame, so it is neither
           copyable nor movable: one object here, re-armed between the cases. */
        StaticBuilding sb;
        auto reset = [&sb, &tb]() {
            sb.parent = &tb;
            sb.flags = {"RUNWAY", "VAB_LAUNCH_PAD"};
            sb.air = false;
            sb.orbital = false;
            sb.heading_deg = 0.0;
            sb.dir = equirectDir(0.0, 0.0);
            sb.posePos = sb.dir * 600000.0;   // on the datum: the sea row answers
            sb.poseOrient = buildingOrient(sb.dir, 0.0);
        };
        reset();
        {
            StripWind w = stripWind(sb);
            CHECK(w.strip);
            CHECK(w.wind_valid);
            CHECK_NEAR(w.bearing_deg, 0.0, 1e-9, "heading 0 at lon 0 lat 0 stands the strip due north");
            CHECK_NEAR(w.along, 0.0, 1e-9, "an east wind is all cross on a north-pointing strip");
            CHECK_NEAR(w.across, 6.0, 1e-9,
                       "and it blows toward a pilot facing north -- i.e. from the LEFT (+across)");

            sb.heading_deg = 90.0;
            sb.poseOrient = buildingOrient(sb.dir, std::numbers::pi / 2.0);
            w = stripWind(sb);
            CHECK_NEAR(w.bearing_deg, 270.0, 1e-9, "heading 90 is a QUARTER TURN the other way on a compass");
            CHECK_NEAR(w.along, -6.0, 1e-9, "a due-west strip faces an east-blowing wind head-on");
            CHECK_NEAR(w.across, 0.0, 1e-9, "with nothing across it");

            sb.heading_deg = 45.0;
            sb.poseOrient = buildingOrient(sb.dir, std::numbers::pi / 4.0);
            w = stripWind(sb);
            CHECK_NEAR(w.bearing_deg, 315.0, 1e-9, "heading 45 reads 315, not 45 and not 135");
            CHECK_NEAR(w.along, -6.0 * std::sin(std::numbers::pi / 4.0), 1e-9,
                       "the along leg is the wind on the deck axis");
            CHECK_NEAR(w.across, 6.0 * std::cos(std::numbers::pi / 4.0), 1e-9,
                       "and the across leg the wind off it, same sign as the left-hand case");
            CHECK_NEAR(w.along * w.along + w.across * w.across, 36.0, 1e-9,
                       "the pair closes on the wind's horizontal speed -- no share lost, none invented");

            /* The DECK's altitude, not the datum's: a strip standing 1500 m up is
               flown in the wind that blows there, interpolated between the two
               authored rows (6 at 0 m, 2 at 2000 -> 3 here). The row's rising leg is
               not part of the pair: a crosswind is what a takeoff pays sideways, and
               an updraft does not push a hull off the strip. */
            sb.posePos = sb.dir * 601500.0;
            const StripWind up_deck = stripWind(sb);
            CHECK_NEAR(up_deck.along * up_deck.along + up_deck.across * up_deck.across,
                       9.0, 1e-9,
                       "the deck stands 1500 m up, where the authored profile says 3 m/s");
        }
        {
            /* Both absences dash rather than answering zero: a pad has no takeoff
               direction, and a body with no wind rows has no wind to resolve. A zero
               would read as "due north" and "calm" -- two confident lies (#568). */
            reset();
            sb.flags = {"VAB_LAUNCH_PAD"};
            CHECK(!stripWind(sb).strip, "a pad is not a strip, so no bearing is owed");
            reset();
            sb.air = true;   // a balloon platform: its heading drifts with the wind
            CHECK(!stripWind(sb).strip, "a driven pose has no fixed deck axis to quote");
            reset();
            TerrainBody noWind;   // default-filled: no wind rows at all (#227)
            sb.parent = &noWind;
            StripWind w = stripWind(sb);
            CHECK(w.strip, "the strip still points");
            CHECK(!w.wind_valid, "but the wind pair dashes");
            CHECK_NEAR(w.bearing_deg, 0.0, 1e-9, "the bearing survives its body");
        }
        {
            /* #1608's ground bill has to answer the LAW, not a printed guess. A constant
               map makes every ring hand-computable: ask 15 m over a datum of 0 and a map
               standing at X. A core at the loader's own clamp keeps every ring inside. */
            Surface s;
            auto hm = std::make_shared<Heightmap>();
            hm->w = 8;
            hm->h = 8;
            hm->m.assign((size_t)hm->w * hm->h, -500);   // a shelf of sea floor
            hm->recomputeRange();
            s.heightmap = hm;
            s.sea_level = 0.0f;
            s.relief_site_floor = 15.0f;
            s.relief_site_margin = 3000.0f;
            const double rad = 100.0e3;
            const glm::dvec3 site(1.0, 0.0, 0.0);
            s.relief_sites = { ReliefSite{glm::vec3(site),
                                          kSiteCoreMarginFrac * s.relief_site_margin} };
            const GroundBill sea = billApron(s, site, 3000.0, rad);
            CHECK(sea.samples == 32, "bill: 8 azimuths x 4 ring radii");
            CHECK(sea.dry == 32, "bill: a floor over sea floor dries every ring");
            CHECK_NEAR(sea.deep, -500.0, 1e-3, "bill: deep= is the MAP, not the drawn ground");
            hm->m.assign((size_t)hm->w * hm->h, 500);
            const GroundBill land = billApron(s, site, 3000.0, rad);
            CHECK(land.dry == 0, "bill: a floor the map already beats outcrops nothing");
            CHECK_NEAR(land.deep, 500.0, 1e-3, "bill: high country reads high");
            hm->m.assign((size_t)hm->w * hm->h, 15);
            CHECK(billApron(s, site, 3000.0, rad).dry == 0,
                  "bill: a map AT the floor is not an outcrop");
            hm->m.assign((size_t)hm->w * hm->h, 14);
            const GroundBill one = billApron(s, site, 3000.0, rad);
            CHECK(one.dry == 32, "bill: 1 m of outcrop counts, so 0.5 m is a floor not a blindfold");
            CHECK(nearestTexel(*hm, glm::vec3(1.0f, 0.0f, 0.0f)) == 14,
                  "texel=: the column a direction lands on, un-interpolated");
        }
    }

    if(g_failures) {
        printf("test_buildings: %d FAILED\n", g_failures);
        return 1;
    }
    printf("test_buildings: OK\n");
    return 0;
}

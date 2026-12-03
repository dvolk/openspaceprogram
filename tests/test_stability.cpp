// test_stability: shipdef.cpp's buildStability -- the answer to "is this airframe
// stable?" asked of a BUILD, with no atmosphere, no Bullet and no substep (#499).
// Runs from the repo root (needs res/):
//   make test_stability   (or ./build/<arch>/tests/test_stability)
//
// The claim worth pinning is the one the feature makes to a player: the number the
// VAB prints is the number the flight log prints. Measured 2026_11_02 on the shipped
// skiff: the bench answers CLa 168.0 m2/rad and SM +0.552 m off the parts alone, and
// e2e flight/454 reads 167.8 and +0.55 in the air -- the two agree to the cos(alpha)
// dip and no further, which is only true if every convention lines up: the launch COM
// (tanks full, one suit per seat), the root's axes, and the same liftSlopePerQ the
// lift loop bills. A unit pin on drag.h::LiftSlopeSum cannot see that composition, and
// this one broke the first time it was written: forgetting the seated kerbal (97.05 kg
// in the nose) moved the build from +0.55 m to +0.37 m, a third of the answer.

#include "shipdef.h"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include "tchecks.h"

static void check_near(const char *what, double got, double want, double tol) {
    if(!(std::fabs(got - want) <= tol)) {
        printf("FAIL %s:%d: %s: got %.4f, want %.4f +/- %.4f\n",
               __FILE__, __LINE__, what, got, want, tol);
        g_failures++;
    }
}

// Loaded once; every case reads the same catalog the game boots with.
struct Fixture {
    PartsCatalog cat;
    bool ok = false;
    double occupant = 0.0;   // what one seated kerbal weighs

    BuildShip build(const char *path) const {
        ShipDef def = load_ship_def(path, cat);
        return BuildShip::fromShipDef(def);
    }
};

static Fixture load_all() {
    Fixture f;
    try {
        f.cat = load_parts_catalog("res/data/parts.json");
        f.occupant = seatOccupantMass(load_ship_def("res/ships/kerbal.json", f.cat));
        f.ok = true;
    } catch(const std::exception &e) {
        printf("FAIL: could not load res/: %s\n", e.what());
    }
    return f;
}

/* The shipped airframes, against what the same parts measure in the air. The bench
   says CLa 168.0 and SM +0.552 for the crewed hull; the air says 167.82-167.84 and
   +0.55 at this hull's zero-moment AoA of 2.5 deg -- the cos(alpha) dip in
   drag.h::LiftSlopeSum, not a second law. Mass walks during a run as well, but barely
   (568.11 -> 567.54 kg across flight/490's 50 s), and on this hull the propellant sits
   AFT of the crewed COM, so burning it moves the COM forward and the margin slightly UP
   rather than down. */
static void test_shipped_against_flight(const Fixture &f) {
    /* The shipped airframe must read as STABLE. Its exact slope and margin are
       design numbers that move whenever the ship does (a 40 kg aileron pair took
       the skiff from +0.395 to +0.447), and e2e flight/454 is what pins this
       number against the one flight prints. Pinning it here too just cost a
       re-baseline per content change, so only the verdict stays. */
    const BuildShip bs = f.build("res/ships/skiff.json");
    const BuildStability st = buildStability(bs, f.occupant);
    CHECK(st.valid);
    CHECK(st.slope > 0.0);
    CHECK(st.margin > 0.0);
}

/* A seated kerbal is part of the airframe. Measured on the skiff: its pod sits
   forward, so the 97.05 kg suit pulls the COM 0.18 m ahead of the parts-only one
   and the margin grows by 0.18 m of restoring. Quoting the parts-only figure for
   a ship that will launch crewed is a 30% error in the number the player builds
   to, which is why the crew term is here rather than in the caller's head. */
static void test_crew_moves_the_pivot(const Fixture &f) {
    const BuildShip bs = f.build("res/ships/skiff.json");
    const BuildStability crewed = buildStability(bs, f.occupant);
    const BuildStability empty = buildStability(bs, 0.0);
    CHECK(crewed.valid);
    CHECK(empty.valid);
    // A suit is the catalog's kerbal part plus its hydrazine, nothing else.
    check_near("occupant mass", f.occupant, 87.05 + 10.0, 1e-6);
    // The cause of the band below: the shipped hull declares exactly one seat, so a
    // crewed launch is one suit. (#568 put the pod back on a tank; the one-piece
    // fuselage it replaced had two seats, which is why the band is one suit wide.)
    int seats = 0;
    for(const BuildPart &bp : bs.parts) {
        if(bp.def) { seats += bp.def->crew_capacity; }
    }
    CHECK(seats == 1);
    // ... so exactly one suit of occupant mass lands on the scale.
    CHECK(crewed.mass > empty.mass + 90.0);
    CHECK(crewed.mass < empty.mass + 105.0);
    // The lift does not change, only where it is measured from.
    check_near("slope unchanged by crew", crewed.slope, empty.slope, 1e-9);
    // The suit sits at the seat, so the COM moves toward the capsule (+z).
    CHECK(crewed.com.z > empty.com.z + 0.10);
}

/* The failure #499 is about: a rig whose lift change sits AHEAD of the pivot. Same
   parts, same areas, same masses -- the rig alone is what a builder gets wrong, and
   this is the case that has to say so before the runway.
   Measured, by moving one pair 3 m forward in the skiff (no recomputePoses: the
   pose IS the edit):
     as shipped          SM +0.55 m  restoring
     tailplanes +3 m     SM +0.19 m  restoring, and the number shows why
     wings +3 m          SM -1.51 m  diverging
   Re-measured 2026_11_02 on the shipped hull; #567's 16 x 1.5 wing moved the
   as-shipped row by 0.026 m. The shift is applied to the SOLVED poses, which is why
   the rigs are still a repro even though
   the loader refuses that edit as authored JSON now ("surface \"z\" ... is off the
   end of parent") -- a builder cannot get this rig by typing it, only by parking a
   surface where it does not belong.
   The middle row is the honest one and is pinned so nobody "fixes" it by expecting
   a flip: the skiff's wings are 144 of its 168.0 m2/rad, so putting its tail in
   front of them costs two thirds of the stiffness without turning the airframe
   inside out. Moving the WINGS forward does. */
static void test_rig_flips_the_verdict(const Fixture &f) {
    const BuildShip asShipped = f.build("res/ships/skiff.json");
    const BuildStability good = buildStability(asShipped, f.occupant);
    CHECK(good.valid);
    CHECK(good.margin > 0.0);

    BuildShip tailsFwd = f.build("res/ships/skiff.json");
    int moved = 0;
    for(BuildPart &bp : tailsFwd.parts) {
        if(bp.id == "tail_l" || bp.id == "tail_r") {
            bp.localPos.z += 3.0;
            ++moved;
        }
    }
    CHECK(moved == 2);
    const BuildStability mid = buildStability(tailsFwd, f.occupant);
    CHECK(mid.valid);
    CHECK(mid.margin < good.margin - 0.3);

    BuildShip wingsFwd = f.build("res/ships/skiff.json");
    moved = 0;
    for(BuildPart &bp : wingsFwd.parts) {
        if(bp.id == "wing_l" || bp.id == "wing_r") {
            bp.localPos.z += 3.0;
            ++moved;
        }
    }
    CHECK(moved == 2);
    const BuildStability bad = buildStability(wingsFwd, f.occupant);
    CHECK(bad.valid);           // the surfaces still agree; the rig is the problem
    CHECK(bad.margin < 0.0);    // ... and the readout says which way

    /* All three rigs bill the same lift; only where it sits changed. A slope that
       moves under a pose edit means the sum is reading something other than the
       distribution -- which is how #454's first version drifted on one skiff. */
    check_near("slope kept by the tail edit", mid.slope, good.slope, 1e-9);
    check_near("slope kept by the wing edit", bad.slope, good.slope, 1e-9);
}

/* Nothing lifting is not "zero stability": LiftSlopeSum::usable dashes the pair
   rather than quoting where the average of a cancelled sum landed (#454 quoted
   Np=+15.9 m, then +121.5, then -89.7 for one skiff). The caller prints "-" from
   this flag, so a silently-valid zero is what would ship the lie. */
static void test_nothing_lifts_dashes(const Fixture &f) {
    const BuildShip bs = f.build("res/ships/racer.json");
    const BuildStability st = buildStability(bs, f.occupant);
    CHECK(!st.valid);
    CHECK(st.slope == 0.0);
    CHECK(st.margin == 0.0);   // never printed, and never a fake +0.00 "neutral"
}

/* An empty build has no pivot to speak of. Not a player-facing case -- a
   zero-part BuildShip is what a fresh VAB session holds before the first click,
   and the readout runs on it every frame. */
static void test_empty_build(const Fixture &f) {
    BuildShip bs;
    const BuildStability st = buildStability(bs, f.occupant);
    CHECK(!st.valid);
    CHECK(st.mass == 0.0);
}

/* A lifting HULL is invisible to this readout (#1380, #1108). The loop in
   buildStability walks def->lift_area (src/shipdef.cpp:2584); body_lift is not in it, so
   res/ships/two_hulls.json -- two hulls the palette sells, 196 kg -- quotes no stability
   at all here, while the flight pass puts a number on the same stack: SM -0.183 m at
   level flight, diverging, pinned by e2e flight/1380-a. So the answer the builder sees
   while designing the craft and the answer the craft actually flies are not the same
   answer, and the difference is not small, it is the whole reading.
   This case asserts the ABSENCE on purpose: it is the witness that the airframe half of
   #1380's gate cannot live here until buildStability grows hull lift, which needs a
   silhouette at build time (the aero memo's mesh projection) and is #1108's work, not
   this file's. Scope it precisely, though: what this pins is buildStability, not the Aero
   card. If #1108 lands by computing a build-time silhouette somewhere else and feeding the
   readout directly, this stays green while the readout improves -- so the readout boundary
   needs its own witness at the e2e level when that work lands, and #1108 carries the note.
   If instead the hull terms grow INSIDE this loop, this reddens, and the right replacement
   is the real assertion -- SM >= 0 on this stack, against the flight row.
   And it must be grown, not shoehorned. Measured with a mutant that fed body_lift
   through the SURFACE path here (lift_area := 1.0, cl := body_lift): two_hulls then reads
   slope 1.30 and margin +0.6417 m -- the opposite sign from the -0.1833 m the flight pass
   prints for the same stack, because a hull's lift acts at its PROJECTED silhouette
   centroid (vehicle.cpp:5356) under a sin cos kernel, not at its bolt under a lifting-line
   one. A readout built that way would be worse than the dash it replaced.
   The SECOND mutant, measured 2026-12-03 so the obvious fix is on the record too: feed
   body_lift through the hull kernel this time -- drag.h::bodyLiftSlopePerQ, the same law
   flight bills, posed at unit flow along the nose -- with the def's MESH BOX as `visible`
   and the box centre as the lever. two_hulls then reads slope 2.3400 m2/rad and margin
   +0.1467 m. Right law, wrong sign again, and the slope decomposes exactly:
   drag_cd 1.2 x body_lift 0.65 x (2.40 + 0.60) box m2 = 2.3400. What is missing is
   measurable on both halves:
   - the area. The box head-on figures are 2.40 (liftbody_4m) and 0.60 (liftbody_2m); the
     face probe's own per-def silhouettes are 1.9800 and 0.4950, which still sum to 2.4750
     -- 25% over. Flight bills 1.97995309 m2, and the decisive reading is that the SINGLE
     hull liftbody.json prints that same A= AND the same CLa 1.54436296 as two_hulls does:
     two_hulls stacks the 2 m hull on the long axis at z = -1.65 (touching, 1.10 + 0.55),
     so its silhouette lies entirely inside the 4 m hull's, its aeroSilPartVis is 0 and
     its whole lift term is zero. Occlusion is #945's union, not a per-def number, so
     no per-def table -- box, mesh or probe -- can be summed into a build readout.
   - the lever. Flight's SM for two_hulls is -0.183333 m while the single hull reads
     -9.8e-13 m, i.e. the entire divergence is mass, and it derives in one line: the aft
     hull is exactly 1/9 of the 196.02 kg stack (21.78 kg) and sits 1.65 m down the long
     axis, so the COM moves 1.65/9 = 0.183333 m -- which is the margin, with no lift of
     its own to answer for it. (Confirmed from the other side at beta 90, where both hulls
     are seen: A goes 1.32000008 for one hull to 1.65000009 for the stack, i.e. 1.32 + 0.33
     with no overlap.) A pad that puts the lift at the wrong point gets that sign wrong
     for a reason the player cannot see. The projected centroid of a chined hull is not
     its box centre, and the face probe's "struck centroid" column is not that centroid
     either -- it weights each face by its first vertex (a normal-orientation sanity
     check), so it prints (-2.00,-0.05,+1.10) for liftbody_4m, a corner of the box.
   So #1108's real cost is a build-time projection with the union partition, not a
   coefficient. Every figure above re-derives from:
     ./osp --startship two_hulls,res/ships/two_hulls.json,Kerbin,flying-cruise --aero-sweep \
       --sweep-alt=8500 --sweep-mach=0.3 --sweep-alpha=-4,0,4 --sweep-out tmp/th.csv --no-paint
     ./osp --startship liftbody,res/ships/liftbody.json,Kerbin,flying-cruise --aero-sweep \
       --sweep-alt=8500 --sweep-mach=0.3 --sweep-alpha=-4,0,4 --sweep-out tmp/lb.csv --no-paint
   (the pair of A=/CLa rows is the occlusion evidence) and
     make aero-faceprobe
     build/<arch>/tools/aero_faceprobe --part liftbody_4m     # proj, struck centroid */
static void test_a_lifting_hull_is_outside_the_build_readout(const Fixture &f) {
    const BuildShip bs = f.build("res/ships/two_hulls.json");
    CHECK(bs.parts.size() == 2);
    const BuildStability st = buildStability(bs, 0.0);
    printf("   two_hulls buildStability: valid=%d slope=%.4f margin=%+.4f mass=%.2f kg\n",
           (int)st.valid, st.slope, st.margin, st.mass);
    CHECK(!st.valid);        // nothing on the tree has lift_area
    CHECK(st.slope == 0.0);
    CHECK(st.margin == 0.0); // never printed; the caller shows "-"
    // The stack itself is real, so the dash is not "empty build".
    CHECK(st.mass > 190.0 && st.mass < 200.0);
}

int main() {
    const Fixture f = load_all();
    if(!f.ok) { return 1; }
    test_shipped_against_flight(f);
    test_crew_moves_the_pivot(f);
    test_rig_flips_the_verdict(f);
    test_nothing_lifts_dashes(f);
    test_empty_build(f);
    test_a_lifting_hull_is_outside_the_build_readout(f);
    if(g_failures) {
        printf("test_stability: %d failure(s)\n", g_failures);
        return 1;
    }
    printf("test_stability: all tests passed\n");
    return 0;
}

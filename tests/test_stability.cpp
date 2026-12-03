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
#include <numbers>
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
    /* The knobs the hull half of the pair rides (#1108): the launch values of
       --drag-cd and --hull-lift-scale. buildStability takes them rather than
       assuming them because flight bills hull lift at their product, and a pad
       that guessed them would print a pair the run does not owe. */
    BuildStability stability(const BuildShip &bs, double occupant) const {
        return buildStability(bs, occupant, 1.2, 1.0);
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
    const BuildStability st = f.stability(bs, f.occupant);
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
    const BuildStability crewed = f.stability(bs, f.occupant);
    const BuildStability empty = f.stability(bs, 0.0);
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
    const BuildStability good = f.stability(asShipped, f.occupant);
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
    const BuildStability mid = f.stability(tailsFwd, f.occupant);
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
    const BuildStability bad = f.stability(wingsFwd, f.occupant);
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
    const BuildStability st = f.stability(bs, f.occupant);
    CHECK(!st.valid);
    CHECK(st.slope == 0.0);
    CHECK(st.margin == 0.0);   // never printed, and never a fake +0.00 "neutral"
}

/* An empty build has no pivot to speak of. Not a player-facing case -- a
   zero-part BuildShip is what a fresh VAB session holds before the first click,
   and the readout runs on it every frame. */
static void test_empty_build(const Fixture &f) {
    BuildShip bs;
    const BuildStability st = f.stability(bs, f.occupant);
    CHECK(!st.valid);
    CHECK(st.mass == 0.0);
}

/* A LIFTING HULL IS PRICED HERE NOW (#1108, which is what #1106's bridge row was
   waiting for) -- and the pair it prints is the pair the same stack flies. The loop
   no longer walks lift_area alone: buildStability runs the flight pass's own chain
   on the solved poses -- flowPlane, projectPartHull, silhouetteBill (#945's
   partition), bodyLiftSlopePerQ. Against the posed wind tunnel at 8500 m, M 0.3,
   alpha 0 (and e2e flight/1380-a pins the flight side of this):

       two_hulls   pad     CLa 1.544399550  SM -0.183333333   1 of 2 hulls lifting
       two_hulls   flight  CLa 1.54436296   SM -0.183333333   A= 1.97995309
       liftbody    pad     CLa 1.544399550  SM +0.000000000
       liftbody    flight  CLa 1.54436296   SM -9.8e-13

   Margin agrees to nine digits, slope to 2.4e-5 relative. That gap is the vertex
   source, not a second law: the pad projects the corners the .obj lists -- the same
   set partGeomFingerprint hashes -- while flight projects Bullet's convex hull of
   assimp's float copy, and the chin section reads 1.9800001 m2 here against
   A= 1.97995309 there. Re-measure the tolerance if the hull is ever redrawn.
   What carries the case is the occlusion, because that is what the two mutants
   findings/08 recorded got wrong. The stack prices 1 OF 2 hull parts: the 2 m hull
   sits touching aft at z = -1.65 (1.10 + 0.55) and its silhouette lies entirely
   inside the 4 m hull's, so the partition leaves it nothing to lift on. That is why
   the stack's slope EQUALS the lone hull's, and the CHECK below says so without a
   magic number -- no per-def area can, which is exactly the trap: mesh boxes sum to
   3.00 m2 (51% high) and per-def projections to 2.4750 (25% high), and both mutants
   read a STABLE airframe (+0.6417 m and +0.1467 m) where the air says -0.183333 m.
   The divergence belongs entirely to the part that lifts nothing: 21.78 kg is
   exactly 1/9 of the 196.02 kg stack and sits 1.65 m down the long axis, so the COM
   travels 1.65/9 = 0.183333 m. That is the margin, and tuning body_lift cannot move
   it -- only moving the mass can.
   The two flow knobs are parameters, not assumptions: at --drag-cd 0 the pair dashes
   instead of quoting 0.0, and at --hull-lift-scale 2 the slope doubles and the margin
   does not move. Both are what flight does with the same numbers. */
static void test_the_pad_prices_a_lifting_hull_like_flight(const Fixture &f) {
    const BuildShip stack = f.build("res/ships/two_hulls.json");
    CHECK(stack.parts.size() == 2);
    const BuildShip single = f.build("res/ships/liftbody.json");
    const BuildStability st = f.stability(stack, 0.0);
    const BuildStability lone = f.stability(single, 0.0);
    printf("   two_hulls buildStability: valid=%d slope=%.6f margin=%+.6f seen=%d/%d mass=%.2f kg\n",
           (int)st.valid, st.slope, st.margin, st.hullSeen, st.hullParts, st.mass);
    printf("   liftbody  buildStability: valid=%d slope=%.6f margin=%+.6f seen=%d/%d\n",
           (int)lone.valid, lone.slope, lone.margin, lone.hullSeen, lone.hullParts);
    CHECK(st.valid);
    CHECK(lone.valid);
    CHECK(st.hullParts == 2);
    CHECK(st.hullSeen == 1);     // the aft hull shows the air nothing
    CHECK(lone.hullParts == 1);
    CHECK(lone.hullSeen == 1);
    // The pair the wind tunnel prints for the same stack at the same pose.
    check_near("two_hulls CLa vs flight", st.slope, 1.54436296, 1e-3);
    check_near("two_hulls SM vs flight", st.margin, -0.183333333, 1e-4);
    check_near("liftbody SM vs flight", lone.margin, 0.0, 1e-9);
    // The occlusion witness, with no constant in it: an entirely shadowed hull adds
    // no slope at all, so the stack answers as if the second hull were only ballast.
    check_near("the shadowed hull adds no slope", st.slope, lone.slope, 1e-9);
    // And the margin is that ballast: 21.78 kg of 196.02, 1.65 m down the axis.
    check_near("the COM is the ballast's lever", st.com.z, -(21.78 * 1.65) / 196.02, 1e-9);
    // The lifting cp sits on the forward hull's own station (z = 0; the projection
    // cannot move a part along the flow, #512's caveat), so here the margin IS that
    // COM offset. Two independent quantities landing on one number is the agreement.
    check_near("which is the margin", st.margin, st.com.z, 1e-9);
    // The knobs the hull term rides, asked of the same build.
    const BuildStability nodrag = buildStability(stack, 0.0, 0.0, 1.0);
    CHECK(!nodrag.valid);        // no lift at all: dash, never a fake +0.00 "neutral"
    CHECK(nodrag.slope == 0.0);
    const BuildStability scaled = buildStability(stack, 0.0, 1.2, 2.0);
    CHECK(scaled.valid);
    check_near("hull_lift_scale doubles the slope", scaled.slope, 2.0 * st.slope, 1e-9);
    check_near("hull_lift_scale leaves the margin", scaled.margin, st.margin, 1e-12);
    CHECK(st.mass > 190.0 && st.mass < 200.0);
}

/* THE OCCLUSION IS A POSE, NOT A FACT (#1108). Angle the 2 m hull of two_hulls out
   of the forward hull's shadow and the pad starts charging it, which is the same
   thing the air does -- and it is what makes the shadow reading above a law rather
   than a quirk of one file. Measured off the pad:

       aft hull pitched   slope    SM            seen
       0, 5, 10 deg       1.5444   -0.183333     1 of 2
       20 deg             1.5921   -0.133827     2 of 2
       30 deg             1.6746   -0.054869     2 of 2

   The margin moves towards zero because the newly-lifting hull sits AFT of the COM:
   it is the only part whose lift is behind the pivot, so once the air can see it at
   all, it pulls the airframe back towards trim. A per-def area table cannot produce
   any of this -- the part's area does not change, only whether the union shows it.
   Pin the rows, not the shape of the curve: the peak sits between 10 and 35 deg
   only because `visible` grows while the kernel's own cos(2a) falls, which is the
   first-order term #1109 freezes inside the slope fold.
   Corrected 2026_12_03, because my first read of this table claimed it was also the
   lever witness (where the fold uses the silhouette centroid rather than the bolt).
   It is not: at a 20 deg pitch the bolt lever reads -0.133867 against the -0.133827
   here, 4e-5 m, well inside the tolerance below. The lever witness is the incidence
   rig in the next case, where the two levers differ by three orders of magnitude. */
static void test_a_shadowed_hull_lifts_when_angled_out(const Fixture &f) {
    const BuildShip asBuilt = f.build("res/ships/two_hulls.json");
    const BuildStability flat = f.stability(asBuilt, 0.0);
    CHECK(flat.hullSeen == 1);

    int pitched = 0;
    BuildShip angled = f.build("res/ships/two_hulls.json");
    for(BuildPart &bp : angled.parts) {
        if(bp.id != "small") { continue; }        // the aft hull, the shadowed one
        const double r = 20.0 * std::numbers::pi / 180.0;
        const double c = std::cos(r), s = std::sin(r);
        bp.localRot = glm::dmat3(1.0, 0.0, 0.0,  0.0, c, s,  0.0, -s, c);
        ++pitched;
    }
    CHECK(pitched == 1);
    const BuildStability st = f.stability(angled, 0.0);
    printf("   aft hull pitched 20 deg:  slope=%.6f margin=%+.6f seen=%d/%d\n",
           st.slope, st.margin, st.hullSeen, st.hullParts);
    CHECK(st.valid);
    CHECK(st.hullSeen == 2);                       // the air can see both now
    CHECK(st.slope > flat.slope);                  // and both are billed
    CHECK(st.margin > flat.margin);                // the aft lift pulls it towards trim
    check_near("pitched stack slope", st.slope, 1.592131, 1e-4);
    check_near("pitched stack SM", st.margin, -0.133827, 1e-4);

    // Ten degrees is not enough to clear the forward hull: the shadow holds, and the
    // pad keeps quoting the same pair it quotes unbent.
    BuildShip bent = f.build("res/ships/two_hulls.json");
    for(BuildPart &bp : bent.parts) {
        if(bp.id != "small") { continue; }
        const double r = 10.0 * std::numbers::pi / 180.0;
        const double c = std::cos(r), s = std::sin(r);
        bp.localRot = glm::dmat3(1.0, 0.0, 0.0,  0.0, c, s,  0.0, -s, c);
    }
    const BuildStability st10 = f.stability(bent, 0.0);
    CHECK(st10.hullSeen == 1);
    check_near("10 deg is still shadowed", st10.slope, flat.slope, 1e-12);
}

/* THE LIFT ACTS ON THE SILHOUETTE'S CENTROID, NOT ON THE BOLT (#1108). The hull fold
   leans a part's lift off atts[i].cp -- the centroid of that part's slice of the
   union silhouette -- which is what the flight pass folds too. Folding it off the
   mount instead is invisible at incidence 0: the projection cannot carry a part
   along the flow (#512's caveat), so for these parts cp and bolt coincide there.
   Tilt the part while the posed flow stays on the root's nose axis and they come
   apart, because the silhouette centroid moves in the flow plane while the bolt
   does not. liftbody is the clean rig: one hull, and at incidence 0 its margin is
   exactly zero, so every figure below is the offset and nothing else. Measured:

       hull incidence   slope      SM (cp lever)   SM (bolt lever)
       0 deg            1.544399   +0.000000000     +0.000000000
       +5 deg           2.104297   +0.000438729     +0.000000000
       +10 deg          2.549252   +0.001044220     +0.000000000
       -10 deg          2.549252   -0.001044220     +0.000000000
       +20 deg          2.910115   +0.002664282     +0.000000000

   Antisymmetric in the tilt and growing with it -- a bolt-lever fold answers zero
   for all five, which is the mutant this case exists to kill. The same offset shows
   up on two_hulls as -0.183333 -> -0.182289113 at +10 deg: the same hull, the same
   0.001044 m, on top of the ballast margin pinned above. Small is honest here -- a
   hull's silhouette centroid is only tens of millimetres off its bolt, and the
   margin's own yardstick is tenths of a metre. What matters is that it is not zero
   and not symmetric, because that is the difference between the airframe trimming
   where the pad says it trims and trimming somewhere else. */
static void test_the_lift_acts_off_the_bolt(const Fixture &f) {
    auto tilted = [&](const Fixture &f, double deg) {
        BuildShip rig = f.build("res/ships/liftbody.json");
        int bent = 0;
        for(BuildPart &bp : rig.parts) {
            if(bp.def == nullptr || bp.def->body_lift == 0.0) { continue; }
            const double r = deg * std::numbers::pi / 180.0;
            const double c = std::cos(r), s = std::sin(r);
            bp.localRot = glm::dmat3(1.0, 0.0, 0.0,  0.0, c, s,  0.0, -s, c);
            ++bent;
        }
        CHECK(bent == 1);
        return f.stability(rig, 0.0);
    };
    const BuildStability s5 = tilted(f, 5.0);
    const BuildStability s10 = tilted(f, 10.0);
    const BuildStability m10 = tilted(f, -10.0);
    const BuildStability s20 = tilted(f, 20.0);
    printf("   liftbody at 10 deg incidence: slope=%.6f margin=%+.9f seen=%d/%d\n",
           s10.slope, s10.margin, s10.hullSeen, s10.hullParts);
    CHECK(s10.valid);
    CHECK(s10.hullSeen == 1);
    check_near("10 deg incidence SM", s10.margin, 0.001044220, 1e-6);
    check_near("the tilt reverses the offset", m10.margin, -0.001044220, 1e-6);
    check_near("5 deg incidence SM", s5.margin, 0.000438729, 1e-6);
    CHECK(s20.margin > s10.margin);           // and it grows with the tilt
    CHECK(s10.slope > 0.0);
}

/* A HULL THAT REACHES FURTHER UPWIND KEEPS THE STRIP (#1108, and #945's rule). The
   partition credits a silhouette strip to the part whose SUPPORT along the flow is
   nearest the wind -- mount station plus the furthest corner, never the mount
   station alone. Those two orderings only disagree when a part mounted downwind of
   another still stands further forward, so the rigs above never ask the question and
   a mount-only fold survives them. Slide two_hulls' 4 m hull 2 m aft and it does:
   its mount (z = -2.00) is behind the 2 m hull's (z = -1.65) while its nose (z = 0)
   is 0.65 m ahead of that hull's whole body, so the air never reaches the small one.

       big hull aft   seen    SM
       as built       1 of 2  -0.183333
       2.0 m          1 of 2  +0.038889     <- the reach decides
       2.0 m, mount-only depth   2 of 2   -0.048611

   The mutant hands the overlap to the part flying in the wake, which both doubles
   the credit and moves the pivot: the margin flips sign, 0.0875 m. The exact figure
   below is the COM measured from the big hull's own centroid, which is where its
   silhouette puts the lift (a symmetric hull projects its centre at its mount, and
   the projection cannot carry a part along the flow, #512 again). This is the same
   rule the flight pass uses, spelled out again here rather than shared -- if the two
   ever drift, the pad and the air disagree about which hull is the airframe's front.
   One gap, recorded rather than papered over: the support term rotates the flow into
   the part's own frame, and NO rig here can see that rotation. Dropping it
   (transpose(localRot) * nose -> nose) leaves every case in this file byte-identical,
   including rigs that spin one hull through 30/60/90/120 deg, because the reach gap
   between a 4 m hull and a 2 m one is far wider than any cos() factor can close. To
   exercise it the hull would have to be both aft of its neighbour and turned broadside
   (reach ~= width, not length) -- a configuration whose body lift is already nonsense:
   spinning the 4 m hull 90 deg reads CLa -6.864 m2/rad, which is the model saying a
   sideways hull should not have opted in at all. So the rotation stays unpinned here
   and #1383's family gate is the honest place to answer it. */
static void test_a_hull_reaching_upwind_keeps_the_strip(const Fixture &f) {
    BuildShip stack = f.build("res/ships/two_hulls.json");
    double bigMass = 0.0, smallMass = 0.0, smallZ = 0.0;
    int moved = 0;
    for(BuildPart &bp : stack.parts) {
        if(bp.id == "small") { smallMass = bp.def->mass; smallZ = bp.localPos.z; }
        else { bp.localPos.z -= 2.0; bigMass = bp.def->mass; ++moved; }
    }
    CHECK(moved == 1);
    const BuildStability st = f.stability(stack, 0.0);
    printf("   big hull 2 m aft:         slope=%.6f margin=%+.9f seen=%d/%d\n",
           st.slope, st.margin, st.hullSeen, st.hullParts);
    CHECK(st.valid);
    CHECK(st.hullSeen == 1);        // the small hull is inside the big one's wake
    check_near("the reach decides the margin", st.margin,
               2.0 + (bigMass * -2.0 + smallMass * smallZ) / (bigMass + smallMass), 1e-9);
}

int main() {
    const Fixture f = load_all();
    if(!f.ok) { return 1; }
    test_shipped_against_flight(f);
    test_crew_moves_the_pivot(f);
    test_rig_flips_the_verdict(f);
    test_nothing_lifts_dashes(f);
    test_empty_build(f);
    test_the_pad_prices_a_lifting_hull_like_flight(f);
    test_a_shadowed_hull_lifts_when_angled_out(f);
    test_the_lift_acts_off_the_bolt(f);
    test_a_hull_reaching_upwind_keeps_the_strip(f);
    if(g_failures) {
        printf("test_stability: %d failure(s)\n", g_failures);
        return 1;
    }
    printf("test_stability: all tests passed\n");
    return 0;
}

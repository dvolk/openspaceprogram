//
// Headless test for Vehicle::consumeResourceMass / availableResourceMass /
// fuelDrainLayers (src/vehicle.h).
//
// The fuel model is CONNECTION-based, not stage-based: an engine draws the
// propellant of its FUEL GROUP (buildFuelGroups) -- the connected component
// of the part tree it sits in, with fuel barriers (PartDef::fuel_barrier,
// e.g. decouplers) as walls that split the groups. Stage numbers gate only
// WHEN an engine ignites; they no longer decide WHICH tanks feed it.
//
// These tests pin:
//   * an engine drains the tanks in its own fuel group, pro-rata (not
//     first-tank-first -- that shifts the mass distribution and torques the
//     ship under thrust);
//   * a fuel barrier SPLITS the groups, so an engine never draws fuel from
//     across it (the heavy_two fix: the central engine burns the central
//     tanks, not the boosters' tanks across the radial decoupler);
//   * with fuel links, the drain is LAYER by hop distance (furthest
//     layer first), pro-rata ACROSS a layer: the symmetric star (two arms,
//     both one hop out -- heavy_two) drains both arms together, and the
//     dual chain C->B->A, D->E->A drains {C,D}, then {B,E}, then A;
//   * a flow no single tank can cover still fires (the pool supplies it),
//     and a flow above the total is refused with no partial drain;
//   * the mass and delta-v figures keep the store's precision -- a draw under
//     a float ULP at 200 t still moves them (#382);
//   * a draw reports the kg that LEFT the tanks, not the kg it was asked for, and a
//     layer that comes up short passes the remainder down instead of dropping it
//     (#531);
//   * the staged delta-v plan a flying hull shows (Vehicle::stagedRows) is priced on
//     the tanks as they are now, and re-keys when fuel burns or hardware leaves (#948);
//   * HOW OFTEN that plan is re-walked: the 0.2% band plus the structure key, counted,
//     so a widened gate reddens a test instead of showing up in a heaptrack run (#966);
//   * the TWR ratios give the same answer when the caller hands down the mass and thrust
//     it already walked, and that the passed mass really is the denominator (#384);
//   * the drain-layer CSR both the live drain and the staging preview now share: furthest
//     layer first, ascending group id within a layer, the engine's own group last (#965);
//   * the group -> tanks table the drain walks instead of scanning the hull: same members
//     as a scan, in scan order, and re-listed by every renumbering -- including one that
//     leaves the group COUNT alone (#974). That comparison lives in tfueltable.h so the
//     dock and containment tests can put it after a merge and a split, which is where the
//     table was never pinned (#984);
//   * a hull emptied to nothing keeps no fuel cache, so its stale indices cannot outlive
//     the parts they point into (#984);
//   * a tank whose contents went negative nets into BOTH answers to "what can this engine
//     draw" -- availableResourceMass and the drain-or-nothing gate -- while the drain loop
//     itself skips it.
//
// Links the REAL SetMass (src/physics.cpp, as test_thrust.cpp does), so the
// part-mass shedding + Bullet inertia update is exercised too. No GL context
// is needed. The ships here are built by hand: parts + weld links (just the
// Part* adjacency for buildFuelGroups -- no Bullet constraint, so it stays
// headless).
//
// Runs from the repo root:
//   make test   (or: ./test_fuel)

#include "btcommon.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <utility>
#include <vector>

#include "vehicle.h"   // Vehicle + PartDef + ResourceContent (inline)
#include "part.h"      // Part (vehicle.h only names it)
#include "tchecks.h"
#include "tfueltable.h"   // the same table-vs-scan check the merge and split tests make

/* A hand-built ship. `defs` must outlive the Vehicle (Part::def points
   into it). A deque, not a vector: push_back on a vector reallocates and
   would dangle every Part::def handed out so far -- a deque never
   invalidates references to existing elements, so no reserve() bookkeeping
   is needed at the call sites. Each Part wraps its rigid body and owns its
   collision shape (freed by ~Body). */
struct Ship {
    Vehicle *v;
    std::deque<PartDef> defs;
};

/* Add one part. h2/lox > 0 -> a tank; engine -> a thruster; barrier -> a
   fuel wall (decoupler); rcsThrust > 0 -> an RCS pod (hyd kg of hydrazine in
   its own capacity). `stage` is the part's staging label and `decoupler` makes
   it a real separation device, which is what the staged delta-v walk drops.
   Returns the new Part (index parts.size()-1). */
/* double, like the capacity these land in (#530): a float parameter would quietly
   truncate a future fixture's value the way the loader used to. */
static Part *addPart(Ship &s, double h2, double lox, bool engine = false,
                     bool barrier = false, double rcsThrust = 0.0,
                     double hyd = 0.0, int stage = 1, bool decoupler = false) {
    /* DRY structure mass only. The fuel (h2/lox) is NOT baked into the body:
       init() seeds it into resources.current, and Part::effectiveMass adds it
       back (body dry + contents), so the ship's mass is 100 + h2 + lox either
       way. The box shape's local inertia is per-kg, scaled to effectiveMass by
       the compound build -- the same "shape lighter than effectiveMass" case
       crew already exercises. */
    const double m = 100.0;
    btBoxShape *shape = new btBoxShape(btVector3(1.0, 1.0, 1.0));
    btVector3 I;
    shape->calculateLocalInertia(m, I);
    btRigidBody::btRigidBodyConstructionInfo ci(m, 0, shape, I);
    Body *b = new Body;
    b->btBody = new btRigidBody(ci);
    b->shape = b->btBody->getCollisionShape();
    b->mass = m;

    PartDef d;
    d.capacity[(int)ResourceType::Hydrogen] = h2;
    d.capacity[(int)ResourceType::LOX] = lox;
    if(engine) {
        d.setPropellantRate(ResourceType::Hydrogen, 1.0);
        d.setPropellantRate(ResourceType::LOX, 1.0);
        d.exhaust_velocity = 100.0;
    }
    d.fuel_barrier = barrier;
    d.rcs_thrust = rcsThrust;
    if(rcsThrust > 0.0) {
        /* #1120: a rated part AUTHORS its bells -- the six dirs an empty list
           used to imply are gone, and nothing here goes through the loader that
           refuses the mismatch. This is a SYNTHETIC rig, not catalogue hardware:
           a 2 m cube with a bell on each face, chosen so every direction these
           force/fuel tests demand is reachable at the rated figure. The shipped
           ring is rcs_box's five face bells, and the flight cases use it. */
        d.rcs_nozzles = { glm::dvec3(1,0,0), glm::dvec3(-1,0,0), glm::dvec3(0,1,0),
                          glm::dvec3(0,-1,0), glm::dvec3(0,0,1), glm::dvec3(0,0,-1) };
    }
    d.capacity[(int)ResourceType::Hydrazine] = hyd;
    /* The parser forces a fuel wall on every decoupler (shipdef.cpp), so a
       fixture that asks for a decoupler gets the wall with it -- staging treats a
       decoupler as a wall whether or not the caller spelled it out. */
    if(decoupler) { d.decoupler = true; d.fuel_barrier = true; }
    s.defs.push_back(d);

    Part *p = new Part;
    p->body = b;
    p->def = &s.defs.back();
    p->stage = stage;
    s.v->parts.push_back(p);
    return p;
}

/* Join two parts into the same fuel group by setting the part-tree edge
   (b becomes a's child). buildFuelGroups walks Part::parent, so that single
   pointer is all the grouping needs -- no Bullet constraint, no anchors, and
   the test stays headless. Every chain below is linear, so no part is ever
   given two parents. */
static void link(Ship &s, Part *a, Part *b) {
    (void)s;
    b->parent = a;
}

/* A headless ship has no build_ship() to name a controller part, so name one
   (the first part) first; init() then seeds the tanks, builds the fuel groups
   and builds the ship's single rigid body. enterWorld() is deliberately NOT
   called -- there is no physics world here, which is exactly why it is a
   separate step from init(). */
static void initShip(Ship &s) {
    s.v->controller = s.v->parts[0];
    s.v->init();
}

static void destroyShip(Ship &s) {
    /* onRails = true keeps the destructor off RemoveBody (no physics world
       here). ~Vehicle deletes each Part; ~Part frees the Body (rigid body +
       owned shape). The PartDefs in s.defs outlive the Parts. */
    s.v->onRails = true;
    delete s.v;
}

/* A tank -> tank -> tank chain with an engine at the root: all four in one
   fuel group. An engine drains the group's tanks PRO-RATA (proportional to
   contents), not first-tank-first. */
static void test_prorata_in_group() {
    printf("== Pro-rata drain within one fuel group ==\n");
    Ship s; s.v = new Vehicle;
    Part *eng = addPart(s, 0, 0, /*engine=*/true);
    Part *t0 = addPart(s, 100, 100);
    Part *t1 = addPart(s, 100, 100);
    Part *t2 = addPart(s, 100, 100);
    link(s, eng, t0); link(s, t0, t1); link(s, t1, t2);
    initShip(s);   /* seeds tanks + builds fuel groups */

    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 90.0f, eng),
               "consume 90 kg from the engine's fuel group");
    Part *tanks[3] = {t0, t1, t2};
    for(int i = 0; i < 3; i++) {
        char buf[64];
        snprintf(buf, sizeof buf, "tank %d drained 30 (pro-rata in group)", i);
        CHECK_REL(tanks[i]->resources.current[(int)ResourceType::Hydrogen],
                   70.0, 1e-5, buf);
        snprintf(buf, sizeof buf, "tank %d's effective mass shed its 30 kg", i);
        CHECK_REL(tanks[i]->effectiveMass(), 270.0, 1e-5, buf);
    }
    CHECK_REL(t0->resources.current[(int)ResourceType::LOX], 100.0, 1e-6,
               "LOX untouched by the H2 draw");
    destroyShip(s);
}

/* Unequal tanks: the shares are proportional to each tank's CONTENTS
   (200:100 -> 20:10), not an equal split (15:15) and not first-only (30:0).
   Proportional-to-contents keeps the ratio constant, so the tanks empty
   simultaneously and a symmetric ship stays symmetric. */
static void test_prorata_unequal() {
    printf("== Pro-rata: unequal tanks, shares proportional to contents ==\n");
    Ship s; s.v = new Vehicle;
    Part *eng = addPart(s, 0, 0, true);
    Part *big = addPart(s, 200, 200);
    Part *small = addPart(s, 100, 100);
    link(s, eng, big); link(s, big, small);
    initShip(s);

    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 30.0f, eng),
               "consume 30 kg from 200 + 100 kg tanks");
    CHECK_REL(big->resources.current[(int)ResourceType::Hydrogen], 180.0, 1e-5,
               "big tank drained 20 (200 -> 180)");
    CHECK_REL(small->resources.current[(int)ResourceType::Hydrogen], 90.0, 1e-5,
               "small tank drained 10 (100 -> 90)");
    destroyShip(s);
}

/* THE heavy_two fix: a fuel barrier (decoupler) SPLITS the fuel groups, so
   an engine on one side never draws from the tanks on the other side. Here
   engineA and tankA are on one side of the wall, engineB and tankB on the
   other. engineA must drain tankA only; engineB must drain tankB only. */
static void test_barrier_splits_groups() {
    printf("== Fuel barrier splits groups: each engine draws its side only ==\n");
    Ship s; s.v = new Vehicle;
    Part *engA = addPart(s, 0, 0, true);
    Part *tankA = addPart(s, 100, 100);
    Part *wall = addPart(s, 0, 0, /*engine=*/false, /*barrier=*/true);
    Part *tankB = addPart(s, 100, 100);
    Part *engB = addPart(s, 0, 0, true);
    link(s, engA, tankA);
    link(s, tankA, wall);
    link(s, wall, tankB);
    link(s, tankB, engB);
    initShip(s);

    CHECK_TRUE(!tankA->isFuelBarrier() && wall->isFuelBarrier(),
               "wall is the only fuel barrier");

    /* engineA drains only tankA (NOT tankB, across the wall). */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 50.0f, engA),
               "engineA draws 50 kg from its own group");
    CHECK_REL(tankA->resources.current[(int)ResourceType::Hydrogen], 50.0, 1e-5,
               "tankA drained 50");
    CHECK_REL(tankB->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-6,
               "tankB untouched (the barrier blocks the draw)");

    /* engineB drains only tankB (NOT tankA). */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 30.0f, engB),
               "engineB draws 30 kg from its own group");
    CHECK_REL(tankB->resources.current[(int)ResourceType::Hydrogen], 70.0, 1e-5,
               "tankB drained 30");
    CHECK_REL(tankA->resources.current[(int)ResourceType::Hydrogen], 50.0, 1e-6,
               "tankA unchanged by engineB's draw");
    destroyShip(s);
}

/* A flow that no SINGLE tank can cover but the combined group can: the
   group supplies it (drains both), not refused. */
static void test_stranded_fuel() {
    printf("== Stranded fuel: flow covered by the group, no single tank ==\n");
    Ship s; s.v = new Vehicle;
    Part *eng = addPart(s, 0, 0, true);
    Part *t0 = addPart(s, 60, 60);
    Part *t1 = addPart(s, 60, 60);
    link(s, eng, t0); link(s, t0, t1);
    initShip(s);

    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 100.0f, eng),
               "group-covered flow fires");
    CHECK_REL(t0->resources.current[(int)ResourceType::Hydrogen], 10.0, 1e-5,
               "tank 0 drained 50");
    CHECK_REL(t1->resources.current[(int)ResourceType::Hydrogen], 10.0, 1e-5,
               "tank 1 drained 50");
    destroyShip(s);
}

/* A flow above the combined group total: refused, and NOTHING is drained
   (no partial drain, no half-burn). */
static void test_insufficient_total() {
    printf("== Insufficient total: refused, no partial drain ==\n");
    Ship s; s.v = new Vehicle;
    Part *eng = addPart(s, 0, 0, true);
    Part *t0 = addPart(s, 60, 60);
    Part *t1 = addPart(s, 60, 60);
    link(s, eng, t0); link(s, t0, t1);
    initShip(s);

    CHECK_TRUE(!s.v->consumeResourceMass(ResourceType::Hydrogen, 130.0f, eng),
               "flow above the group total is refused");
    CHECK_REL(t0->resources.current[(int)ResourceType::Hydrogen], 60.0, 1e-6,
               "tank 0 untouched");
    CHECK_REL(t1->resources.current[(int)ResourceType::Hydrogen], 60.0, 1e-6,
               "tank 1 untouched");
    CHECK_REL(t0->effectiveMass(), 220.0, 1e-6, "tank 0 effective mass untouched");
    destroyShip(s);
}

/* Consuming exactly the group total: allowed, all tanks land on zero (not a
   negative float round-off). */
static void test_full_drain() {
    printf("== Full drain: consume exactly the group total ==\n");
    Ship s; s.v = new Vehicle;
    Part *eng = addPart(s, 0, 0, true);
    Part *t0 = addPart(s, 50, 50);
    Part *t1 = addPart(s, 50, 50);
    link(s, eng, t0); link(s, t0, t1);
    initShip(s);

    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 100.0f, eng),
               "consuming exactly the group total is allowed");
    CHECK_REL(t0->resources.current[(int)ResourceType::Hydrogen], 0.0, 1e-9,
               "tank 0 empty");
    CHECK_REL(t1->resources.current[(int)ResourceType::Hydrogen], 0.0, 1e-9,
               "tank 1 empty");
    CHECK_TRUE(t0->resources.current[(int)ResourceType::Hydrogen] >= 0.0f,
               "no negative contents (float rounding)");
    CHECK_TRUE(t1->resources.current[(int)ResourceType::Hydrogen] >= 0.0f,
               "no negative contents (float rounding)");
    destroyShip(s);
}

/* ApplyThrust draws once PER ENGINE per propellant per tick: after several
   draws the cluster must still be in step with itself (no tank drifting out
   of line). */
static void test_repeated_draws_stay_symmetric() {
    printf("== Repeated draws (per engine, per propellant) stay symmetric ==\n");
    Ship s; s.v = new Vehicle;
    Part *eng = addPart(s, 0, 0, true);
    Part *t0 = addPart(s, 100, 100);
    Part *t1 = addPart(s, 100, 100);
    Part *t2 = addPart(s, 100, 100);
    link(s, eng, t0); link(s, t0, t1); link(s, t1, t2);
    initShip(s);

    for(int k = 0; k < 4; k++) {   /* 2 engines x 2 ticks, 10 kg each */
        if(!s.v->consumeResourceMass(ResourceType::Hydrogen, 10.0f, eng)) {
            CHECK_TRUE(false, "draw refused mid-burn");
            break;
        }
    }
    /* 4 draws x 10 kg = 40 kg off 300 -> 260 total, 260/3 per tank. */
    Part *tanks[3] = {t0, t1, t2};
    for(int i = 0; i < 3; i++) {
        char buf[64];
        snprintf(buf, sizeof buf, "tank %d still in step (100 -> 260/3)", i);
        CHECK_REL(tanks[i]->resources.current[(int)ResourceType::Hydrogen],
                   260.0 / 3.0, 1e-5, buf);
    }
    destroyShip(s);
}

/* A fuel link (from -> to) means fuel flows from->to, so the engine in `to`'s
   group can draw from `from`'s group. The linked source is drained FIRST
   (furthest source first), then the engine's own group. */
static void test_fuel_link_one_way() {
    printf("== Fuel link: one-way (linked source drains first) ==\n");
    Ship s; s.v = new Vehicle;
    Part *engA = addPart(s, 0, 0, true);
    Part *tankA = addPart(s, 100, 100);
    Part *tankB = addPart(s, 100, 100);
    link(s, engA, tankA);
    initShip(s);   /* groups: engA+tankA=0, tankB=1 */

    /* Fuel link: tankB's group -> engA's group (fuel flows from B to A). */
    s.v->fuelLinks.push_back(Vehicle::FuelLink{tankB, engA});

    /* Engine A drains tankB (linked source, dist 1) first, then tankA (dist 0). */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 50.0f, engA),
               "engine A draws 50 kg");
    CHECK_REL(tankB->resources.current[(int)ResourceType::Hydrogen], 50.0, 1e-5,
               "tankB drained 50 (linked source, drained first)");
    CHECK_REL(tankA->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-6,
               "tankA untouched (own group, drained second)");

    /* Drain 80 more: tankB has 50 left (drains fully), then tankA drains 30. */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 80.0f, engA),
               "engine A draws 80 kg");
    CHECK_REL(tankB->resources.current[(int)ResourceType::Hydrogen], 0.0, 1e-9,
               "tankB empty");
    CHECK_REL(tankA->resources.current[(int)ResourceType::Hydrogen], 70.0, 1e-5,
               "tankA drained 30");
    destroyShip(s);
}

/* Two-hop chain C->B->A: the furthest source (C) drains first, then B, then A.
   This exercises the transitive drain order (the "C->B->A drains C, then B,
   then A" rule). The links are tank->tank (not just tank->engine). */
static void test_fuel_link_two_hop() {
    printf("== Fuel link: two-hop C->B->A (furthest first, tank->tank) ==\n");
    Ship s; s.v = new Vehicle;
    Part *engA = addPart(s, 0, 0, true);
    Part *tankA = addPart(s, 100, 100);
    Part *tankB = addPart(s, 100, 100);
    Part *tankC = addPart(s, 100, 100);
    link(s, engA, tankA);
    initShip(s);   /* groups: engA+tankA=0, tankB=1, tankC=2 */

    /* Fuel links: C feeds B, B feeds A (tank->tank chain). */
    s.v->fuelLinks.push_back(Vehicle::FuelLink{tankC, tankB});
    s.v->fuelLinks.push_back(Vehicle::FuelLink{tankB, engA});

    /* Engine A drains C (dist 2), then B (dist 1), then A (dist 0). */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 50.0f, engA),
               "engine A draws 50 kg");
    CHECK_REL(tankC->resources.current[(int)ResourceType::Hydrogen], 50.0, 1e-5,
               "tankC drained 50 (furthest, drained first)");
    CHECK_REL(tankB->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-6,
               "tankB untouched");
    CHECK_REL(tankA->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-6,
               "tankA untouched");

    /* Drain 120 more: C has 50 left (drains fully), then B drains 70. */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 120.0f, engA),
               "engine A draws 120 kg");
    CHECK_REL(tankC->resources.current[(int)ResourceType::Hydrogen], 0.0, 1e-9,
               "tankC empty");
    CHECK_REL(tankB->resources.current[(int)ResourceType::Hydrogen], 30.0, 1e-5,
               "tankB drained 70");
    CHECK_REL(tankA->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-6,
               "tankA untouched");

    /* Drain 120 more: B has 30 left (drains fully), then A drains 90. */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 120.0f, engA),
               "engine A draws 120 kg");
    CHECK_REL(tankB->resources.current[(int)ResourceType::Hydrogen], 0.0, 1e-9,
               "tankB empty");
    CHECK_REL(tankA->resources.current[(int)ResourceType::Hydrogen], 10.0, 1e-5,
               "tankA drained 90");
    destroyShip(s);
}

/* Two symmetric sources at the SAME hop distance (the heavy_two star: two
   radial arms, both one hop from the central engine's group). They are ONE
   layer and drain TOGETHER, pro-rata -- NOT one arm to empty then the
   other: that serial drain split the mass distribution and spun the ship. */
static void test_fuel_link_star_symmetric() {
    printf("== Fuel link: symmetric star (same-distance arms drain together) ==\n");
    Ship s; s.v = new Vehicle;
    Part *engA = addPart(s, 0, 0, true);
    Part *tankA = addPart(s, 100, 100);
    Part *tankB = addPart(s, 100, 100);
    Part *tankC = addPart(s, 100, 100);
    link(s, engA, tankA);
    initShip(s);   /* groups: engA+tankA=0, tankB=1, tankC=2 */

    /* Fuel links: B -> A and C -> A (both arms feed the engine's group). */
    s.v->fuelLinks.push_back(Vehicle::FuelLink{tankB, engA});
    s.v->fuelLinks.push_back(Vehicle::FuelLink{tankC, engA});

    /* 60 kg off the {B,C} layer (both at dist 1): 30 each, A untouched. */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 60.0f, engA),
               "engine A draws 60 kg");
    CHECK_REL(tankB->resources.current[(int)ResourceType::Hydrogen], 70.0, 1e-5,
               "tankB drained 30 (pro-rata with its sibling arm)");
    CHECK_REL(tankC->resources.current[(int)ResourceType::Hydrogen], 70.0, 1e-5,
               "tankC drained 30 (pro-rata with its sibling arm)");
    CHECK_REL(tankA->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-6,
               "tankA untouched (own group is the last layer)");

    /* 150 more: the {B,C} layer has 70+70 left -- BOTH drain to empty,
       70 each, in step -- then the {A} layer takes the final 10. */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 150.0f, engA),
               "engine A draws 150 kg");
    CHECK_REL(tankB->resources.current[(int)ResourceType::Hydrogen], 0.0, 1e-9,
               "tankB empty (drained with its sibling, not before it)");
    CHECK_REL(tankC->resources.current[(int)ResourceType::Hydrogen], 0.0, 1e-9,
               "tankC empty (drained with its sibling)");
    CHECK_REL(tankA->resources.current[(int)ResourceType::Hydrogen], 90.0, 1e-5,
               "tankA drained 10 (own group, last)");
    destroyShip(s);
}

/* Two chains feeding one engine: C->B->A and D->E->A. The layers are the
   hop-distance levels: {C,D} (2 hops), {B,E} (1 hop), {A} (own group).
   C and D drain together (pro-rata) until BOTH are empty; then B and E
   together; finally A. NOT C-to-empty then D, and NOT B or E before D. */
/* #531: a draw has to report the fuel that LEFT the tanks, not the fuel the caller asked
   for. The awkward numbers come from a search for a pro-rata layer whose clamped shares
   come out UNDER the request: drained as one layer, these seven tanks give up 1.82e-12 kg
   less than a full draw of the layer asks (2.00 ULP of it). Tidy shapes like {7, 18} come
   out exact, so a hand-picked fixture would pin nothing.

   The shortfall itself is luck, and the two checks marked WITNESS below say so rather than
   pretending to be behaviour. Same seven amounts in every order through addPart: 4436 of
   5040 drain EXACT, and nudging one tank's capacity by one ULP erases the event too. The
   checks that bite -- bit-exact on the reported kg, and on what the two layers together
   shed -- hold in all 5040 orders and under every +-1 ULP nudge. */
static void test_draw_bills_what_left_the_tanks() {
    printf("== A draw bills the kg that left the tanks, not the request (#531) ==\n");
    const double awk[7] = {848.00999999999999, 947.53999999999996, 505.31999999999999,
                           881.36000000000001, 647.63999999999999, 752.75,
                           542.23000000000002};
    const int H = (int)ResourceType::Hydrogen;

    /* One layer, asked for its last drop: a share clamps at a tank's own level, so the
       layer comes out a hair under the request. The report must be what left. */
    Ship s; s.v = new Vehicle;
    Part *eng = addPart(s, 0, 0, true);
    std::vector<Part *> layer;
    for(int i = 0; i < 7; i++) {
        Part *t = addPart(s, awk[i], awk[i]);
        link(s, eng, t);   // same fuel group as the engine, so ONE layer
        layer.push_back(t);
    }
    initShip(s);
    double before = 0.0;
    double was[7];
    for(int i = 0; i < 7; i++) { was[i] = layer[i]->resources.current[H]; before += was[i]; }
    const double amt = s.v->availableResourceMass(ResourceType::Hydrogen, eng);
    CHECK_REL(amt, before, 1e-9, "the engine sees every kg of its single layer");
    const Vehicle::FuelDraw d = s.v->consumeResourceMass(ResourceType::Hydrogen, amt, eng);
    CHECK_TRUE(d.ok, "a draw of exactly what the ship holds is not refused");
    /* Sum the drops TANK BY TANK. Measured difference, not (sum before) - (sum after):
       both totals are ~5125 kg, where one ULP is 9.1e-13 and the whole shortfall is
       1.8e-12, so the totals come out EXACTLY EQUAL and this check would pass with the
       bug in place -- measured both ways, the whole-layer remainder equals the request
       to the bit, while summing the drops tank by tank does not. */
    double drop = 0.0;
    for(int i = 0; i < 7; i++) { drop += was[i] - layer[i]->resources.current[H]; }
    CHECK_TRUE(d.drawn < amt,
               "WITNESS only: these seven still round short in this parts order (if it goes "
               "red the fixture stopped being a rounding witness -- the pin below is the one "
               "with teeth)");
    CHECK_REL(d.drawn, drop, 0.0, "the report is the kg that left, not the kg asked for");
    destroyShip(s);

    /* The other half of the fix: that shortfall belongs to the NEXT layer and is not
       dropped on the floor. Same awkward seven one hop out, one full tank at the
       engine. Ask for the seven plus 50: the near tank gives up MORE than 50, and the
       two drops add to exactly the ask. The exact sum holds because the near layer is a
       single tank, so its share is owed * have / have = owed. */
    Ship s2; s2.v = new Vehicle;
    Part *eng2 = addPart(s2, 0, 0, true);
    Part *near = addPart(s2, 100.0, 100.0);
    link(s2, eng2, near);                       // the engine's own group (nearest layer)
    std::vector<Part *> far;
    for(int i = 0; i < 7; i++) { far.push_back(addPart(s2, awk[i], awk[i])); }
    initShip(s2);
    for(Part *t : far) { s2.v->fuelLinks.push_back(Vehicle::FuelLink{t, eng2}); }
    double farBefore = 0.0;
    double farWas[7];
    for(int i = 0; i < 7; i++) { farWas[i] = far[i]->resources.current[H]; farBefore += farWas[i]; }
    const double ask = farBefore + 50.0;
    const Vehicle::FuelDraw e = s2.v->consumeResourceMass(ResourceType::Hydrogen, ask, eng2);
    CHECK_TRUE(e.ok, "the two layers together cover the ask");
    double farDrop = 0.0;
    for(int i = 0; i < 7; i++) { farDrop += farWas[i] - far[i]->resources.current[H]; }
    const double nearDrop = 100.0 - near->resources.current[H];
    CHECK_TRUE(nearDrop >= 50.0,
               "WITNESS only: the near layer covered at least its planned 50 kg (the far "
               "layer rounds short in THIS parts order -- see the note above the fixture)");
    CHECK_REL(farDrop + nearDrop, ask, 0.0, "the two layers shed exactly what was asked");
    destroyShip(s2);
}

static void test_fuel_link_dual_chain() {
    printf("== Fuel link: dual chains C->B->A, D->E->A (layer by layer) ==\n");
    Ship s; s.v = new Vehicle;
    Part *engA = addPart(s, 0, 0, true);
    Part *tankA = addPart(s, 100, 100);
    Part *tankB = addPart(s, 100, 100);
    Part *tankC = addPart(s, 100, 100);
    Part *tankD = addPart(s, 100, 100);
    Part *tankE = addPart(s, 100, 100);
    link(s, engA, tankA);
    initShip(s);   /* groups: engA+tankA=0, B=1, C=2, D=3, E=4 */

    /* Fuel links: C feeds B, B feeds A; D feeds E, E feeds A. */
    s.v->fuelLinks.push_back(Vehicle::FuelLink{tankC, tankB});
    s.v->fuelLinks.push_back(Vehicle::FuelLink{tankB, engA});
    s.v->fuelLinks.push_back(Vehicle::FuelLink{tankD, tankE});
    s.v->fuelLinks.push_back(Vehicle::FuelLink{tankE, engA});

    /* 50 kg off the {C,D} layer (both at dist 2): 25 each, nothing else. */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 50.0f, engA),
               "engine A draws 50 kg");
    CHECK_REL(tankC->resources.current[(int)ResourceType::Hydrogen], 75.0, 1e-5,
               "tankC drained 25 (pro-rata with D, furthest layer)");
    CHECK_REL(tankD->resources.current[(int)ResourceType::Hydrogen], 75.0, 1e-5,
               "tankD drained 25 (pro-rata with C)");
    CHECK_REL(tankB->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-6,
               "tankB untouched (its layer is next)");
    CHECK_REL(tankE->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-6,
               "tankE untouched (its layer is next)");
    CHECK_REL(tankA->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-6,
               "tankA untouched (own group, last layer)");

    /* 150 more: the {C,D} layer (150 left) drains fully -- 75 each, in
       step -- B, E and A untouched. */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 150.0f, engA),
               "engine A draws 150 kg");
    CHECK_REL(tankC->resources.current[(int)ResourceType::Hydrogen], 0.0, 1e-9,
               "tankC empty");
    CHECK_REL(tankD->resources.current[(int)ResourceType::Hydrogen], 0.0, 1e-9,
               "tankD empty (with C, not C first)");
    CHECK_REL(tankB->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-6,
               "tankB untouched (its layer is next)");
    CHECK_REL(tankE->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-6,
               "tankE untouched (its layer is next)");

    /* 100 more: the {B,E} layer (100 left): 50 each, A untouched. */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 100.0f, engA),
               "engine A draws 100 kg");
    CHECK_REL(tankB->resources.current[(int)ResourceType::Hydrogen], 50.0, 1e-5,
               "tankB drained 50 (pro-rata with E)");
    CHECK_REL(tankE->resources.current[(int)ResourceType::Hydrogen], 50.0, 1e-5,
               "tankE drained 50 (pro-rata with B)");
    CHECK_REL(tankA->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-6,
               "tankA untouched (last layer)");

    /* 50 more: {B,E} has 50+50 left -- 25 each, A still untouched. */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 50.0f, engA),
               "engine A draws 50 kg");
    CHECK_REL(tankB->resources.current[(int)ResourceType::Hydrogen], 25.0, 1e-5,
               "tankB drained 25 (pro-rata with E)");
    CHECK_REL(tankE->resources.current[(int)ResourceType::Hydrogen], 25.0, 1e-5,
               "tankE drained 25 (pro-rata with B)");
    CHECK_REL(tankA->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-6,
               "tankA untouched (all closer layers still have fuel)");

    /* 50 more: B and E drain to empty (25 each). */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 50.0f, engA),
               "engine A draws 50 kg");
    CHECK_REL(tankB->resources.current[(int)ResourceType::Hydrogen], 0.0, 1e-9,
               "tankB empty");
    CHECK_REL(tankE->resources.current[(int)ResourceType::Hydrogen], 0.0, 1e-9,
               "tankE empty (with B)");
    CHECK_REL(tankA->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-6,
               "tankA untouched (its layer is last)");

    /* 60 more: only the {A} layer has fuel: A drains 60. */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 60.0f, engA),
               "engine A draws 60 kg");
    CHECK_REL(tankA->resources.current[(int)ResourceType::Hydrogen], 40.0, 1e-5,
               "tankA drained 60 (own group, last)");
    destroyShip(s);
}

/* A flow above the total of ALL source groups (linked + own): refused,
   nothing drained. */
static void test_fuel_link_insufficient() {
    printf("== Fuel link: insufficient total across all groups ==\n");
    Ship s; s.v = new Vehicle;
    Part *engA = addPart(s, 0, 0, true);
    Part *tankA = addPart(s, 60, 60);
    Part *tankB = addPart(s, 60, 60);
    link(s, engA, tankA);
    initShip(s);   /* groups: engA+tankA=0, tankB=1 */

    s.v->fuelLinks.push_back(Vehicle::FuelLink{tankB, engA});

    /* Total = 60 (A) + 60 (B) = 120. Request 130: refused. */
    CHECK_TRUE(!s.v->consumeResourceMass(ResourceType::Hydrogen, 130.0f, engA),
               "flow above the total is refused");
    CHECK_REL(tankA->resources.current[(int)ResourceType::Hydrogen], 60.0, 1e-6,
               "tankA untouched");
    CHECK_REL(tankB->resources.current[(int)ResourceType::Hydrogen], 60.0, 1e-6,
               "tankB untouched");
    destroyShip(s);
}

/* This test's engine is a chemical one drawing H2 and LOX at equal rates, so
   a tick's burn is limited by its scarcest propellant. THE regression this
   pins: the old code drained
   each propellant in a separate drain-or-nothing call joined by `and`, so
   with H2 >= flow > LOX the H2 was drained (mass off the ship) and the LOX
   draw refused -- a leak, no thrust. Now the burn is sized from
   min(H2, LOX, flow) BEFORE draining, so the two drain in LOCKSTEP and the
   scarcest one limits the burn (thrust scales with the achieved flow).
   Driven through the real ApplyThrust via the public test accessor. */
static void test_applythrust_scarcest_limits_burn() {
    printf("== ApplyThrust: scarcest propellant limits the burn (no leak) ==\n");

    /* LOX is the limiting propellant: H2 100 kg, LOX 10 kg. Each of the
       engine's propellant rates is 1.0 kg/s (addPart), thruster_util 1.0, so
       step 50 -> desired 50 kg each -- above LOX (10) and below H2 (100):
       the leak scenario. */
    {
        Ship s; s.v = new Vehicle;
        Part *eng = addPart(s, 0, 0, /*engine=*/true);
        Part *tank = addPart(s, 100, 10);
        link(s, eng, tank);
        initShip(s);

        s.v->ApplyThrust_TESTONLY(50.0);

        CHECK_REL(tank->resources.current[(int)ResourceType::LOX], 0.0, 1e-9,
                   "LOX fully consumed (10 -> 0)");
        /* Lockstep: H2 drained exactly what LOX did (10), NOT the full flow
           (50). The old leaky code drained 50 of H2 and left LOX at 10. */
        CHECK_REL(tank->resources.current[(int)ResourceType::Hydrogen], 90.0, 1e-6,
                   "H2 drained 10 (lockstep with LOX), not the full 50 (the leak)");
        /* The engine fired at a partial thrust proportional to the 10/50 burn
           (full = 2*1.0*100 = 200 N; 200 * 10/50 = 40 N). */
        CHECK_REL(eng->armedThrust, 40.0, 1e-5, "partial thrust = 200 * (10/50)");
        destroyShip(s);
    }

    /* Mirror: H2 is the limiting propellant (H2 10, LOX 100). Same lockstep,
       the other way round. */
    {
        Ship s; s.v = new Vehicle;
        Part *eng = addPart(s, 0, 0, true);
        Part *tank = addPart(s, 10, 100);
        link(s, eng, tank);
        initShip(s);

        s.v->ApplyThrust_TESTONLY(50.0);

        CHECK_REL(tank->resources.current[(int)ResourceType::Hydrogen], 0.0, 1e-9,
                   "H2 fully consumed (10 -> 0)");
        CHECK_REL(tank->resources.current[(int)ResourceType::LOX], 90.0, 1e-6,
                   "LOX drained 10 (lockstep with H2), not the full 50");
        destroyShip(s);
    }

    /* Both plentiful (H2 100, LOX 100): the burn is the full flow (50), both
       drain 50, full thrust -- unchanged from before the fix. */
    {
        Ship s; s.v = new Vehicle;
        Part *eng = addPart(s, 0, 0, true);
        Part *tank = addPart(s, 100, 100);
        link(s, eng, tank);
        initShip(s);

        s.v->ApplyThrust_TESTONLY(50.0);

        CHECK_REL(tank->resources.current[(int)ResourceType::Hydrogen], 50.0, 1e-6,
                   "H2 drained the full flow (100 -> 50)");
        CHECK_REL(tank->resources.current[(int)ResourceType::LOX], 50.0, 1e-6,
                   "LOX drained the full flow (100 -> 50)");
        CHECK_REL(eng->armedThrust, 200.0, 1e-5, "full thrust (both plentiful)");
        destroyShip(s);
    }
}

/* #1554: a part's own thrust switch takes the engine out of the DRAIN, not just the force
   law. The bug this pins is the mirror of #371's leak: mass leaves the tanks and buys
   nothing, only here the hull is lighter and the player cannot see why. */
static void test_a_switched_off_engine_drains_nothing() {
    printf("== a switched-off or broken engine drains nothing (#1554) ==\n");
    Ship s; s.v = new Vehicle;
    Part *eng = addPart(s, 0, 0, true);
    Part *tank = addPart(s, 100, 100);
    link(s, eng, tank);
    initShip(s);

    eng->setFunc(kFuncThrust, false);
    s.v->ApplyThrust_TESTONLY(50.0);
    CHECK_REL(tank->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-9, "no H2 drawn");
    CHECK_REL(tank->resources.current[(int)ResourceType::LOX], 100.0, 1e-9, "no LOX drawn");
    CHECK_REL(eng->armedThrust, 0.0, 1e-9, "and nothing armed to push with");

    /* Health answers the same door whatever the switch says (#1553 is what will break it). */
    eng->health = 0;
    eng->setFunc(kFuncThrust, true);
    s.v->ApplyThrust_TESTONLY(50.0);
    CHECK_REL(tank->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-9,
              "a broken part draws nothing even switched on");
    CHECK_REL(eng->armedThrust, 0.0, 1e-9, "and arms nothing");

    eng->health = kPartHealthFull;
    s.v->ApplyThrust_TESTONLY(50.0);
    CHECK_REL(tank->resources.current[(int)ResourceType::Hydrogen], 50.0, 1e-6,
              "whole and on again: the full flow, as the test above this one reads it");
    CHECK_REL(eng->armedThrust, 200.0, 1e-5, "at its full rating");
    destroyShip(s);
}

/* #371: the two propellants live in SEPARATE tanks holding different amounts,
   so the scarce one would run out first. ApplyThrust sizes the whole burn by
   s = min over propellants of (avail / desired) BEFORE draining, so the tanks
   drain in lockstep and the scarce propellant caps the burn. The leak this
   pins: drain H2 first, fail the LOX draw, and the H2 is gone with
   armedThrust still 0 -- the ship lighter by propellant that bought no
   delta-v. Both scarcity orders, a crossfeed layer that reaches the plentiful
   tank first, and two engines sharing one pool in the same tick. */
static void test_applythrust_unbalanced_tanks() {
    printf("== ApplyThrust: separate propellant tanks, scarce one caps the burn ==\n");

    /* LOX is scarce: 10 kg against 100 kg of H2. */
    {
        Ship s; s.v = new Vehicle;
        Part *eng = addPart(s, 0, 0, true);
        Part *h2tank = addPart(s, 100, 0);
        Part *loxtank = addPart(s, 0, 10);
        link(s, eng, h2tank); link(s, h2tank, loxtank);
        initShip(s);
        s.v->dv_log_enabled = true;

        const double mass0 = s.v->getMass();
        CHECK_REL(mass0, 410.0, 1e-9, "3 dry parts (100 kg) + 100 H2 + 10 LOX");
        s.v->ApplyThrust_TESTONLY(50.0);   /* wants 50 kg of each propellant */

        CHECK_REL(loxtank->resources.current[(int)ResourceType::LOX], 0.0, 1e-9,
                   "LOX tank emptied (10 -> 0)");
        CHECK_REL(h2tank->resources.current[(int)ResourceType::Hydrogen], 90.0, 1e-6,
                   "H2 drained 10 in lockstep, not the full 50 (the leak)");
        CHECK_REL(eng->armedThrust, 40.0, 1e-5, "partial thrust = 200 * (10/50)");
        CHECK_REL(s.v->propSpent_, 20.0, 1e-6, "propSpent counts both propellants");
        CHECK_REL(mass0 - s.v->getMass(), 20.0, 1e-5,
                   "the ship shed exactly the propellant it booked");

        /* Next tick: LOX is gone, so s = 0 -- nothing may be drained (the
           remaining H2 is stranded, not quietly burned as if it had oxidizer).
           ApplyThrust never clears armedThrust (the tick loop's clearThrust
           does), so reset it to see the no-thrust outcome. */
        eng->armedThrust = 0.0f;
        s.v->ApplyThrust_TESTONLY(50.0);
        CHECK_REL(h2tank->resources.current[(int)ResourceType::Hydrogen], 90.0, 1e-6,
                   "no oxidizer: the next tick drains no H2 at all");
        CHECK_REL(s.v->propSpent_, 20.0, 1e-6, "and books no more propellant");
        CHECK_REL(eng->armedThrust, 0.0, 1e-9, "and arms no thrust");
        destroyShip(s);
    }

    /* Mirror: H2 is scarce (10 kg) against 100 kg of LOX. */
    {
        Ship s; s.v = new Vehicle;
        Part *eng = addPart(s, 0, 0, true);
        Part *h2tank = addPart(s, 10, 0);
        Part *loxtank = addPart(s, 0, 100);
        link(s, eng, h2tank); link(s, h2tank, loxtank);
        initShip(s);
        s.v->dv_log_enabled = true;

        const double mass0 = s.v->getMass();
        CHECK_REL(mass0, 410.0, 1e-9, "3 dry parts (100 kg) + 10 H2 + 100 LOX");
        s.v->ApplyThrust_TESTONLY(50.0);

        CHECK_REL(h2tank->resources.current[(int)ResourceType::Hydrogen], 0.0, 1e-9,
                   "H2 tank emptied (10 -> 0)");
        CHECK_REL(loxtank->resources.current[(int)ResourceType::LOX], 90.0, 1e-6,
                   "LOX drained 10 in lockstep, not the full 50");
        CHECK_REL(eng->armedThrust, 40.0, 1e-5, "partial thrust = 200 * (10/50)");
        CHECK_REL(s.v->propSpent_, 20.0, 1e-6, "propSpent counts both propellants");
        CHECK_REL(mass0 - s.v->getMass(), 20.0, 1e-5,
                   "the ship shed exactly the propellant it booked");
        destroyShip(s);
    }

    /* Crossfeed: the PLENTIFUL H2 sits one layer FURTHER out (a fuel link), so
       the layer-by-layer drain would reach it before the scarce near LOX. An
       unscaled drain would take the full 50 kg of H2 and then fail on LOX. */
    {
        Ship s; s.v = new Vehicle;
        Part *eng = addPart(s, 0, 0, true);
        Part *loxtank = addPart(s, 0, 10);   /* engine's own group: layer 0 */
        Part *h2tank = addPart(s, 100, 0);   /* own group, linked: layer 1 */
        link(s, eng, loxtank);               /* h2tank is NOT in the part tree */
        initShip(s);
        s.v->fuelLinks.push_back(Vehicle::FuelLink{h2tank, loxtank});
        s.v->dv_log_enabled = true;

        const double mass0 = s.v->getMass();
        CHECK_REL(mass0, 410.0, 1e-9, "3 dry parts (100 kg) + 100 H2 + 10 LOX");
        s.v->ApplyThrust_TESTONLY(50.0);

        CHECK_REL(h2tank->resources.current[(int)ResourceType::Hydrogen], 90.0, 1e-6,
                   "far H2 layer drained 10 (not the full 50)");
        CHECK_REL(loxtank->resources.current[(int)ResourceType::LOX], 0.0, 1e-9,
                   "near LOX layer drained 10 to empty");
        CHECK_REL(eng->armedThrust, 40.0, 1e-5, "partial thrust = 200 * (10/50)");
        CHECK_REL(s.v->propSpent_, 20.0, 1e-6, "propSpent counts both propellants");
        CHECK_REL(mass0 - s.v->getMass(), 20.0, 1e-5,
                   "the ship shed exactly the propellant it booked");
        destroyShip(s);
    }

    /* Two engines draw the same tank set in ONE tick. Each engine re-sizes
       from the live tanks, so the second sees LOX at 0 and stands down: the
       H2 is drained once, not once per engine, and no thrust is armed off an
       empty pool. */
    {
        Ship s; s.v = new Vehicle;
        Part *tank = addPart(s, 100, 10);
        Part *eng1 = addPart(s, 0, 0, true);
        Part *eng2 = addPart(s, 0, 0, true);
        link(s, tank, eng1); link(s, tank, eng2);
        initShip(s);
        s.v->dv_log_enabled = true;

        const double mass0 = s.v->getMass();
        s.v->ApplyThrust_TESTONLY(50.0);

        CHECK_REL(tank->resources.current[(int)ResourceType::Hydrogen], 90.0, 1e-6,
                   "shared H2 drained once (10), not once per engine");
        CHECK_REL(tank->resources.current[(int)ResourceType::LOX], 0.0, 1e-9,
                   "shared LOX emptied by the first engine");
        CHECK_REL(eng1->armedThrust, 40.0, 1e-5, "first engine: partial thrust");
        CHECK_REL(eng2->armedThrust, 0.0, 1e-9, "second engine: empty pool, no thrust");
        CHECK_REL(s.v->propSpent_, 20.0, 1e-6, "the shared draw is booked once");
        CHECK_REL(mass0 - s.v->getMass(), 20.0, 1e-5,
                   "and shed exactly that");
        destroyShip(s);
    }
}

/* The figures a player plans a burn with must not be narrower than the store
   they are built from (#382). A float sum of a 200 t ship has ULP 0.0156 kg, so
   a gram of propellant vanishes from getMass() -- and from the delta-v that
   mass feeds -- even though the tank holds it exactly. */
static void test_mass_figure_sees_a_sub_float_ulp_draw() {
    printf("== getMass/getDeltaV: precision the store can hold, the figure can too ==\n");
    Ship s; s.v = new Vehicle;
    Part *eng = addPart(s, 0, 0, true);
    Part *tank = addPart(s, 100000, 100000);   /* 200 t of propellant */
    link(s, eng, tank);
    initShip(s);

    const double mass0 = s.v->getMass();
    const double dv0 = s.v->getDeltaV();
    CHECK_REL(mass0, 200200.0, 1e-9, "2 dry parts (100 kg) + 200 t of propellant");

    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 0.001, eng),
               "a 1 g draw fits");
    CHECK_REL(mass0 - s.v->getMass(), 0.001, 1e-6,
               "the mass figure moves by the gram, not by nothing");
    CHECK_TRUE(dv0 - s.v->getDeltaV() > 0.0,
               "delta-v moves too: the propellant inside the log is not quantized");
    destroyShip(s);

    /* The same draw against a 1 kg tank, where the stored value is nowhere near
       its double ULP, so the check can see the REQUEST's width: 0.001f is
       0.0010000000475 kg, which a 200 t tank hides under 3 ULP of its own. */
    Ship s2; s2.v = new Vehicle;
    Part *eng2 = addPart(s2, 0, 0, true);
    Part *small = addPart(s2, 1, 1);
    link(s2, eng2, small);
    initShip(s2);
    CHECK_TRUE(s2.v->consumeResourceMass(ResourceType::Hydrogen, 0.001, eng2),
               "the same 1 g draw fits");
    CHECK_REL(small->resources.current[(int)ResourceType::Hydrogen], 0.999, 1e-13,
               "and it is a double draw, not a float-rounded one");
    destroyShip(s2);
}

/* The last dribble of a burn. ApplyThrust sizes the burn with
   s = min(avail / desired) and then RECOMPUTES the draw as desired * s, which is
   not the same number as avail: 25 * (7/25) = 7.000000000000000888. The draw is
   refused unless the pool covers it, so that ULP used to fail the draw and trip
   assert(drained && "s must cover every draw") -- on the last tick of an
   ordinary burn. */
static void test_applythrust_last_dribble_fits() {
    printf("== ApplyThrust: the sized draw must not overshoot the tank ==\n");
    Ship s; s.v = new Vehicle;
    Part *eng = addPart(s, 0, 0, true);
    Part *tank = addPart(s, 7, 7);   /* 7 kg of each, against a 25 kg request */
    link(s, eng, tank);
    initShip(s);

    s.v->ApplyThrust_TESTONLY(25.0);
    CHECK_REL(tank->resources.current[(int)ResourceType::Hydrogen], 0.0, 1e-9,
               "the H2 dribble burns instead of being refused");
    CHECK_REL(tank->resources.current[(int)ResourceType::LOX], 0.0, 1e-9,
               "and so does the LOX one");
    CHECK_TRUE(eng->armedThrust > 0.0, "the engine still fires on the remainder");
    destroyShip(s);
}

/* Force overlay (F4, gameui.cpp drawForceOverlay): Vehicle::lastForceVecs
   carries the force sites the LAST recorded substep actually applied to the
   hull. Pins:
     * recording happens ONLY while recordForceVecs is set -- the sim hot
       path pays nothing while the overlay is off, yet the forces still land;
     * a no-command substep EMITS nothing (the per-substep clear itself is
       owned by the tick.cpp substep loop and emulated here);
     * the recorded vectors are the applied forces: the thrust entries sum
       to lastThrustForce, and the single pod's entry equals lastRcsAch.
   One engine + one six-bell RCS pod (authored axis pairs), both parked at the
   origin: engine thrust +Z, rcsDir +Z allocated onto the
   -Z bell (the ship is pushed opposite the bell). */
static void test_force_overlay_recording() {
    printf("== Force overlay: lastForceVecs records the substep's applied forces ==\n");
    Ship s; s.v = new Vehicle;
    Part *eng = addPart(s, 100, 100, /*engine=*/true);
    Part *pod = addPart(s, 0, 0, false, false, /*rcsThrust=*/60.0, /*hyd=*/10.0);
    link(s, eng, pod);
    initShip(s);
    /* Park the ship 1 km out: partPos is then 1000-ish while partPos - com
       stays ~0, so the pos pins below cannot be satisfied by an absolute
       partPos regression. */
    s.v->placeShip(glm::dvec3(0.0, 0.0, 1000.0), glm::dmat3(1.0));

    s.v->ApplyThrust_TESTONLY(50.0);            // tanks plentiful -> full 200 N
    CHECK_REL(eng->armedThrust, 200.0, 1e-5, "engine armed at full thrust");
    s.v->clearRcs();                            // the tick's own between-substeps clear
    s.v->Command(ShipCmd(RcsNose, +1.0f), true);   // the pod allocates 60 N along +Z
    s.v->recordForceVecs = true;
    s.v->applyControlForces(1.0 / 60.0);

    int nThrust = 0, nRcs = 0;
    glm::dvec3 thrustSum(0.0), rcsSum(0.0);
    for(const Vehicle::ForceVec &fv : s.v->lastForceVecs) {
        CHECK_TRUE(fv.kind == Vehicle::kForceThrust || fv.kind == Vehicle::kForceRcs,
                   "every recorded entry carries a known kind");
        if(fv.kind == Vehicle::kForceThrust) {
            nThrust++; thrustSum += fv.vec;
            CHECK_TRUE(glm::length(fv.pos - (s.v->partPos(eng) - s.v->comPos())) < 1e-9,
                       "thrust arrow pos is the Bullet arm (partPos rel COM)");
        } else {
            nRcs++; rcsSum += fv.vec;
            CHECK_TRUE(glm::length(fv.pos - (s.v->partPos(pod) - s.v->comPos())) < 1e-9,
                       "rcs arrow pos is the Bullet arm (partPos rel COM)");
        }
    }
    CHECK_TRUE(nThrust == 1, "one engine -> one thrust arrow");
    CHECK_TRUE(nRcs == 1, "one firing pod -> one rcs arrow (per pod, not per bell)");
    CHECK_TRUE(glm::length(thrustSum - s.v->lastThrustForce) < 1e-9,
               "thrust entries sum to the force Bullet got");
    CHECK_TRUE(glm::length(rcsSum - s.v->lastRcsAch) < 1e-9,
               "rcs entries sum to the achieved RCS force");
    CHECK_REL(glm::length(rcsSum), 60.0, 1e-5, "the pod delivered the demanded 60 N");

    /* A no-command substep emits no entries -- with the REAL per-substep
       boundary (the same beginForceRecordSubstep the tick.cpp loop calls),
       that is what keeps the overlay from drawing last substep's arrows. */
    s.v->clearThrust();
    s.v->clearRcs();
    s.v->beginForceRecordSubstep();
    s.v->applyControlForces(1.0 / 60.0);
    CHECK_TRUE(s.v->lastForceVecs.empty(),
               "no-command substep -> no zero-force entries");

    /* Boundary ownership: the appliers APPEND; only the boundary resets.
       Two applier calls without a boundary accumulate (tick.cpp would have
       cleared between them); with one, the list is a single substep's. */
    s.v->beginForceRecordSubstep();
    s.v->ApplyThrust_TESTONLY(50.0);
    s.v->clearRcs();
    s.v->Command(ShipCmd(RcsNose, +1.0f), true);
    s.v->applyControlForces(1.0 / 60.0);
    CHECK_TRUE(s.v->lastForceVecs.size() == 2, "boundary -> one substep's worth");
    s.v->applyControlForces(1.0 / 60.0);
    CHECK_TRUE(s.v->lastForceVecs.size() == 4,
               "no boundary -> the appliers append (the boundary owns freshness)");

    /* Overlay off: forces are still applied, nothing is recorded. (While
       OFF the boundary leaves the list alone -- the drawer never reads it,
       gated on Game::show_force_overlay. Clear so the pin below means "the
       unrecorded substep ADDED nothing", not "was empty before".) */
    s.v->recordForceVecs = false;
    s.v->lastForceVecs.clear();
    s.v->ApplyThrust_TESTONLY(50.0);
    s.v->clearRcs();
    s.v->Command(ShipCmd(RcsRight, +1.0f), true);
    s.v->applyControlForces(1.0 / 60.0);
    CHECK_TRUE(s.v->lastForceVecs.empty(), "recording off -> nothing captured");
    CHECK_REL(glm::length(s.v->lastThrustForce), 200.0, 1e-9,
               "the engine still fired (200 N) while unrecorded");
    CHECK_REL(glm::length(s.v->lastRcsAch), 60.0, 1e-5,
               "the pod still fired (60 N) while unrecorded");
    destroyShip(s);
}

/* Staged delta-v on a LIVE hull (#948). staging.cpp's own suite proves the burn
   model; this proves the part that only exists for a flying ship: the snapshot of
   parts/parents/labels/fuel-links, the seed that says what the tanks hold RIGHT
   NOW, and the cache that decides when an answer is stale. A hull in flight
   differs from an authored build in ways the model had never seen -- partly burnt
   tanks, and hardware that has already left. */
static void test_staged_plan_tracks_a_live_hull() {
    printf("== Staged plan on a live hull: seeded from what it carries now (#948) ==\n");
    Ship s; s.v = new Vehicle;
    /* Up top (label 1): an engine and its own small tank. Below a decoupler
       (label 2): a bigger tank and a second engine. The decoupler's fuel wall
       splits the tanks into two groups, like a real two-stager. Five parts at
       100 kg dry = 500, plus 100 kg and 200 kg of propellant = 800 wet. */
    Part *engUp = addPart(s, 0, 0, true);
    Part *tankUp = addPart(s, 50, 50);
    Part *dec = addPart(s, 0, 0, false, false, 0.0, 0.0, 2, true);
    Part *tankLo = addPart(s, 100, 100, false, false, 0.0, 0.0, 2);
    Part *engLo = addPart(s, 0, 0, true, false, 0.0, 0.0, 2);
    link(s, engUp, tankUp);
    link(s, tankUp, dec);
    link(s, dec, tankLo);
    link(s, tankLo, engLo);
    initShip(s);

    TerrainBody *pad = new TerrainBody;
    pad->name = "pad";
    pad->g = 10.0;
    s.v->m_parent = pad;

    const std::vector<StageRow> &rows = s.v->stagedRows();
    CHECK_TRUE(rows.size() == 2, "one row per staging label");
    if(rows.size() == 2) {
        CHECK_TRUE(rows[0].stage == 2 && rows[1].stage == 1, "the walk runs top label down");
        /* The seeding invariant: the plan's first mass is the hull's mass, contents
           and all -- not the def-derived figure an authored build would use. */
        CHECK_REL(rows[0].massStart, s.v->getMass(), 1e-9, "the plan starts at the live mass");
        CHECK_REL(rows[0].massEnd, 600.0, 1e-9, "the booster period ends when ITS tanks run dry");
        CHECK_REL(rows[0].deltaV, 100.0 * std::log(800.0 / 600.0), 1e-9,
                   "booster dv = ve ln(m0/m1) at the live mass");
        CHECK_TRUE(rows[0].engines == 1 && rows[0].drops, "label 2: one engine, and it separates");
        CHECK_REL(rows[1].massStart, 300.0, 1e-9, "the upper period starts after the drop is gone");
        CHECK_REL(rows[1].deltaV, 100.0 * std::log(300.0 / 200.0), 1e-9, "upper dv, same model");
    }
    CHECK_REL(s.v->stagedDeltaV(), 100.0 * std::log(800.0 / 600.0) + 100.0 * std::log(300.0 / 200.0),
               1e-9, "the readout is the sum of the rows");

    /* Burn 40 kg out of the lower group: 13% of the fuel, well past the refresh
       band, so the next read re-prices from the tanks as they now stand. */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 40.0f, engLo),
               "the lower engine draws 40 kg");
    CHECK_REL(s.v->getMass(), 760.0, 1e-9, "the hull is 40 kg lighter");
    const std::vector<StageRow> &burnt = s.v->stagedRows();
    CHECK_REL(burnt[0].massStart, 760.0, 1e-9, "the plan is re-anchored on the lighter hull");
    CHECK_REL(s.v->stagedDeltaV(), 100.0 * std::log(760.0 / 600.0) + 100.0 * std::log(300.0 / 200.0),
               1e-9, "burnt propellant leaves the plan");

    /* A dribble inside the band keeps the cached answer. That is what the band is
       for, so pin it: an exact-equality here means the vector was not recomputed. */
    const double held = s.v->stagedDeltaV();
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 0.5f, engLo), "draw 0.5 kg");
    CHECK_REL(s.v->getMass(), 759.5, 1e-9, "the hull is 0.5 kg lighter");
    CHECK_REL(s.v->stagedDeltaV(), held, 0.0, "a sub-band dribble keeps the cached plan");

    /* The separation: the dropped parts leave the hull, so the plan must re-key.
       An early version of the cache kept a snapshot that still contained them and
       asserted its own mass against a hull that had lost 460 kg. */
    for(Part *gone : {dec, tankLo, engLo}) {
        s.v->parts.erase(std::find(s.v->parts.begin(), s.v->parts.end(), gone));
        delete gone;
    }
    CHECK_REL(s.v->getMass(), 300.0, 1e-9, "the lower half is off the hull");
    const std::vector<StageRow> &after = s.v->stagedRows();
    CHECK_TRUE(after.size() == 1, "one label left, one row");
    CHECK_REL(after.front().massStart, s.v->getMass(), 1e-9, "re-keyed: the plan starts at the live mass");
    CHECK_REL(s.v->stagedDeltaV(), 100.0 * std::log(300.0 / 200.0), 1e-9,
               "and it bills only what the survivor can still reach");

    delete pad;
    destroyShip(s);
}

/* #966: HOW OFTEN the plan is walked, not just what it says. The gate in
   Vehicle::stagedRows() is what keeps a flight at ~755 staging walks instead of one per
   frame (~42,000 -- 250k allocations, which is what #963 just spent five pushes removing).
   Its effect is invisible in the rows: widen the band, add a per-frame invalidation, and
   every number still looks right. So this pins the count itself, on the branch that
   decides it.
   The same hull as the case above, asked the way flight asks it: Vessel Info reads it
   every frame, so 600 asks with nothing changed is a 10 s coast at 60 Hz. */
static void test_staged_plan_rebuild_gate() {
    printf("== Staged plan: the rebuild count, not just the rows (#966) ==\n");
    Ship s; s.v = new Vehicle;
    Part *engUp = addPart(s, 0, 0, true);
    Part *tankUp = addPart(s, 50, 50);
    Part *dec = addPart(s, 0, 0, false, false, 0.0, 0.0, 2, true);
    Part *tankLo = addPart(s, 100, 100, false, false, 0.0, 0.0, 2);
    Part *engLo = addPart(s, 0, 0, true, false, 0.0, 0.0, 2);
    link(s, engUp, tankUp);
    link(s, tankUp, dec);
    link(s, dec, tankLo);
    link(s, tankLo, engLo);
    initShip(s);
    (void)tankUp;
    TerrainBody *pad = new TerrainBody;
    pad->name = "pad";
    pad->g = 10.0;
    s.v->m_parent = pad;

    CHECK_TRUE(s.v->stagedRebuildCount() == 0, "nobody asked, nothing walked");
    s.v->stagedRows();
    CHECK_TRUE(s.v->stagedRebuildCount() == 1, "the first ask walks the plan once");
    for(int i = 0; i < 600; i++) { s.v->stagedRows(); }
    CHECK_TRUE(s.v->stagedRebuildCount() == 1,
               "600 asks with nothing changed cost no walk at all");

    /* Inside the band: 0.5 kg of a 300 kg load is 0.17%, under kStagedRefreshFrac, so
       the cached rows stand. This is deliberately tight -- it is the same dribble the
       case above pins on its VALUES, now pinned on the CACHE. */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 0.5f, engLo), "draw 0.5 kg");
    s.v->stagedRows();
    CHECK_TRUE(s.v->stagedRebuildCount() == 1, "a sub-band dribble keeps the cached plan");

    /* Past the band: a real burn. 40 kg is 13% of the load. */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 40.0f, engLo), "draw 40 kg");
    s.v->stagedRows();
    CHECK_TRUE(s.v->stagedRebuildCount() == 2, "a burn past the band re-prices once");

    /* The two scalars the gate reads that no structure test would catch: pad g feeds the
       rows' TWR, exhaust_scale feeds their thrust. Both are outside the snapshot, so
       they need their own term -- and their own pin. */
    pad->g = 5.0;
    s.v->stagedRows();
    CHECK_TRUE(s.v->stagedRebuildCount() == 3, "a new body's g re-prices the plan");
    s.v->exhaust_scale = 0.5;
    s.v->stagedRows();
    CHECK_TRUE(s.v->stagedRebuildCount() == 4, "--exhaust-scale mid-flight re-prices the plan");

    /* Structure: a stage label moved, which is the identity half of the gate rather
       than the totals half. */
    tankLo->stage = 3;
    s.v->stagedRows();
    CHECK_TRUE(s.v->stagedRebuildCount() == 5, "a relabelled part re-keys the plan");

    /* And the re-key itself is one walk, not one per ask: the next call reads the
       snapshot it just took, so the count stands still. */
    s.v->stagedRows();
    CHECK_TRUE(s.v->stagedRebuildCount() == 5, "a plain re-ask after a re-key does not walk twice");

    printf("   asked 606 times, walked 5\n");
    delete pad;
    destroyShip(s);
}

/* #384: the TWR ratios on figures the caller already walked. Mass, produced thrust and
   available thrust are each a pass over the whole hull, and Vessel Info prints all three
   plus the ratios a line apart, so it hands them down instead of asking again. These
   overloads are NOT a cache -- the window takes fresh figures every frame -- so what has
   to hold is the pairing, not a stored value:
     * the two routes agree on the same frame;
     * the mass argument IS the denominator (a fresh hull walk would ignore it);
     * max TWR still divides by the DRY mass, which is the one ratio where the passed
       mass gets reduced rather than used as-is.
   The unit test cannot reach the window itself, so it pins the contract the window relies
   on and the stale-figure hazard that comes with it. */
static void test_twr_ratios_take_the_walked_figs() {
    printf("== TWR ratios: same answer from figures handed down (#384) ==\n");
    Ship s; s.v = new Vehicle;
    Part *eng = addPart(s, 0, 0, /*engine=*/true);
    Part *tank = addPart(s, 100, 100);
    link(s, eng, tank);
    initShip(s);

    TerrainBody *pad = new TerrainBody;
    pad->name = "pad";
    pad->g = 10.0;
    s.v->m_parent = pad;

    const double mass = s.v->getMass();
    const double thrust = s.v->producedThrust();
    const double avail = s.v->availableThrust();
    CHECK_TRUE(mass > 0.0 && thrust > 0.0 && avail > 0.0, "the hull can thrust");

    CHECK_REL(s.v->getTWR(thrust, mass), s.v->getTWR(), 1e-12,
              "current TWR is the same ratio either route");
    CHECK_REL(s.v->getFullThrustTWR(avail, mass), s.v->getFullThrustTWR(), 1e-12,
              "full-thrust TWR is the same ratio either route");
    CHECK_REL(s.v->getMaxTWR(avail, mass), s.v->getMaxTWR(), 1e-12,
              "max TWR is the same ratio either route");

    /* The passed mass is the denominator, not a hint: doubling it halves the ratio.
       If the overload ever went back to walking the hull itself, this goes red. */
    CHECK_REL(s.v->getTWR(thrust, mass * 2.0), s.v->getTWR(thrust, mass) * 0.5, 1e-12,
              "the mass argument is what the ratio divides by");
    CHECK_REL(s.v->getFullThrustTWR(avail, mass * 2.0), s.v->getFullThrustTWR(avail, mass) * 0.5,
              1e-12, "same for the full-thrust row");

    /* Max TWR burns the propellant away first: the denominator is the caller's mass
       MINUS the rocket propellant aboard (100 hydrogen + 100 oxidizer here). */
    CHECK_REL(s.v->getMaxTWR(avail, mass), avail / ((mass - 200.0) * pad->g), 1e-12,
              "max TWR sits at the dry mass of the caller's figure");
    CHECK_TRUE(s.v->getMaxTWR(avail, mass) >= s.v->getFullThrustTWR(avail, mass),
               "max TWR is never below the as-flown ratio");

    /* And the hazard the doc warns about: figures from an earlier frame read as this
       frame's. A 40 kg draw lifts the true ratio; the stale mass does not follow it. */
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 40.0f, eng), "draw 40 kg");
    CHECK_TRUE(s.v->getTWR() > s.v->getTWR(thrust, mass),
               "a stale mass reads a lower TWR than the hull now has");

    delete pad;
    destroyShip(s);
}

/* #965: the live drain and the staging preview walk the fuel graph with ONE function now
   (src/fuelgraph.h), so "do the two copies agree" is no longer a question a test can ask.
   What still needs pinning is the SHAPE that function promises both callers: layers
   furthest-first, each layer in ascending group id (#533 -- a layer's tanks are summed in
   iteration order), the engine's own group last, every reachable group exactly once.
   The dual-chain and star fixtures above pin what a drain DOES with those layers; this
   pins what the layers ARE, so a rewrite that keeps the behavior but reorders a layer
   shows up here rather than in an ulp of fuel somewhere. */
static void test_drain_layers_shape() {
    printf("== Drain layers: the CSR shape both callers share (#965) ==\n");
    {   /* C->B->A, D->E->A. Groups as buildFuelGroups numbers them: A(engA+tankA)=0,
           B=1, C=2, D=3, E=4. Hop distances from A: B and E at 1, C and D at 2. */
        Ship s; s.v = new Vehicle;
        Part *engA = addPart(s, 0, 0, true);
        Part *tankA = addPart(s, 100, 100);
        Part *tankB = addPart(s, 100, 100);
        Part *tankC = addPart(s, 100, 100);
        Part *tankD = addPart(s, 100, 100);
        Part *tankE = addPart(s, 100, 100);
        link(s, engA, tankA);
        initShip(s);
        s.v->fuelLinks.push_back(Vehicle::FuelLink{tankC, tankB});
        s.v->fuelLinks.push_back(Vehicle::FuelLink{tankB, engA});
        s.v->fuelLinks.push_back(Vehicle::FuelLink{tankD, tankE});
        s.v->fuelLinks.push_back(Vehicle::FuelLink{tankE, engA});

        const int wantOf[] = {2, 3, 1, 4, 0};     /* C,D | B,E | A */
        const int wantStart[] = {0, 2, 4, 5};
        const FuelLayers &L = s.v->fuelDrainLayers(engA);
        /* layerStart carries one boundary per layer plus the end, like every other
           CSR here: 3 layers -> 4 boundaries. */
        CHECK_TRUE(L.layerStart.size() == 4, "three layers: two hops out to the engine");
        if(L.layerStart.size() == 4) {
            for(int i = 0; i < 4; i++) {
                CHECK_TRUE(L.layerStart[(size_t)i] == wantStart[i], "layer boundaries");
            }
            CHECK_TRUE((int)L.groupOf.size() == 5, "every reachable group once");
            for(size_t k = 0; k < L.groupOf.size() && k < 5; k++) {
                CHECK_TRUE(L.groupOf[k] == wantOf[k],
                           "furthest layer first, ascending group id within a layer");
            }
        }
        /* The pool an engine drinks from is its own group seen from the parts side. The
           shape above already pins that group drains last (groupOf[4] == 0); this pins
           who is IN it. Read off Part::fuelGroup rather than through an accessor --
           #975 deleted Vehicle::fuelPool, which no src/ caller used and which scanned
           every part per engine, the pattern #974 wants gone. */
        int ownTanks = 0;
        for(size_t i = 0; i < s.v->parts.size(); i++) {
            Part *p = s.v->parts[i];
            if(p->isTank() && p->fuelGroup == engA->fuelGroup) { ownTanks++; }
        }
        CHECK_TRUE(ownTanks == 1, "the engine's group holds one tank");
        destroyShip(s);
    }
    {   /* A star: two arms one hop out, both feeding the root by FUEL LINK (the arms
           are separate trees, exactly as they are on a shipped asparagus hull -- tree
           links would put them in the root's own group). One outer layer holding both
           arms together, which is what makes an asparagus ship drain evenly, then the
           root. */
        Ship s; s.v = new Vehicle;
        Part *engR = addPart(s, 0, 0, true);
        Part *root = addPart(s, 100, 100);
        Part *arm1 = addPart(s, 100, 100);
        Part *arm2 = addPart(s, 100, 100);
        link(s, engR, root);
        initShip(s);   /* tree groups: 0 (engR+root), 1 (arm1), 2 (arm2) */
        /* Deliberately the wrong way round: the links arrive furthest-arm-first, so the
           BFS visits 2 before 1. A layer listed in visit order would read {2,1}; the
           promise is ascending group id, which is what the layer's fuel sum adds up in
           (#533). #963 measured that visit order changed no shipped hull's numbers, so
           this is the pin that keeps the insurance paid for. */
        s.v->fuelLinks.push_back(Vehicle::FuelLink{arm2, engR});
        s.v->fuelLinks.push_back(Vehicle::FuelLink{arm1, engR});

        const FuelLayers &L = s.v->fuelDrainLayers(engR);
        CHECK_TRUE(L.layerStart.size() == 3, "two layers: the arms, then the root");
        CHECK_TRUE(L.groupOf.size() == 3, "three groups reachable");
        if(L.layerStart.size() == 3 && L.groupOf.size() == 3) {
            CHECK_TRUE(L.layerStart[0] == 0 && L.layerStart[1] == 2 && L.layerStart[2] == 3,
                       "the outer layer holds both arms");
            CHECK_TRUE(L.groupOf[0] == 1 && L.groupOf[1] == 2, "arms ascend together");
            CHECK_TRUE(L.groupOf[2] == 0, "the engine's own group drains last");
        }
        destroyShip(s);
    }
}

/* "How much can this engine draw" is answered in two places -- the drain-or-nothing gate
   inside consumeResourceMass, and availableResourceMass for the readouts and the thrust
   sizing -- and a tank whose contents went NEGATIVE tells them apart. A negative tank is
   reachable: sub-ULP draws (#382) and a hand-edited or corrupt save can leave one, and
   #384 fused the gate's sums into the drain loop, so the gate now owns its own copy of
   the rule. Both sums net a negative tank rather than clamp it; only the DRAIN skips it,
   because a share of a debt is not a thing. Nothing else in this file has a negative
   tank, so without this case a rewrite that clamped one of the two sums would move a
   Vessel Info row against a refusal, and the suite would stay green. */
static void test_negative_tank_nets_in_both_sums() {
    printf("== A negative tank: gate and readout net it the same way ==\n");
    Ship s; s.v = new Vehicle;
    Part *eng  = addPart(s, 0, 0, /*engine=*/true);
    Part *good = addPart(s, 100, 0);
    Part *owed = addPart(s, 100, 0);
    link(s, eng, good);
    link(s, good, owed);
    initShip(s);
    owed->resources.current[(int)ResourceType::Hydrogen] = -40.0;

    CHECK_REL(s.v->availableResourceMass(ResourceType::Hydrogen, eng), 60.0, 1e-12,
              "the readout nets the negative tank rather than clamping it");

    /* Same figure the gate compares, so 80 kg is refused even though the positive tank
       alone could cover it -- and a refusal moves nothing. */
    Vehicle::FuelDraw tooBig = s.v->consumeResourceMass(ResourceType::Hydrogen, 80.0, eng);
    CHECK_TRUE(!tooBig.ok, "the gate nets too: 80 kg is refused at a net 60 kg");
    CHECK_TRUE(tooBig.drawn == 0.0, "a refused draw moves nothing");
    CHECK_REL(good->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-12,
              "the positive tank is untouched by the refusal");

    /* A legal draw takes it all from the positive tank: the layer total counts only
       positives, so the negative one never receives a share and never digs deeper. */
    Vehicle::FuelDraw draw = s.v->consumeResourceMass(ResourceType::Hydrogen, 50.0, eng);
    CHECK_TRUE(draw.ok, "50 kg fits inside a net 60 kg");
    CHECK_REL(draw.drawn, 50.0, 1e-12, "and all 50 kg arrived");
    CHECK_REL(good->resources.current[(int)ResourceType::Hydrogen], 50.0, 1e-12,
              "the positive tank paid the whole share");
    CHECK_TRUE(owed->resources.current[(int)ResourceType::Hydrogen] == -40.0,
               "the negative tank is skipped, not drained further");
    CHECK_REL(s.v->availableResourceMass(ResourceType::Hydrogen, eng), 10.0, 1e-12,
              "and the readout nets the same way afterwards");
    destroyShip(s);
}

/* #974: the drain loops reach a group's tanks through memberStart_/memberOf_ instead of
   filtering every part of the hull once per reachable group. That shortcut is only safe if
   the table says exactly what a scan says -- same members, same parts order (the fp sums
   are the order), and rebuilt by every renumbering. A stale row drains a tank that left
   with a stage, or skips one that just joined, and the totals stay plausible either way, so
   this pins it directly: table vs scan, before, after a draw, and across a renumbering that
   both moves a tank past a fuel wall and adds a new one. */
static void test_group_tank_table_matches_a_scan() {
    printf("== Group -> tanks table: the drain's shortcut (#974) ==\n");
    Ship s; s.v = new Vehicle;
    Part *engA = addPart(s, 0, 0, true);        // 0: root, not a tank
    Part *tA   = addPart(s, 100, 0);            // 1
    Part *tA2  = addPart(s, 20, 0);             // 2
    Part *wall = addPart(s, 50, 0, false, true);// 3: a wall that is ALSO a tank
    Part *tB   = addPart(s, 70, 0);             // 4: behind the wall
    Part *pod  = addPart(s, 0, 0);              // 5: in the group, not a tank
    Part *tC   = addPart(s, 30, 0);             // 6: behind the wall too
    link(s, engA, tA);
    link(s, tA, tA2);
    link(s, engA, wall);
    link(s, wall, tB);
    link(s, tB, tC);
    link(s, engA, pod);
    initShip(s);

    /* Table vs scan, for every group and for the total. A lambda because the same
       question is asked at three numberings, and each ask names the one it describes.
       The check itself is in tfueltable.h so the merge and the split can ask it too. */
    auto tableMatchesScan = [&](const char *when) { checkFuelTableMatchesScan(s.v, when); };
    tableMatchesScan("the first numbering");
    CHECK_TRUE(wall->isTank() && wall->fuelGroup < 0,
               "the wall is a tank with no group, so it is in no list");

    /* What the walk means: the engine sees its own group's two tanks, and neither the
       wall's fuel nor the group behind it. */
    CHECK_NEAR(s.v->availableResourceMass(ResourceType::Hydrogen, engA), 120.0, 1e-9,
               "reachable fuel = this group's tanks only");
    CHECK_TRUE(s.v->consumeResourceMass(ResourceType::Hydrogen, 60.0, engA), "draw 60 kg");
    CHECK_NEAR(tA->resources.current[(int)ResourceType::Hydrogen], 50.0, 1e-9,
               "the draw spread pro-rata over exactly those two tanks");
    CHECK_NEAR(tA2->resources.current[(int)ResourceType::Hydrogen], 10.0, 1e-9,
               "both of them, by their own share");
    CHECK_NEAR(wall->resources.current[(int)ResourceType::Hydrogen], 50.0, 1e-9,
               "and touched nothing else: not the wall");
    CHECK_NEAR(tB->resources.current[(int)ResourceType::Hydrogen], 70.0, 1e-9,
               "not the group behind it");
    CHECK_NEAR(tC->resources.current[(int)ResourceType::Hydrogen], 30.0, 1e-9,
               "nor the one behind that");

    /* Renumber the way a decouple does: tA2 goes behind the wall, and a fresh tank joins
       the engine's group. buildFuelGroups() is the only writer of Part::fuelGroup, so it
       is also the only place this table could go stale. */
    tA2->parent = wall;
    Part *tD = addPart(s, 40, 0);               // 7
    link(s, engA, tD);
    tD->fillTanks();   // a part added after init() seeds itself, like any fresh tank
    s.v->buildFuelGroups();
    tableMatchesScan("after a renumbering");
    CHECK_NEAR(s.v->availableResourceMass(ResourceType::Hydrogen, engA), 90.0, 1e-9,
               "the engine now sees tA + the new tank, and has lost the one that moved");

    /* A second renumbering, this one moving a tank WITHOUT changing how many groups
       there are (tD follows tA2 behind the wall; the group it leaves and the group it
       joins both still exist). A table that decided it was already built because the
       group count had not moved would keep serving the old membership here, and the
       engine would drink from a tank that is no longer its own. */
    tD->parent = tB;
    s.v->buildFuelGroups();
    tableMatchesScan("a renumbering at the SAME group count");
    CHECK_NEAR(s.v->availableResourceMass(ResourceType::Hydrogen, engA), 50.0, 1e-9,
               "and the engine is left with tA alone");
    destroyShip(s);
}

/* The one hole in "the table describes `parts`": a hull with NO parts used to keep the
   cache its previous shape had, because finalize() bails out before rebuilding anything.
   No live path reads it -- the same four call sites that renumber are the only ones that
   drain, and a hull with no tanks has no flow to answer -- but groupSlice()'s assert now
   has to answer "what does an empty table mean", and a stale one is a worse answer than
   an empty one. Pinned so a future caller that drains through a half-cleared hull trips
   here instead of in flight. */
static void test_an_emptied_hull_drops_the_fuel_cache() {
    printf("== An emptied hull keeps no fuel cache ==\n");
    Ship s;
    s.v = new Vehicle;
    Part *engA = addPart(s, 0, 0, true);
    Part *tA   = addPart(s, 100, 0);
    link(s, engA, tA);
    initShip(s);
    CHECK_TRUE(s.v->memberStart_.size() == 2 && s.v->memberOf_.size() == s.v->parts.size(),
               "one group, and the index buffer sized to the PART count (#974)");

    /* Hand the parts to a local list so the hull really has none (a dock's absorbed
       shell ends up exactly here), then hand them back before the destructor runs --
       otherwise this test leaks the two parts. */
    std::vector<Part *> held;
    held.swap(s.v->parts);
    s.v->finalize();
    CHECK_TRUE(s.v->memberStart_.size() == 1 && s.v->memberStart_[0] == 0,
               "finalize() on an empty hull leaves an empty table, not the old one");
    CHECK_TRUE(s.v->memberOf_.empty(), "and no member indices behind it");
    CHECK_TRUE(s.v->drainLayers_.empty() && s.v->drainRev_.empty(),
               "and it drops the cached drain layers too, which were numbered for the old groups");
    held.swap(s.v->parts);
    destroyShip(s);
}

/* #1276's fill rule, at the one line it lives in. Part::fillTanks() tops UP and never
   down: a save may name MORE than today's catalog holds -- save.cpp lets an over-capacity
   tank through on purpose, because a rebalanced parts.json reaches existing saves and a
   hull that was legal when it was written must not brick the career (#389) -- so a pad
   fill that ASSIGNS the capacity deletes the difference and then toasts about a refuel.
   Pinned here rather than in an e2e case: the hazard is one line of part.h, and reaching
   it in game needs a hand-edited save fixture. */
static void test_a_fill_tops_up_and_never_takes() {
    printf("== fillTanks: up to the ceiling, never down (#1276, #389) ==\n");
    Ship s; s.v = new Vehicle;
    Part *tank = addPart(s, 100, 50);
    Part *flat = addPart(s, 0, 0);        // no capacity anywhere: not a tank
    initShip(s);
    CHECK_REL(tank->resources.current[(int)ResourceType::Hydrogen], 100.0, 1e-12,
              "a fresh hull starts full");

    /* The rebalance: the catalog ceiling moved under a hull that was legal when the
       save was written, and one part lost its tank role entirely. */
    tank->resources.current[(int)ResourceType::Hydrogen] = 140.0;
    tank->resources.current[(int)ResourceType::LOX] = 20.0;
    flat->resources.current[(int)ResourceType::LOX] = 7.0;
    tank->fillTanks();
    flat->fillTanks();
    CHECK_REL(tank->resources.current[(int)ResourceType::Hydrogen], 140.0, 1e-12,
              "an over-capacity tank keeps its propellant");
    CHECK_REL(tank->resources.current[(int)ResourceType::LOX], 50.0, 1e-12,
              "and the same part still tops up the resource that WAS short");
    CHECK_REL(flat->resources.current[(int)ResourceType::LOX], 7.0, 1e-12,
              "a part with no ceiling keeps what it holds instead of being zeroed");
    destroyShip(s);
}

int main() {
    test_prorata_in_group();
    printf("\n");
    test_prorata_unequal();
    printf("\n");
    test_barrier_splits_groups();
    printf("\n");
    test_stranded_fuel();
    printf("\n");
    test_insufficient_total();
    printf("\n");
    test_full_drain();
    printf("\n");
    test_repeated_draws_stay_symmetric();
    printf("\n");
    test_fuel_link_one_way();
    printf("\n");
    test_fuel_link_two_hop();
    printf("\n");
    test_draw_bills_what_left_the_tanks();
    printf("\n");
    test_fuel_link_star_symmetric();
    printf("\n");
    test_fuel_link_dual_chain();
    printf("\n");
    test_fuel_link_insufficient();
    printf("\n");
    test_applythrust_scarcest_limits_burn();
    test_a_switched_off_engine_drains_nothing();
    printf("\n");
    test_applythrust_unbalanced_tanks();
    printf("\n");
    test_mass_figure_sees_a_sub_float_ulp_draw();
    printf("\n");
    test_applythrust_last_dribble_fits();
    printf("\n");
    test_force_overlay_recording();
    printf("\n");
    test_staged_plan_tracks_a_live_hull();
    printf("\n");
    test_staged_plan_rebuild_gate();
    printf("\n");
    test_twr_ratios_take_the_walked_figs();
    printf("\n");
    test_drain_layers_shape();
    printf("\n");
    test_negative_tank_nets_in_both_sums();
    printf("\n");
    test_group_tank_table_matches_a_scan();
    printf("\n");
    test_an_emptied_hull_drops_the_fuel_cache();
    printf("\n");
    test_a_fill_tops_up_and_never_takes();

    printf("\n%d checks, %d failures\n", g_checks, g_failures);
    if(g_failures == 0) {
        printf("ALL TESTS PASSED\n");
        return 0;
    }
    printf("TESTS FAILED\n");
    return 1;
}

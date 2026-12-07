//
// Headless test for Vehicle::droppedPartsAtStage and Vehicle::stagedDecouplers
// (src/vehicle.h).
//
// Staging is a TREE operation: firing a decoupler drops the decoupler plus
// its whole child-side subtree and nothing else -- in particular not a
// sibling branch that happens to share the same stage number. That is the
// heavy_two rule: its central engine shares a stage with the radial boosters
// but hangs off the central tank, so it survives while the boosters go.
//
// droppedPartsAtStage is pure graph logic over Part::parent, Part::stage and
// PartDef::decoupler. It reads no Bullet state, so the ships here are built
// with body = nullptr and nothing is registered in a physics world; the
// destructor is kept off RemoveBody with onRails = true (see destroyShip). Nothing
// here calls Vehicle::finalize() either: it ends in rebuildCompound(), which wants a
// collision shape per part. So the stage COUNTERS finalize() computes (highest and
// lowest label, activeStage, advanceStage) are pinned in test_dock.cpp, where the ships
// do have bodies (#519).
//
// The topology is Part::parent, the part tree. It used to be derived from
// Vehicle::constraintLinks (the weld handles); it is now the authoritative
// source, which is what lets the welds go away -- and what a stage-as-ship
// split will later hand to a new Vehicle.
//
// Runs from the repo root:
//   make test   (or: ./test_staging)

#include <algorithm>
#include <cstdio>
#include <deque>
#include <set>
#include <string>
#include <vector>

#include "vehicle.h"   // Vehicle; pulls in Bullet (btcommon.h)
#include "part.h"      // Part (vehicle.h only names it)
#include "tchecks.h"

/* A hand-built ship. `defs` is a deque, not a vector: push_back on a vector
   reallocates and would dangle every Part::def handed out so far, while a
   deque never invalidates references to existing elements. */
struct Ship {
    Vehicle *v;
    std::deque<PartDef> defs;
};

/* Add one part under `parent` (nullptr = the root). No Body: nothing here
   touches Bullet. */
static Part *addPart(Ship &s, Part *parent, int stage, bool decoupler,
                     const char *name) {
    s.defs.push_back(PartDef());
    PartDef &d = s.defs.back();
    d.name = name;
    d.decoupler = decoupler;
    /* The parser forces a fuel wall on every decoupler (shipdef.cpp), so a def this
       file hands Vehicle is a wall too -- without it buildFuelGroups() numbers the
       stack one group and the press-due cases below are not the shape they claim. */
    d.fuel_barrier = decoupler;
    d.mass = 100.0f;
    d.radius = 1.0f;
    d.height = 2.0f;

    Part *p = new Part;
    p->body   = nullptr;
    p->def    = &d;
    p->stage  = stage;
    p->parent = parent;
    s.v->parts.push_back(p);
    return p;
}

static void destroyShip(Ship &s) {
    /* onRails keeps ~Vehicle off RemoveBody: these Parts have no
       Body, and there is no physics world here. */
    s.v->onRails = true;
    delete s.v;
}

/* The dropped set as part names, so a failure says WHICH parts were wrong
   rather than just how many. */
static std::set<std::string> droppedNames(Ship &s, int stage) {
    std::set<std::string> out;
    const std::vector<Part *> d = s.v->droppedPartsAtStage(stage);
    for(size_t i = 0; i < d.size(); i++) { out.insert(d[i]->def->name); }
    return out;
}

static std::set<std::string> want(const char *a, const char *b = NULL,
                                  const char *c = NULL, const char *d = NULL,
                                  const char *e = NULL) {
    std::set<std::string> s;
    s.insert(a);
    if(b) { s.insert(b); }
    if(c) { s.insert(c); }
    if(d) { s.insert(d); }
    if(e) { s.insert(e); }
    return s;
}

static void checkDrop(Ship &s, int stage, const std::set<std::string> &expected,
                      const char *msg) {
    const std::set<std::string> got = droppedNames(s, stage);
    g_checks++;
    if(got != expected) {
        g_failures++;
        printf("FAIL: %s\n  want {", msg);
        for(std::set<std::string>::const_iterator it = expected.begin();
            it != expected.end(); ++it) {
            printf("%s%s", it == expected.begin() ? "" : ", ", it->c_str());
        }
        printf("}\n  got  {");
        for(std::set<std::string>::const_iterator it = got.begin();
            it != got.end(); ++it) {
            printf("%s%s", it == got.begin() ? "" : ", ", it->c_str());
        }
        printf("}\n");
    }
}

/* A stage with no decoupler on it drops nothing -- the stage counter
   advances but the ship keeps every part. */
static void test_no_decoupler() {
    Ship s; s.v = new Vehicle;
    Part *root = addPart(s, NULL, 2, false, "capsule");
    Part *mid  = addPart(s, root, 2, false, "tank");
    addPart(s, mid, 2, false, "engine");

    checkDrop(s, 1, std::set<std::string>(), "no decoupler anywhere: empty");
    checkDrop(s, 2, std::set<std::string>(),
              "parts on the stage but no decoupler: empty");
    destroyShip(s);
}

/* The decoupler flies off with its own stage, taking its whole child-side
 * subtree with it -- three levels deep here -- while its parent survives. */
static void test_subtree() {
    Ship s; s.v = new Vehicle;
    Part *root = addPart(s, NULL,  3, false, "capsule");
    Part *dec  = addPart(s, root,  1, true,  "decoupler");
    Part *a    = addPart(s, dec,   1, false, "tank");
    Part *b    = addPart(s, a,     1, false, "engine");
    (void)b;

    checkDrop(s, 1, want("decoupler", "tank", "engine"),
              "decoupler + its whole subtree, parent survives");
    checkDrop(s, 3, std::set<std::string>(), "other stages: empty");
    destroyShip(s);
}

/* THE heavy_two rule: a sibling branch that shares the stage NUMBER is not
   a child of the decoupler, so it stays. Same stage, different parent. */
static void test_sibling_survives() {
    Ship s; s.v = new Vehicle;
    Part *root = addPart(s, NULL, 2, false, "capsule");
    /* branch 1: the booster, under a stage-1 decoupler */
    Part *dec     = addPart(s, root, 1, true,  "decoupler");
    Part *booster = addPart(s, dec,  1, false, "booster");
    /* branch 2: the central engine, also stage 1 but attached to the root */
    Part *central = addPart(s, root, 1, false, "central_engine");
    (void)booster; (void)central;

    checkDrop(s, 1, want("decoupler", "booster"),
              "same-stage sibling branch survives (the heavy_two rule)");
    destroyShip(s);
}

/* Two decouplers on different stages: firing one leaves the other (and its
   subtree) alone. */
static void test_different_stages() {
    Ship s; s.v = new Vehicle;
    Part *root  = addPart(s, NULL,  3, false, "capsule");
    Part *decA  = addPart(s, root,  2, true,  "dec_upper");
    Part *midA  = addPart(s, decA,  2, false, "tank_upper");
    Part *decB  = addPart(s, midA,  1, true,  "dec_lower");
    Part *midB  = addPart(s, decB,  1, false, "tank_lower");
    (void)midB;

    checkDrop(s, 2, want("dec_upper", "tank_upper", "dec_lower", "tank_lower"),
              "outer decoupler swallows the nested inner one");
    checkDrop(s, 1, want("dec_lower", "tank_lower"),
              "inner decoupler drops only its own subtree");
    destroyShip(s);
}

/* Two decouplers on the SAME stage (heavy_two's two radial boosters): the
   drop is the union of both subtrees, and the shared parent survives. */
static void test_two_on_one_stage() {
    Ship s; s.v = new Vehicle;
    Part *root  = addPart(s, NULL,  2, false, "core");
    Part *decL  = addPart(s, root,  1, true,  "dec_left");
    Part *tankL = addPart(s, decL,  1, false, "tank_left");
    Part *decR  = addPart(s, root,  1, true,  "dec_right");
    Part *tankR = addPart(s, decR,  1, false, "tank_right");
    (void)tankL; (void)tankR;

    checkDrop(s, 1, want("dec_left", "tank_left", "dec_right", "tank_right"),
              "two decouplers on one stage: union of both subtrees");
    destroyShip(s);
}

/* Same-depth decouplers, in split order (#540). The order decides which split ship
   keeps the bare name and which becomes "#2", and which one the next-ship handoff
   picks, so it must not come from pointer addresses. The parts are swapped in
   `parts` after being added: allocation order -- which is what the std::set<Part*>
   walk hands back -- stays left-to-right, while build order becomes right-to-left.
   An implementation that falls through to the set's order fails here instead of
   passing by coincidence. */
static void test_staged_decouplers_tie() {
    Ship s; s.v = new Vehicle;
    Part *root  = addPart(s, NULL,  3, false, "core");
    Part *decL  = addPart(s, root,  1, true,  "dec_left");
    Part *tankL = addPart(s, decL,  1, false, "tank_left");
    Part *decR  = addPart(s, root,  1, true,  "dec_right");
    Part *tankR = addPart(s, decR,  1, false, "tank_right");
    (void)tankL; (void)tankR;
    std::swap(s.v->parts[1], s.v->parts[3]);   // dec_right now BUILDS before dec_left
    const std::vector<Part *> got = s.v->stagedDecouplers(1);
    CHECK_TRUE(got.size() == 2, "tie: two decouplers on stage 1");
    CHECK_TRUE(got.size() == 2 && got[0]->def->name == std::string("dec_right")
            && got[1]->def->name == std::string("dec_left"),
               "same-depth decouplers split in build order, not address order");
    /* Ask again with the build order put back. An implementation that answers in the
       set's order gives the SAME first ship both times, whatever the allocator did
       with the two Part addresses -- so this pair of checks cannot be passed by an
       unlucky allocation happening to make the swap above coincide with address
       order, which is the one way the single check above could go vacuous. */
    std::swap(s.v->parts[1], s.v->parts[3]);
    const std::vector<Part *> back = s.v->stagedDecouplers(1);
    CHECK_TRUE(back.size() == 2 && back[0]->def->name == std::string("dec_left")
            && back[1]->def->name == std::string("dec_right"),
               "tie: with build order restored, the left booster splits first");
    CHECK_TRUE(got.size() == 2 && back.size() == 2 && got[0] != back[0],
               "tie: the two build orders must give different first ships");
    destroyShip(s);
}

/* Nested decouplers on the SAME stage: outer first. The inner one is still listed
   (it is a seed of the walk too) and game.cpp's extract then finds it already gone
   with its parent's subtree, which is the only reason the split does not mint two
   ships from one cut. */
static void test_staged_decouplers_nested() {
    Ship s; s.v = new Vehicle;
    Part *core  = addPart(s, NULL,  3, false, "core");
    Part *outer = addPart(s, core,  1, true,  "dec_outer");
    Part *mid   = addPart(s, outer, 3, false, "collar");
    Part *inner = addPart(s, mid,   1, true,  "dec_inner");
    (void)mid; (void)inner;
    const std::vector<Part *> got = s.v->stagedDecouplers(1);
    CHECK_TRUE(got.size() == 2, "nested: both same-stage decouplers are listed");
    CHECK_TRUE(got.size() == 2 && got[0]->def->name == std::string("dec_outer")
            && got[1]->def->name == std::string("dec_inner"),
               "nested same-stage decouplers split outer first");
    destroyShip(s);
}

/* A decoupler of ANOTHER stage that rides along in a dropped subtree is not a split
   root for this press: it stays aboard the ship that just split off and separates on
   its own label. Offering it is what lets one press fire a stage nobody asked for. */
static void test_staged_decouplers_other_stage() {
    Ship s; s.v = new Vehicle;
    Part *core  = addPart(s, NULL, 4, false, "core");
    Part *outer = addPart(s, core, 1, true,  "dec_pressed");
    Part *ride  = addPart(s, outer, 2, true, "dec_other_stage");
    (void)ride;
    const std::vector<Part *> got = s.v->stagedDecouplers(1);
    CHECK_TRUE(got.size() == 1, "a stage-2 decoupler is not a root for a stage-1 press");
    CHECK_TRUE(got.size() == 1 && got[0]->def->name == std::string("dec_pressed"),
               "the press roots its splits at that stage's decouplers only");
    destroyShip(s);
}

/* Depth outranks build order: a deep decoupler built FIRST still splits after a
   shallow one built last, because the outer cut has to happen before the inner one
   is even reachable. */
static void test_staged_decouplers_depth_first() {
    Ship s; s.v = new Vehicle;
    Part *core = addPart(s, NULL, 4, false, "core");
    Part *mid  = addPart(s, core, 4, false, "collar");
    Part *up   = addPart(s, mid,  4, false, "upper");
    Part *deep = addPart(s, up,   1, true,  "dec_deep");     // depth 3, built first
    Part *low  = addPart(s, core, 1, true,  "dec_shallow");  // depth 1, built last
    (void)deep; (void)low;
    const std::vector<Part *> got = s.v->stagedDecouplers(1);
    CHECK_TRUE(got.size() == 2, "depth: two decouplers on stage 1");
    CHECK_TRUE(got.size() == 2 && got[0]->def->name == std::string("dec_shallow")
            && got[1]->def->name == std::string("dec_deep"),
               "a shallower decoupler splits first whatever its build order");
    destroyShip(s);
}

/* extractSubtreeAsShip is the only thing that decides whether a split can happen (#541
   review: a caller-side predicate duplicated the rule and could refuse a legal split),
   so its refusals are what game.cpp reads to pick its words -- and nothing pinned them.
   Both refusals land before the extract touches a physics body (the aboard test and the
   subtree count come first), so this is safe with no physics world. The other half -- a
   legal split is NOT refused -- is not this test's: it is pinned by test_dock's
   "staging: the split succeeded" checks, which is where an over-refusing extract dies. */
static void test_extract_refusals() {
    Ship s; s.v = new Vehicle;
    Part *core = addPart(s, NULL, 2, false, "core");
    Part *dec  = addPart(s, core, 1, true,  "decoupler");
    Part *kid  = addPart(s, dec,  1, false, "tank");
    (void)dec; (void)kid;
    CHECK_TRUE(s.v->extractSubtreeAsShip(core, "whole ship", 0.0) == nullptr,
               "the root part reaches every part, so there is no second side");
    /* game.cpp explains that refusal as "this part is the ship's root part", so refusal
       and rootness have to travel together -- nothing pinned the equivalence before. */
    CHECK_TRUE(s.v->rootPart() == core, "the refused part is the root the caller calls it");
    CHECK_TRUE(core->parent == nullptr, "and it has no parent, which vehicle.cpp asserts");
    Part *stray = new Part;
    stray->body = nullptr; stray->def = nullptr; stray->parent = nullptr;
    CHECK_TRUE(s.v->extractSubtreeAsShip(stray, "not aboard", 0.0) == nullptr,
               "a part that is not aboard this ship cannot split it");
    delete stray;
    /* A refusal is decided before anything moves: had the whole-ship case started
       cutting, this ship would no longer be in one piece. */
    CHECK_TRUE(s.v->parts.size() == 3, "a refused split leaves the ship alone");
    CHECK_TRUE(s.v->droppedPartsAtStage(1).size() == 2,
               "and the stage walk still sees the same two parts below the decoupler");
    destroyShip(s);
}

/* A part is dropped because of WHERE it hangs, not how far down: a deep
   chain under one decoupler all goes, and a deep chain outside it all stays.
   Also pins that the result carries no duplicates (it is a set). */
static void test_deep_chain() {
    Ship s; s.v = new Vehicle;
    Part *root = addPart(s, NULL, 2, false, "capsule");
    Part *dec  = addPart(s, root, 1, true,  "decoupler");
    Part *p = dec;
    char nm[32];
    std::set<std::string> expected = want("decoupler");
    for(int i = 0; i < 6; i++) {
        snprintf(nm, sizeof(nm), "link%d", i);
        p = addPart(s, p, 1, false, nm);
        expected.insert(nm);
    }
    /* a bystander deep in the tree but on the other side of the decoupler */
    Part *side = addPart(s, root, 1, false, "bystander");
    (void)side;

    const std::vector<Part *> got = s.v->droppedPartsAtStage(1);
    CHECK_TRUE(got.size() == expected.size(),
               "deep chain: every descendant dropped exactly once");
    checkDrop(s, 1, expected, "deep chain under one decoupler");
    destroyShip(s);
}

/* What stageIsDue() actually asks of droppedPartsAtStage: the list comes back
   sorted by part ADDRESS, because that is what it binary_searches when it prices
   "how much propellant leaves with this press". The ORDER carries no meaning (a
   rebuild permutes addresses -- see the note at tests/test_dock.cpp:546 about why
   no order pin can see that), but the SORTEDNESS is load-bearing: an unsorted drop
   list makes dropFuel read about zero, which flips the press rule to drainAll, and
   that is #928 wearing this test's clothes. So sortedness gets pinned here.

   The cycle case is for the walk's `dropped` test: a malformed parent edge used to
   be able to loop. Vehicle tolerates one (stagedDecouplers asserts on depth rather
   than dying), so the walk must terminate and still drop each part exactly once. */
static void test_dropped_sortedness_and_cycles() {
    {   // the plain shape, and its order
        Ship s; s.v = new Vehicle;
        Part *root = addPart(s, NULL, 2, false, "capsule");
        Part *dec  = addPart(s, root, 1, true,  "decoupler");
        Part *kid  = addPart(s, dec,  1, false, "kid");
        (void)kid;
        const std::vector<Part *> d = s.v->droppedPartsAtStage(1);
        CHECK_TRUE(std::is_sorted(d.begin(), d.end()),
                   "drops come back address-sorted");
        checkDrop(s, 1, want("decoupler", "kid"), "decoupler plus its kid");
        destroyShip(s);
    }
    {   // dec and kid each other's parent: the walk terminates, no double count
        Ship s; s.v = new Vehicle;
        Part *root = addPart(s, NULL, 2, false, "core");
        Part *dec  = addPart(s, root, 1, true,  "dec");
        Part *kid  = addPart(s, dec,  1, false, "kid");
        dec->parent = kid;
        const std::vector<Part *> d = s.v->droppedPartsAtStage(1);
        CHECK_TRUE(d.size() == 2, "a parent cycle drops each part once");
        CHECK_TRUE(std::is_sorted(d.begin(), d.end()), "and still in address order");
        checkDrop(s, 1, want("dec", "kid"), "parent cycle terminates");
        destroyShip(s);
    }
    {   // a decoupler that is its own parent
        Ship s; s.v = new Vehicle;
        Part *root = addPart(s, NULL, 2, false, "core");
        Part *dec  = addPart(s, root, 1, true,  "dec");
        dec->parent = dec;
        const std::vector<Part *> d = s.v->droppedPartsAtStage(1);
        CHECK_TRUE(d.size() == 1, "a self-parented decoupler drops itself once");
        checkDrop(s, 1, want("dec"), "self-parent terminates");
        destroyShip(s);
    }
}

/* The shroud condition (Vehicle::hasChildBelow): a child on the part's
   EXHAUST face (below, in the part's OWN frame) shrouds it; a child above
   or on the side does not. The rotated case pins that "below" is judged
   in the part's axes, not the ship frame. */
static void test_child_below() {
    {   // a child below (a down-stack edge)
        Ship s; s.v = new Vehicle;
        Part *eng = addPart(s, NULL, 1, false, "engine");
        Part *dec = addPart(s, eng, 1, false, "decoupler");
        dec->localPos = glm::dvec3(0, 0, -3);
        CHECK_TRUE(s.v->hasChildBelow(eng), "child below shrouds");
        CHECK_TRUE(!s.v->hasChildBelow(dec), "the child has no child of its own");
        destroyShip(s);
    }
    {   // a child above (an up-stack edge)
        Ship s; s.v = new Vehicle;
        Part *eng  = addPart(s, NULL, 1, false, "engine");
        Part *tank = addPart(s, eng, 1, false, "tank");
        tank->localPos = glm::dvec3(0, 0, 3);
        CHECK_TRUE(!s.v->hasChildBelow(eng), "child above does not shroud");
        destroyShip(s);
    }
    {   // a child on the side (a surface edge)
        Ship s; s.v = new Vehicle;
        Part *eng = addPart(s, NULL, 1, false, "engine");
        Part *w   = addPart(s, eng, 1, false, "wheel");
        w->localPos = glm::dvec3(2, 0, 0);
        CHECK_TRUE(!s.v->hasChildBelow(eng), "side child does not shroud");
        destroyShip(s);
    }
    {   // a surface child on the LOWER half of the side: its center is below
        // the parent's midplane, but it is on the wall, not the exhaust
        // face -- the axial guard keeps the shroud off
        Ship s; s.v = new Vehicle;
        Part *eng = addPart(s, NULL, 1, false, "engine");
        Part *w   = addPart(s, eng, 1, false, "wheel");
        w->localPos = glm::dvec3(2, 0, -0.5);
        CHECK_TRUE(!s.v->hasChildBelow(eng),
                   "side-below-midplane does not shroud");
        destroyShip(s);
    }
    {   // above AND below: the below child shrouds
        Ship s; s.v = new Vehicle;
        Part *eng   = addPart(s, NULL, 1, false, "engine");
        Part *upper = addPart(s, eng, 1, false, "tank_upper");
        upper->localPos = glm::dvec3(0, 0, 3);
        Part *dec = addPart(s, eng, 1, false, "decoupler");
        dec->localPos = glm::dvec3(0, 0, -3);
        CHECK_TRUE(s.v->hasChildBelow(eng), "above + below: the below shrouds");
        destroyShip(s);
    }
    {   // rotated parent: "below" is in the part's OWN frame (a +90 deg
        // roll about X sends the exhaust face, local -Z, to world +Y)
        Ship s; s.v = new Vehicle;
        Part *eng = addPart(s, NULL, 1, false, "engine");
        eng->localRot = glm::dmat3(1.0, 0.0, 0.0,
                                   0.0, 0.0, -1.0,
                                   0.0, 1.0, 0.0);
        Part *dec   = addPart(s, eng, 1, false, "decoupler");
        dec->localPos = eng->localRot * glm::dvec3(0, 0, -3);
        Part *upper = addPart(s, eng, 1, false, "tank_upper");
        upper->localPos = eng->localRot * glm::dvec3(0, 0, +3);
        CHECK_TRUE(s.v->hasChildBelow(eng),
                   "rotated: the own-frame-below child shrouds");
        CHECK_TRUE(!s.v->hasChildBelow(upper), "rotated: the up child is bare");
        destroyShip(s);
    }
}

/* WHEN the press is due, on the shape that actually ships: an asparagus stack.
   (#928 follow-up. The bug was reported by flying mars_explorer_mk1 on Kerbin:
   four booster groups read 0.0 kg while the core group still held 5.7 t, and the
   autopilot never pressed.)

   staging.cpp decides ONCE PER BURN whether a row's drop set holds anything
   drinkable -- `drainAll = !row.drops || sim.drainableIn(drop) <= 1e-12`,
   staging.cpp:785 -- and only then burns. Re-deciding that every tick cannot
   work: a booster tank that has just emptied looks identical to a drop set that
   never held fuel, so the target flips to the fallback (every reachable tank) and
   the dead boosters ride the ship all the way to full-stack burnout. The two
   cases below are the same line of code with the same empty drop set, and they
   have to answer differently because of what the drop set looked like when the
   stage lit.

   No init() here, unlike test_fuel.cpp: this file's ships have no Bodies and
   init() builds the rigid body. The group id addFuelPart stamps is only a
   placeholder: the staging preview numbers parts inside its own Sim
   (staging.cpp:43), and the live drain caches layers against the numbering
   buildFuelGroups() assigns -- so the press-due cases below call it before
   asking, and pin what it produced. With no fuelLinks, an engine's drain
   layers are its own group, which is all these cases need: the tanks sit
   beside the engines that drink them. */
static Part *addFuelPart(Ship &s, Part *parent, int stage, const char *name,
                         int group, double h2, double lox, double rate,
                         double ve) {
    s.defs.push_back(PartDef());
    PartDef &d = s.defs.back();
    d.name = name;
    d.decoupler = false;
    d.mass = 100.0f;
    d.radius = 1.0f;
    d.height = 2.0f;
    d.capacity[(int)ResourceType::Hydrogen] = h2;
    d.capacity[(int)ResourceType::LOX] = lox;
    if(rate > 0.0) {
        d.setPropellantRate(ResourceType::Hydrogen, rate);
        d.setPropellantRate(ResourceType::LOX, rate);
        d.exhaust_velocity = ve;   // isThruster() wants a rate AND an ve
    }
    Part *p = new Part;
    p->body = nullptr;
    p->def = &d;
    p->stage = stage;
    p->parent = parent;
    p->fuelGroup = group;
    p->resources.current[(int)ResourceType::Hydrogen] = h2;
    p->resources.current[(int)ResourceType::LOX] = lox;
    s.v->parts.push_back(p);
    return p;
}

static Part *addTank(Ship &s, Part *parent, int stage, const char *name,
                     int group, double h2, double lox) {
    return addFuelPart(s, parent, stage, name, group, h2, lox, 0.0, 0.0);
}

static Part *addEngine(Ship &s, Part *parent, int stage, const char *name,
                       int group) {
    return addFuelPart(s, parent, stage, name, group, 0.0, 0.0, 1.0, 100.0);
}

static double partFuel(Part *p) {
    return p->resources.current[(int)ResourceType::Hydrogen]
         + p->resources.current[(int)ResourceType::LOX];
}

static void test_press_due_on_asparagus_stack() {
    printf("== stageIsDue: the drop set, not the whole ship ==\n");
    {   // booster + core: two groups, only the booster's is droppable
        Ship s; s.v = new Vehicle;
        addPart(s, NULL, 2, false, "capsule");
        Part *ctank = addTank(s, s.v->parts[0], 2, "core_tank", 0, 1000.0, 1000.0);
        addEngine(s, ctank, 2, "core_engine", 0);
        Part *dec   = addPart(s, s.v->parts[0], 2, true, "dec_booster");
        Part *btank = addTank(s, dec, 2, "booster_tank", 1, 500.0, 500.0);
        Part *beng  = addEngine(s, btank, 2, "booster_engine", 1);
        s.v->totalStages_ = 2; s.v->minStage_ = 1; s.v->activeStage_ = 2;
        /* Run the real renumbering, not just the hand-written ids above: the live
           drain caches its layers per group, and a hand-assigned id leaves that cache
           keyed to a tree nobody walked (#965 -- fuelDrainLayers asserts a part's
           fuelGroup came from buildFuelGroups). These are the same integers the
           fixture writes by hand, which the check below pins. */
        s.v->buildFuelGroups();
        CHECK_TRUE(ctank->fuelGroup == 0 && btank->fuelGroup == 1,
                   "the decoupler splits the stack into fuel groups 0 and 1");

        // This first call is also the stamp: it records what the drop set held
        // when the stage lit, which is the decision staging.cpp makes once a burn.
        CHECK_TRUE(!s.v->stageIsDue(), "a full stack is not due");
        btank->resources.current[(int)ResourceType::Hydrogen] = 0.0;
        btank->resources.current[(int)ResourceType::LOX] = 0.0;
        printf("   booster %.0f kg, core %.0f kg -> due=%d\n",
               partFuel(btank), partFuel(ctank), (int)s.v->stageIsDue());
        CHECK_TRUE(s.v->stageIsDue(),
                   "a dry booster drops even though the core tank is still full");
        /* ...and the stamp must not fall off because something ELSE changed. The
           identity is this stage's drop set, not the whole hull: a crate ejected
           or a kerbal stepping aboard moves parts.size() while the drop set is
           exactly what it was, and re-deriving the target at that moment reads the
           boosters' empty tanks and flips to "burn everything first" -- the bug
           above wearing the same clothes again, mid-burn, after the press was
           already owed. */
        const size_t nparts = s.v->parts.size();
        addPart(s, s.v->parts[0], 2, false, "crate");
        CHECK_TRUE(s.v->parts.size() == nparts + 1, "the hull grew by one part");
        CHECK_TRUE(s.v->stageIsDue(),
                   "a hull change that leaves the drop set alone keeps the press due");
        /* THE REACH LIST IS REBUILT, NOT ACCUMULATED (#1131). It is a member buffer
           now, reused every logic tick, so its CONTENTS are the thing to pin -- a
           buffer that only grows would still answer correctly on the first call. Take
           the booster's engine out of the ignited set (a label below the active one)
           and refill the tank only it could drink: group 1 is no longer reachable, so
           those 1,000 kg are inert mass on this stage and cannot hold the press. A
           reach list left over from the call above still sees group 1, counts that
           fuel on the drop side, and reads "not due" for a stage nothing can burn. */
        beng->stage = 1;
        btank->resources.current[(int)ResourceType::Hydrogen] = 500.0;
        btank->resources.current[(int)ResourceType::LOX] = 500.0;
        printf("   booster engine unlit, booster %.0f kg -> due=%d\n",
               partFuel(btank), (int)s.v->stageIsDue());
        CHECK_TRUE(s.v->stageIsDue(),
                   "a group the ignited engines cannot drink does not hold the press");
        destroyShip(s);
    }
    {   // the other branch: this press drops nothing drinkable, so the stage
        // burns everything it can reach first -- the VAB's drainAll, stamped the
        // same once-per-stage way
        Ship f; f.v = new Vehicle;
        addPart(f, NULL, 2, false, "capsule");
        Part *ftank = addTank(f, f.v->parts[0], 2, "core_tank", 0, 1000.0, 1000.0);
        addEngine(f, ftank, 2, "core_engine", 0);
        Part *fdec  = addPart(f, f.v->parts[0], 2, true, "dec_fairing");
        addPart(f, fdec, 2, false, "fairing");   // comes off, holds nothing to burn
        f.v->totalStages_ = 2; f.v->minStage_ = 1; f.v->activeStage_ = 2;
        f.v->buildFuelGroups();   // as above: the cache keys on the real numbering
        CHECK_TRUE(ftank->fuelGroup == 0, "the core tank sits in the ship's own group");

        CHECK_TRUE(!f.v->stageIsDue(),
                   "a press that drops no fuel waits while the stage can still burn");
        ftank->resources.current[(int)ResourceType::Hydrogen] = 0.0;
        ftank->resources.current[(int)ResourceType::LOX] = 0.0;
        printf("   fairing row, core %.0f kg -> due=%d\n",
               partFuel(ftank), (int)f.v->stageIsDue());
        CHECK_TRUE(f.v->stageIsDue(),
                   "and it is due once the stage has taken everything it can reach");
        destroyShip(f);
    }
}

int main() {
    printf("== droppedPartsAtStage (src/vehicle.h) ==\n");
    test_no_decoupler();
    test_subtree();
    test_sibling_survives();
    test_different_stages();
    test_two_on_one_stage();
    test_staged_decouplers_tie();
    test_staged_decouplers_depth_first();
    test_staged_decouplers_nested();
    test_staged_decouplers_other_stage();
    test_extract_refusals();
    test_deep_chain();
    test_dropped_sortedness_and_cycles();
    test_child_below();
    test_press_due_on_asparagus_stack();

    printf("%d checks, %d failures\n", g_checks, g_failures);
    if(g_failures) { printf("FAILED\n"); return 1; }
    printf("test_staging: all checks passed\n");
    return 0;
}

// THE AERO BENCH (#655): one authored hull, flown through a grid of alpha / beta /
// Mach, printing -- and pinning -- the whole-surface law's answers: lift, side force,
// the three drag bills (hull silhouette, surface profile, induced), the moment, the
// centre of pressure, the lift slope and the static margin.
//
// Why this file exists: every aero law change was judged by FLYING ONE PLANE. The
// law's pieces are pinned one function at a time in tests/test_drag.cpp, and the
// shipped hulls are pinned one flight at a time in e2e/cases/flight/ -- but neither
// is a table over the argument space, so "did this change move the whole surface, or
// only the point I happened to fly through?" had no answer (#655).
//
// What it pins that nothing else did:
//   THE COMPOSITION, not the parts. A surface pays a profile bill, a slope force and
//   an induced bill, all read at its own flow, and only applyAeroForce puts them
//   together. Pinning the sums is what catches a law that double-charges, or stops
//   charging: a pane that falls out of its lifting system, an AR that short-circuits
//   inducedCd, a regime edge that moves.
//   THE CONTROL SURFACE'S AUTHORITY CURVE (#494's droop, #503's fix): force against
//   commanded deflection across the whole travel. It is NOT monotone -- see
//   test_surface_authority_curve -- because the shipped travel stop sits PAST the
//   shipped stall angle, so the outer quarter of the stick's throw pulls weaker. The
//   same sweep prints the tab's own shape bill, which never moves however hard it is
//   turned (#506's other half).
//   THE LIFTING-SYSTEM MERGE (#556/#562): the same tab hung off the wing's trailing
//   edge joins the wing's system, and the wing's induced bill drops 20% for it.
//   THE INDUCED SUM'S SIGNS (#494's fix, untracked half): the system's CL is a sum of
//   |F|, so a tab's download bills exactly what its upload bills -- and a downloading
//   trim that takes a quarter of the lift off the airframe more than doubles its
//   induced bill. See test_induced_sum_is_sign_blind.
//   THE RATE COLUMN (#487, the column #655's header named as missing): the same hull
//   with an angular velocity, and the rate's OWN moment -- the difference against the
//   same hull with no spin. Its sign is the result: damping inside the linear range,
//   a PUMP on the airframe's own rotation inside the stall droop. See test_rate_column.
//   THE ENERGY HOOKS a heating model would read (#553/#554/#728): exact per surface,
//   and since #1090 an accounted credit share for bodies too -- which is what a
//   capsule is made of.
//
// The fixture is a Vehicle, not a re-implementation: init() builds the real compound
// hull (never enterWorld, as in test_authority / test_dock), the parts carry real
// collision hull verts so the silhouette union, the cp centroid and the weathervane arm
// all run, and the numbers come back out of applyAeroForce's own last* readouts -- the
// same fields --drag-log prints. Flow is swept by setting the hull's VELOCITY, never
// its pose, so at fly()'s default rate of 0 the hull is non-rotating and every
// surface's localFlow (#483) equals the COM's: the bench is a steady stream, which is
// what makes the expectations hand-checkable. A rotating hull is pinned for the pure
// math in test_drag.cpp (test_local_flow_sweep) and for the whole-airframe answer here
// (test_rate_column, #655's rate column).
//
// Build & run (from repo root) -- also part of `make test`:
//   see the test_aerosweep rule in the Makefile (TBASE: it constructs a Part and
//   calls btBoxShape, so it needs the Bullet archive and terrain.cpp's TerrainBody).

#include "btcommon.h"

#include <cassert>
#include <cmath>
#include <algorithm>   // std::max/min: which tab sign loads the airframe
#include <cstdio>
#include <deque>
#include <fstream>     // std::ofstream: a scratch catalogue for the loader's anchor rules
#include <stdexcept>   // std::exception: what load_parts_catalog throws
#include <numbers>
#include <utility>   // std::make_pair: the (Induced, net L) pair per trim shot
#include <vector>

#include <glm/glm.hpp>

#include "drag.h"      // flowDirection, liftCurve, liftSlopeMach, waveCd, kSupersonicMach
#include "shipdef.h"   // load_parts_catalog: #1107 reads the shipped anchors, no copy
#include "physics.h"   // SetAngVelocity: the rate column
#include "vehicle.h"   // Vehicle; pulls in Bullet (btcommon.h)
#include "part.h"      // Part (vehicle.h only names it)
#include "cli.h"       // GameArgs (the shipped --drag-cd default, pinned below)
#include "terrain.h"   // TerrainBody: the air this hull flies in
#include "tchecks.h"

/* A body with the fields airDensity / airSoundSpeed read: 600 km radius, a sea-level
   atmosphere, and the gravity that atmosphere implies (#552 A2 -- the loader refuses a
   body with air and no g, and applyAeroForce asserts the sound speed it derives). The
   sound speed here is sqrt(gamma g H) = 331 m/s, so the sweep's speeds straddle
   M 0.15 / 0.30 / 0.76 / 1.51: subsonic, the transonic band's low edge, the band and
   past its high edge. */
static TerrainBody *mkAirBall() {
    TerrainBody *body = new TerrainBody;
    body->name = "airball";
    body->radius = 600000.0f;
    body->surface.sea_level = 0.0f;
    body->g = 9.81;
    /* dragAtm weighs the air in mu at the datum sphere, not in g (#708), so a
       hand-built body carries the mu the loader would have derived. */
    body->mu = body->g * (double)body->radius * (double)body->radius;
    // hand-built: a FILE authors sea_level_pressure and the loader resolves this (#739)
    body->surface.atmosphere.sea_level_density = 1.225;
    body->surface.atmosphere.scale_height = 8000.0;
    return body;
}

/* A plate part: a box collision shape for the mass and inertia, and -- unlike the
   other test rigs -- hand-filled Body::hullVerts, so the silhouette union, the cp
   centroid and the form-drag arm all run for real. `mx/my/mz` are the mesh box's
   HALF-extents, which is what PartDef::meshSpanHalf / meshThickness / meshEdgeArea /
   meshThicknessToChord read; a def with no mesh falls back to the authored cylinder
   and bills a plate's planform as its edge (#559), so a bench about areas has to give
   the box. */
/* The collision box and its silhouette verts, for a def that lives somewhere else.
   test_the_lifting_body_pair_is_fitted hangs this on res/data/parts.json's own part so
   its pins read the SHIPPED anchors instead of a hand-copy of them. */
static Body *mkBoxBody(double mass, double mx, double my, double mz) {
    Body *b = new Body;
    b->btBody = nullptr;
    b->shape = new btBoxShape(btVector3((float)mx, (float)my, (float)mz));
    b->mass = mass;
    for(int i = 0; i < 8; i++) {   // the shape's 8 corners, part-local
        b->hullVerts.push_back(glm::dvec3(
            (i & 1) ? mx : -mx, (i & 2) ? my : -my, (i & 4) ? mz : -mz));
    }
    return b;
}

static Part *mkPlate(std::deque<PartDef> &defs, const char *name, double mass,
                     double mx, double my, double mz) {
    Body *b = mkBoxBody(mass, mx, my, mz);
    defs.push_back(PartDef());
    PartDef &d = defs.back();
    d.name = name;
    d.mass = (float)mass;
    d.radius = (float)std::max(mx, my);
    d.height = (float)(2.0 * mz);
    d.mesh_min = glm::dvec3(-mx, -my, -mz);
    d.mesh_max = glm::dvec3(mx, my, mz);
    d.has_mesh_extents = true;
    d.synthesizeNodes();
    Part *p = new Part;
    p->body = b;
    p->def = &d;
    p->stage = 1;
    return p;
}

/* The shipped plate aero numbers, in one place, so the pins below can name them:
   a 0.01 profile cd chordwise, a blunt 1.0 out of plane, cl 6.0/rad, and -- for a
   steering part -- a 0.26 rad stall angle against a 0.35 rad travel stop. */
static void setSurface(PartDef &d, double area, bool lift) {
    d.cl = 6.0;
    d.drag_forward = 0.01;
    d.drag_side = 1.0;
    d.drag_backward = 0.01;
    if(lift) {
        d.lift_area = area;
        d.stall_angle = 0.35;          // the shipped wing's 20.06 deg
    } else {
        d.control_area = area;
        d.cl_control = 6.0;
        d.stall_angle = 0.26;          // the shipped steering parts' 14.89 deg
        d.max_deflection = 0.35;       // ... and their 20.06 deg travel stop
        d.control_axis = ControlAxis::Pitch;
        /* Every sweep below measures the force AT a commanded deflection in ONE
           applyAeroForce pass, and since #1219 a pass only moves the hinge
           hinge_rate x h. So the rig's hinge is effectively instantaneous; what the
           sweep is about is the lift law, not the travel time. The hinge's own law is
           pinned by name in test_hinge_travel(). */
        d.hinge_rate = 1e9;
    }
}

struct Bench {
    Vehicle *v;
    std::deque<PartDef> defs;
    TerrainBody *air;
    Part *pod;
};

/* One 100 kg fuselage box on the ship origin, in air 1000 m up. Aero surfaces hang off
   it below, along -Z, so every lifting surface sits AFT of the COM.
   Part::def is const (a def is shared by every part of a type), so a fixture tunes a
   surface through the deque that owns it; references into a deque survive push_back,
   so the pointer the Part holds stays valid. */
static Bench mkBench() {
    Bench b;
    b.v = new Vehicle;
    b.v->name = "bench";
    b.pod = mkPlate(b.defs, "pod", 100.0, 0.5, 0.5, 1.0);
    PartDef &pod = b.defs.back();
    pod.drag_forward = 0.35;
    pod.drag_side = 1.0;
    pod.drag_backward = 1.3;
    b.v->setRoot(b.pod);
    b.air = mkAirBall();
    b.v->m_parent = b.air;
    return b;
}

/* Finish the part list and put the hull 1000 m up: 1000 m of column, thin enough to
   matter and thick enough to bill. */
static void launch(Bench &b) {
    b.v->init();
    b.v->placeShip(glm::dvec3(0.0, 0.0, 601000.0), glm::dmat3(1.0));
}

static void teardown(Bench &b) {
    delete b.v->m_parent;
    b.v->m_parent = nullptr;
    delete b.v;
}

/* Fly the hull at (speed, alpha, beta) and step the aero pass once. The hull sits at
   the identity pose with no spin, so frame S is the world and the ship axes are +Z
   nose, +Y up and +X = up x nose, which faceAlong builds on the PILOT'S LEFT. That is
   why flowDirection() is asked with -x below: the ship measures its angles against the
   pilot's right (#1225), so the bench's `betaDeg` is the same number --drag-log prints
   rather than its mirror. flowDirection() is drag.h's own inverse of aeroFrame's two
   angles, so the bench asks for an angle by NAME instead of hand-building the vector
   and hoping. `pitchRate` is rad/s about the ship's +X -- the rate column
   (test_rate_column); at 0 it is exactly the steady stream every pin above assumes. */
static void fly(Vehicle *v, double speed, double alphaDeg, double betaDeg,
                double pitchRate = 0.0) {
    const double a = std::numbers::pi / 180.0 * alphaDeg;
    const double bt = std::numbers::pi / 180.0 * betaDeg;
    const glm::dvec3 flow = flowDirection(a, bt, glm::dvec3(-1, 0, 0),
                                          glm::dvec3(0, 1, 0), glm::dvec3(0, 0, 1));
    assert(glm::length(flow) > 0.0);
    v->setVelocity(flow * speed);
    // Identity pose, so the world axes ARE the ship axes: x right, y up, z nose.
    SetAngVelocity(v->hull, glm::dvec3(pitchRate, 0.0, 0.0));
    v->applyAeroForce(0.01, nullptr);
}

/* An Arm column prints "-" wherever its family has no line of action, never the 0.00 a
   real reading also prints (#560). The bench has to dash the same way or its row invites
   exactly the misread the prints were built to refuse. */
static void armCell(char *buf, size_t n, bool valid, double val) {
    if(!valid) { snprintf(buf, n, "%6s", "-"); return; }
    snprintf(buf, n, "%6.3f", val);
}

/* One row of the table, in the shape --drag-log prints so a reader can put the two
   side by side. Printed, not pinned: the pins below name the formulas. */
static void report(Vehicle *v, double speed, double alpha, double beta) {
    char sm[16];
    if(v->lastStaticValid) { snprintf(sm, sizeof sm, "%+.3f", v->lastStaticMargin); }
    else { snprintf(sm, sizeof sm, "-"); }
    char aSide[16], aBody[16], aCpL[16], aForm[16];
    armCell(aSide, sizeof aSide, v->lastSideArmValid, v->lastSideArm);
    armCell(aBody, sizeof aBody, v->lastBodyArmValid, v->lastBodyArm);
    armCell(aCpL, sizeof aCpL, v->lastCpLArmValid, v->lastCpLArm);
    armCell(aForm, sizeof aForm, v->lastFormArmValid, v->lastFormArm);
    printf("[sweep] v %6.1f  alpha %6.1f  beta %5.1f  rho %7.5f  Mach %5.3f"
           "  L %10.2f N  D %10.2f N  Fright %10.2f N  |tau| %10.2f Nm"
           "  A %6.3f Cd %5.3f  Profile %6.4f  Induced %7.4f  CdAtot %7.4f"
           "  CpL %6.3f  FormCp %6.3f  CLa %8.3f  SM %8s  SideCdA %7.3f  SideCp %6.3f"
           "  BodyCdA %+7.3f  BodyCp %+6.3f"
           "  SideArm %s  BodyArm %s  CpLArm %s  FormArm %s\n",
           // Fright: the PILOT'S-right force component, read straight from the field
           // --drag-log prints rather than re-deriving it here (renamed from "Side" so it
           // cannot be read as the SideCdA= bill two columns over; +x is the pilot's LEFT,
           // so this is the negative of the along-+x term this row used to print).
           speed, alpha, beta, v->lastDragRho,
           v->lastAirV / (v->lastAirA > 0.0 ? v->lastAirA : 1.0),
           v->lastFlowLift, v->lastFlowDrag,
           v->lastAeroRight,
           glm::length(v->lastAeroTorque),
           v->lastDragArea, v->lastDragCd, v->lastSurfCdA, v->lastInducedCdA,
           v->lastSurfCdA + v->lastInducedCdA
               + v->drag_cd * v->lastDragCd * v->lastDragArea,
           v->lastCpLever, v->lastFormCpLever, v->lastLiftSlope, sm,
           v->lastSideCdA, v->lastSideCpLever,
           v->lastBodyCdA, v->lastBodyCpLever,
           aSide, aBody, aCpL, aForm);
}

/* --- the grid (#655) -------------------------------------------------------
   One 8 m^2 wing panel (span 4 m, chord 2 m, 0.1 m thick: the shipped `wing` def's
   proportions) hung 2 m aft of the pod's centre, plus a 2 m^2 elevator 2 m further aft
   and neutral. The pins are hand-checkable off the def's numbers:
     q       = 0.5 rho v^2, with rho read back off the pass (test_drag pins the profile)
     CL(a,M) = liftSlopeMach(6.0, M) x alpha, drooping past stall_angle 0.35 rad
     Profile = drag_cd x surfaceFormCdA(planform, edge, 0.01+wave, 1.0, 0.01+wave, ...)
     Induced = drag_cd x S x CL^2 / (pi x 0.8 x AR),  AR = span^2/S = 16/8 = 2
*/
static void test_surface_sweep() {
    printf("== the aero bench: one wing over a grid of alpha / beta / Mach ==\n");
    Bench b = mkBench();
    Part *wing = mkPlate(b.defs, "wing", 20.0, 2.0, 0.05, 1.0);
    setSurface(b.defs.back(), 8.0, true);
    b.v->attachMode(wing, 0, AttachMode::Down);
    Part *elev = mkPlate(b.defs, "elevator", 5.0, 1.0, 0.05, 1.0);
    setSurface(b.defs.back(), 2.0, false);
    /* Both plates hang off the POD along -Z, at the same rotation -- but the tab is
       attached with a 3 m offset, so its chord interval clears the wing's and the two
       stay TWO lifting systems (#556). Stack attachments touch by construction, and
       panes whose chord intervals touch join one system: without the offset this hull
       is ONE system of planform 10 m2 and AR 1.6, and the wing's induced bill drops 20%
       -- pinned for itself in test_lift_system_merge. */
    b.v->attachMode(elev, 0, AttachMode::Down, 0.0, 3.0);
    launch(b);

    /* The tab is its own system with liftArea > 0, and it carries control_area, so its
       angle is the stick alone -- the airframe's own angle of attack never loads it
       (#454's other half). At alpha 0 with a neutral tab there is no lift anywhere. */
    const double speeds[4] = { 50.0, 100.0, 250.0, 500.0 };
    const double alphas[7] = { -20.0, -10.0, 0.0, 10.0, 20.0, 30.0, 45.0 };
    const double betas[2] = { 0.0, 15.0 };
    for(double sp : speeds) {
        for(double al : alphas) {
            for(double be : betas) {
                fly(b.v, sp, al, be);
                report(b.v, sp, al, be);
            }
        }
    }

    const double cdMul = b.v->drag_cd;   // --drag-cd: the bill multiplier, 1.2 by default
    /* Both plates are 0.1 m thick: the wing is 4 m span x 2 m chord = 8 m2 with 0.2 m2
       of edge, the tab 2 m x 2 m = 2 m2 with another 0.2 m2. PartDef::meshEdgeArea is
       thickness x chord, and meshThicknessToChord is what wave cd reads -- both plates
       here are t/c 0.05, so they charge the same cd per m2. */
    const double S = 8.0, St = 2.0, edge = 0.4;   // planforms, and both edges together

    /* ---- pins at 100 m/s (Mach 0.30: under the transonic band, so no wave drag and
       the slope correction is the Prandtl-Glauert factor alone). */
    fly(b.v, 100.0, 0.0, 0.0);
    const double rho = b.v->lastDragRho;
    CHECK_TRUE(rho > 0.0, "the bench hull is in air");
    const double q = 0.5 * rho * 100.0 * 100.0;
    /* At zero angle of attack a surface pays ONLY its chordwise profile cd: the
       out-of-plane share and the edge share are both zero. cd x (8 + 2) x 0.01,
       exactly, for the two plates together. */
    CHECK_NEAR(b.v->lastSurfCdA, cdMul * (S + St) * 0.01, 1e-12,
               "alpha 0: a surface's shape bill is its profile cd on its planform");
    CHECK_NEAR(glm::length(b.v->lastLiftForce), 0.0, 1e-12,
               "alpha 0 with a neutral tab: no lift anywhere");
    CHECK_NEAR(b.v->lastInducedCdA, 0.0, 0.0, "no lift, so no induced bill");
    /* The hull column: the pod box is 1 x 1 m seen nose-on and its cd is the authored
       forward anchor. The union and the 3-anchor blend both run here, so this is the
       silhouette column's pin (#463/#478). */
    CHECK_NEAR(b.v->lastDragArea, 1.0 * 1.0, 1e-9, "the pod's silhouette nose-on");
    CHECK_NEAR(b.v->lastDragCd, 0.35, 1e-9, "the pod's cd as it faces the flow");

    fly(b.v, 100.0, 10.0, 0.0);
    const double m100 = 100.0 / b.v->lastAirA;
    const double cl100 = 6.0 / std::sqrt(1.0 - m100 * m100);
    const double a10 = 10.0 * std::numbers::pi / 180.0;
    const double cl10 = cl100 * a10;
    CHECK_NEAR(glm::length(b.v->lastLiftForce), q * S * cl10, q * S * 1e-9,
               "lift = q S CL, CL = PG-corrected slope x alpha");
    CHECK_NEAR(b.v->lastInducedCdA,
               cdMul * S * cl10 * cl10 / (std::numbers::pi * 0.8 * 2.0), 1e-9,
               "the induced bill is the SYSTEM's: CL^2/(pi e AR) at AR = span^2/S");
    /* A lifting surface at incidence pays for its lift twice over: once as inducedCd,
       and again as surfaceFormCdA's out-of-plane share, cd_side sin^2(alpha) on its
       planform. Both go as alpha^2, so neither one is a corner case: at 10 deg this
       hull bills 0.36 m2 of sin^2 share beside 1.84 m2 of induced, and on the shipped
       skiff at its 5 deg trim it bills 0.219 m2 against 0.340 m2 of induced --
       two thirds of it. Nothing says the overlap is wrong (a plate at incidence really
       does both), but the split is a choice, and drag.h's comment on it disclaims only
       an alpha-LINEAR term. Pinned so that folding one into the other is a decision
       someone makes rather than a slip. */
    const double sa = std::sin(a10), ca = std::cos(a10);
    CHECK_NEAR(b.v->lastSurfCdA,
               cdMul * ((S + St) * (0.01 * ca * ca + 1.0 * sa * sa)), 1e-12,
               "the alpha^2 shape share rides alongside the induced bill");
    const double overlap = cdMul * (S + St) * sa * sa;
    const double induced = cdMul * S * cl10 * cl10 / (std::numbers::pi * 0.8 * 2.0);
    CHECK_TRUE(overlap > 0.1 * induced && overlap < induced,
               "the sin^2 share is the SAME ORDER as the induced bill it overlaps");

    /* Sideslip costs a HORIZONTAL wing its EDGE, not its planform (#559): at beta 15
       the out-of-plane share is still zero and only the two plates' edges (thickness x
       chord, 0.3 m2 together) get charged. */
    fly(b.v, 100.0, 0.0, 15.0);
    const double cb = std::cos(15.0 * std::numbers::pi / 180.0);
    CHECK_NEAR(b.v->lastSurfCdA,
               cdMul * ((S + St) * 0.01 * cb * cb + edge * 1.0 * (1.0 - cb * cb)),
               1e-12, "beta charges a plate its EDGE, not its planform (#559)");
    fly(b.v, 100.0, 0.0, 60.0);
    const double cb60 = std::cos(60.0 * std::numbers::pi / 180.0);
    CHECK_NEAR(b.v->lastSurfCdA,
               cdMul * ((S + St) * 0.01 * cb60 * cb60 + edge * 1.0 * (1.0 - cb60 * cb60)),
               1e-12, "and still only its edge at beta 60 -- 8 m2 of wing never appears");

    /* Past the stall angle the curve droops by a cosine, and that is also what turns
       the surface's share of the static margin negative (#487's band). alpha 30 deg
       sits inside 0.35..0.70 rad. */
    fly(b.v, 100.0, 30.0, 0.0);
    const double m30 = 100.0 / b.v->lastAirA;
    const double cl30 = 6.0 / std::sqrt(1.0 - m30 * m30);
    const double a30 = 30.0 * std::numbers::pi / 180.0;
    const double droop = (a30 - 0.35) / 0.35;
    const double clStalled = cl30 * 0.35 * std::cos(droop * std::numbers::pi * 0.5);
    CHECK_NEAR(glm::length(b.v->lastLiftForce), q * S * clStalled, q * S * 1e-9,
               "past stall the slope force droops by a cosine");
    fly(b.v, 100.0, 45.0, 0.0);
    CHECK_NEAR(glm::length(b.v->lastLiftForce), 0.0, 1e-12,
               "past twice the stall angle the wing makes no lift at all");

    /* Mach 1.51 is past the band's high edge: the slope becomes thin-airfoil
       4/sqrt(M^2-1), which is NOT a multiple of the authored 6.0 any more, and the
       section starts paying wave cd on top of its 0.01 profile cd. Read back rather
       than derived, because the point of the bench is that the law's regime edges are
       VISIBLE from here. */
    fly(b.v, 500.0, 5.0, 0.0);
    const double m5 = 500.0 / b.v->lastAirA;
    CHECK_TRUE(m5 > kSupersonicMach, "500 m/s on this body is past the band");
    const double a5 = 5.0 * std::numbers::pi / 180.0;
    const double cl5 = 4.0 / std::sqrt(m5 * m5 - 1.0);
    const double q5 = 0.5 * b.v->lastDragRho * 500.0 * 500.0;
    CHECK_NEAR(glm::length(b.v->lastLiftForce), q5 * S * cl5 * a5, q5 * S * 1e-9,
               "supersonic lift uses the thin-airfoil slope, not the authored 6.0");
    /* Wave cd comes from EACH section's own thickness-to-chord, off its own mesh box --
       both plates here are 0.1 m thick on a 2 m chord, so t/c 0.05 and one cd. Nothing
       to author: being thin is the fix (#543 A5b). */
    const double wave = waveCd(0.1 / 2.0, m5);
    CHECK_TRUE(wave > 0.0, "a supersonic section pays wave cd");
    CHECK_NEAR(b.v->lastSurfCdA,
               cdMul * ((S + St) * ((0.01 + wave) * std::cos(a5) * std::cos(a5)
                                    + 1.0 * std::sin(a5) * std::sin(a5))),
               1e-12, "wave cd joins each plate's own profile cd, by its own t/c");
    /* The hull's blunt-body cd never moves with Mach -- the other half of #635. Read at
       alpha 0, because the 3-anchor blend DOES move with alpha: at alpha 5 the same
       hull reads 0.357, and that is the anchors mixing, not the Mach. */
    fly(b.v, 500.0, 0.0, 0.0);
    CHECK_NEAR(b.v->lastDragCd, 0.35, 1e-12,
               "a blunt body's cd is Mach-blind: the same 0.35 at M 1.5 as at M 0.3");

    /* The stability columns: both surfaces sit aft of the COM, so the airframe is
       stable, and the margin is the slope-weighted mean station behind it. */
    fly(b.v, 100.0, 5.0, 0.0);
    CHECK_TRUE(b.v->lastStaticValid, "the bench quotes a static margin at all");
    CHECK_TRUE(b.v->lastStaticMargin > 0.0,
               "an all-aft airframe has a POSITIVE static margin");
    CHECK_TRUE(b.v->lastLiftSlope > 0.0, "and it is stiff inside the linear range");
    fly(b.v, 100.0, 35.0, 0.0);
    CHECK_TRUE(!b.v->lastStaticValid || b.v->lastLiftSlope < 40.0,
               "inside the droop the stiffness collapses, it does not hold");
    teardown(b);
}

/* THE LIFTING-SYSTEM MERGE, and what it does to the induced bill (#556/#562). Two
   near-identical hulls -- same pod, same 8 m2 wing, same 2 m2 tab, same 0.1 m plates.
   The merged one hangs the tab off the wing's trailing edge, where stack attachments
   touch by construction, so the two panes form ONE lifting system of planform 10 m2
   and AR 1.6. The split one stacks the tab on the pod with a 3 m offset, which clears
   the intervals: TWO systems, an 8 m2 wing at AR 2 and a 2 m2 tab at AR 2. The tab is
   neutral in both, so it makes no lift in either, and yet the wing's induced bill is
   20% cheaper for having a tab hung off it: CL_sys divides the wing's lift by the
   MERGED planform and AR_sys uses it too. Pinned as the law now is, because whether
   that is right is a #562 question, and changing the answer should move a test. */
static void test_lift_system_merge() {
    printf("== one tab, merged with the wing versus standing alone ==\n");
    Bench merged = mkBench();
    Part *mw = mkPlate(merged.defs, "wing", 20.0, 2.0, 0.05, 1.0);
    setSurface(merged.defs.back(), 8.0, true);
    merged.v->attachMode(mw, 0, AttachMode::Down);
    Part *mt = mkPlate(merged.defs, "elevator", 5.0, 1.0, 0.05, 1.0);
    setSurface(merged.defs.back(), 2.0, false);
    merged.v->attachMode(mt, 1, AttachMode::Down);          // off the wing: intervals touch
    launch(merged);

    Bench split = mkBench();
    Part *sw = mkPlate(split.defs, "wing", 20.0, 2.0, 0.05, 1.0);
    setSurface(split.defs.back(), 8.0, true);
    split.v->attachMode(sw, 0, AttachMode::Down);
    Part *st = mkPlate(split.defs, "elevator", 5.0, 1.0, 0.05, 1.0);
    setSurface(split.defs.back(), 2.0, false);
    split.v->attachMode(st, 0, AttachMode::Down, 0.0, 3.0);  // 3 m aft: two systems
    launch(split);

    fly(merged.v, 100.0, 10.0, 0.0);
    const double aInd = merged.v->lastInducedCdA;
    fly(split.v, 100.0, 10.0, 0.0);
    const double bInd = split.v->lastInducedCdA;
    printf("[merge] wing + tab as ONE system  Induced %8.4f m2\n", aInd);
    printf("[merge] wing + tab as TWO systems Induced %8.4f m2\n", bInd);
    const double m100 = 100.0 / merged.v->lastAirA;
    const double cl10 = 6.0 / std::sqrt(1.0 - m100 * m100) * (10.0 * std::numbers::pi / 180.0);
    const double clSys = 8.0 * cl10 / 10.0;   // the wing's lift over the merged planform
    const double cdi = clSys * clSys / (std::numbers::pi * 0.8 * (16.0 / 10.0));
    CHECK_NEAR(aInd, merged.v->drag_cd * 8.0 * cdi, 1e-9,
               "a merged system bills the wing CL_sys^2/(pi e AR) at the MERGED planform");
    CHECK_TRUE(aInd < 0.85 * bInd,
               "a neutral tab under a wing makes its induced bill 15%+ cheaper (#562)");
    teardown(merged);
    teardown(split);
}

/* THE INDUCED SUM IS OVER MAGNITUDES. #494 closed by billing a trimmed surface's
   download into the system's induced drag, and the way it went in is a sum of |F|:
   vehicle.h's AeroLiftSample::lift is glm::length(flift), applyInducedDrag adds those
   and squares the total. Squaring a sum of magnitudes has no room for a surface that
   pushes DOWN, so the tab's 12 deg buys the same inflated bill whether it is lifting the
   airframe or unloading it -- and the unloading case is the one a nose-heavy trim is in:
   LESS net lift through the same speed, MORE induced drag than the same airframe with
   the tab neutral. Whether CL_sys should be signed, per-sheet, or this is a decision
   nobody has written down, so the shape of the current answer is pinned here and a
   change to it should move these pins. */
static void test_induced_sum_is_sign_blind() {
    printf("== the same tab lifting, neutral, and downloading ==\n");
    Bench b = mkBench();
    Part *w = mkPlate(b.defs, "wing", 20.0, 2.0, 0.05, 1.0);
    setSurface(b.defs.back(), 8.0, true);
    b.v->attachMode(w, 0, AttachMode::Down);
    Part *t = mkPlate(b.defs, "elevator", 5.0, 1.0, 0.05, 1.0);
    setSurface(b.defs.back(), 2.0, false);
    b.v->attachMode(t, 1, AttachMode::Down);          // off the wing: ONE system
    launch(b);

    const double trim12 = glm::degrees(0.21);         // what res/ships/skiff_trim.json authors
    auto shot = [&](double trim) {
        t->trimDeg = trim;
        fly(b.v, 100.0, 10.0, 0.0);
        return std::make_pair(b.v->lastInducedCdA, glm::length(b.v->lastLiftForce));
    };
    const auto neu = shot(0.0);
    const auto up = shot(trim12);
    const auto dn = shot(-trim12);
    printf("[sigblind] tab neutral   Induced %8.4f m2   net L %10.2f N\n"
           "[sigblind] tab +12 deg   Induced %8.4f m2   net L %10.2f N\n"
           "[sigblind] tab -12 deg   Induced %8.4f m2   net L %10.2f N\n",
           neu.first, neu.second, up.first, up.second, dn.first, dn.second);
    /* Which authored sign lifts is the MOUNT's business (drag.h::controlDeflectionSign
       flips it per rig), so name the two shots by what they do to the airframe. */
    const double lLoad = std::max(up.second, dn.second);
    const double lUnload = std::min(up.second, dn.second);
    printf("[sigblind] the tab's own force %9.2f N; the bill goes %+.1f%% from neutral, "
           "identically in both directions\n", 0.5 * (lLoad - lUnload),
           100.0 * (dn.first / neu.first - 1.0));
    /* Mirror-image deflections, bit-identical bill: the law cannot tell a download from
       an upload, because the sum it squares took the absolute value first. */
    CHECK_NEAR(up.first, dn.first, 0.0, "the induced bill is blind to the tab's sign");
    CHECK_TRUE(lUnload < neu.second && neu.second < lLoad,
               "and yet one sign loads the airframe and the other unloads it");
    /* THE PARADOX, pinned: unloading the airframe costs it induced drag. */
    CHECK_TRUE(lUnload < 0.75 * neu.second,
               "a downloading tab takes a quarter of the airframe's lift off");
    CHECK_TRUE(dn.first > 2.0 * neu.first,
               "and more than DOUBLES its induced bill doing it (#494's cross term)");
    teardown(b);
}

/* #1219: THE HINGE HAS A TRAVEL TIME. Same pod-and-tab rig as the curve below, but
   with an authored hinge rate, because the curve's rigs are instant on purpose. What is
   under test here is the difference between where the law WANTS the plate and where its
   actuator can be this substep:
     - the hinge moves rate x h per pass, and the AIR answers the angle it is standing
       in, not the angle the demand pointed at;
     - it arrives at the stop and sits there exactly -- no overshoot, no chatter (a rate
       limiter that rings is a new excitation on the axis it is smoothing);
     - the max-rate witness (--drag-log's maxrate=) is the rate itself, and nothing more;
     - a released tab travels home, and on the way it is still a deflected plate -- it
       bills force at the angle it is at. That half is the deliberate behaviour change:
       "no command, no force" was true because the plate was home the instant the command
       left; with a travel time, it is home a fifth of a second later. */
static void test_hinge_travel() {
    printf("== a control surface cannot arrive faster than its hinge (#1219) ==\n");
    Bench b = mkBench();
    Part *tab = mkPlate(b.defs, "elevator", 5.0, 1.0, 0.05, 1.0);
    setSurface(b.defs.back(), 2.0, false);
    const double rate = glm::radians(60.0);    // 1.0472 rad/s: 0.6 deg per 10 ms pass
    b.defs.back().hinge_rate = rate;
    b.v->attachMode(tab, 0, AttachMode::Down);
    launch(b);

    fly(b.v, 100.0, 0.0, 0.0);
    const double q = 0.5 * b.v->lastDragRho * 100.0 * 100.0;
    const double slope = liftSlopeMach(6.0, 100.0 / b.v->lastAirA);
    const double St = 2.0;
    const double h = 0.01;                    // fly()'s substep
    const double step = rate * h;

    /* Command the whole travel through trim (the curve rig's lever) and hold it there. */
    tab->trimDeg = glm::degrees(0.35);
    fly(b.v, 100.0, 0.0, 0.0);
    printf("[hinge] rate %.1f deg/s, h %.3f s, one step %.4f rad of a 0.35 stop\n",
           glm::degrees(rate), h, step);
    CHECK_NEAR(std::fabs(tab->controlDefl), step, 1e-12,
               "one substep of a 60 deg/s hinge is 0.6 deg, whatever the demand asked for");
    CHECK_NEAR(glm::length(b.v->lastLiftForce),
               q * St * liftCurve(slope, step, 0.26), q * St * 1e-9,
               "and the air bills the angle the plate is IN, not the angle it was asked");

    int toStop = 1;
    double seen = step;
    while(toStop < 200) {
        fly(b.v, 100.0, 0.0, 0.0);
        ++toStop;
        const double now = std::fabs(tab->controlDefl);
        CHECK_TRUE(now <= 0.35 + 1e-15, "the hinge never passes its travel stop");
        CHECK_TRUE(now >= seen - 1e-15, "and never steps back while the demand holds");
        seen = now;
        if(now >= 0.35) { break; }
    }
    printf("[hinge] %d substeps of %.1f ms to hardover (%.3f s)\n", toStop, 1000.0 * h,
           toStop * h);
    CHECK_NEAR(std::fabs(tab->controlDefl), 0.35, 1e-15,
               "arrival is exact: the slew clamps to the target instead of ringing");
    CHECK_TRUE(toStop >= 33 && toStop <= 35,
               "0.35 rad at 1.0472 rad/s is 0.334 s, and that is what it took");
    fly(b.v, 100.0, 0.0, 0.0);
    CHECK_NEAR(std::fabs(tab->controlDefl), 0.35, 1e-15,
               "and it stays at the stop while the demand holds, not one tick off");

    /* The witness --drag-log prints as maxrate= (#1219 could only be measured with a
       temporary printf before). Zero it, fly a substep where nothing moves, and it says
       0; fly the return and it says the hinge rate, never more. */
    tab->controlHingeRateMax = 0.0;
    fly(b.v, 100.0, 0.0, 0.0);
    CHECK_NEAR(tab->controlHingeRateMax, 0.0, 1e-15, "a held plate has no hinge rate");
    tab->controlHingeRateMax = 0.0;
    tab->trimDeg = 0.0;                       // let go
    fly(b.v, 100.0, 0.0, 0.0);
    CHECK_NEAR(tab->controlHingeRateMax, glm::degrees(rate), 1e-9,
               "the fastest the hinge can move is the rate it was authored with");
    CHECK_NEAR(std::fabs(tab->controlDefl), 0.35 - step, 1e-12,
               "released, it starts home: one step off the stop, not home at once");
    CHECK_NEAR(glm::length(b.v->lastLiftForce),
               q * St * liftCurve(slope, 0.35 - step, 0.26), q * St * 1e-9,
               "and a returning plate is still a deflected plate -- it bills force on the "
               "way, which it could not do when it teleported");

    int home = 1;
    while(home < 200) {
        fly(b.v, 100.0, 0.0, 0.0);
        ++home;
        if(tab->controlDefl == 0.0) { break; }
    }
    printf("[hinge] %d substeps back to neutral\n", home);
    CHECK_TRUE(tab->controlDefl == 0.0 && tab->controlHinge == 0.0,
               "and once it is home the cheap path is back: neutral, and no force");
    CHECK_NEAR(glm::length(b.v->lastLiftForce), 0.0, 1e-12,
               "a home, uncommanded tab contributes exactly nothing, as before");
    teardown(b);
}

/* THE STICK CURVE. A pod and one elevator, flown at alpha 0 with a standing trim, so
   the only lift anywhere is the tab's deflection force and lastLiftForce IS its
   magnitude. Swept over the whole travel, the force is NOT monotone: it peaks at
   stall_angle and is gone by twice that, and the shipped travel stop (0.35 rad) sits
   PAST the peak (0.26 rad). What a player pays for that is in the pins below. */
static void test_surface_authority_curve() {
    printf("== a control surface's authority over its own travel ==\n");
    Bench b = mkBench();
    Part *elev = mkPlate(b.defs, "elevator", 5.0, 1.0, 0.05, 1.0);
    setSurface(b.defs.back(), 2.0, false);
    b.v->attachMode(elev, 0, AttachMode::Down);
    launch(b);

    fly(b.v, 100.0, 0.0, 0.0);
    const double q = 0.5 * b.v->lastDragRho * 100.0 * 100.0;
    const double slope = liftSlopeMach(6.0, 100.0 / b.v->lastAirA);
    const double St = 2.0;

    printf("[curve] travel stop %6.2f deg, stall angle %6.2f deg, q %8.1f Pa\n",
           glm::degrees(0.35), glm::degrees(0.26), q);
    const int kN = 36;
    for(int i = 0; i <= kN; i++) {
        const double frac = -1.0 + 2.0 * i / kN;
        elev->trimDeg = glm::degrees(frac * 0.35);
        fly(b.v, 100.0, 0.0, 0.0);
        const double f = glm::length(b.v->lastLiftForce);
        const double d = std::fabs(elev->trimDeg) * std::numbers::pi / 180.0;
        CHECK_NEAR(f, q * St * liftCurve(slope, d, 0.26), q * St * 1e-9,
                   "the tab's force is the lift law read on its commanded deflection");
        printf("[curve] defl %+7.2f deg  F %9.2f N\n", elev->trimDeg, f);
    }

    /* Three named points on that curve. The rig sign flips the deflection's sign for
       a mount, not its magnitude, so force magnitudes are what this curve means. */
    auto tabForce = [&](double deflRad) {
        elev->trimDeg = glm::degrees(deflRad);
        fly(b.v, 100.0, 0.0, 0.0);
        return glm::length(b.v->lastLiftForce);
    };
    const double fPeak = tabForce(0.26);
    const double fStop = tabForce(0.35);
    const double fTrim12 = tabForce(glm::radians(12.0));
    /* THE FINDING, pinned: full travel is not full authority. The stop sits past the
       peak, so the last 26% of the stick's throw pulls 14% WEAKER, and a surface
       trimmed at 12 deg -- which is what res/ships/skiff_trim.json authors -- has 6%
       more authority available at the stop. Both halves are the surface's own Cl: the
       bench cannot price what that costs a flying airframe, and no in-game readout
       shows surface lift at all (#655), so the [ctrl] row's deflection columns are the
       only place a pilot or a case can see the difference. */
    CHECK_TRUE(fStop < fPeak, "the travel stop sits PAST peak authority (#503's droop)");
    CHECK_NEAR(fStop / fPeak, 0.8557, 1e-3,
               "at the stop the surface makes 85.6% of its own peak force");
    CHECK_NEAR(fStop / fTrim12, 1.0625, 1e-3,
               "from a 12 deg trim, full travel buys 6.2% more force");

    /* The hinge is invisible to the SHAPE bill as well (#506's other half, and the
       bigger half: the hull-union side is what that issue names). The surface form-drag
       pass reads the flow against the plate's AUTHORED axes -- vehicle.cpp's flowLocal
       against plateNormal -- never against the deflection, so a tab hard over at 20 deg
       still meets the flow chordwise as far as its bill is concerned. Pinned as the law
       now IS, loudly: 15 kN of tab force, and the same 0.024 m2 of shape drag it pays
       sitting neutral. A tab turned 20 deg broadside is turning 2 x sin^2(20) = 0.24 m2
       of plate, which at this q is another ~1.5 kN the airframe never pays. */
    elev->trimDeg = 0.0;
    fly(b.v, 100.0, 0.0, 0.0);
    const double profNeutral = b.v->lastSurfCdA;
    CHECK_NEAR(profNeutral, b.v->drag_cd * St * 0.01, 1e-12,
               "a neutral tab's shape bill is its profile cd on its planform");
    elev->trimDeg = glm::degrees(0.35);
    fly(b.v, 100.0, 0.0, 0.0);
    printf("[curve] tab shape bill: %8.4f m2 neutral, %8.4f m2 hard over, while its "
           "force goes 0 -> %9.2f N\n", profNeutral, b.v->lastSurfCdA, fStop);
    CHECK_NEAR(b.v->lastSurfCdA, profNeutral, 1e-12,
               "a tab hard over bills the SAME shape drag as a neutral one (#506)");

    /* Trim cannot reach the reversal region: controlCommandFrac clamps the command to
       one full travel, so an over-large authored trim saturates at the stop rather
       than driving the tab past twice its stall angle, where liftCurve reverses and
       the stick would run backwards. (The loader also refuses max_deflection >= 2x
       stall_angle for a NEW def -- shipdef.cpp.) */
    CHECK_NEAR(tabForce(glm::degrees(0.55)), fStop, 1e-9,
               "trim past the travel stop saturates at the stop, it does not reverse");
    teardown(b);
}

/* THE ENERGY HOOKS A HEATING MODEL CAN READ (#1090 grew the second one). #553 (no
   reentry heat), #554 (no structural limits / max Q) and #728 (heat as a mechanic,
   parked) are all open, and there is no temperature or damage state anywhere in the
   codebase -- so the question is what the smallest credible version would read.
   There are now two per-part figures the sim keeps every substep:
     - A SURFACE's number is exact, per part, per substep: q and v and CdA are already
       per-surface since #483/#730, so a heat rating could be authored per part today.
       The pin below is the arithmetic itself -- watts = drag_cd x q x CdA x v.
     - A BODY pays an ACCOUNTED share, not a local bill: the hull's form drag is
       billed ONCE on the union at one cp (#463/#514), and #1090 splits that bill by
       the #945 partition -- Part::formVis/formCdA/formDragWatts, refreshed every
       billed substep, chart HITS included. A reentering capsule -- all hull, no
       surfaces -- reports watts through that trio now rather than the 0 W this test
       used to pin as the hole. What the trio does NOT do is turn power into heat:
       the share is an accounting of what the air takes, and depositing some of it in
       a material is still #553's open law. The pins below lock the ACCOUNTING: the
       credits sum to exactly the bill the force pays on.
   The v^3 row is the sizing number. 20 km up on this body (rho = 1.225 e^-2.5 = 0.109),
   the 8 m2 wing's watts run 0.20 MW at 300 m/s, 7.07 MW at 1000 m/s and 48.9 MW at
   2000 m/s -- 25 kW/m2, 0.88 MW/m2 and 6.1 MW/m2. The whole ship drags 2.9 kN, 31.7 kN
   and 122 kN there, and both halves of that power are now booked somewhere: the
   surfaces locally, the hull by credit. Whatever a rating turns out to be, that is the
   order of number it has to answer. */
static void test_heat_hooks() {
    printf("== the energy hook a heating model would read, and what it misses ==\n");
    Bench b = mkBench();
    /* #635: fit the pod's SUPERSONIC anchors so every partition pin this loop makes
       runs with the two anchor sets DIFFERENT. The same pins pass trivially while
       cdSup == cd (23 of the 89 shipped parts are still like that -- the ones with no
       anchor set), which is exactly why they are worth making here: a consumer that
       skips the mix, mixes at the wrong Mach, or mixes the wrong column reddens now
       rather than when the catalogue is fitted. */
    PartDef &podDef = b.defs.back();
    podDef.drag_forward_sup = 0.70;
    podDef.drag_side_sup = 1.40;
    podDef.drag_backward_sup = 1.80;
    Part *wing = mkPlate(b.defs, "wing", 20.0, 2.0, 0.05, 1.0);
    setSurface(b.defs.back(), 8.0, true);
    b.v->attachMode(wing, 0, AttachMode::Down);
    Part *elev = mkPlate(b.defs, "elevator", 5.0, 1.0, 0.05, 1.0);
    setSurface(b.defs.back(), 2.0, false);
    b.v->attachMode(elev, 0, AttachMode::Down, 0.0, 3.0);
    launch(b);

    const double speeds[3] = { 300.0, 1000.0, 2000.0 };
    double prevW = -1.0;
    bool sawBand = false, sawSup = false;   // #635: did the pins below leave the identity?
    for(double sp : speeds) {
        /* 20 km up on this body: rho = 1.225 x e^-2.5. placeShip again because the
           column is a profile, not one flight. */
        b.v->placeShip(glm::dvec3(0.0, 0.0, 620000.0), glm::dmat3(1.0));
        /* Five substeps at the SAME flow direction: kSilFillNodes=1 spreads the
           cell's four corner fills over substeps 1..4 -- each of which looks the
           chart up BEFORE filling, so it bills its own exact pass -- and substep
           5 HITS. The hull pins below therefore run through the blended columns
           and the Part-copy path, not just the exact one (#1090's other half;
           test_drag's memo pins stop at the blend itself). */
        for(int shot = 0; shot < 5; shot++) { fly(b.v, sp, 0.0, 0.0); }
        const double q = 0.5 * b.v->lastDragRho * sp * sp;
        printf("[heat] v %7.1f  rho %8.5f  Mach %5.2f  q %11.1f Pa  "
               "hull CdA %6.3f m2  ship drag %11.1f N  -> W %11.1f  |  "
               "wing W %11.1f  tab W %10.1f  pod formW %10.1f  "
               "(per m2 of wing %10.1f W/m2)\n",
               sp, b.v->lastDragRho, sp / b.v->lastAirA, q,
               b.v->lastDragArea, b.v->lastFlowDrag, b.v->lastFlowDrag * sp,
               (double)b.v->parts[1]->aeroDragWatts, (double)b.v->parts[2]->aeroDragWatts,
               (double)b.v->parts[0]->formDragWatts,
               (double)b.v->parts[1]->aeroDragWatts / 8.0);
        /* The surface hook, exactly: drag_cd x q x (its own chordwise cd) x v. At
           alpha 0 a surface's whole bill is its chordwise cd -- its profile cd plus,
           past the sound bar, its own wave cd (#543 A5b), and induced is zero. */
        const double wv = waveCd(0.1 / 2.0, sp / b.v->lastAirA);
        CHECK_NEAR((double)b.v->parts[1]->aeroDragWatts,
                   b.v->drag_cd * q * ((0.01 + wv) * 8.0) * sp,
                   b.v->drag_cd * q * 0.08 * sp * 1e-6,
                   "a surface's watts are its own q x CdA x v, ready to integrate");
        /* ... and the hull's share, which used to be the HOLE this test existed to
           show: the ship's drag power (the aero force along the flow times v) is
           0.87 MW at 300 m/s, and the two surfaces booked only 0.25 MW of it while
           the pod -- all the hull -- kept nothing. #1090 closed the books: the
           partition columns ride onto the Part every billed substep, so here the
           pod (the whole hull: the union pass skips the two SURFACE plates) is
           credited the entire silhouette, and its watts are the hull's own bill --
           drag_cd x q x cdNum x v, at the cp's flow (the bench flies unrotating,
           so that flow is the COM's). The fields are float; the tolerance is
           float's, not the law's. */
        CHECK_TRUE(b.v->lastFlowDrag > 0.0, "the ship is definitely paying drag");
        CHECK_NEAR((double)b.v->parts[0]->formVis, b.v->lastDragArea,
                   b.v->lastDragArea * 1e-5,
                   "the pod is all the hull: its credit IS the whole silhouette");
        double sumCdA = 0.0, sumW = 0.0;
        for(Part *p : b.v->parts) { sumCdA += p->formCdA; sumW += p->formDragWatts; }
        CHECK_NEAR(sumCdA, b.v->lastDragCd * b.v->lastDragArea,
                   b.v->lastDragCd * b.v->lastDragArea * 1e-5,
                   "the credits sum to the cd numerator the force pays on (#1090)");
        CHECK_NEAR(sumW, b.v->drag_cd * q * b.v->lastDragCd * b.v->lastDragArea * sp,
                   b.v->drag_cd * q * b.v->lastDragCd * b.v->lastDragArea * sp * 1e-5,
                   "the hull's ALONG-FLOW drag power is fully booked by credit now "
                   "(#1090; this bench hull is exposed, so #947's normal watts are 0 here)");
        CHECK_NEAR(b.v->lastFormWatts, sumW, std::fabs(sumW) * 1e-5 + 1e-9,
                   "#1114: the body-card hold's criterion (the hull's whole bill) IS the "
                   "partition sum -- the product and the columns cannot drift apart");
        /* #635, with the anchors now different: the hull's cd is the REGIME JOIN of
           the two forward anchors (alpha 0 on the root part means c = +1, so partCd
           hits the forward anchor of whichever set), and the pod's credit column is
           billed at that same joined number. `machShip` is the free-stream Mach the
           [drag] row prints, which is the one the hull mixes at -- not the cp's local
           flow, and the bench flies unrotating so the two are equal anyway. */
        const double machShip = sp / b.v->lastAirA;
        const double mix = regimeMix(machShip);
        if(mix > 0.0 && mix < 1.0) { sawBand = true; }
        if(mix >= 1.0) { sawSup = true; }
        CHECK_NEAR(b.v->lastDragCd, mixAnchor(mix, 0.35, 0.70), 1e-5,
                   "#635: the hull cd IS the regime join of the two forward anchors");
        CHECK_NEAR((double)b.v->parts[0]->formCdA,
                   mixAnchor(mix, 0.35, 0.70) * b.v->lastDragArea,
                   b.v->lastDragArea * 1e-5,
                   "#635: the part's credit is billed at the MIXED cd, not the "
                   "subsonic one -- and still sums to the ship's number");
        CHECK_NEAR((double)b.v->parts[0]->aeroDragWatts, 0.0, 0.0,
                   "a body still folds no SURFACE watts: the hull share is the form trio, "
                   "so #730's sum-over-surfaces reading keeps its meaning");
        if(prevW > 0.0) {
            CHECK_TRUE((double)b.v->parts[1]->aeroDragWatts > 3.0 * prevW,
                       "the hook's number climbs faster than v^2, so a rating must be "
                       "a flux not a force");
        }
        prevW = (double)b.v->parts[1]->aeroDragWatts;
    }
    /* If this reddens, the loop above has quietly become the identity again -- one
       speed list change and every #635 pin above passes for the wrong reason. */
    CHECK_TRUE(sawBand, "one shot landed inside the 0.75..1.25 band (part-mixed cd)");
    CHECK_TRUE(sawSup, "and one landed past it (fully supersonic cd)");
    /* #947's anti-double-count, pinned away from the kernel excuse: at 30 deg
       ANGLE OF ATTACK a body's side strip is genuinely nonzero, so a zero here can
       only come from the discount -- the pod's credit equals its own shadow at
       every node to within the sum order (shoelace vs the union's strip sum,
       ~1e-16 of area), refused falls under the 1e-12 floor, and the crossflow law
       bills the fully exposed hull NOTHING: its flank is already paid once,
       axially. The fifth shot HITS, so this runs through the blended shadow/credit
       columns, where a lying column would show up. If this pin ever reddens,
       either the normal law and the union bill the same flank twice, or the #947
       shadow column is not the same polygon world as the credits. */
    b.v->placeShip(glm::dvec3(0.0, 0.0, 620000.0), glm::dmat3(1.0));
    for(int shot = 0; shot < 5; shot++) { fly(b.v, 800.0, 30.0, 0.0); }
    CHECK_TRUE(b.v->lastDragAlphaValid, "30 deg is a real angle for the pass");
    CHECK_NEAR(b.v->lastSideCdA, 0.0, 0.0,
               "a fully exposed hull pays no crossflow normal force, blended or not");
    teardown(b);
}

/* #1097: BODY LIFT -- the opt-in normal force on a body part's EXPOSED silhouette,
   and the partition that keeps it disjoint from #947. The fixture stacks three body
   parts along the stack axis, all parallel:

       pod   (root, 0.5 x 0.5 x 1.0, body_lift 0.6)  center z =  0.0
       shelter (2.0 x 2.5 x 0.2,    body_lift 0.6)   center z = -1.2
       tail  (0.1 x 0.1 x 1.5,      body_lift 0.6, drag_side 1) center z = -2.9

   At alpha 30 the travel direction is cos30 z - sin30 y, so shelter stands between
   the flow and tail, and tail's small shadow falls INSIDE shelter's (margin ~0.6 m
   at every chart node near 30 deg): tail bills no lift (visible = 0, the #1090
   column) and full side (refused = 1, the #947 block) -- the two laws' DISJOINT
   partition, pinned by counting recorded force vectors by kind at each mount. The
   three axes are parallel, so cos(a) factors out and the bill closes by #1090's
   identity sum(visible) == union:

       BodyCdA = drag_cd x 0.6 x cos(30) x lastDragArea -- EXACT even on memo HITS,
       because both sides ride the same columns.

   The recorded arms sit at the hull body's ORIGIN (Bullet keeps a rigid body's
   COM at its transform origin, and the root pod center is the bench's origin):
   pod 0, shelter -1.2, tail -2.9 -- the tail is both the ONLY side vector and
   the aftmost vector on the hull. And lastForceVecs accumulates across
   applyAeroForce calls (the tick loop clears it per substep, the applier does
   not), so each recording shot clears it by hand first.
   Since #1106 the arms sit at each part's PROJECTED CENTROID, not the bolt --
   but every box here is mount-centred, so its cp equals its mount EXACTLY and
   these pins read the same numbers as before (and stay blind to the arm;
   test_hull_lift_arm_is_the_projected_centroid is the one that is not). */
static void test_body_lift() {
    printf("== #1097: body lift -- sin cos kernel, opt-in, disjoint with #947 ==\n");
    Bench b = mkBench();
    launch(b);
    fly(b.v, 800.0, 30.0, 0.0);
    CHECK_NEAR(b.v->lastBodyCdA, 0.0, 0.0,
               "a hull with no body_lift authored lifts nothing (every hull the "
               "flight beds pinned before #1231 put liftbody sections in the palette; "
               "flight/1097-a now flies one of them)");
    CHECK_NEAR(b.v->lastBodyCpLever, 0.0, 0.0,
               "...and quotes no lever either");

    b.defs.front().body_lift = 0.6;   // the pod def (mkBench filled its drag anchors)
    Part *shelter = mkPlate(b.defs, "shelter", 200.0, 2.0, 2.5, 0.2);
    b.defs.back().body_lift = 0.6;
    b.v->attachMode(shelter, 0, AttachMode::Down);
    Part *tail = mkPlate(b.defs, "tail", 50.0, 0.1, 0.1, 1.5);
    b.defs.back().body_lift = 0.6;
    b.defs.back().drag_side = 1.0;    // #947 bills cn x strip: no anchor, no vector
    b.v->attachMode(tail, 1, AttachMode::Down);

    b.v->recordForceVecs = true;
    for(int shot = 0; shot < 3; shot++) { fly(b.v, 800.0, 30.0, 0.0); }
    b.v->lastForceVecs.clear();   // the counted shot: fresh vectors only
    fly(b.v, 800.0, 30.0, 0.0);
    CHECK_TRUE(b.v->lastDragAlphaValid, "30 deg is a real angle for the pass");
    const double a = 30.0 * std::numbers::pi / 180.0;
    CHECK_NEAR(b.v->lastBodyCdA,
               b.v->drag_cd * 0.6 * std::cos(a) * std::sin(a) * b.v->lastDragArea,
               b.v->drag_cd * 0.6 * b.v->lastDragArea * 1e-6,
               "BodyCdA = drag_cd x cl x cos x sin x union: the column bills the "
               "MAGNITUDE line -- the sin is folded in, like #947's strip -- so "
               "q x BodyCdA is the summed force's size; cos and sin factor out "
               "(parallel axes) and the visible column sums to the union (#1090), "
               "HITS included");
    CHECK_NEAR(b.v->lastSideCdA, b.v->drag_cd * 1.0 * 0.3, b.v->drag_cd * 1e-6,
               "only the hidden tail bills crossflow: refused 1 x strip 0.3 m2");
    /* #1105: that bill BY PART, which is the half the ship columns never showed. The
       audit dump and the part window read these two columns, so they are pinned here
       rather than eyeballed: sideRefused is the fraction of the part's OWN shadow the
       union hid, sideCdA what that leaves it to lever sideways.
         pod     exposed          -> refused 0, sideCdA 0 (the axial bill paid its flank)
         shelter partly hidden    -> refused > 0, sideCdA 0 -- refusal alone bills
                                     nothing: the normal coefficient is AUTHORED, and
                                     this def never got a drag_side
         tail    fully hidden     -> refused 1, sideCdA = the whole ship figure
       And the sum identity: the parts' sideCdA IS the SideCdA= a --drag-log row prints,
       so the readout and the force cannot drift apart. */
    Part *pPod = b.v->parts[0], *pShelter = b.v->parts[1], *pTail = b.v->parts[2];
    CHECK_NEAR((double)pPod->sideRefused, 0.0, 0.0,
               "the pod presents its whole shadow to this flow: refused 0 per part");
    CHECK_NEAR((double)pPod->sideCdA, 0.0, 0.0,
               "...and pays no normal force, per part exactly as per ship");
    CHECK_TRUE((double)pShelter->sideRefused > 0.05,
               "shelter hides part of its own shadow behind the pod -- the column "
               "measures the overlap, it does not bin it");
    CHECK_NEAR((double)pShelter->sideCdA, 0.0, 0.0,
               "a refused part with no authored drag_side bills nothing sideways: "
               "#947's cn is an anchor, not a default");
    CHECK_NEAR((double)pTail->sideRefused, 1.0, 1e-9,
               "the tail's 0.04 m2 shadow falls inside shelter's: fully refused");
    CHECK_NEAR((double)pTail->sideCdA, b.v->drag_cd * 1.0 * 0.3, b.v->drag_cd * 1e-6,
               "and it carries the whole crossflow bill, coefficient and strip included");
    double sumSide = 0.0;
    for(Part *p : b.v->parts) { sumSide += p->sideCdA; }
    /* The columns are float (part.h), the ship figure double: the tolerance is the
       storage's, not the law's -- same reasoning as #1090's watt pins above. */
    CHECK_NEAR(sumSide, b.v->lastSideCdA, b.v->lastSideCdA * 1e-6,
               "the per-part column SUMS to the ship's SideCdA= (#1105's readout and "
               "the force are the same number)");
    printf("[side-part] pod refused %.3f side %.4f | shelter %.3f / %.4f | "
           "tail %.3f / %.4f | ship SideCdA %.4f SideCp %+.2f\n",
           (double)pPod->sideRefused, (double)pPod->sideCdA,
           (double)pShelter->sideRefused, (double)pShelter->sideCdA,
           (double)pTail->sideRefused, (double)pTail->sideCdA,
           b.v->lastSideCdA, b.v->lastSideCpLever);
    // The lever is the FORCE-weighted centroid arm (a bare-coefficient weighting
    // would be the arm of nothing once parts see different flows or axes). Same
    // cl/cos/sin on both lifting mounts here, so the weights reduce to the
    // cached visible areas: visPod x 0 + visShelter x (-1.2) over their sum.
    const double visPod = (double)b.v->parts[0]->formVis;
    const double visShel = (double)b.v->parts[1]->formVis;
    CHECK_TRUE(visPod > 0.0 && visShel > 0.0,
               "pod fully seen, shelter partly -- the middle of the partition");
    CHECK_NEAR(b.v->lastBodyCpLever, -1.2 * visShel / (visPod + visShel), 1e-5,
               "BodyCp = force-weighted arm of the two lifting mounts; the hidden "
               "tail bills no lift and cannot pull the lever");
    /* #1373: SideArm, on a rig whose one crossflow vector sits ON the axis. A
       crossflow force is perpendicular to that axis, so its lever IS the station
       SideCp prints and the two columns agree -- the case where the new column adds
       nothing, pinned as such. The tanker broadside bed agrees the same way on every
       numeric row its log prints; no count or max is quoted from it because its print
       gate is wall-clock and both move between runs. What DOES separate there is the
       shipped Arm (0.042 m on its first row) against the offset-magnitude formula this
       replaced (1.48 m). The two columns part company once a family's offsets run
       partly ALONG its force: test_hull_only_build_answers_the_pair below, and the
       flight/947-a rows where SideCp -0.19 rides SideArm 0.66 (t=39.8) and -1.82 rides
       2.30 (t=59.8). */
    CHECK_NEAR(b.v->lastSideArm, std::fabs(b.v->lastSideCpLever), 1e-9,
               "on-axis rig: the only crossflow vector sits at the tail's mount and "
               "a crossflow force is perpendicular to that axis, so |Cp| and Arm are "
               "one number");
    CHECK_TRUE(b.v->lastSideArmValid,
               "and the family has a line of action to quote: one vector, its whole bill "
               "surviving as a net force, so the column prints rather than dashes");

    /* The kind-count partition, at the mounts: TWO body-lift vectors (pod, shelter),
       ZERO at tail; ONE side vector and it is the aftmost. */
    int nlift = 0, nside = 0;
    double liftRz[2] = { 0.0, 0.0 };
    glm::dvec3 liftSum(0.0), liftTau(0.0);
    for(const Vehicle::ForceVec &fv : b.v->lastForceVecs) {
        if(fv.kind == Vehicle::kForceBodyLift) {
            nlift++;
            if(nlift <= 2) { liftRz[nlift - 1] = fv.pos.z; }
            liftSum += fv.vec;
            liftTau += glm::cross(fv.pos, fv.vec);
        } else if(fv.kind == Vehicle::kForceSide) {
            nside++;
            CHECK_NEAR(fv.pos.z, -2.9, 1e-5,
                       "the only crossflow vector sits at the hidden tail's mount");
        }
    }
    CHECK_TRUE(nlift == 2, "body lift at the two exposed mounts, not at the hidden one");
    CHECK_TRUE(nside == 1, "crossflow normal at the hidden mount only: #947 acts "
                           "where the union refused, and on this hull that is the "
                           "tail alone (complementary gates -- see the middle case "
                           "below for both laws on one part)");
    CHECK_NEAR(liftRz[0], 0.0, 1e-5, "pod mount arm (the hull origin)");
    CHECK_NEAR(liftRz[1], -1.2, 1e-5, "shelter mount arm");

    /* #1373: the same family's LEVER, as its torque over its own force. Both vectors
       share one direction here, so it reduces to |rbar x Lhat| with rbar the station
       BodyCp prints: 1.0764 m of nose station against 0.9322 m of turning arm, the
       0.866 factor being sin of the angle between the nose and the lift direction at
       THIS rig's alpha. A column that prints only the nose component is short by a
       factor that moves with attitude -- #1373's complaint, on a bench with nothing
       off-axis at all. Recomputed from the recorded vectors, so it is the definition
       being checked rather than a second estimate of it. */
    CHECK_NEAR(b.v->lastBodyArm, glm::length(liftTau) / glm::length(liftSum), 1e-9,
               "BodyArm = |this family's torque| / |this family's force|, over the "
               "vectors the pass recorded for it");
    CHECK_NEAR(b.v->lastBodyArm,
               std::fabs(b.v->lastBodyCpLever) * glm::length(glm::cross(
                   glm::dvec3(0.0, 0.0, 1.0), liftSum / glm::length(liftSum))), 1e-5,
               "and on this axis-bound rig that is the Cp station times the sine of "
               "the angle the lift makes with the nose");

    /* #1387: the same quotient for the AXIAL family, recomputed from the vectors this
       pass recorded -- kForceDrag is the hull union's along-flow force at cp, kForceSurfDrag
       each surface's own planform bill at its mount. CpLArm is that union vector's lever
       alone; FormArm is the family FormCp= describes: the union vector plus every planform
       force. Two things make this rig the right bench for the definition:
       - the hull pays ONE axial vector, so CpLArm is |r x Fhat| of a single force and no
         partition can move it;
       - the bench does not rotate, so every axial force here lies along ONE line: the
         family's net force IS its bill sum (ratio exactly 1) and #1373's relative floor
         cannot bite. Only w x r (#483) can point two of them apart, which is what the
         rate rows of flight/1373-a are for.
       What the columns say here is the whole reason they exist: CpL= is dot(r, nose) and
       this force points along the flow, so the station is the offset that turns nothing. */
    glm::dvec3 hullF(0.0), hullTau(0.0), formF(0.0);
    int nHullAxial = 0, nSurfAxial = 0;
    for(const Vehicle::ForceVec &fv : b.v->lastForceVecs) {
        if(fv.kind != Vehicle::kForceDrag && fv.kind != Vehicle::kForceSurfDrag) {
            continue;
        }
        formF += fv.vec;
        if(fv.kind == Vehicle::kForceDrag) {
            hullF += fv.vec;
            hullTau += glm::cross(fv.pos, fv.vec);
            nHullAxial++;
        } else {
            nSurfAxial++;
        }
    }
    CHECK_TRUE(nHullAxial == 1,
               "one union axial vector, not one per body part: the silhouette is the "
               "ship's, and it spells itself for that reason (#1353)");
    CHECK_TRUE(nSurfAxial == 0,
               "this rig's pod, shelter and tail are all BODY parts -- no lifting surface "
               "pays planform drag here, so FormArm's family has nothing beyond the union "
               "vector. The with-surfaces case is pinned in "
               "test_the_force_list_closes_on_the_aero_columns, where the hull bills "
               "every aero kind");
    CHECK_TRUE(glm::length(hullF) > 0.0 && glm::length(formF) > 0.0,
               "both axial families bill, so both columns print rather than dash");
    CHECK_TRUE(b.v->lastCpLArmValid && b.v->lastFormArmValid,
               "and one line of action each: a non-rotating bench leaves net force == "
               "bill sum, so neither floor touches them");
    CHECK_NEAR(b.v->lastCpLArm, glm::length(hullTau) / glm::length(hullF), 1e-9,
               "CpLArm = |the union axial torque| / |that force|, over the vector the "
               "pass recorded -- the definition, not a second estimate of it");
    CHECK_NEAR(b.v->lastFormArm, b.v->lastCpLArm, 1e-12,
               "and with no planform bill aboard the two axial columns are one number, "
               "which is what the shipped tanker's polar does too (both 0.243918378 at "
               "alpha 60)");
    /* The reason the column exists, on a bench with nothing off-axis in it: CpL= is
       dot(r, nose) and this force points ALONG the flow, so the station is the component
       of the offset that turns nothing. Here it is exactly twice the lever, the factor
       being the sine the station cannot carry. */
    CHECK_TRUE(b.v->lastCpLArm < 0.6 * std::fabs(b.v->lastCpLever),
               "CpL overstates the axial lever by the sine of the flow angle: on this "
               "rig the station is -1.08 m and the lever that bought the torque is "
               "0.54 m, so reading a pitch claim off CpL= is off by a factor 2 while "
               "the rig still sits on the nose axis");
    printf("[1387] CpL %+.4f CpLArm %.4f | FormCp %+.4f FormArm %.4f | axial vectors "
           "%d hull + %d surf\n",
           b.v->lastCpLever, b.v->lastCpLArm, b.v->lastFormCpLever, b.v->lastFormArm,
           nHullAxial, nSurfAxial);

    /* Direction and magnitude in one: the two vectors share one ahat (parallel
       axes, same local flow at a non-rotating bench), so their sum must be the
       UNIT ahat x (q x BodyCdA) -- leeward, up-ish at belly-into-flow. flowHat
       is fly()'s velocity direction itself: production's uhat is vp/|vp|, the
       same vector. */
    const glm::dvec3 flowHat = flowDirection(a, 0.0, glm::dvec3(1, 0, 0),
                                             glm::dvec3(0, 1, 0), glm::dvec3(0, 0, 1));
    const glm::dvec3 ahat = glm::dvec3(0.0, 0.0, 1.0) - flowHat * std::cos(a);
    CHECK_NEAR(glm::length(ahat), std::sin(a), 1e-12, "sin lives in ahat");
    const double q = 0.5 * b.v->lastDragRho * 800.0 * 800.0;
    // The column already carries the sin, so the force rides the UNIT direction.
    const glm::dvec3 want = (ahat / std::sin(a)) * (q * b.v->lastBodyCdA);
    CHECK_NEAR(glm::length(liftSum - want), 0.0, q * b.v->lastBodyCdA * 1e-6,
               "sum(body lift vectors) = (ahat/sin) x q x BodyCdA: perpendicular to "
               "the FLOW (not #947's perp), leeward, and |sum| = q x BodyCdA -- the "
               "column is a force meter, like SideCdA");
    CHECK_NEAR(glm::dot(liftSum, flowHat), 0.0, q * b.v->lastBodyCdA * 1e-9,
               "perpendicular to the flow by construction: it does no work at a "
               "non-rotating bench");
    CHECK_TRUE(b.v->lastFlowLift > 0.0,
               "the hull now carries a perpendicular force with no wings aboard "
               "(Ld= picks it up automatically)");

    /* Axial travel: the kernel, not a guard, zeroes BOTH the force and the
       column. ahat = z - z x 1 is EXACTLY zero, and the folded sin makes the
       column read 0.00 there too -- which is the whole point of folding it in:
       the old column read a full bill beside a force of exactly nothing. */
    b.v->lastForceVecs.clear();
    fly(b.v, 800.0, 0.0, 0.0);
    CHECK_NEAR(b.v->lastBodyCdA, 0.0, 0.0,
               "axial: q x BodyCdA sizes the force at 0, honestly, because the "
               "force IS 0 there");
    double axialLift = 0.0;
    for(const Vehicle::ForceVec &fv : b.v->lastForceVecs) {
        if(fv.kind == Vehicle::kForceBodyLift) { axialLift += glm::length(fv.vec); }
    }
    CHECK_NEAR(axialLift, 0.0, 0.0, "zero axial force exactly: the sin lives in ahat");

    /* #1105's readout at alpha 0. The tail is STILL hidden -- refused measures the
       union, not the bill -- but the flow runs along its own axis, so the strip kernel
       folds to zero and nothing is billed, here or per ship. What these pins hold is the
       OUTCOME: the card may show a part that hid something, but it may not show a
       crossflow figure the ship column does not carry. They do NOT pin WHERE sideCdA is
       written: at exactly alpha 0 the kernel zeroes before the perp2 gate can matter, so
       hoisting the write up beside refused leaves this bench green (measured). The sum
       identity pin above is the one that guards that placement. */
    CHECK_TRUE((double)pTail->sideRefused > 0.5,
               "hidden at alpha 0 too: the hides column does not blink just because "
               "the law declined to bill");
    CHECK_NEAR((double)pTail->sideCdA, 0.0, 0.0,
               "sliding axis-first: no normal force, so no side CdA either");
    CHECK_NEAR(b.v->lastSideCdA, 0.0, 0.0,
               "and the ship column reads the same zero -- the sum still holds");

    /* THE MIDDLE CASE (#1097 review): complementary GATES are not one shared
       area measure -- the #947 strip and the #1097 silhouette are different
       numbers for the same box -- so a HALF-SHIELDED part with both anchors
       authored takes both normal forces at once. That sum is a decision, so
       pin it: author the shelter's drag_side and re-shoot 30 deg. The shot
       now records a side vector AT THE SHELTER MOUNT too (its refused share,
       beside the tail's whole refused shadow), while the two lift vectors
       stand untouched. Neither law hands material to the other. */
    b.defs[1].drag_side = 1.0;   // the shelter def
    b.v->lastForceVecs.clear();
    fly(b.v, 800.0, 30.0, 0.0);
    int nB_lift = 0, nB_side = 0, shelterSide = 0;
    for(const Vehicle::ForceVec &fv : b.v->lastForceVecs) {
        if(fv.kind == Vehicle::kForceBodyLift) { nB_lift++; }
        else if(fv.kind == Vehicle::kForceSide) {
            nB_side++;
            if(std::fabs(fv.pos.z + 1.2) < 1e-5 && glm::length(fv.vec) > 0.0) {
                shelterSide++;
            }
        }
    }
    CHECK_TRUE(nB_side == 2, "refused billing now sits at the tail AND the shelter");
    CHECK_TRUE(shelterSide == 1,
               "the half-shielded shelter bills crossflow ON TOP of its body lift: "
               "the partition gates the fractions, it does not make the two laws "
               "take turns over one part (different area measures, drag.h)");
    CHECK_TRUE(nB_lift == 2, "and its body lift stands: 30 deg visible share lifted");
    CHECK_TRUE(b.v->lastSideCdA > b.v->drag_cd * 0.3,
               "SideCdA grew past the tail-only 0.3 m2 by the shelter's refused "
               "share of its own strip");

    /* Signed anchor: flipping body_lift negates the bill and swings the push to
       the windward side. (Mounting the part INVERTED instead -- flipping the
       axis, not the anchor -- must leave the force alone: cosA and ahat flip
       together. Same shot, negated anchors:) */
    b.defs.front().body_lift = -0.6;
    b.defs[1].body_lift = -0.6;   // the shelter def (Part::def is const; the deque
                                  // that owns it is not, and refs into it are stable)
    b.v->lastForceVecs.clear();
    fly(b.v, 800.0, 30.0, 0.0);
    CHECK_NEAR(b.v->lastBodyCdA,
               -b.v->drag_cd * 0.6 * std::cos(a) * std::sin(a) * b.v->lastDragArea,
               b.v->drag_cd * 0.6 * b.v->lastDragArea * 1e-6,
               "cl is signed: the bill negates");
    glm::dvec3 flipSum(0.0);
    for(const Vehicle::ForceVec &fv : b.v->lastForceVecs) {
        if(fv.kind == Vehicle::kForceBodyLift) { flipSum += fv.vec; }
    }
    CHECK_NEAR(glm::length(flipSum + liftSum), 0.0,
               q * std::fabs(b.v->lastBodyCdA) * 1e-6,
               "and the force negates: the same ahat, the opposite side");
    /* THE DIFFICULTY KNOB (roadmap 3.5's revert policy, --hull-lift-scale). It multiplies
       the authored anchor where the bill is struck, so it must behave as a switch and not
       as a second law: at 0 the hull lifts not at all while EVERY OTHER column keeps the
       number it had, and at 2 the same law bills exactly twice. Both halves are pinned
       because the knob's whole claim is that it changes nothing else -- R1 opts hull
       families into body_lift one family at a time, and this scalar is how any of them can
       be turned off without reverting the anchors, the band files or the airframes. The
       force and the CLa/SM slope are scaled by the same number at the same place
       (vehicle.cpp's `blift`), which is why the pair pinned above stays a pair under it. */
    const double bill1 = b.v->lastBodyCdA;       // the negated-anchor bill
    const double side1 = b.v->lastSideCdA;
    const double area1 = b.v->lastDragArea;
    const double cd1 = b.v->lastDragCd;
    const double slope1 = b.v->lastLiftSlope;
    const double sm1 = b.v->lastStaticMargin;
    /* What each def's authored anchor is at this instant -- the signed-anchor part of
       this test has already flipped some of them, so the pin compares against what was
       there, not against a literal. */
    const std::vector<double> authoredLift = [&] {
        std::vector<double> v;
        for(const PartDef &d : b.defs) { v.push_back(d.body_lift); }
        return v;
    }();
    b.v->hull_lift_scale = 0.0;
    b.v->lastForceVecs.clear();
    fly(b.v, 800.0, 30.0, 0.0);
    CHECK_NEAR(b.v->lastBodyCdA, 0.0, 0.0,
               "hull_lift_scale 0: the hull bills no normal force at all, to the bit");
    int hullVecs = 0;
    for(const Vehicle::ForceVec &fv : b.v->lastForceVecs) {
        if(fv.kind == Vehicle::kForceBodyLift) { hullVecs++; }
    }
    CHECK_TRUE(hullVecs == 0,
               "and the force ledger holds no hull-lift entry, not a zero-sized one");
    CHECK_NEAR(b.v->lastSideCdA, side1, side1 * 1e-12,
               "the crossflow bill is untouched by it");
    CHECK_NEAR(b.v->lastDragArea, area1, area1 * 1e-12,
               "...and so is the silhouette the hull stops");
    CHECK_NEAR(b.v->lastDragCd, cd1, cd1 * 1e-12,
               "...and the cd blended over it, so the [drag] row reads the same hull");
    CHECK_NEAR(b.v->lastLiftSlope, 0.0, 0.0,
               "the SLOPE goes with the force: this bench has no lifting surface, so its "
               "whole CLa is the hull's -- a knob that left it standing would have the log "
               "quote a lift slope and a static margin for a hull that bills nothing");
    CHECK_TRUE(!b.v->lastStaticValid,
               "and with no slope left anywhere the margin dashes rather than lying");
    b.v->hull_lift_scale = 2.0;
    fly(b.v, 800.0, 30.0, 0.0);
    CHECK_REL(b.v->lastBodyCdA, 2.0 * bill1, 1e-9,
              "hull_lift_scale 2 doubles the bill: one scalar on the anchor, not a "
              "re-fit of anything");
    /* THE PAIR ITSELF, at a scale where it is not zero. Without this line the only
       slope pin in the block is the scale-0 one, and the `wantsLift` gate makes that
       pin pass for ANY slope term -- at scale 0 nothing enters the slope sum at all,
       so a mutant that leaves bodyLiftSlopePerQ on the unscaled anchor bills twice
       the force while the log still quotes the 1x lift slope and static margin. That
       mutant survives 444 checks; only the e2e polar sees it. This is the check that
       belongs in the file whose comment claims the pair travels together. */
    CHECK_REL(b.v->lastLiftSlope, 2.0 * slope1, 1e-9,
              "and the slope doubles with the force -- the log cannot quote a lift "
              "slope the hull is not flying");
    CHECK_TRUE(b.v->lastStaticValid, "the static pair is back once the hull lifts");
    CHECK_NEAR(b.v->lastStaticMargin, sm1, std::fabs(sm1) * 1e-9 + 1e-12,
               "and it sits where it sat at 1x: this bench's only slope is the "
               "hull's, so one scalar on every term leaves the centre weighted by "
               "those terms alone. On a hull that ALSO carries surfaces the margin "
               "moves -- test_hull_lift_dial_walks_the_margin_with_surfaces pins the "
               "walk and prints it -- and that shift is the pylon test's question, "
               "not this bench's.");
    for(size_t i = 0; i < b.defs.size(); i++) {
        CHECK_NEAR(b.defs[i].body_lift, authoredLift[i], 0.0,
                   "the authored anchor is untouched: the scale is a runtime opinion "
                   "about the def, never a rewrite of it -- which is what lets a "
                   "family opt-in be reverted without touching content");
    }
    CHECK_NEAR(b.v->lastDragArea, area1, area1 * 1e-12,
               "still the same silhouette at 2x");
    b.v->hull_lift_scale = 1.0;
    /* THE SWEEP, not the law, is what empties these columns (#1105 review). Every early
       return in applyAeroForce -- drag_cd 0, no atmosphere, r <= 0 -- happens AFTER the
       pass-start sweep, so a substep that bills nothing must still show 0.00 / 0.00 on
       the card rather than last flown substep's "hides 93.5%  side 0.17 m2". drag_cd 0
       is the cheapest stand-in for all three, and without this pin deleting the two new
       sweep lines changed nothing anywhere: 203 checks and both UI cases stayed green. */
    b.v->drag_cd = 0.0;
    fly(b.v, 800.0, 30.0, 0.0);
    CHECK_NEAR((double)pTail->sideRefused, 0.0, 0.0,
               "no pass ran, so no measurement carried over");
    CHECK_NEAR((double)pTail->sideCdA, 0.0, 0.0,
               "...and no bill carried over either, on a hull that still has a card "
               "open in live air");
    CHECK_NEAR(b.v->lastSideCdA, 0.0, 0.0, "the ship column empties with them");
    b.v->recordForceVecs = false;
    teardown(b);
}

/* MOUNT-FLIP INVARIANCE, on its own bench (the review asked: the law's headline
   safety claim was tested only by flipping cl -- a different mechanism).
   Mounting a part INVERTED flips its +z to -z: cosA flips and ahat flips with
   it, so the FORCE is untouched; only the signed COLUMN turns with cosA, an
   inverted shelter's bill cancelling part of the pod's. Same script twice, the
   second hanging the identical box from the raw attach pose with pi of roll
   about x: same arm, same silhouette, opposite axis. */
static void test_body_lift_mount_flip_invariance() {
    printf("== #1097: an inverted mount flips cosA and ahat together, not the force ==\n");
    auto shot = [](Bench &b, glm::dvec3 *shelterLift, double *bcda,
                   double *visPod, double *visShel) {
        b.v->recordForceVecs = true;
        for(int s = 0; s < 3; s++) { fly(b.v, 800.0, 30.0, 0.0); }
        b.v->lastForceVecs.clear();
        fly(b.v, 800.0, 30.0, 0.0);
        *shelterLift = glm::dvec3(0.0);
        int at = 0;
        for(const Vehicle::ForceVec &fv : b.v->lastForceVecs) {
            if(fv.kind == Vehicle::kForceBodyLift
               && std::fabs(fv.pos.z + 1.2) < 1e-5) {
                *shelterLift = fv.vec;
                at++;
            }
        }
        CHECK_TRUE(at == 1, "exactly one body-lift vector at the shelter mount");
        *bcda = b.v->lastBodyCdA;
        *visPod = (double)b.v->parts[0]->formVis;
        *visShel = (double)b.v->parts[1]->formVis;
        b.v->recordForceVecs = false;
    };
    const double a = 30.0 * std::numbers::pi / 180.0;
    Bench up = mkBench();
    launch(up);
    Part *shUp = mkPlate(up.defs, "shelter", 200.0, 2.0, 2.5, 0.2);
    up.defs.front().body_lift = 0.6;
    up.defs.back().body_lift = 0.6;
    up.v->attachMode(shUp, 0, AttachMode::Down);
    glm::dvec3 liftUp; double bcdaUp, visPodUp, visShelUp;
    shot(up, &liftUp, &bcdaUp, &visPodUp, &visShelUp);

    Bench inv = mkBench();
    launch(inv);
    Part *shInv = mkPlate(inv.defs, "shelter", 200.0, 2.0, 2.5, 0.2);
    inv.defs.front().body_lift = 0.6;
    inv.defs.back().body_lift = 0.6;
    // The raw pose, not the node solve: same -1.2 m arm, +z flipped (pi about x).
    inv.v->attach(shInv, 0, glm::dvec3(0.0, 0.0, -1.2),
                  glm::dmat3(1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0));
    glm::dvec3 liftInv; double bcdaInv, visPodInv, visShelInv;
    shot(inv, &liftInv, &bcdaInv, &visPodInv, &visShelInv);

    CHECK_NEAR(visShelInv, visShelUp, 1e-4, "same symmetric box, same visible column");
    CHECK_NEAR(glm::length(liftInv - liftUp), 0.0, glm::length(liftUp) * 1e-9,
               "the shelter's lift force is UNCHANGED by the inverted mount: cosA "
               "and ahat flip together; only cl's sign moves the force (drag.h)");
    const double scale = up.v->drag_cd * 0.6;
    CHECK_NEAR(bcdaUp, scale * std::cos(a) * std::sin(a) * (visPodUp + visShelUp),
               scale * 1e-5, "upright: both bills add");
    CHECK_NEAR(bcdaInv, scale * std::cos(a) * std::sin(a) * (visPodInv - visShelInv),
               scale * 1e-5,
               "inverted: the COLUMN is axis-sign-aware even though the force is not "
               "-- the signed sum is a bill, not a vector meter (vehicle.h)");
    teardown(up);
    teardown(inv);
}

/* Body parts must not join the SURFACE machinery: no aeroLiftSamples, so
   Induced= cannot move, and no part carries a #730 aeroQ stamp. CLa used to
   be pinned out too; #1106 reversed THAT half on purpose -- the hull's own
   d(force)/d(alpha) now folds into the pair -- and the pin below names
   exactly how much, off the same frame's BodyCdA bill. */
static void test_body_lift_stays_out_of_the_surface_systems() {
    printf("== #1097/#1106: body lift moves no Induced; its slope joins CLa ==\n");
    Bench b = mkBench();
    Part *wing = mkPlate(b.defs, "wing", 20.0, 2.0, 0.05, 1.0);
    setSurface(b.defs.back(), 8.0, true);
    b.v->attachMode(wing, 0, AttachMode::Down);
    launch(b);
    fly(b.v, 300.0, 10.0, 0.0);
    CHECK_TRUE(b.v->lastInducedCdA > 0.0, "the wing is loaded and billing induced");
    const double ind0 = b.v->lastInducedCdA, cla0 = b.v->lastLiftSlope;
    b.defs.front().body_lift = 0.6;
    fly(b.v, 300.0, 10.0, 0.0);
    CHECK_TRUE(b.v->lastBodyCdA > 0.0, "and the pod is now lifting too");
    CHECK_NEAR(b.v->lastInducedCdA, ind0, ind0 * 1e-12,
               "Induced= is bit-identical: body parts never join a lifting system");
    /* #1113 grew the form* trio with the BILL's flow (lfCp at the cp) beside the
       credits so the part window's rows reconcile; #1114 moved that flow to its
       ship-level home (lastFormQ/lastFormMach) -- a ship figure repeated per part
       is how two cards started disagreeing about one hull. Either way the naming
       contract that comment
       above promised becomes a CHECK: the #730 aeroQ/aeroValid stamp is
       surface-only (tick.cpp's [surface] filter reads aeroValid; flight/730
       counts those rows). */
    Part *pod = b.v->parts[0];
    CHECK_TRUE(pod->aeroQ == 0.0f && !pod->aeroValid,
               "no body part carries the #730 surface stamp, now pinned not just said");
    CHECK_TRUE(b.v->parts[1]->formVis == 0.0f && b.v->parts[1]->formCdA == 0.0f,
               "and the reverse half: a lifting surface is not in the union bill");
    CHECK_TRUE(b.v->lastFormWatts > 0.0,
               "#1114: a billed pass stamps the hull criterion beside the columns");
    /* #1106: CLa moves, by the law's OWN derivative. The frame's BodyCdA
       column is D cl vis sinA cosA (the force meter), so D cl vis reads back
       off it, and d(sin a cos^2 a)/da = cos a (cos^2 a - 2 sin^2 a) does the
       rest. Same alpha, same frame, same visible column the force just billed:
       the wing carries lift_area so it is not in the silhouette set at all,
       and both shots run on a fresh table (exact passes), so whatever the
       pod's visible happens to be cancels between the two sides of this pin
       -- what is left is the fold, not a fudge. (2e-6, not 1e-12: the
       production slope is a central finite difference at eps 1e-3, whose
       truncation measures ~3e-7 relative here and scales as eps^2.) */
    const double a10 = 10.0 * std::numbers::pi / 180.0;
    const double s10 = std::sin(a10), c10 = std::cos(a10);
    const double hullWant = b.v->lastBodyCdA / (s10 * c10)
        * c10 * (c10 * c10 - 2.0 * s10 * s10);
    CHECK_NEAR(b.v->lastLiftSlope - cla0, hullWant, std::fabs(hullWant) * 2e-6,
               "#1106: CLa gains exactly the hull's d(lift)/d(alpha) (drag.h "
               "bodyLiftSlopePerQ -- the finite-differenced bodyLiftForce)");
    CHECK_TRUE(b.v->lastStaticValid, "and the pair still answers, wings and hull together");
    /* #1113 review, run LAST so no extra fly moves lastLiftSlope under the CLa pin:
       the BILL's flow (lastFormQ/lastFormMach since #1114, the cp's per #486) is
       pinned against the COM's. At zero spin the two coincide, so the identity pins
       the q's magnitude (and the pair is unswappable: ~4.6e4 Pa beside ~0.43). At
       20 rad/s the sweep separates the cp's flow from the COM's: this fixture's
       cp-COM lever is only ~5 cm, so the shift is ~0.6% of q -- comfortably over
       the 0.4% floor, and an exact-COM mutant sits at 0.0. (cp-vs-mount stays with
       the stamp-site comment and the 1090-a row closure -- the bench holds no cp
       vector to aim at.) */
    CHECK_REL(b.v->lastFormQ,
              0.5 * b.v->lastDragRho * b.v->lastAirV * b.v->lastAirV, 1e-5,
              "no spin: the bill's q IS the ship's dynamic pressure");
    CHECK_TRUE(b.v->lastFormMach > 0.1 && b.v->lastFormMach < 1.0,
               "subsonic Mach beside a ~4.6e4 Pa q: the pair cannot be swapped");
    const double w1 = pod->formDragWatts;
    CHECK_TRUE(w1 > 0.0, "the pod bills a real watt share, or the peak pin is vacuous");
    fly(b.v, 300.0, 10.0, 0.0);
    const double w2 = pod->formDragWatts;
    CHECK_NEAR((double)pod->formDragWattsPeak, (w1 > w2 ? w1 : w2), 0.0,
               "the peak folds in the same single pass as the surface one, and holds "
               "the worst billed run -- not just the last one");
    fly(b.v, 300.0, 10.0, 0.0, 20.0);  // 20 rad/s about the right axis
    const double comq = 0.5 * b.v->lastDragRho * b.v->lastAirV * b.v->lastAirV;
    CHECK_TRUE(std::fabs(b.v->lastFormQ - comq) > 0.004 * comq,
               "under rotation the bill's flow leaves the COM's: lfCp, not a COM "
               "stamp (the sweep term, #486)");
    teardown(b);
}

/* #1378, the other half of the dial -- the half the hull-only bench in
   test_body_lift cannot see. There, one scalar on every slope term leaves the centre
   those terms weight exactly where it was, and a reader could take that for a property
   of the dial. It is not: on a hull that ALSO carries surfaces the dial scales a
   SUBSET of the sum, so the weighted average moves. That is not a bug (it is the
   pylon test's question, roadmap 3.3), but it is also the one consequence of the knob
   that R1 has to weigh when it opts a winged hull family into body_lift -- so it is
   pinned here, in the one bench that has both kinds of slope, rather than left to
   prose that no mutation reddens.
   The merge is affine in the scale, which is what makes the walk PREDICTABLE rather
   than merely visible: LiftSlopeSum::add(const LiftSlopeSum &) folds the hull's
   dl/dm (vehicle.cpp hullSlope) into the surfaces' after the fact, so
       dl(k) = dlSurf + k x hullDl        dm(k) = dmSurf + k x hullDm
   and SM(k) = dm(k)/dl(k) follows from two shots at any two scales. The scale-0 shot
   is what separates the shares: the hull leaves the sum entirely (wantsLift gates it),
   so what stands is the wing's slope alone, billing still -- which a mutant that
   scaled the WHOLE sum would have to break.
   Fixture: the 100 kg pod opts in with body_lift 0.6 and an 8 m2 wing hangs aft of it,
   both lifting, at 300 m/s and 10 deg. */
static void test_hull_lift_dial_walks_the_margin_with_surfaces() {
    printf("== #1378: on a hull with surfaces, the dial walks the margin it shares ==\n");
    Bench b = mkBench();
    Part *wing = mkPlate(b.defs, "wing", 20.0, 2.0, 0.05, 1.0);
    setSurface(b.defs.back(), 8.0, true);
    b.defs.front().body_lift = 0.6;    // the pod def
    b.v->attachMode(wing, 0, AttachMode::Down);
    launch(b);
    fly(b.v, 300.0, 10.0, 0.0);
    CHECK_TRUE(b.v->lastStaticValid, "hull and wing answer the pair together");
    const double dl1 = b.v->lastLiftSlope, sm1 = b.v->lastStaticMargin;
    const double ind1 = b.v->lastInducedCdA;
    CHECK_TRUE(dl1 > 0.0 && sm1 > 0.0, "and this fixture is restoring, so the walk has a sign");

    /* The share the dial cannot touch. With the hull off the wing still bills, and
       bills the SAME: induced is out of the slope sum either way, and no surface
       joins the silhouette. */
    b.v->hull_lift_scale = 0.0;
    fly(b.v, 300.0, 10.0, 0.0);
    CHECK_TRUE(b.v->lastStaticValid,
               "the pair still answers with the hull off -- the wing's slope is enough");
    CHECK_NEAR(b.v->lastInducedCdA, ind1, ind1 * 1e-12,
               "the dial turns no induced bill: surfaces never enter the hull's scale");
    const double dlSurf = b.v->lastLiftSlope, smSurf = b.v->lastStaticMargin;
    const double hullDl = dl1 - dlSurf;
    CHECK_TRUE(hullDl > 0.0, "the hull carries a slope share this bench can separate");

    b.v->hull_lift_scale = 2.0;
    fly(b.v, 300.0, 10.0, 0.0);
    CHECK_REL(b.v->lastLiftSlope, dlSurf + 2.0 * hullDl, 1e-9,
              "at 2x only the hull's share doubles -- the wing's stays put to the bit");
    CHECK_NEAR(b.v->lastInducedCdA, ind1, ind1 * 1e-12, "...and its induced bill rides along");
    const double dmSurf = smSurf * dlSurf;
    const double dmHull = sm1 * dl1 - dmSurf;
    const double want = (dmSurf + 2.0 * dmHull) / (dlSurf + 2.0 * hullDl);
    CHECK_NEAR(b.v->lastStaticMargin, want, std::fabs(want) * 1e-9,
               "the walk is the affine merge, exactly: dm/dl with each share doubled "
               "only where the hull is a share");
    CHECK_TRUE(std::fabs(b.v->lastStaticMargin - sm1) > 1e-3,
               "and the margin MOVES here, where the hull-only bench's does not -- "
               "scale every slope term by one number and the centre holds; scale a "
               "subset of them and it walks");
    /* Quoted by docs/aero.md and the 1378-a case header: the figures those files
       print are these lines, not a hand-wave. */
    printf("   hull_lift_scale walk: SM %+.6f (0x) -> %+.6f (1x) -> %+.6f (2x)  |  "
           "CLa %.4f -> %.4f -> %.4f  |  hull share %.4f m2/rad\n",
           smSurf, sm1, b.v->lastStaticMargin, dlSurf, dl1,
           b.v->lastLiftSlope, hullDl);
    teardown(b);
}

/* #1106: A HULL-ONLY AIRFRAME answers the pair, and answers it where the force
   columns are honest zeros. One plate with body_lift hung 1.5 m aft of the pod
   and 1.2 m off the axis (coaxial, the pod would shadow it at alpha 0), no
   lifting surface anywhere: before #1106 this build read CLa 0.00 SM - and
   that was the whole story the VAB told. The mesh stays centred on the mount,
   so cp == mount: the recorded vector sits at its attach offset MINUS the
   compound COM the pass subtracts (attach happens before launch here, so the
   pod's 100 kg and the fairing's 50 kg put that COM at (0, 0.4, -0.5) and the
   fairing's moment arm at (0, 0.8, -1.0)). The 60-degree shots run at NEGATIVE
   alpha, where the fairing stands upwind of the pod and sees the air whole.
   The pair's slope numbers are checked against the law's own derivative; the
   margin against that derivative and the RECORDED arm, which is where the
   fold's lever claim actually lives. */
static void test_hull_only_build_answers_the_pair() {
    printf("== #1106: a hull-only build answers CLa/SM, force-free at alpha 0 ==\n");
    Bench b = mkBench();
    Part *fair = mkPlate(b.defs, "fairing", 50.0, 0.4, 0.4, 0.5);
    b.defs.back().body_lift = 0.6;
    b.v->attach(fair, 0, glm::dvec3(0.0, 1.2, -1.5), glm::dmat3(1.0));
    launch(b);
    fly(b.v, 300.0, 0.0, 0.0);
    CHECK_NEAR(b.v->lastBodyCdA, 0.0, 1e-12, "alpha 0: sin a bills no force yet");
    CHECK_TRUE(!b.v->lastBodyArmValid,
               "no lifting bill at all: the Arm has nothing to be the arm OF, so it "
               "refuses rather than arming a residue (#1373's 1e-9 floor; on shipped "
               "content flight/1380-b pins the same refusal at BodyCdA 1.7e-16)");
    CHECK_TRUE(b.v->lastStaticValid, "the pair still answers at alpha 0 -- it is a derivative");
    CHECK_REL(b.v->lastLiftSlope, b.v->drag_cd * 0.6 * 0.64, 2e-6,
              "CLa = drag_cd cl vis: the slope of sin a cos a at 0, on the "
              "0.8 x 0.8 m nose-on silhouette (2e-6: the eps 1e-3 finite "
              "difference truncates ~3e-7 here)");
    CHECK_NEAR(b.v->lastStaticMargin, 1.0, 1e-9,
               "SM = the -1.0 m moment arm, flipped: restoring, with no force aboard");
    /* Past 35.3 deg the sin cos law's own slope turns negative -- a hull
       parked there has a NEGATIVE lift slope, and now the pair says so
       instead of dashing. */
    const double a = -60.0 * std::numbers::pi / 180.0;
    const double s = std::sin(a), c = std::cos(a);
    fly(b.v, 300.0, -60.0, 0.0);
    const double vis = b.v->parts[1]->formVis;
    CHECK_TRUE(vis > 0.9, "upwind of the pod, the fairing sees the air whole");
    const double syn = c * (c * c - 2.0 * s * s);   // d(sin a cos^2 a)/dalpha
    const double szp = -s * (s * s - 2.0 * c * c);  // d(cos a sin^2 a)/dalpha
    const double dl = b.v->drag_cd * 0.6 * vis * syn;
    CHECK_REL(b.v->lastLiftSlope, dl, 2e-6,
              "CLa at -60 deg: the drooping slope of the same law, vis read off "
              "the frame's own visible column");
    // The one body-lift vector: arm, and the column that must agree with it.
    b.v->recordForceVecs = true;
    fly(b.v, 300.0, -60.0, 0.0);
    glm::dvec3 fpos(0.0);
    glm::dvec3 liftF(0.0), liftTau(0.0);
    int at = 0;
    for(const Vehicle::ForceVec &fv : b.v->lastForceVecs) {
        if(fv.kind == Vehicle::kForceBodyLift) {
            fpos = fv.pos;
            liftF += fv.vec;
            liftTau += glm::cross(fv.pos, fv.vec);
            at++;
        }
    }
    CHECK_TRUE(at == 1, "exactly one body-lift vector");
    CHECK_NEAR(fpos.x, 0.0, 1e-9, "the fixture is in the pitch plane");
    CHECK_NEAR(fpos.y, 0.8, 1e-9, "attach y minus the compound COM's y");
    CHECK_NEAR(fpos.z, -1.0, 1e-9, "attach z minus the compound COM's z: cp == mount");
    CHECK_NEAR(b.v->lastBodyCpLever, fpos.z, 1e-12,
               "single lifting part: the BodyCp column IS this vector's arm");
    /* #1373: how long that lever IS. This fixture sits 0.8 m ABOVE the COM as well as
       1.0 m aft of it, and the signed column quotes -1.00 -- the 0.80 is invisible to
       dot(r, nose) however the hull is pointed. The shipped chined lifting body is the
       same shape of story (liftbody_4m: 0.0225 m of nose component against 0.0437 m in
       the flow plane, so flight/1097-a prints BodyCp=+0.00 on twelve of thirteen rows
       while their torque is not zero), and #1369/#1380 cannot be closed from a column
       that cannot express the thing that happens. BodyArm is the family's torque over
       its own force, so recomputing it from the vectors the pass recorded is the pin:
       one vector here, hence |r x Fhat|. The two columns then DISAGREE by construction,
       and the size of the disagreement is this rig's geometry, not a second reading. */
    CHECK_TRUE(glm::length(liftF) > 0.0, "the fixture's body-lift force is nonzero");
    CHECK_TRUE(b.v->lastBodyArmValid,
               "one lifting vector, so its whole bill is its net force and the family "
               "has a line of action: the column prints here (0.1928 m), it does not dash");
    CHECK_NEAR(b.v->lastBodyArm, glm::length(liftTau) / glm::length(liftF), 1e-9,
               "BodyArm = |this family's torque| / |this family's force|, over the "
               "vectors the pass recorded for it");
    const double offMag = glm::length(fpos);
    printf("[1373] BodyCp %+.4f  BodyArm %.4f  |r| %.4f  r %+.2f %+.2f %+.2f\n",
           b.v->lastBodyCpLever, b.v->lastBodyArm, offMag, fpos.x, fpos.y, fpos.z);
    CHECK_TRUE(b.v->lastBodyArm <= offMag + 1e-9,
               "the turning arm is a projection of the offset, never longer than the "
               "offset itself. This bound is the sanity check, not the discriminator: "
               "on a one-part rig the bill-weighted-magnitude formula this replaced "
               "returns exactly |r| = 1.2806, so it clears this bound and the equality "
               "pin above (0.1928 = |r x Fhat|) is what refuses it");
    /* #1387 on the same bench, for the axial pair. A hull-only build pays no planform
       bill, so its two axial families ARE one family -- the union vector and nothing
       else -- and the two columns must agree to the last bit. The shipped tanker does
       the same (FormArm and CpLArm both 0.243918378 at alpha 60 on its posed polar); the
       xr2, whose wings pay planform drag, splits 0.178 from 0.113. A rig that cannot
       tell those two ships apart cannot tell the columns are separate levers. */
    int nHull = 0, nSurf = 0;
    glm::dvec3 dragF(0.0), dragTau(0.0), dragPos(0.0);
    for(const Vehicle::ForceVec &fv : b.v->lastForceVecs) {
        if(fv.kind == Vehicle::kForceDrag) {
            dragF += fv.vec;
            dragTau += glm::cross(fv.pos, fv.vec);
            dragPos = fv.pos;
            nHull++;
        } else if(fv.kind == Vehicle::kForceSurfDrag) {
            nSurf++;
        }
    }
    CHECK_TRUE(nHull == 1 && nSurf == 0,
               "hull-only: one axial vector and no surface planform force to mix into "
               "FormArm's family");
    CHECK_TRUE(b.v->lastCpLArmValid && b.v->lastFormArmValid,
               "the hull bills axial drag at -60 deg, so both columns print");
    CHECK_NEAR(b.v->lastCpLArm, b.v->lastFormArm, 1e-12,
               "one axial family, so one lever: the columns cannot quietly disagree "
               "about what belongs to FormArm");
    CHECK_NEAR(b.v->lastCpLArm, glm::length(dragTau) / glm::length(dragF), 1e-9,
               "CpLArm = |r x F| / |F| over the union axial vector the pass recorded");
    printf("[1387] hull-only at -60: CpL %+.4f CpLArm %.4f FormArm %.4f | cp r %+.3f "
           "%+.3f %+.3f |F| %.1f N\n",
           b.v->lastCpLever, b.v->lastCpLArm, b.v->lastFormArm, dragPos.x, dragPos.y,
           dragPos.z, glm::length(dragF));
    const double marginWant = (fpos.y * szp - fpos.z * syn) / syn;
    CHECK_REL(b.v->lastStaticMargin, marginWant, 2e-6,
              "SM carries the full slope VECTOR (the z-term tilts the lever too), "
              "about the same arm the force meter quotes");
    CHECK_TRUE(b.v->lastStaticMargin > 0.0, "and this fixture is still restoring");
    teardown(b);
}

/* #1106: THE ARM ITSELF, on a hull whose MATERIAL sits forward of its bolt.
   Every other fixture in this file is a mount-centred box, so cp == mount and
   the centroid law is invisible -- green AND blind. This one slides the mesh
   +0.8 m along +z while the collision box and pose stay identical, so mass,
   inertia and pivot are identical between the benches and every difference
   below is the cp. The shot flies at NEGATIVE alpha so the fairing stands
   upwind of the pod and sees the air whole (at +60 it hides in the pod's
   shadow -- measured vis 0.17 and, slid forward, 0.0: the wrong fixture to
   talk about arms on). At -60 deg the projection can only recover the
   IN-PLANE part of the slide: sin^2 x 0.8 = +0.6 m of nose arm and
   sin cos x 0.8 = -0.346 m of offset toward the pod's side. The along-flow
   part of the slide is unrecoverable from any silhouette -- that is
   #512's caveat, and pinning the exact sin^2 rather than the full 0.8 is what
   keeps the promise honest (a static mesh-box centre would "pass" here by
   promising an arm the projection never saw). The last pins move the SLOPE
   lever too: SM must shift by the lever ratio across the arm gap, or a fold
   that adds its slope at the bolt while the force acts at the cp keeps half
   the ticket undone with every arm pin green. */
static void test_hull_lift_arm_is_the_projected_centroid() {
    printf("== #1106: the arm is the projected centroid, not the bolt ==\n");
    auto shot = [](Bench &b, double *bodycp, glm::dvec3 *fpos, double *margin) {
        b.v->recordForceVecs = true;
        fly(b.v, 300.0, -60.0, 0.0);  // fresh table: the exact pass, products and all
        b.v->lastForceVecs.clear();
        fly(b.v, 300.0, -60.0, 0.0);
        CHECK_TRUE((double)b.v->parts[1]->formVis > 0.9, "the fairing is exposed");
        *bodycp = b.v->lastBodyCpLever;
        *margin = b.v->lastStaticMargin;
        int at = 0;
        for(const Vehicle::ForceVec &fv : b.v->lastForceVecs) {
            if(fv.kind == Vehicle::kForceBodyLift) { *fpos = fv.pos; at++; }
        }
        CHECK_TRUE(at == 1, "one body-lift vector on this hull");
        b.v->recordForceVecs = false;
    };
    Bench mid = mkBench();
    Part *fMid = mkPlate(mid.defs, "fairing", 50.0, 0.4, 0.4, 0.5);
    mid.defs.back().body_lift = 0.6;
    mid.v->attach(fMid, 0, glm::dvec3(0.0, 1.2, -1.5), glm::dmat3(1.0));
    launch(mid);
    double cpMid = 0.0, mMid = 0.0; glm::dvec3 posMid(0.0);
    shot(mid, &cpMid, &posMid, &mMid);

    Bench fwd = mkBench();
    Part *fFwd = mkPlate(fwd.defs, "fairing", 50.0, 0.4, 0.4, 0.5);
    for(glm::dvec3 &h : fFwd->body->hullVerts) { h += glm::dvec3(0.0, 0.0, 0.8); }
    fwd.defs.back().mesh_min += glm::dvec3(0.0, 0.0, 0.8);
    fwd.defs.back().mesh_max += glm::dvec3(0.0, 0.0, 0.8);
    fwd.defs.back().body_lift = 0.6;
    fwd.v->attach(fFwd, 0, glm::dvec3(0.0, 1.2, -1.5), glm::dmat3(1.0));
    launch(fwd);
    double cpFwd = 0.0, mFwd = 0.0; glm::dvec3 posFwd(0.0);
    shot(fwd, &cpFwd, &posFwd, &mFwd);

    const double a = -60.0 * std::numbers::pi / 180.0;
    const double s = std::sin(a), c = std::cos(a);
    const double syn = c * (c * c - 2.0 * s * s);   // d(sin a cos^2 a)/dalpha
    const double szp = -s * (s * s - 2.0 * c * c);  // d(cos a sin^2 a)/dalpha
    CHECK_NEAR(cpFwd - cpMid, 0.8 * s * s, 1e-6,
               "BodyCp moved by the in-plane part of the slide, sin^2 x 0.8: the "
               "lift lands 0.6 m further forward than the bolt (cf. #947's review: "
               "an arm must be real geometry, never an accident of the mount)");
    CHECK_NEAR(posFwd.z - posMid.z, 0.8 * s * s, 1e-6, "the force vector moved with it");
    CHECK_NEAR(posFwd.y - posMid.y, 0.8 * s * c, 1e-6,
               "and the in-plane offset toward the axis the same projection implies");
    /* THE SLOPE LEVER, the other half of #1106. Everything above moves the FORCE
       arm; a fold that kept adding its slope at the bolt (hullSlope.add(..., ri,
       ...) in vehicle.cpp) would pass every pin above and silently undo half the
       ticket. The slope vector's pattern is common to both benches up to each
       one's frozen visible -- same law, same alpha, fresh table -- and SM is a
       dm/dlabs RATIO, so visible cancels in the gap: the mid->fwd margin move
       must equal the hull-only bench's lever formula on the MEASURED arm gap.
       0.8 m of slide taking nearly half a metre off the restoring margin: a
       bolt-lever fold would leave the gap at zero and redden this. */
    const double dMarginWant = ((posFwd.y - posMid.y) * szp
                                - (posFwd.z - posMid.z) * syn) / syn;
    CHECK_REL(mFwd - mMid, dMarginWant, 2e-6,
              "SM moved with the cp, not with the bolt: the fold's lever is the "
              "same projected centroid the force acts at");
    CHECK_TRUE(std::fabs(dMarginWant) > 0.3,
               "the fixture separates the two levers by a measurable margin gap");
    /* Both benches get the identical two-shot script on a fresh table, so the
       counted shot is the exact pass in each and the difference above is pure
       geometry, not cache state. A HIT blends the product column bilinearly,
       which reproduces a linear function exactly but not sin^2 -- a few mm of
       wobble across a 5 deg cell, the same kind of wobble test_silhouetteMemo
       pins as EXPECTED for cpNum. What must never happen is the arm depending
       on whether this part happened to have been projected before (#1090's
       doctrine): hit or miss, both routes carry a centroid. */
    teardown(mid);
    teardown(fwd);
}

/* --- the shipped pair (#1107) -------------------------------------------------
   Every other body-lift pin here is about the LAW on a def this file authored. This
   one is about the CONTENT: every catalog part that opts in with body_lift, read out
   of res/data/parts.json, so the numbers are the ones the game bills.

   The pair is one hull part's two normal-force anchors -- the axial blend's drag_side
   share and body_lift -- and they have to be answered TOGETHER, because at mid alpha
   they push the same hull from two directions that are 90 deg apart. Three questions.
   The first two are ratios, so the fixture's area cancels; the third normalizes on
   A(90), so the box's 0.60 m of thickness is part of the answer there. The fixture IS a
   box -- mkBoxBody on the part's mesh extents -- so at low alpha it shows 2.4 m2 of
   thickness where the chined hull (#1231) would show 1.98. The anchors are area-free,
   which is what these three questions ask; the silhouette difference is #1141's, not
   this test's.

     BROADSIDE (alpha 90). The sin cos kernel is silent there (sin 90 = 1, cos 90 = 0),
       so the whole normal force is the axial blend: drag_cd x drag_side per unit q per
       unit broadside silhouette. A real flat plate's normal-force coefficient sits
       near 1.17-1.28; the model's own Newtonian guardrail (the +-3.0 body_lift bound
       in shipdef.cpp) puts the ceiling at 2.0.
     THE GLIDING CEILING. For this kernel L/D(alpha) = cl sin a cos a / (cdS sin^2 a +
       cdF cos^2 a), so the best glide is closed-form: cl / (2 sqrt(cdS x cdF)), at
       tan a = sqrt(cdF / cdS). A flat plate glides at about 1:1 -- an anchor that buys
       more than that is billing pressure on the windward face that the leeward face
       then has to give back as suction the plate cannot make. Note the closed form is
       half-elastic in cdF: moving that anchor re-solves cl, it does not leave it.
     THE NEWTONIAN HEADROOM. The pair's TOTAL force perpendicular to the part --
       D sin a + L cos a -- never exceeds a Newtonian plate's 2 qS on the part's own
       broadside silhouette (measured peak 1.21 qS at 80 deg). That is a headroom
       guard, NOT a per-alpha law: below ~15 deg the shipped part is ABOVE 2 sin^2 a
       (0.070 against 0.060 qS at 10 deg) because bodyLiftCdA bills the silhouette the
       part shows THIS instant, and this one shows 2.4 m2 of thickness edge-on. #1141
       decided to keep that: a plate has A(0) = 0, so the low-alpha overshoot IS the
       thickness the plate reference defines away, and sweeping the whole catalogue
       (74 body defs) showed that billing on the broadside instead would move up to
       3.3x of a slender part's hull lift -- onto the longest parts, which carry the
       longest lever to the centre of mass. The pins below freeze the shape so it
       cannot drift back through a well-meant "fix".

   liftbody_4m was authored 0.9 / 1.1 / 0.1 (cl / cdS / cdF): broadside 1.32, which is
   outside the plate band, and a 1.36 glide, a third over the plate ceiling -- the two
   halves were each picked, never against each other. Fitted as a pair: 0.65 / 1.0 /
   0.1 puts broadside at 1.20 (inside the band) and the glide at 1.03 (at the ceiling).
   The flight arc that rides these numbers is e2e flight/1097-a.

   This is the one test in the file that reads res/: it pins the shipped catalog, so a
   fixture copy of the anchors would pin nothing. The load is wrapped, because an
   uncaught throw here aborts the binary and silently loses every pin after it. */
static void test_the_lifting_body_pair_is_fitted() {
    printf("== #1107: the catalog's body_lift anchors, read off res/data/parts.json ==\n");
    PartsCatalog cat;
    try {
        cat = load_parts_catalog("res/data/parts.json");
    } catch(const std::exception &e) {
        /* Not "let it throw": the abort swallows every later pin in this binary and
           prints no "N checks, M failures" line, so a missing res/ would read as a
           crash rather than a red test. */
        printf("[pair] catalog load failed: %s\n", e.what());
        CHECK_TRUE(false, "res/data/parts.json loads (run from the repo root)");
        return;
    }
    /* #635 shipped state: the catalogue authors the second anchor set for its body
       parts -- 62 of 86, counted by the CHECK below rather than by this comment. The 24
       that do not are the lifting/steering surfaces (their
       regime cd is thickness-to-chord through waveCd), the chute (its own CdA term),
       gear, leg, ladder, the liftbody (its #1107 glide was solved as a PAIR against
       body_lift, which has no regime law), the barometer/thermometer sticks and the
       rcs cube (the puck measurement says nothing about them), and the virtual fuel
       link. Absent means "the subsonic anchor" (src/shipdef.h), never 0. */
    {
        /* The hull bills drag_cd x the anchor (src/vehicle.h, 1.2 by default), so the
           table in gen_parts.py holds PHYSICAL cd and the generator divides. If that
           division ever gets applied twice -- or not at all -- the shipped numbers sit
           off the measurement they cite by exactly 20%, and this is what says so. */
        const double cdMul = 1.2;
        /* And that literal is the game's, not this test's memory of it. gen_parts.py
           divides its PHYSICAL table by a python 1.2 it cannot see over here, so the
           two literals are only linked by this line. */
        CHECK_NEAR(cdMul, GameArgs{}.drag_cd, 1e-12,
                   "the bill multiplier here is the shipped --drag-cd default");
        const double anchorCap = 1.35 / cdMul;   // a real flat disc, not Newtonian's 2.0
        int declared = 0, surfacesWith = 0, cheaperSup = 0, overCap = 0;
        for(const PartDef &d : cat.parts) {
            if(d.drag_forward_sup > 0.0 || d.drag_side_sup > 0.0
               || d.drag_backward_sup > 0.0) { declared++; }
            if(d.lift_area > 0.0 || d.control_area > 0.0) {
                if(d.drag_forward_sup > 0.0 || d.drag_side_sup > 0.0
                   || d.drag_backward_sup > 0.0) { surfacesWith++; }
            }
            /* The rule is sup = max(subsonic, min(measured / cdMul, cap / cdMul)), so a
               part never gets CHEAPER by being faster, and never authors an anchor above
               the cap unless its own subsonic anchor already is. A transposed pair in
               the generator would break one of these and nothing else would notice. */
            if(d.dragForwardSup() < d.drag_forward
               || d.dragSideSup() < d.drag_side
               || d.dragBackwardSup() < d.drag_backward) { cheaperSup++; }
            const double capF = d.drag_forward > anchorCap ? d.drag_forward : anchorCap;
            const double capS = d.drag_side > anchorCap ? d.drag_side : anchorCap;
            const double capB = d.drag_backward > anchorCap ? d.drag_backward : anchorCap;
            if(d.dragForwardSup() > capF + 1e-9 || d.dragSideSup() > capS + 1e-9
               || d.dragBackwardSup() > capB + 1e-9) { overCap++; }
        }
        printf("[pair] %d of %d catalogued parts declare supersonic cd anchors\n",
               declared, (int)cat.parts.size());
        CHECK_TRUE(declared == 63, "#635: the body families author the supersonic band"
                   " (66 before #1211 deleted the four fuselages; 63 since #1605's disc)");
        CHECK_TRUE(surfacesWith == 0, "and no lifting/steering surface does");
        CHECK_TRUE(cheaperSup == 0, "no part is cheaper at Mach 6 than at Mach 0.2");
        CHECK_TRUE(overCap == 0, "no supersonic anchor escapes the fitted rule's cap");
        /* #1211: THE SLENDER NOSE. The two `nose_cone_*` anchors are not fitted and not
           guessed -- they are the cone integral over the shipped meshes
           (utils/aero_faceprobe, `make aero-faceprobe` -- it lived in gitignored
           tmp/n1099/ until #1214 hoisted it): Newtonian `2 sin^2(theta)` on the base
           disc, 0.397 at h/r 2 and 0.198 at h/r 3. Pinned against the bill multiplier
           so the scale cannot drift, and against the shipped caps, whose h/r 0.50 mesh
           measures 1.597 nose-on -- a wall with a dimple in it. A part is allowed to go
           blunt again; it is not allowed to start claiming it is a nose. */
        const PartDef *cn2 = cat.find("nose_cone_r1h2");
        const PartDef *cn3 = cat.find("nose_cone_r1h3");
        const PartDef *cap = cat.find("nose_cap");
        CHECK_TRUE(cn2 != nullptr && cn3 != nullptr && cap != nullptr,
                   "the nose cone family ships beside the caps");
        if(cn2 != nullptr && cn3 != nullptr && cap != nullptr) {
            CHECK_NEAR(cdMul * cn2->dragForwardSup(), 0.397, 1e-3,
                       "nose_cone_r1h2 bills the cone cd measured over its own mesh");
            CHECK_NEAR(cdMul * cn3->dragForwardSup(), 0.198, 1e-3,
                       "nose_cone_r1h3 bills the cone cd measured over its own mesh");
            CHECK_TRUE(cdMul * cn3->dragForwardSup()
                           < 0.25 * cdMul * cap->dragForwardSup(),
                       "a slender cone is worth under a quarter of the shallow cap");
            /* #1214: the same probe reads BROADSIDE, and only one of the two cones
               carries it. r1h3's measured 1.199 is authored -- 0.999 x the bill
               multiplier 1.2 lands on 1.199 to the digit. r1h2's measured 1.067 is
               not: its drag_side_sup sits at the subsonic 0.9, so the part bills
               1.080 where its own mesh says 1.067, 1.2% over. Pin the pair, so a
               discarded measurement stays loud in the suite instead of in prose. */
            CHECK_NEAR(cdMul * cn3->dragSideSup(), 1.199, 1e-3,
                       "nose_cone_r1h3 bills the broadside cd measured over its mesh");
            CHECK_NEAR(cn2->drag_side_sup, cn2->drag_side, 0.0,
                       "nose_cone_r1h2 authors its SUBSONIC broadside above the band --"
                       " the measured 1.067 is discarded, and this pin goes red the day"
                       " someone carries it");
            CHECK_NEAR(cdMul * cn2->dragSideSup(), 1.080, 1e-3,
                       "what r1h2 bills instead is 1.2% over its own measurement");
        }
    }
    /* And the loader refuses them on a SURFACE: a lifting or steering part is out of
       the hull silhouette pass, so a wing's *_sup key would be parsed, stored and
       never read -- a number that does nothing is worse than an error. */
    {
        const char *f = "/tmp/test_sup_on_wing.json";
        std::ofstream o(f);
        o << "{ \"parts\": [ { \"name\": \"w\", \"type\": \"wing\", "
             "\"mesh\": \"w.obj\", \"texture\": \"w.png\", \"mass\": 1.0, "
             "\"lift_area\": 8.0, \"cl\": 6.0, \"stall_angle\": 0.35, "
             "\"drag_side_sup\": 1.2 } ] }";
        o.close();
        bool threw = false;
        try { load_parts_catalog(f); }
        catch(const std::exception &e) { threw = true; }
        std::remove(f);
        CHECK_TRUE(threw, "a lifting surface may not declare body supersonic anchors");
    }
    int fitted = 0;
    for(const PartDef &d : cat.parts) {
        if(d.body_lift == 0.0) { continue; }
        fitted++;
        CHECK_TRUE(d.has_mesh_extents,
                   "a shipped part with a mesh carries the extents the load read");
        const double mx = 0.5 * (d.mesh_max.x - d.mesh_min.x);
        const double my = 0.5 * (d.mesh_max.y - d.mesh_min.y);
        const double mz = 0.5 * (d.mesh_max.z - d.mesh_min.z);
        Vehicle *v = new Vehicle;
        v->name = d.name;
        Part *p = new Part;
        p->body = mkBoxBody(d.mass, mx, my, mz);
        p->def = &d;
        p->stage = 1;
        v->setRoot(p);
        TerrainBody *air = mkAirBall();
        v->m_parent = air;
        v->init();
        v->placeShip(glm::dvec3(0.0, 0.0, 601000.0), glm::dmat3(1.0));
        const double cdMul = v->drag_cd;
        printf("[pair] %s: box %.2f x %.2f x %.2f m, cl %+.2f, cdF %.2f cdS %.2f "
               "cdB %.2f, drag_cd %.2f\n", d.name.c_str(), 2.0 * mx, 2.0 * my,
               2.0 * mz, d.body_lift, d.drag_forward, d.drag_side, d.drag_backward,
               cdMul);

        /* Broadside first: the pass's own Cd at 90 deg IS drag_side (partCd's c = 0
           row), so the readout and the anchor cannot drift apart. */
        fly(v, 100.0, 90.0, 0.0);
        report(v, 100.0, 90.0, 0.0);
        const double broadside = cdMul * v->lastDragCd;
        CHECK_REL(v->lastDragCd, d.drag_side, 1e-9,
                  "at 90 deg the pass's Cd is the authored drag_side, nothing else");
        CHECK_TRUE(broadside >= 1.17 && broadside <= 1.28,
                   "the broadside bill drag_cd x drag_side sits inside a real flat "
                   "plate's 1.17-1.28 normal-force range");
        const double A90 = v->lastDragArea;   /* the broadside silhouette, and this
           loop runs both opt-ins: 8.8 m2 for the 4.0 x 2.2 m box, 2.2 m2 for the
           2.0 x 1.1 m one. */

        /* The alpha sweep, 100 m/s: Mach 0.30, under the transonic band, so no wave
           term moves the blend the closed form below assumes. The grid brackets the
           closed-form optimum wherever the legal anchors put it: that optimum sits at
           tan a = sqrt(cdF / cdS), so 5 and 25 are not filler -- at cdF 0.02 it moves
           to ~6 deg, and without a 5 row the "within 5%" pin below would fail on the
           grid rather than on the physics. */
        const double alphas[] = { 0.0, 5.0, 10.0, 15.0, 18.0, 20.0, 25.0, 30.0,
                                  45.0, 60.0, 70.0, 80.0, 90.0 };
        double ldPeak = 0.0, cnPeak = 0.0, cnAtPeak = 0.0, cn10 = 0.0, newt10 = 0.0;
        for(double al : alphas) {
            fly(v, 100.0, al, 0.0);
            report(v, 100.0, al, 0.0);
            const double a = al * std::numbers::pi / 180.0;
            const double s = std::sin(a), c = std::cos(a);
            const double q = 0.5 * v->lastDragRho * 100.0 * 100.0;
            const double D = v->lastFlowDrag, L = v->lastFlowLift;
            CHECK_TRUE(D > 0.0, "the axial bill is never negative");
            /* The columns' bookkeeping, not a law: Ld is lastFlowLift / lastFlowDrag,
               so Ld x (drag_cd x Cd x A) reproduces BodyCdA from the same two numbers
               the pass already stored. It is here because the body-lift column folds
               the sin in while the axial one does not (and #1106 nearly got that
               fold wrong); move either half's q-normalization or drop the sin and
               every row reddens. It says nothing about whether the ANCHORS are right,
               and it is one-part-only: a second hull part makes Cd/A hull means while
               BodyCdA stays a per-part sum. */
            const double ld = L / D;
            CHECK_REL(v->lastBodyCdA, ld * cdMul * v->lastDragCd * v->lastDragArea,
                      1e-9, "Ld x (drag_cd x Cd x A) == BodyCdA: the two columns "
                            "still fold q and the sin the same way");
            const double newt = 2.0 * s * s;
            const double cn = (D * s + L * c) / (q * A90);
            printf("[pair] alpha %5.1f  L/D %7.4f  D %9.2f N  L %9.2f N"
                   "  CN %7.4f qS  Newtonian %7.4f qS\n",
                   al, ld, D, L, cn, newt);
            if(ld > ldPeak) { ldPeak = ld; }
            if(cn > cnPeak) { cnPeak = cn; cnAtPeak = al; }
            if(al == 10.0) { cn10 = cn; newt10 = newt; }
        }
        /* The closed form, checked against the sweep rather than quoted: the sampled
           rows cannot beat the analytic peak, and one of them lands within a few
           percent of it. */
        const double ldWant = d.body_lift / (2.0 * std::sqrt(d.drag_side * d.drag_forward));
        printf("[pair] %s: broadside %.3f  measured L/D peak %.4f  closed form %.4f"
               "  (at tan a = sqrt(cdF/cdS) = %.2f, a = %.1f deg)  CN peak %.3f qS at "
               "%.0f deg (Newtonian 2.0 qS)\n",
               d.name.c_str(), broadside, ldPeak, ldWant,
               std::sqrt(d.drag_forward / d.drag_side),
               std::atan(std::sqrt(d.drag_forward / d.drag_side)) * 180.0
                   / std::numbers::pi,
               cnPeak, cnAtPeak);
        CHECK_TRUE(ldPeak <= ldWant * 1.001,
                   "no sampled alpha beats the closed-form glide ceiling");
        CHECK_REL(ldPeak, ldWant, 0.05,
                  "and a sampled row gets within 5% of it, so the ceiling is real "
                  "and not an unreachable formula");
        CHECK_TRUE(ldWant <= 1.05,
                   "the pair's best glide stays at the flat plate's ~1:1 -- an anchor "
                   "above it bills a leeward suction the plate cannot make");
        CHECK_TRUE(cnPeak <= 2.0,
                   "headroom, not a per-alpha law: the pair's total normal force "
                   "never beats a Newtonian plate's 2 qS on the part's own broadside "
                   "silhouette");
        /* ... and at low alpha it is ABOVE 2 sin^2 a, measured 0.070 against 0.060
           qS at 10 deg, because the part shows 2.4 m2 of thickness edge-on while a
           mathematical plate would show nothing. Pinning the overshoot is deliberate
           (#1141 decides whether the kernel should bill the broadside silhouette
           instead): a law change there should redden something that says why. */
        CHECK_TRUE(cn10 > newt10,
                   "at 10 deg the thick part bills more normal force than a plate's "
                   "2 sin^2 a -- see the comment above and #1141");

        /* The blend's other half: past broadside the axial share flips from
           drag_forward to drag_backward. fly() CANNOT ask for that -- flowDirection
           builds the direction from tan(alpha), so its nose component is positive by
           construction and |alpha| < 90 always; asking for 120 returns the -60 row
           and prints Cd 0.775, the forward blend, while claiming otherwise. Negating
           the direction is the real 120: base to the flow, c = cos 120 = -0.5. */
        const double a60 = 60.0 * std::numbers::pi / 180.0;
        const glm::dvec3 back = -flowDirection(a60, 0.0, glm::dvec3(1, 0, 0),
                                               glm::dvec3(0, 1, 0),
                                               glm::dvec3(0, 0, 1));
        v->setVelocity(back * 100.0);
        v->applyAeroForce(0.01, nullptr);
        const double cdBackWant = d.drag_side * std::sin(a60) * std::sin(a60)
                                + d.drag_backward * std::cos(a60) * std::cos(a60);
        printf("[pair] base-in 120: Cd %.3f  BodyCdA %+.3f  (the -60 row would read "
               "Cd %.3f)\n", v->lastDragCd, v->lastBodyCdA,
               d.drag_side * std::sin(a60) * std::sin(a60)
                   + d.drag_forward * std::cos(a60) * std::cos(a60));
        CHECK_REL(v->lastDragCd, cdBackWant, 1e-9,
                  "base to the flow, the axial blend pays drag_backward -- which "
                  "differs from drag_forward for this def, so this is not the -60 "
                  "row wearing a different label");
        CHECK_TRUE(v->lastBodyCdA < 0.0,
                   "and the sin cos kernel does not hide the reversal: cos 120 < 0 "
                   "flips the bill's sign, so the part pushes the other way");
        delete v->m_parent;
        v->m_parent = nullptr;
        delete v;
    }
    /* Not `== 1`: that pins the catalog's head count, so a second well-fitted part
       would go red for the wrong reason and the reflex would be to bump the number.
       What has to be true is that the loop ran at all -- an empty filter would make
       every pin above vacuous. Any part that opts in joins it by construction, so the
       anchors are checked whatever the count; #1140 is about parts OUTSIDE the
       shipped catalog, which nothing checks today. */
    CHECK_TRUE(fitted >= 1, "at least one catalog part opts in, so the pins above "
                            "measured something");
}

/* THE SHIPPED WING, MET THREE WAYS (#559, #1214). Both aero rigs in this file and
   test_drag's surfaceFormCdA rig quote "the shipped wing" as a fixture, and a fixture
   does not move when parts.json does -- test_drag's copy sat at a 0.03 profile cd for six
   weeks after a18b0d96 moved every shipped surface to 0.01, under a comment claiming the
   numbers were the catalogue's. So this one reads the file: take the anchors the loader
   actually holds, run them through the same surfaceFormCdA call src/vehicle.cpp makes, and
   pin what a wing is FOR -- cheap chordwise, dear face-on, nearly nothing along its span.
   The values are invariants with a shape, not goldens: parts.json is already pinned
   byte-for-byte against gen_parts.py by `make test-parts`, so what belongs here is the
   relationship a hand-authored anchor could break. */
static void test_the_shipped_wing_meets_the_flow_three_ways() {
    printf("== #559 on the shipped wing: the catalog's own anchors ==\n");
    PartsCatalog cat;
    try {
        cat = load_parts_catalog("res/data/parts.json");
    } catch(const std::exception &e) {
        printf("[wing] catalog load failed: %s\n", e.what());
        CHECK_TRUE(false, "res/data/parts.json loads (run from the repo root)");
        return;
    }
    const PartDef *w = cat.find("wing");
    CHECK_TRUE(w != nullptr, "the 4 m wing ships");
    if(w == nullptr) { return; }
    const double S = w->lift_area, edge = w->meshEdgeArea();
    const double fwd = w->drag_forward, side = w->drag_side, bwd = w->drag_backward;
    printf("[wing] planform %.2f m2, mesh edge %.3f m2, cd %.3f chordwise / %.2f face-on,"
           " t/c %.4f, mesh normal axis %d\n", S, edge, fwd, side,
           w->meshThicknessToChord(), w->meshNormalAxis());
    /* The planform and the edge the law charges come off different places -- an authored
       number and the mesh box -- so pin both, or a re-lathed mesh silently changes what a
       wing in sideslip costs and nothing here says so. */
    CHECK_NEAR(S, 8.0, 1e-9, "the shipped wing's planform is 4 m x 2 m");
    CHECK_NEAR(edge, 0.2, 1e-9, "and its spanwise silhouette is the 0.1 x 2 m of aluminium"
               " the mesh actually throws that way");
    /* The #559 ordering, on the shipped numbers rather than a fixture's. A surface that
       authors a blunt cd chordwise (shipdef.h's own warning about 0.2) pays a plate's
       worth of shape drag on top of the induced drag its lift bought; that is a design
       error, and it is invisible in every other test because it only makes the numbers
       bigger, never wrong-looking. */
    CHECK_TRUE(fwd > 0.0 && fwd <= 0.05, "a shipped surface authors a PROFILE cd chordwise,"
               " not a blunt plate cd");
    CHECK_TRUE(fwd < 0.05 * side, "and it is 20x cheaper chordwise than face-on, which is"
               " the whole reason a wing is a wing");
    CHECK_REL(surfaceFormCdA(S, edge, fwd, side, bwd, 1.0, 0.0), S * fwd, 1e-12,
              "chordwise: the profile cd on the planform");
    CHECK_REL(surfaceFormCdA(S, edge, fwd, side, bwd, 0.0, 1.0), S * side, 1e-12,
              "face-on: the same planform as a flat plate");
    CHECK_REL(surfaceFormCdA(S, edge, fwd, side, bwd, 0.0, 0.0), edge * side, 1e-12,
              "spanwise: the edge, which is what #559 fixed");
    CHECK_TRUE(surfaceFormCdA(S, edge, fwd, side, bwd, 0.0, 0.0)
                   < 0.05 * surfaceFormCdA(S, edge, fwd, side, bwd, 0.0, 1.0),
               "turned spanwise it bills under 5% of what the same plate bills face-on");
    /* Every shipped surface, not just this one: the same shape must hold for each, so a
       fin or elevator authored like a hull reddens here. The count is printed, not pinned
       -- a new wing size joining the palette is not a failure. */
    int surfaces = 0, blunt = 0, fatEdge = 0;
    for(const PartDef &d : cat.parts) {
        const double ref = (d.lift_area > 0.0) ? d.lift_area : d.control_area;
        if(!(ref > 0.0)) { continue; }
        surfaces++;
        const double e = d.meshEdgeArea();
        if(!(d.drag_forward > 0.0 && d.drag_forward <= 0.05)) { blunt++; }
        if(e > 0.25 * ref) { fatEdge++; }
    }
    printf("[wing] %d catalogued surfaces, %d authoring a chordwise cd outside"
           " 0..0.05, %d with an edge over a quarter of their planform\n",
           surfaces, blunt, fatEdge);
    CHECK_TRUE(surfaces >= 10, "the lifting/steering families are all in this loop");
    CHECK_TRUE(blunt == 0, "no shipped surface authors a blunt cd where a profile cd goes");
    CHECK_TRUE(fatEdge == 0, "no shipped surface's spanwise silhouette approaches its"
               " planform -- that would be a plate, not a wing");
}

/* EVERY JET IN THE CATALOGUE FILLS THE NOZZLE IT SHIPS WITH (#1206). One stream of
   air at one wake speed -- T = 1/2 rho A (w^2 - v^2), burn = T (v + w) / 2 Q -- and w
   is the smallest of four ceilings, each an authored number in its own currency:
   exhaust_velocity (the nozzle), jet_fan_thrust gated by jetIntakeGate (the machine),
   the body's oxidizer share (the sky) and the jetfuel propellant_rate (the fuel line:
   1/2 rho A (w - v)(w + v)^2 / 2 <= Q pump, Q = constants.h:kJetFuelHeatPerKg).
   utils/art/gen_parts.py authors those four a row apart and DERIVES the fan rating
   from the intake, so the part reaches v_e in the rating air rather than quietly
   machine-binding under it. Nothing else in the build says they add up, so this does:
     THE MACHINE IS INVISIBLE BELOW ITS RATING AIR. The gate scales the rating by
       exactly the density that scales the stream's force, so the machine ceiling is
       sqrt(v^2 + v_e^2) for every rho <= 1.225 -- above the nozzle, never binding.
       It only takes over in denser air than it was rated for, where it pins the part
       at its rating instead of letting 1/2 rho A v_e^2 run away.
     THE FUEL LINE MUST CLEAR THE NOZZLE. Across every density a dry sky in this game
       reaches and every speed up to v_e, the pump's own ceiling stays over v_e. A rate
       copied onto a bigger intake, or an intake grown under a rate that stayed, goes
       red here instead of printing free thrust.
     A TRACE SKY MUST CAP HARD. Eve, Mars and Duna all author the same 0.096 %
       O2-in-CO2 mix, so the sky ceiling sits far under v_e there and that is the
       correct answer rather than a failure. Pinned so nobody "fixes" it back into a
       pump. */
static void test_every_jet_affords_its_exhaust() {
    printf("== every jet in the catalog fills the nozzle it ships with (#1206) ==\n");
    PartsCatalog cat;
    try {
        cat = load_parts_catalog("res/data/parts.json");
    } catch(const std::exception &e) {
        printf("[fuel] catalog load failed: %s\n", e.what());
        CHECK_TRUE(false, "res/data/parts.json loads (run from the repo root)");
        return;
    }
    const double oxAir = dryAirOxidizerShare();
    const double oxTrace = 0.000959;   // the CO2_HEAVY mix Eve, Mars and Duna author
    const double rho0 = kAirSeaLevelDensity;
    /* Thin air, 20 km, 8.5 km, the rating intake, and twice the rating. Kerbin, Earth,
       Laythe and Shay all author 1.225; Eve's datum is 3.552 kg/m3 of CO2 -- read off
       the running game under its 198.5 kPa, not the 1.7 this file and drag.h used to
       repeat -- and Jool, Venus and Titan author no free oxygen at all. */
    const double rhos[] = {0.01, 0.0948, 0.502, rho0, 2.0 * rho0, 3.552};
    const int kSteps = 220;
    int jets = 0;
    for(const PartDef &d : cat.parts) {
        if(!d.jet) { continue; }
        jets++;
        const double rate = d.propellant_rate[(int)ResourceType::JetFuel];
        const double am = d.jet_intake_area, ve = d.exhaust_velocity;
        CHECK_TRUE(rate > 0.0 && am > 0.0 && ve > 0.0 && d.jet_fan_thrust > 0.0,
                   ("a jet authors a pump, a mouth, a nozzle and a machine: " +
                    d.name).c_str());
        double machineWorst = 1e30;
        /* The fuel line is a POWER rating, so the ask to compare it against is the
           fattest the nozzle ever makes, not the wake speed: holding w = v_e costs
           1/4 rho A (v_e - v)(v_e + v)^2, which peaks near v = v_e/3 (233 m/s for a
           700 m/s nozzle). That is where a part runs out of pump first. */
        double peakAsk = 0.0;
        for(double rho : rhos) {
            for(int i = 0; i <= kSteps; i++) {
                const double v = ve * i / (double)kSteps;
                const double wm = std::sqrt(v * v + 2.0 * d.jet_fan_thrust *
                                            jetIntakeGate(rho) / (rho * am));
                if(rho <= rho0 && wm / ve < machineWorst) { machineWorst = wm / ve; }
            }
        }
        for(int i = 0; i <= kSteps; i++) {
            const double v = ve * i / (double)kSteps;
            const double ask = 0.25 * rho0 * am * (ve - v) * (ve + v) * (ve + v) /
                               kJetFuelHeatPerKg;
            if(ask > peakAsk) { peakAsk = ask; }
        }
        const double skyDry = jetChemistryWakeSpeed(0.0, oxAir) / ve;
        const double skyTrace = jetChemistryWakeSpeed(0.0, oxTrace) / ve;
        printf("[fuel] %s: v_e %.0f m/s, %.3g m2 intake, %.4g N fan, %.3g kg/s pump -> "
               "pump %.2f x the nozzle's peak ask (%.3g kg/s at %.0f m/s), tightest machine "
               "%.2f x v_e, sky %.2f x dry / %.2f x trace\n",
               d.name.c_str(), ve, am, d.jet_fan_thrust, rate, rate / peakAsk, peakAsk,
               ve / 3.0, machineWorst, skyDry, skyTrace);
        CHECK_TRUE(machineWorst >= 1.0 - 1e-9,
                   ("no shipped jet is machine-bound at or below its rating air: " +
                    d.name).c_str());
        CHECK_TRUE(rate > 1.2 * peakAsk,
                   ("every shipped jet's pump pays the nozzle's peak ask with room, not by "
                    "luck: " + d.name).c_str());
        CHECK_TRUE(skyDry > 1.05,
                   ("dry air is not the limit for a shipped jet: " + d.name).c_str());
        CHECK_TRUE(skyTrace < 0.5,
                   ("a CO2-trace air caps this part hard, as physics says it must: " +
                    d.name).c_str());
        /* Above the rating density the machine must take over: the part holds its
           rating, not the 1/2 rho A v_e^2 its bigger air would otherwise buy. */
        for(double rho : rhos) {
            if(rho <= rho0 * 1.000001) { continue; }
            const double gated = d.jet_fan_thrust * jetIntakeGate(rho);
            if(jetChemistryWakeSpeed(0.0, oxAir) <
               std::sqrt(2.0 * gated / (rho * am))) { continue; }  // the sky got there first
            const JetS e = jetEngine(0.0, rho, oxAir, d.jet_fan_thrust, rate, ve, am);
            CHECK_REL(e.thrust, gated, 1e-9,
                      ("denser air pins this part at its rating: " + d.name).c_str());
            CHECK_TRUE(e.wake < ve, ("denser air never lets this part exceed v_e: " +
                                     d.name).c_str());
        }
    }
    CHECK_TRUE(jets >= 2, "the catalog has jets for any of this to mean anything");
    /* And the other direction at the catalogue door: a jet whose NOZZLE promises more
       than the fuel can reach at all. sqrt(2 * kJetFuelHeatPerKg) = 9.3 km/s is what a
       kilogram of jetfuel turns into kinetic energy however perfectly; an authored v_e
       past that is not an efficient engine, it is a different propellant wearing a jet
       flag. Better refused while editing parts.json than discovered in a flight test.
       The message is pinned too -- a throw for the wrong reason would otherwise pass. */
    CHECK_TRUE(jets >= 2, "the catalog has jets for any of this to mean anything");
    /* And the other direction at the catalogue door: a jet whose NOZZLE promises more
       than the fuel can reach at all. sqrt(2 * kJetFuelHeatPerKg) = 9.3 km/s is what a
       kilogram of jetfuel turns into kinetic energy however perfectly; an authored v_e
       past that is not an efficient engine, it is a different propellant wearing a jet
       flag. Better refused while editing parts.json than discovered in a flight test.
       The message is pinned too -- a throw for the wrong reason would otherwise pass. */
    {
        const char *f = "/tmp/test_jet_fast_nozzle.json";
        std::ofstream o(f);
        o << "{ \"parts\": [ { \"name\": \"w\", \"type\": \"jet\", \"mesh\": \"w.obj\", "
             "\"texture\": \"w.png\", \"mass\": 1.0, "
             "\"propellant\": { \"jetfuel\": 3.0 }, \"exhaust_velocity\": 20000.0, "
             "\"jet\": true, \"jet_fan_thrust\": 3000.0, "
             "\"jet_intake_area\": 0.35 } ] }";
        o.close();
        std::string why;
        try { load_parts_catalog(f); }
        catch(const std::exception &e) { why = e.what(); }
        std::remove(f);
        CHECK_TRUE(why.find("exhaust_velocity") != std::string::npos,
                   ("a v_e past sqrt(2 Q) is refused by name, not incidentally: " + why).c_str());
        printf("[fuel] a 20 km/s jet is refused at the door: %s\n", why.c_str());
    }
}

/* THE RATE COLUMN: the same hull with an angular velocity, which is #487's whole
   question and the column #655's header said was missing. A rotating airframe carries
   each surface through the air (drag.h::localFlow, #483), so every surface meets the
   flow at its OWN angle; the two ends of that tilt are the pitch damping a plane needs
   and, inside the stall droop, the pump that feeds the tumble instead of stopping it.
   The steady moment at a fixed alpha is not the measurement -- it is the same
   restoring term the no-rate rows already pay. The rate's own contribution is the
   DIFFERENCE against the same hull at the same alpha with no spin, and the sign of
   that difference dotted with the rate is the answer: negative takes energy out of the
   rotation (damping), positive puts energy in (the pump, #487). */
static void test_rate_column() {
    printf("== the same hull with a pitch rate: damping, and the pump inside the droop ==\n");
    Bench b = mkBench();
    Part *wing = mkPlate(b.defs, "wing", 20.0, 2.0, 0.05, 1.0);
    setSurface(b.defs.back(), 8.0, true);
    b.v->attachMode(wing, 0, AttachMode::Down);
    Part *elev = mkPlate(b.defs, "elevator", 5.0, 1.0, 0.05, 1.0);
    setSurface(b.defs.back(), 2.0, false);
    b.v->attachMode(elev, 0, AttachMode::Down, 0.0, 3.0);
    launch(b);

    const double speeds[] = { 100.0 };
    const double alphas[] = { 0.0, 10.0, 30.0, 45.0 };   // 30 is inside 0.35..0.70 rad
    const double rates[] = { 0.0, 0.5, 1.5, 3.0 };       // rad/s about the ship's right
    for(double sp : speeds) {
        for(double al : alphas) {
            fly(b.v, sp, al, 0.0, 0.0);
            const glm::dvec3 m0 = b.v->lastAeroTorque;
            double prevAbs = -1.0;
            for(double w : rates) {
                fly(b.v, sp, al, 0.0, w);
                const glm::dvec3 dm = b.v->lastAeroTorque - m0;
                const double pw = glm::dot(dm, glm::dvec3(w, 0.0, 0.0));
                printf("[rate] alpha %5.1f  w %+.2f rad/s  hull AoA %6.2f  wing a %+7.2f"
                       "  |tau| %10.2f  dM|w %10.2f  dM.w %11.2f W  CLa %8.2f  SM %s\n",
                       al, w, b.v->lastDragAlpha * 180.0 / std::numbers::pi,
                       b.v->parts[1]->aeroAlphaDeg, glm::length(b.v->lastAeroTorque),
                       dm.x, pw, b.v->lastLiftSlope,
                       b.v->lastStaticValid ? "ok" : "-");
                /* No spin is not "mostly the same", it is the same number: the sweep
                   term is exactly zero, so the rate column cannot shift anything. */
                if(w == 0.0) {
                    CHECK_NEAR(glm::length(dm), 0.0, 0.0, "w 0: the rate changes nothing");
                    continue;
                }
                /* The sign IS the finding. Inside the linear range the air takes the
                   rotation's energy out (pitch damping); past the stall angle and under
                   twice it, the slope is negative and the airframe feeds the tumble
                   instead (#487) -- here +6.6 kW at 1.5 rad/s where alpha 10 takes
                   15.7 kW out. CLa says it in the same breath: -48 m2/rad at alpha 30.
                   Pinning both halves is what makes a droop change a visible event. */
                if(al < 20.0) {
                    CHECK_TRUE(pw < 0.0, "the linear range damps the rate it meets");
                } else if(al >= 30.0 && al < 40.0) {
                    CHECK_TRUE(pw > 0.0, "inside the droop the airframe PUMPS its own rate");
                    CHECK_TRUE(b.v->lastLiftSlope < 0.0,
                               "and the lift slope the log prints is negative there");
                }
                /* Power goes as w^2 (the moment is linear in the rate, and q rises with
                   the sweep on top), so doubling the rate more than triples the bill. */
                if(prevAbs > 0.0) {
                    CHECK_TRUE(std::fabs(pw) > 3.0 * prevAbs,
                               "the rate term grows faster than the rate it opposes");
                }
                prevAbs = std::fabs(pw);
            }
        }
    }

    /* The angle the law reads is the SURFACE's, not the hull's (#483): at hull AoA 0
       with a 3 rad/s pitch rate the wing meets the flow at over 2 deg and the hull
       quotes 0.00. Nothing else in this bench would notice if the sweep went missing,
       and the damping pins above are exactly what depends on it. */
    fly(b.v, 100.0, 0.0, 0.0, 0.0);
    const double flatAlpha = b.v->parts[1]->aeroAlphaDeg;
    fly(b.v, 100.0, 0.0, 0.0, 3.0);
    CHECK_NEAR(b.v->lastDragAlpha, 0.0, 1e-12, "the hull still flies dead along its nose");
    CHECK_NEAR(flatAlpha, 0.0, 1e-12, "with no spin, and so does the wing");
    CHECK_TRUE(b.v->parts[1]->aeroAlphaDeg < -2.0,
               "a 3 rad/s pitch rate tilts the wing's own flow past 2 deg");

    /* Past twice the stall angle the droop has finished: the lifting law is silent, so
       the margin dashes rather than quoting a lever for an airframe that has stopped
       lifting, and the damping that remains is the hull's form drag (#486) -- which is
       why a broadside hull still settles, and why it settles slowly. */
    fly(b.v, 100.0, 45.0, 0.0, 3.0);
    CHECK_NEAR(b.v->lastLiftSlope, 0.0, 1e-12, "no lift slope past twice the stall angle");
    CHECK_TRUE(!b.v->lastStaticValid, "and the static margin dashes instead of lying");
    teardown(b);
}

/* THE NEUTRAL FIN. A steering part's own angle of attack enters its force law only
   while a NON-ZERO command exists -- vehicle.cpp:3771's `cmd == 0.0` early-out skips
   everything up to vehicle.cpp:3892's `aeroAngle = deflection + (systemLifts ? 0 : pa.alpha)`.
   So the side force is DISCONTINUOUS in the command at zero: a 1e-12 rad trim deflects
   nothing (its own q*S*cl*delta is 0.000 N) and still buys the entire weathervane.
   Pinned as the law now is, because #551/#508 are the question and the answer should
   move these pins, not a deleted scratch probe. The beta 40 half says where the gate
   stops mattering: past twice the fin's stall angle its own alpha is dead, so opening
   the gate hands the law nothing. */
static void test_neutral_fin_alpha_gate() {
    printf("== a vertical fin, uncommanded and commanded by nothing ==\n");
    Bench b = mkBench();
    Part *fin = mkPlate(b.defs, "rudder", 5.0, 1.0, 0.05, 1.0);
    setSurface(b.defs.back(), 2.0, false);
    b.defs.back().control_axis = ControlAxis::Yaw;    // what a vertical fin is for
    // 90 deg about the stack axis: the plate stands up, so a sideslip is its angle of attack.
    b.v->attachMode(fin, 0, AttachMode::Down, 90.0, 3.0);
    launch(b);

    auto side = [&](double trimDeg, double beta) {
        fin->trimDeg = trimDeg;
        fly(b.v, 200.0, 0.0, beta);
        return b.v->lastAeroForce.x;    // along the hull's +X, i.e. the pilot's LEFT
    };
    const double n15 = side(0.0, 15.0);
    const double c15 = side(glm::degrees(1e-12), 15.0);
    printf("[fin] beta 15 at 200 m/s: uncommanded side %10.2f N   1e-12 rad trim %10.2f N"
           "   jump %10.2f N\n", n15, c15, c15 - n15);
    /* Uncommanded, a fin standing in a 15 deg sideslip adds exactly nothing: what is
       left is the pod's own form drag off the nose. The SIGNS of both figures are what
       fly()'s #1225 flip moved: beta 15 now means the air arrives from the pilot's right,
       so the along-+X (pilot's-left) force component is positive. Measured bit-identical
       to the old -4946.76 / -96896.19 in magnitude, which is the claim the flip makes --
       the sampled flow is the same vector, mirrored only in the name of its angle. */
    CHECK_NEAR(n15, +4946.76, 0.01, "an uncommanded fin makes no side force at all");
    CHECK_NEAR(c15, +96896.19, 0.01, "a 1e-12 rad command buys the whole weathervane");
    CHECK_TRUE(std::fabs(c15) > 19.0 * std::fabs(n15),
               "so the law jumps by 20x the ship's own side force on a command of nothing");

    const double n40 = side(0.0, 40.0);
    const double c40 = side(glm::degrees(1e-12), 40.0);
    printf("[fin] beta 40: uncommanded %10.2f N   commanded %10.2f N"
           "   (past 2x the fin's stall angle the gate opens onto nothing)\n", n40, c40);
    CHECK_NEAR(c40, n40, 1e-9, "and where the fin's own alpha is dead, the gate changes nothing");
    teardown(b);

    /* A second gate nobody names: the alpha term is billed only when the DEFLECTION
       itself is non-zero, and controlDeflection answers 0 for a mount with no lever
       about the surface's AUTHORED control_axis (vehicle.cpp:3871's skip). Same fin,
       same mount, authored Pitch instead of Yaw: it never weathervanes at all, however
       hard it is commanded -- while vehicle.cpp:3751 calls control_axis "the label for
       WHICH KEY asks... not a wall on what the plate is for". */
    Bench pb = mkBench();
    Part *pfin = mkPlate(pb.defs, "rudder", 5.0, 1.0, 0.05, 1.0);
    setSurface(pb.defs.back(), 2.0, false);        // setSurface's axis is Pitch
    pb.v->attachMode(pfin, 0, AttachMode::Down, 90.0, 3.0);
    launch(pb);
    pfin->trimDeg = 0.0;
    fly(pb.v, 200.0, 0.0, 15.0);
    const double pitchNeutral = pb.v->lastAeroForce.x;
    pfin->trimDeg = glm::degrees(1e-12);
    fly(pb.v, 200.0, 0.0, 15.0);
    printf("[fin] the same fin authored PITCH: uncommanded %10.2f N   commanded %10.2f N"
           "   defl %+.3e rad\n", pitchNeutral, pb.v->lastAeroForce.x, pfin->controlDefl);
    CHECK_NEAR(pb.v->lastAeroForce.x, pitchNeutral, 1e-9,
               "a fin with no lever about its authored axis never weathervanes");
    teardown(pb);
}

/* The --drag-log's Fright=/Fup=/Fnose= columns (#1290): the air's WHOLE force on the
   hull's own axes. The flow split above it cannot answer a ground-handling question --
   it splits about the FLOW, so at a few degrees of sideslip its perpendicular half is
   nearly all lift and says nothing about which way across the hull the air pushes.
   These pins are conventions, not physics, and that is the point: a mirrored column
   leaves every magnitude in the log intact and puts a rolling hull's load transfer on
   the wrong wheels, exactly the trap #1321's nose tick was built to avoid. */
static void test_force_resolved_on_hull_axes() {
    printf("== the air's force on the hull's own axes ==\n");
    Bench b = mkBench();
    launch(b);
    fly(b.v, 100.0, 10.0, 15.0);   // nose 10 above the flow; the flow from the pilot's RIGHT
    const glm::dvec3 F = b.v->lastAeroForce;
    printf("[axes] |F| %9.2f N  Fright %+9.2f  Fup %+9.2f  Fnose %+9.2f\n",
           glm::length(F), b.v->lastAeroRight, b.v->lastAeroUp, b.v->lastAeroNose);
    /* +right is the PILOT's right. attitudeBasis()[0] is up x nose, the PORT side, so the
       column is the negative of it -- and the sign is the mirror of what
       test_neutral_fin_alpha_gate pins from the other end (its +4946.76 N of along-+X
       force at beta 15 is this figure with the opposite name). */
    CHECK_NEAR(b.v->lastAeroRight, -glm::dot(F, b.v->attitudeBasis()[0]), 1e-9,
               "Fright is the pilot's RIGHT, i.e. minus attitudeBasis()'s port column");
    CHECK_TRUE(b.v->lastAeroRight < 0.0,
               "a sideslip from the pilot's right pushes a blunt hull toward the left");
    CHECK_NEAR(std::sqrt(b.v->lastAeroRight * b.v->lastAeroRight
                         + b.v->lastAeroUp * b.v->lastAeroUp
                         + b.v->lastAeroNose * b.v->lastAeroNose),
               glm::length(F), 1e-9, "the three columns close on the row's own |F|");
    /* ... and closing is NOT enough to tell up from nose, so name both signs: at alpha
       +10 the air holds the hull up and drags it back. Swap the two and the identity
       above stays green while every runway argument reads its lift as drag. */
    CHECK_TRUE(b.v->lastAeroUp > 0.0, "the lifting half stands on the +up column");
    CHECK_TRUE(b.v->lastAeroNose < 0.0, "the dragging half sits on the -nose column");
    /* The #1290 question at its plainest: is there ANY across-hull force when the hull
       points into its flow? */
    fly(b.v, 100.0, 10.0, 0.0);
    printf("[axes] beta 0: Fright %+9.2f N while FlowL= there is nearly all lift\n",
           b.v->lastAeroRight);
    CHECK_NEAR(b.v->lastAeroRight, 0.0, 1e-9, "no sideslip, no across-hull force");
    /* The exponent, measured on one known box rather than argued: the #947 strip is
       linear in sin(incidence) (drag.h::sideStripCdA, pinned in test_drag.cpp) and the
       coefficient beside it is the part's FULL broadside anchor, so the force should
       grow like sin(beta). Crossflow theory (and the Newtonian pressure on a surface
       that nearly parallels its flow) says sin^2. Fitting the exponent here so the
       question carries a number: printed, and pinned only as the law now stands. */
    printf("[axes] sideslip sweep, one 1x1x2 m box (drag_side 1.0), 200 m/s:\n");
    const double q200 = 0.5 * b.v->lastDragRho * 200.0 * 200.0;
    double prevF = 0.0, prevBeta = 0.0, expo24 = 0.0;
    for(const double beta : { 2.0, 4.0, 8.0, 16.0, 32.0 }) {
        fly(b.v, 200.0, 0.0, beta);
        const double F = std::fabs(b.v->lastAeroRight);
        const double sb = std::sin(beta * std::numbers::pi / 180.0);
        double expo = 0.0;
        if(prevBeta > 0.0 && F > 0.0 && prevF > 0.0) {
            const double s0 = std::sin(prevBeta * std::numbers::pi / 180.0);
            expo = std::log(F / prevF) / std::log(sb / s0);
            if(prevBeta == 2.0) { expo24 = expo; }
        }
        printf("        beta %5.1f  SideCdA %6.3f m2  Fright %9.1f N  F/(q sin b) %8.3f"
               "  F/(q sin^2 b) %10.3f  exponent vs previous row %5.2f\n",
               beta, b.v->lastSideCdA, b.v->lastAeroRight,
               F / (q200 * sb), F / (q200 * sb * sb), expo);
        prevF = F; prevBeta = beta;
    }
    /* Pinned as the law now stands, in the shape #1237 asks about: the exponent fitted
       between 2 and 4 deg of sideslip is ~1.1, so the across-hull force grows like
       sin(beta), while a surface that nearly parallels its flow (Newtonian Cp = 2 sin^2,
       and crossflow theory the same way) wants ~2 -- at 2 deg that is a factor of a
       dozen too much. SideCdA prints 0.000 across this sweep because the pod is EXPOSED
       and #947 refuses an exposed part its flank strip, so every newton of this lateral
       force is the union bill pointed sideways: the frontal disc times sin(beta), which
       is what #1237 calls "its side is priced like its front". Answer the exponent and
       this pin reddens, which is the point of pinning it. */
    CHECK_NEAR(expo24, 1.1, 0.05,
               "the across-hull force is linear in sideslip today (fitted 2..4 deg)");
    teardown(b);
}

/* q= and qpeak= (#675's number, finally printed). The pass has published
   lastDynPressure for a while and the recorder plots it, but nothing in the game kept
   the PEAK, which is the figure an airframe is actually sized against. Four claims get
   pinned here, each one a mutation that would otherwise sail through:
     q is on the AIR-RELATIVE speed -- so the bench flies in a wind with the hull NOT
     moving over the ground, and the q must be the wind's, not zero;
     the peak is a MAX over the hull's life, not the latest reading -- so the current q
     goes back down and the peak does not follow it;
     an airless hull claims no peak at all (the row prints qpeak=-), because q = 0 is
     ALSO what a hull parked in still air prints legitimately -- the #726 collision;
     and the guard that spelling leans on is `rho > 0`, reached only when the body HAS a
     physical atmosphere and the hull is above its top. A dry body exits the pass three
     returns earlier, so both absence routes are walked here -- the one that reaches the
     guard and the one that does not.
   Tolerances are relative: these are q values of 1e3..1e6 Pa, and the expected value is
   rebuilt here from lastDragRho and lastAirV rather than from the pass's own rho*v2, so
   an absolute 1e-12 would sit at the round-off of the very number it checks. */
static void test_dyn_pressure_and_its_peak() {
    printf("== q= and qpeak=: the pressure now, and the worst this hull has stood in ==\n");
    Bench b = mkBench();
    launch(b);
    fly(b.v, 100.0, 0.0, 0.0);
    const double q100 = b.v->lastDynPressure;
    CHECK_NEAR(b.v->lastDynPressurePeak, q100, 1e-12, "a first reading is its own peak");
    CHECK_TRUE(b.v->lastDynPressurePeakValid, "a hull in air has a peak");
    fly(b.v, 300.0, 0.0, 0.0);
    const double q300 = b.v->lastDynPressure;
    fly(b.v, 100.0, 0.0, 0.0);
    CHECK_REL(q300, 9.0 * q100, 1e-6, "three times the speed is nine times the q");
    CHECK_REL(b.v->lastDynPressure, q100, 1e-12,
              "the current q follows the hull back down");
    CHECK_REL(b.v->lastDynPressurePeak, q300, 1e-12,
              "and the peak does not: it is the worst it has ever stood in");
    /* Above the air top of a body that DOES have air: the pass runs, publishes rho = 0
       and reaches the `rho > 0` guard. A hull that has spent its whole life there must
       not print the 0 that a parked-in-still-air hull prints legitimately. */
    Bench high = mkBench();
    high.v->init();
    high.v->placeShip(glm::dvec3(0.0, 0.0, 600000.0 + 100000.0), glm::dmat3(1.0));
    high.v->setVelocity(glm::dvec3(0.0, 0.0, 7000.0));   // orbital speed, no air
    high.v->applyAeroForce(0.01, nullptr);
    CHECK_NEAR(high.v->lastDragRho, 0.0, 0.0, "above the top there is no air at all");
    CHECK_NEAR(high.v->lastDynPressure, 0.0, 0.0, "so no q, even at 7 km/s");
    CHECK_TRUE(!high.v->lastDynPressurePeakValid,
               "and no peak: the row dashes it rather than quoting the parked hull's 0");
    teardown(high);
    /* A body with no physical atmosphere at all: the pass returns before it ever asks
       about rho, and the same absence answer has to come out the other side. */
    Bench dry;
    dry.v = new Vehicle;
    dry.v->name = "dry";
    dry.pod = mkPlate(dry.defs, "pod", 100.0, 0.5, 0.5, 1.0);
    dry.v->setRoot(dry.pod);
    dry.air = mkAirBall();
    dry.air->surface.atmosphere.sea_level_density = 0.0f;   // no physical atmosphere
    dry.v->m_parent = dry.air;
    dry.v->init();
    dry.v->placeShip(glm::dvec3(0.0, 0.0, 601000.0), glm::dmat3(1.0));
    dry.v->setVelocity(glm::dvec3(0.0, 0.0, 7000.0));
    dry.v->applyAeroForce(0.01, nullptr);
    CHECK_NEAR(dry.v->lastDynPressure, 0.0, 0.0, "no air, no q");
    CHECK_TRUE(!dry.v->lastDynPressurePeakValid,
               "an airless body claims no peak either");
    CHECK_NEAR(dry.v->lastDynPressurePeak, 0.0, 0.0, "and its unused peak stays 0");
    teardown(dry);
    teardown(b);
}

/* The force overlay's list and the ship-level aero columns are two renderings of one
   pass, and nothing pinned that they agree. #1328 is why that matters: a parked hull
   whose wheel loads swing 3.5 kN under a 5 m/s wind that bills 546 N of air, where the
   first question -- "does the sum of the per-part forces equal the force and torque the
   row prints?" -- could not be asked from the log at all, only by adding arrows on
   screen. Pin it here, where the answer is one subtraction:
     sum over the AERO kinds of vec      == lastAeroForce
     sum over the AERO kinds of r x vec == lastAeroTorque
   The non-air kinds (thrust, RCS, ground) sit in the same list and must stay out of
   the sum; leaving them in would close on nothing at all. */
static void test_the_force_list_closes_on_the_aero_columns() {
    printf("== the per-part force list closes on the ship's own aero columns ==\n");
    /* A hull that bills as many of the EIGHT aero kinds as this bench can reach: a
       lifting wing, a steered tab well aft of it, the pod's own silhouette, a pod
       authored as a lifting body, and a deployed canopy -- flown at an angle AND a
       pitch rate so the list holds a hull form bill, profile bills, a lift, an induced
       bill and whatever the rate law adds.
       The rig matters more than it looks. An adversarial pass over the first version
       (tmp/night14/forcelog-review.md) showed it billed only 5 kinds, and that deleting
       kForceCtrl, kForceBodyLift or kForceChute from Vehicle::forceKindIsAero -- which
       drops that force out of the sum the header prints -- kept every check green. A
       closure over a subset of the kinds closes on nothing. kForceSide (the hidden-body
       crossflow strips, #947) is the one kind this bench cannot produce; the e2e case
       flight/1328-the-force-ledger-closes-on-the-force-the-ship-was-billed bills 16 of
       them on the shipped spaceplane and asserts the same closure there. */
    Bench b = mkBench();
    b.defs.front().body_lift = 0.6;      // the pod def, as test_body_lift author it
    Part *wing = mkPlate(b.defs, "wing", 20.0, 2.0, 0.05, 1.0);
    setSurface(b.defs.back(), 8.0, true);
    b.v->attachMode(wing, 0, AttachMode::Down);
    Part *elev = mkPlate(b.defs, "elevator", 5.0, 1.0, 0.05, 1.0);
    setSurface(b.defs.back(), 2.0, false);
    b.v->attachMode(elev, 0, AttachMode::Down, 0.0, 3.0);
    Part *canopy = mkPlate(b.defs, "chute", 5.0, 0.3, 0.3, 0.3);
    b.defs.back().chute_area = 6.0;
    b.v->attachMode(canopy, 0, AttachMode::Down, 0.0, -2.5);
    launch(b);
    canopy->chute = ChuteDeployed;
    /* The only way a rig holds a plate off neutral: trim rides in the command
       (vehicle.cpp:5810), and with the stick home cmd is 0 and the hinge never
       bills at all (5817's early-out). It is a Part field, not a def -- the
       pilot's setting, saved with the part. */
    elev->trimDeg = 8.0;
    b.v->recordForceVecs = true;
    fly(b.v, 120.0, 8.0, 12.0, 0.4);
    double sumF[3] = {0.0, 0.0, 0.0};
    double sumT[3] = {0.0, 0.0, 0.0};
    int aeroN = 0, otherN = 0;
    int kindSeen[Vehicle::kForceKindCount] = {};
    for(const Vehicle::ForceVec &fv : b.v->lastForceVecs) {
        kindSeen[fv.kind]++;
        if(!Vehicle::forceKindIsAero(fv.kind)) { otherN++; continue; }
        const glm::dvec3 t = glm::cross(fv.pos, fv.vec);
        sumF[0] += fv.vec.x; sumF[1] += fv.vec.y; sumF[2] += fv.vec.z;
        sumT[0] += t.x; sumT[1] += t.y; sumT[2] += t.z;
        aeroN++;
        printf("[close]   %-38s |F| %9.2f N  arm %6.2f m\n",
               Vehicle::forceKindName(fv.kind), glm::length(fv.vec),
               glm::length(fv.pos));
    }
    printf("[close] %d aero vectors, %d non-air; sum |F| %.2f N vs |lastAeroForce| %.2f N;"
           " sum |tau| %.2f Nm vs |lastAeroTorque| %.2f Nm\n",
           aeroN, otherN, std::sqrt(sumF[0] * sumF[0] + sumF[1] * sumF[1] + sumF[2] * sumF[2]),
           glm::length(b.v->lastAeroForce),
           std::sqrt(sumT[0] * sumT[0] + sumT[1] * sumT[1] + sumT[2] * sumT[2]),
           glm::length(b.v->lastAeroTorque));
    CHECK_TRUE(aeroN >= 4, "the hull billed several distinct aero forces to add up");
    /* And WHICH kinds it billed. A closure over a list that only reaches some of the
       aero kinds does not pin the split for the rest, so name them: every kind the
       aero pass can bill has to be on this hull's list, because the sum below is the
       claim and a kind that never appears is a kind the claim says nothing about.
       An adversarial pass over the first version of this rig
       (tmp/night14/forcelog-review.md) showed it billed 5 of the 8 and that deleting
       kForceCtrl, kForceBodyLift or kForceChute from Vehicle::forceKindIsAero -- which
       drops that force out of the sum -- kept every check green. */
    {
        static const int reach[] = { Vehicle::kForceDrag, Vehicle::kForceLift,
                                     Vehicle::kForceChute, Vehicle::kForceCtrl,
                                     Vehicle::kForceInduced, Vehicle::kForceSurfDrag,
                                     Vehicle::kForceSide, Vehicle::kForceBodyLift };
        int reachN = 0;
        for(int k : reach) {
            if(kindSeen[k]) { reachN++; }
            else { printf("[close]   NOT BILLED: %s\n", Vehicle::forceKindName(k)); }
        }
        CHECK_TRUE(reachN == (int)(sizeof(reach) / sizeof(reach[0])),
                   "every aero kind the pass can bill actually reached this list, so the"
                   " closure below is a closure over all of them and not a subset");
        printf("[close] kinds billed:");
        for(int k = 0; k < Vehicle::kForceKindCount; ++k) {
            if(kindSeen[k]) { printf(" %s x%d", Vehicle::forceKindName(k), kindSeen[k]); }
        }
        printf("\n");
    }
    const glm::dvec3 sumVec(sumF[0], sumF[1], sumF[2]);
    const glm::dvec3 sumTor(sumT[0], sumT[1], sumT[2]);
    CHECK_TRUE(glm::length(sumVec - b.v->lastAeroForce) < 1e-9,
               "the aero vectors ADD UP to the force the ship was billed");
    CHECK_TRUE(glm::length(sumTor - b.v->lastAeroTorque) < 1e-6,
               "and their moments about the COM add up to the torque it was billed");
    /* #1387: the same list read for the axial pair. One more pass, at NO rate: FormArm
       divides each axial force by the q AT ITS OWN MOUNT (#483) while the list holds the
       forces themselves, so at rate 0 those q are one number and the recompute below is
       the same quotient the column takes -- at 0.4 rad/s it is a different one, which is
       exactly the caveat the sweep legend prints about rate_ask rows. This is also the
       only bench here that bills kForceSurfDrag as well as kForceDrag, so it is where
       FormArm's family is genuinely bigger than CpLArm's; the body-lift rig above cannot
       say that, and says so. */
    b.v->lastForceVecs.clear();
    fly(b.v, 120.0, 8.0, 12.0);
    glm::dvec3 unionF(0.0), unionT(0.0), axialF(0.0), axialT(0.0);
    double magHull = 0.0, magAxial = 0.0;
    int nUnion = 0, nPlanform = 0;
    for(const Vehicle::ForceVec &fv : b.v->lastForceVecs) {
        if(fv.kind != Vehicle::kForceDrag && fv.kind != Vehicle::kForceSurfDrag) {
            continue;
        }
        const glm::dvec3 t = glm::cross(fv.pos, fv.vec);
        axialF += fv.vec;
        axialT += t;
        magAxial += glm::length(fv.vec);
        if(fv.kind == Vehicle::kForceDrag) {
            unionF += fv.vec;
            unionT += t;
            magHull += glm::length(fv.vec);
            nUnion++;
        } else {
            nPlanform++;
        }
    }
    CHECK_TRUE(nUnion == 1 && nPlanform > 0,
               "this hull pays the union's axial drag AND surfaces' planform drag, so "
               "the two axial columns describe families of different size here");
    CHECK_NEAR(b.v->lastCpLArm, glm::length(unionT) / glm::length(unionF), 1e-9,
               "CpLArm over a mixed-ship hull: still just the union vector");
    CHECK_NEAR(b.v->lastFormArm, glm::length(axialT) / glm::length(axialF), 1e-9,
               "FormArm = the same quotient over union force plus every planform force, "
               "the family FormCp= weights by area");
    /* "At one flow every axial force is PARALLEL, so a family's net force IS its bill
       sum" is why the RELATIVE arm floor cannot bite on CpLArm head-on: there is nothing
       for it to cancel, and the ratio is exactly 1. It can only bite on FormArm, and only
       once w x r (the sweep, #483) points two axial forces apart. The claim is arithmetic
       on this list, so pin it here instead of leaving it in prose -- a hull whose axial
       forces stopped being parallel (a second flow direction, split silhouette normals)
       reddens it, and that is the case where the floor starts mattering. */
    CHECK_NEAR(glm::length(axialF), magAxial, 1e-9 * std::max(1.0, magAxial),
               "the union axial family sums the same with sign as without: no line of "
               "action to cancel, so the relative floor has nothing to do here");
    /* The same sentence about CpLArm's family would be |v| == |v| -- nUnion is one, so
       there is no second vector to disagree with, and a pin there cannot fail. Dropped
       rather than kept. What the mixed rig CAN say, and what the body-lift rig above
       cannot (all its parts are BODY parts), is that the planform vectors are not
       numerically decorative: they carry 39% of the family's force here (2 769 N of
       7 069 N), which is why FormArm and CpLArm are quotients over differently-sized
       sets at all. If the axial pass stopped charging wings for their planform, that
       share collapses and this rig stops telling the two columns apart -- so pin the
       share, not the tautology. */
    CHECK_TRUE(magAxial - magHull > 0.2 * magAxial,
               "the surfaces' planform drag is a fifth or more of the axial family "
               "(measured 2 769 N of 7 069 N), so the two axial columns really are "
               "quotients over different-sized families on this rig");
    /* The mixed ship is where the two stations and the two levers part company outright:
       CpL +0.7964 against a 0.1967 m lever, and FormCp -0.3763 against 0.0929 m. A
       static-margin argument built out of the station columns is off by four here while
       the ship holds one wing 2 m aft and a silhouette whose cp sits AHEAD of the COM --
       the sign of a Cp says which way the bill leans, and says nothing at all about how
       far from the flow line it is, which is the only part that turns. */
    CHECK_TRUE(b.v->lastCpLArm < 0.5 * std::fabs(b.v->lastCpLever) + 1e-9,
               "the axial station overstates its lever by a factor 4 on this rig (0.20 m "
               "against 0.80 m); the pin keeps half of that as headroom so a tuned cd does "
               "not redden it, while still refusing a column that agrees with CpL");
    CHECK_TRUE(b.v->lastFormArm < 0.5 * std::fabs(b.v->lastFormCpLever) + 1e-9,
               "and so does the form-drag station: FormCp -0.38 m against a lever of "
               "0.093 m");
    printf("[1387] mixed ship, no rate: CpL %+.4f CpLArm %.4f | FormCp %+.4f FormArm "
           "%.4f (union x%d + planform x%d) | axial net %.0f N = bill %.0f N; hull %.0f N "
           "= bill %.0f N\n",
           b.v->lastCpLever, b.v->lastCpLArm, b.v->lastFormCpLever, b.v->lastFormArm,
           nUnion, nPlanform, glm::length(axialF), magAxial, glm::length(unionF), magHull);
    b.v->recordForceVecs = false;
    teardown(b);
}

int main() {
    test_surface_sweep();
    test_lift_system_merge();
    test_induced_sum_is_sign_blind();
    test_surface_authority_curve();
    test_heat_hooks();
    test_body_lift();
    test_body_lift_mount_flip_invariance();
    test_body_lift_stays_out_of_the_surface_systems();
    test_hull_lift_dial_walks_the_margin_with_surfaces();
    test_hull_only_build_answers_the_pair();
    test_hull_lift_arm_is_the_projected_centroid();
    test_the_lifting_body_pair_is_fitted();
    test_the_shipped_wing_meets_the_flow_three_ways();
    test_every_jet_affords_its_exhaust();
    test_rate_column();
    test_neutral_fin_alpha_gate();
    test_force_resolved_on_hull_axes();
    test_dyn_pressure_and_its_peak();
    test_the_force_list_closes_on_the_aero_columns();
    test_hinge_travel();
    printf("%d checks, %d red\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}

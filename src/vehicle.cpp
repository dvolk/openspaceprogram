// vehicle.cpp -- Vehicle's method definitions + ship building + spawn scenarios.
#include "vehicle.h"

#include <algorithm>
#include <bit>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <map>
#include <numbers>
#include <stdexcept>

#include "buildings.h" // find_launch_site, buildingOrient (a pad's own axes)
#include "angmath.h"   // acosUnit: the one acos(clamp) spelling (#622)
#include "crew.h"      // CrewRoster (the names a vehicle may not take)
#include "eva.h"       // Kerbal (a kerbal-rooted def builds this subclass)
#include "game.h"      // Game (the parts catalog, the part shader, the star)
#include "inventory.h" // inventorySetOwner (the suit's pockets ride its vehicle)
#include "resdir.h"    // resdir::path
#include "system.h"    // System (spawn_vehicle resolves the home body's SOI)
#include "drag.h"      // the drag law (airDensity / dragForce / soundSpeedFromT)
#include "insolation.h" // starFromBody / skyAtZenith: the star over THIS hull (#724 D)
#include "groundtemp.h" // groundTemperature / followAirTemperature (#724 C, #724 D)
#include "equirect.h"  // equirectDir: the game's ONE (lat,lon) -> direction law
#include "gimbal.h"    // the engine-gimbal law (gimbalDir / gimbalStep)
#include "rcs.h"       // the RCS nozzle allocator (rcsAllocate)
#include "wheel.h"     // the landing-gear ground law (wheel::force)
#include "constants.h" // kSoiMargin, kShipGround*, kTerrainBand

/* The part tree becomes ONE rigid body: a btCompoundShape of the part hulls at their
   authored ship-local poses, so a part has a DERIVED pose and never a body of its own
   (vehicle.h's "the ship as ONE rigid body"). Poses are resolved parent-first in the
   def's construction order -- that is what this walk does, and nothing welds anything:
   the era when every part was its own welded body is what the compound replaced
   (physics.cpp:30-34, and reports/physics-vs-bullet2026_11_25 for the whole history).
   The catalog must outlive the ship (the partDefs point into it). */
void build_ship_structure(Vehicle *ship, const ShipDef &def, Shader *partsshader)
{
    printf("Building ship '%s' (%d parts)\n", def.name.c_str(), (int)def.parts.size());

    /* 0) partition into physical parts (a Body each) and virtual fuel links; remap
       parent indices -- a fuel link can never be a parent. */
    std::vector<ShipPart> physical;
    std::vector<const ShipPart *> links;
    std::map<size_t, size_t> physIndex;  // def.parts index -> physical index
    for(size_t i = 0; i < def.parts.size(); i++) {
        const ShipPart &sp = def.parts[i];
        if(sp.isFuelLink()) {
            links.push_back(&sp);
            continue;
        }
        physIndex[i] = physical.size();
        physical.push_back(sp);
        if(physical.back().parent >= 0) {
            auto it = physIndex.find((size_t)physical.back().parent);
            if(it == physIndex.end()) {
                throw std::runtime_error("build_ship: parent of '" + sp.id
                                         + "' is a fuel link (virtual parts cannot be parents)");
            }
            physical.back().parent = (int)it->second;
        }
    }

    int controllerIdx = def.controllerIndex();
    auto cit = physIndex.find((size_t)controllerIdx);
    if(cit == physIndex.end()) {
        throw std::runtime_error("build_ship: controller is a fuel link");
    }
    const size_t n = physical.size();

    /* 1) relative poses in a canonical frame: root at origin, +Z = stack axis. */
    std::vector<glm::dvec3> pos(n);
    std::vector<glm::dmat3> rot(n);
    pos[0] = glm::dvec3(0.0);
    rot[0] = glm::dmat3(1.0);
    for(size_t i = 1; i < n; i++) {
        const ShipPart &sp = physical[i];
        const ShipPart &pp = physical[(size_t)sp.parent];
        const glm::dvec3 &pPos = pos[(size_t)sp.parent];
        const glm::dmat3 &pRot = rot[(size_t)sp.parent];
        // one solver for flight and the editor, so they can never disagree
        const AttachPose ap = solveEdge(pPos, pRot, *pp.def, *sp.def, sp.attach,
                                        sp.parentNode, sp.childNode,
                                        sp.contactPoint, sp.contactNormal,
                                        sp.angle, sp.roll, sp.offset, sp.shift);
        pos[i] = ap.childPos;
        rot[i] = ap.childRot;
    }

    for(size_t i = 0; i < n; i++) {
        const PartDef &pd = *physical[i].def;
        /* The one mint (#278): render assets, collision hull, id, resources,
           the chute canopy and the engine shroud. build_ship hand-rolled this
           block, so a field added to Part landed in the save path and not here
           (#278 caught exactly that for the shroud). A fresh ship takes the
           def's ship-level margin, empty tanks and no findings; build_ship's
           Vehicle::init() call then tops every tank up. */
        Part *part = make_part(pd,
                               resolveHullMargin(def.hull_margin, pd.hull_margin),
                               nullptr, nullptr, physical[i].id, partsshader);
        part->stage = physical[i].stage;
        // Authored trim (load_ship_def refused it on a part that cannot use one).
        part->trimDeg = physical[i].trim;

        if(i == 0) {
            ship->setRoot(part);
        } else {
            const ShipPart &sp = physical[i];
            /* pos[i]/rot[i] are already ship-local (S = the root's frame): the pad
               shift and world orient apply uniformly, so they cancel. */
            ship->attach(part, (size_t)sp.parent, pos[i], rot[i]);
        }
    }
    /* The shroud state is LIVE -- staging can drop the child below. */
    for(size_t i = 0; i < n; i++) {
        Part *p = ship->parts[i];
        if(p->shroud == nullptr) { continue; }
        printf("[shroud] %s: %s (%s over %s)\n", p->id.c_str(),
               ship->hasChildBelow(p) ? "shrouded" : "bare",
               p->def->shroud.c_str(), p->def->mesh.c_str());
        fflush(stdout);
    }

    /* #1151: an AUTHORED pre-docked pair. A stack edge between two docking ports can
       be a through-stack (the child's mating node points back at the parent's, so the
       pair reads as one long adapter) or two ships that met nose to nose (the child's
       mating node points the SAME way, so the solver turns the child end over end and
       the two funnels meet face to face). The second is a dock that the def happens to
       be carrying as one hull, and it has to survive as one: without a seam nothing can
       cut it, so the player builds two vessels and gets one with no way back apart.

       The test is the dock's own law rather than the node names, because the built tree
       keeps no node names: the bores must be anti-parallel inside kDockAlign, and the
       faces the ports present to each other (dockFace -- whichever end points at the
       neighbour) must be within the distance the dock would have captured at. A
       through-stack reads +1 on the bore test; a nose-to-nose pair the author gapped
       apart fails the face test, and a seam would promise a split that the dock itself
       would never have agreed to. */
    /* #1151: a def can carry a dock. See Vehicle::noteAuthoredDockSeams. */
    std::map<std::string, std::string> seamNames;
    for(size_t i = 1; i < n; i++) {
        if(!physical[i].undockAs.empty()) {
            seamNames[physical[i].id] = physical[i].undockAs;
        }
    }
    ship->noteAuthoredDockSeams(seamNames, def.name);

    ship->controller = ship->parts[cit->second];

    /* 4) resolve the fuel links (ids -> Part*). Reject cycles: the drain model
       requires a DAG. */
    if(!links.empty()) {
        std::map<std::string, Part *> idToPart;
        for(size_t i = 0; i < n; i++) {
            idToPart[physical[i].id] = ship->parts[i];
        }
        for(size_t k = 0; k < links.size(); k++) {
            const ShipPart *lk = links[k];
            auto f = idToPart.find(lk->from);
            auto t = idToPart.find(lk->to);
            if(f == idToPart.end()) {
                throw std::runtime_error("build_ship: fuel link '" + lk->id
                                         + "' references unknown part '" + lk->from + "'");
            }
            if(t == idToPart.end()) {
                throw std::runtime_error("build_ship: fuel link '" + lk->id
                                         + "' references unknown part '" + lk->to + "'");
            }
            ship->fuelLinks.push_back(Vehicle::FuelLink{ f->second, t->second });
        }
        // Cycle check over fuel GROUPS (not parts).
        ship->buildFuelGroups();
        std::map<int, std::vector<int>> dag;  // fuelGroup -> outgoing fuelGroups
        for(size_t k = 0; k < ship->fuelLinks.size(); k++) {
            int a = ship->fuelLinks[k].from->fuelGroup;
            int b = ship->fuelLinks[k].to->fuelGroup;
            if(a < 0 || b < 0) { continue; }  // an endpoint in no group (a barrier)
            if(a != b) { dag[a].push_back(b); }
        }
        std::map<int, int> color;  // 0 = white, 1 = grey, 2 = black
        for(auto it = dag.begin(); it != dag.end(); ++it) { color[it->first] = 0; }
        for(size_t k = 0; k < ship->fuelLinks.size(); k++) {
            int a = ship->fuelLinks[k].from->fuelGroup;
            if(a >= 0) { color[a] = 0; }
        }
        std::function<bool(int, std::string&)> dfs = [&](int u, std::string &path) -> bool {
            color[u] = 1;
            for(size_t i = 0; i < dag[u].size(); i++) {
                int v = dag[u][i];
                if(color[v] == 1) { return true; }  // back-edge -> cycle
                if(color[v] == 0 && dfs(v, path)) { return true; }
            }
            color[u] = 2;
            return false;
        };
        for(auto it = dag.begin(); it != dag.end(); ++it) {
            if(color[it->first] == 0) {
                std::string path;
                if(dfs(it->first, path)) {
                    throw std::runtime_error("build_ship: fuel links form a cycle "
                                             "(a two-way link is not allowed)");
                }
            }
        }
    }

}

void build_ship(Vehicle *ship, const ShipDef &def, Shader *partsshader,
                       const glm::dvec3 &base, const glm::dmat3 &orient,
                       double supportMargin, const glm::dvec3 &supportUp)
{
    build_ship_structure(ship, def, partsshader);
    ship->init();  // seed the tanks full (a pad ship lifts off with a full load)
    /* Pad placement: the inflated hull bottom just touches the pad top plus the
       support's margin, measured along the LOCAL VERTICAL -- not the ship's own
       axis, which is only "up" for a vertical rocket (#846). Work in frame S:
       upS is the vertical expressed there, and each part's hull AABB contributes
       its lowest corner along upS (getAabb already inflates by the part margin). */
    const glm::dvec3 upS = glm::transpose(orient) * supportUp;
    double lowest = 1e30;
    for(size_t i = 0; i < ship->parts.size(); i++) {
        const Part *p = ship->parts[i];
        btVector3 lo, hi;
        p->body->shape->getAabb(Vehicle::toBt(p->localPos, p->localRot), lo, hi);
        // AABB support along upS: per axis, the lo corner when upS points that
        // way, else hi -- the min of dot(corner, upS) over the eight corners.
        const double s =
              (upS.x > 0.0 ? lo.getX() : hi.getX()) * upS.x
            + (upS.y > 0.0 ? lo.getY() : hi.getY()) * upS.y
            + (upS.z > 0.0 ? lo.getZ() : hi.getZ()) * upS.z;
        lowest = std::min(lowest, s);
    }
    assert(lowest < 1e30 && "build_ship: a built ship has no parts to measure");
    const glm::dvec3 shift = upS * (supportMargin - lowest);
    ship->placeShip(base + orient * shift, orient);
    ship->enterWorld();
}

// Resolve the reference frame that owns a world position
static Frame *resolve_frame_by_soi(Frame *root, glm::dvec3 worldPos) {
    Frame *cur = root;
    while(true) {
        Frame *best = NULL;
        double best_d = 1e30;
        for(Frame *c : cur->children) {
            double d = glm::length(worldPos - c->root_pos);
            if(d < c->soi && d < best_d) {
                best = c;
                best_d = d;
            }
        }
        if(best == NULL) { return cur; }
        cur = best;
    }
}

/* Starting scenarios (see ScenarioDef in vehicle.h). Named members (#715): a
   misspelled one is a compile error, where a positional row handed a value to the wrong
   slot and still built -- and every flight golden in e2e/cases/flight/ was tuned off one
   of these rows, so a silent slot shift is expensive to notice. Members left out keep the
   default member initializer they show in vehicle.h, which is what static storage used to
   give them, so a row reads as its differences from a plain circular bed. name, dev_only
   and ell_phase have NO default and are written on every row: ell_phase because its zero
   means periapsis rather than circular, dev_only because an omitted one hands a dev bed to
   the player. That is the only -Wmissing-field-initializers this table can still emit, where
   it used to emit 266 and nobody read any of them (#991). It is a narrow arm: it blames this
   closing brace rather than the row, and not at all under `make test`, which compiles src
   without -Wall. So the table's real guards are the ones that run -- check_vab_gate() and
   check_ellipse_beds() in test_scenarios, and spawn_vehicle()'s assert on the apsides, which
   an ellipse row cannot get wrong by omission now that peri_alt/apo_alt default to 0. Note
   that 0 is a LEGAL periapsis (exactly at the mean-sea datum), so an apsis can never read as
   "unused". Members must also stay in STRUCT ORDER: writing .alt_frac after .ell_phase is
   "designator order ... does not match declaration order", which is worth knowing before a
   row looks mis-sorted. Only "pad" -- dev_only written false -- shows in the VAB dropdown
   without --dev-scenarios. */
static const ScenarioDef kScenarios[] = {
    {.name = "pad", .dev_only = false, .on_pad = true, .ell_phase = -1},
    {.name = "rot-orbit", .dev_only = true, .alt_frac = 0.85, .ell_phase = -1},
    /* Same bed about the EQUATOR rather than the rail plane (#182): they differ by
       exactly the axial tilt. */
    {.name = "rot-orbit-eq", .dev_only = true, .alt_frac = 0.85, .ell_phase = -1,
     .eq_plane = true},
    {.name = "inertial-orbit", .dev_only = true, .alt_frac = kInertialOrbitFrac,
     .ell_phase = -1},
    {.name = "high-orbit", .dev_only = true, .alt_frac = 5.0, .ell_phase = -1},
    {.name = "high-polar", .dev_only = true, .alt_frac = 5.0, .polar = true,
     .ell_phase = -1},
    /* In-atmosphere "flying" beds (science.h). atmo_frac is a fraction of the
       atmosphere top, matching the science bands, so a bed lands in its band on
       every body (#99). */
    {.name = "flying-low", .dev_only = true, .alt_frac = 0.1, .ell_phase = -1,
     .atmo_frac = true},
    {.name = "flying-high", .dev_only = true, .alt_frac = 0.5, .ell_phase = -1,
     .atmo_frac = true},
    /* flying-low's altitude, but SUBORBITAL: its circular speed (2.4 km/s inertial,
       2.2 km/s of AIR on Kerbin) puts ~700 g of drag on the shipped jet at the
       instant it spawns, which is a chute-entry rig, not an airframe test. 0.08 of
       the air-relative circular speed starts level at 180 m/s on Kerbin -- 3.0x the
       59 m/s stall speed of a 3 t two-wing hull at this bed's 8.5 km. That multiple
       went UP when the air changed: the bed sits at 0.1 of the air top, so #682's
       85 km sky lifted it from 7 km, and #686's warmer column put 1.9x the air there
       that used to be there (0.502 kg/m3 where the 5500 m exponential left 0.267);
       a stall speed goes as 1/sqrt(rho), so the 71 m/s of the old 7 km air is 59 m/s
       here.
       74.6 m/s on Duna and 267 m/s on Eve (3.4x stall in thick air: a hard start)
       (#451). Duna is the body this cut both ways on: the bed's airspeed is a
       fraction of circular speed, so it barely moved when #700 lifted the top 50 ->
       65 km (spawn line: 74.6 m/s of air at 6499 m), but the AIR at it went from
       0.035 to 0.0094 kg/m3 and a stall goes as 1/sqrt(rho). That hull's 122 m/s of
       Duna stall is ~235 m/s now, so this bed spawns it at 0.32x stall instead of
       0.61x -- a born drop rather than a glide -- while the skiff's own stall at that
       density, ~78 m/s by the README's arithmetic, is essentially the bed's speed.
       Shay and Laythe went the other way when #700 warmed them: their beds moved out
       to 9.5 and 10.5 km and their airspeeds barely moved with them (163.4 and
       152.0 m/s of air), because 0.08 of circular speed does not read the column.
       What moved under them is the SOUND speed at the bed -- 302.5 and 298.4 m/s
       where 275.0 and 246.0 used to be -- so those two beds open at Mach 0.54 and
       0.51 instead of 0.60 and 0.62: no born drop, but the flow regime changed
       anyway, and no test was watching.
       #451's per-body multiples want re-measuring; #693 is the fix that stops them
       mattering, by keying a bed to the airframe's trimmed glide rather than to the
       body's column. What the bed does not fix is what it
       exposes: at these speeds the shipped hulls drag as ~31 m^2 of bluff body at
       Cd 0.76, so the jet bleeds 180 -> 103 m/s and sinks ~65 m/s while the aero
       torque weathervanes it back to zero AoA, which zeroes its lift (#454/#399;
       those two are pre-#686 measurements in 7 km air, so the denser column should
       shorten both). */
    {.name = "flying-slow", .dev_only = true, .alt_frac = 0.1, .ell_phase = -1,
     .atmo_frac = true, .speed_frac = 0.08},
    /* The same altitude band at an airspeed an airframe CRUISES at rather than
       2.5x it. 0.08 of the air-relative circular speed (flying-slow) suits hulls
       that fly at several hundred m/s; a light wing trims near 70-90 m/s, so that
       bed spends the first 40 s of every run trading the excess for height and
       coming back through a phugoid (the shipped skiff, 6 s samples: 110 -> 13 m/s
       and back, 1.0 km of altitude).
       This one starts near the trim point instead: 80 m/s of air on Kerbin, ~33 m/s
       on Duna, ~120 m/s on Eve. Speed alone is not a trim: aimed along the air the
       shipped skiff settles at its zero-moment AoA of 2.5 deg, which was 50..64 m/s
       of flight against a 10..12 m/s sink and 5.6 kN of weight. The trimmed template
       (skiff_trim, 12 deg of elevator) held 4.9 deg and glided at 47..50 m/s once its
       phugoid damps -- the design
       point (#568 re-measured both on the pod-on-tank hull; the one-piece spindle
       this replaces sat at 1.6 deg hands off and dove to 130 m/s). The bed gives the
       airspeed; the airframe brings the angle of attack, and the launch AoA prints on
       the Spawn line so a bed that is not trimmed is visible without a --drag-log
       (#569).
       CAVEAT, since #686: the 47..50 m/s glide was measured in 7 km air at rho 0.346.
       This bed now spawns in 8.5 km air at rho 0.502, where skiff_trim settles at
       ~43 m/s (q 487 Pa) and the untrimmed skiff at ~60 m/s (q 1021 Pa) -- e2e 490's
       40.7 m/s is the BOTTOM of skiff's phugoid arc at t=19 s, not a settle, so do not
       read a trim speed off it. Either way the 0.0356 factor that was chosen to BE the
       trim point is now ~1.9x it and every flying-cruise run opens with a deeper
       zoom-climb than the one those numbers describe (#693). The factor is gravity-keyed,
       not air-keyed -- which is what #693 is about, and what flying-trim below fixes. */
    {.name = "flying-cruise", .dev_only = true, .alt_frac = 0.1, .ell_phase = -1,
     .atmo_frac = true, .speed_frac = 0.0356},
    /* The same height band keyed to the AIRFRAME instead of to gravity (#693). The
       authored number is a LOAD, q/g = 50.9 kg/m^2, so the bed bills that load in whatever
       field the body actually pulls with at the bed: dynamic pressure = load x g(alt),
       speed = sqrt(2 q / rho(alt)). Measured, not derived -- skiff_trim settles at
       43.0 m/s in 0.527 kg/m^3 at 8.07 km, which is q 487 Pa in the 9.56 m/s^2 Kerbin
       pulls with there, hence 50.9. One load, each body's own air and gravity: ~44 m/s on
       Kerbin, ~59 on Eve (g 16.3), ~175 on Duna (g 2.83 in 9.4e-3 kg/m^3, Mach 0.77).
       Authoring a q instead -- the tempting reading, and the one first written here -- is
       off by exactly the body's gravity, because trim q = W/(S CL) carries the planet's
       g: measured on this bed it leaves the hull 2x UNDER the lift it needs on Eve and
       1.8x OVER on Duna, i.e. the very "a drop wearing a cruise bed's name" complaint
       #693 makes about flying-cruise, relocated from heights to bodies.
       Trim is still the hull's business: 50.9 is skiff_trim's load, and the untrimmed
       skiff's is 2.1x that, so skiff, racer and jet all start off-trim here by
       construction -- exactly as flying-cruise is off-trim for the skiff. Deriving the
       load from the hull needs a trim AoA, and no code has one yet (#569). */
    {.name = "flying-trim", .dev_only = true, .alt_frac = 0.1, .ell_phase = -1,
     .atmo_frac = true, .speed_load = 50.9},
    {.name = "ellipse-peri", .dev_only = true, .ell_phase = 0, .peri_alt = 10e3,
     .apo_alt = 1000e3},
    {.name = "ellipse-apo", .dev_only = true, .ell_phase = 1, .peri_alt = 10e3,
     .apo_alt = 1000e3},
    {.name = "ellipse-mid", .dev_only = true, .ell_phase = 2, .peri_alt = 10e3,
     .apo_alt = 1000e3},
    /* Periapsis under the surface: the departure shape a burn leaves behind
       (high and receding, conic meets the ground). Rails must accept it. */
    {.name = "ellipse-low", .dev_only = true, .ell_phase = 2, .peri_alt = -100e3,
     .apo_alt = 2000e3},
    {.name = "escape", .dev_only = true, .alt_frac = 0.85, .ell_phase = -1,
     .esc_frac = 2.0},
    /* the absolute-radius distance ladder (see ScenarioDef) */
    {.name = "neptune", .dev_only = true, .ell_phase = -1, .abs_r = 4.495e12},
    {.name = "oort", .dev_only = true, .ell_phase = -1, .abs_r = 1.0e15},
    {.name = "interstellar", .dev_only = true, .ell_phase = -1, .abs_r = 1.0e17},
    /* Heliocentric beds at a planet's semi-major axis (abs_r from
       res/systems/solar_system*.json). The transfer planner only lists children of the
       orbited body, so a planet->planet transfer needs a Sun-centred start. */
    {.name = "heli-mercury", .dev_only = true, .ell_phase = -1, .abs_r = 5.7914e10},
    {.name = "heli-earth", .dev_only = true, .ell_phase = -1, .abs_r = 1.4961e11},
    {.name = "heli-jupiter", .dev_only = true, .ell_phase = -1, .abs_r = 7.7815e11},
    {.name = "heli-uranus", .dev_only = true, .ell_phase = -1, .abs_r = 2.8698e12},
};

const ScenarioDef *scenario_by_name(const std::string &name) {
    for(size_t i = 0; i < sizeof(kScenarios) / sizeof(kScenarios[0]); i++) {
        if(kScenarios[i].name == name) { return &kScenarios[i]; }
    }
    std::string avail;
    for(size_t i = 0; i < sizeof(kScenarios) / sizeof(kScenarios[0]); i++) {
        if(i) { avail += ", "; }
        avail += kScenarios[i].name;
    }
    throw std::runtime_error("unknown scenario '" + name
                             + "' (available: " + avail + ")");
}

std::string bed_refusal(const ScenarioDef &sc, const TerrainBody &home, double alt_m) {
    /* A load-keyed bed (#693) asks for an airspeed, so it needs air to fly in. The
       predicate is the aero pass's own `physical()`, not `top() > 0`: a body may author a
       render-only rim (an `height` with no density profile, which the loader allows on
       purpose), which has a top and no air at all. */
    if(sc.speed_load > 0.0) {
        if(!home.surface.atmosphere.physical()) {
            return "bed '" + std::string(sc.name) + "' needs air, and " + home.name
                 + " has none -- pick a bed that does";
        }
        /* An asked altitude (#817) can walk such a bed out of the air on a body that HAS
           air, just none up there. Ask it here, at the door, with the body and the height
           both known: spawn_vehicle's matching throw is a backstop that cannot be caught
           -- apply_scenarios runs inside Game::settleVehicles, outside main's try -- so
           past this door it aborts the process instead of printing an error. */
        if(!std::isnan(alt_m)
           && airDensity(dragAtm(home.surface.atmosphere, home), alt_m) < kRhoFloor) {
            char h[32];
            snprintf(h, sizeof h, "%.0f", alt_m);
            return "bed '" + std::string(sc.name) + "' needs air, and " + home.name
                 + " has none at " + h + " m -- pick a lower alt, or a bed that flies "
                 "without air";
        }
    }
    return "";
}

size_t scenario_count() {
    return sizeof(kScenarios) / sizeof(kScenarios[0]);
}

const char *scenario_name_at(size_t i) {
    return kScenarios[i].name;   // caller bounds-checks against scenario_count()
}

bool scenario_dev_only_at(size_t i) {
    return kScenarios[i].dev_only;
}

// Nose (local +Z) along `dir`; roll axis = the coordinate axis most orthogonal to
// dir, so it is never singular for a unit dir.
glm::dmat3 faceAlong(const glm::dvec3 &dir)
{
    const glm::dvec3 z = glm::normalize(dir);
    const glm::dvec3 refs[3] = { {1, 0, 0}, {0, 1, 0}, {0, 0, 1} };
    int best = 0;
    for(int i = 1; i < 3; i++) {
        if(fabs(glm::dot(refs[i], z)) < fabs(glm::dot(refs[best], z))) best = i;
    }
    const glm::dvec3 x = glm::normalize(refs[best] - glm::dot(refs[best], z) * z);
    const glm::dvec3 y = glm::cross(z, x);
    return glm::dmat3(x, y, z);
}

// The same basis with the roll NAMED: +Y along `up_ref` once its component along
// the nose is removed. The one above picks its roll axis from three candidates,
// and a candidate is chosen by comparison, so `dir` tilting a degree or two off
// a coordinate plane rotates the whole airframe 90 deg about its own nose.
glm::dmat3 faceAlong(const glm::dvec3 &dir, const glm::dvec3 &up_ref)
{
    const glm::dvec3 z = glm::normalize(dir);
    const glm::dvec3 y0 = up_ref - glm::dot(up_ref, z) * z;
    assert(glm::length2(y0) > 1e-12);   // up_ref along the nose: no roll to solve for
    const glm::dvec3 y = glm::normalize(y0);
    const glm::dvec3 x = glm::cross(y, z);
    return glm::dmat3(x, y, z);
}

/* An asked bed aim (#1220). The compass pair first: heading from local NORTH toward
   east (the atlas reading; buildingair's heading is about a platform deck's +X, which is
   a different quantity), pitch up out of the plane that basis spans. The basis is the
   caller's, so this stays axis-agnostic -- spawn_vehicle hands it the body's ROTATING
   frame, the one equirect.h owns.
   |pitch| = 90 is a direction, not a singularity: cos(p) carries the heading terms away
   and the answer is straight up (or down), where a heading asks for nothing. */
glm::dvec3 bedNoseDir(const glm::dvec3 &up, const glm::dvec3 &east,
                      const glm::dvec3 &north, double heading_deg, double pitch_deg) {
    const double h = glm::radians(heading_deg), p = glm::radians(pitch_deg);
    const double cp = std::cos(p);
    return glm::normalize(north * (std::cos(h) * cp) + east * (std::sin(h) * cp)
                          + up * std::sin(p));
}

/* The attitude of an aimed bed: nose along `nose`, roll named by the local up -- with the
   vertical case folded in rather than branched. The reference is up*cos(p) - ahead*sin(p),
   where sin(p) = dot(nose, up) and `ahead` is the horizon bearing the azimuth aimed: for
   any aim short of vertical that is parallel to up itself (up - (up.nose)nose = cos(p) x
   this), so faceAlong picks the same hull it always did, and at vertical -- where up is
   parallel to the nose and faceAlong's own pick degenerates into whichever coordinate
   plane is nearest, the 90 deg twist #451 removed -- it is the continuous limit instead.
   The sign of the sin(p) term is the whole content at vertical: nose UP leaves the hull's
   top TRAILING at -ahead, nose DOWN leaves it LEADING at +ahead. Both signs are load
   bearing: a descending vertical aim given the up-nose limit arrives 180 deg rolled, and
   an asked aoa= then rides the reversed +X -- moving the nose the wrong way in the world
   while the aero law goes on reporting AoA +4.0, so the ship's own readout cannot see it.
   tests/test_scenarios.cpp pins the two sides meeting. */
glm::dmat3 bedAttitude(const glm::dvec3 &nose, const glm::dvec3 &up,
                       const glm::dvec3 &east, const glm::dvec3 &north,
                       double heading_deg) {
    const double sp = glm::dot(nose, up);
    const double cp = std::sqrt(std::max(0.0, 1.0 - sp * sp));
    const double h = glm::radians(heading_deg);
    const glm::dvec3 ahead = north * std::cos(h) + east * std::sin(h);
    return faceAlong(nose, up * cp - ahead * sp);
}

/* Then the three turns the FLIGHT PATH does not take: roll about the hull's +Z, yaw
   about its +Y and incidence about its +X, post-multiplied so they read as body-frame
   turns. faceAlong(dir, up) builds the hull as (left, up, nose) -- x = cross(y, z), so
   +X is the pilot's LEFT -- and the signs below are chosen for the reading a player
   types, not for the axes:
     roll +  tips the top toward -X, i.e. the RIGHT wing down (bank right);
     yaw +   sends the nose toward the pilot's right, so it needs Ry(-yaw), since the
             right-hand rule about +Y would send it toward +X = left;
     aoa +   sends the nose ABOVE the flow, so it needs Rx(-aoa), since the right-hand
             rule about +X sends +Z down toward -Y. That sign is drag.h's alpha and the
             SURFACE AoA readout's, so `aoa=4` and the row's `AoA=+4.0` are one angle.
   That is the same sense as heading above (clockwise seen from above) and the opposite
   of the hull axes, which is worth knowing when reading a --drag-log Beta row back into
   a spawn line. tests/test_scenarios.cpp pins all three against the basis. */
glm::dmat3 bedHullTurns(const glm::dmat3 &att, double roll_deg, double yaw_deg,
                        double aoa_deg) {
    /* Applied yaw, then bank, then incidence -- att * Ryaw * Rbank * Ralpha -- because
       post-multiplying makes each turn happen about the axes the previous ones left:
         yaw about the aimed-but-still-upright +Y, so a sideslip stays a sideslip (bank
         first and yaw=3 at roll=90 is a spin about the nose instead);
         bank about the nose that yaw left, so `roll=` never moves the nose;
         incidence LAST, about the wing span in its FINAL attitude -- the axis drag.h
         measures alpha about. Incidence before the bank (which is how this first
         shipped) leaves a banked hull's asked incidence short of the row's AoA: aoa=4
         with roll=90 read AoA +0.0 and Beta -4.2, the incidence silently converted into
         sideslip, which is the #459 trap in the ask rather than the readout.
       No order makes all three exact at once -- with a yaw AND a bank asked together the
       row's alpha carries a cross term -- so the pairs are pinned in test_scenarios and
       the triple's residual is stated there rather than here, where it would go stale. */
    glm::dmat3 out = att;
    if(yaw_deg != 0.0) {
        const double r = glm::radians(-yaw_deg);
        const double c = std::cos(r), s = std::sin(r);
        out = out * glm::dmat3(glm::dvec3(c, 0.0, -s), glm::dvec3(0.0, 1.0, 0.0),
                               glm::dvec3(s, 0.0, c));
    }
    if(roll_deg != 0.0) {
        const double r = glm::radians(roll_deg);
        const double c = std::cos(r), s = std::sin(r);
        out = out * glm::dmat3(glm::dvec3(c, s, 0.0), glm::dvec3(-s, c, 0.0),
                               glm::dvec3(0.0, 0.0, 1.0));
    }
    if(aoa_deg != 0.0) {
        const double r = glm::radians(-aoa_deg);
        const double c = std::cos(r), s = std::sin(r);
        out = out * glm::dmat3(glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(0.0, c, s),
                               glm::dvec3(0.0, -s, c));
    }
    return out;
}

/* bedNoseDir read backwards, for the azimuth the player did NOT type: a lone `pitch=`
   lifts whatever path the bed had already settled onto, it does not steer the hull due
   north. So the azimuth comes from the velocity that bed had, projected into the horizon
   -- across the up is the only plane a flight-path azimuth lives in. A purely radial
   path has none to inherit and answers north, which is harmless because bedNoseDir
   ignores heading entirely at |pitch| = 90, where a radial velocity and an asked pitch
   meet. tests/test_scenarios.cpp pins the quadrant and the radial answer. */
double bedPathAzimuth(const glm::dvec3 &air, const glm::dvec3 &up,
                      const glm::dvec3 &east, const glm::dvec3 &north) {
    const glm::dvec3 across = air - up * glm::dot(air, up);
    if(glm::length2(across) <= 1e-18) { return 0.0; }
    return glm::degrees(std::atan2(glm::dot(across, east), glm::dot(across, north)));
}

/* Rodrigues: `v` turned by `ang` [rad] about the UNIT `axis`. Written out instead
   of through a quaternion because a bed turn rotates three vectors and builds no
   attitude, and vehicle.cpp builds attitudes with faceAlong, not quaternions. */
static glm::dvec3 rotAbout(const glm::dvec3 &axis, double ang, const glm::dvec3 &v) {
    const double c = std::cos(ang), s = std::sin(ang);
    return v * c + glm::cross(axis, v) * s + axis * glm::dot(axis, v) * (1.0 - c);
}

glm::dvec3 bedTurnTo(double &tilt_deg, const glm::dvec3 &rhat,
                     const glm::dvec3 &vhat, const glm::dvec3 &want)
{
    const glm::dvec3 nraw = glm::cross(rhat, vhat);
    const double nl = glm::length(nraw);
    assert(nl > 1e-9);   // a bed with no plane has no heading either
    const glm::dvec3 n0 = nraw / nl;
    /* How far the asked-for point sits out of the bed's plane: |want| = |n0| = 1,
       so asin is exact and the answer is within +-90 deg. */
    const double sin_off = glm::dot(want, n0);
    const double off = std::asin(sin_off);
    /* The tilt is a rotation about the node line -- the axis that already lies in
    BOTH the bed's plane and the plane through want -- by exactly that angle, which
    is the least turn that can put want in the plane (n0 - want*sin_off over
    cos(off) is its new normal: unit, and perpendicular to want). A point over the
    bed's own pole has no node line; any in-plane axis works there, and rhat keeps
    the meridian the bed already sat in. */
    glm::dvec3 k = glm::cross(want, n0);
    const double kl = glm::length(k);
    double tilt;
    if(kl < 1e-9) {
        k = glm::normalize(rhat);
        tilt = (sin_off >= 0.0 ? 1.0 : -1.0) * std::numbers::pi / 2.0;
    } else {
        k /= kl;
        tilt = off;
    }
    const glm::dvec3 n1 = rotAbout(k, tilt, n0);
    const glm::dvec3 r1 = rotAbout(k, tilt, rhat);
    /* Then turn within the tilted plane until the position direction is the point. */
    const double phase = std::atan2(glm::dot(glm::cross(r1, want), n1),
                                    glm::dot(r1, want));
    const glm::dvec3 v1 = rotAbout(n1, phase, rotAbout(k, tilt, vhat));
    tilt_deg = glm::degrees(std::fabs(tilt));
    /* Both halves of the contract, checked rather than assumed: the bed sits over
       the point, and its velocity is still across the circle (a tilt that left the
       velocity out of the plane would buy an eccentric bed at spawn). */
    assert(glm::dot(rotAbout(n1, phase, r1), want) > 1.0 - 1e-12);
    assert(std::fabs(glm::dot(v1, want)) < 1e-9);
    return v1;
}

/* atmo.h's wind PROFILE -> a velocity in the body's ROTATING frame at a point given
   in that same frame. alt off the sea-level datum (the axis the whole density profile
   is stacked on, so a row and a hull agree about what "5 km" means); the horizontal
   basis from equirect.h, the ONE lon/lat law. At the body's centre there is no
   horizontal plane, so there is no wind -- and the same floor airReadingAt uses keeps
   a subnormal radius from turning 1/r into an inf and a NaN.
   Two callers, both of which must compose the air's motion by hand rather than ask a
   hull about it: Vehicle::airRelativeVel below, and spawn_vehicle's load-keyed bed
   (#693), which authors an AIRspeed and so needs the wind before a hull exists. */
static glm::dvec3 windVelRot(const TerrainBody &b, const std::vector<WindLevel> &W,
                             const glm::dvec3 &pos_rot) {
    const double r = glm::length(pos_rot);
    if(r <= 1e-9) { return glm::dvec3(0.0); }
    const glm::dvec3 up = pos_rot * (1.0 / r);
    /* windAt() asks WHERE (#767), so the hull's own direction goes through equirect.h's
       inverse -- the same law the map and the HUD readout use, which is what makes a row's
       "lat/lon band" and the hull's position one number rather than two conventions. */
    double lon_deg = 0.0, lat_deg = 0.0;
    equirectLonLatDeg(up, lon_deg, lat_deg);
    const glm::dvec3 enu = windAt(W, r - b.seaLevelRadius(), lat_deg, lon_deg);
    const glm::dvec3 east = equirectEast(up);
    /* enu.z is the RISING component (#767 again): air moving along the local vertical,
       which a horizontal-only model could not express at all. A downdraft shows up on a
       hull's apparent wind, and so on its alpha, lift and descent rate. */
    return east * enu.x + equirectNorth(up, east) * enu.y + up * enu.z;
}

/* The radius (m, from the home frame's origin) a CIRCULAR bed stands at -- the three
   sources spawn_vehicle uses, spelled once: an asked altitude (alt= / "alt_m", SpawnPlace;
   NaN = not asked) replaces everything, otherwise abs_r > 0 pins an absolute radius (the
   neptune/oort ladder), otherwise alt_frac scales the ALTITUDE ABOVE SEA LEVEL -- against
   the atmosphere top for flying beds, against the near-body shell for the orbit beds.
   A function rather than four lines inside the bed because the door in
   build_start_vehicles has to ask the same question about an asked OFFSET (#1251): an up=
   deeper than this bed is high would stand the hull under the datum, and answering that
   needs the radius, not a guess. */
static double circularBedRadius(const ScenarioDef &sc, const TerrainBody &home,
                                double asked_alt_m)
{
    if(std::isnan(asked_alt_m) && sc.abs_r > 0.0) { return sc.abs_r; }
    const double top = home.surface.atmosphere.top();
    const double shell = home.rot_frame->soi - home.seaLevelRadius();
    const double alt = !std::isnan(asked_alt_m)
                     ? asked_alt_m
                     : ((sc.atmo_frac && top > 0.0)
                      ? sc.alt_frac * top
                      : sc.alt_frac * shell);
    return home.seaLevelRadius() + alt;
}

/* slot_offset (m): lateral separation for ships sharing an orbit scenario, applied
   along the orbit binormal so each orbit keeps its shape. Pads ignore it.
   `place` (nullable): a map point an air bed must pass over, and the same carrier for an
   asked altitude and bed offset (SpawnPlace). */
void spawn_vehicle(Vehicle *ship, const ScenarioDef &sc, TerrainBody *home,
                          System &sys, double slot_offset, double t,
                          const SpawnPlace *place)
{
    if(sc.on_pad) { return; } // already on the pad, set up in main

    /* An abs_r bed pins an ABSOLUTE radius, meaningful only about the body it was
       authored for: elsewhere the ship lands outside that SOI with a speed from the
       wrong mu. An asked altitude replaces the pin outright (build_start_vehicles keeps
       the two from fighting), so the warning about a radius nothing reads is skipped. */
    if(sc.abs_r > 0.0 && sys.root != home && !(place != nullptr && place->altAsked())) {
        printf("warning: scenario '%s' pins r = %.4g m, which is not an orbit "
               "about %s (the system root is %s): the ship will not be in %s's "
               "frame and its spawn speed comes from the wrong mu\n",
               sc.name, sc.abs_r, home->name.c_str(),
               sys.root ? sys.root->name.c_str() : "(none)", home->name.c_str());
    }

    const glm::dvec3 center = home->frame->root_pos;
    glm::dvec3 shipWorldPos, velWorld;
    /* A placed bed echoes its coordinate and the plane tilt it cost on the Spawn
       line. Empty = no placement asked for, so no existing bed's line changes.
       alt_txt is the same idea for an asked altitude (#817): the bed's name says which
       scenario ran, and only this says the height is not the one that scenario authors. */
    char place_txt[96] = "";
    char alt_txt[48] = "";
    /* ... and off_txt for an asked bed offset (#1251), the fourth way a Spawn line can
       disagree with the scenario name beside it. Small and fixed: three metre figures the
       parse already bounded. */
    char off_txt[80] = "";
    /* ... and state_txt for an asked speed/aim (#1220), which is the third way a Spawn
       line can disagree with the scenario name beside it. A std::string rather than a
       buffer: the state asks carry unchecked magnitudes, so they overflow any fixed size,
       and a half-printed number is worse than no echo at all. */
    std::string state_txt;
    double place_tilt = 0.0;

    if(sc.ell_phase >= 0) {
        /* An ellipse bed has AUTHORED apsides, in the world X-Z plane; rotating it to
           a map point would move periapsis off the direction the bed is defined by, and
           one altitude cannot place it at all. build_start_vehicles refuses lat/lon and
           alt on one, so reaching here is a bug. */
        assert(place == nullptr
               || (!place->asked() && !place->altAsked() && !place->stateAsked()
                   && !place->offsetAsked()));
        // Ellipse in the equatorial plane (world X-Z), prograde like the circular
        // beds: periapsis along +Z, apsides are root-frame directions.
        /* The bed apsides are authored ABOVE MEAN SEA LEVEL (#404), so they
           build radii from seaLevelRadius(), not the bare radius. */
        const double rp = home->seaLevelRadius() + sc.peri_alt;
        const double ra = home->seaLevelRadius() + sc.apo_alt;
        /* The apsides ARE the bed, and the phase branch below reads them in order.
           ra == rp gives e = 0 and a spawn exactly ON the mean-sea datum -- under the
           ground wherever there is relief -- and rp <= 0 puts periapsis at the centre,
           where h/rp is 0/0. A row now gets 0 for a left-out apsis by default (#991),
           so this is what says so instead of the old warning wall: no NDEBUG in any
           config, so it fires in release too. check_ellipse_beds asks the same
           question off the table, since it needs no launch to answer it. */
        assert(rp > 0.0);
        assert(ra > rp);
        const double p = 2.0 * rp * ra / (rp + ra); // semi-latus rectum a(1-e^2)
        const double e = (ra - rp) / (ra + rp);
        const double h = sqrt(home->mu * p);        // specific angular momentum
        const glm::dvec3 xhat = glm::dvec3(1, 0, 0);
        const glm::dvec3 zhat = glm::dvec3(0, 0, 1); // periapsis direction
        if(sc.ell_phase == 0) { // at periapsis
            shipWorldPos = center + zhat * rp;
            velWorld = xhat * (h / rp);
        } else if(sc.ell_phase == 1) { // at apoapsis
            shipWorldPos = center - zhat * ra;
            velWorld = -xhat * (h / ra);
        } else { // 90 deg true anomaly (halfway by angle between the apsides)
            shipWorldPos = center + xhat * p;
            velWorld = (xhat * e - zhat) * (h / p);
        }
    } else {
        // Circular bed: radius from the home frame origin (circularBedRadius: an asked
        // altitude, else an authored absolute radius, else alt_frac of the air top or
        // the shell).
        /* An asked altitude (alt= / "alt_m", SpawnPlace) replaces the height this bed
           authors, whichever source that height came from -- a fraction of the air top, a
           fraction of the shell, or a pinned radius -- because the height IS what the
           caller is changing. Nothing downstream changes: the speed follows from r as it
           always did, and a load-keyed bed's airspeed follows from the air AT r, so an ask
           above a body's air top is refused by that block ("needs air") rather than by a
           new rule here. build_start_vehicles has already kept the ask inside the region
           this body places beds in -- inside the shell for a bed that reads the air, inside
           the SOI for one that only orbits (#818) -- so resolve_frame_by_soi below lands
           the bed on this body's frame, rotating or inertial as the height says. */
        const bool alt_asked = place != nullptr && place->altAsked();
        const double r = circularBedRadius(sc, *home, alt_asked ? place->alt_m : kNoCoord);
        /* Which plane the bed's orbit sits in, in the home frame's axes. A polar bed
           sits over the GEOGRAPHIC pole (#174) -- the frame's +Y is the RAIL plane's
           normal, off the spin axis by the axial tilt. An -eq bed (#182) hangs off
           equator_orient, whose +Y is the pole. */
        const glm::dvec3 pole = home->frame->spinAxisRelTo(home->frame);
        const glm::dvec3 rhat_local = sc.polar ? pole
                                   : sc.eq_plane ? home->rot_frame->equator_orient
                                                                 * glm::dvec3(1, 0, 0)
                                   : glm::dvec3(0, 0, 1);

        // Circular speed (vis-viva with semi-major axis == r); esc_frac makes it
        // a hyperbola instead. speed_frac is NOT applied here: it scales the
        // frame-relative velocity below, where the air is what it moves through.
        assert(!(sc.esc_frac > 0.0 && sc.speed_frac > 0.0));
        const double v_circ = sqrt(home->mu / r);
        const double speed = sc.esc_frac > 0.0 ? sc.esc_frac * sqrt(2.0) * v_circ
                         : v_circ;

        /* rhat/vhat are WORLD axes from here on (root_orient takes the frame's axes
           to them), which is what a placed bed needs: the map point arrives through
           the body's rotating frame, also in world axes. */
        glm::dvec3 rhat = home->frame->root_orient * rhat_local;
        // Prograde, about the plane's OWN normal. Normalize: with an inclined
        // body rhat is not orthogonal to the reference axis, so the raw cross
        // product is short by cos(incl).
        glm::dvec3 vhat = glm::normalize(
            sc.polar ? glm::cross(glm::dvec3(1, 0, 0), rhat)
          : sc.eq_plane ? glm::cross(home->frame->root_orient * pole, rhat)
          : glm::cross(glm::dvec3(0, 1, 0), rhat));

        /* A placed bed (lat/lon on a start ship) keeps its radius, its speed and its
           heading rule, and turns so its circle passes over the asked-for map point:
           the plane tilts the least it can, then the bed turns within it. The point is
           read at THIS instant through the rotating frame, so it means the place the
           player sees on the map, whatever the body's spin phase or tilt is -- and the
           air co-rotates with it, so a flying bed on a body with no authored wind
           still starts with the air still ahead of it (#682's frame is the same one
           the band verdict is billed in; a body that DOES author wind spawns a bed
           whose airspeed is not its speed_frac, which is the bed question #693 is
           about rather than a placement one).
           bedTurnTo's own asserts prove the bed lands on the point. */
        if(place != nullptr && place->asked()) {
            assert(!std::isnan(place->lon_deg));   // both or neither (the parsers check)
            const double lat = place->lat_deg * std::numbers::pi / 180.0;
            const double lon = place->lon_deg * std::numbers::pi / 180.0;
            const glm::dvec3 want = glm::normalize(home->rot_frame->root_orient
                                                   * equirectDir(lon, lat));
            vhat = bedTurnTo(place_tilt, rhat, vhat, want);
            rhat = want;
            /* Echo what was asked, plus the tilt it cost: a bed placed where its
               plane already reaches pays 0.0, and anything else on that line is the
               bed no longer being the one the scenario describes. lon arrives wrapped
               into [0, 360) (wrapLonDeg, at the parse), so this is the same number the
               trig above used. */
            snprintf(place_txt, sizeof place_txt, ", place lat %+.3f lon %.3f, plane %.1f deg",
                     place->lat_deg, place->lon_deg, place_tilt);
        }
        if(alt_asked) {
            /* Which height the r on this line came from: the scenario named at the front
               still reads "flying-high", and 84 km is not flying-high's 0.6 x top. */
            snprintf(alt_txt, sizeof alt_txt, ", alt %.0f m asked", place->alt_m);
        }
        shipWorldPos = center + rhat * r;
        velWorld = speed * vhat;
    }

    if(slot_offset != 0.0) {
        const glm::dvec3 rhat = glm::normalize(shipWorldPos - center);
        const glm::dvec3 vhat = glm::normalize(velWorld);
        /* For a placed bed this is the one thing that is NOT over the point: the
           spread runs along the (tilted) binormal, so a second ship on the same bed
           sits ORBIT_SLOT_SPACING out of the plane the placement chose -- 20 m off a
           600 km circle, 0.002 deg of the map. Same shape-preserving rule as every
           other bed, deliberately not a second one for placed ships. */
        shipWorldPos += glm::normalize(glm::cross(rhat, vhat)) * slot_offset;
    }

    if(place != nullptr && place->offsetAsked()) {
        /* Where to STAND the bed (#1251), so two hulls can start next to each other
           without one spawning, flying over and spawning again. Metres along the bed's
           own axes -- ahead is along the velocity the bed carries, up is its radial, side
           is the binormal -- which is the same triad the slot spread above uses, so
           `side +20` on an orbit bed lands where slot 1 would have stood, and ahead/up
           give the two directions slots never do (the issue's "forward and back could
           collide with the space dock" is exactly why ahead is a number the caller types
           rather than a spread the bed picks).
           Orthogonal by construction on a circular bed (vhat is cross(plane normal, rhat)),
           so the three asks add without dragging each other. The STATE is left alone: the
           hull keeps the bed's velocity, which is what the bed computed its speed for, and
           an offset hull is 10 m off a 700 km circle rather than in a different orbit.
           After the slot spread on purpose: the bed's own de-confliction goes first, then
           the caller's ask adds to it. */
        assert(glm::length2(velWorld) > 0.0);   // a bed with no velocity has no ahead axis
        assert(glm::length2(shipWorldPos - center) > 0.0);   // ... and no up axis
        const glm::dvec3 rhat = glm::normalize(shipWorldPos - center);
        const glm::dvec3 vhat = glm::normalize(velWorld);
        assert(std::fabs(glm::dot(rhat, vhat)) < 1e-6);   // a radial bed has no side axis
        const double ahead = std::isnan(place->off_ahead_m) ? 0.0 : place->off_ahead_m;
        const double side = std::isnan(place->off_side_m) ? 0.0 : place->off_side_m;
        const double up = std::isnan(place->off_up_m) ? 0.0 : place->off_up_m;
        const glm::dvec3 moved = shipWorldPos + vhat * ahead
                               + glm::normalize(glm::cross(rhat, vhat)) * side
                               + rhat * up;
        /* A hull under the datum. build_start_vehicles answers this at the door, where the
           message can reach the player; this is the backstop for any route past that door
           (a throw here aborts, since apply_scenarios runs outside main's try). */
        const double moved_r = glm::length(moved - center);
        if(moved_r < home->seaLevelRadius()) {
            char asked[32], floor_[32];
            snprintf(asked, sizeof asked, "%.0f", moved_r);
            snprintf(floor_, sizeof floor_, "%.0f", home->seaLevelRadius());
            throw std::runtime_error("spawn: bed '" + std::string(sc.name) + "' offset puts "
                + home->name + "'s hull " + asked + " m out, inside " + home->name
                + "'s mean-sea radius (" + floor_ + " m) -- an up= offset cannot go below"
                " the datum");
        }
        shipWorldPos = moved;
        /* %g, like the speed refusal above: the parse takes any finite number, and %.0f
           would spend 300 digits printing 1e300 before the part of the line that answers
           a reader's question. */
        snprintf(off_txt, sizeof off_txt, ", offset ahead %+g side %+g up %+g m",
                 ahead, side, up);
    }

    Frame *frame = resolve_frame_by_soi(sys.root->frame, shipWorldPos);
    /* A bed is body-centric: if the resolve landed inside a building bubble
       (#850), step out to the body frame the bed's geometry assumes (the
       windy-bed rot assert and the speed_load radius both read it). */
    if(frame->building != nullptr) { frame = frame->parent; }

    // velWorld is RELATIVE to home in root-frame axes; the root-frame velocity is
    // that plus home's own root velocity. Then express both in the resolved frame.
    const glm::dvec3 target = glm::transpose(frame->root_orient) * (shipWorldPos - frame->root_pos);
    glm::dvec3 vel = glm::transpose(frame->root_orient)
                   * (velWorld + home->frame->root_vel - frame->root_vel)
                   - frame->GetStasisVelocity(target);

    /* A speed_frac bed is slow RELATIVE TO THE AIR, which means relative to the
       frame: the atmosphere co-rotates, so in the body's rotational frame this
       velocity IS the air-relative one (Vehicle::airRelativeVel) -- ON A BODY WITH
       NO AUTHORED WIND, which is every shipped body except Venus. Where a body does
       author wind (#688) this number is the speed over the GROUND, and the air reads
       it plus or minus the wind at that height -- which is why a bed that wants an
       AIRspeed authors speed_load instead (#693). Scaling the
       inertial circular speed instead leaves Kerbin's flying-slow bed with 16 m/s
       of air -- the ground and its air already move 177 m/s prograde -- i.e. a
       drop from the pad, not a start in flight (#451). */
    /* The air's own motion at the bed (#688), in the axes the bed is being built in.
       Zero on every shipped body except Venus, whose rows the generator authors. Used
       twice: to compose the
       velocity of a bed that authors an AIRspeed, and to aim the nose along the air
       rather than along the ground track below. */
    glm::dvec3 wind_rot(0.0);
    if(sc.atmo_frac && home->surface.atmosphere.has_wind()) {
        /* A flying bed is always inside the body's ROT frame: the loader puts the rot
           SOI at sea_r + shellEdge(top) >= sea_r + 1.1 top (system.cpp), and
           validateBodyLimits refuses a top reaching that band (bodylimits.h), so
           r = sea_r + alt_frac x top cannot get outside. It matters beyond the
           co-rotation shortcut: windVelRot builds its east/north basis off the SPIN
           frame, so a non-rot `target` would silently point the wind the wrong way. */
        assert(frame->isRotFrame());
        wind_rot = windVelRot(*home, home->surface.atmosphere.wind, target);
    }

    if(sc.speed_frac > 0.0) {
        assert(sc.ell_phase < 0);   // "of circular speed" is meaningless on an ellipse
        vel *= sc.speed_frac;
    }

    /* A load-keyed bed (#693): the air-relative speed that puts the airframe's authored
       lift-area load (q/g, kg/m^2) into the field THIS body pulls with at THIS height --
       instead of a fraction of what gravity would need for an orbit here. Authored as an
       AIR-relative speed, so the frame velocity is that plus the air's own motion: with
       no authored wind (Kerbin, Eve, Duna and every other unwinded body -- the
       roster is tests/test_scenarios.cpp:kWindsAuthored) the second term is zero and this
       is just the frame speed; on a windy body the hull still starts at its authored
       airspeed rather
       than at that number plus or minus the wind.
       The co-rotation is NOT added: `vel` is already the velocity in the frame the ground
       -- and, absent a wind, the air -- sits still in. */
    if(sc.speed_load > 0.0) {
        assert(sc.ell_phase < 0 && !(sc.speed_frac > 0.0) && sc.esc_frac == 0.0);
        const double alt = glm::length(target) - home->seaLevelRadius();
        const DragAtmosphere atm = dragAtm(home->surface.atmosphere, *home);
        const double rho = airDensity(atm, alt);
        // The SAME floor the aero pass bills on (constants.h:kRhoFloor), not merely
        // "non-zero": air thins to a hair above the datum on a hand-built profile, and
        // sqrt(2 q / rho) then hands out a speed no surface would ever feel a force from.
        if(rho < kRhoFloor) {
            throw std::runtime_error("spawn: bed '" + std::string(sc.name)
                + "' needs air, and " + home->name + " has none at "
                + std::to_string((long long)(alt + 0.5)) + " m -- pick a bed that does");
        }
        vel = glm::normalize(vel) * std::sqrt(2.0 * sc.speed_load * airGravity(atm, alt) / rho);
        vel += wind_rot;
    }

    /* An asked STATE (#1220): speed=/heading=/pitch=/roll=/yaw=/aoa= on --startship (and
       the same six in --startships JSON). The door has already refused them on a pad bed
       and on an ellipse bed, so what is left is a circular bed: a radius, a direction and
       a speed. The speed replaces the one the radius implied; (heading, pitch) replaces
       the direction the bed's own orbit had; (roll, yaw, aoa) turn the hull about its own
       axes after both -- which for a 3 deg yaw puts the hull 3 deg OFF its flow IN THE YAW
       PLANE (the Beta the --drag-log prints), and for a 4 deg aoa puts it 4 deg off IN
       THE PITCH PLANE, which is the angle of attack the aero law measures. pitch= cannot
       do the latter: it moves nose and path together (#1223).
       `speed_mps` is AIR-relative on a bed that reads air -- the same reference the
       speed_load block above uses, so a windy body still starts the hull at the asked
       airspeed -- and frame-relative on a circular bed that reads none. Nothing re-solves
       the orbit: ask for 9 km/s on a 700 km circle and the bed gives you that state, on
       whatever conic gravity then makes of it. That is the point of the knob -- a
       measurement wants a state, not an equilibrium. */
    Frame *rotFrame = home->frame->getRotFrame();
    /* The one carry this block needs, spelled once: rot-frame axes -> the resolved
       frame's axes. Frame::GetOrientRelTo is what the rest of this file uses, and its
       own comment warns against doing the two halves by hand. */
    const glm::dmat3 rotTof = rotFrame->GetOrientRelTo(frame);
    glm::dvec3 upRot(0.0), eastRot(0.0), northRot(0.0), noseRot(0.0);
    double askedHdg = 0.0;    // the azimuth actually aimed, asked or inherited
    bool aimed = false;
    if(place && place->pathAsked()) {
        /* The local horizon is the body's SPIN frame's, because that is the basis
           equirect.h owns. A flying bed is already in it (asserted above); an inertial
           bed resolves elsewhere, so the basis is built in rot axes and carried into
           `frame` where it is used, rather than assumed to be the same frame. */
        const glm::dvec3 posRot = glm::transpose(rotFrame->root_orient)
                                * (shipWorldPos - rotFrame->root_pos);
        const double rl = glm::length(posRot);
        if(rl <= 1e-9) {
            throw std::runtime_error("spawn: bed '" + std::string(sc.name) + "' cannot aim:"
                " heading/pitch need a horizon, and this bed sits at " + home->name
                + "'s centre");
        }
        upRot = posRot * (1.0 / rl);
        eastRot = equirectEast(upRot);
        northRot = equirectNorth(upRot, eastRot);
        askedHdg = place->heading_deg;
        if(std::isnan(askedHdg)) {
            /* pitch= on its own lifts the BED's path out of the horizon; it does not
               steer it due north. (A lone heading= is level flight, which is what a
               circular bed already is: its velocity is across the up.) */
            askedHdg = bedPathAzimuth(glm::transpose(rotTof) * (vel - wind_rot),
                                      upRot, eastRot, northRot);
        }
        noseRot = bedNoseDir(upRot, eastRot, northRot, askedHdg,
                             std::isnan(place->pitch_deg) ? 0.0 : place->pitch_deg);
        aimed = true;
    }
    if(place && place->stateAsked()) {
        if(place->speedAsked() || aimed) {
            /* `air` is the velocity the air sees, in the resolved frame's axes: wind_rot
               is built in those axes too (it is only ever non-zero on a bed that is
               asserted to be the rot frame). */
            const glm::dvec3 air = vel - wind_rot;
            const double sp = place->speedAsked() ? place->speed_mps : glm::length(air);
            glm::dvec3 dir;
            if(aimed) {
                dir = rotTof * noseRot;
            } else {
                dir = glm::length2(air) > 0.0 ? glm::normalize(air) : glm::normalize(vel);
            }
            vel = dir * sp + wind_rot;
            /* velWorld has to move with it. The Spawn line prints its length, and a bed
               that does not read air aims its nose along it -- so leaving it at the orbit
               the radius implied puts the UN-asked figure on the very line that names the
               asked one, which is the one-field-two-meanings trap (#459) this feature was
               written to close. This inverts the transform above. */
            velWorld = frame->root_orient * (vel + frame->GetStasisVelocity(target))
                     + frame->root_vel - home->frame->root_vel;
        }
        /* Echo the ASKS, not the result -- and echo every one of them, including a roll,
           yaw or aoa that moved no velocity at all. The line already carries |v|; what a
           reader
           needs is whether that figure came from the bed or from them, and which aim the
           hull is sitting in. "air"/"frame" is the reference the speed was read in
           (#459's lesson: one field, two meanings, one debugging session each time), and
           "(kept)" says the number was inherited rather than asked -- an aim alone still
           moves the FRAME speed on a windy body, because what it holds is the airspeed.
           No fixed buffer: the longest state echo overflows one, and a clipped number
           is worth exactly nothing to the reader who needed it. */
        std::string asks;
        {
            const bool airRef = sc.atmo_frac || sc.speed_load > 0.0;
            const double sp = place->speedAsked()
                            ? place->speed_mps : glm::length(vel - wind_rot);
            char b[48];
            snprintf(b, sizeof b, " v %.1f m/s %s%s", sp, airRef ? "air" : "frame",
                     place->speedAsked() ? "" : " (kept)");
            asks += b;
        }
        const double vals[5] = { place->heading_deg, place->pitch_deg,
                                 place->roll_deg, place->yaw_deg, place->aoa_deg };
        const char *const names[5] = { "hdg", "pitch", "roll", "yaw", "aoa" };
        for(int i = 0; i < 5; i++) {
            if(std::isnan(vals[i])) { continue; }
            char b[40];
            snprintf(b, sizeof b, " %s %+.1f deg", names[i], vals[i]);
            asks += b;
        }
        state_txt = ", asked state:" + asks;
    }

    if(frame != ship->frame) {
        ship->moveToFrame(frame, t);
    }

    /* The nose along prograde, the roll from the local vertical -- but only for a
       bed that FLIES. `target` is in the resolved frame's axes, so `orient` must
       be too: faceAlong returns a root-frame attitude. A flying bed's roll is not
       free: on Kerbin the co-rotation term tilts the air-relative velocity 1.5 deg
       out of the orbit plane, which is enough to flip faceAlong's roll AXIS 90 deg
       and start the airframe on its side -- lifting sideways, with W and S yawing
       it instead of pitching it (#451). No orbital bed cares about its roll, and
       its goldens were authored with whichever axis faceAlong preferred. */
    /* The nose goes along the AIR the hull flies through, not along its ground track: a
       wind-crossed bed aimed at the ground velocity spawns in SIDESLIP and the aero law
       spends the first seconds fighting it. Measured with the #688 fixture's 10 m/s row
       turned to north: Beta reads -2.7 deg at t=0.9 s and +8.5 at t=1.9, with 1.3 kN m of
       fin torque, while the launch AoA canary still prints +0.0 -- every AUTHORED row is
       horizontal, so a wind moves Beta and not AoA. (WindLevel gained an `up` leg in #767;
       no shipped body authors one yet, and the day one does, this sentence has to be
       re-derived rather than trusted: a downdraft moves alpha, lift and the descent rate.)
       Only a body with NO authored wind at all has flow == vel, so those beds aim exactly
       as they always did -- and that is now the minority case: Kerbin, Shay, Laythe, Eve,
       Duna and Jool all author rows, beside the eight in the corpus file.
       Venus inverts what "the track" means:
       a prograde orbit over a body with 177 deg of obliquity moves WESTWARD over its
       ground, so the bed aims and flies west through the air while the authored air runs
       east at 25 m/s at 16 km -- faster than the 6 m/s that hull can make -- and the
       ground track comes out EAST, with the air (flight/688-venus-wind-outruns-the-hull). */
    const glm::dvec3 flow = vel - wind_rot;
    const double askRoll = (place && !std::isnan(place->roll_deg)) ? place->roll_deg : 0.0;
    const double askYaw = (place && !std::isnan(place->yaw_deg)) ? place->yaw_deg : 0.0;
    const double askAoa = (place && !std::isnan(place->aoa_deg)) ? place->aoa_deg : 0.0;
    glm::dmat3 orient;
    if(aimed) {
        /* One call, no vertical branch: see bedAttitude. `askedHdg` is the azimuth
           actually aimed -- typed, or inherited from the bed's own path when only pitch=
           was asked -- and it is what names the roll at vertical, where the local up
           cannot. */
        orient = bedAttitude(rotTof * noseRot, rotTof * upRot, rotTof * eastRot,
                             rotTof * northRot, askedHdg);
    }
    else if(sc.atmo_frac) {
        orient = glm::transpose(frame->root_orient)
               * faceAlong(frame->root_orient * flow,
                           frame->root_orient * glm::normalize(target));
    }
    else {
        orient = glm::transpose(frame->root_orient) * faceAlong(velWorld);
    }
    orient = bedHullTurns(orient, askRoll, askYaw, askAoa);
    ship->placeShipAtCom(target, orient);
    ship->setVelocity(vel);

    /* |v| is the authored start: the orbital speed for a circular/elliptical bed, and the
       speed over the GROUND for a slow one -- which on a body with no authored wind (all
       of them so far) is also its speed through the air, which is how one field came to
       mean two things (#459). A LOAD-keyed bed (#693) authors the AIR speed instead, so
       on a windy body the two come apart: the #688 fixture prints |v| 51.0 against
       |v_air| 41.0 for a bed that asked for 41.
       That one field meaning two things costs debugging sessions (#459): on
       Kerbin flying-low |v| says 2412 m/s while the air only ever feels
       2112-2251 m/s, because the atmosphere co-rotates. So an in-atmosphere bed
       also prints the number the aero pass will actually use, from the same
       helper applyAeroForce uses and after the ship is placed and its velocity
       set -- so the two cannot drift apart. */
    char air_txt[64] = "";
    if(sc.atmo_frac) {
        /* The launch angle of attack, from the law's own AeroFrame so a readout and
           the law cannot drift apart. Read it for what it is: it prints 0.0 for every
           bed, shipped or not, BY CONSTRUCTION -- faceAlong() just above aims the nose
           at the FLOW, so this is zero plus roundoff. That makes it a canary for the
           aiming having gone wrong, never a trim diagnostic -- EXCEPT where the ask put
           an incidence there on purpose: `aoa=` (#1223) is the one start ask that moves
           this off zero, and it moves nothing else, so it reads back as asked. The other
           hull-only asks (#1220) touch it cross-coupled at most: a banked sideslip tips
           the flow into the pitch plane by sin(yaw) x sin(roll), while a lone yaw= moves
           Beta and leaves AoA at zero. A wind cannot move it
           either way, but only because every AUTHORED row is horizontal -- WindLevel has
           an `up` leg (#767) and no shipped body uses it yet, so a downdraft would move
           alpha and this canary with it. A wind ACROSS the track shows up as Beta in
           --drag-log and never here, while a
           wind ALONG it moves |v_air| and leaves this at +0.0 (e2e
           flight/688-wind-bends-airspeed pins both halves). What decides whether a
           flight bed is trimmed is the airframe's incidence/trim (#569,
           res/ships/README.md step 3); the per-tick AoA is in --drag-log. */
        const glm::dvec3 air = ship->airRelativeVel(target);
        const Part *ref = ship->attitudeRef();
        const AeroFrame fr = aeroFrame(air, ship->partAxis(ref, 0),
                                       ship->partAxis(ref, 1), ship->partAxis(ref, 2));
        if(ship->airDensityAtCom() > 0.0 && fr.valid && std::isfinite(fr.alpha)
           && fr.v >= kAoAFlowFloor) {
            double aoa = glm::degrees(fr.alpha);
            /* Below the print's own resolution the sign is floating-point dust (the
               nose is placed ON the flow, so this is zero plus roundoff), and a bare
               "-0.0" invites a search for a tilt that is not there. */
            if(std::fabs(aoa) < 0.05) { aoa = 0.0; }
            snprintf(air_txt, sizeof air_txt, " |v_air| = %.1f m/s, AoA = %+.1f deg",
                     glm::length(air), aoa);
        } else {
            snprintf(air_txt, sizeof air_txt, " |v_air| = %.1f m/s, AoA = -",
                     glm::length(air));
        }
    }
    printf("Spawn '%s' around %s: frame '%s' @ world (%.0f, %.0f, %.0f), r = %.0f m, |v| = %.1f m/s%s%s%s%s%s\n",
           sc.name, home->name.c_str(), frame->name.c_str(),
           shipWorldPos.x, shipWorldPos.y, shipWorldPos.z,
           glm::length(shipWorldPos - center),
           /* A slow bed -- gravity-fraction or load-keyed (#693) -- means the number that
              matters is the one in the frame the ground sits still in, not the root-frame
              one velWorld carries (which on Kerbin still has the body's 177 m/s of
              co-rotation in it). */
           (sc.speed_frac > 0.0 || sc.speed_load > 0.0) ? glm::length(vel) : glm::length(velWorld),
           air_txt, place_txt, alt_txt, off_txt, state_txt.c_str());
}

/* Ships sharing a (body, scenario) orbit bed are pushed this far apart along the
   orbit binormal so they don't spawn on top of each other. */
static const double ORBIT_SLOT_SPACING = 20.0;

std::string dedupVehicleName(const std::vector<Vehicle *> &vehicles,
                             const std::string &base,
                             const CrewRoster *roster)
{
    /* No snapshot: this is the live container, and this call cannot change
       its membership. The retry loop below only reads names. */
    std::string nm = base;
    int n = 2;
    while(true) {
        bool taken = roster != nullptr && roster->byName(nm) != nullptr;
        for(Vehicle *s : vehicles) {
            if(s->displayName() == nm) { taken = true; break; }
        }
        if(!taken) { return nm; }
        nm = base + " #" + std::to_string(n);
        n++;
    }
}

/* The def-path form: only build_start_vehicles uses it, so it stays here rather
   than in the header next to place_vehicle_def. */
static Vehicle *place_vehicle(Game &g, const std::string &shipDefPath,
                              const std::string &wantName, TerrainBody *hb,
                              const ScenarioDef *sc, const StaticBuilding *site)
{
    return place_vehicle_def(g,
                             load_ship_def(resdir::path(shipDefPath).c_str(), g.parts),
                             shipDefPath, wantName, hb, sc, site);
}

Vehicle *place_vehicle_def(Game &g, const ShipDef &def, const std::string &defPath,
                           const std::string &wantName, TerrainBody *hb,
                           const ScenarioDef *sc, const StaticBuilding *site)
{
    std::vector<Vehicle *> &vehicles = g.vehicles;
    /* slot feeds spawn_vehicle's orbit spread; pads do not slot. Every vehicle
       in the list is flyable -- a seated kerbal is not in it (part.h). */
    int slot = 0;
    if(!sc->on_pad) {
        for(auto *s : vehicles) {
            if(s->home == hb && s->scenario == sc) { slot++; }
        }
    }

    std::string nm = wantName.empty() ? def.name : wantName;
    if(nm.empty()) { nm = "Ship"; }
    // The roster's names are reserved too: a kerbal's name is never deduped.
    nm = dedupVehicleName(vehicles, nm, &g.roster);

    /* A named site only means anything for a pad scenario: supportMargin below
       reads the site's hull as what the ship rests on, a lie if the base comes
       from terrain instead. */
    assert(site == nullptr || sc->on_pad);

    /* Pad scenarios stand on a world building (system JSON world_buildings). */
    glm::dvec3 pad_dir = glm::normalize(glm::dvec3(0.005, 0.005, 1.0));
    glm::dmat3 pad_orient = faceAlong(pad_dir);
    glm::dvec3 air_base(0.0);   // air site: deck point from the pure law at g.time
    if(sc->on_pad) {
        if(site == nullptr) {
            site = find_launch_site(hb, "");
        }
        if(site == nullptr) {
            throw std::runtime_error(std::string("place_vehicle: no launch site on ")
                                     + hb->name + " (add a world_buildings "
                                     + "entry with flag VAB_LAUNCH_PAD)");
        }
        pad_dir = site->dir;
        pad_orient = buildingOrient(pad_dir, site->heading_deg * std::numbers::pi / 180.0);
        if(site->air) {
            /* An air platform's pose comes from the pure law at g.time, not the
               stored pose: a load spawns before the first tick (the orbital
               branch's discipline). The basis is the continuous ENU one --
               buildingOrient's discrete faceAlong pick would snap as the
               platform drifts (buildingair.h). The deck top is the pose origin. */
            const buildingair::Pose ap = buildingair::poseAt(
                site->airR, site->airLat, site->airLon0, site->airDriftRate,
                site->airHeading, g.time);
            pad_dir = ap.up;
            pad_orient = ap.orient;
            air_base = ap.pos;
        }
        /* A RUNWAY site stands the hull nose-along-the-deck, wings level,
           whatever the def says: the deck's long axis is the building's local
           +X (the mesh is authored that way), and faceAlong rolls +Y up so the
           wings are level. It is the pitch-90 attitude below, forced by the
           SITE rather than authored per def -- a plane launches horizontal
           without an "attitude" block. Def attitude is ignored on a runway for
           a hull that has wheels; a gearless def falls through to the attitude
           branch below, so the same site plus def means two poses depending on
           what stands on (no shipped def authors attitude, and #1327 is the
           open question about landing LEGS).
           An AIR platform does the same for a ship with LANDING GEAR: a
           tail-standing spaceplane is an unstable equilibrium -- it tips on
           the first physics step (the old deck carry propped it up; #851 is
           the general heuristic). On its gear it is stable. Gearless hulls
           (rockets) keep the vertical pad pose, stable on their bells.
           The RUNWAY branch needs the SAME gate (#1318): with no wheels under
           it the flat pose rests a hull on its own fuselage, and a rounded one
           turns on its skin -- the shipped gearless `racer` walked roll 0.17 ->
           14.2 deg in four seconds at ksc_runway and -0.08 -> -16.9 deg at
           antipodal_airstrip, at an alt_agl that never moved. A site may yaw a
           hull; it cannot stand a pose the def has nothing to stand on. Landing
           LEGS do not count as gear here either, and #1327 measured why not:
           laid flat at ksc_runway the shipped `racer_legs` hangs all four legs
           0.751..4.575 m above the deck (comp=0.000 in every row), sits 2.11 m
           lower, tips through 53 deg and creeps along at 0.78 m/s, while
           standing it compresses 0.086..0.098 m of each leg's 0.150 m travel
           and holds still to 4e-5 m/s. Stack legs reach the ground in the pad
           pose, not in the deck's. Pinned by e2e flight/1318-a (nothing under
           it) and flight/1327-a (something under it that does not reach). */
        bool has_gear = false;
        for(const auto &sp : def.parts) {
            if(sp.def != nullptr && sp.def->type == "gear") { has_gear = true; break; }
        }
        if(has_gear && (site->isRunway() || site->air)) {
            pad_orient = faceAlong(pad_orient * glm::dvec3(1.0, 0.0, 0.0), pad_dir);
        }
        /* A def may tilt the airframe off the local vertical (ShipDef::attitude,
           #461): the site only ever adds a yaw, so every hull -- wings included --
           stands on its tail and the wings lift sideways up the whole climb.
           The tilt also settles the roll: once the nose is off the vertical, the
           vertical can serve as faceAlong's up reference instead of its
           three-axis pick, so the airframe starts wings level whatever the site
           heading is (#460). Pitch 0 keeps the pad pose exactly as it was,
           including that pick -- with the nose ON the vertical there is no roll
           left to solve for. */
        else if(def.has_attitude) {
            const double pitch = glm::radians(def.attitude_pitch);
            const glm::dmat3 site_basis = buildingOrient(
                pad_dir,
                (site->heading_deg + def.attitude_yaw) * std::numbers::pi / 180.0);
            pad_orient = pitch > 0.0
                ? faceAlong(glm::normalize(site_basis
                                          * glm::dvec3(std::sin(pitch), 0.0, std::cos(pitch))),
                            pad_dir)
                : site_basis;
        }
    }

    /* Root part type "kerbal" builds the EVA subclass (eva.h); anything else
       builds a plain ship. A kerbal's name comes from the roster, not the
       caller: --startship kerbal,... places a NAMED person, and the roster is
       what a save makes durable. Ship names take the roster's names as already
       taken (dedupVehicleName), so a ship and a kerbal can never share one --
       the two are different rows everywhere the player reads a name. */
    const bool is_kerbal = !def.parts.empty()
        && def.parts[0].def->type == "kerbal";
    /* Refuse the def, do not half-build it. A Kerbal minted from a multi-part
       def is a vehicle whose extra parts the save writer never sees (it reads a
       walker's part 0), so the game would write a save its own loader refuses
       -- and Game::kerbalBoard asserts one part the moment anyone boards. The
       --startship path catches this and reports it; vabLaunch guards first. */
    if(is_kerbal && !kerbalDefConsistent(def)) {
        throw std::runtime_error("ship def '"
                                 + (defPath.empty() ? def.name : defPath)
                                 + "': a kerbal-rooted def must be exactly one part (got "
                                 + std::to_string(def.parts.size()) + ")");
    }
    Vehicle *v = is_kerbal ? static_cast<Vehicle *>(new Kerbal) : new Vehicle;
    /* A Kerbal's display name is the roster profile's (eva.h), so its requested
       label is not stored; `nm` survives only in the empty-pool refusal below.
       Ships keep their deduped name here. */
    if(!is_kerbal) { v->name = nm; }
    v->defPath = defPath;
    v->home = hb;
    v->scenario = sc;
    v->slot = slot;
    v->m_parent = hb;
    v->sun = g.sun;
    v->frame = hb->rot_frame;
    /* Pad ships take the site pose verbatim: no per-slot offset (deliberate --
       whether an occupied pad is a problem is a gameplay decision, not
       placement arithmetic). Non-pad scenarios only need a staging pose. For an
       ORBITAL site this base is only a staging point (origin() reads terrain at a
       default dir); the orbital branch below re-places the ship in orbit. */
    const glm::dvec3 base = (sc->on_pad && site != nullptr)
        ? (site->air ? air_base : site->origin())
        : pad_dir * ((double)hb->GetTerrainHeight(glm::vec3(pad_dir)) + 5.0);
    // A pad is a static convex hull, so its own margin is what the ship's hull
    // margin meets; non-pad is repositioned by spawn_vehicle, so raw terrain.
    const double supportMargin = site != nullptr
        ? effectiveHullMargin(site->body) : terrainMargin();
    /* build_ship throws on a data bug (an unreadable mesh, a bad fuel link) and
       v is in no list yet, so nothing else would free it. */
    try {
        build_ship(v, def, g.partsshader, base, pad_orient, supportMargin, pad_dir);
    } catch(...) {
        delete v;
        throw;
    }
    // A fresh ship holds still on its gear; the player releases with the brakes
    // key. Harmless on a wheel-less hull (the ground pass is a no-op there).
    v->brakesOn = true;
    /* A walker takes its suit from the home pad pool (part.h: a kerbal is a
       Part at one place). The minted def suit is replaced by the pooled one.
       A kerbal IS a roster entry (crew.h: the roster is the cast), so a spent
       pool means there is no person left to place -- refuse the spawn rather
       than mint somebody off the def. Nothing in the game creates a person:
       mintCrewPool at boot and a load's crew_pool are the only sources, and
       both name the roster they came from (#394). */
    if(is_kerbal && !v->parts.empty()) {
        Part *suit = takeCrew(g.sys);
        if(suit == nullptr) {
            delete v;
            throw std::runtime_error("place_vehicle: no kerbal on the home pad for '"
                                     + nm + "': the cast is already in the world");
        }
        Part *minted = v->parts[0];
        suit->localPos = minted->localPos;
        suit->localRot = minted->localRot;
        suit->stage = minted->stage;
        suit->owner = v;
        v->parts[0] = suit;
        /* build_ship left `controller` and the compound's part list on the
           minted suit. Re-point before the delete, then finalize: the pooled
           suit may weigh differently (partly-burned tank, pocket items), and the
           hull/compoundParts must follow parts[0] or both dangle at freed memory
           (Kerbal::applyEva reads controller). */
        if(v->controller == minted) { v->controller = suit; }
        inventorySetOwner(suit, v);
        v->finalize();
        /* Free the minted part only after the rebuild: until finalize() swaps
           them, the compound and its geomS mirror still hold child pointers
           into its shape stack. */
        delete minted;
        assert(suit->kerbal != nullptr && suit->kerbal->id != 0);
        assert(v->name.empty());   // the profile owns the walker's name
    }
    /* An AIR site (a balloon platform) spawns the ship resting on the deck, AT
       REST in the platform's bubble (#850): the deck is static at the frame
       origin, so parking is the pad case -- no wind velocity to inherit. The
       hull was built at the deck's rot-frame pose; moveToFrame re-expresses it
       into the bubble, then the velocity is zeroed IN the bubble (zeroing
       before would transform a rot-rest velocity, which is the wind, not rest). */
    if(site != nullptr && site->air) {
        assert(site->frame != nullptr);
        v->moveToFrame(site->frame, g.time);
        v->setVelocity(glm::dvec3(0.0));
        vehicles.push_back(v);
        return v;
    }
    /* An ORBITAL site (a space dock) spawns the ship alongside it, at rest in
       the dock's bubble (#850): 50 m clear of the hull along the dock's local
       -Z ("above" a body-fixed dock, nose toward it). The bubble axes ARE the
       dock's attitude, so the pose is the offset and the identity. A ship at
       rest off the dock drifts on the relative (Clohessy-Wiltshire) dynamics --
       the same slow drift a co-orbiting conic gave; true station-keeping is
       docking's job (#848). */
    if(site != nullptr && site->orbital) {
        assert(site->frame != nullptr);
        v->frame = site->frame;   // bare write: the pose below is bubble-local
        setPosRot(v->hull, glm::dvec3(0.0, 0.0, -50.0), glm::dmat3(1.0));
        v->setVelocity(glm::dvec3(0.0));
        v->setSoi(site->frame, g.time);
        vehicles.push_back(v);
        return v;
    }
    v->setVelocity(glm::dvec3(0, 0, 0));
    // Re-home: starts the flight journal. Then the list adopts it.
    v->setSoi(hb->rot_frame, g.time);
    vehicles.push_back(v);
    return v;
}

void add_vehicle(Game &g, Vehicle *v, TerrainBody *home, const ScenarioDef *sc)
{
    v->home = home;
    v->scenario = sc;
    v->slot = 0;   // the builder placed it; there is no slot to space out
    v->setSoi(v->frame, g.time);   // journal start (the builder set frame)
    g.vehicles.push_back(v);
}

void apply_scenarios(Game &g) {
    /* No snapshot: spawn_vehicle re-homes a ship (setSoi), and re-homing no
       longer moves it between containers, so the list cannot change under the
       loop. */
    for(auto *s : g.vehicles) {
        if(s->scenario == nullptr) { continue; }
        spawn_vehicle(s, *s->scenario, s->home, g.sys,
                      ORBIT_SLOT_SPACING * (double)s->slot, g.time, &s->place);
        /* One shot: the ask has moved the hull, and leaving it set means the NEXT
           apply_scenarios re-aims and re-speeds a ship that has been flying for
           minutes. This loop is boot-only today (main.cpp gates it behind an empty
           --load), which is the only reason that is latent rather than live -- a
           respawn or a load-time re-home would find it waiting. */
        s->place = SpawnPlace{};
    }
}

Vehicle *build_start_vehicles(Game &g, const std::vector<DebugStartShip> &entries)
{
    Vehicle *first = nullptr;
    for(size_t i = 0; i < entries.size(); i++) {
        const DebugStartShip &fe = entries[i];
        TerrainBody *hb = g.sys.find(fe.body);
        if(hb == nullptr) {
            std::string avail;
            for(size_t k = 0; k < g.sys.bodies.size(); k++) {
                if(k) { avail += ", "; }
                avail += g.sys.bodies[k]->name;
            }
            throw std::runtime_error("start ships: ship entry " + std::to_string(i)
                                     + ": unknown body '" + fe.body
                                     + "' (available: " + avail + ")");
        }
        const ScenarioDef *sc = scenario_by_name(fe.scenario);
        /* Ask at the door: a wrong bed/body pairing prints as a start-ship error and the
           run exits 1, rather than arriving as spawn_vehicle's throw escaping as an
           abort. That throw stays as the backstop for any path past this. */
        if(const std::string why = bed_refusal(*sc, *hb, fe.alt_m); !why.empty()) {
            throw std::runtime_error("start ships: ship entry " + std::to_string(i)
                                     + ": " + why);
        }
        /* A named pad only means anything on a pad bed: place_vehicle_def's
           supportMargin reads the site's hull as what the ship rests on, a lie
           if the base comes from terrain instead. */
        const StaticBuilding *site = nullptr;
        if(!fe.site.empty()) {
            if(!sc->on_pad) {
                throw std::runtime_error("start ships: entry " + std::to_string(i)
                                         + ": \"site\" needs an on_pad scenario, "
                                         "not '" + fe.scenario + "'");
            }
            site = find_launch_site(hb, fe.site);
            if(site == nullptr) {
                std::string avail;
                for(const StaticBuilding *p : hb->pads) {
                    if(!p->hasFlag("VAB_LAUNCH_PAD")) { continue; }
                    if(!avail.empty()) { avail += ", "; }
                    avail += p->id;
                }
                throw std::runtime_error("start ships: entry " + std::to_string(i)
                                         + ": '" + fe.site + "' is not a launch pad on "
                                         + hb->name + " (available: " + avail + ")");
            }
        }
        /* A map point places an AIR bed. Two beds already have a place of their own:
           a pad bed stands on a site building that carries its OWN lat_deg/lon_deg
           (two answers would be one ship in two places), and an ellipse bed authors
           its apsides as world directions, so turning it onto a point moves periapsis
           off the direction the scenario IS. Refuse rather than quietly drop what was
           typed -- and refuse before place_vehicle has adopted a hull. */
        if(!std::isnan(fe.lat_deg)) {
            assert(!std::isnan(fe.lon_deg));   // both parsers keep the pair together
            if(sc->on_pad) {
                throw std::runtime_error("start ships: entry " + std::to_string(i)
                                         + ": lat/lon place an air bed over a map"
                                         + " point, but '" + fe.scenario + "' stands on"
                                         + " a pad -- its place is the site's own"
                                         + " lat_deg/lon_deg (site= picks the pad)");
            }
            if(sc->ell_phase >= 0) {
                throw std::runtime_error("start ships: entry " + std::to_string(i)
                                         + ": lat/lon turn a circular bed onto a map"
                                         + " point, but '" + fe.scenario + "' authors"
                                         + " its apsides (pick a circular bed:"
                                         + " rot-orbit, inertial-orbit, high-orbit or"
                                         + " a flying-* bed)");
            }
        }
        /* An asked ALTITUDE belongs to a bed that has one, and the same two beds are
           refused as the map point is: a pad bed's height is the ground under its site,
           and an ellipse bed's height is two apsides, so one number cannot place it.
           Then the height itself, between the relief it would fly through and the
           boundary of the region this body places beds in -- which is two boundaries, and
           both print their number, because the player's next question is "how high/low can
           I ask". Metres are formatted as doubles: parseNumber takes any finite value, and
           casting one to long long to print it is UB and reads as a negative height. */
        if(!std::isnan(fe.alt_m)) {
            if(sc->on_pad) {
                throw std::runtime_error("start ships: entry " + std::to_string(i)
                                         + ": alt places an air bed, but '" + fe.scenario
                                         + "' stands on a pad -- its height is the ground"
                                         + " under its site");
            }
            if(sc->ell_phase >= 0) {
                throw std::runtime_error("start ships: entry " + std::to_string(i)
                                         + ": alt is one height, but '" + fe.scenario
                                         + "' authors two (peri_alt/apo_alt): ask a"
                                         + " circular bed instead -- rot-orbit,"
                                         + " inertial-orbit, high-orbit or a flying-* bed");
            }
            char want[32], edge[32];
            snprintf(want, sizeof want, "%.0f", fe.alt_m);
            const double relief = hb->surface.authoredPeak();
            if(fe.alt_m < relief) {
                snprintf(edge, sizeof edge, "%.0f", relief);
                throw std::runtime_error("start ships: entry " + std::to_string(i)
                                         + ": alt " + want + " m is under " + hb->name
                                         + "'s relief (" + edge + " m above the datum),"
                                         + " so a circular bed there flies through the"
                                         + " mountains -- ask above the peaks");
            }
            /* Two ceilings, because past the shell a bed asks two different questions.
               One that READS THE AIR -- its height comes from the air top, or its speed
               from the air's density -- has to stay inside the near-body shell: outside it
               the bed is not in the body's ROTATING frame, and a wind term builds its
               east/north basis off the spin frame (spawn_vehicle's isRotFrame).
               One that only ORBITS owes one thing: the circle must be about THIS body,
               which holds up to the body's own SOI. inertial-orbit and high-orbit already
               sit between the shell and it; a player who asks for a height out there is
               doing the same thing on purpose (#818), and the engine has a working answer
               -- resolve_frame_by_soi takes the bed to the inertial frame and the speed
               follows from r as it always did. Past the SOI the circle belongs to another
               body and the spawn speed would come from the wrong mu, so it is refused. */
            const double shell = hb->rot_frame->soi - hb->seaLevelRadius();
            const double soi = hb->frame->soi - hb->seaLevelRadius();
            const bool reads_air = sc->atmo_frac || sc->speed_load > 0.0;
            const double ceiling = reads_air ? shell : soi;
            if(!(fe.alt_m < ceiling)) {
                snprintf(edge, sizeof edge, "%.0f", ceiling);
                const char *region = reads_air ? "near-body shell" : "sphere of influence";
                const std::string why = reads_air
                    ? std::string("above it the bed leaves ") + hb->name
                      + "'s rotating frame (inertial-orbit/high-orbit are the beds that"
                        " leave it on purpose)"
                    : std::string("a circle out there is not about ") + hb->name
                      + ", so its spawn speed would come from another body's gravity";
                throw std::runtime_error("start ships: entry " + std::to_string(i)
                                         + ": alt " + want + " m is outside " + hb->name
                                         + "'s " + region + ", which ends " + edge
                                         + " m above sea level -- " + why);
            }
        }
        /* An asked STATE (#1220) rides the same two refusals as an asked height: a pad
           bed stands on a site with its own velocity (zero) and attitude, and an ellipse
           bed's state IS its apsides -- speed and direction there are what make periapsis
           and apoapsis the numbers the scenario names. Beyond the bed, the two ranges
           that have no sensible answer: a negative speed is a direction wearing a
           magnitude's clothes (use heading/pitch), and |pitch| over 90 is a heading
           spelled in the wrong field. */
        const bool stateAsked = !std::isnan(fe.speed_mps) || !std::isnan(fe.heading_deg)
                              || !std::isnan(fe.pitch_deg) || !std::isnan(fe.roll_deg)
                              || !std::isnan(fe.yaw_deg) || !std::isnan(fe.aoa_deg);
        if(stateAsked) {
            if(sc->on_pad) {
                throw std::runtime_error("start ships: entry " + std::string(std::to_string(i))
                                         + ": speed/heading/pitch/roll/yaw/aoa aim a flying"
                                         + " bed, but '" + fe.scenario + "' stands on a pad"
                                         + " -- its state is the ground's");
            }
            if(sc->ell_phase >= 0) {
                throw std::runtime_error("start ships: entry " + std::to_string(i)
                                         + ": speed/heading/pitch/roll/yaw/aoa set one state,"
                                         + " but '" + fe.scenario + "' authors its apsides"
                                         + " (peri_alt/apo_alt) -- ask a circular bed instead"
                                         + ": rot-orbit, inertial-orbit, high-orbit or a"
                                         + " flying-* bed");
            }
            if(!std::isnan(fe.speed_mps) && fe.speed_mps < 0.0) {
                throw std::runtime_error("start ships: entry " + std::to_string(i)
                                         + ": speed is a magnitude, so it cannot be"
                                         + " negative -- turn around with heading="
                                         + " (or yaw=) instead");
            }
            if(!std::isnan(fe.speed_mps) && fe.speed_mps == 0.0) {
                /* Not a free "park the hull in mid-air": the aim block resolves the nose
                   along the velocity, and faceAlong asserts on a zero-length reference.
                   The bed's own speed is what a asked heading/pitch/roll/yaw is relative
                   to, so asking 0 with an aim is asking for an angle to nothing. */
                throw std::runtime_error("start ships: entry " + std::to_string(i)
                                         + ": speed=0 leaves the hull no flow to aim at"
                                         + " -- leave the ask out to spawn at the bed's"
                                         + " own speed");
            }
            if(!std::isnan(fe.pitch_deg) && std::fabs(fe.pitch_deg) > 90.0) {
                throw std::runtime_error("start ships: entry " + std::to_string(i)
                                         + ": pitch must be in [-90, 90] deg above/below the"
                                         + " local horizon -- past that a heading is what"
                                         + " describes the direction");
            }
            /* aoa= has the same ceiling for the same reason: past 90 deg the nose is
               behind the flow, and a heading describes that far better than an incidence.
               It is NOT refused for want of air, unlike the issue's first sketch: on a
               bed that reads none the angle is still well defined against the velocity the
               bed carries -- pointing a retrorocket 5 deg off prograde is a real ask --
               and the Spawn line already says `AoA = -` where the aero law has nothing to
               measure, so the row tells the reader which case they are in. */
            if(!std::isnan(fe.aoa_deg) && std::fabs(fe.aoa_deg) > 90.0) {
                throw std::runtime_error("start ships: entry " + std::to_string(i)
                                         + ": aoa must be in [-90, 90] deg off the flow"
                                         + " -- past that the nose points behind it, which"
                                         + " is a heading, not an incidence");
            }
            /* A finite ask can still be unrepresentable: the state goes straight into the
               integrator, and a speed far past escape makes the orbital elements inf/NaN
               before the first frame -- the same reason alt= has its two ceilings. */
            if(!std::isnan(fe.speed_mps)) {
                const double vesc = std::sqrt(2.0 * hb->mu / hb->seaLevelRadius());
                if(fe.speed_mps > 100.0 * vesc) {
                    /* %g, not to_string: a magnitude typed as 1e300 otherwise prints its
                       309 digits before the part of the sentence that answers it. */
                    char sp[32], esc[32];
                    snprintf(sp, sizeof sp, "%.4g", fe.speed_mps);
                    snprintf(esc, sizeof esc, "%.0f", vesc);
                    throw std::runtime_error("start ships: entry " + std::to_string(i)
                                             + ": speed " + sp + " m/s is more than 100 x "
                                             + hb->name + "'s escape speed (" + esc
                                             + " m/s at mean sea level) -- the sim cannot"
                                             " integrate that state");
                }
            }
        }
        /* Where to STAND the bed (#1251) rides the same two bed refusals as an asked
           height or state: an ellipse bed's apsides ARE the bed -- shifting it sideways
           leaves an ellipse whose Pe/Ap no longer describe it. A pad bed's place is its
           site's, so it refuses too -- EXCEPT a pad bed standing on an ORBITAL site (a
           space dock), which is the other case the issue names: every ship on one dock
           lands at the SAME pose (50 m along the dock's local -Z), because pads get no slot
           spread, so two of them spawn inside each other. There the asks move the hull
           within the dock's bubble. A surface pad or an air platform still refuses: its
           hull rests ON a deck, and moving it off the deck is a grounding question -- which
           edge, does it still sit -- rather than a spawn one. */
        const StaticBuilding *dock = nullptr;
        if(fe.offsetAsked()) {
            if(sc->ell_phase >= 0) {
                throw std::runtime_error("start ships: entry " + std::to_string(i)
                                         + ": ahead/side/up move a bed, but '" + fe.scenario
                                         + "' authors its apsides (peri_alt/apo_alt), which"
                                         + " ARE the bed -- ask a circular bed instead"
                                         + ": rot-orbit, inertial-orbit, high-orbit or a"
                                         + " flying-* bed");
            }
            if(sc->on_pad) {
                /* Resolved exactly as place_vehicle resolves it -- the named site, else the
                   body's default -- so the refusal and the placement cannot mean two
                   different sites. */
                const StaticBuilding *ps = site != nullptr ? site : find_launch_site(hb, "");
                if(ps == nullptr || !ps->orbital) {
                    throw std::runtime_error("start ships: entry " + std::to_string(i)
                                             + ": ahead/side/up move a bed, but '"
                                             + fe.scenario + "' stands on a pad -- its place"
                                             + " is the site's. A space dock is the pad that"
                                             + " takes an offset; a deck does not.");
                }
                dock = ps;
            }
            /* The bed's own HEIGHT rules still bound a stood-off hull, so ask them about
               the radius the offset lands on, not the radius the bed authors. The triad is
               orthogonal on a circular bed, so this is the exact radius rather than a bound:
               ahead/side add in quadrature and only up= moves the hull in or out. Without
               it an offset walks a bed past every boundary alt= refuses, and all four end in
               an abort or a nonsense spawn rather than a printed error, because
               apply_scenarios runs outside main's try (bed_refusal's "needs air" answer is
               in the same two places for the same reason):
                 - under the datum, which is the one direction a body cannot give (the
                   message names the least up= that bed takes, so the next try is obvious);
                 - under the relief, i.e. a bed now flying through the mountains;
                 - out of the near-body shell (for a bed that READS the air -- its height
                   from the air top or its speed from its density), which is where
                   spawn_vehicle's wind basis asserts on a non-rotating frame;
                 - out of the body's SOI, where the circle belongs to another body and the
                   spawn speed would come from the wrong mu (this is the silent one: the hull
                   just lands in Kerbol's frame wearing Kerbin's local circular speed);
                 - out of the air a load-keyed bed needs, which is also where its speed_load
                   is re-billed, so a stood-off flying bed opens at the speed ITS new height
                   implies. */
            if(!sc->on_pad) {
                const double sea = hb->seaLevelRadius();
                const double r_bed = circularBedRadius(*sc, *hb, fe.alt_m);
                const double ah = std::isnan(fe.off_ahead_m) ? 0.0 : fe.off_ahead_m;
                const double sd = std::isnan(fe.off_side_m) ? 0.0 : fe.off_side_m;
                const double up = std::isnan(fe.off_up_m) ? 0.0 : fe.off_up_m;
                const double radial = r_bed + up;
                /* %g everywhere below: the parsers take any finite number, and a 1e300 ask
                   squared is +inf, which the ceiling catches -- but %.0f would spend 309
                   digits printing it first. */
                const double r_off = std::sqrt(radial * radial + ah * ah + sd * sd);
                char want[40], edge[40];
                if(r_off < sea) {
                    snprintf(want, sizeof want, "%g", r_off);
                    snprintf(edge, sizeof edge, "%.0f", sea);
                    /* The floor on up= itself, tangential asks included: the hull stays
                       outside the sphere while |r_bed + up| >= sqrt(sea^2 - ahead^2 -
                       side^2). */
                    const double tan2 = ah * ah + sd * sd;
                    char deep[40];
                    snprintf(deep, sizeof deep, "%g",
                             (tan2 < sea * sea ? std::sqrt(sea * sea - tan2) : 0.0) - r_bed);
                    throw std::runtime_error("start ships: entry " + std::to_string(i)
                                             + ": the offset puts the hull " + want
                                             + " m out from " + hb->name + "'s centre,"
                                             + " inside its mean-sea radius (" + edge
                                             + " m), so the hull would start inside the"
                                             + " body -- the least up= that bed takes is "
                                             + deep + " m");
                }
                const double alt_off = r_off - sea;
                const double relief = hb->surface.authoredPeak();
                if(alt_off < relief) {
                    snprintf(want, sizeof want, "%.0f", alt_off);
                    snprintf(edge, sizeof edge, "%.0f", relief);
                    throw std::runtime_error("start ships: entry " + std::to_string(i)
                                             + ": the offset leaves the hull " + want
                                             + " m up, under " + hb->name + "'s relief ("
                                             + edge + " m above the datum), so the bed"
                                             " flies through the mountains -- a shorter"
                                             " up= keeps it above the peaks");
                }
                const double shell = hb->rot_frame->soi - sea;
                const double soi = hb->frame->soi - sea;
                const bool reads_air = sc->atmo_frac || sc->speed_load > 0.0;
                const double ceiling = reads_air ? shell : soi;
                if(!(alt_off < ceiling)) {
                    /* Not %g of +inf: a 1e300 ask squares past the range, and "inf m up"
                       reads like a bug in the message rather than one in the ask. */
                    std::string height = "off the scale";
                    if(std::isfinite(alt_off)) {
                        snprintf(want, sizeof want, "%.0f m up", alt_off);
                        height = want;
                    }
                    snprintf(edge, sizeof edge, "%.0f", ceiling);
                    const char *region = reads_air ? "near-body shell" : "sphere of influence";
                    const std::string why = reads_air
                        ? std::string("above it the bed leaves ") + hb->name
                          + "'s rotating frame (inertial-orbit/high-orbit are the beds that"
                            " leave it on purpose)"
                        : std::string("a circle out there is not about ") + hb->name
                          + ", so its spawn speed would come from another body's gravity";
                    throw std::runtime_error("start ships: entry " + std::to_string(i)
                                             + ": the offset leaves the hull " + height
                                             + ", outside " + hb->name + "'s " + region
                                             + ", which ends " + edge + " m above sea level"
                                             + " -- " + why);
                }
                if(const std::string why = bed_refusal(*sc, *hb, alt_off); !why.empty()) {
                    throw std::runtime_error("start ships: entry " + std::to_string(i) + ": "
                                             + why);
                }
            }
        }
        Vehicle *v = place_vehicle(g, fe.ship, fe.name, hb, sc, site);
        /* The asks ride on the hull to spawn_vehicle, whose caller is
           apply_scenarios -- see SpawnPlace. */
        v->place.lat_deg = fe.lat_deg;
        v->place.lon_deg = fe.lon_deg;
        v->place.alt_m = fe.alt_m;
        v->place.speed_mps = fe.speed_mps;
        v->place.heading_deg = fe.heading_deg;
        v->place.pitch_deg = fe.pitch_deg;
        v->place.roll_deg = fe.roll_deg;
        v->place.yaw_deg = fe.yaw_deg;
        v->place.aoa_deg = fe.aoa_deg;
        v->place.off_ahead_m = fe.off_ahead_m;
        v->place.off_side_m = fe.off_side_m;
        v->place.off_up_m = fe.off_up_m;
        if(dock != nullptr) {
            /* A pad bed on an ORBITAL site is parked bubble-local (place_vehicle_def: 50 m
               along the dock's local -Z, identity pose, at rest in the bubble), so the asks
               move it within those axes. For a body-fixed dock -- every shipped one -- the
               bubble axes are the LVLH axes of buildingorbit.h: +Z toward the body, +Y the
               orbit normal, +X completing the right hand, which makes +X RETROGRADE. So the
               three asks land as (-X, +Y, -Z): ahead is prograde, side is the orbit normal,
               up is away from the body -- the same right-handed triple the bed path uses
               (cross(up, ahead)), and the parked pose is itself an `up` of 50 m. A sky-fixed
               dock hangs them on its parent's axes instead, which is what sky-fixed means:
               the two hulls still start the asked distance apart, just not along the track.
               The velocity is NOT touched -- a hull at rest in the bubble is at rest
               wherever in the bubble it stands (#855's drift is the relative dynamics, not
               the pose). */
            const double ahead = std::isnan(fe.off_ahead_m) ? 0.0 : fe.off_ahead_m;
            const double side = std::isnan(fe.off_side_m) ? 0.0 : fe.off_side_m;
            const double up = std::isnan(fe.off_up_m) ? 0.0 : fe.off_up_m;
            const glm::dvec3 moved = GetPosition(v->hull)
                                   + glm::dvec3(-ahead, side, -up);
            /* The bubble is the limit here, not the datum: the hull has just been homed to
               the dock's frame, and standing it outside that frame's sphere would leave it
               answering to a different one. */
            assert(dock->frame != nullptr);
            if(glm::length(moved) > dock->frame->soi) {
                char ask[24], edge[24];
                snprintf(ask, sizeof ask, "%.0f", glm::length(moved));
                snprintf(edge, sizeof edge, "%.0f", dock->frame->soi);
                throw std::runtime_error("start ships: entry " + std::to_string(i)
                                         + ": the offset stands the hull " + ask
                                         + " m out from '" + dock->id + "', outside its "
                                         + edge + " m bubble -- the offset has to fit inside"
                                         + " the dock (bubble_km)");
            }
            setPosRot(v->hull, moved, GetOrient(v->hull));
            printf("Spawn '%s' in %s's '%s': offset ahead %+.0f side %+.0f up %+.0f m,"
                   " parked %.0f m local\n",
                   v->name.c_str(), hb->name.c_str(), dock->id.c_str(),
                   ahead, side, up, glm::length(moved));
        }
        spawn_crew(v, g.sys);
        if(first == nullptr) { first = v; }
    }
    return first;
}

StaticBuilding *homeCrewPad(const System &sys) {
    /* The home body's pad is THE pad; a body-order scan alone would stand the
       cast on whichever launch site happens to come first in sys.bodies. */
    if(sys.home != nullptr) {
        if(StaticBuilding *site = find_launch_site(sys.home, "")) { return site; }
    }
    for(TerrainBody *b : sys.bodies) {
        StaticBuilding *site = find_launch_site(b, "");
        if(site != nullptr) { return site; }
    }
    return nullptr;
}

Part *takeCrew(System &sys) {
    StaticBuilding *home = homeCrewPad(sys);
    if(home == nullptr || home->crew.empty()) { return nullptr; }
    // First in, first out: the pool is minted in roster order (the shipped file
    // is id order, so a fresh cast hands out the lowest id first). A returned
    // suit goes to the BACK (returnCrew), so the line round-robins after a
    // recover rather than always serving the lowest free id.
    Part *suit = home->crew.front();
    home->crew.erase(home->crew.begin());
    suit->container = nullptr;
    /* Unown the suit AND whatever its pockets hold: a caller that forgets leaves
       a dangling Vehicle* in the containment tree, and checkPartInvariants does
       not look at a seat occupant's owner. Each caller then wires the vehicle
       the suit lands on (fill_seat, place_vehicle_def). */
    inventorySetOwner(suit, nullptr);
    return suit;
}

Part *takeCrewById(System &sys, uint64_t profileId) {
    StaticBuilding *home = homeCrewPad(sys);
    if(home == nullptr) { return nullptr; }
    for(size_t i = 0; i < home->crew.size(); i++) {
        Part *suit = home->crew[i];
        assert(suit->kerbal != nullptr);   // the pool is minted from the roster
        if(suit->kerbal->id != profileId) { continue; }
        home->crew.erase(home->crew.begin() + (std::ptrdiff_t)i);
        suit->container = nullptr;
        inventorySetOwner(suit, nullptr);   // as takeCrew: no dangling owner
        return suit;
    }
    return nullptr;
}

void returnCrew(System &sys, Part *suit) {
    if(suit == nullptr) { return; }
    assert(suit->kerbal != nullptr);   // a person IS a roster entry (crew.h)
    StaticBuilding *home = homeCrewPad(sys);
    if(home == nullptr) {
        /* Nowhere to stand, so the person is gone -- and LOUDLY so: a system
           with no VAB_LAUNCH_PAD eats its crew at every recover, and a silent
           delete reads exactly like a successful flight home. */
        printf("[crew] '%s' is gone: this system has no VAB_LAUNCH_PAD to "
               "stand them on\n",
               suit->kerbal->name.c_str());
        fflush(stdout);
        delete suit;
        return;
    }
    suit->container = nullptr;
    inventorySetOwner(suit, nullptr);
    home->crew.push_back(suit);
}

/* Fill one seat: park a suit Part in the capsule (ship, part) as a seat occupant
   (part.h). There is no Kerbal vehicle here -- minting one is what going EVA
   means (Game::kerbalEVA). */
bool fill_seat(Vehicle *ship, size_t part, System &sys, Part *suit, int slot) {
    if(part >= ship->parts.size()) { return false; }
    Part *capPart = ship->parts[part];
    const PartDef *capDef = capPart->def;
    if(capDef->crew_capacity <= 0) { return false; }

    if(suit == nullptr) {
        if(capPart->seatCount() >= capDef->crew_capacity) { return false; }
        /* Draw the person from the home pad's pool. An empty pool leaves the
           seat EMPTY and the ship flies uncrewed: a legal state, not a failure. */
        suit = takeCrew(sys);
        if(suit == nullptr) {
            printf("Crew: no kerbal left for '%s' part %zu (%d seats)\n",
                   ship->displayName().c_str(), part, capDef->crew_capacity);
            return false;
        }
    }

    /* The seat edge: the capsule OWNS the suit (so ~Part frees it). `owner` is
       the vehicle the container sits on, as for an item. Identity rides the
       suit (Part::kerbal) -- the person owns it. A named assignment has already
       been checked against the build, so a refused slot here is a bug. */
    assert(capPart->addSeat(suit, slot < 0 ? (size_t)-1 : (size_t)slot));
    assert(suit->kerbal != nullptr);   // a person IS a roster entry (crew.h)
    suit->owner = ship;
    /* Whatever the suit carries in its pockets rides the ship too (a recovered
       kerbal comes home with its loot). */
    inventorySetOwner(suit, ship);
    // Rebuild so the compound carries the crew mass.
    ship->rebuildCompound();
    printf("Crew: '%s' aboard '%s' part %zu (%d/%d)\n",
           suit->kerbal->name.c_str(),
           ship->displayName().c_str(), part,
           capPart->seatCount(), capDef->crew_capacity);
    return true;
}

void spawn_crew(Vehicle *ship, System &sys) {
    for(size_t i = 0; i < ship->parts.size(); i++) {
        /* EVERY seat, not one per capsule: a 3-berth capsule launches with a
           full crew while the pad can supply one. fill_seat says false when the
           pad is spent -- then the remaining seats fly empty, so stop asking. */
        const int cap = ship->parts[i]->def->crew_capacity;
        for(int s = 0; s < cap; s++) {
            if(!fill_seat(ship, i, sys)) { break; }
        }
    }
}

/* --spin-log: the ship's rotational state, plus the tidal torque that is left to
   spin it.
   `mass` is the analytic part sum -- the same basis --mass-log calls `mass` --
   rather than hull->mass: a ship's mass is a property of its parts, and the
   compound is a physics-world quantity that --mass-log already reports
   separately as hullmass. The KINEMATICS are the hull's, so they print only
   while the hull is in the world. goOnRails() does RemoveBody(hull) and the
   hull keeps its last in-world velocity, so printing them for a railed ship
   reads as a live state for a body nothing is accelerating -- the trap
   --mass-log deliberately refuses. railed= makes the omission a stated fact
   instead of a gap a reader guesses at, and one printf keeps the optional
   fragment from tearing. The COM and the tidal torque are frame-analytic
   (partWorldPose goes through frameS, not the hull), so they stay honest on
   the rails. */
void spin_log(Vehicle *ship, double time) {
    if(ship->hull == nullptr) { return; }

    const glm::dvec3 com = ship->get_center_of_mass();
    char kin[128] = "";
    if(ship->hullInWorld()) {
        const glm::dvec3 v = GetVelocity(ship->hull);
        const glm::dvec3 w = GetAngVelocity(ship->hull);
        snprintf(kin, sizeof kin,
                 " |v|=%.3f m/s w=[%.3e %.3e %.3e] |w|=%.3e rad/s",
                 glm::length(v), w.x, w.y, w.z, glm::length(w));
    }
    printf("[spin] t=%.2fs ship=%s parts=%zu mass=%.1f kg"
           " com=[%.1f %.1f %.1f] railed=%d%s\n",
           time, ship->displayName().c_str(), ship->parts.size(), ship->getMass(),
           com.x, com.y, com.z, ship->onRails ? 1 : 0, kin);

    const double G = 6.674e-11;
    const double M = ship->m_parent->mass;
    glm::dvec3 tau(0, 0, 0);
    for(size_t i = 0; i < ship->parts.size(); i++) {
        /* compoundHost: this row claims to be the torque applyGravity is spending, so
           it reads each kg from the seat the body carries it in (#1305). */
        const glm::dvec3 p = ship->partPos(ship->compoundHost(ship->parts[i]));
        const double r = glm::length(p);
        // effectiveMass: same mass basis as applyGravity
        const glm::dvec3 F = -G * M * ship->parts[i]->effectiveMass() * p / (r * r * r);
        tau += glm::cross(p - com, F);
    }
    printf("[spin]   tidal gravity torque |tau|=%.3e\n", glm::length(tau));
    fflush(stdout);
}

/* --mass-log: the two mass bases for every vehicle, not just the active one.
   `mass` is the analytic part sum (getMass, what the HUD and the fuel book
   claim); `hullmass` is the compound Bullet accelerates, which only re-makes
   once the two drift past kMassRebuildFrac apart -- so they differ by design,
   and a case pins whichever pair it is actually claiming about. One printf, not
   several: a torn line would let the optional hullmass read as absent (dv_log
   prints whole lines for the same reason). A hull out of the world prints no
   hullmass -- that number would be the last one it had in physics, not anything
   being accelerated now -- and railed= says so rather than leaving the gap for
   a parser to guess at. */
void mass_log(Vehicle *ship, double time) {
    char hull[48] = "";
    if(ship->hullInWorld()) {
        snprintf(hull, sizeof(hull), " hullmass=%.2f kg", ship->hull->mass);
    }
    printf("[mass] t=%.3fs ship=\"%s\" parts=%zu mass=%.2f kg%s railed=%d\n",
           time, ship->displayName().c_str(), ship->parts.size(), ship->getMass(),
           hull, ship->onRails ? 1 : 0);
    fflush(stdout);
}

/* --- Vehicle method definitions --- */

bool Vehicle::hullInWorld() const {
    return hull != nullptr && hull->btBody != nullptr
        && hull->btBody->getBroadphaseHandle() != nullptr;
}

btCompoundShape * Vehicle::compoundShape() const {
    return (hull != nullptr && hull->shape != nullptr)
         ? static_cast<btCompoundShape *>(hull->shape) : nullptr;
}

btTransform Vehicle::toBt(const glm::dvec3 &pos, const glm::dmat3 &rot) {
    btTransform t;
    t.setIdentity();
    t.setOrigin(btVector3(pos.x, pos.y, pos.z));
    const glm::dquat q = glm::quat_cast(rot);
    t.setRotation(btQuaternion(q.x, q.y, q.z, q.w));
    return t;
}

void Vehicle::fromBt(const btTransform &t, glm::dvec3 &pos, glm::dmat3 &rot) {
    const btVector3 &o = t.getOrigin();
    pos = glm::dvec3(o.getX(), o.getY(), o.getZ());
    btQuaternion q;
    t.getBasis().getRotation(q);
    rot = glm::mat3_cast(glm::dquat(q.w(), q.x(), q.y(), q.z()));
}

void Vehicle::frameS(glm::dvec3 &pos, glm::dmat3 &rot) const {
    glm::dvec3 bodyPos; glm::dmat3 bodyRot;
    fromBt(hull->btBody->getCenterOfMassTransform(), bodyPos, bodyRot);
    glm::dvec3 pOrigin; glm::dmat3 pBasis;
    fromBt(principal, pOrigin, pBasis);
    rot = bodyRot * glm::transpose(pBasis);
    pos = bodyPos - rot * pOrigin;
}

glm::dvec3 Vehicle::comPos() const {
    const btVector3 &o = hull->btBody->getCenterOfMassPosition();
    return glm::dvec3(o.getX(), o.getY(), o.getZ());
}

/* The principal diagonal Bullet carries for a hull, in double. rebuildCompound() sets it
   from calculatePrincipalAxisTransform, next to the pose that carries it, and
   refreshMassProps() asserts the two stay consistent with the tensor Bullet answers
   torque with (#438) -- so these two readers use the same source of truth rather than
   keeping a fourth copy of the ship's mass distribution. (physics.h's getInertiaDiag() is
   NOT the same thing: it integrates the collision SHAPE, which is not the compound's
   principal solve.) */
static glm::dvec3 localInertiaDiag(const Body *hull) {
    const btVector3 li = hull->btBody->getLocalInertia();
    return glm::dvec3((double)li.getX(), (double)li.getY(), (double)li.getZ());
}

glm::dmat3 Vehicle::hullInertiaWorld() const {
    glm::dvec3 pos; glm::dmat3 rot;
    fromBt(hull->btBody->getWorldTransform(), pos, rot);
    const glm::dvec3 d = localInertiaDiag(hull);
    return rot * glm::dmat3(d.x, 0.0, 0.0, 0.0, d.y, 0.0, 0.0, 0.0, d.z)
              * glm::transpose(rot);
}

glm::dvec3 Vehicle::spinForAngularMomentum(const glm::dvec3 &L) const {
    glm::dvec3 pos; glm::dmat3 rot;
    fromBt(hull->btBody->getWorldTransform(), pos, rot);
    const glm::dvec3 d = localInertiaDiag(hull);
    // I^-1 in the principal frame is just the reciprocal diagonal; a zero axis is a body
    // that cannot be turned about it, so that component answers no spin rather than inf.
    const glm::dvec3 Ll = glm::transpose(rot) * L;
    const glm::dvec3 wLocal((d.x > 0.0) ? Ll.x / d.x : 0.0,
                            (d.y > 0.0) ? Ll.y / d.y : 0.0,
                            (d.z > 0.0) ? Ll.z / d.z : 0.0);
    return rot * wLocal;
}

void Vehicle::placeShip(const glm::dvec3 &sPos, const glm::dmat3 &sRot) {
    glm::dvec3 pOrigin; glm::dmat3 pBasis;
    fromBt(principal, pOrigin, pBasis);
    setPosRot(hull, sPos + sRot * pOrigin, sRot * pBasis);
}

void Vehicle::placeShipAtCom(const glm::dvec3 &com, const glm::dmat3 &sRot) {
    glm::dvec3 pOrigin; glm::dmat3 pBasis;
    fromBt(principal, pOrigin, pBasis);
    placeShip(com - sRot * pOrigin, sRot);
}

void Vehicle::rebuildCompound() {
    /* The bell list is geometry (#595): a decoupler that leaves a pod behind, an
       undock, a part added in the VAB -- any of them makes the cached enumeration
       wrong, and a stale list would price pointing with bells that are no longer on
       this hull. rcsPlan() rebuilds it every substep anyway; this is the door for the
       frames in between, when a window asks a railed hull what it is worth. */
    rcsNozFresh_ = false;
    /* `principal` moves when the masses do, and the body's transform IS the COM
       transform: leaving it alone across a rebuild shifts the ship and leaves it
       spinning about the wrong point. */
    const bool have = (hull != nullptr && hull->btBody != nullptr);
    // Out of the world before the delete, back in after: the rebuild
    // replaces the rigid body, and a registered one cannot just be freed.
    const bool wasInWorld = hullInWorld();
    if(wasInWorld) { RemoveBody(hull); }
    glm::dvec3 sPos(0.0), vCom(0.0), omega(0.0), oldOrigin(0.0);
    glm::dmat3 sRot(1.0);
    if(have) {
        frameS(sPos, sRot);
        vCom = GetVelocity(hull);
        omega = GetAngVelocity(hull);
        glm::dmat3 ignore;
        fromBt(principal, oldOrigin, ignore);
    }

    delete hull; hull = nullptr;
    compoundParts.clear();
    delete geomS; geomS = nullptr;    // its child shapes belong to the parts
    principal = btTransform::getIdentity();
    if(parts.empty()) {
        // An emptied hull has no cached geometry: refreshAeroGeom must re-key
        // (and re-generation the silhouette cache) rather than trust valid. The
        // table itself goes too -- a node filled by the old part set would
        // survive as a non-zero silhouette for a ship with no hull to apply it
        // to, and the balloon law could not lie that way.
        aeroSilParts.clear();
        /* ...and the arrays that are positional twins of it. silhouetteBill asserts
           atts.size() == polys.size(); leaving stale attributes parked next to an
           empty polygon set keeps the ship one careless call away from that assert. */
        aeroSilPartAtt.clear();
        aeroSilPartVis.clear();
        aeroSilPartCdA.clear();
        aeroSilPartProj.clear();
        aeroSilPartCp.clear();
        aeroSilPartCdSupA.clear();
        aeroSilPartPtr.clear();
        aeroSilNode.clear();
        aeroSilNodeAtt.clear();
        aeroSil.clear();
        aeroGeomValid = false;
        gearParts.clear();
        legParts.clear();
        return;
    }

    // ownership back-pointers (part.h)
    for(Part *p : parts) { p->owner = this; }

    /* The children are the parts that keep a collision hull. A stowed gear or leg
       brings none (#1305), so from here on `compoundParts` -- not `parts` -- is what
       maps a child index back to a Part (pick.cpp), and geomMasses is positional to
       IT. The reserved capacity is still the full part count: nothing stops a hull
       whose gear is deployed. */
    geomS = new btCompoundShape(false, (int)parts.size());
    for(Part *p : parts) {
        if(compoundHost(p) != p) { continue; }
        geomS->addChildShape(toBt(p->localPos, p->localRot), p->body->shape);
        compoundParts.push_back(p);
    }
    /* The masses, one per child above. A hidden part's kilograms fold into its
       host's entry (vehicle.h), so `total` stays the analytic part sum and
       calculatePrincipalAxisTransform solves the ship as built -- which is the
       invariant checkCompoundInvariants holds against the same rule. The host scan
       is O(gear x parts): single-digit gear counts, and noise beside the AABB tree
       this call re-mints. */
    geomMasses.assign(compoundParts.size(), 0);
    btScalar total = 0;
    for(Part *p : parts) {
        // effectiveMass: body mass + contained crew/inventory (part.h)
        const btScalar m = (btScalar)p->effectiveMass();
        Part *host = compoundHost(p);
        const size_t slot = (size_t)(std::find(compoundParts.begin(),
                                               compoundParts.end(), host)
                                     - compoundParts.begin());
        assert(slot < compoundParts.size()
               && "a part's mass has no entry to ride on in the compound");
        geomMasses[slot] += m;
        total += m;
        /* Bullet's calculatePrincipalAxisTransform btAsserts every child mass
           > 0, but btAssert compiles out unless BT_DEBUG is defined (btScalar.h)
           and we never define it, so that guard is not live in ANY config we
           build (#389). The invariant is ours: a zero-mass child would keep its
           collision hull and its drag silhouette while weighing nothing, and
           --mass-log would still report mass and hullmass agreeing.
           make_part asserts the def's mass and the save loader refuses negative
           contents, so a zero here means a Part was minted some other way. */
        assert(geomMasses[slot] > 0 && "a part in the compound weighs nothing");
    }
    /* A ship is ONE Body, so it is the SUM that has to fit: an infinite total makes
       calculatePrincipalAxisTransform answer with a NaN inertia tensor and a NaN
       centre of mass (#547) -- an unrotatable ship rather than a refusal. Both
       loaders refuse such a ship (shipDefFromJson, validateShipParts), so landing
       here means a Part was minted past those doors -- by a debug command, or a def
       that skipped a gate. The one place in play the total ADDS two ships is the
       dock, and absorbShip refuses before it merges (#583). Costs nothing in a
       release. */
    assert(std::isfinite((double)total)
           && "the ship's total mass overflows what the game can store");

    btVector3 inertiaDiag(0, 0, 0);
    geomS->calculatePrincipalAxisTransform(&geomMasses[0], principal, inertiaDiag);

    /* The solve's OTHER input (#582). Mass is finite per part and in total, and it
       is still not the only quantity this forms: btCompoundShape.cpp:213 multiplies
       each child pose by its mass for the centre, and :244 weighs a SQUARED offset
       for the tensor. A finite mass at an absurd distance overflows either --
       1e307 kg spaced 1e10 m apart is 1e327 of tensor -- and diagonalize() answers
       +inf with a NaN basis and a NaN centre, i.e. a hull that cannot be turned.
       validateShipParts refuses such a pose at load (SavedPoseSum), so landing here
       means a part moved past that door -- which is what absorbShip's own door
       (#583) exists to prevent in play. Costs nothing in a release, and
       refreshMassProps re-solves these SAME child poses, so it needs no copy. */
    {
        const btVector3 &po = principal.getOrigin();
        assert((std::isfinite((double)po.x()) && std::isfinite((double)po.y())
                && std::isfinite((double)po.z())
                && std::isfinite((double)inertiaDiag.x())
                && std::isfinite((double)inertiaDiag.y())
                && std::isfinite((double)inertiaDiag.z()))
               && "the ship's pose spread overflows what the game can store");
    }

    /* Re-base the children into the COM/principal frame: left in S, the body's origin
       sits at the root part while its inertia is diagonal about the principal axes --
       inconsistent under off-axis torque.
       geomS gets no dbvt AABB tree (it never enters a world and nothing walks its
       children the way Bullet does); the live compound keeps its tree, because
       btCollisionWorld::rayTest/convexSweepTest (btCollisionWorld.cpp:572/908) and
       btCompoundCollisionAlgorithm (btCompoundCollisionAlgorithm.cpp:58/252) cull
       children through getDynamicAabbTree(). Re-minting that tree was most of
       rebuildCompound's cost -- 13.4k allocations per 20s of throttle -- so the
       point of keeping it is that refreshMassProps() no longer rebuilds. An
       A/B (tmp/heap_pass_c_tree.sh, tree on vs off, orbit-burn and pad-launch
       captures) measured the same allocation count both ways: 41.2k vs 41.1k
       per 20s flying, 26.2k both ways on the pad. */
    btCompoundShape *nc = new btCompoundShape(true, geomS->getNumChildShapes());
    const btTransform toBody = principal.inverse();
    for(int i = 0; i < geomS->getNumChildShapes(); i++) {
        nc->addChildShape(toBody * geomS->getChildTransform(i),
                          geomS->getChildShape(i));
    }

    hull = new Body;            // mesh/shader/texture stay null: drawn part by part
    hull->shape = nc;
    hull->mass  = (double)total;
    btRigidBody::btRigidBodyConstructionInfo ci(total, nullptr, nc,
                                                inertiaDiag);
    ci.m_friction = (btScalar)hullFriction;
    hull->btBody = new btRigidBody(ci);
    /* Back-pointer for ray queries (groundRay's hitBody), the same contract
       RegisterObject gives building bodies: the ladder ground-drop (#1073)
       tells a vehicle hull from the ground by scanning the fleet for it.
       Terrain colliders carry none. */
    hull->btBody->setUserPointer(hull);
    NeverSleep(hull);

    /* Restore frame S under the new principal, and the COM's velocity:
       the COM moved WITHIN S, so its world velocity changed by
       omega x the shift. */
    glm::dvec3 pOrigin; glm::dmat3 pBasis;
    fromBt(principal, pOrigin, pBasis);
    hull->btBody->setWorldTransform(toBt(sPos + sRot * pOrigin, sRot * pBasis));
    /* The ctor diagonalized the world tensor about the pose the body was MINTED
       at (identity here), and btCollisionObject::setWorldTransform() does not
       refresh it. Without this the ship answers torque with its principal axes
       read as world axes until something calls proceedToTransform (#438). */
    hull->btBody->updateInertiaTensor();
    if(have) {
        SetVelocity(hull, vCom + glm::cross(omega, sRot * (pOrigin - oldOrigin)));
        SetAngVelocity(hull, omega);
    }
    if(wasInWorld) { AddPhysicsBody(hull); }

    refreshAeroGeom();

    checkCompoundInvariants();
    assert(checkPartInvariants() && "containment invariant broken (see [part] above)");
}

/* Fuel burn: the MASSES move, the geometry does not, so the ship does not need
   a new compound or a new rigid body. This re-solves the principal frame
   against `geomS` -- the same shapes, poses and order the live compound was
   built from -- re-bases that compound's children into the new frame, and
   re-sets the body's mass props, pose and COM velocity. It stands in for the
   rebuildCompound() this call would otherwise pay, so it must land on the same
   numbers: same solve, same child poses, same pose/velocity carry. */
bool Vehicle::refreshMassProps() {
    if(hull == nullptr || hull->btBody == nullptr) { return false; }
    btCompoundShape *nc = compoundShape();
    /* The child list is the parts minus a stowed hull's gear (#1305), so the mirror
       is compared against compoundParts -- the list that was built with it. */
    if(nc == nullptr || geomS == nullptr || compoundParts.empty()
       || geomS->getNumChildShapes() != (int)compoundParts.size()
       || nc->getNumChildShapes() != (int)compoundParts.size()) { return false; }

    geomMasses.assign(compoundParts.size(), 0);
    btScalar total = 0;
    for(Part *p : parts) {
        // effectiveMass, exactly as rebuildCompound counts it -- and folded onto
        // the same host, so a mass refresh cannot move a stow's kilograms back out.
        const btScalar m = (btScalar)p->effectiveMass();
        Part *host = compoundHost(p);
        const size_t slot = (size_t)(std::find(compoundParts.begin(),
                                               compoundParts.end(), host)
                                     - compoundParts.begin());
        if(slot >= compoundParts.size()) { return false; }   // mirrors out of date
        geomMasses[slot] += m;
        assert(geomMasses[slot] > 0 && "a part in the compound weighs nothing");
        total += m;
    }
    // Same door as rebuildCompound's: burning only moves mass, it must not create
    // a total the compound cannot be solved for (#547).
    assert(std::isfinite((double)total)
           && "the ship's total mass overflows what the game can store");

    /* Frame S and the velocities are read BEFORE `principal` moves: S is
       derived from the body pose through the OLD principal. */
    glm::dvec3 sPos, vCom, omega, oldOrigin;
    glm::dmat3 sRot(1.0);
    frameS(sPos, sRot);
    vCom = GetVelocity(hull);
    omega = GetAngVelocity(hull);
    glm::dmat3 ignore;
    fromBt(principal, oldOrigin, ignore);

    btVector3 inertiaDiag(0, 0, 0);
    geomS->calculatePrincipalAxisTransform(&geomMasses[0], principal, inertiaDiag);

    const btTransform toBody = principal.inverse();
    for(int i = 0; i < nc->getNumChildShapes(); i++) {
        // shouldRecalculateLocalAabb=false: refresh the bounds once below rather
        // than once per child.
        nc->updateChildTransform(i, toBody * geomS->getChildTransform(i), false);
    }
    nc->recalculateLocalAabb();   // getAabb() reads the cached local bounds

    hull->mass = (double)total;
    hull->btBody->setMassProps(total, inertiaDiag);
    glm::dvec3 pOrigin; glm::dmat3 pBasis;
    fromBt(principal, pOrigin, pBasis);
    hull->btBody->setWorldTransform(toBt(sPos + sRot * pOrigin, sRot * pBasis));
    hull->btBody->updateInertiaTensor();
    // The COM moved WITHIN S, so its world velocity changed by omega x shift.
    SetVelocity(hull, vCom + glm::cross(omega, sRot * (pOrigin - oldOrigin)));
    // The mass path now owns most rebuilds, so its invariants run here too:
    // this is the only place that notices a stale geomS mirror or a world
    // tensor that stopped following the pose (#438).
    checkHullMirrorInvariants();
    return true;
}

/* The silhouette inputs: the part set, each part's collision body, its mount, and
   the def fields that decide what that part contributes -- its drag anchors and
   whether its planform makes it a surface rather than body. Anything that changes
   what the ship presents to the air changes this fingerprint; fuel burn (mass, and
   the COM shift that makes refreshCompound rebuild) does not. The def fields only
   started mattering with #945, which caches each part's cd and its share of the
   silhouette per flow direction: a def edited in place would otherwise keep
   matching the old key and keep answering with a bill its parts no longer earn.
   splitmix64 mixing; doubles enter as exact bits, so a collision means the
   geometry was bit-identical anyway (modulo 2^64 bad luck). */
static uint64_t aeroGeomFingerprint(const std::vector<Part *> &parts) {
    const auto mix = [](uint64_t h, uint64_t v) {
        uint64_t x = h ^ (v + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2));
        x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ull;
        x = (x ^ (x >> 27)) * 0x94d049bb133111ebull;
        return x ^ (x >> 31);
    };
    uint64_t h = mix(0, (uint64_t)parts.size());
    for(const Part *p : parts) {
        // uid first: Part/Body addresses are recycled by the allocator, so a
        // pointer alone could alias an old part; uid is process-unique.
        h = mix(h, p->uid);
        h = mix(h, (uint64_t)(uintptr_t)p->body);
        /* The shape pointer too: geomS and the live compound hold it. A part
           that re-makes its Body/hull in place (part damage eating a panel, say)
           would otherwise keep a matching fingerprint and leave the mass path
           updating children that point at freed shapes. */
        h = mix(h, (uint64_t)(uintptr_t)p->body->shape);
        for(int i = 0; i < 3; i++) { h = mix(h, std::bit_cast<uint64_t>(p->localPos[i])); }
        for(int c = 0; c < 3; c++) {
            for(int r = 0; r < 3; r++) { h = mix(h, std::bit_cast<uint64_t>(p->localRot[c][r])); }
        }
        /* And what it contributes to that silhouette: the cd anchors the
           coefficient is made of, and the planform that decides whether the part is
           body here at all (#945 caches both per flow direction). The list must stay
           exactly "the def fields the cache stores a function of": #635 added a
           SECOND cached cd -- cdNumSup / partVisCdSup, at the supersonic anchors --
           and leaving those three out would let a def edited in place keep a matching
           key and answer with a supersonic bill its parts no longer earn, which is
           the one failure mode this key exists to close. */
        h = mix(h, std::bit_cast<uint64_t>(p->def ? p->def->drag_forward : 0.0));
        h = mix(h, std::bit_cast<uint64_t>(p->def ? p->def->drag_side : 0.0));
        h = mix(h, std::bit_cast<uint64_t>(p->def ? p->def->drag_backward : 0.0));
        h = mix(h, std::bit_cast<uint64_t>(p->def ? p->def->drag_forward_sup : 0.0));
        h = mix(h, std::bit_cast<uint64_t>(p->def ? p->def->drag_side_sup : 0.0));
        h = mix(h, std::bit_cast<uint64_t>(p->def ? p->def->drag_backward_sup : 0.0));
        h = mix(h, std::bit_cast<uint64_t>(p->def ? p->def->lift_area : 0.0));
        h = mix(h, std::bit_cast<uint64_t>(p->def ? p->def->control_area : 0.0));
    }
    return h;
}

/* The silhouette cache's lifetime (#463). There is no hull to build any more --
   applyAeroForce projects the parts themselves and unions their polygons -- so
   all a geometry change costs here is a generation bump: every cached node
   reads as unfilled and refills the next time the flow needs it. Staging,
   docking and part damage take this path; a burn (the common rebuild) does not,
   which is what the fingerprint gate at the top is for. */
void Vehicle::refreshAeroGeom() {
    const uint64_t key = aeroGeomFingerprint(parts);
    if(aeroGeomValid && key == aeroGeomKey) { return; }
    aeroGeomKey = key;
    aeroGeomValid = true;
    aeroSil.invalidate();
    groupLiftingSystems();
    groupGearParts();
    groupLegParts();
    /* #1313: the stager took the hull's last wheel with it. A latch left up on a hull
       that owns no gear is a switch nobody can find -- events.cpp answers every press
       "carries no landing gear" and the Vessel Info row is gated on there BEING gear --
       and the state rides into the save as gear_stowed: true, which is how a docking
       rig came back gear-up for reasons the player could not see. Clear it here: this
       is the one path that notices the parts changed, the caches keyed on the latch
       were invalidated two lines above, and with no gear parts there is nothing folded
       for the compound to re-key. */
    if(gearStowed && gearParts.empty() && legParts.empty()) { gearStowed = false; }
}

/* The hull's gear wheels, in part order. Rebuilt on a geometry change (the same
   fingerprint the aero cache rides); the ground pass only reads. */
void Vehicle::groupGearParts() {
    gearParts.clear();
    for(Part *p : parts) {
        if(p->isGearWheel()) { gearParts.push_back(p); }
    }
}

/* The hull's landing legs, same discipline as groupGearParts. */
void Vehicle::groupLegParts() {
    legParts.clear();
    for(Part *p : parts) {
        if(p->isLeg()) { legParts.push_back(p); }
    }
}

/* #1305: the gear is stowed, so this wheel/footpad is not there to be drawn,
   projected, picked or stood on. gearParts/legParts stay COMPLETE on purpose --
   they answer "what gear does this hull carry", which is what the Vessel Info rows
   ask -- and the loops that act on them ask this instead. */
bool Vehicle::gearHidden(const Part *p) const {
    return gearStowed && (p->isGearWheel() || p->isLeg());
}

Part *Vehicle::gearFoldHost(const Part *p) const {
    for(Part *a = p->parent; a != nullptr; a = a->parent) {
        if(!gearHidden(a)) { return a; }
    }
    return const_cast<Part *>(p);   // nothing above keeps a shape (see vehicle.h)
}

Part *Vehicle::compoundHost(const Part *p) const {
    return gearHidden(p) ? gearFoldHost(p) : const_cast<Part *>(p);
}

/* #1310. gearFoldHost's fail-safe is exact about mass and wrong about presence: the
   wheel keeps a collision entry while losing its mesh, its silhouette and its ground
   law. Better to decline the latch than to offer that, so this answers whether the
   press would need the fail-safe at all. */
bool Vehicle::stowStrandsGear() const {
    for(const Part *p : gearParts) { if(gearFoldHost(p) == p) { return true; } }
    for(const Part *p : legParts) { if(gearFoldHost(p) == p) { return true; } }
    return false;
}

bool Vehicle::gearBearing() const {
    if(gearStowed) { return false; }
    /* strutComp is -1 until the ground law first runs on a part (part.h), 0 while a
       strut holds no load, and the compression it found when it does. */
    for(const Part *p : gearParts) { if(p->strutComp > 0.0) { return true; } }
    for(const Part *p : legParts) { if(p->strutComp > 0.0) { return true; } }
    return false;
}

/* The one door on the latch (events.cpp's G, the save loader, a hull that splits).
 * Both caches that keyed on "which parts are there" have to learn that the answer
 * changed even though the parts did not. */
void Vehicle::setGearStowed(bool stowed) {
    if(gearStowed == stowed) { return; }
    gearStowed = stowed;
    /* The silhouette chart is fingerprinted to the parts, their mounts and their
       drag anchors (#463) -- all unchanged here -- so refreshAeroGeom would answer
       with a bill for wheels that are no longer in the airflow. Bump the generation;
       the next substep that needs a direction refills it. */
    aeroSil.invalidate();
    /* The compound holds the shapes and the folded masses, so it is the change.
       rebuildCompound re-keys the geometry cache and re-checks its own invariants,
       and it is the same call staging and docking pay -- once per press, not per
       substep. A hull that was never built (a save still being assembled) takes the
       flag now and gets its compound from finalize(). */
    if(hull != nullptr) { rebuildCompound(); }
}

/* #556: which panels are one wing. The law is drag.h::classifyLiftingSystems; this
   is the Part/PartDef plumbing, and it runs on a geometry rebuild (the same
   fingerprint the silhouette cache rides) rather than per substep. A part with
   neither a lift nor a control area is hull, not a surface, and never groups --
   isAeroSurface is the one predicate for that, as it is for the drag split (#455).

   The pane's area is the planform the part declares: lift_area if it lifts, else
   control_area. A part that declares both contributes its lift_area, because that
   is the planform the plate IS; the control_area is a fraction of it by convention
   (#478). Its span is the mesh's wider across-axis extent (meshSpanHalf, #457) and
   its chord the along-axis one (#559's edge), both read where the part is bolted:
   localRot[meshSpanAxis()] and localRot[2] are the part-frame axes carried into
   ship frame by the mount. */
void Vehicle::groupLiftingSystems() {
    std::vector<LiftingPane> panes;
    std::vector<Part *> owners;
    std::vector<LiftingBridge> bridges;
    for(Part *p : parts) {
        if(p->def == nullptr) { continue; }
        const PartDef *d = p->def;
        p->aeroSystem = -1;
        if(!isAeroSurface(d->lift_area, d->control_area)) {
            /* A BODY part (hull, tank, stack, engine): its width across the airframe
               is where a wing can continue through structure this model does not
               lift. The shipped jets mount their wings on the hull's sides with their
               roots 2 m apart -- one wing, carried by the fuselage -- and this is how
               the grouping learns it without a new authored number. Project the mesh
               box's two across-axes onto the lateral axis. */
            double hx, hy;
            d->meshHalfSpan(hx, hy);
            const double half = std::fabs(p->localRot[0].x) * hx
                              + std::fabs(p->localRot[1].x) * hy;
            if(half > 0.0) {
                bridges.push_back({ p->localPos.x - half, p->localPos.x + half });
            }
            continue;
        }
        const double area = (d->lift_area > 0.0) ? d->lift_area : d->control_area;
        if(!(area > 0.0)) { continue; }
        LiftingPane pane;
        pane.spanAxis = p->localRot[d->meshSpanAxis()];
        pane.chordAxis = p->localRot[2];
        pane.mount = p->localPos;
        pane.spanHalf = d->meshSpanHalf();
        pane.chordHalf = d->meshHalfLength();
        pane.area = area;
        panes.push_back(pane);
        owners.push_back(p);
    }
    /* The airframe's own axes, in ship frame: X across, Z fore/aft. A wing groups
       with another wing when their spans run along X; the vertical fins in this
       catalogue answer to neither test and stay single-panel systems. */
    const std::vector<int> ids = classifyLiftingSystems(
        panes, bridges, glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(0.0, 0.0, 1.0),
        aeroSystems);
    if(std::getenv("OSPAEROSYS")) {
        for(size_t i = 0; i < panes.size(); i++) {
            const LiftingPane &q = panes[i];
            printf("[liftsys] pane %zu: mount (%6.2f %6.2f %6.2f) spanAxis (%5.2f %5.2f %5.2f)"
                   " chordAxis (%5.2f %5.2f %5.2f) h=(%5.2f %5.2f) area %5.2f -> sys %d\n",
                   i, q.mount.x, q.mount.y, q.mount.z,
                   q.spanAxis.x, q.spanAxis.y, q.spanAxis.z,
                   q.chordAxis.x, q.chordAxis.y, q.chordAxis.z,
                   q.spanHalf, q.chordHalf, q.area, ids[i]);
        }
    }
    assert(ids.size() == owners.size());
    for(size_t i = 0; i < owners.size(); i++) {
        owners[i]->aeroSystem = ids[i];
        aeroSystems[(size_t)ids[i]].liftArea += owners[i]->def->lift_area;
    }
    aeroSysLiftOverQ.assign(aeroSystems.size(), 0.0);
    aeroSysCdi.assign(aeroSystems.size(), 0.0);
    if(std::getenv("OSPAEROSYS")) {
        printf("[liftsys] %s: %zu system(s) from %zu pane(s)\n", displayName().c_str(),
               aeroSystems.size(), panes.size());
        for(size_t s = 0; s < aeroSystems.size(); s++) {
            const LiftingSystem &g = aeroSystems[s];
            const double ar = (g.area > 0.0) ? g.span * g.span / g.area : 0.0;
            printf("[liftsys]   span %6.2f m  area %6.2f m2  AR %5.2f  n=%d\n",
                   g.span, g.area, ar, g.members);
        }
    }
}

/* #556: the price of the lift held in aeroLiftSamples, billed per SYSTEM.

   CL_sys = sum(|L_i| / q_i) / sum(S_i): the area-equivalent lift each member made,
   over the wing's whole planform. Each part's own q, because a rotating airframe
   gives its two tips different dynamic pressures (#483). Then

       CDi = CL_sys^2 / (pi e AR_sys),   AR_sys = span_sys^2 / S_sys

   once for the wing, and each surface pays drag_cd * q_i * S_i * CDi along the flow
   IT feels, at its own mount -- so the total is exactly q S CDi when the qs agree,
   the moment story #455 established is untouched, and a two-panel wing stops paying
   twice for one vortex sheet. A sample whose system is unknown (a part that never
   grouped: no mesh, no area) is skipped rather than billed at AR 0. */
void Vehicle::applyInducedDrag(Body *forceHull, double dragCd, glm::dvec3 &ftotal,
                               glm::dvec3 &moment, bool record) {
    if(aeroLiftSamples.empty()) { return; }
    if(aeroSysLiftOverQ.size() != aeroSystems.size()
       || aeroSysCdi.size() != aeroSystems.size()) {
        aeroSysLiftOverQ.assign(aeroSystems.size(), 0.0);
        aeroSysCdi.assign(aeroSystems.size(), 0.0);
    }
    std::fill(aeroSysLiftOverQ.begin(), aeroSysLiftOverQ.end(), 0.0);
    std::fill(aeroSysCdi.begin(), aeroSysCdi.end(), 0.0);
    for(const AeroLiftSample &s : aeroLiftSamples) {
        if(s.system < 0 || (size_t)s.system >= aeroSystems.size()) { continue; }
        if(s.q > 0.0) { aeroSysLiftOverQ[(size_t)s.system] += s.lift / s.q; }
    }
    for(size_t i = 0; i < aeroSystems.size(); i++) {
        const LiftingSystem &sys = aeroSystems[i];
        if(!(sys.area > 0.0) || !(sys.span > 0.0)) { continue; }
        aeroSysCdi[i] = inducedCd(aeroSysLiftOverQ[i] / sys.area, sys.span,
                                  sys.area, sys.oswald);
    }
    for(const AeroLiftSample &s : aeroLiftSamples) {
        if(s.system < 0 || (size_t)s.system >= aeroSystems.size()) { continue; }
        const double cdi = aeroSysCdi[(size_t)s.system];
        /* Negated test on purpose: a NaN cdi must not reach the force. */
        if(!(cdi > 0.0)) { continue; }
        const double vp = std::sqrt(glm::dot(s.vp, s.vp));
        if(!(vp > 0.0)) { continue; }
        const glm::dvec3 find = -(s.vp / vp) * (dragCd * s.q * s.area * cdi);
        ApplyForce(forceHull, s.r, find);
        ftotal += find;
        moment += glm::cross(s.r, find);
        lastInducedCdA += dragCd * s.area * cdi;
        /* #730: induced drag is not a ship-wide tax -- it lands at this surface's mount,
           on this surface's q, anti-parallel to this surface's own flow, so it takes
           dragCd x q x area x cdi x vp watts OFF the surface that made the lift. Leaving
           it out would make the per-surface figure quietly wrong exactly where a glider
           lives: it scales with CL^2, so near stall it dwarfs the form term (measured on
           the shipped skiff in cruise: Induced= 0.101 m2 against Profile= 0.454 m2). */
        if(s.part != nullptr) {
            s.part->aeroDragWatts += (float)(dragCd * s.q * s.area * cdi * vp);
        }
        if(record) {
            lastForceVecs.push_back({ s.r, find, kForceInduced, 0.0f, false,
                                      (s.part != nullptr) ? s.part->def->name.c_str()
                                                          : nullptr });
        }
    }
}

/* The containment tree under one attached part, depth-first. effectiveMass and
   ~Part recurse without limit, so the checks must too: a violation two levels
   down -- a kerbal-typed part parked in a suit's pocket, which is what a
   hand-edited save produces -- is as fatal as one at the top. `depth` exists
   only to turn a wired cycle into a refusal instead of a stack overflow; real
   trees nest a crate inside a pod, not sixteen deep. */
bool Vehicle::checkContainmentTree(Part *p, int depth) const {
    if(depth > 16) {
        printf("[part] '%s': part uid %llu is contained %d deep -- deeper than "
               "the walk allows (a cycle, or a hand-edited tree)\n", displayName().c_str(),
               (unsigned long long)p->uid, depth);
        return false;
    }
    /* A capsule cannot hold more occupants than it has seats. Both the live
       board and the loader refuse it, so a count over the ceiling means
       something wired a seat behind their backs -- and effectiveMass would
       happily carry the extra person. */
    if(p->isCapsule() && p->seatCount() > p->def->crew_capacity) {
        printf("[part] '%s': part uid %llu holds %d seat occupant(s) but has "
               "only %d seat(s)\n", displayName().c_str(), (unsigned long long)p->uid,
               p->seatCount(), p->def->crew_capacity);
        return false;
    }
    /* Seats: a person in a capsule, owned through `seats`. Not cargo. */
    for(Part *suit : p->seats) {
        if(suit == nullptr) { continue; }
        if(suit->container != p) {
            printf("[part] '%s': seats holds part uid %llu, but "
                   "its container points elsewhere\n", displayName().c_str(),
                   (unsigned long long)suit->uid);
            return false;
        }
        if(suit->def == nullptr || suit->def->type != "kerbal") {
            printf("[part] '%s': part uid %llu sits in a seat, but is "
                   "not a kerbal\n", displayName().c_str(),
                   (unsigned long long)suit->uid);
            return false;
        }
        if(!p->isCapsule()) {
            printf("[part] '%s': part uid %llu is a seat occupant, but "
                   "this part is not a capsule\n", displayName().c_str(),
                   (unsigned long long)suit->uid);
            return false;
        }
        // A suit's pockets are part of the tree like any other container's.
        if(!checkContainmentTree(suit, depth + 1)) { return false; }
    }
    /* Inventory: owned cargo. `contents` IS the ownership list. */
    for(Part *c : p->contents) {
        if(c->container != p) {
            printf("[part] '%s': contents lists part uid %llu, but its "
                   "container points elsewhere\n", displayName().c_str(),
                   (unsigned long long)c->uid);
            return false;
        }
        if(c->isContainedPerson()) {
            printf("[part] '%s': part uid %llu is a kerbal in inventory; "
                   "a person is not cargo\n", displayName().c_str(),
                   (unsigned long long)c->uid);
            return false;
        }
        if(p->def == nullptr || p->def->inventory_capacity <= 0) {
            printf("[part] '%s': part uid %llu is an inventory "
                   "item, but this part is not a container\n",
                   displayName().c_str(), (unsigned long long)c->uid);
            return false;
        }
        if(!checkContainmentTree(c, depth + 1)) { return false; }
    }
    return true;
}

bool Vehicle::checkPartInvariants() const {
    /* Every failure path flushes. The callers assert on the result and stdout is
       BLOCK-buffered when redirected, so the [part] line that explains the abort
       otherwise dies in the buffer along with the process. */
    for(Part *p : parts) {
        if(p->owner != this) {
            printf("[part] '%s': part '%s' (uid %llu) is attached to the wrong "
                   "vehicle\n", displayName().c_str(), p->id.c_str(),
                   (unsigned long long)p->uid);
            fflush(stdout);
            return false;
        }
        if(p->container != nullptr) {
            /* Nothing in a parts list is held by another part. A seat occupant
               lives in the CAPSULE's `seats` and is not part of any vehicle; an
               inventory item is never in a parts list either. A suit Part that
               is both in a parts list and held would be deleted twice. */
            printf("[part] '%s': part '%s' (uid %llu) is attached to this "
                   "vehicle AND contained by part uid %llu\n", displayName().c_str(),
                   p->id.c_str(), (unsigned long long)p->uid,
                   (unsigned long long)p->container->uid);
            fflush(stdout);
            return false;
        }
        if(!checkContainmentTree(p, 0)) { fflush(stdout); return false; }
    }
    return true;
}

glm::dvec3 Vehicle::compoundCom() const {
    /* The COM of the body Bullet accelerates, which since #1305 is not quite the
       COM of the parts as authored: a stowed gear's mass sits on its fold host, not
       at its own mount. refreshCompound compares THIS against the body's principal
       origin, so both sides have to speak the folded model or the gate mis-reads a
       burn as a geometry change and pays a full rebuild. */
    double total = 0.0;
    glm::dvec3 com(0.0);
    for(Part *p : parts) {
        // effectiveMass, as in rebuildCompound
        const double m = p->effectiveMass();
        total += m;
        com += m * compoundHost(p)->localPos;
    }
    return (total > 0.0) ? com / total : com;
}

glm::dvec3 Vehicle::comOffset() const {
    if(hull == nullptr || parts.empty()) { return glm::dvec3(0.0); }
    glm::dvec3 sPos; glm::dmat3 sRot;
    frameS(sPos, sRot);
    return sPos + sRot * compoundCom() - comPos();
}

void Vehicle::refreshCompound() {
    if(hull == nullptr) { rebuildCompound(); return; }
    glm::dvec3 pOrigin; glm::dmat3 pBasis;
    fromBt(principal, pOrigin, pBasis);
    const double total = getMass();
    if(glm::length(compoundCom() - pOrigin) <= kComRebuildTol
       && std::fabs(total - hull->mass) <= kMassRebuildFrac * hull->mass) {
        return;
    }
    /* A burn is what usually trips that gate, and burning changes only the
       masses: while the parts still fingerprint as the geometry the compound
       and `geomS` were built from, update the SAME body in place. Staging,
       docking and part damage change the fingerprint and pay the full rebuild;
       so does anything that leaves the mirrors inconsistent. */
    if(!(aeroGeomValid && aeroGeomFingerprint(parts) == aeroGeomKey)
       || !refreshMassProps()) {
        rebuildCompound();
    }
}

void Vehicle::checkCompoundInvariants() const {
    btCompoundShape *cs = compoundShape();
    if(cs == nullptr) { return; }

    /* What each CHILD weighs, folded exactly as rebuildCompound folds it (#1305).
       Recomputed here rather than read back from geomMasses: the point of this
       function is that an independent recomposition of the assembly lands on what
       Bullet answers, and the mass bookkeeping is part of what could go wrong.
       Independent only up to the fold RULE: this walks the same compoundHost() that
       built compoundParts, so it can catch mass lost, doubled or left on a stowed
       child -- it cannot catch mass folded onto the WRONG host, because both sides
       agree on the host by construction. tests/test_inertia.cpp's hand-written
       per-host figures are what pin the host choice. */
    std::vector<double> entryMass(compoundParts.size(), 0.0);
    double total = 0.0, extent = 0.0;
    for(Part *p : parts) {
        Part *host = compoundHost(p);
        const size_t slot = (size_t)(std::find(compoundParts.begin(),
                                               compoundParts.end(), host)
                                     - compoundParts.begin());
        if(slot >= compoundParts.size()) {
            printf("[compound] '%s': a part's mass has no entry to ride on\n",
                   displayName().c_str());
            fflush(stdout);
            assert(false && "every part's mass needs a compound entry");
            continue;
        }
        entryMass[slot] += p->effectiveMass();
        total += p->effectiveMass();
        extent = std::max(extent, glm::length(p->localPos));
    }
    if(total <= 0.0) { return; }

    glm::dvec3 com(0.0);
    for(size_t i = 0; i < compoundParts.size(); i++) {
        com += entryMass[i] * compoundParts[i]->localPos;
    }
    com /= total;

    /* The analytic tensor about the authored COM, in S axes, ONE CHILD AT A TIME.
       The shape's inertia is scaled from body mass up to what that child weighs
       (linear for a fixed shape), as is the parallel-axis term -- and a stowed
       gear's kilograms land inside its host's child, which is exactly how Bullet
       weighs them: btCompoundShape.cpp:226 calls
       childShape->calculateLocalInertia(masses[k]), so the host's hull carries
       them, not as a detached point mass. A part that left the compound brings no
       shape of its own at all. */
    glm::dmat3 want(0.0);
    for(size_t i = 0; i < compoundParts.size(); i++) {
        const Part *p = compoundParts[i];
        const double m = entryMass[i];
        const double bm = p->body->mass;
        const double scale = (bm > 0.0) ? m / bm : 0.0;
        const glm::dvec3 il = getInertiaDiag(p->body);
        const glm::dmat3 d(il.x * scale, 0.0, 0.0,
                           0.0, il.y * scale, 0.0,
                           0.0, 0.0, il.z * scale);
        want += p->localRot * d * glm::transpose(p->localRot);
        const glm::dvec3 o = p->localPos - com;
        want += m
              * (glm::dot(o, o) * glm::dmat3(1.0) - glm::outerProduct(o, o));
    }

    /* Bullet's, rotated out of the principal frame back into S */
    glm::dvec3 pOrigin; glm::dmat3 pBasis;
    fromBt(principal, pOrigin, pBasis);
    const btVector3 &bi = hull->btBody->getLocalInertia();
    const glm::dmat3 diag(bi.getX(), 0.0, 0.0,
                          0.0, bi.getY(), 0.0,
                          0.0, 0.0, bi.getZ());
    const glm::dmat3 got = pBasis * diag * glm::transpose(pBasis);

    /* iTol cannot be tighter than btMatrix3x3::diagonalize's Jacobi stop:
       every off-diagonal under 1e-5 x the diagonal trace. */
    double trace = 0.0;
    for(int c = 0; c < 3; c++) { trace += std::fabs(want[c][c]); }
    const double iTol = 1e-5 * std::max(1.0, trace);
    double iErr = 0.0;
    for(int c = 0; c < 3; c++) {
        for(int r = 0; r < 3; r++) {
            iErr = std::max(iErr, std::fabs(got[c][r] - want[c][r]));
        }
    }
    const double comErr = glm::length(pOrigin - com);
    const double comTol = 1e-9 * std::max(1.0, glm::length(com));

    double childPosErr = 0.0, childRotErr = 0.0;
    if((size_t)cs->getNumChildShapes() != compoundParts.size()) {
        childPosErr = 1e30;   // the mapping is broken; report it as such
    } else {
        for(size_t i = 0; i < compoundParts.size(); i++) {
            const Part *p = compoundParts[i];
            glm::dvec3 cp; glm::dmat3 cr;
            fromBt(principal * cs->getChildTransform((int)i), cp, cr);
            childPosErr = std::max(childPosErr, glm::length(cp - p->localPos));
            for(int c = 0; c < 3; c++) {
                for(int r = 0; r < 3; r++) {
                    childRotErr = std::max(childRotErr,
                        std::fabs(cr[c][r] - p->localRot[c][r]));
                }
            }
        }
    }
    const double childTol = 1e-9 * std::max(1.0, extent);

    if(iErr > iTol || comErr > comTol
       || childPosErr > childTol || childRotErr > 1e-12) {
        printf("[compound] '%s': does NOT reproduce the part assembly "
               "(com err %.4g m, tol %.4g; inertia err %.4g kg m^2, tol "
               "%.4g; child pos err %.4g m, tol %.4g; child rot err "
               "%.4g)\n",
               displayName().c_str(), comErr, comTol, iErr, iTol,
               childPosErr, childTol, childRotErr);
        fflush(stdout);
        assert(false && "compound must reproduce the part assembly");
    }

    checkHullMirrorInvariants();
}

/* The two cheap halves of the compound invariants: the S-frame geometry mirror
   and the world inverse inertia. Both are O(parts) with no analytic recompute,
   so refreshMassProps() can afford them -- and must run them, because a mass
   refresh is the hot path now and checkCompoundInvariants() only runs at a
   full rebuild. */
void Vehicle::checkHullMirrorInvariants() const {
    if(hull == nullptr || hull->btBody == nullptr) { return; }

    /* `geomS` is the mirror refreshMassProps() re-solves against, so it must
       hold the same shapes at the same authored poses, in parts order -- the
       parts that keep a shape, that is: a stowed gear left both the live compound
       and this mirror together (#1305), so the yardstick is compoundParts. It is
       only rebuilt at a full rebuild, so this is the tripwire for a part whose
       shape or mount moved while the fingerprint still said otherwise: today
       every runtime writer of localPos/localRot (setRoot, attach*, absorbShip,
       extractSubtreeAsShip) ends in rebuildCompound(), so if that pairing ever
       slips, the mass path is the first place it would bite. */
    if(geomS == nullptr || geomS->getNumChildShapes() != (int)compoundParts.size()) {
        printf("[compound] '%s': the S-frame geometry mirror holds %d children "
               "for %zu shape-bearing parts\n", displayName().c_str(),
               geomS ? geomS->getNumChildShapes() : -1, compoundParts.size());
        fflush(stdout);
        assert(false && "the S-frame geometry mirror must mirror the parts");
    } else {
        for(size_t i = 0; i < compoundParts.size(); i++) {
            glm::dvec3 cp; glm::dmat3 cr;
            fromBt(geomS->getChildTransform((int)i), cp, cr);
            const Part *p = compoundParts[i];
            assert(geomS->getChildShape((int)i) == p->body->shape
                   && "the S-frame mirror points at another part's shape");
            assert(glm::length(cp - p->localPos) < 1e-12
                   && "the S-frame mirror lags a part's mount");
            // Both sides are glm (fromBt inverts toBt), so the authored pose is
            // the yardstick -- no Bullet round trip in the comparison.
            for(int c = 0; c < 3; c++) {
                for(int r = 0; r < 3; r++) {
                    assert(std::fabs(cr[c][r] - p->localRot[c][r]) < 1e-12
                           && "the S-frame mirror lags a part's orientation");
                }
            }
            /* A mount must be a ROTATION, not a reflection and not a scale. The aero
               law asks a mount which way its surface pushes (drag.h::controlRigLever
               reads mount[1]) and partAero measures alpha against its columns, all of
               which assume det +1 with unit columns: a reflected mount inverts a
               control surface's rigging silently, and a mount whose quaternion drifted
               off unit length (glm's mat3_cast does not normalize) skews the angle it
               reports. sRot itself comes from Bullet and is not checked here. Every
               writer of localRot builds from quaternions, so this is a tripwire on the
               assumption rather than a fix for a known bad path. */
            const double det = glm::dot(p->localRot[0],
                                        glm::cross(p->localRot[1], p->localRot[2]));
            assert(std::fabs(det - 1.0) < 1e-9 && "a part mount must be a rotation");
        }
    }

    /* The tensor Bullet actually answers torque with has to be the local
       diagonal rotated into the body's ACTUAL pose -- setWorldTransform() does
       not refresh it, so a rebuild or a mass refresh that forgets
       updateInertiaTensor() leaves the principal axes read as world axes (#438). */
    glm::dvec3 wPos; glm::dmat3 wRot;
    fromBt(hull->btBody->getWorldTransform(), wPos, wRot);
    const btVector3 li = hull->btBody->getLocalInertia();
    if(li.getX() > 0.0 && li.getY() > 0.0 && li.getZ() > 0.0) {
        const glm::dmat3 localInv(1.0 / li.getX(), 0.0, 0.0,
                                  0.0, 1.0 / li.getY(), 0.0,
                                  0.0, 0.0, 1.0 / li.getZ());
        const glm::dmat3 wantInv = wRot * localInv * glm::transpose(wRot);
        const btMatrix3x3 &gotInv = hull->btBody->getInvInertiaTensorWorld();
        double wInvErr = 0.0;
        double wInvScale = 0.0;
        for(int c = 0; c < 3; c++) {
            for(int r = 0; r < 3; r++) {
                wInvErr = std::max(wInvErr, std::fabs(gotInv[r][c] - wantInv[r][c]));
                wInvScale = std::max(wInvScale, std::fabs(wantInv[r][c]));
            }
        }
        /* Relative to the tensor's own magnitude, and scaled by btScalar's
           precision: btcommon.h forces double, but a float build would fail a
           fixed 1e-12 for arithmetic alone. */
        const double tol = 100.0 * std::numeric_limits<btScalar>::epsilon() * wInvScale;
        if(wInvErr > tol) {
            printf("[compound] '%s': the world inverse inertia is stale (max err "
                   "%.4g, scale %.4g) -- the pose was set without refreshing it\n",
                   displayName().c_str(), wInvErr, wInvScale);
            fflush(stdout);
            assert(false && "the world inverse inertia must follow the body pose");
        }
    }
}

Part * Vehicle::rootPart() const {
    for(size_t i = 0; i < parts.size(); i++) {
        if(parts[i]->parent == nullptr) { return parts[i]; }
    }
    return parts.empty() ? nullptr : parts[0];
}

bool Vehicle::hasChildBelow(const Part *p) const {
    /* childBelow (shipdef.h): the shared flight/VAB test -- the child is on p's
       exhaust face (in p's own frame) and axial. */
    for(Part *c : parts) {
        if(c->parent != p) { continue; }
        if(childBelow(p->def->radius, p->localPos, p->localRot,
                      c->localPos)) { return true; }
    }
    return false;
}

void Vehicle::partWorldPose(const Part *p, glm::dvec3 &pos, glm::dmat3 &rot) const {
    assert(p != nullptr);   // every part* the accessors take comes from `parts`
    glm::dvec3 sPos; glm::dmat3 sRot;
    frameS(sPos, sRot);
    pos = sPos + sRot * p->localPos;
    rot = sRot * p->localRot;
}

void Vehicle::partPoseRelCom(const Part *p, glm::dvec3 &pos, glm::dmat3 &rot) const {
    // principal's origin IS the COM in S, so the COM-relative pose is sRot * (localPos - pOrigin).
    glm::dvec3 pOrigin; glm::dmat3 pBasis;
    fromBt(principal, pOrigin, pBasis);
    glm::dvec3 bodyPos; glm::dmat3 bodyRot;
    fromBt(hull->btBody->getCenterOfMassTransform(), bodyPos, bodyRot);
    const glm::dmat3 sRot = bodyRot * glm::transpose(pBasis);
    pos = sRot * (p->localPos - pOrigin);
    rot = sRot * p->localRot;
}

glm::dvec3 Vehicle::partPos(const Part *p) const {
    glm::dvec3 pos; glm::dmat3 rot;
    partWorldPose(p, pos, rot);
    return pos;
}

glm::dmat3 Vehicle::partRot(const Part *p) const {
    glm::dvec3 pos; glm::dmat3 rot;
    partWorldPose(p, pos, rot);
    return rot;
}

glm::dvec3 Vehicle::partAxis(const Part *p, int n) const { return partRot(p)[n]; }

glm::dvec3 Vehicle::partThrustDir(const Part *p) const {
    // Zero gimbal (every part without TVC, and every TVC part at rest) is
    // EXACTLY the authored axis: gimbalDir early-returns partRot[2].
    return gimbalDir(partRot(p), p->gimbal[0], p->gimbal[1]);
}

glm::dvec3 Vehicle::partVel(const Part *p) const {
    return GetVelocity(hull)
         + glm::cross(GetAngVelocity(hull), partPos(p) - comPos());
}

/* The compound is one rigid body: there is no per-part rate (see vehicle.h), which is
   also why the attitude laws ask for the hull's rate directly. */
glm::dvec3 Vehicle::hullAngVel() const { return GetAngVelocity(hull); }

void Vehicle::compoundCheck(double time) {
    rebuildCompound();
    if(hull == nullptr) { return; }
    const glm::dvec3 com = comPos();
    const btVector3 &I = hull->btBody->getLocalInertia();
    printf("[compound] t=%.2fs ship=%s parts=%zu mass=%.1f kg "
           "com=[%.1f %.1f %.1f] |v|=%.3f m/s |w|=%.5f rad/s "
           "I=[%.4g %.4g %.4g] kg m^2\n",
           time, displayName().c_str(), parts.size(), hull->mass,
           com.x, com.y, com.z,
           glm::length(GetVelocity(hull)),
           glm::length(GetAngVelocity(hull)),
           I.getX(), I.getY(), I.getZ());
    fflush(stdout);
}

void Vehicle::restoreSlewRequest(SlewMode m) {
    /* The one place the latched mode arrives without going through Command()'s
       toggle rule, so it is also the one place a value can come from outside the sim
       at all. An out-of-range mode passes tick.cpp's "is anything latched" test and
       then has no target in slewTargetDir(): the ship drops out of warp and cannot be
       turned. Nothing latched is the recoverable reading of a corrupt field. */
    if(!slewModeOk((int)m)) {
        printf("[load] '%s': autopilot mode %d is not a mode, nothing latched\n",
               displayName().c_str(), (int)m);
        m = SlewNone;
    }
    slewRequest = m;
}

void Vehicle::setRoot(Part *part) {
    part->parent   = nullptr;
    part->localPos = glm::dvec3(0.0);
    part->localRot = glm::dmat3(1.0);
    part->owner    = this;   // containment edge (part.h): parts list is the ownership list
    parts.push_back(part);
}

void Vehicle::attach(Part *part, size_t parentIdx, const glm::dvec3 &localPos, const glm::dmat3 &localRot) {
    /* Every caller derives this index from `parts` (the save loader resolves a uid
       through a map it asserts first; attachMode/attachSurface check below, before
       their own read). An out-of-range index here silently adopts the wrong parent. */
    assert(parentIdx < parts.size());
    part->parent   = parts[parentIdx];
    part->localPos = localPos;
    part->localRot = localRot;
    part->owner    = this;   // containment edge (part.h): parts list is the ownership list
    parts.push_back(part);
}

void Vehicle::attachMode(Part *part, size_t parentIdx, AttachMode mode,
                         double angleDeg, double offset) {
    assert(parentIdx < parts.size());   // read before attach() gets there (see attach)
    const Part *pp = parts[parentIdx];
    // attachPose is relative, so feeding it the parent's ship-local pose
    // returns the child's ship-local pose directly.
    const AttachPose ap = attachPose(pp->localPos, pp->localRot, *pp->def,
                                     *part->def, mode, angleDeg, offset);
    attach(part, parentIdx, ap.childPos, ap.childRot);
}

void Vehicle::attachDown(Part *part) {
    attachMode(part, parts.size() - 1, AttachMode::Down);
}

void Vehicle::attachSurface(Part *part, size_t parentIdx,
                            const glm::dvec3 &point, const glm::dvec3 &normal,
                            double rollDeg, double offset) {
    assert(parentIdx < parts.size());   // read before attach() gets there (see attach)
    const Part *pp = parts[parentIdx];
    const Node *cn = part->def->findSurfaceNode();
    if(cn == nullptr) {
        throw std::runtime_error(std::string("attachSurface: part '") + part->def->name
                                 + "' has no surface node");
    }
    // ::attachSurface is the free solver in shipdef.cpp (qualify so this
    // isn't a recursive call).
    const AttachPose ap = ::attachSurface(pp->localPos, pp->localRot, point,
                                          normal, *cn, rollDeg, offset);
    attach(part, parentIdx, ap.childPos, ap.childRot);
}

void Vehicle::init() {
    if(parts.empty()) { return; }
    /* Seed each tank's resources at construction only -- extractSubtreeAsShip() must
       NOT re-seed a stage that has been burning. */
    for(size_t i = 0; i < parts.size(); i++) {
        parts[i]->fillTanks();
    }
    finalize();
}

void Vehicle::finalize() {
    if(parts.empty()) {
        /* An empty hull has an empty fuel cache (#984). The rest of this function reads
           parts[0], so it does still return early -- but the cache goes through the same
           builder rather than a hand-written clear, so an empty hull's cache has the exact
           shape buildFuelGroups() gives one (memberStart_ = {0}, nothing indexed, no layer
           slots). Left alone, its indices point into a `parts` list that is empty now, and
           groupSlice() would walk them as if they were members. */
        buildFuelGroups();
        return;
    }
    if(controller == nullptr) { controller = parts[0]; }
    /* totalStages_ = highest stage, minStage_ = lowest; activeStage_ starts at the
       HIGHEST, so stage 1 fires last. Both ends seed from parts[0] and the scan covers
       every part: seeding the high end at 1 (#519) skipped the ROOT part's own label --
       the one part every ship has -- so a ship whose root carries the top label never
       had that label counted. The part staged itself live from the first frame
       (producedThrust only skips `stage < as`, and the counter only falls), its decoupler and
       chute never fired (both test `stage == stage`), the HUD's `Stage: x / y` under-read
       the part popup's own number, and minStage_ could end up above activeStage_. No
       clamp to 1 is needed: every writer either BOUNDS the number (the ship loader,
       the save's refuseSavedStage, the VAB's stage box) or leaves the default 1
       (Part::stage's default, and the EVA suit mints copy the part they came from).
       Cited by symbol, not line: this function moves and the numbers drift. Where the
       shape does NOT come from is the stage box -- it is not drawn for the root part at
       all (gameui's selected-part panel refuses index 0), so a root's own label arrives
       from a ship FILE that authored one, which the loader accepts, or from a save. */
    totalStages_ = parts[0]->stage;
    int lowest = parts[0]->stage;
    for(size_t i = 1; i < parts.size(); i++) {
        if(parts[i]->stage > totalStages_) { totalStages_ = parts[i]->stage; }
        if(parts[i]->stage < lowest) { lowest = parts[i]->stage; }
    }
    minStage_ = lowest;
    activeStage_ = totalStages_;
    // fuel groups: an engine draws from the tanks it's connected to
    buildFuelGroups();
    // The ship's single rigid body. Registering it is enterWorld()'s job.
    rebuildCompound();
}

void Vehicle::enterWorld() {
    if(hull != nullptr && !hullInWorld()) { AddPhysicsBody(hull); }
}

bool Vehicle::isEva() const { return false; }

void Vehicle::buildFuelGroups() {
    // The groups change, so the cached drain layers are stale -- drop them.
    drainLayers_.clear();
    drainRev_.clear();
    /* The one partition (shipdef.h, #292): index the parts so the tree can be
       handed over as parent indices, exactly like the staging snapshot and the
       VAB's loop check do. A parent outside this ship would be a torn tree --
       setRoot / attach / absorbShip keep the tree inside `parts`, and
       extractSubtreeAsShip re-roots the part it moves out (vehicle.cpp:2135), so
       neither side is left pointing across. Group numbering follows `parts`
       order in every caller. */
    std::map<Part *, size_t> index;
    for(size_t i = 0; i < parts.size(); i++) { index[parts[i]] = i; }
    std::vector<int> parent(parts.size(), -1);
    std::vector<bool> wall(parts.size(), false);
    for(size_t i = 0; i < parts.size(); i++) {
        const Part *p = parts[i];
        if(p->parent != nullptr) {
            std::map<Part *, size_t>::const_iterator it = index.find(p->parent);
            /* A parent outside this ship is a bug, not a state -- and since no
               build config defines NDEBUG, this trips in the release binary too.
               The old walk keyed by Part* and coped silently, writing fuelGroup
               onto the foreign part. */
            assert(it != index.end());
            parent[i] = (int)it->second;
        }
        wall[i] = p->isFuelBarrier();   /* a wall: stays -1 */
    }
    std::vector<int> group;
    const int nGroups = partitionFuelGroups(parent, wall, group);
    for(size_t i = 0; i < parts.size(); i++) { parts[i]->fuelGroup = group[i]; }
    /* One slot per group, every one unwalked; fuelDrainLayers() fills a slot on the
       first ask for it. Sized here rather than grown on ask so that no reference it
       handed out can be moved by a later resize, and because the renumbering is the
       only thing that changes the count (four call sites: spawn, init, decouple,
       dock -- not a per-tick cost). */
    drainLayers_.assign((size_t)nGroups, FuelLayers());
    /* The group -> tanks table the drain loops walk (#974), so they touch each tank
       once instead of every part once per reachable group. Built by the same CSR helper
       the staging preview has always used (#984, #534), which is the safety argument
       rather than a copy of it: both passes go through ONE key closure, so the count and
       the fill cannot disagree and write past the buffer -- the failure the old hand-rolled
       version sized for and then checked only afterwards -- and every group id is bounds-
       checked per part by the helper. Members come out in `parts` order within a group,
       so the drain sums land bit-for-bit where the old scan left them. The buffer is sized
       to the part count rather than the tank count: a hull's groups hold a fraction of its
       parts, and this is one int per part, re-assign()ed per renumbering, not per ask. */
    buildBuckets(nGroups, (int)parts.size(),
                 [this](int i) {
                     const Part *p = parts[(size_t)i];
                     return (p->isTank() && p->fuelGroup >= 0) ? p->fuelGroup : -1;
                 },
                 memberStart_, memberOf_);
}

const FuelLayers &Vehicle::fuelDrainLayers(Part *engine) const {
    static const FuelLayers none;    // a walled-off engine: no layers, no walk
    const int g = engine->fuelGroup;
    if(g < 0) { return none; }
    assert(g < (int)drainLayers_.size());   // every fuelGroup comes from a renumbering
    FuelLayers &slot = drainLayers_[(size_t)g];
    // Cached per group: a repeat call is an index, not a BFS (hot while thrusting).
    if(!slot.layerStart.empty()) { return slot; }
    if(drainRev_.empty()) {
        /* Reverse adjacency over fuel groups: rev[Y] = { X : X feeds Y }. Once per
           renumbering now; the std::map version rebuilt the same graph again for every
           group that was asked, which on an asparagus hull means once per engine. */
        drainRev_.assign(drainLayers_.size(), std::vector<int>());
        for(size_t k = 0; k < fuelLinks.size(); k++) {
            int a = fuelLinks[k].from->fuelGroup;
            int b = fuelLinks[k].to->fuelGroup;
            if(a < 0 || b < 0 || a == b) { continue; }
            drainRev_[(size_t)b].push_back(a);
        }
    }
    /* The same walk the staging preview runs (#965): hop table by group id, layers as
       a CSR, each layer in ascending group id -- the order the map-of-vectors used to
       give, and the order these sums accumulated in before. */
    drainLayersFor(drainRev_, g, (int)drainLayers_.size(), slot);
    return slot;
}

Vehicle::FuelDraw Vehicle::consumeResourceMass(enum ResourceType type, double amt, Part *engine) {
    const FuelLayers &layers = fuelDrainLayers(engine);
    /* A walked set always has layerStart[0] = 0 and one boundary per layer, so fewer
       than two boundaries means no layers at all: an engine walled off by a fuel
       barrier, or a hull with no groups. */
    if(layers.layerStart.size() < 2) { return {false, 0.0}; }
    const size_t nLayers = layers.layerStart.size() - 1;
    /* ONE totals pass, not two (#384). The drain-or-nothing gate and the drain loop
       below want the same per-layer sums and each used to sweep every part of every
       group in the engine's layers to get them: the gate through availableResourceMass
       (the grand total), the drain loop layer by layer. A group lands in exactly one
       layer (the BFS answers one hop distance per group), so draining layer li cannot
       move layer lj's total: measuring them all up front stays identical, same order
       and same fp sums. `avail` follows availableResourceMass' rule (every tank's
       contents, whatever the sign) because that is what the gate compared before;
       `layerTotals` follows the drain's (only positive, since a share of a negative
       tank is not a thing).

       Since #974 the tanks of a group come from memberStart_/memberOf_ rather than a
       scan of the hull, so the pass is O(tanks reachable) not O(parts x groups); the
       sums are unchanged because that table lists each group's tanks in `parts` order. */
    static thread_local std::vector<double> layerTotals;
    layerTotals.assign(nLayers, 0.0);
    double avail = 0.0;
    for(size_t li = 0; li < nLayers; li++) {
        double t = 0.0;
        for(int k = layers.layerStart[li]; k < layers.layerStart[li + 1]; k++) {
            const int grp = layers.groupOf[(size_t)k];
            int m0, m1;
            groupSlice(grp, m0, m1);
            for(int m = m0; m < m1; m++) {
                Part *p = parts[(size_t)memberOf_[(size_t)m]];
                const double have = p->resources.current[(int)type];
                avail += have;
                if(have > 0.0) { t += have; }
            }
        }
        layerTotals[li] = t;
    }
    // Drain-or-nothing: no partial burn if the layers cannot cover the request.
    if(avail < amt) { return {false, 0.0}; }
    /* Drain layer by layer (furthest first), pro-rata across the layer's tanks.
       Each layer is sized from what is still OWED (amt - drawn), not from a running
       budget advanced by what was asked: the pro-rata shares can clamp at a tank's own
       level and leave the layer a hair short, and that remainder belongs to the next
       layer rather than being dropped on the floor (#531). */
    double drawn = 0.0;
    for(size_t li = 0; li < nLayers && drawn < amt; li++) {
        const double layerTotal = layerTotals[li];
        if(layerTotal <= 0.0) { continue; }
        const double owed = amt - drawn;
        const double take = owed < layerTotal ? owed : layerTotal;
        for(int k = layers.layerStart[li]; k < layers.layerStart[li + 1]; k++) {
            const int grp = layers.groupOf[(size_t)k];
            int m0, m1;
            groupSlice(grp, m0, m1);
            for(int m = m0; m < m1; m++) {
                Part *p = parts[(size_t)memberOf_[(size_t)m]];
                const double have = p->resources.current[(int)type];
                if(have <= 0.0) { continue; }
                double share = take * have / layerTotal;
                if(share > have) { share = have; }
                p->resources.current[(int)type] = have - share;
                drawn += share;
                /* Fuel leaves resources.current; the body mass is the DRY structure. */
            }
        }
    }
    return {true, drawn};
}

double Vehicle::availableResourceMass(enum ResourceType type, Part *engine) const {
    const FuelLayers &layers = fuelDrainLayers(engine);
    double total = 0.0;
    /* Every reachable group once, in layer order: groupOf is the whole CSR, so the
       layer boundaries do not matter here -- only the order of the fp sum does, and
       that is the same furthest-first, ascending-within-a-layer, parts-order-within-a-
       group order as before (#974 swapped the hull scan for the group's tank list). */
    for(size_t li = 0; li + 1 < layers.layerStart.size(); li++) {
        for(int k = layers.layerStart[li]; k < layers.layerStart[li + 1]; k++) {
            const int grp = layers.groupOf[(size_t)k];
            int m0, m1;
            groupSlice(grp, m0, m1);
            for(int m = m0; m < m1; m++) {
                total += parts[(size_t)memberOf_[(size_t)m]]->resources.current[(int)type];
            }
        }
    }
    return total;
}

/* One sweep of the engine's layers totalling every wanted resource (#934): the same
   loop availableResourceMass runs, with the resource moved inside it. A rocket's two
   propellants used to cost two full sweeps of layers x groups x every part; #974 turned
   the inner step into the group's own tank list. */
void Vehicle::layerFuelTotals(Part *engine, const bool *want, double *out) const {
    for(int r = 0; r < (int)ResourceType::Num; r++) { out[r] = 0.0; }
    int wanted[(int)ResourceType::Num];
    int nw = 0;
    for(int r = 0; r < (int)ResourceType::Num; r++) { if(want[r]) { wanted[nw++] = r; } }
    if(nw == 0) { return; }
    const FuelLayers &layers = fuelDrainLayers(engine);
    for(size_t li = 0; li + 1 < layers.layerStart.size(); li++) {
        for(int k = layers.layerStart[li]; k < layers.layerStart[li + 1]; k++) {
            const int grp = layers.groupOf[(size_t)k];
            int m0, m1;
            groupSlice(grp, m0, m1);
            for(int m = m0; m < m1; m++) {
                const Part *p = parts[(size_t)memberOf_[(size_t)m]];
                for(int i = 0; i < nw; i++) {
                    out[wanted[i]] += p->resources.current[wanted[i]];
                }
            }
        }
    }
}

double Vehicle::burnShare(double available, double desired) {
    /* Fail CLOSED on a non-number availability: the (x < 1.0) shape below would answer
       "fully covered" to a NaN share, and a NaN in resources.current is a bug elsewhere
       that this should not launder into a burn. */
    if(!(desired > 0.0)) { return 0.0; }
    if(!(available > 0.0)) { return 0.0; }
    const double s = available / desired;
    return (s < 1.0) ? s : 1.0;
}

// Fill burn[ResourceType::Num] with the resources the ship's engines draw.
// includeJets: also count jet fuel (jets shed mass but produce no vacuum dv).
void Vehicle::enginePropellantMask(bool *burn, bool includeJets) const {
    for(int r = 0; r < (int)ResourceType::Num; r++) { burn[r] = false; }
    for(Part *p : parts) {
        if(!p->isThruster()) { continue; }
        if(p->isJet() && !includeJets) { continue; }
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            if(p->def->propellant_rate[r] > 0.0) { burn[r] = true; }
        }
    }
}

// Current mass (kg) of the resources flagged in `burn`, summed over all parts.
double Vehicle::fuelMassMasked(const bool *burn) const {
    double fuel = 0.0;
    for(Part *p : parts) {
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            if(burn[r]) { fuel += p->resources.current[r]; }
        }
    }
    return fuel;
}

double Vehicle::getDeltaV() {
    // Rocket propellant only (jets give no vacuum dv). LIMITATION: ship-wide UNION
    // mask and `ve` from the FIRST rocket, so MIXED engine types are an estimate (#41).
    bool burn[(int)ResourceType::Num];
    enginePropellantMask(burn, /*includeJets=*/false);
    const double remaining_fuel = fuelMassMasked(burn); /* kg */
    double ve = 0;   // first ROCKET thruster's exhaust velocity
    for(Part *p : parts) { if(p->isThruster() && !p->isJet()) { ve = p->exhaustVelocity(); break; } }
    // Tsiolkovsky: dv = ve * ln(m_fueled / m_dry). One mass walk, not two (#384) --
    // the same figure on both sides of the ratio.
    const double mass = getMass();
    return ve * exhaust_scale * log(mass / (mass - remaining_fuel));
}

/* BuildShip view of a live Vehicle, for the staging model (#948): the same tree with
   the same stage labels, and ids synthesized from the part's index -- computeStaging
   resolves fuel links through ids, so any scheme that is internally consistent works.
   Poses stay empty: the burn model reads def, parent, stage and the link endpoints,
   nothing else. `order` comes back as a copy of `ship.parts`, because that is what the
   caller's cache compares index-wise, so this assumes parts are parent-before-child.
   They are: every mutation of Vehicle::parts appends or filters, a separation re-roots
   a moved subtree at its own root (an ancestor of everything it moves), and the save
   loader asserts the parent is already mapped (save.cpp). A parent that is not aboard
   becomes a root, which is what a half-fixed-up tree means; a parent that comes LATER
   still resolves -- the walk builds its own child table -- but it breaks the index
   equality this snapshot is cached by, so it is asserted rather than papered over. */
static void stageSnapshot(const Vehicle &ship, std::vector<Part *> &order,
                          BuildShip &out) {
    const size_t n = ship.parts.size();
    /* Cleared by the callee, not the caller: a stale entry surviving a separation is a
       part that no longer exists inside the snapshot, and the plan then describes a
       ship that is not aboard. Measured while writing this: 106521 kg of rows billed
       on a 35678 kg hull. */
    order.clear();
    out.parts.clear();
    out.fuelLinks.clear();
    order.reserve(n);
    out.parts.reserve(n);
    std::map<const Part *, int> where;
    for(size_t i = 0; i < n; i++) { where[ship.parts[i]] = (int)i; }
    for(size_t i = 0; i < n; i++) {
        Part *p = ship.parts[i];
        assert(p->def != nullptr);   // make_part mints one; with no def there is no mass to seed either
        BuildPart bp;
        bp.def = p->def;
        bp.id = std::to_string(i);
        bp.stage = p->stage;
        bp.parent = -1;
        if(p->parent != nullptr) {
            std::map<const Part *, int>::const_iterator it = where.find(p->parent);
            if(it != where.end()) {
                assert(it->second < (int)i);
                bp.parent = it->second;
            }
        }
        order.push_back(p);
        out.parts.push_back(bp);
    }
    out.fuelLinks.reserve(ship.fuelLinks.size());
    for(const Vehicle::FuelLink &fl : ship.fuelLinks) {
        std::map<const Part *, int>::const_iterator f = where.find(fl.from);
        std::map<const Part *, int>::const_iterator t = where.find(fl.to);
        if(f == where.end() || t == where.end()) { continue; }
        BuildShip::FuelLink bl;
        bl.def = (fl.from->def != nullptr) ? fl.from->def : fl.to->def;
        bl.id = std::to_string(out.fuelLinks.size());   // never read; only endpoints are
        bl.from = std::to_string(f->second);
        bl.to = std::to_string(t->second);
        out.fuelLinks.push_back(bl);
    }
}

const std::vector<StageRow> &Vehicle::stagedRows() {
    /* Does stagedSnap_ still describe this hull? Part identity, parent edge, stage
       label, fuel-link endpoints: one pass over pointers, no allocation. A separation,
       a dock or undock, or a fuel-link edit changes it. The in-flight part popup does
       NOT: it writes trim and chute state, and a stage label is only written when a
       part is minted or loaded. */
    bool fresh = stagedOrder_.size() == parts.size()
              && stagedLinks_.size() == fuelLinks.size();
    for(size_t i = 0; fresh && i < parts.size(); i++) {
        if(stagedOrder_[i] != parts[i] || stagedParent_[i] != parts[i]->parent
           || stagedSnap_.parts[i].stage != parts[i]->stage) { fresh = false; }
    }
    for(size_t k = 0; fresh && k < fuelLinks.size(); k++) {
        if(stagedLinks_[k].first != fuelLinks[k].from
           || stagedLinks_[k].second != fuelLinks[k].to) { fresh = false; }
    }
    if(!fresh) {
        stageSnapshot(*this, stagedOrder_, stagedSnap_);
        stagedParent_.assign(stagedOrder_.size(), nullptr);
        for(size_t i = 0; i < stagedOrder_.size(); i++) { stagedParent_[i] = stagedOrder_[i]->parent; }
        stagedLinks_.assign(fuelLinks.size(), std::make_pair((Part *)nullptr, (Part *)nullptr));
        for(size_t k = 0; k < fuelLinks.size(); k++) {
            stagedLinks_[k] = std::make_pair(fuelLinks[k].from, fuelLinks[k].to);
        }
        stagedFuel_ = -1.0;   // forces the burn below
    }

    /* Split each live part by the SAME mask computeStaging will build, so the seeded
       pair adds up to the mass the hull really carries: `fuelKg` is what the burnable
       resources hold, `dryKg` is everything else about that part -- structure, crew,
       inventory, and any resource no engine on this ship can burn. Non-burnable mass
       rides `dry` on purpose: the sim never touches it, so it leaves only when the part
       does, which is how a cargo tank's H2 reads aboard a ship with no engine that can
       take it. */
    bool burn[(int)ResourceType::Num];
    stagingPropellantMask(stagedSnap_, burn);
    stagedSeed_.fuelKg.resize(stagedOrder_.size());
    stagedSeed_.dryKg.resize(stagedOrder_.size());
    double fuelTot = 0.0, massTot = 0.0;
    for(size_t i = 0; i < stagedOrder_.size(); i++) {
        const Part *p = stagedOrder_[i];
        double f = 0.0;
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            if(burn[r] && resourceHasMass((ResourceType)r)) { f += p->resources.current[r]; }
        }
        const double em = p->effectiveMass();
        stagedSeed_.fuelKg[i] = f;
        stagedSeed_.dryKg[i] = em - f;
        fuelTot += f;
        massTot += em;
    }

    /* A burn ticks the fuel every substep, and re-running a burn simulation per frame
       is what the VAB's own cache note bills at 84us (one group) to 473us (240 groups)
       -- with Vessel Info open by default in flight. Recompute once the fuel or mass
       total has moved past this fraction of the figures the cached rows were built on,
       or once the ship's own scalars moved (g feeds the rows' TWR, exhaust_scale feeds
       thrust; neither is in the VAB's cache key by accident, and this one has no
       signature to inherit it from). The fraction is deliberately COARSER than the
       printed resolution: while a burn runs the figure lags by up to ve x 0.2%, about
       9 m/s at ve 4400 and 18 m/s at the catalog's 9000, so a pilot watching the plan
       drain sees a staircase rather than a needle. */
    constexpr double kStagedRefreshFrac = 0.002;
    const bool moved = std::fabs(fuelTot - stagedFuel_) > kStagedRefreshFrac * std::max(fuelTot, 1.0)
                    || std::fabs(massTot - stagedMass_) > kStagedRefreshFrac * std::max(massTot, 1.0)
                    || stagedG_ != m_parent->g || stagedExhaust_ != exhaust_scale;
    if(moved) {
        stagedRebuilds_++;
        stagedRows_ = computeStaging(stagedSnap_, m_parent->g, exhaust_scale, stagedSeed_);
        /* The seeded pair has to add up to the hull the model is billed on: the first
           row's ignition mass IS the ship's mass. That is the invariant the seed
           exists for, and it is the one that goes missing if a part drops out of the
           snapshot or a part's def goes away (computeStaging seeds nothing for a
           null-def part, so its mass would vanish from the rows only). */
        assert(stagedRows_.empty()
               || std::fabs(stagedRows_.front().massStart - massTot) <= 1e-6 * massTot);
        stagedFuel_ = fuelTot;
        stagedMass_ = massTot;
        stagedG_ = m_parent->g;
        stagedExhaust_ = exhaust_scale;
    }
    return stagedRows_;
}

double Vehicle::getMass() {
    // effectiveMass: the ship's mass includes what is parked in it (containment).
    double r = 0.0;
    for(Part *p : parts) {
        r += p->effectiveMass();
    }
    return r;
}

double Vehicle::feltAccel() {
    const double m = getMass();
    return m > 0.0 ? glm::length(lastThrustForce + lastAeroForce) / m : 0.0;
}

double Vehicle::wheelDemandWatts() const {
    /* What the wheels COST the hull: the rating sum behind the enable mask, commanded
       or not. powerTick's gate asks this and never wheelDrawWatts(), because the billed
       figure is that gate's own verdict -- asking it is what let the wheels re-arm the
       substep after cutting them (#642). The stick stays out of it for the same reason
       one layer down: a hull whose generator cannot pay its drums is short of power
       whether or not anyone is steering, and a verdict that moves with the stick makes
       the Power row promise authority that the next keypress refuses.
       wheels_enabled is in here because a hull that has switched its drums off has no
       unaffordable demand to brown out over (#425 D-2). isWheel() asks the torque rating,
       not the part type, so a command pod's built-in drums are billed exactly like a
       wheel block's: the bill follows the authority the hull spends rather than the
       cosmetic choice of part (#596). What the catalog charges per N m of rating -- one
       constant, WHEEL_DRAW_WATTS_PER_NM in utils/art/gen_parts.py -- and why it charges per
       housing rather than per drum (#593) is said there, not here. */
    if(not wheels_enabled) { return 0.0; }
    double w = 0.0;
    for(Part *p : parts) {
        /* powerActiveW() is the gate AND the figure in one call, and it is the same
           accessor buildPower() sums over an assembly on the VAB pad (#644), so the
           build screen prices the drums off this number rather than a second sum of
           its own. */
        w += p->powerActiveW();
    }
    return w;
}

double Vehicle::wheelDrawWatts() const {
    /* What the wheels are BILLING this substep: what they DELIVERED last time the mixer
       ran (#648), and only while a command is live and the EC gate is open. The Systems
       window's Active row and --power-log's active= column quote this, so
       the readout cannot disagree with the bill (#575) -- it used to re-derive the sum,
       and dropped the power gate while doing it.
       The figure is a substep behind by construction: actuateAttitude fills it and the
       tick bills power before control forces so the gate is current (#647), so powerTick
       pays what the previous substep delivered. At the sim's own step that is 0.1 s of
       sim -- a fifth of one row of a 0.5 s power log. */
    return actuatorsEngaged() ? wheelSpendWatts_ : 0.0;
}

void Vehicle::powerTick(double h) {
    double totalGen = 0.0, constantDraw = 0.0;
    double ecCharge = 0.0, ecCapacity = 0.0;
    for(size_t i = 0; i < parts.size(); i++) {
        Part *p = parts[i];
        totalGen += p->powerGen();
        constantDraw += p->powerDrawConstant();
        if(p->isBattery()) {
            ecCharge += p->resources.current[(int)ResourceType::EC];
            ecCapacity += p->capacityOf((int)ResourceType::EC);
        }
    }
    // No EC system -> ungated. Otherwise the wheels' bill has to be payable.
    const bool hasEC = ecSystemPresent(totalGen, constantDraw, ecCapacity);
    /* The gate pays the WHEELS, not only life support (#642). It used to read
       (gen > life support) || (charge > 0), so a capsule + rtg hull (298 W over
       100 W) steered forever once its pool was empty: drainEC() has nothing to take
       from a dry pool and the gate never noticed -- #418's other half, and the reason
       #596's pod bill changed nothing on exactly the hulls with power to spare.
       `cost` is what the drums COST, commanded or not (wheelDemandWatts): the billed
       figure is this gate's own verdict, so a gate that reads it cuts the wheels and
       then finds nothing to pay for, which re-arms them the very next substep.
       Two thresholds, not one, so the boundary is a decision rather than a shudder:
       the wheels drop once the pool cannot cover kWheelsCutS of commanding, and come
       back once it banks kWheelsRecoverS of commanding -- or is half full, the backstop
       for a store too small to ever bank a whole maneuver. Both are DURATIONS rather
       than the caller's `h` because powerTick also runs for railed hulls (#647), where
       `h` is a whole warp hop: a step-scaled threshold would be a duty cycle set by how
       finely the sim happens to step, which is the thing this latch exists to prevent.
       The latch only speaks for hulls that have an EC system at all, so it stays false
       on the ungated hulls that a later readout (#649) would otherwise have to
       explain. */
    const double cost = wheelDemandWatts();
    const bool genCovers = (totalGen > constantDraw + cost);
    if(hasEC) {
        if(wheels_brown_out_) {
            if(ecCharge * 3600.0 >= cost * kWheelsRecoverS
               || ecCharge >= 0.5 * ecCapacity) { wheels_brown_out_ = false; }
        } else if(cost > 0.0 && not genCovers
                  && ecCharge * 3600.0 <= cost * kWheelsCutS) {
            wheels_brown_out_ = true;   // not even a short burst of commanding is in the pool
        }
    }
    powered_ = hasEC ? (genCovers || (ecCharge > 0.0 && not wheels_brown_out_)) : true;
    /* The wheels draw only while actually working: gated by the verdict, by a live
       command, and by there being a control pass to work them -- a hull coasting on
       rails has none, so it pays for breathing and generation but not for drums it is
       not turning (#647). The Systems window and --power-log's
       active= column quote the same predicate (#575, and ui/601 reads it off the
       screen).
       What it pays is the DELIVERED figure, not `cost`: the last actuated substep's
       scaled package sum, which is what wheelDrawWatts() reads (#648). `cost` stays on
       the gate above and nowhere near the balance -- paying the rating is how a hull
       that asked 4 N m of a 4500 N m drum ate the pool at 2250 W. */
    const double activeDraw = wheelDrawWatts();
    /* Record the rate the bill was taken at, not just the Wh: the Systems window and
       --power-log print netPowerW() from here rather than re-adding the terms, so the
       number the pilot reads cannot drift from the number the sim paid (#659). */
    net_power_w_ = totalGen - constantDraw - activeDraw;
    const double netWh = net_power_w_ * h / 3600.0;
    if(netWh < 0.0) { drainEC(-netWh); }
    else if(netWh > 0.0) { chargeEC(netWh); }
    /* #652: the CROSSING, not the state. `ecCharge` is the pool as this call found it and
       `netWh` is the whole step's balance, which drainEC clamps at zero, so "<= 0" here
       means this substep -- or this warp hop, which is how a hull runs dry at 100000x --
       is the one that finished the pool. A hull already sitting at empty gets no notice;
       one that refills and dries again does, because the toast consumes the flag. The
       `cost > 0.0` term keeps the notice honest: what the toast has to say is that the
       drums are cut, so a hull with none (or with them switched off) has nothing to
       report. No `hasEC` term: the charge is the sum of the parts' EC resources
       (getPower), so a hull without a store reads 0 here and cannot cross anything --
       it starts empty. */
    if(cost > 0.0 && ecCharge > 0.0 && ecCharge + netWh <= 0.0) {
        ec_dry_notice_ = true;
    }
}

void Vehicle::drainEC(double wh) {
    if(wh <= 0.0) { return; }
    double total = 0.0;
    for(Part *p : parts) {
        if(p->isBattery()) { total += p->resources.current[(int)ResourceType::EC]; }
    }
    if(total <= 0.0) { return; }
    double take = (wh < total) ? wh : total;
    for(Part *p : parts) {
        if(!p->isBattery()) { continue; }
        const double have = p->resources.current[(int)ResourceType::EC];
        if(have <= 0.0) { continue; }
        double share = take * have / total;
        if(share > have) { share = have; }
        p->resources.current[(int)ResourceType::EC] = have - share;
    }
}

void Vehicle::chargeEC(double wh) {
    if(wh <= 0.0) { return; }
    double freeCap = 0.0;
    for(Part *p : parts) {
        if(p->isBattery()) {
            freeCap += p->capacityOf((int)ResourceType::EC)
                     - p->resources.current[(int)ResourceType::EC];
        }
    }
    if(freeCap <= 0.0) { return; }
    double add = (wh < freeCap) ? wh : freeCap;
    for(Part *p : parts) {
        if(!p->isBattery()) { continue; }
        const double cap = p->capacityOf((int)ResourceType::EC);
        const double have = p->resources.current[(int)ResourceType::EC];
        const double free = cap - have;
        if(free <= 0.0) { continue; }
        double share = add * free / freeCap;
        if(share > free) { share = free; }
        p->resources.current[(int)ResourceType::EC] = have + share;
    }
}

void Vehicle::getPower(double *gen, double *constDraw, double *charge, double *capacity) {
    double g = 0.0, c = 0.0, q = 0.0, cap = 0.0;
    for(Part *p : parts) {
        g += p->powerGen();
        c += p->powerDrawConstant();
        if(p->isBattery()) {
            q += p->resources.current[(int)ResourceType::EC];
            cap += p->capacityOf((int)ResourceType::EC);
        }
    }
    if(gen) { *gen = g; }
    if(constDraw) { *constDraw = c; }
    if(charge) { *charge = q; }
    if(capacity) { *capacity = cap; }
}

void Vehicle::power_log(double time) {
    double gen, constDraw, charge, capacity;
    getPower(&gen, &constDraw, &charge, &capacity);
    /* active is the term charge already moves by (powerTick's netWh), so a test can
       pin the identity instead of inferring a slope from columns that omit it (#643).
       It is wheelDrawWatts(), so it reads 0 unless the actuators are engaged: what
       this hull is BILLING, not what its drums are rated at (#599's same split). */
    const double active = wheelDrawWatts();
    printf("[powerlog] t=%.1fs ship=\"%s\" powered=%d gen=%.1fW "
           "const_draw=%.1fW charge=%.1fWh capacity=%.1fWh active=%.1fW net=%.1fW\n",
           time, displayName().c_str(), (int)powered_, gen, constDraw, charge,
           capacity, active, netPowerW());
    fflush(stdout);
}

void Vehicle::steering_log(double time) {
    /* R/P/Y in the attitude basis, from actuators.h's split so this row and the
       flight windows cannot disagree about which column is which.
       wheels/wheels_hw is the pair the Systems switch rows print: the live rating
       (a dead battery or a shut switch answers 0) beside the hardware rating (the
       enable switches ignored), which is the only way a switch can say what flipping
       it gives up. surfaces carries the same distinction (#658: a trimmed plate
       still flying the hull is what the live column hides).
       rcs/rcs_hw carries it a third time since #595, and the live column is the one
       that tells a diagnosis apart: rcs_hw says what the fitted ring could lever,
       rcs= says what it can lever NOW -- 0 with the switch shut, 0 with the tank dry,
       reduced while the translation keys are spending the same bells, and reduced
       again by the hull's own attitude dial, which att_lim= names (the priority and the
       dial are both stored in the row's limit, so they show here rather than hiding in
       the mixer).
       TVC carries it a fourth time since #768, in three spellings because the nozzles
       have one more state than the other three channels: tvc_rating is what the last
       ApplyThrust ARMED, tvc_rating_full is what the ignited stage could lever at full
       throttle with the switch as it stands (so it is the one that drops to 0 when the
       door shuts -- "_full" means throttle, not hardware), and tvc_hw is the fitting
       whatever the switch decides, which is the figure the Systems row quotes beside the
       checkbox. Without tvc_hw the log had no switch-immune TVC column at all: a reader
       comparing 129710 on the window against 0 in the log could not tell "the player
       shut the door" from "the stage went out".
       asked/spent_all are the last actuated substep's record (#599). spent_all is
       the VECTOR SUM of the four channels before it is split, so a per-axis zero
       can be two channels cancelling rather than nothing spent -- the windows print
       each channel on its own row and do not have this ambiguity; the column is
       named _all to say so. The flags carry the rest of the diagnosis: a 0/0/0 with
       wheels_on=1 and powered=1 is a hull with no drum on that line (#576), and one
       with fins_fitted=0 has no fins to blame at all. */
    const AttitudeAuthority live = attitudeAuthority();
    const AttitudeAuthority hw = attitudeAuthorityHardware();
    const glm::dmat3 ax = attitudeBasis();
    const std::array<double, 3> w = actuatorRpY(live.wheels, ax);
    const std::array<double, 3> wh = actuatorRpY(hw.wheels, ax);
    const std::array<double, 3> s = actuatorRpY(live.surfaces, ax);
    const std::array<double, 3> sh = actuatorRpY(hw.surfaces, ax);
    const AttitudeDelivery &del = attDel_;
    const std::array<double, 3> asked = torqueRpY(del.asked, ax);
    const std::array<double, 3> spent = torqueRpY(del.wheels + del.tvc + del.surfaces + del.rcs, ax);
    const std::array<double, 3> r = actuatorRpY(live.rcs, ax);
    const std::array<double, 3> rh = actuatorRpY(hw.rcs, ax);
    /* #1124: say what the hull's attitude dial ALLOWS, the way the [rcs] row prints
       lim=NN% for the keys. Only when it is off the default, so a clean line means a
       clean dial. rcs_hw= beside it stays undimmed on purpose -- that column is the
       promise, this one is the permission.
       The value is only ever printed as a percent when it IS one: std::lround(NaN) is
       UB and would hand the column something like -2147483648. Both doors refuse a bad
       dial (refuseSavedRcsAttFrac at the CLI and in the loader), so this is the belt --
       att_lim=?% says "a field is wrong here" instead of inventing a plausible one. */
    std::string attLim;
    if(rcs_attitude_frac != 1.0) {
        attLim = " att_lim="
               + ((rcs_attitude_frac >= 0.0 && rcs_attitude_frac <= 1.0)
                  ? std::to_string((int)std::lround(rcs_attitude_frac * 100.0))
                  : std::string("?"))
               + "%";
    }
    printf("[steerlog] t=%.1fs ship=\"%s\" powered=%d wheels_on=%d fins_on=%d "
           "fins_fitted=%d "
           "wheels=%.0f/%.0f/%.0f wheels_hw=%.0f/%.0f/%.0f "
           "surfaces=%.0f/%.0f/%.0f surfaces_hw=%.0f/%.0f/%.0f "
           "rcs=%.0f/%.0f/%.0f rcs_hw=%.0f/%.0f/%.0f rcs_on=%d%s "
           "tvc_on=%d tvc_fitted=%d "
           "tvc_rating=%.0f tvc_rating_full=%.0f tvc_hw=%.0f asked=%.0f/%.0f/%.0f "
           "spent_all=%.0f/%.0f/%.0f\n",
           time, displayName().c_str(), (int)powered_, (int)wheels_enabled,
           (int)surfaces_enabled, (int)hw.hasSurfaces,
           w[0], w[1], w[2], wh[0], wh[1], wh[2],
           s[0], s[1], s[2], sh[0], sh[1], sh[2],
           r[0], r[1], r[2], rh[0], rh[1], rh[2], (int)rcs_attitude_enabled,
           attLim.c_str(),
           (int)tvc_enabled, (int)hw.hasGimbals,
           live.tvcTorque, live.tvcTorqueAvailable, hw.tvcTorqueAvailable,
           asked[0], asked[1], asked[2], spent[0], spent[1], spent[2]);
    fflush(stdout);
}

int Vehicle::activeStage() { return activeStage_; }

void Vehicle::advanceStage() { if(activeStage_ > minStage_) { activeStage_--; } }

int Vehicle::stagesLeft() { return activeStage_ > minStage_ ? activeStage_ - minStage_ : 0; }

int Vehicle::deployChutes(int stage) {
    int n = 0;
    for(Part *p : parts) {
        if(p->chute != ChuteStowed || !p->isChute()) { continue; }
        if(p->stage != stage) { continue; }
        p->chute = ChuteDeployed;
        n++;
    }
    return n;
}

int Vehicle::numStages() { return totalStages_; }

double Vehicle::producedThrust() {
    /* Rated thrust at the current throttle and air state (jets via jetThrust, drag.h) --
       NOT a record of what fired. It never asks whether ApplyThrust armed a part this
       tick, so a parked hull whose lever is still at its 1.0 default reads its full burn
       here. isThrusting() (vehicle.h, #849) is the "did an engine fire" question. */
    const int as = activeStage();
    const double v_air = glm::length(airRelativeVel(get_center_of_mass()));
    DragAtmosphere atm; double alt = 0.0;
    const double rho = airProfileAtCom(atm, alt) ? airDensity(atm, alt) : 0.0;
    double t = 0;
    for(Part *p : parts) {
        if(!p->isThruster() || p->stage < as) { continue; }
        if(p->isJet()) {
            t += jetThrust(v_air, rho, atm, p->def->jet_fan_thrust,
                           p->jetFuelRate(), p->def->exhaust_velocity,
                           p->def->jet_intake_area);
        } else {
            t += p->thrust();
        }
    }
    return t * thruster_util * exhaust_scale;
}

double Vehicle::getTWR() {
    return getTWR(producedThrust(), getMass());
}

double Vehicle::getFullThrustTWR() {
    return getFullThrustTWR(availableThrust(), getMass());
}

double Vehicle::getMaxTWR() {
    return getMaxTWR(availableThrust(), getMass());
}

/* The same three ratios on figures the caller already walked for (#384). Mass,
   produced thrust and available thrust are each a pass over every part and what is
   parked inside it; a readout pass that prints Mass, Thrust and TWR takes them a line
   apart anyway, so it hands them down instead of paying three more times. */
double Vehicle::getTWR(double thrustN, double mass) {
    return thrustN / (mass * m_parent->g);
}

double Vehicle::getFullThrustTWR(double availThrustN, double mass) {
    return availThrustN / (mass * m_parent->g);
}

double Vehicle::getMaxTWR(double availThrustN, double mass) {
    // ALL burnable propellant (rocket and jet): max TWR is at the lightest mass.
    bool burn[(int)ResourceType::Num];
    enginePropellantMask(burn, /*includeJets=*/true);
    const double remaining_fuel = fuelMassMasked(burn); /* kg */
    return availThrustN / ((mass - remaining_fuel) * m_parent->g);
}

void Vehicle::setVelocity(glm::dvec3 vel) {
    SetVelocity(hull, vel);
}

const glm::dvec3& Vehicle::get_center_of_mass(void) {
    m_com = comPos();
    return m_com;
}

glm::dvec3 Vehicle::applyGravity() {
    const double& parent_mass = m_parent->mass;
    const double G = 6.674e-11;
    const glm::dvec3 com = comPos();
    glm::dvec3 gf(0.0);
    glm::dvec3 ff_total(0.0);
    for(Part *p : parts) {
        // effectiveMass: the force must carry the same mass as the COM and the inertia.
        const double m = p->effectiveMass();
        if(m == 0) { continue; }
        /* #1305: pull a part's kg from the seat the BODY carries it in. A stowed gear
           rides its fold host, so a law that still pulls at the authored mount puts
           gravity's resultant a fold lever away from the COM the hull rotates about:
           sum m (r_part - r_host) x g, which measured 3.9e3 N m and a 0.95 rad/s
           swing on four folded legs. The lever, the force and the frame terms all
           hang off the same point, so they have to name the same one. */
        const Part *gp = compoundHost(p);
        const glm::dvec3 pp = partPos(gp);
        /* Gravity points at the BODY CENTRE: the frame origin for a body
           frame, offset for a building frame (#850). The force lever stays
           part-minus-COM -- it is about the hull, not the body. */
        const glm::dvec3 b1b2 = pp - frame->gravity_center;
        const double m1m2 = m * parent_mass;
        const double invrsqr = 1.0 / glm::length2(b1b2);
        const double mag = G * m1m2 * invrsqr;
        const glm::dvec3 f = mag * sqrt(invrsqr) * -b1b2;
        /* Applied AT the part, not the COM: the lever delivers the tidal torque, the
           only legitimate external torque on a rigid ship. */
        ApplyForce(hull, pp - com, f);
        gf += f;
        if(frame->isNonInertial()) {
            // In non-inertial coordinates the ship additionally feels the
            // frame terms (see GetFictitiousAccel in frame.h).
            const glm::dvec3 a_fict = frame->GetFictitiousAccel(pp, partVel(gp));
            const glm::dvec3 ff = m * a_fict;
            ApplyForce(hull, pp - com, ff);
            ff_total += ff;
        }
    }
    /* The per-part levers hang off the hull's transform origin, which lags the true
       COM during a burn: cancel the spurious (comOffset x F) torque it would add. */
    const glm::dvec3 dcom = comOffset();
    if(glm::length2(dcom) > 0.0) {
        ApplyTorque(hull, -glm::cross(dcom, gf + ff_total));
    }
    return gf;
}

Vehicle::Vehicle() { }

Vehicle::~Vehicle() {
    if(hullInWorld()) { RemoveBody(hull); }
    delete hull; hull = nullptr;
    // geomS only borrows the part shapes; deleting it frees no part geometry.
    delete geomS; geomS = nullptr;
    compoundParts.clear();
    /* ~Part owns what it contains, so a capsule frees its seat occupants
       (part.h). No crew list to walk: a seated kerbal is not a Vehicle. */
    for(Part *p : parts) { delete p; }   // ~Part deletes the Body
}

glm::dvec3 Vehicle::processGravity() {
    lastGravityForce = applyGravity();
    return lastGravityForce;
}

void Vehicle::applyThrustForce(double h) {
    // The whole delta-v budget rests on h being the duration Bullet advances.
    assert(h > 0.0 && "thrust force needs the substep it is applied over");
    const glm::dvec3 com = comPos();
    glm::dvec3 ftotal(0.0);
    /* TVC aims every nozzle at ONE lateral direction in the root part's
       frame (the frame rcsWorldDir uses): a ring of surface-mounted engines
       then ADDS pitch authority instead of coupling stick pitch into a roll
       couple around the ring. Where that direction comes from is no longer
       this mixer's business: actuateAttitude() split ONE demanded torque
       between the drums and the gimbals earlier in this same substep, so the
       stick and the autopilot come through the same door (#425 step D), and the
       clamp below bounds the TVC half at each engine's own stop -- which is what
       #420 (SAS budgeting TVC as if the stick were not sitting on it) reduces to.
       The drums' half is bounded elsewhere, per line, by actuators.h actuatorSolve.
       No EC/wheel gate: a
       mechanical gimbal works when the power is dead. No stick recenters, so a
       coasting ship settles.
       Sign per engine: a deflection of shared lateral L levers an engine at
       height h (along the stack axis) by torque ~ -h * (shipZ x L), so engines
       on the far side of the COM (reversed engines in a docked pair, upper
       stages above COM mid-burn) must deflect OPPOSITE for their torques
       to add instead of fight. Ring symmetry is untouched: same-height
       engines share the sign. */
    const Part *tvcRef = attitudeRef();
    const glm::dvec3 shipZ = (tvcRef != nullptr) ? partAxis(tvcRef, 2) : glm::dvec3(0.0);
    for(Part *p : parts) {
        if(!p->isThruster()) { continue; }
        if(p->def->gimbal_max > 0.0) {
            glm::dvec3 lat(0.0);
            if(p->armedThrust != 0.0f) {
                lat = tvcLat_;
                const double l = glm::length(lat);
                if(l > p->def->gimbal_max) { lat *= p->def->gimbal_max / l; }
            }
            if(tvcRef != nullptr) {
                const double height = glm::dot(partPos(p) - com, shipZ);
                // Same near-COM dead zone attitudeAuthority() budgets with: an
                // engine there has no useful lever, so no flip either.
                if(height > 1e-6) { lat = -lat; }
            }
            double target[2];
            gimbalTargets(partRot(p), lat, target);
            gimbalStep(p->gimbal, target, p->def->gimbal_rate, h);
            /* Targets project a <=gimbal_max vector, so the state cannot
               leave its bounds -- only an authoring bug can trip this. */
            assert(std::fabs(p->gimbal[0]) <= p->def->gimbal_max + 1e-9
                && std::fabs(p->gimbal[1]) <= p->def->gimbal_max + 1e-9);
        }
        if(p->armedThrust == 0.0f) { continue; }
        // Along the (possibly gimballed) engine axis, applied AT the engine:
        // an off-axis or tilted engine torques the ship directly.
        const glm::dvec3 arm = partPos(p) - com;
        const glm::dvec3 ft = partThrustDir(p) * (double)p->armedThrust;
        ApplyForce(hull, arm, ft);
        ftotal += ft;
        if(p->def->gimbal_max > 0.0) {
            /* #599: the N m this nozzle actually turned the hull with, off the same
               force Bullet just got. An engine that is not armed, has not finished
               swinging on its gimbal RATE, or is levershort of the budget shows up
               here short, which is the point: the split's share would have read the
               rating instead. Ungimballed engines are left out -- their thrust is not
               steering however much it torques. See AttitudeAuthority's neighbour
               AttitudeDelivery in vehicle.h. */
            attDel_.tvc += glm::cross(arm, ft);
        }
        if(recordForceVecs) {
            // Same arm Bullet got; the drawer anchors it at the CURRENT COM
            // (see the ForceVec doc in vehicle.h).
            lastForceVecs.push_back({ arm, ft, kForceThrust,
                                      0.0f, false, p->def->name.c_str() });
        }
    }
    lastThrustForce = ftotal;
    if(glm::length2(ftotal) < 1e-24) { return; }
    // Same spurious-torque cancellation as applyGravity.
    const glm::dvec3 dcom = comOffset();
    if(glm::length2(dcom) > 0.0) {
        ApplyTorque(hull, -glm::cross(dcom, ftotal));
    }
    /* Nothing integrates the impulse this handed Bullet -- lossTick() -> lossStep()
       runs on the same substep and is the one owner of dv_del, dv_along and the
       losses (#933). Two members summing the same force in this file were two
       prices for one flight. */
}

/* The hull's loss totals, one substep at a time (#675). The three forces are the
   ones this substep handed Bullet -- thrust, gravity, air -- and they are dotted
   with the hull's ORBITAL velocity, so they must be lifted into the same frame it
   is measured in: inside the rotating surface frame GetVel() is ground-relative,
   and on Kerbin that is 175 m/s of ground itself, which would score a hovering
   hull as if it were flying east. This is also where --dv-log's dv_del and
   dv_along come from now (#933): one sum of the thrust impulse, not two.
   Nothing here is gated on a log flag, because the numbers are not a debug
   figure: they are what an ascent law tunes against and what the flight summary
   owes the player. The cost is one matrix and three products per hull per
   substep, next to an aero pass that projects every polygon on the hull. */
void Vehicle::lossTick(double h) {
    if(hull == nullptr || frame == nullptr) { return; }
    Frame *inertial = frame->getNonRotFrame();
    if(inertial == nullptr) { inertial = frame; }
    glm::dvec3 ip, iv;
    comStateIn(inertial, ip, iv);
    const glm::dmat3 toInertial = frame->GetOrientRelTo(inertial);
    lossStep(losses_, iv, (double)hull->mass, h,
             toInertial * lastThrustForce, toInertial * lastGravityForce,
             toInertial * lastAeroForce);
}

// The authored atmosphere as drag.h sees it (declared in vehicle.h -- including the
// borrow contract on the layer pointer and why the BODY rather than a gravity comes
// in: the thermodynamic reads (T/p/a, #552 A2) need g, and the column needs the
// radius g belongs to (#683), both off the same sphere the altitudes measure from).
// The layer table (#552 A4) rides as a POINTER into a's own vector: this copy runs
// per hull per substep, and the AtmosphereParams it borrows from outlives every one
// of them -- the loader resolved the levels once, when the system file loaded.
DragAtmosphere dragAtm(const AtmosphereParams &a, const TerrainBody &body) {
    DragAtmosphere da { a.sea_level_density, a.scale_height, a.top() };
    da.radius = body.seaLevelRadius();   // #683: the field the hull falls in, not g alone
    // #697: and it is the field AT THAT SPHERE. A body with a raised sea sits further
    // out than its mean radius, so its air is lighter by (mean / datum)^2. TerrainBody
    // owns that number: the loader baked the level base_p and the datum density with
    // the same call, so the two cannot drift.
    da.gravity = body.airGravity();
    /* Assert rather than default (#708). drag.h bills NOTHING unless gravity > 0, so a
       body that never got a mu reports VACUUM air to a hull flying through it, which is
       the invisible half of the old typed-g hole: a loaded body always has one, so this
       only fires on a hand-built body that forgot the row the air is weighed in. */
    assert(da.radius > 0.0);
    assert(body.mu > 0.0 || a.sea_level_pressure <= 0.0);
    da.molar_mass = a.molar_mass;
    da.gamma = a.gamma;
    da.oxidizer_share = a.oxidizer_share;   // #637: the jet gate reads it from HERE
    da.layers = a.layers.empty() ? nullptr : a.layers.data();
    da.layer_count = (int)a.layers.size();
    return da;
}

/* One profile read at a hull's COM, for callers that need more than one number out of
   the same air (#487's budget wants density AND the sound speed; #543 A5 is why the
   second question exists). Fills `alt` -- height above the datum, the same convention
   applyAeroForce uses per surface -- and `atm`, the body's own profile, so a layer
   table and a single scale height read identically here. */
static bool comAirProfile(const TerrainBody *body, const glm::dvec3 &com,
                          DragAtmosphere &atm, double &alt) {
    if(body == nullptr) { return false; }
    const AtmosphereParams &surfaceAtm = body->surface.atmosphere;
    if(!surfaceAtm.physical()) {
        return false;   // no physical atmosphere (a limb rim alone does not count)
    }
    const double r = glm::length(com);
    if(r <= 0.0) { return false; }
    // Altitude above SEA LEVEL (the fixed reference radius), like applyAeroForce: the
    // atmosphere is a spherically-symmetric shell.
    alt = r - body->seaLevelRadius();
    atm = dragAtm(surfaceAtm, *body);
    return true;
}

/* See vehicle.h. One profile read at the COM, handed over WHOLE: the density under a
   hull and the composition of the air that density belongs to are one question, and
   the jet gate needs both (#637). */
bool Vehicle::airProfileAtCom(DragAtmosphere &atm, double &alt) const {
    /* The profile is a shell about the BODY CENTRE: read the radius in the
       body's rot frame, not |com| -- a bubble frame's origin is the building,
       metres from the hull, not the planet (#850). */
    return comAirProfile(m_parent, posInBodyRot(comPos()), atm, alt);
}

double Vehicle::airDensityAtCom() const {
    DragAtmosphere atm; double alt = 0.0;
    if(!airProfileAtCom(atm, alt)) { return 0.0; }
    return airDensity(atm, alt);
}

/* See vehicle.h. The rot-frame conversion is the one Game::situationExperiment
   has always used (the biome and the surface map both live in that frame), so
   the gauge and the finding's key are measured over the same ground. The air
   profile is dragAtm(), the same seam applyAeroForce reads, so a barometer and
   the flight model cannot describe two different atmospheres. */
bool Vehicle::airReadingAt(const Part *p, AirReading &out) {
    out = AirReading{};
    if(m_parent == nullptr || m_parent->frame == nullptr || frame == nullptr) {
        return false;
    }
    const glm::dvec3 local = (p != nullptr) ? partPos(p) : comPos();
    Frame *rot = m_parent->frame->getRotFrame();
    out.posRot = frame->GetOrientRelTo(rot) * local + frame->GetPositionRelTo(rot);
    out.r = glm::length(out.posRot);
    if(!(out.r > 1e-9)) { return false; }   // a hull AT the centre is a broken hull
    out.altAsl = out.r - m_parent->seaLevelRadius();
    const AtmosphereParams &atm = m_parent->surface.atmosphere;
    if(atm.physical()) {
        const DragAtmosphere da = dragAtm(atm, *m_parent);
        out.press = airPressure(da, out.altAsl);
        out.temp = airTemperature(da, out.altAsl);
    }
    return true;
}

/* windVelRot -- the profile -> rot-frame helper -- lives up beside spawn_vehicle,
   which is the other place the air's velocity has to be composed by hand (#693). */

/* THE one place the air's velocity enters the flow (#688). Every aero read, Mach, the
   jet gate and #498's air-relative prograde marker take their flow from this call, so
   the wind is authored as a velocity here and NEVER as a force term -- a fake force
   would fly the hull as if the air stood still while its anemometer lied.
   The answer is always v_ship - v_air, and the air's velocity has two terms that do not
   both live in every frame:
     co-rotation -- the ground dragging the air around with it. Zero by definition in
       the rotating frame, so that half early-outs;
     the WIND -- authored RELATIVE TO THE GROUND (atmo.h:WindLevel), so it is just as
       live in the rotating frame. A hull parked on a wind-blowing world reads a
       non-zero airspeed standing still, and is pushed DOWNWIND: subtracting is what
       makes that true, since a wind blowing east makes an eastbound hull's airspeed
       SMALLER (a tailwind) and a westbound one's larger (a headwind). Adding it swaps
       headwind and tailwind and drags a parked hull upwind -- the mutation e2e
       flight/688-wind-bends-airspeed is built to catch.
   Above the air's top the profile HOLDS its last row rather than calming down, exactly
   like the co-rotation term, which has never cut off at top() either; the density cuts
   there, so nothing with a force behind it can tell. */
glm::dvec3 Vehicle::airRelativeVel(const glm::dvec3 &com) {
    if(frame == nullptr || m_parent == nullptr
       || m_parent->rot_frame == nullptr) {
        return GetVel();
    }
    Frame *R = m_parent->rot_frame;
    const bool has_wind = m_parent->surface.atmosphere.has_wind();
    if(frame == R) {
        // com is already in the ground's axes; there is no co-rotation to subtract.
        return has_wind ? GetVel() - windVelRot(*m_parent,
                                                m_parent->surface.atmosphere.wind, com)
                        : GetVel();
    }
    /* General case (#850): ship inertial velocity minus air inertial velocity,
       in the ship's axes. The air co-rotates with the body and carries the
       authored wind, both read at the ship's position in the ROT frame. This
       covers the body's inertial frame AND a building bubble frame, whose
       origin is not the body centre -- the shared-origin assert that used to
       live here is exactly what a bubble breaks. For a body frame the two
       root_vels cancel and this reduces to the old v - o*(omega x p + wind). */
    const glm::dvec3 com_rot = frame->GetOrientRelTo(R) * com
                             + frame->GetPositionRelTo(R);
    glm::dvec3 v_air_rot = glm::cross(R->omega(), com_rot);
    if(has_wind) {
        v_air_rot += windVelRot(*m_parent, m_parent->surface.atmosphere.wind, com_rot);
    }
    const glm::dvec3 v_air_root = R->root_vel + R->root_orient * v_air_rot;
    const glm::dvec3 v_ship_root = frame->root_vel
        + frame->root_orient * (GetVel() + frame->GetStasisVelocity(com));
    return glm::transpose(frame->root_orient) * (v_ship_root - v_air_root);
}

glm::dvec3 Vehicle::applyAeroForce(double h, const TerrainBody *star) {
    // Everything here is a force (not an impulse): Bullet integrates it over the
    // substep. One exception since #1219 -- h is load-bearing for the control-surface
    // hinge law (drag.h::hingeSlew), which moves a plate a RATE times this substep.
    // Reset so a substep with no air reports zero.
    lastAeroForce = glm::dvec3(0.0);
    lastLiftForce = glm::dvec3(0.0);
    lastFlowDrag = 0.0;
    lastFlowLift = 0.0;
    lastAeroRight = 0.0;
    lastAeroUp = 0.0;
    lastAeroNose = 0.0;
    lastLiftVert = 0.0;
    lastUpVert = 0.0;
    lastAeroTorque = glm::dvec3(0.0);
    lastDragAlt = 0.0;
    lastDragRho = 0.0;
    lastDynPressure = 0.0;
    lastAirT = 0.0;
    lastAirP = 0.0;
    lastAirA = 0.0;
    lastAirV = 0.0;
    lastDragAlpha = 0.0;
    lastDragBeta = 0.0;
    lastDragAlphaValid = false;
    lastDragBetaValid = false;
    lastDragArea = 0.0;
    lastDragCd = 0.0;
    lastCpLever = 0.0;
    lastCpLArm = 0.0;
    lastCpLArmValid = false;
    lastFormCpLever = 0.0;
    lastFormArm = 0.0;
    lastFormArmValid = false;
    lastLiftSlope = 0.0;
    lastStaticMargin = 0.0;
    lastStaticValid = false;
    lastChuteCdA = 0.0;
    lastInducedCdA = 0.0;
    lastSurfCdA = 0.0;
    lastSideCdA = 0.0;
    lastSideCpLever = 0.0;
    lastSideArm = 0.0;
    lastSideArmValid = false;
    lastBodyCdA = 0.0;
    lastBodyCpLever = 0.0;
    lastBodyArm = 0.0;
    lastBodyArmValid = false;
    aeroLiftSamples.clear();  // #556: last substep's lift must not be re-billed
    lastControlDeflections.clear();  // a no-air substep reports no steering
    // Fins swing back to neutral whenever this substep produces no steering
    // (vacuum, no-atmosphere body, above the atmosphere top, --drag-cd 0). Same sweep
    // invalidates #485's per-surface readout: a part this pass does not reach
    // quotes nothing rather than quoting last substep's angle. #730's wattage
    // zeroes in the same breath rather than standing, because unlike alpha/q/Mach
    // it is a number a reader could SUM, and a stale wattage summed across a ship
    // is a wrong total, not a wrong detail.
    for(Part *p : parts) {
        p->aeroValid = false;
        p->aeroAngleValid = false;
        p->aeroDragWatts = 0.0f;
        /* #1090: zeroed like the surface wattage -- a reader sums these across the
           body parts, and a stale share in that sum is a wrong total. The billed
           substep overwrites them from this substep's partition, hit or miss. */
        p->formVis = 0.0f;
        p->formCdA = 0.0f;
        p->formDragWatts = 0.0f;
        /* #1105: the crossflow pair rides the same rule -- sideCdA is summed across the
           body parts into lastSideCdA, so a stale one is a wrong ship total; and a part
           this substep skips (it became exposed at a new flow angle, its projection
           collapsed) must not keep last substep's hides/side figures on its card. */
        p->sideRefused = 0.0f;
        p->sideCdA = 0.0f;
        /* #1207: the intake exposure rides the same rule as the trio above -- it comes
           out of this pass's partition, so on a pass that has no partition it quotes
           nothing rather than last substep's. (The jetArmed* ledger does NOT zero here:
           it belongs to the drain, not the aero pass, and a coasting hull's card should
           quote the tick its engine was last armed rather than a wall of dashes.) */
        p->jetMouthFrac = 0.0f;
        /* Deliberately only the column: Part::controlHinge (#1219) is the actuator
           state the rate law needs, so it must survive this reset. */
        if(p->def != nullptr && p->def->control_area > 0.0) { p->controlDefl = 0.0; }
    }
    /* #1114: the ship-level flow trio zeroes with the columns it bills against --
       a card on an unbilled substep must not quote last substep's flow beside
       this substep's credits. */
    lastFormWatts = 0.0;
    lastFormQ = 0.0;
    lastFormMach = 0.0;
    lastJetCaptureArea = 0.0;   // #1207: same pass, same rule

    // --drag-cd 0 = no aero at all (the master off switch).
    if(drag_cd <= 0.0) { return lastAeroForce; }

    // Only a body with a PHYSICAL atmosphere (a density model) produces aero.
    if(m_parent == nullptr) { return lastAeroForce; }
    const AtmosphereParams &atm = m_parent->surface.atmosphere;
    if(!atm.physical()) {
        return lastAeroForce;
    }

    const glm::dvec3 com = comPos();
    /* The air is a shell about the BODY CENTRE: the radius comes from the
       body's rot frame, not |com| -- a bubble frame's origin is the building
       (#850), where |com| would read metres and bill sea-level density. */
    const glm::dvec3 com_rot = posInBodyRot(com);
    const double r = glm::length(com_rot);
    if(r <= 0.0) { return lastAeroForce; }
    const double alt = r - m_parent->seaLevelRadius();
    lastDragAlt = alt;
    /* No floor at the datum. The exponential's base IS the datum (drag.h), so a
       hull below it -- skimming the sea, or a valley under a sea_level that sits
       above this body's relief -- is in the densest air the model has, not in
       vacuum (#245). The rho floor a few lines down is the one place THIS PASS
       decides "no air"; inAtmosphere() (the rails gate), the biome rule and the
       science bands still decide it by altitude against atm.top() alone, and that
       split is deliberate (#309, #310). */

    const DragAtmosphere da = dragAtm(atm, *m_parent);
    const double rho = airDensity(da, alt);
    lastDragRho = rho;
    /* The air's own numbers ride the same seam (#552 A2/A3) so the log and the
       atlas cannot disagree about what this body's profile means. Set BEFORE
       the density floor: thin air is still air -- it just bills nothing -- and a
       readout that vanished at kRhoFloor would be a cliff a player cannot see.
       All three take `alt`: on an exponential body they are constant with it (that
       is what one scale height means), and on a LAYERED body they are not -- Earth's
       sound speed is 340 m/s at the datum and 295 m/s at 11 km, and the Mach number
       this feeds is the one the flight model divides by (#543). */
    lastAirT = airTemperature(da, alt);
    lastAirProfileT = lastAirT;   // the profile BEFORE any ground coupling, for the readout
    lastAirP = airPressure(da, alt);
    lastAirA = airSoundSpeed(da, alt);
    /* #724 rung D: the air nearest the ground follows the ground it stands on. Only where
       the file PRICED the coupling (AtmosphereParams::air_follow, authored.h's sentinel
       otherwise) -- everywhere else the profile is exactly what the file authored, which is
       both the conservative default and the reason no existing flight golden moves.
       The ground's temperature is the SWING rung C authored, taken at the cosine of the star
       over THIS hull; the anchor under it is an authored reading (a stated ground, else the
       datum of the air), never this function's own output. That is the loop #724's review
       flagged: an air warmed by a ground whose anchor is that air's own temperature would
       define its temperature in terms of itself. */
    if(followActive(atm.air_follow) && star != nullptr
       && star->frame != nullptr && m_parent->frame != nullptr
       && m_parent->rot_frame != nullptr && lastAirT > 0.0
       && evenShareAuthored(m_parent->surface.even_share)) {
        /* The cosine is only meaningful if the hull rides one of THIS body's
           frames (inertial, rot, or a building bubble -- all carry body ==
           m_parent). A hull parented to one body while riding another's frame
           would compute a sun over the wrong ground. */
        assert(frame->body == m_parent);
        /* Frames, the #97 pair. starFromBody() answers in the body's SPINNING axes (that is
           the frame a subsolar point lives in); `com` is in this hull's axes. The same map
           airRelativeVel uses for the co-rotation and the wind moves one into the other, and
           the cosine is only meaningful once BOTH vectors stand in the same axes. */
        const StarFromBody sv_rot = starFromBody(
            m_parent->frame->root_pos, star->frame->root_pos,
            m_parent->rot_frame->root_orient);
        const glm::dmat3 rot_to_S = m_parent->rot_frame->GetOrientRelTo(frame);
        StarFromBody sv;
        sv.to_sun = rot_to_S * sv_rot.to_sun;
        sv.valid = sv_rot.valid;
        /* The zenith is the radial from the BODY CENTRE, moved into this
           hull's axes -- normalize(com) only while the origin is the centre;
           a bubble reads it through com_rot (#850). For body frames the two
           spellings are the same vector. */
        const SkyAtZenith sky = skyAtZenith(sv, rot_to_S * glm::normalize(com_rot));
        /* An invalid sky is NOT midnight. cos_inc = 0 is a READING -- a sky measured to be dark;
           an invalid one is "no measurement". Feeding it the 0 invents a specific insolation, and
           the invented amount is not one number: Kerbin's ground swings to a 283.16 K night end, so
           a false 0 lifts the air well above the profile at altitude (measured on the cruise bed:
           prof_T 233.92 K against air_T 239.66 K, w = 0.33) and pulls it about 1.8 K BELOW the
           profile at the datum, where the profile sits above that night end. Either way the speed
           of sound the drag line below divides by comes off a sun nobody saw.
           insolation.h's rule for the readouts is that an unmeasurable sky dashes the columns
           rather than answering 0, and the air follows the same rule: stay on the profile.
           In play this branch is nearly inert -- skyAtZenith goes invalid only when the star and
           the body coincide (kSunMinDistance_m) or a hull sits at the body's exact centre. There
           is no eclipse in this model, so a hull on the night side keeps a VALID sky at cos_inc
           0.0 and keeps its midnight-coupled air: this guard is about the contract, not about dusk. */
        if(sky.valid) {
            const double anchor = groundAnchor_K(m_parent->surface.temperature,
                                                 airDatum_K(atm), 0.0);
            const double w = followWeight(lastAirP, atm.sea_level_pressure);
            /* #793: the height term goes on the GROUND, and the height is the GROUND's -- the
               elevation of the terrain under this hull, not this pass's own `alt`. The difference
               is what keeps the law honest at cruise: cooling the ground by the lapse up to the
               hull's altitude would make the "ground" a fictitious surface at flight level, so the
               coupling would fade to nothing exactly where the real ground below is still a heat
               source. It also leaves the air side alone, which is the double count worth avoiding:
               the lapse is already inside lastAirT (groundtemp.h:coupledAirTemperature spells out
               both halves).
               The DIRECTION is in the body's rotating frame, not this hull's: the assertion at the
               top of this pass allows an inertial frame (a railed hull), and GetTerrainHeight
               answers for a point on the body (terrain.h) -- asking with inertial coordinates reads
               the ground at a longitude the body has spun away from (render.cpp:139 makes the same
               distinction for AGL). And the sample is gated on the body having a height term at
               all, so a world whose air never lapses pays nothing for the zero. */
            double ground_relief = 0.0;
            /* The place under this hull, in the axes the body's geography lives in. Both the
               height term and #829's lagged forcing need it, and neither is worth a second
               spelling of the same map. */
            const auto here_rot = [&]() { return com_rot; };
            if(m_parent->surface.reliefOn()) {
                ground_relief = m_parent->surface.relief_K(
                    (double)m_parent->GetTerrainHeight(glm::normalize(here_rot()))
                    - m_parent->seaLevelRadius());
            }
            /* #829: on a world that authored a phase lag, the ground this air leans on is the
               lagged one -- the same number the surface map paints and the flight log prints.
               Answering it with this instant's cosine while the map solves the lag gives one
               instant two ground temperatures (measured at tau 1: 38.6 K apart due noon, 77 K at
               hour angle +80, where the ground under a hull is the WARMER one because its
               afternoon has not finished radiating; in the morning the split runs the other way).
               The coupling takes a FORCING, not a cosine, so the signature does not move; and
               where a file states no tau this stays `sky.cos_inc`, bit for bit.
               Worth saying because it is luck rather than design: every body that authors a tau
               today is airless (utils/gen_systems.py skips airs outright), so this branch and the
               `followActive(atm.air_follow)` gate above have never run together on a shipped
               world. If an air world ever gains a lag -- #728's question, not this one -- the
               ground this column leans on becomes a lagged skin, and which of the two should win
               is undecided. */
            const double forcing = lagTauActive(m_parent->surface.lag_tau)
                ? groundForcingLagged(m_parent->surface.lag_tau, here_rot(),
                                      sv_rot.to_sun)
                : sky.cos_inc;
            const double coupled = coupledAirTemperature(
                lastAirT, anchor, m_parent->surface.even_share,
                atm.air_follow, w, forcing, ground_relief);
            if(coupled != lastAirT) {
                lastAirT = coupled;
                /* The Mach number this pass divides by comes from the SAME temperature the
                   readout now prints (drag.h:soundSpeedFromT), or the two rows of one log would
                   be describing two different airs (#687). */
                lastAirA = soundSpeedFromT(da, lastAirT);
            }
        }
    }
    /* GetVel() minus the air's OWN velocity: its co-rotation when outside the body's
       rot frame (#97), and the body's atmosphere.wind at this point (#688).
       Read before the density floor, not after it: lastAirV is what the Mach readout
       divides, and a hull at 120 km moving 800 m/s in air too thin to bill still has a
       Mach number -- zeroing it here would print 0.000 as a measurement. */
    const glm::dvec3 vrel = airRelativeVel(com);
    const double v2 = glm::length2(vrel);
    lastAirV = std::sqrt(v2);  // at the COM; a surface adds its own omega x r
    /* The whole-hull dynamic pressure (#675): the same 1/2 rho v^2 each surface
       pays and the chute limiter divides by, read at the COM. Published before the
       density floor for the reason lastAirV is: thin air still has a q, and a
       max-Q plot is exactly where a floor that reads as zero would lie. rho is
       exactly 0 at and above the air top, so "no air" reads 0 rather than a small
       number. */
    lastDynPressure = 0.5 * rho * v2;
    /* The peak rides along, and it is deliberately NOT reset by the density floor
       two lines down: thin air has a q, and the whole point of the field is the
       worst q this hull has stood in. rho > 0 is the absence test (the same one the
       line above uses), so a hull that has never met air dashes its peak rather than
       printing the 0 that a parked hull in still air also legitimately prints
       (#726). */
    if(rho > 0.0) {
        lastDynPressurePeakValid = true;
        if(lastDynPressure > lastDynPressurePeak) { lastDynPressurePeak = lastDynPressure; }
    }
    // Above the atmosphere top rho is 0; below kRhoFloor the force is unmeasurable.
    if(rho < kRhoFloor) { return lastAeroForce; }
    /* rho > 0 means the loader's air checks already passed (molar_mass, gamma and
       g > 0, system.cpp), so the sound speed is real. The per-surface Mach divides
       by it, so say the invariant here rather than defending the division. */
    assert(lastAirA > 0.0);
    const double invAirA = 1.0 / lastAirA;  // loop-invariant over the surface loops
    if(v2 <= 0.0) { return lastAeroForce; }  // at rest in air

    // #556: the lifting systems this pass bills against. The call is fingerprint-
    // gated and normally a no-op -- rebuildCompound has already refreshed it for any
    // geometry change -- but the consumer asking here keeps the pair honest, so an
    // airframe can never fly on systems built for a previous set of parts.
    refreshAeroGeom();

    // Frame S read once: constant within a substep.
    glm::dvec3 sPos; glm::dmat3 sRot;
    frameS(sPos, sRot);
    const auto partPosS = [&](const Part *p) {
        return sPos + sRot * p->localPos;
    };
    /* The body's spin, relative to frame S -- GetAngVelocity is already S-frame
       and frame-relative (see the frame-change law, which subtracts the new
       frame's omega), so vrel + w x r is the air-relative velocity of a point at
       offset r. Same convention the chute harness uses below.
       The exact sweep would be (w - THE AIR'S own rotation, expressed in S) x r,
       because the atmosphere co-rotates with the body. There is nothing to drop in
       the case that matters: aero runs inside the body's ROTATING frame for the
       whole atmosphere shell (soiTarget puts the ship in rot_frame), where w is
       already measured against the air and the correction is identically zero. It
       is only non-zero if aero runs in the non-rotating SOI frame, and there
       Kerbin's 2.9e-4 rad/s is at most 1.5e-3 m/s of sweep at r = 5 m. A wind
       PROFILE shears the same way and harder: the #688 fixture's 20 m/s over 17 km
       is 1.2e-3 s^-1, i.e. 6e-3 m/s across that same hull -- 0.015 % of q at
       80 m/s, so the per-surface flow still treats the air as uniform, and a gust
       model would be the thing that changes that, not this.
       Do NOT subtract the body's omega from w -- it is not in there. */
    const glm::dvec3 w = GetAngVelocity(hull);
    /* A non-finite rate must not reach the law: it is silent if it does. Every
       surface would read a NaN flow, partAero calls a NaN flow VALID (it only
       tests length <= 0), and the airframe keeps simulating with NaN forces.
       Nothing normal produces one, and nothing validates it either: save.cpp has
       no isfinite anywhere, while a save carrying NaN cannot even be read (the
       JSON parser refuses the literal). The realistic route is arithmetic that has
       already diverged -- the #340 high-warp regime -- and the assert is there so
       it announces itself here instead of a NaN ship drifting into a frame change. */
    assert(std::isfinite(w.x) && std::isfinite(w.y) && std::isfinite(w.z));

    /* One flow frame for every part (one rigid body). This is THE SHIP'S FRAME,
       asked the way every other consumer asks it (#571): attitudeRef()'s axes.
       partRot(p) is exactly sRot * p->localRot, and sRot is already in hand, so
       asking costs nothing that the old hand-rolled rootPart() version did not.
       Ship-local axes: nose +Z, up +Y, and +X = up x nose, which faceAlong builds
       on the PILOT'S LEFT (see the faceAlong comment above, and the bed turns that
       are negated because of it). So the axis the aero ANGLES are measured against
       is -X: `aeroRight` below. Getting this backwards is #1225 -- alpha stays
       correct either way, so nothing but a sideslip readout ever says so. */
    const Part *ref = attitudeRef();
    const glm::dmat3 shipRot = (ref != nullptr) ? sRot * ref->localRot
                                                : glm::dmat3(1.0);
    const glm::dvec3 nose  = shipRot[2];
    const glm::dvec3 right = shipRot[0];
    const glm::dvec3 up    = shipRot[1];
    const glm::dvec3 aeroRight = -right;
    /* The same axes in the reference part's own local frame. The readout's build-fact questions (#485)
       are asked here, once per pass, in these vectors rather than in the world ones, so
       their answers are fixed at load. In world vectors the arithmetic is mathematically
       the same but recomputed from sRot every substep, and a mount near the 45-deg tie
       changes its mind with the ship's attitude -- see drag.h::surfaceReadoutFrame. */
    const glm::dvec3 shipLocalUp    = (ref != nullptr) ? ref->localRot[1] : glm::dvec3(0.0, 1.0, 0.0);
    const glm::dvec3 shipLocalRight = (ref != nullptr) ? ref->localRot[0] : glm::dvec3(1.0, 0.0, 0.0);
    lastUpVert = glm::dot(up, com / r);  // upright? (see lastUpVert)
    const AeroFrame fr = aeroFrame(vrel, aeroRight, up, nose);
    const double alpha   = fr.valid ? fr.alpha   : 0.0;
    lastDragAlpha = alpha;
    lastDragBeta  = fr.valid ? fr.beta : 0.0;
    /* A flow slower than kAoAFlowFloor has no usable direction: a parked ship's
       jitter against the co-rotating air would read as a full side-slip.
       isfinite because AeroFrame::valid cannot refuse a NaN axis (length() <= 0
       is false for NaN), and a NaN printed here silently drops the whole
       [surfinfo] row in e2e rather than failing loudly. */
    lastDragAlphaValid = fr.valid && std::isfinite(fr.v)
                      && std::isfinite(fr.alpha) && std::isfinite(fr.beta)
                      && fr.v >= kAoAFlowFloor;
    /* Beta's own floor is not this one (#787). A hull parked nose-up in a wind has
       plenty of flow -- several m/s, so the speed floor is nowhere near binding --
       and that flow lies in the pitch plane, broadside to the nose, where the flow's
       projection onto the nose-right plane collapses and atan2(right, nose) is left
       resolving the integrator's 1e-5 m/s of jitter: -93, -160, +86 deg in three
       samples, next to an AoA that never moved. Every READOUT that prints beta asks
       this question; nothing that bills a force does, because the forces take their
       angle from the flow vector itself rather than from this pair. The OSP_SHIP_DUMP
       frame dump below is the one exception, and it prints the raw frame on purpose --
       it is the dump you read to see what the flag was hiding. */
    lastDragBetaValid = lastDragAlphaValid && fr.betaValid;
    const glm::dvec3 vhat    = vrel / std::sqrt(v2);
    // The flow in S: area and dots are rotation-invariant, so rotate the flow, not the verts.
    const glm::dvec3 vhatS   = glm::transpose(sRot) * vhat;
    /* There is no ship-wide dynamic pressure any more. Every surface law now
       carries its own, 0.5 * rho * |vrel + w x r|^2, because the flow it answers
       to is its own (#483). The hull's FORM drag stays a COM-frame quantity on
       purpose: its area is one union projected on one flow direction, which is a
       shape property of the whole body rather than of a surface, and per-surface
       flows would break the shared projection plane the union needs (#463). */

    glm::dvec3 ftotal(0.0);
    glm::dvec3 lift_total(0.0);
    glm::dvec3 moment(0.0);
    /* #455: where the airframe's FORM drag pushes, counted over everything that
       pays it -- the hull union below and each surface's own planform bill. Weighted
       by CdA, because that is what the force is made of. lastCpLever keeps the hull's
       own answer; lastFormCpLever is the one that says whether the tail is holding the
       airframe straight. */
    double formCdA = 0.0;
    double formCdArm = 0.0;
    /* #1387: the same two bills as TORQUE over FORCE, per unit q, the way #1373 does for
       the crossflow and hull-lift families. CpL=/FormCp= above are dot(r, nose): the
       station the axial bill pushes at, which is what a static-margin argument adds but
       is not the length that torque was bought with. For the axial family the gap is the
       worst in the row, because this force points ALONG the flow: dot(r, nose) is then
       mostly the component of the offset that turns nothing. Measured on the xr2's posed
       polar (alpha 0, beta 0, rate 0): CpL +4.72 m against CpLArm 0.178 m, FormCp 3.77
       against FormArm 0.113 -- a 26x and a 33x gap. The station is also blind to the
       rotation it exists to explain: hold alpha at 0 and CpL is the same 4.7189026 m at
       rate 0, 1, 2 and 4 rad/s while the real arm runs 0.178, 0.062, 0.301, 0.770 m and
       tauP runs -12 758 -> -56 651 N m (#486's hull damping, visible in the lever and nowhere in
       the station). They agree where the cp offset lies ACROSS the flow -- the tanker's posed
       polar at alpha 90 reads CpL -0.0454 against CpLArm 0.045417072, and that is the corner
       an earlier draft of this feature cited as the diverging one (flight/1387-b pins the
       equality now) -- and they diverge head-on, where a static-margin argument is usually
       made: the same hull at alpha 0 prints CpL +0.2076 beside a CpLArm of 4.24992781e-11,
       a family that levers literally nothing. Two accumulators because two
       columns print: the hull union's bill alone (beside CpL=) and that bill plus every
       surface's own planform bill (beside FormCp=). */
    double axialHullBill = 0.0, axialFormBill = 0.0;
    glm::dvec3 axialHullF(0.0), axialHullTau(0.0);
    glm::dvec3 axialFormF(0.0), axialFormTau(0.0);
    /* The floors, in one place, because three sites read them (#1373): the armed()
       lambda below, which all four Arm quotients go through, and the two Cp averages
       further down.
       kAeroBillResidue: a family's bill summed over its parts, in m2. Below this the bill
       is sum-order residue rather than a force, and any quotient taken through it is
       arithmetic over dust -- shipped content, not a fixture: the two-hull polar of
       flight/1380-b bills BodyCdA 1.7e-16 at alpha 0 and its Arm quotient comes out a
       plausible 0.15 m. A RELATIVE floor alone cannot catch that, because a dust bill
       scales its own threshold down.
       kAeroLineOfActionShare: how much of that summed bill has to survive as a NET force
       before the family has one line of action to lever about. The measured bands sit by
       the side/body quotient below. */
    static constexpr double kAeroBillResidue = 1e-9;
    static constexpr double kAeroLineOfActionShare = 0.5;
    /* "Armed" is one test, used by all four lever columns: the family's force sum passes
       the residue floor AND more than kAeroLineOfActionShare of it survives as a NET
       force. Under that the family has no single line of action to quote a length for,
       and its Arm column dashes rather than printing arithmetic over a cancelling
       denominator (#1373).
       The first argument is SUM OF |force per unit q| over the family's own vectors -- not
       "the family's printed bill column", which for hull lift is a SIGNED sum that can
       cancel to nothing while real forces stand behind it (that is why that family passes
       bodyBillAbs, accumulated separately, and not lastBodyCdA). Side and axial happen to
       coincide with their printed columns. For the axial pair the second condition can
       only ever bite through the sweep: at one flow every axial force is PARALLEL to every
       other (their mutual offset is exactly what turns), so the net force is the force sum
       -- ratio 1 -- and only w x r (#483, #486) can point two of them apart. */
    auto armed = [](double forceSumPerQ, double netF) {
        return forceSumPerQ > kAeroBillResidue
            && netF > kAeroLineOfActionShare * forceSumPerQ;
    };

    /* One projection for the whole ship, into ONE shared flow plane (#463): the
       polygons can only be unioned if they share a 2-D basis, so the PLANE rotates
       into each part rather than each part picking its own. Along with the polygons
       this fills what each one brings to the bill (#945):
        - cd, as it faces THIS flow direction (localRot[2] is the part's nose and
          sRot preserves dots, so the compound-local direction is the right one);
        - depth, how far upwind the part's hull reaches along the flow -- the larger
          it is, the sooner the air meets it, which is how a strip of the silhouette
          decides which part it belongs to;
        - cp, where that part's silhouette pushes, in the COMPOUND's axes (#512's
          arm: the centroid of the projected polygon, not the bolt that holds it).
       Returns the number of polygons written. The vectors keep their capacity, like
       the polygons themselves: a fresh slot would free the hull buffer projectHull
       swapped into it (heaptrack 2026_11_06: +10,836 allocations per 20 s of
       atmospheric flight). `rows`, when given, collects the per-part numbers the
       OSP_SHIP_DUMP audit prints -- which cannot be laid out until the visible
       areas exist, so the printing happens after the bill. */
    struct SilDumpRow {
        const char *name;
        double mass, fwd, right, up, projA, cd, liftA, ctrlA, noseDot, depth;
        glm::dvec2 cpOff2;
    };
    auto projectSilhouette = [&](const glm::dvec3 &dirLocal,
                                 std::vector<std::vector<glm::dvec2>> &polys,
                                 std::vector<SilhouettePart> &atts,
                                 std::vector<SilDumpRow> *rows) {
        const FlowPlane pl = flowPlane(dirLocal);
        const double dl = glm::length(dirLocal);
        const glm::dvec3 dhat = dl > 0.0 ? dirLocal / dl : glm::dvec3(0.0);
        size_t n = 0;
        /* The pointer twin is per PASS, not per slot (#1090). polys and atts
           reuse their buffers -- that reuse is the whole point -- but after a
           stage or undock SHRINKS `parts`, a reused slot can name a part this
           ship no longer owns, and the copy below would credit the wrong Part
           (or write into a retired one). Rebuilding the twin costs one pointer
           push per body part, dwarfed by the projection beside it. */
        aeroSilPartPtr.clear();
        for(Part *p : parts) {
            if(p->body == nullptr || p->body->hullVerts.empty()) { continue; }
            /* Stowed gear presents nothing to the air (#1305). The chart this pass
               caches is keyed to the flow direction and bumped by a generation in
               setGearStowed, because the geometry fingerprint cannot see a latch
               that changes which parts are projected rather than which parts there
               are. */
            if(gearHidden(p)) { continue; }
            /* #455: a lifting or steering part is not body. The chart's cells are
               the union this law charges, so the exclusion has to apply here too --
               a node filled WITH the wings and queried WITHOUT them would answer the
               cache with an area the force never pays. */
            if(p->def != nullptr
               && isAeroSurface(p->def->lift_area, p->def->control_area)) { continue; }
            if(n == polys.size()) {
                polys.emplace_back();
                atts.push_back(SilhouettePart());
            }
            // projectHull clears and refills the slot; keeping the slot is what
            // keeps its buffer, which is the whole point of the reuse above.
            std::vector<glm::dvec2> &poly = polys[n];
            projectPartHull(p->body->hullVerts, p->localRot, p->localPos, pl, poly);
            SilhouettePart &at = atts[n];
            const double noseDot = p->def ? glm::dot(p->localRot[2], dhat) : 0.0;
            at.cd = p->def ? partCd(p->def->drag_forward, p->def->drag_side,
                                    p->def->drag_backward, noseDot)
                           : 0.0;
            /* #635: the SAME attitude blend at the part's supersonic anchors. The
               chart is keyed on flow DIRECTION, so a node cannot hold "cd at this
               Mach" -- it holds cd at each anchor SET and the caller joins the two
               by regimeMix once per substep. That join is linear, so every
               partition identity this cache owns still holds; a per-Mach table would
               refill on every substep that changed speed. */
            at.cdSup = p->def ? partCd(p->def->dragForwardSup(), p->def->dragSideSup(),
                                       p->def->dragBackwardSup(), noseDot)
                              : 0.0;
            const glm::dvec2 mount2{glm::dot(p->localPos, pl.u),
                                    glm::dot(p->localPos, pl.w)};
            const glm::dvec2 cpOff2 = silhouetteCpOffset2(poly, mount2);
            at.cp = p->localPos + cpOff2.x * pl.u + cpOff2.y * pl.w;
            /* The support of the part's hull along the flow: the forward-most
               material, which is what the air reaches first. Mount plus extent --
               taking the larger of the two instead is a real trap, and it picked the
               longest part in every column rather than the nearest one. Cheap (the
               verts are already hot from the projection) and better than the mount
               alone, which says nothing about a cone's tip. */
            const glm::dvec3 dirPart = glm::transpose(p->localRot) * dhat;
            const double mountD = glm::dot(p->localPos, dhat);
            double depth = mountD + glm::dot(p->body->hullVerts[0], dirPart);
            for(const glm::dvec3 &v : p->body->hullVerts) {
                const double d = mountD + glm::dot(v, dirPart);
                if(d > depth) { depth = d; }
            }
            at.depth = depth;
            if(rows) {
                const glm::dvec3 r = partPosS(p) - com;
                rows->push_back({ p->def ? p->def->name.c_str() : "?",
                                  p->effectiveMass(),
                                  glm::dot(r, nose), glm::dot(r, right), glm::dot(r, up),
                                  polygonArea2(poly), at.cd,
                                  p->def ? p->def->lift_area : 0.0,
                                  p->def ? p->def->control_area : 0.0,
                                  noseDot, at.depth, cpOff2 });
            }
            /* The twin, rebuilt every pass (see the clear above): slot n of the
               columns belongs to p. */
            aeroSilPartPtr.push_back(p);
            n++;
        }
        polys.resize(n);
        atts.resize(n);
        return n;
    };
    // Node fill (#463, #945, #1090, #947): the whole bill at one flow direction, and
    // the partition that accounts it by part, projected through that direction's own
    // plane. The columns ride into the cache beside the scalars, which is what makes a
    // chart HIT able to answer per part as well as per ship. The third column is each
    // part's own shadow at that node (#947) -- the crossflow law's exposure discount.
    // The fourth is the credit x the part's projected centroid (#1106): the product,
    // not the centroid, so the blend stays linear and the parts' weighted sum IS the
    // node's cpNum. Free: the centroid is already on the attachment and the credit
    // already came out of the strip loop. The fifth (#635) is the same credit billed
    // at the part's SUPERSONIC anchors; the node keeps both sets because the chart
    // keys on direction and Mach is not a direction, and the caller mixes them once
    // per substep -- linearly, so the partition sums stay the bill's own numbers.
    auto billAtS = [&](const glm::dvec3 &dirLocal, std::vector<double> &pv,
                       std::vector<double> &pcd, std::vector<double> &ppj,
                       std::vector<glm::dvec3> &pcp, std::vector<double> &pcdsup) {
        projectSilhouette(dirLocal, aeroSilNode, aeroSilNodeAtt, nullptr);
        pv.assign(aeroSilNode.size(), 0.0);
        pcd.assign(aeroSilNode.size(), 0.0);
        pcdsup.assign(aeroSilNode.size(), 0.0);
        ppj.resize(aeroSilNode.size());
        for(size_t i = 0; i < aeroSilNode.size(); i++) {
            ppj[i] = polygonArea2(aeroSilNode[i]);
        }
        const SilhouetteBill nb = silhouetteBill(aeroSilNode, aeroSilNodeAtt,
                                                 &pv, &pcd, &pcdsup);
        pcp.resize(aeroSilNode.size());
        for(size_t i = 0; i < aeroSilNode.size(); i++) {
            pcp[i] = pv[i] * aeroSilNodeAtt[i].cp;
        }
        return nb;
    };
    /* How many silhouette nodes one substep may compute. A node is a whole
       project-and-union pass -- 0.009 ms on a 13-part hull, but the union's
       overlap prune is pair-wise, so it grows quadratically (0.58 ms at 200
       parts) -- so filling all four corners of a fresh cell in one substep would
       spike the frame the first time a ship bows into a new corner of its own
       envelope; one per substep spreads it, and a 5 deg cell is still fully
       filled within four substeps of arriving in it. Measured on the shipped jet
       (13 parts, 336 hull verts): 6 s of level flight fills 9 nodes and hits
       about 99% of its queries; a deliberate 14 s tumble that sweeps the chart
       fills 88 and still answers about 10% of its queries with the exact union. */
    static constexpr int kSilFillNodes = 1;

    /* #1106: hull parts that OPT IN with body_lift also answer the CLa/SM pair,
       not just the force. Their slope terms accumulate in the Form section below
       -- beside the silhouette pass that supplies their `visible` and cp-product
       columns -- and merge into the surfaces' npSum where the pair is published.
       Declared here (function scope) because the accumulation and the merge sit in
       different blocks; LiftSlopeSum::add keeps dlabs honest, so a hull whose
       slope disagrees with the wings dashes the pair instead of averaging it
       away. Induced= stays surfaces-only: a hull has no span to price (#556), and
       the fold touches derivatives, never the force path or the #730 part
       stamps. */
    LiftSlopeSum hullSlope;

    // DRAG: AREA = the UNION of the parts' silhouettes facing the flow;
    // COEFFICIENT = the parts' 3-anchor cd (partCd) weighted by the area each one
    // CONTRIBUTES to that union, not by its own projected area (#945). Applied at
    // the center of pressure, and answering to the flow THERE, so a banked ship
    // weathervanes into the flow AND the same term damps the swing (#486).
    {
        /* OSP_SHIP_DUMP: one design-audit dump of the whole ship as this pass sees
           it (per-part arm, projected area, cd as it faces the flow), plus the cp
           this pass computed. Throwaway instrumentation like AUDIO_DEBUG/PRECDBG: ONE
           shot per process, for whichever Vehicle reaches the drag pass first, at
           whatever attitude that happens to be -- not a per-ship readout. Columns are
           mixed accountings on purpose and labelled: a part's mass is effectiveMass()
           while the header is the compound body's, and SUM projA is the parts' areas
           ADDED while the force below pays on unionA (their union), which on an
           overlapping ship can be half of it. #945 adds `visA`: the part of that
           projection the air still sees, which is the weight it now votes with. */
        /* OSP_SHIP_DUMP_BETA moves the dump off the first substep (which is usually
           a straight-and-level attitude where every hull projects symmetrically and
           the cp question is invisible) to the first pass at AT LEAST that much
           sideslip. It is a floor, not a target: a ship that never holds a steady
           sideslip fires wherever it happens to cross it, which on the shipped beds
           is a post-stall tumble (beta near 90). Read the alpha/beta header line
           before trusting any column. */
        static int aeroDump = getenv("OSP_SHIP_DUMP") != nullptr ? 1 : 0;   // 1 now, 2 pending, 0 done
        static const double dumpBeta = getenv("OSP_SHIP_DUMP_BETA")
            ? atof(getenv("OSP_SHIP_DUMP_BETA")) : 0.0;   // static: not a getenv+atof per substep
        // M_PI is a POSIX/MSVC extension, not standard C++; the rest of the tree
        // uses std::numbers::pi, and so does this. constexpr: this scope runs every
        // substep whether or not the dump is on, and 180 / M_PI used to fold.
        constexpr double rad2deg = 180.0 / std::numbers::pi;
        if(aeroDump == 2 && std::fabs(fr.beta * rad2deg) >= dumpBeta) { aeroDump = 1; }
        else if(aeroDump == 1 && dumpBeta > 0.0
                && std::fabs(fr.beta * rad2deg) < dumpBeta) { aeroDump = 2; }
        /* The audit projects a silhouette, so it needs a flow to project ALONG. On a
           substep with no usable direction the per-part rows would sum to a real
           visA beside a unionA of 0.00 and a cp of the COM -- the same disagreement
           #560 caught between a row's columns, one printf earlier -- so the audit
           waits, exactly as the beta gate above waits for a real sideslip. */
        const bool dumping = aeroDump == 1 && lastDragAlphaValid;
        /* #1105: the crossflow half of this same audit prints from inside the pass below,
           where its numbers are BUILT -- see the "[ship] side" block. Same latching flag
           (aeroDump goes 1 -> 2 -> 1 as the beta gate opens and closes), same substep, so
           the two audits describe one attitude. */
        /* The ship's silhouette BILL: the area the air is stopped by, the cd mean
           over that same area, and where it pushes -- all three from one place, all
           three cached per flow DIRECTION (speed and density multiply the force,
           they do not change its shape).
           A HIT projects nothing. A MISS falls back to the exact bill over the
           polygons this substep projects for itself, so a MISS cannot be wrong -- a
           HIT is only as right as the key that found it, and a mis-keyed cell that
           was already filled is invisible from here (#504: mutating the fold in
           drag.h leaves every flight case green; only tests/test_drag.cpp dies).
           The fallback is not free either -- a filling substep pays that exact pass
           plus up to kSilFillNodes node passes, and the budget only decides how
           quickly the cache stops being needed.
           A substep with no meaningful flow direction does not consult the chart at
           all -- the same test the AoA readout uses (lastDragAlphaValid).
           aeroFrame::valid only refuses v == 0, so a parked ship's jitter passes it,
           and warming the table with those angles spends fills on a direction this
           ship is not flying; the log then prints a concrete area for a row whose
           angle it has just dashed. The audit forces the exact pass either way,
           because its per-part columns do not exist on a HIT. */
        SilhouetteBill bill;
        std::vector<SilDumpRow> rows;
        bool fromChart = false;
        if(!dumping && lastDragAlphaValid) {
            fromChart = aeroSil.lookup(alpha, fr.beta, bill,
                                       &aeroSilPartVis, &aeroSilPartCdA,
                                       &aeroSilPartProj, &aeroSilPartCp,
                                       &aeroSilPartCdSupA);
        }
        if(!fromChart && (dumping || lastDragAlphaValid)) {
            if(dumping) {
                printf("[ship] compound mass %.1f  vrel %.1f m/s  alpha %.1f  beta %.1f  alt %.0f\n",
                       hull->mass, glm::length(vrel), alpha * rad2deg,
                       fr.beta * rad2deg, alt);
                rows.reserve(parts.size());
            }
            projectSilhouette(vhatS, aeroSilParts, aeroSilPartAtt,
                              dumping ? &rows : nullptr);
            if(lastDragAlphaValid) {
                aeroSil.fillAround(alpha, fr.beta, kSilFillNodes,
                                   [&](double na, double nb, std::vector<double> &pv,
                                       std::vector<double> &pcd, std::vector<double> &ppj,
                                       std::vector<glm::dvec3> &pcp,
                                       std::vector<double> &pcdsup) {
                                       // aeroRight, the same axis the KEY above was
                                       // measured against (#1225). Half-flipping the
                                       // pair would cache the mirror image.
                                       return billAtS(glm::transpose(sRot)
                                           * flowDirection(na, nb, aeroRight, up, nose),
                                           pv, pcd, ppj, pcp, pcdsup);
                                   });
            }
            /* #1090: the exact pass bills WITH its partition columns out, not only
               under the audit -- a MISS and a HIT now hand the same two columns to
               the parts below, one computed and one blended. (The audit's per-row
               visA reads the same array it always did.) #947 adds the third: each
               part's OWN projected shadow, so the crossflow discount below means
               the same thing on a HIT as on a MISS -- and cancels exactly on an
               exposed part, since credits and shadow come from one polygon. */
            aeroSilPartVis.assign(aeroSilParts.size(), 0.0);
            aeroSilPartCdA.assign(aeroSilParts.size(), 0.0);
            aeroSilPartCdSupA.assign(aeroSilParts.size(), 0.0);
            aeroSilPartProj.resize(aeroSilParts.size());
            for(size_t i = 0; i < aeroSilParts.size(); i++) {
                aeroSilPartProj[i] = polygonArea2(aeroSilParts[i]);
            }
            bill = silhouetteBill(aeroSilParts, aeroSilPartAtt,
                                  &aeroSilPartVis, &aeroSilPartCdA,
                                  &aeroSilPartCdSupA);
            /* #1106: the cp products, filled the same way on a MISS as they are
               blended on a HIT -- one spelling of "current per part", two ways of
               making it current. */
            aeroSilPartCp.resize(aeroSilParts.size());
            for(size_t i = 0; i < aeroSilParts.size(); i++) {
                aeroSilPartCp[i] = aeroSilPartVis[i] * aeroSilPartAtt[i].cp;
            }
        }
        const double A_ship = lastDragAlphaValid ? bill.area : 0.0;
        lastDragArea = A_ship;
        /* #945: the coefficient and the centre of pressure are weighted by the area
           each part contributes to the UNION, not by each part's own projected area.
           They used to be measured against different areas on purpose -- the force
           paying on the union while the cd mean leaned on whichever part presented
           the most material, hidden behind its neighbours or not. On
           mars_explorer_mk1 that vote was 366.7 m^2 wide against a 79.0 m^2
           silhouette, so the mean was mostly tanks arguing a cd the air cannot see.
           Crediting every strip of the silhouette to the upwind-most part that covers
           it makes the credits a partition of the area, so the denominator here IS
           the area the force is billed on and the two halves cannot drift apart.
           #635: WHICH anchors that air is actually paying for. The chart kept one
           bill per anchor SET per node -- cdNum at the subsonic anchors, cdNumSup at
           the supersonic ones -- because it is keyed on flow DIRECTION and Mach is not
           a direction. This is where the two become the one number the force bills,
           over the same 0.75..1.25 band the slope law (#543 A5) and the surface wave
           law (A5b) already own, so none of the three can disagree about where the
           regime starts. The join is LINEAR, and the per-part columns below take this
           same mix rather than their own, which is what keeps
           SUM(part CdA) == cdNumShip at any airspeed.
           The Mach is the free-stream one at the COM -- the same lastAirV / lastAirA
           the --drag-log row prints as Mach= beside Cd=, so that row closes by hand:
           take the printed Mach, read a part's two anchor sets, get the printed Cd.
           Deliberately not the cp's LOCAL Mach (which the #486 sweep can move): the
           hull bill is one number for one body, so its regime mix has to be one
           number too, and a mix that varied per part would break the identity above.
           The part card does NOT close the same way: it stamps lastFormMach, which is
           the flow at cp, so on a spinning hull the Mach beside a card's CdA is not
           the Mach that set its mix. Same for SideCdA. Both are the right sample for
           the force at that point and the wrong one for this join.
           For a part with no authored sup anchors the two sets are equal and this join
           is the identity. That is NOT the catalogue's state any more: most body parts
           declare the second set (#635), and the parts that do not are counted by name
           in tests/test_aerosweep.cpp rather than here. */
        const double hullMix = regimeMix(lastAirV * invAirA);
        const double cdNumShip = mixAnchor(hullMix, bill.cdNum, bill.cdNumSup);
        lastDragCd = (A_ship > 0.0) ? (cdNumShip / A_ship) : 0.0;
        /* The cp in the compound's own axes, which is the one frame every chart node
           shares; frame S is where it is used. Degenerate: no billed area, so act
           through the COM. */
        glm::dvec3 cp = com;
        if(A_ship > 0.0) { cp = sPos + sRot * (bill.cpNum / A_ship); }
        lastCpLever = glm::dot(cp - com, nose);   // + = cp ahead: AoA push diverges
        /* The hull's share of the airframe's form-drag cp (#455), weighted by the
           CdA this substep actually charges it -- the same product the force below
           is built from, not the sum of the parts' areas. */
        {
            const double hullCdA = drag_cd * lastDragCd * A_ship;
            formCdA += hullCdA;
            formCdArm += hullCdA * lastCpLever;
        }
        if(dumping) {
            aeroDump = 0;
            double sumProjA = 0.0, sumVisA = 0.0, cdNumOwn = 0.0;
            glm::dvec3 cpOffsetSum(0.0);   // area-weighted cp MOVE from #512 (audit)
            double cpOffsetMagSum = 0.0;   // the same offsets without cancelling (audit)
            const FlowPlane plS = flowPlane(vhatS);
            for(size_t i = 0; i < rows.size(); i++) {
                const SilDumpRow &rw = rows[i];
                sumProjA += rw.projA;
                sumVisA += aeroSilPartVis[i];
                cdNumOwn += rw.projA * rw.cd;
                const glm::dvec3 offS = sRot * (rw.cpOff2.x * plS.u + rw.cpOff2.y * plS.w);
                cpOffsetSum += rw.projA * offS;
                cpOffsetMagSum += rw.projA * glm::length(offS);
                /* #512: cpOff is how far this part's AREA sits from the bolt that
                   holds it -- the cp's arm per part. Zero means the hull is centred
                   on its mount and the mount says something; a third of a metre or
                   more means the mount is not where the drag pushes.
                   #635 caveat, before anyone reconciles this column with Cd=: the
                   per-row `cd` is the SUBSONIC anchor blend (SilDumpRow carries one
                   cd, taken at projection time), while the ship summary below prints
                   the regime-MIXED lastDragCd -- and its "(was ...)" pair is the
                   legacy own-area vote, a second axis of difference. Two ships' worth
                   of meaning in one delta; read the regime off the --drag-log Mach
                   before blaming the partition. */
                printf("[ship] %-16s m %7.1f fwd %6.2f right %6.2f up %6.2f"
                       " projA %5.2f visA %5.2f dep %7.2f cd %.2f liftA %.2f ctrlA %.2f"
                       " noseDot %5.2f cpOff %5.2f (f %6.2f r %6.2f u %6.2f)\n",
                       rw.name, rw.mass, rw.fwd, rw.right, rw.up, rw.projA,
                       aeroSilPartVis[i], rw.depth, rw.cd, rw.liftA, rw.ctrlA, rw.noseDot,
                       glm::length(offS),
                       glm::dot(offS, nose), glm::dot(offS, right), glm::dot(offS, up));
            }
            const glm::dvec3 rc = cp - com;
            /* The ship's cp MOVE from this fix, as a vector. Parts whose silhouettes
               lean opposite ways cancel: on the glider at a broadside tumble the
               capsule's area moves 0.23 m aft and the engine's 0.18 m forward, which
               is 0.06 m of average per-part offset and 0.004 m of actual cp. Quote the
               first to see which parts are wrong, the second to see what the ship
               feels. */
            const glm::dvec3 cpMove = sumProjA > 0.0 ? sRot * (cpOffsetSum / sumProjA)
                                                     : glm::dvec3(0.0);
            printf("[ship] cp moved by this fix: %.3f m (f %6.3f r %6.3f u %6.3f) of %.2f m2;"
                   " per-part offsets average %.3f m (mean of magnitudes)\n",
                   glm::length(cpMove), glm::dot(cpMove, nose), glm::dot(cpMove, right),
                   glm::dot(cpMove, up), sumProjA,
                   sumProjA > 0.0 ? cpOffsetMagSum / sumProjA : 0.0);
            /* SUM projA is the old vote, visA the new one: they sum to the same thing
               only when nothing hides behind anything else. cdOwn is what the mean
               used to be, next to the cd the force now pays. */
            printf("[ship] SUM projA %.2f  visA %.2f  unionA %.2f  cp fwd %.2f right %.2f"
                   " up %.2f  cd %.3f (was %.3f)\n",
                   sumProjA, sumVisA, A_ship, glm::dot(rc, nose), glm::dot(rc, right),
                   glm::dot(rc, up), lastDragCd,
                   sumProjA > 0.0 ? cdNumOwn / sumProjA : 0.0);
            fflush(stdout);
        }
        /* #486: the hull answers to the flow AT ITS OWN PLACE. Wherever cp sits,
           this airframe's rotation carries it through the air at w x (cp - com),
           and with the COM flow that sweep is invisible -- which left the largest
           area on most ships (35 m2 broadside on the jet) unable to react to a
           rotation at all. Rockets, capsules and cargo sleds are ALL hull, so this
           was the only damping they could ever have had, and they had none. That
           sweep term OPPOSES the rotation for either sign of the lever; what the
           lever's sign decides is the other half -- hull drag at an angle of attack
           pushes the nose back into the flow only with cp behind the COM (#454's
           static margin).
           The AREA stays keyed to the COM flow direction: #463's union needs one
           projection plane for the whole ship, so a per-point silhouette is not
           available here. That makes this a body-shape term with a local flow, not
           a surface -- a surface gets both (see the lift and control loops). */
        const LocalFlow lfCp = localFlow(vrel, w, cp - com, rho);
        const glm::dvec3 fdrag = dragForce(da, drag_cd * lastDragCd, A_ship,
                                           alt, lfCp.vp);
        if(glm::length2(fdrag) > 0.0) {
            const glm::dvec3 rcp = cp - com;
            ApplyForce(hull, rcp, fdrag);        // translation + (rcp x fdrag)
            moment += glm::cross(rcp, fdrag);
            ftotal += fdrag;
            /* #1387: this bill per unit q, for the Arm columns. dragForce is
               -vhat x (q_cp x cd x A) with q_cp the flow AT THE CP (lfCp, #486), so
               dividing it back out leaves cd x A in m2 plus the direction it acts in --
               exact, not an approximation, and the same per-q trick #1373 uses so the
               air's density cancels out of the lever. */
            if(lfCp.q > 0.0) {
                const glm::dvec3 fperQ = fdrag / lfCp.q;
                axialHullBill += glm::length(fperQ);
                axialHullF += fperQ;
                axialHullTau += glm::cross(rcp, fperQ);
                axialFormBill += glm::length(fperQ);
                axialFormF += fperQ;
                axialFormTau += glm::cross(rcp, fperQ);
            }
            // The overlay sees drag AT THE CENTER OF PRESSURE: that offset
            // IS the weathervane story.
            if(recordForceVecs) {
                /* The union's axial bill is not any one part's -- it is the shadow of
                   all of them -- so it spells itself instead of wearing a part name
                   the law does not have (#1353). One token, no space, so a reader can
                   split the field the same way it splits a def name. */
                lastForceVecs.push_back({ rcp, fdrag, kForceDrag,
                                          0.0f, false, "(bodies_union)" });
            }
        }
        /* #1090: the partition onto the PARTS. Both columns are this substep's --
           exact from the pass above on a MISS, blended from the chart's nodes on a
           HIT -- and this is the hook the part window's Form row reads and what a
           heating or stress law (#553's energy hook, exact per surface and zero
           for a body) is meant to grow into. The watt share splits the hull's own
           bill by credit: q x |vp| at the cp -- the very flow fdrag was built
           from -- times the global cd multiplier times this part's visible x cd,
           so the body parts' watts SUM to the hull's ALONG-FLOW drag power and an
           occluded part quotes 0 exactly the way it votes 0. Since #947 the hull
           also dissipates its crossflow normal force (q x sideCdA x |vp_perp| at
           each part), which is NOT in this trio -- these columns answer "what did
           the air pay pushing against this part's shadow", not total aero watts;
           a heating law that wants every watt has to add the side bill (#1104)
           and, since #1097, the body-lift bill (zero work against the part's own
           flow by construction, nonzero against the ground when wind moves the
           air underneath it).
           Only a billed substep writes; the pass-start sweep zeroes when there
           is no usable flow. */
        if(lastDragAlphaValid) {
            assert(aeroSilPartPtr.size() == aeroSilPartVis.size()
                   && aeroSilPartVis.size() == aeroSilPartCdA.size()
                   && aeroSilPartCdA.size() == aeroSilPartCdSupA.size()
                   && aeroSilPartCdSupA.size() == aeroSilPartProj.size()
                   && aeroSilPartProj.size() == aeroSilPartCp.size());
            const double qv = lfCp.q * std::sqrt(lfCp.vp2);
            /* #1114: the hull's whole bill and the flow it is struck in, BEFORE
               the split. lastDragCd x lastDragArea is the union cdA the loop
               below partitions, so lastFormWatts equals the sum of the
               formDragWatts columns -- and the part-window body cards publish
               one hull sample keyed on it (#1113 stamped q/Mach per part; that
               ship-level figure on Part was the #1114 disagreement in waiting). */
            lastFormWatts = drag_cd * lastDragCd * lastDragArea * qv;
            lastFormQ = lfCp.q;
            lastFormMach = flowMach(lfCp, invAirA);
            double sideArmCdA = 0.0;
            double bodyArmCdA = 0.0;
            /* #1373: the two aero families' force and torque, per unit q (m2 and m3, not
               N and Nm), so the floors below stay in area units and the air's density
               cannot move the quotient. The printed Arm is |torque| / |force|: the length
               the row's torque was bought with, where the signed Cp columns above print
               only dot(r, nose). NOT |sum(bill x r)| / sum bill, which is the obvious
               repair and the wrong one -- on the tanker broadside bed that reads 1.48 m
               where the torque says 0.042 m, because the spread lies along a flow it
               cannot turn. docs/aero.md carries the definition and the figures. */
            glm::dvec3 sideForce{0.0, 0.0, 0.0};
            glm::dvec3 sideTorque{0.0, 0.0, 0.0};
            glm::dvec3 bodyForce{0.0, 0.0, 0.0};
            glm::dvec3 bodyTorque{0.0, 0.0, 0.0};
            double bodyBillAbs = 0.0;  // sum of |body bill|, the body Arm's floor
            double jetCapture = 0.0;   // [m2] of intake the flow actually reaches (#1207)
            /* #1105: THE AUDIT ROWS PRINT AFTER THE LOOP, straight from the Part columns
               the loop just wrote -- the same floats the part window prints, so the dump
               and the card cannot disagree. What the ship columns never gave: `refused`
               is the fraction of the part's own shadow the union hid (the discount that
               keeps the axial and crossflow bills from charging one flank twice),
               `sideCdA` what that leaves it to lever sideways, `arm` the station SideCp=
               weights it by -- so "is my engine adding weathervane or stealing it?" is a
               sign and a multiplication, not a diff between two flights. A row at
               refused 0.00 / sideCdA 0.00 is one of #947's three declines: exposed (the
               axial bill already paid that flank), edge-on enough that its own
               projection collapsed -- refused then measures nothing -- or no authored
               drag_side. */
            for(size_t i = 0; i < aeroSilPartPtr.size(); i++) {
                Part *p = aeroSilPartPtr[i];
                assert(p->owner == this);   // the twin was rebuilt THIS pass; a
                                            // stale slot is the #1090 split bug
                p->formVis = (float)aeroSilPartVis[i];
                /* #635: the same hull mix the ship number used, so this column is
                   still a PARTITION of lastDragCd x lastDragArea -- the watts below
                   sum to lastFormWatts at Mach 6 exactly as they do at Mach 0.2. */
                const double cdA = mixAnchor(hullMix, aeroSilPartCdA[i],
                                             aeroSilPartCdSupA[i]);
                p->formCdA = (float)cdA;
                p->formDragWatts = (float)(drag_cd * qv * cdA);
                /* #1207: how much of this part's own shadow the union let the flow
                   reach, measured off the same two columns the crossflow discount uses
                   below (own projection vs credited strips). For an air-breathing part
                   that is the honest half of its intake question: the mouth is 0.35 m2
                   of hole only if the air can GET to it, and a nacelle bolted behind a
                   fuel tank presents none. Read-only for now -- the engine still bills
                   its authored mouth -- and the row it feeds ([drag] JetA=) is what
                   makes the exposure law #1207 wants measurable instead of argued.
                   The proxy is stated in part.h: the union pass knows whether a PART is
                   upwind-most, not where on the part the hole is. */
                if(p->def != nullptr && p->def->jet_intake_area > 0.0) {
                    const double frac = (aeroSilPartProj[i] > 1e-9)
                        ? std::min(1.0, aeroSilPartVis[i] / aeroSilPartProj[i])
                        : 0.0;
                    p->jetMouthFrac = (float)frac;
                    jetCapture += frac * p->def->jet_intake_area;
                }
                /* #947: THE CROSSFLOW NORMAL FORCE. The union bill charges a part
                   only where the air MEETS it; a body hidden behind another along
                   the flow was billed nothing at all -- not for its frontal disc
                   (correct, the air never reaches it) nor for the length of flank
                   the air slides along (wrong: a cylinder in crossflow makes a
                   normal force proportional to L x D, and a stacked rocket has
                   nothing aft pushing back, so the hull lever pointed the nose
                   further into the flow: CpL +3.7 m on the ascending
                   mars_explorer_mk1). This pays the missing half, per part, at the
                   part's own mount:
                     F = cn x q x (side strip) x (fraction of its shadow refused)
                   -- strip from the mesh box (drag.h::sideStripCdA; 2 L D
                   sin(alpha) for a round body, so the sin kernel is in the
                   geometry and not multiplied twice), discounted by visible/ownProj
                   from this pass's columns. The discount is the anti-double-count:
                   an exposed part already paid its flank in the axial bill (its
                   shadow, at the cdSide share of partCd), so it nets nothing here
                   -- both columns come from the same polygons and blend with the
                   same weights, so the cancellation survives a chart HIT too. It
                   cancels to WITHIN the sum order, not bit-exactly: ownProj is a
                   shoelace of the part polygon while visible is the union's strip
                   sum of it, and the two can disagree by ~1e-16 of area. The
                   refused-fraction floor (ownProj - visible > 1e-12 x ownProj)
                   is what turns that residue into nothing
                   rather than a noise-sized bill whose lever (a ratio of two
                   noises) would print as a plausible arm in the log.
                   cn reuses the authored drag_side (a broadside cylinder's drag
                   coefficient IS its normal-force coefficient); the direction is
                   the flow-perpendicular component of the part's own axis,
                   opposing how the part slides sideways through the air. Like the
                   surfaces (#483), this answers the flow AT THE PART -- pitch and
                   yaw rotation sweep each flank through the air, and a distributed
                   normal force finally damps that swing the way fins do. Since #635
                   it reads that anchor MIXED across the regime band, like every body
                   CD this pass bills -- not like #1097's body_lift, which has no
                   regime law yet, so the #1107 lift/drag pair (BodyCdA against
                   SideCdA) stays quoted at the SUBSONIC anchors even here: if a family
                   authors *_sup, that pairing arithmetic has to be re-solved at the
                   regime being quoted rather than left behind. A broadside cylinder's
                   normal-force coefficient is precisely where Newtonian theory is most
                   trustworthy
                   above the sound bar (1.17-1.33 PHYSICAL measured over the shipped
                   meshes; the authored 0.8-1.1 subsonic is 0.96-1.32 once drag_cd
                   bills it, so the two halves of that comparison meet on one scale).
                   It is NOT merged into
                   CpL/FormCp: two perpendicular lines of action cannot
                   share one CdA-weighted lever, so the log gets its own
                   SideCdA=/SideCp= pair. Lateral occlusion (flanks shielded SIDE
                   ways, asparagus bundles) is knowingly unmodeled -- a second
                   projection pass, filed in the ticket as a follow-up. One honest
                   asymmetry: the block rides the hull's lastDragAlphaValid gate,
                   which reads the flow at the COM, because the same cached columns
                   need a valid AeroFrame to exist; a hull tumbling fast in nearly
                   still air damps through its surfaces (#483 asks only lf.vp2 > 0)
                   but bills no hull normal force. */
                if(p->def == nullptr) { continue; }
                const bool wantsSide = (aeroSilPartProj[i] > 1e-9)
                    && (aeroSilPartProj[i] - aeroSilPartVis[i]
                        > 1e-12 * aeroSilPartProj[i]);   // relative floor: exposed
                                                         // parts cancel to ~1e-16
                /* The difficulty scale spent ONCE, at the foot of this part's lift bill,
                   so the force below and the slope beside it read the same number: they
                   are one law differentiated (#1106's pair), and a knob that scaled one
                   would leave the log quoting a static margin the hull is not flying.
                   def->body_lift itself stays the authored fact -- the pair test and the
                   generator's band files read that, which is the point of the knob being
                   a runtime scale rather than a re-author. */
                const double blift = p->def->body_lift * hull_lift_scale;
                const bool wantsLift = (blift != 0.0)
                                       && (aeroSilPartVis[i] > 1e-9);   // m2, same
                                                                       // floor as
                                                                       // the proj
                                                                       // column
                if(!wantsSide && !wantsLift) { continue; }
                const glm::dvec3 ri = partPosS(p) - com;
                if(wantsLift) {
                    /* #1097: THE HULL'S OWN NORMAL FORCE -- the Shuttle's reentry
                       trim, the only lift a wingless hull can ever make. The law is
                       drag.h::bodyLiftForce: bodyLiftCdA (cl x visible x cos a)
                       times (axisW - uhat cos a); magnitude q cl visible sin a
                       cos a, zero axial, zero broadside, the authored SIGN picking
                       the side against the part's +z. The direction is
                       perpendicular to the FLOW -- deliberately NOT #947's perp,
                       which is perpendicular to the AXIS -- and it gates on the
                       VISIBLE fraction where the law below gates on the REFUSED
                       fraction: complementary gates on one polygon, NOT one shared
                       area measure (a strip and a silhouette are different numbers
                       for the same box), so a half-shielded opted-in part takes
                       BOTH bills at once and that sum is a decision, pinned in the
                       bench, not an accident. The kernel runs LIVE off the cached
                       visible column because on a chart HIT projectSilhouette does
                       not run.
                       #1106: it acts at the part's PROJECTED CENTROID, not the
                       bolt -- aeroSilPartCp / aeroSilPartVis is the per-part cp,
                       blended on a HIT exactly as the ship-level cpNum is, and the
                       weighted sum of the parts' copies IS that cpNum. The flow
                       sample moves with the force (#486's doctrine: force, lever
                       and flow answer one point; sampling at the bolt and pushing
                       at the centroid is the same class of error #486 fixed) --
                       and so does the vp2 gate: a spinning hull whose sweep
                       cancels the COM flow AT the bolt can now lift (or stop
                       lifting) where #1097 said the opposite. That is the
                       one-point consequence, not a regression. What
                       the projection cannot recover is the ALONG-FLOW component --
                       the centroid lives in the flow plane on the mount's station
                       (#512's caveat: ~0.1% of the sweep term for shipped hulls,
                       ~10% for a 4 m plate at 1 rad/s -- that figure was measured on
                       the pre-#1231 flat plate, 4.0 x 1.6 x 0.5 m; the chined hull
                       that replaced it spans the same 4.0 m and is 2.2 x 0.6 the
                       other way, so the same order holds, and nobody has re-measured
                       it). #947's side force keeps
                       its mount; moving that arm too is #513's family decision,
                       not this block's.
                       The slope of this same vector law folds into CLa/SM below
                       (hullSlope); Induced= and the #730 part stamps stay out --
                       body parts never join the SURFACE lift systems. */
                    const double vis = aeroSilPartVis[i];
                    const glm::dvec3 axisW = sRot * p->localRot[2];
                    /* wantsLift floors vis at 1e-9 m2, but it is the BLEND that
                       bounds the quotient, not the floor: the numerator is a
                       different column than the denominator, and only the
                       weights' non-negativity and unit sum keep
                       |sum w x vis x cp| <= max|cp| x vis. An auditor changing
                       the kernel needs that property, not the floor. */
                    const glm::dvec3 rCp =
                        (sPos + sRot * (aeroSilPartCp[i] / vis)) - com;
                    const LocalFlow lfL = localFlow(vrel, w, rCp, rho);
                    if(lfL.vp2 > 0.0) {
                        const glm::dvec3 uhat = lfL.vp / std::sqrt(lfL.vp2);
                        const BodyLiftF bl =
                            bodyLiftForce(blift, vis, drag_cd,
                                          axisW, uhat);
                        assert(std::isfinite(bl.bcda));
                        if(bl.bcda != 0.0) {
                            const glm::dvec3 flift = bl.fperq * lfL.q;
                            ApplyForce(hull, rCp, flift);
                            moment += glm::cross(rCp, flift);
                            ftotal += flift;
                            // The log column bills the MAGNITUDE line: bcda x
                            // sinA folds in the sin the product omits, so
                            // q x BodyCdA is the force's size the way q x SideCdA
                            // is #947's, and the lever below weights forces.
                            const double bill = bl.bcda * bl.sinA;
                            lastBodyCdA += bill;
                            bodyArmCdA += bill * glm::dot(rCp, nose);
                            // #1373: the family's own line of action, per unit q.
                            // fperq is flift with the q divided out, so this pair is
                            // the same force the hull just took -- direction included,
                            // which the scalar column above throws away -- at one q.
                            bodyForce += bl.fperq;
                            bodyTorque += glm::cross(rCp, bl.fperq);
                            bodyBillAbs += std::fabs(bill);
                            if(recordForceVecs) {
                                lastForceVecs.push_back({ rCp, flift,
                                                          kForceBodyLift,
                                                          0.0f, false,
                                                          p->def->name.c_str() });
                            }
                        }
                        /* #1106: this part's d(force)/d(hull alpha) per unit q
                           joins the stability pair -- the SAME vector law
                           finite-differenced over a tilted flow that made the
                           force above (drag.h::bodyLiftSlopePerQ, #454's
                           "ask the law" doctrine), over the FROZEN geometry
                           that function documents: visible AND the cp lever
                           both stay at this flow, because their alpha
                           derivatives are first order and out of the memo's
                           honest reach (#1090) -- both filed. Accumulated beside the
                           zero-force test, like the surfaces do: a hull at a=0
                           makes no force and has all the slope in the world. */
                        hullSlope.add(bodyLiftSlopePerQ(blift, vis,
                                                        drag_cd, axisW, uhat,
                                                        right),
                                      rCp, up, right);
                    }
                }
                if(!wantsSide) { continue; }
                const LocalFlow lf = localFlow(vrel, w, ri, rho);
                if(!(lf.vp2 > 0.0)) { continue; }
                const double vpl = std::sqrt(lf.vp2);
                const glm::dvec3 uhat = lf.vp / vpl;
                const glm::dvec3 axisW = sRot * p->localRot[2];
                const double refused =
                    (aeroSilPartProj[i] - aeroSilPartVis[i]) / aeroSilPartProj[i];
                /* #1105: the discount becomes a readout. The audit dump and the part
                   window need exactly this number, and deriving it anywhere else would
                   mean re-running the union -- and the one place the axial and
                   crossflow bills are kept from double-charging a flank. */
                p->sideRefused = (float)refused;
                const glm::dvec3 flowLocal = glm::transpose(sRot) * uhat;
                double hx, hy;
                p->def->meshHalfSpan(hx, hy);
                const glm::dvec3 dirPart{glm::dot(p->localRot[0], flowLocal),
                                         glm::dot(p->localRot[1], flowLocal),
                                         glm::dot(p->localRot[2], flowLocal)};
                const double unbilled =
                    sideStripCdA(hx, hy, p->def->meshHalfLength(), dirPart) * refused;
                const double cda = (unbilled > 0.0)
                    ? (drag_cd * mixAnchor(hullMix, p->def->drag_side,
                                           p->def->dragSideSup()) * unbilled)
                    : 0.0;
                if(cda > 0.0) {
                    const glm::dvec3 perp = uhat - axisW * glm::dot(axisW, uhat);
                    const double perp2 = glm::length2(perp);
                    if(perp2 > 1e-12) {   // sliding axis-first: no crossflow
                        /* #1105: written INSIDE both gates, beside the += it mirrors, so
                           sum(sideCdA) == lastSideCdA holds by construction and not by
                           luck of the fixture. A part 1e-6 rad off its own axis still has
                           strip area and refused shadow, so a write out by the other
                           #1105 line would publish a CdA for a force perp2 has just
                           rejected -- small, invisible at %.2f, and exactly the sort of
                           column that quietly stops adding up. refused, by contrast, is a
                           MEASUREMENT: it prints even where nothing was billed, which is
                           the whole point of the hides column. */
                        p->sideCdA = (float)cda;
                        // #1373: the same force split at the q, so the Arm pair below
                        // can carry the direction (which per part follows this part's
                        // own axis, NOT one shared crossflow direction) without
                        // inheriting the air density.
                        const glm::dvec3 fsidePerQ = perp * (-cda / std::sqrt(perp2));
                        const glm::dvec3 fside = fsidePerQ * lf.q;
                        ApplyForce(hull, ri, fside);
                        moment += glm::cross(ri, fside);
                        ftotal += fside;
                        lastSideCdA += cda;
                        sideArmCdA += cda * glm::dot(ri, nose);
                        sideForce += fsidePerQ;
                        sideTorque += glm::cross(ri, fsidePerQ);
                        if(recordForceVecs) {
                            lastForceVecs.push_back({ ri, fside, kForceSide,
                                                      0.0f, false,
                                                      p->def->name.c_str() });
                        }
                    }
                }
            }
            // kAeroBillResidue m^2, not > 0: real bills start around 0.01; anything under
            // the floor is sum-order residue, and arm/sum of two residues would print
            // one part's mount arm as a fabricated restoring lever (#947 review).
            lastSideCpLever = (lastSideCdA > kAeroBillResidue)
                ? (sideArmCdA / lastSideCdA) : 0.0;
            // Signed sum, so the floor is on |BodyCdA|; arm/sum of a near-cancelled
            // pair would print an arm at random (same reason as the SideCp floor).
            lastBodyCpLever = (std::fabs(lastBodyCdA) > kAeroBillResidue)
                ? (bodyArmCdA / lastBodyCdA) : 0.0;
            /* #1373: how long the lever IS, per family, beside the signed stations above.
               Cp is dot(r, nose): a station AHEAD of the COM, which is what a stability
               argument adds but is not the length a torque was bought with. Arm is this
               family's torque over its own force, so multiplying back by q gives that
               family's share of the row's |tau| -- when q is uniform across the family and
               its parts push the same way, both of which the per-part localFlow sweep
               (#483) and a couple-dominated pose can break. It is NOT a magnitude of the
               offsets: that counts the part of an offset lying ALONG the flow, which turns
               nothing, and on the tanker broadside bed reads 1.48 m where the torque says
               0.042 m. And no |Cp| <= Arm identity: the pair mostly agrees and separates
               with attitude (the one-hull fixture in tests/test_aerosweep.cpp at alpha -60
               prints BodyCp -1.00 against BodyArm 0.19). docs/aero.md carries the full
               definition and the measured figures; this is the accumulator's half. */
            const double sideNetF = glm::length(sideForce);
            const double bodyNetF = glm::length(bodyForce);
            assert(sideNetF <= lastSideCdA + 1e-9);
            assert(bodyNetF <= bodyBillAbs + 1e-9);
            /* The floors, and why the Arm dashes rather than reading 0.00 when they bite.
               (a) The same 1e-9 m2 RESIDUE floor the two Cp columns above use. A bill of
                   sum-order dust arms a quotient of dust: the two-hull polar of
                   e2e/cases/flight/1380-b bills BodyCdA 1.7e-16 at alpha 0 and that
                   quotient is 0.15 m -- a lever out of nothing. A RELATIVE floor alone
                   does not catch this, because a dust bill scales its own threshold down.
               (b) A RELATIVE floor on top of it: the quotient is over the NET force, and
                   it is a lever only while the family has one line of action. On the xr2
                   polar at alpha 0 / beta 0 / rate +1 rad/s the crossflow bills 0.595 m2
                   and only 0.262 m2 (44%) survives as a net force, so 2.197 m3 over that
                   prints 8.39 m of "lever" beside SideCp -1.91. Half the bill is the line,
                   and the line is a judgement rather than a gap in the data. Measured over
                   EVERY aero pass of three beds, net force over bill: 947-a's 96 214 passes
                   split 95 151 at 0.95 or better (max 1.0000) / 990 in between / 73 under
                   half (min 0.041); the tanker broadside bed's 8667 split 8602 / 37 / 28
                   (min 0.097); that xr2 polar's four unfloored rows sit 0.956..0.970 against
                   the floored row's 0.440. Substeps fill the continuum and most of them are
                   never printed, which is exactly why the answer is a DASH and not a number:
                   0.00 stays reserved for what it means -- this family's torque is nil
                   against its own force. Same precedent as lastStaticValid: surfaces that
                   cancel each other have no margin to quote and the log dashes it.
               lastSideCdA is the side family's sum of magnitudes (every term is
               non-negative), which the assert above pins; the body bill is SIGNED and can
               cancel, so its denominator is the separate sum of |bill|. */
            lastSideArmValid = armed(lastSideCdA, sideNetF);
            lastBodyArmValid = armed(bodyBillAbs, bodyNetF);
            lastSideArm = lastSideArmValid
                ? (glm::length(sideTorque) / sideNetF) : 0.0;
            lastBodyArm = lastBodyArmValid
                ? (glm::length(bodyTorque) / bodyNetF) : 0.0;
            /* #1207: m2 of air-breathing intake the flow actually reaches on this hull
               this pass -- each engine's authored mouth times its own exposure above.
               A shipped XR-2 quotes its full 0.35 m2 to the thrust law no matter that
               its nacelle sits behind pod and tank; this column is the same mouth asked
               where the air is, and it is what [drag] JetA= prints. Nothing bills on it
               yet: the exposure LAW is the half of #1207 that waits on #1236, because a
               rule that can take a flagship's engine away should not land on an
               airframe that is already flying in a 4.8 km limit cycle. */
            lastJetCaptureArea = jetCapture;
            if(dumping) {
                /* The rows the ship columns cannot give, read back off the Part columns
                   the loop above wrote -- the same floats the part window prints, so the
                   dump and the card cannot disagree. It prints HERE and not as two more
                   columns on the silhouette rows above because those rows run BEFORE this
                   pass, and the pass-start sweep has already zeroed these columns:
                   appended there, every one would print 0.00.
                   `arm` is metres ahead of the COM (+) along the nose, the same
                   weighting SideCp= uses; the force itself points with the part's
                   sideways slide, so the weathervane verdict is this row's sign times
                   that direction -- which is why no word is printed here claiming one.
                   The SUM line is the audit checking itself: the parts' sideCdA add to
                   the SideCdA= a --drag-log row prints for this same substep, so a part
                   the loop skipped shows up as a disagreement rather than a quiet zero. */
                printf("[ship] side audit, this substep: refused = fraction of the part's"
                       " own shadow the union hid; sideCdA = what that left it to lever"
                       " sideways (drag_side x strip x refused, and only where the part"
                       " slides across its own axis); arm = station SideCp weights by"
                       " (+ ahead)\n");
                double sumSide = 0.0;
                for(size_t i = 0; i < aeroSilPartPtr.size(); i++) {
                    Part *p = aeroSilPartPtr[i];
                    sumSide += p->sideCdA;
                    printf("[ship] side %-16s projA %5.2f visA %5.2f refused %5.2f"
                           " sideCdA %6.2f arm %6.2f\n",
                           p->def ? p->def->name.c_str() : "?",
                           aeroSilPartProj[i], aeroSilPartVis[i],
                           (double)p->sideRefused, (double)p->sideCdA,
                           glm::dot(partPosS(p) - com, nose));
                }
                printf("[ship] SUM sideCdA %.2f  SideCdA %.2f  SideCp %+.2f m\n",
                       sumSide, lastSideCdA, lastSideCpLever);
                fflush(stdout);
            }
        }
    }

    /* SURFACE FORM DRAG (#455): every part the hull union just refused pays here --
       on the planform its author declared rather than on whatever silhouette the
       mesh happens to throw at the flow, and AT ITSELF rather than at the hull's
       center of pressure. Three things change and they are one change:
        - the AREA is the planform (lift_area / control_area), the same number the
          lift law below is paid on. A wing edge-on is 0.4 m2 of mesh and 8 m2 of
          wing; the 8 is the one that means something, and charging the projection
          instead was the double bill this issue is about.
        - the COEFFICIENT is the plate's own shape drag (drag.h::surfaceFormCdA) read
          at the flow the surface itself stands in (#483): chordwise that is the
          authored profile cd, out of its plane the surface pays its planform as the
          plate it is, and spanwise it pays its edge (thickness x chord off the mesh
          box), which is #559 fixing #455's one-axis blend. There is deliberately no
          alpha-linear plate term here on top of the induced term below -- turning the
          flow downward is charged once, as inducedCd.
        - the PLACE is the mount, answering to w x r there. A surface the airframe
          rotates through the air therefore damps the rotation on its own; the hull
          term cannot do that for a surface, because it answers at one cp for the
          whole ship (#486). On the jet that is the difference between 15 m2 of
          stalled wing pushing on nothing and pushing 3 m off the roll axis. */
    {
        for(Part *p : parts) {
            if(p->def == nullptr) { continue; }
            const PartDef *d = p->def;
            /* The same predicate the two silhouette loops above use to SKIP this part:
               a part is charged as a body or as a surface, never as both, and the one
               function decides which. */
            if(!isAeroSurface(d->lift_area, d->control_area)) { continue; }
            /* One part, one area: shipdef.cpp refuses a part with both, so this is
               a choice between "lifting surface" and "steering surface", never a
               sum (#551 would merge those two laws, not this test). */
            const double ref = (d->lift_area > 0.0) ? d->lift_area : d->control_area;
            const glm::dvec3 ri = partPosS(p) - com;
            const LocalFlow lf = localFlow(vrel, w, ri, rho);
            if(!(lf.vp2 > 0.0)) { continue; }
            const double vpl = std::sqrt(lf.vp2);
            /* cd at the surface's OWN incidence, not the COM's: the sweep that
               makes this law damp a rotation also tilts the flow this part sees.
               The rotation matters twice over here. lf.vp is an S-frame vector and
               the plate's axes are as their author declared them, which are
               SHIP-LOCAL -- so the flow comes to them, not the other way round (the
               hull loop above does the same with vhatS = transpose(sRot) * vhat, and
               getting this backwards reads a ship's cd off its attitude relative to
               the world rather than relative to its own air: measured 0.633 against
               a true 1.000 on a jet flying dead straight down its own nose). */
            const glm::dvec3 flowLocal = glm::transpose(sRot) * (lf.vp / vpl);
            /* A plate has three ways to meet the flow and they are three different
               areas (#559): chordwise it pays its profile cd on the planform, out of
               its plane it pays the planform as a flat plate, and along its SPAN it
               pays the thickness x chord its mesh actually throws that way. Which of
               X or Y is the normal comes off the mesh box, so a wing (normal up) and a
               fin (normal sideways) both read honestly and a builder who authors the
               planform the other way round still gets the right shape drag. */
            const glm::dvec3 plateNormal = (d->meshNormalAxis() == 0) ? p->localRot[0]
                                                                     : p->localRot[1];
            /* #543 A5b: the same one-read-per-surface rule A5 used for the slope. This
               surface's Mach, its thickness ratio, and the wave cd that follows, spent
               ONCE on the two chordwise anchors below -- never on the broadside or edge
               share, because those are not a section meeting the flow chordwise. A
               subsonic surface pays nothing (waveCd is 0 under kTransonicMach), so
               every Kerbin golden in the battery is untouched by this line. */
            const double mach = flowMach(lf, invAirA);
            const double wave = waveCd(d->meshThicknessToChord(), mach);
            const double cda = drag_cd * surfaceFormCdA(
                ref, d->meshEdgeArea(),
                d->drag_forward + wave, d->drag_side, d->drag_backward + wave,
                glm::dot(p->localRot[2], flowLocal), glm::dot(plateNormal, flowLocal));
            if(!(cda > 0.0)) { continue; }
            const glm::dvec3 fprof = -(lf.vp / vpl) * (lf.q * cda);
            ApplyForce(hull, ri, fprof);
            moment += glm::cross(ri, fprof);
            ftotal += fprof;
            /* A CdA, like Induced= and Chute= on the [drag] line: not a force, and
               not this surface's force divided by the ship's q either (#483 gives
               each surface its own). */
            lastSurfCdA += cda;
            /* The watts that bill is taking from THIS surface (#730): q x CdA x the
               flow speed at the mount -- |fprof| x vpl, so it cannot disagree with the
               force two lines up. This is the one aero number the [drag] row cannot
               answer: a 16 m span puts its two tips metres apart in q (measured on the
               shipped skiff: 35 Pa vs 750 Pa), and the hull's silhouette is one
               ship-wide figure with no part to charge. Most of these watts end up in
               the wake rather than in the material, which is precisely why this row is
               a power and not a temperature -- an authored share is what a heat budget
               would need before it could spend them (#728). The induced half of the same
               bill joins per sample in applyInducedDrag, and the peak folds once both
               are in. */
            p->aeroDragWatts = (float)(lf.q * cda * vpl);
            /* #732: the row gate is the BILL, not the lift frame. A plate broadside to
               the flow has no usable lift frame -- partAero() refuses it, so the lift
               loop below never runs for this part -- while this block is charging its
               planform as a flat plate, which is the widest bill a surface ever pays.
               Quoting no row there left a hole in the claim the row exists to support
               (flight/730: add the parts back up and you get Profile= plus Induced=),
               and a part window on such a fin read "drag power -" at the moment it was
               spending the most. q and Mach need the flow, not the frame, so they come
               along; the ANGLE does not, because flow along a plate normal has no
               incidence rather than zero incidence, so this block simply never raises
               the angle flag. The later passes still call surfaceAlphaDegForReadout()
               for an unusable frame and get a bare 0.0 back; what discards it is
               stamping the flag from pa.valid beside it (drag.h calls quoting that 0.0
               "a lie", and it cannot tell the two apart on the number alone). */
            p->aeroQ = (float)lf.q;
            p->aeroMach = (float)mach;
            p->aeroValid = true;
            /* ... and it pushes HERE, which is the half the hull's cp never saw:
               a fin 3 m aft is a stabilizer whether or not the hull's own cp is
               anywhere near it. */
            formCdA += cda;
            formCdArm += cda * glm::dot(ri, nose);
            /* #1387: the same bill per unit q for the FormArm column. fprof is
               -vhat_local x (lf.q x cda), so |fprof / lf.q| IS cda -- the same number
               formCdA two lines up adds, which is what the family-membership assert at the
               quotient weighs. (This guard is narrower than that add: a surface with
               lf.q == 0 joins FormCp but not FormArm. Unreachable here -- the loop has
               already required vpl > 0, which implies q > 0. If a future law does bill a
               surface at zero q, nothing asserts it: the quotient's assert only refuses the
               other direction, so the two columns would describe sets differing by that one
               part, and only the ledger pins in flight/1387-a would show the gap.) Each
               surface is divided by its OWN q (#483), which is why "Arm x q x the bill
               column = that family's share of tauP" only closes when one q covers it. */
            if(lf.q > 0.0) {
                const glm::dvec3 profFperQ = fprof / lf.q;
                axialFormBill += cda;
                axialFormF += profFperQ;
                axialFormTau += glm::cross(ri, profFperQ);
            }
            if(recordForceVecs) {
                lastForceVecs.push_back({ ri, fprof, kForceSurfDrag,
                                          0.0f, false, p->def->name.c_str() });
            }
        }
        /* + = the airframe's form drag sits AHEAD of the COM (an angle of attack
           drives the nose further in), - = behind it (the weathervane restores).
           Hull and surfaces weighted by what each one pays, so a tail fin counts at
           its own arm instead of being averaged into a hull silhouette (#455). */
        lastFormCpLever = (formCdA > 0.0) ? (formCdArm / formCdA) : 0.0;
        /* #1387: how long those two axial levers ARE, the same quotient #1373 uses for
           the crossflow and hull-lift families. CpL=/FormCp= above are dot(r, nose), and
           this family's force points along the flow, so the station is mostly the offset
           that turns nothing -- see the accumulators above for the measured gaps (xr2
           polar: CpL +4.72 m against CpLArm 0.178 m). The other thing a station cannot
           say is whether a big pitch bill came from a long lever or a big force. On the
           tanker's posed polar (--sweep-mach=0.25 --sweep-alpha=0,15,30,45,60,75,90
           --sweep-beta=0), on its rate-0 rows from alpha 15 up, the axial family buys
           43..84% of tauP -- 20 238 of the alpha 60 row's 28 048 N m -- off a lever of
           0.045..0.244 m, because its force is 60..86 kN. And at alpha 0 that polar prints
           CpL +0.2076 m beside a CpLArm of
           4.25e-11 (0.00 at the row's 2 dp) and tauP 2.5e-06: the bill is real, its pitch
           moment is nil, and the printed 0 says exactly that (#1373's dash-versus-zero
           rule, now on the axial column). Two columns because two
           stations print: the union bill alone (CpLArm=, the family that acts at cp) and
           that bill plus every surface's own planform bill (FormArm=, the family FormCp=
           describes -- 0.178 against 0.113 on the xr2, because its wings pay). */
        const double axialHullNetF = glm::length(axialHullF);
        const double axialFormNetF = glm::length(axialFormF);
        assert(axialHullNetF <= axialHullBill + 1e-9);
        assert(axialFormNetF <= axialFormBill + 1e-9);
        /* The two above are the triangle inequality over the same terms, so they only
           bite on a NaN or an overflow -- kept because that is what an assert is for here.
           These two have teeth, in one direction each.

           axialFormBill <= formCdA: FormArm must be the lever of the SAME family FormCp=
           weights (hull union plus every surface's planform bill), so its per-q force sum
           can never exceed that ledger. A member pulled into the axial family that FormCp=
           did not bill -- a chute, a new force kind -- aborts here.

           axialHullBill <= axialFormBill: CpLArm's family (the hull union alone) is a
           subset of FormArm's, one accumulator site at a time. Dropping the hull's vector
           out of the Form set -- leaving two columns that are secretly the same family
           printed as two -- aborts here.

           What neither can refuse is a member dropped from the axial family while its bill
           stays: formCdA += is unconditional and this ledger needs q > 0, so a parked hull
           legitimately has axialFormBill = 0 against a nonzero formCdA (flight/560's
           parked-hull bed), and an equality assert would abort on it. That direction is
           pinned where it is observable instead: the "these are not one column" pins in
           flight/1387-a and the mixed-ship recompute in tests/test_aerosweep.cpp both go
           red when the planform term is dropped from the Form set. */
        assert(axialFormBill <= formCdA + 1e-9);
        assert(axialHullBill <= axialFormBill + 1e-9);
        lastCpLArmValid = armed(axialHullBill, axialHullNetF);
        lastFormArmValid = armed(axialFormBill, axialFormNetF);
        lastCpLArm = lastCpLArmValid
            ? (glm::length(axialHullTau) / axialHullNetF) : 0.0;
        lastFormArm = lastFormArmValid
            ? (glm::length(axialFormTau) / axialFormNetF) : 0.0;
    }

    // CHUTE drag (PartDef.chute_area): a FIXED Cd·A per chute. The deployed canopy is
    // not a collision shape, so it cannot join the hull's cd mean.
    double chuteMass = -1.0;   // walked once, at the first deployed canopy (#384): the
                               // hull's mass cannot move inside this loop, and a hull
                               // with no chute open pays nothing for it.
    for(Part *p : parts) {
        if(p->chute != ChuteDeployed || !p->isChute()) { continue; }
        // The canopy anchor (PartDef::chuteCanopyOffset): its offset from the COM is the
        // weathervane moment hanging the ship below it.
        const glm::dvec3 ri = partPosS(p)
            + sRot * (p->localRot[2] * PartDef::chuteCanopyOffset(*p->def))
            - com;
        // The flow AT THE CANOPY: vrel plus the rotation sweep (w x r). That sweep IS
        // the harness damping -- without it the restoring torque spins the ship up
        // without bound under its own canopy. Every other surface law now does the
        // same (#483); this one always has.
        const LocalFlow lf = localFlow(vrel, w, ri, rho);
        const double vpl = glm::length(lf.vp);
        if(vpl <= 0.0) { continue; }
        const double qpt = 0.5 * rho * vpl * vpl;   // from vpl, not lf.q: same flow,
                                                    // and a canopy descent is a chaotic
                                                    // baseline not worth moving by an ulp
        // Deployment limiter (kChuteAccelLimit): the canopy never pulls harder than
        // a_lim -- physical, and it caps the weathervane torque inside the substep's
        // stability envelope.
        if(chuteMass < 0.0) { chuteMass = getMass(); }
        const double area = std::min(p->def->chute_area,
                                     kChuteAccelLimit * chuteMass / qpt);
        const glm::dvec3 fchute = -(lf.vp / vpl) * (qpt * area);
        ApplyForce(hull, ri, fchute);            // translation + (ri x fchute)
        moment += glm::cross(ri, fchute);
        ftotal += fchute;
        if(recordForceVecs) {
            lastForceVecs.push_back({ ri, fchute, kForceChute,
                                      0.0f, false, p->def->name.c_str() });
        }
        lastChuteCdA += area;  // the EFFECTIVE (limited) area: the drag log
                               // then shows the limiter working.
    }

    // LIFT (per part): each surface lifts on its OWN area at its OWN position, in
    // its OWN frame (#453), against the flow AT ITSELF (#483) -- the angle a wing
    // is mounted at is incidence, not decoration, and a wing the body is sweeping
    // down through the air meets a tilted flow that its twin on the other tip does
    // not. The moment comes from the surfaces' distribution.
    /* #454: the derivative of that distribution -- see drag.h::LiftSlopeSum. Two
       dots and a cross per lifting surface per substep, riding a pass that is
       already paying for an atan2 pair and a flow composition there, and it is what
       lets the drag log answer "is this airframe stable" instead of guessing. */
    LiftSlopeSum npSum;
    for(Part *p : parts) {
        if(p->def == nullptr) { continue; }
        const PartDef *d = p->def;
        if(d->lift_area <= 0.0) { continue; }   // the frame is only worth building
                                                // for a surface that lifts
        const glm::dvec3 ri = partPosS(p) - com;  // surface's offset from the COM
        /* The rotation sweep, w x r, is the whole difference: a body turning at w
           carries this surface through the air, so its angle of attack tilts by
           atan(|w x r| / along-flow) and its twin's tilts the other way. The chute
           harness above has always done this and said outright that the sweep IS its
           damping; this is that term on the lifting law.
           What it does here is NOT one behaviour but three, all measured in situ on
           both shipped airframes (every aero substep: the moment this term ADDS over
           the old COM-flow law, dotted with w -- negative opposes the spin, positive
           feeds it):
             Below the stall the slope is positive, so the surface the rotation drives
             toward the stall peak gains lift and the one it pulls away loses it, in
             the direction that OPPOSES w. Damping. Jet: dM.w from -1 to -3885 W, peak
             at |w| = 2.64 rad/s flying 3.6 deg off the flow. Glider: down to -513 kW.
             (Both ships those figures were taken on were deleted in 725bc870, so
             every "the jet / the glider" in this comment is history rather than a
             repro -- tests/test_aerosweep.cpp is the harness that can be re-run.)
             Inside the deep-stall droop -- alpha past stallAngle, under 2x it -- the
             slope is NEGATIVE, so the surface the rotation pulls back toward the
             stall peak gains lift instead of losing it and the moment ALIGNS with w:
             the airframe feeds its own swing back in. Both ships pump there (jet
             dM.w up to +3080 W, glider up to +413 kW, and the pumping samples sit at
             |AoA| 27-41 deg, i.e. inside 20.1-40.1). Whether a shipped part should
             droop at all is a question, not a fact to pin; it is filed as #487.
             Past 2x stallAngle the curve is identically zero, so there is nothing to
             damp: every sample with |AoA| > 70 on either ship measures dM.w = 0.0.
             What recovers a ship from broadside is the hull's form drag (#486), not
             this term.
           Sizes, and they are small on the jet: at |w| up to 2.65 rad/s its lifting
           surfaces see at most 1.46 m/s of sweep (they sit about 0.55 m fore/aft of
           the pitch pivot, 3 m out along the span), while its rudders and elevators
           see up to 6.39 m/s -- and those make no lift at all, so their sweep moves
           their q, not their force. The glider, tumbling at |w| up to 5.28, sees
           16.2 m/s at its lifting surfaces.
           A body that is not spinning is bit-identical to the old law: w x r is
           exactly zero, so vp and qp come out of the same arithmetic as the vrel and
           v2 this loop used. */
        const LocalFlow lf = localFlow(vrel, w, ri, rho);
        const glm::dvec3 vp = lf.vp;
        const double qp = lf.q;                        // this surface's own q
        /* The mount in S: localRot is part-local, sRot carries it into the same
           frame the flow and the hull live in. One mat3 multiply plus two atan2
           per LIFTING part per substep -- not per part, which is why the
           lift_area test above comes first. The neutral point below pays two more
           tilted samples of the same thing per lifting part (drag.h::liftSlopePerQ
           takes this `pa` instead of sampling it a third time). */
        const glm::dmat3 mount = sRot * p->localRot;
        const PartAero pa = partAero(mount, vp);
        if(!pa.valid) { continue; }   // a mount with no usable axis lifts nothing
        /* #485: what this surface's law actually read, for the F4 overlay, the
           SURFACE window and the [surface] log. Recorded after the valid gate (an
           edge-on or axis-less mount quotes nothing rather than a stale angle) and
           before the zero-force test below -- a surface at alpha 0 is measured, it
           just is not pushing. Free: the angle and q are already in hand here, and
           Mach is one sqrt on a square the flow already computed. */
        p->aeroAlphaDeg = (float)surfaceAlphaDegForReadout(
            pa, surfaceReadoutFrame(p->localRot[1], shipLocalUp, shipLocalRight),
            up, right);
        p->aeroQ = (float)qp;
        const double mach = flowMach(lf, invAirA);
        p->aeroMach = (float)mach;
        p->aeroValid = true;
        p->aeroAngleValid = true;   // past partAero's gate above, so the angle is real
        /* #543 A5: THE ONE COMPRESSIBILITY READ. This surface's Mach, corrected
           slope, once. Everything downstream -- the neutral-point slope below, the
           lift force, and (in the control loop) the hinge force and #487's rate
           damping -- spends this number rather than the authored d->cl, so the
           regimes cannot disagree with each other the way three separate Mach
           constants would. drag.h::liftSlopeMach owns the shape and the band edges. */
        const double clq = liftSlopeMach(d->cl, mach);
        /* #454: this surface's contribution to where an alpha change puts the change
           in lift -- see drag.h::liftSlopePerQ for why the derivative is taken by
           tilting the flow rather than by weighting liftDir. Accumulated BEFORE the
           zero-force test below, on purpose: a surface at alpha 0 makes no force yet
           but has all the slope in the world, and the neutral point of a build is
           exactly the sum of those. A surface inside the stall droop contributes
           negatively, so the readout turns against the airframe at the same angle the
           airframe does (#487's band) rather than lying about it -- and where the
           surfaces stop agreeing with each other the pair dashes rather than quoting
           the average of a cancelled sum (drag.h::LiftSlopeSum::usable). */
        npSum.add(liftSlopePerQ(pa, mount, vp, d->lift_area, clq, d->stall_angle,
                                right),
                  ri, up, right);
        const glm::dvec3 flift = liftForce(qp, d->lift_area, clq, pa.alpha,
                                           pa.liftDir, d->stall_angle);
        if(glm::length2(flift) <= 0.0) { continue; }
        ApplyForce(hull, ri, flift);             // translation + (ri x flift)
        moment += glm::cross(ri, flift);
        ftotal += flift;
        lift_total += flift;
        if(recordForceVecs) {
            lastForceVecs.push_back({ ri, flift, kForceLift, p->aeroAlphaDeg,
                                      true, p->def->name.c_str() });
        }
        /* The price of that lift (#462) is billed per SYSTEM, after every surface
           has contributed (#556): the bill is CL_sys^2/(pi e AR_sys), and CL_sys
           needs the whole wing's lift. Park the sample and let applyInducedDrag
           price it -- see that function for the arithmetic. The comment used to say
           the term "follows any change to it" of the lift law; the sample carries the
           FORCE the law just made, so it still does. */
        aeroLiftSamples.push_back(
            { p, ri, vp, qp, d->lift_area, glm::length(flift), p->aeroSystem });
    }

    // Control surfaces: each steers ONE axis, driven by that axis's stick alone. The
    // force is the lift law with deflection in place of AoA (controlForce), applied at
    // the surface so its offset from the COM is the steering leverage.
    {
        lastControlDeflections.clear();
        int ctrlIndex = 0;  // the Nth control surface (disambiguates instances)
        for(Part *p : parts) {
            if(p->def == nullptr) { continue; }
            const PartDef *d = p->def;
            if(!d->isControlSurface()) { continue; }
            // cl_control if set, else the lift slope cl
            const double clc = controlCl(d->cl, d->cl_control);
            // pure controlAxisParams (pinned in test_shipload)
            const ControlAxisParams ax = controlAxisParams(d->control_axis);
            /* #426: THE ASK IS THE SOLVER'S, NOT THE STICK'S. The stick stopped
               wiring straight to a surface: three keys become one demanded torque
               (#425 D), actuateAttitude splits it over drums AND surfaces in one
               actuatorSolve call, and what comes back for this part is radians of
               COMMAND -- already in the authored sense, because the row it came from was
               built with controlDeflectionSign (#495), so it joins the trim and goes
               through controlDeflection below exactly as the stick used to. Two things
               this buys and one it costs, all deliberate:
               - any demand can reach any surface whose rig levers part of it, which is
                 the mix (#426). control_axis stays the label for WHICH KEY asks and
                 which axis decides the rig sign, not a wall on what the plate is for.
               - the same solve bounds what the plates can promise, so a law and a key
                 can no longer both ask a surface for its full travel (#420's shape).
               - and the plates answer nothing when the solver has no rows: no air, or
                 no q, or a rig the solver was right to skip. A hull sitting on the pad
                 used to throw its surfaces at nothing. "No air, no throw" is the
                 honest answer; if a builder wants a rig check, that is a display
                 feature, not a second physics wire.
            TRIM (#492) still joins the COMMAND, in the same units (fractions of this
            part's travel), which is what makes a mirrored pair and a canard take the
            same trim number and still torque the same way -- see drag.h::
            controlCommandFrac. */
            double ask = 0.0;
            for(const std::pair<const Part *, double> &sl : surfaceLat_) {
                if(sl.first == p) { ask = sl.second / d->max_deflection; break; }
            }
            const double cmd = controlCommandFrac(ask,
                                                  glm::radians(p->trimDeg)
                                                      / d->max_deflection);
            /* #1219: "no command" is not "no deflection" any more. A surface the solver
               let go still has to TRAVEL back to neutral at its hinge rate, so this
               cheap path fires only when the command is zero AND the hinge is already
               home; a returning plate pays for the flow frame and bills force at the
               angle it is actually standing in. */
            if(cmd == 0.0 && p->controlHinge == 0.0) {
                /* No command, no travel left to do, no force: controlForce is a
                   deflection law, so a surface nobody touched contributes exactly
                   nothing however the airframe is swinging. Skipped BEFORE the offset, the flow and the
                   mount frame, which is most of this loop's cost and, at shipped part
                   counts, mostly paid for surfaces sitting neutral. The surface index
                   still advances so a held pair keeps its numbering (flight/453 filters
                   on it), and controlDefl stays where its per-frame reset left it.
                   The test is against the COMMAND, not the stick: a trimmed surface is
                   commanded even with nothing held, and skipping it there would make
                   trim do nothing -- which is also why there is no dead band. Since
                   #426 `cmd` comes out of actuatorSolve rather than a key, and the
                   solve's answer for a surface it did not touch is exactly 0.0 (its
                   setpoint vector starts at zero and only a non-zero line share moves
                   it), so an exact compare stays safe. A dead band would swallow the
                   small trims that make an airframe fly level -- and now it would also
                   swallow a solver's small corrections, which is what a law near
                   attitude relies on. */
                if(recordSurfaceAero) {
                    /* #485: a NEUTRAL surface's own angle is exactly what #454's
                       alpha term and #487's pump band want to see, so when a readout
                       is open pay for the flow and mount frame this early-out exists
                       to skip. Only when one is open -- the hot path stays as cheap
                       as it was. */
                    const LocalFlow lf0 = localFlow(vrel, w, partPosS(p) - com, rho);
                    const glm::dmat3 mount0 = sRot * p->localRot;
                    const PartAero pa0 = partAero(mount0, lf0.vp);
                    p->aeroAlphaDeg = (float)surfaceAlphaDegForReadout(
                        pa0, surfaceReadoutFrame(p->localRot[1], shipLocalUp,
                                                 shipLocalRight),
                        up, right);
                    p->aeroQ = (float)lf0.q;
                    p->aeroMach = (float)flowMach(lf0, invAirA);
                    /* The angle is an assignment, not a merge: this is the pass that
                       answers it, and an unusable frame answers nothing. aeroValid
                       ORs, because the form block has already billed this part and its
                       row stays open either way (#732). */
                    p->aeroAngleValid = pa0.valid;
                    p->aeroValid = p->aeroValid || pa0.valid;
                }
                ++ctrlIndex;
                continue;
            }
            /* The force leaves along the SURFACE's own normal out of the flow (#453),
               not along a ship-wide direction. A v-tail's fin then pushes a pitch/yaw
               mix, and a fin mounted upside down pushes the way it is bolted rather
               than the way the pod points. The COMMAND axis below stays the ship's:
               the stick promises a ship torque, and the sign picks the deflection
               that delivers it whichever way the surface faces. On the old jet and
               glider at ZERO spin the total control force and moment are unchanged
               by that (pinned as geometry in test_drag.cpp's
               test_control_pair_frames -- the two ships themselves were deleted in
               725bc870): a fin and its twin, mounted 180 deg apart on the stack,
               flip their normals and their deflections together. */
            /* The flow AT THE SURFACE (#483), for the same reason the lift loop pays
               it: a body turning at w drags its surfaces through the air. On this jet
               the rudders and elevators see up to 6.39 m/s of sweep (a 3.65 m lever,
               against |w| up to 2.65 rad/s mid-swing). It changes three things here,
               and the magnitude is one of them: an actuated surface's q ranges 0.93
               to 1.07 of the COM's on the jet (0.85 to 1.11 on the tumbling glider)
               and, because a twin pair stands either side of the rotation axis, it
               moves UNEQUALLY -- so the pair's sideways forces no longer cancel, which
               is part of why this ship's max |Beta| over the 458 rows went 0.3 deg
               before #483 to 2.5 after. It also tilts the force DIRECTION (liftDir)
               and with it the sign of the leverage. The angle of attack DOES enter this
               law now (#454's other half, forty lines below), but the force is still
               gated on a non-zero command -- the `cmd == 0.0` early-out above -- so a
               surface nobody has touched makes nothing however it is swinging, and the
               alpha half only appears on a substep the solver asked for travel
               (tests/test_aerosweep.cpp::test_neutral_fin_alpha_gate pins that step:
               92 kN of side force for a command of 1e-12 rad). Note when the sweep is
               biggest: at the top of a 77 deg excursion the rate is near zero (a turning
               point), so the sweep is largest mid-swing, not where the angle looks worst. */
            const glm::dvec3 ri = partPosS(p) - com;
            const LocalFlow lf = localFlow(vrel, w, ri, rho);
            const double qp = lf.q;
            const glm::dmat3 mount = sRot * p->localRot;
            const PartAero pa = partAero(mount, lf.vp);
            /* #485, same as the lift loop. The law below still answers deflection
               alone -- recording the angle makes it visible, not load-bearing. */
            p->aeroAlphaDeg = (float)surfaceAlphaDegForReadout(
                pa, surfaceReadoutFrame(p->localRot[1], shipLocalUp, shipLocalRight),
                up, right);
            p->aeroQ = (float)qp;
            const double mach = flowMach(lf, invAirA);
            p->aeroMach = (float)mach;
            p->aeroAngleValid = pa.valid;
            p->aeroValid = p->aeroValid || pa.valid;   // the form bill keeps the row (#732)
            const glm::dvec3 forceDir = pa.liftDir;   // zero when the frame is unusable
            const glm::dvec3 about =
                (ax.aboutAxis == 0) ? right : (ax.aboutAxis == 1) ? up : nose;
            /* THE RIGGING IS THE MOUNT'S, NOT THE WIND'S (#495): which way a positive
               command swings this surface, and whether it swings it at all, is decided by
               mount[1] -- the direction a plate pushes at zero angle of attack, the same
               axis partAero measures alpha against and controlSurfaceVisualRot hinges
               about. Why the mount rather than partAero's live liftDir, and the two
               corners where that matters (a sign that flips mid-flight on an off-centreline
               mount; a rig whose push line runs through its pivot, now asked for NO travel
               rather than full travel with a sign the rig cannot decide), is carried by
               drag.h::controlDeflection -- which is where the measurements and the #508 and
               #509 pointers live. The call below is the whole implementation. */
            const double want = controlDeflection(pa, ri, mount, about,
                                                  ax.targetSign, cmd,
                                                  d->max_deflection);
            /* #1219: THE HINGE TRAVELS. `want` is where the law would put the plate if
               the hinge were infinitely fast; controlHinge is where its actuator can be
               this substep -- rate x h, never past the target. Before this the two were
               the same number, so a plate reached its stop in one substep: 18.01 deg in
               one 7.5 ms step on the spaceplane at cruise, ~2400 deg/s (#1219's probe).
               Both the force and the mesh read the slewed angle -- a plate cannot bill a
               force at an angle it is not standing in -- which is also why the return
               path above bills: the surface is deflected whatever the solver now wants.
               controlHingeRateMax is the witness, max |step| / h in deg/s, which
               --drag-log prints on the [ctrl] row and then clears: a 1 s row cannot
               otherwise see a 0.033 s slew at all. */
            const double before = p->controlHinge;
            p->controlHinge = hingeSlew(before, want, d->hinge_rate, h);
            const double stepRate = (h > 0.0)
                ? glm::degrees(std::fabs(p->controlHinge - before) / h) : 0.0;
            if(stepRate > p->controlHingeRateMax) { p->controlHingeRateMax = stepRate; }
            const double deflection = p->controlHinge;
            p->controlDefl = deflection;  // the mesh swing (Vehicle::Draw)
            lastControlDeflections.push_back({d, ctrlIndex++, deflection,
                                              p->controlHingeRateMax});
            /* deflection is 0 in three cases: an unusable frame, a rig with no lever
               about this axis (#495), or a returning hinge that reached neutral on this
               very substep -- either way there is nothing to bill, and the cl and force
               tests stay for a surface with no slope and one that makes no force anyway. */
            if(clc <= 0.0 || deflection == 0.0) { continue; }
            /* The surface's own stall_angle, the same droop a wing gets (#494's first
               half): a rudder turned 20 deg into the flow has separated, and the
               loader will not let a steering part ship without the number.

               #454's other half: a control surface answers its OWN angle of attack
               as well as the hinge. For a VERTICAL fin pa.alpha IS the sideslip
               (partAero measures about the plate normal, and a fin's normal is
               lateral), so a fin now weathervanes -- side force grows with beta and
               the tail swings back into the flow. That is what every player-built
               aircraft was missing: the fins only answered the pedal.

               A FLAP is different: it sits in a system that already carries a lifting
               planform (a wing), whose lift is billed from the same angle on that
               area. Adding the flap's own incidence there would count the trailing
               edge twice, so the term is gated on the system's liftArea (#556's
               grouping is what makes "is this a freestanding fin?" answerable). */
            const bool systemLifts =
                p->aeroSystem >= 0 && (size_t)p->aeroSystem < aeroSystems.size()
                && aeroSystems[(size_t)p->aeroSystem].liftArea > 0.0;
            const double aeroAngle = deflection + (systemLifts ? 0.0 : pa.alpha);
            const glm::dvec3 F = controlForce(qp, d->control_area,
                                              liftSlopeMach(clc, mach),
                                              aeroAngle, forceDir, d->stall_angle);
            if(glm::length2(F) <= 0.0) { continue; }
            ApplyForce(hull, ri, F);
            ftotal += F;
            /* #699: and this force is LIFT. It is perpendicular to this surface's own
               flow, charged on a control_area, and #494 below already bills it induced
               drag as if that were true -- so leaving it out of lift_total made the
               [drag] row's |L| a lift LAW's sum rather than the lift the air applies.
               (That bill adds the force's MAGNITUDE into a scalar system sum, which is
               its own inconsistency about a tab pulling against its wing -- #562. The
               vector sum here is the stricter of the two accountings.)
               Measured on a settled engines-off skiff glide: |L| 6042 N against 5350 N
               actually perpendicular to the flow, and the missing 691 N (12.9 %) is the
               12 deg elevator tab pulling DOWN -- the very thing trimming this hull.
               Every L/D read off |L| was that much high on exactly the rows where the
               airframe was flying well, and worse the more trim it needed. */
            lift_total += F;
            moment += glm::cross(ri, F);
            /* #599: the plate's ACTUAL say, from the same force Bullet just got, so
               the readout cannot quote a promise the air refused: it is 0 in vacuum and
               where a plate has no q, droops past stall_angle or sweeps through its own
               turn (#483, #494). Trim is part of the command, so a trimmed airframe
               spends here too -- which is what a player watching "what is turning me"
               wants. Only the CONTROLLED surfaces count; a fixed plate's lift is not
               steering. */
            attDel_.surfaces += glm::cross(ri, F);
            if(recordForceVecs) {
                lastForceVecs.push_back({ ri, F, kForceCtrl, p->aeroAlphaDeg,
                                          pa.valid, d->name.c_str() });
            }
            /* THE PRICE OF THAT DEFLECTION (#494), now billed per SYSTEM (#556). A
               steered surface turns the flow and pays induced drag for turning it,
               exactly as a wing pays for turning it up. Nothing billed it: until #492
               a deflection was a transient a player held for a second, but a trimmed
               airframe runs a standing 12-20 deg forever, and on skiff_trim the
               elevator pair downloads ~1.5 kN at cruise for a bill of exactly 0 N
               (both figures are the pre-#568 spindle hull's, whose tail stood half as
               far behind the CG; the shipped stack's Induced= totals 0.33 m2 once its
               phugoid damps).
               CL comes from the force the law JUST made, not from (alpha + deflection):
               the angle half of a tail's true angle of attack is already generated, and
               already billed, by the tailplane PART hanging next to the flap (the
               skiff's wing_r1h1, lift_area 2), so a cl*(alpha+delta)^2 bill would
               charge the same angle twice -- and would read zero bill at
               delta = -alpha, where the surface is pushing as hard as it ever will.
               Recovering it from F keeps the bill glued to the force: it vanishes with
               the command, is continuous through zero, and follows for free if the
               control law ever grows a hinge-effectiveness term (which would change F
               and thus this).
               #494 had to fold the tab's own downwash in alone, and recorded the cost
               of NOT folding it into the tail: the same skiff_trim state bills 0.24
               instead of 0.185 m2, ~35% more. With #556's grouping that fold-in is
               what happens -- geometry decides, not an authored linkage -- so an
               elevator whose chord touches its tailplane's now bills the tailplane's
               AR. Substitute controlForce's own F and the AREA cancels out of the
               charge:
                 bill = |F|^2 / (qp * pi * oswald * span_sys^2)
               so the only geometric knob is the SYSTEM's span, and the bill is
               QUADRATIC in the authority the surface has -- double a tab's cl_control
               and its price quadruples. */
            aeroLiftSamples.push_back(
                { p, ri, lf.vp, qp, d->control_area, glm::length(F), p->aeroSystem });
        }
    }

    /* #556: every surface that made lift or deflection this substep is in
       aeroLiftSamples; price the whole wing at once, along the flow each surface
       stands in (#483), at its own mount. */
    applyInducedDrag(hull, drag_cd, ftotal, moment, recordForceVecs);

    /* Both bills are in now -- the surface's form drag (charged where it was computed)
       and its induced drag (charged just above, per sample) -- so the peak folds once,
       here rather than at each write. #730. */
    for(Part *p : parts) {
        if(p->aeroDragWatts > p->aeroDragWattsPeak) { p->aeroDragWattsPeak = p->aeroDragWatts; }
        // #1113: the hull's credit rides the same fold, same single pass.
        if(p->formDragWatts > p->formDragWattsPeak) { p->formDragWattsPeak = p->formDragWatts; }
    }

    lastAeroForce = ftotal;
    /* #694: split that force about the air-relative flow -- L and D in the sense a
       glide ratio means, the perpendicular and along components of what the air ACTUALLY
       applies. The along half also carries the hull, profile, chute and induced terms
       (all along the flow, so they land in lastFlowDrag), and since #699 the control
       loop's deflection force reaches lift_total too, so on a hull whose surfaces agree
       about the flow this perpendicular half and |lift_total| ARE the same number:
       5350.2 N and 5350.18 N on the yardstick skiff's settled glide. They part company
       when the surfaces do not agree -- a fast pitch rate puts each part in its own flow
       (#483). vrel is the same flow AoA and Beta are measured in, and lastAirV > 0 here
       (the pass returned early at rest in air), so the division is safe. */
    const glm::dvec3 flowHat = vrel / lastAirV;
    const double alongFlow = glm::dot(ftotal, flowHat);
    lastFlowDrag = -alongFlow;
    lastFlowLift = glm::length(ftotal - alongFlow * flowHat);
    /* The same force on the HULL's axes, because the split above is about the FLOW and
       cannot answer a ground-handling question: at a couple of degrees of sideslip its
       perpendicular half is nearly all lift, so nothing on the --drag-log row said which
       way ACROSS the hull the air pushes (#1290's runway roll-away, #1136's pitch one).
       The same three axes AoA and Beta are measured against, so this rides on `aeroRight`
       rather than asking for the basis again: shipRot[0] is up x nose, the physical PORT
       side, and the aero angles already needed its negative. */
    lastAeroNose = glm::dot(ftotal, nose);
    lastAeroUp = glm::dot(ftotal, up);
    lastAeroRight = glm::dot(ftotal, aeroRight);
    lastLiftForce = lift_total;
    lastLiftVert = glm::dot(lift_total, com / r);
    lastAeroTorque = moment;
    /* #1106: the hull parts that opted in answer the pair too (see hullSlope in
       the Form section -- the same vector law, finite-differenced, visible
       frozen). LiftSlopeSum::add is the merge; dlabs keeps a hull that leans
       forward of its surfaces from cancelling a tail's slope into looking neutral
       (the dash rule, not the number). The hull terms ride whatever the Form
       section computed, chart HIT or MISS -- the miss path fills the same cp
       columns, and the hull-only bench reads the pair on a first flight
       because of it. They are absent only when the silhouette pass did not run
       at all (invalid alpha, no air); the pair is then the surfaces' alone,
       honestly. */
    npSum.add(hullSlope);
    /* #454: reported before the zero-force return below, because a ship flying at
       alpha 0 has no lift right now and still has a slope and a margin -- that is the
       whole point of these being derivatives. */
    lastLiftSlope = npSum.slope();
    /* A NaN here would print CLa=nan and the e2e parser would drop the whole tail, so
       the run would report a missing field rather than a broken one. */
    assert(std::isfinite(lastLiftSlope) && std::isfinite(npSum.dm));
    lastStaticValid = npSum.usable();
    if(lastStaticValid) {
        lastStaticMargin = npSum.margin();
    }
    /* THE PARTS WITH NO BILL OF THEIR OWN (#1353). The rows above name who paid and
       under which law; these name who did not get a row, which is the half an author
       arrives with: a part that shows up nowhere in the ledger looks unbilled, and
       until now the only way to find out why was to read this pass.
       The test is the pass's OWN per-part columns -- sideCdA (the crossflow bill, the
       one law that charges a hull part on its own account) and the surface wattage
       (the one column a surface's profile and induced bills both leave) -- each zeroed
       at the head of every substep and rewritten on a silhouette chart HIT as well as
       a MISS. Not formCdA: a part can hold a fat share of the axial bill and still
       have no row, because the union's axial force is billed once, at the centre of
       pressure, and never split. That is the common case this row exists for, and the
       cdA= field beside it is what says so.
       A deployed canopy counts as having its own row: it is not a collision shape, so
       all three columns stay zero while the chute law bills it. */
    if(recordForceVecs) {
        for(Part *p : parts) {
            if(p->sideCdA != 0.0f || p->aeroDragWatts != 0.0f) { continue; }
            if(p->isChute() && p->chute == ChuteDeployed) { continue; }
            lastSilentVecs.push_back({ partPosS(p) - com,
                                       p->def != nullptr ? p->def->name.c_str() : "?",
                                       aeroSilenceWhy(p),
                                       p->formCdA, p->sideRefused });
        }
    }
    if(glm::length2(ftotal) <= 0.0) { return lastAeroForce; }

    // Same spurious-torque cancellation as applyThrustForce / applyGravity.
    const glm::dvec3 dcom = comOffset();
    if(glm::length2(dcom) > 0.0) {
        ApplyTorque(hull, -glm::cross(dcom, ftotal));
    }
    return lastAeroForce;
}

/* Which route left this part unbilled (#1353), in the order the pass asks its own
   questions: projectSilhouette's chain (no body, no convex hull, stowed gear, not a
   body at all because it is a surface), then what the parts' own columns say about
   shadow and authored coefficients, then the one route left. A part can match several;
   the first match is the one the pass would have met first, and the rest sit behind it.
   This EXPLAINS the chain rather than replacing it -- it reads no flow, allocates
   nothing and cannot move a force -- but it is only as good as its keeping in step
   with projectSilhouette above, which is what tests for this row watch. */
const char *Vehicle::aeroSilenceWhy(const Part *p) const
{
    if(p->def == nullptr) {
        return "no part definition: the pass has no coefficients to price it with";
    }
    if(p->body == nullptr) {
        return "no collision body of its own: the silhouette law has nothing to project";
    }
    if(p->body->hullVerts.empty()) {
        return "its collider is not a convex hull, so the silhouette law has no verts (#947)";
    }
    if(gearHidden(p)) {
        return "stowed gear presents nothing to the air (#1305)";
    }
    if(isAeroSurface(p->def->lift_area, p->def->control_area)) {
        return "a lifting or steering surface whose own bills came out zero: no flow at "
               "its mount (#483), or authored with no drag anchors (#455)";
    }
    if(p->sideRefused > 0.999f) {
        return "the union hides all of it at this flow: nothing is left visible to bill (#945)";
    }
    if(p->def->drag_forward == 0.0 && p->def->drag_side == 0.0
       && p->def->drag_backward == 0.0 && p->def->body_lift == 0.0) {
        return "authored with no drag anchors and no body_lift";
    }
    /* The ordinary case on a hull, and the reason this row exists: an exposed part IS
       priced -- the cdA= beside this sentence is its share -- but it is priced inside
       the union's single axial force at the centre of pressure, which is one row and
       wears no part name. The crossflow law, the only one that charges a hull part on
       its own account, bills what the union HID; a part with nothing hidden has
       nothing for it to add (#945, #947). */
    return "exposed: its share of the axial bill rides the union's row, and the crossflow "
           "law has no hidden strip of it left to charge (#945, #947)";
}

/* The contact find the gear and leg loops share (vehicle.h). The ray hits the
   margin-inflated collision surface; the analytic fall-through agrees with it. */
bool Vehicle::groundContact(const glm::dvec3 &from, const glm::dvec3 &down,
                            double reach, double &dist, glm::dvec3 &hit,
                            glm::dvec3 &n) {
    if(groundRay(from, from + down * reach, hit, n, hull)) {
        dist = glm::length(hit - from);
        n = glm::normalize(n);
        return true;
    }
    if(m_parent != nullptr && frame->building == nullptr) {
        // Collision meshes only exist at max-LOD leaves; the analytic ground
        // is the fall-through for the gaps, offset by the terrain margin so it
        // agrees with the height a ray hits the collision mesh at. The margin
        // defaults to 0 (#1152), so raw terrain is a working surface for the
        // shipped suspension; raising OSP_TERRAIN_MARGIN past the wheel travel
        // makes the hulls ride as bump stops instead, which is how it behaved
        // at the old 0.5 m. Both knobs are read live, so this term and the
        // contacts they agree with move together.
        const glm::dvec3 radial = glm::normalize(from);
        dist = glm::length(from)
             - ((double)m_parent->GetTerrainHeight(glm::vec3(radial)) + terrainMargin());
        n = radial;
        hit = from - n * dist;
        return true;
    }
    // In a building bubble a missed ray is AIRBORNE (off the deck edge): the
    // planet's analytic surface is far below and reads nonsense in bubble
    // coordinates (#850).
    return false;
}

/* The multiplier one hull's whole strut group needs to stand at the designed ride
   (#1215, src/wheel.h::sizingFactor -- why the GROUP and not each strut is argued
   there). Weight is point-mass gravity at the hull COM as applyGravity computes it;
   the frame's centrifugal term is left out, 0.5% at Kerbin's equator, and the rule
   is a load floor, not a trim. Both ground loops AND --leg-log call this, so a log
   row can never drift from what the ground pass applied. The group is every strut
   the hull has, touching or not: a hull perched on one of four wheels is therefore
   sized for a quarter more than that one is carrying, which is the safe direction
   (the factor only ever raises a rate, never lowers it) and cheaper than finding
   out which struts are carrying by running their contact rays twice a substep. */
double Vehicle::strutGain() {
    assert(m_parent != nullptr && frame != nullptr);   // hullInWorld()'s own precondition
    double sumK = 0.0, shortest = -1.0;
    auto note = [&](double k, double travel) {
        sumK += k;
        shortest = shortest < 0.0 ? travel : std::min(shortest, travel);
    };
    for(Part *p : gearParts) { note(p->def->wheel_spring, p->def->wheel_travel); }
    for(Part *p : legParts) { note(p->def->leg_spring, p->def->leg_travel); }
    if(sumK <= 0.0) { return 1.0; }
    const double G = 6.674e-11;
    const glm::dvec3 com = get_center_of_mass();
    const double gLocal = G * m_parent->mass / glm::length2(com - frame->gravity_center);
    return wheel::sizingFactor(getMass() * gLocal, sumK, shortest);
}

/* --ground-log (#1260): one row per contact per SUBSTEP, printed from inside the loops
   that compute the force. --leg-log answers where a wheel is; this answers what it is
   pushing with, which is the question every ground-handling bug asks first ("is it the
   strut, the tire, or the air?"). arm= is the patch offset from the hull COM in
   attitudeBasis()'s columns (so it reads the same whatever the heading) -- and its first
   term is along the hull's +X, the pilot's LEFT, exactly as tick.cpp's tauR/tauP/tauY
   have to translate. So arm=[-0.78 ...] is the STARBOARD main, not the port one; reading
   it the other way round puts a roll-away on the wrong wheels.
   Fn=/Ft= split the force along the contact normal and the ground plane.
   One row per contact per substep is a lot of text on purpose: a ride that pins a wheel
   for two substeps is the interesting case, and the flag is meant to be grepped, not
   read. t= is the SUBSTEP's clock (tick.cpp tSub), not the frame's, so consecutive
   substeps are h seconds apart; stamping them with g.time would print four rows at one
   instant, which is the one thing the flag exists to separate.
   roll=/pitch=/yaw= resolve that contact's torque on the hull's OWN axes using the same
   vocabulary the [attlog] rate already uses (#571): roll about nose, pitch about right,
   yaw about up. Matching spellings matter, because a ground-handling argument gets tested
   by putting these moments next to the attitude rate -- two vocabularies would make a
   rolling hull read as a yawing one.
   slip= is |contactVel| in the ground plane: the speed of the HULL at the patch, which is
   what the tire law is asked to arrest, not a skid meter. A wheel rolling freely reads its
   full ground speed there (23 m/s down the runway) and a parked one reads 0; only the
   force the slip produces says whether the tire is gripping or sliding.
   gap=/drawgap= are [leglog]'s two faces measured on the SAME ray the force law used, and
   gap= is RAW while comp= is not: compression arrives here already clamped to
   kStopMax x travel, so once a strut is solid on its stop comp= cannot say how much FURTHER
   it went -- and that is exactly the regime where the drawn wheel can sink below the deck
   (#1268). gap= is travel minus the unclamped stroke, so it keeps counting past solid;
   drawgap= is what the player sees under the wheel, and it is the column that turns "the
   plane clips into the runway" (#1216) from an impression into a number per substep. Its
   slide uses the CLAMPED compression on purpose, because that is what Vehicle::Draw offsets
   the mesh by (p->strutComp): past solid, the drawn face stops descending while gap= does
   not, and the difference between them is the depth of the clip.
   Two caveats, both inherited from [leglog]. These run ALONG the strut -- the ray follows
   the part's +Z -- so on a splayed mount neither is a vertical clearance. And the bottom
   here is the AUTHORED wheel_radius/leg_foot that the ray was aimed with, where [leglog]
   measures from the collision hull's lowest vertex; the shipped gear (0.35) and leg (0.05)
   parts agree exactly, so the two logs are comparable today, and a part authored otherwise
   would make them differ by exactly that much. */
static void logGroundContact(double t, Vehicle *v, Part *p, const char *kind,
                             const glm::dvec3 &rel, const glm::dvec3 &n,
                             const glm::dvec3 &F, double compression, double slipM,
                             double gap, double drawgap) {
    const glm::dmat3 b = v->attitudeBasis();   // columns [port, up, nose]
    const glm::dmat3 toHull = glm::transpose(b);
    const glm::dvec3 arm = toHull * rel;
    const glm::dvec3 tau = glm::cross(rel, F);
    printf("[grndlog] t=%.3fs ship=\"%s\" %s uid=%llu arm=[%.2f %.2f %.2f]"
           " n=[%.3f %.3f %.3f] Fn=%.0f Ft=%.0f roll=%.0f pitch=%.0f yaw=%.0f"
           " comp=%.3f gap=%.3f drawgap=%.3f slip=%.2f\n",
           t, v->displayName().c_str(), kind, (unsigned long long)p->uid,
           arm.x, arm.y, arm.z, n.x, n.y, n.z,
           glm::dot(F, n), glm::length(F - n * glm::dot(F, n)),
           glm::dot(tau, b[2]), glm::dot(tau, b[0]), glm::dot(tau, b[1]),
           compression, gap, drawgap, slipM);
}

/* The ground reaction on the gear wheels and landing legs (src/wheel.h). Per
   contact: ray down the strut/leg axis to the ground (groundContact), then the
   spring + tire force applied at the patch -- the gear rolls and brakes on
   demand, the leg stands with the brake held on. A no-op for a hull with
   neither. Forces accumulate on the one body like aero and thrust; nothing
   integrates until physics_tick. logAt >= 0 is the --ground-log gate (#1260): the
   substep's timestamp, carried in because the loops are the only place the force
   exists. */
void Vehicle::applyGroundForces(double h, double logAt) {
    /* Stowed (#1305): the wheels and footpads are out of the collision compound, so
       a spring force at their mounts would hold a hull up on struts nobody can see.
       gearParts/legParts stay complete across a stow (they answer "what gear does
       this hull carry"), so the latch is checked once, here, rather than in each
       loop below. */
    if(gearStowed) { return; }
    if((gearParts.empty() && legParts.empty()) || hull == nullptr || !hullInWorld()) { return; }
    /* h is the substep the tire force is held for, and the momentum clamp below
       divides by it. The caller is the substep loop (tick.cpp), which cannot
       reach here with h <= 0; asserted rather than guarded, because a zero h that
       silently turned the clamp off is the failure this function exists to
       prevent (#770). Same contract as applyThrust's assert two neighbours away. */
    assert(h > 0.0);
    const glm::dvec3 com = get_center_of_mass();
    const glm::dvec3 vel = GetVelocity(hull);
    const glm::dvec3 omega = GetAngVelocity(hull);
    /* The load the REST of this substep put on the hull, for the static hold
       (src/wheel.h, #1184). tick.cpp runs gravity, control and air before this
       call and integrates after it, so Bullet's accumulator is exactly that
       list. Read ONCE, here: both loops below ApplyForce into that same
       accumulator, so a read inside either one would have the ground cancel its
       own hold.
       Split across every contact the hull COULD hold with, not the ones that
       touched -- the same part-count habit the #770 clamps below use, though
       those divide gear and legs by separate denominators. A hull standing on
       three of four legs therefore holds 3/4 of the load and the rest keeps
       creeping; soft is the safe direction (over-holding moves a hull nothing
       pushed), but it is 1/n of the load, not a rounding error (#1194). */
    const size_t holders = gearParts.size() + legParts.size();
    assert(holders > 0);   // the early return above is what makes this true
    const glm::dvec3 holdShare = GetAccumulatedForce(hull) / (double)holders;
    /* A hull stands on its springs rather than on Bullet collision, which is where
       the ground law stops working (#1215): a spring can only ever push
       spring*travel, and past that the hull rests on the terrain instead -- 4.1 t of
       spaceplane reading to the player as a plane glued to the runway. So the GROUP
       rates itself to the weight. It is one multiplier for both loops because the
       hull is rigid and every strut compresses with it; at or under the designed ride
       it is exactly 1.0 and no shipped hull notices. */
    const double gain = strutGain();
    for(Part *p : gearParts) {
        const PartDef &d = *p->def;
        glm::dvec3 axle; glm::dmat3 pRot;
        partWorldPose(p, axle, pRot);
        const double R = d.wheel_radius, T = d.wheel_travel;
        // The suspension compresses along the strut (part +Z); the ray follows it.
        const glm::dvec3 down = -(pRot * glm::dvec3(0.0, 0.0, 1.0));
        const double reach = R + T + 0.2;   // a little slop past full extension
        glm::dvec3 hit, n;
        double dist;
        p->strutComp = 0.0;   // no ray, no load: the mesh hangs at full extension
        if(!groundContact(axle, down, reach, dist, hit, n)) { continue; }
        /* Not clamped at travel: past the free stroke the bump stop keeps working, which
           is the whole point of it (#1254) -- clamping here is what handed the rest of a
           firmer-than-1.3-m/s landing to Bullet collision. */
        const double compression = std::clamp((R + T) - dist, 0.0, wheel::kStopMax * T);
        p->strutComp = compression;   // what the mesh draws against (#1166); the law does not read it
        double spring = d.wheel_spring * gain, damp = d.wheel_damp * gain;
        if(compression <= 0.0) { continue; }   // airborne: no force
        /* The ground is stationary in the ship's frame: terrain and pads are
           static in the rot frame, and a balloon platform's deck is static in
           its bubble -- the only frame a ship touching it can be in (#850).
           Tire forces read the hull velocity directly. */
        const glm::dvec3 vRel = vel;
        // Rolling direction: the part's +Y laid into the ground plane. (Nose-wheel
        // steer turns this about the normal in stage 3.)
        const glm::dvec3 f0 = pRot * glm::dvec3(0.0, 1.0, 0.0);
        glm::dvec3 f = f0 - n * glm::dot(f0, n);
        if(glm::length2(f) < 1e-9) { continue; }
        f = glm::normalize(f);
        // Nose-wheel steer: turn the rolling direction about the ground normal by
        // the yaw demand (the same stick the attitude law reads), fading out with
        // speed so it cannot flip the plane at rotation. Only wheels authored with
        // wheel_steer turn; the mains keep rolling straight. Speed is relative to
        // the deck, so taxiing on a moving platform steers like taxiing on a pad.
        if(d.wheel_steer > 0.0) {
            const double taper = std::clamp(1.0 - glm::length(vRel) / 35.0, 0.0, 1.0);
            // +stick[2] is yaw right; rotAbout(up, +a, nose) turns the nose toward
            // up x nose = right, the same way the yaw torque does, so wheel and
            // rudder agree instead of scrubbing against each other.
            const double steer = stick[2] * glm::radians(d.wheel_steer) * taper;
            f = rotAbout(n, steer, f);
        }
        const glm::dvec3 rel = hit - com;
        wheel::Input in;
        in.compression  = compression;
        in.travel       = T;   // the bump stop's reference (wheel.h, #1254)
        in.compressRate = -glm::dot(vRel + glm::cross(omega, axle - com), n);
        in.spring       = spring;
        in.damp         = damp;
        in.normal       = n;
        in.forward      = f;
        in.contactVel   = vRel + glm::cross(omega, rel);
        in.brake        = brakesOn ? 1.0 : 0.0;
        in.push         = holdShare;   // the wheel answers a steady load across it,
                                       // and fore-and-aft only while braked (#1184)
        /* The momentum this contact may spend stopping the slip in ONE substep
           (wheel.h, #770). Measured at THIS patch -- a tangential push here also
           buys pitch, so the linear mass alone is too generous -- and divided
           across the gear the hull has, because the hull's momentum is one pot
           that every wheel would otherwise spend in full. The denominator is
           gearParts.size(), NOT this substep's contact count: gearParts is the
           larger of the two, so it is the softer clamp. Counting contacts gives
           the exact deadbeat budget, but only a second pass over the cached
           contacts knows how many there are, and the raycast would run twice. */
        const glm::dvec3 slip = in.contactVel - n * glm::dot(in.contactVel, n);
        const double slipM = glm::length(slip);
        const glm::dvec3 slipDir = slipM > 1e-9 ? slip / slipM : f;
        in.stopRate = impulseMass(hull, rel, slipDir)
                        / (h * (double)gearParts.size());
        /* The same budget along the strut (#862). n is the contact normal the
           force is applied along -- normalised in the ray branch, radial in the
           analytic one -- so impulseMass's unit-dir assert is satisfied by
           construction. Capping only the damper (wheel.h) leaves the spring,
           which is what holds the hull up. */
        in.normalStopRate = impulseMass(hull, rel, n)
                        / (h * (double)gearParts.size());
        const glm::dvec3 F = wheel::force(in);
        ApplyForce(hull, rel, F);
        if(logAt >= 0.0) {   // gap/drawgap off the ray, not off the clamped comp= (see above)
            const double gap = dist - R;
            logGroundContact(logAt, this, p, "gear", rel, n, F, compression, slipM,
                             gap, gap - wheel::visualSlide(T, compression, d.wheel_float));
        }
        if(recordForceVecs) { lastForceVecs.push_back({ rel, F, kForceGround,
                                                        0.0f, false,
                                                        p->def->name.c_str() }); }
    }

    /* Landing legs: the same contact law with the brake HELD on -- a footpad
       grips in every tangential direction (the friction circle caps the pair
       at mu*N either way). The part origin is the footpad centre; on a vertical
       parent at roll 0 the mating keeps the part's +Z vertical, so the ray runs
       straight down from the foot (a rolled or tilted mount rays down the leg
       instead, the gear's strut behaviour). No steer: a pad has no rolling
       direction. Like the gear, the contact face rides (travel - compression)
       above the ray hit -- a spring-only ride height, clear of the deck's
       collision margin, so the feet float by that much (#1072 ride height). */
    for(Part *p : legParts) {
        const PartDef &d = *p->def;
        glm::dvec3 foot; glm::dmat3 pRot;
        partWorldPose(p, foot, pRot);
        const double pad = d.leg_foot, T = d.leg_travel;
        const glm::dvec3 down = -(pRot * glm::dvec3(0.0, 0.0, 1.0));
        const double reach = pad + T + 0.2;
        glm::dvec3 hit, n;
        double dist;
        p->strutComp = 0.0;   // no ray, no load (as in the gear loop)
        if(!groundContact(foot, down, reach, dist, hit, n)) { continue; }
        const double compression = std::clamp((pad + T) - dist, 0.0, wheel::kStopMax * T);
        p->strutComp = compression;   // what the mesh draws against (#1166)
        double spring = d.leg_spring * gain, damp = d.leg_damp * gain;   // same group, same factor
        if(compression <= 0.0) { continue; }   // airborne: no force
        const glm::dvec3 vRel = vel;
        // wheel::force needs a non-degenerate in-plane axis; the part's +Y
        // laid into the ground plane serves (the pad does not roll along it).
        // A mount rolled so +Y meets the normal skips the contact, the gear's
        // same guard -- no fallback axis invented here.
        const glm::dvec3 f0 = pRot * glm::dvec3(0.0, 1.0, 0.0);
        glm::dvec3 f = f0 - n * glm::dot(f0, n);
        if(glm::length2(f) < 1e-9) { continue; }
        f = glm::normalize(f);
        const glm::dvec3 rel = hit - com;
        wheel::Input in;
        in.compression  = compression;
        in.travel       = T;   // the bump stop's reference (wheel.h, #1254)
        in.compressRate = -glm::dot(vRel + glm::cross(omega, foot - com), n);
        in.spring       = spring;
        in.damp         = damp;
        in.normal       = n;
        in.forward      = f;
        in.contactVel   = vRel + glm::cross(omega, rel);
        in.brake        = 1.0;
        in.push         = holdShare;   // a footpad holds in every tangential
                                       // direction (#1184)
        /* The momentum clamps, same pot as the gear (#770/#862), split across
           the legs. A hull with BOTH gear and legs touching spends slightly
           more than the one pot (two denominators); rare, and the softer
           clamp is the safe direction -- see the gear loop's note. */
        const glm::dvec3 slip = in.contactVel - n * glm::dot(in.contactVel, n);
        const double slipM = glm::length(slip);
        const glm::dvec3 slipDir = slipM > 1e-9 ? slip / slipM : f;
        in.stopRate = impulseMass(hull, rel, slipDir)
                        / (h * (double)legParts.size());
        in.normalStopRate = impulseMass(hull, rel, n)
                        / (h * (double)legParts.size());
        const glm::dvec3 F = wheel::force(in);
        ApplyForce(hull, rel, F);
        if(logAt >= 0.0) {   // the same pair, off the footpad the ray was aimed with
            const double gap = dist - pad;
            logGroundContact(logAt, this, p, "leg", rel, n, F, compression, slipM,
                             gap, gap - wheel::visualSlide(T, compression, d.leg_float));
        }
        if(recordForceVecs) { lastForceVecs.push_back({ rel, F, kForceGround,
                                                        0.0f, false,
                                                        p->def->name.c_str() }); }
    }
}

/* --leg-log (#1158). One row per suspension element, from the tick rather than
   the substep loop: re-run the SAME contact ray applyGroundForces uses and report
   where the part's own DRAWN bottom is relative to the ground. The contact face is
   read off the collision hull's part-local vertices (Body::hullVerts, the convex
   hull of the mesh) rather than the def's leg_foot / wheel_radius, so the gap
   cannot quietly disagree with what is drawn (both shipped parts agree today:
   leg -0.05 vs leg_foot 0.05, gear -0.35 vs wheel_radius 0.35). */
void Vehicle::logLegContacts(double t) {
    /* The same precondition applyGroundForces has: a hull that is not in the
       world has no ground to report against (a parked legged hull otherwise
       prints an 86 km "float", and partWorldPose would dereference hull).
       A stowed hull reports nothing (#1305): the row's whole point is where the
       part's DRAWN bottom sits above the ground, and there is no drawing. */
    if(gearStowed) { return; }
    if((gearParts.empty() && legParts.empty()) || hull == nullptr || !hullInWorld()) { return; }
    const std::string name = displayName();
    auto row = [&](Part *p, const char *kind, double travel, double flt,
                   double spring, double damp) {
        glm::dvec3 origin; glm::dmat3 pRot;
        partWorldPose(p, origin, pRot);
        /* The drawn bottom, as the min over the hull verts. Missing geometry is
           skipped rather than reported as mesh=0.000: seeding the min with 0.0
           turns "no verts" (captureHullVerts only fills a btConvexHullShape,
           physics.cpp) into a plausible-looking gap measured from the part
           origin instead of from the rubber. Same guard applyShadowMapDrag's
           part loop uses (3977). */
        if(p->body == nullptr || p->body->hullVerts.empty()) { return; }
        double mesh = p->body->hullVerts[0].z;
        for(const glm::dvec3 &v : p->body->hullVerts) { mesh = std::min(mesh, v.z); }
        mesh = -mesh;
        const glm::dvec3 down = -(pRot * glm::dvec3(0.0, 0.0, 1.0));
        const double reach = mesh + travel + 0.2;
        glm::dvec3 hit, n;
        double dist;
        if(!groundContact(origin, down, reach, dist, hit, n)) {
            printf("[leglog] t=%.3fs ship=\"%s\" %s uid=%llu mesh=%.3f m gap=air travel=%.3f k=%.0f N/m c=%.0f N s/m\n",
                   t, name.c_str(), kind, (unsigned long long)p->uid, mesh, travel, spring, damp);
            return;
        }
        const double comp = std::clamp((mesh + travel) - dist, 0.0, wheel::kStopMax * travel);
        /* `gap` is the collision-relevant one: the nominal (undrawn) mesh bottom to the
           deck, which is what the strut has left of its travel. `slide` is how far the
           mesh is DRAWN down that axis and `drawgap` is what the player actually sees
           under the wheel (#1166) -- the two are only equal when slide is 0. Pinning both
           is what stops a future change silently re-welding them. */
        const double slide = wheel::visualSlide(travel, comp, flt);
        /* `sleeve` is read off Part::sleeveDrawn -- what the renderer HUNG there last
           frame -- not recomputed from the slide, so a strut that stopped wearing its
           sleeve reads -1 here instead of looking exactly like one that never needed it
           (#1302). -1 also covers a hull with no sleeve art (the landing leg) and a run
           that never painted (--no-paint). */
        printf("[leglog] t=%.3fs ship=\"%s\" %s uid=%llu mesh=%.3f m gap=%.3f m comp=%.3f m"
               " travel=%.3f slide=%.3f drawgap=%.3f sleeve=%.3f k=%.0f N/m c=%.0f N s/m\n",
               t, name.c_str(), kind, (unsigned long long)p->uid, mesh, dist - mesh,
               comp, travel, slide, dist - mesh - slide, p->sleeveDrawn, spring, damp);
    };
    /* k= and c= are the rates the ground pass is USING, so a hull that out-rates
       its catalogue strut shows the sized numbers here rather than ones the sim no
       longer applies (#1215). The c/k column pair is also how the damper rule is
       read: the sizing factor scales spring and damper together, where the
       intuitive sqrt(k) would shrink it as k grows. */
    const double gain = strutGain();   // the same call the ground pass makes
    for(Part *p : gearParts) {
        row(p, "gear", p->def->wheel_travel, p->def->wheel_float,
            p->def->wheel_spring * gain, p->def->wheel_damp * gain);
    }
    for(Part *p : legParts) {
        row(p, "leg", p->def->leg_travel, p->def->leg_float,
            p->def->leg_spring * gain, p->def->leg_damp * gain);
    }
}

void Vehicle::applyControlForces(double h) {
    /* The force overlay's per-substep clear lives in the tick.cpp substep
       loop (it feeds the aero + control appliers together); this override
       chain cannot skip it. */
    /* The RCS ring plans FIRST (#595): the translation the keys asked for owns the
       bells, and the capability walk in applyRotationForce prices pointing with
       whatever that left. Same reason rotation runs before thrust -- the per-substep
       order of these calls IS the priority order, not an accident of history. */
    rcsPlan();
    /* Rotation runs BEFORE thrust so the substep's TVC aim (tvcLat_, armed by the
       one allocator call) is set before applyThrustForce steps the actuators and
       pushes along them -- same-substep, no lag. */
    applyRotationForce(h);
    applyThrustForce(h);
    applyRcsForce(h);
}

Part * Vehicle::attitudeRef() const {
    return rootPart();
}

glm::dmat3 Vehicle::attitudeBasis() const {
    const Part *ref = attitudeRef();
    /* A hull with no parts has no axes to report; the identity is the honest answer
       and the drawers guard on it the same way they guard on a null controller.
       One partRot() rather than three partAxis() calls: partAxis(p, n) IS partRot(p)[n],
       so the axis-by-axis spelling solves the ship's frame S and composes this part's
       local rotation three times to arrive at one basis. */
    if(ref == nullptr) { return glm::dmat3(1.0); }
    return partRot(ref);
}

void Vehicle::applyRotationForce(double h) {
    /* The TVC aim is per-substep: cleared here, armed by the single allocator call
       below, consumed by applyThrustForce this same substep. */
    tvcLat_ = glm::dvec3(0.0);
    tvcCalls_ = 0;
    /* Same clear-and-assign discipline for the fin setpoints (#426): whoever asks
       gets an ask, whoever does not gets the plates back to neutral. actuateAttitude
       is not called at all when the demand is zero, so this is where the reset lives. */
    surfaceLat_.clear();
    /* And the ring's attitude ask, same clear-and-assign discipline (#595): whoever
       asks gets an ask, whoever does not gets no bell fired for pointing. Cleared
       here rather than in applyRcsForce because a substep with no attitude demand
       never reaches actuateAttitude at all, and an ask left over from the substep
       that did would drink hydrazine to hold a turn nobody is asking for. */
    rcsAttFrac.clear();
    /* And for the delivery record (#599): a substep nobody asked for shows 0 N m, not
       the last substep that was. The #648 EC bill clears here for the same reason, and
       it matters rather than being tidy: actuateAttitude is not called at all when the
       demand is zero, so a latched law that has ARRIVED (kill-rot on a hull that has
       stopped, a slew that has aligned) would otherwise keep paying the last substep that
       had an ask, for as long as the mode stays latched. */
    attDel_ = Vehicle::AttitudeDelivery{};
    wheelSpendWatts_ = 0.0;
    Part *ref = attitudeRef();
    /* ONE capability answer per substep (#594): the stick path, the slew law, the
       kill-rot law and the [slew] trace each used to ask attitudeAuthority() for a
       copy of its own -- a parts scan each time for the TVC levers and the drum
       axes, when everything in it except the power gate and the COM is unchanged a
       substep later. Everything below reads this one. */
    const AttitudeAuthority auth = attitudeAuthority();
    /* The frame the stick speaks, the frame the mixer aims in and the frame the
       pilot-vs-SAS policy masks in are ONE frame (#571): attitudeRef(), the root
       part, is also what AttitudeAuthority::stackAxis names. Key order is the
       stick's (roll, pitch, yaw); the senses match the old worldAxis sum: +nose,
       -right, -up. */
    const bool stickLive = ref != nullptr
        && (stick[0] != 0.0f || stick[1] != 0.0f || stick[2] != 0.0f);
    glm::dvec3 key[3] = {};
    if(stickLive) {
        /* partRot() is two Bullet quaternion round trips and this path runs per
           substep per hull, so the frame is only worth solving when a key is held.
           A hull with no key and no latched law asks for nothing below. */
        const glm::dmat3 axes = partRot(ref);
        key[0] = axes[2]; key[1] = -axes[0]; key[2] = -axes[1];
    }

    /* The pilot's demand. The stick is INTENT, not wiring (#425 step D): three keys
       become ONE demanded torque vector and actuateAttitude() is the only thing that
       decides who answers -- wheels, TVC, or both. It used to be two wires: this
       block drove the drums directly and applyThrustForce mixed the stick into the
       gimbals by hand, so the two actuators each took the stick at full rate and only
       a per-engine clamp sorted out the excess (#420). A wheel mounted on a tank's
       side is ROLLED 90 deg about the stack, so reading the stick in THAT part's frame
       swapped pitch and yaw: W yaws, A pitches.
       Each key is scaled by what the hull can actually bring to bear ABOUT its own
       axis, so a held key asks for full authority and no more. A multi-key hold is
       NOT normalized: it can over-subscribe a line, which is what #577 left alone on
       purpose -- the allocator, not the stick, is the physical bound.
       The power gate lives in those rows now: no EC, no wheel rows (#418) -- and no
       rows when the player has switched the drums off (#425 D-2), which is what makes
       a wheels-off hull route the same keys to the gimbals instead of going mute. */
    glm::dvec3 stickDemand(0.0);
    if(stickLive) {
        for(int k = 0; k < 3; k++) {
            if(stick[k] == 0.0f) { continue; }
            stickDemand += (double)stick[k] * attitudeTorqueAbout(auth, key[k]) * key[k];
        }
    }

    /* The law's demand, kept SEPARATE from the pilot's because the conflict policy
       (#421) decides per axis who gets it -- once they are one vector that question
       cannot be asked any more.
       Autopilot: one authority-bounded step of the slew/kill-rot law. It runs on ANY
       attitude authority -- wheels and/or TVC -- so a wheel-less ship (rcs_test,
       tvc_test) or an unpowered one still flies on its gimballed engines while they
       burn, and a ship with neither gets silence, not fake slewing (the #401 lesson:
       never promise a maneuver the hardware cannot deliver).
       The law STATES a demand rather than taking its own trip through the allocator:
       two trips double-bill the drums, because each call only hands the wheels its own
       share of what it was shown, so a latched kill-rot plus a held key on a 200 N m
       triad pushed -400 N m through drums rated 200 (#420). */
    glm::dvec3 lawDemand(0.0);
    if(slew == SlewKillRot) {
        lawDemand = killRotDemand(h, auth);
    }
    else if(slew != SlewNone) {
        lawDemand = slewDemand(slewTargetDir(), h, auth);
    }
    if(stickLive && sas_policy == SasStickOwnsAxis) {
        /* A held key owns its axis: take the law's component along that key axis away
           from it (the key axes are unit, so at full deflection this removes the
           component exactly). The law keeps the axes nobody is steering, so a prograde
           hold still corrects pitch while the pilot rolls. The reverse case -- a law
           whose error lies ALONG the steered axis -- is paused until the key comes up,
           which is what "the stick owns the axis" means. SasKeepsAsk skips this and
           lets the two sum, the pre-policy behaviour, pinned as the alternate end.
           The share is |stick| rather than all-or-nothing, so a key an inch off
           centre fades the law out by an inch instead of silencing a kN m ask with a
           touch. Keys only ever send +-1 today (tick.cpp), so nothing changes until
           analog input arrives; #598 asks the same question about how the stick mixes
           at partial deflection, and #421 still owes whether a linear crossfade is the
           right shape at all.
           One honesty note: this projects the law's TORQUE demand (I * dW / h), not
           its rate error, so on a hull whose inertia tensor is not diagonal in the key
           frame the leftover is not exactly "no ask about the unsteered axes". The
           leak is cross-axis and small; no shipped hull is asymmetric enough to show
           it, and #421 is where it gets settled if it ever matters. */
        for(int k = 0; k < 3; k++) {
            if(stick[k] == 0.0f) { continue; }
            lawDemand -= (double)std::fabs(stick[k]) * glm::dot(lawDemand, key[k]) * key[k];
        }
    }

    /* One DEMANDED torque per substep: whoever is asking adds to it, and
       actuateAttitude() answers it exactly once (#420). */
    const glm::dvec3 demand = stickDemand + lawDemand;
    if(glm::length2(demand) > 0.0) { actuateAttitude(demand, auth); }
}

/* The tick's release: no demand and no claim of having burned. The REQUEST goes
   with it, or a key released last tick keeps asking through this one.
   #1164's precision dim is released HERE as well, and the honest reason is the
   handover rather than the tick: the pilot block re-arms the dim from the key state
   EVERY tick, so for the hull the player owns a released Alt is already a full-authority
   tick with or without this line (measured -- deleting it leaves flight/1164-a green,
   which is why its release pin belongs to this comment and not to a claim that the line
   is what brings 120 N back). clearRcs is what covers the hulls the pilot block does NOT
   run for: releaseControl()'s handover -- #580's lesson that applyRcsForce runs for every
   live hull off the rails, not only the piloted one -- and the suit's disarm (eva.cpp).
   Without it, a hull that stopped being the active one would keep a third on its rings
   until something re-armed them. */
void Vehicle::clearRcs() {
    rcsDir = glm::dvec3(0.0);
    rcsRequest = glm::dvec3(0.0);
    rcsFiring = false;
    precision_frac = 1.0;
}

glm::dvec3 Vehicle::rcsWorldDir() const {
    if(glm::length2(rcsDir) < 1e-12) { return glm::dvec3(0.0); }
    const Part *ref = attitudeRef();
    if(ref == nullptr) { return glm::dvec3(0.0); }
    const glm::dvec3 d = rcsDir.x * partAxis(ref, 0)
                       + rcsDir.y * partAxis(ref, 1)
                       + rcsDir.z * partAxis(ref, 2);
    return glm::normalize(d);
}

Part * Vehicle::firstRcsPart() {
    for(Part *p : parts) { if(p->isRcs()) { return p; } }
    return nullptr;
}

/* Log label for a BELL (part-local): "+Z"-style, the axis of the biggest
   component -- the nozzle that fired, NOT the force: [rcs] thrust acts along
   the OPPOSITE of the label. Authored bells are axis-aligned today; a
   diagonal one still labels by its dominant axis. */
static std::string nozzleTag(const glm::dvec3 &d) {
    const int ax = (std::fabs(d.x) >= std::fabs(d.y) && std::fabs(d.x) >= std::fabs(d.z)) ? 0
                 : (std::fabs(d.y) >= std::fabs(d.z)) ? 1 : 2;
    const char letters[3] = {'X', 'Y', 'Z'};
    const double comp[3] = {d.x, d.y, d.z};
    return std::string(comp[ax] >= 0.0 ? "+" : "-") + letters[ax];
}

/* THE BELL LIST, from the live geometry (#428's model, unchanged by #595). Split out
   because two demands now need it in one substep and it must be walked once: the
   translation solve (rcsPlan) and the capability walk (attitudeAuthorityRows, which
   reuses what is already fresh -- see rcsNozFresh_). */
void Vehicle::enumerateRcsNozzles() {
    /* Nozzle model (#428): authored dirs are the pods' BELL directions
       (exhaust rays, facing out of the exposed faces) in the part's LOCAL
       frame; the ship is pushed OPPOSITE a bell. rcs_thrust is PER nozzle.
       The enumeration buffers are members (rcsNoz...): this runs every
       substep and must not malloc. */
    std::vector<RcsNozzle> &noz = rcsNoz;
    std::vector<size_t> &nozPart = rcsNozPart;
    std::vector<size_t> &nozLocal = rcsNozLocal;
    noz.clear();
    nozPart.clear();
    nozLocal.clear();
    const glm::dvec3 com = comPos();
    for(size_t pi = 0; pi < parts.size(); pi++) {
        const Part *p = parts[pi];
        if(!p->isRcs()) { continue; }
        /* A rated part with no bells is authored garbage: the parts loader refuses
           it (#1120). Only an in-memory PartDef -- a test fixture -- can get here. */
        assert(p->def->rcsNozzleCount() > 0);
        const glm::dvec3 axes[3] = { partAxis(p, 0), partAxis(p, 1), partAxis(p, 2) };
        const auto addNozzle = [&](const glm::dvec3 &local, size_t localIdx) {
            glm::dvec3 d(0.0);
            for(int k = 0; k < 3; k++) { d += local[k] * axes[k]; }
            const double L = glm::length(d);
            if(L <= 1e-9) { return; }  // degenerate mount: drop that nozzle
            d /= L;
            // Reaction: a bell throwing gas along d pushes the ship along -d.
            noz.push_back({ -d, partPos(p) - com, p->rcsThrust(), nozzleTag(local) });
            nozPart.push_back(pi);
            nozLocal.push_back(localIdx);
        };
        // The one enumeration (PartDef::rcsNozzleDir): the authored dirs, in
        // order. Render walks the same slots for the plumes.
        for(size_t ni = 0; ni < p->def->rcsNozzleCount(); ni++) {
            addNozzle(p->def->rcsNozzleDir(ni), ni);
        }
    }
    rcsNozFresh_ = true;
}

/* THE RING, PART ONE: spend the bells on the TRANSLATION the keys asked for, and
   record how much of each bell that took (#595). This runs BEFORE the attitude walk
   on purpose -- that order IS the priority the ticket asks for: the player's
   translation demand owns the ring, and AttitudeAuthority::rcs rows are built from
   the capacity this left, so pointing the hull can never cost the player a maneuver
   they asked for with their hands. rcsScratch.c is per-nozzle usage as a fraction of
   rating, and it stays live until applyRcsForce spends it in the same substep. */
void Vehicle::rcsPlan() {
    // Reset the demand column: a substep with no translation key demands none.
    lastRcsCmd = glm::dvec3(0.0);
    enumerateRcsNozzles();
    const size_t N = rcsNoz.size();
    if(N == 0) { return; }
    if(glm::length2(rcsDir) < 1e-12) { rcsScratch.c.assign(N, 0.0); return; }
    const glm::dvec3 dirW = rcsWorldDir();
    /* #1067: the Systems dial rides HERE, on the demand -- never on the nozzle
       ratings below. Scale a rating and the attitude rows are priced with the
       same shrunken newtons (#595's first run learned that the hard way: 11x
       over-priced authority), while capping Fdem hands the LEFTOVER bell room to
       pointing and the fuel draw follows the firing sum pro rata.
       #1119: what it caps is now rcsReachableAlong(), the newtons this ring can
       deliver ALONG dirW, not a sum of per-pod ratings. The bells below are
       bounded one at a time, so crediting a pod once per box let one pod spend
       more than the ceiling allowed while |Fdem| stayed put (rcs_box_pair on two
       keys: cmd 120 N, box_r 102 N of 60 N bells). The ask is therefore
       direction-shaped now -- a diagonal reaches more than a cardinal on the same
       hull, and an axis the ring is thin on asks less than it used to. Bells and
       dirW rotate together, so a held key's ask does not jitter as the hull turns.
       The floor catches two different nothings: frac == 0 (the dial is off) and
       a direction outside every bell's cone, which the dot products leave at
       ~1e-14 rather than 0 -- without a floor that hull "burns" 1e-14 N, sets
       rcsFiring, and logs. Keeping it one Fmax test is what makes the dial's own
       zero-path (flight/1067-b) stay green whatever the geometry says.
       What the cap does NOT promise is DELIVERY along dirW: the solve fits the
       off-axis force rows and the torque rows as well, so a ring whose bells sit
       oblique to the asked direction lands short of its capped ask (see
       rcsReachableAlong, rcs.h). */
    const double Fcap = rcsReachableAlong(rcsNoz, dirW);
    /* #1164: precision_frac rides HERE, beside the dial, so Alt dims the same
       ceiling the Systems slider sets -- and only the ceiling. The shape floor
       below stays a Fcap test, so a dimmed hull still plans (the #1067 zero-path
       reasoning holds for the same reason). */
    const double Fmax = Fcap * rcs_thrust_frac * precision_frac;
    /* #1147: and the asked direction has to be one this ring can SERVE, not merely touch.
       A bell a hair off the axis projects a hair: the four radial bells of rcs_test's boxes
       reach ~1e-14 N along an authored axis, and a box mounted at 1e-7 rad -- a VAB rotate,
       a docking offset -- reaches 1e-5. The absolute 1e-9 N in the same test below lets that
       through, and the solve then has to price a 100 N bell against 1e-5 N of ask: on a ring
       whose only claim to the axis IS that hair it answers "no column is worth tolX", which
       is an empty active set. Cut it here instead, RELATIVE at 0.1% of this ring's own best
       bell, because hulls run from a 0.5 m pod to a station -- the same shape #679 chose for
       the torque rows, and pinned from both sides in test_the_hair_axis_cut_is_relative.
       It rides on Fcap (geometry) and never on rcs_thrust_frac, so the dial can throttle a
       real ask as far as it likes and still plan (flight/1067-b).
       What the shape is NOT is axis-aware: the bar is the ring's biggest bell, so a bell
       under 0.1% of its strongest sibling is silent along an axis only IT serves (measured
       on a two-box hull: a 0.07 N pod bell plans and delivers, 0.059 N does neither).
       Nothing shipped can hit that -- res/data/parts.json carries one RCS part at one rating
       (rcs_box, 60 N), so the floor is 0.06 N and a served axis is 1000x above it
       (flight/1119-b). Revisit the normalizer when the catalog grows a rating spread. */
    double bestBell = 0.0;
    for(const RcsNozzle &nz : rcsNoz) { bestBell = std::max(bestBell, nz.thrust); }
    if(Fcap < 1e-3 * bestBell || !(Fmax > 1e-9) || glm::length2(dirW) < 1e-12) {
        rcsScratch.c.assign(N, 0.0);
        return;
    }
    const glm::dvec3 Fdem = dirW * Fmax;  // authority on the key, dialed by #1067
    lastRcsCmd = Fdem;
    rcsAllocateInto(rcsNoz, Fdem, rcsScratch);
}

/* THE RING, PART TWO: fire what BOTH demands asked for -- the translation fraction
   rcsPlan settled and the attitude fraction actuateAttitude asked for (#595) -- in
   ONE fuel draw and ONE force pass. Summing here rather than solving both demands
   together is what keeps translation first: an attitude ask can never buy back a
   bell the keys are already using, because the rows it came from were priced with
   that bell already spent. */
void Vehicle::applyRcsForce(double h) {
    // Reset the log: a substep with no translation demand reports none.
    lastRcsNozzles.clear();
    lastRcsAch = glm::dvec3(0.0);
    // Likewise the plume slots: only nozzles FIRING this substep stay lit.
    for(Part *p : parts) {
        if(!p->isRcs()) { continue; }
        for(double &f : p->rcsFired) { f = 0.0; }
    }
    std::vector<RcsNozzle> &noz = rcsNoz;
    if(noz.empty()) { return; }
    /* Asked again here rather than reused from the enumeration: the COM is what Bullet
       arms every force with, and this is the half that applies them. */
    const glm::dvec3 com = comPos();
    /* Same substep as rcsPlan, which sized c to the bells it just enumerated (#595).
       If this ever fires, a caller moved the applier off the plan and the ring would
       spend last substep's fractions -- which is a bug, not a fallback. */
    assert(rcsScratch.c.size() == noz.size());
    const std::vector<double> &c = rcsScratch.c;

    /* The attitude ask gets what the translation LEFT, never more (#595). The rows it
       came from were priced with that bell already spent, so this is a no-op today;
       clamping rather than trusting it is what catches a solver that overruns a limit,
       which is #641's open question stated in the other direction. A clamped ask is an
       honest shortfall -- the hull turns less than the law asked -- never free torque. */
    if(rcsAttFrac.size() != noz.size()) { rcsAttFrac.resize(noz.size(), 0.0); }
    for(size_t i = 0; i < noz.size(); i++) {
        if(!(rcsAttFrac[i] > 0.0)) { rcsAttFrac[i] = 0.0; continue; }
        const double room = 1.0 - c[i];
        if(rcsAttFrac[i] > room) {
            assert(rcsAttFrac[i] <= room + 1e-9);
            rcsAttFrac[i] = (room > 0.0) ? room : 0.0;
        }
    }

    /* Fuel: hydrazine mono, flow from the FIRING thrust (drain-or-nothing,
       as the engines do it). BOTH demands pay into one draw: a bell that is
       pushing and turning at once drinks once (#595). */
    double fired = 0.0;
    for(size_t i = 0; i < noz.size(); i++) { fired += (c[i] + rcsAttFrac[i]) * noz[i].thrust; }
    if(fired <= 0.0) { return; }
    // flow this substep (kg) = thrust / (Isp * g0) * h
    const double flow = (fired / (kRcsIsp * 9.81)) * h;
    if(!consumeResourceMass(ResourceType::Hydrazine, flow, firstRcsPart()).ok) {
        return;  // no propellant, no force
    }
    // RCS owns no delta-v line to bill, so how much left the tank is not needed here.

    /* Force AT THE POD (rel COM), not the COM: an off-center pod translates
       AND spins the ship. The allocator cancels spin where it can; the rest
       is the honest physics #428 exists to deliver.
       And since #595 the ATTITUDE ask arrives here as a force too, which is the
       right door: a bell fired to turn the hull also pushes it, and that side
       force is not a modelling leak but what a single bell does. Rings that want
       a clean couple put the opposing bell on the other face, and the ring's
       geometry -- not a subtraction in the mixer -- is what cancels the pair. */
    std::vector<glm::dvec3> &fpart = rcsFpart;  // member: reused, see rcsNoz above
    const std::vector<size_t> &nozPart = rcsNozPart;   // nozzle -> parts index
    const std::vector<size_t> &nozLocal = rcsNozLocal; // nozzle -> plume slot
    fpart.assign(parts.size(), glm::dvec3(0.0));
    glm::dvec3 rcsTurn(0.0);   // the ATTITUDE share of what these bells just did
    for(size_t i = 0; i < noz.size(); i++) {
        const double frac = c[i] + rcsAttFrac[i];
        if(frac <= 0.0) { continue; }
        const double N = frac * noz[i].thrust;
        fpart[nozPart[i]] += noz[i].dir * N;
        parts[nozPart[i]]->rcsFired[nozLocal[i]] = N;  // the plume (render.cpp)
        lastRcsNozzles.push_back({ parts[nozPart[i]]->id, noz[i].tag, N });
        if(rcsAttFrac[i] > 0.0) {
            /* #599's record, billed where the torque is actually spent: this bell's
               share of its own firing, through its own arm. The translation share is
               NOT recorded here -- lastRcsAch says what the keys bought, and a demand
               the player never made should not be blamed for the spin an off-centre
               pod costs them. */
            rcsTurn += glm::cross(noz[i].arm, noz[i].dir) * (rcsAttFrac[i] * noz[i].thrust);
        }
    }
    if(glm::length2(rcsTurn) > 0.0) { attDel_.rcs = rcsTurn; }
    glm::dvec3 Fach(0.0);
    for(size_t pi = 0; pi < parts.size(); pi++) {
        if(glm::length2(fpart[pi]) <= 0.0) { continue; }
        ApplyForce(hull, partPos(parts[pi]) - com, fpart[pi]);
        Fach += fpart[pi];
        if(recordForceVecs) {
            // Same arm Bullet got; the drawer anchors it at the CURRENT COM
            // (see the ForceVec doc in vehicle.h).
            lastForceVecs.push_back({ partPos(parts[pi]) - com, fpart[pi],
                                      kForceRcs, 0.0f, false,
                                      parts[pi]->def->name.c_str() });
        }
    }
    lastRcsAch = Fach;
    markRcsBurned();
    // Same spurious-torque cancellation as applyThrustForce / applyAeroForce:
    // RCS now lands at the pod, so it is genuinely off-COM (comOffset is the
    // internal hull-COM vs physical-COM gap that Bullet's rel-force arm uses).
    const glm::dvec3 dcom = comOffset();
    if(glm::length2(dcom) > 0.0) {
        ApplyTorque(hull, -glm::cross(dcom, Fach));
    }
}

void Vehicle::slew_log(double time) {
    /* THE STICK'S WINDOW (#1130). A held attitude key is a demand on the same four
       channels a latched law uses, but until now the trace went silent while only the
       stick was live, so the part of a turn a player causes with their own hand was the
       part nobody could measure -- #1130's "the dial weakened my tap" had to be inferred
       from the rate still standing when kill-rot latched three seconds later, and a
       wall-clock press schedule (#138, #871) moves that residue by more than the effect
       being looked for. The row says 0/0 when the ring cannot spend: what it records is
       that the stick reached the allocator, not that it moved the hull. */
    const bool stickOnly = (slew == SlewNone);
    if(stickOnly && stick[0] == 0.0f && stick[1] == 0.0f && stick[2] == 0.0f) { return; }
    /* THE SPEND (#599), read the same way for every mode this row prints. The demand
       and the channels come from the last ACTUATED substep -- applyRotationForce clears
       the record every substep, so a law that asked for nothing reads 0/0 rather than
       the last substep that did. tau_ask well above tau_spent is the hardware refusing: a
       demand about a line no drum covers, a saturated actuator, #577's over-subscribed
       multi-key hold. tau_spent above tau_ask is the other way round and normal -- a
       gimbal keeps its aim between substeps (AttitudeDelivery in vehicle.h). Both columns
       are the whole vector's length, so they do not decompose: a channel that levers
       pitch and one that levers yaw sum into one magnitude. */
    const AttitudeDelivery del = attitudeDelivery();
    const double tau_ask = glm::length(del.asked);
    /* Four channels now, since #595 grew the ring an attitude row: a law pointing a
       coasting pod on thrusters spends hydrazine and shows up here as tau_spent with
       tau_ask behind it. Before it, the same hull read as spending nothing forever. */
    const double tau_spent = glm::length(del.wheels + del.tvc + del.surfaces + del.rcs);
    /* WHO ELSE IS ASKING (#1137). The triple is the pilot's own stick, roll / pitch / yaw,
       -1..1, and it rides every row rather than only the stick-only one. Under a latched
       law the hand has not stopped being an asker -- SasStickOwnsAxis hands over whatever
       axis is being held, so tau_ask on a latched row is largely the pilot's while the row
       names only the law. 421's "who wins the axis" could only be answered from where the
       hull ended up: out-voted and ignored looked identical. stick=[+0.00 +0.00 +0.00] is
       the answer to "was anyone holding a key?", and it is cheap because these are members. */
    char stickc[48];
    snprintf(stickc, sizeof stickc, "stick=[%+.2f %+.2f %+.2f]",
             (double)stick[0], (double)stick[1], (double)stick[2]);
    if(stickOnly || slew == SlewKillRot) {
        const glm::dvec3 w = hullAngVel();
        printf("[slew] t=%.3f mode=%s %s |w|=%.4f rad/s "
               "w=[%+.4f %+.4f %+.4f] tau_ask=%.0f tau_spent=%.0f\n",
               time, stickOnly ? "stick" : "killrot", stickc,
               glm::length(w), w.x, w.y, w.z, tau_ask, tau_spent);
        fflush(stdout);
        return;
    }
    glm::dvec3 target = slewTargetDir();
    const char *mode = slewModeName(slew);
    /* One answer with the law (#400), the target test included -- they used to be two
       copies, and the log's was looser: at 0.5 it dropped a target the law was busy
       steering toward, and normalizing what was left (a zero vector) made E and axis
       NaN, so the row read alpha=0.000 next to a ship actually slewing on its engines.
       The authority comes from ONE build here: the row quotes two of its numbers, and
       asking for the second one separately would rebuild the budget again for one row
       (#594). */
    const AttitudeAuthority auth = attitudeAuthority();
    const Pointing p = pointingTo(target, auth);
    if(!p.valid) {
        /* No stick column here on purpose: these rows name a law that cannot act at all,
           and four cases pin their exact text ("mode=prograde no-target"). */
        printf("[slew] t=%.3f mode=%s %s\n", time, mode,
               glm::length2(target) < 1e-12 ? "no-target" : "no-frame");
        fflush(stdout);
        return;
    }
    const double E = p.angle;
    const double Ieff = p.Ieff;
    const double alpha = p.alphaMax;
    const glm::dvec3 axis = p.axis;
    /* alpha is what the actuators can spend THIS TICK: its TVC term rides the thrust
       the last ApplyThrust armed, so a TVC-only hull reads alpha=0 while it coasts and
       reads a fraction of itself while its law trims the lever. alpha_full is the same
       axis at full throttle (#608). The pair is what tells "this hull cannot turn"
       apart from "this hull is not burning" -- which the 96 case's engine-off drift
       has always depended on, and which a reader could not see before. */
    const double alpha_full = (Ieff > 0.0) ? availableTurnTorque(auth, axis) / Ieff : 0.0;
    /* alpha and alpha_full are RATINGS; the tau_ columns at the end of the row are what
       the last actuated substep cost, and tau_ask 0 next to a nonzero E is the story
       flight/96 used to have to tell through its drift alone: a law that has been handed
       no authority asks nothing, so the hull coasts with SAS lit and nothing spent. */
    target = glm::normalize(target);   // the printed direction is a unit vector
    /* The frame this rate decomposition belongs to (#421): nose, the axis the slew
       law actually drives, and the third that completes it. A hull-level |w| cannot
       say how much of itself is the ask and how much is an uncommanded roll.
       alpha is quoted ABOUT THAT AXIS, which is the tripwire this row has always
       been: a stack-axis error reads no TVC budget, exactly as tvcSplit hands that
       component to the wheels (#576) -- if the law and the mixer ever come apart
       again, this row shows it. alpha and alpha_full stay BUDGETS: under
       SasStickOwnsAxis an axis the pilot is holding shows its full authority even
       while the law gives it nothing (#421). The tau_ columns are the delivery --
       about no particular axis, since a channel that levers pitch and one that
       levers yaw sum into one magnitude. */
    const glm::dvec3 rollAxis  = p.facing;
    const glm::dvec3 thirdAxis = glm::cross(axis, rollAxis);
    const glm::dvec3 w = hullAngVel();
    const double w_slew  = glm::dot(w, axis);
    const double w_roll  = glm::dot(w, rollAxis);
    const double w_third = glm::dot(w, thirdAxis);
    const double w_uncapped = (alpha > 0.0) ? std::sqrt(2.0 * alpha * E) : 0.0;
    const double w_des = (sas_turn_rate > 0.0 && w_uncapped > sas_turn_rate)
                       ? sas_turn_rate : w_uncapped;
    /* The ceiling gets its own column rather than hiding inside w_des, because the pair
       is the story: w_des pinned at w_cap with w_uncapped above it is the coast, and a
       reader who sees only the capped number cannot tell a dialled hull from a saturated
       one. Unlimited prints `-`, not 0 -- a 0 in a log gets read as a measurement (#235),
       and here it would read as a law forbidden to move at all. */
    char w_cap[24];
    if(sas_turn_rate > 0.0) { snprintf(w_cap, sizeof w_cap, "%+.4f", sas_turn_rate); }
    else { snprintf(w_cap, sizeof w_cap, "-"); }
    /* The two directions at 6 dp, not 3: e2e pairs target= with --plane-log's
       n_orb, and a 3 dp component leaves ~3e-3 of dot-product slack -- the same
       size as the error it is there to catch. */
    printf("[slew] t=%.3f mode=%s %s E=%.4f rad (%.2f deg) "
           "w_slew=%+.4f w_roll=%+.4f w_third=%+.4f |w|=%.4f "
           "alpha=%.3f alpha_full=%.3f Ieff=%.0f w_des=%+.4f w_cap=%s "
           "tau_ask=%.0f tau_spent=%.0f "
           "nose=[%+.6f %+.6f %+.6f] target=[%+.6f %+.6f %+.6f]\n",
           time, mode, stickc, E, glm::degrees(E),
           w_slew, w_roll, w_third, glm::length(w),
           alpha, alpha_full, Ieff, w_des, w_cap, tau_ask, tau_spent,
           p.facing.x, p.facing.y, p.facing.z, target.x, target.y, target.z);
    fflush(stdout);
}

void Vehicle::att_log(double time) {
    if(hull == nullptr || parts.empty()) { return; }
    /* All three axes of the frame the controls speak (#571), not just the nose:
       pitch is about the lateral axis, yaw about up, and a row that quotes only the
       nose cannot say which of the two a rate belongs to -- which is exactly what
       flight/571 has to tell apart. One partRot, three columns, no re-solve.
       Read the column names carefully: the one printed as `right=` is axes[0],
       which points the pilot's LEFT (vehicle.cpp:6066 -- "up x nose, the physical
       PORT side"), so a rate resolved on it carries the opposite sign to the
       pilot's sense of a roll. #1365 covers renaming it; until then a case that
       needs the pilot's right has to negate this column. */
    Part *ref = attitudeRef();
    assert(ref != nullptr);   // rootPart() falls back to parts[0], so non-empty means non-null
    const glm::dmat3 axes = partRot(ref);
    const glm::dvec3 w = hullAngVel();
    /* Which model produced this row (#1056, and #375's discipline for a hull outside
       the physics world). railed=0: Bullet integrated it this substep. railed=1: the
       hull coasts on its conic -- axes from the rail pose, rate from rail_omega, and
       since #1056 the rails TURN the hull by that spin, so the two halves agree.
       railed=2: a frozen park (grounded, or pinned in a building bubble). Its pose rides
       the node rather than any integration, and the rate beside it is the angular
       velocity the hull's Bullet body happened to hold when it left the world -- a
       number nothing is spending, which is the shape #1056 complained about. Filed
       separately; the marker at least says the row is not to be read the way 1 is. */
    const int railModel = onRails ? (railFrozen ? 2 : 1) : 0;
    printf("[attlog] t=%.3fs nose=[%+.4f %+.4f %+.4f] "
           "right=[%+.4f %+.4f %+.4f] up=[%+.4f %+.4f %+.4f] "
           "w=[%+.4f %+.4f %+.4f] |w|=%.4f rad/s railed=%d\n",
           time, axes[2].x, axes[2].y, axes[2].z,
           axes[0].x, axes[0].y, axes[0].z,
           axes[1].x, axes[1].y, axes[1].z,
           w.x, w.y, w.z, glm::length(w), railModel);
    fflush(stdout);
}

void Vehicle::tq_log(double time) {
    if(hull == nullptr || parts.empty()) { return; }
    const double G = 6.674e-11;
    const double& parent_mass = m_parent->mass;
    glm::dvec3 F(0.0);
    // effectiveMass: same mass basis as applyGravity
    for(Part *p : parts) {
        const double m = p->effectiveMass();
        if(m == 0) { continue; }
        const Part *gp = compoundHost(p);   // #1305: the seat applyGravity pulls from
        const glm::dvec3 pp = partPos(gp);
        const glm::dvec3 b1b2 = pp - frame->gravity_center;   // matches applyGravity
        const double r2 = glm::length2(b1b2);
        F += G * m * parent_mass * (-b1b2) / (r2 * sqrt(r2));
        if(frame->isNonInertial()) {
            F += m * frame->GetFictitiousAccel(pp, partVel(gp));
        }
    }
    for(Part *p : parts) {
        if(p->isThruster() && p->armedThrust != 0.0f) {
            F += partThrustDir(p) * (double)p->armedThrust;
        }
    }
    const glm::dvec3 dcom = comOffset();
    const glm::dvec3 w = hullAngVel();
    printf("[tqlog] t=%.3fs |dcom|=%.3e m F=[%.4e %.4e %.4e] "
           "|F|=%.4e N |dxF|=%.3e N m |w|=%.3e rad/s\n",
           time, glm::length(dcom), F.x, F.y, F.z, glm::length(F),
           glm::length(glm::cross(dcom, F)), glm::length(w));
    fflush(stdout);
}

void Vehicle::fuel_log(double time) {
    // distinct group ids, ascending
    std::vector<int> groups;
    for(size_t i = 0; i < parts.size(); i++) {
        const int g = parts[i]->fuelGroup;
        if(g < 0) { continue; }   /* a fuel barrier: in no group */
        bool seen = false;
        for(size_t k = 0; k < groups.size(); k++) {
            if(groups[k] == g) { seen = true; break; }
        }
        if(!seen) { groups.push_back(g); }
    }
    std::sort(groups.begin(), groups.end());
    // One line per sample (e2e-greppable).
    printf("[fuel] t=%.3fs ship=\"%s\"", time, displayName().c_str());
    for(size_t gi = 0; gi < groups.size(); gi++) {
        const int g = groups[gi];
        std::vector<int> res;
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            for(size_t i = 0; i < parts.size(); i++) {
                Part *p = parts[i];
                if(p->fuelGroup != g || !p->isTank()) { continue; }
                if(p->def->capacity[r] > 0.0) { res.push_back(r); break; }
            }
        }
        printf(" g%d=", g);
        for(size_t ri = 0; ri < res.size(); ri++) {
            if(ri > 0) { printf(" "); }
            const int r = res[ri];
            double cur = 0.0, cap = 0.0;
            std::vector<double> tankCur;
            for(size_t i = 0; i < parts.size(); i++) {
                Part *p = parts[i];
                if(p->fuelGroup != g || !p->isTank()) { continue; }
                if(p->def->capacity[r] <= 0.0) { continue; }
                cur += p->resources.current[r];
                cap += p->def->capacity[r];
                tankCur.push_back(p->resources.current[r]);
            }
            printf("%s:%.1f/%.1f[", resourceShort((ResourceType)r), cur, cap);
            for(size_t ti = 0; ti < tankCur.size(); ti++) {
                if(ti > 0) { printf(","); }
                printf("%.1f", tankCur[ti]);
            }
            printf("]");
        }
    }
    // the fuel links as group ids
    if(!fuelLinks.empty()) {
        printf(" links=");
        bool first = true;
        for(size_t k = 0; k < fuelLinks.size(); k++) {
            const int a = fuelLinks[k].from->fuelGroup;
            const int b = fuelLinks[k].to->fuelGroup;
            if(a < 0 || b < 0 || a == b) { continue; }
            if(!first) { printf(","); }
            printf("g%d->g%d", a, b);
            first = false;
        }
    }
    printf("\n");
    fflush(stdout);
}

/* Each group's total fuel mass now, in one pass over the parts. A group whose
   tanks have all run dry still appears, holding 0.0 -- that is how drainSample
   tells "this group emptied" (a spend of its whole load) from "this group left
   with a stage" (no key at all, so nothing is reported for it). */
std::map<int, double> Vehicle::groupFuelMasses() const {
    std::map<int, double> cur;
    for(size_t i = 0; i < parts.size(); i++) {
        Part *p = parts[i];
        if(p->fuelGroup < 0 || !p->isTank()) { continue; }
        double &total = cur[p->fuelGroup];   // 0.0 for a group that is now empty
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            if(!resourceHasMass((ResourceType)r)) { continue; }
            total += p->resources.current[r];
        }
    }
    return cur;
}

/* buildFuelGroups() re-derives the numbering from parts order, so after a
   decouple or a dock the previous sample describes different tanks. Drop the
   baseline AND what has accumulated: losing up to one print interval of drain
   data at a staging event is honest, a rate built by subtracting two different
   group sets is not. */
void Vehicle::dropDrainWindow() {
    drainPrevMass_.clear();
    drainSpent_.clear();
    drainSpentSpan_.clear();
    drainSpan_ = 0.0;
    drainPrimed_ = false;
}

/* --drain-log's sampler: called on every tick the sim steps this ship, with
   the sim time that tick advanced by (Game::tickSim: one --physics-hz tick off
   rails at any warp, dt*time_accel on rails). Each sample adds
   one tick's spend to the running totals, so the rows tile the timeline --
   whatever the warp, every sim second between two prints is counted exactly
   once. The step is the caller's, not a difference of this ship's clock: a
   ship the player stopped flying is not sampled, and resuming from its stale
   timestamp would bill it for the whole stretch it sat inactive. */
void Vehicle::drainSample(double step) {
    assert(step > 0.0);   // the caller only samples while the sim advances
    const std::map<int, double> cur = groupFuelMasses();
    if(!drainPrimed_) {   // the first sample only sets the baseline
        drainPrimed_ = true;
        drainPrevMass_ = cur;
        return;
    }
    drainSpan_ += step;
    for(std::map<int, double>::const_iterator it = drainPrevMass_.begin();
         it != drainPrevMass_.end(); ++it) {
        std::map<int, double>::const_iterator now = cur.find(it->first);
        if(now == cur.end()) { continue; }   // the group left with a stage
        const double spent = it->second - now->second;
        // No flow, or a transfer in: --fuel-log is where masses are reported.
        if(spent <= 0.0) { continue; }
        drainSpent_[it->first] += spent;
        drainSpentSpan_[it->first] += step;
    }
    drainPrevMass_ = cur;
}

/* --drain-log: thrust this print (N) plus each group's drain rate (kg/s) over
   the sim time covered since the last print. A group that spent nothing prints
   0.000, so the row still shows which groups the ship has. dt= is that covered
   interval, which is what makes a rate readable at any warp: at 10x the rows
   are ~5s of sim apart and dt= says so. Nothing prints while nothing steps --
   a paused or just-loaded ship goes silent instead of repeating a stale row. */
void Vehicle::drain_log(double time) {
    if(drainSpan_ <= 0.0) { return; }
    double thrust = 0.0;
    for(size_t i = 0; i < parts.size(); i++) { thrust += (double)parts[i]->armedThrust; }
    printf("[drainlog] t=%.3fs dt=%.3fs ship=\"%s\" thrust=%.1fN",
           time, drainSpan_, displayName().c_str(), thrust);
    for(std::map<int, double>::const_iterator it = drainPrevMass_.begin();
         it != drainPrevMass_.end(); ++it) {
        double rate = 0.0;
        std::map<int, double>::const_iterator spent = drainSpent_.find(it->first);
        if(spent != drainSpent_.end()) {
            const double span = drainSpentSpan_.count(it->first)
                ? drainSpentSpan_[it->first] : 0.0;
            if(span > 0.0) { rate = spent->second / span; }
        }
        printf(" g%d=%.3f", it->first, rate);
    }
    printf(" kg/s\n");
    fflush(stdout);
    // The row consumed its interval: print-once is what keeps a paused ship
    // silent instead of re-reading the same numbers forever.
    drainSpent_.clear();
    drainSpentSpan_.clear();
    drainSpan_ = 0.0;
}

/* --dv-log: the running delta-v budget. dv_del and dv_rocket are two routes to
   the same number -- the impulse the integrator was handed, and the Tsiolkovsky
   cost of the propellant the engines drained -- so a burn that does not buy the
   velocity it costs shows up as a gap between them. dv_along is the delivered
   impulse projected onto the (non-rotating) velocity direction: on a prograde
   burn it equals dv_del, and the shortfall is what the pointing threw away.
   Both are read off losses_ rather than summed again here (#933): dv_del is
   losses_.dv and dv_along is losses_.dv - losses_.steer, the identity losses.h
   states and tests/test_losses.cpp pins. Two owners of one integral is how [dv],
   [ascent] and [rec] would price one flight differently. One behavioural seam
   comes with it: below kConicSpeedFloor there is no velocity line to score
   against, so such a substep charges its impulse to dv_del and nothing to
   dv_along -- whereas the deleted member left dv_along untouched, which at
   orbital speeds (the only speeds these cases fly) is the same line.
   dv_left is the HUD's number, so the readout is pinned against the flight.
   Two masses, deliberately: `mass` is the analytic ship (getMass, what the fuel
   bookkeeping and the HUD use), `hullmass` is the compound Bullet actually
   accelerates, which rebuildCompound() only re-makes once the two drift past
   kMassRebuildFrac apart. `ve` is the LAST rocket in part order, so on a
   mixed-Isp ship the line reads coherently but that number is not a ship
   property.
   `dv_left` is getDeltaV(), the coarse single-burn figure (#41); `dv_staged` is
   the ship's own staged plan -- what the Vessel Info window shows and the number
   that does not jump when a stage separates (#948). The pair is the pair a player
   sees if they compare the flight readout with the VAB table. */
void Vehicle::dv_log(double time) {
    if(hull == nullptr) { return; }
    printf("[dv] t=%.3fs ship=\"%s\" mass=%.2f kg hullmass=%.2f kg "
           "thrust=%.1fN dv_del=%.3f dv_along=%.3f dv_rocket=%.3f "
           "prop=%.3f kg ve=%.1f m/s dv_left=%.1f m/s dv_staged=%.1f m/s\n",
           time, displayName().c_str(), getMass(), hull->mass,
           glm::length(lastThrustForce),
           losses_.dv, losses_.dv - losses_.steer, dvRocket_, propSpent_, dvVeLast_,
           getDeltaV(), stagedDeltaV());
    fflush(stdout);
}

void Vehicle::clearThrust() {
    for(Part *p : parts) { p->armedThrust = 0.0f; }
    /* #1333: the drain's per-tick figures ride the same clear as the armed thrust they
       sit next to, because ApplyThrust itself does NOT run on a coasting tick -- it runs
       while the Thrust key is held or the throttle is latched (vehicle.h:2060). Left at
       that, the trace's flow= would hold the last burn's rate through the whole coast: a
       step that never comes back down, on a channel whose point is WHEN the burn stopped
       (measured: a Moho ascent whose cutoff shut the throttle still printed flow=11.360
       and veff=4400.0 eleven rows later). The part card keeps its jetArmed* figures from
       the last armed tick on purpose (part.h:253 -- a pilot reads them beside the lever);
       a 0.25 s trace does not get to. */
    lastPropFlow = 0.0;
    lastPropThrust = 0.0;
    /* Same per-tick intent as the armed thrust it sits next to (#400 F3): a tick
       without the keys must not keep claiming the player is on the throttle. */
    throttleKeyHeld_ = false;
}

void Vehicle::clearRotCmd() {
    stick[0] = stick[1] = stick[2] = 0.0f;
    slew = SlewNone;
}

void Vehicle::releaseControl() {
    setThrottle(0.0);
    clearThrust();
    clearRotCmd();
    /* The demand goes with the rest of the armed state. tick.cpp clears RCS once a
       tick for the ACTIVE ship only, while applyRcsForce runs for every live ship
       off the rails -- so a ship that loses its pilot and cannot rail (an atmosphere
       keeps it off rails, and goOnRails's failure is ignored) would keep thrusting
       on whatever keys it last held, and quietly drain its hydrazine doing it. */
    clearRcs();
}

/* This walk has TWO siblings, and one stage press pays for all of them: Sim::droppedAt()
   in staging.cpp answers the same question for the VAB preview before anything has
   separated, and extractSubtreeAsShip below rebuilds this same parent->children table and
   recomputes this same closure -- once per decoupler, so a press with three decouplers
   rebuilds it 1 + 3 times (#541). Sharing one table across a press is tempting but is NOT
   the free win it was for the preview: the preview walks per stage label every frame, which
   is what justified #520/#533's CSR table, while this runs once per keypress.
   Compared with Sim::droppedAt, this walk differs where the
   two situations differ: no liveness test here (Part has no dead flag -- a part leaves a
   Vehicle by moving to another one, so `parts` is exactly what is aboard), seeds on
   isDecoupler() rather than a precomputed flag, and the result comes back sorted by part
   ADDRESS -- an order that changes between runs of the same save, so it is a membership
   key and never a sequence: stageIsDue() binary_searches it, and game.cpp goes through
   stagedDecouplers below, which re-sorts by depth and does not stop at depth. Both walks
   are iterative DFS over the same parent edges, and the `dropped` test above is what
   keeps a malformed parent edge from looping -- staging's seenEpoch does the same
   job. (#535, #942) */
std::vector<Part *> Vehicle::droppedPartsAtStage(int stage) {
    /* Same graph, fewer allocations. The shape of this used to be a
       std::map<Part*, std::vector<Part*>> plus a std::set<Part*>: a red-black node
       (and a child vector) per parent, and a node per dropped part, on EVERY call.
       That is fine once a press and not fine at all when stageIsDue() asks it every
       logic tick while an ascent law is armed: stageIsDue() measured 34 us/call on a
       286-part stack, nearly all of it churn (#942). It is now two sorted arrays --
       (parent, child) pairs, and the parts by address, which turns "already
       dropped?" into a byte. */
    const size_t n = parts.size();
    /* The four bookkeeping arrays are members (dropKids_ &co, #1131): this walk runs
       every logic tick while an ascent law is armed, and four fresh buffers a tick is
       what the paragraph above stopped short of removing. Capacity only grows. */
    dropKids_.clear();
    dropKids_.reserve(n);   // not n - 1: a malformed parent edge gives every part a parent
    for(Part *p : parts) {
        if(p->parent != nullptr) { dropKids_.push_back({p->parent, p}); }
    }
    // Address order is the only order that makes a pointer comparable, and this is
    // a lookup key, not a result the caller reads as an ordering.
    std::sort(dropKids_.begin(), dropKids_.end(),
              [](const std::pair<Part *, Part *> &a, const std::pair<Part *, Part *> &b) {
                  return a.first < b.first;
              });
    dropByAddr_.assign(parts.begin(), parts.end());
    std::sort(dropByAddr_.begin(), dropByAddr_.end());
    dropFlags_.assign(n, 0);
    dropStack_.clear();   // the DFS empties itself; this says so rather than relying on it
    auto indexOf = [&](Part *q) -> size_t {
        auto it = std::lower_bound(dropByAddr_.begin(), dropByAddr_.end(), q);
        assert(it != dropByAddr_.end() && *it == q);   // every part is in the index
        return (size_t)(it - dropByAddr_.begin());
    };

    size_t nDropped = 0;
    for(Part *p : parts) {
        if(!p->isDecoupler() || p->stage != stage) { continue; }
        dropStack_.push_back(p);   // the decoupler flies off with its stage
        // Iterative DFS over the decoupler's child side.
        while(!dropStack_.empty()) {
            Part *q = dropStack_.back(); dropStack_.pop_back();
            const size_t qi = indexOf(q);
            if(dropFlags_[qi]) { continue; }
            dropFlags_[qi] = 1;
            nDropped++;
            auto lo = std::lower_bound(dropKids_.begin(), dropKids_.end(), q,
                        [](const std::pair<Part *, Part *> &e, Part *key) {
                            return e.first < key;
                        });
            for(auto it = lo; it != dropKids_.end() && it->first == q; ++it) {
                dropStack_.push_back(it->second);
            }
        }
    }
    /* Emit in address order by reading the index, rather than sorting what the walk
       pushed: same list, same order as the std::set used to hand back, one pass
       instead of one sort, and the sortedness that stageIsDue()'s binary_search
       needs stops being a fact someone has to remember to preserve. */
    std::vector<Part *> out;
    out.reserve(nDropped);
    for(size_t i = 0; i < n; i++) {
        if(dropFlags_[i]) { out.push_back(dropByAddr_[i]); }
    }
    return out;
}

/* The decouplers of one stage, in the order their split ships get made (#540). Two
   facts make the tie matter. droppedPartsAtStage hands its drops back sorted by
   part ADDRESS, so that order changes between runs of the same save; and
   decouplers that share a stage AND a depth are shipped, not hypothetical --
   measured over res/ships, 4 of 29 have them: heavy_one stage 4 is a 4-ring,
   mars_explorer_mk1 stage 4 has four at depth 12, and heavy_two has one 2-way tie
   while heavy_asp has three (stages 4, 5 and 6). Sorting on depth alone leaves the
   tied ones in address order, and that order decides which split ship keeps the
   bare name (dedupVehicleName gives the rest " #2", " #3") and which one the "next
   ship" handoff picks. std::stable_sort would not fix it: the input order is
   already the coin flip, and stability just preserves it. Build order -- index in
   `parts` -- breaks the tie because it is what a player reasons about. Depth still
   outranks build order: an outer decoupler has to separate before an inner one is
   reachable, and the inner one then extracts as no longer aboard.
   Only the stage's OWN decouplers, which are the walk's seeds. The walk also hands
   back decouplers of OTHER stages that merely ride along in a dropped subtree, and
   those are not split roots for this press: they stay aboard the ship that just
   split off and separate on their own label. Offering them is what makes a press
   fire stages it was not asked to fire when a root split is refused (#541).
   Re-walks the stage rather than taking the caller's `dropped`: a stage press is a
   rare event, and passing the vector in would be a second way for the two to drift. */
std::vector<Part *> Vehicle::stagedDecouplers(int stage) {
    std::vector<Part *> decs;
    for(Part *p : droppedPartsAtStage(stage)) {
        if(p->isDecoupler() && p->stage == stage) { decs.push_back(p); }
    }
    auto depth = [this](Part *p) {
        int d = 0;
        /* droppedPartsAtStage's walk is cycle-safe because it marks visited; this one
           follows a chain, so a malformed parent edge would spin here. It runs before
           any assert could fire, so bound the chain: a part can only have as many
           ancestors as the ship has parts. */
        while(p->parent != nullptr) {
            d++; p = p->parent;
            assert(d <= (int)parts.size());
        }
        return d;
    };
    auto buildIndex = [this](Part *p) {
        /* Every element came from `parts` through the walk above. A miss would
           return parts.size(), make every tie compare equivalent, and leave this
           function answering in the address order it exists to remove.
           "Build order" is a property of `parts`, not of this line: the vector stays in
           build order because every mutation appends or filters (see vehicle.h), which is
           what makes an index here mean what a player built. #544. */
        auto it = std::find(parts.begin(), parts.end(), p);
        assert(it != parts.end());
        return (int)(it - parts.begin());
    };
    std::sort(decs.begin(), decs.end(), [&](Part *x, Part *y) {
        const int dx = depth(x), dy = depth(y);
        if(dx != dy) { return dx < dy; }
        return buildIndex(x) < buildIndex(y);
    });
    return decs;
}

/* #1026. The geometry a dock is decided by, in ONE pass, because two readers need it:
   the gate that decides whether two hulls mate, and the Docking window that has to say
   why they did not. This is the arithmetic the gate used to do inline and throw away.
   Everything is measured at the PORTS, never at the COMs: a 20 m stack meeting a
   station reads the gap between two port faces, not the distance between two hull
   centres. */
/* The pair's capture distance (#1152): a fraction of the shallower port's own depth,
   floored clear of the collision standoff.

   The fraction is the whole point -- two 25 cm parts meet inside 10 cm, and the 4.5 m
   port's 56 cm body gets 22.5 cm -- so the gate asks for a distance that belongs to the
   hardware rather than one the ports happen to be smaller than.

   The floor is what makes the gate reachable. Each part's collision hull is inflated by
   its effective margin, so two facing parts stop with their FACES about marginA + marginB
   apart; a capture distance under that can never be met, and the gate would just sit at
   TooWide forever. The nearest child shapes at capture are the two ports, so their
   margins are the pair to ask. At the shipped 0 m margin the floor is 0 and the fraction
   decides; with OSP_HULL_MARGIN raised it takes over, with 25% of the standoff left as
   clearance. tests/test_dock.cpp pins both halves. */
double Vehicle::dockStandoff(const Part *pa, const Part *pb) {
    assert(pa != nullptr && pb != nullptr && pa->body != nullptr && pb->body != nullptr);
    return effectiveHullMargin(pa->body) + effectiveHullMargin(pb->body);
}

Vehicle::DockFace Vehicle::dockFace(const Part *p, const glm::dvec3 &pP,
                                    const glm::dmat3 &pR, const glm::dvec3 &toward) {
    assert(p != nullptr && p->def != nullptr);   // a built part with a def: every caller
    const double s = (glm::dot(pR[2], toward - pP) >= 0.0) ? 1.0 : -1.0;
    const glm::dvec3 axis = pR[2] * s;
    return {axis, pP + axis * (p->def->height * 0.5)};
}

Vehicle::DockLadder Vehicle::dockLadder(const Part *port,
                                        const glm::dvec3 &approachFrom) const {
    DockLadder l;
    if(port == nullptr || !port->isDockingPort()) { return l; }
    glm::dvec3 pP;
    glm::dmat3 pR;
    partWorldPose(port, pP, pR);
    const DockFace f = dockFace(port, pP, pR, approachFrom);
    l.axis = f.axis;
    l.face = f.face;
    /* The squares lie on the port's own X and Y. That basis is chosen WITHOUT reference to
       which face was picked, so the ladder keeps the port's roll when the mouth flips to the
       other end: a rung plane has no side to get wrong. */
    l.ru = pR[0];
    l.rv = pR[1];
    l.valid = true;
    return l;
}

int Vehicle::dockRungAt(double along) {
    if(!(along > 0.0) || along > kDockRungCount * kDockRungStep) { return 0; }
    return std::clamp(static_cast<int>(std::lround(along / kDockRungStep)),
                      1, kDockRungCount);
}

double Vehicle::dockCaptureRange(const Part *pa, const Part *pb) {
    if(pa == nullptr || pb == nullptr || pa->def == nullptr || pb->def == nullptr) {
        return 0.0;
    }
    assert(pa->body != nullptr && pb->body != nullptr);   // a built part always has one
    const double depth = std::min(pa->def->height, pb->def->height);
    /* An unbounded depth (a hand-written or corrupt ship def: shipdef.cpp only asked for
       "> 0") would make this the biggest gate in the world and mate hulls across a map.
       Returning 0 makes it a gate that never opens instead -- the direction a broken def
       should fail in. */
    if(!std::isfinite(depth)) { return 0.0; }
    return std::max(kDockCaptureFrac * depth, 1.25 * dockStandoff(pa, pb));
}

/* #1151: a def can carry a DOCK. A stack edge between two docking ports is either a
   through-stack (the child's mating node points back at the parent's, so the pair reads
   as one long adapter) or two ships that met nose to nose (the child's mating node
   points the SAME way, so the solver turns the child end over end and the two funnels
   meet face to face). The second is a dock that the def is carrying as a single hull,
   and it has to survive as one: with no seam nothing can cut it, so the player builds
   two vessels and gets one with no way back apart -- and no Docking window entry
   either, because the window reads seams.

   The test is the dock's OWN law, not the node names, because the built tree keeps no
   node names: bores anti-parallel inside kDockAlign, and the faces the ports present to
   each other (dockFace) within dockCaptureRange -- the same two gates a flight mate has
   to pass, so an authored seam is exactly a pair the dock would have agreed to. A
   through-stack reads +1 on the bore test and never becomes a seam; a nose-to-nose pair
   the author gapped apart fails the distance test, and a seam there would promise a
   split of something the dock would never have welded.

   Construction order does the ordering: parents come before children, so the LAST seam
   is the OUTERMOST pair, which is what undock peels -- absorbShip's rule, kept.
   nameById comes from the def's "undock_as" (empty for a part that said nothing);
   fallbackName is the def's name, used to name a split-off hull that was never named. */
void Vehicle::noteAuthoredDockSeams(const std::map<std::string, std::string> &nameById,
                                    const std::string &fallbackName) {
    for(size_t i = 1; i < parts.size(); i++) {
        Part *p = parts[i];
        Part *q = p->parent;
        const std::map<std::string, std::string>::const_iterator want
            = nameById.find(p->id);
        const bool named = want != nameById.end();
        if(q == nullptr || !p->isDockingPort() || !q->isDockingPort()) {
            if(named) {
                printf("[dock] \"undock_as\" on '%s' names no dock seam: its edge to '%s'"
                       " is not a pair of docking ports\n", p->id.c_str(),
                       q != nullptr ? q->id.c_str() : "(none)");
                fflush(stdout);
            }
            continue;
        }
        const double bore = glm::dot(q->localRot[2], p->localRot[2]);
        /* dockFace wants the NEIGHBOUR's position, not the delta between them: it
           subtracts this part's own pose to get the direction, so a delta measures from
           twice the part centre (measured: a true 0 m face gap read 0.250 m). */
        const DockFace fa = dockFace(q, q->localPos, q->localRot, p->localPos);
        const DockFace fb = dockFace(p, p->localPos, p->localRot, q->localPos);
        const double gap = glm::length(fa.face - fb.face);
        const double cap = dockCaptureRange(q, p);
        if(bore <= -kDockAlign && gap <= cap) {
            DockSeam se;
            se.port = q;
            se.root = p;
            se.name = named ? want->second : fallbackName + " " + p->id;
            /* The leaving half never had switches of its own to freeze: it starts as
               part of this hull, so it leaves with this hull's orders (#657's rule,
               applied to the only state there is). */
            se.wheels_enabled = wheels_enabled;
            se.surfaces_enabled = surfaces_enabled;
            se.rcs_attitude_enabled = rcs_attitude_enabled;
            se.tvc_enabled = tvc_enabled;
            se.sas_turn_rate = sas_turn_rate;
            se.rcs_thrust_frac = rcs_thrust_frac;
            se.rcs_attitude_frac = rcs_attitude_frac;
            se.gear_stowed = gearStowed;   // #1305: the same freeze, the same reason
            seams.push_back(se);
            printf("[dock] authored seam: '%s' <-> '%s' as '%s' (bore %.2f, gap %.3f m,"
                   " capture %.3f m)\n", q->id.c_str(), p->id.c_str(), se.name.c_str(),
                   bore, gap, cap);
            fflush(stdout);
        } else if(named) {
            printf("[dock] \"undock_as\" on '%s' names no dock seam: bore %.2f, gap"
                   " %.3f m against capture %.3f m -- the pair is not nose to nose\n",
                   p->id.c_str(), bore, gap, cap);
            fflush(stdout);
        }
    }
}

/* Which seam a part sits on (#1265) -- see the declaration. A merged hull holds every
   part of both hulls, so a clicked port is on a seam in one of two ways: it is the near
   side's port, or it belongs to a hull that came aboard and therefore hangs below that
   seam's root. The parent chain is the whole test because absorbShip hangs the absorbed
   root directly off the surviving port, and extractSubtreeAsShip re-roots the other way;
   there is no third shape a seam can take. */
int Vehicle::seamAt(const Part *p) const {
    if(p == nullptr) { return -1; }
    /* The joint this part itself forms, ahead of any joint above it: on a train A-B-C a
       player clicking B's lower port means the B/C joint, not the outermost one. */
    for(size_t k = 0; k < seams.size(); k++) {
        if(seams[k].port == p) { return (int)k; }
    }
    for(const Part *q = p; q != nullptr; q = q->parent) {
        for(size_t k = 0; k < seams.size(); k++) {
            if(seams[k].root == q) { return (int)k; }   // nearest ancestor root first
        }
    }
    return -1;
}

Vehicle::DockRead Vehicle::dockRead(const Part *pa, const Vehicle *b,
                                    const Part *pb) const {
    DockRead r;
    glm::dvec3 paP, pbP;
    glm::dmat3 paR, pbR;
    partWorldPose(pa, paP, paR);
    b->partWorldPose(pb, pbP, pbR);
    const glm::dvec3 dir = pbP - paP;
    const double d = glm::length(dir);
    if(d < 1e-9) { return r; }   // measurable stays false
    const glm::dvec3 n = dir / d;
    /* Each port presents the face closest to the other part: +Z or -Z. One helper, so the
       snap (#1153) and the ladder (#1146) cannot drift from what the gate measured. */
    const DockFace fA = dockFace(pa, paP, paR, pbP);
    const DockFace fB = dockFace(pb, pbP, pbR, paP);
    const glm::dvec3 &axisA = fA.axis, &faceA = fA.face;
    const glm::dvec3 &axisB = fB.axis, &faceB = fB.face;
    r.measurable = true;
    r.portRange = d;
    r.axisCosA = glm::dot(axisA, n);
    r.axisCosB = glm::dot(axisB, -n);
    /* The KEYS' frame, not the port's: applyRotationForce reads the stick in
       attitudeRef()'s axes (roll +nose, pitch -right, yaw -up of that part), so these are
       the axes a hand on the keyboard actually moves, and a port mounted sideways rotates
       the dial instead of lying about the keys. A hull with no attitude reference has no
       keys either, so the armed port's own basis is the least wrong answer. */
    const Part *ref = attitudeRef();
    const glm::dmat3 keyR = ref != nullptr ? partRot(ref) : paR;
    /* The rotation that takes my bore onto the joining line, in those axes -- so a
       positive number is a positive demand, which is what puts the marker beside the key
       that centres it. atan2 against the along-line cosine rather than asin on the
       transverse components, so a pair nowhere near facing each other still answers with
       an angle rather than a NaN. */
    const glm::dvec3 crossA = glm::cross(axisA, n);
    const double lineCos = glm::dot(axisA, n);
    r.turnYaw = std::atan2(glm::dot(crossA, -keyR[1]), lineCos);   // yaw-right (D)
    r.turnPitch = std::atan2(glm::dot(crossA, -keyR[0]), lineCos); // pitch-up (W)
    r.faceGap = glm::length(faceA - faceB);
    r.captureRange = dockCaptureRange(pa, pb);
    const glm::dvec3 rv = partVel(pa) - b->partVel(pb);
    r.relSpeed = glm::length(rv);
    /* The nudge rows, in the ARMED port's frame. `along` is signed so a pilot can tell
       "still short" from "already past it", which the unsigned faceGap cannot say --
       and past it is a real failure mode, because the capture gate has no lower bound. */
    const glm::dvec3 gap = faceB - faceA;
    r.along = glm::dot(gap, axisA);
    r.closing = glm::dot(rv, n);
    /* The approach path is THEIR bore line: the joining line runs through both ports, so
       by construction it has no offset to report. My port centre's perpendicular distance
       off that line, negated into the way I must travel and resolved on the keys that push
       there (RcsRight along keyR[0], RcsUp along keyR[1], per rcsWorldDir). That distance
       IS range * sin(their axis error), so comparing it against range * sin(kDockAlign)
       is exactly their half of shutAxis -- which is why the dial can draw that circle in
       metres and it cannot disagree with the gate. What THIS pair holds is the distance's
       PROJECTION onto the two push keys, so hypot(pushRight, pushUp) is smaller than the
       distance whenever part of it lies along the nose; the dial takes its radius from the
       true distance and only its bearing from these. */
    const glm::dvec3 rel = paP - pbP;
    const glm::dvec3 off = rel - axisB * glm::dot(rel, axisB);
    r.pushRight = -glm::dot(off, keyR[0]);
    r.pushUp = -glm::dot(off, keyR[1]);
    /* Which way that offset is moving. Their port's velocity covers their translation;
       the path's own rotation as THEIR hull turns is not here, and neither is mine, which
       is what the twist= figure in the [dockwin] line reports. */
    const glm::dvec3 lat = rv - axisB * glm::dot(rv, axisB);
    r.driftRight = -glm::dot(lat, keyR[0]);
    r.driftUp = -glm::dot(lat, keyR[1]);
    /* The three gates, compared ONCE, each with the operator it actually uses: an axis
       fails below the cosine, a gap at or above the limit, a speed strictly above it. The
       Docking window takes its colours from these fields (shutSpeed for v_rel) or from the
       same cosines the gate compared (the dial's two circles), never from a boundary the
       UI invents, so the drawing cannot disagree with the verdict that refused the mate. */
    r.shutAxis = r.axisCosA < kDockAlign || r.axisCosB < kDockAlign;
    r.shutGap = r.faceGap >= r.captureRange;
    r.shutSpeed = r.relSpeed > kDockMaxV;
    return r;
}

/* The situation of THIS ship's docking intent (#1026). Game::updateDocking() acts on the
   answer and the Docking window reads it out, so a refusal that has neither sound nor
   toast is at least nameable somewhere. The order is the gate's order and is not
   arbitrary: a stale intent half gets DROPPED where a rails state is merely waited out,
   and a window that asked in another order would promise a mate the gate never
   considered. */
Vehicle::DockSit Vehicle::dockSituation() {
    DockSit s;
    s.arm = dockArmPort;
    s.b = dockTargetShip;
    s.target = dockTargetPort;
    if(onRails) { s.why = DockSit::MyRails; return s; }
    if(s.arm == nullptr) { s.why = DockSit::NoArm; return s; }
    if(s.b == nullptr || s.target == nullptr) { s.why = DockSit::NoTarget; return s; }
    /* The target must be another live ship still carrying the port that was targeted.
       Every death goes through Game::retire(), which drops this intent before the hull
       leaves the world, so this is the belt rather than the braces. */
    bool targetOk = (s.b != this && !s.b->isEva());
    if(targetOk) {
        targetOk = false;
        for(Part *p : s.b->parts) {
            if(p == s.target && p->isDockingPort()) { targetOk = true; break; }
        }
    }
    if(!targetOk) { s.why = DockSit::TargetGone; return s; }
    // On rails or in another frame: cannot mate this tick. Proximity wakes the target.
    if(s.b->onRails) { s.why = DockSit::TargetRails; return s; }
    if(s.b->frame != frame) { s.why = DockSit::OtherFrame; return s; }
    /* The arm must still be a live port here (else it was staged away). */
    bool armOk = false;
    for(Part *p : parts) {
        if(p == s.arm && p->isDockingPort()) { armOk = true; break; }
    }
    if(!armOk) { s.why = DockSit::ArmGone; return s; }
    s.read = dockRead(s.arm, s.b, s.target);
    if(!s.read.measurable) { s.why = DockSit::Unmeasurable; return s; }
    if(s.read.shutAxis) { s.why = DockSit::Misaligned; return s; }
    if(s.read.shutGap) { s.why = DockSit::TooWide; return s; }
    if(s.read.shutSpeed) { s.why = DockSit::TooFast; return s; }
    s.massWhy = refuseDockWith(s.b);
    if(!s.massWhy.empty()) { s.why = DockSit::Mass; return s; }
    s.why = DockSit::Go;
    return s;
}

/* The verdict's one-word token (what a test greps), its sentence (what a pilot reads), and
   whether the world still draws an approach guide for it (#1146), in ONE table indexed by
   Why -- the same reason #1026 gave for the table when it lived in the UI: two switches need
   two fallbacks, and theirs disagreed (one said "go", one said nothing). It lives with the
   enum now because a second reader arrived: the Docking window prints [dockwin] why= and
   --dockhud-log prints why=, and those two must not spell the same refusal differently. The
   guide column is here too because it is the same decision about the same verdict: show the
   pilot a way in, or don't. A GEOMETRIC refusal shows one -- off-axis, too wide, too fast,
   the mass door are what flying along the port's bore fixes. The rest do not: a hull on the
   rails, a hull in another frame, an arm or target that is gone, ports at one point, mean
   there is no mate to guide, and a 20 m ladder glowing while the window says the target is
   on the rails is the bug this column exists to prevent. Each row names its enumerator
   because the ORDER is the enum's order. */
static const struct { const char *token; const char *sentence; bool guide; } kDockWhy[] = {
    {/*MyRails      */ "myrails",      "this hull is on the rails -- drop warp",         false},
    {/*NoArm        */ "noarm",        "no port armed on this hull",                    false},
    {/*NoTarget     */ "notarget",     "no target port set",                            false},
    {/*TargetGone   */ "targetgone",   "the target no longer carries that port",        false},
    {/*TargetRails  */ "targetrails",  "the target is still on the rails -- drop warp", false},
    {/*OtherFrame   */ "otherframe",   "the two hulls are in different frames",         false},
    {/*ArmGone      */ "armgone",      "the armed port is gone",                        false},
    {/*Unmeasurable */ "unmeasurable", "the two ports are at one point",                false},
    {/*Misaligned   */ "misaligned",   "a port face is off-axis",                        true},
    {/*TooWide      */ "toowide",      "the port faces are too far apart",               true},
    {/*TooFast      */ "toofast",      "the ports move past each other too fast",        true},
    {/*Mass         */ "mass",         "",                                             true},  // #583's own sentence beats a paraphrase
    {/*Go           */ "go",           "GO: the hulls mate this tick",                   true},
};
static_assert(sizeof kDockWhy / sizeof kDockWhy[0] == (size_t)Vehicle::DockSit::Go + 1,
              "Vehicle::DockSit::Why changed: add a row here, in the enum's order, and a "
              "case in Game::updateDocking");

const char *Vehicle::dockWhyToken(DockSit::Why w) { return kDockWhy[(size_t)w].token; }
const char *Vehicle::dockWhySentence(DockSit::Why w) { return kDockWhy[(size_t)w].sentence; }
bool Vehicle::dockGuideWanted(DockSit::Why w) { return kDockWhy[(size_t)w].guide; }

/* #583. getMass() is the same sum rebuildCompound() hands Bullet (effectiveMass over
   the parts, part.h), so the two totals here are exactly the two the merged Body is
   about to add. No ceiling beyond that: the game stores mass in a double, and this
   refuses only a pair whose sum stops being one. Reaching it means two hulls at
   ~1e308 kg each, i.e. hand-edited saves -- but the loaded-pair case is NOT covered
   by the save doors, which each judge ONE ship, and this is the one place in play the
   quantity changes. The merged POSE spread gets no door here: both hulls passed
   validateShipParts, and docking needs the ports within the pair's captureRange
   (vehicle.h) of each other, so a merged spread can only reach the bound if the
   ships were already ~1e154 m across -- hulls broken in a hundred other ways long
   before the dock. */
std::string Vehicle::refuseDockWith(Vehicle *B) {
    assert(B != nullptr && B != this);   // the dock gate ruled these out
    if(std::isfinite(getMass() + B->getMass())) { return ""; }
    return "cannot dock with \"" + B->displayName()
           + "\": the two hulls together weigh more than the game can store";
}

void Vehicle::absorbShip(Vehicle *B, Part *portA, Part *portB, DockSnap *snap) {
    if(snap != nullptr) { *snap = DockSnap{}; }   // before the early returns: a refused
                                                  // absorb must not leave the last dock's
                                                  // figures in the caller's struct
    if(B == nullptr || B == this || B->parts.empty()) { return; }
    if(portA == nullptr || !portA->isDockingPort()) { return; }
    /* THE ORDERS DO NOT CROSS A DOCK. The merged hull is flown from A, so A's enable
       switches (#425 D-2, #649) are the ones the laws consult; B stops being a hull and
       nothing can address its switches again -- there is no window for a hull that is
       parts of another one. What B had is therefore frozen ON THE SEAM (#657): not
       applied to the merge, not thrown away, and handed back to the hull that leaves if
       the pilot undocks it. Without that, dock a drums-off probe to a drums-on station,
       undock, and the probe flies with its drums on again -- an order the player gave
       lost across a merge, while a save and a stage split both keep it. */
    /* Before any part surgery: displayName() reads parts[0] for a kerbal. */
    const std::string bName = B->displayName();

    /* Rigid rebase of B's parts into this ship's S: with S at (p, R) and S_B at
       (p_B, R_B), x_S = R^T R_B x_Sb + R^T (p_B - p), and R^T R_B for rotations. */
    glm::dvec3 pA, pB; glm::dmat3 RA, RB;
    frameS(pA, RA);
    B->frameS(pB, RB);
    const glm::dmat3 T_rot = glm::transpose(RA) * RB;
    const glm::dvec3 T_pos = glm::transpose(RA) * (pB - pA);
    /* #1153: SNAP THE SEAM SHUT, then weld. A capture is a decision that this pair is
       joined, so what the player should see afterwards is the bolt closed, not the moment
       of contact frozen in. Until now the merge was a pure rebase, so the air and the tilt
       that the capture tick happened to be reading became part of the hull: a play-path dock
       of the shipped r1 pair welded at a 0.099 m face gap, and on a capture that arrives
       4 deg off the line (#1163) that air came with the bores 3.75 deg off anti-parallel --
       a kinked station is something no player can undo, because every part built on it
       inherits the kink.
       The correction is ONE rigid motion, applied to the donor only: A is the frame the
       merge is expressed in and the hull the pilot flies, so it must not jump (pinned at
       1e-12 in tests/test_dock.cpp). It puts the two PRESENTED faces (the same faces
       Vehicle::dockRead measured the gates against, so this closes the pair the gate actually
       opened) `dockStandoff()` apart -- zero with the shipped hull margins, so faces touch;
       with OSP_HULL_MARGIN raised, it stops where the inflated hulls touch rather than
       pushing one inside the other -- with their bore axes anti-parallel, pivoting on A's
       face.
       NOT CORRECTED: the roll about the bore. A port is radially symmetric and nothing
       downstream reads a docked pair's relative twist, so snapping roll would swing a whole
       hull for nothing.
       HOW BIG IT CAN GET, for a pair the gates accepted: the mated FACE slides at most
       `captureRange` (0.10 m for two r1 ports) and the pair TURNS at most
       2 * acos(kDockAlign) = 10 deg. That is not how far a HULL moves: a part d metres from
       the seam swings d * sin(turn), so the 4 deg fixture moves its mated port 0.10 m and
       the far end of its 3.6 m stack 0.23 m (measured: 1.45 m on a 16.6 m donor at the cone
       edge). That far-end swing is the figure the ticket means by "visually disturbing", and
       kDockAlign -- not anything here -- is what holds it down.
       THE PAIR MUST BE ONE THE GATES WOULD MATE, and the assert below is that contract: the
       bounds above are the gates' and nothing in this function re-measures them. Hand a
       refused pair to absorbShip and the snap is an arbitrary rotation -- measured 90 deg
       swallowed by the donor when its port was turned sideways on its own hull.
       THE MOMENTUM SIDE, stated honestly: the merge's L bookkeeping below reads B as it was
       MOVING, pre-snap, which is the pair's real state at capture; the snap then moves B's
       mass without moving its momentum, so the weld carries an unmodelled impulse rather
       than an r x m v bounded by captureRange. The shortfall scales with how far the donor
       reaches from the seam: measured ~30 kg m^2/s for the 1+1-tank fixture pair, ~5.1e3 for
       a 16.6 m donor at the cone edge -- 92% of that donor's own I*w term, and a merged spin
       0.006 rad/s off against spins of 0.4-0.5. #1167 owns the question of whether to pay
       for it; the harness and the table are in the issue.
       `portB == nullptr` -- the unit fixtures, and any caller with no measured pair --
       keeps the old merge exactly: weld where they stood. */
    glm::dmat3 snapRot(1.0);
    glm::dvec3 snapPos(0.0);
    double snapTurn = 0.0;
    if(portB != nullptr && portB->owner == B && portB->isDockingPort()) {
        const DockRead gate = dockRead(portA, B, portB);
        assert(!gate.measurable || (!gate.shutAxis && !gate.shutGap));
        const glm::dvec3 posA = portA->localPos;
        const glm::dmat3 rotA = portA->localRot;
        /* B's port pose AFTER the rebase, so the snap and the rebase are one motion. */
        const glm::dvec3 posB = T_rot * portB->localPos + T_pos;
        const glm::dmat3 rotB = T_rot * portB->localRot;
        const glm::dvec3 join = posB - posA;
        /* dockRead's bail, at its threshold: coincident centres give no line, so neither
           face is THE presented one and there is nothing well-defined to close. */
        if(glm::length(join) > 1e-9) {
            const DockFace fA = dockFace(portA, posA, rotA, posB);
            const DockFace fB = dockFace(portB, posB, rotB, posA);
            const glm::dvec3 &axisA = fA.axis, &faceA = fA.face;
            const glm::dvec3 &axisB = fB.axis, &faceB = fB.face;
            /* The MINIMAL turn that sets the two bores against each other: about the axis
               both are already in, so nothing else about either hull moves. A zero-length
               cross means the bores are already anti-parallel (nothing to do), or that the
               pair needs a 180 deg flip about an axis nobody asked for -- unreachable by
               construction here, because a presented face always points at the other port
               (axisA . join >= 0 and axisB . (-join) >= 0), so bores pointing the SAME way
               would have to lie across the line. Translation still closes what it can. */
            const glm::dvec3 kraw = glm::cross(axisB, -axisA);
            const double kl = glm::length(kraw);
            if(kl > 1e-12) {
                snapTurn = acosUnit(glm::dot(axisB, -axisA));
                const glm::dvec3 k = kraw / kl;
                snapRot = glm::dmat3(rotAbout(k, snapTurn, glm::dvec3(1.0, 0.0, 0.0)),
                                     rotAbout(k, snapTurn, glm::dvec3(0.0, 1.0, 0.0)),
                                     rotAbout(k, snapTurn, glm::dvec3(0.0, 0.0, 1.0)));
            }
            snapPos = faceA + axisA * dockStandoff(portA, portB) - snapRot * faceB;
            /* FAIL CLOSED AT THE DOOR, the way src/angmath.h asks for it: the three gates
               all compare with relations that a NaN passes, so a broken hull can reach here,
               and writing this motion into EVERY part of the donor is where a NaN becomes
               permanent. One probe of the composed motion catches it -- NaN propagates
               through all of it -- and the merge falls back to weld-where-they-stood. */
            const glm::dvec3 probe = snapRot * posB + snapPos;
            if(!std::isfinite(probe.x + probe.y + probe.z)) {
                snapRot = glm::dmat3(1.0);
                snapPos = glm::dvec3(0.0);
                snapTurn = 0.0;
            } else if(snap != nullptr) {
                /* What the donor's mated port actually travelled -- the figure a player
                   would call the size of the snap, and the one an e2e row can pin. */
                snap->shift = glm::length(probe - posB);
                snap->turn = snapTurn * 180.0 / std::numbers::pi;
            }
        }
    }
    for(Part *q : B->parts) {
        q->localPos = snapRot * (T_rot * q->localPos + T_pos) + snapPos;
        q->localRot = snapRot * T_rot * q->localRot;
        q->gimbal[0] = q->gimbal[1] = 0.0;  // fresh actuators in the merged frame
    }

    // rigid-body state before the move
    const double mA = getMass();
    const double mB = B->getMass();
    const glm::dvec3 vA = GetVelocity(hull);
    const glm::dvec3 vB = GetVelocity(B->hull);
    const glm::dvec3 wA = GetAngVelocity(hull);
    const glm::dvec3 wB = GetAngVelocity(B->hull);
    /* The angular half of the same bookkeeping (#1053), read while there are still two
       bodies to read it from: each compound's inertia about its own COM, and where those
       COMs sit. The merge is rigid and keeps every part's world pose, so the pair's
       mass-weighted centre IS the merged hull's COM, and the angular momentum about it is
       what the single body has to carry when it wakes up. */
    const glm::dmat3 iA = hullInertiaWorld();
    const glm::dmat3 iB = B->hullInertiaWorld();
    const glm::dvec3 cA = comPos();
    const glm::dvec3 cB = B->comPos();

    /* Topology: B's root hangs off this ship's port part -- the ports are the joint. */
    Part *bRoot = B->rootPart();
    bRoot->parent = portA;

    for(Part *q : B->parts) { q->owner = this; }   // they are OUR parts now
    // Inventory in B's containers rides B's vehicle via the container's owner.
    {
        std::vector<Part *> stack;
        for(Part *q : B->parts) { stack.push_back(q); }
        while(!stack.empty()) {
            Part *p = stack.back(); stack.pop_back();
            for(Part *it : p->contents) {
                it->owner = this;
                stack.push_back(it);
            }
            for(Part *suit : p->seats) {
                if(suit != nullptr) {
                    suit->owner = this;
                    stack.push_back(suit);
                }
            }
        }
    }
    parts.insert(parts.end(), B->parts.begin(), B->parts.end());
    B->parts.clear();
    // B's cached silhouette went with its parts (and its key with it)
    B->aeroSilParts.clear();
    B->aeroSilPartAtt.clear();
    B->aeroSilPartVis.clear();
    B->aeroSilPartCdA.clear();
    B->aeroSilPartProj.clear();
    B->aeroSilPartCp.clear();
    B->aeroSilPartCdSupA.clear();
    B->aeroSilPartPtr.clear();
    B->aeroSilNode.clear();
    B->aeroSil.clear();
    B->aeroGeomValid = false;
    /* And so did B's fuel cache (#984): memberOf_ names positions in B::parts, which is
       empty from the line above. The dock caller retires B and game.h promises a retired
       hull is never read again, but "an emptied hull has an empty cache" is only worth
       having if it holds when the hull empties rather than whenever something else gets
       round to it. buildFuelGroups() with no parts leaves memberStart_ = {0}, nothing
       indexed, and no drain-layer slots. */
    B->buildFuelGroups();
    fuelLinks.insert(fuelLinks.end(), B->fuelLinks.begin(), B->fuelLinks.end());
    B->fuelLinks.clear();

    /* Nothing to do for crew: a seat belongs to its capsule Part, and the parts
       moved above. */

    /* Stage counters: the union -- the more-advanced ship (lower counter and floor)
       governs. */
    if(B->totalStages_ > totalStages_) { totalStages_ = B->totalStages_; }
    if(B->activeStage_ < activeStage_) { activeStage_ = B->activeStage_; }
    if(B->minStage_ < minStage_) { minStage_ = B->minStage_; }

    clearThrust();
    clearRotCmd();

    /* B's seams move in BEFORE the new seam, so popping the last peels the outermost
       dock (B) first. */
    seams.insert(seams.end(), B->seams.begin(), B->seams.end());
    B->seams.clear();
    seams.push_back(DockSeam{ .port = portA, .root = bRoot, .name = bName,
                              .wheels_enabled = B->wheels_enabled,
                              .surfaces_enabled = B->surfaces_enabled,
                              .rcs_attitude_enabled = B->rcs_attitude_enabled,
                              .tvc_enabled = B->tvc_enabled,
                              .sas_turn_rate = B->sas_turn_rate,
                              .rcs_thrust_frac = B->rcs_thrust_frac,
                              .rcs_attitude_frac = B->rcs_attitude_frac,
                              .gear_stowed = B->gearStowed });   // #1305

    // Rebuild as the union and regroup fuel: the ports are fuel barriers, so the two
    // fuel systems stay separate.
    rebuildCompound();
    buildFuelGroups();
    // The merge renumbered the groups AND brought in tanks this ship never
    // sampled, so --drain-log has no valid baseline for them.
    dropDrainWindow();
    const glm::dvec3 vOut = (mA * vA + mB * vB) / (mA + mB);
    SetVelocity(hull, vOut);
    /* #1053: and the spin comes from the pair's angular momentum about that same centre,
       not from A's alone. A rigid merge is entitled to lose each body's OWN spin -- the
       weld is inelastic, which is why the linear half blends rather than bounces -- but it
       is not entitled to lose angular momentum, and until now the absorbed hull's I*w
       simply disappeared: dock a still probe nose-first into a station that turns for
       artificial gravity and the station's rotation was deleted at contact, with no
       torque and no toast. The orbital terms belong to the same law: an off-axis capture
       carries r x m v about the shared centre. For the head-on approach the ports demand
       they are ~0 (r and v lie along the same line), so they only bite on a glancing
       capture -- which is exactly when the merged hull should start turning.
       What this does NOT do is invent a rotation: the pair's L, over the merged hull's own
       I, which rebuildCompound() above has just re-solved from the union. */
    const glm::dvec3 com = (mA * cA + mB * cB) / (mA + mB);
    const glm::dvec3 L = iA * wA + iB * wB
                       + glm::cross(cA - com, mA * (vA - vOut))
                       + glm::cross(cB - com, mB * (vB - vOut));
    SetAngVelocity(hull, spinForAngularMomentum(L));
}

Vehicle * Vehicle::extractSubtreeAsShip(Part *root, const std::string &name, double t) {
    if(root == nullptr) { return nullptr; }
    bool found = false;
    for(Part *p : parts) { if(p == root) { found = true; break; } }
    if(!found) { return nullptr; }   // ordinary after an outer cut on the same stage

    // The subtree: `root` plus its descendants (BFS over the children map).
    std::map<Part *, std::vector<Part *>> children;
    for(Part *p : parts) {
        if(p->parent != nullptr) { children[p->parent].push_back(p); }
    }
    std::set<Part *> droppedSet;
    std::vector<Part *> dropped;
    droppedSet.insert(root);
    dropped.push_back(root);
    for(size_t i = 0; i < dropped.size(); i++) {
        auto it = children.find(dropped[i]);
        if(it == children.end()) { continue; }
        for(size_t k = 0; k < it->second.size(); k++) {
            Part *q = it->second[k];
            if(droppedSet.count(q)) { continue; }
            droppedSet.insert(q);
            dropped.push_back(q);
        }
    }
    if(droppedSet.size() == parts.size()) {
        /* A caller that has to explain this refusal says "this part is the ship's root".
           That holds only while the parent edges form a tree -- a cycle inside one ship
           reaches every part while the root still has a parent -- so trap the state that
           would make the sentence a lie. Sound for a tree: a non-null parent inside
           `parts` would be both an ancestor and a descendant of `root`. */
        assert(root->parent == nullptr);
        return nullptr;      // can't split the whole ship
    }

    /* New frame S' = the root's old frame: x' = R_r^T (x - p_r),
       R' = R_r^T R. */
    const glm::dvec3 pR = root->localPos;
    const glm::dmat3 RR = root->localRot;

    // Rigid velocity of the dropped side's COM (before the rebase --
    // partPos needs the current hull).
    double M = 0.0;
    glm::dvec3 comDropped(0.0);
    // effectiveMass: same basis as the rest of the simulation
    for(Part *q : dropped) {
        const double m = q->effectiveMass();
        M += m;
        comDropped += m * partPos(q);
    }
    comDropped /= M;
    const glm::dvec3 vOut = GetVelocity(hull)
                          + glm::cross(GetAngVelocity(hull), comDropped - comPos());
    const glm::dvec3 w = GetAngVelocity(hull);
    glm::dvec3 rootWorldPos; glm::dmat3 rootWorldRot;
    partWorldPose(root, rootWorldPos, rootWorldRot);

    // same frame/home/sun: the split is local
    Vehicle *nv = new Vehicle();
    nv->name = name;
    nv->defPath = "";
    nv->setSoi(frame, t);
    nv->home = home;
    nv->sun = sun;
    nv->scenario = nullptr;
    // A split survivor is the same vessel: keep the original's grip (a plain Vehicle
    // here would lose a subclass's setting).
    nv->hullFriction = hullFriction;
    /* ...and its ORDERS. The enable switches are the pilot's, not the stage's
       (#425 D-2, #649): a hull that had its drums or its plates switched off keeps them
       off across a staging event or an undock. Left out, the constructor's defaults
       quietly re-open a door the player shut, and the readouts then quote authority the
       pilot declined to spend. Latent since #425 D-2 because nothing could write either
       mask until #649 put a handle on them.
       By DEFAULT the orders that cross are the FLYING hull's: the subtree leaving is
       part of this hull, and this hull's switches are the last anyone set for it. The
       exception is a cut at a SEAM ROOT (#657) -- the edge being broken is a dock joint,
       and the hull on the far side of it was a vessel in its own right, so the seam pass
       below hands it the orders IT arrived with. An UNDOCK is that cut. So is a stage
       press on a docked vessel whose own root part is the staged decoupler:
       Game::stageVehicle (game.cpp) extracts at the decoupler itself, not at its child,
       and since the VAB's root part is simply whatever was placed first, a player can
       build that vessel. It gets the same answer, which is the right one -- it is the
       same edge, and those are the same switches. */
    nv->wheels_enabled = wheels_enabled;
    nv->surfaces_enabled = surfaces_enabled;
    nv->rcs_attitude_enabled = rcs_attitude_enabled;   // #595's door travels too
    nv->tvc_enabled = tvc_enabled;                     // #768's door travels too
    /* A stow is a switch the player set and expects to find as left (#1305), so it
       crosses a stage or undock the way the orders above do -- and it has to: a hull
       separating at 20 km with its gear away must not be handed gear it never asked
       for, and the half left behind must not suddenly grow some. Unlike brakesOn
       below, there is no physics at the seam to decide: both sides simply keep the
       latch they were flying with. A cut at a SEAM ROOT overrules that with the latch
       the leaving hull ARRIVED with (DockSeam::gear_stowed), which is what makes an
       undock return the switch rather than the survivor's. */
    nv->gearStowed = gearStowed;
    nv->sas_turn_rate = sas_turn_rate;                 // #678's dial travels too
    nv->rcs_thrust_frac = rcs_thrust_frac;             // #1067's the same way
    nv->rcs_attitude_frac = rcs_attitude_frac;         // #1124's second dial too
    /* The difficulty scalars travel with the hull too (#1378). tick.cpp re-syncs them
       onto every ship once per tick, BEFORE its substep loop, while a stage press or an
       undock creates this hull INSIDE that loop -- so without these lines the survivor
       runs the constructor's defaults until the next tick, which off rails is one
       substep but off-rails-catch-up can be several. For exhaust_scale and drag_cd that
       was always a rounding error; a hull-lift scale of 0 is a qualitative switch, and a
       decoupled lifting half briefly growing lift it was told not to have is the kind of
       thing that reads as a physics bug. Cheap enough to just be right. */
    nv->exhaust_scale = exhaust_scale;
    nv->drag_cd = drag_cd;
    nv->hull_lift_scale = hull_lift_scale;
    /* What still does NOT travel is the rest of the per-hull control state: brakesOn,
       throttle and the latched slew mode are per-hull and ARE saved (save.cpp), yet a
       hull that docks -- or stages -- comes back out resting, lever idle, SAS unlatched.
       Not decided here, and not this ticket's question: the orders above are the ones a
       player sets and expects to find as left, whereas a throttle and an aim belong to a
       program that stopped running. (The journal side of "what a split owes a vessel's
       history" is #49.)
       The same rule covers the aero readout block, including lastDynPressurePeak (#675):
       a minted hull starts its own history, so a booster cut at max-Q prints qpeak=- for
       the q it was standing in a substep ago. Deliberate for now -- the peak is a claim
       about a COM this hull did not have until the cut, and inheriting the parent's would
       bill the survivor and the leaving half with the same worst q. #49 is where that
       question gets answered, not here. */

    /* Keep the original order (parent before child): the save format resolves parents
       by reference. Rebase the poses into S'. */
    std::vector<Part *> nvParts;
    for(size_t i = 0; i < parts.size(); i++) {
        if(!droppedSet.count(parts[i])) { continue; }
        Part *q = parts[i];
        q->localPos = glm::transpose(RR) * (q->localPos - pR);
        q->localRot = glm::transpose(RR) * q->localRot;
        q->gimbal[0] = q->gimbal[1] = 0.0;  // the old ship's deflection is not this stage's
        nvParts.push_back(q);
    }
    root->parent = nullptr;   // root of the new ship
    nv->parts = nvParts;
    for(Part *q : nvParts) { q->owner = nv; }   // the dropped side is ITS ship now
    // inventory follows its container
    {
        std::vector<Part *> stack;
        for(Part *q : nvParts) { stack.push_back(q); }
        while(!stack.empty()) {
            Part *p = stack.back(); stack.pop_back();
            for(Part *it : p->contents) {
                it->owner = nv;
                stack.push_back(it);
            }
            for(Part *suit : p->seats) {
                if(suit != nullptr) {
                    suit->owner = nv;
                    stack.push_back(suit);
                }
            }
        }
    }
    /* Where the crew sits on a hull that has just lost its seat, or never named one.
       A capsule first: `controller` is the SEAT -- the first-person eye, the boot
       camera's initial focus, the Vessel window's home distance (#573) -- and the rule
       here used to be "the first reaction wheel", which #571 left meaning nothing but
       an actuator: the eye lands on whatever the wheels happen to be bolted to, at that
       part's own pose. With no capsule left on either hull, the part this ship is
       rooted at is the honest guess -- it is at least the part everything about the
       ship is measured from (attitudeRef()). Same rule as ShipDef::controllerIndex(). */
    auto seatOf = [](const std::vector<Part *> &ps, Part *fallback) {
        for(Part *p : ps) { if(p->isCapsule()) { return p; } }
        return fallback;
    };
    nv->controller = seatOf(nvParts, root);

    // fuel links: both endpoints dropped -> the new ship; both kept ->
    // this ship; crossing the cut -> dangling, dropped.
    std::vector<FuelLink> nvLinks, keepLinks;
    for(size_t k = 0; k < fuelLinks.size(); k++) {
        const bool fIn = droppedSet.count(fuelLinks[k].from) > 0;
        const bool tIn = droppedSet.count(fuelLinks[k].to) > 0;
        if(fIn && tIn) { nvLinks.push_back(fuelLinks[k]); }
        else if(!fIn && !tIn) { keepLinks.push_back(fuelLinks[k]); }
    }
    nv->fuelLinks = nvLinks;
    fuelLinks = keepLinks;

    /* seams: the same containment rule as fuel links. */
    std::vector<DockSeam> nvSeams, keepSeams;
    DockSeam cut{};   // {} so the unused port/root/name are not indeterminate
    bool cutFound = false;
    for(size_t k = 0; k < seams.size(); k++) {
        const bool portIn = droppedSet.count(seams[k].port) > 0;
        const bool rootIn = droppedSet.count(seams[k].root) > 0;
        if(portIn && rootIn) { nvSeams.push_back(seams[k]); }
        else if(!portIn && !rootIn) { keepSeams.push_back(seams[k]); }
        else if(rootIn && seams[k].root == root) {
            /* The seam is cut at ITS root end: the joint is this subtree's own root and
               the port is left behind. Its frozen orders go to the hull that leaves
               (#657), not to us -- the survivor was never flown on them. Copied, not
               pointed at: `seams` is reassigned below.
               The `root == root` test restates what the two flags already say, and that
               is deliberate: absorbShip hangs seam.root directly off seam.port, and
               `Part::parent` is written in only three places in src/ (Vehicle::attach,
               absorbShip, and this function's own re-root of the split), so a dropped
               subtree that holds a port always holds the child hung off it. A crossing
               seam is therefore always a root-end cut. Said here because the alternative
               is a reader enumerating four cases to work out that the fifth cannot
               happen. */
            cut = seams[k];
            cutFound = true;
        }
    }
    nv->seams = nvSeams;
    seams = keepSeams;
    if(cutFound) {
        nv->wheels_enabled = cut.wheels_enabled;
        nv->surfaces_enabled = cut.surfaces_enabled;
        nv->rcs_attitude_enabled = cut.rcs_attitude_enabled;
        nv->tvc_enabled = cut.tvc_enabled;
        nv->sas_turn_rate = cut.sas_turn_rate;
        nv->rcs_thrust_frac = cut.rcs_thrust_frac;
        nv->rcs_attitude_frac = cut.rcs_attitude_frac;
        nv->gearStowed = cut.gear_stowed;   // #1305: its own latch, not the survivor's
    }

    /* A kerbal follows its capsule automatically: the seat is containment on
       the capsule Part, which the split above already routed. */

    {
        std::vector<Part *> keep;
        for(Part *p : parts) { if(!droppedSet.count(p)) { keep.push_back(p); } }
        parts.swap(keep);
    }
    const bool controllerDropped = (controller != nullptr && droppedSet.count(controller) > 0);
    rebuildCompound();
    if(controllerDropped) { controller = seatOf(parts, parts[0]); }
    clearThrust();
    buildFuelGroups();
    dropDrainWindow();   // the regroup just renumbered the tanks --drain-log tracks

    /* Finalize (no tank re-seed), place at the root's world pose, give it its COM
       velocity. The caller enters it into the world. */
    nv->finalize();
    // Its parts left the active ship mid-tick, still armed; this ship was never commanded.
    nv->clearThrust();
    nv->placeShip(rootWorldPos, rootWorldRot);
    nv->setVelocity(vOut);
    SetAngVelocity(nv->hull, w);
    return nv;
}

glm::dmat4 Vehicle::renderXform(Frame *renderFrame) const {
    if(frame == renderFrame) { return glm::dmat4(1.0); }
    return glm::translate(frame->GetPositionRelTo(renderFrame))
         * glm::dmat4(frame->GetOrientRelTo(renderFrame));
}

void Vehicle::Draw(const Camera* camera, Frame *renderFrame) {
    // Light direction (sun -> ship COM) in the render frame's axes. The ship's own
    // position keeps it defined inside the sun's own SOI.
    const glm::dvec3 com_root =
        frame->root_orient * get_center_of_mass() + frame->root_pos;
    glm::vec3 sunlightVec =
        glm::vec3(TerrainBody::LightDirFrom(com_root, sun, renderFrame));

    const glm::dmat4 xform = renderXform(renderFrame);

    /* Precision: ONE common shift (the absolute COM), per-part models COM-relative in
       small coords. Absolute per-part coords round onto the huge coords' ULP grid and
       shake the ship apart. */
    const glm::dmat4 xformShip = xform * glm::translate(get_center_of_mass());

    /* One planet-shadow test per ship per frame, not one per part (#119): its march
       resolution is far coarser than a ship, so per-part sampling buys nothing. */
    const float shadow = ComputeTerrainShadow(m_parent, frame,
                                              get_center_of_mass(), sun);

    /* Deflected fins swing on their VISUAL hinge (controlSurfaceVisualRot):
       the mesh tips the same way its own force bends. A surface hinges along
       its own SPAN, which its part pose already carries (#453), so there is no
       ship frame to hoist and no per-axis selector to consult: a v-tail fin's
       hinge is its own slanted span, and a mirrored mount's is upside down
       along with its deflection. */
    for(Part *p : parts) {
        /* A stowed wheel or footpad is not on the hull any more (#1305) -- no mesh,
           and no oleo sleeve to fill the air a slide would have opened (slide= is
           moot for a part that draws nothing, so sleeveDrawn goes to the "nothing
           drawn" sentinel rather than keeping last frame's post). */
        if(gearHidden(p)) { p->sleeveDrawn = -1.0; continue; }
        // One body per ship, so a part's pose is derived, not read off its own body.
        glm::dvec3 pp; glm::dmat3 pr;
        partPoseRelCom(p, pp, pr);
        if(p->def != nullptr && p->def->control_area > 0.0 && p->controlDefl != 0.0) {
            pr = glm::mat3_cast(controlSurfaceVisualRot(p->controlDefl, pr)) * pr;
        }
        /* A landing strut TELESCOPES (#1166). `travel` is measured from the strut fully
           stretched, so the stroke it has not used used to be the air under the wheel --
           gap + comp == travel -- and shortening it to fix the look shortened the landing
           cushion with it. The mesh now slides along the part's own strut axis (-Z, the
           axis applyGroundForces rays down) by the spare stroke less the authored float,
           so the drawn wheel/footpad holds `wheel_float`/`leg_float` of clearance whatever
           the compression. Draw-only: the collision hull keeps the part's nominal pose, so
           the strut still owns all of its travel as clearance. A strut that has NEVER been
           computed (strutComp < 0) keeps the authored pose: there is no load to answer yet,
           and a hull planted pad-on-ground -- or a launched one held paused -- would otherwise
           show its pads travel - float under the deck until the law first runs. */
        double slide = 0.0;
        if(p->def != nullptr && p->strutComp >= 0.0) {
            if(p->def->isGearWheel()) {
                slide = wheel::visualSlide(p->def->wheel_travel, p->strutComp,
                                           p->def->wheel_float);
            } else if(p->def->isLeg()) {
                slide = wheel::visualSlide(p->def->leg_travel, p->strutComp,
                                           p->def->leg_float);
            }
        }
        const glm::dmat4 model = glm::translate(pp) * glm::dmat4(pr)
                                 * glm::translate(glm::dvec3(0.0, 0.0, -slide));
        /* A person, not a module: the flat green texture is tinted per kerbal
           (crew.h), so kerbals who walk at the same time are not clones. A
           seated suit is not in `parts` and a pad suit is not drawn at all, so
           in practice this colors the one walking kerbal. Only a kerbal-type
           part owns a profile (part.h), so every other part stays neutral. */
        DrawOpts opts;
        if(p->kerbal != nullptr) { opts.tint = p->kerbal->tint(); }
        p->body->DrawAt(camera, sunlightVec, shadow, model, xformShip, opts);

        // shroud: the open cylinder hides the engine below
        if(p->shroud != nullptr && hasChildBelow(p)) {
            DrawModelAt(camera, p->shroud, p->body->shader,
                        p->shroud_texture, model, sunlightVec, shadow, xformShip);
        }

        /* THE OLEO SLEEVE (#1302). The slide above moves the WHOLE mesh, and a gear's
           mesh top is authored flush with its surface node, so a strut with spare
           stroke draws its upper end `slide` below the hull it is bolted to: the wheel
           reads right (drawgap = wheel_float) while the strut becomes a detached stub.
           A `sleeve` mesh is authored as a unit post spanning local z 0..1; hang it from
           the part's surface node and scale it to the slide, so it fills exactly the air
           the slide opened and the strut meets the hull again at any compression. The
           mount end never moves -- node, attach and collision hull keep the part's
           nominal pose -- so picking and physics are untouched.
           slide <= 0 draws no sleeve because the mesh top has already gone PAST the
           mount: at comp = 1.25 x travel the post ends up ~0.12 m inside the hull,
           which is #1216/#1268's bottoming-out regime, not something this fills.
           load_parts_catalog refuses a sleeve whose node is off the strut axis or not
           flush with the mesh top, so the geometry below cannot be nonsense. */
        if(slide > 0.0 && p->sleeve != nullptr) {
            const Node *srf = p->def->findSurfaceNode();
            assert(srf != nullptr);
            const glm::dmat4 sleeveModel =
                glm::translate(pp) * glm::dmat4(pr)
                * glm::translate(srf->pos)
                * glm::translate(glm::dvec3(0.0, 0.0, -slide))
                * glm::scale(glm::dvec3(1.0, 1.0, slide));
            DrawModelAt(camera, p->sleeve, p->body->shader, p->sleeve_texture,
                        sleeveModel, sunlightVec, shadow, xformShip);
            p->sleeveDrawn = slide;
        } else {
            p->sleeveDrawn = -1.0;
        }

        /* Deployed canopy (PartDef.chute_mesh): a quad at the canopy anchor. Placeholder
           visual -- the analytic physics acts at this SAME anchor. */
        if(p->chute == ChuteDeployed && p->chute_mesh != nullptr) {
            const double side = std::sqrt(p->def->chute_area);
            const glm::dmat4 cmodel = model
                * glm::translate(glm::dvec3(
                      0.0, 0.0, PartDef::chuteCanopyOffset(*p->def)))
                * glm::scale(glm::dvec3(side, side, side));
            DrawModelAt(camera, p->chute_mesh, p->body->shader,
                        p->chute_texture, cmodel,
                        sunlightVec, shadow, xformShip);
        }
    }
}

/* Attitude amounts arrive normalized to +-1 of the ship's authority (see
   ShipCmd). Out of range is a sender bug; assert catches it -- no build here
   defines NDEBUG, so that fires in the shipped binary too. The clamp is for what a
   broken sender leaves behind: every consumer gates on `stick[i] != 0.0f`, which a
   NaN PASSES, so a non-finite demand must fail CLOSED (as in drag.h's NaN rule and
   attitudeTorqueAbout's NaN axis) rather than arm NaN torque for the whole tick. */
static float normCmd(float a) {
    assert(a >= -1.0f && a <= 1.0f && "attitude amount must be normalized to +-1");
    if(a < -1.0f) { return -1.0f; }
    if(a > 1.0f)  { return 1.0f; }
    return std::isfinite(a) ? a : 0.0f;
}

void Vehicle::Command(ShipCmd cmd, bool simActive, double step) {
    if(not simActive)
        return;
    switch(cmd.type) {
        case ThrottleUp:
            // A rate, not a per-tick step: the ramp must feel the same at any
            // --physics-hz.
            assert(step > 0.0 && "throttle ramp needs the tick's duration");
            adjustThrottle(0.6f * (float)step);
            throttleKeyHeld_ = true;    // the player is on the lever THIS tick (#400)
            break;
        case ThrottleDown:
            assert(step > 0.0 && "throttle ramp needs the tick's duration");
            adjustThrottle(-0.6f * (float)step);
            throttleKeyHeld_ = true;
            break;
        /* A SETPOINT, and the only channel that is not the player's (#400 F3): a law
           plans with availableAccel(), so it wants a fraction of rated thrust, not a
           ramp whose landing point depends on how long it has been latched. It does
           NOT set throttleKeyHeld_ -- the flag answers "is the PLAYER on the lever",
           which is what lets a law yield to a held key and resume when it is up. */
        case ThrottleSet:
            setThrottle(cmd.amount);
            break;
        case Thrust:
            ApplyThrust(step);
            break;
        /* Stick components in the ship's frame (see the `stick` member), and a
           NORMALIZED demand rather than a key flip (see ShipCmd). The consumers
           scale with it -- wheel torque and surface deflection (both through the one
           demanded torque in applyRotationForce, #426) and the TVC mixer -- so 0.5 is
           half a demand and 0 arms nothing. Note the old spelling forced +-1 off the
           SIGN of `amount`, so an amount of 0 meant full tilt; that reading is gone.
           #425 spends this number across the actuators instead of giving each one the
           full stick. */
        case Pitch:
            stick[1] = normCmd(cmd.amount);
            break;
        case Yaw:
            stick[2] = normCmd(cmd.amount);
            break;
        case Roll:
            stick[0] = normCmd(cmd.amount);
            break;
        /* RCS translation in the ship's own axes (rcsWorldDir). Sign only: a
           thruster group is on or off. Each key writes one component of the tick's
           REQUEST and then hands the whole request to armRcs(), the named writer, so
           the armed field stays a UNIT demand rather than a corner of a cube.
           rcsWorldDir() normalizes for a SHIP, so the unit invariant changes nothing
           there; what it buys is one rule for both paths, since the suit's
           rcsWorldDir (eva.h) returns the field exactly as it stands.
           The request is what makes three keys an even diagonal: normalizing the
           PREVIOUS answer instead used to rewrite one component to +-1 and rescale the
           rest, so the last key armed kept the full share and earlier ones shrank --
           N+I+L thrust along (.707,.5,.5), not (.577,.577,.577) (measured on
           rcs_box_pair, tmp/aero/n580_rcs.log). Holding a key and its opposite is
           still last-writer-wins, like a centered stick. */
        case RcsNose:
            rcsRequest.z = (cmd.amount >= 0) ? +1.0 : -1.0;
            armRcs(rcsRequest);
            break;
        case RcsUp:
            rcsRequest.y = (cmd.amount >= 0) ? +1.0 : -1.0;
            armRcs(rcsRequest);
            break;
        case RcsRight:
            rcsRequest.x = (cmd.amount >= 0) ? +1.0 : -1.0;
            armRcs(rcsRequest);
            break;
        /* The latched Autopilot mode (#424): mutually exclusive, held until
           toggled again. That rule lives HERE rather than in the Autopilot
           window, the Z/B key handler or --autopilot, so an autopilot that wants
           to engage a mode asks for it the way the player does and gets the same
           semantics. `slewRequest` is the REQUEST; tick.cpp copies it into `slew`
           while it is non-none, which is also what leaves the rails.
           `SlewNone` in the command is a construction bug, not a request to
           disengage: ShipCmd's default would otherwise turn a forgotten `mode`
           into a silent release. Releasing means sending the mode that is latched. */
        case Sas:
            assert(cmd.mode != SlewNone && "ShipCmd(Sas) must name a mode");
            slewRequest = (slewRequest == cmd.mode) ? SlewNone : cmd.mode;
            break;
        /* The aim a SlewFree law steers at (#606). A STATE write like ThrottleSet, NOT a
           latch: it never engages a mode, so a law that never sends ShipCmd(Sas,
           SlewFree) aims at nothing and can be debugged as such. Stored RAW on purpose:
           pointingTo()'s door (#609) fails a zero or NaN ask closed and the [slew] trace
           prints `mode=free no-target`, which is a better record than silently steering
           at the last good direction -- and normalizing here would erase the one state a
           law must be able to express, "I have no target this tick" (prograde of a ship
           sitting still on the pad is not a direction). */
        case Aim:
            slewFreeDir_ = cmd.dir;
            break;
        /* Kill rotation WHILE HELD: the one slew mode that is an override rather
           than a latch, so it writes the engaged copy and dies with clearRotCmd
           when X comes up. The latched spelling is ShipCmd(Sas, SlewKillRot),
           which is what the Autopilot window's "Kill rotation" button and
           --autopilot kill-rot use. */
        case KillRot:
            slew = SlewKillRot;
            break;
    }
}

glm::dvec3 Vehicle::GetVel() {
    return GetVelocity(hull);
}

/* The SETPOINT twin of adjustThrottle (#400 F3). Clamped here rather than asserted
   the way normCmd() asserts an out-of-range attitude demand: an attitude amount is
   normalized to +-1 of the authority BY DEFINITION, whereas a throttle fraction a law
   computes from an acceleration ratio legitimately saturates -- asking for 3 m/s^2 out
   of an engine that can give 1 is asking for 300%, and that is a saturated ask, not a
   sender bug. NaN fails CLOSED to 0 like every other control-state door: thruster_util
   feeds ApplyThrust's fuel rates and comes back as s.throttle in a save file. */
void Vehicle::setThrottle(double frac) {
    thruster_util = (frac >= 1.0) ? 1.0f : ((frac > 0.0) ? (float)frac : 0.0f);
}

void Vehicle::adjustThrottle(float delta) {
    thruster_util += delta;
    if(thruster_util > 1) { thruster_util = 1; }
    if(thruster_util < 0) { thruster_util = 0; }
}

/* One ignited engine's FULL-THROTTLE push (N): rockets at their rated value, jets at the
   speed where they actually peak. That is v = 0 for a jet under the one-stream law
   (drag.h:jetEngine): thrust is 1/2 rho A (w^2 - v^2) with w capped by the authored v_e,
   so it falls monotonically from the pad to nothing at v = v_e. The air has to be the
   LOCAL density and not the authored sea level: a jet at 15 km cannot produce its
   sea-level number, and since #400 this is the number a throttle law sizes a burn with,
   so sea level here would make a high-altitude jet look several times stronger than it
   is. The intake gate is absolute (constants.h:kAirSeaLevelDensity, #630) and the mix
   caps the wake speed rather than gating the whole machine, so this ceiling is the
   honest one on a thin or oxygen-poor world: for the shipped 2 m jet (0.45 m2, v_e 700)
   it is EXACTLY 0 on Jool, Venus and Titan (share 0), 7.7 % of its rating at Kerbin's
   20 km -- that is the intake gate, 0.0774, with the nozzle still binding -- and on Eve's
   datum the sky caps the wake at 154 m/s on the pad, which is 18.9 kN however fast the
   hull is going. */
static double partThrustCeiling(const Part *p, double rho, const DragAtmosphere &atm) {
    if(p->isJet()) {
        return jetThrust(0.0, rho, atm,
                         p->def->jet_fan_thrust, p->jetFuelRate(),
                         p->def->exhaust_velocity, p->def->jet_intake_area);
    }
    return p->thrust();
}

double Vehicle::ceilingSum(const glm::dvec3 *want) {
    const int as = activeStage();
    DragAtmosphere atm; double alt = 0.0;
    const double rho = airProfileAtCom(atm, alt) ? airDensity(atm, alt) : 0.0;
    /* Frame S once. partAxis() re-solves it per part, and a law asks this every tick of
       a 51-part hull; the rest of this file reads it once per substep for the same
       reason (see "Frame S read once" in the aero pass). Only the directional caller
       needs it at all. */
    glm::dvec3 sPos;
    glm::dmat3 sRot(1.0);
    if(want != nullptr) { frameS(sPos, sRot); }
    double t = 0;
    for(Part *p : parts) {
        if(!p->isThruster() || p->stage < as) { continue; }
        double share = 1.0;
        if(want != nullptr) {
            /* How much of this engine's ceiling can be brought to bear along the ask.
               Measured from the MOUNT (localRot[2] = the authored +Z, rotated into
               frame S: exactly partAxis(p, 2)), not from partThrustDir(): the nozzle
               may swing anywhere inside its gimbal cone around that mount, while where
               it points this tick is whatever the steering asked for. Reading the live
               deflection would make a law size its burn with the player's stick and
               would DENY a gimballed engine authority it plainly still has. (The two
               rings together reach a little past the authored +/-gimbal_max stop --
               test_gimbal pins the swing -- so this cone is the shared-lateral clamp
               the gimbals are driven by, not a measured envelope.)
               cos(angle - cone) is the share at the best aim inside the cone: 1
               whenever the ask is reachable, negative past cone + 90 deg. Signed,
               because a thruster that can only push the wrong way is a fact a law
               should see rather than a floor at 0 -- and one lever (thruster_util)
               arms every ignited engine, so the push along dir really is the signed
               sum: an up-firing and a down-firing engine cancel for the rest of this
               burn. What this does NOT price is that swinging every nozzle at the ask
               spends the gimbal range the TVC steers with. #608 landed the other side
               of that bill (AttitudeAuthority::tvcTorqueAvailable, and
               availableTurnTorque about an axis), but the two reads are NOT additive:
               an aim that spends the cone along `want` and a turn that budgets the full
               sin(gimbal_max) double-count one lever. Nothing in the model adds them
               today -- tvcSplit only rotates the vector, which does price the axial cost
               of the deflection -- and pricing the CONE's availability is #419's work
               (circulating the gimbals to roll a cluster), not a sum to bolt on here. */
            const double off = acosUnit(glm::dot(sRot * p->localRot[2], *want));
            /* #768: with the TVC door shut the nozzle cannot swing toward the ask, so
               the cone this credits collapses to the mount's own aim. A plan that sized
               a burn on a gimballed aim the player has declined over-promises the same
               way a wheels-off hull would over-promise a turn. */
            const double cone = tvc_enabled ? p->def->gimbal_max : 0.0;
            share = std::cos(std::max(0.0, off - cone));
        }
        t += share * partThrustCeiling(p, rho, atm);
    }
    return t * exhaust_scale;
}

double Vehicle::availableThrust() {
    return ceilingSum(nullptr);
}

double Vehicle::availableAccel() {
    /* m/s^2 at full throttle at the CURRENT mass. A burn plan wants this and not the
       thrust: what a stage can do to this hull HERE, so a throttle law can size a burn
       without reading back the throttle it is writing (#400). Draining propellant makes
       it a pessimistic bound -- getMaxTWR() is the optimistic end of that range. */
    return availableThrust() / getMass();
}

double Vehicle::availableAccelAlong(const glm::dvec3 &dir) {
    /* Fail CLOSED on a bad ask, because "bad" is worse than NaN here: glm's own
       normalize of a zero vector is NaN, glm::clamp does not rescue a NaN, and
       std::max(0.0, NaN) is 0.0 -- so the share would come out cos(0) = 1. A bad aim
       would read as FULL authority along nothing, which for a throttle law is a
       full-throttle burn in a direction nobody asked for. Delete this guard and the
       bad-ask pins go red at 10.0, not at NaN. The length covers the whole family:
       NaN for a NaN component, 0 for a subnormal ask whose length underflows, and inf
       for an infinite or overflowingly large one (an inf component normalizes to NaN
       and takes the same road to 1.0, so it must be stopped here too). The
       clamp-then-max shape is not local to this function: #622. */
    const double L = glm::length(dir);
    if(!(L > 0.0) || !std::isfinite(L)) { return 0.0; }
    const glm::dvec3 want = dir * (1.0 / L);   // unit; also skips a second length()
    return ceilingSum(&want) / getMass();
}

bool Vehicle::canBurn() {
    /* The same predicate ApplyThrust sizes each engine's draw with -- s = min over
       propellants of (available / desired), and s <= 0 means no burn -- asked as a
       yes/no rather than a fraction. A fraction would be the wrong shape for the ceiling
       beside it: an engine sizes its last tick by that share (burnShare), so ANY
       propellant at all can still produce thrust for a slice of a second -- rockets have
       always done this and jets do since #638. Availability is asked
       per engine, because availableResourceMass walks THAT engine's fuel groups: a live
       engine walled off by a fuel barrier has no drain layers at all (fuelDrainLayers,
       group -1) and reads false while the stacks are full. */
    const int as = activeStage();
    bool want[(int)ResourceType::Num];
    double total[(int)ResourceType::Num];
    for(Part *p : parts) {
        if(!p->isThruster() || p->stage < as) { continue; }
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            want[r] = p->def->propellant_rate[r] > 0.0;
        }
        /* One sweep for the engine's whole propellant set rather than one per
           propellant (#934); the sums are the same ones availableResourceMass builds. */
        layerFuelTotals(p, want, total);
        bool has_every = true;
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            if(want[r] && total[r] <= 0.0) { has_every = false; break; }
        }
        if(has_every) { return true; }   // isThruster() already means one rate > 0
    }
    return false;
}

/* The press question, live (#928): has this stage taken everything it was built to
   take? staging.cpp's computeStaging answers the same question when it draws the
   staging table the VAB shows: a stage burns "until the parts it will drop hold
   nothing the lit engines can draw" (its drainableIn(drop)), and where the drop set
   holds nothing drinkable it burns everything reachable instead (drainAll). Copying
   the criterion rather than inventing one is the point: the VAB says
   `stage 4: 106424.0 -> 53542.2 kg` for mars_explorer_mk1, and an autopilot that
   pressed by a different rule would be flying a rocket the design table never
   promised.

   Why not ask each engine what it has: availableResourceMass() answers for ONE
   engine, walking THAT engine's drain layers, so five engines fed from one core
   pool each see the whole pool and the reading over-counts by the number of sharers
   -- a press would fire when the pool has five times the burn it really has left
   (#928's rule 4). Here the pool is billed ONCE, against the parts that hold it, so
   sharers cannot count the same tank twice.

   The choice between the two targets is made ONCE PER STAGE, not every tick, exactly
   as computeStaging makes it once per burn (`drainAll = !row.drops ||
   drainableIn(drop) <= 1e-12`, staging.cpp:785). Re-deciding it live is a real bug on
   the standard asparagus shape: the moment the boosters' own tanks empty, dropFuel
   falls to zero and the per-tick reading flips to the fallback target -- the KEPT core
   tank -- so the press waits for the whole stack to burn out and the dry boosters ride
   for minutes. mars_explorer_mk1 at Kerbin did exactly that: the four booster groups
   read 0.0 kg while g2 still held 5.7 t, and no press fired.

   The known gap is the one staging.cpp has too: two engines in DIFFERENT fuel groups
   that each reach a common upstream pool bill that pool to their own reachable set,
   so on that geometry a press can land a little late. No shipped hull is built that
   way today (the asparagus links in res/ships hang off one group per stage).

   RCS and the suit are not here: isThruster() is rockets and jets, and the drains
   that bill those ride in other calls, exactly as --dv-log's cursor notes. A stage
   whose only liquid is hydrazine has nothing to wait for. */
bool Vehicle::stageIsDue() {
    if(stagesLeft() <= 0) { return false; }   // no press left to be due for
    const int as = activeStage();
    /* Which fuel groups the IGNITED engines can drink from, and which resources
       they actually burn. A tank of something none of them draws is inert mass on
       this stage, and dropping it costs nothing -- so it must not hold the press.
       A sorted vector, not a std::set: this runs every logic tick while an ascent
       law is armed, and the set was one node allocation per group per tick (#942).
       Sorted once, then binary_search -- the group count is a handful, so the sort
       is free and the lookups replace a tree walk each. */
    dueReach_.clear();   // a member, not a local: this runs every tick (#1131)
    bool burn[(int)ResourceType::Num] = {false};
    for(Part *p : parts) {
        if(!p->isThruster() || p->stage < as) { continue; }
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            if(p->def->propellant_rate[r] > 0.0) { burn[r] = true; }
        }
        if(p->fuelGroup < 0) { continue; }   // walled off: no drain layers at all
        /* groupOf is every group the engine can drink from, once, whatever layer it
           sits in -- the layer boundaries only matter to a pro-rata drain. */
        const FuelLayers &layers = fuelDrainLayers(p);
        dueReach_.insert(dueReach_.end(), layers.groupOf.begin(), layers.groupOf.end());
    }
    std::sort(dueReach_.begin(), dueReach_.end());
    dueReach_.erase(std::unique(dueReach_.begin(), dueReach_.end()), dueReach_.end());
    if(dueReach_.empty()) { return false; }   // nothing ignited that can drink

    const std::vector<Part *> drop = droppedPartsAtStage(as);
    // droppedPartsAtStage returns address order (see its note), which is what a
    // binary search needs -- no second copy into a set.
    double dropFuel = 0.0, allFuel = 0.0;
    /* This sum walks `parts`, not the group table the four drain sites use (#974), and
       that is not an oversight (#984). The table answers "which tanks can THIS engine
       drink, layer by layer", which pays for itself per engine per substep; this is one
       cross-group sum per logic tick that still needs each Part* for the drop-set lookup
       below, so routing it through the table adds a group loop and a member -> part hop
       to save nothing. #934 is the ticket that wants this per-tick walk cached; that is
       where this cost comes down, not by changing its shape. */
    for(Part *p : parts) {
        if(!p->isTank()) { continue; }     // consumeResourceMass drains tanks, only
        if(!std::binary_search(dueReach_.begin(), dueReach_.end(), p->fuelGroup)) { continue; }
        double m = 0.0;
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            if(burn[r]) { m += p->resources.current[(int)r]; }
        }
        allFuel += m;
        if(std::binary_search(drop.begin(), drop.end(), p)) { dropFuel += m; }
    }
    /* The gram floor is not a fudge for the same reason staging.cpp's 1e-12 is not:
       a planned sim can land exactly on zero, while a live drain leaves float
       residue (consumeResourceMass clamps each share at a tank's own level). A gram
       of propellant on a hull measured in tonnes is neither a burn nor a reason to
       hold a stage. */
    const double kStageEmptyKg = 1e-3;
    /* Stamped once per stage (see the header of this function): what the VAB would
       see for this row at the moment its burn starts. The identity is the DROP SET,
       not the hull -- a crate ejected or a kerbal stepping aboard changes
       parts.size() and leaves this stage's drop set exactly as it was, and
       re-stamping at that moment re-derives the target from a drop set that has
       already run dry, which is the bug above wearing #928's clothes again. */
    if(stageStamp_.stage != as || stageStamp_.nDropParts != drop.size()) {
        stageStamp_ = {as, drop.size(),
                       drop.empty() || dropFuel <= kStageEmptyKg};
    }
    return (stageStamp_.drainAll ? allFuel : dropFuel) <= kStageEmptyKg;
}

void Vehicle::ApplyThrust(double step) {
    /* #1333: publish first, every tick. A hull coasting on zero throttle, an engine
       choked by its sky or starved of fuel, and a hull with no thruster at all all leave
       this function early -- and each must report "spent nothing", not the figure from
       the last tick that did produce. Same rule jetArmed* follows (part.h:253). */
    lastPropFlow = 0.0;
    lastPropThrust = 0.0;
    if(thruster_util == 0.0f) { return; } /* zero throttle: no burn, no plume */
    double spentKg = 0.0;    // kg this tick, as FuelDraw::drawn reported it
    double armedN = 0.0;     // N armed by the parts that spent it
    const int as = activeStage();
    // Jet state shared by all jet parts this tick: air-relative speed, and the air
    // under the COM -- its density AND the composition the jet gate burns against
    // (#630's gate, #637's pairing: one profile, not a density plus a hand-fetch).
    const double v_air = glm::length(airRelativeVel(get_center_of_mass()));
    DragAtmosphere atm; double alt = 0.0;
    const double rho = airProfileAtCom(atm, alt) ? airDensity(atm, alt) : 0.0;
    /* --dv-log: the ship mass as this tick's drains proceed. getMass() walks
       every part and recurses into containment, so take it ONCE here and walk
       it down by what each drain ACTUALLY took (FuelDraw::drawn) instead of
       re-walking once per engine. The cursor only ever sees what this function
       drains -- rockets and jets; RCS, the EVA suit and cargo ride in other
       calls and are picked up by the next getMass() (that RCS/jet gap in the
       budget itself is the known limitation noted in vehicle.h). */
    double dvMass = dv_log_enabled ? getMass() : 0.0;
    for(Part *p : parts) {
        if(!p->isThruster()) { continue; }
        if(p->stage < as) { continue; } /* not ignited yet */
        if(p->isJet()) {
            /* Air-breathing: ONE call answers the push and the drain (drag.h jetEngine).
               They used to be metered apart -- the thrust through jetThrust, the drain
               through jetAirGate -- and both through the same density-and-oxidizer
               factor, which is how #1206's part could hand the flow 178 MW on a 10 MW
               fire. The law now sets the burn from the nozzle's demand and the air's
               oxygen against the pump, and the draw reads that number. */
            const JetS eng = jetEngine(
                v_air, rho, atm, p->def->jet_fan_thrust, p->jetFuelRate(),
                p->def->exhaust_velocity, p->def->jet_intake_area);
            /* #1207: publish the answer BEFORE the gates below can skip it. A jet that
               makes nothing is the case a player cannot debug from a HUD -- choked
               past its nozzle, starved by its pump, or standing in a sky with nothing
               to burn -- and every one of those is a different sentence on the part
               card. This is the same call that sizes the burn, so the card and the
               drain cannot disagree. */
            p->jetArmedThrust = (float)eng.thrust;
            p->jetArmedBurn = (float)eng.burn;
            p->jetArmedAir = (float)eng.air;
            p->jetArmedWake = (float)eng.wake;
            p->jetArmedBound = eng.bound;
            const double T = eng.thrust;
            if(T <= 0.0) { continue; }
            const double flow = eng.burn * (double)thruster_util * step; /* kg this tick */
            /* Size the draw the way the rocket branch does (#638). consumeResourceMass is
               drain-or-nothing, so a jet holding less than one tick of flow used to be
               refused EVERY tick: quiet, with fuel still in the Vessel window, for ever.
               s pays for the thrust too -- an unscaled T would bill momentum the fuel
               never paid for, the same debt #630's ram gate closed. */
            const double avail = availableResourceMass(ResourceType::JetFuel, p);
            const double s = burnShare(avail, flow);
            if(s <= 0.0) { continue; }
            double amt = flow * s;
            if(amt > avail) { amt = avail; }   // see the ULP note on consumeResourceMass
            const FuelDraw drew = consumeResourceMass(ResourceType::JetFuel, amt, p);
            /* Sized first and clamped to what the sizing measured, so this cannot
               refuse -- the same invariant the rocket branch asserts below. Before #638
               the refusal was the bug: quietly, forever, with fuel in the window. */
            assert(drew.ok && "s must cover the jet draw too; no build sets NDEBUG");
            p->armedThrust = (float)(T * thruster_util * exhaust_scale * s);
            m_thrust = 1.0;
            /* #1333: the hull's own figures for this tick. drawn, not flow: the kg that
               left the tanks. A jet's ingested air is not in either sum -- it is not
               carried, and that is exactly why an air-breather's N per kg of ONBOARD
               propellant is so much larger than a rocket's. */
            spentKg += drew.drawn;
            armedN += (double)p->armedThrust;
            /* No delta-v line for a jet -- but the kg it threw out the back IS
               mass the rockets later in parts order no longer push, so the
               --dv-log cursor steps down by it anyway (#531's rule: bill the
               tanks). propSpent_ stays rocket-only, as its name says. */
            if(dv_log_enabled) { dvMass -= drew.drawn; }
            continue;
        }
        /* Size the whole burn by s = min over propellants of (available / desired), so
           they drain in lockstep and the scarcest caps the burn. Sizing BEFORE
           draining is what stops a multi-propellant engine from taking the
           propellants it can get and then failing on one it cannot (#371). */
        double s = 1.0;
        double avail[(int)ResourceType::Num] = {0.0};
        /* One sweep of the layers for the engine's whole propellant set (#934): the
           loop below asked availableResourceMass once per propellant, and each ask
           re-walked this engine's layers, groups and every part on the hull -- per
           substep, per engine. Same sums, same per-tank order, so the clamp further
           down still sees exactly the figure it saw before. */
        bool want[(int)ResourceType::Num];
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            want[r] = p->def->propellant_rate[r] > 0.0;
        }
        layerFuelTotals(p, want, avail);
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            const double rate_r = p->def->propellant_rate[r];
            if(rate_r <= 0.0) { continue; }
            const double desired = rate_r * (double)thruster_util * step;
            // desired <= 0: a zero-length tick
            const double si = burnShare(avail[r], desired);
            if(si < s) { s = si; }
        }
        if(s <= 0.0) { continue; }
        double dm = 0.0;   // kg this engine actually took, for --dv-log
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            const double rate_r = p->def->propellant_rate[r];
            if(rate_r <= 0.0) { continue; }
            double amt = rate_r * (double)thruster_util * step * s;
            /* desired * (avail / desired) is not avail: it can land an ULP above
               it (25 * (7/25) = 7.000000000000000888), and consumeResourceMass
               refuses a draw the pool cannot cover -- so the last tick of an
               ordinary burn failed its own draw and tripped the assert below.
               Clamp to what the sizing loop measured. */
            if(amt > avail[r]) { amt = avail[r]; }
            const FuelDraw drew = consumeResourceMass((ResourceType)r, amt, p);
            assert(drew.ok && "s must cover every draw; no build sets NDEBUG");
            /* Bill the tanks, not the plan (#531): dm goes to --dv-log's rocket
               equation, so it has to be the mass the ship actually lost. `amt` is the
               draw this tick sized, and a pro-rata layer can come a couple of ULP
               under it -- see the FuelDraw note in vehicle.h. */
            dm += drew.drawn;
        }
        p->armedThrust = (float)(p->thrust() * thruster_util * exhaust_scale * s);
        m_thrust = 1.0;
        spentKg += dm;              // #1333: drawn, summed per engine above
        armedN += (double)p->armedThrust;
        /* --dv-log: the rocket-equation side of the budget. Charge this
           engine's draw against the ship mass as it stands AFTER its drain, so
           a multi-engine ship charges each engine at the mass that engine
           actually pushed. Jets are excluded: they shed mass into the air and
           their thrust already balances intake momentum, so they own no
           vacuum delta-v. */
        if(dv_log_enabled && dm > 0.0) {
            const double m_after = dvMass - dm;
            if(m_after > 0.0) {
                const double ve = p->exhaustVelocity() * exhaust_scale;
                dvRocket_ += ve * log(dvMass / m_after);
                propSpent_ += dm;
                dvVeLast_ = ve;   // last rocket in part order: see dv_log()
            }
            dvMass = m_after;
        }
    }
    /* #1333: the hull's draw and its push for THIS tick, both as the drain measured
       them. `step` is the tick the caller stepped, so the division is a rate at tick
       granularity -- which is the granularity --record samples at. Nothing else is
       derived here: the trace's veff= (N per kg/s) and fpd= (kg per m through the air)
       are one division apiece in the sampler, and the two operands are summed nowhere
       else in the game. */
    if(step > 0.0) { lastPropFlow = spentKg / step; }
    lastPropThrust = armedN;
}

/* The two questions the readouts and the mixer ask of one row builder (#649).
   `switchesApply` is ONLY the player's enable switches: hardware mode still honours the
   EC gate and the air, because a dead battery or a vacuum is not what a switch gives up.
   A frame with the Game Debug, Systems and Vessel Info windows open builds these rows once
   apiece on purpose (--steering-log asks for two more, at its own 0.5s gate). Do not "fix" that with a per-frame cache: the rows answer for THIS substep
   -- q, the armed thrust, the ignited stage and the EC verdict all move inside a tick --
   and every consumer reads them mid-substep, so a cached copy would be a stale substep
   wearing the current one's clothes (#649's review pass). If the walk ever gets worth
   optimising, the answer is cheaper rows, not a later read. */
Vehicle::AttitudeAuthority Vehicle::attitudeAuthority() {
    return attitudeAuthorityRows(true);
}

Vehicle::AttitudeAuthority Vehicle::attitudeAuthorityHardware() {
    return attitudeAuthorityRows(false);
}

/* WHAT CAN TURN THIS SHIP RIGHT NOW, in one answer: see AttitudeAuthority in
   vehicle.h for the rows and the axis, and why they must be read per substep.
   Three sets of rows today -- drums, control surfaces (#426) and the gimbals' disk --
   and the attitude laws spend all three through the ONE actuatorSolve call in
   actuateAttitude. The surfaces used to be outside the model: the aero step answered
   the stick directly, so until #568 the shipped skiff had no wheel at all and in air
   its fins were its only authority while the laws saw none of it -- and they out-bill
   a pod's 100 N m drum by two orders of magnitude in flight. RCS pods joined these rows
   with #595, so the laws spend hydrazine through the same solve rather than around it --
   and bill it, which is what the ring's switch (#595) and the slew ceiling (#678) both
   act on. The Vessel
   window prints THIS answer rather than a parts-list rating, so a dead battery reads
   as 0 in the window and in flight rather than quoting a rating the ship cannot spend
   (#572, #418). The part window prints the part's own per-drum rating and its drum
   count. */
Vehicle::AttitudeAuthority Vehicle::attitudeAuthorityRows(bool switchesApply) {
    AttitudeAuthority a;
    const Part *ref = attitudeRef();
    if(ref == nullptr) { return a; }   // no hull, no lever arm, no answer
    /* The mixer's frame: applyThrustForce aims in it and tvcSplit splits about it,
       and since #571 so do the slew/kill-rot laws and the manual stick. The budget
       below, actuateAttitude and those callers all read the same part, so none of
       them can be stated in a frame the others do not use. */
    a.stackAxis = partAxis(ref, 2);
    /* Power gate: the wheels are electric -- no EC, no wheel rows (#418 says a
       dead-ship trace used to read as uncontrolled when the engines were fine).
       A wheel is `torque > 0` (Part::isWheel()), so an empty `wheels` is exactly
       "nothing wheel-shaped is spending authority", with no separate has-a-wheel test.
       THE DRUM'S OWN AXES, not the stack: #576. A single drum levers the line it
       is mounted along, so a stacked one rolls the hull and does nothing else;
       a triad housing (PartDef::wheel_axes == 3, #593) is three orthogonal drums
       and so three rows on the part's own X/Y/Z, which is why it still covers
       three lines when a mount rolls or tilts the box. Every shipped wheel part
       is a triad; the single-drum half of this is what a cheap roll-only part
       would be, and what the sideways_wheel fixture exercises. */
    /* Hardware mode (#649) drops the ENABLE half of that door and keeps the power half:
       the Systems window has to quote what a switch gives up, and a dead battery is not
       something a switch gives up. */
    if(switchesApply ? wheelsPowered() : ecPowersWheels()) {
        /* Two reasons for an empty `wheels`, and they are deliberately the SAME door
           (Vehicle::wheelsPowered, #425 D-2): no EC power (#418), or the hull has the
           drums switched off -- hardware mode (#649) leaves only the first, which is why
           the Systems row behind it can name the reason by asking ecPowersWheels(). Either
           way the hull's per-axis capability drops, the laws see the smaller answer,
           the Vessel window prints it, and a held key is scaled by what is left -- so a
           wheels-off rocket steers on its gimbals rather than pretending to have drums
           it declined to spend. */
        /* Count the rows, then reserve once. The row sets are InlineVec now (#668), so
           a shipped hull never leaves its inline room and this costs nothing: what the
           count buys is that a hull which DOES overflow pays one allocation rather than
           a doubling chain. Before both fixes this walk was the flight frame's single
           biggest allocator -- +85,386 allocations per 20 s of atmospheric flight, 65%
           of that run's whole steady-state total -- because a triad housing is three
           rows at once and a fresh local AttitudeAuthority grew every buffer from zero,
           on a walk that runs every actuation substep AND for every open window that
           quotes authority. Counting is pointer chasing only (no geometry, no profile
           read), and rebuilding the rows per substep stays the law rather than a later
           read -- see above this function. */
        size_t wheelRows = 0;
        for(const Part *p : parts) {
            if(p->isWheel()) { wheelRows += (p->def->wheel_axes == 3 ? 3 : 1); }
        }
        a.wheels.reserve(wheelRows);
        a.wheelParts.reserve(wheelRows);
        for(const Part *p : parts) {
            if(!p->isWheel()) { continue; }
            const double t = p->wheelTorque();
            /* wheelParts is the row->housing link (#648): the setpoints come back per
               row, and the watt figure to scale them against is per package. */
            if(p->def->wheel_axes == 3) {
                for(int k = 0; k < 3; k++) {
                    a.wheels.push_back({ partAxis(p, k), t });
                    a.wheelParts.push_back(p);
                }
            }
            else {
                a.wheels.push_back({ partAxis(p, 2), t });
                a.wheelParts.push_back(p);
            }
            a.wheelHousings++;
        }
        /* Every row needs its housing (#648): the setpoints come back per row and are
           scaled per package, so these two vectors cannot ever disagree about how many
           rows exist. The row count is now counted separately from the pushes, which is
           exactly the kind of change that would drift. */
        assert(a.wheels.size() == a.wheelParts.size());
    }
    /* TVC, read off the ARMED gimballed engines so it scales with throttle (and
       falls to zero when the engines quit mid-slew). Small angle (gimbal_max ~ 5
       deg): a deflection of |lat| rad off the stack axis pushes a lateral force
       T*|lat| at lever |h|, so
         heffMag = Sum(T_i*|h_i|)  N m / rad,  tvcTorque = heffMag*sin(gimbal_max).
       The lever is COM height ALONG THE STACK AXIS: an engine at COM height has no
       useful pitch/yaw lever, exactly as the mixer's sign flip is moot for it.
       The same levers are walked a second way into tvcTorqueAvailable (#608): rated
       thrust over the IGNITED stage instead of what the last ApplyThrust armed, so a
       plan can ask whether this hull could turn at all rather than watching its
       steering shrink with its own throttle law -- and read flat zero for the tick
       before a burn arms anything. Air is asked only if an ignited gimballed engine
       is in the loop at all (a jet's ceiling is air-gated, a rocket's is not). */
    const glm::dvec3 com = comPos();
    const int as = activeStage();
    /* ONE atmosphere read for this whole walk, because this function runs every
       substep and both halves below ask the sky: the jet ceilings in the TVC loop
       (partThrustCeiling is air-gated, #630) and the surface rows after it (q, Mach).
       airDensityAtCom() would pay for the profile twice; here the profile -- atm/alt,
       not just the density, because the fin rows need the speed of sound too -- is
       asked at most once and shared. (#594 is the ticket that stops the walk itself
       from running several times a substep.) */
    DragAtmosphere atm; double alt = 0.0;
    bool airAsked = false, airOk = false;
    const auto airProfile = [&]() {
        if(!airAsked) { airAsked = true; airOk = comAirProfile(m_parent, posInBodyRot(com), atm, alt); }
        return airOk;
    };
    const auto airRho = [&]() {
        return airProfile() ? airDensity(atm, alt) : 0.0;
    };
    /* The jet ceilings below read the oxidizer share off `atm`, the same profile their
       density came from (#637). Where there is no air the lambda leaves `atm` at its
       dry-air default and airRho() answers 0, and a 0 density ends the gate whatever
       the composition says, so the default can never reach a number. */
    /* Counted, not just flagged: the same number sizes the row vectors below, so the
       reserve that keeps this walk from malloc-per-push costs nothing extra (the
       heaptrack count quoted above the wheel rows). */
    size_t surfaceParts = 0;
    size_t rcsPods = 0;
    for(const Part *p : parts) {
        if(p->def->isControlSurface()) { surfaceParts++; }
        if(p->isRcs()) { rcsPods++; }
        if(p->def->gimbal_max <= 0.0) { continue; }
        a.hasGimbals = true;   // the fitting, whatever the switch and the stage decide
        /* sin() of the limit is a capability only while the limit is under 90 deg: past
           that the exhaust points forward of the mount and the lateral-force fraction
           FALLS as the authored range grows, so a 120 deg nozzle would be credited as
           weaker than a 60 deg one, and past 180 sin() is negative -- which is how a
           nonsense part would end up subtracting from the laws' "this ship cannot turn,
           do not pretend" early-out. The loader refuses such a part (shipdef.cpp), so
           this is an invariant of the PART and it is asserted here rather than below:
           the door must not be able to skip the check on a hull whose nozzles are shut. */
        assert(p->def->gimbal_max <= std::numbers::pi_v<double> * 0.5);
        if(switchesApply && !tvc_enabled) {
            /* #768's door, and the reason it is this short: the TVC half of the mixer
               is sized by the three figures below, so leaving them at 0 is what closes
               it. tvcSplit then takes 0 N m, tvcLat_ comes back zero, and
               applyThrustForce's gimbalStep drives the nozzles to that zero at their
               authored rate -- the plume recenters rather than sticking at whatever the
               stick last asked for. Nothing else in the mixer, the laws, the slew budget
               or any authority readout had to learn about the switch, because they all
               read this one struct -- with one exception worth naming: ceilingSum()
               consults tvc_enabled directly to collapse the AIM CONE (cos(off -
               gimbal_max) must not be credited for nozzles the player has locked), so
               the door has two readers, not one. That cone only shows up in
               availableAccelAlong(), which no shipped law calls yet -- the ascent
               guidance and getMaxTWR go through the direction-blind ceilingSum(nullptr)
               -- so today that half is insurance, not behaviour. */
            continue;
        }
        const double armed = p->armedThrust;
        const bool lit = p->isThruster() && p->stage >= as;
        if(armed == 0.0 && !lit) { continue; }
        const double lever = std::fabs(glm::dot(partPos(p) - com, a.stackAxis));
        if(lever < 1e-6) { continue; }
        const double s = std::sin(p->def->gimbal_max);
        if(armed != 0.0) {
            a.heffMag   += armed * lever;
            a.tvcTorque += armed * s * lever;
        }
        if(lit) {
            /* Air is asked for only when a JET is in the loop: a rocket's ceiling does
               not read the sky, and this walk runs every substep (#594). */
            const double rho = p->isJet() ? airRho() : 0.0;
            /* The same per-engine ceiling availableThrust() sums, so the pair cannot
               drift: tvcTorqueAvailable is that number seen through the gimbal lever. */
            a.tvcTorqueAvailable += partThrustCeiling(p, rho, atm)
                                  * exhaust_scale * s * lever;
        }
    }
    /* #426: the SURFACE rows, spent by actuateAttitude -- see AttitudeAuthority::
       surfaces for what the mix does and what a setpoint means. q is the COM's, and
       only worth asking for when the hull actually carries a steerable surface -- the
       TVC loop above already walks every part, so it carries that answer too and a
       wheel-only hull pays nothing for the atmosphere here.
       The push direction is the part's own mount normal (partAxis(p,1)), NOT the live
       liftDir -- the rigging-is-a-build-fact rule of #495, which is also what keeps
       this a per-build constant rather than a per-attitude question. The `about` axis
       and targetSign are the part's authored steering axis, so the row's SENSE is the
       command's sense; that is what lets applyAeroForce feed the setpoint straight back
       into controlDeflection without a second sign decision, and it is what kills a
       surface whose push decides nothing about the axis it is rigged for (#495).
       The frame is attitudeRef()'s basis, the same one the stick, the laws and the
       mixer speak (#571); one partRot for the whole set. */
    /* drag_cd is the aero master switch (--drag-cd 0), and applyAeroForce returns
       before its control-surface block when it is off. The profile read answers the
       AUTHORED shell and does not know about the switch, so asking it is not enough:
       without this the budget quotes kN m of fin, actuateAttitude hands the plates
       their setpoints and subtracts their share from what it applies, and no force
       ever arrives -- the hull then gets less than it was promised for a reason no
       readout says. Same lesson as #418's power gate: the budget must answer what the
       actuators will really be able to spend. */
    /* Recorded whatever the gate below decides (#649): a readout has to tell a player
       "this hull carries no plates" from "the plates have no air to push", and an empty
       row set answers neither. Counted in this walk so the two cannot drift apart. */
    a.hasSurfaces = surfaceParts > 0;
    if((!switchesApply || surfaces_enabled) && surfaceParts > 0 && drag_cd > 0.0) {
        const glm::dvec3 vrel = airRelativeVel(com);
        const double v2 = glm::dot(vrel, vrel);
        const double rho = airRho();   // the same profile the jet ceilings above asked for
        const double q = 0.5 * rho * v2;
        if(q > 0.0) {
            /* #543 A5: the authority a fin has is the AUTHORED slope corrected for
               the Mach it is actually living at -- the same liftSlopeMach() the lift
               and hinge forces spend, so a hull's aerodynamic rate damping cannot
               disagree with the force those same plates produce mid-flight. Same
               profile read as the density above, so the two cannot straddle a level
               boundary. airA > 0 wherever rho > 0: the loader gates g, gamma and every
               layer's T above zero (atmo.h's invariants), and #632's airless and
               above-the-top reads are the rho 0 branch. */
            const double airA = airSoundSpeed(atm, alt);
            assert(airA > 0.0);
            const double mach = std::sqrt(v2) / airA;
            const glm::dmat3 basis = partRot(ref);   // [0] right, [1] up, [2] nose
            /* Upper bound, and deliberately so: a degenerate rig (#495) gets no row, so
               the row set can end up shorter than this. Inside the q test on purpose --
               plates with no air to push ask for nothing (#632). The reserve is free
               while the hull fits the inline room (#668); it exists for a hull with more
               plates than that, which pays one allocation instead of a chain. */
            a.surfaces.reserve(surfaceParts);
            a.surfaceParts.reserve(surfaceParts);
            for(const Part *p : parts) {
                if(p->def == nullptr || !p->def->isControlSurface()) { continue; }
                const ControlAxisParams ax = controlAxisParams(p->def->control_axis);
                /* Every PartDef carries a ControlAxis (the loader rejects anything else
                   and the default is pitch), so the index below cannot go out of range --
                   asserted rather than clamped, because a surface with no steering axis
                   would have no command sense and so no row at all. */
                assert(ax.aboutAxis >= 0 && ax.aboutAxis < 3);
                const glm::dvec3 eff = surfaceTorquePerRadian(
                    q, p->def->control_area,
                    liftSlopeMach(controlCl(p->def->cl, p->def->cl_control), mach),
                    partPos(p) - com, partAxis(p, 1),
                    basis[(size_t)ax.aboutAxis], ax.targetSign);
                if(glm::dot(eff, eff) <= 0.0) { continue; }  // degenerate rig (#495)
                a.surfaces.push_back({ eff, p->def->max_deflection });
                a.surfaceParts.push_back(p);
            }
        }
    }
    /* #595: THE RING AS ACTUATOR ROWS -- the fourth actuator and the only one that
       works in vacuum with no burn. One row per BELL, index-parallel to rcsNoz so the
       setpoint actuateAttitude gets back can find its nozzle again (vehicle.h explains
       why a dead bell keeps its slot instead of being dropped: the index IS the link).
       A row's axis is that bell's own torque direction, arm x dir, SCALED by its
       rating, so the setpoint comes back as a FRACTION of that bell -- the same trick
       a fin row uses to make its setpoint radians. The rows are ONE-WAY: a bell winds
       a turn up and cannot brake one the other way, which is why a ring fitted
       opposite the ask credits nothing about it (actuators.h).
       `limit` is the fraction of the bell the TRANSLATION solve left unspent, because
       rcsPlan() already spent it, scaled by the hull's attitude dial (#1124): that
       is #595's "a PRIORITY not a sum" stored as data rather than argued in the
       mixer. Hardware mode takes the whole rating and ignores the dial --
       a switch row has to say what the ring is WORTH, not what the key held this
       substep happened to leave (the same reason tvcTorqueAvailable ignores throttle).
       The doors are the same shape as the other actuators' (#418's lesson, #649's
       switches): no hydrazine in reach of the pod, no rows, because a law that plans
       against an empty tank plans a maneuver no bell will do -- and the player reads
       alpha=0.000 beside a ship that looked steerable. */
    a.hasRcs = rcsPods > 0;   // the fitting, whatever the tank and the switch decide
    if((!switchesApply || rcs_attitude_enabled) && rcsPods > 0) {
        if(!rcsNozFresh_) { enumerateRcsNozzles(); }
        Part *pod = firstRcsPart();
        if(pod != nullptr && availableResourceMass(ResourceType::Hydrazine, pod) > 0.0) {
            /* #679: what the BEST bell in this ring levers, before a single row is
               built. The torque solve has no notion of propellant -- it fits a demand
               and knows nothing about what a row costs -- so a row with a hair of
               authority is saturated by any ask bigger than itself and then billed at
               FULL bell thrust for the torque it never delivered. Measured on rcs_test
               holding kill-rot after the hull had stopped: ask 0.0002 N m, four radial
               bells at s=1.0, 120-240 N of thrust, 0.08 kg/s of hydrazine, no turn.
               Those four are the bells whose authored axis is RADIAL -- one per box,
               pointing out from the tank wall -- so their axis passes through the COM
               and the cross product is roundoff: 1e-15 N m at spawn, up to ~2e-9 in
               flight -- which residue you get depends on how the arm and the COM sums
               land that frame -- against the 69 N m the same ring's other sixteen
               bells lever.
               So the cut is by WORTH, against the ring itself, not against zero: a
               bell under 0.1% of the best bell here is a translation nozzle, exactly
               as a bell through the COM always was, and it stays creditable to rcsPlan
               for pushing. Relative rather than absolute because hulls run from a
               0.5 m pod to a station, and on the old one-bell pod rig (#1120's
               rcs_r1) even a small arm is the whole ring. Nothing shipped sits near the
               cut either: the bells it drops lever ~1e-11 of their ring's best and every
               bell it keeps is a large fraction of it, so where the number sits is a
               style question today, not a gameplay one.
               Squared compare on squared quantities: 1e-6 of bestLever2 is 1e-3 of it.
               The maximum is taken over FINITE levers, so one poisoned bell cannot raise
               the bar and silence the whole ring, and every row is tested for finiteness
               too, so the poisoned one still buys nothing. And the cut stays
               RELATIVE all the way down: a ring whose every bell is near-degenerate
               keeps them all, because 0.06 N m on a badly-mounted box is that hull's
               whole steering authority, not noise -- what the cut removes is a row that
               is noise beside the ring it belongs to. */
            double bestLever2 = 0.0;
            for(const RcsNozzle &nz : rcsNoz) {
                const double l2 = glm::length2(glm::cross(nz.arm, nz.dir) * nz.thrust);
                if(std::isfinite(l2) && l2 > bestLever2) { bestLever2 = l2; }
            }
            const double minLever2 = bestLever2 * 1e-6;
            a.rcs.reserve(rcsNoz.size());
            for(size_t i = 0; i < rcsNoz.size(); i++) {
                const RcsNozzle &nz = rcsNoz[i];
                /* arm x dir, and dir is a UNIT vector, so |lever| is the PERPENDICULAR
                   arm in metres: times the bell's thrust that is the N m a full bell
                   actually levers. Do NOT normalize this and re-scale by thrust -- that
                   prices a bell at its thrust and throws the arm away, which is what the
                   first run of #595 measured on rcs_test -- then a single 0.185 m pod
                   arm, a rig #1120 replaced with four boxes at the tank wall, so those
                   figures are historical. It gave
                   alpha_full 5.9 rad/s where the ring delivers 1.1, and the slew law
                   planned a maneuver the bells could not do, so SAS limit-cycled the hull
                   out to 2.6 rad of error and drank 2.7 kg of hydrazine doing it. The
                   row and applyRcsForce's delivery record now share one expression
                   (cross(arm,dir) * thrust), which is what keeps the budget and the
                   spend from being two numbers again (#599's lesson). */
                const glm::dvec3 lever = glm::cross(nz.arm, nz.dir) * nz.thrust;
                const double lever2 = glm::length2(lever);
                /* A bell through the COM levers nothing, and neither does one a hair
                   off it (#679, the minLever2 above). A NaN lever fails the `>` outright
                   and an infinite one fails isfinite: either way the poisoned bell buys
                   no authority for itself, and because the ring maximum above ignored
                   it, it takes nothing from its neighbours either. */
                if(!(lever2 > minLever2) || !std::isfinite(lever2) || !(nz.thrust > 0.0)) {
                    a.rcs.push_back({ glm::dvec3(0.0), 0.0, true });
                    continue;
                }
                /* #1124: the hull's ATTITUDE dial rides HERE, on the leftover --
                   never on the lever above, which is the bell's rating and what the
                   hardware view promises. One multiplication at the row is what keeps
                   the figure a law plans against, the stick's ask, the solve's bound
                   and the actual spend from being four numbers (#599's lesson).
                   #1164: the precision dim rides the SAME multiplication, for the same
                   reason. Alt therefore dims RCS POINTING as well as the keys -- a law
                   flying with RCS gets gentler too, which is what an approach wants --
                   while the wheels and the TVC disk keep their authority, so a hull
                   with real reaction wheels barely notices. Hardware mode (switches
                   ignored) ignores the dim as it ignores the dial: both are what the
                   player is ALLOWING this tick, never what the ring IS worth. */
                const double left = switchesApply
                    ? (1.0 - (i < rcsScratch.c.size() ? rcsScratch.c[i] : 0.0))
                      * rcs_attitude_frac * precision_frac
                    : 1.0;
                if(!(left > 0.0)) {
                    a.rcs.push_back({ glm::dvec3(0.0), 0.0, true });
                    continue;
                }
                a.rcs.push_back({ lever, left, true });
            }
        }
    }
    return a;
}

/* The one directional sum both authority reads share: actuator rows per line
   (actuators.h) plus the TVC disk projected on the ask. `tvc` is the only thing that
   differs between them -- what the ARMED engines lever this substep, or what the
   IGNITED stage could lever at full throttle (#608). Keeping one copy is what stops
   the budget a law plans against and the torque the actuators deliver from
   disagreeing (#576, #426).
   The RCS rows (#595) ride the same sum, and their ONE-WAY-ness is what makes that
   safe rather than generous: actuatorTorqueAbout credits a bell only where it can
   actually push, so a ring cannot be credited with a turn it would have to blow the
   wrong way to make. */
/* One AttitudeAuthority in, one number out: the three row sets share a ROW type but
   not an inline capacity (kInlineRows vs kInlineRcsRows), so a single template
   parameter over all three cannot deduce -- and naming the authority rather than its
   parts keeps the mixed capacities from being this helper's problem at all. The two
   callers differ only in WHICH tvc figure they credit, so that stays an argument. */
static double torqueAboutRows(const Vehicle::AttitudeAuthority &a, double tvc,
                              const glm::dvec3 &axis) {
    const double ax2 = glm::dot(axis, axis);
    if(!(ax2 > 0.0)) { return 0.0; }   // a zero or NaN axis buys nothing
    /* sin of the angle between `axis` and the stack axis = |z x axis| / |axis| for
       the unit z attitudeAuthority() stores. Clamped at 1 because a near-perpendicular
       axis can round a hair over |axis|. The `> 0.0` test is also the NaN guard:
       std::fmin would hand a NaN stack axis the FULL 1.0, i.e. grant TVC about every
       axis at once, whereas this buys nothing. (A NaN `axis` is caught above.) */
    const double sinToStack = glm::length(glm::cross(a.stackAxis, axis)) / std::sqrt(ax2);
    const double b = (sinToStack > 0.0) ? std::fmin(1.0, sinToStack) : 0.0;
    /* The wheels' and the surfaces' halves ask actuators.h the same question
       actuateAttitude will answer with the same rows, so a hull with no wheel at all
       still has attitude authority in air (it had none to name before #426), and a
       latched law can fly a plane. The ring's half is the same promise for a hull with
       no wheel and no burn (#595) -- and note the ORDER differs: the budget credits
       what the ring can do, while actuateAttitude only spends it on what the drums and
       plates left undone. A budget is an upper bound, never a routing (actuators.h). */
    return actuatorTorqueAbout(a.wheels, axis)
         + actuatorTorqueAbout(a.surfaces, axis)
         + actuatorTorqueAbout(a.rcs, axis) + tvc * b;
}

double Vehicle::attitudeTorqueAbout(const AttitudeAuthority &a,
                                    const glm::dvec3 &axis) const {
    return torqueAboutRows(a, a.tvcTorque, axis);
}

double Vehicle::availableTurnTorque(const AttitudeAuthority &a,
                                    const glm::dvec3 &axis) const {
    return torqueAboutRows(a, a.tvcTorqueAvailable, axis);
}

glm::dmat3 Vehicle::getInertia() {
    glm::dvec3 com; glm::dmat3 R;
    fromBt(hull->btBody->getCenterOfMassTransform(), com, R);
    const btVector3 &bi = hull->btBody->getLocalInertia();
    const glm::dmat3 diag(bi.getX(), 0.0, 0.0,
                          0.0, bi.getY(), 0.0,
                          0.0, 0.0, bi.getZ());
    return R * diag * glm::transpose(R);
}

glm::dvec3 Vehicle::slewTargetDir() {
    /* A law named this aim (#606), so it needs no frame dance: it is handed in in the
       same basis the rest of the attitude path uses. Empty or NaN is not filtered here
       -- pointingTo() owns that door, and the trace shows `no-target` rather than
       pretending the ship has a heading. */
    if(slew == SlewFree) { return slewFreeDir_; }
    /* Return a DIRECTION, never a dimensioned state vector. pointingTo() bounds the
       vector it is handed -- `1e-12 < length2 < 1e24`, so that an empty ask or a 1e300
       one cannot become a NaN angle or an overflowed one (#609) -- and that bound is
       about magnitude while what SAS wants is a line. `pos` is in metres and
       `cross(p, v)` in m^2/s, so handed over raw the answer depends on where the hull
       happens to be: measured on the heli-earth bed (r 1.496e11 m, v 29787 m/s), the
       normal's |h| = 4.46e15 and length2 = 2.0e31, so EVERY row read
       `mode=normal no-frame` -- the mode latched and did nothing at all on any
       Sun-centred conic -- and radial-out at the oort bed (r 1e15 m) is the same bug
       at 1e30. Kerbin scale (|h| 1.78e9) fits under the bound, which is why it has
       stayed invisible in the cases that exist (#900). */
    auto unit = [](glm::dvec3 u) {
        const double l = glm::length(u);
        return (std::isfinite(l) && l > 0.0) ? u / l : glm::dvec3(0.0);
    };
    /* A headless hull -- the split and authority fixtures build one with no frame tree --
       has no conic to read. Radial answers from the position such a hull does have, in
       the world it was placed in, and the conic modes refuse rather than invent a
       heading. #900 made the radial pair share this lift, which is what put the null on
       the radial path at all; prograde already walked it and would have crashed the same
       way one mode over. */
    if(frame == nullptr) {
        if(slew == SlewRadialOut) { return unit(get_center_of_mass()); }
        if(slew == SlewRadialIn) { return -unit(get_center_of_mass()); }
        return glm::dvec3(0.0);
    }
    /* The air pair (#498) wants none of the conic state the lift below exists to
       produce: airRelativeVel answers the axes this hull's own attitude path steers in
       (it does the frame work itself, #850), whereas prograde and the normal must leave
       the rotating frame because the CONIC owns them. So it answers here rather than
       paying for a lift it never reads -- this runs per hull per substep, and again at
       10 Hz for --slew-log. A headless hull still gets the refusal above, as every
       non-radial mode does.
       The gate is the one render.cpp uses for the drawn air prograde marker
       (rho > 0, and an airspeed at least kAoAFlowFloor), so what the icon shows
       and what a latch aims at cannot disagree about whether there IS a direction
       at all. Below it the answer is the same `no-target` pointingTo() fails closed
       on: a parked hull's airspeed is integrator residue, and a unit vector of
       residue sends the drums chasing it across the sky while the HUD says `prg=-`
       -- the #891 lesson, which the conic pair learned the expensive way. */
    if(slew == SlewAirPrograde || slew == SlewAirRetrograde) {
        const glm::dvec3 av = airRelativeVel(get_center_of_mass());
        const double avl = glm::length(av);
        if(!(airDensityAtCom() > 0.0) || !std::isfinite(avl) || avl < kAoAFlowFloor) {
            return glm::dvec3(0.0);
        }
        const glm::dvec3 dir = unit(av);
        return slew == SlewAirRetrograde ? -dir : dir;
    }
    /* Every conic mode reads the same lifted state. Prograde and the normal need it
       because the CONIC owns them (below); radial needs it for a plainer reason --
       get_center_of_mass() is in THIS frame's axes, and a #850 building bubble is
       centred on the BUILDING, so there "the line from the origin to the hull" is the
       line from a station's origin to a hull 49.9 m off it, which is not the radial of
       the conic the hull is flying. Surface frames and the inertial one ARE both
       body-centred, which is why this stayed invisible. A radius needs no floor beyond
       unit()'s guard: |pos| is the body distance (~6e5 m on Kerbin), so its direction
       error is position noise over that distance, not a ratio of two small numbers the
       way a residue velocity is (#900 review). */
    Frame *inertial = frame->getNonRotFrame();
    if(inertial == nullptr) { inertial = frame; }
    glm::dvec3 p, v;
    comStateIn(inertial, p, v);
    const glm::dmat3 to_frame = glm::transpose(frame->GetOrientRelTo(inertial));
    if(slew == SlewRadialOut) { return unit(to_frame * p); }
    if(slew == SlewRadialIn) { return -unit(to_frame * p); }
    const bool prg = (slew == SlewPrograde || slew == SlewRetrograde);
    const bool nrm = (slew == SlewNormal || slew == SlewAntiNormal);
    if(!prg && !nrm) { return glm::dvec3(0.0); }
    /* Prograde and the normal belong to the CONIC, which is why the state above is
       taken from the non-rotating node: inside the rotating surface frame GetVel() is the
       ground-relative velocity, which for a ship flying slowly points nowhere
       near its orbit's prograde, and the cross product of that pair is not the
       orbit's normal. Then back into this frame -- slewDemand steers in it.
       Matches the drawn markers (render.cpp), so what SAS aims at is what the
       prograde icon shows -- including #870's floor, which this path used to skip.
       Parked on a world that does not turn, or on a pole pad where
       |omega x r| goes to zero, `v` here is the contact solver's residue
       (measured 3.9e-04 .. 3.4e-03 m/s on Kerbin's, which since #1063 means
       e2e/fixtures/systems/870-kerbin-polar-pad.json: #1133 put the shipped pad back,
       but at 88.8 deg the ground there still moves 3.66 m/s, so no shipped pad reaches
       this state):
       a unit vector of noise, so SAS slewed the
       nose after whichever way the jitter pointed this tick, spending drum torque,
       while the HUD said `prg=-` (#891). Below the floor the answer is the same
       "no target" pointingTo() already fails closed on, and the [slew] row prints
       `no-target` -- the trace says so rather than inventing a heading out of residue. */
    if(nrm) {
        /* The normal pair answers "does this state have a PLANE", which is not the
           question the speed floor asks. |h| = r |v| sin(gamma), so a near-radial
           climb -- a vertical launch, which on a pole pad is also where the
           ground's own motion is zero -- clears the speed floor 16x while its whole
           angular momentum is 6.8e-4 m/s of tangential residue: SAS slewed the nose
           after a normal that reversed by up to 174 deg between frames, asking 4.0e6
           N m of drum torque for it (#900). conicNormal() bounds the tangential speed
           h/r, which is the same quantity render.cpp argues for in its own comment and
           never tested. Below the floor this is the same zero-vector refusal
           pointingTo() already fails closed on, so the row prints `no-target`. */
        glm::dvec3 h;
        if(!conicNormal(p, v, h)) { return glm::dvec3(0.0); }
        const glm::dvec3 dir = unit(to_frame * h);
        return slew == SlewAntiNormal ? -dir : dir;
    }
    if(!conicSpeedOk(glm::length(v))) { return glm::dvec3(0.0); }
    const glm::dvec3 dir = unit(to_frame * v);
    return slew == SlewRetrograde ? -dir : dir;
}

/* Route one commanded attitude torque through the available actuators. The
   budget is the caller's AttitudeAuthority; the split and the solve bound it, so
   the delivered total never exceeds what the hull's own actuators can carry
   however hard the law or the stick demanded. (tests/test_slew3d pins the bound
   on the LAW, re-implemented in the test -- it cannot see this function;
   tests/test_authority.cpp is what pins the split and the solve.) Note the
   asymmetry this enforces and attitudeTorqueAbout states: the stack-axis (roll)
   part of the command can only ever reach the wheels. */
void Vehicle::actuateAttitude(glm::dvec3 torque, const AttitudeAuthority &a) {
    glm::dvec3 tauW, lat;
    /* The split does NOT cap the wheel half. A scalar cap preserves the remainder's
       direction, so on a summed demand one saturated line spends the idle ones: with
       a latched kill-rot eating the pitch budget, a pilot's held roll key got 2.29 N m
       of its 200 N m drum. actuatorSolve below is the bound that knows which drums
       cover which axis, so it caps each LINE against its own drums instead. */
    tvcSplit(torque, a.stackAxis, a.tvcTorque, a.heffMag, tauW, lat);
    /* Exactly one call per substep, so the aim below is an assignment and not a
       merge: applyRotationForce clears it and answers one summed demand (#420). Count
       the calls rather than test the aim is still zero -- a pure-roll demand arms no
       aim, so the aim test passes for a second call that should still be illegal, and
       it would go quietly wrong the day the fins (#426) or RCS rows (#595) arrive. */
    assert(++tvcCalls_ <= 1);
    tvcLat_ = lat;
    /* The demand half of the #599 record. What each CHANNEL spent is recorded where it
       is spent -- ApplyTorque below, applyThrustForce and applyAeroForce -- not here,
       because the split and the solve only ROUTE a share: the mixer's per-engine clamp,
       the gimbal rate and the air can all land short of what this function asked for,
       and a readout that quotes the routing says the rating over again (#608). */
    attDel_.asked = torque;
    /* ONE solve over every row the hull can spend this substep: the drums, then the
       control surfaces (#426). They share one vector on purpose. Two solves would
       double-spend a line a drum and a fin both cover -- which is the shape #420's
       double-bill lived in -- and the mix is not a mode you can switch a hull into:
       a plate at 45 deg clock levers pitch and yaw whatever the hull also carries.
       A wheel and a fin on one line split it pro-rata by rating, so in cruise (a fin
       row is kN m per rad) a 100 N m drum is a rounding error on the same line, which
       is the honest ratio between what the air and the drivetrain can do.
       The wheel rows come first so the setpoint indices below are stable. */
    attRows_.clear();
    attRows_.reserve(a.wheels.size() + a.surfaces.size());
    attRows_.insert(attRows_.end(), a.wheels.begin(), a.wheels.end());
    attRows_.insert(attRows_.end(), a.surfaces.begin(), a.surfaces.end());
    /* The offsets below read a surface's setpoint at wheels.size() + k, so the two
       inserts and the row count have to agree. Cheap to state, and it is the only
       place the ordering rule can be checked. */
    assert(attRows_.size() == a.wheels.size() + a.surfaces.size());
    const glm::dvec3 delivered = actuatorSolveInto(attRows_, tauW, attScratch_);
    /* A FIN'S SHARE NEVER TRAVELS THROUGH THIS CALL. actuatorSolve answers with a
       torque, and for a drum that is what actually happens to the hull -- but a
       surface steers by pushing on the AIR, and applyAeroForce bills that force from
       the deflection it is about to be handed below. Applying the abstract torque as
       well would charge the hull twice for one fin: once because the solver said it
       could, once because the air agrees. So subtract the surface rows' contribution
       and hand their setpoints to the air instead (surfaceLat_, read this same
       substep -- the tick runs control before aero for exactly this reason).
       With no surface rows the subtraction is zero, so a wheel-only hull gets the
       same bits it got before #426. */
    assert(a.surfaceParts.size() == a.surfaces.size());
    glm::dvec3 aeroShare(0.0);
    for(size_t k = 0; k < a.surfaces.size(); k++) {
        const double rad = attScratch_.setpoints[a.wheels.size() + k];
        /* The solver bounds each row by its own limit; the slack is the divide by the
           row's length. A setpoint past max_deflection would be clamped away silently
           in applyAeroForce, so say so here where it is the solver's fault. */
        assert(std::fabs(rad) <= a.surfaces[k].limit * (1.0 + 1e-9));
        aeroShare += rad * a.surfaces[k].axis;
        if(rad != 0.0) { surfaceLat_.push_back({a.surfaceParts[k], rad}); }
    }
    /* WHAT THE DRUMS COST FOR THIS SUBSTEP (#648): each housing's package figure scaled
       by how hard its busiest drum was asked to work, read off the setpoints the solve
       just produced. A drum asked for 4 N m of its 4500 N m pays 4/4500 of the figure.
       That is the same split #599 made for torque -- the rating answers what the hull
       OWNS, the bill answers what it SPENT -- and three things fall out of it: an
       autopilot that has arrived (kill-rot on a hull that has stopped spinning, a slew
       that has aligned) stops eating the pool while its key stays held; a demand about a
       line no drum covers costs nothing, because drums that deliver nothing never
       worked; and a hold the gimbals are doing bills the nozzles' propellant, not the
       wheels' EC. What it does NOT move is the EC GATE, which still weighs the whole
       rating (wheelDemandWatts, #642): "could this hull ever work these drums" is a
       build question, and a verdict that tracked the demand would be the stick re-arming
       its own brown-out.
       Per HOUSING, and by its PEAK drum rather than their mean: #593 authored one
       `power_draw` per package exactly so a triad would not be billed as three drums, so
       the only honest denominator for that one figure is one drum at full demand. The
       everyday case stays exact: a held key asks the hull's whole capability about its own
       axis (applyRotationForce), so the drums on that line sit at their limits and the
       bill is the authored figure to the watt. The price of the choice, stated: a triad
       pulling three lines at once bills the same as one pulling one, so the oblique
       sqrt(3) advantage actuators.h documents arrives at no extra EC. Per-drum pricing
       would buy that, and would triple every shipped wheel's figure -- a catalog pass,
       not a solver change.
       These setpoints are also what #579's momentum store will want per wheel. Until that
       store exists there is no wheel speed to multiply, so torque is the best
       proportionality this model can state; tau*omega belongs with #579. */
    assert(a.wheelParts.size() == a.wheels.size());
    double spend = 0.0;
    int runs = 0;
    for(size_t k = 0; k < a.wheels.size(); ) {
        /* The rows are built housing by housing (attitudeAuthority), so today one
           housing's drums are one run of consecutive rows and the grouping needs no map.
           That is a fact about the builder, not about this loop, so it is asserted rather
           than trusted: a reorder or a split would otherwise silently bill one housing
           once per run. */
        const Part *owner = a.wheelParts[k];
        double peak = 0.0;
        size_t m = k;
        while(m < a.wheels.size() && a.wheelParts[m] == owner) {
            /* A wheel row's setpoint is N m along its own line and its limit is its
               rated N m, so the ratio is that drum's utilisation. The solver bounds each
               row by its own limit; clamp it rather than silently over-bill a housing
               past its authored figure, and clamp per row so a row that is not a number
               fails closed (charges nothing) instead of reaching the total. */
            double u = std::fabs(attScratch_.setpoints[m]) / a.wheels[m].limit;
            assert(u <= 1.0 + 1e-9);
            if(u > 1.0) { u = 1.0; }
            if(u > peak) { peak = u; }
            m++;
        }
        spend += owner->powerPackageW() * peak;
        runs++;
        k = m;
    }
    assert(runs == a.wheelHousings);
    wheelSpendWatts_ = spend;
    const glm::dvec3 mechanical = delivered - aeroShare;
    if(glm::length2(mechanical) > 0.0) { ApplyTorque(hull, mechanical); }
    /* The one channel this function can state as fact: whatever lands here is on the
       hull by the end of the substep. The fins' and nozzles' shares are NOT recorded
       here -- they are billed by the air and by the thrust pass, which is where the
       #599 record reads them. */
    attDel_.wheels = mechanical;
    /* RCS LAST, deliberately (#595). The gimbals had the transverse demand first
       (tvcSplit above), the drums and the plates got what they could carry (the one
       solve), and the ring spends the SHORTFALL -- so a hull that can turn for free
       turns for free, and hydrazine pays only for a line nothing else covers. That is
       the ticket's "a PRIORITY not a sum", and it is the same shape as tvcSplit
       handing its remainder to the wheels: a demand is passed DOWN the chain, never
       split three ways by preference, and never solved twice against the same row
       (#420's double-bill). A second actuatorSolve is safe here precisely because the
       row sets are DISJOINT: this one sees bells only.
       No ApplyTorque: a bell's torque reaches the hull as the force that bell throws
       at its own pod (applyRcsForce, same substep), exactly as a fin's share reaches
       it through the air. So the side force a single bell costs the hull travels with
       it, honestly -- a ring that wants a clean couple puts the opposing bell on the
       other face, and the geometry cancels the pair rather than a subtraction here.
       The rows are one-way, so a shortfall the ring cannot answer buys nothing rather
       than a pretend torque, and the law feels the difference next substep. */
    if(!a.rcs.empty()) {
        const glm::dvec3 shortfall = tauW - delivered;
        /* Only worth a solve when there IS a shortfall. actuatorSolve's fixed sweep
           count leaves a hair of cross-track error (#641 says how much), and without
           this gate a law that has already ARRIVED would dribble hydrazine forever
           chasing the solver's own residue. */
        if(glm::length2(shortfall) > 1e-12 * (glm::length2(tauW) + 1.0)) {
            /* The same Scratch, second solve of this substep: it replaces
               attScratch_.setpoints with per-bell fractions, so every drum and fin
               setpoint is read ABOVE this line and nothing may want one after it
               (#579's momentum store is the named future reader -- it belongs with
               the wheel loop, not down here). Reusing the buffers is what makes the
               mop-up cost nothing to run (#645). */
            const glm::dvec3 turn = actuatorSolveInto(a.rcs, shortfall, attScratch_);
            const std::vector<double> &rset = attScratch_.setpoints;
            if(glm::length2(turn) > 0.0) {
                rcsAttFrac.assign(a.rcs.size(), 0.0);
                for(size_t i = 0; i < a.rcs.size() && i < rset.size(); i++) {
                    /* The setpoint is a FRACTION of that bell's rating, because the
                       row's axis carries the rating (see AttitudeAuthority::rcs). The
                       solver bounds it by the row's limit -- the fraction the
                       translation solve left -- so applyRcsForce adds it to that
                       fraction and stays inside the bell. */
                    assert(rset[i] <= a.rcs[i].limit * (1.0 + 1e-9));
                    rcsAttFrac[i] = rset[i];
                }
            }
        }
    }
}

/* WHAT AIMING AT `dir` MEANS FOR THIS HULL (#400): the error, the axis that closes it,
   the hull's inertia about that axis, and the authority-limited rate the actuators could
   hold along it. The alignment law and --slew-log each used to compute this, about 25
   lines apart and with their own target tests, and the log's test was the looser one: it
   dropped a target the law was steering toward and normalized what was left of it, so E
   and the axis came out NaN and the trace read alpha=0.000 next to a ship actually
   slewing on its engines. One answer now, and guidance is its third reader.
   The ship's frame is attitudeRef() -- not whichever wheel happens to be first in the
   parts list (#571). */
Vehicle::Pointing Vehicle::pointingTo(glm::dvec3 dir, const AttitudeAuthority &auth) {
    Pointing p;
    /* `valid` has to mean what the struct says it means, because guidance is this
       function's third reader and a false `valid` is a NaN travelling into a law's
       arithmetic (#609). The old test only caught a SHORT vector: a NaN dir failed
       `length2 < 1e-12` (NaN compares false) and came back valid with a NaN angle and
       axis; a 1e300 dir OVERFLOWED length2 to inf, normalized to ~0, and read as 90 deg
       off the nose -- wrong rather than NaN, which is worse to notice. Bounded both
       ways, so the normalize below cannot under- or overflow either. */
    const double l2 = glm::length2(dir);
    if(!(l2 > 1e-12) || !(l2 < 1e24)) { return p; }
    dir = glm::normalize(dir);
    Part *ref = attitudeRef();
    if(ref == nullptr) { return p; }
    /* ONE basis solve for both columns. partAxis() re-runs frameS on every call and
       this function runs per hull per substep. */
    const glm::dmat3 basis = partRot(ref);
    p.facing = basis[2];
    p.angle = acosUnit(glm::dot(p.facing, dir));
    p.axis = glm::cross(p.facing, dir);          /* + turns the nose toward dir */
    if(glm::length2(p.axis) < 1e-12) {
        /* nose ~ opposite dir: the axis is FREE, and the convention is the hull's own
           right -- a column of the same orthonormal basis facing came from, so it is
           perpendicular to facing to fp and needs no re-orthogonalising, and the answer
           stops depending on where the hull sits in the world. The world selector this
           replaces -- fabs(facing.y) > 0.9 -- answered the same ask on the same hull
           about a different line as the hull rolled across |y| = 0.9, and 1e-6 rad of
           dither at antipodes alternated it between +Y and -Y on consecutive substeps,
           spending the same torque each time (#609). Pitching over about the hull's
           right is also what "point retrograde" means to a pilot.
           What a FREE choice must not do is land on a line nothing levers:
           attitudeTorqueAbout() is directional (#576), so a hull whose only transverse
           row is along its own up (one drum, or a yaw rudder) buys nothing about its
           right -- alphaMax 0, and slewDemand holds position for ever without saying
           so. So: right if it buys anything, otherwise up. Deliberately one-sided
           rather than "whichever buys more", which would alternate the two lines as
           the wheel budget moves.
           The question here is WHICH LINE the hull owns, not what this substep can
           pay for, so it asks the throttle-free rating (#608). Asked of the armed
           authority, a TVC-only hull's invented axis would flip between right and up
           as its throttle opened and closed -- the same per-tick alternation #609
           closed, arriving through the lever instead of through the world selector. */
        p.axis = basis[0];
        if(availableTurnTorque(auth, p.axis) <= 0.0) { p.axis = basis[1]; }
        assert(std::fabs(glm::dot(p.axis, p.facing)) < 1e-12);
    } else {
        p.axis = glm::normalize(p.axis);
    }
    const glm::dmat3 I = getInertia();
    p.Ieff = glm::dot(p.axis, I * p.axis);       /* kg m^2 about the slew axis */
    /* The rate budget ABOUT THE AXIS THIS AIM NEEDS: wheels (when live) plus whatever
       TVC can lever that way, so a braking curve and the actuator bound scale together
       and with throttle. Nothing available -> alphaMax 0, and the reader holds position:
       a law does not pretend to slew (#401's lesson).
       Note what this can never credit: `axis` is cross(facing, dir) with facing ==
       attitudeRef()'s +Z, so it is transverse to the stack axis by construction and TVC
       counts in full. A law aimed at a ROLL-axis error gets nothing from TVC here -- not
       a new limit, it is the one tvcSplit has always applied when it drops that
       component -- and aiming at a roll error is the allocator's job (#420), not the
       reader's. */
    p.alphaMax = (p.Ieff > 0.0)
        ? attitudeTorqueAbout(auth, p.axis) / p.Ieff : 0.0;
    p.valid = true;
    return p;
}

Vehicle::Pointing Vehicle::pointingTo(glm::dvec3 dir) {
    return pointingTo(dir, attitudeAuthority());
}

/* What the alignment law WANTS this substep, in N m: the braking-curve rate change
   through the hull's own inertia. It does not actuate -- applyRotationForce sums
   this with the stick's demand and asks the actuators once, because two trips
   through the allocator bill the drums twice (#420). */
glm::dvec3 Vehicle::slewDemand(glm::dvec3 dir, double h, const AttitudeAuthority &auth) {
    const Pointing p = pointingTo(dir, auth);
    if(!p.valid) { return glm::dvec3(0.0); }     /* nothing to aim at */
    const double E = p.angle;
    if(E < 1e-9) { return glm::dvec3(0.0); }     /* already aligned */
    if(p.Ieff <= 0.0 || p.alphaMax <= 0.0) { return glm::dvec3(0.0); }
    const double alpha = p.alphaMax;             /* rad/s^2, actuator-limited */
    double w_des = std::min(std::sqrt(2.0 * alpha * E), E / (2.0 * h));
    /* #678: the player's ceiling on how fast a law may swing this hull. It clamps the
       WANT, here and nowhere else: p.alphaMax stays what the hardware can lever, so the
       Game Debug and Systems readouts keep telling the truth about the hull (#572, #608),
       and the stick keeps saturating the lines it covers (#425). With the ceiling under
       sqrt(2*alpha*E) the profile becomes accelerate / coast / brake: the coast is the
       free part, because w_des is then the ceiling, the hull is AT it, and dW is ~0.
       The brake still comes from the live alpha -- sqrt(2*alpha*E) falling under the
       ceiling IS the brake point -- so a hull that loses authority mid-turn (saturated
       drums, thinning air, a closed throttle, #595 spending the bells on a translation
       key) starts braking earlier rather than overshooting. */
    if(sas_turn_rate > 0.0 && w_des > sas_turn_rate) { w_des = sas_turn_rate; }
    /* Drive the FULL transverse angular velocity toward the braking-curve rate: damping
       only the slew-axis component leaves the third-axis spin alive, which is the
       sustained wobble about a prograde/retrograde target. Roll is left free. */
    const glm::dvec3 w_now = hullAngVel();
    const glm::dvec3 w_transverse = w_now - p.facing * glm::dot(w_now, p.facing);
    const glm::dvec3 dW = p.axis * w_des - w_transverse;   /* desired change in rate */
    /* The demand is bounded by the law's own alpha only through w_des; the actuators'
       bound is applied once, by the allocator, to whatever this sums with (#420). The
       tensor is read again because the demand needs the WHOLE tensor (I*dW) while the aim
       measures one scalar off it; getInertia() is three Bullet reads and no allocation,
       so that is cheaper than carrying a 3x3 through a measurement struct. */
    return getInertia() * dW / h;
}

/* What kill-rot WANTS this substep, N m: a full-tensor cancel of the hull's rate.
   Same contract as slewDemand -- it does not actuate. */
glm::dvec3 Vehicle::killRotDemand(double h, const AttitudeAuthority &auth) {
    /* No frame in this law at all: the command is the hull's own rate and its own
       inertia, and the allocator's split decides which axes the actuators can
       deliver it about. */
    const glm::dvec3 w = hullAngVel();
    if(glm::length2(w) == 0.0) { return glm::dvec3(0.0); } /* at rest: nothing to kill */
    /* Kill-rot commands I*(-w)/h, a direction it does not get to choose, so it
       asks only "is there any authority at all" and lets the split decide how
       much of the command survives about which axis (a wheel-less ship keeps no
       roll, and the split drops that component instead of pretending).
       "Any authority at all" means no ROWS at all, and since #426 the surfaces are
       rows: a glider with no drum and no nozzle has kill-rot, and the same solver
       that gives it a slew law gives it this one. Omitting `surfaces` here (as this
       line did when wheels+TVC were the whole set) silences the law completely while
       the capability model quotes tens of kN m -- slewDemand asks the question
       through attitudeTorqueAbout and never had that hole.
       #677 is the same line going stale a second time: #595 made each bell an
       actuator row and this guard was not told, so a ring-only hull (no drum, no
       air, no armed engine) asked for nothing and coasted at whatever rate a stick
       tap left it, while the SAME ring turned it on a prograde hold and spent its whole
       pitch rating answering the stick one row earlier in the same substep (37 N m on the
       pod hull of the day; the box ring shipped since #1120 levers 138 N m). A latched law
       that prints mode=killrot and asks for 0 N m is the readout lying, so the ring is
       in the question. */
    if(auth.wheels.empty() && auth.surfaces.empty() && auth.rcs.empty()
       && auth.tvcTorque <= 0.0) { return glm::dvec3(0.0); }  /* nothing to fight with */
    const glm::dmat3 I = getInertia();
    /* Full-tensor cancel, as in slewDemand: tau = I * (-w) / h. Scaling each world axis
       by I[i][i] alone needs a world-aligned principal basis, else the under-cancel
       couples axes into a period-2 limit cycle. */
    return I * (-w) / h;
}

glm::dvec3 Vehicle::GetPositionRelTo(const Part *part, Frame *relTo) {
    glm::dvec3 fpos = frame->GetPositionRelTo(relTo);
    glm::dmat3 forient = frame->GetOrientRelTo(relTo);
    return forient * partPos(part) + fpos;
}

void Vehicle::partPoseRelTo(const Part *part, Frame *relTo,
                            glm::dvec3 &pos, glm::dmat3 &rot) {
    glm::dvec3 p; glm::dmat3 r;
    partWorldPose(part, p, r);
    const glm::dmat3 forient = frame->GetOrientRelTo(relTo);
    pos = forient * p + frame->GetPositionRelTo(relTo);
    rot = forient * r;
}

/* --- root-frame state helpers, shared by the two frame-switch guards -------
   A state (pos, vel) in `f`, mapped to universe-root axes. The stasis term is what
   makes a rotating frame's stored velocity a frame-coordinate velocity, so it must
   appear on BOTH sides of a switch or the inertial velocity is off by 2*stasis. */
static glm::dvec3 rootPosIn(Frame *f, const glm::dvec3 &pos) {
    return f->root_orient * pos + f->root_pos;
}

static glm::dvec3 rootVelIn(Frame *f, const glm::dvec3 &pos, const glm::dvec3 &vel) {
    return f->root_orient * (vel + f->GetStasisVelocity(pos)) + f->root_vel;
}

glm::dvec3 Vehicle::GetRootPos() {
    return rootPosIn(frame, get_center_of_mass());
}

/* Squared Frobenius distance between two rotations: for a small relative
   rotation of theta radians it is 2*theta^2, so 1e-20 is ~1e-10 rad. */
static double rotDist2(const glm::dmat3 &a, const glm::dmat3 &b) {
    double d2 = 0.0;
    for(int c = 0; c < 3; c++) {
        for(int r = 0; r < 3; r++) {
            const double d = a[c][r] - b[c][r];
            d2 += d * d;
        }
    }
    return d2;
}

void Vehicle::moveToFrame(Frame *newFrame, double t) {
    // One rigid body, so a frame change is one pose write and one
    // velocity write; the transform is rigid, so the COM maps like any
    // other point.
    const glm::dvec3 oldCom = get_center_of_mass();
    const glm::dvec3 oldVel = GetVelocity(hull);
    const glm::dvec3 fpos = frame->GetPositionRelTo(newFrame);
    const glm::dmat3 forient = frame->GetOrientRelTo(newFrame);

    glm::dvec3 sPos; glm::dmat3 sRot;
    frameS(sPos, sRot);

    /* Both frames must be clocked at the same instant. Do NOT assert
       `t == frame->rail_time`: t is deliberately one tick AHEAD of the tree here, and
       the t into setSoi is a journal timestamp, not an epoch. */
    assert(frame->rail_time == newFrame->rail_time);

    const glm::dvec3 p0 = rootPosIn(frame, oldCom);
    const glm::dvec3 v0 = rootVelIn(frame, oldCom, oldVel);
    const glm::dmat3 att0 = frame->root_orient * sRot;

    placeShip(forient * sPos + fpos, forient * sRot);

    /* The stored velocity is the frame-coordinate velocity, so inertial velocity is
       R*(v + stasis(p)) + V: the OLD frame's stasis is added, the NEW frame's
       SUBTRACTED, and the two halves gate together. That law now lives in
       switchFrameState, because this function and comStateIn spelled it separately
       and comStateIn was missing the subtraction (#946: a railed hull's surface
       speed kept 183 m/s of Kerbin spin). */
    glm::dvec3 newCom, newVel;
    switchFrameState(frame, newFrame, oldCom, oldVel, newCom, newVel);

    // Logged before the asserts: this is the detail you want when one fires.
    printf("@@@ %s frame %s -> %s: com (%.0f %.0f %.0f) -> (%.0f %.0f %.0f)"
           " vel (%.0f %.0f %.0f) -> (%.0f %.0f %.0f) |fpos| %.3g\n",
           displayName().c_str(), frame->name.c_str(), newFrame->name.c_str(),
           oldCom.x, oldCom.y, oldCom.z, newCom.x, newCom.y, newCom.z,
           oldVel.x, oldVel.y, oldVel.z, newVel.x, newVel.y, newVel.z,
           glm::length(fpos));

    // stdout is block-buffered when redirected and abort() never flushes.
    fflush(stdout);
    /* Continuity tripwires: algebraic identities, so they fire on an edit to the
       arithmetic above or a root_orient that has drifted from orthonormal -- dropping
       either stasis term trips these while the epoch assert stays silent. The second
       pair checks the hull's actual transform after placeShip: the COM, not the
       S-origin, survives a switch. Untested on the frame-offset term -- every switch
       the battery drives is same-body, so fpos is zero (#161).
       The position and velocity tolerances SCALE, because both sides of those
       checks are ROOT-space quantities (#489): a flat 1e-6 is a bit over one ulp
       at the Kerbin->Kerbol distance, so out there it demanded bit-exactness and
       aborted on one bit of round-off (measured pre-#483: comErr 0, velErr 0,
       hullErr 1.90736318e-06 against an ulp of 1.90734863e-06). The attitude pair
       stays absolute -- a rotation is dimensionless and its round-off floor is
       ~1e-31, nowhere near 1e-20. */
    const double posTol = continuityTol(glm::length(p0));
    const double velTol = continuityTol(glm::length(v0) + glm::length(oldVel)
                                       + glm::length(frame->root_vel)
                                       + glm::length(newFrame->root_vel));
    glm::dvec3 pOrigin; glm::dmat3 pBasis;
    fromBt(principal, pOrigin, pBasis);
    glm::dvec3 hullPos; glm::dmat3 hullRot;
    fromBt(hull->btBody->getCenterOfMassTransform(), hullPos, hullRot);
    const double comErr = glm::length(rootPosIn(newFrame, newCom) - p0);
    const double hullErr = glm::length(rootPosIn(newFrame, hullPos) - p0);
    const double velErr = glm::length(rootVelIn(newFrame, newCom, newVel) - v0);
    if(comErr > 0.0 || hullErr > 0.0 || velErr > 0.0) {
        /* Exactly zero is the normal answer -- these are algebraic identities --
           so anything else is worth seeing even when the scaled tolerance lets it
           through. It is the difference between a bisected bug and a rebuild. */
        printf("[mvf] %s %s -> %s: comErr %.9g hullErr %.9g velErr %.9g"
               " posTol %.3g velTol %.3g\n",
               displayName().c_str(), frame->name.c_str(), newFrame->name.c_str(),
               comErr, hullErr, velErr, posTol, velTol);
        fflush(stdout);
    }
    assert(comErr < posTol);
    assert(velErr < velTol);
    assert(rotDist2(att0, newFrame->root_orient * (forient * sRot)) < 1e-20);
    assert(hullErr < posTol);
    assert(rotDist2(frame->root_orient * (sRot * pBasis),
                    newFrame->root_orient * hullRot) < 1e-20);

    /* Angular velocity is the rotational analogue of the stasis terms: the hull stores
       the spin RELATIVE to its frame, in that frame's axes, so a switch adds the OLD
       frame's TOTAL omega (own spin + ancestors', #850) and subtracts the NEW frame's.
       Left alone, |w| survives but the spin re-axes. Identity when frame == newFrame,
       so unlike the velocity it needs no reanchor gate. */
    const glm::dvec3 wOld = GetAngVelocity(hull);
    SetAngVelocity(hull, switchFrameSpin(frame, newFrame, wOld));

    /* Continuity tripwire, same shape as the pos/vel/attitude ones: an algebraic
       identity that fires only if the transform is wrong. */
    {
        const glm::dvec3 wNew = GetAngVelocity(hull);
        const glm::dvec3 wiOld = frame->root_orient * (wOld + frame->omega_total);
        const glm::dvec3 wiNew = newFrame->root_orient * (wNew + newFrame->omega_total);
        const double wscale = glm::length(wiOld) + glm::length(frame->omega_total)
                            + glm::length(newFrame->omega_total);
        assert(glm::length(wiNew - wiOld) < 1e-9 * std::max(1.0, wscale));
    }

    /* placeShip teleports the pose but does not clear velocities, so the live
       velocity is written back explicitly. */
    SetVelocity(hull, newVel);

    setSoi(newFrame, t);
}

/* Entry/exit hysteresis scales with the SoI: the flat 10 km margin is right
   for planets but eats a small building bubble whole -- a 10 km bubble would
   need the ship at its CENTRE to enter (#850). A tenth of the radius keeps
   the band proportionate; planets keep the old 10 km exactly. */
static double soiMargin(const Frame *f) {
    return std::min(kSoiMargin, f->soi / 10.0);
}

Frame *Vehicle::soiTarget(const glm::dvec3 &posInFrame, bool skipSameBody) {
    if(glm::length(posInFrame) > frame->soi + soiMargin(frame)) {
        return frame->parent;   // nullptr at the system root: nowhere to go
    }
    Frame *best = nullptr;
    double bestDist = 0.0;
    for(Frame *child : frame->children) {
        if(skipSameBody && child->body == frame->body) { continue; }
        // ship position in the child's coordinates
        const glm::dvec3 rel = frame->GetOrientRelTo(child) * posInFrame
                             + frame->GetPositionRelTo(child);
        const double dist = glm::length(rel);
        if(dist < child->soi - soiMargin(child)
           && (best == nullptr || dist < bestDist)) {
            best = child;
            bestDist = dist;
        }
    }
    return best;
}

void Vehicle::setSoi(Frame *newFrame, double t) {
    if(newFrame == nullptr || newFrame->body == nullptr) {
        /* Headless fixtures (the split tests) build vehicles with no frame tree:
           record the frame, nothing else to re-home. Only valid PRE-placement. */
        frame = newFrame;
        return;
    }
    frame = newFrame;
    m_parent = newFrame->body;
    flog.observe(t, m_parent->name);
}

void Vehicle::switchFrames(double t) {
    /* Grounding pin (#850): a ship standing on a driven building's deck STAYS
       in that building's frame even if a neighbour's bubble centre is nearer.
       Releases the moment the ship leaves the deck or exceeds the ground
       speed. This is a stay rule, not a target rule: arriving at the right
       building from a neighbour's frame falls out of nearest-centre soiTarget
       (a deck sits at its bubble's origin, so touching it means that centre
       is the nearest). Authored frame_group clusters are the general fix. */
    if(frame->building != nullptr && isGrounded()) { return; }
    if(Frame *target = soiTarget(get_center_of_mass(), false)) {
        moveToFrame(target, t);   // prints the switch with com/vel detail
    }
}

void Vehicle::writeRailPose() {
    // ONE write, and it is the whole ship. rail_pos is the COM, which is
    // exactly the hull's transform origin.
    glm::dvec3 pOrigin; glm::dmat3 pBasis;
    fromBt(principal, pOrigin, pBasis);
    setPosRot(hull, rail_pos, (rail_orient * railRot) * pBasis);
    SetVelocity(hull, rail_vel);
    /* ... and the spin (#1042). This line used to be SetAngVelocity(hull, 0), which made
       a rails excursion eat the hull's angular momentum: park a tumbling hull and unpark
       it and the tumble is gone, and a hull that was holding still RELATIVE to a rotating
       dock wakes up inertially still, which at that dock is the same as starting to
       rotate. rail_omega is carried in whichever frame the rail state lives in, so this
       writes back exactly what goOnRails() took -- the angular analogue of rail_vel, and
       the same one-spelling rule #946 put on the stasis terms. */
    SetAngVelocity(hull, rail_omega);
}

void Vehicle::comStateIn(Frame *inFrame, glm::dvec3 &p, glm::dvec3 &v) {
    // The whole switch law, in one place (frame.h). This call site is why it
    // has to be the whole law: render.cpp asks for the surface readouts in the
    // body's ROTATING frame, and a hull on rails lives in the inertial one.
    switchFrameState(frame, inFrame, get_center_of_mass(), GetVelocity(hull), p, v);
}

glm::dvec3 Vehicle::posInBodyRot(const glm::dvec3 &p) const {
    if(m_parent == nullptr || frame == nullptr) { return p; }
    /* A body with no spin frame: its inertial node IS the body-centred axes
       (origin at the centre), so radius reads stay correct there too. */
    Frame *rot = m_parent->rot_frame ? m_parent->rot_frame : m_parent->frame;
    if(frame == rot) { return p; }
    return frame->GetOrientRelTo(rot) * p + frame->GetPositionRelTo(rot);
}

void Vehicle::gapTo(Vehicle *o, double &dist, double &rate) {
    Frame *root = frame;
    while(root->parent) { root = root->parent; }
    glm::dvec3 p, v, q, w;
    comStateIn(root, p, v);
    o->comStateIn(root, q, w);
    const glm::dvec3 gap = q - p;
    dist = glm::length(gap);
    /* The projection of the neighbour's velocity on the line to it, so a
       bearing-down hull reads NEGATIVE. Below the degenerate gap the direction is
       undefined and no test can be made of it, so the rate reads zero rather
       than a number out of a unit vector of a rounding error. */
    rate = (dist < 1e-9) ? 0.0 : glm::dot(gap, w - v) / dist;
}

double Vehicle::distanceTo(Vehicle *o) {
    double dist, rate;
    gapTo(o, dist, rate);
    return dist;
}

bool Vehicle::inTerrainBand() {
    Frame *inertial = frame->getNonRotFrame();
    glm::dvec3 p, v;
    comStateIn(inertial, p, v);
    const OrbitElements el = computeOrbitElements(p, v, inertial->body->mu);
    return periapsisAsl(el, inertial->body->seaLevelRadius()) <= kTerrainBand;
}

/* isGrounded's speed threshold must sit above a walking kerbal's (kWalkSpeed);
   see kShipGroundBand/kShipGroundSpeed in constants.h. */

bool Vehicle::inAtmosphere() {
    if(m_parent == nullptr) { return false; }
    const AtmosphereParams &atm = m_parent->surface.atmosphere;
    if(!atm.physical()) {
        return false;   // a visual-only rim is not a drag regime
    }
    /* Radius from the BODY CENTRE (rot-frame axes): a bubble frame's origin
       is the building, not the planet (#850). */
    return glm::length(posInBodyRot(comPos())) - m_parent->seaLevelRadius() < atm.top();
}

bool Vehicle::isGrounded() {
    if(m_parent == nullptr) { return false; }
    if(glm::length(GetVel()) >= kShipGroundSpeed) { return false; }
    const glm::dvec3 com = get_center_of_mass();   // valid on rails too
    if(frame->building != nullptr) {
        /* In a building bubble the ground is the building (#850). An air
           platform's deck is static at the frame origin: a ray down from the
           COM finds it within the same band the terrain test uses. A station
           is weightless -- "resting on" one is docking (#848), not landing.
           The bubble never reaches the terrain (buildings.cpp validates), so
           there is no terrain fallback here. */
        if(!frame->building->air) { return false; }
        glm::dvec3 hit, n;
        Body *gb = nullptr;
        return groundRay(com, com - glm::dvec3(0.0, 0.0, kShipGroundBand),
                         hit, n, hull, &gb)
            && gb == frame->building->body;
    }
    if(!frame->isRotFrame()) { return false; }
    const double r = glm::length(com);
    if(r <= 0.0) { return false; }
    const double alt = r - m_parent->GetTerrainHeight(glm::vec3(glm::normalize(com)));
    return alt < kShipGroundBand;
}

bool Vehicle::canRail() {
    if(onRails) { return true; }
    /* A parked ship freezes; anything clear of the air is a valid conic. A
       suborbital arc is NOT refused: see the header for why periapsis is not a
       gate, and railsTick for where such an arc actually stops. */
    return isGrounded() || !inAtmosphere();
}

bool Vehicle::goOnRails() {
    if(onRails) { return true; }
    if(!canRail()) { return false; }
    /* The invariant the gate exists for, pinned where `onRails` is written: a
       suit holding a ladder grip has no park of its own -- its pose IS the hull it
       hangs from -- so it must never reach here gripping one (#1162). canRail() is
       what refuses it, at all six park sites at once; this is the catch if that
       override ever moves. */
    assert(!isEva() || static_cast<const Kerbal *>(this)->ladderGrip() == 0);

    /* The COM state in the body's inertial frame node, where the trajectory
       is a Kepler conic. The SPIN is carried (#1042) and the rails turn the
       hull with it (#1056, orbit.h::advanceRailOrient), so the heading is not
       pinned to the node either. Before #1042 writeRailPose() zeroed the hull,
       so parking lost angular momentum. */
    Frame *oldFrame = frame;
    Frame *inertial = frame->getNonRotFrame();
    const glm::dvec3 com_frame = get_center_of_mass();  // old frame coords
    const glm::dvec3 vel_frame = GetVelocity(hull);     // old frame coords
    const glm::dvec3 w_frame = GetAngVelocity(hull);    // old frame coords
    glm::dvec3 p, v;
    comStateIn(inertial, p, v);

    // Freeze only a ship actually resting on the surface; an orbiting one
    // follows its conic.
    const bool grounded = isGrounded();

    // Frame S's axes at park time. Nothing per-part to snapshot: the ship
    // is rigid, so the authored local poses ARE the parked geometry.
    glm::dvec3 sPosPark;
    frameS(sPosPark, railRot);

    if(grounded) {
        /* Frozen: the pose is static in the CURRENT frame -- the body's rot
           frame for terrain, the building's bubble for a deck (#850). The
           frame tree keeps driving that node at rails warp, so the parked
           ship rides the building with no extra rail machinery. */
        rail_pos = com_frame;
        rail_vel = vel_frame;
        rail_orient = glm::dmat3(1.0);
        /* Zero, and deliberately so: the frozen model pins the pose to the node, so a
           spin stored here would be a rate the park never spends and then re-mints on
           wake. A ship that is actually resting on something is at rest in that frame
           anyway. (#1042's spin half is the coasting conic below.) */
        rail_omega = glm::dvec3(0.0);
        railFrozen = true;
        rail_epoch = frame->rail_time;
    } else {
        rail_pos = p;
        rail_vel = v;
        rail_orient = oldFrame->GetOrientRelTo(inertial);
        /* The spin in the node the conic lives in, by the same spelling moveToFrame()
           uses for a hull under physics (#850): add the frame being left, subtract the
           one being entered. A hull holding inertial attitude in a rotating frame parks
           with 0; a hull co-rotating with a body-fixed dock parks with the dock's rate,
           which is the case that used to disappear (#1041, #1042). */
        rail_omega = switchFrameSpin(oldFrame, inertial, w_frame);
        // Same-body frame hop (a rail conic lives in the inertial node),
        // not an SoI re-home: deliberately a bare write, not setSoi.
        frame = inertial;   // on rails, ship->frame == its inertial node
        railFrozen = false;
        // From the frame, not g.time: the live Bullet pose this came from is
        // expressed against the transforms as last snapshotted, and that is the
        // instant rail_pos describes.
        rail_epoch = inertial->rail_time;
    }

    /* Fins go neutral with the sim: nothing rewrites controlDefl on rails, so
       a grounded parked ship (canRail() admits it in air) would otherwise
       hold its last stick deflection forever. The hinge STATE (#1219) goes with it:
       rails has no substep to slew through, and coming back off rails should start
       from neutral rather than from an angle nothing drew. */
    for(Part *p : parts) {
        p->controlDefl = 0.0;
        p->controlHinge = 0.0;
        p->controlHingeRateMax = 0.0;
        /* #730, same reasoning one line up: no aero substep runs on rails, so the
           per-surface readout has nothing to refresh it. Zero the watts AND clear the
           gate they read through -- leaving one without the other is how a part window
           left open across a rails transition ends up rendering "21.1 kW (peak 0.0 kW)":
           a stale current against a zeroed peak, which is not a reading of anything. The
           peak itself is a per-flight figure, so it goes too. */
        p->aeroDragWatts = 0.0f;
        p->aeroDragWattsPeak = 0.0f;
        p->aeroValid = false;
        p->aeroAngleValid = false;
        /* #1090: the hull partition readouts ride the same reasoning -- nothing
           refreshes them on rails, and the Form row reads them as this state. */
        p->formVis = 0.0f;
        p->formCdA = 0.0f;
        p->formDragWatts = 0.0f;
        p->sideRefused = 0.0f;
        p->sideCdA = 0.0f;
        p->formDragWattsPeak = 0.0f;   // #1113: a per-flight peak, so it goes with rails
        /* #1207: both halves of the intake ledger go with the rails clear. jetMouthFrac
           for the reason above (no pass, no partition); the jetArmed* figures because no
           drain runs here either, and a card that quoted a Kerbin-at-sea 43 kN beside a
           interplanetary coast would be reading nothing. jetArmedBound back to 0 is the
           honest dash: the law has not been asked about this engine since it came off
           rails. */
        p->jetMouthFrac = 0.0f;
        p->jetArmedThrust = 0.0f;
        p->jetArmedBurn = 0.0f;
        p->jetArmedAir = 0.0f;
        p->jetArmedWake = 0.0f;
        p->jetArmedBound = 0;
        if(p->isRcs()) { for(double &f : p->rcsFired) { f = 0.0; } }
    }
    /* #1114: the ship trio, same rails-clear as the columns. The publish window
       goes with them (and its vectors free with it): a card CLOSED across the
       rails transition never draws to re-gate it, and reopening after the conic
       would print the pre-rails worst frame -- current watts above a peak the
       rails pass just zeroed, which is #730's "21.1 kW (peak 0.0 kW)" bug in a
       new row. A fresh window starts at the first in-air frame the card sees. */
    lastFormWatts = 0.0;
    lastFormQ = 0.0;
    lastFormMach = 0.0;
    lastJetCaptureArea = 0.0;   // #1207: and the intake column with them
    hflow = HullFlowPub{};
    lastRcsNozzles.clear();  // likewise the [rcs] log: no substeps, no nozzles
    lastForceVecs.clear();   // and the force overlay: no substeps, no arrows
    lastSilentVecs.clear();  // #1353: nor the rows for the parts it did not bill
    /* And the #599 spend record: applyRotationForce, which clears it every substep,
       never runs on rails, so the Vessel window would keep quoting the last live
       hull-substep's steering for as long as the conic runs. The #648 bill rides along
       for the same reason -- the overlay's Active row reads it, and on rails there is no
       substep that spent anything. (wheelDrawWatts() would answer 0 for a railed hull
       anyway through actuatorsEngaged(); this is the readout that has no gate.) */
    attDel_ = AttitudeDelivery{};
    wheelSpendWatts_ = 0.0;

    // out of the world: the one body
    if(hullInWorld()) { RemoveBody(hull); }

    onRails = true;
    if(!railFrozen) { writeRailPose(); }
    if(grounded) {
        printf("@@@ %s frozen on rails (grounded around %s)\n",
               displayName().c_str(), frame->body->name.c_str());
    } else {
        const OrbitElements el =
            computeOrbitElements(p, v, inertial->body->mu);
        printf("@@@ %s parked on rails around %s: sma=%.6g m ecc=%.4f\n",
               displayName().c_str(), inertial->body->name.c_str(),
               el.semi_major, el.ecc);
    }
    return true;
}

void Vehicle::leaveRails(double t) {
    if(!onRails) { return; }
    /* What the hop below is correct against: the rail state and the frame tree
       describe the SAME instant. `t` is not that instant -- the proximity pass
       hands the clock of the tick it is about to run, which is why moveToFrame
       refuses to compare them -- so this is the predicate, and it is the one a
       rail state that never got advanced would trip. A FROZEN park is exempt:
       railAdvance returns at once for one, so its rail_epoch sits at the park
       instant while the tree runs on, and a frozen pose is static in its frame
       rather than coasting to a clock. */
    assert(railFrozen || rail_epoch == frame->rail_time);
    writeRailPose();
    if(!hullInWorld()) { AddPhysicsBody(hull); }
    onRails = false;
    railFrozen = false;
    printf("@@@ %s left the rails around %s\n",
           displayName().c_str(), frame->body->name.c_str());
    /* The hop belongs here, with the pose it re-expresses: rail_pos is written in
       the rail frame's axes, so it has to meet the frame tree before the tree
       moves. See the header note (#1250) for what deferring it costs -- 33 m at
       1x on the orbital dock, which the player sees as a neighbour teleporting.
       switchFrames does nothing when the rail frame is already the right SoI, as
       it is for a park frozen in the frame it is standing in; a conic wake above
       the atmosphere shell hops out of the inertial node into a building bubble,
       and inside the shell into the body's rotating frame. */
    switchFrames(t);
}

RailEnd Vehicle::railAdvance(double t, const double step) {
    if(!onRails) { return RailEndNone; }
    if(railFrozen) { return RailEndNone; }
    assert(frame->body != nullptr);
    /* A rail conic is Kepler about the frame origin: only an inertial body
       node qualifies. A building bubble is frozen-or-exit (goOnRails), never
       coasted in (#850). */
    assert(glm::length(frame->omega_total) == 0.0);
    // The caller must hand us the instant the frame tree was last snapshotted at: the
    // conic advances by `step` but its RESULT composes with those transforms. Exact
    // equality holds because UpdateOrbitRails() gets this same g.time.
    assert(t == frame->rail_time);
    /* One advance, one SoI test at the end of it. propagateKepler is exact for any
       step; the SoI TEST is not -- at high warp a tick can carry the ship clean through
       a planet's sphere, and the player brings the warp down for that. Sampling
       MID-step cannot be honest: the handoff must land on the tree's instant, but the
       crossing happened earlier (#164). */
    const glm::dvec3 prev_pos = rail_pos;   // an exact-radial conic can hit r = 0
    propagateKepler(rail_pos, rail_vel, frame->body->mu, step,
                    rail_pos, rail_vel);
    /* ... and the heading goes round with the spin (#1056). Same hop, same `step`,
       same frame: rail_omega is #1042's carried spin, expressed in the node this conic
       lives in, and until this line the rails advanced the conic while pinning the axes
       to it. So a hull coasting at 0.0003 rad/s spent 500 s of warp reporting a rate its
       printed attitude refused to spend, and woke pointing where it fell asleep.
       Before the SoI hop below, which re-expresses both this and rail_omega. */
    rail_orient = advanceRailOrient(rail_orient, rail_omega, step);
    rail_epoch = t;   // the advance ends at the caller's instant, == the tree's
    if(Frame *target = soiTarget(rail_pos, true)) {
        printf("@@@ %s rails SoI switch: %s -> %s\n",
               displayName().c_str(), frame->name.c_str(), target->name.c_str());
        moveToRailFrame(target, t);
    }

    /* A conic models a vacuum coast. Stop where the air or the ground needs
       physics -- the endpoint test shares the SoI test's blind spot, so a step
       long enough to jump the air is the player's to avoid. */
    RailEnd end = RailEndNone;
    const double r = glm::length(rail_pos);
    const double ref = m_parent->seaLevelRadius();
    const AtmosphereParams &atm = m_parent->surface.atmosphere;
    const bool has_air = atm.physical();
    if(has_air && r - ref < atm.top()) { end = RailEndAtmosphere; }
    /* max_height is the highest relief above sea level: a cheap sphere that
       contains every peak, so the terrain noise runs only for a ship that
       could actually be in it. */
    if(r < ref + m_parent->surface.max_height) {
        if(r > 0.0) {
            Frame *rot = frame->getRotFrame();
            const glm::dvec3 com =
                frame->GetOrientRelTo(rot) * rail_pos + frame->GetPositionRelTo(rot);
            const double ground =
                m_parent->GetTerrainHeight(glm::vec3(glm::normalize(com)));
            if(r < ground) {
                // Land the COM on the surface; the ground park below freezes it.
                rail_pos *= ground / r;
                end = RailEndGround;
            }
        } else {
            /* Through the focus: a radial conic has no direction left to place
               it on, so put it back where the step started. */
            rail_pos = prev_pos;
            end = RailEndGround;
        }
    }
    if(end != RailEndNone) {
        if(end == RailEndGround) {
            /* A warp stop cannot model an impact (Bullet would tunnel at this
               speed), so park the way a landed ship parks: frozen in the spin
               frame, at rest. Control input wakes it. */
            Frame *rot = frame->getRotFrame();
            const glm::dmat3 O = frame->GetOrientRelTo(rot);
            rail_pos = O * rail_pos + frame->GetPositionRelTo(rot);
            rail_orient = O * rail_orient;
            rail_vel = glm::dvec3(0.0);
            /* "at rest" covers the spin too (#1042): a frozen park pins its pose to the
               node, and this one is a warp landing that Bullet could not resolve anyway. */
            rail_omega = glm::dvec3(0.0);
            frame = rot;
            rail_epoch = rot->rail_time;
            railFrozen = true;
            writeRailPose();
            return end;
        }
        leaveRails(t);   // writes the pose, re-adds the hull, re-homes it at t
        return end;
    }
    writeRailPose();
    return RailEndNone;
}

/* The EC half of a rail hop (#647). A railed hull is off tick.cpp's substep loop, the
   only other caller of powerTick, so nothing else bills it: a warped transfer used to
   bill NOTHING at all. Measured on `power_test` (298 W of rtg against 600 W of air) --
   charge pinned at 12000.0 Wh for the whole warp, then falling at the printed 301.6 W
   the moment the hull was back under physics. One hop per call: `step` is this tick's
   sim advance, so the Wh is what the substep loop would have spent.
   Bill the hop the hull SPENT on rails, not the one it happens to land in: `railAdvance`
   clears `onRails` when the conic reaches the air, and a rails-warp tick never runs the
   substep loop (tick.cpp picks one branch or the other), so a guard on the POST-advance
   `onRails` gave the landing hop -- the rails tick's `g.tickSim`, which is
   `dt * time_accel`, 500 s at warp 10000x --
   to nobody. Measured: `power_test` met the atmosphere 41.9 Wh lighter than the watts in
   its own rows say, and a hull that warps all the way down gets exactly one such hop
   (#898). A hop that ends parked on the ground was always billed, because RailEndGround
   returns above without leaving the rails. A step of 0 is Game::recoverActive re-homing
   a hull from the UI -- no time passed, so the gate is not re-decided by a UI action.
   The wheels' term drops out inside powerTick: `actuatorsEngaged()` asks `mixerRuns()`,
   and there is no control pass out here, so a hull is not charged for drums it never
   turned even with a slew still engaged from before the warp. The GATE still weighs
   their cost, because that is a property of the hull rather than of this step: a plant
   that cannot pay for its drums reads UNPOWERED on rails like anywhere else, and the
   brown-out latch keeps running across the warp instead of freezing mid-cut.
   One honest limit: the gate's verdict is the charge at the hop's START, so at extreme
   warp the readout can call a hull POWERED for one hop after its pool went dry mid-hop. */
RailEnd Vehicle::railsTick(double t, const double step) {
    /* The flag has to be read BEFORE the advance: railAdvance() clears it on the hop
       that meets the air, and that hop is the sim time the hull spent coasting. */
    const bool spent_on_rails = onRails;
    const RailEnd e = railAdvance(t, step);
    if(spent_on_rails && step > 0.0) { powerTick(step); }
    return e;
}

void Vehicle::railRootState(glm::dvec3 &p, glm::dvec3 &v) const {
    p = rootPosIn(frame, rail_pos);
    v = rootVelIn(frame, rail_pos, rail_vel);
}

void Vehicle::moveToRailFrame(Frame *newFrame, double t) {
    /* Epoch consistency: the rail state and BOTH frames must describe the same
       instant. The tree is re-snapshotted at the END of each tick, so composing a rail
       state from earlier puts the ship where its parent WILL be. Exact equality is
       deliberate: a mismatch is a desync, not rounding drift. */
    assert(frame->rail_time == newFrame->rail_time);
    assert(rail_epoch == frame->rail_time);

    glm::dvec3 p0, v0;
    railRootState(p0, v0);
    const glm::dmat3 att0 = frame->root_orient * rail_orient;
    // Round-off scales with the FRAMES' root speeds, not the ship's: a ship can have
    // near-zero ROOT speed (a retrograde burn cancelling the parent's), so |v0| is not
    // a usable scale.
    const double vscale = glm::length(rail_vel) + glm::length(frame->root_vel)
                        + glm::length(newFrame->root_vel);

    const glm::dmat3 O = frame->GetOrientRelTo(newFrame);
    rail_vel = O * rail_vel + frame->GetVelocityRelTo(newFrame);
    rail_pos = O * rail_pos + frame->GetPositionRelTo(newFrame);
    rail_orient = O * rail_orient;
    /* And the spin, re-axes plus the two frames' own omegas -- the same spelling
       moveToFrame() uses for a hull under physics, because rail_omega is frame-relative
       like a live hull's (#1042). A rail hop is a frame change like any other. */
    rail_omega = switchFrameSpin(frame, newFrame, rail_omega);

    /* The ship must end up INSIDE the frame it was handed to: a tautology for the
       endpoint-only soiTarget test, but it fails loudly if a target is ever chosen from
       a sample the ship has since left (#164). The upward case is exempt. */
    assert(newFrame == frame->parent
           || glm::length(rail_pos) < newFrame->soi);

    setSoi(newFrame, t);
    // Re-anchored, not advanced: same instant, new frame. Taken from the frame so
    // it cannot drift from the invariant the asserts above just checked.
    rail_epoch = frame->rail_time;

    /* Continuity tripwires: with GetPositionRelTo / GetOrientRelTo / GetVelocityRelTo
       as written these are algebraic identities. They fire on an edit to the arithmetic
       or a non-orthonormal root_orient, never on a stale epoch -- the asserts above
       see that. */
    glm::dvec3 p1, v1;
    railRootState(p1, v1);
    assert(glm::length(p1 - p0) < 1e-10 * std::max(1.0, glm::length(p0)));
    assert(glm::length(v1 - v0) < 1e-10 * std::max(1.0, vscale));
    assert(rotDist2(att0, newFrame->root_orient * rail_orient) < 1e-20);
}

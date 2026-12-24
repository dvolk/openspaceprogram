// tick.cpp -- the fixed-timestep logic tick (see tick.h).
#include "tick.h"

#include <algorithm>
#include <cassert>
#include <cstdio>
#include <limits>

#include "keys.h"                // Slot, SlotProbe (the command map)
#include "angmath.h"             // acosUnit: the one acos(clamp) spelling (#622)
#include "eva.h"                 // Kerbal::armInput (the kerbal's controls)
#include "evamath.h"             // evaOntoPlane: the EvaArm call-site camera-basis snapshot
#include "impact.h"              // kHardImpactSpeed, kDestroyImpactSpeed (#1553)
#include "drag.h"                // formatAlphaDeg: the one spelling of a refused AoA (#1058)
#include "water.h"               // splashHurts: the forgiving splashdown policy
#include "orbit.h"               // OrbitElements, computeOrbitElements
#include "part.h"                // Part (the force and fuel rows)
#include "solar.h"               // sunSample: the --solar-log flux (#687)
#include "insolation.h"          // skyAtZenith: the --solar-log elevation and cosine (#724)
#include "groundtemp.h"          // groundTemperature / groundAnchor_K: the surf_T column (#724)
#include "physics.h"             // physics_tick()
#include "scene.h"               // SceneId, SceneFrame (the SOI and scene rows)
#include "system.h"              // System (the bodies a ship is handed between)
#include "timestep.h"            // substepCount()

/* The flight recorder's ONE sampler: every channel is a number the game already
   publishes for the sampled tick (physics readouts + the ShipView snapshot), so a
   recorded value and a logged value cannot disagree. It is a function because one
   sample has two sinks (--record's rows, the Recorder window's ring). The aero
   block is the last SUBSTEP's, the frame group the last REFRESH's, so those columns
   lag the physics by part of a frame on purpose; t= is the run-clock delta the
   CALLER counts from, so each sink stamps its own baseline. */
static RecSample recSample(Vehicle &v, const ShipView &view, double t) {
    RecSample s;
    s.t = t;
    s.alt_asl = v.lastDragAlt;
    s.v = glm::length(v.GetVel());
    s.dv = v.getDeltaV();
    s.acc = v.feltAccel();
    /* The windows' own numbers. A snapshot taken for some other hull --
       or never taken at all, since an unfilled ShipView reads zeros
       (#235) -- quotes nothing: the group dashes together on one test,
       because a 0 in a log gets read as a measurement. */
    if(view.ship == &v) {
        s.alt_agl = view.alt_agl;
        s.v_surf = glm::length(view.surf_vel);
        s.v_orb = view.speed;
        s.vs = view.ver_speed;
        s.hs = view.hor_speed2;
        s.lat = glm::degrees(view.latitude);
        s.lon = glm::degrees(view.longitude);
        s.pitch = glm::degrees(view.pitch);
        s.roll = glm::degrees(view.roll);
        s.hdg = glm::degrees(view.heading);
    } else {
        s.alt_agl = s.v_surf = s.v_orb = s.vs = s.hs = NAN;
        s.lat = s.lon = s.pitch = s.roll = s.hdg = NAN;
    }
    s.rho = v.lastDragRho;
    s.F = glm::length(v.lastAeroForce);
    s.L = glm::length(v.lastLiftForce);
    s.Cd = v.lastDragCd;
    s.A = v.lastDragArea;
    s.chute = v.lastChuteCdA;
    if(v.lastDragAlphaValid) {
        s.aoa = glm::degrees(v.lastDragAlpha);
        s.cpl = v.lastCpLever;
        s.ind = v.lastInducedCdA;
        s.side = v.lastSideCdA;
        s.sidecp = v.lastSideCpLever;
        s.blift = v.lastBodyCdA;
        s.blcp = v.lastBodyCpLever;
    } else {
        s.aoa = s.cpl = s.ind = NAN;
        s.side = s.sidecp = NAN;
        s.blift = s.blcp = NAN;
    }
    /* Beta has its own floor: the flow that gives AoA a direction need not
       give yaw one (AeroFrame::betaValid, #787). A recorded NaN prints as
       "-" in the flight log, which is what a row with no sideslip means. */
    s.beta = v.lastDragBetaValid ? glm::degrees(v.lastDragBeta) : NAN;
    if(v.lastDragRho > 0.0) {
        s.T = v.lastAirT;
        s.p = v.lastAirP;
        s.a = v.lastAirA;
        s.mach = v.lastAirV / v.lastAirA;
    } else {
        s.T = s.p = s.a = s.mach = NAN;
    }
    s.mass = v.getMass();
    s.thr = v.throttle();
    s.stg = v.activeStage();
    /* #675: the ascent profile. q and the four totals are the hull's own last
       substep (no gate: 0 is what they read with no air and no burn). gamma is
       ShipView's, so it takes the snapshot test and is already NaN for a state
       with no flight path (prints "-" rather than level flight). */
    s.q = v.lastDynPressure;
    s.gamma = (view.ship == &v) ? glm::degrees(view.flight_path) : NAN;
    const AscentLosses &loss = v.ascentLosses();
    s.dv_exp = loss.dv;
    s.grav = loss.grav;
    s.drag = loss.drag;
    s.steer = loss.steer;
    s.burns = loss.burns;
    /* #972: the hull's own dock count, so a trace can say WHERE it changed size. A
       reading, not a derivation: undock mints a vessel and absorbShip retires the
       target, and neither reassigns World::ship -- this column is the only marker. */
    s.seams = (int)v.seams.size();
    /* #1333: the fuel side of the burn. flow is the drain's own published figure
       (Vehicle::lastPropFlow, written by ApplyThrust from FuelDraw::drawn and cleared
       every tick by clearThrust), so quoting it cannot disagree with --drain-log, and the
       ratios live in recFuel() (recorder.h) where a unit test can pin their gates. */
    recFuel(s, v.lastPropFlow, v.lastPropThrust, v.lastDragRho, v.lastAirV);
    return s;
}

/* #1487: the impact seam. One [flash] line per affected vessel and contact
   point, and the same event lights the red screen flash (drawImpactFlash).
   The speed floors live in impact.h, where --help quotes them. */
/* m under the authored surface before the [ground] tripwire speaks (#1559). A hull at
   rest on a slope, or one whose gear sinks a hand's width, reads a few metres: not that. */
static constexpr double kUnderGroundReport = 10.0;

/* A vessel this substep is going to lose, with its worst contact. Collected because
   retire() erases from World::vehicles while the reports below are still walking it, and
   one hull can take several contacts in one substep. */
static void noteDoomed(std::vector<std::pair<Vehicle *, double>> &doomed,
                       Vehicle *v, double speed) {
    for(std::pair<Vehicle *, double> &d : doomed) {
        if(d.first == v) {
            if(speed > d.second) { d.second = speed; }
            return;
        }
    }
    doomed.push_back(std::make_pair(v, speed));
}

static Vehicle *vehicleForBody(Game &g, const Body *b) {
    if(b == nullptr) { return nullptr; }
    for(Vehicle *v : simWorld().vehicles) { if(v->hull == b) { return v; } }
    return nullptr;
}

/* "terrain", "ship:\"name\"" or "building:id" -- the thing hit. */
static void impactTarget(Game &g, const Body *b, char *buf, size_t n) {
    if(b == nullptr) { snprintf(buf, n, "terrain"); return; }
    if(Vehicle *v = vehicleForBody(g, b)) {
        snprintf(buf, n, "ship:\"%s\"", v->displayName().c_str());
        return;
    }
    for(TerrainBody *tb : g.sys.bodies) {
        for(StaticBuilding *sb : tb->pads) {
            if(sb->body == b) {
                snprintf(buf, n, "building:%s", sb->id.c_str());
                return;
            }
        }
    }
    snprintf(buf, n, "body");
}

static void printImpact(Game &g, double t, Vehicle *v, Part *part,
                        const glm::dvec3 &point, const glm::dvec3 &normal,
                        double speed, double impulse, const Body *other,
                        const char *kind) {
    /* Only the player's own vessel lights the screen; a distant ship's crash
       still prints telemetry. The adapter fades + applies the request. */
    if(v == simWorld().ship) { g.view.impactFlashRequested = true; }
    char target[160];
    impactTarget(g, other, target, sizeof target);
    char impulseCell[32];
    if(impulse >= 0.0) { snprintf(impulseCell, sizeof impulseCell, "%.0f", impulse); }
    else { snprintf(impulseCell, sizeof impulseCell, "-"); }
    g.sink.printf("[flash] t=%.3f ship=\"%s\" active=%d kind=%s part=%s uid=%llu "
           "speed=%.2f impulse=%s other=%s point=[%.2f %.2f %.2f] "
           "n=[%.3f %.3f %.3f]\n",
           t, v->displayName().c_str(), v == simWorld().ship ? 1 : 0, kind,
           part != nullptr ? part->id.c_str() : "-",
           part != nullptr ? (unsigned long long)part->uid : 0ULL,
           speed, impulseCell, target,
           point.x, point.y, point.z, normal.x, normal.y, normal.z);
    fflush(stdout);
}

/* What one contact costs, in one place: --impact-damage breaks the struck part and
   --impact-destroy lists the hull as this substep's victim. isBreakable keeps a printed
   [damage] row meaning a law that just stopped, not a number nobody acts on (#1555). */
static void applyImpactCost(Game &g, double t, Vehicle *v, Part *part, double speed,
                            const char *kind,
                            std::vector<std::pair<Vehicle *, double>> &doomed) {
    if(g.inputs.log.impact_damage && part != nullptr && part->isBreakable() &&
       part->health > 0) {
        part->setHealth(0);
        g.sink.printf("[damage] t=%.3f ship=\"%s\" part=%s uid=%llu health=%d speed=%.2f "
               "kind=%s\n",
               t, v->displayName().c_str(), part->id.c_str(),
               (unsigned long long)part->uid, part->health, speed, kind);
        fflush(stdout);
    }
    if(g.inputs.log.impact_destroy && speed >= kDestroyImpactSpeed) {
        noteDoomed(doomed, v, speed);
    }
}

static void reportRigidImpacts(Game &g, double t,
                               const std::vector<ContactImpact> &raw,
                               std::vector<std::pair<Vehicle *, double>> &doomed) {
    for(const ContactImpact &ci : raw) {
        if(ci.speed < kHardImpactSpeed) { continue; }
        for(int side = 0; side < 2; side++) {
            const bool sideA = side == 0;
            const btCollisionObject *mine = sideA ? ci.a : ci.b;
            const btCollisionObject *theirs = sideA ? ci.b : ci.a;
            if(mine == nullptr) { continue; }
            Body *mineBody = static_cast<Body *>(mine->getUserPointer());
            Vehicle *v = vehicleForBody(g, mineBody);
            if(v == nullptr) { continue; }
            const int index = sideA ? ci.indexA : ci.indexB;
            Part *part = nullptr;
            if(index >= 0 && (size_t)index < v->compoundParts.size()) {
                part = v->compoundParts[(size_t)index];
            }
            const Body *other = theirs != nullptr
                ? static_cast<Body *>(theirs->getUserPointer()) : nullptr;
            const glm::dvec3 &point = sideA ? ci.pointA : ci.pointB;
            const glm::dvec3 normal = sideA ? ci.normal : -ci.normal;
            printImpact(g, t, v, part, point, normal, ci.speed, ci.impulse,
                        other, "rigid");
            applyImpactCost(g, t, v, part, ci.speed, "rigid", doomed);
        }
    }
}

static void reportSuspensionImpacts(Game &g, double t,
                                    std::vector<std::pair<Vehicle *, double>> &doomed) {
    for(Vehicle *v : simWorld().vehicles) {
        const Vehicle::SuspensionImpact si = v->suspImpact;
        v->suspImpact = Vehicle::SuspensionImpact{};
        if(si.speed < kHardImpactSpeed) { continue; }
        printImpact(g, t, v, si.part, si.point, si.normal, si.speed, -1.0,
                    si.ground, "suspension");
        applyImpactCost(g, t, v, si.part, si.speed, "suspension", doomed);
    }
}

/* Water entries: one splash per hull per entry. The damage policy is water.h's
   splashHurts (forgiving: free below kSplashSafeSpeed); below it the splash
   still reports so screens and audio can see it. */
static void reportWaterImpacts(Game &g, double t,
                               std::vector<std::pair<Vehicle *, double>> &doomed) {
    for(Vehicle *v : simWorld().vehicles) {
        const Vehicle::WaterImpact wi = v->waterImpact;
        v->waterImpact = Vehicle::WaterImpact{};
        if(wi.speed < kHardImpactSpeed) { continue; }
        printImpact(g, t, v, wi.part, wi.point, wi.normal, wi.speed, -1.0,
                    nullptr, "splash");
        if(water::splashHurts(wi.speed)) {
            applyImpactCost(g, t, v, wi.part, wi.speed, "splash", doomed);
        }
    }
}

/* One substep's impact records: Bullet manifolds plus the analytic gear/leg
   touches that make none. Drains right after physics_tick, before a hull can
   retire or the force pass can run again. */
static void reportImpacts(Game &g, double t) {
    static std::vector<ContactImpact> raw;
    static std::vector<std::pair<Vehicle *, double>> doomed;
    raw.clear();
    doomed.clear();
    take_contact_impacts(raw);
    reportRigidImpacts(g, t, raw, doomed);
    reportSuspensionImpacts(g, t, doomed);
    reportWaterImpacts(g, t, doomed);
    /* Now, and only now: loseVehicleToImpact() retires, which erases from
       World::vehicles, and both walks above are reading that list. A hull lost here is
       out of the list before the substep loop's next pass and before updateDocking(). */
    for(const std::pair<Vehicle *, double> &d : doomed) {
        simWorld().loseVehicleToImpact(d.first, d.second, g.inputs, g.sink, g.view);
    }
}

/* #1570: a patch's collider is a job, and the one worker spends its instants where the
   camera pushes the LOD, so a starved start runs physics with the hull on the analytic
   field alone. The level budget and its cost are in docs/ground-contact.md 2. */
static void seedGroundUnderHulls(Game &g) {
    const int kSeedLevelBudget = 2;   // 8 patches; a count, not a deadline: machine
                                      // speed must not choose the collider set (#1262)
    int budget = kSeedLevelBudget;
    for(Vehicle *v : simWorld().vehicles) {
        if(v->onRails || v->m_parent == nullptr) { continue; }
        TerrainBody *b = v->m_parent;
        glm::dvec3 posRot, velRot;
        v->comStateIn(b->rot_frame, posRot, velRot);
        const double r = glm::length(posRot);
        if(r < 1.0 || r >= b->seaLevelRadius() + b->reliefBound()) {
            v->ground_seed_attach = -1;   // clear of any surface: arm again
            continue;
        }
        if(!b->ready || budget <= 0 || v->ground_seed_attach == b->attach_seq) { continue; }
        /* The tree lives in the axes that spin WITH the body (cameraInBodyFrame
           undoes the render rotation, GetTerrainHeight samples posRot): seeding off
           b->frame drills a column that spin then moves away from the hull. */
        const TerrainBody::SeedReport seed = b->SeedColumnUnder(posRot, budget);
        budget -= seed.levels;
        if(seed.reached) { v->ground_seed_attach = b->attach_seq; }
        if(g.inputs.log.terrain_log && seed.levels > 0) {
            g.sink.printf("[groundseed] t=%.3fs hull=\"%s\" body=\"%s\" depth=%d levels=%d reached=%d\n",
                   simWorld().time, v->displayName().c_str(), b->name.c_str(),
                   b->collider_depth, seed.levels, seed.reached ? 1 : 0);
        }
    }
}

/* #1559: a patch's collider is a job, so a run that starves the worker drives a hull
   through a mountain and prints nothing. The tripwire is the authored surface against
   Bullet: one row per hull per excursion. Why not just sync every job: docs/terrain.md. */
/* #1682's witness: a hull standing on the AUTHORED surface because its column had no
   collider yet. Not a bug line -- it says the fix is working, and times the collider's
   arrival. No rows at all = no hull was ever unsupported. */
static void reportGroundHold(Game &g, double t) {
    for(Vehicle *v : simWorld().vehicles) {
        if(!v->ground_hold_now && v->ground_hold_s <= 0.0) { continue; }
        const bool held = v->ground_hold_now;
        int col = -1;
        int coll = 0;
        TerrainBody *b = v->m_parent;
        if(b != nullptr) {
            glm::dvec3 p, vel;
            v->comStateIn(b->rot_frame, p, vel);
            const double r = glm::length(p);
            if(r > 1.0) {
                const TerrainBody::ColumnProbe pr = b->columnUnder(glm::normalize(p));
                col = pr.depth;
                coll = pr.collider ? 1 : 0;
            }
        }
        g.sink.printf("[groundhold] t=%.3f ship=\"%s\" active=%d for=%.2f s depth=%.1f m"
               " col=%d coll=%d -- eased onto the surface while its column has no collider\n",
               t, v->displayName().c_str(), held ? 1 : 0,
               v->ground_hold_s, v->ground_hold_dip, col, coll);
        fflush(stdout);
        v->ground_hold_dip = 0.0;
        v->ground_hold_now = false;
        if(!held) { v->ground_hold_s = 0.0; }    // the closing row prints exactly once
    }
}

static void reportMissingGround(Game &g, double t) {
    for(Vehicle *v : simWorld().vehicles) {
        if(v->onRails || v->m_parent == nullptr) { continue; }
        TerrainBody *b = v->m_parent;
        glm::dvec3 posRot, velRot;
        v->comStateIn(b->rot_frame, posRot, velRot);
        const double r = glm::length(posRot);
        /* Above the tallest this body could grow: not under anything, and armed to
           report again if it ever gets there. The r < 1 arm keeps normalize() honest. */
        if(r < 1.0 || r >= b->seaLevelRadius() + b->reliefBound()) {
            v->underGroundReported = false;
            continue;
        }
        const glm::dvec3 u = glm::normalize(posRot);
        const double surf = (double)b->GetTerrainHeight(u);
        /* A Flat sea clamps relief UP to the datum (terrainHeightFade), so below it
           `surf` IS that clamp: the air is sea-level air and nothing is meant to hold
           the hull (flight/245). Calling the clamp missing ground is #1682's red. */
        if(b->surface.has_sea && b->surface.ocean_mode == OceanMode::Flat
           && surf <= b->seaLevelRadius()) {
            v->underGroundReported = false;
            continue;
        }
        if(v->underGroundReported || surf - r < kUnderGroundReport) { continue; }
        v->underGroundReported = true;
        const TerrainBody::ColumnProbe col = b->columnUnder(u);
        g.sink.printf("[ground] t=%.3f ship=\"%s\" active=%d r=%.0f surface=%.0f depth=%.0f"
               " col=%d coll=%d -- the authored surface is here and Bullet found nothing\n",
               t, v->displayName().c_str(), v == simWorld().ship ? 1 : 0, r, surf, surf - r,
               col.depth, col.collider ? 1 : 0);
        fflush(stdout);
    }
}

/* Free-cam motion: a per-tick response to the held camera keys, like the ship
   command calls in the loop. cam_speed/roll step are per-TICK amounts; scaling
   by dt*60 keeps the felt speed off --physics-hz. (#1685 P1: explicit deps.) */
static void applyFreeCamMotion(Camera &cam, int cam_speed, double tick_dt,
                               const SlotProbe &held) {
    const double cam_rate = tick_dt * 60.0;
    if (held.held(Slot::CamForward)) { cam.MoveForward(cam_speed * cam_rate); }
    else if (held.held(Slot::CamBack)) { cam.MoveForward(-cam_speed * cam_rate); }

    if (held.held(Slot::CamStrafeLeft)) { cam.MoveRight(-cam_speed * cam_rate); }
    else if (held.held(Slot::CamStrafeRight)) { cam.MoveRight(cam_speed * cam_rate); }

    if (held.held(Slot::CamRollLeft)) { cam.Roll(-0.05 * cam_rate); }
    else if (held.held(Slot::CamRollRight)) { cam.Roll(0.05 * cam_rate); }

    if (held.held(Slot::CamUp)) { cam.MoveUp(cam_speed * cam_rate); }
    else if (held.held(Slot::CamDown)) { cam.MoveUp(-cam_speed * cam_rate); }
}

void tick(Game &g) {
    /* --sim-steps (#472): a fixed accumulator per frame, not whatever the wall clock
       gives, so two runs of one case step identically. Off rails a frame owes
       --time-accel ticks, so the unit the scripted budget counts is the FRAME;
       wall-clock stepping is what makes a long flight irreproducible. */
    const bool scripted = g.clock.scripted;
    assert(scripted == (g.sim_steps_left >= 0));   // the loop-top fill mirrors the budget
    /* Warp buys TICKS, not coarser ones. Off rails one logic tick is one dt of sim at
       every rung, so a warp-10 frame runs 10 ticks and every once-per-tick pass --
       actuator solve, SAS, staging, proximity, ground contact -- keeps the
       --physics-hz rate it is tuned against (#1269). Rails warp keeps the old shape
       on purpose: one conic eval is cheap, and dt*time_accel at 10^7 is what makes
       the rails ladder reach the outer system. */
    const double feed = (simWorld().time_accel > 0 && simWorld().time_accel < kRailsWarp)
                          ? (double)simWorld().time_accel : 1.0;
    /* The dt product (#1685 P1 M2): this frame's owed sim time, in tick units --
       a fixed tick's worth under --sim-steps, the elapsed wall time otherwise. The
       substep loop below is the same for both; only what feeds it differs. */
    double frameOwe;
    if(scripted) {
        g.clock.frames_run++;   // the press/log clock's base: one per frame
        g.inputs.clock.frames_run = g.clock.frames_run;   // World methods read the fill copy; sync its base
        frameOwe = simWorld().dt * feed;
        simWorld().accumulator = frameOwe;   // a scripted frame is self-contained (#472)
    } else {
        const double newTime = (double)g.clock.frame_now_ms * 0.001;
        frameOwe = (newTime - g.clock.currentTime) * feed;
        g.clock.currentTime = newTime;
        simWorld().accumulator += frameOwe;

        /* Spiral-of-death clamp: at most 10 FRAMES of catch-up (10/physics_hz of
           wall-clock hitch tolerance, however many ticks those frames owe). A slower
           frame silently drops sim time, so price what it drops (#402). Off rails the
           accumulator is fed in SIM seconds, so a dropped slot is worth its face value;
           on rails feed is 1 and a slot is dt of WALL buying dt*time_accel of sim, so
           the leftover must be converted or the accounting under-reports by the warp
           factor (10^7 at max). main.cpp reports the total when --timeout drove the run. */
        const double cap = kMaxCatchUpFrames * simWorld().dt * feed;
        if(simWorld().accumulator > cap) {
            simWorld().sim_seconds_dropped += (simWorld().accumulator - cap) / simWorld().dt * simWorld().tickSim();
            simWorld().accumulator = cap;
        }
    }
    /* The live list, not a snapshot: an SoI crossing re-homes a Vehicle without
       moving it between containers, so a mid-tick crossing cannot reshuffle or
       dangle the walk. Only a death changes it, and Game::retire erases the
       vehicle before anything can see the frame again. */
    std::vector<Vehicle *> &vehicles = simWorld().vehicles;

    // Sync the difficulty scale onto every ship. Observation flags
    // (recordForceVecs/recordSurfaceAero) moved to Game::syncObservation,
    // called by the adapter before the tick (#1685 P1) -- tick reads no UI.
    for(auto *s : vehicles) {
        s->m_thrust = 0.0;
        s->exhaust_scale = g.inputs.tuning.exhaust_scale;
        s->drag_cd = g.inputs.tuning.drag_cd;
        s->hull_lift_scale = g.inputs.tuning.hull_lift_scale;   // the hull's own lift, off or on
        s->dv_log_enabled = g.inputs.tuning.dv_log_enabled;
        s->sas_policy = g.inputs.sas_policy;   // the pilot-vs-SAS rule, per tick (#421)
    }

    /* The input product (#1685 P1 S4.4): the adapter snapshots it once per frame at
       the fill site (main.cpp), so the tick reads the frozen probe and never the
       live SDL key array. Frozen for the whole tick, as M2a's in-tick read was. */
    const SlotProbe &slotActive = g.inputs.held;
    /* fillInputs() ran at the fill site before this tick; an unfilled probe's null
       binds/presses would segfault deep in keys.cpp, so make a wiring miss legible. */
    assert(slotActive.binds && slotActive.presses);

    while (simWorld().accumulator >= simWorld().dt) {
        // Clear per-tick commands so a tick without the keys does not keep
        // pushing from the last one. No ship -> nothing to clear.
        if(simWorld().ship) {
            simWorld().ship->clearThrust();
            simWorld().ship->clearRotCmd();
            simWorld().ship->clearRcs();   // #1164: the precision dim rides with this release
        }
        /* The suit's half of that rule (#215): a kerbal's laws run per substep for EVERY
           live hull, but its control state is armed once a tick for one ship (simWorld().ship,
           piloting scene, not free cam) -- so neutralize every live kerbal here and the
           arm below re-arms the one. Without it, switching away leaves a spacewalker
           walking on its last demand and free cam leaves the active suit on the
           constructor's "standing" default (whose brake pulls it out of an orbit).
           Skipped paused/railed; updateProximity() disarms suits it wakes off the rails. */
        if(simWorld().time_accel != 0) {
            for(Vehicle *s : vehicles) {
                /* Skip the active suit ONLY when the arm below will run (same doors:
                   not free cam, piloting scene, running): armInput re-derives what
                   disarm would and must KEEP the grab/jump edges this batch raised
                   (disarm spends them, #1073). Free cam arms nothing, so its suit
                   still owes a neutral tick here. */
                const bool willArm = s == simWorld().ship && !g.ctl_free_cam
                                     && g.ctl_pilot && simWorld().time_accel > 0;
                if(s->onRails || !s->isEva() || willArm) { continue; }
                static_cast<Kerbal *>(s)->disarm(vehicles);
            }
        }

        if (g.ctl_free_cam) {
            applyFreeCamMotion(*g.view.cam, g.view.cam_speed, simWorld().dt, slotActive);
        }

        // Piloting (orbit / first person). Free cam is a flier: no sticks.
        if (!g.ctl_free_cam) {
            bool game_running = (simWorld().time_accel > 0);
            if(simWorld().ship && g.ctl_pilot) {
            /* #1164: the precision dim. Alt cuts this hull's RCS AUTHORITY for this tick
               only (released by clearRcs() at the top of the tick), and cuts authority
               rather than the command because RCS keys carry a sign, not an amount. Not
               armed on a suit (its jets are not a ring this gate reaches). Deliberately
               NOT gated on game_running: a paused sim runs no forces, but the Systems
               row saying "held" while the player pauses to line up is the point. */
            if(!simWorld().ship->isEva()) {
                simWorld().ship->setPrecisionDim(slotActive.held(Slot::PrecisionDim));
            }
            // Touching the controls wakes a railed active ship (you cannot
            // maneuver on rails). A rails warp drops to 1x on the way out.
            if(simWorld().ship->onRails && simWorld().time_accel > 0) {
                bool wake = slotActive.held(Slot::PitchUp) || slotActive.held(Slot::PitchDown) ||
                            slotActive.held(Slot::YawLeft) || slotActive.held(Slot::YawRight) ||
                            slotActive.held(Slot::RollLeft) || slotActive.held(Slot::RollRight) ||
                            slotActive.held(Slot::Thrust) || slotActive.held(Slot::KillRot) ||
                            slotActive.held(Slot::ThrottleUp) || slotActive.held(Slot::ThrottleDown) ||
                            slotActive.held(Slot::RcsForward) || slotActive.held(Slot::RcsBack) ||
                            slotActive.held(Slot::RcsUp) || slotActive.held(Slot::RcsDown) ||
                            slotActive.held(Slot::RcsLeft) || slotActive.held(Slot::RcsRight) ||
                            g.inputs.pad.any_active;
                if(simWorld().ship->isEva()) { wake = wake || slotActive.held(Slot::Space); }
                if(wake) {
                    simWorld().ship->leaveRails(simWorld().time);
                    if(simWorld().time_accel >= kRailsWarp) {
                        simWorld().time_accel = 1;
                        simToast(g.sink, g.view, g.logClockMs() * 0.001,
                                 "Control input: left the rails, warp 1x");
                    }
                    g.sink.printf("Control input: '%s' left the rails, warp -> %d\n",
                           simWorld().ship->displayName().c_str(), simWorld().time_accel);
                }
            }
            if(simWorld().ship->isEva()) {
                /* EVA: arm the kerbal's controls for this tick (eva.cpp).
                   Nothing is armed while paused. */
                if(game_running) {
                    // Basis snapshot: constant across the frame -- free-cam (the only
                    // in-tick camera motion) does not run when !ctl_free_cam, which gates this.
                    const glm::dvec3 eva_fwd = glm::normalize(g.view.cam->forward);
                    const glm::dvec3 eva_up = glm::normalize(evaOntoPlane(g.view.cam->up, eva_fwd));
                    const EvaArm arm{slotActive, eva_fwd, eva_up, vehicles,
                                     simWorld().time, simWorld().dt, simWorld().tickSim()};
                    static_cast<Kerbal *>(simWorld().ship)->armInput(arm);
                }
            } else {
            // Autopilot slew: apply after clearRotCmd so the ship keeps
            // holding. X kill-rot below overrides while held.
            if(simWorld().ship->applySlewRequest(game_running)) {
                if(simWorld().ship->onRails) {
                    simWorld().ship->leaveRails(simWorld().time);
                    if(simWorld().time_accel >= kRailsWarp) {
                        simWorld().time_accel = 1;
                        simToast(g.sink, g.view, g.logClockMs() * 0.001,
                                 "Control input: left the rails, warp 1x");
                    }
                }
            }
            // Baseline sticks are pre-flipped for screen-direction yaw/roll;
            // flip_* settings invert away from that default.
            const float f_pitch = g.inputs.flip_pitch ? -1.0f : 1.0f;
            const float f_yaw   = g.inputs.flip_yaw   ? -1.0f : 1.0f;
            const float f_roll  = g.inputs.flip_roll  ? -1.0f : 1.0f;
            // pitch: about the ship's right axis (PitchUp/Down, default W/S)
            if (slotActive.held(Slot::PitchUp)) { simWorld().ship->Command(ShipCmd(Pitch,  f_pitch * +1.0f), game_running); }
            if (slotActive.held(Slot::PitchDown)) { simWorld().ship->Command(ShipCmd(Pitch,  f_pitch * -1.0f), game_running); }
            // yaw: about the ship's up axis (baseline pre-flipped)
            if (slotActive.held(Slot::YawLeft)) { simWorld().ship->Command(ShipCmd(Yaw,    f_yaw   * -1.0f), game_running); }
            if (slotActive.held(Slot::YawRight)) { simWorld().ship->Command(ShipCmd(Yaw,    f_yaw   * +1.0f), game_running); }
            // roll: about the ship's nose (baseline pre-flipped)
            if (slotActive.held(Slot::RollLeft)) { simWorld().ship->Command(ShipCmd(Roll,   f_roll  * -1.0f), game_running); }
            if (slotActive.held(Slot::RollRight)) { simWorld().ship->Command(ShipCmd(Roll,   f_roll  * +1.0f), game_running); }

            // Thrust latch keeps engines lit with the key released.
            if (slotActive.held(Slot::Thrust) || g.inputs.thrust_latched) { simWorld().ship->Command(ShipCmd(Thrust), game_running, simWorld().tickSim()); }
            if (slotActive.held(Slot::KillRot)) { simWorld().ship->Command(ShipCmd(KillRot), game_running); }

            // Throttle is a control input, so it ramps on WALL time (simWorld().dt),
            // not on the warped sim interval Thrust takes.
            if (slotActive.held(Slot::ThrottleUp)) { simWorld().ship->Command(ShipCmd(ThrottleUp), game_running, simWorld().dt); }
            if (slotActive.held(Slot::ThrottleDown)) { simWorld().ship->Command(ShipCmd(ThrottleDown), game_running, simWorld().dt); }

            /* The gamepad, after the keyboard: an actively-used pad wins a stick,
               an idle one issues nothing and leaves the keys in charge. The pad
               keeps its own stick direction -- flip_* is a keyboard preference. */
            if (g.inputs.pad.connected) {
                const float gp_pitch = g.inputs.pad.pitch;
                const float gp_yaw   = g.inputs.pad.yaw;
                const float gp_roll  = g.inputs.pad.roll;
                if (gp_pitch != 0.0f) { simWorld().ship->Command(ShipCmd(Pitch, gp_pitch), game_running); }
                if (gp_yaw != 0.0f)   { simWorld().ship->Command(ShipCmd(Yaw,   gp_yaw),   game_running); }
                if (gp_roll != 0.0f)  { simWorld().ship->Command(ShipCmd(Roll,  gp_roll),  game_running); }
                /* Throttle is a rate on the shoulder buttons, ramping on wall
                   time exactly like the R/F keys -- not a trigger setpoint. */
                if (g.inputs.pad.throttle_up)   { simWorld().ship->Command(ShipCmd(ThrottleUp),   game_running, simWorld().dt); }
                if (g.inputs.pad.throttle_down) { simWorld().ship->Command(ShipCmd(ThrottleDown), game_running, simWorld().dt); }
            }

            /* The ascent autopilot, after the keys and before the substeps: after, so
               the law sees this tick's throttle claim and yields to it; before, so its
               Aim/Thrust/ThrottleSet are armed for the physics that follows. Gated on
               game_running (a paused sim runs no laws) and on the hull it was armed on
               -- the law does not know which ship it talks to, so switching must not
               hand the autopilot to another (#610). */
            if(simWorld().ascent && game_running && simWorld().ship == simWorld().ascent_ship) {
                const bool was_flying = simWorld().ascent->active();
                bool want_stage = false;
                flyAscent(*simWorld().ship, *simWorld().ascent, simWorld().tickSim(), &want_stage);
                if(want_stage) {
                    /* The press lives here, not in the driver: separating a hull
                       restructures the world (new Vehicle, chutes, deduped names), so
                       it is a Game action and the law stays pure. Before the substeps,
                       so newly ignited engines light on the tick the law asked. The
                       outcome is printed because a refusal the player cannot see is a
                       mission that quietly stops staging (#928). */
                    /* Read the law's two reasons before acting: which half fired is a
                       hull property (the law stays yes/no). Without it a dry-stage and a
                       due-stage press look identical in the log but mean different things. */
                    const bool due = simWorld().ship->stageIsDue();
                    const bool dry = !simWorld().ship->canBurn();
                    const StageOutcome oc = simWorld().stageVehicle(simWorld().ship, g.inputs, g.sink, g.view);
                    g.sink.printf("[stage] t=%.1fs autopilot press: %s (%s%s)\n", simWorld().time,
                           stageOutcomeName(oc),
                           due ? "stage drained" : "",
                           dry ? (due ? " + dry" : "tanks dry") : "");
                    /* The flying stack stays the hull the law was armed on:
                       extractSubtreeAsShip keeps the parent's parts in the parent and
                       stageVehicle never reassigns World::ship, so neither needs
                       repointing (asserted -- if that changes, the law flies a husk). */
                    assert(simWorld().ship == simWorld().ascent_ship);
                    /* Tell the law back what happened (#941): its only feedback was
                       stages_left, which a refusal leaves put, so a once-per-value latch
                       made every refusal permanent. Both refusals are reported for
                       different reasons -- a crew refusal is fixable mid-flight (EVA her,
                       the next ask separates) so the law releases its latch and re-asks;
                       a root refusal is not fixable up here, so re-asking would spam one
                       row/sec and the law only needs to remember it. NothingSeparated
                       already stepped the counter; NoHull means nothing left to fly. */
                    if(oc == StageOutcome::CrewRefused) { simWorld().ascent->pressRefused(PressRefusal::Crew); }
                    else if(oc == StageOutcome::RootRefused) { simWorld().ascent->pressRefused(PressRefusal::Root); }
                }
                /* The verdict hands the clock back with the hull: a mission only exists
                   to fly the burn, and leaving warp where it left the player coasting
                   through an orbit they no longer fly. Always 1x, not just out of rails
                   warp as the other hand-backs do (#612). */
                if(was_flying && !simWorld().ascent->active() && simWorld().time_accel > 1) {
                    simWorld().time_accel = 1;
                    simToast(g.sink, g.view, g.logClockMs() * 0.001,
                             "Ascent %s: warp 1x", simWorld().ascent->phaseName());
                }
            }

            // RCS translation (ship-relative); applyRcsForce resolves the
            // direction.
            if (slotActive.held(Slot::RcsForward)) { simWorld().ship->Command(ShipCmd(RcsNose,  +1.0f), game_running); }
            if (slotActive.held(Slot::RcsBack))    { simWorld().ship->Command(ShipCmd(RcsNose,  -1.0f), game_running); }
            if (slotActive.held(Slot::RcsUp))      { simWorld().ship->Command(ShipCmd(RcsUp,    +1.0f), game_running); }
            if (slotActive.held(Slot::RcsDown))    { simWorld().ship->Command(ShipCmd(RcsUp,    -1.0f), game_running); }
            if (slotActive.held(Slot::RcsLeft))    { simWorld().ship->Command(ShipCmd(RcsRight, -1.0f), game_running); }
            if (slotActive.held(Slot::RcsRight))   { simWorld().ship->Command(ShipCmd(RcsRight, +1.0f), game_running); }
            }
            }
        }

        // Advance the analytic clock by exactly what this tick integrates --
        // the frame tree and the ship integration must share the clock.
        simWorld().time += simWorld().tickSim();
        simWorld().logic_ticks++;   // one logic tick ran (its substeps are not counted)
        /* How much sim this run actually simulated, summed per tick so a load
           that rewinds simWorld().time cannot corrupt it (--sim-steps exit report). */
        simWorld().sim_seconds_ran += simWorld().tickSim();

        // Driven buildings ride the clock even PAUSED (pose is pure f(time)). Rails
        // warp skips the substep loop too. While PHYSICS runs the substep loop owns
        // the pose -- driving here too would jump the deck a step and snap it back.
        if(simWorld().time_accel == 0 || simWorld().time_accel >= kRailsWarp) {
            simWorld().driveBuildingPoses();
        }
        // Runs paused too, so a ship spawned beside a driven building has its
        // collider right away (see World::gateBuildingColliders).
        simWorld().gateBuildingColliders(g.args.prox_fly_on, g.args.prox_fly_off);
        /* A stopped world still HAS a power balance, so record it with a zero-length
           tick: netWh is 0, so it pays and charges nothing. #659 moved the Systems Net
           row and --power-log's net= onto the rate powerTick strikes its balance on, so
           a hull that hasn't ticked this process (a load, a fresh spawn) would otherwise
           print a record of a tick that never happened next to live term rows. The EC
           gate and brown-out latch this refreshes are DURATIONS, not the caller's step,
           so a paused call reaches the first unpaused substep's verdict a frame early. */
        if(simWorld().time_accel == 0 && simWorld().ship) {
            /* Sync every hull's star, but bill only the active one. Vehicle::Draw()
               reads sunlit() for every hull on screen, and a load opens paused, so a
               hull that never synced would paint full sun on the night side (#1050).
               powerTick stays ship-only: it carries the brown-out latch, and a
               stopped world bills the hull nobody is reading about. */
            for(auto *s : vehicles) { s->syncInsolation(g.sun); }
            simWorld().ship->powerTick(0.0);
        }
        if(simWorld().time_accel != 0) {
            /* No re-snapshot here: updateDocking() retires the absorbed ship at the end
               of a step, but retiring takes it out of the live list first, so the next
               step's walk simply stops seeing it. The free waits for the frame's sweep. */

            /* SOI owner before this tick's frame bookkeeping (handoff drops
               warp to 1x). The handoff print reads it unguarded, so pin what it
               assumes: a live ship is always placed (see Vehicle::setSoi). */
            assert(simWorld().ship == nullptr || simWorld().ship->m_parent != nullptr);
            TerrainBody *soiOwner = simWorld().ship ? simWorld().ship->m_parent : nullptr;

            // Proximity wakes BEFORE UpdateOrbitRails so a woken ship is re-expressed
            // against last tick's frame transforms. Cull rides the same pass: a hull
            // it retires is out of the list before anything else walks it this tick.
            simWorld().updateProximity(g.inputs, g.sink, g.view);
            simWorld().cullFarDebris(g.inputs, g.sink, g.view);

            g.sun->frame->UpdateOrbitRails(simWorld().time);

            if(simWorld().time_accel >= kRailsWarp) {
                /* Rails warp: analytic coast (or frozen on the ground);
                   Bullet is not stepped. */
                const double step = simWorld().tickSim();   // dt*time_accel here: rails keeps the hop
                RailEnd end = RailEndNone;
                Vehicle *ended = nullptr;
                for(auto *s : vehicles) {
                    /* This branch steps CONICS only: railAdvance() answers RailEndNone
                       for an off-rails hull, so it gets no gravity/forces/integration
                       here -- it stands still while simWorld().time runs on (hence the assert).
                       Every leaveRails() caller bounds the warp as it leaves; updateProximity()
                       clamps its cap below kRailsWarp, the one caller that takes hulls off
                       the rails without the player asking. */
                    assert(s->onRails
                           && "off-rails hull at rails warp: it will not integrate");
                    /* BEFORE the advance: railsTick() bills the hop inside itself, and
                       that bill's own comment says its verdict is the state at the
                       hop's START (the pose writeRailPose() left last tick). A hop that
                       crosses the terminator is billed at one rate for its whole length
                       -- the coarseness the EC hop bill already carries (#1050). */
                    s->syncInsolation(g.sun);
                    const RailEnd e = s->railsTick(simWorld().time, step);
                    if(e != RailEndNone && ended == nullptr) { end = e; ended = s; }
                }
                // A rail SoI hop can move the active ship's frame too.
                simWorld().syncWorldFrame();
                if(ended != nullptr) {
                    /* Air and ground are not a conic: hand the ship back to
                       physics and stop the clock so the player flies the rest. */
                    simWorld().time_accel = 1;
                    const char *why = (end == RailEndGround) ? "hit the ground"
                                                             : "entered the atmosphere";
                    g.sink.printf("Rails warp: '%s' %s, warp -> 1\n",
                           ended->displayName().c_str(), why);
                    simToast(g.sink, g.view, g.logClockMs() * 0.001,
                             "Rails: '%s' %s, warp 1x", ended->displayName().c_str(), why);
                }
            } else {

            for(auto *s : vehicles) {
                /* One star sample per hull per tick (shadow + flux + what the panels
                   deliver), read by every substep's powerTick() and by the renderer
                   (#1050). Before railsTick() for the same hop-start reason as the warp
                   branch above. */
                s->syncInsolation(g.sun);
                if(s->onRails) { s->railsTick(simWorld().time, simWorld().tickSim()); }
                else { s->switchFrames(simWorld().time); }
                // Keep the compound COM tracking the mass distribution.
                // Not on the rails-warp path: nothing burns there.
                s->refreshCompound();
            }
            // The Bullet world's static content rides the active ship's frame;
            // re-express it before the substeps if that frame just changed.
            simWorld().syncWorldFrame();

            // Before the substeps: a hull that arrives on a surface should have
            // ground in the same tick it arrives, not when the worker gets there.
            seedGroundUnderHulls(g);

            // Integrate the step in substeps, re-applying gravity + thrust + rotation
            // before EACH: Bullet clears forces at each step, and velocity-dependent
            // terms must not freeze at the step start. Off rails the step is one dt at
            // EVERY warp rung (warp buys ticks), so the count no longer grows with warp.
            const double step = simWorld().tickSim();
            const int n = substepCount(step, g.inputs.log.max_sub_step);
            const double h = step / n;
            for (int i = 0; i < n; i++) {
                // Driven buildings advance POSE on the substep clock; a LIVE deck's
                // collider does not move (static at its bubble origin, #850). The
                // last substep lands exactly on simWorld().time -- no boundary jump.
                const double tSub = simWorld().time - step + (i + 1) * h;
                for(TerrainBody *b : g.sys.bodies) {
                    for(StaticBuilding *p : b->pads) {
                        if(p->driven()) { p->tickPose(tSub); }
                    }
                }
                // every NON-RAILED ship feels gravity + drag + control each
                // substep; railed ships' conics already advanced in railsTick
                // (and so feel no drag -- the known rails gap).
                for(auto *s : vehicles) {
                    if(s->onRails) { continue; }
                    // The F4 force overlay: one substep's worth, opened
                    // here -- the single boundary owner for every applier
                    // below, whichever order they run in.
                    s->beginForceRecordSubstep();
                    s->processGravity();
                    /* Power before control forces so the gate is current. This is not
                       the only door: railed hulls bill their EC per warp hop inside
                       railsTick (#647). That bill is skipped for a hop that reaches the
                       air, so the hull arriving here is billed exactly once -- here. */
                    s->powerTick(h);
                    /* #426: control BEFORE aero, so the deflection the actuator solve
                       asked each surface for is the deflection the air feels in the SAME
                       substep (nothing above integrates pos/vel, so aero loses no
                       freshness going second). The other order delays every plate a whole
                       substep -- actuator lag inside a deadbeat attitude law, where it rings. */
                    s->applyControlForces(h);
                    s->applyAeroForce(h, g.sun);
                    // Gear ground reaction (a no-op without wheels). Same fresh
                    // pose/velocity as aero; physics_tick below integrates it.
                    /* tSub, not simWorld().time: the four substeps of a frame are different
                       instants of the ground law (#1260), and stamping them all with
                       the frame's clock would print four identical rows a millisecond
                       apart, which is the one thing the flag exists to separate. */
                    s->applyGroundForces(h, g.inputs.log.ground_log ? tSub : -1.0);
                    if(!g.inputs.log.no_ground_hold) { s->holdPendingGround(h); }
                    // Buoyancy + water drag; a no-op off a Mesh-mode sea.
                    s->applyWaterForces(h, g.inputs.log.water_log);
                    /* #675: last, so it reads the three forces THIS substep handed the
                       integrator (thrust, gravity, air) in one breath. Charges nothing
                       Bullet has not been given; a railed hull never reaches here (the
                       same rails gap as drag). */
                    s->lossTick(h);
                }
                physics_tick(h);
                reportImpacts(g, tSub);
                if(g.inputs.log.debug_accel) {
                    for(auto *s : vehicles) {
                        if(s->onRails) { continue; }
                        const glm::dvec3 v = GetVelocity(s->hull);
                        g.sink.printf("[accel] %-28s |F|=%9.0fN  v=(%8.2f,%8.2f,%8.2f) |v|=%7.2f\n",
                               s->displayName().c_str(), glm::length(s->lastThrustForce),
                               v.x, v.y, v.z, glm::length(v));
                    }
                }
            }

            // Docking: once per tick, after the substeps.
            simWorld().updateDocking(g.inputs, g.sink, g.view);
            // #1559 too: an excursion lasts seconds, so the substep rate buys nothing
            // here and costs a frame conversion per hull per substep (docs/terrain.md).
            reportMissingGround(g, simWorld().time);
            reportGroundHold(g, simWorld().time);

            } // end physics-warp branch (simWorld().time_accel < kRailsWarp)

            // SOI handoff: drop warp to 1x so the encounter is playable.
            // A pause (0) is the player's call and stays put.
            if(simWorld().ship && soiOwner != simWorld().ship->m_parent && simWorld().time_accel > 1) {
                g.sink.printf("SOI switch: '%s' now around %s (was %s), warp -> 1\n",
                       simWorld().ship->displayName().c_str(), simWorld().ship->m_parent->name.c_str(),
                       soiOwner->name.c_str());
                simWorld().time_accel = 1;
                simToast(g.sink, g.view, g.logClockMs() * 0.001,
                         "SOI: now around %s, warp 1x",
                         simWorld().ship->m_parent->name.c_str());
            }
        }

        // --dbg-log: each driven building's pose (in its poseFrame: inertial for
        // orbital, rotating for air). AFTER the substeps (the pose is exactly at
        // simWorld().time); outside the pause gate so a paused spawn is observable too.
        if(g.inputs.log.dbg_log
           && simWorld().logDue(kGateBldg, g.logClockMs(), simWorld().orbit_log_interval_ms)) {
            for(TerrainBody *b : g.sys.bodies) {
                for(StaticBuilding *p : b->pads) {
                    if(!p->driven()) { continue; }
                    g.sink.printf("[bldg] t=%.1fs id=%s pos=[%.1f %.1f %.1f] r=%.1f m "
                           "live=%d\n",
                           simWorld().time, p->id.c_str(), p->posePos.x, p->posePos.y,
                           p->posePos.z, glm::length(p->posePos), p->live ? 1 : 0);
                }
            }
            fflush(stdout);
        }

        /* Periodic state logs. Wall-clock gated like --orbit-log below, and
           deliberately OUTSIDE the time_accel gate: a SIM-clock gate prints nothing
           while paused, goes quiet once New Game rewinds simWorld().time under a process-wide
           stamp, and fires every tick at high warp (#374). --sim-steps flips that for
           a scripted run, where a wall-gated row would sample different substeps. */

        /* --spin-log (or --radial-test): spin diagnostics. */
        if(simWorld().ship && (g.inputs.log.spin_log_enabled || g.inputs.log.radial_test_active)) {
            if(simWorld().logDue(kGateSpin, g.logClockMs(), kStateLogMs)) {
                spin_log(simWorld().ship, simWorld().time);
            }
        }

        /* --mass-log: every vehicle on the SAME tick, so a split's mass can
           be added up -- the survivor of a decoupler is a different Vehicle
           from the ship, and a per-ship sample taken on different ticks is not
           one snapshot of the fleet (#367). */
        if(g.inputs.log.mass_log) {
            if(simWorld().logDue(kGateMass, g.logClockMs(), kStateLogMs)) {
                for(auto *s : vehicles) { mass_log(s, simWorld().time); }
            }
        }

        /* --fleet-log: every vehicle's pose on ONE tick, in the focus body's INERTIAL
           node, and each one's offset from the ACTIVE hull. --orbit-log prints only the
           hull under control, so a switch that re-expresses a NEIGHBOUR leaves no trace
           elsewhere -- the offset column is the one the player watches, because the
           camera rides the active hull.
           node= names the frame every pos/vel sits in, and it follows the FOCUS body: a
           run that hands the ship to another SoI mid-case changes it, and rows on either
           side of that are not differencable. t goes out to microseconds because the
           CHECK reading this column divides a position delta by a time delta, and at
           %.3f the rounding on t alone is worth ~1000 m^2 of residual at 2 km/s.
           Nothing here compares Bullet to the frame model: a hull's COM IS its Bullet
           transform, so any such column would print 0.0000 forever. */
        if(simWorld().ship && g.inputs.log.fleet_log && simWorld().ship->m_parent != nullptr) {
            if(simWorld().logDue(kGateFleet, g.logClockMs(), simWorld().orbit_log_interval_ms)) {
                Frame *node = simWorld().ship->m_parent->frame;
                glm::dvec3 ap(0.0), av(0.0);
                simWorld().ship->comStateIn(node, ap, av);
                for(auto *s : vehicles) {
                    glm::dvec3 p, v;
                    s->comStateIn(node, p, v);
                    const glm::dvec3 rel = p - ap;
                    g.sink.printf("[fleet] t=%.6fs ship=\"%s\" active=%d rails=%d "
                           "frame=\"%s\" node=\"%s\" pos=[%.3f %.3f %.3f] "
                           "vel=[%.3f %.3f %.3f] "
                           "rel=[%.3f %.3f %.3f] d=%.3f m\n",
                           simWorld().time, s->displayName().c_str(),
                           (s == simWorld().ship) ? 1 : 0, s->onRails ? 1 : 0,
                           s->frame->name.c_str(), node->name.c_str(),
                           p.x, p.y, p.z, v.x, v.y, v.z,
                           rel.x, rel.y, rel.z, glm::length(rel));
                }
                fflush(stdout);
            }
        }

        /* --fuel-log: fuel mass + links + the fleet consumables hash (#1685 M2b:
           two scripted runs of one segment land on the same uint64_t). */
        if(simWorld().ship && g.inputs.log.fuel_log) {
            if(simWorld().logDue(kGateFuel, g.logClockMs(), kStateLogMs)) {
                simWorld().ship->fuel_log(simWorld().time);
                g.sink.printf("[fuelhash] t=%.3fs fleet=%016llx\n", simWorld().time,
                              (unsigned long long)fleetConsumablesHash(simWorld().vehicles));
                fflush(stdout);
            }
        }

        /* --drain-log: fuel drain rates. The sampler runs on every stepping tick and
           accumulates, so the rate describes SIM time and every sim second is counted
           once (#376); dt= in the row says how much sim it covers. A paused ship
           prints nothing. */
        if(simWorld().ship && g.inputs.log.drain_log) {
            if(simWorld().time_accel != 0) { simWorld().ship->drainSample(simWorld().tickSim()); }
            if(simWorld().logDue(kGateDrain, g.logClockMs(), kStateLogMs)) {
                simWorld().ship->drain_log(simWorld().time);
            }
        }

        /* --power-log: power balance. */
        if(simWorld().ship && g.inputs.log.power_log) {
            if(simWorld().logDue(kGatePower, g.logClockMs(), kStateLogMs)) {
                simWorld().ship->power_log(simWorld().time);
            }
        }

        /* --prop-log: one row per disc -- the shaft's bill and the painter's angle. */
        if(simWorld().ship && g.inputs.log.prop_log) {
            if(simWorld().logDue(kGateProp, g.logClockMs(), kStateLogMs)) {
                simWorld().ship->prop_log(simWorld().time);
            }
        }

        /* --steering-log: the attitude bill. Same 0.5s state gate as --power-log
           because it answers the same kind of question ("can it, and what is it
           paying?") about the same wall-clock cadence, and the row re-derives the
           row set rather than riding on the sim's -- so it must not run per substep. */
        if(simWorld().ship && g.inputs.log.steer_log) {
            if(simWorld().logDue(kGateSteer, g.logClockMs(), kStateLogMs)) {
                simWorld().ship->steering_log(simWorld().time);
            }
        }

        /* --slew-log: autopilot state. 10Hz, not 2Hz: a slew is a turn being
           steered, and at 2Hz the error curve is undersampled. */
        if(simWorld().ship && g.inputs.log.slew_log_enabled) {
            if(simWorld().logDue(kGateSlew, g.logClockMs(), kSlewLogMs)) {
                simWorld().ship->slew_log(simWorld().time);
            }
        }

        /* --ascent-log: the law's own state, so a case can CHECK the phase and the
           cutoff against the same rows that drove the flight, and a failed run says
           why in one line instead of being inferred from the orbit rows. */
        if(simWorld().ship && simWorld().ascent && simWorld().ship == simWorld().ascent_ship && simWorld().ship->m_parent && g.inputs.log.ascent_log) {
            const Uint32 now_ms = g.logClockMs();
            if(simWorld().logDue(kGateAscent, now_ms, simWorld().orbit_log_interval_ms)) {
                const AscentLaw &law = *simWorld().ascent;
                const OrbitElements &o = law.elements();
                const bool conic = law.conicOk();
                /* A dash, not a number: a railed hull or mu-less body never got a conic,
                   and elements() still holds the previous tick's -- or a default one --
                   so it would print periapsis as a confident number the law never
                   measured. '-' carries no unit, so e2e's ASCENT_RE tells the two apart;
                   a nan would match neither arm and drop the row (#408). */
                auto optNum = [](char *buf, size_t n, const char *unit, double v,
                                 bool ok) {
                    if(ok) { std::snprintf(buf, n, "%.6g%s", v, unit); }
                    else { std::snprintf(buf, n, "-"); }
                };
                const double sea_r = simWorld().ship->m_parent->seaLevelRadius();
                char peri_txt[32], apo_txt[32], inc_txt[32], node_txt[32];
                optNum(peri_txt, sizeof peri_txt, " m", periapsisAsl(o, sea_r), conic);
                /* apoapsisAsl() asserts a closed conic, so the dash lives here rather
                   than in an `ok` argument -- the value must never be computed. */
                if(conic && o.traj == TrajectoryClass::Elliptic) {
                    optNum(apo_txt, sizeof apo_txt, " m", apoapsisAsl(o, sea_r), true);
                } else {
                    std::snprintf(apo_txt, sizeof apo_txt, "-");
                }
                /* Inclination against the body's equator, from the pole (omega() is zero
                   for a non-spinning body). "Is there a plane" is orbit.h's conicNormalOk,
                   the same test the autopilot's normal pair and drawn marker use: a
                   near-radial h is not near zero but r|v|sin(gamma), noise (#900). */
                double inc_spin = 0.0;
                const bool plane_ok = conic && conicNormalOk(o.ang_momentum, o.distance);
                if(plane_ok) {
                    Frame *inertial = simWorld().ship->frame->getNonRotFrame();
                    if(inertial == nullptr) { inertial = simWorld().ship->frame; }
                    const double c = glm::dot(o.h_hat, simWorld().ship->frame->spinAxisRelTo(inertial));
                    inc_spin = glm::degrees(acosUnit(c));
                }
                optNum(inc_txt, sizeof inc_txt, " deg", inc_spin, plane_ok);
                optNum(node_txt, sizeof node_txt, " m", law.node_r(),
                       law.node_r() > 0.0);
                /* The flight-path angle of the conic the law is steering (#675) --
                   the same helper ShipView publishes, so the row and the UI cannot
                   disagree about what gamma means. Dashed like the other apsides on
                   a state with no velocity to have an angle through. */
                const double gamma = flightPathAngle(o);
                char gamma_txt[32];
                optNum(gamma_txt, sizeof gamma_txt, " deg",
                       std::isfinite(gamma) ? glm::degrees(gamma) : 0.0,
                       std::isfinite(gamma));
                /* The two numbers the law's lift-off gate compares, printed so a
                   refusal like "this stage cannot lift off" can be checked against
                   the hull instead of taken on trust. accel is availableAccel() --
                   rated full throttle, current mass, atmosphere and all -- and g is
                   the body's pull at the hull's own radius. */
                const double amax = simWorld().ship->availableAccel();
                const double r_hull = glm::length(
                    simWorld().ship->posInBodyRot(simWorld().ship->get_center_of_mass()));
                const double g_pull = (r_hull > 1.0)
                    ? simWorld().ship->m_parent->mu / (r_hull * r_hull) : 0.0;
                /* #675: what the flight is made of, so a case can pin a loss total
                   against the rows that drove it. Appended AFTER why= (e2e's ASCENT_RE
                   is positional: a middle column matches nothing, an empty match makes
                   every all(...) CHECK vacuously true). v_orb is the conic's speed (the
                   law's, not the ground's); q is dynamic pressure against AIR. */
                const AscentLosses &loss = simWorld().ship->ascentLosses();
                g.sink.printf("[ascent] t=%.1fs phase=%s lever=%.2f pitch=%.1f deg "
                       "peri_asl=%s apo_asl=%s inc_eq=%s node_r=%s "
                       "accel=%.2f m/s2 g=%.2f m/s2 why=\"%s\""
                       " alt_asl=%.1f m v_orb=%.2f m/s q=%.1f Pa gamma=%s"
                       " dv=%.1f m/s grav=%.1f m/s drag=%.1f m/s steer=%.1f m/s"
                       " burns=%d\n",
                       simWorld().time, law.phaseName(), simWorld().ship->throttle(), law.pitch_deg(),
                       peri_txt, apo_txt, inc_txt, node_txt, amax, g_pull, law.why(),
                       r_hull - sea_r, o.speed, simWorld().ship->lastDynPressure, gamma_txt,
                       loss.dv, loss.grav, loss.drag, loss.steer, loss.burns);
            }
        }
        // --orbit-log: orbital elements in the body's inertial frame.
        if(simWorld().ship && g.inputs.log.orbit_log) {
            const Uint32 now_ms = g.logClockMs();
            if(simWorld().logDue(kGateOrbit, now_ms, simWorld().orbit_log_interval_ms)) {
                const double mu = simWorld().ship->m_parent->mu;
                glm::dvec3 o_pos, o_vel;
                /* One spelling of the lift to the body's inertial node, valid
                   from the rot frame and from a building bubble alike (#850). */
                simWorld().ship->comStateIn(simWorld().ship->m_parent->frame, o_pos, o_vel);
                OrbitElements o = computeOrbitElements(o_pos, o_vel, mu);
                /* Measured in the plane the orbit map shows (#171); lan/lpe trail the
                   line so ORBIT_RE keeps matching. The target normal comes from ShipView,
                   NOT the planner: this tick runs before the render pass rebuilds
                   xferTargets, so the planner would pair the previous frame's target with
                   the current focus and dereference freed vessel pointers. */
                const RefPlane ref = uiRefPlane(simWorld().ship->m_parent->frame,
                                                o.h_hat, g.view.hud.view.target_h_hat,
                                                g.view.map.plane);
                const PlaneAngles pa = orbitPlaneAngles(o, ref);
                char lan_s[32], lpe_s[32];
                // LAN needs a node AND a zero longitude to measure it from: the
                // Target-orbit slot has the node line but no chosen longitude.
                if(pa.node_ok && pa.lon_ok) { snprintf(lan_s, sizeof lan_s, "%.4f deg", glm::degrees(pa.lan)); }
                else { snprintf(lan_s, sizeof lan_s, "-"); }
                if(pa.lpe_ok) { snprintf(lpe_s, sizeof lpe_s, "%.4f deg", glm::degrees(pa.lpe)); }
                else { snprintf(lpe_s, sizeof lpe_s, "-"); }
                /* peri_r/apo_r are RADII from the body centre, peri_asl/apo_asl metres
                   above mean sea level (#404) -- printing only one let a suborbital
                   periapsis read as a bound orbit. An OPEN conic's apoapsis keys are
                   absent, not a sentinel: a gate like `apo_asl < target` must fail loudly. */
                const double sea_r = simWorld().ship->m_parent->seaLevelRadius();
                char apo_s[64];
                if(o.traj == TrajectoryClass::Elliptic) {
                    const int n = snprintf(apo_s, sizeof apo_s,
                                           "apo_r=%.6g m apo_asl=%.6g m",
                                           o.apoapsis_r, apoapsisAsl(o, sea_r));
                    // A truncated row parses as nothing at all, so a silently
                    // short buffer loses samples instead of failing loudly.
                    assert(n > 0 && n < (int)sizeof apo_s);
                } else {
                    apo_s[0] = '\0';
                }
                g.sink.printf("[orbitlog] t=%.1fs frame=\"%s\" r=%.6g m v=%.6g m/s "
                       "sma=%.6g m ecc=%.6g peri_r=%.6g m peri_asl=%.6g m %s "
                       "inc=%.4f deg T=%.6g s ttAp=%.6g s ttPe=%.6g s "
                       "|h|=%.6f m2/s E=%.6f J/kg plane=%s lan=%s lpe=%s\n",
                       simWorld().time, simWorld().ship->frame->name.c_str(), o.distance, o.speed,
                       o.semi_major, o.ecc, o.periapsis_r, periapsisAsl(o, sea_r),
                       apo_s,
                       glm::degrees(pa.inc), o.period,
                       o.time_to_apo, o.time_to_peri,
                       o.ang_momentum, o.energy,
                       refPlaneName(ref.mode), lan_s, lpe_s);
                fflush(stdout);
            }
        }

        /* --dv-log: the delta-v budget. Its own gate slot but reuses the --orbit-log
           interval, so a CHECK can compare the two logs' first/last rows without
           resampling (their t= still differ: independent gates fire on different ticks). */
        if(simWorld().ship && g.inputs.log.dv_log) {
            const Uint32 now_ms = g.logClockMs();
            if(simWorld().logDue(kGateDv, now_ms, simWorld().orbit_log_interval_ms)) {
                simWorld().ship->dv_log(simWorld().time);
            }
        }

        // --dbg-log: ship pos/alt/vel in its own frame
        if(simWorld().ship && g.inputs.log.dbg_log) {
            const Uint32 now_ms = g.logClockMs();
            if(simWorld().logDue(kGateDbg, now_ms, simWorld().orbit_log_interval_ms)) {
                glm::dvec3 p = simWorld().ship->get_center_of_mass();
                glm::dvec3 v = simWorld().ship->GetVel();
                /* pos/vel stay frame-local (honest about the ship's frame);
                   alt is body-AGL from the rot-frame position, so it reads the
                   same whether the hull rides the rot frame or a building
                   bubble (#850). */
                const glm::dvec3 p_rot = simWorld().ship->posInBodyRot(p);
                double r = glm::length(p_rot);
                double alt = r - simWorld().ship->m_parent->GetTerrainHeight(glm::normalize(p_rot));
                g.sink.printf("[dbg] t=%.1fs pos=[%.1f %.1f %.1f] alt=%.1f m "
                       "vel=[%.2f %.2f %.2f] |v|=%.2f m/s\n",
                       simWorld().time, p.x, p.y, p.z, alt, v.x, v.y, v.z,
                       glm::length(v));
                fflush(stdout);
            }
        }

        /* --drag-log: the active ship's aero (last substep). alt_asl= is above the
           sea-level DATUM (reads NEGATIVE where rho peaks), named like [surfinfo]'s
           alt_asl -- that pair, not this line, says where the hull is. rho>0 with |F| 0
           means nothing to bill (density floor, or a hull at rest in its own air: A=
           reads 0, Cd still prints the shape -- not broken geometry). |L| is every
           lifting surface PLUS every deflected control surface (a tab pays induced drag
           like any lift); |L| > |F| is a TELL, not a law -- every surface stands in its
           OWN flow, so on a hard-pitching hull "lift" leaks along it and "drag" across.
           WHAT DASHES AND WHY: the rule is where a number comes from, not whether the
           pass felt confident. DIRECTION-derived fields (a jitter flow invents them)
           dash behind lastDragAlphaValid -- AoA, Beta, CpL, CLa, SM, Profile, FormCp,
           Ld (also on its own denominator), Induced= (q-normalised CdA: a parked hull's
           tiny q cancels, leaving wing area charged against 0.00 N). FORCES/BODY-derived
           fields cannot be jitter-filled: Cd=, A=, Chute= (a deployed canopy's EFFECTIVE
           area, capped -- a rig fact dashing would hide), the air fields; Mach= is a
           MAGNITUDE, so unusable flow puts 0.000. */
        /* #687: the star's light as an instrument -- the first number that varies with
           WHERE and WHEN a hull is. One row per interval: distance; flux on a surface
           NORMAL to the beam; the star's elevation over this hull's local horizon
           (negative = night); flux on a horizontal plate; then the world's three claims
           (authored albedo, authored surface temp, implied black-body temp -- the bb_T vs
           ground_T gap is what an atmosphere does). The last three DASH on "nobody
           authored this", not zero. NO EXTINCTION/ECLIPSE: flux is top-of-atmosphere. */
        if(simWorld().ship && g.inputs.log.solar_log) {
            const Uint32 now_ms = g.logClockMs();
            if(simWorld().logDue(kGateSolar, now_ms, simWorld().orbit_log_interval_ms)) {
                const glm::dvec3 p = simWorld().ship->GetRootPos();
                const double lum = (g.sun && g.sun->frame)
                                 ? g.sun->star_luminosity : 0.0;
                const glm::dvec3 star = (g.sun && g.sun->frame)
                                      ? g.sun->frame->root_pos : glm::dvec3(0.0);
                const SunSample ss = sunSample(lum, star, p);
                /* Local vertical from the hull's SoI body. A hull at a body's exact centre
                   (a fixture, never a flight) has no horizon, so elev/flat dash rather than
                   read asin(0)='overhead'. Both vectors stay in root axes (the dot is
                   frame-invariant); a sample of a PLACE goes through starFromBody() (#724). */
                StarFromBody sv;
                sv.to_sun = ss.to_sun;
                sv.valid = ss.valid;
                const glm::dvec3 up = (simWorld().ship->m_parent && simWorld().ship->m_parent->frame)
                                    ? p - simWorld().ship->m_parent->frame->root_pos
                                    : glm::dvec3(0.0);
                const SkyAtZenith sky = skyAtZenith(sv, up);
                const bool have_horizon = sky.valid;
                char flux_s[32], elev_s[32], flat_s[32], dist_s[32];
                if(ss.valid) {
                    snprintf(dist_s, sizeof dist_s, "%.6g", ss.dist_m);
                    snprintf(flux_s, sizeof flux_s, "%.6g", ss.flux);
                } else {
                    snprintf(dist_s, sizeof dist_s, "-");
                    snprintf(flux_s, sizeof flux_s, "-");
                }
                if(have_horizon) {
                    snprintf(elev_s, sizeof elev_s, "%.2f",
                             glm::degrees(sky.elev_rad));
                    snprintf(flat_s, sizeof flat_s, "%.6g",
                             ss.flux * sky.cos_inc);
                } else {
                    snprintf(elev_s, sizeof elev_s, "-");
                    snprintf(flat_s, sizeof flat_s, "-");
                }
                /* The world's claims, read off the SoI body underneath. A hull in the star's
                   own SoI has no ground under it (its authored temperature is a photosphere,
                   not a surface a radiometer sits on), so those columns DASH -- as over an
                   unsourced moon. */
                const TerrainBody *over = simWorld().ship->m_parent;
                /* #738, two tiers: a banded giant's authored figure is not a GROUND (no surface
                   to stand on), so its GROUND columns dash here rather than rename per row (a
                   self-renaming column breaks every parser). Its light columns stay -- a Bond
                   albedo and an airless mean are as meaningful for a giant as for a rock. */
                const bool world_here = over && !over->isStar();
                const bool ground_here = world_here && !over->surface.bands;
                /* The no-ground branch takes the SENTINEL, not 0.0 (#726): the readout has two
                   absences to draw, but the STATE must not merge "no body under me", "nobody
                   sourced this" and "this body absorbs everything" into one value. The guard
                   also keeps the sentinel out of blackbodyTemperature, which asserts albedo>=0. */
                const double alb = world_here ? over->surface.bond_albedo
                                              : kAlbedoUnauthored;
                const double groundT = ground_here ? over->surface.temperature
                                                : kThermalUnauthored;
                char alb_s[24], gt_s[24], bb_s[24], surf_s[24], swing_s[24], lag_s[24];
                /* bb_T needs BOTH the albedo and a live star sample: printing 0.00 K
                   for "no sun in range" is exactly the 0-pretending-to-be-a-reading
                   this block refuses elsewhere. */
                const double bb_here = derivedBlackbody_K(ss.flux, alb);
                if(bb_here > 0.0) {
                    snprintf(alb_s, sizeof alb_s, "%.3f", alb);
                    snprintf(bb_s, sizeof bb_s, "%.2f", bb_here);
                } else {
                    snprintf(alb_s, sizeof alb_s, "-");
                    snprintf(bb_s, sizeof bb_s, "-");
                }
                if(thermalAuthored(groundT)) {
                    snprintf(gt_s, sizeof gt_s, "%.2f", groundT);
                } else {
                    snprintf(gt_s, sizeof gt_s, "-");
                }
                /* underfoot_T: the GROUND under this hull as this star lights it at this instant
                   (#724 rung C; UNDERFOOT because it is this hull's place and instant, unlike
                   ground_T's one authored reading) -- the body's ANCHOR (stated ground temp,
                   else the air's datum, else the derived black-body, groundtemp.h) swung by the
                   cosine this row prints. Both columns dash unless the world has a PRICED knob
                   (no default swing: a fallback would print a hot ground at midnight). Venus's
                   1.000 is a STATED no-range; an em-dash means the source said nothing (#726).
                   The air still answers from its own profile: this is the ground, not the flight. */
                const double anchor = ground_here
                    ? groundAnchor_K(groundT, airDatum_K(over->surface.atmosphere), bb_here)
                    : 0.0;
                /* #801: underfoot_src names WHICH rung answered, the way the Surface Map names it
                   (surfmap.h). For most of a generated system underfoot_T is the rung-3 black-body
                   (sun + albedo, our arithmetic) beside a ground_T that is the source's own reading;
                   without the rung the two read as the same kind of fact. The file's provenance
                   string wins when it carries one, so this is groundAnchorSource, not the rung alone. */
                const GroundAnchorRung anchor_rung = ground_here
                    ? groundAnchorRung(groundT, airDatum_K(over->surface.atmosphere), bb_here)
                    : kAnchorNone;
                const bool underfoot_here
                    = anchor > 0.0 && sky.valid
                      && evenShareAuthored(over->surface.even_share);
                char src_s[128];
                if(!underfoot_here) {
                    // Dashes with the number it describes: naming the rung of a ground this row
                    // refuses to price would advertise an anchor over a '-'. NOT the same gate as
                    // the swing=/lag= below (those ask only for a ground and an authored knob).
                    // What must never print is a source for no number.
                    snprintf(src_s, sizeof src_s, "-");
                } else {
                    assert(anchor_rung != kAnchorNone);   // underfoot_here needs anchor > 0
                    const std::string src
                        = groundAnchorSource(anchor_rung, over->surface.temperature_src);
                    const int want = snprintf(src_s, sizeof src_s, "\"%s\"", src.c_str());
                    assert(want > 0 && want < (int)sizeof src_s);
                }
                if(underfoot_here) {
                    /* #793: this ground stands at a height, and the body's profile says what that
                       costs. The height is the GROUND's elevation under the hull (sampled as HUD
                       AGL and the aero pass do), NOT the hull's altitude -- cooling by the lapse to
                       the hull would print the air's temp and call it underfoot. Not lastDragAlt
                       either (0 for a rails hull; this recomputes for one -- a 0 read as a measurement
                       is what #687 forbids). The DIRECTION is the body's ROTATING frame: a rails
                       hull's coords are its inertial node's, and the terrain has spun underneath. */
                    const glm::dvec3 here = simWorld().ship->posInBodyRot(simWorld().ship->comPos());
                    const double underfoot_elev
                        = (double)over->GetTerrainHeight(glm::normalize(here))
                          - over->seaLevelRadius();
                    /* #829: this column and the surface map are the same ground, so they answer with
                       the same light (a world with an authored phase lag paints a hot spot hours east
                       of noon; asking for this instant's cosine would split the two). The lag is a
                       function of LONGITUDE, so the pair goes into the body's spinning axes via
                       starFromBody (ROOT positions in, rotating axes out); the star comes from the
                       body's centre, putting log/map/air on one subsolar point. No tau => cos_inc. */
                    const bool lag = lagTauActive(over->surface.lag_tau);
                    const double forcing = lag
                        ? groundForcingLagged(
                              over->surface.lag_tau, glm::normalize(here),
                              starFromBody(over->frame->root_pos, star,
                                           over->rot_frame->root_orient).to_sun)
                        : sky.cos_inc;
                    snprintf(surf_s, sizeof surf_s, "%.2f",
                             groundTemperatureAt(anchor, over->surface.even_share,
                                                 forcing,
                                                 over->surface.relief_K(underfoot_elev)));
                } else {
                    snprintf(surf_s, sizeof surf_s, "-");
                }
                /* The two knobs of this law gate together: a lag is the RESPONSE of the day/night
                   law the share prices, so printing lag= while swing=- and underfoot_T=- would
                   advertise a knob the engine refuses (system.cpp refuses a lag with no share). */
                const bool law_here = ground_here
                                    && evenShareAuthored(over->surface.even_share);
                if(law_here) {
                    snprintf(swing_s, sizeof swing_s, "%.3f", over->surface.even_share);
                } else {
                    snprintf(swing_s, sizeof swing_s, "-");
                }
                /* #837: the third knob of the same law, beside the swing it modifies (underfoot_T is
                   a LAGGED answer whenever a tau is authored, #829). Same authored/unauthored rule as
                   the dossier: a dash means the file states nothing, a stated 0.0 prints 0.0000 (a
                   reading, not an absence). Radians, four decimals. NOT gated by onRails (this reads
                   the file, unlike the stale air MEASUREMENTS below). */
                if(law_here && lagTauAuthored(over->surface.lag_tau)) {
                    snprintf(lag_s, sizeof lag_s, "%.4f", over->surface.lag_tau);
                } else {
                    snprintf(lag_s, sizeof lag_s, "-");
                }
                /* air_T/prof_T/w/follow are MEASURED, not recomputed: the aero pass's own lastAir*
                   (the numbers its Mach divides by, vehicle.cpp). Recomputing for the log would be a
                   second authority over one fact at a later instant, and the two would drift (#687);
                   `follow` is printed, not assumed. A RAILS hull skips applyAeroForce, so its lastAir*
                   are a frozen measurement wearing a live timestamp -- rails dashes; vacuum dashes too. */
                char air_s[24], prof_s[24], w_s[24], follow_s[24];
                const bool measured = !simWorld().ship->onRails;
                if(measured && simWorld().ship->lastAirT > 0.0) {
                    snprintf(air_s, sizeof air_s, "%.2f", simWorld().ship->lastAirT);
                    snprintf(prof_s, sizeof prof_s, "%.2f", simWorld().ship->lastAirProfileT);
                    snprintf(w_s, sizeof w_s, "%.4f",
                             followWeight(simWorld().ship->lastAirP,
                                          over ? over->surface.atmosphere.sea_level_pressure
                                               : 0.0));
                } else {
                    snprintf(air_s, sizeof air_s, "-");
                    snprintf(prof_s, sizeof prof_s, "-");
                    snprintf(w_s, sizeof w_s, "-");
                }
                if(measured && over
                   && followAuthored(over->surface.atmosphere.air_follow)) {
                    snprintf(follow_s, sizeof follow_s, "%.3f",
                             over->surface.atmosphere.air_follow);
                } else {
                    snprintf(follow_s, sizeof follow_s, "-");
                }
                g.sink.printf("[solar] t=%.1fs star=\"%s\" dist=%s m flux=%s W/m2 "
                       "elev=%s deg flat=%s W/m2 body=\"%s\" albedo=%s "
                       "ground_T=%s K bb_T=%s K underfoot_T=%s K underfoot_src=%s "
                       "swing=%s "
                       "lag=%s air_T=%s K prof_T=%s K w=%s follow=%s\n",
                       simWorld().time,
                       g.sun ? g.sun->name.c_str() : "(none)",
                       dist_s, flux_s, elev_s, flat_s,
                       simWorld().ship->m_parent ? simWorld().ship->m_parent->name.c_str()
                                        : "(none)",
                       alb_s, gt_s, bb_s, surf_s, src_s, swing_s, lag_s, air_s, prof_s, w_s,
                       follow_s);            }
        }

        if(simWorld().ship && g.inputs.log.drag_log) {
            const Uint32 now_ms = g.logClockMs();
            if(simWorld().logDue(kGateDrag, now_ms, simWorld().orbit_log_interval_ms)) {
                const glm::dvec3 v = simWorld().ship->GetVel();
                char aoa_txt[24];
                if(simWorld().ship->lastDragAlphaValid) {
                    snprintf(aoa_txt, sizeof aoa_txt, "AoA=%.1f deg",
                             glm::degrees(simWorld().ship->lastDragAlpha));
                } else {
                    snprintf(aoa_txt, sizeof aoa_txt, "AoA=-");
                }
                /* #560: the induced bill dashes with the flow fields. Its CdA is q-normalised
                   (vehicle.cpp), so jitter inflates it while the force it stands for is 0.00 N.
                   Dashed rather than zeroed: 0.000 is also what a genuinely unloaded wing prints. */
                char ind_txt[48];
                if(simWorld().ship->lastDragAlphaValid) {
                    snprintf(ind_txt, sizeof ind_txt, "Induced=%.3f m2",
                             simWorld().ship->lastInducedCdA);
                } else {
                    snprintf(ind_txt, sizeof ind_txt, "Induced=-");
                }
                /* Columns are APPENDED at the end of this chain, in the order DRAG_RE reads
                   them (e2e/run.py): that regex refuses a row carrying a column it has not
                   met, so a missed mirror names itself in every case that walks `drag`. */
                g.sink.printf("[drag] t=%.1fs alt_asl=%.1f m rho=%.5g kg/m3 "
                       "|v|=%.2f m/s |F|=%.2f N |L|=%.2f N L_up=%.2f N Up=%.2f "
                       "|tau|=%.2f Nm "
                       "Cd=%.3f A=%.2f m2 %s Chute=%.2f m2 %s",
                       simWorld().time, simWorld().ship->lastDragAlt, simWorld().ship->lastDragRho,
                       glm::length(v),
                       glm::length(simWorld().ship->lastAeroForce),
                       glm::length(simWorld().ship->lastLiftForce),
                       simWorld().ship->lastLiftVert, simWorld().ship->lastUpVert,
                       glm::length(simWorld().ship->lastAeroTorque),
                       simWorld().ship->lastDragCd, simWorld().ship->lastDragArea,
                       aoa_txt,
                       simWorld().ship->lastChuteCdA,
                       ind_txt);
                /* The flow's yaw-plane angle, printed last so existing parsers keep working. A
                   silhouette is cached per DIRECTION, and a direction needs both angles: a log
                   printing only AoA cannot explain its own area (#463). Dashed on BETA's floor,
                   not AoA's: a flow off the up axis can still have no yaw to name (#787). */
                if(simWorld().ship->lastDragBetaValid) {
                    g.sink.printf(" Beta=%.1f deg", glm::degrees(simWorld().ship->lastDragBeta));
                } else {
                    g.sink.printf(" Beta=-");
                }
                /* #486: the hull's weathervane lever, signed m (+ = cp ahead of the COM).
                   Hull drag at an AoA restores the nose only with cp behind, diverges it with
                   cp ahead (#454). Dashed on the AoA test: 0.00 is also what a cp over the COM prints. */
                if(simWorld().ship->lastDragAlphaValid) {
                    g.sink.printf(" CpL=%.2f m", simWorld().ship->lastCpLever);
                } else {
                    g.sink.printf(" CpL=-");
                }
                /* #454: the LIFT half -- CLa = lift an AoA change buys (CL*A m^2/rad), SM = where
                   it lands, m BEHIND the COM (positive = an overshoot makes lift behind the COM,
                   pushing the nose down); restoring stiffness = q*CLa*SM. Read SM against CpL
                   (which half weathervanes). SM dashes when nothing had a slope (0/0; a 0.00 would
                   claim a margin AT the COM). Since #1106 body_lift parts count at their centroid.
                   The ONLY signed field here -- its sign is the payload. Dashes on the AoA/CpL test. */
                if(simWorld().ship->lastDragAlphaValid) {
                    g.sink.printf(" CLa=%.2f m2/rad", simWorld().ship->lastLiftSlope);
                    if(simWorld().ship->lastStaticValid) {
                        g.sink.printf(" SM=%+.2f m", simWorld().ship->lastStaticMargin);
                    } else {
                        g.sink.printf(" SM=-");
                    }
                } else {
                    g.sink.printf(" CLa=- SM=-");
                }
                /* #455: what lifting/steering parts pay for their SHAPE, in the CdA units of
                   Chute=/Induced= (A=/Cd= now describe the body alone). Total form drag =
                   drag_cd*Cd*A + Profile, Induced= on top once. Since #543 it moves with speed
                   (each surface's chordwise cd carries a wave bill at its own Mach). 3 decimals:
                   the bill just inside the sound barrier is smaller than two. */
                if(simWorld().ship->lastDragAlphaValid) {
                    g.sink.printf(" Profile=%.3f m2", simWorld().ship->lastSurfCdA);
                } else {
                    /* No usable flow direction, so this would be a sum of bills
                       against a jitter direction (a parked glider read 12.16 m2 this
                       way with |F| = 0). Dash it like CpL/SM; the force is still
                       applied, because below the flow floor it is nothing. */
                    g.sink.printf(" Profile=-");
                }
                /* #455: the lever of that combined form drag (hull union + each surface's bill,
                   weighted by the CdA each pays) -- whether a tail aft is holding the airframe
                   straight. Signed like CpL (+ = pushes AHEAD of the COM), the OPPOSITE reading
                   to SM. Dashed with no usable flow (the CpL test). */
                if(simWorld().ship->lastDragAlphaValid) {
                    g.sink.printf(" FormCp=%+.2f m", simWorld().ship->lastFormCpLever);
                } else {
                    g.sink.printf(" FormCp=-");
                }
                /* THE AIR ITSELF (#552): what this body's air profile says at the altitude on
                   this line -- the same seam the atlas dossier reads (vehicle.h:dragAtm), so log
                   and dossier cannot mean different airs. Units K/Pa/m/s, one number per field.
                   T=/a= are the profile's ONLY where the body does not author air_follow; where it
                   does (#724 rung D) the aero pass warms this air toward the ground and recomputes
                   the sound speed, so T/a are the COUPLED pair while p/rho stay on the profile --
                   the row does NOT close as an ideal gas (that split is the coupling), and Mach
                   divides by the coupled a. #783 settled the split: T/a stay coupled, the profile
                   prints as prof_T on [solar] -- do NOT "fix" this to prof_T. Mach is over the
                   AIR-relative speed at the COM, NOT the |v|= on this line
                   (on a rotating body the air moves, #97; |v| is live GetVel(), the air numbers are
                   the aero pass's) -- for the flow read per-surface mach= on [surface]. Dash when
                   the body has no air at all -- not the same as "the pass refused to bill". */
                if(simWorld().ship->lastDragRho > 0.0) {
                    g.sink.printf(" T=%.1f p=%.0f a=%.1f Mach=%.3f",
                           simWorld().ship->lastAirT, simWorld().ship->lastAirP, simWorld().ship->lastAirA,
                           simWorld().ship->lastAirV / simWorld().ship->lastAirA);
                } else {
                    g.sink.printf(" T=- p=- a=- Mach=-");
                }
                /* #694: L and D of the air's force about the air-relative FLOW -- the textbook
                   pair (vehicle.h:lastFlowLift/lastFlowDrag), the ratio a glide ratio equals.
                   Dashed on the AoA/CpL test, and whenever the air is PUSHING the hull (a
                   negative denominator) or the along-flow half is under a thousandth of the force. */
                if(simWorld().ship->lastDragAlphaValid && simWorld().ship->lastFlowDrag > 1e-6
                   && simWorld().ship->lastFlowDrag * 1000.0 > glm::length(simWorld().ship->lastAeroForce)) {
                    g.sink.printf(" Ld=%.2f", simWorld().ship->lastFlowLift / simWorld().ship->lastFlowDrag);
                } else {
                    g.sink.printf(" Ld=-");
                }
                /* #947: the CROSSFLOW NORMAL bill and its lever. CpL says where the AXIAL union
                   pushes; the partition credits hidden bodies nothing, so SideCdA= is what the
                   sides of those hidden bodies pay instead (cn x the side strip their shadow
                   refuses) and SideCp= its arm (+ ahead of the COM, like CpL; on a stack AFT). NOT
                   folded into CpL/FormCp -- perpendicular forces, one lever cannot stand for two
                   lines of action. SideCdA=0.00 with real flow is honest (every part exposed, flow
                   along the axes, or no body parts), so read SideCp only beside a nonzero SideCdA.
                   #1097 BodyCdA=/BodyCp=: the hull's OWN normal force -- authored body_lift on each
                   part's EXPOSED silhouette, the fraction #947 did NOT act on (the two gate
                   complementarily; read the pair together). Since #1106 the Cp arm is the line of
                   action itself: lift is applied and weighed at each part's PROJECTED CENTROID (the
                   along-flow offset is invisible to a projection, #512). Signed; 0.00 = winged or
                   unauthored body_lift. */
                if(simWorld().ship->lastDragAlphaValid) {
                    g.sink.printf(" SideCdA=%.2f m2 SideCp=%+.2f m",
                           simWorld().ship->lastSideCdA, simWorld().ship->lastSideCpLever);
                    g.sink.printf(" BodyCdA=%+.2f m2 BodyCp=%+.2f m",
                           simWorld().ship->lastBodyCdA, simWorld().ship->lastBodyCpLever);
                } else {
                    g.sink.printf(" SideCdA=- SideCp=- BodyCdA=- BodyCp=-");
                }
                /* #1207: m^2 of air-breathing INTAKE the air can actually reach -- each engine's
                   authored jet_intake_area x the shadow the silhouette union let through this pass.
                   The thrust law still meters against the authored mouth, so a buried nacelle reads
                   0.000 while the engine pushes as if it were on the nose: that gap is the inlet
                   bill this makes pinnable. Dashed with no usable flow. */
                if(simWorld().ship->lastDragAlphaValid) {
                    g.sink.printf(" JetA=%.3f m2", simWorld().ship->lastJetCaptureArea);
                } else {
                    g.sink.printf(" JetA=-");
                }
                /* #1221: the speed the forces on this row came from -- tas= is [surfinfo]'s
                   name for |airRelativeVel| (lastAirV, the value Mach divides by, read before
                   the density floor since thin air still has q). The row's |v|= is ground
                   speed; on a wind-authored body the air-relative speed differs.
                   #1222: |L| is the lifting parts' own vectors; Ld= divides lastFlowLift by
                   lastFlowDrag (the WHOLE aero force, hull included), so the row did not close.
                   FlowL=/FlowD= print that pair so the row closes on its own arithmetic (sqrt
                   of their squares IS |F|); FlowL - |L| is the body's share. Dashed on the
                   AoA gate. */
                if(simWorld().ship->lastDragAlphaValid) {
                    g.sink.printf(" tas=%.2f m/s FlowL=%.2f N FlowD=%.2f N",
                           simWorld().ship->lastAirV, simWorld().ship->lastFlowLift,
                           simWorld().ship->lastFlowDrag);
                } else {
                    g.sink.printf(" tas=- FlowL=- FlowD=-");
                }
                /* The YAW part of the torque whose size |tau| prints (a runway roll's |tau|
                   is almost all pitch, and nothing said which axis it sat on). Resolved on
                   the hull's own axes in [grndlog]'s vocabulary (#1260). One translation:
                   attitudeBasis()'s first column is up x nose (PORT), so tauY positive =
                   CCW seen from above; read tauY against Beta, not hdg. */
                if(simWorld().ship->lastDragAlphaValid) {
                    const glm::dmat3 b = simWorld().ship->attitudeBasis();   // [port, up, nose]
                    g.sink.printf(" tauR=%+.1f tauP=%+.1f tauY=%+.1f Nm",
                           glm::dot(simWorld().ship->lastAeroTorque, b[2]),
                           glm::dot(simWorld().ship->lastAeroTorque, b[0]),
                           glm::dot(simWorld().ship->lastAeroTorque, b[1]));
                } else {
                    g.sink.printf(" tauR=- tauP=- tauY=-");
                }
                /* Which way ACROSS the hull the air pushes: the whole aero force resolved on
                   the hull's own axes. +right is the PILOT's right (b[0] is the port side,
                   so the store negates it), +up/+nose the hull's own -- same vocabulary as
                   tauR/tauP/tauY, because the reader puts these next to a wheel load, not a
                   flow angle. The row closes: sqrt(right^2 + up^2 + nose^2) IS the |F|.
                   Same gate. */
                if(simWorld().ship->lastDragAlphaValid) {
                    g.sink.printf(" Fright=%+.1f Fup=%+.1f Fnose=%+.1f N",
                           simWorld().ship->lastAeroRight, simWorld().ship->lastAeroUp,
                           simWorld().ship->lastAeroNose);
                } else {
                    g.sink.printf(" Fright=- Fup=- Fnose=-");
                }
                /* The dynamic pressure this row's forces were billed in, and the worst this
                   hull ever stood in (the peak is the number an airframe is designed
                   against; same lastDynPressure [ascent] prints and the recorder records).
                   qpeak is NOT zeroed with the block -- a peak is a fact about the hull
                   rather than this substep -- and qpeak=- is the #726 absence spelling (a
                   hull that never met air vs one parked in still air, which prints 0).
                   Do not over-read: qpeak is a MAX OVER SUBSTEPS while this row is a
                   once-a-second sample, so qpeak can exceed every q printed; and on rails
                   the aero pass does not run, so a hull that aerobraked under warp wakes
                   with a peak that starts at the wake. */
                g.sink.printf(" q=%.2f Pa", simWorld().ship->lastDynPressure);
                if(simWorld().ship->lastDynPressurePeakValid) {
                    g.sink.printf(" qpeak=%.2f Pa", simWorld().ship->lastDynPressurePeak);
                } else {
                    g.sink.printf(" qpeak=-");
                }
                /* #1373: SideArm=/BodyArm= -- how long each aero family's lever IS:
                   |the family's torque| / |the family's force|, both per unit q, so
                   multiplying back by q gives that family's share of the row's |tau| when q
                   is uniform across the family and its parts push the same way. NOT the
                   bill-weighted length of the offset vectors (the spread can lie along a
                   flow it cannot turn). Dashes when there is no usable flow, a bill that is
                   only sum-order residue, or less than half the bill surviving as a net
                   force (a couple, no line of action to arm about); 0.00 means the family's
                   torque is nil against its own force. Definition and figures: docs/aero.md. */
                if(!simWorld().ship->lastDragAlphaValid) {
                    g.sink.printf(" SideArm=- BodyArm=- CpLArm=- FormArm=-");
                } else {
                    if(simWorld().ship->lastSideArmValid) {
                        g.sink.printf(" SideArm=%.2f m", simWorld().ship->lastSideArm);
                    } else {
                        g.sink.printf(" SideArm=-");
                    }
                    if(simWorld().ship->lastBodyArmValid) {
                        g.sink.printf(" BodyArm=%.2f m", simWorld().ship->lastBodyArm);
                    } else {
                        g.sink.printf(" BodyArm=-");
                    }
                    /* #1387: CpLArm=/FormArm= -- the same lever for the two AXIAL columns.
                       CpL=/FormCp= are stations along the nose, but this family's force points
                       ALONG the flow, so the station is mostly the offset that turns nothing.
                       Gate note: the hull's axial force is not applied at all when the pass
                       refuses the angle (A_ship is zeroed with it), so lastCpLArmValid is
                       already false on such a row; the surfaces' planform force IS billed
                       outside that gate, so FormArm is the column that needs the alpha branch
                       this print supplies. Both dash again on their own floor. */
                    if(simWorld().ship->lastCpLArmValid) {
                        g.sink.printf(" CpLArm=%.2f m", simWorld().ship->lastCpLArm);
                    } else {
                        g.sink.printf(" CpLArm=-");
                    }
                    if(simWorld().ship->lastFormArmValid) {
                        g.sink.printf(" FormArm=%.2f m", simWorld().ship->lastFormArm);
                    } else {
                        g.sink.printf(" FormArm=-");
                    }
                }
                g.sink.printf("\n");
                // Control surfaces' applied deflections.
                if(!simWorld().ship->lastControlDeflections.empty()) {
                    g.sink.printf("[ctrl]");
                    for(const Vehicle::ControlDeflection &cd :
                        simWorld().ship->lastControlDeflections) {
                        /* maxrate= (#1219): the fastest one-substep hinge movement since this
                           row last printed, deg/s. The angle column cannot show a slew --
                           this row is a 1 s gate and a hardover at the 600 deg/s default
                           takes 0.033 s -- so the aero pass accumulates the max and this
                           row consumes it. Printed inside the item, so an older parser
                           still reads the angle term. */
                        g.sink.printf(" %s[%d](%s)=%+.1fdeg maxrate=%.0f", cd.def->name.c_str(),
                               cd.index, controlAxisName(cd.def->control_axis),
                               glm::degrees(cd.deflection), cd.hingeRateMax);
                    }
                    g.sink.printf("\n");
                }
                /* Consume the window even when the row was empty (every surface home),
                   so a max left over from a return cannot leak into the next row. */
                for(Part *p : simWorld().ship->parts) { p->controlHingeRateMax = 0.0; }
                /* #485: what each lifting or steering SURFACE's law actually read on the
                   last substep -- its own angle of attack and the dynamic pressure of the
                   flow standing AT it (#483: a rotating airframe gives each surface a
                   different flow, which is the whole point; the [drag] line's AoA is one
                   attitude number for the whole ship). A surface the pass found unusable
                   (no flow, edge-on mount) is skipped rather than quoted at 0.
                   mach= (#552 A3) is that surface's OWN flow speed over the sound speed its
                   air implies; since #543 A5/A5b it is also the number the lift slope is
                   corrected with and that bills its wave drag -- log and law are one
                   number. Labelled by def id when it has one (wing_l, tail_r): a twin pair
                   is exactly what this row exists to tell apart.
                   watts= (#730) is the rate the air takes energy off that surface -- its
                   q x its CdA x its flow speed -- carrying both the #455 form bill and the
                   #556 induced price of its lift; a power, not a temperature. Closure to
                   check by hand: each part's CdA back out of its watts adds the row back to
                   the [drag] line's Profile= plus Induced= (#699's lesson per-part). The
                   row covers every surface the form-drag block billed (#732): a plate
                   broadside to the flow has no lift frame, so its ANGLE is refused (a=-
                   rather than the 0.0 that would invent an incidence) while its planform
                   is still charged as a flat plate and its q/Mach/watts ride the flow. */
                {
                    bool any = false;
                    for(const Part *p : simWorld().ship->parts) {
                        if(!p->aeroValid || p->def == nullptr) { continue; }
                        char a[8];
                        /* One formatter for this column, shared with the part window's AoA
                           and the F4 arrow labels (#1058). The non-finite guard and width
                           assert live inside drag.h::formatAlphaDeg, which is also where
                           the "+inf" breaks-the-runner-ITEM-grammar note and #732's dash
                           for a refused lift frame sit. */
                        formatAlphaDeg(a, sizeof a, p->aeroAngleValid,
                                       (double)p->aeroAlphaDeg);
                        if(!any) { g.sink.printf("[surface]"); any = true; }
                        g.sink.printf(" %s a=%s q=%.0f mach=%.3f watts=%.0f",
                               p->id.empty() ? p->def->name.c_str() : p->id.c_str(),
                               a, p->aeroQ, p->aeroMach,
                               p->aeroDragWatts);
                    }
                    if(any) { g.sink.printf("\n"); }
                }
                /* RCS nozzle allocation (#428): which BELLS fired for the commanded move --
                   [tag] names the bell (part-local), the thrust it produces acts opposite
                   the tag. ach < cmd is the hardware saying it cannot deliver that. A demand
                   outside every bell's cone prints NO row at all: rcsPlan() caps the ask at
                   what the ring can contribute along the demanded way (#1119), so absence
                   is the diagnostic there, not a row of zeros. */
                if(glm::length2(simWorld().ship->lastRcsCmd) > 0.0) {
                    const glm::dvec3 cmd = simWorld().ship->lastRcsCmd;
                    const glm::dvec3 ach = simWorld().ship->lastRcsAch;
                    g.sink.printf("[rcs] cmd=(%.0f %.0f %.0f)N ach=(%.0f %.0f %.0f)N",
                           cmd.x, cmd.y, cmd.z, ach.x, ach.y, ach.z);
                    /* #1067: say when a dial is in play. A dialed hull prints ach == cmd --
                       the hardware delivered every newton it was asked for -- so a player
                       diagnosing "this hull barely moves" finds nothing wrong on this line.
                       Only shown when the hull's figure is not the default. */
                    if(simWorld().ship->rcs_thrust_frac != 1.0) {
                        g.sink.printf(" lim=%.0f%%", simWorld().ship->rcs_thrust_frac * 100.0);
                    }
                    /* #1164: and when Alt is holding the ring down further. Shown apart from
                       lim= because the authors differ -- the dial is the hull's setting, this
                       is a key held right now -- and a cmd= that is a third of what lim=
                       promises is otherwise invisible here. */
                    if(simWorld().ship->precisionDim() != 1.0) {
                        g.sink.printf(" prec=%.0f%%", simWorld().ship->precisionDim() * 100.0);
                    }
                    for(const Vehicle::RcsNozzleLog &nl : simWorld().ship->lastRcsNozzles) {
                        g.sink.printf(" %s[%s]=%.0fN", nl.part.c_str(), nl.tag.c_str(),
                               nl.thrust);
                    }
                    g.sink.printf("\n");
                }
                fflush(stdout);
            }
        }

        /* --water-log: active ship's water law. depth= COM below the sea sphere
           (+ = underwater); vol=/frac= displaced volume and part fraction sum;
           Fb=/Fd= force sums, vrel= COM speed relative to water, wet= submerged.
           One [waterpart] row per WET part follows (#1666): the hull row can only
           show the sum, so a bed cannot ask which part the waterline cut. */
        if(simWorld().ship && g.inputs.log.water_log) {
            const Uint32 now_ms = g.logClockMs();
            if(simWorld().logDue(kGateWater, now_ms, simWorld().orbit_log_interval_ms)) {
                const Vehicle *s = simWorld().ship;
                g.sink.printf("[water] t=%.1fs depth=%.2f m vol=%.3f m3 frac=%.3f "
                       "Fb=%.1f N Fd=%.1f N vrel=%.2f m/s wet=%d\n",
                       simWorld().time, s->lastWaterDepth, s->lastWaterVolume,
                       s->lastWaterFrac, glm::length(s->lastWaterForce),
                       glm::length(s->lastWaterDrag), s->lastWaterVrel,
                       s->waterWet ? 1 : 0);
                for(const Vehicle::WaterPartLog &pl : s->lastWaterParts) {
                    g.sink.printf("[waterpart] t=%.1fs part=%s uid=%llu vol=%.3f m3 frac=%.3f\n",
                           simWorld().time, pl.part.c_str(), pl.uid, pl.volume, pl.frac);
                }
                fflush(stdout);
            }
        }

        /* --record and the recorder ring (#662, #674, #972): ONE sample per due tick,
           two sinks. Gated on its own clock (--record-interval) because the log rate and
           the trace rate want different things. The RING fills whether or not --record was
           passed -- the window a player opens has no flag to pass -- while the FILE keeps
           its open-on-first-due-sample rule (a run that never flies leaves no empty trace;
           a failed open says so once and the recorder stays off).
           t= counts the LOG clock (run time), not simWorld().time: a load moves the mission clock
           backwards (#304) and would otherwise drop rows out of order mid-file. The ring
           carries simWorld().time alongside (#972) because the window plots MISSION time, so a warp
           coast stays proportional; a load clears the ring, so the backwards clock is not
           the plot's problem either. */
        if(simWorld().ship != nullptr) {
            const Uint32 now_ms = g.logClockMs();
            if(simWorld().logDue(kGateRec, now_ms, simWorld().record_interval_ms)) {
                // The ring's clock starts at ITS first sample: the trace's
                // started_ms only exists if --record opened a file.
                if(!g.view.ring_armed) {
                    g.view.ring_armed = true;
                    g.view.ring_t0_ms = now_ms;
                }
                RecSample s = recSample(*simWorld().ship, g.view.hud.view,
                                        (now_ms - g.view.ring_t0_ms) / 1000.0);
                /* One mission clock, both sinks (#1337): the ring takes it as sim_t
                   below, and the row prints it as sim= -- the seconds the row's other
                   columns are already per-second OF, which t= is not above warp 1. */
                s.sim = simWorld().time;
                /* The window's Pause drops the ring copy only: the file goes on, and the
                   sampler runs either way, so resuming continues from the state the hull is
                   in NOW rather than leaving a hole. One sampler, two sinks (#972). */
                if(!g.view.rec_paused) {
                    g.view.rec_ring.push(RecPoint{.s = s, .sim_t = simWorld().time});
                }
                if(g.inputs.log.record &&
                   (simWorld().rec.f != nullptr ||
                    (!simWorld().rec.failed && simWorld().openRecorder(now_ms)))) {
                    s.t = (now_ms - simWorld().rec.started_ms) / 1000.0;
                    char row[1024];
                    const int wrote = recRow(s, row, sizeof row);
                    if(wrote > 0) {   // -1 = the row did not fit, so none was written
                        fprintf(simWorld().rec.f, "[rec] %s\n", row);
                        simWorld().rec.rows++;
                    }
                }
            }
        }

        /* --force-log: every force the last substep applied, one row each, with the arm it
           was applied at and the moment that arm buys. The header row answers whether the
           parts add back: `aeroSum` over the kinds the pass billed (forceKindIsAero) and
           the gap against lastAeroForce / lastAeroTorque -- a gap there is a bug in the
           record or the sum, never in the reader (pinned by
           test_the_force_list_closes_on_the_aero_columns).
           Axes: two vocabularies, one per neighbour, the first column of each has the
           OPPOSITE sign. Force components go on (right, up, nose) == [drag]'s
           Fright=/Fup=/Fnose=; arms go on (port, up, nose) == [grndlog]'s arm= (reading an
           arm the other way round "puts a roll-away on the wrong wheels"). Moments are
           tauR/tauP/tauY the way [drag] labels them. Arms are metres from the COM.
           The non-air kinds -- thrust, RCS, ground, water -- print but stay OUT of the aero sum:
           they are the forces the air cannot account for. Each row names WHO billed it
           (#1353) as the catalogue def's string, not a part index or Part* -- #1058's ban
           still holds (a stage reshuffles parts between recording and reading; pointers
           dangle the same way). A bill that is not any one part's says part=-; the hull's
           axial form drag says part=(bodies_union). Four gear_legs give four identical
           part= fields; join a row to a [grndlog] entry on name plus arm.
           Not every force: gravity never enters (acts at the COM) and neither do pure
           torques (reaction wheel, dcom x F) -- a ledger of air and contact, not a force
           balance. Two states have no ledger and DASH rather than zero (#726's doctrine):
           a railed hull (list empty while lastAeroForce still holds the last stepped
           value -- summing would report a gap that is just "nothing billed this tick",
           the #1361 trap), and a hull nobody is recording (the F4 overlay's gate is
           closed). */
        if(simWorld().ship && g.inputs.log.force_log) {
            const Uint32 now_ms = g.logClockMs();
            if(simWorld().logDue(kGateForce, now_ms, simWorld().orbit_log_interval_ms)) {
                if(simWorld().ship->onRails) {
                    g.sink.printf("[force] t=%.1fs hull=\"%s\" on-rails: no force pass this tick;"
                           " the last stepped substep's list and the [drag] row's |F|="
                           " both predate this second\n",
                           simWorld().time, simWorld().ship->displayName().c_str());
                } else if(!simWorld().ship->recordForceVecs) {
                    g.sink.printf("[force] t=%.1fs hull=\"%s\" not-recorded: the list is kept only"
                           " for the active ship in a piloting scene (the gate F4's"
                           " overlay uses)\n",
                           simWorld().time, simWorld().ship->displayName().c_str());
                } else {
                    const std::vector<Vehicle::ForceVec> &fvs = simWorld().ship->lastForceVecs;
                    const glm::dmat3 b = simWorld().ship->attitudeBasis();   // [port, up, nose]
                    const glm::dvec3 axR = -b[0], axU = b[1], axN = b[2];
                    glm::dvec3 sumF(0.0), sumT(0.0);
                    int aeroN = 0, otherN = 0;
                    for(const Vehicle::ForceVec &fv : fvs) {
                        if(!Vehicle::forceKindIsAero(fv.kind)) { otherN++; continue; }
                        sumF += fv.vec;
                        sumT += glm::cross(fv.pos, fv.vec);
                        aeroN++;
                    }
                    g.sink.printf("[force] t=%.1fs hull=\"%s\" vecs=%zu aero=%d other=%d"
                           " aeroSum F=[%+.1f %+.1f %+.1f] N"
                           " tau(R/P/Y)=[%+.1f %+.1f %+.1f] Nm"
                           " dF=%.3f N dTau=%.3f Nm silent=%zu\n",
                           simWorld().time, simWorld().ship->displayName().c_str(), fvs.size(),
                           aeroN, otherN,
                           glm::dot(sumF, axR), glm::dot(sumF, axU), glm::dot(sumF, axN),
                           glm::dot(sumT, b[2]), glm::dot(sumT, b[0]), glm::dot(sumT, b[1]),
                           glm::length(sumF - simWorld().ship->lastAeroForce),
                           glm::length(sumT - simWorld().ship->lastAeroTorque),
                           simWorld().ship->lastSilentVecs.size());
                    for(const Vehicle::ForceVec &fv : fvs) {
                        const glm::dvec3 t = glm::cross(fv.pos, fv.vec);
                        /* The second is repeated on every row so a reader -- or a checker --
                           can group a hull's rows under its header and do the sum from the
                           printed numbers, rather than trusting the dF= two lines above. */
                        g.sink.printf("[force] t=%.1fs   %-38s part=%-22s arm=[%+.2f %+.2f %+.2f] m"
                               " F=[%+.1f %+.1f %+.1f] N |F|=%.1f"
                               " tauR=%+.1f tauP=%+.1f tauY=%+.1f Nm",
                               simWorld().time, Vehicle::forceKindName(fv.kind),
                               fv.part ? fv.part : "-",
                               // arm on (port, up, nose) == [grndlog]'s arm=, NOT the
                               // (right, up, nose) the F= columns two fields later use.
                               glm::dot(fv.pos, b[0]), glm::dot(fv.pos, axU),
                               glm::dot(fv.pos, axN),
                               glm::dot(fv.vec, axR), glm::dot(fv.vec, axU),
                               glm::dot(fv.vec, axN), glm::length(fv.vec),
                               glm::dot(t, b[2]), glm::dot(t, b[0]), glm::dot(t, b[1]));
                        if(fv.alphaValid) { g.sink.printf(" alpha=%+.1f deg", fv.alphaDeg); }
                        g.sink.printf("\n");
                    }
                    /* THE OTHER HALF OF THE LEDGER (#1353): the parts that got no row of
                       their own, each with the route that left it out -- which law said no.
                       Same arm vocabulary; the mount is what separates two parts that share
                       a def name (a part index is what #1058 bans). cdA= is that part's
                       share of the union's axial bill: on most hulls that is where an
                       exposed part's money went, so the row does not claim the part is
                       free, only that its charge has no line. A hull in vacuum or at rest
                       in air prints neither kind: the pass returns before either the bills
                       or this loop, so vecs= and silent= are both 0 and the [drag] row's
                       rho=/q= is where the reason lives. */
                    for(const Vehicle::SilentVec &sv : simWorld().ship->lastSilentVecs) {
                        g.sink.printf("[force] t=%.1fs   %-38s part=%-22s arm=[%+.2f %+.2f %+.2f] m"
                               " cdA=%.3f refused=%.2f why=%s\n",
                               simWorld().time, "no bill of its own",
                               sv.part ? sv.part : "?",
                               glm::dot(sv.pos, b[0]), glm::dot(sv.pos, axU),
                               glm::dot(sv.pos, axN), sv.cdA, sv.refused, sv.why);
                    }
                }
            }
        }

        // --att-log: the ship's nose + angular velocity (attitude-physics e2e)
        if(simWorld().ship && g.inputs.log.att_log) {
            const Uint32 now_ms = g.logClockMs();
            if(simWorld().logDue(kGateAtt, now_ms, simWorld().orbit_log_interval_ms)) {
                simWorld().ship->att_log(simWorld().time);
            }
        }

        // --tq-log: the spurious-torque probe, once per TICK (the per-tick
        // quantity is the point; a per-second log would average it out).
        if(simWorld().ship && g.inputs.log.tq_log && !simWorld().ship->onRails) {
            simWorld().ship->tq_log(simWorld().time);
        }

        /* --compound-check: compound-vs-parts agreement. Not gated on
           time_accel; runs over all ships (frozen-in deformation shows on
           idle/railed ones). */
        if(g.inputs.log.compound_check) {
            if(simWorld().logDue(kGateCompound, g.logClockMs(), simWorld().orbit_log_interval_ms)) {
                for(auto *s : vehicles) { s->compoundCheck(simWorld().time); }
            }
        }

        /* --leg-log (#1158): each gear wheel / leg footpad's own contact vs its
           drawn mesh. Not gated on time_accel -- a landed hull you are NOT flying
           is the common case, and the rows are once per interval like compound-check. */
        if(g.inputs.log.leg_log) {
            if(simWorld().logDue(kGateLeg, g.logClockMs(), simWorld().orbit_log_interval_ms)) {
                for(auto *s : vehicles) { s->logLegContacts(simWorld().time); }
            }
        }

        // --eva-log: the kerbal's mode + state (the EVA e2e assertions)
        if(simWorld().ship && g.inputs.log.eva_log && simWorld().ship->isEva()) {
            const Uint32 now_ms = g.logClockMs();
            if(simWorld().logDue(kGateEva, now_ms, simWorld().orbit_log_interval_ms)) {
                Kerbal *k = static_cast<Kerbal *>(simWorld().ship);
                const glm::dvec3 p = k->get_center_of_mass();
                const glm::dvec3 v = k->GetVel();
                const glm::dvec3 face = k->partAxis(k->controller, 1);
                /* alt is body-AGL from the rot-frame position, like [dbg]:
                   |p| alone is the building distance in a bubble (#850). */
                const glm::dvec3 p_rot = k->posInBodyRot(p);
                // viewyaw=, not yaw=: [camlog] already uses yaw= for the camera
                // azimuth, and the two are the other half of the same attitude
                // law (#241). Ground rows print the offset anyway -- it is the
                // one that applies on the next space transition.
                const char *modeName = (k->evaMode() == EVA_GROUND) ? "ground"
                                     : (k->evaMode() == EVA_LADDER) ? "ladder"
                                     : "space";
                /* #1158: the ladder rows carry how far off the rails the body actually
                   hangs. The commanded offset is the suit's hull half-width plus a working
                   gap; this is the MEASURED one, so a case can tell "hugging the ladder"
                   from "hovering beside it". */
                char hangoff[48] = "";
                if(k->evaMode() == EVA_LADDER) {
                    snprintf(hangoff, sizeof(hangoff), " hangoff=%.3f m", k->hangOffLine());
                }
                g.sink.printf("[evalog] t=%.1fs mode=%s grounded=%d "
                       "pos=[%.1f %.1f %.1f] vel=[%.2f %.2f %.2f] "
                       "face=[%.3f %.3f %.3f] alt=%.2f m sink=%.3f m viewyaw=%.3f "
                       "rcs=%d mass=%.3fkg ladder=%llu%s\n",
                       simWorld().time, modeName,
                       (int)k->evaGrounded(), p.x, p.y, p.z, v.x, v.y, v.z,
                       face.x, face.y, face.z,
                       glm::length(p_rot) - (double)k->m_parent->GetTerrainHeight(
                           glm::vec3(glm::normalize(p_rot))),
                       k->sitError(),
                       k->viewYawOffset(), (int)k->rcsBurned(),
                       k->getMass(), (unsigned long long)k->ladderGrip(), hangoff);
                fflush(stdout);
            }
        }

        /* #652: an EC pool that runs dry takes the wheels away, and at warp the hop that
           finishes it can land mid-transfer -- say it when it happens rather than leaving
           it to the EC bar. One notice per crossing (takeEcDryNotice latch). Nothing to
           hedge and no watts to re-read: the generator latch floors the pool, so a hull
           reaching literal zero has a generator that cannot cover it (test_power). Toasts
           draw on one unwrapped line, so the sentence stays short; the Systems window's
           `Status:` row (#649) is the durable version. */
        for(auto *s : vehicles) {
            if(!s->takeEcDryNotice()) { continue; }
            simToast(g.sink, g.view, g.logClockMs() * 0.001,
                     "EC dry on '%s': wheels cut, nothing aboard recharges them",
                     s->displayName().c_str());
        }

        simWorld().accumulator -= simWorld().dt;
    }

    /* --sim-steps (#472): spend the budget on FRAMES, then stop the main loop. A frame is
       one tick at warp 1 (--time-accel ticks per frame off rails above it), and a frame is
       the unit whose RUN length --sim-press and --orbit-interval are counted in. Counting
       ticks instead would silently shorten every warped case by its warp factor the moment
       warp started buying ticks rather than a coarser tick (#1269). */
    if(g.sim_steps_left >= 0) {
        g.sim_steps_left -= 1;
        /* The run's own screenshot is still encoding: re-arm the spent budget and
           wait one more frame, bounded so a wedged worker cannot hang the run.
           Without the re-arm the guard below stops being reached at all. #1541. */
        const bool hold = g.sim_steps_left <= 0 && g.shot_inflight &&
                          g.shot_exit_grace-- > 0;
        if(hold) { g.sim_steps_left = 0; }
        /* Post-tick readers (the schedClockMs hold-jobs check, render's log gates)
           see the spent budget: re-stamp scripted here, or the frozen loop-top
           value is one decrement stale on the exit frame. */
        g.clock.scripted = (g.sim_steps_left >= 0);
        if(g.sim_steps_left <= 0 && !hold) {
            /* sim_seconds_ran is what this run simulated, summed tick by tick: neither a
               load rewinding simWorld().time (which brings its own t0) nor warp at 1e5 can mislead
               it. Print both clocks: the sim clock alone says nothing to a run that
               reloaded. */
            g.sink.printf("Sim steps reached (%lld frames); the sim advanced %.2f s "
                   "(clock t = %.2f s); exiting main loop.\n",
                   g.args.sim_steps, simWorld().sim_seconds_ran, simWorld().time);
            /* A paused sim still spends frames and scripted presses, so every log row
               samples the same state. Warn over the WHOLE run -- a per-frame check would
               cry wolf for a run that paused on its last tick and miss one frozen for all
               of it. A case that means a paused sim (--time-accel 0 with logs to read)
               still sees this, so the message says which of the two it is. */
            if(!(simWorld().sim_seconds_ran > 0.0)) {
                g.sink.printf("WARNING: --sim-steps ran %lld frames and the sim never advanced "
                       "once (--time-accel 0? paused?) -- scripted input fired into a "
                       "frozen world and every log row sampled the same state. Unless "
                       "this case means a paused sim, it measured nothing.\n",
                       g.args.sim_steps);
            }
            fflush(stdout);
            g.running = false;
        }
    }
}

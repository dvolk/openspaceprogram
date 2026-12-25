// world.cpp -- the sim kernel's World method definitions (#1685 P1 S4.7b).
// Moved out of game.cpp so the kernel links without the Game TU: these are the
// World methods (and the free simToast/stageOutcomeName the kernel reaches) that
// step() calls. The kernel's presentation surface is view.h, the part-window
// selection is partsel.h -- neither drags in the Game TU's heavy header.
#include "world.h"
#include "view.h"
#include "partsel.h"
#include "vehicle.h"
#include "part.h"
#include "inputs.h"
#include "sink.h"
#include "audio.h"     // stageVehicle's crash sound: view.audio.playOnce
#include "physics.h"
#include "system.h"
#include "terrain.h"
#include "buildings.h"
#include "recorder.h"
#include "datadir.h"
#include "flightlog.h"
#include "science.h"
#include "crew.h"
#include "eva.h"
#include <algorithm>
#include <cassert>
#include <cstdarg>
#include <cstdio>
#include <ctime>
#include <string>
#include <vector>

/* The sim's toast (#1685 §6): one format, two destinations -- the [toast] log
   line via Sink (the e2e anchor) and the on-screen queue via pushToast, which
   carries Game::toast's expiry + cap. `now` is the caller's clock in seconds. */
void simToast(Sink &sink, View &view, double now, const char *fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    // Mirror to stdout: the on-screen toast is transient, the log is not.
    sink.printf("[toast] %s\n", buf);
    fflush(stdout);

    view.pushToast(buf, now);
}

/* --- crew/seat queries, moved out of game.cpp so the kernel links without the
   Game TU (#1685 S4.7b): cullFarDebris skips crewed hulls, endFlight finds
   afoot kerbals. game.h declares them; game.cpp/gameui.cpp reach these defs. */
std::vector<Part *> vehicleSeats(Vehicle *v) {
    std::vector<Part *> out;
    for(Part *p : v->parts) {
        for(Part *suit : p->seats) {
            if(suit != nullptr) { out.push_back(suit); }
        }
    }
    return out;
}

/* The first occupied seat, or nullptr. The form for a caller that only needs a
   yes/no: vehicleSeats() builds a vector, which the part window and the pick-up/
   remove guards paid for once a frame to answer a question (#291). */
Part *firstVehicleSeat(Vehicle *v) {
    for(Part *p : v->parts) {
        for(Part *suit : p->seats) {
            if(suit != nullptr) { return suit; }
        }
    }
    return nullptr;
}

void World::dropPartWindowsFor(Vehicle *ship) {
    assert(partSels != nullptr);   // ctor-wired; fail loud before the deref
    partSels->erase(std::remove_if(partSels->begin(), partSels->end(),
                   [ship](const PartSel &p) { return p.ship == ship; }),
                   partSels->end());
}

/* Band 3c: the SIM half of a death (#297). The hull leaves the fleet, the focus
   pointers and the Bullet world NOW -- a registered retired ship still collides
   on the next substep. */
void World::retire(Vehicle *v) {
    /* retire() only ever gets a vehicle the list holds, and the bulk teardowns
       clear the list wholesale. A miss means list and world already disagree --
       which is the bug, not the erase. */
    if(std::erase(vehicles, v) == 0) {
        assert(!"retire: the vehicle is not in World::vehicles");
    }
    // Ships that had v targeted for docking now dangle -- drop their intent.
    for(auto *s : vehicles) {
        if(s->dockTargetShip == v) { s->dockTargetShip = nullptr; s->dockTargetPort = nullptr; }
    }
    if(kerbal == v) { kerbal = nullptr; }
    if(lastShip == v) { lastShip = nullptr; }
    /* The active pointer needs the same treatment: a caller handing control to
       another vessel reads its own saved `wasActive` flag, not this, so nulling
       it here keeps select_vehicle from releasing control back to a corpse. */
    if(ship == v) { ship = nullptr; }
    /* An armed ascent law flies exactly one hull. With it gone the mission is
       over, and leaving the law armed would let a Vehicle allocated later at the
       same address inherit a flight it was never asked for. */
    if(ascent_ship == v) { ascent = std::nullopt; ascent_ship = nullptr; }
    // A railed ship is already out of the world; RemoveBody on an unregistered
    // body is UB.
    if(v->hullInWorld()) { RemoveBody(v->hull); }
    /* One line per death, at the moment it stops being a world object: the count
       makes "did every ship actually die?" assertable. Flushed because a death
       near a crash is the line worth having. */
    printf("[vehicle] retired: '%s' (%zu vehicle(s) left in the world)\n",
           v->displayName().c_str(), vehicles.size());
    fflush(stdout);
    died.push_back(DiedEntry{v});
    /* Tripwire (#1685 Band 3c): the Game loop drains died every frame (retire drains
       inline, sweepRetired at frame top). A headless step caller that never drains
       grows this unboundedly -- fire rather than leak. */
    assert(died.size() < 4096);
}

/* The flight recorder's file (#662, S4.8). Opened from the tick, at the first sample
   that is due: a run that claimed a game NAME writes its trace beside its saves,
   one without (--startship) writes under the data dir's flights/. The gate is
   gameId, not "has a slot" (#1102). A row's t= counts the LOG clock, not time (#304).
   gameId/gameName are borrowed from Game (ctor-wired); asserted at the top. */
bool World::openRecorder(uint32_t now_ms) {
    assert(gameId != nullptr && gameName != nullptr);
    assert(rec.f == nullptr && !rec.failed);
    const std::string dir = gameId->empty() ? datadir::flights()
                                            : (datadir::saves() + "/" + *gameId);
    datadir::make_dir(dir);

    const std::time_t now = std::time(nullptr);
    std::tm tm {};
#if defined(_WIN32)
    gmtime_s(&tm, &now);  // mingw/MSVC Annex K; args reversed vs gmtime_r
#else
    gmtime_r(&now, &tm);
#endif
    char stamp[32];
    std::strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", &tm);

    /* The vessel's DISPLAY name: staging hands control to another vessel, but
       the trace keeps this name -- the flight's start name, like a flight
       number, not of whatever hull is flying at the end. */
    std::string who = (ship != nullptr) ? ship->displayName() : *gameName;
    for(char &c : who) {
        if(!std::isalnum((unsigned char)c) && c != '_' && c != '-' && c != '.') { c = '_'; }
    }
    if(who.empty()) { who = "game"; }

    /* Never clobber: a trace is the only record of a flight, and two runs can
       start in the same second. exists() rather than fopen's "x": this tree
       cross-builds for mingw, where that mode modifier is not to be trusted. */
    for(int attempt = 1; attempt <= 20; attempt++) {
        rec.path = dir + "/flight-" + who + "-" + stamp
                 + (attempt == 1 ? std::string() : "-" + std::to_string(attempt))
                 + ".log";
        if(std::filesystem::exists(rec.path)) { continue; }   // taken: next suffix
        rec.f = std::fopen(rec.path.c_str(), "w");
        break;   // opened, or a real failure: no point renaming past it
    }
    if(rec.f == nullptr) {
        printf("record: FAILED to open %s\n", rec.path.c_str());
        fflush(stdout);
        rec.failed = true;   // one line, not one per sample
        return false;
    }
    /* started_ms is the TICK's reading, not a fresh one: the row about to be
       written is timed against it, and in the wall-clock branch a re-read can
       land a millisecond later -- unsigned arithmetic would then print the first
       row at 4,294,967 s. t0= is the mission clock, a different thing entirely. */
    rec.started_ms = now_ms;
    rec.rows = 0;
    fprintf(rec.f, "#rec v%d channels=%s\n", kRecVersion, recChannels());
    fprintf(rec.f, "#ship=\"%s\" interval_ms=%u t0=%.3f\n",
            who.c_str(), record_interval_ms, time);
    fflush(rec.f);
    printf("record: %s (one row per %u ms)\n", rec.path.c_str(), record_interval_ms);
    fflush(stdout);
    return true;
}

void World::syncWorldFrame() {
    assert(sys != nullptr);
    if(ship == nullptr || ship->frame == nullptr) { return; }
    if(ship->frame == worldFrame) { return; }
    worldFrame = ship->frame;
    /* Every body's static content moves to the new world frame -- including
       bodies far from the ship: their (few, camera-gated) collision leaves
       must sit in the same coordinates as everything else in the one world. */
    for(TerrainBody *b : sys->bodies) {
        b->setWorldFrame(worldFrame);
    }
}

void World::driveBuildingPoses() {
    assert(sys != nullptr);
    for(TerrainBody *b : sys->bodies) {
        for(StaticBuilding *p : b->pads) {
            if(p->driven()) { p->tickPose(time); }
        }
    }
}

void World::gateBuildingColliders(double prox_fly_on, double prox_fly_off) {
    assert(sys != nullptr);
    /* Immovable scenery the rest of the time: this keeps a city of them affordable.
       ANY live ship counts, not just the active one. The active ship counts even on
       rails; other railed ships need no collider -- a frozen park rides its
       building's frame, not the deck (#850). */
    for(TerrainBody *b : sys->bodies) {
        for(StaticBuilding *p : b->pads) {
            if(!p->driven()) { continue; }
            double d = std::numeric_limits<double>::infinity();
            for(Vehicle *s : vehicles) {
                if(s->onRails && s != ship) { continue; }
                glm::dvec3 sp, sv;
                s->comStateIn(p->poseFrame(), sp, sv);
                d = std::min(d, glm::length(sp - p->posePos));
            }
            if(!p->live && d < prox_fly_on) {
                /* Pose BEFORE adding: a live deck sits at its bubble origin,
                   and Bullet's broadphase proxy is built from the transform
                   at add time -- a teleport after the add stays invisible to
                   rays until the first sim step (#850). */
                p->live = true;
                p->tickPose(time);
                AddPhysicsBody(p->body);
            } else if(p->live && d > prox_fly_off) {
                RemoveBody(p->body);
                p->live = false;
            }
        }
    }
}

bool World::anySuitHangsOn(const Vehicle *v) const {
    for(Vehicle *x : vehicles) {
        if(x == v || !x->isEva()) { continue; }
        if(static_cast<const Kerbal *>(x)->gripsLadderOf(v)) { return true; }
    }
    return false;
}

const char *World::railRefusalReason(const Vehicle *v) const {
    /* Phrase, not a sentence: both call sites wrap it in "Rails warp refused:
       '%s' %s". A suit that refuses because of its grip says so; everything else
       that canRail() refuses is airborne inside an air, which is what the line
       has always said. */
    if(v->isEva() && static_cast<const Kerbal *>(v)->ladderGrip() != 0) {
        return "is on a ladder";
    }
    return "is in the atmosphere";
}

/* Proximity: keep the ships near the active one live, park the rest. The
   ground/fly regime comes from inTerrainBand(), not isGrounded(): its speed
   term would flip a still-settling lander to the wide in-air radii. */
void World::updateProximity(const Inputs &in, Sink &sink, View &view) {
    Vehicle *a = simWorld().ship;
    if(a == nullptr) { return; }

    const bool grounded = a->inTerrainBand();
    const double r_on  = grounded ? in.tuning.prox_ground_on  : in.tuning.prox_fly_on;
    const double r_off = grounded ? in.tuning.prox_ground_off : in.tuning.prox_fly_off;

    // Waking a ship re-homes it but never moves it between containers, so the
    // live list is safe to walk here.
    bool any_engaged = false;
    /* #937: engaged is not the same as approaching. An airborne stage can NEVER be
       parked, so a dropped booster keeps `any_engaged` true forever -- a warp policy
       keyed on that never lifts. This flag means what the player wants: a live
       neighbour INSIDE the engage radius, closing faster than --prox-close-v. */
    bool bearing_down = false;
    /* One record per neighbour for this tick (#943): the snapshot below and
       cullFarDebris() both read these instead of walking the frame chain again. */
    prox_.clear();
    prox_.reserve(simWorld().vehicles.size());
    for(auto *s : simWorld().vehicles) {
        if(s == a) { continue; }
        double d, rate;
        a->gapTo(s, d, rate);
        if(s->onRails && r_on > 0.0 && d < r_on) {
            s->releaseControl();   // no armed commands once it's live
            /* leaveRails re-expresses the woken ship against transforms still at last
               tick's epoch (this runs before UpdateOrbitRails); deferring the hop would
               rotate a stale rail_pos (#1250). The hop drops into the SOI's rotating
               frame only INSIDE the atmosphere shell; above it the ship stays inertial. */
            s->leaveRails(simWorld().time);
            /* A woken suit also loses its last armed law (#215): releaseControl is a
               Vehicle method and knows nothing about walkDir/mode/grounded, and
               tick.cpp's per-tick disarm pass already walked past this hull while it was
               on rails, so without this the substeps later in THIS tick would run it. */
            if(s->isEva()) { static_cast<Kerbal *>(s)->disarm(simWorld().vehicles); }
            if(in.log.prox_log) { sink.printf("[prox] t=%.3f %s ENGAGED at %.1f m (< %.1f m, %s)\n",
                                       simWorld().time, s->displayName().c_str(), d, r_on,
                                       grounded ? "ground" : "fly"); }
        } else if(!s->onRails && d > r_off && !anySuitHangsOn(s)) {
            /* The distance is centre-to-centre (gapTo), so a hull longer than the
               release radius reads FAR while a suit is on it and resolveLadder() would
               drop the grip (#1162). A hung-on hull stays live; the next tick parks it
               once the suit is off. */
            /* Only say RELEASED when it really parked: an airborne hull fails canRail()
               (#937), so printing per tick for a dropped stage would be hundreds of
               lines contradicting the state. Silence is enough -- the snapshot lists the
               neighbour, and #939's cull ends the argument at --cull-radius. */
            if(s->goOnRails() && in.log.prox_log) {
                sink.printf("[prox] t=%.3f %s RELEASED at %.1f m (> %.1f m, %s)\n",
                       simWorld().time, s->displayName().c_str(), d, r_off,
                       grounded ? "ground" : "fly");
            }
        }
        if(!s->onRails) {
            any_engaged = true;
            /* < 0 is the sentinel ("any neighbour inside the radius"), NOT a
               speed: writing this as rate < -prox_close_v with a negative dial
               turns it into a window that also matches a neighbour RECEDING at
               up to |prox_close_v|. 0 stays "closing at all". */
            if(d < r_on && (in.tuning.prox_close_v < 0.0 || rate < -in.tuning.prox_close_v)) {
                bearing_down = true;
            }
        }
        /* Recorded after the decisions above, so onRails is the state this pass
           left the neighbour in (it may have just woken or parked). */
        prox_.push_back({s, d, rate, s->onRails});
    }
    prox_stamp_ = simWorld().time;

    if(any_engaged && a->onRails) {
        a->leaveRails(simWorld().time);   // the hop rides with it: same epoch as the neighbour wake
        /* As at the neighbour wake above: this happens AFTER tick.cpp's disarm pass and
           AFTER this tick's arm, so the substeps that follow would run whatever law the
           suit wore on the rails (#215). Next tick arms it properly from the live pose. */
        if(a->isEva()) { static_cast<Kerbal *>(a)->disarm(simWorld().vehicles); }
        if(in.log.prox_log) { sink.printf("[prox] t=%.3f active %s WOKEN from rails\n",
                                   simWorld().time, a->displayName().c_str()); }
    }
    /* The cap must land BELOW kRailsWarp: this pass has just taken the engaged hulls
       OFF the rails, and tick.cpp's rails-warp branch steps conics only, so an
       off-rails hull at rails warp freezes with the clock running. --prox-warp has no
       validator, so a negative value would reverse the sim clock; clamp to a pause. */
    double cap = in.tuning.prox_warp;
    if(cap >= (double)kRailsWarp) { cap = (double)(kRailsWarp - 1); }
    if(cap < 0.0) { cap = 0.0; }
    /* Two floors, and only one is a policy (#937). The rails floor is physics
       bookkeeping: while any hull is live the clock cannot sit at rails warp. The
       --prox-warp floor belongs to an APPROACH (bearing_down), not mere liveness --
       an airborne stage can never be parked, so liveness holds it engaged forever. */
    const double rails_floor = (double)(kRailsWarp - 1);
    if(!bearing_down && cap < rails_floor) { cap = rails_floor; }
    if(any_engaged && simWorld().time_accel > cap) {
        simWorld().time_accel = cap;
        if(bearing_down) {
            simToast(sink, view, in.clock.logNowMs() * 0.001,
                     "Close approach: time accel limited to %dx", (int)cap);
        } else {
            simToast(sink, view, in.clock.logNowMs() * 0.001,
                     "A hull is live nearby: off the rails (%dx)", (int)cap);
        }
        if(in.log.prox_log) { sink.printf("[prox] t=%.3f warp CAPPED to %g (%s)\n",
                                   simWorld().time, cap,
                                   bearing_down ? "bearing down" : "rails floor"); }
    }

    if(in.log.prox_log) {
        /* Wall clock like every other throttled log: a SIM-clock stamp floods at warp
           and goes quiet once a load rewinds `time` under it (#374). The snapshot still
           only runs while unpaused -- lifting the print would mean lifting the pass. */
        if(simWorld().logDue(kGateProxSnap, in.clock.logNowMs(), simWorld().orbit_log_interval_ms)) {
            sink.printf("[prox] t=%.3f regime=%s r_on=%.0f r_off=%.0f close_v=%.1f\n",
                   simWorld().time, grounded ? "ground" : "fly", r_on, r_off,
                   in.tuning.prox_close_v);
            for(const ProxNeighbour &n : prox_) {
                /* rate > 0 = pulling away, so a report can say WHY the clock moved
                   (#937). alt= is the neighbour's height over the datum, geometric
                   (not lastDragAlt, which reads 0 with no air and goes stale on a
                   railed hull): #938's answer hinges on being airborne (#943). */
                const double alt = n.v->m_parent
                    ? glm::length(n.v->posInBodyRot(n.v->comPos()))
                          - n.v->m_parent->seaLevelRadius()
                    : 0.0;
                sink.printf("[prox]   %s dist=%.1f m rate=%+.1f m/s alt=%.0f m %s\n",
                       n.v->displayName().c_str(), n.dist, n.rate, alt,
                       n.onRails ? "on-rails" : "LIVE");
            }
        }
    }
}

/* Nothing bounds how many hulls a session carries: a hull in the air can never be
   parked, so today a dropped booster stays live at ANY distance (#938). The rule
   here is "airborne, unflyable, worthless, and out of sight". #938's residency
   proposal is the other half; the guards below are ui_remove_vehicle's plus one more. */
void World::cullFarDebris(const Inputs &in, Sink &sink, View &view) {
    if(in.tuning.cull_radius <= 0.0 || simWorld().ship == nullptr) { return; }
    /* The distance comes from this tick's proximity walk (#943): tick.cpp runs the two
       passes back to back; asserted, because a stale record would cull on last tick's
       distance in silence. prox_ never holds the active ship, so that guard is gone
       with the walk. */
    assert(simWorld().prox_stamp_ == simWorld().time);
    std::vector<std::pair<Vehicle *, double>> loose;
    for(const ProxNeighbour &n : simWorld().prox_) {
        Vehicle *v = n.v;
        if(v->isEva()) { continue; }
        if(firstVehicleSeat(v) != nullptr) { continue; }
        bool flyable_by_anyone = false;
        for(Part *p : v->parts) {
            if(p->def != nullptr && p->def->crew_capacity > 0) { flyable_by_anyone = true; break; }
        }
        if(flyable_by_anyone) { continue; }
        if(!v->seams.empty()) { continue; }
        if(v->canRail()) { continue; }   // parkable already: grounded, or vacuum
        /* And a hull a suit is hanging on is not debris either: this is the one
           verb left that can put a hull out of the world under a kerbal (the
           proximity pass and the ship switch ask #1162's guard, and
           ui_remove_vehicle refuses). The suit itself was skipped above. */
        if(simWorld().anySuitHangsOn(v)) { continue; }
        if(n.dist <= in.tuning.cull_radius) { continue; }
        loose.push_back({v, n.dist});
    }
    /* Deleting a hull the player could see is a destructive verb, so it says so in
       the game and not only on stdout. One toast for the pass, not one per hull. And
       before the retire loop: retire() only frees on the frame's sweep, but a name
       read is not worth borrowing that lifetime. */
    if(loose.size() == 1) {
        simToast(sink, view, in.clock.logNowMs() * 0.001,
                 "Cut loose '%s' -- %.0f km away and nothing left to fly it",
                 loose[0].first->displayName().c_str(), loose[0].second / 1000.0);
    } else if(loose.size() > 1) {
        simToast(sink, view, in.clock.logNowMs() * 0.001, "Cut loose %d distant stages", (int)loose.size());
    }
    /* Retire AFTER the walk above: retire() erases from `vehicles`, which would
       void the iterators that walk is holding. Mid-tick caller: the sim half runs
       now, the adapter half defers to the frame-top sweep (#1685 Band 3c). */
    for(auto &[v, d] : loose) {
        const double alt = v->m_parent
            ? glm::length(v->posInBodyRot(v->comPos())) - v->m_parent->seaLevelRadius()
            : 0.0;
        sink.printf("[cull] t=%.1f '%s' cut loose (d=%.0f m, alt=%.0f m, %zu parts)\n",
               simWorld().time, v->displayName().c_str(), d, alt, v->parts.size());
        simWorld().retire(v);
    }
}

/* Docking is INTENT-driven: the active ship mates only when the player has armed
   one of its own ports AND targeted a port on another ship. The intent is consumed
   on success, so an undock cannot immediately re-dock. The decision lives in
   Vehicle::dockSituation(); what stays here is what to DO with the answer. */
void World::updateDocking(const Inputs &in, Sink &sink, View &view) {
    Vehicle *a = simWorld().ship;
    if(a == nullptr || a->isEva()) { return; }
    const Vehicle::DockSit s = a->dockSituation();
    switch(s.why) {
        case Vehicle::DockSit::Go: break;
        /* A stale half of the intent is dropped, not waited out, so that a re-arm
           retries instead of the game holding a part that no longer exists. */
        case Vehicle::DockSit::TargetGone:
            /* #1062: the route is a STAGE PRESS ON THE OTHER HULL -- control, SPACE and
               the targeted port leave on the extracted vessel while the pilot's arm stays
               put, so both target halves go here and the arm does. Pinned by
               e2e/cases/flight/1062-stale-dock-target-leaves-with-the-port-it-aimed-at. */
            a->dockTargetShip = nullptr;
            a->dockTargetPort = nullptr;
            return;
        case Vehicle::DockSit::ArmGone:
            a->dockArmPort = nullptr;    // keep the target: a re-arm retries
            return;
        case Vehicle::DockSit::Mass: {
            /* #583's door. Drop the WHOLE intent, not just the arm: two hulls this heavy
               never fit, so re-arming would only toast once a tick. The door is
               arithmetic -- rebuildCompound's finite asserts bite around 1e306 kg, two
               orders below the ~1e308 the sum overflows at (tests/test_dock.cpp pins it). */
            const std::string bName = s.b->displayName();
            a->dockTargetShip = nullptr;
            a->dockTargetPort = nullptr;
            a->dockArmPort = nullptr;
            simToast(sink, view, in.clock.logNowMs() * 0.001, "%s", s.massWhy.c_str());
            sink.printf("[dock] t=%.3f a=\"%s\" b=\"%s\" REFUSED: %s\n",
                   simWorld().time, a->displayName().c_str(), bName.c_str(), s.massWhy.c_str());
            return;
        }
        /* Everything else is "not yet, and nothing to clean up". Listed one enumerator
           at a time rather than as `default:`: this switch ACTS on the answer, so a new
           Why should stop compiling here until someone decides what the gate does about
           it. The Docking window (#1026) says these out loud. */
        case Vehicle::DockSit::MyRails:
        case Vehicle::DockSit::NoArm:
        case Vehicle::DockSit::NoTarget:
        case Vehicle::DockSit::TargetRails:
        case Vehicle::DockSit::OtherFrame:
        case Vehicle::DockSit::Unmeasurable:
        case Vehicle::DockSit::Misaligned:
        case Vehicle::DockSit::TooWide:
        case Vehicle::DockSit::TooFast: return;
    }
    /* The mass door ran inside dockSituation, so the parts surgery below only happens
       on a pair whose totals still fit in one Body. */
    Vehicle *b = s.b;
    const std::string bName = b->displayName();
    Vehicle::DockSnap snap;
    a->absorbShip(b, s.arm, s.target, &snap);
    a->dockTargetShip = nullptr;   // the intent is consumed by the dock
    a->dockTargetPort = nullptr;   // (both halves: re-arm and re-target on
    a->dockArmPort = nullptr;      //  a redock)
    /* #1039: keep the verdict, because it has just stopped being askable -- Go is the
       one answer the Docking window can never get by asking, the panel draws after the
       gate (#1040), and the next tick's answer is NoArm. Held by NAME: `b` is retired
       below, so there is nothing left to point at. */
    simWorld().dock_go_a = a->displayName();
    simWorld().dock_go_b = bName;
    simWorld().dock_go_at = 0.001 * (double)in.clock.logNowMs();   // the log clock: ticks under --sim-steps
    /* b's parts are already a's, so this frees the empty vessel -- and its hull
       leaves the Bullet world HERE, not at the sweep, or the ship that just
       swallowed it spends the next substep colliding with a ghost. */
    simWorld().retire(b);
    simToast(sink, view, in.clock.logNowMs() * 0.001, "Docked with %s", bName.c_str());
    /* cap= is the gate's own capture distance for this pair (#1152). snap=/turn= are how
       far #1153's weld pulled the DONOR's mated port. postgap=/postkink= are a fresh
       dockRead of the merged hull -- they catch the merge failing to deliver the motion
       it computed; -1 when the port centres coincide (no line to measure against). */
    const Vehicle::DockRead post = a->dockRead(s.arm, a, s.target);
    sink.printf("[dock] t=%.3f a=\"%s\" b=\"%s\" d=%.3f m cap=%.3f m v=%.3f m/s "
           "snap=%.3f m turn=%.2f deg postgap=%.3f m postkink=%.2f deg\n",
           simWorld().time, a->displayName().c_str(), bName.c_str(),
           s.read.faceGap, s.read.captureRange, s.read.relSpeed,
           snap.shift, snap.turn,
           post.measurable ? post.faceGap : -1.0,
           post.measurable ? (acosUnit(post.axisCosA) + acosUnit(post.axisCosB))
                             * 180.0 / std::numbers::pi : -1.0);
}

/* Stage: fire the active stage's decouplers. Each decoupler's child-side
   subtree comes off as a SEPARATE ship (extractSubtreeAsShip, not a delete)
   and joins the vehicle list. Decouplers fire shallowest-first. */
StageOutcome World::stageVehicle(Vehicle *a, const Inputs &in, Sink &sink, View &view) {
    using Out = StageOutcome;
    assert(roster != nullptr);   // ctor-wired; the name dedup below reads it
    if(a == nullptr || a->isEva()) { return Out::NoHull; }
    const int st = a->activeStage();

    // Staging needs the parts in the physics world: wake a railed ship first.
    if(a->onRails) {
        a->leaveRails(simWorld().time);
        if(simWorld().time_accel >= kRailsWarp) {
            simWorld().time_accel = 1;
            simToast(sink, view, in.clock.logNowMs() * 0.001, "Staging: left the rails, warp 1x");
        }
    }

    /* Refuse if any dropped part carries a crewed capsule -- crew are locked
       to the vessel. */
    const std::vector<Part *> dropped = a->droppedPartsAtStage(st);
    bool crewOnStage = false;
    for(Part *p : dropped) {
        if(p->def == nullptr || p->def->crew_capacity <= 0) { continue; }
        if(p->seatCount() > 0) { crewOnStage = true; }
    }
    if(crewOnStage) {
        sink.printf("[stage] t=%.1fs refused -- crew aboard the capsule (EVA them first)\n",
               simWorld().time);
        simToast(sink, view, in.clock.logNowMs() * 0.001, "Cannot stage -- EVA the capsule's crew out first");
        return Out::CrewRefused;
    }

    /* Chutes deploy BEFORE the decoupler extractions, while every part is
       still on this ship, so a chute riding a subtree about to drop deploys
       with it. One-shot. */
    const int chutes = a->deployChutes(st);
    if(chutes > 0) {
        sink.printf("[chute] t=%.1fs deployed %d chute(s) on stage %d\n",
               simWorld().time, chutes, st);
        simToast(sink, view, in.clock.logNowMs() * 0.001, "Chute deployed (%d)", chutes);
    }

    /* The decouplers on this stage (roots of the dropped subtrees), shallowest-first
       and tied depths in build order -- the order they come out of here is the order
       the split ships get named and listed, so it has to be reproducible (#540). */
    const std::vector<Part *> decs = a->stagedDecouplers(st);
    int ships = 0, parts = 0;
    /* A decoupler whose side turned out to be the whole ship, named. A separate flag
       rather than testing the label for emptiness: the loader lets a def have no name
       (shipdef.cpp), and a nameless def must not erase the refusal. */
    bool refused = false;
    std::string refusedPart;
    if(!decs.empty()) {
        /* De-dup a name against the live vehicles: first keeps the bare name, later
           get #2, #3. One rule for every ship-naming site (dedupVehicleName). */

        for(Part *d : decs) {
            // Name: the parent ship's name, qualified by the decoupler part.
            std::string base = a->displayName();
            const std::string qual = d->def->label();
            if(!qual.empty()) { base += " " + qual; }
            // A one-shot "slam" as the part separates; 0.4 sits it with the
            // engine hum (a transient reads louder than a steady loop).
            const std::string nm = dedupVehicleName(simWorld().vehicles, base, roster);
            Vehicle *out = a->extractSubtreeAsShip(d, nm, simWorld().time);
            if(out != nullptr) {
                simWorld().vehicles.push_back(out);       // the split subtree is its own vessel
                view.audio.playOnce("res/audio/qubodup-crash.wav", 0.4f);
                out->enterWorld();
                ships++;
                parts += (int)out->parts.size();
                continue;
            }
            /* Read the refusal off the extract instead of a second predicate: membership
               tells the two refusals apart. Gone from `a`: an earlier extract in this
               press carried the part off (#540's order) -- say nothing. Still aboard:
               this part is at the root -- the refusal a player can act on. */
            if(std::find(a->parts.begin(), a->parts.end(), d) == a->parts.end()) {
                continue;
            }
            refused = true;
            refusedPart = qual;
        }
    }
    /* Step the counter on every press, even a decoupler-less stage: a stage
       number with no decoupler must not wedge the lower ones out of reach. */
    a->advanceStage();
    /* Not "out of stages": name the part and say what is wrong with it. The log line
       scrolls, so the toast repeats the part -- the toast is the half a player reads. */
    auto refuseNote = [&]() {
        const std::string what = refusedPart.empty() ? std::string("(unnamed part)")
                                                    : refusedPart;
        sink.printf("[stage] t=%.1fs %s on stage %d cannot separate -- it is this ship's "
               "root part, so its side is the whole ship; now on stage %d of %d\n",
               simWorld().time, what.c_str(), st, a->activeStage(), a->numStages());
        simToast(sink, view, in.clock.logNowMs() * 0.001,
                 "Stage %d cannot separate -- %s is this ship's root part", st,
                 what.c_str());
    };
    if(ships > 0) {
        // Part windows index parts, which just shifted: drop them.
        dropPartWindowsFor(a);
        sink.printf("[stage] t=%.1fs dropped %d ship(s) / %d part(s); now on stage %d of %d\n",
               simWorld().time, ships, parts, a->activeStage(), a->numStages());
        simToast(sink, view, in.clock.logNowMs() * 0.001, "Staged -- dropped %d ship(s)", ships);
        if(refused) { refuseNote(); }   // a partial press still says which
        return Out::Staged;
    }
    if(refused) { refuseNote(); return Out::RootRefused; }
    sink.printf("[stage] t=%.1fs nothing left to separate\n", simWorld().time);
    /* Not a hang and not a failure: the counter stepped, so the lower stages are
       no further away than they were (#545 is the case where a fired decoupler is
       still listed and this keeps happening). A law that asked has its answer. */
    return Out::NothingSeparated;
}

const char *stageOutcomeName(StageOutcome o) {
    switch(o) {
        case StageOutcome::Staged:           return "staged";
        case StageOutcome::NothingSeparated: return "nothing separated";
        case StageOutcome::RootRefused:      return "refused (root seam)";
        case StageOutcome::CrewRefused:      return "refused (crew aboard)";
        case StageOutcome::NoHull:           return "no hull";
    }
    return "?";
}

/* The steps both endings ran as copies (#1558). One place: the copies had to move together on
   every change, and nothing but a bed was watching whether they did. */
EndingTally World::endFlight(Vehicle *v, FlightSummary &fs, bool bankScience, Career *science) {
    assert(sys != nullptr);                       // borrowed, ctor-wired: the crew path reads it
    assert(!bankScience || science != nullptr);   // the bank path is the only science reader
    fs.shipName = v->displayName();
    fs.log = v->flog;
    fs.end_t = simWorld().time;

    /* Harvest every experiment aboard -- the hull's parts and each seat's suit -- BEFORE the
       retire below frees them; recoverMany de-dups by key. A wreck empties the pockets here,
       which is what makes "not banked" true -- else crashing on purpose farms science. */
    std::vector<Experiment> findings;
    for(Part *p : v->parts) {
        findings.insert(findings.end(), p->experiments.begin(), p->experiments.end());
    }
    std::vector<Part *> afoot = vehicleSeats(v);
    for(Part *suit : afoot) {
        findings.insert(findings.end(), suit->experiments.begin(), suit->experiments.end());
        if(!bankScience) { suit->experiments.clear(); }
    }
    if(bankScience) {
        /* A recovery REUSES Game::flightSummary, and a loss writes `lost` into that same
           struct: slam a hull, fly the next one home, and the window reads "Ship lost!". */
        fs.lost = false;
        fs.lost_speed = 0.0;
        fs.lostExperiments = 0;
        fs.lostCrew = 0;
        std::map<std::string, double> bodyMult;
        for(TerrainBody *b : this->sys->bodies) { bodyMult[b->name] = b->science_mult; }
        const RecoverSummary rec = recoverMany(*science, findings, bodyMult, simWorld().time);
        fs.scienceGained = rec.gained;
        fs.repeatScience = rec.repeat;
        fs.newExperiments = rec.fresh;
    } else {
        fs.lostExperiments = (int)findings.size();
    }

    /* The crew come home: suits peel off to the launch pad before the ship dies (part.h: a
       kerbal is a Part at one place). */
    int carried = 0;
    for(Part *suit : afoot) {
        Part *cap = suit->container;
        if(cap != nullptr) { cap->removeSeat(suit); }
        // Counted AFTER the clear above and before returnCrew may delete the suit: this is
        // what the crew actually walk home with, so a wreck's 0 is a fact the bed can break.
        carried += (int)suit->experiments.size();
        // returnCrew unowns the suit and whatever its pockets hold.
        returnCrew(*this->sys, suit);
    }
    /* Retirement + the focus sweep are the CALLERS': recoverActive does them inline;
       loseVehicleToImpact's scene switch rides the pending-ending carrier (same frame --
       the flight scene cannot draw shipless). endFlight ends the flight, not buries it. */
    EndingTally t;
    t.crewHome = (int)afoot.size();
    t.carried = carried;
    t.findings = std::move(findings);
    return t;
}

/* #1553: the impact half of a mission's end, deliberately NOT recoverActive with a flag:
   the science is lost rather than banked, and the crew still come home -- a destroyed hull
   is not a dead crew, and the roster belongs to the career, not to the vessel. */
void World::loseVehicleToImpact(Vehicle *v, double speed, const Inputs &in, Sink &sink, View &view) {
    /* An EVA kerbal is a vehicle too, and this is not the model for killing one: there
       is no hull to lose and no summary to show. #1556 asks what an impact should cost. */
    if(v == nullptr || v->isEva()) { return; }
    /* A hull on rails has no body in the Bullet world and runs no ground forces, so no
       impact can name it. recoverActive's rails arm is live there (a grounded railed hull
       is a legal recovery); copied here it is a branch nothing reaches. */
    assert(!v->onRails);
    const bool wasActive = (v == simWorld().ship);
    const std::string name = v->displayName();
    FlightSummary fs;
    fs.lost = true;
    fs.lost_speed = speed;
    // The summary's SoI journal ends on the frame the hull died, not the last one
    // switchFrames happened to run.
    reobserveEndOfFlight(v, simWorld().time);
    const EndingTally t = endFlight(v, fs, false, nullptr);
    fs.lostCrew = t.crewHome;

    /* Retire NOW: the sim half and its "[vehicle] retired" row stay mid-tick, in
       today's order ahead of the [lost]/[science] rows. The uniform adapter half
       (part windows, planner, latches) defers to the frame-top sweep (#1685 3c). */
    simWorld().retire(v);

    if(t.crewHome > 0) {
        // `carried` is 0 for a wreck because endFlight empties the pockets -- if that clear
        // ever goes missing, this row says 1 and #1553-e goes red with it.
        sink.printf("[lost] %d crew returned to the roster from '%s' carrying %d finding(s)\n",
               t.crewHome, name.c_str(), t.carried);
    }
    sink.printf("[lost] t=%.1f vessel='%s' speed=%.2f experiments_lost=%d crew_home=%d "
           "active=%d\n",
           simWorld().time, name.c_str(), speed, fs.lostExperiments, t.crewHome,
           wasActive ? 1 : 0);
    if(!t.findings.empty()) {
        sink.printf("[science] %zu finding(s) lost with '%s' -- not banked\n",
               t.findings.size(), name.c_str());
        for(const Experiment &e : t.findings) {
            sink.printf("[science]   lost: %s%s\n", experimentName(e).c_str(),
                   measured(e).c_str());
        }
    }
    /* Only the hull you were FLYING ends a mission: the clock comes back (cancelAscent's
       rule, never up), and the summary rides the pending-ending carrier -- the scene
       switch runs the same frame in Game::runPendingEnding (#1685 B2). */
    if(wasActive) {
        if(simWorld().time_accel > 1) { simWorld().time_accel = 1; }
        simWorld().pendingEnding = fs;
    }
    fflush(stdout);
    simToast(sink, view, in.clock.logNowMs() * 0.001, "%s destroyed on impact", name.c_str());
}

/* Re-run SoI detection at an ending: switchFrames/railsTick run before the physics substeps,
   so a crossing in those (or while paused) leaves m_parent stale. Each ending reads the hull
   right after -- recover's grounded-at-home test, the loss's journal row -- so it goes first. */
void reobserveEndOfFlight(Vehicle *v, double time) {
    if(v->onRails) { v->railsTick(time, 0.0); } else { v->switchFrames(time); }
    v->flog.observe(time, v->m_parent ? v->m_parent->name : "");
}

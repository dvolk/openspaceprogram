// transferplanner.cpp -- game-side transfer planner (declared in
// transferplanner.h). The pure-math solver is in transfer.h.
#include "transferplanner.h"
#include "game.h"   // complete Game (the header only forward-declares it)

#include <algorithm>
#include <cassert>
#include <cmath>
#include <numbers>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace {
// Ship/target state lifted into the parent's INERTIAL frame -- the frame the
// transfer conic lives in.
struct InertialShip {
    Frame *inertial = nullptr;
    glm::dvec3 r = glm::dvec3(0.0), v = glm::dvec3(0.0);
    double mu_parent = 0.0;
};
InertialShip shipInertial(Game &g, const glm::dvec3 &com, const glm::dvec3 &vel) {
    Frame *sf = g.ship->frame;
    Frame *inertial = sf->getNonRotFrame();
    InertialShip s;
    s.inertial = inertial;
    s.r = sf->GetOrientRelTo(inertial) * com + sf->GetPositionRelTo(inertial);
    s.v = sf->GetOrientRelTo(inertial) * (vel + sf->GetStasisVelocity(com))
        + sf->GetVelocityRelTo(inertial);
    s.mu_parent = inertial->body->mu;
    return s;
}

// Period of the conic through (r, v) under mu (s); 0 if it is not closed.
// Works for a body or a ship, since both are Keplerian about the same parent.
double orbitalPeriod(const glm::dvec3 &r, const glm::dvec3 &v, double mu) {
    const double rl = glm::length(r);
    if(mu <= 0.0 || rl <= 0.0) { return 0.0; }
    const double energy = 0.5 * glm::dot(v, v) - mu / rl;
    if(energy >= 0.0) { return 0.0; }
    const double a = -mu / (2.0 * energy);
    return 2.0 * std::numbers::pi * std::sqrt(a * a * a / mu);
}

// One [porkchop] line per swept grid (the shape e2e/run.py parses). The swept
// range travels with the result: dv_min means nothing without the window it
// was the best inside.
void logPorkchop(double t_now, const std::string &target,
                 const PorkchopResult &res, double sweep_ms) {
    if(res.valid) {
        printf("[porkchop] t=%.1fs target=\"%s\" %dx%d "
               "dep=[%.0f,%.0f]s tof=[%.0f,%.0f]s "
               "dv_min=%.6g m/s dv_hi=%.6g m/s t_dep_min=%.6g s tof_min=%.6g s "
               "sweep=%.1f ms\n",
               t_now, target.c_str(), res.n_dep, res.n_tof,
               res.t_dep_lo, res.t_dep_hi, res.tof_lo, res.tof_hi,
               res.dv_min, res.dv_hi, res.t_dep_min, res.tof_min, sweep_ms);
    } else {
        printf("[porkchop] t=%.1fs target=\"%s\" no-solution "
               "dep=[%.0f,%.0f]s tof=[%.0f,%.0f]s sweep=%.1f ms\n",
               t_now, target.c_str(), res.t_dep_lo, res.t_dep_hi,
               res.tof_lo, res.tof_hi, sweep_ms);
    }
    fflush(stdout);
}

/* The grid as CSV for offline analysis: header of grid shape, axis ranges and
   argmin, then one row per ToF sample (ImPlot's ToF-major layout), NaN where no
   conic solved. Sim time is in the filename so a re-sweep cannot clobber the
   previous dump. */
void dumpPorkchop(const std::string &dir, const std::string &target,
                  double t_now, const PorkchopResult &res) {
    std::string safe;
    for(const char c : target) {
        safe += (std::isalnum((unsigned char)c) || c == '-' || c == '_') ? c : '_';
    }
    char tb[32];
    std::snprintf(tb, sizeof tb, "t%.0f", t_now);
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    const std::string path = dir + "/porkchop_" + safe + "_" + tb + "_"
        + std::to_string(res.n_dep) + "x" + std::to_string(res.n_tof) + ".csv";
    std::ofstream f(path);
    if(!f) {
        // Deliberately NOT tagged "[porkchop]": an e2e EXPECT on that tag must
        // not be satisfied by a failure line.
        printf("[porkchop-dump] FAILED: %s\n", path.c_str());
        fflush(stdout);
        return;
    }
    f.precision(9);   // set BEFORE the header, or the ranges print at 6 digits
    f << "# n_dep,n_tof,t_dep_lo,t_dep_hi,tof_lo,tof_hi,dv_min,t_dep_min,tof_min (s; m/s)\n"
      << "# " << res.n_dep << "," << res.n_tof << ","
      << res.t_dep_lo << "," << res.t_dep_hi << "," << res.tof_lo << ","
      << res.tof_hi << "," << res.dv_min << "," << res.t_dep_min << ","
      << res.tof_min << "\n";
    for(int j = 0; j < res.n_tof; j++) {
        for(int i = 0; i < res.n_dep; i++) {
            if(i) { f << ','; }
            f << res.total_dv[(size_t)j * res.n_dep + i];
        }
        f << '\n';
    }
    f.close();
    if(!f) {
        // Truncated (disk full, EIO): say so, don't leave a quiet partial.
        printf("[porkchop-dump] TRUNCATED: %s\n", path.c_str());
        fflush(stdout);
    }
}
} // namespace

TransferPlanner::TransferPlanner(Game &g) : g(&g) {
    /* #1243 flipped the player-facing default of xfer_compute to off, so the CLI
       has to say when a run wants planning: asking for the solution log, or naming
       the thing to solve for, IS asking for a plan. Without this the flag help
       would read "and tick a box in a window", and every case that reads the
       planner through --xfer-log would go quiet for a reason that has nothing to
       do with what it is pinning. */
    if(g.args.xfer_log || !g.args.transfer_target.empty()) { xfer_compute = true; }
}

TransferPlanner::TargetState TransferPlanner::targetState(
        const XferTarget &t, Frame *inertial) const {
    TargetState d;
    if(t.body) {
        Frame *tf = t.body->frame;
        d.r = tf->GetPositionRelTo(inertial);
        d.v = tf->GetVelocityRelTo(inertial);
        d.mu = t.body->mu;
        /* Capture "orbit" at the near-body shell edge: the LowOrbit/HighOrbit
           boundary, above the air on every body. Ask the frame for it rather
           than re-deriving datum + shellEdge -- the ship switches into THIS
           sphere, so the plan cannot disagree with it (the loader's derivation
           is pinned in tests/test_scenarios.cpp). r_cap is a RADIUS, so both
           the Transfer window and --xfer-log print its height off the datum
           (#405/#406). */
        assert(t.body->rot_frame != nullptr);
        d.r_cap = t.body->rot_frame->soi;
        if(tf->orb_ang_speed > 0.0) {
            // 3 target periods covers the min-dv point with margin.
            d.tof_max = 3.0 * (2.0 * std::numbers::pi / tf->orb_ang_speed);
        }
        d.capture = true;
        return d;
    }
    /* A vessel or an orbital station: a state pair about the focus body, so the
       plan ends at a rendezvous -- no mu, no capture shell, no r_cap. Both read
       the state the physics already maintains rather than re-deriving it, so a
       plan cannot disagree with what the player is looking at. */
    if(t.station) {
        /* The station's own bubble Frame (#850), clocked by the tree with the
           same instant the planner runs at. Its parent IS the body's inertial
           node -- which for a building node is what getNonRotFrame() walks to --
           so its velocity needs no COM offset and no stasis term: SetDrivenState
           already composed the origin's motion into root_vel, and the inertial
           parent spins at omega 0. */
        Frame *bf = t.station->frame;
        assert(bf != nullptr);   // attach_bubble_frame gives every orbital pad one
        d.r = bf->GetPositionRelTo(inertial);
        d.v = bf->GetVelocityRelTo(inertial);
    } else if(t.site) {
        /* Ground (#1243): not in orbit, and no arc to it, but it still has a
           state, and three consumers ask for one -- the map's mark, the
           you-target / target-you pair, and the Dock/HLS readout. An AIR platform
           has a bubble node parented on the body's rotating pose frame and clocked
           from the wind law, so the tree already carries its drift and the lift is
           the station's. A SURFACE pad has no node at all: it is static IN THE
           ROTATING FRAME, so its velocity there is zero and switchFrameState adds
           the co-rotation (#946's law for anything welded to the ground). Taking
           the spin from the frame instead of assuming a still target is what keeps
           a marker reading "220 m/s over the runway" rather than that plus 175 m/s
           of Kerbin underneath it. */
        if(t.site->driven()) {
            Frame *bf = t.site->frame;
            assert(bf != nullptr);   // a driven pose always gets a bubble node
            d.r = bf->GetPositionRelTo(inertial);
            d.v = bf->GetVelocityRelTo(inertial);
        } else {
            Frame *rf = t.site->parent->rot_frame;
            assert(rf != nullptr);
            switchFrameState(rf, inertial, t.site->origin(),
                             glm::dvec3(0.0), d.r, d.v);
        }
        // No conic about the body, so mu / r_cap / tof_max stay default: a ground
        // row is never solved for, swept, or given a period (plannable()).
        return d;
    } else {
        Frame *tsf = t.ship->frame;
        const glm::dvec3 tcom = t.ship->get_center_of_mass();
        const glm::dmat3 O = tsf->GetOrientRelTo(inertial);
        d.r = O * tcom + tsf->GetPositionRelTo(inertial);
        d.v = O * (t.ship->GetVel() + tsf->GetStasisVelocity(tcom))
            + tsf->GetVelocityRelTo(inertial);
    }
    // Neither kind has an orb_ang_speed to read, so scale the search by its own
    // conic. The 3-day default is nonsense for a 1-hour orbit (150 ToF samples
    // spread over days) and too tight for a co-orbital phasing window, which is
    // measured in target periods (#136).
    const double T = orbitalPeriod(d.r, d.v, inertial->body->mu);
    if(T > 0.0) { d.tof_max = 3.0 * T; }
    return d;
}

void TransferPlanner::selectTarget(const std::string &name, TargetKind kind) {
    // An empty name clears the selection whatever the kind says, which is what
    // the window's "none" row relies on.
    xfer_sel = TargetRef{name, kind};
    dropStaleTarget();
}

void TransferPlanner::selectTargetByName(const std::string &name) {
    // Last name match wins, as --transfer-target always resolved it: the list
    // is bodies, then vessels, then stations, so a vessel named after a body is
    // the one a test naming that string means to aim at. A tie here can only be
    // across KINDS -- within one kind the labels are unique for anything this
    // build spawns (dedupVehicleName on spawn, dedupBuildingName at placement,
    // #883) -- so the later kind wins and findTargetRow resolves a row of it.
    for(int i = 0; i < (int)xferTargets.size(); i++) {
        if(xferTargets[i].name == name) {
            xfer_sel = TargetRef{name, xferTargets[i].kind()};
        }
    }
    // A name-only request cannot know the kind, so an unresolved one is dropped
    // rather than left pending on a guess.
    if(xfer_sel.name != name) { xfer_sel = TargetRef(); }
    dropStaleTarget();
    /* This is the one row matcher that does not go through targetMatches (it
       picks the kind off the row rather than matching one), so pin that what it
       produces is something target() can find. If the row rules ever grow a
       term this function does not know about, --transfer-target would select a
       row the next rebuild clears -- a headless-only failure no case covers. */
    assert(xfer_sel.empty() || findTargetRow(xferTargets, xfer_sel) != nullptr);
}

const TransferPlanner::XferTarget *TransferPlanner::target() const {
    return findTargetRow(xferTargets, xfer_sel);
}

bool TransferPlanner::isTarget(const XferTarget &t) const {
    return targetMatches(t, xfer_sel);
}

void TransferPlanner::dropStaleTarget() {
    if(findTargetRow(xferTargets, xfer_sel) == nullptr) { xfer_sel = TargetRef(); }
}

void TransferPlanner::update(const glm::dvec3 &com, const glm::dvec3 &vel) {
    xferTargets.clear();
    if(g->ship == nullptr) {
        // No active ship: drop any stale target / plan (orbit-view boot).
        xfer_sel = TargetRef();
        dropSolve();
        pc_period = 0.0;
        return;
    }
    {
        TerrainBody *pb = g->ship->frame->body;
        for(auto *b : g->sys.bodies) {
            if(b->frame && b->frame->parent == pb->frame) {
                xferTargets.push_back({.name = b->name.c_str(), .body = b});
            }
        }
        /* Sibling vessels: Game::vehicles filtered to the subject's SoI body.
           Every entry is flyable -- a seated kerbal is a seat on its capsule's
           Part (part.h), never a target here. */
        for(auto *s : g->vehicles) {
            if(s != g->ship && s->m_parent == pb) {
                xferTargets.push_back({.name = s->displayName().c_str(), .ship = s});
            }
        }
        /* Orbital buildings of the same body (#873): a station is as flyable as
           a sibling vessel, and its pose law is a Kepler conic under the same
           mu, so the solver needs nothing new.
           The station the hull is standing IN stays a row, the way a vessel
           docked to you stays one: the last kilometre IS the feature. Dropping
           it here cleared the target at the BUBBLE EDGE -- ~9 km out for a 10 km
           bubble, because Vehicle::switchFrames enters the node on approach --
           and with the target went the burn marker, both relative-velocity
           markers, the map's Target plane and a swept porkchop grid, silently.
           p->frame is the load-bearing term, not the assert targetState() makes:
           a pad with no bubble node has no state to plan against.
           The row's name points INTO StaticBuilding::display_name, so it must
           not outlive its pad. Pads only die with their body, and every route
           that empties the tree rebuilds or clears these rows first: resetWorld
           -> resetForNewWorld, and a clock jump or system swap ->
           invalidateClockState -> dropTargets. update() rebuilds the list
           wholesale, so nothing here needs erasing by hand -- and a pad cannot
           be re-placed over a live row, since place_world_buildings is
           idempotent per body by instance id. */
        for(StaticBuilding *p : pb->pads) {
            if(p->orbital) {
                if(p->frame != nullptr) {
                    xferTargets.push_back({.name = p->display_name.c_str(),
                                           .station = p});
                }
                continue;
            }
            /* #1243: the rest of them -- a runway, a launch pad, a platform
               riding the wind -- are rows too, under GROUND. The reason is that a
               player asks "which strip am I flying to" ONCE, in the Target window;
               a second picker beside the Dock/HLS readout could only ever disagree
               with it. What used to keep these out was that they have no conic
               about the body, and that argument died in the same change: a row no
               longer OWES a Lambert arc (xfer_compute is off by default, and a
               ground row refuses it out loud even when on), it only owes a state --
               and standing on a spinning body is a state, which targetState()
               lifts through the rotating frame exactly as #946 does for anything
               welded to the ground. So a ground row buys the Dock/HLS readout, the
               map's mark and the relative-velocity pair, and answers "no plan".
               #884 stays open for the weather half: an air platform can be
               SELECTED now, but nobody can answer where it will be when you
               arrive, since it drifts with the zonal wind at tens of m/s
               (buildingair.h). Selecting one shows where it IS. */
            xferTargets.push_back({.name = p->display_name.c_str(), .site = p});
        }
        // --transfer-target wins over the window's combo on every rebuild.
        if(!g->args.transfer_target.empty()) {
            selectTargetByName(g->args.transfer_target);
            /* An unmatched name used to be indistinguishable from a request that
               worked: --transfer-target Duna from Kerbin orbit selects nothing,
               because the list built above is children of the ship's CURRENT
               parent plus sibling vessels, and the run then prints no plan, no
               grid and no reason. Name the miss and print what IS plannable --
               once per name, since this runs every frame. */
            if(xfer_sel.empty() && xfer_tgt_warned != g->args.transfer_target) {
                xfer_tgt_warned = g->args.transfer_target;
                /* "not a target", not "not plannable": since #1243 the list holds
                   rows that are targets and still cannot be planned to, so the old
                   word would read as if a runway had been left out on purpose. */
                printf("[xfer] --transfer-target \"%s\" is not a target here; this hull "
                       "can aim at:", g->args.transfer_target.c_str());
                for(const auto &t : xferTargets) { printf(" \"%s\"", t.name); }
                if(xferTargets.empty()) { printf(" nothing (no body, vessel, station or ground site shares this ship's SoI)"); }
                printf("\n");
                fflush(stdout);
            }
        } else {
            dropStaleTarget();
        }
    }

    // Drop a grid / plan swept for a DIFFERENT target. By identity: the index
    // moves whenever the list reshuffles, and treating that as a target change
    // would discard a grid the player swept for the very same ship. The identity
    // has to carry the kind too, or deleting the vessel "Mun" hands its grid and
    // its armed plan to the moon Mun.
    if(pc.valid && pc_target != xfer_sel) {
        pc.valid = false;
    }

    if(xfer_from_porkchop && xfer_plan_target != xfer_sel) {
        clearPorkchopPlan();
    }

    const XferTarget *t = target();
    if(t == nullptr) {
        /* dropSolve(), not just valid=false: xfer.frame only advances while a
           target is set, so re-picking the SAME target would clear no dirty term
           and leave the solution blank for up to 30 frames. */
        dropSolve();
    } else if(!xfer_compute || !t->plannable()) {
        /* A target is also just something to look at: its orbit is on the map
           and its plane is one of the map's planes. With planning off nothing
           solves, so the HUD burn marker, the map arc and the window's solution
           block all go quiet together -- and unstamped solve identities mean a
           stale solution cannot be drawn for a frame on the way back, nor a
           solve be skipped on the way forward (those terms are what make it
           dirty).
           A GROUND row lands on the same path even with planning ON (#1243): the
           arc would end inside the planet. The Target window says why instead of
           going quiet without a word, and everything a ground row IS selected for
           -- the Dock/HLS readout, the map's mark, the relative-velocity pair --
           needs no solve. */
        dropSolve();
        // The target's own period still feeds the porkchop range sliders, which
        // describe the target rather than a plan. Same 30-frame cadence as a
        // live solve: a scalar the sliders read is not worth a state lift on
        // every frame. A ground row has no period -- it is not falling around
        // anything -- so the sliders keep the last plannable target's.
        xfer.frame++;
        if(t->plannable() && xfer.frame - xfer.period_frame >= 30) {
            xfer.period_frame = xfer.frame;
            const InertialShip s1 = shipInertial(*g, com, vel);
            pc_period = targetState(*t, s1.inertial).tof_max / 3.0;
        }
    } else {
        xfer.frame++;
        const bool dirty = solve_is_stale(xfer, xfer_sel, g->ship, xfer_auto,
                                          xfer_tof_log, xfer.frame);
        if(dirty) {
            const InertialShip s1 = shipInertial(*g, com, vel);
            const TargetState d = targetState(*t, s1.inertial);
            // Scale for the porkchop range sliders: one target period, the
            // same quantity the auto range is built from (tof_max = 3 of
            // them), so the sliders' ends and the auto window cannot disagree.
            pc_period = d.tof_max / 3.0;
            xfer.period_frame = xfer.frame;   // the same lift, done

            TransferSolution sol;
            if(xfer_auto) {
                sol = planTransfer(s1.r, s1.v, d.r, d.v, s1.mu_parent,
                                   d.mu, d.r_cap, 60.0, d.tof_max, 150,
                                   d.capture);
            } else {
                const double tof = std::pow(10.0, xfer_tof_log);
                sol = planTransfer(s1.r, s1.v, d.r, d.v, s1.mu_parent,
                                   d.mu, d.r_cap, tof, tof, 1, d.capture);
            }

            xfer.sol = sol;
            xfer.valid = sol.valid;
            if(sol.valid) {
                // A dv delta carries no stasis term: it cancels in the difference.
                const glm::dmat3 O = g->ship->frame->GetOrientRelTo(s1.inertial);
                xfer.burn_dir = glm::transpose(O) * (sol.v_departure - s1.v);
            } else {
                xfer.burn_dir = glm::dvec3(0.0);
            }
            xfer.target = xfer_sel;
            xfer.subject = g->ship;
            xfer.auto_tof = xfer_auto;
            xfer.tof_log = xfer_tof_log;
            xfer.solved_frame = xfer.frame;
        }
    }

    // --xfer-log: the planner's current solution.
    if(g->args.xfer_log && t != nullptr && xfer_compute) {
        if(!t->plannable()) {
            /* A ground row has no solution to print, and a log that goes quiet
               about a target it was explicitly handed reads as a broken solver --
               the same silence the unmatched-name note above exists for. Say it
               once per selection, since this runs every frame. */
            if(xfer_ground_noted != t->name) {
                xfer_ground_noted = t->name;
                printf("[xfer] --xfer-log: \"%s\" stands on the ground; no arc to a "
                       "place that does not move\n", t->name);
                fflush(stdout);
            }
        } else if(g->logDue(kGateXfer, g->logClockMs(), g->orbit_log_interval_ms)) {
            const char *tn = t->name;
            /* A drawn or logged plan always belongs to the hull in control
               (#809): the solve stamps the subject and the subject term makes a
               change dirty on the spot, and whoever retires or swaps a hull drops
               the solve rather than waiting for the refresh tick. Assert it here,
               where the plan is printed with the hull's own name next to it -- the
               line used to name only the target, which is how a plan for the hull
               you left could travel through a log unnoticed. */
            assert(!xfer.valid || xfer.subject == g->ship);
            if(xfer.valid) {
                /* r_cap is the capture periapsis RADIUS around the target and
                   r_cap_asl the same point as a HEIGHT above its sea level
                   (#405). A solution with no capture burn prints neither. */
                char cap_s[96] = "";
                if(xfer.sol.r_cap > 0.0 && t->body != nullptr) {
                    const int n = snprintf(cap_s, sizeof cap_s,
                                           " r_cap=%.6g m r_cap_asl=%.6g m",
                                           xfer.sol.r_cap,
                                           xfer.sol.r_cap - t->body->seaLevelRadius());
                    assert(n > 0 && n < (int)sizeof cap_s);
                }
                printf("[xferlog] t=%.1fs target=\"%s\" ship=\"%s\" dv_dep=%.6g m/s "
                       "dv_cap=%.6g m/s total=%.6g m/s tof=%.6g s "
                       "v_inf=%.6g m/s%s "
                       "burn=[%.4f %.4f %.4f] retrograde=%d rev=%d\n",
                       g->time, tn, g->ship->displayName().c_str(), xfer.sol.dv_departure,
                       xfer.sol.dv_capture, xfer.sol.total_dv,
                       xfer.sol.tof, xfer.sol.v_inf, cap_s,
                       xfer.burn_dir.x, xfer.burn_dir.y,
                       xfer.burn_dir.z, xfer.sol.retrograde ? 1 : 0,
                       xfer.sol.revolutions);
            } else {
                printf("[xferlog] t=%.1fs target=\"%s\" ship=\"%s\" no-solution\n",
                       g->time, tn, g->ship->displayName().c_str());
            }
            fflush(stdout);
        }
    }
}

void TransferPlanner::clearPorkchopPlan() {
    if(!xfer_from_porkchop) { return; }
    xfer_from_porkchop = false;
    xfer_t_dep = 0.0;
    xfer_plan_target = TargetRef();
    xfer_auto = xfer_prev_auto;
    xfer_tof_log = xfer_prev_tof_log;
}

void TransferPlanner::dropTargets() {
    xferTargets.clear();
    xfer_sel = TargetRef();
}

void TransferPlanner::dropSolve() {
    xfer.valid = false;
    xfer.burn_dir = glm::dvec3(0.0);
    // Both identities go, not just the flag: a stamp left behind is what lets a
    // plan be read as current when the thing it was solved against changed
    // (#809), and -- with xfer.frame frozen while no target is set -- a stamp
    // left behind is also what lets a re-pick of the SAME target find nothing to
    // mark dirty and stay blank for a whole refresh tick.
    xfer.target = TargetRef();
    xfer.subject = nullptr;
}

void TransferPlanner::invalidateClockState() {
    // Clock jump or system swap: everything stamped against the old world is
    // stale. Clearing xferTargets also frees the old system's pointers.
    clearPorkchopPlan();
    pc.valid = false;
    dropSolve();
    dropTargets();
    /* Deliberately NOT pc_in_flight. A sweep that is queued or running still
       owes its continuation, and that continuation is the only other place the
       count clears -- so zeroing it here (which this used to) tells the window
       the sweep is over mid-flight: its "sweeping" line vanishes, Compute
       re-enables, and the player posts a SECOND grid on top of the first. The
       one caller that really does discard continuations -- installSystem's
       jobs.abort() -- zeroes it where that happens (game.cpp). */
}

void TransferPlanner::resetForNewWorld() {
    /* Replace the whole planner, then move the survivors onto the replacement.
       Building the fresh one first keeps the survivor list a single run of
       assignments: a field added to the class resets by default, and a field
       that must survive appears exactly once -- a save/restore pair would have
       to be edited in two places that nothing checks against each other.

       What survives, and why:
         xfer_compute, pcCustomDep/pcDepLo/Hi, pcCustomTof/pcTofLo/Hi
             the player's setup in the TARGET and Porkchop windows. The bounds
             are what the window seeded them with rather than what a sweep
             produced, so they are the player's, not the world's.
         pc_rev   a monotonic stamp, not world state. The window caches its
             heatmap in a program-lifetime static keyed by rev (gameui.cpp), so
             restarting at 0 makes the new game's first sweep look unchanged:
             no rebuild, the old game's pixels, and the assert after that block
             fires as soon as the new grid is a different size.
         pc_in_flight
             a sweep posted before the teardown still runs its continuation --
             only installSystem aborts jobs -- so it still owns a slot.

       Everything else names a Vehicle, a body, or a clock stamp in the world
       that is going away. */
    TransferPlanner fresh(*g);
    fresh.xfer_compute = xfer_compute;
    fresh.pcCustomDep = pcCustomDep;
    fresh.pcDepLo = pcDepLo;
    fresh.pcDepHi = pcDepHi;
    fresh.pcCustomTof = pcCustomTof;
    fresh.pcTofLo = pcTofLo;
    fresh.pcTofHi = pcTofHi;
    fresh.pc_rev = pc_rev;
    fresh.pc_in_flight = pc_in_flight;
    *this = std::move(fresh);
}

bool TransferPlanner::targetPlaneNormal(Frame *focus_inertial,
                                        glm::dvec3 &n_hat) const {
    if(focus_inertial == nullptr) { return false; }
    const XferTarget *t = target();
    if(t == nullptr) { return false; }
    // A grounded vessel's "conic" about the focus is the circle the ground draws
    // under it -- the body's own equator plane, which the Equatorial slot
    // already offers under an honest name.
    if(t->ship && t->ship->isGrounded()) { return false; }
    /* A GROUND row (#1243) is the same lie told from the other side: the point is
       welded to the surface, so cross(r, v) is the equator plane by construction.
       The row is on the map as a MARK, not as a plane to aim a transfer window at. */
    if(!t->plannable()) { return false; }
    // The same state lift the solver uses, so the plane the map shows cannot
    // disagree with the transfer planned to this target.
    const TargetState d = targetState(*t, focus_inertial);
    const glm::dvec3 h = glm::cross(d.r, d.v);
    const double hl = glm::length(h);
    if(hl <= 1e-9) { return false; }
    // An escaping target has no orbit to share a plane with. Only a body target
    // is on rails, so its conic is closed by construction; a vessel AND a station
    // (#873) are state pairs, so both must be asked.
    if(t->body == nullptr && orbitalPeriod(d.r, d.v, focus_inertial->body->mu) <= 0.0) {
        return false;
    }
    n_hat = h / hl;
    return true;
}

void TransferPlanner::porkchopCompute() {
    const XferTarget *t = target();
    // A ground row has no arrival conic to sweep over: every grid point would
    // end inside the planet (#1243).
    if(t == nullptr || !t->plannable()) { return; }
    // One sweep at a time: the window's button is disabled mid-sweep but the P
    // key is not, and a --porkchop-bench list can queue minutes of worker time
    // that abort() would then have to wait out.
    if(pc_in_flight > 0) { return; }

    // Snapshot ship/target state in the parent's INERTIAL frame -- the ONLY game
    // state read; the grid sweep is pure and runs on the background worker.
    const InertialShip s1 = shipInertial(*g, g->hud.view.pos, g->hud.view.vel);
    const TargetState d = targetState(*t, s1.inertial);

    double t_dep_lo, t_dep_hi;
    if(pcCustomDep) {
        t_dep_lo = pcDepLo; t_dep_hi = pcDepHi;
    } else {
        t_dep_lo = 0.0; t_dep_hi = d.tof_max / 3.0;
    }
    double tof_lo, tof_hi;
    if(pcCustomTof) {
        tof_lo = pcTofLo; tof_hi = pcTofHi;
    } else {
        tof_lo = 60.0; tof_hi = d.tof_max;
    }

    // Snapshot pure values only (no game refs) so the worker is safe to run.
    const glm::dvec3 r1 = s1.r, v1 = s1.v, r2 = d.r, v2 = d.v;
    const double mu_p = s1.mu_parent, mu_t = d.mu, r_cap = d.r_cap;
    /* --porkchop-bench sweeps several sizes off THIS one snapshot, so the grids
       differ only in resolution. Swept ascending; the live plot keeps the largest. */
    std::vector<int> sizes = g->args.porkchop_bench;
    // assign, not push_back: GCC 15 loses the buffer origin through the
    // unique/erase below and warns -Wfree-nonheap-object on push_back's growth
    // path -- which cannot run here, since sizes is empty so capacity is 0.
    // False positive (ASan-clean), but it was the tree's only warning.
    if(sizes.empty()) { sizes.assign(1, g->args.porkchop_n); }
    // A repeated size would redo identical work and rewrite the same CSV.
    std::sort(sizes.begin(), sizes.end());
    sizes.erase(std::unique(sizes.begin(), sizes.end()), sizes.end());
    const bool dump = !g->args.porkchop_dump.empty();
    // A bench sweep exists to be read, so it implies --porkchop-log.
    const bool log = g->args.porkchop_log || dump || !g->args.porkchop_bench.empty();
    const std::string dump_dir = g->args.porkchop_dump;
    const bool capture = d.capture;
    const std::string tname = t->name;
    // The kind travels with the name: a grid swept for the VESSEL "Mun" must not
    // be handed to the moon Mun if the vessel is deleted mid-sweep, and a grid
    // swept for a station must not slide onto either of them (#873).
    const TargetKind t_kind = t->kind();
    const double t_now = g->time;
    const int epoch = g->cache_epoch;      // drop the result if the world changes
    JobRunner *jobs = &g->jobs;           // stopping() is thread-safe (job.h)

    pc_in_flight++;
    g->jobs.post("Porkchop grid", [r1,v1,r2,v2,mu_p,mu_t,r_cap,
                                  t_dep_lo,t_dep_hi,tof_lo,tof_hi,
                                  sizes,capture,log,tname,t_kind,t_now,
                                  epoch,dump,dump_dir,jobs,this]()
                -> std::function<void()> {
        // Worker: PURE (no game state, GL, or imgui). shared_ptr because the
        // std::function continuation capture must be copyable, not moved.
        std::shared_ptr<PorkchopResult> res;
        for(const int n : sizes) {
            // abort()/join() drops QUEUED jobs but still joins the IN-FLIGHT
            // body, so a multi-grid sweep must notice the stop between grids or
            // it holds the main thread for its whole remaining runtime.
            if(jobs->stopping()) { break; }
            res.reset();   // the previous grid is done with; don't peak at 2
            const auto t0 = std::chrono::steady_clock::now();
            try {
                res = std::make_shared<PorkchopResult>(porkchopGrid(
                    r1,v1,r2,v2,mu_p,mu_t,r_cap,
                    t_dep_lo,t_dep_hi,tof_lo,tof_hi,
                    n,n,capture));
            } catch(const std::exception &e) {
                // JobRunner swallows it and skips the continuation -- which is
                // what clears pc_in_flight. Catching here keeps the "sweeping"
                // indicator from wedging the window.
                printf("[porkchop] sweep FAILED (%dx%d): %s\n", n, n, e.what());
                fflush(stdout);
                break;
            }
            const double ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t0).count();
            if(log) { logPorkchop(t_now, tname, *res, ms); }
            if(dump) { dumpPorkchop(dump_dir, tname, t_now, *res); }
        }
        // Main-thread continuation: publish the result, clear "sweeping".
        return [this, res, t_now, tname, t_kind, epoch]() {
            // Epoch bumped since posting: the grid is for the old world. Only
            // installSystem aborts jobs, so a teardown lets it land and drop
            // here. Drop before touching the target list -- a SHIP target list
            // was freed by the load (UAF risk).
            if(epoch != this->g->cache_epoch) {
                if(pc_in_flight > 0) { pc_in_flight--; }
                return;
            }
            /* Still the selected target? The sweep was posted for an identity,
               so ask the selection rather than a row number that has since
               moved (#392). The selection alone is the whole answer: retirement
               and rebuild both clear an identity that no longer resolves, so a
               selection that still matches this one names a live row. */
            const bool still_target = (TargetRef{tname, t_kind} == xfer_sel);
            if(still_target && res) {
                pc = std::move(*res);
                pc_computed_at = t_now;
                pc_rev++;   // the heatmap texture is a cache of pc; this invalidates it
                // Stamp the IDENTITY the sweep was for, not the index it landed
                // on: the list is rebuilt every frame, so a sibling ship joining
                // or leaving shifts the index while the vessel is the same, and
                // update() would drop a grid that is still exactly right.
                pc_target = TargetRef{tname, t_kind};
            }
            if(pc_in_flight > 0) { pc_in_flight--; }
        };
    });
}

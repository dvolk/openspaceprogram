// transferplanner.cpp -- game-side transfer planner (declared in
// transferplanner.h). The pure-math solver is in transfer.h.
#include "transferplanner.h"
#include "game.h"   // complete Game (the header only forward-declares it)
#include "system.h"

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
    Frame *sf = simWorld().ship->frame;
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
    /* #1243 flipped xfer_compute's player-facing default to off, so the CLI has
       to say when a run wants planning: --xfer-log or --transfer-target IS
       asking for a plan, and without this those cases go quiet for a reason
       unrelated to what they pin. */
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
        /* Capture "orbit" at the near-body shell edge: ask the frame for it
           rather than re-deriving datum + shellEdge, so the plan cannot
           disagree with the sphere the ship switches into (loader derivation
           pinned in tests/test_scenarios.cpp). r_cap is a RADIUS -- window and
           --xfer-log print its height off the datum (#405/#406). */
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
       the state physics already maintains, so a plan cannot disagree with what
       the player is looking at. */
    if(t.station) {
        /* The station's own bubble Frame (#850). Its parent IS the body's
           inertial node, so its velocity needs no COM offset and no stasis
           term: SetDrivenState composed the origin's motion into root_vel, and
           the inertial parent spins at omega 0. */
        Frame *bf = t.station->frame;
        assert(bf != nullptr);   // attach_bubble_frame gives every orbital pad one
        d.r = bf->GetPositionRelTo(inertial);
        d.v = bf->GetVelocityRelTo(inertial);
    } else if(t.site) {
        /* Ground (#1243): no arc to it, but three consumers still ask for a
           state (map mark, relvel pair, HSI window). An AIR platform's bubble
           node is clocked from the wind law, so the lift is the station's; a
           SURFACE pad has no node -- it is static IN THE ROTATING FRAME (zero
           velocity there, switchFrameState adds the co-rotation, #946). Taking
           the spin from the frame keeps a marker from adding the body's own
           rotation underneath it. */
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
    // conic: a fixed default is nonsense for a 1-hour orbit and too tight for a
    // co-orbital phasing window, which is measured in target periods (#136).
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
    // Last name match wins, as --transfer-target always resolved it: the list is
    // bodies, then vessels, then stations, so a vessel named after a body is the
    // one a test naming that string means to aim at. A tie can only cross KINDS
    // -- within one kind the labels are unique for what this build spawns
    // (dedupVehicleName, dedupBuildingName, #883).
    for(int i = 0; i < (int)xferTargets.size(); i++) {
        if(xferTargets[i].name == name) {
            xfer_sel = TargetRef{name, xferTargets[i].kind()};
        }
    }
    // A name-only request cannot know the kind, so an unresolved one is dropped
    // rather than left pending on a guess.
    if(xfer_sel.name != name) { xfer_sel = TargetRef(); }
    dropStaleTarget();
    /* The one row matcher that does not go through targetMatches (it picks the
       kind off the row rather than matching one), so pin that what it produces
       target() can find: if the row rules ever grow a term this misses,
       --transfer-target selects a row the next rebuild clears -- a headless-only
       failure no case covers. */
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
    if(simWorld().ship == nullptr) {
        // No active ship: drop any stale target / plan (orbit-view boot).
        xfer_sel = TargetRef();
        dropSolve();
        pc_period = 0.0;
        return;
    }
    {
        TerrainBody *pb = simWorld().ship->frame->body;
        for(auto *b : g->sys.bodies) {
            if(b->frame && b->frame->parent == pb->frame) {
                xferTargets.push_back({.name = b->name.c_str(), .body = b});
            }
        }
        /* Sibling vessels: World::vehicles filtered to the subject's SoI body.
           Every entry is flyable -- a seated kerbal is a seat on its capsule's
           Part (part.h), never a target here. */
        for(auto *s : simWorld().vehicles) {
            if(s != simWorld().ship && s->m_parent == pb) {
                xferTargets.push_back({.name = s->displayName().c_str(), .ship = s});
            }
        }
        /* Orbital buildings of the same body (#873): a station is as flyable as
           a sibling vessel, so the solver needs nothing new. The station the
           hull is standing IN stays a row -- the last kilometre IS the feature;
           dropping it cleared the target at the BUBBLE EDGE. p->frame is the
           load-bearing term: a pad with no bubble node has no state.
           Row names point INTO StaticBuilding::display_name, so rows must not
           outlive their pads -- every route that empties the tree rebuilds or
           clears these rows first. */
        for(StaticBuilding *p : pb->pads) {
            if(p->orbital) {
                if(p->frame != nullptr) {
                    xferTargets.push_back({.name = p->display_name.c_str(),
                                           .station = p});
                }
                continue;
            }
            /* #1243: the rest are rows too, under GROUND -- the player asks
               "which strip am I flying to" ONCE, in the Target window. A row no
               longer OWES a Lambert arc, only a state (standing on a spinning
               body is one; targetState() lifts it as #946 does for anything
               welded to the ground), so a ground row buys the HSI window, map
               mark and relvel pair and answers "no plan". #884 stays open: an
               air platform can be SELECTED but nobody can say where it will be
               on arrival. */
            xferTargets.push_back({.name = p->display_name.c_str(), .site = p});
        }
        // --transfer-target wins over the window's combo on every rebuild.
        if(!g->args.transfer_target.empty()) {
            selectTargetByName(g->args.transfer_target);
            /* An unmatched name used to be indistinguishable from a request that
               worked: the list built above is children of the ship's CURRENT
               parent plus sibling vessels, so a miss printed no plan, no grid
               and no reason. Name the miss and print what IS plannable -- once
               per name, since this runs every frame. */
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

    // Drop a grid / plan swept for a DIFFERENT target -- by identity, since the
    // row index moves whenever the list reshuffles. The identity carries the
    // kind too, or deleting the vessel "Mun" hands its grid and its armed plan
    // to the moon Mun.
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
        /* Planning off: a target is also just something to look at -- its orbit
           and plane stay on the map while nothing solves, and the HUD burn
           marker, map arc and window's solution block go quiet together. The
           unstamped solve identities are what keep a stale solution from being
           drawn on the way back and a solve from being skipped on the way
           forward.
           A GROUND row lands on the same path even with planning ON (#1243):
           the arc would end inside the planet. The Target window says why;
           everything a ground row IS selected for needs no solve. */
        dropSolve();
        // The target's period still feeds the porkchop range sliders (they
        // describe the target, not a plan), on the same 30-frame cadence. A
        // ground row has no period, so the sliders keep the last plannable
        // target's.
        xfer.frame++;
        if(t->plannable() && xfer.frame - xfer.period_frame >= 30) {
            xfer.period_frame = xfer.frame;
            const InertialShip s1 = shipInertial(*g, com, vel);
            pc_period = targetState(*t, s1.inertial).tof_max / 3.0;
        }
    } else {
        xfer.frame++;
        const bool dirty = solve_is_stale(xfer, xfer_sel, simWorld().ship, xfer_auto,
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
                const glm::dmat3 O = simWorld().ship->frame->GetOrientRelTo(s1.inertial);
                xfer.burn_dir = glm::transpose(O) * (sol.v_departure - s1.v);
            } else {
                xfer.burn_dir = glm::dvec3(0.0);
            }
            xfer.target = xfer_sel;
            xfer.subject = simWorld().ship;
            xfer.auto_tof = xfer_auto;
            xfer.tof_log = xfer_tof_log;
            xfer.solved_frame = xfer.frame;
        }
    }

    // --xfer-log: the planner's current solution.
    if(g->args.xfer_log && t != nullptr && xfer_compute) {
        if(!t->plannable()) {
            /* A ground row has no solution to print, and silence about a target
               the log was explicitly handed reads as a broken solver. Say it
               once per selection -- this runs every frame. */
            if(xfer_ground_noted != t->name) {
                xfer_ground_noted = t->name;
                printf("[xfer] --xfer-log: \"%s\" stands on the ground; no arc to a "
                       "place that does not move\n", t->name);
                fflush(stdout);
            }
        } else if(simWorld().logDue(kGateXfer, g->logClockMs(), simWorld().orbit_log_interval_ms)) {
            const char *tn = t->name;
            /* A drawn or logged plan always belongs to the hull in control
               (#809): the subject term dirties on the spot, and whoever retires
               or swaps a hull drops the solve rather than waiting for the
               refresh tick. Assert it where the plan prints with the hull's own
               name next to it. */
            assert(!xfer.valid || xfer.subject == simWorld().ship);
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
                       simWorld().time, tn, simWorld().ship->displayName().c_str(), xfer.sol.dv_departure,
                       xfer.sol.dv_capture, xfer.sol.total_dv,
                       xfer.sol.tof, xfer.sol.v_inf, cap_s,
                       xfer.burn_dir.x, xfer.burn_dir.y,
                       xfer.burn_dir.z, xfer.sol.retrograde ? 1 : 0,
                       xfer.sol.revolutions);
            } else {
                printf("[xferlog] t=%.1fs target=\"%s\" ship=\"%s\" no-solution\n",
                       simWorld().time, tn, simWorld().ship->displayName().c_str());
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
    // Both identities go, not just the flag: a stamp left behind reads a changed
    // solve as current (#809), and a re-pick of the SAME target would find
    // nothing to mark dirty for a whole refresh tick.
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
    /* Deliberately NOT pc_in_flight: a queued or running sweep still owes its
       continuation, which is the only other place the count clears. Zeroing it
       here tells the window the sweep is over mid-flight -- "sweeping" vanishes,
       Compute re-enables, and the player posts a SECOND grid on top of the
       first. installSystem's jobs.abort() zeroes it where that actually
       happens (game.cpp). */
}

void TransferPlanner::resetForNewWorld() {
    /* Replace the whole planner, then move the survivors onto the replacement:
       building the fresh one first keeps the survivor list a single run of
       assignments, so a field added resets by default and a field that must
       survive appears exactly once. What survives: the player's window setup
       (xfer_compute, the pcCustom* ranges -- the player's, not the world's),
       pc_rev (a monotonic stamp; the window caches its heatmap in a
       program-lifetime static keyed by rev, so restarting at 0 shows the old
       game's pixels) and pc_in_flight (a sweep posted before the teardown still
       runs its continuation -- only installSystem aborts jobs). Everything else
       names a Vehicle, a body, or a clock stamp in the world going away. */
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
    // assign, not push_back: GCC 15 warns -Wfree-nonheap-object on push_back's
    // growth path through the unique/erase below -- a false positive (ASan-clean)
    // that was the tree's only warning.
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
    const double t_now = simWorld().time;
    const int epoch = g->cache_epoch;      // drop the result if the world changes
    JobRunner *jobs = &g->jobs;           // stopping() is thread-safe (job.h)

    pc_in_flight++;
    /* The grid the player just asked for, same as the surface map (#1657): at the default
       0.0 this queues behind every Terrain job, so a P press at boot answers seconds late. */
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
            /* Still the selected target? Ask the selection, not a row number
               that has since moved (#392): retirement and rebuild both clear an
               identity that no longer resolves, so a selection still matching
               this one names a live row. */
            const bool still_target = (TargetRef{tname, t_kind} == xfer_sel);
            if(still_target && res) {
                pc = std::move(*res);
                pc_computed_at = t_now;
                pc_rev++;   // the heatmap texture is a cache of pc; this invalidates it
                // Stamp the IDENTITY the sweep was for, not the index it landed
                // on: the list is rebuilt every frame, so a sibling ship joining
                // or leaving shifts the index while the vessel is the same, and
                // update() would drop a grid still exactly right.
                pc_target = TargetRef{tname, t_kind};
            }
            if(pc_in_flight > 0) { pc_in_flight--; }
        };
    }, kPrioInteractive);
}

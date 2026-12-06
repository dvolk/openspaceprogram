// transferplanner.h -- game-side transfer planner: target selection + solver
// cache. Everything here is per-world, so resetForNewWorld() replaces *this
// (#346); a forgotten field resets by default rather than leaking the last game.
#pragma once

#include <algorithm>
#include <cassert>
#include <cmath>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <SDL3/SDL.h>
#include <glm/glm.hpp>

#include "transfer.h"   // TransferSolution, PorkchopResult

struct Game;
struct TerrainBody;
struct Frame;
class Vehicle;
class StaticBuilding;

/* Part of identity: one label can name a body and a vessel. GROUND is a
   building on the focus body -- selectable, but no arc can be aimed at it, and
   plannable() answers exactly that (#1243). */
enum class TargetKind { body, ship, station, ground };

// Kind's own word for the log, spelled once so printers and CHECKs agree.
inline const char *kindName(TargetKind k) {
    switch(k) {
        case TargetKind::body: return "body";
        case TargetKind::ship: return "ship";
        case TargetKind::station: return "station";
        case TargetKind::ground: return "ground";
    }
    assert(false);
    return "?";
}

/* Identity, not row: xferTargets is rebuilt every frame, so a row number is
   only this frame's address and a reshuffle would silently retarget (#276).
   Kind is part of it, because a vessel may be named after a body. */
struct TargetRef {
    std::string name;
    TargetKind kind = TargetKind::body;
    bool empty() const { return name.empty(); }
    bool operator==(const TargetRef &o) const { return name == o.name && kind == o.kind; }
    bool operator!=(const TargetRef &o) const { return !(*this == o); }
};

class TransferPlanner {
public:
    struct XferTarget {
        /* All defaulted: kind() asserts exactly one is set, so an all-null row
           would deref null without asserts. */
        const char *name = nullptr;
        TerrainBody *body = nullptr;      // body target (capture available)
        Vehicle *ship = nullptr;          // ship target (intercept only)
        StaticBuilding *station = nullptr; // orbital: plans like a ship (#873)
        StaticBuilding *site = nullptr;    // ground: never solved (#1243)
        // Exactly one pointer is set, and that IS the kind -- no tag to disagree.
        TargetKind kind() const {
            if(body != nullptr) { return TargetKind::body; }
            if(ship != nullptr) { return TargetKind::ship; }
            if(station != nullptr) { return TargetKind::station; }
            assert(site != nullptr);
            return TargetKind::ground;
        }
        // Every consumer that could solve, sweep, log or ask for a plane.
        bool plannable() const { return kind() != TargetKind::ground; }
    };

    /* Game is a pointer because *this is replaced. --xfer-log and
       --transfer-target are explicit requests, so they switch planning on
       (#1243); defined in the .cpp (args lives in Game). */
    explicit TransferPlanner(Game &g);

    // Per-frame: rebuild rows, recompute on change or every 30 frames, log.
    void update(const glm::dvec3 &com, const glm::dvec3 &vel);

    // Post the grid sweep to the worker; never blocks the frame.
    void porkchopCompute();

    /* TARGET window's "Compute transfer", off by default (#1243): a Lambert run
       every 30 frames is real cost. Off, the selection stays but the burn
       marker, arc, solution block and --xfer-log go quiet; a grid still sweeps
       and "Send best" turns planning back on. */
    bool xfer_compute = false;

    /* Unit normal of the target's orbit about the ship's host body, in that
       body's inertial frame, for uiRefPlane. False with no target or one not in
       orbit (a grounded vessel traces a surface circle). */
    bool targetPlaneNormal(Frame *focus_inertial, glm::dvec3 &n_hat) const;

    // Drop a "Send best" plan and restore the prior ToF mode. No-op if none.
    void clearPorkchopPlan();

    /* Forget the plan and its identity stamps; selection and knobs stay. A plan
       is a pair of states, so dropping either owner must not trust the 30-frame
       refresh. Clearing the stamps forces a re-solve. */
    void dropSolve();

    // Clock jump or system swap: drop every stamp against the old world.
    void invalidateClockState();

    /* World replaced (title, new game, load): replace *this and move the
       survivors (player setup + two world-independent stamps). */
    void resetForNewWorld();

    /* A row's state in the focus body's inertial frame, plus what a solve needs
       from the KIND. tof_max is three target periods. The ONE state lift --
       solver, map plane and HUD relvel all read it. */
    struct TargetState {
        glm::dvec3 r = glm::dvec3(0.0), v = glm::dvec3(0.0);
        double mu = 0.0;
        double r_cap = 0.0;
        double tof_max = 3.0 * 86400.0;
        bool capture = false;
    };
    // `inertial`: the focus body's non-rotating node, as the ship's own state is.
    TargetState targetState(const XferTarget &t, Frame *inertial) const;

    /* Select by identity ("" clears). Must NOT rebuild xferTargets: the Target
       window calls this inside its row loop and a rebuild would invalidate the
       iteration. */
    void selectTarget(const std::string &name, TargetKind kind);

    /* Name alone, LAST match (bodies, then vessels, then stations), so a vessel
       beats a same-named body. Labels are unique within a kind for what this
       build spawns (#883), though a hand-edited save can collide vessels. */
    void selectTargetByName(const std::string &name);

    std::vector<XferTarget> xferTargets;
    // The selection is the only thing remembered; rows are rebuilt each refresh.
    TargetRef xfer_sel;
    // The already-reported miss, held by name; update() runs every frame.
    std::string xfer_tgt_warned;
    // Likewise the note that a selected GROUND row has no solution (#1243).
    std::string xfer_ground_noted;
    /* Selected row in the current list, or null -- a pointer so no index can
       drift (#392). "Current" is the last-built list. */
    const XferTarget *target() const;
    // The combo asks by identity, not row.
    bool isTarget(const XferTarget &t) const;
    bool xfer_auto = true;                     // auto min-dv ToF vs pinned
    float xfer_tof_log = (float)std::log10(3600.0); // log10(s), the pinned ToF
    struct Solve {
        TargetRef target;     // compare with the live selection; never index
        /* IDENTITY only, never dereference: the hull can die, so its owner
           calls dropSolve() instead of leaving a stamp that reads fresh for a
           hull later allocated at the same address (#809). */
        Vehicle *subject = nullptr;
        bool auto_tof = true;
        double tof_log = -1.0;
        int frame = 0;          // per-frame counter while a target is set
        int solved_frame = -1000000; // xfer.frame at last recompute
        /* Keeps refreshing while planning is off -- pc_period describes the
           TARGET, on the solve's 30-frame cadence. */
        int period_frame = -1000000;
        bool valid = false;
        TransferSolution sol;
        glm::dvec3 burn_dir = glm::dvec3(0.0); // render-frame burn direction
    } xfer;

    // Last porkchopCompute() result.
    PorkchopResult pc;
    // The identity the grid was swept for -- not a row index, which moves.
    TargetRef pc_target;
    // P: one-shot compute request (events.cpp sets, the state pass consumes).
    bool pc_compute_requested = false;
    int pc_in_flight = 0; // posted, not landed ("sweeping")
    // Bumped whenever pc CONTENTS change (the sweep continuation), so the
    // window redraws; invalidating pc leaves it alone.
    int pc_rev = 0;
    // Custom dep/ToF ranges in seconds; off = auto.
    bool   pcCustomDep = false;
    float  pcDepLo = 0.0f;
    float  pcDepHi = 0.0f;
    bool   pcCustomTof = false;
    float  pcTofLo = 60.0f;
    float  pcTofHi = 0.0f;
    /* Target's own period about the parent (s), 0 if unclosed. The porkchop
       sliders scale by it -- months for a planet, longer for phasing. */
    double pc_period = 0.0;
    /* ToF ceiling: max(9 target periods, one week). The solver searches three,
       the sliders go to nine; one definition (#255). */
    double xfer_tof_ceiling() const {
        const double period = pc_period > 0.0 ? pc_period : 86400.0;
        const double nine = 9.0 * period;
        return nine > 604800.0 ? nine : 604800.0;
    }
    double pc_computed_at = 0.0;
    // "Send best": absolute departure time; dropped on target change.
    bool   xfer_from_porkchop = false;
    double xfer_t_dep = 0.0;   // s (sim clock)
    // Which target the armed plan is for -- see pc_target.
    TargetRef xfer_plan_target;
    // Saved before "Send best" pinned the ToF; clearPorkchopPlan restores it.
    bool   xfer_prev_auto = true;
    float  xfer_prev_tof_log = (float)std::log10(3600.0);

private:
    Game *g;

    /* Drop rows but not clock-stamped state. A row's name points INTO the
       object it names, so it must not outlive it (fleet death goes through
       Game::dropVehicleRefs; teardown through resetForNewWorld). */
    void dropTargets();

    // Drop a selection whose target is gone, or it names a later namesake.
    void dropStaleTarget();
};

/* resetForNewWorld() replaces *this, so a reference or const member would
   silently delete assignment. */
static_assert(std::is_move_assignable_v<TransferPlanner>,
              "TransferPlanner must stay assignable: resetForNewWorld() replaces it");

/* Textual identity: kind included, since a body, vessel and station can share
   a label. Safe because every death clears a selection that no longer
   resolves. */
inline bool targetMatches(const TransferPlanner::XferTarget &t, const TargetRef &ref) {
    return !ref.empty() && t.name == ref.name && t.kind() == ref.kind;
}

// The row an identity names, or null; empty names nothing.
inline const TransferPlanner::XferTarget *findTargetRow(
        const std::vector<TransferPlanner::XferTarget> &rows, const TargetRef &ref) {
    if(ref.empty()) { return nullptr; }
    for(const TransferPlanner::XferTarget &t : rows) {
        if(targetMatches(t, ref)) { return &t; }
    }
    return nullptr;
}

/* Erase the rows whose ship is `v`: a name points into the Vehicle, so a
   surviving row makes a scan read freed memory (#276/case 243). The selection
   resolves to null rather than sliding up (#392). */
inline void eraseShipTargetRows(std::vector<TransferPlanner::XferTarget> &rows,
                                Vehicle *v) {
    std::erase_if(rows, [v](const TransferPlanner::XferTarget &t) {
        return t.ship == v;
    });
}

/* Is the cached solve the answer for what the player is looking at? Pure, so
   tests pin the dirty set without a Game. Identity terms dirty on the spot;
   the 30-frame term is a refresh tick (both orbits move). Every new term goes
   in the stamp, this signature and the call site. */
inline bool solve_is_stale(const TransferPlanner::Solve &s, const TargetRef &sel,
                           const Vehicle *subject, bool auto_tof, double tof_log,
                           int frame) {
    return s.target != sel
        || s.subject != subject
        || s.auto_tof != auto_tof
        || std::fabs(s.tof_log - tof_log) > 1e-12
        || frame - s.solved_frame >= 30;
}

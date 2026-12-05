// transferplanner.h -- game-side transfer planner: TARGET-window selection +
// min-dv solver cache. Pure math is in transfer.h.
//
// Everything remembered belongs to one world (rows hold Vehicle*, solves are
// stamped against its orbits), so the planner holds a Game POINTER and
// resetForNewWorld() replaces *this (#346). New fields reset by default:
// forgetting one loses a grid, it does not leak the last game.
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

// Planner is a MEMBER of Game; forward-declare to avoid a cycle.
struct Game;
struct TerrainBody;
struct Frame;
class Vehicle;
class StaticBuilding;

/* What a row names, hence what a plan against it means. Part of identity
   (TargetRef): one label can name a body and a vessel. GROUND (#1243) is a
   building ON the focus body -- selectable, but no arc can be aimed at it;
   plannable() answers exactly that. */
enum class TargetKind { body, ship, station, ground };

/* Kind's own word, for the log -- spelled once so printers and CHECKs cannot
   drift from the enum. An armed docking port is NOT a TargetKind: marker only,
   no row or identity (src/render.cpp names that case for itself). */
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

/* A target the player holds on to, by IDENTITY not row: xferTargets is rebuilt
   every frame, so a row number is only this frame's address and a vessel added
   or removed silently retargets the window, grid and armed plan (#276). Kind is
   part of the identity: a vessel may be named after a body. */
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
        /* Defaulted like the pointers: kind() asserts exactly one is set, so an
           all-null row would dereference null in a build without asserts. The
           row sites setting all five fields by name-slot keep that unreachable. */
        const char *name = nullptr;
        TerrainBody *body = nullptr;      // body target (capture available)
        Vehicle *ship = nullptr;          // ship target (intercept only)
        /* An ORBITAL building (#873): a state pair about the same body, so it
           plans like a ship. */
        StaticBuilding *station = nullptr;
        /* A building ON the focus body, not orbiting it (#1243): flown AT (HSI,
           map mark, relvel pair) but never solved -- a conic aimed at a point on
           the ground ends in the ground. */
        StaticBuilding *site = nullptr;
        /* Exactly one pointer is set, and that IS the kind -- derived, so a tag
           cannot disagree with the row. */
        TargetKind kind() const {
            if(body != nullptr) { return TargetKind::body; }
            if(ship != nullptr) { return TargetKind::ship; }
            if(station != nullptr) { return TargetKind::station; }
            assert(site != nullptr);
            return TargetKind::ground;
        }
        /* Can an arc be aimed at this row? Every consumer that could solve,
           sweep, log or ask for a plane (Lambert, porkchop sweep, target period,
           --xfer-log, targetPlaneNormal) asks this instead of re-deriving it. */
        bool plannable() const { return kind() != TargetKind::ground; }
    };

    /* Game is a POINTER: resetForNewWorld() replaces *this. A run that ASKS
       about transfers switches planning on (#1243) -- --xfer-log and
       --transfer-target are explicit requests, so flipping the default off
       would silently silence them. Defined in the .cpp (args lives in Game). */
    explicit TransferPlanner(Game &g);

    // Per-frame: rebuild the target list, recompute on input change or every
    // 30 frames, fire the --xfer-log.
    void update(const glm::dvec3 &com, const glm::dvec3 &vel);

    // Post the grid sweep to the background worker; never blocks the frame.
    void porkchopCompute();

    /* TARGET window's "Compute transfer", OFF by default (#1243): a Lambert run
       every 30 frames is a real cost and most flights never want a burn. Off,
       nothing solves -- the selection stays (orbit/plane still on the map) but
       the burn marker, arc, solution block and --xfer-log go quiet. A porkchop
       grid sweeps regardless; "Send best" turns planning back on. gameui.cpp
       tells the player why there is no plan. */
    bool xfer_compute = false;

    /* Unit normal of the target's orbit about the ship's host body, in that
       body's INERTIAL frame (where the orbit map and conics live), so it feeds
       uiRefPlane directly. False with no target or one not in orbit (n_hat
       untouched): a grounded vessel traces a surface circle, not an orbit. */
    bool targetPlaneNormal(Frame *focus_inertial, glm::dvec3 &n_hat) const;

    // Drop a "Send best" plan and restore the prior ToF mode. No-op if none.
    void clearPorkchopPlan();

    /* Forget the cached plan and its identity stamps; selection and knobs stay.
       A plan is a pair of states, so whoever drops the active hull or its world
       calls this instead of trusting the 30-frame refresh. Clearing the stamps
       (not just `valid`) forces the next update() to re-solve. */
    void dropSolve();

    // Clock jump or system swap: drop every stamp against the old world.
    void invalidateClockState();

    /* World replaced (quit-to-title, new game, load): replace *this with a
       fresh one and move the survivors across -- the player's setup plus two
       stamps that outlive a world (listed in the definition). Called from
       Game::clearEphemeralState, so all three routes get it. */
    void resetForNewWorld();

    /* What a row is made of, in the focus body's INERTIAL frame (where transfer
       conics live) plus what a solve needs from the KIND: a body carries its mu
       and capture shell, a ship/station a bare state pair. tof_max comes from
       three target periods. The ONE place a target's state is lifted -- solver,
       map Target plane slot and HUD relvel markers all read it. */
    struct TargetState {
        glm::dvec3 r = glm::dvec3(0.0), v = glm::dvec3(0.0);
        double mu = 0.0;
        double r_cap = 0.0;
        double tof_max = 3.0 * 86400.0;
        bool capture = false;
    };
    // `inertial`: the focus body's non-rotating node -- the node the ship's own
    // state is lifted into.
    TargetState targetState(const XferTarget &t, Frame *inertial) const;

    /* Select by IDENTITY ("" clears), resolved against the current list. Kind is
       part of the identity (a body and a vessel can share a label). Must NOT
       rebuild xferTargets: the Target window calls this inside its own row loop
       and a rebuild would reallocate mid-iteration. Rebuilding belongs to
       update(). */
    void selectTarget(const std::string &name, TargetKind kind);

    /* Select by name alone, taking the LAST match: bodies, then vessels, then
       stations, so a vessel beats a same-named body. The CLI's shape (no row to
       click). Labels are unique within a kind for what this build SPAWNS
       (#883), but a hand-edited save can still collide two vessels -- save.cpp
       restores names verbatim. */
    void selectTargetByName(const std::string &name);

    std::vector<XferTarget> xferTargets;
    /* The selection is an IDENTITY and the only thing remembered: rows are
       rebuilt each refresh, so a stored row number re-points at another vessel
       the moment a sibling docks/undocks/boards (#276). dedupVehicleName's
       " #N" suffix is a player-caused rename, not a reshuffle they did not. */
    TargetRef xfer_sel;
    /* The --transfer-target name whose miss is already reported; update() runs
       every frame, so without this an unmatched name prints every frame. The
       NAME is held so a second bad name still gets its answer. */
    std::string xfer_tgt_warned;
    /* Likewise the --xfer-log note that a selected GROUND row has no solution
       (#1243); silence would read as a broken solver. */
    std::string xfer_ground_noted;
    /* Selected row in the CURRENT list, or null. Readers take a pointer so no
       index can drift out of step with a rebuild (#392). "Current" means built
       last: paint and tick paths can read the previous frame's list. */
    const XferTarget *target() const;
    // Does this row name the selection? The combo asks by identity, not row.
    bool isTarget(const XferTarget &t) const;
    bool xfer_auto = true;                     // auto min-dv ToF vs pinned
    float xfer_tof_log = (float)std::log10(3600.0); // log10(s), the pinned ToF
    struct Solve {
        TargetRef target;     // solve's owner: xfer.valid can outlive the
                              // selection by a frame, so compare this with the
                              // live selection; never index the list with it
        /* The SUBJECT the solve was computed from (#809): a plan is a pair of
           states, not a target. IDENTITY only, never dereference -- it can
           outlive the hull, so whoever retires or replaces a hull drops the
           solve via dropSolve() rather than leaving the stamp to read as fresh
           for a hull allocated at the same address later. */
        Vehicle *subject = nullptr;
        bool auto_tof = true;
        double tof_log = -1.0;
        int frame = 0;          // per-frame counter while a target is set
        int solved_frame = -1000000; // xfer.frame at last recompute
        /* xfer.frame at the last pc_period lift. pc_period describes the TARGET
           (porkchop range sliders scale by it), not a plan, so it keeps
           refreshing while planning is off -- on the solve's 30-frame cadence. */
        int period_frame = -1000000;
        bool valid = false;
        TransferSolution sol;
        glm::dvec3 burn_dir = glm::dvec3(0.0); // render-frame burn direction
    } xfer;

    // Last porkchopCompute() result.
    PorkchopResult pc;   // valid when pc.valid
    /* Identity the current grid was swept for -- NOT the row index, which moves
       on reshuffle and would throw away a still-valid grid. Exact as the
       selection, or a deleted vessel hands its grid to a body of the same name. */
    TargetRef pc_target;
    // P: one-shot compute request (events.cpp sets, the state pass consumes).
    bool pc_compute_requested = false;
    int pc_in_flight = 0; // jobs posted but not landed (window shows "sweeping")
    // Bumped whenever pc is replaced (only writer: the sweep's continuation);
    // the window redraws its heatmap off this. CONTENTS only -- pc invalidation
    // leaves rev alone. Not pc_computed_at: same-instant POSTs share that stamp
    // and the second grid would never reach the screen.
    int pc_rev = 0;
    // Custom dep/ToF ranges; off = auto range (see Porkchop window). Seconds.
    bool   pcCustomDep = false;
    float  pcDepLo = 0.0f;
    float  pcDepHi = 0.0f;
    bool   pcCustomTof = false;
    float  pcTofLo = 60.0f;
    float  pcTofHi = 0.0f;
    // Target's own period about the shared parent (s), 0 if not on a closed
    // orbit. The porkchop range sliders scale by this -- months for a planet,
    // longer for a co-orbital phasing leg; no fixed ceiling fits both.
    double pc_period = 0.0;
    /* ToF ceiling the UI offers: max(9 target periods, one week). The auto
       sweep and default grid search three (tof_max) and the porkchop sliders
       go to nine, so this covers every cell a plan can be armed from. One
       definition because the two slider paths must not disagree (#255). */
    double xfer_tof_ceiling() const {
        const double period = pc_period > 0.0 ? pc_period : 86400.0;
        const double nine = 9.0 * period;
        return nine > 604800.0 ? nine : 604800.0;
    }
    double pc_computed_at = 0.0;
    // "Send best": absolute departure time to count down to. Dropped on target change.
    bool   xfer_from_porkchop = false;
    double xfer_t_dep = 0.0;   // s (sim clock)
    // Which target the armed plan is for -- see pc_target.
    TargetRef xfer_plan_target;
    // Saved before "Send best" pinned the ToF; clearPorkchopPlan restores it.
    bool   xfer_prev_auto = true;
    float  xfer_prev_tof_log = (float)std::log10(3600.0);

private:
    Game *g;

    /* Drop the rows, leaving anything clock-stamped alone. A row's name points
       INTO the object it names (a Vehicle's displayName storage, or
       StaticBuilding::display_name for a station row, #873), so a row must not
       outlive it or anything scanning between rebuilds reads freed names.
       Fleet death erases rows via Game::dropVehicleRefs; teardown arrives
       through resetForNewWorld. */
    void dropTargets();

    /* Drop a selection whose target is gone: leaving it would have it name
       whichever vessel later takes that name. Called on every rebuild and by
       both select paths. */
    void dropStaleTarget();
};

/* resetForNewWorld() replaces *this, so the class must stay assignable; a
   reference or const member (a Game& field, say) silently deletes assignment
   and the replace would fail to compile somewhere far from here. */
static_assert(std::is_move_assignable_v<TransferPlanner>,
              "TransferPlanner must stay assignable: resetForNewWorld() replaces it");

/* Does a row name this identity? Kind is part of the answer: a body, a vessel
   and a station can share a label. The compare is TEXTUAL, so a retired name
   can be reused later -- safe only because every death clears a selection that
   no longer resolves; an identity never outlives its object. */
inline bool targetMatches(const TransferPlanner::XferTarget &t, const TargetRef &ref) {
    return !ref.empty() && t.name == ref.name && t.kind() == ref.kind;
}

/* The row an identity names in `rows`, or null. An empty identity names
   nothing: "target gone" and "no target" are the same answer everywhere, and
   the no-target case skips the list walk. */
inline const TransferPlanner::XferTarget *findTargetRow(
        const std::vector<TransferPlanner::XferTarget> &rows, const TargetRef &ref) {
    if(ref.empty()) { return nullptr; }
    for(const TransferPlanner::XferTarget &t : rows) {
        if(targetMatches(t, ref)) { return &t; }
    }
    return nullptr;
}

/* Erase the rows whose ship is `v`: a row's name points INTO the Vehicle, so a
   row outliving it makes anything scanning the list read freed memory
   (#276/case 243). The selection needs no reset -- it resolves to null once its
   row is gone rather than sliding onto the row that moved up (#392). */
inline void eraseShipTargetRows(std::vector<TransferPlanner::XferTarget> &rows,
                                Vehicle *v) {
    std::erase_if(rows, [v](const TransferPlanner::XferTarget &t) {
        return t.ship == v;
    });
}

/* Is the cached solve still the answer for what the player is looking at? Pure
   function, out of update() so tests can pin the dirty set without a Game.
   IDENTITY terms dirty on the spot; `frame - solved_frame` is a refresh tick,
   not a staleness claim -- both orbits move under an unchanged plan, so it
   re-solves anyway. Every new term goes in three places: the stamp, this
   signature, the call site. */
inline bool solve_is_stale(const TransferPlanner::Solve &s, const TargetRef &sel,
                           const Vehicle *subject, bool auto_tof, double tof_log,
                           int frame) {
    return s.target != sel
        || s.subject != subject
        || s.auto_tof != auto_tof
        || std::fabs(s.tof_log - tof_log) > 1e-12
        || frame - s.solved_frame >= 30;
}

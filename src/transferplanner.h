// transferplanner.h -- the game-side transfer planner: the TARGET window's
// target selection + the min-dv solver cache. Pure math is in transfer.h.
//
// LIFETIME. Almost everything the planner remembers belongs to the game it
// plans in: the target rows hold Vehicle*, the solve and the grid are stamped
// against two particular orbits, and a "Send best" plan counts down to an
// absolute departure time. So the object is REPLACEABLE -- it holds a Game
// POINTER rather than a reference for exactly that reason, and
// resetForNewWorld() swaps in a fresh one (#346). What survives is the
// player's own setup, listed in one place there. A new field therefore resets
// by default, which is the safe direction to fail in: forgetting one loses a
// grid, not a leftover from the game that just ended.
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

/* What kind of thing a row names, and therefore what a plan against it means.
   Part of the IDENTITY (TargetRef) because the same label can name two of them:
   a vessel may be named after a body, and a station after either.
   GROUND (#1243) is a building standing ON the focus body -- runway, launch pad,
   balloon platform. One selection to rule them all was the ask: the player picks
   the strip in the TARGET window and the Dock/HLS readout takes over. What makes
   it a different kind is not whether it can be SELECTED but whether an arc can be
   aimed at it, which is what plannable() answers. */
enum class TargetKind { body, ship, station, ground };

/* The kind's own word, for the log. Spelled once so a printer and a CHECK
   cannot drift apart from what the enum says (the frame.h refPlaneName
   pattern). An armed docking port is NOT a TargetKind: it has no row and no
   identity, only a marker -- src/render.cpp names that case for itself. */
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

/* A target the player holds on to, by identity rather than by row: xferTargets
   is rebuilt from scratch every frame, so a row number is only this frame's
   address -- a vessel being added or deleted silently retargets the window, the
   swept grid and an armed plan (issue #276). The kind is part of the identity
   because a vessel may be named after a body, and the list shows both. */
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
        /* Defaulted like the pointers: an all-null row is a row that names
           nothing, and kind() asserts one pointer is set -- in a build without
           asserts it would answer "ground" and targetState() would dereference
           null, so the row sites setting all five fields by name-slot is what
           keeps this unreachable. */
        const char *name = nullptr;
        TerrainBody *body = nullptr;      // body target (capture available)
        Vehicle *ship = nullptr;          // ship target (intercept only)
        /* An ORBITAL building (#873): a state pair about the same body, so it
           plans like a ship. */
        StaticBuilding *station = nullptr;
        /* A building that stands ON the focus body instead of orbiting it
           (#1243): a runway, a launch pad, a platform riding the wind. It is in
           the list to be flown AT -- the Dock/HLS readout, the map's mark, the
           relative-velocity pair -- and never to be solved for: a conic aimed at
           a point on the ground ends in the ground. */
        StaticBuilding *site = nullptr;
        /* Exactly one pointer is set, and that IS the kind -- derived rather
           than stored, so a tag cannot disagree with the row it describes. */
        TargetKind kind() const {
            if(body != nullptr) { return TargetKind::body; }
            if(ship != nullptr) { return TargetKind::ship; }
            if(station != nullptr) { return TargetKind::station; }
            assert(site != nullptr);
            return TargetKind::ground;
        }
        /* Can an arc be aimed at this row? Every consumer that could solve, sweep,
           log, or ask for a plane asks this instead of re-deriving the reason: the
           Lambert path, the porkchop sweep, the target's own period, --xfer-log and
           targetPlaneNormal() all have nothing to say about a strip of ground. */
        bool plannable() const { return kind() != TargetKind::ground; }
    };

    /* A POINTER, not a reference: resetForNewWorld() replaces *this wholesale.
       A run that ASKS about transfers gets planning switched on (#1243):
       --xfer-log prints the solution and --transfer-target names what to solve
       for, so either flag is an explicit request for a plan. Flipping the
       player default off without this would silently silence every case that
       reads the planner through those flags, and the flag's help would have to
       say "and tick a box in a window". Defined in the .cpp: Game is only
       forward-declared here, and args lives inside it. */
    explicit TransferPlanner(Game &g);

    // Per-frame: rebuild the target list, recompute on input change or every
    // 30 frames, fire the --xfer-log.
    void update(const glm::dvec3 &com, const glm::dvec3 &vel);

    // Post the grid sweep to the background worker; never blocks the frame.
    void porkchopCompute();

    /* The TARGET window's "Compute transfer". Off, NOTHING solves: the target
       stays selected (its orbit is on the map, and its plane is one of the
       map's planes) but the burn marker, the map arc, the solution block and
       --xfer-log all go quiet together, and no Lambert run happens. A porkchop
       grid is still an explicit request in its own window, so it sweeps
       regardless; "Send best" turns planning back on because the plan needs it.
       OFF by default (#1243): a Lambert run every 30 frames is a real cost
       whether or not anyone is looking, and most flights never want a burn --
       selecting a target to watch its orbit should not buy a solve and a burn
       arrow nobody asked for. The window says why there is no plan rather than
       going quiet without a word (gameui.cpp). */
    bool xfer_compute = false;

    /* Unit normal of the selected target's orbit about the body the ship
       orbits, in that body's INERTIAL frame -- the frame the orbit map and the
       ship's own conic live in, so it feeds uiRefPlane directly. False (n_hat
       untouched) with no target, or one that is not in orbit: a grounded vessel
       traces a surface circle, not an orbit, and passing its plane off as the
       target's would be a lie. */
    bool targetPlaneNormal(Frame *focus_inertial, glm::dvec3 &n_hat) const;

    // Drop a "Send best" plan and restore the prior ToF mode. No-op if none.
    void clearPorkchopPlan();

    /* Forget the cached plan -- and its two identity stamps -- without touching
       the selection or the player's knobs. A plan is a pair of states, so it
       dies when either half does: whoever drops the active hull (a switch, a
       retirement, a load) or the world it was solved in calls this rather than
       trusting the 30-frame refresh to notice. Clearing the stamps rather than
       only `valid` is what makes the next update() re-solve instead of waiting
       for the tick, and it is what stops a plan stamped for a hull that no
       longer exists from reading as the current one. */
    void dropSolve();

    // Clock jump or system swap: drop every stamp against the old world.
    void invalidateClockState();

    /* The world was replaced -- quit-to-title, a new game, a load. Replace the
       whole planner with a fresh one and move the survivors across: the player's
       own setup plus two stamps that outlive a world. The definition lists them
       and says why each one survives; the point of doing it here rather than
       field by field is that a new member resets by default, so forgetting one
       loses a grid rather than leaking the last career's into the next.
       Called from Game::clearEphemeralState, so all three routes get it. */
    void resetForNewWorld();

    /* What a row is made of, in the focus body's INERTIAL frame -- the frame
       the transfer conic lives in -- plus what a solve needs to know about the
       KIND: a body carries its mu and the capture shell to dip into, while a
       ship or a station is a bare state pair (intercept, no capture burn). Both
       set their own tof_max from three target periods, which is what scales the
       auto sweep and the porkchop range sliders (pc_period).
       The ONE place a target's state is lifted: the solver, the map's Target
       plane slot and the HUD relative-velocity markers all read this, so a
       target cannot have two different states inside one frame. */
    struct TargetState {
        glm::dvec3 r = glm::dvec3(0.0), v = glm::dvec3(0.0);
        double mu = 0.0;
        double r_cap = 0.0;
        double tof_max = 3.0 * 86400.0;
        bool capture = false;
    };
    /* `inertial` is the focus body's non-rotating node -- the same node the
       ship's own state is lifted into. */
    TargetState targetState(const XferTarget &t, Frame *inertial) const;

    /* Select by IDENTITY ("" clears), resolving against the current list so the
       caller sees this frame's index. `kind` is part of the identity: the list
       can hold a body and a vessel under one name, and the combo shows a row for
       each. This must NOT rebuild xferTargets: the Target window calls it from
       inside its own loop over the rows, so a rebuild would reallocate the
       vector mid-iteration. Rebuilding belongs to update(), and retirement
       erases rows through Game::dropVehicleRefs. */
    void selectTarget(const std::string &name, TargetKind kind);

    /* Select by name alone, taking the LAST match -- the list is bodies, then
       vessels, then stations, so a vessel wins over a body of the same name and
       a station over both. This is the CLI's shape, where there is no row to
       click. A tie here can only cross KINDS: within one kind the labels are
       unique for anything this build SPAWNS (dedupVehicleName on spawn,
       buildings.h:dedupBuildingName at placement, #883). It is not enforced on
       load -- save.cpp restores ship names verbatim -- so a hand-edited save can
       still hold two vessels under one name, which is the same collision a
       layer down. */
    void selectTargetByName(const std::string &name);

    std::vector<XferTarget> xferTargets;
    /* The selection is an IDENTITY and it is the ONLY thing remembered: the row
       it happens to name is resolved on demand through target(). xferTargets is
       rebuilt from scratch each refresh, so a stored row number re-points at
       another vessel the moment a sibling docks, undocks, is removed or boards
       -- the map's transfer plane, the burn marker and the TARGET block would
       all follow it with no player action. A name is only stable while names
       are, but dedupVehicleName's " #N" suffix is a rename the player caused,
       not a reshuffle they did not. */
    TargetRef xfer_sel;
    /* The --transfer-target name whose miss has already been reported. update()
       runs every frame, so without this an unmatched name would print on every
       one; holding the NAME means a second bad name still gets its answer. */
    std::string xfer_tgt_warned;
    /* Likewise the --xfer-log note that a selected GROUND row has no solution to
       print (#1243). Silent would read as a broken solver, which is the same
       complaint the miss above answers. */
    std::string xfer_ground_noted;
    /* The selected row in the CURRENT list, or null. One scan of a list that is
       already in cache, so every reader takes a pointer and there is no index
       left to keep in step with a rebuild (#392). "Current" means whatever was
       built last: the ship view reads it during a paint and the tick paths read
       it when they retire a vehicle, both before update() rebuilds, so their
       list may be the previous frame's. */
    const XferTarget *target() const;
    /* Does this row name the selection? The combo highlights a row, so it asks
       by identity rather than by row number. */
    bool isTarget(const XferTarget &t) const;
    bool xfer_auto = true;                     // auto min-dv ToF vs pinned
    float xfer_tof_log = (float)std::log10(3600.0); // log10(s), the pinned ToF
    struct Solve {
        TargetRef target;     // the target the solve was computed FOR (the
                              // solve's owner: xfer.valid can outlive the
                              // selection by a frame, so compare this with the
                              // live selection instead of trusting valid alone
                              // -- and never use it to index the list)
        /* And the SUBJECT it was computed from (#809). The target has always been
           in the dirty set; the ship was not, so switching to another of your
           vessels that orbits the same body kept the old plan for up to 30 frames
           -- the map drew the NEW ship's position with the OLD ship's departure
           velocity, and the TARGET block printed a dv belonging to the hull you
           left. A plan is a pair of states, not a target.
           IDENTITY ONLY, never dereference: like every other Vehicle* the planner
           holds, this can outlive the hull, so whoever retires or replaces a hull
           drops the solve through dropSolve() rather than leaving the stamp to be
           "same address, still fresh" for a hull allocated later. */
        Vehicle *subject = nullptr;
        bool auto_tof = true;
        double tof_log = -1.0;
        int frame = 0;          // per-frame counter while a target is set
        int solved_frame = -1000000; // xfer.frame at last recompute
        /* xfer.frame at the last pc_period lift. pc_period describes the TARGET
           (the porkchop range sliders scale by it), not a plan, so it keeps
           refreshing while planning is off -- on the same 30-frame cadence a
           solve uses, rather than a state lift every frame. */
        int period_frame = -1000000;
        bool valid = false;
        TransferSolution sol;
        glm::dvec3 burn_dir = glm::dvec3(0.0); // render-frame burn direction
    } xfer;

    // Last porkchopCompute() result.
    PorkchopResult pc;   // valid when pc.valid
    /* The identity the current grid was swept for -- an IDENTITY, not the index
       it happened to hold: the index moves when the list reshuffles, and treating
       that as a target change would throw away a grid for the same vessel. It has
       to be as exact as the selection itself, or a deleted vessel hands its grid
       to a body of the same name. */
    TargetRef pc_target;
    // P: one-shot compute request (events.cpp sets, the state pass consumes).
    bool pc_compute_requested = false;
    int pc_in_flight = 0; // jobs posted but not landed (window shows "sweeping")
    // Bumped whenever pc is replaced (only writer: the sweep's continuation).
    // The window redraws its heatmap off this, so a grid merely still on screen
    // costs nothing per frame. Covers CONTENTS only: target change / clock jump
    // invalidate pc but leave rev alone, safe because the window returns before
    // its texture block when !pc.valid. NOT pc_computed_at: that is g.time at
    // POST time, so sweeps posted in the same sim instant share a stamp and the
    // second grid never reaches the screen.
    int pc_rev = 0;
    // Custom dep/ToF ranges; off = auto range (see Porkchop window). Seconds.
    bool   pcCustomDep = false;
    float  pcDepLo = 0.0f;
    float  pcDepHi = 0.0f;
    bool   pcCustomTof = false;
    float  pcTofLo = 60.0f;
    float  pcTofHi = 0.0f;
    // The current target's own period about the shared parent (s), 0 if it is
    // not on a closed orbit. The porkchop range sliders scale by this: the
    // interesting window for a planet is months, for a co-orbital phasing leg
    // longer still, and no fixed ceiling fits both.
    double pc_period = 0.0;
    /* The ToF ceiling the UI offers for the current target: nine target periods,
       never below the week the range sliders used to stop at. The auto sweep and
       a default grid search three of them (tof_max), and the porkchop range
       sliders let a grid go to nine, so nine covers every cell a plan can be
       armed from. One definition because the Target window's manual ToF slider and
       the porkchop range sliders must not disagree (issue #255). */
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
       INTO the thing it names: a Vehicle's displayName() storage (its own `name`,
       or the suit profile's for a walking kerbal) or, for a station row (#873),
       StaticBuilding::display_name -- and its pointer IS that object, so the rows
       must not outlive it: update() rebuilds the list every refresh, but anything
       scanning it in between -- the TARGET block, the map's transfer plane, the
       relvel marker -- reads freed names. A Game teardown gets here through
       resetForNewWorld, which replaces the list empty; a fleet death erases its
       rows through Game::dropVehicleRefs, and a pad only ever dies with its body,
       which no route does before this has run. */
    void dropTargets();

    /* Drop a selection whose target is gone: a deleted target takes it with it,
       and leaving the identity would have it name whichever vessel later takes
       that name. Called on every rebuild and by both select paths. */
    void dropStaleTarget();
};

/* resetForNewWorld() replaces *this, so assignment has to exist. A reference or
   const member -- the Game& this class used to hold -- silently deletes it, and
   the call would then fail to compile a long way from here. */
static_assert(std::is_move_assignable_v<TransferPlanner>,
              "TransferPlanner must stay assignable: resetForNewWorld() replaces it");

/* Does a row name this identity? A body, a vessel and a station can share a
   name and the combo lists a row for each, so the kind is part of the answer.
   The compare is TEXTUAL (TargetRef::name is a copy), so a match means the same
   label and kind, not the same object: dedupVehicleName keeps labels unique
   among LIVE vehicles, so a retired name can be reused later. That is safe only
   because every death clears a selection that no longer resolves -- an identity
   is never carried across its object's lifetime. Station labels are made unique
   where buildings are placed (buildings.h:dedupBuildingName, #883), so two
   stations never collapse onto one identity; a body and a station may still
   share a label, which is what the kind term is for. */
inline bool targetMatches(const TransferPlanner::XferTarget &t, const TargetRef &ref) {
    return !ref.empty() && t.name == ref.name && t.kind() == ref.kind;
}

/* The row an identity names in `rows`, or null. An empty identity names nothing,
   which is what makes "the target is gone" and "there is no target" the same
   answer everywhere it is asked -- and keeps the common no-target case from
   walking the list at all. */
inline const TransferPlanner::XferTarget *findTargetRow(
        const std::vector<TransferPlanner::XferTarget> &rows, const TargetRef &ref) {
    if(ref.empty()) { return nullptr; }
    for(const TransferPlanner::XferTarget &t : rows) {
        if(targetMatches(t, ref)) { return &t; }
    }
    return nullptr;
}

/* Erase the rows whose ship is `v`. A row's name points INTO the Vehicle, so
   the row cannot outlive it: anything that scans the list before the next
   rebuild reads freed memory (issue #276 / case 243). Nothing else needs to be
   reset -- the selection is an identity, so it resolves to null once its row is
   gone rather than sliding onto whichever row moved up (#392). */
inline void eraseShipTargetRows(std::vector<TransferPlanner::XferTarget> &rows,
                                Vehicle *v) {
    std::erase_if(rows, [v](const TransferPlanner::XferTarget &t) {
        return t.ship == v;
    });
}

/* Is the cached solve still the answer for what the player is looking at? Out of
   update() as a pure function so the dirty SET can be pinned without a Game
   (tests/test_hooks.cpp) -- which is how #809 got caught: the target identity has
   been in this set since #276, but the SUBJECT hull never was, so switching to
   another of your own vessels around the same body kept drawing the plan (and the
   burn billboard built from it) for the hull you left, for up to 30 frames.
   The IDENTITY terms (target, subject) dirty on the spot; `frame - solved_frame`
   is a refresh tick, not a staleness claim: a plan nothing changed still
   re-solves, because both orbits move under it. The ToF tolerance is the one the
   window always had: its source is a float, so in play the term fires on a real
   slider move (a float ULP is ~2.4e-7, far above this) and never on noise.
   Every new term has to be added in three places -- the stamp, this signature and
   the call site -- which is why the set lives here rather than inline. */
inline bool solve_is_stale(const TransferPlanner::Solve &s, const TargetRef &sel,
                           const Vehicle *subject, bool auto_tof, double tof_log,
                           int frame) {
    return s.target != sel
        || s.subject != subject
        || s.auto_tof != auto_tof
        || std::fabs(s.tof_log - tof_log) > 1e-12
        || frame - s.solved_frame >= 30;
}

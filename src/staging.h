// staging.h -- VAB staging analysis: per-stage delta-v and TWR, fuel links (asparagus) included.

#pragma once

#include <cassert>
#include <cstdint>
#include <string>
#include <vector>

#include "shipdef.h"   // BuildShip, PartDef, ResourceType

// One row of the staging table (a stage-number period, flight order).
struct StageRow {
    int stage = 1;
    double deltaV = 0.0;     // m/s, vacuum
    double minTWR = 0.0;     // TWR at ignition (heaviest)
    double maxTWR = 0.0;     // TWR at the drop (lightest)
    double massStart = 0.0;  // kg, at ignition
    double massEnd = 0.0;    // kg, at the drop
    int engines = 0;         // rocket engines firing
    bool drops = false;      // separates parts (vs a pure burn)
};

/* Per-part seeding, for staging a ship that EXISTS rather than one being authored
   (#948): a flight Vehicle's tanks are partly drained and its crew rides the hull.
   Index-aligned with ship.parts; an empty member keeps the as-designed figure.
   The split is the caller's: dryKg + fuelKg must equal the mass the ship really
   carries for that part, so weigh it with stagingPropellantMask. */
struct StagingSeed {
    std::vector<double> fuelKg;
    std::vector<double> dryKg;
};

// Simulate the staged burn of `ship` against surface gravity `g` (0 skips TWR).
// `exhaust_scale` scales thrust only, never the fuel burn. Without `seed`, tanks
// start FULL -- the VAB's question.
// Rows are the labels that separate something PLUS the lowest, whether or not it
// separates: the walk spans minStage..maxStage and skips a label with nothing to
// separate, so the HIGHEST label gets no row unless it carries a decoupler.
std::vector<StageRow> computeStaging(const BuildShip &ship, double g,
                                     double exhaust_scale = 1.0,
                                     const StagingSeed &seed = {});

/* The build grouped by authored label, ASCENDING: which parts ride each label and what
   they answer to at a press (the StageRole bits, shipdef.h). Parts inside a label keep
   build order (parent before child); reading the groups back-to-front gives the press
   order, because the counter starts at the highest label. A label no press can reach
   (the lowest) is still a group: the parts are there, and the view has to say so. */
struct StagingLabel {
    int stage = 1;
    unsigned responds = 0u;   // stageRoles() OR'd over the group; 0 = nothing answers
    std::vector<int> parts;   // indices into ship.parts, build order
};
std::vector<StagingLabel> stagingLabels(const BuildShip &ship);

/* Where the press counter stands relative to `stage` for a build whose labels run
   `lo`..`hi` (a StagingLabel vector's ends): "press 3 of 4", "the floor", or for a
   one-label build "only label: press 1". Print it short: it goes in a narrow column.
   Trap -- an advancing press acts at the value the counter already holds and only
   THEN steps, so the presses that stand anywhere are hi..lo+1 and the label at lo
   waits for a press past them. */
std::string stagingPressNote(int lo, int hi, int stage);

/* Which resources the staged burn may spend: the union over the build's rocket
   engines, jets excluded. A caller filling StagingSeed::fuelKg MUST weigh the
   part with this same rule, or a live ship's rows disagree with the VAB's.
   Same #41 limitation as computeStaging: ship-wide, not per fuel group. */
void stagingPropellantMask(const BuildShip &ship, bool *burn);

/* What a build's authored labels DO, as opposed to what computeStaging says they COST (#1010): one
   short line per problem appended to `warns` (empty = the order works), never sorting or clearing the
   caller's list. Warn-only by design -- a refuse would punish authored content rather than fix it. */
/* A label is a position on the press counter: it starts at the highest label and steps down one per
   press, so the presses a ship can make are hi..lo+1. Reported: a press that does nothing (a gap, or
   parts answering to nothing); a DECOUPLER on the lowest label, needing a press past the ladder -- a
   chute there is normal authoring and is not reported; a decoupler whose side is every part (#541). */
void validateStaging(const BuildShip &ship, std::vector<std::string> &warns);

/* Number the labels from the tree instead of by hand (#1012): a placed part sits at label 1 until a
   player types over it. ORDERING RULES a caller must not break:
   - Cut order = (the author's label, the part's DEPTH from the root), biggest first = earliest press.
   - Half-numbered falls back to depth, the mixed case must not; depth orders WITHIN one press only. */
/* - Each distinct key gets one label, hi = levels + 1 down to 2.
   - Every other part takes the label of the decoupler that separates it, up its parent chain.
   - A decoupler separates ITSELF, so it rides its own label; what nothing separates gets the floor, 1.
   - Decouplers at the same key SHARE a label. */
/* - No cut may ride a press INSIDE the press of a cut that contains it.
   - The outer number is read down to the inner one; the too-many-rungs refusal is measured after. */
/* IGNITION: the tree says when a part FALLS, never when an engine STARTS.
   - An engine the build lights FROM THE PAD stays pinned to the plan's hi; nothing is pinned when the
     build carries one label everywhere.
   - A part that is ALSO a cut or a chute is left alone; a floor pin is declined once one part remains. */
/* - An un-numbered engine lights when the stack cuts it loose (#1033): no cut below -> the plan's hi;
     cuts below -> (smallest label among those cuts) - 1.
   - The -1: a label L lights when the counter steps ONTO L, at the press that fires L+1.
   - It never takes the last part off the floor, nor re-sequences a pair the player DID number. */
/* Refuses rather than guesses, leaving the build as it was and saying why in `notes`: no decoupler; a
   looping parent chain; a decoupler whose side is every part (#541); every root a decoupler, so the
   lowest label would carry a cut; more cut levels than 1..kMaxStage, past which a save would not load;
   an engine pair the build ordered that the tree would re-sequence. */
/* A floor chute stays with its part -- `notes` says what to do rather than the plan moving it quietly.
   One call plans AND applies; a dry run copies the BuildShip (indices, strings and const PartDef*). */
struct StagingChange {
    int part = 0;              // index into ship.parts, valid only for the build as planned
    std::string id;            // the part's id, which survives the vector moving
    int from = 1;              // label it had
    int to = 1;                // label it got
};
struct StagingPlan {
    bool applied = false;                  // false = refused: `ship` is untouched
    std::vector<StagingChange> changes;    // empty when applied with nothing to fix
    std::vector<std::string> notes;        // "refuse: ..." on a refusal, else plan caveats

    /* Which refusal, for a caller that has to say something in ONE short line: `notes` is the
       full sentence and too wide for a toast (#1027), so it belongs in the log. Named kinds
       only where the generic verdict would be WRONG -- a build with no decoupler is a
       one-stage rocket, not a broken one. */
    enum class Refusal : unsigned { Other, NoDecoupler };
    Refusal refusal = Refusal::Other;
};
/* `fuelStaging` (#1031) orders the cuts by the fuel chain instead of the part tree, where the ladder
   has no order of its own: a cut ranks by the FURTHEST fuel leg its released stage still has to supply,
   the same walk flight drains through. A stage feeding nothing outside ranks 0 and orders by depth; a
   rank above a cut nested inside it is clamped down; a typed number still wins. */
/* Furthest-leg is a PROXY for the drain order, not the drain order: a stage carrying nested cuts counts
   fuel they will already have thrown away. */
/* `fromScratch` (#1035) ignores the numbers the build carries and derives everything: the
   ladder the tree gives (plus the chain, if `fuelStaging` is on), with no authored cut
   order, no pad-lit pin and no engine-order refusal. The escape hatch for "I moved a
   number and now Auto-stage won't touch this ship"; off by default so a hand-numbered hull
   is still protected from one stray click, and replaced numbers stay on the Undo stack. */
StagingPlan autoStage(BuildShip &ship, bool fuelStaging = false, bool fromScratch = false);

/* Taking a staging edit back (#1013), scoped to LABELS: place, delete, detach and clear
   destroy parts and have no undo of their own. A label is an inert int, so an edit needs no
   snapshot of the build -- just the (part, from, to) list a StagingPlan already carries,
   which makes an auto-stage plan its own undo record. Recorded by ID because the parts
   vector moves under the player: placing, deleting and detaching renumber everything below. */

/* One edit: the labels it moved, in the order it moved them; undo runs the list backwards.
   `typed` is the part window's number box, which fires once per arrow-repeat frame: a run of
   them on one part is ONE decision, so a typed edit chains onto the typed entry below it.
   A bulk edit never merges with its neighbour and nothing merges into it, however few parts
   it moved -- the kind is RECORDED, not inferred from the length of the list. */
struct StagingEdit {
    std::vector<StagingChange> changes;
    bool typed = false;
};
// The undo stack, oldest first: a load or a clear replaces the build and clears it.
using StagingUndo = std::vector<StagingEdit>;

/* Record one edit. Nothing is recorded when the list is empty (an autoStage with nothing to
   fix) or when a change's two labels are equal (a step that cannot move anything is an Undo
   button that lies). A merge that lands back on the original label deletes the entry rather
   than leaving an Undo that does nothing. */
void recordStagingEdit(StagingUndo &undo, std::vector<StagingChange> changes, bool typed);

/* Reverse the newest edit and pop it. Returns how many parts got their label back, and
   appends a `notes` line for each that did not: a part the player has since deleted, or one
   whose label something else has moved. Both are left alone rather than forced -- a label
   that disagrees with the entry means the entry describes a build that no longer exists.
   The entry is popped either way: an edit that cannot be applied twice is stale. */
size_t undoStagingEdit(BuildShip &ship, StagingUndo &undo,
                       std::vector<std::string> &notes);

/* The Staging ladder's step buttons (#1022), as data rather than widgets: both move labels by `delta`,
   clamp to the SAVE range [1, kMaxStage] rather than to the rungs the build carries, record the edit
   and return how many parts moved. `partStep` moves ONE part and records as TYPED; `rungStep` moves
   EVERY part on that label as one bulk entry. A step is +/-1, so the ladder stays dense. */
/* `rungStep` also moves parts with no stage role: they ride whatever moved and must not be stranded.
   A click that moves nothing records nothing. */
size_t partStepStage(BuildShip &ship, StagingUndo &undo, int part, int delta);
size_t rungStepStage(BuildShip &ship, StagingUndo &undo, int label, int delta);

/* A content hash of everything computeStaging reads about `ship`, plus the two scalars.
   The Staging window redraws every frame on a build that only changes when the player edits
   it, so its rows are cached against this (#293): recomputing is a burn simulation,
   revalidating is one pass with no allocation. Only the link ENDPOINTS are hashed:
   computeStaging resolves a link through the part ids and ignores its own id. */
uint64_t stagingSignature(const BuildShip &ship, double g, double exhaust_scale);

// Burnable propellant of the part (kg): capacity of the resources flagged in
// `burn`.
double partPropellantMass(const PartDef &def, const bool *burn);

// Inert mass: PartDef::mass (dry, excludes propellant) plus every resource
// not flagged burnable.
inline double partDryMass(const PartDef &def, const bool *burn) {
    assert(def.capacity.size() == (size_t)ResourceType::Num);  // the loop indexes kResources
    double m = def.mass;
    for(size_t r = 0; r < def.capacity.size(); r++) {
        if(!resourceHasMass((ResourceType)r)) { continue; }
        if(burn[r]) { continue; }                        // burnable: sp.fuel
        m += (double)def.capacity[r];
    }
    return m;
}

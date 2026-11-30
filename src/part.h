#pragma once

// part.h -- Part: one part INSTANCE of a ship, and its per-part state.
//
// Behavior (thruster / reaction wheel / RCS / capsule) is DERIVED from the
// PartDef, not stored.
//
// Ownership: Part OWNS its Body; Vehicle owns the Part; the PartDef is
// non-owning (the catalog outlives the ship). Containment is ownership:
// ~Part deletes what it holds -- inventory items in `contents` and seat
// suits in `seats`. There is no non-owning containment edge.

#include <atomic>
#include <cassert>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "body.h"      // Body (complete type -- ~Part deletes it)
#include "crew.h"      // KerbalProfile (identity owned by a kerbal suit)
#include "science.h"   // Experiment (science data held on kerbal suits)
#include "shipdef.h"   // PartDef, ResourceContent

class Vehicle;   // Part::owner (the parts list it is attached to)
struct Part;

/* Process-wide monotonic counter for Part::uid. Atomic so a part-level job
   later is not a data race. */
inline uint64_t nextPartUid() {
    static std::atomic<uint64_t> n{0};
    return ++n;
}

/* Parachute deployment state (Part::chute). Stowed: inert structure, no aero.
   Deployed: def.chute_area joins the aero pass as an additive drag term at the
   part (Vehicle::applyAeroForce). One-shot; a Semi state slots in here. */
enum ChuteState {
    ChuteStowed = 0,
    ChuteDeployed = 1
};

/* A kerbal is a Part (its suit) at exactly one place: a capsule seat, a
   walking Kerbal vehicle, or an unassigned suit standing on the home pad
   (StaticBuilding::crew). Identity is OWNED by the suit: one person, one
   profile, no roster lookup. */

struct Part {
    Body *body;                 // OWNED (render assets are registry-shared)
    const PartDef *def;         // non-owning; points into the PartsCatalog
    /* The engine shroud: NON-OWNING (the registries own them); null without one. */
    Mesh *shroud = nullptr;
    Texture *shroud_texture = nullptr;
    /* The landing-strut sleeve (#1302): NON-OWNING, null without one. Vehicle::Draw
       hangs it from the part's surface node down to the slid mesh top, so the strut
       keeps touching the hull whatever its compression. */
    Mesh *sleeve = nullptr;
    Texture *sleeve_texture = nullptr;
    /* What Vehicle::Draw last hung at this part, in metres: the post's length, or -1 for
       nothing drawn -- no sleeve art, no slide to fill, or the part was never drawn. Only
       written while painting, so --no-paint leaves it at -1. --leg-log's sleeve= column
       reads this rather than recomputing the draw rule, so a strut that stops wearing its
       sleeve shows up as a number instead of as a missing column (#1302). */
    double sleeveDrawn = -1.0;
    /* The parachute canopy overlay: NON-OWNING, null for non-chute parts.
       Resolved at build/load, drawn while chute == ChuteDeployed. */
    Mesh *chute_mesh = nullptr;
    Texture *chute_texture = nullptr;
    /* GLOBALLY unique instance identity. Distinct across every part of every
       ship -- `id` below is NOT once ships merge. Never 0. */
    uint64_t uid;

    /* The instance id from the ship def. Unique only WITHIN one ship def.
       Authoring-facing; use `uid` to identify a part. */
    std::string id;
    ResourceContent resources;  // tank contents (all-zero for non-tank parts)
    /* Science findings held on this part (Part::canHold). Saved with the part. */
    std::vector<Experiment> experiments;
    int stage = 1;              // from the ship def (1 = single stage)
    int fuelGroup = -1;         // fuel-group id (Vehicle::buildFuelGroups); -1 = a fuel barrier
    float armedThrust = 0.0f;   // N armed this tick (disarmed by clearThrust)
    /* Engine-gimbal state (rad): [0] pitch about the part's local X, [1] yaw
       about its local Y. Transient like armedThrust (not saved); driven by
       Vehicle::applyThrustForce through the src/gimbal.h law. */
    double gimbal[2] = {0.0, 0.0};
    /* Control-surface deflection (rad, signed; positive = the torque the part's
       control_axis steers, matching the aero law's sign flip). Transient like
       gimbal (not saved): applyAeroForce zeroes it every substep and rewrites
       it for each deflecting surface that substep reaches; goOnRails zeroes it
       too (nothing runs there). Render-only -- the force uses the same number
       locally; this field exists so Vehicle::Draw can swing the mesh. */
    double controlDefl = 0.0;
    /* #1219: the hinge's REMEMBERED position (rad), and the fastest one-substep
       movement it has made since the last [ctrl] row (deg/s). controlDefl above is a
       per-substep column that zeroes with the rest of the aero pass, so it cannot say
       where the surface was a substep ago -- which is exactly what a travel-time law
       needs. Transient like controlDefl (not saved): applyAeroForce writes both from
       drag.h::hingeSlew, and goOnRails zeroes both. The force and the mesh read the
       slewed angle, so they cannot disagree about where the plate is. */
    double controlHinge = 0.0;
    double controlHingeRateMax = 0.0;
    /* LANDING STRUT compression (m). Transient like controlDefl (not saved -- it is
       implied by the hull pose and the contact, and a hull off the ground has none):
       Vehicle::applyGroundForces writes it every substep for a gear wheel or a leg, zero
       when that strut holds no load. Render-only -- Vehicle::Draw slides the mesh by
       wheel::visualSlide() so the drawn wheel/footpad keeps its authored float above the
       deck whatever the stroke (#1166). The ground law itself never reads it back.
       NEGATIVE means NEVER COMPUTED, which is not the same thing as slack: a hull planted
       pad-on-ground (build_ship) or one held paused has had no contact yet, and drawing it
       fully extended would put its pads travel - float UNDER the deck. */
    double strutComp = -1.0;
    /* TRIM (deg, #492): the standing command this control surface is held at when
       nothing is asking it for travel. Saved with the part (ShipPart::trim authored
       it, the part window edits it), unlike the deflection above, which is
       per-substep. Applied in applyAeroForce, where it joins the solver's setpoint
       (#426) in the same units -- fractions of this part's travel -- before
       controlDeflection resolves the sign per instance, so a mirrored elevator pair
       and a canard all take the SAME number here and still produce the same torque.
       That is the whole point of putting trim next to the COMMAND rather than making
       it another mount rotation like `roll`. Degrees of surface, so it means the same
       on a 20 deg elevator and a 5 deg one; the sum of setpoint and trim is capped at
       the part's own travel -- which since #426 means a plate already driven to its
       stop by the solver has no travel left for trim (#603, filed not fixed). */
    double trimDeg = 0.0;
    /* Per-nozzle thrust (N) fired THIS RCS substep, indexed by
       PartDef::rcsNozzleCount()/rcsNozzleDir() (the authored order).
       Transient like controlDefl: applyRcsForce zeroes it every
       substep and rewrites the nozzles that fired; goOnRails zeroes it.
       Render-only -- the per-nozzle plumes (render.cpp). */
    double rcsFired[PartDef::kMaxRcsNozzles] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    /* What the aero law read for THIS surface on the substep that last ran
       (#485). Not what the SURFACE window's AoA says: since #453 the angle comes
       from this part's own mount (incidence, dihedral, a rotated fin), and since
       #483 from the flow AT ITS OWN OFFSET, so a rotating airframe gives every
       surface a different alpha and a different q -- up to several degrees apart
       across a twin pair mid-swing on the shipped jet. Degrees, and the Pa of the
       flow standing at this part.
       Diagnostic as shipped -- nothing in the law reads them TODAY, so they cannot
       drift into being load-bearing. The field below is the first one written the
       other way round. applyAeroForce clears aeroValid per
       substep: an invalid part showed no usable flow (no air, a mount with no
       usable axis, or a surface too edge-on to make lift), and a ship that never
       ran the pass keeps whatever it last read -- which is why every reader goes
       through aeroValid.
       WHAT aeroValid GATES (#732): that this part met the aero pass this substep --
       billed by the form-drag block, or measured by the lift/control loops. It used to
       mean the second only, which put a hole in the closure claim on exactly the
       attitudes where a surface bills most: a plate broadside to the flow has no usable
       lift frame, so the pass quoted no row for it while surfaceFormCdA still charged
       its planform as a flat plate. The angle is now gated separately below, so a row
       can say "this part is paying" without inventing an incidence to go with it. */
    bool aeroValid = false;
    /* Whether aeroAlphaDeg means anything THIS substep. False for a mount the law
       refuses -- flow along the plate's normal, a degenerate frame -- where alpha is
       undefined rather than zero. The FLAG carries that refusal, never the number: the
       readout helper still runs for such a part and still answers a bare 0.0, which is
       indistinguishable from a fin that genuinely sits at zero (its own comment in
       drag.h calls quoting that 0.0 "a lie"). q, Mach and the watts stay readable:
       they need the flow, not the frame. Readers print a dash for the angle and keep
       the rest of the row (#732). */
    bool aeroAngleValid = false;
    float aeroAlphaDeg = 0.0f;
    float aeroQ = 0.0f;
    /* Mach AT THIS SURFACE (#552 A3): the flow speed localFlow already measured,
       over the sound speed the body's air implies. Printed on the [surface] row
       beside a=/q= today, and unlike the two above it is written to be READ:
       #543's flow-regime law and #487's damping are meant to take this number
       rather than re-derive a speed the pass already has, so the log and the law
       cannot drift into disagreeing about what Mach an airframe is flying. Same
       lifetime caveat, same reason: a part this pass skipped keeps last substep's
       value with aeroValid false, so a reader that wants it for a FORCE goes
       through aeroValid too. */
    float aeroMach = 0.0f;
    /* The watts the air is taking OFF this surface (#730): this surface's own q x its own
       CdA x the flow speed at its own mount, for BOTH bills the aero pass charges it --
       the form drag of #455 and the induced drag of #556, which lands at the same mount,
       on the same q, anti-parallel to the same local flow. No authored material number
       anywhere, which is the point: this is deliberately NOT a skin temperature, since a
       T would want cp and eps per material class plus a time constant, and this game has
       no failure that could spend them yet (#728). Most of these watts leave in the wake
       rather than in the material, which is the honest reason the row cannot be a
       temperature until something authors the share that does not.
       Two bills are missing on purpose. The hull's silhouette (#461) is billed once,
       ship-wide, at the cp and its flow -- not at this mount -- so it is NOT this field;
       since #1090 its per-part SHARE lives in the form* trio below, as credits in that
       one bill rather than a charge this part paid at its own place in the air. And a
       deployed canopy's bill has no reader -- nothing prints a chute part today. Lift
       itself moves no watts (perpendicular to the flow), but the price of making lift
       IS the induced term, and that one is counted here.
       Unlike the trio above, this is ZEROED each substep rather than left standing: a
       reader could SUM it across a ship, and a stale wattage inside a sum is a wrong total
       rather than a wrong detail. Readers still gate on aeroValid. goOnRails zeroes both
       fields AND clears aeroValid together -- no aero substep runs on rails, and half a
       reset is how a part window renders a stale figure against a zeroed peak.
       The peak is the worst substep since the ship last went on rails -- so it does NOT
       survive a warp or an atmosphere exit -- and it has no durable home yet (no
       Flight Summary row); it is a live-panel figure. */
    float aeroDragWatts = 0.0f;        // [W] this substep
    float aeroDragWattsPeak = 0.0f;    // [W] worst substep since the ship last went on rails
    /* THE HULL'S FORM-DRAG PARTITION, per body part (#1090). A body part never pays
       its own drag force -- the ship pays ONE bill on the union silhouette (#463) --
       but #945's partition says which strips of that union are THIS part's, and these
       are its columns: formVis is the visible area credited to it this substep (the
       occluded part of a tank behind a capsule keeps nothing), formCdA is that area x
       the part's cd as the flow faced it -- at the regime that flow is in, which is
       the same hull-wide mix the ship's cd mean uses, never this part's own (#635) --
       and formDragWatts splits the hull's drag power by that credit (flow at
       the cp, not at this mount: an accounting share, not a local bill). Summed across
       the body parts they are exactly lastDragArea, the cd numerator the force pays on
       (mixAnchor'd between the two anchor sets, drag.h), and the hull's watts; a
       lifting surface stays 0 in all three because it is not in the union.
       Written EVERY billed substep, chart HIT included (blended from the cached
       nodes' columns -- vehicle.h, SilhouetteMemo #1090) and zeroed when the
       substep bills nothing or the ship goes on rails, so a reader never sees a
       figure older than the pass that refused to have one. The part window's Form
   row is the first consumer; a heating or stress law is the reason it exists. */
    float formVis = 0.0f;         // [m^2] credited visible silhouette area, this substep
    float formCdA = 0.0f;         // [m^2] visible x partCd at that flow AND regime (#635)
    float formDragWatts = 0.0f;   // [W] this part's credit share of the hull's drag power
    /* #947's crossflow bill, by part (#1105) -- named for the ship's SideCdA=/SideCp=
       pair, NOT for the form trio above: the crossflow force is not part of that bill
       and cannot be, since two perpendicular lines of action cannot share one
       CdA-weighted lever (vehicle.cpp, #947). sideRefused is the fraction of THIS
       part's own shadow the union hid -- the discount that stops the axial and
       crossflow bills charging one flank twice -- and sideCdA is the CdA that leaves
       it to lever sideways this substep (drag_side mixed across the regime band,
       drag.h::sideStripCdA). The two split where the law splits: refused is a
       MEASUREMENT, kept even when nothing was billed, while sideCdA is written only
       inside the gates that bill -- so summing it over the parts IS the ship's
       SideCdA= column, exactly. A hidden part sliding along its own axis, or one with
       no authored drag_side, therefore reads refused > 0 beside sideCdA 0.00 rather
       than leaving a column that no longer adds up; the arm SideCp= weights them by is
       the mount station. Same lifetime rule as the three columns above. */
    float sideRefused = 0.0f;     // [-] fraction of this part's shadow the union hid
    float sideCdA = 0.0f;         // [m^2] this part's crossflow normal-force CdA
    /* #1113 first stamped the BILL's flow beside each part too; #1114 moved that
       flow to the hull that owns it -- Vehicle::lastFormQ/lastFormMach/
       lastFormWatts -- because a ship-level figure repeated per part only invited
       two cards to hold two different frames of it. The arithmetic still closes
       per part, formDragWatts == drag_cd x lastFormQ x |vp| x formCdA on every
       billed substep, and the part window pairs each part's columns with the same
       frame's flow through Vehicle::HullFlowPub. A mount-sampled q (the aeroQ the
       surfaces carry, #483) could not multiply back into a cp-billed wattage.
       formDragWattsPeak folds in the SAME loop as aeroDragWattsPeak (vehicle.cpp,
       after both bills exist) and clears only on rails, not pass start -- it is a
       per-flight peak-hold, not a summable this-substep figure. */
    float formDragWattsPeak = 0.0f; // [W] worst billed substep since the ship last went on rails
    /* THE AIR-BREATHING ENGINE'S OWN LEDGER (#1207). The hull's drag columns above
       answer what the air does TO this part; these answer what the part does TO the
       air, which is the other half of the same mouth and until now was readable only
       as a diff between two flights. jetArmed* come off the one jetEngine call the
       drain makes (vehicle.cpp:ApplyThrust) -- written whether or not the call led to
       a burn, so an engine that is choked, starved or standing in a sky with no
       oxidizer still reports WHY rather than holding its last productive figure.
       Their lifetime is therefore the DRAIN's, not the aero pass's: a hull coasting
       with the throttle shut keeps the reading from the tick it was last armed (which
       is what a pilot wants beside a throttle lever), and jetArmedBound 0 means the
       law has never been asked about this engine since it spawned.
       jetMouthFrac is the other half, and it rides the aero pass with the form trio
       (zeroed every pass, written by the same partition that credits formVis): the
       share of this part's OWN shadow that the union let the flow reach, 1 exposed and
       0 buried. It is a proxy and says so -- the union pass does not know WHERE on a
       part the hole is, only whether the part is upwind-most -- but it is the number
       #1207's bill needs: a 2 m jet's 0.35 m2 mouth bolted behind a fuel tank is
       catching air the hull is standing in front of, and today it is credited the full
       mouth at free-stream density whatever its neighbours do. */
    float jetArmedThrust = 0.0f;  // [N] the last drain tick's push, before the throttle
    float jetArmedBurn = 0.0f;    // [kg/s] of jetfuel that tick asked for
    float jetArmedAir = 0.0f;     // [kg/s] of air the duct moved that tick
    float jetArmedWake = 0.0f;    // [m/s] the stream left at (== airspeed if unburnt)
    unsigned char jetArmedBound = 0;   // drag.h JetBound; 0 = never asked this flight
    float jetMouthFrac = 0.0f;    // [-] of this part's shadow the flow reached, this pass
    /* Which LIFTING SYSTEM this surface belongs to (#556/#555), as an index into
       Vehicle::aeroSystems; -1 = not a lifting or steering surface. Written by
       Vehicle::groupLiftingSystems at every geometry rebuild (the same fingerprint
       the silhouette cache uses), so it follows docking, staging, part damage and
       an in-field fit-out. The lift slope and the induced bill both read it, so a
       stale value would be a wrong force -- the reason it is rebuilt rather than
       computed in the aero pass. */
    int aeroSystem = -1;
    /* Parachute state (ChuteState); inert for non-chute parts. Set by
       Vehicle::deployChutes on the stage press; save-persisted. */
    ChuteState chute = ChuteStowed;

    /* The part-tree edge: the part this one is welded to (nullptr for the
       root). Topology only -- no physics handle. */
    Part *parent = nullptr;

    /* --- containment (OWNED both ways) ---------------------------------
       Every Part is attached to exactly one Vehicle (`owner`) and held by
       at most one Part. Inventory items live in `contents` and back-point
       through `container`; seat occupants live in `seats`. ~Part frees both.
       Vehicle::checkPartInvariants enforces this on every build/stage/refresh. */
    Vehicle *owner = nullptr;      // attached: the Vehicle whose parts list holds this
    Part *container = nullptr;     // held by: inventory parent or the capsule
    /* Inventory items parked in this one. OWNED -- ~Part deletes them. */
    std::vector<Part *> contents;
    /* Seat occupants (capsules only). OWNED -- ~Part deletes the suits. A suit
       is NOT in `contents`: a person is not cargo (issue #274). */
    std::vector<Part *> seats;
    /* Who this suit IS (kerbal-type parts only). Owned: the person dies with
       the suit. Null for every non-person part. */
    std::unique_ptr<KerbalProfile> kerbal;

    /* Pose in the VEHICLE's frame S -- one S per Vehicle, anchored at its root
       part (Vehicle::rootPart), NOT at this part. Written at attach time; only
       absorbShip / extractSubtreeAsShip re-base it later, moving a docked ship's
       parts into the survivor's S and back on split. The world pose is DERIVED
       from these (Vehicle::partWorldPose); the parent edge is topology, never a
       pose frame. */
    glm::dvec3 localPos = glm::dvec3(0.0);
    glm::dmat3 localRot = glm::dmat3(1.0);

    Part() : body(nullptr), def(nullptr), uid(nextPartUid()) { }
    ~Part() {
        for(Part *c : contents) { delete c; }
        for(Part *s : seats) { delete s; }
        delete body;
    }

    /* --- derived behavior (field-driven; checks are independent) --- */
    bool isThruster() const {
        return def != nullptr
            && def->totalPropellantRate() > 0.0 && def->exhaust_velocity > 0.0;
    }
    /* an air-breathing thruster (a jet engine): burns jet fuel only (air is
       the free oxidizer). Dead in vacuum. */
    bool isJet() const { return isThruster() && def->jet; }
    bool isWheel() const { return def != nullptr && def->torque > 0.0; }
    // Landing gear, NOT a reaction wheel (isWheel above is torque). The ground
    // law (Vehicle::applyGroundForces) rolls these on the surface.
    bool isGearWheel() const { return def != nullptr && def->isGearWheel(); }
    // Landing leg: the same ground law stands these with the brake held on.
    bool isLeg() const { return def != nullptr && def->isLeg(); }
    // Ladder: the EVA kerbal can climb this part (PartDef's ladder segment).
    bool isLadder() const { return def != nullptr && def->isLadder(); }
    bool isRcs() const { return def != nullptr && def->rcs_thrust > 0.0; }
    bool isDecoupler() const { return def != nullptr && def->decoupler; }
    bool isDockingPort() const { return def != nullptr && def->docking_port; }
    bool isChute() const { return def != nullptr && def->chute_area > 0.0; }
    bool isFuelBarrier() const { return def != nullptr && def->isFuelBarrier(); }
    bool isCapsule() const { return def != nullptr && def->crew_capacity > 0; }
    bool isContainer() const { return def != nullptr && def->inventory_capacity > 0; }
    /* How much of that resource the part can hold, straight off the def: it is
       table data, not per-part state, so a copy here could only drift (#383).
       A straight read -- the def table went double with the contents it bounds
       (#379, #530), so there is no widening left to warn about. Every Part is
       minted with a def (make_part), so a missing one is a bug, not a state to
       survive. */
    double capacityOf(int r) const { assert(def != nullptr); return def->capacity[r]; }
    /* A PERSON that is being held: a kerbal-typed Part with a container. Named
       for what it actually tests, because the predicate must NOT tighten to
       `container->isCapsule()` (#291). The two edges mean different things:
       `seats` is how a capsule holds a suit, `contents` is how anything holds
       cargo, and this is the guard on the second one -- removeFromContainer
       refuses on it, and checkContainmentTree reports "a person is not cargo"
       through it. Both would stop firing for a kerbal part held by a part that
       is not a capsule, which is exactly the state they exist to catch.
       Derived from the def type and the hold edge, so it cannot drift from
       either. */
    bool isContainedPerson() const {
        return container != nullptr && def != nullptr && def->type == "kerbal";
    }
    /* Seats taken (non-null slots). `def->crew_capacity` is the ceiling. */
    int seatCount() const {
        int n = 0;
        for(const Part *s : seats) { if(s != nullptr) { n++; } }
        return n;
    }
    /* Size `seats` to crew_capacity once the def is known (Part is default-
       constructed, then def is assigned). Null slots are empty seats; the
       index is stable for IVA (seat 0 stays seat 0). */
    void ensureSeats() {
        if(def == nullptr) { return; }
        const size_t cap = (def->crew_capacity > 0) ? (size_t)def->crew_capacity : 0;
        if(seats.size() < cap) { seats.resize(cap, nullptr); }
        assert(seats.size() == cap);
    }
    /* Park `suit` in `slot` (default: first free). Takes ownership; sets the
       hold edge. False if the capsule is full or the slot is taken. */
    bool addSeat(Part *suit, size_t slot = (size_t)-1) {
        assert(suit != nullptr && suit->container == nullptr);
        ensureSeats();
        if(slot == (size_t)-1) {
            for(slot = 0; slot < seats.size() && seats[slot] != nullptr; slot++) {}
        }
        if(slot >= seats.size() || seats[slot] != nullptr) { return false; }
        seats[slot] = suit;
        suit->container = this;
        return true;
    }
    /* Unpark `suit`; nulls its slot and returns it with the hold edge cleared.
       The caller owns it (EVA mints a Kerbal vehicle around it). Null if it
       was not seated here. */
    Part *removeSeat(Part *suit) {
        for(size_t i = 0; i < seats.size(); i++) {
            if(seats[i] == suit) {
                seats[i] = nullptr;
                suit->container = nullptr;
                return suit;
            }
        }
        return nullptr;
    }
    bool isTank() const {
        if(def == nullptr) { return false; }
        for(size_t i = 0; i < def->capacity.size(); i++) {
            if(def->capacity[i] > 0.0) { return true; }
        }
        return false;
    }
    /* a battery: EC storage (capacity[EC] > 0). isTank() is ALSO true for a
       battery, so the fuel system seeds + fuel-groups it like any tank. The test
       goes through PartDef::batteryWh() (#644), which is the same number the VAB's
       `store` term sums -- which parts count as the pool and what the pool holds
       must not be two spellings. */
    bool isBattery() const {
        return def != nullptr && def->batteryWh() > 0.0;
    }
    /* Top every resource up to the def's capacity -- UP only, never down. A
       fresh ship and a fresh suit both start full, and it is one rule, not two:
       only the contents are state, never the capacity (#383). A non-tank's
       capacity is all zero, so this is a no-op there and callers need not ask
       isTank() first.
       The direction is load-bearing. A save may legitimately name MORE than
       today's catalog holds -- save.cpp refuses negative contents but deliberately
       lets an over-capacity tank through, because a rebalanced parts.json reaches
       existing saves on purpose and a hull that was legal when it was written must
       not brick the career (#389). So anything that fills a LIVE hull (Game::
       refuelAtPad, #1276) must not silently delete the difference: an assign here
       would turn a refuel into a loss of propellant and toast about it. */
    void fillTanks() {
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            const double cap = capacityOf(r);
            if(cap > resources.current[r]) { resources.current[r] = cap; }
        }
    }

    /* Can this part hold finding `e` under its PartDef.experiment_storage role
       (shipdef.h ExpStorage)? Never the exact same finding twice; the role sets
       the ceiling. */
    bool canHold(const Experiment &e) const {
        if(def == nullptr) { return false; }
        return canHoldFinding(def->experiment_storage, def->experiment_family,
                              experiments, e);
    }

    /* Store finding `e` on this part: the full canHold guard + append. */
    bool addExperiment(const Experiment &e) {
        if(!canHold(e)) { return false; }
        experiments.push_back(e);
        return true;
    }

    /* Can this part RECEIVE a finding by transfer? Courier and Container
       take findings in; an Instrument only PRODUCES its own. */
    bool canReceive() const {
        return def != nullptr
            && (def->experiment_storage == ExpStorage::Courier
                || def->experiment_storage == ExpStorage::Container);
    }

    /* --- derived behavior values (read straight off the def) --- */
    double thrust() const { return def->fullThrust(); }  // rocket rated thrust (N); jets use jetThrust
    double jetFuelRate() const { return def->propellant_rate[(int)ResourceType::JetFuel]; }
    double wheelTorque() const { return def->torque; }    // N m, rated PER DRUM
    double rcsThrust() const { return def->rcs_thrust; }  // N, rated PER BELL (def->rcs_nozzles)
    double exhaustVelocity() const { return def->exhaust_velocity; }
    /* Every electrical term comes from the PartDef accessor that owns it (#644), so a
       live hull and the VAB's buildPower() row sum identical arithmetic: what a part
       costs or makes is stated once, and the build screen and the flight log are two
       printings of it rather than two sums. (Which PARTS are on the hull, the EC gate
       and what the drums actually bill stay the sim's -- powerTick.) */
    /* The housing's package figure, ungated: what one wheel block asks for when its
       busiest drum works to its limit. Named apart from powerActiveW() below because
       the #648 bill scales THIS figure by utilisation, while the gate below prices a
       part only if it is a drum at all -- the two are easy to confuse and one of them
       charges the pool wrongly. */
    double powerPackageW() const { return def->power_draw; }
    /* The same figure with the wheel gate inside it -- what a hull OWES the pool for its
       drums, which is how a pod's built-in triad ends up billed like a bought block (#596).
       Null-guarded like isWheel(), whose posture this replaced in wheelDemandWatts(): a
       part with no def owes nothing rather than taking the sim down. */
    double powerActiveW() const { return def == nullptr ? 0.0 : def->powerActiveW(); }
    double powerDrawConstant() const { return def->powerConstW(); }  // W, all the time
    double powerGen() const { return def->powerGenW(); }             // W, constant source

    /* Mass INCLUDING propellant contents and whatever is parked inside (items
       and seats, recursively). Body mass is DRY structure only; EC is excluded
       (energy, no mass). */
    double effectiveMass() const {
        double m = body->mass;
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            if(!resourceHasMass((ResourceType)r)) { continue; }
            m += resources.current[r];
        }
        for(Part *c : contents) { m += c->effectiveMass(); }
        for(Part *s : seats) {
            if(s != nullptr) { m += s->effectiveMass(); }
        }
        return m;
    }
};

class Shader;   // make_part / make_suit build the Body's render assets with it

/* The ship def a NEW suit is minted from (make_suit, via the crew pool). A save
   does NOT write it: a seat's part entry names the catalog PART by name
   (SavePart::part), and buildSeatParts resolves that against the parts file.
   Only a WALKING kerbal has a defPath, and buildKerbalFromSave now refuses one
   unless the def is a single kerbal part. */
constexpr const char *const kKerbalShipDef = "res/ships/kerbal.json";

/* The ONE way a Part is minted from a catalog def (#278): render assets,
   collision hull, id, resources, findings, the chute canopy and the engine
   shroud. Everything the call sites used to differ in -- a save's own
   hull_margin / fuel / findings vs the catalog's for a fresh part -- is an
   argument, so a field added to Part lands in every path or none. `fuel` and
   `experiments` may be null: a fresh part then takes capacity from the def,
   nothing in it, and no findings. Callers keep their own refusals (the e2e
   cases pin those messages), stage + chute deploy state, and identity.
   Mass is deliberately NOT an argument (#389): it is catalog data, so a Part's
   mass is always its def's and there is no path that mints a part weighing
   something else. The save used to carry its own copy and win on load, which
   froze a career ship's mass against a rebalanced catalog and let stale fixture
   copies drift for months unnoticed. */
Part *make_part(const PartDef &pd, double hull_margin,
                const std::vector<double> *fuel,
                const std::vector<Experiment> *experiments,
                const std::string &id, Shader *partsshader);

/* Mint a suit Part from a kerbal ship def (the occupant of a seat). Its Body is
   created but never enters the physics world -- a seat's mass rides the
   containment edge through Part::effectiveMass. Tanks are seeded full like
   Vehicle::init does; a load overwrites the contents from the save.

   Split from the load (#291): the crew pool mints one suit per roster entry, so
   a single-call make_suit parsed res/ships/kerbal.json once per person (8 file
   parses at boot, and again on every New Game). Load once with load_suit_def,
   then mint as many suits as needed. `def` must come from load_suit_def: the
   one-part / kerbal-type checks live there, so make_suit cannot be handed a
   def that would mint a half-person. */
ShipDef load_suit_def(const std::string &defPath, const PartsCatalog &cat);
Part *make_suit(const ShipDef &def, Shader *partsshader);

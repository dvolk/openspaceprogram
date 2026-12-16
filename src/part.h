#pragma once

// part.h -- Part: one part INSTANCE of a ship, and its per-part state.
// Behavior (thruster / reaction wheel / RCS / capsule) is DERIVED from the
// PartDef, not stored. Part OWNS its Body; the PartDef is non-owning (the
// catalog outlives the ship). Containment is ownership: ~Part deletes what
// it holds -- no non-owning containment edge.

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

/* Process-wide monotonic counter for Part::uid; atomic so concurrent part
   creation is not a data race. */
inline uint64_t nextPartUid() {
    static std::atomic<uint64_t> n{0};
    return ++n;
}

/* Parachute deployment state (Part::chute). Stowed: inert structure, no aero.
   Deployed: def.chute_area joins the aero pass as additive drag at the part
   (Vehicle::applyAeroForce). */
enum ChuteState {
    ChuteStowed = 0,
    ChuteDeployed = 1
};

/* A kerbal is a Part (its suit) at exactly one place: a capsule seat, a walking
   Kerbal vehicle, or an unassigned suit on the home pad (StaticBuilding::crew).
   Identity is OWNED by the suit: one person, one profile, no roster lookup. */

struct Part {
    Body *body;                 // OWNED (render assets are registry-shared)
    const PartDef *def;         // non-owning; points into the PartsCatalog
    /* The engine shroud: NON-OWNING (the registries own them); null without one. */
    Mesh *shroud = nullptr;
    Texture *shroud_texture = nullptr;
    /* The landing-strut sleeve (#1302): NON-OWNING, null without one. */
    Mesh *sleeve = nullptr;
    Texture *sleeve_texture = nullptr;
    /* Metres Vehicle::Draw last hung at this part (the post's length), -1 = nothing
       drawn. Written only while painting, so --no-paint leaves -1. --leg-log's sleeve=
       column reads this instead of recomputing the draw rule (#1302). */
    double sleeveDrawn = -1.0;
    /* The parachute canopy overlay: NON-OWNING, null for non-chute parts.
       Resolved at build/load, drawn while chute == ChuteDeployed. */
    Mesh *chute_mesh = nullptr;
    Texture *chute_texture = nullptr;
    /* GLOBALLY unique instance identity, distinct across every part of every
       ship -- `id` below is NOT. Never 0. */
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
       control_axis steers, matching the aero law's sign flip). Transient (not saved):
       applyAeroForce zeroes and rewrites it every substep, goOnRails zeroes it.
       Render-only -- Vehicle::Draw swings the mesh from it. */
    double controlDefl = 0.0;
    /* #1219: the hinge's REMEMBERED position (rad), and the fastest one-substep
       movement since the last [ctrl] row (deg/s). controlDefl zeroes each substep and
       cannot say where the surface was a substep ago -- which a travel-time law needs.
       Transient: applyAeroForce writes both from drag.h::hingeSlew; goOnRails zeroes. */
    double controlHinge = 0.0;
    double controlHingeRateMax = 0.0;
    /* LANDING STRUT compression (m): applyGroundForces writes it every substep for a
       gear wheel or a leg, zero when the strut holds no load. Render-only -- Draw slides
       the mesh by wheel::visualSlide() (#1166); the ground law never reads it back.
       NEGATIVE = NEVER COMPUTED, not slack: no contact yet, and drawing it extended
       would put the pads under the deck. */
    double strutComp = -1.0;
    /* TRIM (deg of surface, #492): the standing command when nothing asks for travel;
       saved with the part. Applied in applyAeroForce as fractions of this part's travel
       beside the solver's setpoint (#426), before per-instance sign resolution -- a
       mirrored pair and a canard take the same number and still produce the same torque.
       Capped at travel: a plate at its stop has none left for trim (#603, filed not fixed). */
    double trimDeg = 0.0;
    /* Per-nozzle thrust (N) fired THIS RCS substep, indexed by
       PartDef::rcsNozzleCount()/rcsNozzleDir() (authored order). Transient like
       controlDefl: applyRcsForce zeroes and rewrites it each substep; goOnRails
       zeroes it. Render-only -- the per-nozzle plumes (render.cpp). */
    double rcsFired[PartDef::kMaxRcsNozzles] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    /* What the aero law read for THIS surface on the substep that last ran: alpha
       [deg] and the flow's Pa at this part's own mount. Diagnostic only -- no law
       term reads them. aeroValid (#732): a skipped part keeps stale readings, so
       every reader gates on it. */
    bool aeroValid = false;
    /* Whether aeroAlphaDeg means anything THIS substep. False for a mount the law
       refuses (flow along the plate's normal, a degenerate frame): alpha is UNDEFINED
       there, never zero -- the readout helper still answers a bare 0.0, so the flag
       carries the refusal. q, Mach and the watts stay readable (they need the flow,
       not the frame); readers dash the angle, keep the rest of the row (#732). */
    bool aeroAngleValid = false;
    float aeroAlphaDeg = 0.0f;
    float aeroQ = 0.0f;
    /* Mach AT THIS SURFACE (#552 A3): the flow speed localFlow measured, over the
       sound speed the body's air implies. Written to be READ -- #543's regime law
       and #487's damping take it rather than re-derive a speed, so log and law
       cannot drift. Same lifetime caveat: a skipped part keeps last substep's value
       with aeroValid false, so a reader wanting it for a FORCE goes through aeroValid. */
    float aeroMach = 0.0f;
    /* Watts the air is taking OFF this surface (#730): its own q x its own CdA x the
       flow speed at its own mount, for BOTH bills the pass charges (form and induced);
       lift itself moves no watts. ZEROED each substep, unlike the form trio: a reader
       could SUM it across a ship, and a stale wattage inside a sum is a wrong total. */
    float aeroDragWatts = 0.0f;        // [W] this substep
    float aeroDragWattsPeak = 0.0f;    // [W] worst substep since the ship last went on rails
    /* THE HULL'S FORM-DRAG PARTITION (#1090): the ship pays ONE bill on the union
       silhouette, never per part; these credit strips of that union to parts. Summed
       over body parts they equal lastDragArea and the hull's watts; lifting surfaces
       stay 0. Written every billed substep; zeroed when none is billed or on rails. */
    float formVis = 0.0f;         // [m^2] credited visible silhouette area, this substep
    float formCdA = 0.0f;         // [m^2] visible x partCd at that flow AND regime (#635)
    float formDragWatts = 0.0f;   // [W] this part's credit share of the hull's drag power
    /* The per-part crossflow bill (#1105) -- NOT in the form trio: perpendicular lines
       of action cannot share one CdA-weighted lever. sideRefused is a MEASUREMENT kept
       even when unbilled; sideCdA (drag.h::sideStripCdA) is written only inside the
       billing gates, so summing it over parts IS the ship's SideCdA= column. */
    float sideRefused = 0.0f;     // [-] fraction of this part's shadow the union hid
    float sideCdA = 0.0f;         // [m^2] this part's crossflow normal-force CdA
    /* The flow that billed a form part is hull-owned (Vehicle::lastFormQ and friends):
       a ship-level figure repeated per part invited two cards to hold two frames (#1114).
       The arithmetic closes per part: formDragWatts == drag_cd x lastFormQ x |vp| x
       formCdA; a mount-sampled q could not multiply back into a cp-billed wattage. */
    float formDragWattsPeak = 0.0f; // [W] worst billed substep since the ship last went on rails
    /* THE AIR-BREATHING ENGINE'S LEDGER (#1207): what the part does TO the air.
       jetArmed* come off the one jetEngine call the drain makes, written whether or
       not it led to a burn -- a choked or starved engine reports WHY; their lifetime
       is the DRAIN's, not the pass's. jetMouthFrac: 1 exposed / 0 buried, a proxy. */
    float jetArmedThrust = 0.0f;  // [N] the last drain tick's push, before the throttle
    float jetArmedBurn = 0.0f;    // [kg/s] of jetfuel that tick asked for
    float jetArmedAir = 0.0f;     // [kg/s] of air the duct moved that tick
    float jetArmedWake = 0.0f;    // [m/s] the stream left at (== airspeed if unburnt)
    unsigned char jetArmedBound = 0;   // drag.h JetBound; 0 = never asked this flight
    float jetMouthFrac = 0.0f;    // [-] of this part's shadow the flow reached, this pass
    /* THE PROPELLER'S LEDGER (#1605): same shape and lifetime as jetArmed* above -- the last
       shaft tick's answer, written even when it is zero, so a dead battery, a buried disc and
       a sky with no air are three different sentences on the card rather than one blank. */
    float propArmedThrust = 0.0f;  // [N] along the mount, before the throttle
    float propArmedWatts = 0.0f;   // [W] the shaft actually got, after the EC share
    float propArmedAir = 0.0f;     // [kg/s] of air the disc moved
    float propArmedWake = 0.0f;    // [m/s] the stream left at
    unsigned char propArmedBound = 0;   // drag.h PropellerBound; 0 = never asked
    /* How far the drawn disc has turned (#1619). Transient like gimbal[]/controlDefl: the
       paint pass integrates it off Game::smoothingDt, never the warped sim clock (#1612),
       and neither the hull nor the aero sees it. */
    double propSpin = 0.0;        // [rad] about the part's +Z, wrapped to [-pi, pi]
    double propSpinOmega = 0.0;   // [rad/s] drawn rate, low-passed toward shaft demand
    double propSpinStep = 0.0;    // [rad] the LAST painted frame advanced it -- the strobe check
    double propSpinSwung = 0.0;   // [rad] the angle the DRAWN matrix really swung by
    /* Which LIFTING SYSTEM this surface belongs to (#556/#555): an index into
       Vehicle::aeroSystems, -1 = not a lifting or steering surface. Written by
       Vehicle::groupLiftingSystems at every geometry rebuild, so it follows docking,
       staging and part damage. The lift slope and induced bill read it -- a stale
       value is a wrong force, hence rebuilt rather than computed in the aero pass. */
    int aeroSystem = -1;
    /* Parachute state (ChuteState); inert for non-chute parts. Set by
       Vehicle::deployChutes on the stage press; save-persisted. */
    ChuteState chute = ChuteStowed;
    /* Which functions this part was switched off for, and the punishment it has
       taken (#1554). Copied from ShipPart at build and written back on save; the
       laws read the can* family below, so both fields change what the hull does. */
    uint32_t funcsOff = 0;
    int health = kPartHealthFull;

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
       absorbShip / extractSubtreeAsShip re-base it later. The world pose is
       DERIVED from these (Vehicle::partWorldPose); the parent edge is topology,
       never a pose frame. */
    glm::dvec3 localPos = glm::dvec3(0.0);
    glm::dmat3 localRot = glm::dmat3(1.0);

    Part() : body(nullptr), def(nullptr), uid(nextPartUid()) { }
    ~Part() {
        for(Part *c : contents) { delete c; }
        for(Part *s : seats) { delete s; }
        delete body;
    }

    /* --- derived behavior (field-driven; checks are independent) --- */
    /* These all deref def: make_part is the only factory in src/ and sets it before
       the Part escapes (a fixture minting a bare Part must set def itself), so a null
       def here is a bug (#1414). BuildPart/ShipPart and dockCaptureRange guard. */
    bool isThruster() const { return def->isThruster(); }
    /* an air-breathing thruster (a jet engine): burns jet fuel only (air is
       the free oxidizer). Dead in vacuum. */
    bool isJet() const { return isThruster() && def->jet; }
    /* A PROPELLER (#1605): a disc driven by shaft watts. NOT a thruster -- it throws no mass
       and asks nothing of the air's chemistry, so a sky with no oxidizer still flies it. */
    bool isPropeller() const { return def->propeller; }
    /* Active rather than merely present (#1554): structural AND switched on AND whole. The laws
       read these; cards, readouts and checkPartInvariants keep reading is*, so a cold engine
       stays an engine to see and to weigh. Reasons and the full law list: docs/parts.md. */
    bool funcOn(PartFunc f) const { return health > 0 && funcSwitchedOn(funcsOff, f); }
    /* The switch by itself, with no health test: the part window shows what the player
       left it at even when the part is too hurt to run it (#1553 owns the hurting). */
    bool switchedOn(PartFunc f) const { return funcSwitchedOn(funcsOff, f); }
    void setFunc(PartFunc f, bool on) { funcSwitch(funcsOff, f, on); }
    /* The only writer for #1553's damage: checkPartInvariants asserts the range, so a
       writer that clamps keeps that assert for a real bug rather than a stray number. */
    void setHealth(int h) { health = clampPartHealth(h); }
    // A dead engine has nothing to vector, and a nozzle only aims while it pushes.
    bool canThrust() const { return isThruster() && funcOn(kFuncThrust); }
    /* The same switch drives a propeller (#1605): kFuncThrust is "this part's push is off",
       not "this part burns fuel". The disc's push is metered in shaft watts, elsewhere. */
    bool canDrive() const { return isPropeller() && funcOn(kFuncThrust); }
    bool canVector() const {
        return def->gimbal_max > 0.0 && funcOn(kFuncThrust) && funcOn(kFuncVector);
    }
    /* is*: would breaking this part change what the sim does? Only the two laws above read
       health today, so a crushed gear or a holed tank is not breakable YET (#1555). */
    bool isBreakable() const { return isThruster() || def->gimbal_max > 0.0; }
    bool isWheel() const { return def->torque > 0.0; }
    // Landing gear, NOT a reaction wheel (isWheel above is torque). The ground
    // law (Vehicle::applyGroundForces) rolls these on the surface.
    bool isGearWheel() const { return def->isGearWheel(); }
    // Landing leg: the same ground law stands these with the brake held on.
    bool isLeg() const { return def->isLeg(); }
    // Ladder: the EVA kerbal can climb this part (PartDef's ladder segment).
    bool isLadder() const { return def->isLadder(); }
    bool isRcs() const { return def->rcs_thrust > 0.0; }
    bool isDecoupler() const { return def->decoupler; }
    bool isDockingPort() const { return def->docking_port; }
    bool isChute() const { return def->chute_area > 0.0; }
    bool isFuelBarrier() const { return def->isFuelBarrier(); }
    bool isCapsule() const { return def->crew_capacity > 0; }
    bool isContainer() const { return def->inventory_capacity > 0; }
    /* How much of that resource the part can hold, straight off the def: table
       data, not per-part state, so a copy here could only drift (#383). The def
       table went double with the contents it bounds, so there is no widening
       left to warn about (#379, #530). */
    double capacityOf(int r) const { assert(def != nullptr); return def->capacity[r]; }
    /* A PERSON that is being held: a kerbal-typed Part with a container. Must
       NOT tighten to `container->isCapsule()` (#291): `seats` is how a capsule
       holds a suit, `contents` how anything holds cargo, and this guards the
       second -- removeFromContainer and checkContainmentTree refuse through it.
       Tightening would stop firing for a kerbal held by a non-capsule, exactly
       the state it exists to catch. */
    bool isContainedPerson() const {
        return container != nullptr && def->type == "kerbal";
    }
    /* Seats taken (non-null slots). `def->crew_capacity` is the ceiling. */
    int seatCount() const {
        int n = 0;
        for(const Part *s : seats) { if(s != nullptr) { n++; } }
        return n;
    }
    /* Size `seats` to crew_capacity. Null slots are empty seats; the index is
       stable for IVA (seat 0 stays seat 0). The only caller is addSeat, on a
       capsule that already carries its def. */
    void ensureSeats() {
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
        for(size_t i = 0; i < def->capacity.size(); i++) {
            if(def->capacity[i] > 0.0) { return true; }
        }
        return false;
    }
    /* a battery: EC storage (capacity[EC] > 0). isTank() is ALSO true for a
       battery, so the fuel system seeds and fuel-groups it like any tank. The
       test goes through PartDef::batteryWh() (#644) -- the same number the VAB's
       `store` term sums, so pool membership and pool contents stay one spelling. */
    bool isBattery() const {
        return def->batteryWh() > 0.0;
    }
    /* Top every resource to the def's capacity -- UP only, never down: only the
       contents are state, never the capacity (#383). The direction is load-bearing:
       a save may name MORE than today's catalog holds, so filling a LIVE hull
       (Game::refuelAtPad) with an assign turns a refuel into a loss. */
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
        return def->experiment_storage == ExpStorage::Courier
            || def->experiment_storage == ExpStorage::Container;
    }

    /* --- derived behavior values (read straight off the def) --- */
    double thrust() const { return def->fullThrust(); }  // rocket rated thrust (N); jets use jetThrust
    double jetFuelRate() const { return def->propellant_rate[(int)ResourceType::JetFuel]; }
    double wheelTorque() const { return def->torque; }    // N m, rated PER DRUM
    double rcsThrust() const { return def->rcs_thrust; }  // N, rated PER BELL (def->rcs_nozzles)
    double exhaustVelocity() const { return def->exhaust_velocity; }
    /* Every electrical term comes from the PartDef accessor that owns it (#644), so
       a live hull and the VAB's buildPower() row sum identical arithmetic: what a
       part costs or makes is stated once. (Which PARTS are on the hull, the EC gate
       and what the drums bill stay the sim's -- powerTick.) One term is not a part
       sum: a solar panel's watts need a sky, a direction and a shadow, so the def
       carries its aperture and Vehicle::syncInsolation mints the watts (#1050). */
    /* The housing's package figure, ungated: what one wheel block asks for when its
       busiest drum works to its limit. NOT powerActiveW() below (which prices a part
       only if it is a drum at all); the #648 bill scales THIS figure by utilisation
       -- the two are easy to confuse and one of them charges the pool wrongly. */
    double powerPackageW() const { return def->power_draw; }
    /* The same figure with the wheel gate inside it -- what a hull OWES the pool for
       its drums, so a pod's built-in triad is billed like a bought block (#596). The
       gate is the wheel test, not a def test: see the block note above. */
    double powerActiveW() const { return def->powerActiveW(); }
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
   does NOT write it: a seat's part entry names the catalog PART (SavePart::part),
   resolved by buildSeatParts. Only a WALKING kerbal has a defPath;
   buildKerbalFromSave refuses one unless the def is a single kerbal part. */
constexpr const char *const kKerbalShipDef = "res/ships/kerbal.json";

/* The ONE way a Part is minted from a catalog def (#278), so a field added to
   Part lands in every path or none. `fuel` and `experiments` may be null: a
   fresh part then takes capacity from the def, nothing in it, and no findings.
   Callers keep their own refusals (the e2e cases pin those messages), stage +
   chute deploy state, and identity. Mass is deliberately NOT an argument
   (#389): it is catalog data, so no path mints a part weighing something else. */
Part *make_part(const PartDef &pd, double hull_margin,
                const std::vector<double> *fuel,
                const std::vector<Experiment> *experiments,
                const std::string &id, Shader *partsshader);

/* Mint a suit Part from a kerbal ship def (the occupant of a seat). Its Body is
   created but never enters the physics world -- a seat's mass rides the
   containment edge through Part::effectiveMass. Tanks are seeded full like
   Vehicle::init does; a load overwrites the contents from the save.
   `def` must come from load_suit_def: the one-part / kerbal-type checks live
   there (#291) -- make_suit cannot be handed a def that would mint a half-person. */
ShipDef load_suit_def(const std::string &defPath, const PartsCatalog &cat);
Part *make_suit(const ShipDef &def, Shader *partsshader);

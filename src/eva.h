#pragma once

// eva.h -- the EVA kerbal: a one-part Vehicle subclass + its control laws.
// Pure geometry lives in evamath.h. Grounded = Bullet contact OR analytic
// terrain height (meshes only exist at max-LOD leaves, so the analytic side
// is also the fall-through guard).

#include "keys.h"                // Slot, SlotProbe (the arm signature)
#include "part.h"                // Part::kerbal (profile() reads the suit)
#include "vehicle.h"             // Vehicle

struct Game;

enum EvaMode { EVA_GROUND, EVA_SPACE, EVA_LADDER };

/* armInput's explicit deps, built at the tick call site (stack, no allocation):
   the kernel reads no Game. The camera basis is a per-frame snapshot -- armInput
   runs only when !ctl_free_cam, and free-cam is the only in-tick camera motion. */
struct EvaArm {
    const SlotProbe &held;              // the tick's held-control probe
    glm::dvec3 view_fwd, view_up;       // camera-basis snapshot (normalized + projected)
    std::vector<Vehicle *> &vehicles;   // fleet: nearestLadder / resolveLadder
    double t;                           // World.time -- [crew] timestamps
    double dt;                          // step dt -- viewYaw rate
    double tick_sim;                    // World.tickSim() -- ladder climb rate
};

struct Kerbal : Vehicle {
    /* Frictionless feet: foot friction pairs with the COM walk force (see
       applyEva) into a tipping couple attitude authority cannot out-torque.
       hullFriction carries this through every build path, save/load included. */
    Kerbal() { hullFriction = 0.0; }

    /* Identity is OWNED by the suit Part (part.h: Part::kerbal), not by this
       vehicle -- the walker is just the person's current location. */
    const KerbalProfile *profile() const {
        return parts.empty() ? nullptr : parts[0]->kerbal.get();
    }
    uint64_t profileId() const {
        const KerbalProfile *p = profile();
        return p != nullptr ? p->id : 0;
    }

    /* THE CONTROL STATE (#578). Per-tick writers: armInput()/disarm() (a live
       off-rails kerbal gets one every tick, #215); reader: applyEva().
       settleContact() is the loader's writer of mode/grounded -- pose only,
       since a freshly added hull has no Bullet manifolds yet.
         mode / grounded     which regime the laws run in this tick
         jumping             post-jump: ignore grounded until the kick is spent
         jumpPressed         the jump key's down EDGE; armInput() spends it in
                             EITHER mode so a habit SPACE tap cannot hop a
                             spacewalker, and a paused sim arms nothing
         jumpRequested       armed at arm; the first substep fires it
         walkDir             tangent walk heading, unit or 0
         viewYaw             QE yaw about the view axis, rad (accumulated)
         camBasis            [right, up, fwd] snapshot taken at arm
       RCS translation demand: the inherited Vehicle::rcsDir, via armRcs(). */
protected:
    EvaMode mode = EVA_GROUND;
    bool grounded = true;
    bool jumping = false;
    bool jumpPressed = false;
    bool jumpRequested = false;
    glm::dvec3 walkDir = glm::dvec3(0.0);
    double viewYaw = 0.0;                  // rad, accumulated
    glm::dmat3 camBasis = glm::dmat3(1.0); // [right, up, fwd] snapshot at arm
    /* THE LADDER GRIP (#1073). ladderUid is the durable half (saved with the
       kerbal; 0 = not on a ladder); ladderPart is the per-tick resolved cache,
       valid only while mode == EVA_LADDER. Everything else about the hang is
       re-derived from the pose, never remembered.
         grabPressed       the grab key's down EDGE: let go / grab nearest
         climbDir          -1..1 toward the segment's top, armed per tick (W/S);
                           a disarmed suit hangs at 0
         ladderS           hold point's arc length along the segment, re-projected
                           whenever the grip changes so a hang never jumps */
    uint64_t ladderUid = 0;
    Part *ladderPart = nullptr;
    bool grabPressed = false;
    double climbDir = 0.0;
    double ladderS = 0.0;

public:
    /* Arm this kerbal's controls for one tick: keys + camera basis + ground
       state. tick.cpp calls it once per tick, only where a pilot could hold
       keys -- a paused sim or a non-piloting scene arms nothing. Deps ride in
       as EvaArm, built at the call site, so arming allocates nothing (#581). */
    void armInput(const EvaArm &arm);

    /* Neutralize one tick for a kerbal armInput() did NOT run on (#215). The
       laws run per substep for every live hull, so a suit whose arm stopped
       would keep its last law: a stale walkDir drives it, a stale rcsDir
       burns hydrazine, a never-armed suit brakes an orbital kerbal. No
       demands, and the regime is re-derived from the pose, not remembered.
       A ladder grip SURVIVES the disarm (climbDir goes to 0): the grip is
       state, not a demand. tick.cpp calls this every tick for every live
       off-rails kerbal EXCEPT the active one; game.cpp's proximity pass
       covers suits woken later in the same tick. */
    void disarm(const std::vector<Vehicle *> &vehicles);

    /* The jump key went down (events.cpp). The rule lives on jumpPressed above. */
    void pressJump() { jumpPressed = true; }

    /* The grab key went down (events.cpp): armInput spends it -- let go when
       gripping, else grab the nearest ladder in reach (#1073). */
    void pressGrab() { grabPressed = true; }

    /* The grip, for the save and the log. The uid is the whole durable state;
       the loader restores it and the first resolution finds the part again
       (a gone part -- staged away between save and load -- clears it). */
    uint64_t ladderGrip() const { return ladderUid; }
    void restoreLadder(uint64_t uid) { ladderUid = uid; }
    /* True when the grip this suit holds is a ladder ON `v`. Reads the DURABLE
       uid, not the per-tick part cache: the cache is a raw Part* tied to fleet
       lifetime, while the uid follows the ladder across staging and undock.
       #1162: resolveLadder() refuses a grip on an on-rails ship (#1073), so
       parking a railed hull out from under a hanging suit drops the suit. */
    bool gripsLadderOf(const Vehicle *v) const;

    /* The hatch hold pose on a capsule's ladder, in the capsule vehicle's frame:
       top end plus hang offset, body along the slope facing the hull.
       Game::kerbalEVA spawns the walker here (#1073). False if the def carries
       no ladder. Static: the Kerbal vehicle does not exist yet at that call. */
    static bool hatchPose(const Part *cap, const PartDef *suit,
                          glm::dvec3 &pos, glm::dmat3 &rot);

    /* How far off the ladder line the suit's CENTRE hangs (#1158): hull
       half-width plus a hand's-width gap. Shared by the hang servo and the
       hatch pose, so a spawn is never somewhere the servo would drag from. */
    static double ladderHoldOff(const PartDef *suit);

    /* What the regime is, for the --eva-log row (#421's e2e assertions read it). */
    EvaMode evaMode() const { return mode; }
    bool evaGrounded() const { return grounded; }

    /* --eva-log: measured distance off the grabbed ladder's LINE, along its out
       normal (#1158) -- the servo sags and the e2e pin wants where the body
       really is. 0 when not hanging. */
    double hangOffLine() const;

    /* The QE yaw offset, for the save and the log: the difference between the
       saved pose and the attitude the space law would slew back to without it
       (#241), so it has to round-trip. */
    double viewYawOffset() const { return viewYaw; }
    /* The loader's door (save.cpp). No range check: the offset is an accumulator
       that never wraps by design, and the JSON reader already refuses a
       non-number. */
    void restoreViewYaw(double yaw) { viewYaw = yaw; }

    // The suit's RCS demand (Vehicle::rcsDir) is armed in the RENDER frame, not
    // ship axes: EVA thrust follows the view, which the suit's own rotation
    // lags during a slew. Hence this override is the identity.
    glm::dvec3 rcsWorldDir() const override { return rcsDir; }

    bool isEva() const override { return true; }

    /* The person's name lives on the roster profile the suit owns; this walker
       keeps no copy, and Vehicle::name stays empty so a stray rename cannot
       leave the walker and its seat disagreeing. */
    const std::string &displayName() const override {
        const KerbalProfile *p = profile();
        return p != nullptr ? p->name : Vehicle::name;
    }

    /* A Kerbal vehicle exists ONLY while the person is walking: seated, the suit
       is a seat Part in the capsule (part.h); minting this class IS going EVA
       (Game::kerbalEVA), deleting one IS boarding (Game::kerbalBoard). A walker
       rails like any hull UNLESS hanging on someone else's ladder -- its pose
       is that hull's, so a park beside it kills the grip and the kerbal falls;
       refusing at the gate covers every park site (#1073, #1162). */
    bool canRail() override;

    // Capsule-center altitude at rest: half the suit plus the two collision
    // margins that meet there. The surface margin is the terrain's on the
    // ground, the deck's own in a platform bubble (#850).
    double restAlt() const;

    /* The ground under the suit (#850): in an air platform's bubble it is the
       DECK -- local +Z up, deck top at z=0 by the authoring convention -- not
       the planet far below. In a station bubble there is no down: weightless,
       EVA_SPACE. Elsewhere the body's radial + analytic terrain, as always. */
    bool onDeck() const;
    bool inStationBubble() const;
    bool overDeck() const;   // a ray down hits the deck (not off the edge)
    glm::dvec3 groundUp() const;
    double groundAltAt(const glm::dvec3 &pos) const;

    /* #1688: metres the suit sits off the surface it should be standing ON (+ = sunk):
       the higher of the authored field (what a deepest leaf draws) and a structure's own
       collider, which is why a kerbal on a graded pad is not "in the ground". */
    double sitError();

    /* Derive mode/grounded from the loaded pose: a load starts paused, so no
       tick runs and the constructor's "standing" default would otherwise make
       the first read claim an orbital kerbal is standing. A restored ladder
       grip resolves here too (the fleet is built by load-commit time). */
    void settleContact(const std::vector<Vehicle *> &vehicles);

    // Per-substep EVA law: ground walking + jump, RCS + camera-facing
    // attitude, or the ladder hang; analytic fall-through guard in the first
    // two (a hanging kerbal must never terrain-snap).
    void applyEva(double h);

    void applyControlForces(double h) override {
        /* The overlay's per-substep clear is owned by the tick loop. The
           suit's jets bypass the recording appliers entirely: #435. */
        applyEva(h);
    }

private:
    // Authority-bounded PD slew toward `target` (braking-curve rate, torque
    // capped).
    void slewTo(const glm::dmat3 &target, double h, double authority);

    /* mode/grounded from the pose and Bullet contact, keys aside: the half of
       armInput() that disarm() needs too (#215). */
    void updateContact();

    /* Validate the grip uid among live nearby vehicles and cache the part;
       handles two generous transitions: off an END onto another segment in
       reach, and down to the ground at the bottom. True = still hanging. */
    bool resolveLadder(const std::vector<Vehicle *> &vehicles);
    /* Nearest ladder part whose segment lies within `reach` of the suit,
       among live vehicles; excludeUid skips the current grip (transfer). */
    Part *nearestLadder(const std::vector<Vehicle *> &vehicles, double reach,
                        uint64_t excludeUid);
    /* The grabbed segment in the KERBAL's frame (partPoseRelTo), off the
       cached part. */
    void ladderSegment(glm::dvec3 &A, glm::dvec3 &B, glm::dvec3 &out) const;
    /* Per-substep hang: along-axis climb servo + perpendicular position PD
       toward the hold point, attitude along the ladder facing the hull. */
    void applyLadder(double h);
};

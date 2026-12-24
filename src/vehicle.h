// vehicle.h -- the ship: Vehicle + its command types.

#pragma once

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "flightlog.h" // FlightLog
#include "fuelgraph.h" // FuelLayers: the drain layers the live drain walks (#965)
#include "sas_policy.h" // SasPolicy: pilot vs. law (#421)
#include "slew_mode.h"  // SlewMode + its words: its own header so cli.cpp can validate
                        // --autopilot without the Vehicle class (#498)
#include "losses.h"    // AscentLosses: what a burn spent, not what it did (#675)

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtx/norm.hpp>

#include "btcommon.h"
#include "actuators.h"  // ActuatorRow (the wheel rows of AttitudeAuthority)
#include "inlinevec.h"  // InlineVec: the storage the authority rows live in (#668)
#include "body.h"
#include "physics.h"
#include "drag.h"     // SilhouetteMemo (the rest of the drag law: vehicle.cpp)
#include "equirect.h" // kNoCoord (SpawnPlace's lat/lon pair); the law itself: vehicle.cpp
#include "rcs.h"      // the RCS nozzle allocator + per-substep Scratch
#include "shipdef.h"
#include "staging.h"  // StageRow / StagingSeed: the staged plan for a live ship (#948)
#include "terrain.h"
#include "frame.h"
#include "orbit.h"

struct Part;
struct CrewRoster;

/* The ONE authored-atmosphere -> drag.h conversion (#552 A2), shared by the aero
   pass and any air T/p/a readout. Takes the BODY, not a gravity: the column is
   weighed by `g` at its datum AND by seaLevelRadius() -- the two must name the
   same sphere (#683). Layer bodies' rho aloft follows g, exponential bodies
   ignore it (docs/aero.md). `layers` is BORROWED from `a`, so `a` must outlive
   the result; the loader-resolved composition rides along untransformed (#637). */
DragAtmosphere dragAtm(const AtmosphereParams &a, const TerrainBody &body);


// One ship-control command. Command() is the only control -> physics path.
enum ShipCmdType {
    ThrottleUp,
    ThrottleDown,
    ThrottleSet,   // a SETPOINT 0..1: a throttle law's channel; the keys are the RATE
    /* The attitude twin of ThrottleSet (#606): `dir` IS the aim, in the
       partAxis()/GetPos() basis. A STATE write, not a latch -- the law latches
       ShipCmd(Sas, SlewFree) once and re-states its aim here as it moves. */
    Aim,
    Thrust,
    // Ship-relative (standard aviation mapping): see applyRotationForce.
    Pitch,    // W/S: about the ship's right axis
    Yaw,      // A/D: about the ship's up axis
    Roll,     // Q/E: about the ship's nose
    Sas,       // latch an Autopilot mode; ShipCmd::mode says which (#424)
    KillRot,   // X: hold-to-kill-the-spin, NOT the latched mode (see Command())
    // RCS translation (ship-relative, KSP-style): see applyRcsForce.
    RcsNose,   // N/H: along the ship's nose
    RcsUp,     // I/K: along the ship's up
    RcsRight,  // J/L: along the ship's right
};

/* What the sender asks for -- `amount`/`mode`, not a key flip.
   Pitch/Yaw/Roll: a NORMALIZED -1..1 demand on the ship's attitude authority
   (#425), not a rad/s^2 target -- mass-dependent handling is the physics.
   Sas: `mode` carries the SlewMode. Rcs*: only the sign is used.
   ThrottleSet: `amount` IS the throttle, 0..1 of rated thrust (#400). */
struct ShipCmd {
    ShipCmdType type;
    float amount;
    SlewMode mode;
    glm::dvec3 dir = glm::dvec3(0.0);   // ShipCmd(Aim, dir): the free-aim vector (#606)
    ShipCmd(ShipCmdType t, float a = 0.0f) : type(t), amount(a), mode(SlewNone) { }
    ShipCmd(ShipCmdType t, SlewMode m) : type(t), amount(0.0f), mode(m) { }
    ShipCmd(ShipCmdType t, glm::dvec3 d) : type(t), amount(0.0f), mode(SlewNone), dir(d) { }
};

/* Why a rails tick stopped a coasting ship: the conic reached something a
   two-body coast cannot model (drag, or the ground). */
enum RailEnd {
    RailEndNone = 0,
    RailEndAtmosphere,
    RailEndGround
};

struct ScenarioDef;

/* What a start ship asked about its AIR bed's place: lat/lon and/or alt_m
   [m MSL, the datum every spawn log's alt_asl speaks]. kNoCoord = "not asked" --
   test with isnan(), never ==. Degrees are the body's ROTATING frame (equirect.h
   is the ONE (lat,lon)->dir law), so the point means "here on the map, now".
   It places a BED, not a pose: the bed keeps its altitude and speed, turns so its
   circle passes over the point. alt_m replaces the authored height via the same
   circular-orbit law; on_pad and ellipse beds refuse the asks
   (build_start_vehicles). */
struct SpawnPlace {
    double lat_deg = kNoCoord;
    double lon_deg = kNoCoord;
    double alt_m = kNoCoord;
    /* The bed's STATE as well as its place (#1220). speed_mps: AIR-relative on a
       bed that reads air, frame-relative on one that reads none. heading/pitch aim
       the NOSE and the PATH together in the local horizon frame (heading N->E), so
       pitch alone can never make an angle of attack; roll/yaw/aoa turn the HULL
       only, afterwards (yaw about up, then bank, then incidence about +X), in
       player-readable signs -- +aoa puts the nose above the flow, the same sign as
       drag.h's alpha. All six ride a CIRCULAR bed, like alt_. */
    double speed_mps = kNoCoord;
    double heading_deg = kNoCoord;
    double pitch_deg = kNoCoord;
    double roll_deg = kNoCoord;
    double yaw_deg = kNoCoord;
    double aoa_deg = kNoCoord;
    /* Where to STAND the bed, relative to where it stands (#1251): metres, signed,
       in the bed's own frame (ahead = its velocity -- ROOT frame, so not track-
       prograde on a spinning body; up = radial; side = cross(up, ahead)). Moves
       the PLACE, not the STATE: the hull keeps the bed's velocity and drifts off
       the circle like any formation offset; a load-keyed bed (#693) re-bills its
       speed at the stood-off height. Refused on ellipse beds, and on pad beds
       except orbital sites (dock-local axes there). Height rules are answered at
       the NEW radius in build_start_vehicles. */
    double off_ahead_m = kNoCoord;
    double off_side_m = kNoCoord;
    double off_up_m = kNoCoord;
    bool asked() const { return !std::isnan(lat_deg); }
    bool altAsked() const { return !std::isnan(alt_m); }
    bool offsetAsked() const { return !std::isnan(off_ahead_m) || !std::isnan(off_side_m)
                                    || !std::isnan(off_up_m); }
    bool speedAsked() const { return !std::isnan(speed_mps); }
    bool stateAsked() const {
        return speedAsked() || !std::isnan(heading_deg) || !std::isnan(pitch_deg)
            || !std::isnan(roll_deg) || !std::isnan(yaw_deg) || !std::isnan(aoa_deg);
    }
    /* heading/pitch aim the PATH, and the nose rides it; roll/yaw/aoa turn the hull
       inside whichever path the bed settled on. They are separate predicates on purpose:
       asking only roll=20 must bank an orbit bed about its prograde nose, not drag the
       nose to local north just because no heading was typed. */
    bool pathAsked() const { return !std::isnan(heading_deg) || !std::isnan(pitch_deg); }
};

class Vehicle {
public:
    /* A ship's own name. A Kerbal leaves this empty: its display name is the
       roster profile the suit owns (eva.h), so there is no second spelling to
       keep in step. Read displayName(), not this, wherever a player or a log
       sees a vehicle name. */
    std::string name;
    std::string defPath; // ship def it was built from ("" = test ship)
    /* BUILD-ORDER matters: setRoot/attach append, absorbShip appends a donor, and
       a split filters this same vector by index -- stagedDecouplers breaks ties
       with it, so a reshuffle reshuffles ship names with tests green (#544).
       Pinned in tests/test_dock.cpp (both halves of the split filter). */
    std::vector<Part *> parts;

    // SoI placement: setSoi is the one writer; null only between ctor and
    // placement (#1466 asserts it). m_parent is the AUTHORITATIVE "which body":
    // same-body queries filter this flat list, not a second body-side index.
    TerrainBody *m_parent = nullptr;
    Frame *frame = nullptr;
    // `home` is fixed at build; `slot` pads ships sharing a body+scenario.
    // Every Vehicle in World::vehicles is FLYABLE: a seated kerbal is not in it
    // (and not a Vehicle at all) -- it is a seat on its capsule's Part (part.h).
    TerrainBody *home = nullptr;
    const ScenarioDef *scenario = nullptr;
    int slot = 0;
    /* Where a start ship asked its AIR bed to sit (--startship lat=/lon=,
       --startships "lat_deg"/"lon_deg"). Empty for every other route into the
       world -- a VAB launch, a load, a dock test -- because those either stand on
       a pad or already carry a placed world state. Read once, by apply_scenarios. */
    SpawnPlace place;
    TerrainBody *sun = nullptr; // the star (light source)
    /* Per-tick "an engine fired" flag (ApplyThrust sets it; tick.cpp clears it). It has
       to START at zero: nothing between a ship's construction and the first tick's clear
       may read an indeterminate value through isThrusting() -- the deck carry and any
       movement-intent law read it, and #849's test rig caught it reading garbage. */
    float m_thrust = 0.0f;

    /* Mission journal (started by setSoi). Save-persisted: the load restores it
       before setSoi runs, so re-entering the same body is a no-op. */
    FlightLog flog;

    glm::dvec3 m_com;

    /* THE SEAT: where the crew sits (render eye, boot-camera focus, Vessel home
       distance). NOT the attitude frame: laws, stick and headings ask
       attitudeRef()/attitudeBasis() (#571, #573). finalize() sets it, so it
       must start null. */
    Part *controller = nullptr;
    /* --- the ship as ONE rigid body (btCompoundShape) -------------------

       One btRigidBody; collision shape a compound of the part hulls at their
       authored ship-local poses. No per-part bodies, no welds; a part's pose is
       always DERIVED (partWorldPose), forces go to the one body. S = the
       ship-local frame of the authored poses (part.h). The body transform is the
       COM's and its inertia is DIAGONAL, so the children are re-based into the
       principal frame:

           hull transform      =  frameS() * principal
           a part's world pose =  hull transform * principal^-1 * T_S_part */

    /* The one rigid body, wrapped in a Body for the physics API. Its MASS is
       never written directly -- it follows from the parts via rebuildCompound.
       hull OWNS btBody and shape; its render assets are null. */
    Body *hull = nullptr;
    /* Coulomb friction, written by rebuildCompound() into every body it mints --
       other grip (eva.h) sets it once. */
    double hullFriction = kDefaultHullFriction;
    btTransform principal = btTransform::getIdentity();
    /* The compound's parts in child-index order (always `parts`). Indices are
       rebuild-scoped: map a hit back through this. */
    std::vector<Part *> compoundParts;

    /* What the ship presents to the air (#463, #945): AREA is rotation-invariant,
       so the whole ship is projected through ONE flow plane in frame S and
       `aeroSilParts` holds each part's silhouette polygon there. A chart HIT
       writes nothing here -- these are the last MISS's polygons; only the cached
       bill is current. The UNION of the polygons (not a hull over merged
       vertices) is the drag area. SilhouetteMemo caches per flow DIRECTION,
       stale by generation; mass does not change the silhouette, so invalidation
       is fingerprint-gated (geometry = parts + mounts + drag anchors). */
    std::vector<std::vector<glm::dvec2>> aeroSilParts;
    std::vector<SilhouettePart> aeroSilPartAtt;
    /* The bill's PARTITION, polygon-for-polygon with aeroSilParts (#945): each
       part's VISIBLE (unoccluded) area in the union, and that area x its cd as
       the flow faced it -- current on a HIT too (blended from chart nodes), which
       is what lets per-part readouts work at any cadence. PartProj (#947): each
       part's OWN shadow, so 1-vis/proj = what the union refused (exactly zero
       when exposed). PartCp (#1106): credit x the part's own centroid, so
       Cp[i]/Vis[i] is that part's pressure share and the weighted sum IS the
       hull's cpNum. PartCdSupA (#635): the same credits at SUPERSONIC anchors;
       one regimeMix per substep keeps SUM(part CdA) = the hull's cdNum x area.
       PartPtr is the positional twin the copy onto Parts follows (#945's audit). */
    std::vector<double> aeroSilPartVis;
    std::vector<double> aeroSilPartCdA;
    std::vector<double> aeroSilPartProj;
    std::vector<glm::dvec3> aeroSilPartCp;
    std::vector<double> aeroSilPartCdSupA;
    std::vector<Part *> aeroSilPartPtr;
    // Scratch for filling cache nodes: those polygons belong to the cell
    // corners' flow directions, not the substep's, so they need their own set.
    std::vector<std::vector<glm::dvec2>> aeroSilNode;
    std::vector<SilhouettePart> aeroSilNodeAtt;
    SilhouetteMemo aeroSil;
    uint64_t aeroGeomKey = 0;      // fingerprint the silhouette cache is keyed to
    bool aeroGeomValid = false;    // false = no geometry cached yet
    void refreshAeroGeom();

    /* #556/#555: the airframe's LIFTING SYSTEMS -- co-planar panels grouped into
       wings by drag.h::classifyLiftingSystems; each lifting part indexes one via
       Part::aeroSystem. Rebuilt with the geometry cache's fingerprint; the aero
       pass only reads. */
    std::vector<LiftingSystem> aeroSystems;
    void groupLiftingSystems();

    /* LANDING GEAR: the hull's gear wheels (Part::isGearWheel), rebuilt with the
       geometry cache so staging/docking re-group for free; the ground pass only
       reads. Empty for a wheel-less hull, which makes applyGroundForces a no-op. */
    std::vector<Part*> gearParts;
    void groupGearParts();

    /* LANDING LEGS: the hull's footpads (Part::isLeg), same rebuild discipline
       as gearParts. The ground pass stands them with the brake held on. */
    std::vector<Part*> legParts;
    void groupLegParts();

    /* The fastest gear/leg touch THIS substep (#1487): closing speed at the
       pad, with the part and body it met (null = terrain). Suspension makes no
       Bullet manifold, so this is the only witness; tick.cpp drains it. */
    struct SuspensionImpact {
        Part *part = nullptr;
        Body *ground = nullptr;
        glm::dvec3 point = glm::dvec3(0.0);
        glm::dvec3 normal = glm::dvec3(0.0, 0.0, 1.0);
        double speed = 0.0;    // m/s, closing
    };
    SuspensionImpact suspImpact;

    /* The water entry THIS substep (rising edge of hull wetness): one splash
       per entry, with the deepest-submerged part as its witness. tick.cpp
       drains it; the forgiving damage policy lives in water.h. */
    struct WaterImpact {
        Part *part = nullptr;
        glm::dvec3 point = glm::dvec3(0.0);
        glm::dvec3 normal = glm::dvec3(0.0, 0.0, 1.0);   // unit up
        double speed = 0.0;    // m/s, normal component into the water
    };
    WaterImpact waterImpact;

    /* Per-substep scratch for the induced bill (#556): the lift each surface made,
       held until every surface has contributed, because the price is the SYSTEM's
       CL^2/(pi e AR) and the system's CL needs the whole sum. One reused vector --
       no allocation in steady state, and the sample count is the number of surfaces
       that actually made lift this substep. */
    struct AeroLiftSample {
        Part *part = nullptr;           // the surface that made it (#730 bills it per part)
        glm::dvec3 r = glm::dvec3(0.0);   // mount offset from the COM, frame S
        glm::dvec3 vp = glm::dvec3(0.0);  // the flow at the surface, frame S
        double q = 0.0;                   // that flow's dynamic pressure
        double area = 0.0;                // lift_area or control_area
        double lift = 0.0;                // |F| the law just made, newtons
        int system = -1;                  // index into aeroSystems
    };
    std::vector<AeroLiftSample> aeroLiftSamples;
    /* Per-system scratch for that bill, sized by groupLiftingSystems (which runs on
       a geometry change), so the per-substep pass only fills and reads. */
    std::vector<double> aeroSysLiftOverQ;
    std::vector<double> aeroSysCdi;
    void applyInducedDrag(Body *forceHull, double dragCd, glm::dvec3 &ftotal,
                          glm::dvec3 &moment, bool record);

    /* In the physics world? Asked of Bullet, not a flag. */
    bool hullInWorld() const;

    btCompoundShape *compoundShape() const;

    /* The part shapes at their authored poses in frame S -- the input to
       Bullet's principal-axis solve, and the source of the child poses the
       hull compound is re-based from. Held between rebuilds so a burn, which
       changes only the MASSES, can re-solve in place instead of minting a
       compound, a rigid body and their broadphase proxies every time the mass
       drifts past kMassRebuildFrac. Never registered with a world and its
       child poses only change at a rebuild, so it wants no AABB tree. */
    btCompoundShape *geomS = nullptr;
    /* The per-child masses fed to that solve (kept out of the hot path so the
       re-solve allocates nothing). */
    std::vector<btScalar> geomMasses;

    /* Always through a quaternion: btMatrix3x3 is row-major and glm
       column-major, so copying elements silently transposes. */
    static btTransform toBt(const glm::dvec3 &pos, const glm::dmat3 &rot);
    static void fromBt(const btTransform &t, glm::dvec3 &pos, glm::dmat3 &rot);

    /* Frame S in world coordinates: the hull's COM frame back through
       `principal`. */
    void frameS(glm::dvec3 &pos, glm::dmat3 &rot) const;

    /* The COM: the hull transform's origin, in world coordinates. O(1). */
    glm::dvec3 comPos() const;

    /* The compound's inertia tensor in WORLD axes (#1053). Bullet keeps the solve's
       diagonal in the hull's PRINCIPAL frame plus the pose that carries it -- the same
       pair refreshMassProps() audits against Bullet's cached inverse (#438) -- so this is
       two rotates, not a solve. Public because anything that moves angular momentum
       through a merge has to know what each hull carried into it. */
    glm::dmat3 hullInertiaWorld() const;

    /* The spin this hull would have if it carried the world angular momentum `L` about
       its own COM: w = I^-1 L, done in the principal frame (two rotates and three
       divides) instead of solving a 3x3. An axis whose diagonal is zero is immovable and
       answers no spin for it, which is what Bullet does with such a body too. */
    glm::dvec3 spinForAngularMomentum(const glm::dvec3 &L) const;

    /* Place the ship: frame S at (sPos, sRot). Leaves BOTH velocities alone. */
    void placeShip(const glm::dvec3 &sPos, const glm::dmat3 &sRot);

    void placeShipAtCom(const glm::dvec3 &com, const glm::dmat3 &sRot);

    /* (Re)build from the CURRENT part list. Frame S and the velocity carry
       across. */
    void rebuildCompound();

    /* COM of the CURRENT part masses, in frame S. */
    glm::dvec3 compoundCom() const;

    /* True mass COM minus the hull's transform origin, world axes. Nonzero in a
       burn (the origin lags the draining tanks). */
    glm::dvec3 comOffset() const;

    void refreshCompound();
    static constexpr double kComRebuildTol = 0.01;
    static constexpr double kMassRebuildFrac = 1e-3;

    /* Fuel burn moves MASSES but not geometry: re-solve the principal frame
       against geomS, re-base the live compound's children, re-set the body's mass
       props and pose -- bit-identical to rebuildCompound(), and it allocates
       nothing. False = the geometry moved (or nothing to refresh): caller must
       do the full rebuild. */
    bool refreshMassProps();

    /* The compound must reproduce the assembly it was built from (mass
       properties + child poses), recomputed independently. */
    void checkCompoundInvariants() const;

    /* The cheap half of those invariants -- the geomS mirror and the world
       inverse-inertia tensor -- so refreshMassProps() can check itself instead
       of waiting for a full rebuild to notice. */
    void checkHullMirrorInvariants() const;

    /* The containment invariant (part.h): each part is attached to exactly this
       vehicle and the container/contents/seats edges agree. */
    bool checkPartInvariants() const;

    /* One attached part's containment subtree, depth-first -- the walk
       checkPartInvariants runs per part, because effectiveMass and ~Part recurse
       without limit and a violation below depth 1 is just as fatal. */
    bool checkContainmentTree(Part *p, int depth) const;

    /* The part frame S is anchored to: the one with no parent edge. */
    Part *rootPart() const;

    /* The shroud condition (PartDef.shroud): a part on p's EXHAUST face. Live,
       not cached: staging drops the child. */
    bool hasChildBelow(const Part *p) const;

    /* --- part state accessors: derived through `principal` from the hull's
       transform (a part has no body of its own). */
    void partWorldPose(const Part *p, glm::dvec3 &pos, glm::dmat3 &rot) const;
    /* The same pose relative to the hull COM: ship-local quantities only, so
       exact at any distance. */
    void partPoseRelCom(const Part *p, glm::dvec3 &pos, glm::dmat3 &rot) const;
    glm::dvec3 partPos(const Part *p) const;
    glm::dmat3 partRot(const Part *p) const;
    /* the part's local axis n (0 = right, 1 = up, 2 = nose) in world axes */
    glm::dvec3 partAxis(const Part *p, int n) const;
    /* The direction a thruster on this part pushes RIGHT NOW: the authored +Z
       swung by the part's live gimbal state (src/gimbal.h). Zero gimbal is
       exactly partAxis(p, 2). */
    glm::dvec3 partThrustDir(const Part *p) const;
    glm::dvec3 partVel(const Part *p) const;
    /* The compound is ONE rigid body, so there is no per-part rate to ask for: every
       part of a ship shares the hull's angular velocity (#574). */
    glm::dvec3 hullAngVel() const;

    /* --compound-check: rebuild + report the simulated body. */
    void compoundCheck(double time);

    /* Fuel links (PartDef.fuel_link): one-way group -> group. Virtual. */
    struct FuelLink { Part *from; Part *to; };
    std::vector<FuelLink> fuelLinks;

    /* Drain layers per fuel group, dense by group id, walked on first use and
       dropped by buildFuelGroups. Same CSR shape as the staging preview (fuelgraph.h),
       so live drain and preview walk ONE code path (#965). Empty layerStart = "not
       walked yet". A held reference cannot go stale by growth, only by a silent
       drop after a renumbering -- re-ask rather than hold a slot. */
    mutable std::vector<FuelLayers> drainLayers_;
    /* rev[Y] = { X : X feeds Y }, from fuelLinks, rebuilt on the first layer ask
       after a renumbering. Sound because every fuelLinks writer renumbers before
       the ship drains; if a live link edit ever becomes legal, this graph wants a
       version counter (#973 debates one for hull mass). */
    mutable std::vector<std::vector<int> > drainRev_;

    /* Which parts of each fuel group are TANKS, as a CSR (#974): group g owns
       memberOf_[memberStart_[g] .. memberStart_[g+1]), indices into `parts`, kept
       in `parts` order so drain sums land bit-for-bit where the old per-ask scan
       did. `Part::fuelGroup` has exactly one writer (buildFuelGroups); every
       `parts`-order writer renumbers before the ship drains, so these indices never
       outlive the parts they name. Pinned against a plain scan in test_fuel, and
       after a merge/split in test_dock and test_contain. */
    std::vector<int> memberStart_;   // nGroups + 1 boundaries
    std::vector<int> memberOf_;      // part indices, grouped, `parts` order within a group

    /* The group's slice of that table. The group id cannot be out of range (both
       tables are rewritten by buildFuelGroups), so the checked hazard is the index
       INTO `parts` that a stale writer could leave: memberOf_ ascends within a
       group, so its last entry covers the slice -- one compare per group. */
    void groupSlice(int grp, int &begin, int &end) const {
        assert(grp >= 0 && grp + 1 < (int)memberStart_.size());
        begin = memberStart_[(size_t)grp];
        end = memberStart_[(size_t)grp + 1];
        assert(begin == end || memberOf_[(size_t)end - 1] < (int)parts.size());
    }

    /* --drain-log state. drainSample() runs every tick the sim steps this ship, so
       the interval is SIM time and warp-invariant (#376). What accumulates is
       everything since the last PRINT (a burn shorter than the print gap still
       counts); each group's rate divides by the time THAT group spent. The step
       comes from the caller, not this clock: a ship that stops being sampled must
       not resume with one step spanning its whole inactive stretch. */
    std::map<int, double> drainPrevMass_;   // group -> kg at the last sample
    std::map<int, double> drainSpent_;      // group -> kg spent since the print
    std::map<int, double> drainSpentSpan_;  // group -> s of sim it spent in
    double drainSpan_ = 0.0;                // s of sim covered since the print
    bool drainPrimed_ = false;              // a sample ran on this part tree

    /* #1333: what the last drain tick spent, published where the spending happens.
       FuelDraw::drawn is the kg that LEFT the tanks, not the draw it sized (#531's
       "bill the tanks, not the plan"). Lifetime is clearThrust's, not
       ApplyThrust's: tick.cpp clears the armed thrust at the top of every tick and
       these go with it, so 0 always means "this tick drew nothing" -- a readout
       written only in ApplyThrust would keep a coast's last rate alive. */
    double lastPropFlow = 0.0;     // kg/s of propellant the last drain tick drew
    double lastPropThrust = 0.0;   // N armed by the parts that drew it

    /* --dv-log state: the TSIOLKOVSKY side of the budget, m/s since the ship
       existed. The delivered side lives in losses_ (losses_.dv - losses_.steer is
       the along-velocity figure); two members integrating the same force would be
       two owners of one integral, how [dv], [ascent] and [rec] would start pricing
       one flight differently (#933). dvRocket_ integrates ve*ln(m0/m1) over what
       the engines actually drained, sharing the part table's ve and burn rate with
       losses_.dv. LIMITATION: main engines only -- RCS pushes and jets never reach
       it, so dv_del reads 0 for an RCS-only nudge (#368). */
    bool dv_log_enabled = false;   // synced from args per tick (tick.cpp)

    /* PILOT vs SAS on one axis (#421, #425 D-2): who owns an axis when a held key
       and a latched law both ask. A player control preference, not ship state:
       synced from the Game per tick, NOT in the ship save. The mask is applied in
       applyRotationForce, where both demands are still separate vectors. */
    SasPolicy sas_policy = SasStickOwnsAxis;
    /* The wheels' ENABLE mask (#425 D-2): switched-off drums are absent from the
       capability model exactly as unpowered ones (#418), so no law or readout can
       promise a maneuver they will not do. Saved with the ship (a property of THIS
       vessel); the handle is the Systems window's checkbox (#649). */
    bool wheels_enabled = true;
    /* The same door for control surfaces (#649): switched-off fins are absent from
       the capability model, and a closed door emits no rows, so surfaceLat_ carries
       nothing for applyAeroForce to spend. Trim still applies (a build fact, not a
       steering command). Saved with the ship. */
    bool surfaces_enabled = true;
    /* The same door on the RCS ring's ATTITUDE half (#595): with it shut the bells
       are absent from the capability model, so the ship steers on wheels and gimbals
       only and never drinks hydrazine to turn. GATES ATTITUDE ONLY -- translation
       keys still fire the ring whatever this says. No rows means no law, readout or
       setpoint can promise a turn the player declined (#418). Saved with the ship. */
    bool rcs_attitude_enabled = true;
    /* The same door on the nozzles (#768): shut, the stage emits no TVC authority
       and the nozzles walk back to neutral at their own gimbal_rate instead of
       freezing where the stick left them. GATES STEERING only, never thrust -- an
       engine off the COM still torques the hull while it burns; that is rigging,
       not steering. No EC-power second reason (a mechanical gimbal needs none).
       Saved with the ship. */
    bool tvc_enabled = true;

    /* How fast an attitude LAW may swing this hull, rad/s; 0 = no ceiling (#678).
       It clamps what the law WANTS (slewDemand's w_des), never the actuator rows --
       alpha stays the honest capability answer (#572, #608) and the stick stays
       full-authority (#425). Clamping the want is what buys the coast: at the
       ceiling the law asks for nothing and the actuators let go. kill-rot and the
       translation keys are out of reach on purpose. 0 means UNLIMITED, not the
       slider's floor (gameui.cpp owns the range). Saved with the ship. */
    double sas_turn_rate = 0.0;

    /* How hard this hull's RCS KEYS may push, as a fraction of what the ring can
       deliver ALONG the asked direction -- rcsReachableAlong() (#1119), so the
       referent is per-direction: read it as a dial position, never as newtons
       (lim=NN% rides the [rcs] debug row). Caps the DEMAND in rcsPlan only: the
       bells keep their ratings and the fuel draw follows the firing pro rata.
       1.0 = full authority, 0.0 = the keys fire nothing (deliberately NOT the
       rcs_attitude_enabled door). Saved with the ship; --rcs-frac is its CLI twin. */
    double rcs_thrust_frac = 1.0;

    /* #1124: the same dial for the ring's POINTING half -- dimming the keys alone
       makes steering STRONGER (#595's priority leaves the unspent bell to the
       attitude walk), so this multiplies what each bell has LEFT for pointing in
       attitudeAuthorityRows() ((1 - c_i) * frac), touching the authority figures,
       the law's plan and the stick's ask at once. The bells' RATINGS stay untouched
       (attitudeAuthorityHardware() ignores this field, so [steerlog]'s rcs_hw=
       still says what the ring IS worth; att_lim=NN% says what it may do).
       0 is the dimmer's end, not the switch: the rows stay PRESENT so kill-rot
       survives -- only the switch may collapse them. */
    double rcs_attitude_frac = 1.0;

    double dvRocket_ = 0.0;
    double propSpent_ = 0.0;       // kg of rocket propellant drained
    double dvVeLast_ = 0.0;        // last ve used, exhaust_scale applied (m/s)

    /* What the burns this hull has flown COST, in m/s (#675) -- and the only record
       of what they DELIVERED: losses_.dv - losses_.steer is the along-velocity
       figure --dv-log prints (#933); dvRocket_ beside it is the tank's side.
       lossTick() is the only writer, once per substep. NOT in the ship save: a load
       builds new Vehicles, so the counters start at zero (#304). */
    AscentLosses losses_;
    const AscentLosses &ascentLosses() const { return losses_; }

    /* What syncInsolation() measured over this hull, last time it ran. A hull that has
       never synced reads (lit, 0 W) -- the picture says sun, the panels say nothing,
       which is the split #1050 exists to close. Same never-ticked caveat as
       net_power_w_ below it. */
    bool sunlit_ = true;
    double solar_gen_w_ = 0.0;

    /* EC gate for the wheels (powerTick). Default true: no EC system = ungated. */
    bool powered_ = true;
    /* The watts powerTick struck its last balance on (gen - constantDraw -
       activeDraw); the Systems window and --power-log print THIS (#659), so a bill
       term getPower() does not report cannot make the pilot's number silently wrong
       (#642's mistake shape). A RECORD, not a live sum: drainEC/chargeEC clamp, and
       staleness is bounded by one powerTick -- EXCEPT a never-ticked hull reads 0.0,
       and the docking frame can be post-dock terms vs a pre-dock record. */
    double net_power_w_ = 0.0;
    /* The shaft watts applyPropellers settled on for the last pass (#1605). A RECORD billed by
       the next powerTick, riding clearThrust's per-tick release (#1333's trap, on the power
       channel): ApplyThrust does not run on a coasting tick, so a coast bills the pool nothing. */
    double prop_draw_w_ = 0.0;
    /* powerTick's pre-disc balance (#1605): gen - constantDraw - activeDraw, floored at 0.
       applyPropellers meters a disc against this rather than net_power_w_ because that figure
       already has the disc's own watts out of it, which would meter the disc down by itself. */
    double prop_afford_w_ = 0.0;
    /* The brown-out latch (#642). A hull whose generator cannot pay the wheels' bill
       drains its pool, the wheels cut, surplus recharges the pool, they re-arm --
       free-running that is a relaxation oscillator at the SUBSTEP rate, so the cut
       LATCHES: the drums stay cut until the pool banks kWheelsRecoverS of
       commanding (or, on a store too small to ever bank a whole maneuver, half
       full, so the margin cannot strand a hull). Both thresholds are DURATIONS,
       never the caller's step: a railed hull is billed one warp hop at a time
       (#647), so a step-scaled cut would brown out every warped hull. The latch
       weighs the full rating, not the delivered bill (#648: deliberate -- the gate
       is a build question and must not read the bill); the half-store backstop
       never fires at shipped scale, so the bank is the whole answer (#895). */
    bool wheels_brown_out_ = false;
    static constexpr double kWheelsRecoverS = 10.0;   // s of commanding banked before re-arm
    static constexpr double kWheelsCutS = 0.1;        // s of commanding the pool must cover
    /* #652: armed by powerTick() on the substep or the warp hop that empties the pool,
       consumed by tick.cpp's watcher, which puts the words on it. Transient like
       powered_: a loaded hull re-derives its balance on the next tick, and a notice for
       a crossing the player already watched would be a false alarm about a hull they
       chose to park empty. */
    bool ec_dry_notice_ = false;

    /* Rails: an idle ship coasts on its two-body conic instead of being
       integrated -- its body is parked out of the Bullet world, its pose
       re-derived from the conic each tick. While coasting ship->frame is the SOI
       body's INERTIAL node; a grounded ship FREEZES (railFrozen). */
    bool onRails = false;
    bool railFrozen = false;    // grounded park: no conic, static in the
                                // rotating frame
    /* One [ground] row per underground excursion (#1559): tick.cpp's
       reportMissingGround() sets it, and a hull that gets clear of every peak clears it,
       so a second excursion can report again. */
    bool underGroundReported = false;
    /* Which TerrainBody attach already had this hull's column drilled for
       collision (#1570). -1 = none; out of band clears it so a descent can seed. */
    int ground_seed_attach = -1;
    /* #1682's hold, per tick: seconds this hull has stood on an analytic surface because its
       column has no collider yet, and how far its belly got from that surface while held (+
       under, - above). [groundhold] prints both; no rows = never held. */
    bool ground_hold_armed = false;  // seen arriving from above, not already under the datum
    double ground_hold_s = 0.0;
    double ground_hold_dip = 0.0;
    bool ground_hold_now = false;
    /* Initialised, not just declared: game.cpp and save.cpp set
       onRails + railFrozen without goOnRails(), so the rail pose can be
       unwritten -- leaveRails() would then place the hull at garbage. */
    glm::dvec3 rail_pos = glm::dvec3(0.0);   // m, cluster COM in ship->frame coords
    glm::dvec3 rail_vel = glm::dvec3(0.0);   // m/s, ship->frame coords
    /* The spin, in the SAME frame the rail state lives in, so a rails round trip is
       a no-op for it (#1042). The rails integrate the ATTITUDE with it (#1056), so
       a coasting hull keeps turning rather than waking at the heading it fell
       asleep at. Precession is NOT modelled: the hull keeps the axis it parked
       with. A frozen park reads zero by construction. */
    glm::dvec3 rail_omega = glm::dvec3(0.0);  // rad/s, ship->frame coords
    glm::dmat3 rail_orient = glm::dmat3(1.0); // park frame -> ship->frame axes
    /* Frame S's axes at park time (the ship is rigid: nothing per-part).
       rail_orient * railRot is the hull's S -> frame rotation, so railRot stays
       valid across a frame hop that re-expresses rail_orient. */
    glm::dmat3 railRot = glm::dmat3(1.0);
    /* The instant rail_pos/rail_vel describe: must equal frame->rail_time when
       composed. */
    double rail_epoch = 0.0;

    double exhaust_scale = 1.0;  // --exhaust-scale: scales ve and all jet
                                 // thrust; synced per tick
    /* --hull-lift-scale: multiplies every part's authored `body_lift` at billing
       time AND the CLa/SM slope with it -- force and slope are the same law
       differentiated, so a knob scaling one only would print a static margin the
       hull is not flying. 0 = wings-only. NOT a re-author: def->body_lift stays
       the catalogue fact. Synced per tick like the scalars either side of it. */
    double hull_lift_scale = 1.0;
    double drag_cd = 1.2;        // --drag-cd: the drag BILL multiplier (drag.h).
                                 // Scales the hull silhouette's Cd*A and every
                                 // surface's drag bill -- never the lift or control
                                 // force (#502). 0 = no drag. Chute Cd*A separate.

    /* Last substep's water law (applyWaterForces), for the --water-log. */
    glm::dvec3 lastWaterForce = glm::dvec3(0.0);   // buoyancy sum, frame axes
    glm::dvec3 lastWaterDrag = glm::dvec3(0.0);    // drag sum, frame axes
    double lastWaterVolume = 0.0;                  // displaced volume [m^3]
    double lastWaterFrac = 0.0;                    // sum of part volume fractions
    double lastWaterDepth = 0.0;                   // COM below the sea sphere [m]
    /* #1666: the totals above can only show a SUM, so no bed could ask which part the
       waterline cut. Filled only when applyWaterForces' logParts is set, and cleared with
       those totals, so a dry hull cannot print last tick's parts. */
    struct WaterPartLog {
        std::string part;        // Part::id, the same handle [damage]/[break] print
        unsigned long long uid;
        double volume;           // m^3 of THAT part's own convex hull
        double frac;             // 0..1 of that part under the plane
    };
    std::vector<WaterPartLog> lastWaterParts;
    double lastWaterVrel = 0.0;                    // |COM velocity relative to water| [m/s]
    bool waterWet = false;                         // any part submerged last substep

    /* Last substep's aero (applyAeroForce), for the --drag-log. */
    glm::dvec3 lastAeroForce = glm::dvec3(0.0);   // total (lift + drag)
    /* The lifting-surface forces: every lifting surface's slope force AND every
       control surface's DEFLECTION force (#699 -- a deflection is perpendicular to
       its own surface's flow and #494 bills it induced drag like any lift). NOT a
       component of lastAeroForce: each surface feels its own flow (#483), so the
       two agree only as far as the hull's surfaces agree with each other. */
    glm::dvec3 lastLiftForce = glm::dvec3(0.0);   // slope force + deflection, vector sum
    /* The sum is DELIBERATELY a vector sum, where the induced bill below it is a scalar
       one (applyInducedDrag adds |L_i|/q_i, so a wing's upload and a tab's download add
       instead of cancelling -- that inconsistency is open as #562). For "how much is the
       air holding this hull up", cancelling is the right arithmetic. */
    /* The aero force SPLIT ABOUT THE AIR-RELATIVE FLOW: textbook L and D, halves of
       lastAeroForce. lastFlowDrag = -(ftotal . flowHat), N (+ = the air holds the
       hull back; it goes negative when the air PUSHES, which makes a ratio out of it
       meaningless rather than large). lastFlowLift is the perpendicular remainder --
       the FULL remainder, so with sideslip a fin's side force sits in it: the
       flow-plane split of the force, not the wing's lift. --drag-log's Ld= is
       lastFlowLift / lastFlowDrag (#694), the ratio a glide ratio equals. CAVEAT:
       A= and Cd= print the RAW hull product while the force charges drag_cd x them,
       so a ratio built from the printed numbers without that multiplier sits high. */
    double lastFlowDrag = 0.0;
    double lastFlowLift = 0.0;
    /* lastAeroForce resolved on the HULL's own axes, in the vocabulary --drag-log's
       tauR=/tauP=/tauY= and [grndlog]'s arm= use: +nose along +Z, +up along +Y, and
       +right the PILOT's right -- attitudeBasis()[0] is up x nose, the physical PORT
       side, so this is its negative. A sign flipped here survives every magnitude in
       the log, which is why the bench pins it. The flow split above cannot answer a
       ground-handling question (at small sideslip its perpendicular half is almost
       pure lift); #1290's runway roll-away turns on the side force, #1136 in pitch.
       These three close on |lastAeroForce|: sqrt(right^2 + up^2 + nose^2). */
    double lastAeroRight = 0.0;
    double lastAeroUp = 0.0;
    double lastAeroNose = 0.0;
    /* One gate for both readouts of the flow split (#694): --drag-log's Ld= and the
       F4 aero window. False means dash: no usable flow last pass, no along-flow
       force to divide by, or one under a thousandth of the total (a meaningless
       quotient). applyAeroForce skips its AoA measurement below kAoAFlowFloor but
       still records the force, so only this gate keeps Ld= off a hull with no flow
       to score. */
    bool flowLd(double &ld) const {
        if(!lastDragAlphaValid || lastFlowDrag <= 1e-6) return false;
        if(lastFlowDrag * 1000.0 <= glm::length(lastAeroForce)) return false;
        ld = lastFlowLift / lastFlowDrag;
        return true;
    }
    /* lastLiftForce . local vertical (away from the body centre): + = the lifting
       SURFACES (wings and deflected tabs together since #699) are holding it UP;
       can go negative when the tail pushes down. Signed so --drag-log pins the
       lift DIRECTION, not just its magnitude -- a flipped AoA sign hid that (#448). */
    double lastLiftVert = 0.0;
    /* The airframe's own up axis . local vertical: +1 upright, 0 on its side,
       -1 inverted. The --drag-log's guard rail -- L_up only means "the surfaces
       hold the ship up" while this is positive. */
    double lastUpVert = 0.0;
    glm::dvec3 lastAeroTorque = glm::dvec3(0.0);  // moment about the COM
    /* The aero pass's own read, last substep. lastDragAlt is metres above the
       sea-level DATUM (r - seaLevelRadius()), NOT above the ground or the bare
       radius, so it goes negative exactly where lastDragRho peaks (#245).
       applyAeroForce zeroes the pair before its early-outs, so "no air", "no
       atmosphere" and "--drag-cd 0" all read 0/0, not last substep's value. */
    double lastDragAlt = 0.0;
    double lastDragRho = 0.0;
    /* The dynamic pressure the pass stood in: 1/2 rho v^2 at the COM with v the
       AIR-relative speed (#675) -- the ship-wide counterpart of the chute limiter's
       qpt and of each surface's localFlow q; the whole-ship max-Q number nobody
       stored. Zeroed with the pair above, so no air reads 0 rather than last
       substep's value. */
    double lastDynPressure = 0.0;
    /* The largest q this hull has ever stood in, same units. NOT zeroed when the
       air goes away (a peak is a fact about the hull, not a substep reading) and
       NOT stale on rails -- it is "the worst q the pass has billed", which on a
       railed aerobrake wakes at the wake: the aero pass is not stepped under rails
       warp and railAdvance tests for air only at the hop's endpoint. Belongs to the
       hull object: a load, a stage or an undock starts it over (#49 asks about
       splits, #733 per part). PeakValid is the #726 absence spelling: q = 0 is a
       real reading in still air, so a peak that never saw air must not print 0. */
    double lastDynPressurePeak = 0.0;
    bool lastDynPressurePeakValid = false;
    /* The air the pass stood in, last substep (#552 A2/A3): the body's profile at
       this hull's altitude -- T [K], p [Pa], a [m/s] -- plus lastAirV, the
       AIR-relative speed AT THE COM (the [drag] line's |v|= is the FRAME speed,
       which on a spinning body is a different number, #97). A surface's own q= and
       mach= divide localFlow's speed instead, which adds that part's omega x r.
       On a layer body all four go 0 at/above the air top (#632). Zeroed with the
       pair above before applyAeroForce's early-outs; a railed hull never runs the
       pass, so these hold their pre-rails values while --drag-log keeps printing
       (#627). */
    double lastAirT = 0.0;
    /* The profile's own temperature at the hull BEFORE any ground coupling (#724 D), so
       --solar-log prints measured numbers for both sides of the blend instead of
       recomputing one of them. */
    double lastAirProfileT = 0.0;
    double lastAirP = 0.0;
    double lastAirA = 0.0;
    double lastAirV = 0.0;
    double lastDragAlpha = 0.0;  // AoA (rad); + = nose above the flow (drag.h)
    /* The flow's angle off the nose in the YAW plane (rad), AeroFrame's other
       angle. Not a control readout (#450 wants it bundled with a yaw law) -- it
       is the silhouette cache's second key, so the drag log prints it. */
    double lastDragBeta = 0.0;
    /* Whether lastDragAlpha measured a flow worth reading: AeroFrame::valid AND
       the air-relative speed clears kAoAFlowFloor. False alpha is not "flying
       straight down the flow" -- it is "there is no flow to have an angle to". */
    bool lastDragAlphaValid = false;
    /* Whether lastDragBeta measured one too -- a DIFFERENT test from alpha's, not a
       copy. The speed floor that gates alpha says nothing about beta, whose yaw
       needs a projection onto the hull's nose-right plane to exist at all: a parked
       hull in wind clears the floor by miles and still has no sideslip, because its
       flow lies along the up axis (AeroFrame::betaValid, constants.h:kBetaIllCondDeg,
       #787). Nothing that prints or records beta asks both questions today, which is
       the bug; the forces ask neither, since no force reads beta directly. */
    bool lastDragBetaValid = false;
    double lastDragArea = 0.0;  // BODY silhouette facing the flow (m^2) -- since
                                // #455 the union refuses any part with lift_area or
                                // control_area, so this is what the hull stops, not
                                // what the airframe presents
    double lastDragCd = 0.0;    // the parts' cds, meaned over the area each one CONTRIBUTES
                                // to the union (#945) -- a part behind another does not vote
    /* The hull's whole along-flow bill THIS billed substep [W]: drag_cd x q x |vp|
       at the cp x (lastDragCd x lastDragArea) -- the same product the #945
       partition splits per part, so it EQUALS the sum of the formDragWatts columns
       (pinned by test_aerosweep). #1114: the part-window body cards share ONE
       worst-frame publish per hull (HullFlowPub below); lastFormQ/lastFormMach are
       that frame's flow at the cp (#486, #1113 -- one hull, one frame). Zeroed at
       pass start and on rails with the form columns. */
    double lastFormWatts = 0.0;
    double lastFormQ = 0.0;      // [Pa] dynamic pressure at the cp, this substep.
                                 // Exactly 0 while the flow row lives is the
                                 // rotation sweep cancelling the COM flow at the
                                 // cp (#486) -- a real zero at the billing point.
    double lastFormMach = 0.0;   // Mach in that same flow
    /* #1114: the hull's flow row is ONE figure, so the worst-frame window, the
       publish tick and the published sample live on the HULL, not per card --
       per-card holds produced two q's for one hull, and a card opened mid-window
       can never see frames that predate it. The per-part columns of the SAME frame
       travel with it so each card's rows keep multiplying back. UI-cadence state on
       the model has precedent (stagedRows_, #948); drawPartWindows is its only
       reader and writer. It dies with the hull. */
    struct HullFlowPub {
        double nextRead = 0.0;            // ImGui::GetTime() of the next publish
        unsigned long long updFrame = 0;  // last ImGui frame this was refreshed
        double worstW = 0.0;              // the window's best hull bill so far
        double worstAlpha = 0.0, worstQ = 0.0, worstMach = 0.0;
        /* the parts' columns OF that best frame, indexed into parts; a size
           change (pickup, drop) invalidates the window's arrays */
        std::vector<double> winVis, winCdA, winWatts;
        /* #1105: the crossflow pair joins the published frame so the card's Form row
           and its flow row quote ONE substep. Note WHICH frame: "best" ranks the
           AXIAL bill, so a card's side figure is the axial-worst frame's, not the
           frame where SideCdA peaked. */
        std::vector<double> winSideRefused, winSideCdA;
        /* the published sample every card prints until the next publish */
        double pubAlpha = 0.0, pubQ = 0.0, pubMach = 0.0;
        std::vector<double> pubVis, pubCdA, pubWatts;
        std::vector<double> pubSideRefused, pubSideCdA;
    } hflow;
    /* The hull's weathervane lever: (cp - com) . nose, metres; + = cp AHEAD of the
       COM. #486 made hull drag answer to the flow AT cp: the flow sweep OPPOSES a
       rotation whatever the sign, but drag acting AT AN ANGLE of attack sends the
       nose back into the flow only with cp BEHIND the COM, and diverges it with cp
       ahead. Printed as CpL= -- the quantity #454's static margin is made of.
       #945 made the lever longer: the push lands on the parts the air can see. */
    double lastCpLever = 0.0;
    /* #1387: how long that weathervane lever IS -- the union axial bill's torque
       over its own force, per unit q (vehicle.cpp), the shape lastSideArm and
       lastBodyArm take for their families. CpL= is dot(r, nose), and an along-flow
       force turns through the part of the offset ACROSS the flow, so on a hull
       heading into the air the two are far apart. CpLArm= prints beside CpL=; it
       dashes with lastCpLArmValid when there is no line of action to quote. */
    double lastCpLArm = 0.0;
    bool lastCpLArmValid = false;
    /* #455's companion to CpL: the lever of the WHOLE airframe's form drag -- the
       hull union AND every surface's own planform bill, weighted by the CdA each
       one actually pays. CpL alone went narrow the moment the surfaces left the
       union: a tuner reading it can call a tail-stabilised airframe unstable in yaw
       when the tail is what holds it straight. 0 when the pass paid no form drag. */
    double lastFormCpLever = 0.0;
    /* #1387: the same question for the whole form-drag family -- its torque over
       its own force, per unit q. FormCp= is the CdA-weighted station; FormArm= is
       the length that station's force actually turns the airframe by, and neither
       bounds the other. A ship with no lifting or steering surfaces bills the two
       axial families as one, so CpLArm and FormArm print the same number there.
       Same dash rule as the other Arm columns (lastFormArmValid). */
    double lastFormArm = 0.0;
    bool lastFormArmValid = false;
    /* #454, the LIFT half of the same judgement (drag.h::LiftSlopeSum).
       lastLiftSlope: how much lift an angle-of-attack change buys this substep,
       CL*A in m^2/rad (x q for force) -- collapses towards zero as the surfaces
       droop past the stall, the airframe stopping to care about its angle of
       attack. lastStaticMargin: where that change lands, metres BEHIND the COM
       (+ = an overshoot makes more lift behind it and the nose is pushed back
       down by itself). No lifting slope, or cancelling surfaces: no margin to
       quote -- the drag log dashes it the way it dashes CpL. */
    double lastLiftSlope = 0.0;
    double lastStaticMargin = 0.0;
    bool lastStaticValid = false;
    /* Deployed chutes' EFFECTIVE Cd·A (m^2) last substep (0 = none): nominal
       chute_area shrunk by kChuteAccelLimit at high q. NOT in lastDragArea. */
    double lastChuteCdA = 0.0;
    /* The induced Cd·A (m^2) owed for the last substep's turning of the flow
       (#462, 0 = none): every LIFTING part's share plus, since #494, every DEFLECTED
       control surface's share -- a steered surface lifts sideways and pays for it,
       which is what makes a held trim cost something instead of buying altitude for
       free. It rides in lastAeroForce along with the rest of the drag; this is what
       lets the drag log tell blunt form drag from the price of lift. */
    double lastInducedCdA = 0.0;
    /* The PROFILE Cd·A (m^2) the lifting and steering surfaces owed last substep
       (#455): planform area x the authored cd read at the surface's own incidence.
       It is what those parts pay instead of joining the hull union above, so a wing
       is charged once for its shape (here) and once for its lift (Induced= above),
       never twice for the same planform. */
    double lastSurfCdA = 0.0;
    /* #947: the hull's CROSSFLOW NORMAL force -- what the side of a body pays when
       the axial union billed it nothing. A part's share is its mesh-box side strip
       (drag.h::sideStripCdA) discounted by the shadow the axial partition already
       credited it, times the authored drag_side as the normal coefficient, at the
       part's own mount and its own flow. lastSideCdA is the whole bill (m^2); a
       zero reads honestly three ways -- every part exposed, the flow along the
       parts' axes, or no body parts -- so SideCp only means something beside a
       nonzero SideCdA. lastSideCpLever is its centroid's arm along the nose
       (+ ahead, like CpL) -- the aft push #945's cp never had. Deliberately NOT
       folded into CpL/FormCp: perpendicular forces cannot share one CdA-weighted
       lever, a torque cannot be reconstructed from it. */
    double lastSideCdA = 0.0;
    double lastSideCpLever = 0.0;
    /* #1373: how long this family's lever IS -- its torque over its own force, both
       accumulated per unit q (vehicle.cpp). SideCp= is a STATION; Arm= is the
       length a torque was bought with -- no |Cp| <= Arm relation; they agree only
       where the offset lies across the family's force. lastSideArmValid says the
       family has a line of action to quote (bill above the 1e-9 residue floor AND
       more than half of it survives as a net force); otherwise the column DASHES
       rather than print 0.00 -- same precedent as lastStaticValid. The side force
       acts at the MOUNT, so this is the MODELLED force's length, not the real
       distributed one's (#513). Definition and figures: docs/aero.md. */
    double lastSideArm = 0.0;
    bool lastSideArmValid = false;
    /* #1097: the hull's BODY LIFT -- the perpendicular force body parts make on
       their own EXPOSED silhouette (drag.h::bodyLiftCdA; the #947 split is a
       complementary GATE -- this law acts on the visible fraction, #947 on the
       refused -- not a shared area measure). lastBodyCdA folds the sin in (signed
       sum of drag_cd x body_lift x cos(a) x sin(a) x visible), so q x BodyCdA is
       the summed force's SIZE: 0 at alpha 0 because the force IS 0 there, negative
       reads as net downforce, but opposite cos(a) can cancel it to 0.00 while
       forces still act (the cancellation the SideCp floor guards). 0 for every hull
       whose parts leave body_lift unauthored. lastBodyCpLever is the force-weighted
       arm (+ ahead); since #1106 the force acts AT each part's PROJECTED CENTROID
       and the lever weights by that same point (the projection cannot recover the
       along-flow part of the offset, #512). Still NOT in CpL/FormCp/Induced: body
       parts never join the SURFACE lift systems force-side (#730) -- but the SLOPE
       half does join CLa/SM, so "SM -" no longer means "this hull says nothing
       about trim". */
    double lastBodyCdA = 0.0;
    double lastBodyCpLever = 0.0;
    /* #1373: this family's torque over its own force -- see lastSideArm for what the
       Arm columns mean and why they bracket nothing. The floor is on the sum of
       |bill|, not the signed lastBodyCdA, because that sum can cancel; below the
       residue floor the column dashes rather than quote a lever out of dust. */
    double lastBodyArm = 0.0;
    bool lastBodyArmValid = false;

    /* #1207: m2 of air-breathing INTAKE THE FLOW ACTUALLY REACHES, summed over this
       hull's engines this pass (each part's authored jet_intake_area x how much of
       its own shadow the silhouette union let through -- Part::jetMouthFrac). The
       thrust law still bills every mouth at free-stream density; this is that same
       mouth asked where the air is, printed on the [drag] row as JetA=. Read-only:
       the bill itself waits on #1236. 0 for a hull with no air-breathing engine,
       and 0 on a pass that billed nothing. */
    double lastJetCaptureArea = 0.0;

    /* Last substep's control-surface deflections (--drag-log). */
    struct ControlDeflection {
        const PartDef *def;  // part type + control_axis
        int index;           // Nth control surface, 0-based
        double deflection;   // rad, signed hinge angle (the slewed one, #1219)
        /* deg/s: the fastest one-substep hinge movement this surface has made since
           the last [ctrl] row. Accumulated in applyAeroForce, printed and cleared by
           --drag-log (tick.cpp) -- the row is a 1 s gate and a full hardover is a
           few tens of ms, so without a max across the window the row cannot see
           the slew at all (#1219). */
        double hingeRateMax;
    };
    std::vector<ControlDeflection> lastControlDeflections;

    /* THE STICK AND THE AUTOPILOT (#575). Command() arms them once per tick and the
       laws read them per SUBSTEP -- Bullet clears the accumulated torque each
       stepSimulation. The fields live under "THE CONTROL STATE" below; these are
       the readers:
         stickAxis(0/1/2)   manual demand, roll / pitch / yaw, normalized -1..1
         slewMode()         what is turning the ship THIS tick -- the ENGAGED copy, so
                            a held override (ShipCmd(KillRot), the X key) writes there
                            and dies with clearRotCmd(). A window asking "what mode
                            does the player have on" wants slewRequestMode().
         slewRequestMode()  what the player has latched on the Autopilot window */
    float stickAxis(int n) const {
        assert(n >= 0 && n < 3 && "stick axis is roll / pitch / yaw");
        return stick[n];
    }
    SlewMode slewMode() const { return slew; }
    SlewMode slewRequestMode() const { return slewRequest; }
    /* What a law last asked SlewFree to steer at (#606), in the same basis as
       partAxis()/GetPos(). Raw: it is NOT normalized here, because a zero or NaN ask
       is a real answer about the law's state and pointingTo()'s door already fails it
       closed -- the [slew] trace then reads `mode=free no-target` instead of quietly
       steering at last tick's direction. */
    glm::dvec3 slewFreeDir() const { return slewFreeDir_; }
    /* The save loader's path, like restoreSlewRequest(): a stored aim is a legitimate
       writer and the sim may be paused when it runs, so it cannot come through
       Command(). Loading SlewFree without its vector would latch a mode that steers
       nowhere. */
    void restoreSlewFreeDir(glm::dvec3 dir) { slewFreeDir_ = dir; }
    /* The once-per-tick copy from the latched mode to the engaged one, carrying its
       own gate: a paused sim engages nothing, and a latched SlewNone engages
       nothing. Being TOTAL (it writes on every call, not only when a mode is on)
       means a caller cannot forget the clear; the rule lives inside the class that
       owns the state (#575). Returns whether a mode is driving this tick -- what
       tick.cpp's "leave the rails" test asks. The HELD override (ShipCmd(KillRot))
       still comes after this in tick.cpp, so it keeps winning. */
    bool applySlewRequest(bool simActive) {
        slew = (simActive && slewRequest != SlewNone) ? slewRequest : SlewNone;
        return slew != SlewNone;
    }
    /* May the wheels be spent at all: electrical pressure AND an enable order.
       One call because there must not be a second spelling (#425 step D): it is
       the door attitudeAuthority() builds its wheel rows behind, so every reader
       says the same thing. A capsule's built-in triad is a wheel too
       (Part::isWheel() is `torque > 0`), so wheels_enabled switches that off as
       well as any bought part (#600). */
    bool wheelsPowered() const { return ecPowersWheels() && wheels_enabled; }
    /* The ELECTRICAL half of that door on its own (#649). The row builder asks the
       two halves separately: the hardware model the Systems window quotes asks ONLY
       this -- a dead battery is not something a switch gives up. Named rather than
       written as `powered_` at the call site so the power half keeps one spelling. */
    bool ecPowersWheels() const { return powered_; }
    /* What the sim balanced on its last powerTick, in W (#659). Read this rather
       than subtracting gen/const/active in a window: the readout cannot then drift
       from the bill, and an unreported new term reddens ui/601 instead of making
       the pilot's number wrong in silence. */
    double netPowerW() const { return net_power_w_; }
    /* The shaft watts the last applyPropellers settled on (#1605): the same BILL-not-rating
       split as wheelDrawWatts(), and the reason the part card and --power-log cannot disagree. */
    double propDrawWatts() const { return prop_draw_w_; }
    /* What the hull's own budget had left BEFORE the disc's bill, as of the last powerTick
       (#1605): applyPropellers meters a disc against this, not against netPowerW(), which
       already has the disc's own watts out of it. */
    double propAffordWatts() const { return prop_afford_w_; }
    /* Is anyone ASKING for attitude authority this tick? NOT what it costs: since
       #648 the wheels' EC bill is what the mixer DELIVERED, so this says a command
       is live, not that it costs anything. powerTick() gates its bill on exactly
       this. `mixerRuns()` is in it because a railed hull has no mixer pass at all
       (#647) yet can carry a live slew -- updateProximity parks a distant hull
       without releasing its control state. One spelling so the bill and the gate
       cannot drift. */
    bool actuatorsEngaged() const {
        return wheelsPowered() && mixerRuns() && rotCommanded();
    }
    /* Is there a control pass this step? Exactly "not coasting on rails" -- the
       rails path applies no forces. Its own name because the EC bill has to ask
       it too, and a `!onRails` written inline there is how a railed hull ends up
       charged for drums that never turned. */
    bool mixerRuns() const { return !onRails; }
    /* Is a rotation command live this tick: the stick or a latched mode. One
       spelling because the bill and the gate both have to ask it, and a second
       spelling is how they drift. */
    bool rotCommanded() const {
        return stick[0] != 0.0f || stick[1] != 0.0f
            || stick[2] != 0.0f || slew != SlewNone;
    }
    /* W the actuators are billing right now: what the wheel housings DELIVERED,
       zero when not engaged. Not their rating (#648) -- a drum asked for a fraction
       of its torque pays that fraction, so the EC cost tracks the turning, not the
       keypress. Per HOUSING still: a triad (#593) pays its one `power_draw` when
       its busiest drum is at full demand, not three times it. powerTick() pays this
       and the Systems window shows this same figure, so the row cannot disagree
       with the bill (#575). */
    double wheelDrawWatts() const;
    /* What the wheels COST this hull: the same rating sum behind the enable mask
       only, whether or not anyone is steering (#642), and whether or not anyone can
       PAY for that much at once. powerTick's gate asks THIS and never
       wheelDrawWatts(), because that figure is the gate's own verdict: a shut gate
       bills 0, so a gate reading the billed sum re-arms the substep after cutting
       the wheels. The live command stays out of the GATE for the same kind of
       reason: the gate answers "could this hull ever work these drums", the bill
       answers "what did this substep cost". */
    double wheelDemandWatts() const;
    /* The TVC aim handed to the mixer: one shared lateral deflection vector
       (world axes, rad) armed by gimbal.h tvcSplit and consumed by applyThrustForce.
       applyRotationForce clears it at the top of the substep and actuateAttitude
       ASSIGNS it exactly once -- tvcCalls_ counts the calls and asserts the bound.
       The stick and any latched law reach the allocator as ONE summed demand (#420),
       so there is one split per substep. The mixer's per-engine clamp against
       gimbal_max keeps the deflection inside the hardware. Cleared when nothing
       commands it, so a released autopilot and a released stick both recentre. */
    glm::dvec3 tvcLat_{};
    int tvcCalls_ = 0;
    /* #426: the deflection the ONE actuatorSolve asked each control surface for, in
       radians of COMMAND (the authored sign convention: +this means the travel
       controlDeflection would take for a +command, whichever way the plate is
       bolted). actuateAttitude fills it from the solve's per-row setpoints;
       applyAeroForce is the only consumer and turns each entry into travel for THIS
       substep -- which is why the tick runs control before aero. Same
       clear-and-assign discipline as tvcLat_. A surface with no entry is commanded
       to nothing: no q, no rows, no travel -- what a hull at rest or in vacuum gets. */
    std::vector<std::pair<const Part *, double>> surfaceLat_;
    /* WHAT THE STEERING ACTUALLY SPENT THIS SUBSTEP (#599). Every attitude number
       the player could read is a RATING ("is this drum enough?"); this record answers
       "what is turning the hull right now". N m in world axes, so the channels sum
       and each projects onto a ship axis:
         asked:    what the stick and the latched laws summed before the split. Not
                   what a law WOULD like: demands are sized off the RATE error
                   (I*dw/h), so they are warp- and substep-scaled, not hardware wishes.
         wheels:   the N m ApplyTorque got.
         tvc:      the torque the gimballed engines' thrust produced about the COM,
                   measured off the same force applyThrustForce bills -- it follows
                   the throttle, the gimbal RATE and a mount's own tilt.
         surfaces: the torque applyAeroForce's commanded plates returned, from THE
                   AIR: 0 in vacuum, drooped past stall, swept by the hull's own turn
                   (#426's budget-not-delivery caveat), and including whatever trim
                   is holding.
       asked minus the sum is the torque the HARDWARE refused -- and NOT a guaranteed
       positive: a gimbal KEEPS its aim between substeps, so a hull that has come
       round is still being turned by the nozzle the last substep left deflected.
       A pass that did not run leaves ITS channel at zero -- the honest answer.
       Cleared by applyRotationForce with tvcLat_ and surfaceLat_ and by goOnRails;
       a PAUSED sim runs no clear, so the Vessel window keeps the last simulated
       substep -- the edge tick.cpp documents. */
    struct AttitudeDelivery {
        glm::dvec3 asked = glm::dvec3(0.0);
        glm::dvec3 wheels = glm::dvec3(0.0);
        glm::dvec3 tvc = glm::dvec3(0.0);
        glm::dvec3 surfaces = glm::dvec3(0.0);
        /* The RCS ring's share, since #595. Billed in applyRcsForce off the ATTITUDE
           fraction of each bell's firing -- the translation fraction a key asked for is
           lastRcsAch's business, not this record's. */
        glm::dvec3 rcs = glm::dvec3(0.0);
    };
    /* The last actuated substep's record. Read it, do not write it: actuateAttitude,
       applyThrustForce, applyAeroForce and (since #595) applyRcsForce own the numbers,
       applyRotationForce the clear. */
    const AttitudeDelivery &attitudeDelivery() const { return attDel_; }

private:
    AttitudeDelivery attDel_;
    /* W the wheel housings are billing for the LAST ACTUATED SUBSTEP (#648): each
       housing's package `power_draw` times how hard its busiest drum was asked to work.
       actuateAttitude fills it from the same solve that produced the setpoints;
       applyRotationForce clears it with tvcLat_, surfaceLat_ and attDel_, so a substep
       nobody asked for pays for nothing. powerTick reads it one substep LATE -- the tick
       bills power before control forces so the EC gate is current (#647), so the Wh paid
       this substep are what the previous one delivered. At kMaxSubStep that lag is 0.1 s
       of sim, and it is the same "last actuated substep" reading the #599 record uses. */
    double wheelSpendWatts_ = 0.0;
    /* The solve's work buffers (#645) -- the same bargain rcsScratch makes below. An
       actuated substep used to pay ten fresh vectors for a handful of rows: 91,830
       allocations in a 42,000-tick Kerbin ascent (10.0 x 9,183 actuateAttitude calls).
       actuatorSolveInto resizes these instead, so only the capacity grows. attRows_ is
       the wheels-then-surfaces concatenation the ONE solve walks: #426 needs one index
       space over both, and the wheel rows stay first so the setpoint offsets in
       actuateAttitude stay stable. Both belong to actuateAttitude alone, and its two
       solves -- drums and fins, then #595's bell mop-up -- take the Scratch in turn, so
       nothing may carry a drum or fin setpoint past the mop-up. */
    actuators::Scratch attScratch_;
    std::vector<ActuatorRow> attRows_;

public:
    /* WHAT CAN TURN THIS SHIP RIGHT NOW (#425). One answer to "how hard, and about
       which axis" for every consumer: the slew law, the kill-rot law, the [slew]
       trace, the RCS and aero rows. Build one by asking attitudeAuthority(); the
       fields are a snapshot of the hull, not something to author.
         wheels:      one ActuatorRow per powered DRUM (#576): a drum levers torque
           ALONG ITS AXIS, so N drums on one line buy N x along that line only.
           PartDef::wheel_axes says how many lines a housing covers (#593). No
           momentum store, nothing saturates (#579). Empty with no wheel or no EC
           power (#418).
         tvcTorque:   N m, but a DISK in the plane perpendicular to the mixer's
           stack axis, not a ball: see attitudeTorqueAbout. Read off the ARMED
           thrust, a per-TICK transient, so ask once per substep.
         tvcTorqueAvailable: the same disk with the ignited stage at full throttle
           (#608) -- the rating a PLAN sizes a turn with. A law sizing on the
           spendable number finds its steering shrinking under its own throttle law,
           and flat zero before a burn's first ApplyThrust. Both live in this one
           snapshot so the pair cannot be derived twice (#400's rule).
         heffMag:     N m per rad of the SHARED lateral deflection, Sum(T_i*|h_i|) --
           what turns a torque to gimbal angles (gimbal.h tvcSplit).
         stackAxis:   that disk's normal -- the root part's +Z, the frame
           applyThrustForce and tvcSplit steer in. Since #571 the laws ask the same
           part for their facing (attitudeRef()), so budget, mixer and stick are one
           frame. */
    struct AttitudeAuthority {
        /* #576: a wheel is a rating AND the lines it levers. One row per powered
           DRUM: a single-drum housing (PartDef::wheel_axes == 1) is one row along
           the part's own +Z, so mounted on the stack it rolls this hull and cannot
           pitch or yaw it; a triad (== 3, #593) is three rows, one per axis of the
           part's frame. Momentum saturation is NOT part of this model (#579).
           The rows are empty when no wheel is fitted or there is no EC power
           (#418), and the Game Debug window prints this same gated answer per axis
           (#572: one answer, not the one the largest wheel happens to give). */
        /* The row sets are small-buffer vectors (#668), not std::vector, because this
           struct is a VALUE: attitudeAuthorityRows() rebuilds it every actuation
           substep and again once per frame per open window, and a heap buffer owned
           by a value dies with every one of those calls. kInlineRows is the room a
           shipped hull fits in, so the common rebuild allocates nothing; past it the
           set moves to the heap and keeps growing, so a hull with 30 fins gets the
           same physics for one malloc per rebuild rather than a truncated row set.
           It is not roomy: the shipped fleet's largest wheel set is EXACTLY 12 rows
           and its largest surface set is 5, so one more drum block puts `wheels` on
           the heap. */
        static constexpr size_t kInlineRows = 12;
        /* RCS needs its own size because it counts a different population: one row
           per NOZZLE, and the shipped fleet's biggest ring (four rcs_box pods, 5
           face bells each) is 20 rows -- 24 covers that with a pod of margin.
           Larger is not free: the buffer lives INSIDE the struct, so every hull in
           the game pays sizeof() whether or not it carries a ring. Overflow is not a
           cap (InlineVec grows onto the heap, #668): one malloc per rebuild, and
           tests/ pins both row counts and both capacities. */
        static constexpr size_t kInlineRcsRows = 24;
        InlineVec<ActuatorRow, kInlineRows> wheels;
        /* The housing each wheel row came from, in `wheels` order: actuatorSolve's
           setpoints come back indexed by row, and #648 bills a HOUSING -- power_draw
           is one package figure for a housing's drums (#593) -- so paying the
           delivered setpoint needs to know which rows share one figure. Two wheel
           blocks bill separately; #579's momentum store wants this link per drum too. */
        InlineVec<const Part *, kInlineRows> wheelParts;
        /* How many HOUSINGS those rows came from, counted where they are counted as
           rows. actuateAttitude groups `wheels` into runs of one owner and asserts
           this equals the run count, so the grouping is checked, not trusted (#648). */
        int wheelHousings = 0;
        /* Sum of the row ratings, deliberately NOT called a capacity: for a triad
           housing it is 3x what any one of its lines can carry, so it answers
           "how much wheel does this hull own", not "how much about some axis".
           The tests pin how the rows were built (#576, #593); since #420 nothing
           in the game spends it, and it must NOT become a budget again -- a scalar
           cap preserves the demand's direction, so one saturated line would spend
           the idle ones. The axis-specific number is actuatorTorqueAbout(wheels,
           axis); the allocator's bound is actuatorSolve's, per line. */
        double wheelRatingSum() const {
            double t = 0.0;
            for(const ActuatorRow &w : wheels) { t += w.limit; }
            return t;
        }
        /* #426: the control surfaces as actuator rows -- torque per radian of the
           COMMAND along the row, travel stop as the limit (a row's axis is SCALED by
           what a unit of its demand buys, so a fin's setpoint comes out in RADIANS).
           Built from build facts (mount normal, not the live liftDir -- #495's rule
           -- offset from the COM, control_area, cl_control, max_deflection) times the
           COM's dynamic pressure, so a hull in vacuum or at rest has no aero rows.
           SPENT since slice 2: actuateAttitude solves these in the SAME actuatorSolve
           call as the wheels, and the answer reaches the part through surfaceLat_
           and thence applyAeroForce. Two things follow that neither the row nor the
           solver says on its own:
           - PartDef::control_axis is a COMMAND label (which key asks, which axis
             decides the rig sign), not a wall on what it may be spent for: a plate
             at 45 deg clock levers pitch and yaw at once. A plate whose push decides
             nothing ABOUT ITS OWN AUTHORED AXIS is dead in the rig and the budget
             alike (#495).
           - a surface's share of the solved vector is NOT applied as torque here:
             it arrives next door as an aero FORCE; applying both bills the air twice.
           One row per surface, in `surfaceParts` order, so the setpoints -- which
           come back indexed by row -- can name the part they came from. */
        InlineVec<ActuatorRow, kInlineRows> surfaces;
        InlineVec<const Part *, kInlineRows> surfaceParts;
        /* Whether the hull CARRIES a steerable surface at all, whatever the sky, the
           airspeed or the aero master switch are doing (#649): "no plates fitted" is
           a build fact, "no air" a flight fact, and an empty row set cannot tell a
           player which. The row builder records the fitting while it walks the parts. */
        bool hasSurfaces = false;
        /* #595: the RCS ring as actuator rows -- the fourth actuator, and the only
           one that works everywhere: vacuum, no wheels, no burn. ONE ROW PER NOZZLE,
           at the same index as the enumeration buffers (rcsNoz, rcsNozPart,
           rcsNozLocal): the setpoint that comes back has to find its bell again. A
           nozzle whose arm x dir is degenerate keeps its slot with a zero axis --
           the solver skips it and the index stays honest -- which is why there is no
           parallel `rcsParts`. The rows are ONE-WAY (actuators.h): a bell winds a
           turn up and cannot brake one the other way.
           THE PRIORITY, which a merged solve would get wrong (#595 fix idea 2): the
           player's translation keys own the bells FIRST (rcsPlan() runs before the
           attitude walk), so a row's `limit` is the fraction the translation solve
           LEFT, not the ring's full rating -- pointing the hull can never cost a
           translation the player asked for. In hardware mode the limit is the whole
           rating: that row asks what the ring is WORTH. A nozzle is credited only
           when the hull could actually fire it, and it is asked LAST, after wheels
           and plates have had their share (actuateAttitude). */
        InlineVec<ActuatorRow, kInlineRcsRows> rcs;
        /* Whether the hull CARRIES an RCS pod at all, whatever the tank or the switch
           say (#649's lesson, one level up from hasSurfaces): "no ring fitted" and
           "the ring is empty" are different sentences, and an empty row set answers
           neither. */
        bool hasRcs = false;
        /* Whether the hull CARRIES a gimballed engine at all, whatever the switch and
           the stage say (#768, the same fitting hasSurfaces/hasRcs record): "no
           gimballed nozzles on this hull" and "no thrust to vector with" are different
           sentences to a player, and a zero tvcTorque answers neither. */
        bool hasGimbals = false;
        /* N m the ARMED gimballed engines can lever this substep. */
        double tvcTorque = 0.0;
        /* N m the IGNITED gimballed stage could lever at FULL throttle (#608): the
           same levers and the same sin(gimbal_max), rated thrust (partThrustCeiling,
           so a jet is air-gated) instead of what the last ApplyThrust armed. A RATING
           in the available* family: it does not consult the tanks (#607) and does not
           follow the lever. It is a SUM over the ignited engines, so it inherits
           #639's open question: a stage with one fed and one unfed engine is rated
           as if both could hold the lever open. heffMag has no twin: a plan can ask
           what a turn is WORTH at full throttle but not what it COSTS in degrees of
           deflection -- the cone-availability question #419 owns. */
        double tvcTorqueAvailable = 0.0;
        double heffMag = 0.0;
        glm::dvec3 stackAxis = glm::dvec3(0.0);
    };
    AttitudeAuthority attitudeAuthority();
    /* The same rows asked of the HARDWARE rather than of what is currently allowed
       (#649): the player's enable switches are ignored, everything else -- EC power,
       air, the aero master switch -- still applies. A switch row has to say what
       flipping it gives up, and attitudeAuthority()'s own answer is already zero
       once the door is shut, so it cannot quote itself. One row builder behind
       both (attitudeAuthorityRows); callers want one of these two wrappers. */
    AttitudeAuthority attitudeAuthorityHardware();
    /* One row builder behind both wrappers above, and private on purpose: the boolean
       is a mode, and a caller that picks it by eye is how the two answers start meaning
       the same thing in one place and something else in another (#575). */
private:
    AttitudeAuthority attitudeAuthorityRows(bool switchesApply);
public:
    /* N m of that authority the actuators can bring to bear ABOUT `axis` (any
       length; the direction is what counts). Each wheel contributes its rating
       times cos of the angle between its own drum axis and `axis` (#576); each
       control surface its row's cosine (#426 -- in cruise a fin out-bills a pod's
       drum, so this is what gives a wheel-less hull any attitude authority); TVC
       contributes tvcTorque * sin(angle to the stack axis), because a lateral
       nozzle deflection levers only torque perpendicular to the stack. So the pair
       is NOT a single number: about the stack axis (roll) the mixer delivers wheels
       only -- today. gimbal.h tvcSplit routes torque the same way, so this is the
       same physics stated once, on the side that decides how fast the law may aim. */
    double attitudeTorqueAbout(const AttitudeAuthority &auth,
                               const glm::dvec3 &axis) const;
    /* The same sum with tvcTorqueAvailable in place of tvcTorque (#608): N m this
       hull could bring about `axis` with the IGNITED stage at full throttle. The
       rating a plan sizes a turn with, beside the availableAccel() it sizes a burn
       with. NOT spendable -- actuateAttitude answers to tvcTorque, because a nozzle
       that is not pushing levers nothing. */
    double availableTurnTorque(const AttitudeAuthority &auth,
                               const glm::dvec3 &axis) const;
    /* WHAT AIMING AT `dir` MEANS FOR THIS HULL (#400) -- one answer, so the laws,
       the --slew-log trace and guidance cannot each derive their own and drift.
       It is a MEASUREMENT, not a law: the braking curve (w_des = sqrt(2*alpha*E),
       capped by the substep) stays with whoever aims, because the cap belongs to
       the caller's h. `valid` is false when there is nothing to aim at -- no frame,
       or a zero-length target, the NaN door. An aligned hull is valid with angle 0:
       "already there" and "no target" are different answers. FRAME: `dir`, `facing`
       and `axis` are all in the hull's Bullet-world basis -- not an inertial one.
       Prograde and the orbit normal belong to the CONIC, so slewTargetDir() reads
       them from the non-rotating frame and rotates them back: inside a rotating
       surface frame GetVel() is ground-relative, which for a slow ship points
       nowhere near its orbit's prograde. A reader outside the funnel owes itself
       the same conversion. */
    struct Pointing {
        bool valid = false;
        glm::dvec3 facing = glm::dvec3(0.0);    // the nose of attitudeRef() [unit]
        /* + turns facing toward dir [unit]. At E == pi the cross product vanishes and
           the axis becomes a CONVENTION -- the hull's own right, or its up if nothing
           levers the right -- so a reader must not compare or blend axes across
           ticks near antipodes (#609). */
        glm::dvec3 axis = glm::dvec3(0.0);
        double angle = 0.0;                     // E [rad]; 0 == aligned
        double Ieff = 0.0;                      // kg m^2 about axis
        /* rad/s^2 the actuators can hold about `axis` THIS TICK: the TVC term rides
           the thrust the last ApplyThrust armed, so it is 0 on a coasting TVC-only
           hull and shrinks with the lever (#608). The laws brake against exactly
           that. Ask availableTurnTorque for the hull's turn authority rather than
           this tick's. */
        double alphaMax = 0.0;
    };
    /* The authority comes in as a parameter because the laws already hold this
       substep's copy -- building a second one per substep is #594's churn. The
       one-argument form is for readers outside the funnel (guidance, the log). */
    Pointing pointingTo(glm::dvec3 dir, const AttitudeAuthority &auth);
    Pointing pointingTo(glm::dvec3 dir);
    /* Send one commanded attitude torque to the actuators: roll about the stack
       axis is wheels-only, transverse goes to TVC first up to tvcTorque, the
       remainder to the wheels AND the control surfaces (gimbal.h tvcSplit). Both
       go through ONE actuators.h::actuatorSolve call (#426), so what reaches the
       hull is what the actuators' own axes can carry: a demand about an axis
       nothing covers is dropped there (#576). The surface rows' share is
       deliberately NOT applied as torque -- their setpoints go to the air
       (surfaceLat_); applying the abstract torque too would charge the hull twice
       for one fin. Stashes the TVC half in tvcLat_ for applyThrustForce this same
       substep, and owns the #599 spend record and the wheels' EC bill (#648) --
       powerTick pays that figure, so this moves the battery even though it looks
       like a pure actuator call. Both reasons it stays ONE call per substep.
       applyRotationForce answers ONE summed demand and calls this once (#420). */
    void actuateAttitude(glm::dvec3 torque, const AttitudeAuthority &auth);
    glm::dvec3 lastThrustForce{};  // debug: total thrust force applied last substep
    /* The gravity force the same substep applied (applyGravity's answer, kept so the
       loss split in losses.h can read one substep's three forces from one place).
       NOT the fictitious terms applyGravity also pushes: those are the frame's, not
       the body's pull, and gravity loss means the body's pull. */
    glm::dvec3 lastGravityForce{};
    /* Restoring the latched Autopilot mode when a save loads. Input never calls this:
       keys and window clicks go through Command(ShipCmd(Sas, mode)), where the
       toggle/replace rule lives (#424). Public because the save loader is not a
       Vehicle -- one door that names its caller. The range check is its own: a save
       is user data, and an out-of-range value would wake the ship off the rails with
       slewTargetDir() having no target -- a ship that runs at 1x and refuses to
       turn, forever. */
    void restoreSlewRequest(SlewMode m);

    void setRoot(Part *part);

    /* Hang `part` off `parentIdx` with its authored pose in frame S. Low-level:
       the pose is already solved -- see attachMode(). */
    void attach(Part *part, size_t parentIdx,
                const glm::dvec3 &localPos, const glm::dmat3 &localRot);

    /* Solve `part`'s ship-local pose off `parentIdx` with attachPose() (stack
       modes; surfaces use attachSurface()). */
    void attachMode(Part *part, size_t parentIdx, AttachMode mode,
                    double angleDeg = 0.0, double offset = 0.0);

    /* attachMode() against the most recently added part. */
    void attachDown(Part *part);

    /* Surface-attach `part` at a contact `point` and outward `normal`, in the
       parent's local frame. */
    void attachSurface(Part *part, size_t parentIdx,
                       const glm::dvec3 &point, const glm::dvec3 &normal,
                       double rollDeg = 0.0, double offset = 0.0);

    void init();

    /* init() minus the tank re-seed, for a ship whose part list is final
       (extractSubtreeAsShip() calls it directly). */
    void finalize();

    /* Enter the physics world. Separate from init() so a headless caller can
       build without one. */
    void enterWorld();

    /* True of the EVA kerbal (src/eva.h). A kerbal that is SEATED is not a
       Vehicle at all, so every Vehicle here is free: there is no aboard state to
       ask about (part.h: the seat lives on the capsule). */
    virtual bool isEva() const;

    /* The one name a player or a log should show. A ship stores it in `name`;
       a walking kerbal derives it from the suit's roster profile (eva.h). Returns
       a reference: the transfer planner keeps a pointer into this string. */
    virtual const std::string &displayName() const { return name; }

    /* Assign Part::fuelGroup: a connected component of the part tree across the
       fuel-CONDUCTING parts; PartDef::fuel_barrier parts are WALLS and keep -1.
       Recompute after a stage split. */
    void buildFuelGroups();

    /* The engine's fuel groups in LAYERS by hop distance, furthest first (src/fuelgraph.h).
       A layer drains TOGETHER (pro-rata). Cached; do not mutate the reference. An
       engine walled off by a fuel barrier (fuelGroup -1) gets an empty FuelLayers: no
       layers, no walk, and every layer loop below runs zero times. */
    const FuelLayers &fuelDrainLayers(Part *engine) const;

    /* What a draw DID, as opposed to what it was asked for (#531). `drawn` is the kg
       that actually left resources.current; a refused draw moved nothing, so it drew 0.
       Bill `drawn`, never the request: a pro-rata layer can give up a hair less than it
       was asked -- a couple of ULP of the request, 2.00 ULP on the fixture pinned in
       tests/test_fuel.cpp -- and #526 was exactly this habit, charge the plan and move
       the tanks separately, at a scale where it produced delta-v of 1.8e6 and then
       -nan. Every src/ caller spells `.ok`; the bool cast is so `if(!consumeResourceMass
       (...))` keeps reading as a question at the test sites that predate the struct. */
    struct FuelDraw {
        bool   ok;      // false: the layers cannot cover the request; nothing moved
        double drawn;   // kg that left resources.current
        explicit operator bool() const { return ok; }
    };

    /* Draw `amt` kg of `type`, LAYER by LAYER and pro-rata -- first-tank-first
       would torque the ship. Refused (ok = false, nothing moved) if the total cannot cover
       amt, so a caller that sized a draw from availableResourceMass must clamp it:
       recomputing it as desired * (avail / desired) can land an ULP above avail
       (#382). Double like the store it draws from. */
    FuelDraw consumeResourceMass(enum ResourceType type, double amt /* kg */, Part *engine);

    /* Total kg of `type` available to `engine`, so a burn can be sized before
       draining. */
    double availableResourceMass(enum ResourceType type, Part *engine) const;

    /* The same sums for SEVERAL resources in one walk (#934): each
       availableResourceMass call re-sweeps the whole part list for one resource, and
       a rocket asks for two -- a caller that wants the whole propellant set asks once.
       `want` and `out` are ResourceType::Num long; `out` is zeroed here and only the
       wanted slots are written. Per-tank order matches availableResourceMass', so a
       sum here is bit-for-bit the sum that function would build. */
    void layerFuelTotals(Part *engine, const bool *want, double *out) const;

    /* How much of ONE TICK's draw the pools can cover -- the share both ApplyThrust
       branches size their burn with (#638). 0 means no burn this tick; 1 means the
       pools cover it, and in between is the last sliver: an engine throttles its own
       final tick instead of being refused outright. NaN fails CLOSED -- an
       availability that is not a number is not a burn. */
    static double burnShare(double available, double desired);

    /* includeJets counts jet fuel too. */
    void enginePropellantMask(bool *burn, bool includeJets) const;

    double fuelMassMasked(const bool *burn) const;

    /* The figures a player plans a burn with, in double: the fuel is stored in
       double (#379) and narrowing on the way to the readout throws that precision
       away (#382). ONE ideal burn of everything the tanks hold, at the ve of the
       FIRST rocket in part order: cheap, and wrong in two ways on a mixed-Isp ship
       (#41, #948) -- it prices chemical propellant at the nuclear engine's Isp and
       counts fuel in tanks about to be jettisoned as propellant. The Vessel Info
       readout uses stagedRows() instead; this stays the coarse figure the recorder
       and the ascent heuristic budget with. */
    double getDeltaV();

    /* #948: the staged plan for the ship AS IT IS -- the same burn model the VAB's
       Staging window runs (staging.h), seeded from the fuel actually in the tanks
       and the mass the parts actually carry. Rows are the stage labels still aboard,
       in the order the stage counter will fly them, so their sum is what a pilot
       has LEFT. Not a law that a press lowers it: a press deletes one priced row
       AND re-prices the rows under it, so the sum can jump UP when the re-priced
       fuel outweighs the deleted row (#952). CACHED: re-running the burn simulation
       per frame is what the VAB's cache note bills at hundreds of us; recomputed
       only when the tree or the ship's totals move (see the definition -- the figure
       there lags a burn by up to ve x 0.2%). Never call it per tick from a new site
       without reading that gate. */
    const std::vector<StageRow> &stagedRows();

    /* How many times that plan has actually been walked (#966). The gate in
       stagedRows() is the difference between ~755 walks a flight and one per frame
       (~42,000), and a widened gate is invisible in the numbers -- it just costs. The
       count makes it testable instead of heaptrack-only, like ApplyThrust_TESTONLY. */
    uint64_t stagedRebuildCount() const { return stagedRebuilds_; }

    /* Sum of stagedRows(): the ship's remaining delta-v, staged. */
    double stagedDeltaV() {
        double dv = 0.0;
        for(const StageRow &r : stagedRows()) { dv += r.deltaV; }
        return dv;
    }

    /* TODO should be cached per frame */
    double getMass();

    /* Felt acceleration [m/s^2]: |thrust + aero| / mass, no gravity. */
    double feltAccel();

    /* Test-only: not for game code. */
    void ApplyThrust_TESTONLY(double step) { ApplyThrust(step); }

    /* --- the star over this hull (#1050) ---------------------------------
       ONE sample per hull per sim tick, shared by every consumer that asks where the
       light is: the renderer's sun term, the solar panels, and later anything that
       wants flux (heating, glare). The renderer used to run its own shadow march per
       drawn frame; reading sunlit() instead means the picture and the battery cannot
       disagree about a hull behind its body.

       The march is now per TICK rather than per drawn frame, which under warp is MORE
       often, not less (one frame owes --time-accel ticks). That is the price of the
       shared record; what keeps it cheap is inside ComputeTerrainShadow, not here.

       Call it BEFORE powerTick(): a railed hull is billed once per warp hop inside
       railsTick(), and that bill already documents its verdict as the charge at the
       hop's START. So the record is at most one tick (one hop, on rails) stale, which
       is the same bound the rest of the power terms carry. */
    void syncInsolation(TerrainBody *star);

    /* 1 = the hull's COM is not in its SoI body's shadow of the star. A hull with no
       star in the world reads LIT: what it collects is zero anyway, because flux
       comes from the same sample (solar.h), and "no star" must not reach the laws as
       a claimed darkness (#724's invalid-sky-is-not-midnight rule). */
    bool sunlit() const { return sunlit_; }

    /* [W] What this hull's solar panels delivered at that same sample. */
    double solarGenW() const { return solar_gen_w_; }

    /* [m^2] The panels this hull CARRIES, whatever the sky is doing (#1050). */
    double solarApertureM2() const;
    /* --- electrical (KSP-style EC) ---------------------------------------
       A shared pool across the batteries. powerTick runs per substep, BEFORE
       applyControlForces: gates the wheels, balances RTG generation against the
       life-support and wheel draws. Units: W and Wh. EC has no mass.
       The order is deliberate: the gate's verdict is what applyControlForces spends
       this substep, so it has to be current -- and the price is that the wheels'
       term is the PREVIOUS substep's delivery (#648), at most kMaxSubStep stale.
       Called once per substep for a hull under physics, and once per warp hop from
       railsTick for one coasting on its conic (#647). Nothing here needs to know
       which: the wheels' term is 0 on rails because `actuatorsEngaged()` knows the
       mixer is not running, while the GATE still weighs the drums' cost -- that is
       a property of the hull, not of the step. */
    void powerTick(double h);

    /* Drain / charge up to `wh` of EC, pro-rata across the batteries. */
    void drainEC(double wh);

    void chargeEC(double wh);

    void getPower(double *gen, double *constDraw, double *charge, double *capacity);

    /* Did this hull's EC pool just cross from charge to empty? Read-and-clear, so the
       tick layer toasts once per dry event rather than once per substep (#652). The
       CROSSING matters more than the state: a hull already dry since a warp hop needs
       no reminder every frame, while the hop that empties the pool can land mid-
       transfer, seconds before the player finds the drums shut. powerTick() sets it
       -- the only place that knows the balance -- and says nothing itself, because
       Vehicle has no Game handle and a toast is the UI's word for a warning. */
    bool takeEcDryNotice() {
        const bool n = ec_dry_notice_;
        ec_dry_notice_ = false;
        return n;
    }

    /* Does this hull have an electrical SYSTEM, as opposed to an EC bar that happens to
       read zero? One spelling because three places ask it: powerTick() leaves the wheels
       ungated when the answer is no (#418), the Systems window says "nothing to pay,
       nothing to cut" rather than printing a column of zeroes that reads like a fault
       (#649), and the VAB prices an assembly before launch (#644). The caller hands over
       the figures it has ALREADY summed -- getPower() for a live hull, buildPower() for a
       build on the pad -- so the rule has one home without adding a part walk.
       It is a HARDWARE question, so it never reads a delivered watt: the fourth term is a
       panel's APERTURE, not solarGenW(), whose watts go to zero every night and every time
       the hull turns (#1050). A hull of panels and no store would otherwise flip in and out
       of "no EC system" as it tumbles -- #649's exact complaint. */
    static bool ecSystemPresent(double gen, double constDraw, double capacity,
                                double solarApertureM2) {
        return capacity > 0.0 || gen > 0.0 || constDraw > 0.0 || solarApertureM2 > 0.0;
    }

    /* --power-log. */
    void power_log(double time);

    /* --prop-log: one row per disc on the flown hull (#1619) -- what the shaft got and
       what the painter last turned. Same BILL-not-rating split as --power-log. */
    void prop_log(double time);

    /* --steering-log: the attitude bill as numbers, not as a window. The flight
       windows print these same figures for the player; this is the channel for a
       test or a bug report, so a case does not have to read a UI row to know what
       the hull may spend (2026_11_05 e2e policy). R/P/Y about the attitude basis,
       and every column comes from the same answers the windows ask:
       attitudeAuthority() (live: power, switches, air), attitudeAuthorityHardware()
       (enable switches ignored -- what a switch gives up) and attitudeDelivery()
       (what the last actuated substep asked and actually spent). */
    void steering_log(double time);

    /* Staging. `activeStage_` is a monotonic COUNTER (the stage about to fire):
       it starts at the HIGHEST stage and steps down one per press. An engine
       lights once the counter reaches its stage (stage >= activeStage_) and stays
       lit; a decoupler triggers at its stage. */
    int activeStage_ = 1;
    int totalStages_ = 1;
    int minStage_ = 1;
    /* Which of the two press targets this stage burns against, decided the once per
       stage that stageIsDue() explains -- the live form of computeStaging's
       `drainAll`, which staging.cpp strikes at the START of a row's burn. Re-reading
       it per tick is what kept mars_explorer_mk1's dry boosters aboard (#928
       follow-up): an asparagus drop set that has just emptied looks exactly like one
       that never held fuel. Re-stamped when the counter moves or when THIS STAGE'S
       DROP SET changes size -- never on the whole-hull part count, which would
       re-derive the target from a drop set that has already run dry. */
    struct StageStamp {
        int stage = -1;
        size_t nDropParts = 0;
        bool drainAll = false;
    } stageStamp_;

    /* #948: the cache behind stagedRows(). Held as a BuildShip because that is what
       computeStaging reads; the parallel pointer arrays let a redraw answer "does this
       snapshot still describe this ship?" without hashing. stagedFuel_/stagedMass_/
       stagedG_/stagedExhaust_ are the figures the cached rows were computed on: the
       totals move every tick while a burn runs, and re-running the burn simulation
       per frame is what the VAB's cache note bills at hundreds of us. stagedSeed_
       lives here so the per-frame refill costs no allocation. */
    BuildShip stagedSnap_;
    StagingSeed stagedSeed_;
    std::vector<Part *> stagedOrder_;        // parts in snapshot order
    std::vector<Part *> stagedParent_;       // per snapshot part, as seen then
    std::vector<std::pair<Part *, Part *> > stagedLinks_;
    std::vector<StageRow> stagedRows_;
    double stagedFuel_ = -1.0, stagedMass_ = -1.0;
    double stagedG_ = -1.0, stagedExhaust_ = -1.0;
    /* Walks performed, not asks answered (#966). One counter on the cache itself, so
       the pin reads the same `moved` branch that decides the cost. */
    uint64_t stagedRebuilds_ = 0;

    /* droppedPartsAtStage()'s bookkeeping arrays (#1131). The walk stopped being a
       press-time ask when #928 made stageIsDue() run it every logic tick an ascent law
       is armed, so these persist and only grow: ~41 bytes per part, retained after the
       last walk. The heaptrack numbers that justified it are in docs/perf.md. */
    std::vector<std::pair<Part *, Part *>> dropKids_;
    std::vector<Part *> dropByAddr_, dropStack_;
    std::vector<char> dropFlags_;
    /* The result too, so the per-tick caller does not allocate for it (#1684): handed
       back by reference, good until the next droppedPartsAtStage on this ship. */
    std::vector<Part *> dropOut_;
    /* stageIsDue()'s "which groups can the lit engines drink" list, same reason:
       rebuilt per tick, and its sortedness is rebuilt too, so clear() is enough. */
    std::vector<int> dueReach_;

    int activeStage();
    /* Step to the previous stage (clamped at the lowest one). */
    void advanceStage();

    /* How many presses this hull still has: the counter steps one per press and
       stops at minStage_, so this is what an autopilot has left to ask for (#928). */
    int stagesLeft();

    /* Has this stage finished its burn, by the VAB's OWN plan? Same question
       staging.cpp's computeStaging asks when it draws the staging table, on live
       tanks -- see the definition beside canBurn(), which it walks like. The
       autopilot asks it before it presses (#928). */
    bool stageIsDue();

    /* Deploy every STOWED chute at `stage`. Game::stage calls it before the
       decoupler extractions, so chutes on dropped subtrees deploy too. One-shot. */
    int deployChutes(int stage);

    int numStages();

    /* THE THRUST NUMBERS, and why there is more than one (#400, #607, #849). There
       are FOUR, and three of them say "yes" for a ship parked on the pad with its
       engines off -- which is how the same bug has landed more than once:
       1. throttle() / thruster_util -- the LEVER, 0..1. A demand, not an output,
          and it DEFAULTS TO 1.0.
       2. availableThrust() -- what the ignited stage COULD do at full throttle.
          Potential; non-zero for any live engine with fuel, firing or not.
       3. producedThrust() -- rated thrust x the lever x the air state. NOT "what
          the engines are doing right now": it never asks whether an engine was
          armed this tick, so on a parked ship with the lever at its default it
          reads the same as at full burn (#849).
       4. isThrusting() below -- did an engine ACTUALLY FIRE this tick. The one
          honest answer to "is this hull moving under power".
       availableAccel() is availableThrust() over the CURRENT mass: the a_max a law
       plans with. It does not move with the throttle, so a law can plan with it and
       act on the lever without a feedback loop through its own output; it does
       include the air state and the stage gate, so "available" means available to
       THIS stage HERE. Neither has a direction -- availableAccelAlong() does. */
    double producedThrust();
    double availableThrust();
    double availableAccel();
    /* "Did an engine fire this tick?" -- the per-tick "fired" flag, set only inside
       ApplyThrust (which only runs while the Thrust key is held or thrust is
       latched) and cleared at the top of every tick. GATE MOVEMENT INTENT ON THIS,
       never on the lever or the potential: a parking hold, a deck carry, an
       autopilot handover or ground handling that reads "thrust is available"
       releases on a parked ship (#849). The trap is silent because the other three
       numbers all look plausible. Per-TICK: read it after ApplyThrust and before
       the next clearThrust(); the per-part armedThrust is the same fact per engine. */
    bool isThrusting() const { return m_thrust != 0.0f; }
    /* How hard this ship can accelerate ALONG dir (m/s^2) at full throttle: the
       availableAccel() sum, each engine weighted by how far its MOUNT and gimbal
       cone let it push along dir (#607).
       * dir is in frame S. A law that thinks in a non-rotating frame must rotate
         its ask first; pass the unrotated one and the answer is silently wrong.
       * A zero-length, NaN or infinite ask reads 0.0 -- fail CLOSED, because the
         NaN road through acos and std::max ends at "100% of your thrust".
       * The answer is SIGNED: an engine that can only push the wrong way counts
         negative, not 0 -- one lever arms every ignited engine, so the push along
         dir really is the signed sum.
       * It moves with the hull's POSE but ignores the throttle and the gimbal
         deflection: a ship that has not turned yet reads 0 or negative along an ask
         it could reach in a second. A law that gates on it must gate on
         availableAccel() and use this for the direction cost, not the reverse.
       * Only thrusters count; no propellant is consulted, so a dry stage still
         reads healthy -- that is what canBurn() below is for. */
    double availableAccelAlong(const glm::dvec3 &dir);

    /* CAN THIS STAGE ACTUALLY BURN, right now, in the tanks it actually has? The
       gated twin of the thrust reads above, kept SEPARATE because they answer
       different questions (#607): the thrust family is POTENTIALS that never consult
       the fuel (tests/test_thrust.cpp builds its rig with no tank at all), while a
       law dividing its wanted accel by availableAccel() wants the gated answer -- a
       dry stage's potential is a number you must never divide by. Per ENGINE, the
       way ApplyThrust sizes its draw: an ignited thruster counts only if EVERY
       resource it drains is available through ITS fuel groups. So a rocket with
       fuel and no oxidizer burns nothing, and fuel parked inside a cargo bay is
       invisible here exactly as it is to the draw (contents are not in `parts`,
       though getMass() counts them). Two edges of the PAIR:
       * EXISTS, not ALL: one fed engine answers true -- a dry engine should not
         veto a stage that can fly. The ceiling is a SUM, so the law gates on this
         and sizes the burn with availableAccel(); #639 asks whether the magnitude
         wants gating too.
       * Jets are engines here, but this read never asks about the AIR -- a jet on
         Jool can "burn" and produce nothing. It asks about the RESOURCE and the
         reach; whether one tick can be FUNDED is burnShare()'s question. */
    bool canBurn();

    /* THE LEVER ITSELF (#400 F3). One read, one named write, and a per-tick answer
       to "is the player on the throttle right now" -- a law that wants it latched
       sends Command(ShipCmd(ThrottleSet, frac)) each tick, exactly as the slew law
       re-states its ask every substep. */
    float throttle() const { return thruster_util; }
    void setThrottle(double frac);
    bool throttleKeyHeld() const { return throttleKeyHeld_; }

    // current Thrust-to-weight ratio (at the current throttle)
    double getTWR();

    // full throttle TWR
    double getFullThrustTWR();

    // empty TWR
    double getMaxTWR();

    /* Variants for a caller that already walked the hull this frame (#384): the
       Vessel Info window reads all three a line apart, so it hands the figures down
       rather than asking three more times. NOT a store -- the window takes fresh
       figures every frame; a held copy would be last substep's hull wearing this
       one's label (the mass moves inside a tick too). */
    double getTWR(double thrustN, double mass);
    double getFullThrustTWR(double availThrustN, double mass);
    double getMaxTWR(double availThrustN, double mass);

    void setVelocity(glm::dvec3 vel);

    /* The hull's transform origin. O(1). */
    const glm::dvec3& get_center_of_mass(void);

    glm::dvec3 applyGravity();

public:
    Vehicle();
    /* Teardown order: unregister the rigid body, delete it, then the parts. The
       onRails guard is LOAD-BEARING -- removeCollisionObject is not idempotent
       and can evict the WRONG object. */
    virtual ~Vehicle();

    glm::dvec3 processGravity();

    /* Bullet clears the accumulated forces every stepSimulation: re-apply the
       thrust before EVERY substep. `h` is that substep's duration: --dv-log
       integrates |F|*h/m over it, so the budget needs the same clock the
       integrator advanced by. */
    void applyThrustForce(double h);

    /* Lift + drag (reports/aerodynamics2026_09_11). LIFT acts PART BY PART;
       DRAG acts SHIP-LEVEL at the center of pressure, which preserves the
       weathervane torque. Cd is the area-weighted mean of the parts' cds, the
       area the hull silhouette (drag.h). */
    /* `star` (nullable) is the system's star, and it is ONLY what lets the air under this
       hull know which way the sun is (#724 rung D). A nullptr -- a fixture, a test, a
       system with no star -- means no coupling, and the profile stays as authored. */
    glm::dvec3 applyAeroForce(double h, const TerrainBody *star = nullptr);

    /* Charge this substep to the hull's loss totals (#675). Call it AFTER the force
       appliers, with the same `h` the integrator advanced, so it reads the three
       forces of one substep -- thrust, gravity, air -- rather than three substeps'
       opinions of itself. Cheap: two dots, a cross-free normalize and a divide. */
    void lossTick(double h);

    /* Air density (kg/m^3) at the COM. Deliberately NO kRhoFloor gate:
       jetIntakeGate divides by the engine's rating intake
       (constants.h:kAirSeaLevelDensity), so a sub-floor read is vacuum either way. */
    double airDensityAtCom() const;

    /* The same read, handed over WHOLE: the body's air profile at the COM plus the
       altitude it was sampled at. A caller that needs the density AND anything about
       what the air IS (the jet gate's oxidizer share) takes this instead of
       airDensityAtCom() plus a hand-fetch off TerrainBody: the two halves come from
       one profile, and splitting them is how a call site could gate one body's air
       on another body's composition (#637). False = no physical air. */
    bool airProfileAtCom(DragAtmosphere &atm, double &alt) const;

    /* ONE body-frame read at one part (`p` null = the hull's own COM): where it
       sits over the near body and what the air there is (#665, #667) -- the part
       window's live gauge and a science run's recorded measurement both come
       through here, so a barometer cannot disagree with the finding it just wrote.
       posRot is the near body's ROTATING frame (equirect.h turns it into lon/lat).
       press [Pa] and temp [K] are 0 wherever the profile says there is no air --
       what a gauge reads up there, not a shrug. Not const: the frame conversions
       are not (frame.h). False = no near body. */
    struct AirReading {
        glm::dvec3 posRot;      // m, in the near body's rotating frame
        double r = 0.0;         // m from the body centre
        double altAsl = 0.0;    // m above the body's sea-level datum
        double press = 0.0;     // Pa at altAsl
        double temp = 0.0;      // K at altAsl
    };
    bool airReadingAt(const Part *p, AirReading &out);

    /* Velocity relative to the AIR at `com`, i.e. GetVel() minus the AIR's own
       velocity: its co-rotation with the body (zero in the rotating frame, #60/#97)
       minus the authored wind at this point (atmo.h:windAt, #688). The ONE place the
       air moves -- wind is a velocity, never a force term, so subtracting here is what
       makes a headwind a headwind for the drag law, Mach, the jet gate and #498's
       air-relative prograde all at once. */
    glm::dvec3 airRelativeVel(const glm::dvec3 &com);

    /* Velocity relative to the WATER at `com`: the sea rests in the body's
       rotating frame (no currents yet) -- airRelativeVel's frame handling with
       no wind, returned in ship axes. */
    glm::dvec3 waterRelativeVel(const glm::dvec3 &com);

    /* Buoyancy + water drag, per SUBSTEP (src/water.h). Mesh-mode seas only;
       no-op elsewhere. Cheap radial cull before any clipping. */
    void applyWaterForces(double h, bool logParts = false);

    /* The armed control forces, per SUBSTEP. The EVA kerbal overrides (eva.h). */
    virtual void applyControlForces(double h);

    /* The ground reaction on the gear wheels and landing legs, per SUBSTEP
       (src/wheel.h). A no-op for a hull with neither. Runs beside the aero pass;
       nothing integrates until physics_tick, so it reads the same fresh pose
       and velocity the aero does. `logAt` >= 0 prints one --ground-log row per
       contact, stamped with the substep's sim time (#1260); pass -1 for quiet. */
    void applyGroundForces(double h, double logAt);

    /* #1682: hold a hull that ARRIVES over a terrain column that has no collider yet (they
       exist only at collider_depth) -- ease it onto the surface instead of letting it plunge
       to the sea shell. Gear out has its own analytic floor (src/wheel.h, #1535). */
    void holdPendingGround(double h);

    /* The contact find both ground loops share: ray from `from` along `down`
       to `reach`, analytic terrain fall-through outside a building bubble,
       AIRBORNE (false) on a missed ray inside one (#850). True writes the
       distance, hit point and unit normal. `hitBody` (optional) is the Body
       the ray struck; null for terrain and the analytic fall-through. */
    bool groundContact(const glm::dvec3 &from, const glm::dvec3 &down,
                       double reach, double &dist, glm::dvec3 &hit,
                       glm::dvec3 &n, Body **hitBody = nullptr);

    /* The analytic surface's distance below `from`, offset by the live terrain
       margin (#1152) so it agrees with the mesh height a ray hits. Only valid
       outside a building bubble; negative means `from` is under the surface. */
    double analyticGroundDist(const glm::dvec3 &from);

    /* What one hull's whole strut group must be multiplied by to stand at the
       designed ride (src/wheel.h::sizingFactor, #1215): the sum of its wheels' and
       footpads' authored rates against the hull weight in point-mass gravity, as
       applyGravity computes it. The frame's centrifugal term is left out (it is
       small at a runway deck) and the rule is a load floor, not a trim. Returns
       1.0 while the catalogue is enough. */
    double strutGain();

    /* --leg-log: one row per gear wheel / leg footpad, printed from the tick (not
       the substep loop) by re-running the same contact ray. gap= is the distance
       from the part's DRAWN mesh bottom to the ground -- the float the player sees
       (#1158). k= and c= are the rates the ground pass is USING, which past the
       designed ride are the sized ones, not the catalogue's (#1215). No-op for a
       hull with neither. */
    void logLegContacts(double t);

    /* Brakes: the parking latch. Spawn sets it, O toggles it, and it travels in
       the save as the player's control state. (A ship parked on a balloon
       platform rests at v=0 in the building's bubble frame, #850 -- parking no
       longer needs a special latch to be observable.) */
    bool brakesOn = false;

    /* STOWED GEAR (#1305): one latch for a whole hull -- G throws every gear wheel
       AND leg footpad on it, not one part at a time. A stowed part still exists:
       same Part, same mass, same mount, same catalogue. What leaves is its
       collision shape, its silhouette polygon and its mesh -- and with them the
       form drag a wheel in the slipstream costs and the ground reaction that would
       otherwise stand the hull on struts nobody can see.
       THE MASS RULE. Dropping a child takes its kilograms with it unless they are
       told where to sit, so a hidden part's effectiveMass() rides on the nearest
       ancestor that keeps a shape (gearFoldHost), AT that ancestor's mount. The
       compound therefore always weighs exactly the analytic part sum
       (rebuildCompound, checkCompoundInvariants).
       That mount is not near the part. The shipped leg is 2.8 m tall, so stowing one
       moves 40 kg most of the way up the hull: on racer_legs a stow jumps the COM
       0.22 m and drops the pitch inertia 25% (8869 -> 6659 kg m^2) in one frame. It
       is the same jump a decoupler makes, just reversible, and it is why every law
       that spends this mass has to read the seat rather than the mount -- applyGravity
       pulls each part from compoundHost(p), which is the difference between a hull
       that trims and one that swings (3.9e3 N m of spurious gravity torque measured
       when it did not).
       What v1 does NOT model: no door, hinge or stow rate -- the change is one
       frame wide -- and nothing about a hull that lands gear-up beyond the fact that
       whatever is left of its hull takes the landing. Stowing is refused while a strut
       is carrying the hull (events.cpp, #1309), so a hull never loses springs it is
       standing on mid-load. */
    bool gearStowed = false;
    /* The only writer. A stow changes neither the part set nor their mounts, so the
       silhouette cache's fingerprint still MATCHES and would keep billing a hull
       whose wheels went quiet: the generation bump is what makes it forget (#463).
       The compound re-makes itself around the change, because that is where the
       shapes and the folded masses live. */
    void setGearStowed(bool stowed);
    /* A gear wheel or leg footpad while this hull's gear is stowed: out of the
       compound, out of the silhouette union, out of the draw, out of the ground
       law and out of --leg-log. */
    bool gearHidden(const Part *p) const;
    /* Where a hidden part's mass rides. Walking up the attach tree to the first
       part that keeps a shape is the whole rule; a part with nothing above it that
       keeps one (a hull whose ROOT part is the gear) carries itself, because the
       compound has to weigh the whole ship. The fail-safe keeps the mass accounting
       exact and leaves such a root wheel with a collision hull -- the lesser lie. */
    Part *gearFoldHost(const Part *p) const;
    /* The compound entry that carries p's kilograms: itself when it keeps a shape,
       its fold host when it does not. rebuildCompound and refreshMassProps both
       route through this so the child list and the mass list cannot disagree. */
    Part *compoundHost(const Part *p) const;
    /* #1310: would a stow leave a strut carrying itself? True when some gear or leg
       part has no ancestor that keeps a shape. gearFoldHost's fail-safe keeps such
       a part's collision hull while dropping its draw, silhouette and ground law --
       a half-present part: an invisible wheel touches a ramp. events.cpp refuses
       the press for that hull, so the fail-safe stays a last resort. */
    bool stowStrandsGear() const;
    /* True while one of this hull's struts is carrying it (strutComp > 0, written
       every substep by applyGroundForces). This, and not isGrounded(), is the gate
       the G latch wants: isGrounded caps at kShipGroundSpeed = 3 m/s, so a spaceplane
       rolling down the strip at 4 m/s reads as NOT landed -- and folding its gear
       then would drop the hull onto its own fuselage. isGrounded still backs it up
       for a hull resting on a deck the strut rays miss (#850). */
    bool gearBearing() const;

    /* THE FRAME THE CONTROLS, THE ATTITUDE LAWS AND THE AERO PASS SPEAK (#571):
       the root part -- the pitch/yaw/roll axes the stick drives, the TVC disk's
       normal, the nose the autopilot aligns, the frame AoA and beta are measured
       in. The root, not "a part on the stack", because the ship is BUILT in the
       root's frame: build_ship solves every part's pose from its parent's with the
       root at the origin and its +Z as the stack axis.
       Wheels are actuators, never a frame: a surface mount keeps a child's +Z
       parallel to the parent's +Z projected into the contact plane and rolls the
       part about the stack, so a wheel bolted to a tank's side has the ship's UP
       axis as its "right" one -- read the stick in that part's frame and W/S yaws
       while A/D pitches (res/ships/sideways_wheel.json, e2e flight/571). An
       authored "point"/"normal" contact can tilt a part outright.
       This is NOT the seat the view sits in, which still follows `controller`. */
    Part *attitudeRef() const;

    /* THE AXES A DISPLAYED ATTITUDE SPEAKS (#573). Same part as attitudeRef(), so
       a heading/pitch/roll readout, the chase basis and the orbit camera's up
       describe the rotation the keys and the laws actually applied; reading them in
       another part's axes disagrees once that part is surface-mounted off-axis.
       Columns are [port, up, nose], the same order as partAxis(ref, 0/1/2) -- the
       first column points the pilot's LEFT, which is why [grndlog]'s arm reads
       negated for the starboard main and [drag] negates it to get Fright=; the
       orbit camera wants [back, right, up] and reorders at the call.
       `controller` stays the SEAT: where you sit and which way the ship points are
       different questions. */
    glm::dmat3 attitudeBasis() const;   // == partRot(attitudeRef()); columns [port, up, nose]

    void applyRotationForce(double h);

    /* --- RCS translation (hydrazine mono, KSP-style) --------------------
       Field-driven (Part::isRcs). The armed direction is stored in whatever frame
       the control law uses -- ship axes for a ship, the render frame for the EVA
       suit -- and lives under THE CONTROL STATE below (#575). Force is allocated
       per NOZZLE at the pod's position (src/rcs.h, #428): an off-center pod
       translates AND spins the ship, as reality demands.
         armRcs()          the named writer for the armed demand, and the one that
                           keeps it a DIRECTION -- stored unit or zero, because the
                           EVA suit multiplies its fixed thrust by this vector
                           directly. rcsWorldDir() normalizes for the ship anyway.
         markRcsBurned()   a nozzle actually fired this substep. Both burn paths
                           call it -- applyRcsForce for pods, the suit's jets in
                           eva.cpp -- so the flag has one setter.
         rcsBurned()       burned at some point since this tick's clearRcs(): the
                           flag is set per substep, cleared once per tick.
         rcsTranslating()  burned AND a demand with a direction in it -- what the
                           nozzle-less COM puff (the suit) draws. */
    bool rcsBurned() const { return rcsFiring; }
    bool rcsTranslating() const { return rcsFiring && glm::length2(rcsDir) > 1e-12; }
    /* The last airless-or-not substep's allocation, for the [rcs] log (same
       idiom as lastControlDeflections: empty = no translation requested). */
    struct RcsNozzleLog {
        std::string part;   // the pod's def name
        std::string tag;    // the BELL that fired (part-local, "+Z"); its
                            // force acts along the OPPOSITE of the tag
        double thrust;      // N actually fired
    };
    std::vector<RcsNozzleLog> lastRcsNozzles;
    glm::dvec3 lastRcsCmd = glm::dvec3(0.0);  // demanded force (world, N)
    glm::dvec3 lastRcsAch = glm::dvec3(0.0);  // achieved force (world, N)
    void clearRcs();
    /* The armed RCS direction in WORLD axes (unit; (0,0,0) disarmed). Resolved at
       the point of use, so it tracks the live attitude. Virtual: its frame is the
       control law's business. */
    virtual glm::dvec3 rcsWorldDir() const;
    Part *firstRcsPart();
    /* The ring's substep is two halves now (#595), and the order is the priority:
       rcsPlan() enumerates the bells and spends them against the player's TRANSLATION
       demand, the attitude walk then builds its rows from whatever capacity that left,
       and applyRcsForce() fires the sum -- one fuel draw and one force application for
       both demands, so an attitude ask can never buy back a translation the keys asked
       for, and never drains hydrazine twice. */
    void rcsPlan();
    /* Fill rcsNoz / rcsNozPart / rcsNozLocal from the live part geometry. Called by
       rcsPlan every substep, and by attitudeAuthorityRows when nothing fresher is
       standing (a window asking a railed hull, a test building an authority answer by
       hand). rcsNozFresh_ is invalidated wherever the part set or its shape changes
       (rebuildCompound), because a stale enumeration would silently price pointing with
       bells a decoupler just left behind. */
    void enumerateRcsNozzles();
    void applyRcsForce(double h);
    /* Reused solve + enumeration buffers: this path runs EVERY sim substep, so these
       persist (capacity only grows) and the hot path allocates nothing after warmup.
       Only rcsPlan / applyRcsForce / attitudeAuthorityRows touch them, and all three
       run inside one substep, so a caller must not hold a row index across substeps. */
    rcs::Scratch rcsScratch;
    std::vector<RcsNozzle> rcsNoz;        // this substep's nozzles
    std::vector<size_t> rcsNozPart;      // nozzle -> index into parts
    std::vector<size_t> rcsNozLocal;     // nozzle -> slot on that part (Part::rcsFired)
    std::vector<glm::dvec3> rcsFpart;    // per-part summed force, parts-sized
    /* The ATTITUDE ask per nozzle, as a fraction of its rating (#595): actuateAttitude
       fills it from the same actuatorSolve that fills surfaceLat_, applyRotationForce
       clears it with the other per-substep asks, and applyRcsForce adds it to the
       translation fraction rcsScratch.c already holds. Index-parallel to rcsNoz, which
       is what AttitudeAuthority::rcs rows are indexed against. */
    std::vector<double> rcsAttFrac;
    bool rcsNozFresh_ = false;
    /* s, hydrazine efficiency -- the EVA suit's value. */
    static constexpr double kRcsIsp = 220.0;

    /* --- force overlay (F4, gameui.cpp drawForceOverlay) -----------------
       What the LAST recorded substep actually applied to the hull, per force
       site -- aero (drag at the center of pressure, chute at the canopy anchor,
       lift + steering at each surface) AND control (engine, RCS pod). The tick.cpp
       substep loop owns the per-substep clear. pos is the application point rel COM
       AT RECORD TIME (the same arm Bullet got): the drawer adds the ship's CURRENT
       COM, so travel between the recorded substep and the paint cancels. pos/vec
       are in the ship's Bullet-world basis, NOT frame S. Gravity is deliberately
       not recorded: it always acts at the COM, so its arrow would be a constant.
       Recorded ONLY while recordForceVecs is set. */
    struct ForceVec {
        glm::dvec3 pos;  // application point, rel COM at record time
        glm::dvec3 vec;  // the force itself (N, ship Bullet-world basis)
        int kind;        // kForce* below; the drawer colors by kind
        /* #485: the angle of attack THIS surface read on the substep that made this
           force, degrees -- carried by VALUE rather than by a part index because a
           stage in the same frame can reshuffle parts between recording and
           painting (#1058 asked for the index and the index is exactly what staging
           invalidates). Only meaningful for the surface kinds (lift, control);
           tests/test_authority.cpp pins the equivalence with Part::aeroAlphaDeg. */
        float alphaDeg = 0.0f;
        bool alphaValid = false;
        /* WHO billed it (#1353). Carried as the def's own name rather than a part
           index or a Part*: #1058 bans the index and a Part* would outlive the part
           it points at the same way; catalogue strings outlive every substep. Null
           only where the law has no part to name: the hull's axial form drag spells
           itself "(bodies_union)", and an induced-drag sample that arrived without
           a lifting surface names nothing. */
        const char *part = nullptr;
    };
    /* kForceDrag is the hull's FORM drag at the center of pressure; the induced
       drag a lifting or steering surface pays for turning the flow (#462, #494)
       hangs at THAT surface instead, so it is its own kind (#505) -- sharing one
       kind made the legend call a flap's induced bill "drag (at center of
       pressure)". kForceSurfDrag is the same treatment for a surface's own PROFILE
       bill -- the shape of the plate, not the lift it earns (#455). Three kinds of
       drag on the overlay because there are three places it pushes. */
    static constexpr int kForceThrust = 0, kForceRcs = 1, kForceDrag = 2,
                         kForceLift = 3, kForceChute = 4, kForceCtrl = 5,
                         kForceInduced = 6, kForceSurfDrag = 7, kForceGround = 8,
                         kForceSide = 9, kForceBodyLift = 10,
                         kForceBuoyancy = 11, kForceWaterDrag = 12;
    static constexpr int kForceKindCount = 13;
    // The drawer gates fv.kind < kForceKindCount; a kind past the count is
    // silently never drawn. The list and its count have drifted once (#947's
    // review caught it) -- this fires instead.
    static_assert(kForceWaterDrag == kForceKindCount - 1,
                  "kForceKindCount must cover every kForce* kind");
    /* One name per kind. The F4 legend and --force-log both quote it, and a list
       each reader keeps is a list that drifts -- the same reason the overlay's
       colour switch and this one sit next to the kinds they name. */
    static const char *forceKindName(int kind) {
        switch(kind) {
            case kForceRcs:   return "RCS";
            case kForceDrag:  return "drag (at center of pressure)";
            case kForceLift:  return "lift";
            case kForceChute: return "chute";
            case kForceCtrl:  return "control surface";
            case kForceInduced: return "induced drag (at the surface)";
            case kForceSurfDrag: return "surface form drag (at the surface)";
            case kForceThrust: return "thrust";
            case kForceGround: return "ground (wheel)";
            case kForceSide: return "crossflow normal (at the hidden body)";
            case kForceBodyLift: return "body lift (at the hull cp)";
            case kForceBuoyancy: return "buoyancy (at the wetted centroid)";
            case kForceWaterDrag: return "water drag (at the wetted centroid)";
            default:          return "?";
        }
    }
    /* The kinds the AERO PASS billed -- everything in lastAeroForce /
       lastAeroTorque, and nothing else (thrust, RCS and the ground contact are not
       air). --force-log sums these against those two fields so the row closes on
       itself; if the two ever disagree, the log says so rather than leaving a
       reader to add eleven arrows by hand (#1328 asks exactly that question). */
    static bool forceKindIsAero(int kind) {
        return kind == kForceDrag || kind == kForceLift || kind == kForceChute
            || kind == kForceCtrl || kind == kForceInduced
            || kind == kForceSurfDrag || kind == kForceSide
            || kind == kForceBodyLift;
    }
    std::vector<ForceVec> lastForceVecs;
    bool recordForceVecs = false;
    /* THE LEDGER'S OTHER HALF (#1353): a part that got no row of its own this substep,
       with the route that left it without one -- the question an author arrives with
       ("I put a part on and it never shows up, which law refused it?"). The routes
       this row can name are the ones that are properties of the part rather than of
       the whole ship's flow; the sentence comes from Vehicle::aeroSilenceWhy below.
       The common "silence" is not a refusal: an exposed part is priced, but inside
       the union's single axial force, which is one row wearing no part name -- which
       is what cdA= beside it is for. Named by def (never a part index, #1058) and
       stamped with the MOUNT arm in the same (port, up, nose) vocabulary, which is
       what separates two parts sharing a def. */
    struct SilentVec {
        glm::dvec3 pos;      // mount, rel COM at record time
        const char *part;
        const char *why;
        float cdA;           // its share of the union's axial bill, m^2
        float refused;       // [-] of this part's shadow the union hid (#1105)
    };
    std::vector<SilentVec> lastSilentVecs;
    /* Which route, in the order the pass asks its own questions. Diagnosis only: it
       reads no flow and changes no force, and the FACT it explains -- that the part
       billed nothing -- comes from the pass's own per-part columns rather than from
       here, so the two cannot disagree about what happened, only about which sentence
       names it. */
    const char *aeroSilenceWhy(const Part *p) const;
    /* #485: record each surface's own alpha/q (Part::aeroAlphaDeg, aeroQ). The
       LIFT loop already computes them, so recording there is free; the CONTROL
       loop's neutral early-out exists to NOT build the flow and mount frame for a
       surface nobody touched, which at shipped part counts is most of its cost --
       so a neutral surface's angle is looked up only while a readout is open (the
       F4 overlay or --drag-log). Set per ship per frame in tick.cpp, same shape as
       recordForceVecs. */
    bool recordSurfaceAero = false;
    /* The per-substep boundary: the tick.cpp loop that runs the appliers
       opens every substep with this (named, so tests run the real thing). */
    void beginForceRecordSubstep() {
        if(recordForceVecs) { lastForceVecs.clear(); lastSilentVecs.clear(); }
    }

    /* Autopilot diagnostic (throttled; --slew-log). */
    void slew_log(double time);

    /* --att-log: nose (local +Z) + angular velocity. */
    void att_log(double time);

    /* --tq-log: the spurious-torque bug class, |dcom x F| vs |w|. */
    void tq_log(double time);

    /* --fuel-log: each group's fuel mass + the fuel links. Its resource words
       come from kResources (shipdef.h, #334). */
    void fuel_log(double time);

    /* --drain-log: thrust this tick (N) + each group's drain rate (kg/s) over
       the sim time drainSample() has covered since the last print. Prints
       nothing when nothing has stepped, so it cannot repeat a stale row. */
    void drain_log(double time);

    /* --drain-log's sampler: call it EVERY tick the sim steps this ship, with
       how much that tick advanced sim time, so the rate's interval is sim time
       whatever the warp (#376). */
    void drainSample(double step);

    /* --drain-log: forget the baseline and whatever accumulated. Call it
       whenever buildFuelGroups() has just renumbered the groups (a decouple or
       a dock), because the previous sample then describes different tanks. */
    void dropDrainWindow();

    /* Per-group fuel mass (kg) summed over the ship's tanks, EC excluded. A
       group whose tanks are all empty still appears, holding 0.0. */
    std::map<int, double> groupFuelMasses() const;

    /* --dv-log: the running delta-v budget (see the dvDelivered_ block). */
    void dv_log(double time);

    /* Disarm the armed thrust (once per tick). */
    void clearThrust();

    /* Likewise the armed rotation commands. */
    void clearRotCmd();

    /* Control moving to ANOTHER ship: zero the throttle, clear the armed cmds. */
    void releaseControl();

    /* Parts WOULD be dropped if `stage` fires: each decoupler there plus the
       subtree it anchors. The decoupler itself IS dropped. Address order.
       Returned by reference into dropOut_: good until the next call on this ship. */
    const std::vector<Part *> &droppedPartsAtStage(int stage);

    /* The decouplers a stage press separates, in the order their split ships get
       made: shallowest first, and ties in build order (index in `parts`). Not a
       detail -- the first one keeps the bare name and the rest get " #2", " #3",
       and ship-list order is what the next-ship handoff follows, so the tie has to
       come from something stable. See the note on the definition (#540). */
    std::vector<Part *> stagedDecouplers(int stage);

    /* --- docking ----------------------------------------------------------

       A dock joins two ships into ONE rigid body: this ship absorbs the other,
       rebasing its parts into this ship's S and reparenting its root under this
       ship's port part. The joint is a seam, so an undock (extractSubtreeAsShip)
       undoes exactly this. */

    /* The tree edge joining the ships: `port` is THIS ship's port, `root` the
       absorbed root. */
    struct DockSeam {
        Part *port;
        Part *root;
        std::string name;
        /* The absorbed vessel's own ORDERS, frozen the tick it stopped being a hull
           (#657). A dock does not carry orders across into the merged hull -- that
           one is flown from the survivor's switches -- but nothing else can address
           them afterwards either, so they wait here and a cut at this seam's root end
           (undock, or a stage press at the joint) hands them back to the hull they
           belong to. Saved with the seam (save.h). A seam from a save written before
           #657 carries the constructor defaults -- a FALLBACK, not a restore. */
        bool wheels_enabled = true;
        bool surfaces_enabled = true;
        bool rcs_attitude_enabled = true;
        bool tvc_enabled = true;
        double sas_turn_rate = 0.0;   // #678's dial; 0 = unlimited
        /* #1067's dial travels with the same rule: the merged hull keeps the ROOT's
           RCS authority and the absorbed side's value waits here for the cut that
           gives that hull back its own. */
        double rcs_thrust_frac = 1.0;
        /* #1124's second dial, same rule: a hull that was told to steer with half its
           ring should not get a full one back from a dock, nor lose it to one. */
        double rcs_attitude_frac = 1.0;
        /* The gear latch (#1305), frozen the same way: without it, undocking hands
           a lander gear it was told away (or takes away gear the player never
           stowed) and there is nothing left to restore from. */
        bool gear_stowed = false;
    };
    /* Absorbed docks, innermost first -- the LAST is the one undock selects. */
    std::vector<DockSeam> seams;

    /* Which seam a part sits ON, or -1 (#1265). A part sits on seam k if it IS k.port
       (the joint this very part forms) or hangs in the subtree rooted at k.root.
       Port first, then the NEAREST ancestor root, so a port that is itself a joint
       names its own joint rather than the one above it. Cheap: `seams` is a handful
       long and a parent chain is a part list deep. */
    int seamAt(const Part *p) const;

    /* #1151: record a seam for every edge of a freshly built hull that is two docking
       ports met nose to nose -- an AUTHORED pre-docked pair, which the def spells with
       a stack edge whose mating nodes point the same way. Same two gates as a flight
       mate (kDockAlign, dockCaptureRange), so a def cannot claim a dock the docking
       rules would refuse. nameById is the def's "undock_as" per part id; fallbackName
       names a split-off hull that was never given one. */
    void noteAuthoredDockSeams(const std::map<std::string, std::string> &nameById,
                               const std::string &fallbackName);

    /* Docking INTENT (per ship): a dock needs BOTH halves -- target ship + port,
       and THIS ship's port that mates with it. */
    Vehicle *dockTargetShip = nullptr;
    Part *dockTargetPort = nullptr;
    Part *dockArmPort = nullptr;   // this ship's port to mate with (mandatory)

    /* Docking capture thresholds (#1152). They live here rather than in Game because
       Vehicle::dockRead is the pass that measures what they judge, and the two readers
       of that measurement -- the dock gate in World::updateDocking and the Docking window
       (#1026) -- must quote the same numbers.

       WHAT THEY WERE: 1.5 m, cos 15 deg, 2 m/s, none of which anyone derived. A docking
       port is 0.25 m deep (nodes at +-0.125 m), so 1.5 m of face gap is six port-depths
       of daylight -- and since absorbShip() was a rigid rebase that keeps every part's
       world pose, that gap became part of the hull: measured 0.750 m for the fixture
       pair parked nose-to-nose, 1.495 m after an approach burn. (#1153 pulls the seam
       shut inside absorbShip now, so a capture inside these gates leaves the faces at the
       pair's own standoff. What these numbers still decide is how far the mated FACES
       slide and how much the pair TURNS; how far the donor's far end swings is that turn
       times its distance from the seam, which is the figure that reads as a jump.)
       The old numbers were also inconsistent with this game's own authority: an rcs_box is
       60 N, so on the 6560 kg fixture pair translation is 0.0091 m/s^2 and stopping from
       2 m/s needs 219 m of corridor. No player could have obeyed it.

       WHAT THEY ARE NOW, and the anchor for each:
         capture  a fraction of the SHALLOWER port's own depth (dockCaptureRange below).
                  Real capture geometry is decided by the thing being bolted together,
                  not by a round number, so a 4.5 m port is easier than a 2 m one.
         align    5 deg. A hard mate of two flat rings takes single-digit degrees; the
                  wider cones belong to funnelled probe systems, which these are not.
                  The lateral allowance falls out of the same cone: range * tan(5 deg) is
                  ~9 mm at the r1 capture distance, i.e. a real RMS MATE tolerance.
         speed    0.15 m/s. Crewed contact speeds are ~0.1 m/s and robotic berthing is
                  ~0.01-0.02; the fixture pair is 6560 kg, so this cap is ~1000 kg m/s
                  of capture momentum against a Progress's ~700, into a weld with no
                  damper. It is also reachable: 0.15 m/s needs 1.2 m and 16 s of one
                  rcs_box, which is the corridor the Docking window's dial shows. */
    static constexpr double kDockCaptureFrac = 0.4;  // of the shallower port's depth
    /* How close THESE two parts can sit before their collision hulls touch, m
       measured between the presented faces: each hull is inflated by
       effectiveHullMargin(), so the floor is the sum of the two. Both dockCaptureRange's
       floor and #1153's seam snap are stated in terms of it, so a mated seam closes
       to the tightest distance this game's own collider can hold. */
    static double dockStandoff(const Part *pa, const Part *pb);
    /* The distance at which THESE two ports capture, m between the presented faces.
       A function and not a constant because it is a property of the pair; the gate,
       the dial's ring and the unit tests all call it, so nobody invents a boundary.
       max() keeps the gate OUTSIDE the standoff -- a capture distance the hulls can
       never reach is a gate that silently never opens. */
    static double dockCaptureRange(const Part *pa, const Part *pb);
    static constexpr double kDockAlign   = 0.996195; // cos(5 deg) axis misalignment
    static constexpr double kDockMaxV    = 0.15;     // m/s relative speed at capture

    /* Which face a port presents toward a point, and its outward normal there: the
       port's +Z or -Z, whichever faces `toward`, at +-def->height/2 off its centre.
       Three passes need that choice and must make it the same way -- dockRead() for
       both halves of a pair, absorbShip()'s snap (#1153), and the approach ladder
       (#1146) -- so a rung on screen cannot disagree with the gap the gate measured.
       All inputs and outputs are in ONE frame, whichever the caller is already
       working in; nothing here lifts between frames. */
    struct DockFace {
        glm::dvec3 axis;   // outward normal of the presented face, unit
        glm::dvec3 face;   // its centre
    };
    static DockFace dockFace(const Part *p, const glm::dvec3 &pP, const glm::dmat3 &pR,
                             const glm::dvec3 &toward);

    /* The approach ladder (#1146): squares normal out of the port a hull has targeted, so
       the line to fly and the port's own roll are visible in the world and not only as
       numbers in the Docking window. Their size is a tuning number for the eye, not
       physics -- nothing in the docking law reads them -- but they are named here so the
       drawn ladder and its log line cannot disagree about what a rung is. */
    static constexpr double kDockRungEdge = 2.0;   // m across each square
    static constexpr double kDockRungStep = 2.0;   // m between rung centres
    static constexpr int kDockRungCount = 10;      // -> 20 m of ladder
    /* Which rung a hull standing `along` metres out from the face is level with, or 0 when
       it is level with none: behind the face (along <= 0, the ladder is behind it) or PAST
       THE LADDER'S REACH, where clamping to the last rung would keep saying "here" to a hull
       200 m out. render.cpp lights that rung; the rule lives here so a test can hold it. */
    static int dockRungAt(double along);
    struct DockLadder {
        bool valid = false;
        /* Everything in the PORT's own ship's frame -- the frame a same-frame pair
           shares (dockSituation() refuses every other pairing), so a rung is placed
           in the frame the parts are drawn in. Rung n sits at face + axis *
           (kDockRungStep * n) for n = 1..kDockRungCount: the first rung is a step
           out, never on the face itself. ru/rv are the port's own in-plane axes, so
           the squares ride the port's roll rather than the screen's. */
        glm::dvec3 face;
        glm::dvec3 axis;   // out of that face: the rung plane's normal
        glm::dvec3 ru, rv;
    };
    /* The ladder for one of THIS ship's ports, measured toward `approachFrom` -- the point
       the mating hull is coming from, in the same frame. Not a DockRead: the ladder is one
       port's geometry, drawn whether or not a second port is anywhere near it. */
    DockLadder dockLadder(const Part *port, const glm::dvec3 &approachFrom) const;

    /* What these two ports look like to each other (#1026). ONE pass, shared by the
       dock gate and the Docking window, so a row a pilot reads cannot disagree with the
       rule that actually mates the hulls: the figures AND the three gate verdicts come
       out of here, and the thresholds they are judged against are the constants just
       above, which the window prints beside the figures. */
    struct DockRead {
        /* False when the two port centres coincide: there is no line to measure along,
           so nothing below means anything yet. */
        bool measurable = false;
        /* A port presents whichever of its two faces is nearer the other part (+Z or
           -Z of its own frame). These are the cosines between each presented face's
           axis and the line joining the port centres -- what kDockAlign is tested
           against, and why they run near 1 rather than near 0. */
        double axisCosA = 1.0, axisCosB = 1.0;
        double faceGap = 0.0;   // m between the two presented faces
        /* The pair's own capture distance, m: dockCaptureRange(pa, pb), carried here so
           the Docking window draws the SAME ring the gate compares against rather than
           re-deriving a threshold the ports do not agree with. */
        double captureRange = 0.0;
        double relSpeed = 0.0;  // m/s at the two ports (kDockMaxV)
        /* The corrections the Docking window plots, signed so that POSITIVE MEANS THE
           NAMED KEY: turn D, turn W, push L, push I. Resolved on the axes the KEYS
           move -- attitudeRef()'s frame -- so a port mounted sideways rotates the dial
           rather than lying about the keys. (#1026 dropped a parallel-error readout:
           it compares axis to axis, but the gate compares each axis to the line
           joining the ports, and with a lateral offset those disagree by up to the
           whole cone.)
           `turn*` is the rotation that brings MY presented face onto the joining line
           (what shutAxis tests for my face); `push*` compared against
           range*sin(kDockAlign) is the same gate for THEIR face. Both pairs are
           PROJECTIONS onto the two keys that act on them -- the nose component has no
           key -- so a marker's bearing comes from these figures while its radius comes
           from the angle and distance the gate compares.
           `push*` is how far my port centre sits off the OTHER port's bore line -- the
           approach path; the joining line runs through both ports, so it has no offset
           to report. `drift*` is which way that offset is moving, m/s: a pair that
           reads centred and slides was never centred. All three are ill-conditioned
           when the faces are far from facing each other; the dial pins to its rim
           rather than pretending. */
        double turnYaw = 0.0, turnPitch = 0.0;      // rad
        double pushRight = 0.0, pushUp = 0.0;       // m
        double driftRight = 0.0, driftUp = 0.0;     // m/s
        double portRange = 0.0;                     // m between the port centres
        /* The three gates as THIS pass judged them, so nobody downstream re-compares
           the figures against a threshold of their own. Each boundary is a different
           operator -- an axis fails BELOW the cosine, a gap AT or ABOVE it, a speed
           strictly ABOVE -- so a window that guessed would disagree with the gate
           right at the edge. dockSituation() and the Docking window both read these. */
        bool shutAxis = false, shutGap = false, shutSpeed = false;
        /* In the ARMED port's frame, +Z out of its presented face. NOT gates: they
           say which way to nudge once a gate is shut. `along` and `closing` have no
           drawing yet -- see #1026. */
        double along = 0.0;     // m: the other face along this port's axis
        double closing = 0.0;   // m/s: + = the two ports coming together
    };
    DockRead dockRead(const Part *pa, const Vehicle *b, const Part *pb) const;

    /* The whole docking situation of THIS ship's intent (#1026): which half of the
       intent is missing or stale, whether the two hulls are even in a state to mate,
       and what the three gates measure. World::updateDocking() acts on `why` and the
       Docking window says it out loud. The enum order IS the gate's order -- it
       matters, because a stale intent half is DROPPED where a rails state is merely
       waited out. */
    struct DockSit {
        enum Why : unsigned char {
            MyRails,       // this hull is on the rails (warp >= kRailsWarp)
            NoArm,         // nothing armed on this hull
            NoTarget,      // no target ship/port set
            TargetGone,    // that hull no longer carries the port that was targeted
            TargetRails,   // the target is on the rails; proximity has to wake it
            OtherFrame,    // the two hulls are in different frames
            ArmGone,       // the armed port left with a stage press
            Unmeasurable,  // the port centres are at one point: no axis to compare
            Misaligned,    // a face is outside the kDockAlign cone
            TooWide,       // the faces are further than the pair's captureRange
            TooFast,       // the ports move relative to each other past kDockMaxV
            Mass,          // refuseDockWith: the pair would not fit in one Body (#583)
            Go,            // every gate open: the next tick mates them
        };
        Why why = NoArm;
        Vehicle *b = nullptr;    // the targeted hull, null when there is none
        Part *arm = nullptr;     // this ship's armed port, null when absent/stale
        Part *target = nullptr;  // the targeted port, ditto
        DockRead read;
        std::string massWhy;     // the #583 sentence, "" when the pair fits
    };
    /* How a verdict is SAID: the one word a test greps, and the sentence a pilot reads. One
       table in vehicle.cpp, indexed by Why, because a verdict now has two readers -- the
       Docking window's [dockwin] row and --dockhud-log's why= -- and two spellings of the
       same refusal is how #1026's first version shipped an empty verdict in one place and a
       stale word in the other. Adding an enumerator stops compiling at that table. */
    static const char *dockWhyToken(DockSit::Why w);
    static const char *dockWhySentence(DockSit::Why w);
    /* Does this verdict still want the world to show a way in (#1146's approach
       ladder)? True for the geometric refusals -- misalignment, width, speed, the
       mass door -- which are what a pilot can fix by flying along the port's bore;
       false for the pair-level refusals (rails, another frame, no armed port),
       where a ladder would contradict the Docking window beside it. Here rather
       than spelled out in the painter so the split is a testable fact. */
    static bool dockGuideWanted(DockSit::Why w);
    DockSit dockSituation();
    /* The dock gate's own door (#583): "" if folding `B` into this ship gives a hull
       the game can hold, else the sentence to say instead. A ship's mass total is
       refused where it is built (#547), and a dock is the ONE place in play that
       ADDS two of those totals into ONE Body -- both hulls fit on their own and can
       still sum past a double, handing Bullet an infinite mass. Ask this BEFORE
       absorbShip: the alternative is an assert that stops a debug build mid-flight.
       `B` is another live ship (the caller's gate has ruled out null, self, dead). */

    std::string refuseDockWith(Vehicle *B);

    /* How far a dock had to pull the donor onto the survivor, out of #1153's snap.
       The play path prints it on [dock] so a case can pin the snap happened. Both
       figures describe the MATED PORT: the donor is rigid, so a part d metres from
       the seam swings about d * sin(turn) further than `shift` -- that far-end
       figure, not this one, is what the eye catches. */
    struct DockSnap {
        double shift = 0.0;   // m the donor's mated port travelled
        double turn = 0.0;    // deg the donor turned (degrees; DockRead speaks radians)
    };

    /* Fold B into this ship at the mated port. B's shell is deleted by the
       caller, B's journal is dropped (#49). B's crew ride along because a seat
       belongs to its capsule Part, which moves with the part tree.
       `portB` is B's half of the mated pair, the port the gate measured (see
       absorbShip's snap block, #1153): given it, the seam is pulled shut -- the two
       presented faces coincident, the bores anti-parallel -- before the weld, and
       `snap` comes back with how far that moved the donor. Pass neither and the merge
       is what it always was: a weld at whatever pose the capture tick found. */
    void absorbShip(Vehicle *B, Part *portA, Part *portB = nullptr,
                    DockSnap *snap = nullptr);

    /* Extract the subtree rooted at `root` into a new Vehicle, rebased into a new
       frame S' = the root's old frame. The new ship inherits frame/home/sun, takes
       the root's current world pose and the dropped side's COM velocity. nullptr if
       `root` is null, is not aboard this ship, or reaches every part (a split needs
       two sides). The whole-ship case is decided by counting the subtree the walk
       reached, not by reading one parent edge off the root, so a caller that has to
       explain a refusal asks this function instead of answering it twice (#541). Seams
       maintained like fuel links. NOT in the physics world -- the caller enters it. */
    Vehicle *extractSubtreeAsShip(Part *root, const std::string &name,
                                  double t = 0.0);

    /* This ship's part frame -> renderFrame. Usually the identity. */
    glm::dmat4 renderXform(Frame *renderFrame) const;

    /* frameDt is the painted frame's duration (Game::smoothingDt) for disc spin (#1619);
       haze/time feed the parent body's part environment (#1770). */
    void Draw(const Camera* camera, Frame *renderFrame, double frameDt,
              bool haze, double time);

    // Single place to control the ship. While paused every command is dropped.
    /* step = the tick's simulated duration (Game::tickSim(): one 1/--physics-hz
       tick off rails at any warp, dt * time_accel on rails): fuel flow and the
       throttle ramp scale by it, so both no-op at step == 0 -- pass the real dt. */
    void Command(ShipCmd cmd, bool simActive, double step = 0.0);

    /* The COM velocity. */
    glm::dvec3 GetVel();

protected:
    /* THE CONTROL STATE (#575). Command() is the only thing that writes this from
       input, and the rules it owns -- SAS engage/toggle, the normalized attitude
       demand, the throttle ramp -- are exactly why it is the funnel. The other
       writers each have a name, so a new one is visible rather than merely legal:
         applySlewRequest()    tick.cpp's latched -> engaged copy, once a tick, with its
                               "paused sim engages nothing" gate
         restoreSlewRequest()  a save loading a latched mode: a fact, not a key press
         armRcs()              the armed translation demand, unit: Kerbal::armInput()
                               arms it for a suit (no RCS parts to Command) and
                               Command's own Rcs* cases route through it
         markRcsBurned()       a thruster that actually fired (pods, the suit's jets)
         clearRotCmd()         the per-tick release of the stick and of held KillRot
         clearRcs()            the per-tick release of the translation demand, and of
                               the #1164 precision dim that rides on it
         releaseControl()      handing the ship to another vessel: it releases the
                               demand too, because the per-tick clearRcs() only runs
                               for the ACTIVE ship (#580)
         setPrecisionDim()     #1164: Alt's dim on this hull's RCS authority; public
                               because its writer is the tick's pilot block, and it is
                               released by clearRcs() rather than by a second call site
       Protected, not private, because Kerbal IS-A Vehicle and reuses the rotation and
       RCS laws (eva.h) -- this stops a stranger, not a subclass. Leaving the fields
       public is what cost #424, where three callers re-implemented the toggle rule
       because nothing said they could not. */
    float stick[3] = {0.0f, 0.0f, 0.0f};   // manual demand: roll / pitch / yaw, -1..1
    /* #1164: the precision dim. Holding Alt multiplies RCS AUTHORITY by this for one
       tick, on top of the Systems dials: rcs_thrust_frac * precision_frac caps the
       translation keys in rcsPlan, and the same factor rides each bell's leftover in
       attitudeAuthorityRows() beside rcs_attitude_frac. It multiplies AUTHORITY
       rather than the command because the RCS keys are sign-only -- ShipCmd(RcsNose,
       +1) has no amount to turn down. Per-tick pilot intent like stick[], NOT a
       saved dial: clearRcs() releases it with the translation demand (which is also
       releaseControl()'s handover, #580), and the pilot block re-arms it each tick.
       kPrecisionDim is the depth of the dim: a third, since an approach wants the
       same ring gentler, not off. */
    static constexpr double kPrecisionDim = 1.0 / 3.0;
    double precision_frac = 1.0;
    SlewMode slew = SlewNone;              // ENGAGED this tick -- see slewMode()
    SlewMode slewRequest = SlewNone;       // latched on the Autopilot window
    /* The aim a law named for SlewFree (#606). Per-STATE, not per-tick intent like
       stick[]: it outlives the tick so a law that stops re-stating keeps the last aim,
       exactly as a latched mode keeps running -- and it is saved with the latch, because
       a loaded SlewFree with no vector is a mode that steers nowhere. */
    glm::dvec3 slewFreeDir_ = glm::dvec3(0.0);
    glm::dvec3 rcsDir = glm::dvec3(0.0);   // armed translation demand, unit; 0 = off
    /* The RAW request the keys describe, before it is made a direction: one axis
       each, so holding Nose+Up+Right asks for (1,1,1). rcsDir is armRcs's answer
       to THIS on the ship path -- renormalizing the previous answer instead hands
       the LAST key the full share and shrinks the ones armed before it (#580).
       Same request/answer split as slewRequest above. The suit is not in this pair:
       Kerbal::armInput arms a render-frame direction straight (eva.cpp). */
    glm::dvec3 rcsRequest = glm::dvec3(0.0);
    bool rcsFiring = false;                // burned since this tick's clearRcs()
    void markRcsBurned() { rcsFiring = true; }
    /* Arm the translation demand from the whole request: a direction, never a
       magnitude -- the rating is the thrusters', not the keys'. */
    void armRcs(const glm::dvec3 &bodyDir) {
        assert(std::isfinite(bodyDir.x) && std::isfinite(bodyDir.y)
               && std::isfinite(bodyDir.z) && "RCS demand is a direction");
        const double l = glm::length(bodyDir);
        rcsDir = (l > 1e-9) ? bodyDir * (1.0 / l) : glm::dvec3(0.0);
    }

    /* The throttle, 0..1 (#400 F3). The FIELD has no other writer: the only writes
       go through adjustThrottle() (Command's ThrottleUp/Down -- the player's rate)
       and setThrottle(). The setter is public because two honest writers live outside
       the class -- the save loader and releaseControl() -- but a per-tick writer
       should send ShipCmd(ThrottleSet), because Command's door is also where a
       paused tick writes nothing.
       IT STARTS AT 1.0, not 0: a freshly spawned hull reads full throttle while
       sitting on the pad with nothing burning, so this is a demand and never an
       answer to "is the ship moving under power" -- that one is isThrusting(), and
       #849 is the bug that came from confusing the two. */
    float thruster_util = 1.0;
    /* Did a throttle KEY fire this tick? Per-tick intent, like stick[]: cleared by
       clearThrust() at the top of every tick and set by Command's ThrottleUp/Down.
       Deliberately NOT set by ThrottleSet, which is the law's channel. */
    bool throttleKeyHeld_ = false;

    // Forces/torques straight on the Bullet bodies, reachable only through
    // Command(). Protected: the EVA kerbal reuses the rotation-model helpers.
    void adjustThrottle(float delta);

    /* Once per tick: consumes the fuel and arms the per-thruster thrust
       (applyThrustForce applies it per substep). A thruster that can't consume
       its flow doesn't thrust. Stage gates WHEN it ignites, the fuel group WHAT
       it burns. */
    void ApplyThrust(double step);

    /* Propellers (#1605), asked right after ApplyThrust and for the same tick. Separate because
       nothing is consumed: the EC pool pays watts, and powerTick bills what THIS pass settled. */
    void applyPropellers(double step);

    // --- physical rotation model -------------
    /* The inertia tensor about the COM in world axes (Bullet stores it DIAGONAL
       in the principal frame). O(1). */
    glm::dmat3 getInertia();

    /* The target direction in the ship's frame for the current slew mode; radial
       / normal reference the SOI body. */
    glm::dvec3 slewTargetDir();

    /* What the slew law DEMANDS, N m, for one substep of aligning the nose (local
       +Z) with `dir`: target rate is the braking curve sqrt(2*alpha*E) capped at
       E/(2h), rate change bounded by alpha*h. It does not actuate:
       applyRotationForce sums this with the stick's demand and runs the allocator
       ONCE, because a second trip through it bills the wheels twice (#420). The
       capability comes from the caller's AttitudeAuthority -- one answer per
       substep, shared by the stick and both laws (#594's first half; the [slew]
       trace still builds its own, which is the half still open). */
    glm::dvec3 slewDemand(glm::dvec3 dir, double h, const AttitudeAuthority &auth);

    /* What kill-rot demands for one substep, N m: tau = I * (-w) / h, which the
       allocator bounds against the caller's AttitudeAuthority. Needs the FULL
       inertia tensor, not the world-axis diagonal. */
    glm::dvec3 killRotDemand(double h, const AttitudeAuthority &auth);

public:

    /* #1164: the precision dim, armed by Alt. The tick writes it EVERY tick --
       a dim that outlived the key leaves a hull gentle with nothing held -- and
       nothing else writes it: the Systems dials stay the hull's own setting.
       Read back by [rcs]'s prec= and the Systems window. */
    void setPrecisionDim(bool dim) { precision_frac = dim ? kPrecisionDim : 1.0; }
    double precisionDim() const { return precision_frac; }

    // --- physical rotation model -------------
    glm::dvec3 GetPositionRelTo(const Part *part, Frame *relTo);

    /* The part's full pose (position + orientation) in `relTo`'s frame --
       GetPositionRelTo's sibling for when the axes matter too (the EVA ladder
       law reads a part-local segment through it, #1073). One spelling, same
       frame transform; non-const for the same reason as GetPositionRelTo. */
    void partPoseRelTo(const Part *part, Frame *relTo,
                       glm::dvec3 &pos, glm::dmat3 &rot);

    /* The hull's centre of mass in UNIVERSE-ROOT (star) axes (#687). Every other
       frame math here is local to a body; insolation is the one reading that
       needs the distance to the star, and asking for it through a chain of
       local frames is how it would end up spelled three ways. New callers should
       prefer THIS over hand-composing GetPositionRelTo(star): one spelling. It is
       non-const because get_center_of_mass() is -- a hull's mass distribution is
       mutable (staging, docking, a part burning away), so "where is the middle"
       is a question about a thing that can change. */
    glm::dvec3 GetRootPos();

    /* Re-express the ship's state in newFrame and re-home it (setSoi). */
    void moveToFrame(Frame *newFrame, double t);

    /* The ONE SoI writer: every live (frame, m_parent, journal) change goes
       through here. Which list a Vehicle is in is the owner's business
       (World::vehicles), not touched here -- so an SoI crossing cannot
       invalidate a walk of that list. */
    void setSoi(Frame *newFrame, double t);

    /* Per-tick SOI bookkeeping for THIS ship. */
    void switchFrames(double t);

    /* Write the rail state into the body (once per tick): pose from the conic and
       rail_orient, velocity from rail_vel, spin from rail_omega (#1042). */
    void writeRailPose();

    /* The COM state in `inFrame` -- any frame node. Most callers pass the
       non-rotating node where the trajectory is a Kepler conic; render.cpp also
       passes the body's ROTATING frame for the surface readouts, so this carries
       the whole switch law (old frame's stasis added, new frame's subtracted),
       not just the conic half. */
    void comStateIn(Frame *inFrame, glm::dvec3 &p, glm::dvec3 &v);

    /* A point of this ship (frame coords) in the body's ROTATING frame -- the
       axes terrain, wind and biomes live in. Identity when already there.
       Works from ANY frame, including a building bubble (#850): altitude,
       ground and air reads must go through this, not |com|, because a
       bubble's origin is not the body centre. */
    glm::dvec3 posInBodyRot(const glm::dvec3 &p) const;

    // COM separation in the universe (root) frame: frame-invariant.
    double distanceTo(Vehicle *o);
    /* The same walk, and how fast the gap is changing: rate > 0 means the two
       hulls are separating. Both numbers come from one pair of comStateIn calls
       in the shared root frame, so a caller that wants both does not pay the
       frame walk twice (#937: the proximity pass needs the rate to tell an
       approach from a departure). */
    void gapTo(Vehicle *o, double &dist, double &rate);

    /* The COM's osculating orbit dips into the terrain band (periapsis within
       3 km of the surface). A PERIAPSIS test, not proximity. */
    bool inTerrainBand();

    /* Inside the body's PHYSICAL atmosphere NOW (a density model about sea
       level, drag.h). A visual-only rim does not count. */
    bool inAtmosphere();

    /* Resting on the surface NOW: in the rotating surface frame, near-static in
       it, within a generous band of the analytic terrain. Both are needed:
       either alone calls a hover "landed". */
    bool isGrounded();

    /* Rail-eligible: GROUNDED freezes in the rotating surface frame; anything
       clear of the air coasts on its conic. Periapsis is deliberately NOT a gate
       -- a departure burn can drop it below the surface while the ship is high
       and climbing. railsTick stops a conic at the air/ground instead.
       Virtual because a suit that is hanging on someone else's hull has no park
       of its own: see Kerbal::canRail (#1162). */
    virtual bool canRail();

    /* Park out of the world and coast analytically. False if not rail-eligible. */
    bool goOnRails();

    /* Re-enter physics from rails: rebuild the Bullet state AND re-express it
       into the SoI it now belongs to. The hop rides with the pose because that
       pose is only valid against the frame transforms it was written under: a
       wake that defers it to the per-vehicle loop -- which runs AFTER
       UpdateOrbitRails -- meets a frame that has moved on. Measured on the
       orbital space dock: switching ships there left the woken hull one tick
       behind its own conic, 33 m of station travel at 1x (1981 m/s / 60) and
       3.3 km at warp 100, which the player sees as the neighbouring hull
       jumping diagonally across the station (#1250).
       `t` is the tick the wake belongs to -- the stamp setSoi journals, and one
       tick AHEAD of the tree when the proximity pass calls this before
       UpdateOrbitRails. The epoch that the pose must match is frame->rail_time,
       asserted against rail_epoch inside. */
    void leaveRails(double t);

    /* Per-tick rail advance: propagate the conic, test the END of the advance for
       an SoI boundary, hand off there, refresh the parked transforms. The test
       only sees the endpoint, so a long step can fly past a whole sphere.
       A coast that reaches the air or the ground leaves the rails here, so the
       caller owns the warp drop. */
    RailEnd railAdvance(double t, const double step);

    /* railAdvance plus the hop's EC bill (#647): a railed hull is off the substep
       loop that bills everything else, so this is the only door through which a warp
       spends electricity. Only a hull still on rails when the hop ends is billed --
       the one that handed off to physics is billed by the loop that took it. */
    RailEnd railsTick(double t, const double step);

    /* Re-anchor the rail state on another frame and re-home it (setSoi). Asserts
       that the rail state and BOTH frames share one instant, and that the target
       contains the ship then. */
    void moveToRailFrame(Frame *newFrame, double t);

private:
    /* One loop behind the two ceiling reads: the ignited stages' full-throttle push
       in newtons, exhaust_scale applied. `want == nullptr` counts every engine at full
       weight (what availableThrust() wants); a unit `want` counts each engine only as
       far as its mount and gimbal cone reach toward it (availableAccelAlong). Shared so
       the ceiling a plan sizes a burn with and the ceiling it steers against cannot
       drift apart (#607). */
    double ceilingSum(const glm::dvec3 *want);

    /* The rail state in universe-root axes, for the continuity asserts. */
    void railRootState(glm::dvec3 &p, glm::dvec3 &v) const;

    /* The SoI boundary test, shared by the physics and rails paths. kSoiMargin
       hysteresis stops a loitering ship from flapping. */
    Frame *soiTarget(const glm::dvec3 &posInFrame, bool skipSameBody);
};

struct System;  // system.h defines it

/* The part tree only: parts, edges, controller, fuel links. Does NOT seed the
   tanks, place the ship or enter the world. The catalog must outlive the ship. */
void build_ship_structure(Vehicle *ship, const ShipDef &def, Shader *partsshader);

/* Build a def on a pad: parts, full tanks, the inflated hull bottom on the pad
   top, into the world. `supportMargin` (m) is the surface's collision margin at
   `base`, plus the ship's; 0 if the caller re-places. `supportUp` is the local
   vertical the hull rests against -- the hull's lowest point ALONG THAT
   direction lands on base + margin, so a tilted or horizontal hull rests on
   the right corner (#846), not on its own axis's lowest. */
void build_ship(Vehicle *ship, const ShipDef &def, Shader *partsshader,
                const glm::dvec3 &base, const glm::dmat3 &orient,
                double supportMargin, const glm::dvec3 &supportUp);

/* Starting scenario (a CLI choice). Pad beds are set up in main; orbit beds are
   circular about the home body; ellipse-* and escape-* set their own apsides and
   speed; abs_r pins an ABSOLUTE radius.
   The three fields WITHOUT a default member initializer -- name, dev_only,
   ell_phase -- are the ones a kScenarios row must state (#715): omitting one is
   the only -Wmissing-field-initializers this table can emit (#991). The runtime
   nets are the durable ones -- check_vab_gate() and check_ellipse_beds() ask about
   rows off the table, and spawn_vehicle() asserts what a row must mean. */
struct ScenarioDef {
    const char *name;
    /* Dev-only beds stay out of the VAB dropdown unless --dev-scenarios. The name
       resolves either way: this gates the picker, not the scenario. WRITE IT ON
       EVERY ROW (#715): it has NO default member initializer on purpose, so a row
       that omits it -- handing a dev bed to the player -- is the warning this struct
       still emits. check_vab_gate() is the net. */
    bool dev_only;
    bool on_pad = false;
    double alt_frac = 0.0; // circular: fraction of the near-body shell (rot SOI -
                           // TerrainBody::seaLevelRadius()), or of the atmosphere
                           // top if atmo_frac
    bool polar = false;
    int ell_phase;   // -1: circular; 0: periapsis; 1: apoapsis; 2: 90 deg.
                     // Deliberately no default: 0 is periapsis, not circular, so
                     // an omitted one is a wrong bed rather than a plain one.
    double peri_alt = 0.0; // ellipse: periapsis ABOVE MEAN SEA LEVEL (m), i.e. a
                           // radius minus TerrainBody::seaLevelRadius() (#404)
    double apo_alt = 0.0;  // ellipse: apoapsis above mean sea level (m)
    double esc_frac = 0.0; // escape: launch speed in local escape velocities (0 = not escape)
    double abs_r = 0.0;    // > 0: absolute circular-orbit radius from the body
                           // centre (m), overriding alt_frac
    bool atmo_frac = false; // alt_frac scales the atmosphere top() instead, so
                     // the flying beds land in their science band
    /* Which plane a non-polar orbit bed sits in (#182). False (default) is the
       body's RAIL plane, where its system-file rails live; true is its EQUATOR. */
    bool eq_plane = false;
    /* Circular beds only: the bed's speed as a fraction of circular speed
       MEASURED IN THE RESOLVED FRAME, so on a body's rotational frame it is a
       fraction of AIRSPEED -- applying the fraction to the INERTIAL circular speed
       instead leaves Kerbin's slow bed with 16 m/s of air: a drop, not a start.
       0 (default) = circular, which is what makes an in-atmosphere bed hold its
       altitude band with no lift at all (#99) -- and why every flying bed enters at
       km/s, a re-entry slam. A slow fraction instead starts level, in air, at a
       fraction of that body's orbital speed: scale-free, never escape anywhere, but
       above stall on a thick atmosphere and under it on a thin one. Which body to
       spawn over is the dev's call (#451). It ignores the ship: lift is the ship's
       problem. */
    double speed_frac = 0.0;
    /* Circular beds only, INSTEAD of speed_frac: the bed's AIR-RELATIVE speed set by
       the AIRFRAME's lift rather than the body's gravity (#693). The authored number
       is a LOAD -- q / g [kg/m^2] -- and the bed's dynamic pressure is
       load x airGravity(body, alt), so the speed is sqrt(2 q / rho(alt)).
       Why a LOAD and not a q: a wing's trim condition is q = m g/(S CL), so q
       carries the PLANET's g and only q/g is the airframe's own number; one authored
       q would be right near Kerbin and off by g_body/9.81 everywhere. A gravity
       fraction cannot do this either: it survives neither an air-profile change
       (#686) nor a bed-height change (#682). Height invariance is only true SUBSONIC
       (liftSlopeMach and waveCd bite past M ~1). Still a bed, not a flight computer:
       the load belongs to ONE reference hull, and a hull-derived load needs a trim
       AoA no code has yet (#569). Needs air at the bed radius; a body without it
       refuses rather than dividing by zero. */
    double speed_load = 0.0;
    /* NB: there is deliberately no authored angle of attack here. A bed is a
       position + velocity, and a stable hull rotates to its own zero-moment AoA
       inside a second (#569 measured: an 8 deg tip is gone by t=2 s). What decides
       trim is the airframe's incidence or trim, not the bed's spawn attitude. The
       Spawn line prints the launch AoA anyway: it reads 0.0 BY CONSTRUCTION
       (faceAlong points the nose along the velocity), so it is a canary for wind
       or for a bed that does author an attitude, never a trim readout. */
};

/* Look up a scenario by name; throws if unknown. */
const ScenarioDef *scenario_by_name(const std::string &name);

/* Empty when this bed can be used on this body, or the reason it cannot (#693).
   Two front doors ask it: the --startship entry parse and the VAB launch. Both must
   ask BEFORE anything is built or placed, because the alternative is a throw from
   spawn_vehicle arriving in an imgui handler -- a SIGABRT and a lost game (#291).
   `alt_m` is the altitude an air bed was asked for (#817), kNoCoord when the bed
   takes the height its scenario authors: a load-keyed bed needs air AT the height
   it flies at, so the asked number belongs in the question. */
std::string bed_refusal(const ScenarioDef &sc, const TerrainBody &home,
                        double alt_m = kNoCoord);

// Enumerate the scenario table (the VAB dropdown); index < scenario_count().
size_t scenario_count();
const char *scenario_name_at(size_t i);
bool scenario_dev_only_at(size_t i);

// Nose (local +Z) along `dir`; roll axis = the axis most orthogonal to it.
glm::dmat3 faceAlong(const glm::dvec3 &dir);

/* Same, but the ship's +Y takes `up_ref` (projected out of `dir`) instead of a
   picked axis. `up_ref` must not be parallel to `dir` -- asserted. Use this
   whenever the roll means something: the axis pick above is DISCRETE, so a
   degree or two of tilt in `dir` can flip it a full 90 deg (#451). */
glm::dmat3 faceAlong(const glm::dvec3 &dir, const glm::dvec3 &up_ref);

/* An asked bed aim (#1220, SpawnPlace). Two pure steps, so the geometry can be
   pinned without a world to spawn into:
   bedNoseDir turns a compass heading and a horizon pitch into a unit direction in
   the SAME axes its up/east/north basis is given in (the body's rotating frame --
   equirect.h owns that basis). Straight up (|pitch| = 90) is legal and asks for no
   heading at all.
   bedHullTurns then turns an attitude the caller already has by yaw about the hull's
   +Y (up), bank about its +Z (nose) and incidence about its +X (the wing span), in
   that order and multiplied on the RIGHT -- body-frame turns, so none of them tilts
   the flight path, and the incidence lands about the span in its FINAL attitude,
   which is the axis drag.h measures alpha about. A yaw alone buys sideslip (Beta);
   the +X turn is the one that buys the angle of attack (#1223). */
glm::dvec3 bedNoseDir(const glm::dvec3 &up, const glm::dvec3 &east,
                      const glm::dvec3 &north, double heading_deg, double pitch_deg);
/* An aimed bed's attitude: nose along `nose`, roll named by the local up where it can be,
   and by the horizon bearing `heading_deg` points at where it cannot (straight up or
   down). Identical to faceAlong(nose, up) for any aim short of vertical -- see the comment
   at its definition, which is also why there is no threshold on the caller. */
glm::dmat3 bedAttitude(const glm::dvec3 &nose, const glm::dvec3 &up,
                       const glm::dvec3 &east, const glm::dvec3 &north,
                       double heading_deg);
glm::dmat3 bedHullTurns(const glm::dmat3 &att, double roll_deg, double yaw_deg,
                        double aoa_deg);
/* The azimuth of a velocity the caller already has, in the same basis bedNoseDir aims
   in [deg, -180..180]. spawn_vehicle uses it when pitch= is asked without heading=:
   the ask lifts the bed's own path, so its azimuth is inherited rather than defaulted
   to north. */
double bedPathAzimuth(const glm::dvec3 &air, const glm::dvec3 &up,
                      const glm::dvec3 &east, const glm::dvec3 &north);

/* slot_offset (m): lateral separation for ships sharing an orbit bed, along the
   binormal so each orbit keeps its shape. Pads ignore it.
   `place` (nullable): a map point the bed must pass over; null = the bed's own
   geometry. Only the start-ship path fills one -- see SpawnPlace. */
void spawn_vehicle(Vehicle *ship, const ScenarioDef &sc, TerrainBody *home,
                   System &sys, double slot_offset, double t,
                   const SpawnPlace *place = nullptr);

/* Turn a circular bed so it passes over a surface direction, changing its plane as
   little as it can. All three arguments are WORLD axes unit vectors: `rhat` the bed's
   position direction, `vhat` its velocity direction (so the plane normal is
   rhat x vhat), `want` the surface direction to fly over.
   Two moves, each the smallest available: the plane tilts by exactly the angle
   between itself and `want` -- reported in `tilt_deg`, 0 when the bed already
   reaches that latitude -- then the bed turns within the tilted plane until its
   position direction IS `want`. The return value is where the velocity direction
   goes under the same two turns, so the bed is still a circular bed of the same
   radius and speed, in the tilted plane, with a prograde heading in it.
   A point over the bed's own pole has no node line to tilt about: there the plane
   turns 90 deg about `rhat`, which keeps the meridian the bed already sat in.
   Degenerate input (rhat parallel vhat, or a non-unit vector) is a caller bug --
   asserted, not returned. Pure, so tests/test_scenarios.cpp can pin it by hand. */
glm::dvec3 bedTurnTo(double &tilt_deg, const glm::dvec3 &rhat,
                     const glm::dvec3 &vhat, const glm::dvec3 &want);

struct Game;   // game.h: the parts catalog, the part shader, the star, the roster

/* A name made unique against every live vehicle: first use keeps the bare name,
   later ones get " #2", " #3" .. Names are display text -- the save keys a
   vehicle by its slug (#266), so a clash no longer mis-resolves a load. Worth
   preventing anyway: the ship list, the tracking window, toasts and the
   [undock] line all show names, and two ships called 'racer' are unreadable
   there. Name-keyed resolution also still lives in the transfer planner, which
   looks a --transfer-target up by display name (transferplanner.cpp) -- a clash
   there does pick the wrong vessel, so this dedup is not only cosmetic.

   `roster` (nullable) additionally reserves the kerbals' names. A kerbal's
   display name IS its roster name and is never deduped, so without this a ship
   could be named 'Ash' while a kerbal named 'Ash' flies. */
std::string dedupVehicleName(const std::vector<Vehicle *> &vehicles,
                             const std::string &base,
                             const CrewRoster *roster = nullptr);

/* The fleet's consumables hash (#1685 M2b): ships in vehicles order -- which IS
   slug order (slug(i)="v"+i) -- parts in build order, mixed by mixContent. Two
   scripted runs of one segment land on the same uint64_t. */
uint64_t fleetConsumablesHash(const std::vector<Vehicle *> &vehicles);

/* --- bringing a vehicle into the world -------------------------------------
   place_vehicle_def builds the vehicle and World::vehicles adopts it. The
   journal is stamped with Game::time. `site`: the pad to stand on (on_pad
   scenarios); nullptr -> the body's default site, its first VAB_LAUNCH_PAD.
   `asked_heading_deg` yaws a pad hull off the heading its site authors (#1520),
   so a bed measures a pose it asked for rather than one it borrows from
   scenery. NaN = inherit the site.
   Scenario is NOT applied -- spawn_vehicle is the caller's job. */
Vehicle *place_vehicle_def(Game &g, const ShipDef &def, const std::string &defPath,
                           const std::string &wantName, TerrainBody *hb,
                           const ScenarioDef *sc,
                           const StaticBuilding *site = nullptr,
                           double asked_heading_deg = kNoCoord);

/* Register an out-of-band vehicle; its builder already placed it, so it takes
   no orbit slot. */
void add_vehicle(Game &g, Vehicle *v, TerrainBody *home, const ScenarioDef *sc);

/* Apply every vehicle's scenario (the startup spawn_vehicle pass). */
void apply_scenarios(Game &g);

/* Build the --startship / --startships-file entries. Returns the first vehicle
   built (the natural active one), nullptr if empty. */
Vehicle *build_start_vehicles(Game &g, const std::vector<DebugStartShip> &entries);

/* --- the home pad's crew pool ----------------------------------------------
   The pool is the cast: launch takes, recover returns, death does not. A suit
   standing on the pad is a Part with no container and no vehicle (part.h). */

// The pad unassigned kerbals stand on (the body's default VAB_LAUNCH_PAD).
StaticBuilding *homeCrewPad(const System &sys);

// Take a suit from the home pad (nullptr if the pool is empty). Caller owns it.
Part *takeCrew(System &sys);

/* Take ONE named kerbal off the home pad by roster id (nullptr if nobody
   standing there wears that id). The VAB's seat assignments name people, so
   the pad is searched rather than served FIFO. Caller owns the result. */
Part *takeCrewById(System &sys, uint64_t profileId);

// Park a suit back on the home pad (recover). Takes ownership.
void returnCrew(System &sys, Part *suit);

/* Fill one seat of `ship` (part). False if the part is no capsule or the pad
   has no kerbal left -- an empty seat is a legal state, not a failure. The
   occupant is a suit Part parked in the capsule (part.h); no Kerbal vehicle
   exists until someone goes EVA.
   `suit` = the person to park (nullptr: draw FIFO from the pad);
   `slot` = which seat (0-based; -1 = the first free one). */
bool fill_seat(Vehicle *ship, size_t part, System &sys,
               Part *suit = nullptr, int slot = -1);

/* Every seat of every capsule part of `ship`, drawn FIFO from the home pad's
   crew pool: a 3-berth capsule launches with three people while the pad can
   supply them, and the rest fly empty once it cannot. */
void spawn_crew(Vehicle *ship, System &sys);

/* --radial-test spin diagnostics: rotational state + tidal torque. */
void spin_log(Vehicle *ship, double time);

/* --mass-log: one line per VEHICLE, so a fleet's mass can be added up. The
   active ship alone cannot: a decoupler hands its subtree to a NEW Vehicle
   (extractSubtreeAsShip), so unless that survivor prints its own mass there is
   no way to check a split moved the mass it moved (#367). */
void mass_log(Vehicle *ship, double time);

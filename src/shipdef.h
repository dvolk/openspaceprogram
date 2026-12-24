#pragma once

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <glm/glm.hpp>
#include <nlohmann/json.hpp>

#include "equirect.h"  // kNoCoord (DebugStartShip's optional lat/lon pair)
#include "science.h"   // ExpStorage (PartDef.experiment_storage) + the science helpers

/* Ship/part data model: the JSON-backed description of what a ship is made of.
   GL-free, so the parse/validate path is unit-testable headless. Behavior is
   field-driven (optional-field presence, not the type label). */

/* The largest stage number a ship file or a save may ask for. An authoring bound,
   not a physics or cost limit: a number outside the ship's own sequence rewrites
   how flight runs -- the stage counter starts at the highest stage any part
   carries, so an outlier becomes the top of the sequence and producedThrust()
   cuts every engine below the counter until it grinds down to them. The VAB
   stage box clamps to this so the editor cannot create what the loaders refuse. */
inline constexpr int kMaxStage = 10000;

/* A switchable part function (#1554): one bit in the switched-off set that ShipPart and
   Part carry, a set bit meaning the player left it OFF. v1 wires an engine's thrust and
   gimbal; docs/parts.md is the checklist for adding the next one to every carrier at once. */
enum PartFunc : uint32_t {
    kFuncThrust = 1u << 0,   // the engine pushes, and asks for propellant to do it
    kFuncVector = 1u << 1,   // the engine's gimbal steers (TVC)
};

/* The bit convention for the switched-off set above, shared by Part (part.h), ShipPart
   and BuildPart so the three cannot drift about which way a switch reads. */
inline bool funcSwitchedOn(uint32_t funcsOff, PartFunc f) {
    return (funcsOff & static_cast<uint32_t>(f)) == 0;
}
inline void funcSwitch(uint32_t &funcsOff, PartFunc f, bool on) {
    if(on) { funcsOff &= ~static_cast<uint32_t>(f); }
    else   { funcsOff |= static_cast<uint32_t>(f); }
}

/* How much punishment a part has taken: 0 = broken, and a broken part runs nothing
   whatever the switches say. An int so the part window can print it and #1553 can
   subtract without float drift. A file that omits it means an undamaged part. */
inline constexpr int kPartHealthFull = 100;
inline int clampPartHealth(int h) {
    return h < 0 ? 0 : (h > kPartHealthFull ? kPartHealthFull : h);
}

enum class ResourceType {
    Hydrogen,
    LOX,
    EC,
    Oxygen,
    Water,
    Food,
    Hydrazine,   // monopropellant (the EVA kerbal's RCS suit)
    JetFuel,     // the onboard fuel of an air-breathing jet
    Num
};

/* What each resource IS called, and whether it weighs anything -- one row per
   ResourceType (#334). Four vocabularies survive on purpose: a window's bar, a
   log line, a quantity's unit, and the spelling res/data/parts.json keys by
   ('fileKey'; a save stores fuel positionally). The asserts below are what make
   the table safe to edit: row count, enum order and distinct file keys are
   compile-time facts. hasMass is the other one-fact-per-type column -- EC is
   stored energy, so every mass sum asks the table instead of naming EC. */
struct ResourceInfo {
    ResourceType type;      // which enum value this row describes
    const char *label;      // what a window's row says
    const char *unit;       // what a quantity of it is measured in
    const char *shortName;  // what a log line says
    const char *fileKey;    // what res/data/parts.json calls it
    bool hasMass;
};
inline constexpr ResourceInfo kResources[] = {
    { ResourceType::Hydrogen,  "Hydrogen",        "kg", "H2",   "hydrogen",  true  },
    { ResourceType::LOX,       "LOX",             "kg", "LOX",  "lox",       true  },
    { ResourceType::EC,        "Electric charge", "Wh", "EC",   "ec",        false },
    { ResourceType::Oxygen,    "Oxygen",          "kg", "O2",   "oxygen",    true  },
    { ResourceType::Water,     "Water",           "kg", "H2O",  "water",     true  },
    { ResourceType::Food,      "Food",            "kg", "food", "food",      true  },
    { ResourceType::Hydrazine, "Hydrazine",       "kg", "N2H4", "hydrazine", true  },
    { ResourceType::JetFuel,   "Jet fuel",        "kg", "JF",   "jetfuel",   true  },
};
static_assert(sizeof(kResources) / sizeof(kResources[0])
              == (int)ResourceType::Num, "one spelling row per ResourceType");

/* Counting rows is not enough: a row added in the wrong place shifts every name
   AND the mass rule one type over (LOX would become massless), and two rows
   sharing a file key make one type unparsable -- resource_index_from_string
   takes the first match. Both are cheap to refuse. */
static_assert([] {
    for(int i = 0; i < (int)ResourceType::Num; i++) {
        if(kResources[i].type != (ResourceType)i) { return false; }
        for(int j = i + 1; j < (int)ResourceType::Num; j++) {
            if(std::string_view(kResources[i].fileKey)
               == std::string_view(kResources[j].fileKey)) { return false; }
        }
    }
    return true;
}(), "kResources rows must follow enum order, with a distinct fileKey each");

/* Bounds-checked on purpose: indexing off the end of the table is worse than a
   typo'd label. */
inline const ResourceInfo &resourceInfo(ResourceType t) {
    const int i = (int)t;
    assert(i >= 0 && i < (int)ResourceType::Num);
    return kResources[i];
}
inline const char *resourceLabel(ResourceType t) { return resourceInfo(t).label; }
inline const char *resourceUnit(ResourceType t) { return resourceInfo(t).unit; }
inline const char *resourceShort(ResourceType t) { return resourceInfo(t).shortName; }
inline const char *resourceFileKey(ResourceType t) { return resourceInfo(t).fileKey; }
inline bool resourceHasMass(ResourceType t) { return resourceInfo(t).hasMass; }

/* Only what a part HOLDS. Capacity is not per-part state: nothing mutates it and
   the save format has no field for it, so it lives on the PartDef and
   Part::capacityOf() reads it (#383). Keeping a copy cost 64 bytes per part and,
   at double, rounded drainEC's `have - share` straight back to `have` -- the
   ship never lost charge (#379). */
struct ResourceContent {
    double current[(int)ResourceType::Num];

    ResourceContent() {
        for(int i = 0; i < (int)ResourceType::Num; i++) { current[i] = 0; }
    }
};

/* The steering axis a control surface acts on (one only). The moment still comes
   from the surface's OFFSET from the COM. */
enum class ControlAxis { Pitch, Yaw, Roll };

/* Per-axis steering parameters. Pure (no glm) so tests can pin the mapping.
   aboutAxis is a SHIP axis only, and since #426 NOT a promise about which key
   turns the hull: what it decides is the COMMAND SENSE -- controlDeflectionSign
   measures the surface's leverage about it, and a surface that levers nothing
   about its own authored axis is uncommandable (#495). The force follows the
   surface's own normal and mesh span (#453), so nothing per-axis lives here. */
struct ControlAxisParams {
    int aboutAxis = -1;
    double targetSign = -1.0;
};
inline ControlAxisParams controlAxisParams(ControlAxis axis) {
    ControlAxisParams p;
    switch(axis) {
        case ControlAxis::Pitch: p.aboutAxis = 0; p.targetSign = -1.0; break;
        case ControlAxis::Yaw:   p.aboutAxis = 1; p.targetSign = -1.0; break;
        case ControlAxis::Roll:  p.aboutAxis = 2; p.targetSign = +1.0; break;
    }
    return p;
}
inline const char *controlAxisName(ControlAxis axis) {
    switch(axis) {
        case ControlAxis::Pitch: return "pitch";
        case ControlAxis::Yaw:   return "yaw";
        case ControlAxis::Roll:  return "roll";
    }
    return "?";
}

/* A named attachment node on a part (KSP-style stack node). Two nodes mate when
   their world directions are anti-parallel and their positions coincide. */
struct Node {
    std::string id;
    glm::dvec3 pos;
    glm::dvec3 dir;
    /* true -> the part's surface-attach node: a surface edge places THIS node at
       a contact point on the parent, with `dir` pointing inward. At most one. */
    bool surface = false;
};

/* One part TYPE (a catalog entry; ship defs reference it by name). Behavior comes
   from the optional fields, which combine freely. */
struct PartDef {
    std::string name;
    std::string type;         // free-form label (display only)
    std::string display_name; // human-readable name (display only); empty -> fall back to name
    std::string mesh;     // subpath under res/
    std::string texture;  // subpath under res/
    /* Engine shroud (optional): an open-cylinder wrap drawn over the part when a
       child sits on its exhaust face. Both fields must be set together. */
    std::string shroud;          // shroud mesh subpath under res/
    std::string shroud_texture;  // shroud texture subpath under res/
    /* Landing-strut sleeve (optional): the exposed rod of an oleo (#1302). The
       strut mesh is drawn TRANSLATED down its strut axis by the spare stroke, and
       the authored mesh top IS its mount face, so the slide leaves air between
       hull and strut; Vehicle::Draw hangs this mesh (a unit post, z 0..1) from the
       surface node down to the mesh top, scaled to the slide. Both fields set
       together; no sleeve keeps the old pose. */
    std::string sleeve;
    std::string sleeve_texture;
    /* Surface finish (#1772): named table in shipdef.cpp; "paint" is the default. */
    float roughness = 0.55f;
    float metal = 0.0f;
    double mass;          // kg

    /* Physical size [m]; the .obj is authored to match (origin centered,
       +Z = stack axis); defaults are the legacy 2 m cube. These describe a
       CYLINDER -- what the stack ports are minted from. For a plate they are
       not its shape: a wing's radius says where a bolt sits, not the surface
       (#457). */
    double radius;
    double height;

    /* The mesh's OWN bounding box in the part's local frame, read off the mesh
       file at catalog parse; anything asking where this part's surface is reads
       this rather than the cylinder above. Derived from the .obj's `v` lines --
       the same corners geom_fingerprint hashes (#1182) and the vertices
       physics.cpp hands Bullet, so this IS the hull's box before Bullet's
       collision margin. Missing mesh -> has_mesh_extents false, helpers fall
       back to the authored size. Symmetrised about the part origin (catalog
       meshes are centred to <1e-6 m, pinned in tests/test_shipload.cpp). */
    glm::dvec3 mesh_min = glm::dvec3(0.0);
    glm::dvec3 mesh_max = glm::dvec3(0.0);
    bool has_mesh_extents = false;

    /* The DISTINCT corners themselves, same part-local frame and scan order as
       mesh.cpp hands Bullet to convex-hull (#1108). The box above cannot be
       projected -- the lie the VAB's hull-lift estimate paid -- and drag.h's
       projectHull hulls the PROJECTED points, so a vertex SET is all a
       build-time silhouette needs. */
    std::vector<glm::dvec3> mesh_verts;

    /* Half-extent of the mesh across the stack axis, per side. A surface attach
       puts its contact on the ELLIPSE these two bound: identical to the authored
       cylinder when the parent is round, and honest at a plate's tip AND its
       face instead of half a span out in the air. */
    void meshHalfSpan(double &hx, double &hy) const {
        if(!has_mesh_extents) { hx = radius; hy = radius; return; }
        hx = std::max(std::fabs(mesh_min.x), std::fabs(mesh_max.x));
        hy = std::max(std::fabs(mesh_min.y), std::fabs(mesh_max.y));
    }

    /* Half the widest extent across the stack axis -- a wing's SPAN, whatever
       axis its planform is authored along (drag.h inducedCd, #462). The authored
       radius only happens to match today because every wing in this catalog is
       authored with its span along X. */
    double meshSpanHalf() const {
        double hx, hy;
        meshHalfSpan(hx, hy);
        return std::max(hx, hy);
    }

    /* Half-extent along the stack axis: the top of the actual mesh, which is
       where a surface contact at height `z` stops being on the part. */
    double meshHalfLength() const {
        if(!has_mesh_extents) { return height / 2.0; }
        return std::max(std::fabs(mesh_min.z), std::fabs(mesh_max.z));
    }

    /* Which part-frame axis is a SURFACE part's plate NORMAL: the thinner of the two
       axes across the stack axis. The chord is authored along +Z for every shipped
       wing and fin (mesh Z = chord, X = span, Y = thickness), so the normal is always
       X or Y here. A surface authored with its thickness along Z is not a plate in
       this convention and simply reads as the pre-#559 over-charge. */
    int meshNormalAxis() const {
        double hx, hy;
        meshHalfSpan(hx, hy);
        return (hx <= hy) ? 0 : 1;
    }

    /* The plate's own EDGE area, thickness x chord, off the same mesh box: a
       surface turned spanwise to the flow presents this and nothing else (#559).
       No mesh -> the authored cylinder's box: an honest fallback (the old
       over-charge) rather than an invisible zero-area plate. */
    double meshEdgeArea() const {
        return meshThickness() * (2.0 * meshHalfLength());
    }

    /* The plate's THICKNESS off the same box: the thinner of the two axes across the
       stack axis. chord x thickness is the edge area above; this is the half of it a
       2-D SECTION law needs (drag.h::waveCd, #543 A5b). */
    double meshThickness() const {
        double hx, hy;
        meshHalfSpan(hx, hy);
        return 2.0 * std::min(hx, hy);
    }

    /* The section's thickness-to-chord ratio, the number Ackeret wave drag wants.
       A def with NO mesh falls back to the authored cylinder's box, so its ratio
       is 2 x radius / height -- >= 1 for the plate defs this exists for; drag.h
       caps that rather than trusting linear theory with it. */
    double meshThicknessToChord() const {
        const double chord = 2.0 * meshHalfLength();
        return (chord > 0.0) ? meshThickness() / chord : 0.0;
    }

    /* Which part-frame axis a SURFACE part's planform runs along: the WIDER of the
       two axes across the stack axis (the complement of meshNormalAxis). Every
       shipped wing and fin authors span along X, but a plate authored along Y is
       legal and #556's grouping must read its span where it actually is. A part
       with no mesh is squarish, and X is as good an answer as any -- it is the
       convention the rest of the catalogue uses. */
    int meshSpanAxis() const {
        double hx, hy;
        meshHalfSpan(hx, hy);
        return (hx >= hy) ? 0 : 1;
    }

    /* Attachment nodes. Empty -> load_parts_catalog synthesizes them from the
       size above. */
    std::vector<Node> nodes;

    /* What this part's SHAPE was, hashed: mesh corner positions, radius, height
       and the attach nodes (partGeomFingerprint). load_parts_catalog fills it and
       nothing writes it afterwards. A save records it per part (#456): a save
       keeps SOLVED poses, so if any of this moves the rebuilt ship is not the
       one that was flown. 0 = no body to shape (a virtual fuel_link def); an
       absent save key is its own thing -- an empty string, "we do not know". */
    uint64_t geom_fingerprint = 0;

    const Node *findNode(const std::string &id) const {
        for(size_t i = 0; i < nodes.size(); i++) {
            if(nodes[i].id == id) { return &nodes[i]; }
        }
        return nullptr;
    }

    const Node *findSurfaceNode() const {
        for(size_t i = 0; i < nodes.size(); i++) {
            if(nodes[i].surface) { return &nodes[i]; }
        }
        return nullptr;
    }

    /* Default nodes from the size when `nodes` is empty: top/bottom faces plus a
       side surface node. */
    void synthesizeNodes() {
        if(!nodes.empty()) { return; }
        Node top;
        top.id  = "top";
        top.pos = glm::dvec3(0.0, 0.0,  height / 2.0);
        top.dir = glm::dvec3(0.0, 0.0, 1.0);
        Node bottom;
        bottom.id  = "bottom";
        bottom.pos = glm::dvec3(0.0, 0.0, -height / 2.0);
        bottom.dir = glm::dvec3(0.0, 0.0, -1.0);
        Node srf;
        srf.id      = "srf";
        srf.pos     = glm::dvec3(-radius, 0.0, 0.0);
        srf.dir     = glm::dvec3(-1.0, 0.0, 0.0);
        srf.surface = true;
        nodes.push_back(top);
        nodes.push_back(bottom);
        nodes.push_back(srf);
    }

    double torque;            // N m; > 0 -> contributes as a reaction wheel
    /* How many drums that rating is spread over, and so how many LINES the
       housing levers (AttitudeAuthority::wheels, #576, #593): 1 = a single drum
       along the part's +Z; 3 = an orthogonal triad, one drum per axis at
       `torque` each, covering three lines whatever the mount does. A count
       other than 1 or 3 is a layout this model cannot place (2 would not say
       WHICH two axes), so the loaders refuse it. */
    int wheel_axes = 1;
    std::vector<double> propellant_rate; // kg/s per ResourceType at full throttle;
                              // all-zero -> not a thruster
    double exhaust_velocity;  // m/s; with propellant_rate -> thruster. For a JET
                              // this is the REAL exhaust velocity (drag.h jetThrust).
    /* Air-breathing modifier on a thruster (drag.h jetThrust): burns jet fuel
       against FREE air. Ignored unless also a thruster. */
    bool jet;
    double jet_fan_thrust;    // N; static (fan) thrust at the RATED INTAKE (1.225
                              // kg/m3, constants.h) -- the VTOL floor. Not "sea level":
                              // a body's own sea level is not the rating (#630).
    double jet_intake_area;   // m^2; effective intake/capture area (the ram term)
    /* A PROPELLER (#1605): drag.h propeller(), paid by shaft watts instead of a burn. None
       of the three numbers asks what the air is MADE OF, which is the point: a sky with no
       oxidizer is a hole in a jet and a runway for this. Needs EC to pay the shaft. */
    bool propeller = false;
    double prop_thrust = 0.0;       // N; static push in RATED air (kAirSeaLevelDensity)
    double prop_shaft_power = 0.0;  // W; what the shaft can turn
    double prop_area = 0.0;         // m^2; swept disc
    double rcs_thrust;        // N; > 0 -> RCS translation authority (hydrazine mono).
                              // Rated thrust PER ACTUATOR (per bell). A rating with
                              // no rcs_nozzles is refused at load (#1120).
    /* Nozzle BELL (exhaust-ray) directions in the part's LOCAL frame,
       unit-normalized (src/rcs.h allocator, #428): a bell throws gas along its
       dir and the ship is pushed OPPOSITE it, so dirs are NOT force directions.
       Bells face out of the pod's faces; a 5-direction box omits its mount face
       (for a surface-mounted part, the SURFACE NODE's side). An RCS-rated part
       AUTHORS its bells -- the loader refuses a rating with none (#1120); an
       empty list used to mean a magical omnidirectional pod, inventing hardware
       no author placed. */
    std::vector<glm::dvec3> rcs_nozzles;
    /* The ONE nozzle enumeration (parsed order capped at kMaxRcsNozzles):
       the sim builds its allocator columns in this order and render draws a
       plume per slot off Part::rcsFired, so a plume always lands on a nozzle
       that fired. kMaxRcsNozzles is the authoring cap, not a count a part
       gets for free. */
    static constexpr size_t kMaxRcsNozzles = 6;  // == sizeof Part::rcsFired
    size_t rcsNozzleCount() const { return rcs_nozzles.size(); }
    glm::dvec3 rcsNozzleDir(size_t i) const {
        assert(i < rcsNozzleCount());
        return rcs_nozzles[i];
    }
    /* Engine gimbal / TVC (src/gimbal.h): the nozzle may swing +/-gimbal_max
       (rad) at gimbal_rate (rad/s). gimbal_max = 0 -> the thrust line stays
       locked to the part's +Z. */
    double gimbal_max;
    double gimbal_rate;
    /* Electrical (KSP-style EC), independent of each other:
       power_draw (W) > 0           -> draws EC only while ACTIVE (reaction wheel);
       power_draw_constant (W) > 0  -> draws EC ALL THE TIME (capsule life support);
       power_gen (W) > 0            -> a constant EC source (an RTG);
       capacity[EC] > 0             -> a battery. */
    double power_draw;
    double power_draw_constant;
    double power_gen;
    /* Solar (#1050): collecting area [m^2] of a panel's lit face, which is the part's own
       +X (the face opposite its surface mount). The watts are NOT authored: they are
       flux x this x cos(+X, to_sun), zeroed by the hull's shadow record. */
    double solar_area;
    /* What the cells make of the light the face catches, 0..1 (#1455). Flat silicon is about
       0.3; concentrating light onto a panel is more area, not an efficiency over 1. */
    double solar_eff;
    /* The TERMS of a hull's electrical balance, defined once here (#644). The VAB sums
       these over the assembly on the buildPower() row and Vehicle::powerTick() sums the
       same ones over the live parts, so what a part costs or makes has one spelling
       (#575's one-owner rule: two spellings of a term is how a readout starts lying).
       Which parts are on the hull, the EC gate and what the drums actually bill stay
       the sim's.
       The ACTIVE term carries the gate the bill uses rather than the raw field: a housing
       bills when it IS a wheel (`torque > 0`, the same test Part::isWheel() asks), not
       whenever someone happened to author a watt figure. That is what makes a command
       pod's built-in drums count exactly like a bought wheel block (#596), and what keeps
       a part with a stray power_draw on no drum off the bill. */
    double powerGenW() const { return power_gen; }
    /* Deliberately NOT a watt accessor: buildPower() sums watts on the pad, and a panel's
       watts need a sky. It reports the aperture; Vehicle::syncInsolation() mints the W. */
    double solarAreaM2() const { return solar_area; }
    /* Cells, not geometry (#1455): 1.0 stays honest for a part that authors an aperture
       and no cell term, which is every part but the panel. */
    double solarEff() const { return solar_eff; }
    double powerConstW() const { return power_draw_constant; }
    double powerActiveW() const { return torque > 0.0 ? power_draw : 0.0; }
    /* capacity[EC] is watt-hours, not kilograms (see the capacity note below). */
    double batteryWh() const { return capacity[(int)ResourceType::EC]; }
    /* Per ResourceType: kilograms for every resource EXCEPT capacity[EC], which is
       watt-hours -- Vehicle prints `capacity=%.1fWh` and partLoadMass skips EC as
       massless energy. Worth spelling out because the loader's error messages quoted
       "(kg)" for a battery until #496's review noticed. > 0 -> propellant tank. */
    /* DOUBLE, like the contents it bounds (ResourceContent::current went double in
       #379). Keeping this float was not just a lost byte: JSON cannot carry an infinity
       (nlohmann refuses 1e999 and the NaN/Infinity literals), but (float)1e308 IS one, so
       a legal number narrowed into +inf at the store, loaded past the >= 0 and total > 0
       checks, and made every pro-rata fuel share nan downstream (#530). */
    std::vector<double> capacity;

    /* > 0 -> a capsule. The occupant's mass is DERIVED (Part::effectiveMass). */
    int crew_capacity;

    /* > 0 -> a container (Part::isContainer). */
    int inventory_capacity;

    /* The experiment family this part runs; empty -> not a science part. */
    std::string experiment_family;

    /* How this part stores findings: None -> nothing; Instrument -> 1 of its own
       family; Courier -> 1 per family (a kerbal's suit); Container -> unlimited. */
    ExpStorage experiment_storage = ExpStorage::None;

    /* true -> a decoupler: when the stage counter reaches this part's stage, it
       and its child-side subtree are dropped. */
    bool decoupler;

    /* true -> a docking port: an end face that locks to another port, joining two
       ships into one rigid body. A fuel barrier by definition. */
    bool docking_port;

    /* true -> propellant does NOT flow across this part (splits fuel groups);
       decouplers and docking ports are ones. */
    bool fuel_barrier;

    /* true -> a virtual (no-mesh) one-way connection between fuel groups. No
       physics (no body, no mass). */
    bool fuel_link;

    /* Hull margin (m). -1 = not set -> physics default; a ship def's hull_margin
       overrides it (resolveHullMargin). */
    double hull_margin;

    /* Aerodynamics (drag.h). All optional; drag_forward/side/backward override
       the symmetric `drag`. Lift terms: 0 = no lift.
       TWO AREA CONVENTIONS, and drag.h::isAeroSurface is the line (#455):
         A BODY part is charged on the silhouette its MESH throws at the flow
         (its cd is a blunt-body coefficient);
         A SURFACE is charged on the PLANFORM it declares -- chordwise its
         PROFILE cd, out of its plane a flat plate at drag_side, and flow along
         its SPAN pays the plate's EDGE instead (meshEdgeArea, #559).
       Past the sound bar drag.h::waveCd adds an absolute cd to the chordwise
       anchors from the section's thickness-to-chord (#543 A5b) -- nothing to
       author. `drag` is the fallback for both kinds; chute Cd·A is its own term. */
    double drag;          // the part's drag COEFFICIENT (dimensionless)
    double drag_forward;  // cd with the part's NOSE into the flow. Defaults to `drag`.
    double drag_side;     // cd broadside. Defaults to `drag`.
    double drag_backward; // cd with the part's BASE into the flow. Defaults to `drag`.
    /* #635: the SAME three anchors, priced in the supersonic regime, joined by
       drag.h::regimeMix across the same 0.75..1.25 band the slope law and wave
       law own. An absent one IS the subsonic anchor, not a law: the per-axis step
       is not uniform, so there is no multiplier to invent -- the catalogue authors
       numbers. A part declaring nothing is exactly as Mach-blind as before this
       field. BODY PARTS ONLY: the loader refuses these keys on a surface, whose
       regime cd is waveCd off its own thickness-to-chord. */
    double drag_forward_sup;   // cd nose-in above the band. 0 = inherit drag_forward.
    double drag_side_sup;      // cd broadside above the band. 0 = inherit drag_side.
    double drag_backward_sup;  // cd base-in above the band. 0 = inherit drag_backward.
    /* Read them through these, never bare: 0 here means UNAUTHORED, not zero
       drag -- the part pays its subsonic anchor at every Mach. A part cannot
       author a supersonic anchor of exactly 0; anything above 0 is honoured.
       One rule, in one place, so the read path cannot disagree with the loader. */
    double dragForwardSup() const {
        return drag_forward_sup > 0.0 ? drag_forward_sup : drag_forward;
    }
    double dragSideSup() const {
        return drag_side_sup > 0.0 ? drag_side_sup : drag_side;
    }
    double dragBackwardSup() const {
        return drag_backward_sup > 0.0 ? drag_backward_sup : drag_backward;
    }
    /* #1097: signed BODY-lift anchor (drag.h::bodyLiftCdA) — the cl a flat plate
       carries across its upwind silhouette. A hull family authors its chord along
       +Z (thickness along Z is a silent 90-degree rotation). Default 0: a family
       opts in WITH re-fitted drag anchors -- drag_side already bills a crossflow
       share, so opting in without re-fitting over-charges pressure. Catalog opt-
       ins are fitted as a pair (#1107); tests/test_aerosweep pins both halves;
       outside the catalog only the +-3.0 bound checks (#1140). Mutually exclusive
       with the surface laws: a part with lift_area or control_area must not pay
       twice. */
    double body_lift = 0.0;
    double lift_area;
    double cl;
    /* Where the surface's own curve stops being linear, and droops to nothing by 2x
       it (drag.h::liftCurve). ONE field, TWO readings, because it is one law: on a
       LIFTING part it is the angle of attack it stalls at; on a STEERING part
       (#494) it is the DEFLECTION where its authority peaks, past which more travel
       buys less force. The loader requires it on anything that steers. */
    double stall_angle;
    double control_area;
    ControlAxis control_axis;
    double cl_control;
    double max_deflection;

    /* #1219: how fast this surface's hinge can follow, rad/s -- a surface's
       authority is not only area, slope and travel, but how quickly that travel
       arrives. Authored per part: a 0.35 m canard and a heavy full-flying tail
       are not the same machine. */
    double hinge_rate;
    /* Stated in degrees so an author and #1219's measurements read the same
       number; the loader converts once. 600 deg/s, not a real airframe's hydraulic
       60-120: slewDemand carries no actuator lag, so a slow hinge enters the loop
       as pure delay and the shipped holds wobble. Taking it down comes after the
       hinge law's braking curve (#1219). */
    static constexpr double kDefaultHingeRateDeg = 600.0;

    /* Does this part steer? Four places ask (the aero law, the ship-def loader,
       the part window, the tick's per-surface recording arming) and they drifted
       apart the first time I wrote them by hand, so the test lives here (#492). */
    bool isControlSurface() const {
        return control_area > 0.0 && max_deflection > 0.0;
    }

    /* TRIM (#492): force a requested standing deflection (deg) inside this
       surface's travel; 0 for a part that cannot steer. Refusing instead of
       clamping is right at ship-def load time, but a SAVE is player data and
       losing a ship over a bad number is worse than clipping it: shipdef.cpp
       throws, save.cpp calls this. */
    double clampTrim(double trimDeg) const {
        if(!isControlSurface()) { return 0.0; }
        const double lim = glm::degrees(max_deflection);
        return (trimDeg > lim) ? lim : (trimDeg < -lim) ? -lim : trimDeg;
    }

    /* Parachute: the deployed canopy's effective Cd·A [m^2]; > 0 -> a chute part.
       The canopy is NOT a collision shape -- its drag is analytic, applied at the
       canopy's anchor (its offset from the COM is the weathervane moment). */
    double chute_area;
    std::string chute_mesh;     // canopy mesh subpath under res/
    std::string chute_texture;  // canopy texture subpath under res/

    /* The canopy's anchor along the part's +Z (the stack axis): half the part off
       its face, then a suspension gap scaling with the canopy's size. SHARED by
       the aero force point and the draw. */
    static double chuteCanopyOffset(const PartDef &d) {
        const double side = std::sqrt(d.chute_area);
        return d.height / 2.0 + 0.75 * side;
    }

    /* LANDING GEAR: a wheel that rolls on the ground. wheel_radius > 0 makes this
       a gear wheel; the ground law (src/wheel.h, Vehicle::applyGroundForces) reads
       these. This is NOT a reaction wheel -- isWheel() above is torque. Part frame
       convention: axle along X, rolling direction +Y, mount strut up +Z, origin at
       the axle centre. */
    double wheel_radius;   // m; > 0 -> a gear wheel
    double wheel_travel;   // m, suspension travel
    double wheel_spring;   // N/m, suspension stiffness
    double wheel_damp;     // N s/m, suspension damping
    double wheel_steer;    // deg, max nose-wheel deflection (0 = fixed)
    /* The DRAWN float (m, #1166): how far above the deck the art wants this wheel
       to sit when the strut is loaded. `travel` is measured from the strut fully
       stretched, so the spare stroke used to BE the visible gap and cutting it cut
       the cushion; Vehicle::Draw slides the mesh by wheel::visualSlide(), which
       holds this figure instead. Draw-only: the collision hull keeps the nominal
       pose. NOT wheel.h's kRideStroke, which is a compression. */
    double wheel_float;

    bool isGearWheel() const { return wheel_radius > 0.0; }

    /* LANDING LEG: a footpad on a splayed strut, surface-mounted on a tank's side.
       leg_foot > 0 makes this a leg; the ground law stands it with the brake held
       on. NOT a gear wheel: type "gear" drives the horizontal spawn, a legged
       rocket stays vertical. Part frame: origin at the footpad centre, +Z up,
       splay baked into the mesh toward -X, mount plate at the top. */
    double leg_foot;     // m, origin to pad contact face along -Z; > 0 -> a leg
    double leg_travel;   // m, crush stroke
    double leg_spring;   // N/m, suspension stiffness
    double leg_damp;     // N s/m, suspension damping
    double leg_float;    // m, the DRAWN float (#1166); see wheel_float above

    bool isLeg() const { return leg_foot > 0.0; }

    /* LADDER: a climbable segment the EVA kerbal hangs off (src/eva.h); the
       field's PRESENCE makes the part a ladder. a/b are the segment's ends in
       the part's LOCAL frame (+Z = stack axis); out points away from the hull.
       Capsules carry an invisible hatch ladder; ladder parts one on their outer
       (+X) face. All authored by utils/art/gen_parts.py. */
    bool has_ladder = false;
    glm::dvec3 ladder_a = glm::dvec3(0.0);
    glm::dvec3 ladder_b = glm::dvec3(0.0);
    glm::dvec3 ladder_out = glm::dvec3(0.0);

    bool isLadder() const { return has_ladder; }

    /* What this part DOES, filled in once at load by partBehaviors() from the fields the
       laws read (#1551). Derived rather than authored: a blurb typed into parts.json is a
       second story about the same fields, and nothing would notice when the fields move. */
    std::string behaviors;

    PartDef();

    /* The human-readable name: display_name, else the machine id (catalogs that
       predate the field) (#37). */
    const std::string &label() const {
        return display_name.empty() ? name : display_name;
    }

    /* Total propellant mass flow (kg/s) at full throttle. */
    double totalPropellantRate() const {
        double s = 0.0;
        for(size_t r = 0; r < propellant_rate.size(); r++) { s += propellant_rate[r]; }
        return s;
    }
    /* Full thrust of one engine: T = (total propellant flow) x ve. Jets do
       NOT use this (their thrust is drag.h jetThrust). */
    double fullThrust() const { return totalPropellantRate() * exhaust_velocity; }
    /* THE engine predicate, written once: a propellant flow AND an exhaust velocity, never
       a part whose name happens to contain "engine". Part::isThruster (part.h) and the
       staging roles both ask this, so flight and the editor cannot disagree. */
    bool isThruster() const { return totalPropellantRate() > 0.0 && exhaust_velocity > 0.0; }
    /* The ONE wall rule: what splits a fuel group (see partitionFuelGroups).
       Part::isFuelBarrier, the staging snapshot and the VAB's loop check all go
       through here, so flight and the editor cannot disagree about what a wall
       is (#292). */
    bool isFuelBarrier() const { return fuel_barrier; }
    /* Convenience setter (keeps propellant_rate sized). */
    void setPropellantRate(ResourceType r, double rate) {
        propellant_rate[(int)r] = rate;
    }
};

/* The rule behind PartDef::behaviors: one tag per field a law reads, fixed order,
   comma-separated ("thrust, gimbals"). Out of the loader so a test can ask it of a def
   the catalog has no example of. Vocabulary: the census in docs/parts.md. */
std::string partBehaviors(const PartDef &d);

/* Engine-shroud condition: `child` sits on `parent`'s exhaust face -- below its
   centre in the PARENT'S own frame AND on the parent's axis. */
inline bool childBelow(double parentRadius,
                       const glm::dvec3 &parentPos,
                       const glm::dmat3 &parentRot,
                       const glm::dvec3 &childPos) {
    const glm::dvec3 rel = glm::transpose(parentRot) * (childPos - parentPos);
    return rel.z < 0.0 && std::hypot(rel.x, rel.y) <= parentRadius * 0.5;
}

/* How a part attaches to its parent. Down/Up are stack edges (node
   mating); Surface places the child's surface node at a contact point. */
enum class AttachMode {
    Down,    // stack edge: face-to-face on the parent's -Z face
    Up,      // stack edge: face-to-face on the parent's +Z face
    Surface  // surface edge: child surface node at a parent contact point+normal
};

/* One part INSTANCE in a ship def, in construction order (index 0 = root).
   `parent` must point at an earlier part -- that keeps the parts a tree. A fuel
   link is a virtual part (`from`/`to`). */
struct ShipPart {
    std::string part;      // catalog name
    std::string id;        // instance id (explicit, or auto "<name>_<n>")
    const PartDef *def;    // resolved at load time (points into the catalog)
    int parent;            // part index of the attach parent; -1 = root
    AttachMode attach;
    double angle;          // stack edge: roll about the mating axis. surface
                           //   edge: clock angle about the parent's stack axis,
                           //   turned into a contact by ellipseContact().
    double offset;         // m of gap along the attach axis / contact normal
    /* #1047: the builder's displacement in metres, in the PARENT's local frame --
       so Z is the parent's stack axis, NOT the contact normal (a contact normal is
       usually not axis-aligned; snapSurfaceContact keeps the facet's tilt). To
       push a part off the skin use "offset", which runs along the normal. The
       edge decides where a part mates; shift moves it from there, INSIDE the solve
       (solveEdge), landing in the solved pose -- so children hang off the shifted
       pose. Nothing checks it: a floated-off part welds where the builder left it.
       A shift on the ROOT is inert (the ship frame is built on it). */
    glm::dvec3 shift = glm::dvec3(0.0);
    /* #1151: the name the SPLIT-OFF hull takes when a pre-docked pair is cut apart.
       Set it on the child of a stack edge whose parent AND child are docking ports
       and whose mating nodes point the SAME way: the solver turns that child end
       over end, so the def carries two ships as one hull, and build_ship records
       such an edge as a Vehicle::DockSeam. On any other edge it does nothing. */
    std::string undockAs;
    /* Stack edges mate two named nodes (defaults: parent "bottom"/"top" and
       child "top"/"bottom" for down/up). */
    std::string parentNode;
    std::string childNode;   // surface edge: the child's surface node id
    /* Surface edges: contact point + outward normal in the PARENT's local
       frame (explicit "point"/"normal", or the "angle"[+"z"] shorthand -- "z"
       has to land within the parent's mesh along its stack axis). */
    glm::dvec3 contactPoint;
    glm::dvec3 contactNormal;
    double roll;
    /* TRIM (degrees, #492): the standing angle a CONTROL SURFACE sits at when the
       stick is free. Authored here, edited in the part's window in flight, saved
       with the ship. NOT incidence: `roll` bolts a surface to the airframe (a build
       choice); trim is what the pilot sets so the airframe flies level untouched. */
    double trim = 0.0;
    /* SWITCHED-OFF FUNCTIONS and HEALTH (#1554): what the build was left configured to do.
       Authored here, edited in the part's window, saved with the ship -- the same life trim
       lives, so an Apollo-style craft keeps its engine config across loads. */
    uint32_t funcs_off = 0;
    int health = kPartHealthFull;
    int stage;             // reserved for staging; 1 = single stage
    std::string from;      // fuel link only: source part id
    std::string to;        // fuel link only: destination part id

    bool isFuelLink() const { return def != nullptr && def->fuel_link; }
    bool isStackEdge() const {
        return attach == AttachMode::Down || attach == AttachMode::Up;
    }
    bool isSurfaceEdge() const { return attach == AttachMode::Surface; }
};

struct ShipDef {
    std::string name;
    std::vector<ShipPart> parts;
    /* Defaults so a ShipDef declared before it is filled is never read with
       indeterminate scalars: mintCrewPool and the load path both declare one and
       then assign it, and make_suit -> resolveHullMargin reads hull_margin. */
    int controller = -1;   // part index; -1 = default seat (first capsule)

    /* Hull margin (m) for EVERY part of this ship; -1 = not set -> the catalog
       value, then the physics default. Ship-level because the welded-hull overlap
       problem depends on the SHIP'S layout. */
    double hull_margin = -1.0;

    /* Pad attitude (deg): how far the hull's nose is tilted off the launch site's
       local vertical, and which way about it. A pad stands every hull on its tail,
       so a winged def cannot otherwise ask for a level start (#461). Pitch 0 (the
       default) leaves the pad pose as it was; with a tilt, roll comes from the
       local vertical -- wings level (#460); yaw adds to the site's heading.
       A PAD field: a non-pad spawn ignores it rather than fighting the bed. */
    bool has_attitude = false;
    double attitude_pitch = 0.0;
    double attitude_yaw = 0.0;

    int controllerIndex() const {
        if(controller >= 0) { return controller; }
        /* Default seat: where the CREW is -- the first capsule. NOT the first part
           with reaction-wheel authority: #571 made a wheel an actuator and nothing
           else, so that fallback puts the eye on whatever the wheels are bolted to.
           It is NOT the ship's attitude frame and must not become one: the laws and
           every displayed heading ask Vehicle::attitudeRef() (#571), read through
           attitudeBasis() (#573). A def wanting the view elsewhere says "controller". */
        for(size_t i = 0; i < parts.size(); i++) {
            if(parts[i].def && parts[i].def->crew_capacity > 0) { return (int)i; }
        }
        return 0;
    }
};

/* Fuel groups: the partition of a part tree into the sets that share their fuel.
   `wall[i]` is a wall -- joins no group, the flood never crosses -- so it keeps
   -1. `parent` is the tree (-1 = root, any index order). `group` comes back
   sized to parent.size(), numbered from 0 in seed-reach order; the group count
   is returned. One flood, one wall rule (PartDef::isFuelBarrier), and the
   consumers MUST agree: the live ship (Vehicle::buildFuelGroups), the staging
   snapshot and BuildShip::fuelLinkLoop -- the last only worth having because it
   predicts what build_ship will do (#292). */
int partitionFuelGroups(const std::vector<int> &parent,
                        const std::vector<bool> &wall, std::vector<int> &group);

/* What a stage press DOES to a part -- derived from the def, deliberately NOT an
   authored `stageable` flag (#970). The label means only these three, because
   these are the only places the sim reads it: a thruster lights when the counter
   REACHES its label and stays lit; a decoupler separates and a chute deploys only
   when the counter EQUALS the label. Anything else fires nothing at a press, so
   the Staging ladder leaves it out (#1022) -- though "fires nothing" is not "does
   nothing": the label still moves where the counter starts (#1023). Flags, because
   a part can hold two roles at once. */
enum class StageRole : unsigned { None = 0, Engine = 1u, Decoupler = 2u, Chute = 4u };

inline unsigned stageRoles(const PartDef *def) {
    if(def == nullptr) { return 0u; }
    unsigned r = 0u;
    /* PartDef::isThruster above: a thruster is a propellant flow and an exhaust
       velocity, never a part whose name happens to contain "engine". */
    if(def->isThruster()) {
        r |= (unsigned)StageRole::Engine;
    }
    if(def->decoupler) { r |= (unsigned)StageRole::Decoupler; }
    if(def->chute_area > 0.0) { r |= (unsigned)StageRole::Chute; }
    return r;
}

/* The word the dumps print (--stage-dump, --fleet-report). Order is fixed by the
   mask, so two runs of one build print one string. */
inline const char *stageRoleName(unsigned roles) {
    constexpr unsigned kEng = (unsigned)StageRole::Engine;
    constexpr unsigned kDec = (unsigned)StageRole::Decoupler;
    constexpr unsigned kChute = (unsigned)StageRole::Chute;
    switch(roles) {
        case 0u:              return "-";
        case kEng:            return "engine";
        case kDec:            return "decoupler";
        case kChute:          return "chute";
        case kEng | kDec:     return "engine+decoupler";
        case kEng | kChute:   return "engine+chute";
        case kDec | kChute:   return "decoupler+chute";
        default:              return "engine+decoupler+chute";
    }
}

/* ---- VAB build tree (physics-free authoring representation) -------------
   The editor edits THIS, not the flight Vehicle; launch converts it via
   build_ship. Poses come from solveEdge, the same solver flight uses. */
struct BuildPart {
    const PartDef *def = nullptr;
    std::string id;
    int parent = -1;              // index into BuildShip::parts; -1 = root
    AttachMode attach = AttachMode::Down;
    std::string parentNode, childNode;          // stack edge node ids
    glm::dvec3 contactPoint, contactNormal;     // surface edge contact (parent-local)
    double angle = 0.0;   // stack edge: roll about the mating axis
    double roll  = 0.0;   // surface edge: roll about the contact normal
    /* ShipPart::trim. The editor has no control for it yet: it round-trips, it is
       not editable (same arrangement as BuildShip's attitude fields below, and for
       the same reason -- dropping it here would silently delete an authored or
       in-flight trim the moment a ship goes back through the VAB). */
    double trim = 0.0;
    /* ShipPart::funcs_off and health (#1554). Edited in the VAB panel above and in the
       in-flight part window; dropped here, an engine's config would vanish the first time
       a ship met the editor -- the same reason trim round-trips. */
    uint32_t funcs_off = 0;
    int health = kPartHealthFull;
    double offset = 0.0;
    /* ShipPart::shift (#1047), edited here: the part window's gap and shift buttons
       write this and recomputePoses() re-solves. No undo exists for the VAB, so the
       window also carries a reset for the case the buttons overshoot. */
    glm::dvec3 shift = glm::dvec3(0.0);
    /* What the design file said for the two above, so the window's reset can go
       back to the PART's own baseline. It has to live here rather than on the
       card: re-picking the part is how the card is reached, so a baseline
       captured at card-open is thrown away by the same action it protects. Not
       written out -- a copy of fields that are. */
    double authoredOffset = 0.0;
    glm::dvec3 authoredShift = glm::dvec3(0.0);
    /* ShipPart::undockAs (#1151), carried so a design that arrives through the VAB
       leaves it again with its seam names intact. The VAB has no way to author a
       pre-docked pair yet; it can only fail to lose one. */
    std::string undockAs;
    int stage = 1;
    glm::dvec3 localPos;  // solved, ship-local frame S (root frame)
    glm::dmat3 localRot;
};

struct BuildShip {
    std::string name;
    std::vector<BuildPart> parts;   // construction order; parts[0] = root

    /* Round-trip extras the tree itself does not edit: fuel links and the
       explicit controller's part id. */
    struct FuelLink { const PartDef *def; std::string id, from, to; };
    std::vector<FuelLink> fuelLinks;
    std::string controllerId;
    double hull_margin = -1.0;
    /* ShipDef::attitude, carried so a def loaded into the editor survives a
       launch and a save (save_ship_def writes it back). The editor has no
       control for it yet: it round-trips, it is not editable. */
    bool has_attitude = false;
    double attitude_pitch = 0.0;
    double attitude_yaw = 0.0;

    /* Re-solve every part's localPos/localRot off its parent in construction
       order (root at identity). Call after any add/remove/re-orient. */
    void recomputePoses();

    /* True when part `partIdx`'s stack node `nodeId` is consumed by an existing
       stack edge (a mating consumes it on BOTH parts). This is the readable form and
       the reference tests/test_shipload.cpp checks fillNodeTaken against; it is NOT
       a form to call from a draw loop, since one answer walks the whole build. */
    bool nodeOccupied(int partIdx, const std::string &nodeId) const;

    /* Every port's answer at once: bit k of out[i] is set when parts[i]'s node k
       (in def->nodes order) is consumed by a stack edge. Same rule as nodeOccupied
       -- the equivalence is pinned in tests/test_shipload.cpp -- for one pass over
       parts instead of one pass per port (#542). out is REASSIGNED by the callee:
       a caller keeping it across frames must not inherit bits from an earlier
       build. One uint64_t per part; the parse refuses a def over 64 nodes, so
       fillNodeTaken's assert is a tripwire behind that rule, not the enforcer. */
    void fillNodeTaken(std::vector<uint64_t> &out) const;

    /* Remove part `idx` AND its whole subtree, remap the surviving parent
       indices and re-solve the poses. The root refuses. */
    bool removePart(int idx);

    /* Detach the subtree at `idx` as a standalone BuildShip. Fuel links with both
       endpoints inside MOVE; boundary-crossing links are dropped. The root
       refuses (returns empty). */
    BuildShip detachSubtree(int idx);

    /* Append a COPY of `sub`; `root` is the new edge for the assembly's root
       part. Returns the grafted root's part index. */
    size_t graftTree(const BuildShip &sub, const BuildPart &root);

    /* Spin part `idx` about its attach axis by deltaDeg and re-solve the
       subtree poses. The root has no edge: no-op. */
    void rotatePart(int idx, double deltaDeg);

    /* The drain model needs a DAG, so build_ship throws on a fuel-link loop;
       this is the same test over the build tree -- the loop as a chain of part
       ids, or "". `extra` is a link NOT yet in fuelLinks, so the editor can ask
       before adding: a throw at launch is a toast the player cannot undo, a
       refusal in the editor is just a click (#291). Endpoints are grouped the
       way buildFuelGroups groups them, so ids name the loop's ends, not hops. */
    std::string fuelLinkLoop(const FuelLink *extra = nullptr) const;

    /* The inverse of fromShipDef: a ShipDef build_ship can consume. */
    ShipDef toShipDef() const;

    /* Copy the physical parts of a loaded ShipDef into a build tree (fuel
       links are dropped; parent indices are remapped). */
    static BuildShip fromShipDef(const ShipDef &def);
};

/* Write the build tree as a ship-def JSON file. Round-trip contract: loading a
   saved tree reproduces its ids, edges and poses exactly. */
bool save_ship_def(const BuildShip &bs, const char *path);

/* #499: is this BUILD aerodynamically stable, without a physics pass? It asks the
   flight law (drag.h::LiftSlopeSum) at the one flow needing no telemetry: straight
   ahead at the design angle of attack. It cannot see the stall droop (#487) or the
   rotation sweep (#483), and carries no Mach correction (#543 A5) -- a design has
   no airspeed -- so the number is the Mach-0 LIMIT of the flight one. Conventions:
   COM is the LAUNCH COM (def mass + all non-EC at full, filled seat =
   seatOccupantMass); axes are the ROOT's (nose +z, up +y); control surfaces
   contribute nothing. `valid` is LiftSlopeSum::usable(). */
struct BuildStability {
    bool valid = false;
    double slope = 0.0;     // m^2/rad: what one radian of AoA buys
    double hullSlope = 0.0; // m^2/rad of that which came from HULL parts (#1108)
    /* How many hull parts opted in, and how many of them the BUILD's silhouette
       actually shows anything of (#945's partition, #1108). A stacked pair can be
       2 in, 1 seen -- the aft hull of res/ships/two_hulls.json lies entirely inside
       the forward one and bills no lift at all -- and a row that says only "2 hull
       parts" would let a builder design against lift that is not there. */
    int hullParts = 0;
    int hullSeen = 0;
    double margin = 0.0;    // m BEHIND the COM; + = restoring, - = diverging
    double mass = 0.0;      // kg, the launch-convention COM mass
    glm::dvec3 com = glm::dvec3(0.0);   // ship-local (root frame)
};

/* `occupantMass` = what one seated kerbal weighs (the suit def's part mass plus
   its non-EC capacity: 97.05 kg as shipped). It is a parameter rather than a
   constant because the answer belongs to the loaded catalog, not to this header.
   `dragCd` and `hullLiftScale` are the two flow knobs the hull half of the pair
   rides -- flight bills hull lift at `--drag-cd` x `--hull-lift-scale` x
   body_lift -- and they carry no defaults: every caller has to say which run's
   values it is asking about, because a pad that guessed them prints a pair the
   flight pass does not owe. */
BuildStability buildStability(const BuildShip &bs, double occupantMass,
                              double dragCd, double hullLiftScale);

/* WHAT THIS ASSEMBLY COSTS THE POOL (#644) -- the electrical counterpart of
   buildStability(): the same four terms the flight balance prints (the Systems
   window's Power block, --power-log), asked of the parts on the pad with no sim.
   `wheelRatingW` is the drums' RATED draw (#642's gate figure), not what they
   bill -- since #648 a hull bills what its wheels DELIVER, which no build screen
   can know. `storeWh` is the banked balance: a hull with gen < const draw
   survives on it alone, and #652's silent black-out is running out mid-warp. */
struct BuildPower {
    double genW = 0.0;         // W, constant sources (RTGs)
    double constW = 0.0;       // W, always-on draws (life support)
    double wheelRatingW = 0.0; // W, the wheel housings' rated draw (#642's gate figure)
    double storeWh = 0.0;      // Wh of battery on board
    /* [m^2] Solar aperture on the build (#1050). Deliberately not watts: the pad has no
       sky to point at, and a panel's watts are where the hull is and how it turns. This
       is why the two rows that price the balance say "in the dark" when it has one. */
    double apertureM2 = 0.0;
};
BuildPower buildPower(const BuildShip &bs);

/* What one occupant of a seat weighs, counted the way Part::effectiveMass counts
   a seated suit: the whole suit ship's mass plus every resource but EC. Pass the
   def from load_suit_def (which is what makes it a suit at all). */
double seatOccupantMass(const ShipDef &suitDef);

/* A part's mass as a freshly built ship carries it: the dry def mass plus every
   resource but EC at full capacity, which is what Vehicle::init seeds and
   Part::effectiveMass then reports (minus whatever gets burned). */
double partLoadMass(const PartDef &def);

/* The same for a part a SAVE builds: dry mass plus the contents the file names --
   a part naming fewer slots than the game has leaves the rest empty (what
   make_part fills them with), so an old save weighs what it says. EC stays
   massless. Split from partLoadMass because #547's ship-total door must sum what
   the load will actually build. Takes the dry mass so the rule stays testable
   from a header (test_save links nothing). */
inline double partSavedMass(double dryMass, const std::vector<double> &fuel) {
    double m = dryMass;
    for(size_t r = 0; r < fuel.size() && r < (size_t)ResourceType::Num; r++) {
        if(!resourceHasMass((ResourceType)r)) { continue; }
        m += fuel[r];
    }
    return m;
}

/* The resolved child pose for one attachment. Purely relative: parent in some
   frame, child back in that same frame. */
struct AttachPose {
    glm::dvec3 childPos;
    glm::dmat3 childRot;
};

AttachPose attachPose(const glm::dvec3 &parentPos, const glm::dmat3 &parentRot,
                      const PartDef &parentDef, const PartDef &childDef,
                      AttachMode mode, double angleDeg, double offset);

/* Mate childNode onto parentNode: positions coincide (pushed apart by `offset`)
   and directions are anti-parallel. Roll about the mating axis is unconstrained
   by the two directions alone; it is resolved by the minimal arc aligning the
   child node dir, then `rollDeg`. */
AttachPose attachNodes(const glm::dvec3 &parentPos, const glm::dmat3 &parentRot,
                       const Node &parentNode, const Node &childNode,
                       double rollDeg = 0.0, double offset = 0.0);

/* Surface attach (KSP srfAttach): the child's surface node at a contact point on
   the parent, its node dir opposing the contact normal. POSITION is node mating
   exactly as for a stack port, so stack and surface attach never drift. ROLL is
   the difference: pinned to the stack axes (child +Z parallel to parent +Z
   projected into the contact plane), not the shortest arc. */
AttachPose attachSurface(const glm::dvec3 &parentPos, const glm::dmat3 &parentRot,
                         const glm::dvec3 &point, const glm::dvec3 &normal,
                         const Node &childNode, double rollDeg = 0.0,
                         double offset = 0.0);

/* Where the surface "angle" shorthand puts its contact on a parent whose
   cross-section across the stack axis is the ELLIPSE bounded by (hx, hy), and the
   outward normal there; a round parent (hx == hy) is the circle the rule always
   used. Exposed for the unit test: every shipped parent is round, so nothing else
   in the suite can tell an X/Y swap here from a fix. */
struct EllipseContact {
    glm::dvec3 point;    // parent-local, at height z along the stack axis
    glm::dvec3 normal;   // unit, out of the ellipse
};
EllipseContact ellipseContact(double hx, double hy, double azimuthRad, double z);

/* A surface edge's authoring data: the contact in the PARENT's local frame
   plus the child's roll about it. */
struct SurfaceEdge {
    glm::dvec3 point;
    glm::dvec3 normal;
    double rollDeg = 0.0;
};

/* The editor's placement snap grids. */
static const double kSnapLenM = 0.1;     // m, contact height grid
static const double kSnapAngDeg = 10.0;  // deg, clock angle + roll grid

double snapAngleDeg(double deg);   // round onto the kSnapAngDeg grid

/* The next kSnapAngDeg grid point in the direction of `delta` -- aligned
   even when `cur` is off-grid. */
double gridStepDeg(double cur, double delta);

/* Snap a surface contact in the PARENT's local frame: height along Z and clock
   angle about Z, for the contact point AND the normal -- their azimuths unified,
   so a hull facet's quantized normal cannot cant the part. */
void snapSurfaceContact(glm::dvec3 &point, glm::dvec3 &normal,
                        bool snapLen, bool snapAng);

/* One radial-symmetry copy: the sibling's edge data + its solved pose. */
struct SymClone {
    SurfaceEdge edge;
    AttachPose pose;
};

/* The N-1 radial-symmetry clones: the primary placement rotated by k*360/N about
   the parent's long axis, carrying the SAME roll -- the surface frame is
   referenced to that axis, so the rotated contact re-solves to the rotated pose. */
std::vector<SymClone> radialSymmetryClones(const glm::dvec3 &parentPos,
                                           const glm::dmat3 &parentRot,
                                           const Node &childNode,
                                           const glm::dvec3 &point,
                                           const glm::dvec3 &normal,
                                           double rollDeg, double offset,
                                           int n);

/* Solve one parent->child edge into the child's pose in the parent's frame
   (stack: attachNodes; surface: attachSurface). Throws if a node is missing.
   `shift` (#1047) is applied last, in the parent's frame: parentRot * shift. It
   is required with no default on purpose: the two callers are the editor's
   recomputePoses and build_ship, and "one solver for both" only holds if a field
   cannot be quietly skipped by one of them (#289). */
AttachPose solveEdge(const glm::dvec3 &parentPos, const glm::dmat3 &parentRot,
                     const PartDef &parentDef, const PartDef &childDef,
                     AttachMode mode,
                     const std::string &parentNode, const std::string &childNode,
                     const glm::dvec3 &contactPoint, const glm::dvec3 &contactNormal,
                     double angleDeg, double rollDeg, double offset,
                     const glm::dvec3 &shift);

/* Hull margin resolution: ship def wins over part catalog; either may be unset
   (-1); both unset -> physics default. */
double resolveHullMargin(double shipMargin, double partMargin);

struct PartsCatalog {
    std::vector<PartDef> parts;

    const PartDef *find(const std::string &name) const;
};

/* Parse + validate: throws std::runtime_error naming the file and offending
   field. The catalog must outlive any ShipDef (the parts point into it). */
PartsCatalog load_parts_catalog(const char *path);
ShipDef load_ship_def(const char *path, const PartsCatalog &catalog);

/* A part's mesh file read ONCE: the bounding box of its vertices (#457) and the
   corner set the fingerprint hashes (#1182). load_parts_catalog calls this per
   part and feeds both, so a part costs one file read rather than two. */
struct MeshGeom {
    bool readable = false;     // false -> no file (the catalog never required one)
    bool hasExtents = false;   // false -> no vertex line in it
    glm::dvec3 lo = glm::dvec3(0.0);
    glm::dvec3 hi = glm::dvec3(0.0);
    std::string bytes;         // exact contents; the scan reads them, the fingerprint does not
    size_t cornerCount = 0;    // DISTINCT corners, as JoinIdenticalVertices leaves them
    uint64_t vertDigest = 0;   // a hash of that corner set: per-corner hashes, summed
    /* The distinct corner COORDINATES, in scan order (#1108). The digest cannot be
       projected and `lo`/`hi` must not be, so a build-time silhouette needs these;
       they cost one push per corner in a scan that already hashes each one. */
    std::vector<glm::dvec3> verts;
};
MeshGeom readMeshGeom(const std::string &meshSubpath);

/* The vertex scan readMeshGeom runs over the file it read, split out so a test can
   feed text directly and say what the corner set is blind to (precision, order, a
   repeated corner) and what it is not (a corner that moved). `g.bytes` must already
   hold the text. */
void scanMeshGeom(MeshGeom &g);

/* FNV-1a over everything that decides where a part's solved poses sit: the mesh's
   VERTEX POSITIONS (not the file's bytes -- #1182: a normals-only edit moved every
   fingerprint), its radius and height, and every attach node (id, pos, dir,
   surface). load_parts_catalog computes it once per part; a save records it (#456)
   so a change that would reshape a saved ship is refused instead of rebuilding it
   silently wrong. Components hash as float (what assimp stores and the collision
   hull is built from), and corners go in as a SET (assimp joins identical
   vertices; a deduplicating re-export has not reshaped anything).
   Gives up on purpose: a re-triangulation or winding flip keeps the set (a saved
   pose does not care), and an unreadable mesh file folds in one stable value
   rather than throwing. Not covered: what the geometry DOES rather than where it
   sits -- drag/lift areas and the chute anchor (#389 made those catalog-only). */
uint64_t partGeomFingerprint(const PartDef &d, const MeshGeom &mg);

/* The fingerprint as 16 lowercase hex digits -- what a save writes and reads
   (a 64-bit value as a decimal is 20 digits nobody can eyeball in a diff). */
std::string geomFingerprintHex(uint64_t v);

/* Parse a ship def from an already-parsed JSON document. Same contract as
   load_ship_def. */
ShipDef shipDefFromJson(const nlohmann::json &doc, const PartsCatalog &catalog,
                        const std::string &path);

/* A def whose ROOT part is kerbal-typed describes a PERSON, and a person is
   exactly one part (part.h). True when `def` is consistent with that: no kerbal
   root, or exactly one part. The spawn path enforces it so the game can never
   write a save its loader then refuses. Each site keeps its own message: the e2e
   cases pin them. */
bool kerbalDefConsistent(const ShipDef &def);

/* One vehicle the game spawns at boot. The first four fields are required;
   `site` is an optional pad id (on_pad scenarios only); `lat_deg`/`lon_deg` are
   an optional AIR-spawn surface coordinate (equirect.h convention; either both
   or neither -- the CLI refuses a half pair, so a NaN here means the parse
   skipped validation). `alt_m` is an optional altitude [m MSL] for a CIRCULAR
   bed, overriding the scenario's authored height; refused on pad beds (the
   ground's height) and ellipse beds (they ask apsides instead). */
struct DebugStartShip {
    std::string ship;      // ship def path
    std::string name;      // display name
    std::string body;      // the body it sits on (a name in the system)
    std::string scenario;  // the spawn scenario (a --startship field)
    std::string site;      // pad id ("" = the body's default site)
    double lat_deg = kNoCoord;
    double lon_deg = kNoCoord;
    double alt_m = kNoCoord;
    /* The bed's STATE (#1220), same NaN rule as the three above: asked or not
       asked. `speed_mps` is the air-relative speed on a bed that reads air and
       the frame-relative speed on one that does not; heading/pitch aim nose AND
       velocity in the local horizon frame; roll/yaw turn the hull about its own
       axes afterwards, and aoa_deg (#1223) tips the nose above the flow -- same
       sign as the AoA readout. See SpawnPlace (vehicle.h) for the refusals. */
    double speed_mps = kNoCoord;
    double heading_deg = kNoCoord;
    double pitch_deg = kNoCoord;
    double roll_deg = kNoCoord;
    double yaw_deg = kNoCoord;
    double aoa_deg = kNoCoord;
    /* And where to STAND the bed, metres along its own axes (#1251) -- ahead along
       the velocity the bed gives the hull, up along its radial, side along
       cross(up, ahead). Same NaN rule. A pad bed takes them only on a space dock;
       see SpawnPlace (vehicle.h) for the refusals. */
    double off_ahead_m = kNoCoord;
    double off_side_m = kNoCoord;
    double off_up_m = kNoCoord;
    bool offsetAsked() const { return !std::isnan(off_ahead_m) || !std::isnan(off_side_m)
                                    || !std::isnan(off_up_m); }
};

// The parsed "ships" array.
struct DebugStartShips {
    std::vector<DebugStartShip> ships;
};

// Parse + validate the debug-start-ships JSON; throws std::runtime_error naming
// the file + the offending entry.
DebugStartShips loadDebugStartShips(const char *path);

/* The ship-def slugs in `dir` (file base names with ".json" stripped), sorted. */
inline std::vector<std::string> list_ship_defs(const std::string &dir) {
    std::vector<std::string> names;
    namespace fs = std::filesystem;
    std::error_code ec;
    auto it = fs::directory_iterator(dir, ec);
    if(ec) { return names; }   // dir missing or not a directory
    for(const auto &entry : it) {
        const fs::path &p = entry.path();
        if(p.extension() != ".json") { continue; }   // a bare ".json" has no extension
        names.push_back(p.stem().string());
    }
    std::sort(names.begin(), names.end());
    return names;
}

/* True if the ship-def file is marked "testship": true -- an e2e/scenario ship
   the VAB Load picker hides unless --dev-vehicles. Fail-open on bad data. */
inline bool shipDefIsTestship(const std::string &path) {
    std::ifstream f(path);
    if(!f.is_open()) { return false; }
    nlohmann::json doc;
    try { doc = nlohmann::json::parse(f); }
    catch(const std::exception &) { return false; }
    if(!doc.is_object() || !doc.contains("testship") || !doc["testship"].is_boolean()) {
        return false;
    }
    return doc["testship"].get<bool>();
}

/* The dev ship-def tree: Game Debug's dev-vehicles switch (game.h) lists it in
   the VAB picker and vabLoad resolves bare names from it. cwd-relative on
   purpose, like kFixtureRoot (save.h) -- it is the repo, not installed content,
   so a packaged build simply has nothing there. */
inline const std::string kFixtureVehicleRoot = "e2e/vehicles";

/* The VAB Load picker's list for `dir`: list_ship_defs, minus the testships
   unless the caller asks for them (Game::dev_vehicles). */
inline std::vector<std::string> list_vab_vehicle_defs(const std::string &dir,
                                                      bool include_testships) {
    std::vector<std::string> names;
    for(const std::string &s : list_ship_defs(dir)) {
        if(!include_testships && shipDefIsTestship(dir + "/" + s + ".json")) {
            continue;
        }
        names.push_back(s);
    }
    return names;
}

// game.h -- the running game: subsystems, runtime state, control transitions.
#pragma once

#include <SDL3/SDL.h>   // Uint32

#include <array>
#include <cassert>     // assert() is used below; the header states what it uses
                       // (#691: SDL3 includes it today -- do not rely on that)
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <unordered_map>
#include <string>
#include <utility>
#include <vector>

#include "audio.h"
#include "buildings.h"  // BuildingsCatalog (a member by value)
#include "surfmap.h"   // SurfMapType / SurfLevel: the map state names the picture it holds
#include "camera.h"   // Camera, CameraMode
#include "cli.h"      // GameArgs
#include "constants.h" // kMapMinScale (MapState's boot scale)
#include "crew.h"     // CrewRoster (the named crew pool)
#include "display.h"  // Renderer
#include "flightlog.h"
#include "gamepad.h"  // Gamepad (the flight gamepad, polled per frame)
#include "guidance.h" // AscentLaw (the ascent autopilot)
#include "inputs.h"   // ClockSource (the per-frame clock product, #1685 P1 step 4)
#include "hsi_offscale.h"  // OffScale: the HSI card's latched off-scale marks (#1272)
#include "job.h"      // JobRunner
#include "orbit.h"    // OrbitElements, RefPlane, PlaneAngles
#include "recorder.h"  // RecSample / recRow (the flight recorder's row grammar)
#include "science.h"  // Experiment
#include "shipdef.h"  // PartsCatalog (the part types the world is built from)
#include "sink.h"     // Sink (the one log outlet, #1685 P1)
#include "siminput.h" // TimeSeries
#include "staging.h"  // StageRow (the Staging window's cached table)
#include "timestep.h"  // scriptedClockMs (--sim-steps)
#include "terrain.h"  // TerrainBody
#include "worldstamp.h"  // the world-generation stamp (#1685 P0)
#include "transferplanner.h"
#include "seatplan.h"   // SeatAssign, pruneSeatPlan, seatPlanProblem
#include "ui.h"       // ImVec2, ImFont (ui.h pulls in imgui.h)
#include "vehicle.h"  // Vehicle
#include "keys.h"     // KeyBindings

// Render resources (render.cpp draws with them; main owns their lifetime).
struct Billboard;
class Mesh;
class PostFX;
struct Question;
class Shader;
struct Skybox;
struct Texture;

struct Kerbal;
struct SceneFrame;
struct System;

// Above this accel every ship coasts on rails and the Bullet world is not stepped.
// 11 == first accel above 10.
static const int kRailsWarp = 11;

/* Top of the warp ladder: the last WarpUp allowed. The cap is SoI resolution,
   not accuracy -- railsTick tests the SoI only at a tick's END, so a tick
   longer than a body's sphere flies past it. */
static const int kMaxWarp = 10000000;

// Toast lifetimes: wall-clock for UI toasts and live runs; sim toasts
// under --sim-steps age on the scripted clock (simToast, #1685 §6).
static const double kToastLife = 3.0;
static const int kToastVisible = 3;

/* How long the Docking window keeps showing a mate it could not otherwise show
   (#1039). The clock is Game::logClockMs -- wall ms live, scripted ticks under
   --sim-steps, so a pinned run's hold ages too (#1483). */
static const double kDockGoLife = 2.0;

// RMB click (pick a part) vs RMB drag (camera look).
static const int kPickClickPx = 6;
static const int kPickClickMs = 400;

struct ToastMsg {
    std::string text;
    double born;   // seconds: SDL_GetTicks()*0.001 (UI + live); scripted clock under --sim-steps (simToast)
};

// One open part window (right-clicked part); dropPartWindowsFor drops them
// with the ship.
struct PartSel {
    Vehicle *ship = nullptr;
    size_t part = 0;    // index into ship->parts
    double t = 0;       // sim seconds at selection
    int mx = 0, my = 0; // mouse at pick, window pixels (window placement)
    /* Window layout, written by drawPartWindows. Placement is NOT one-off:
       size is unknown until imgui auto-fits (two frames) and the window is
       AlwaysAutoResize, so a window placed clear can grow into its neighbour.
       ask* is where WE asked; any other Pos is the player's drag. */
    bool placed = false;
    float askX = 0, askY = 0;
    float winW = 0, winH = 0;
    bool userMoved = false;
    /* THE 2 Hz INSTRUMENT CADENCE (#734), per WINDOW rather than per program:
       a static in drawPartWindows would be SHARED by every open window and
       mismatch each other's identity, so the hold silently dies. Lives here so
       a held number dies with its window and its ship. */
    double nextRead = 0.0;    // wall seconds (ImGui::GetTime) of the next publish
    /* Worst LOADED frame since the last publish, as ONE sample rather than
       four maxima: q/Mach/AoA came from the same instant as the watts, so the
       published rows stay internally consistent. Frame-sampled -- see
       gameui.cpp. */
    double holdWatts = 0.0, holdQ = 0.0, holdMach = 0.0, holdAlpha = 0.0;
    /* Whether the held frame had an angle to hold (#732): a surface broadside
       bills peak watts with no usable lift frame, so the worst-loaded frame is
       where the angle goes missing -- the AoA cell prints a dash, q/Mach/watts
       carry on. */
    bool holdAngleOk = false;
    char flowRow[64] = "";    // the two published rows, formatted once per publish
    char wattsRow[64] = "";
    /* The hull Form rows (#1090) ride the same 2 Hz cadence but are NOT held
       here (#1114): the hull's flow is one ship-level figure, so the worst-frame
       window and published samples live on Vehicle::HullFlowPub -- per-card
       holds printed two q's for one hull. Only the last-drawn strings are kept. */
    char formRow[96] = "";
    char formFlowRow[64] = "";
    char formWattsRow[64] = "";
};

/* The active ship's per-frame state (render frame): render.cpp writes it, the UI
   readouts and the transfer planner read it. */
struct ShipView {
    /* Which ship this describes (nullptr = none). The imgui pass changes the
       active ship itself, so later windows read a stale snapshot; on a shipless
       boot it is never taken at all (#235). */
    Vehicle *ship = nullptr;
    // render-frame (ship->frame) state; an unfilled snapshot reads zeros
    glm::dvec3 pos = glm::dvec3(0.0);
    glm::dvec3 vel = glm::dvec3(0.0);
    // the surface frame (the body's rotating frame, when the ship is on one)
    glm::dvec3 surf_pos = glm::dvec3(0.0);
    glm::dvec3 surf_vel = glm::dvec3(0.0);
    // the orbit conic, in the ship's non-rotating (inertial) frame
    glm::dvec3 orbit_pos = glm::dvec3(0.0);
    glm::dvec3 orbit_vel = glm::dvec3(0.0);
    /* orbit_vel brought back into the ship's OWN frame: flight markers read
       this, not vel -- inside the rotating surface frame vel is ground-relative,
       missing the ground's own motion, which tilts the markers off the plane the
       orbital overlay draws. */
    glm::dvec3 marker_vel = glm::dvec3(0.0);
    /* Do that velocity and conic have a direction/plane at all (#870)? A hull
       parked where |omega x r| vanishes has contact-residue conics, and a zero
       vector would make glm::normalize answer NaN. Logs dash and markers go
       absent rather than print NaN -- same rule as air_dir_valid below. */
    bool prograde_ok = false;
    bool normal_ok = false;
    /* The conic's OWN normal (OrbitElements::h_hat) in this render frame: unit
       when normal_ok, zero when not. From the conic, not cross(pos, marker_vel),
       because a #850 building bubble measures pos from the BUILDING, where that
       cross product is large, non-zero and points at nothing. */
    glm::dvec3 marker_h_hat = glm::dvec3(0.0);
    /* Unit line from the FOCUS BODY to the hull, in this render frame, for the
       +/- radial pair. A #850 building bubble's origin is the BUILDING, so its
       pos is the hull's offset from it and inside one the pair points along the
       station (#892). radial_ok keeps the billboard off a zero vector. */
    glm::dvec3 marker_radial_hat = glm::dvec3(0.0);
    bool radial_ok = false;
    /* Velocity relative to the AIR, in this render frame (#498). marker_vel is
       the CONIC's, mostly GROUND motion in an atmosphere; this comes from the
       law the forces themselves use (Vehicle::airRelativeVel). air_dir_valid is
       the aero's flow floor plus "there is air": a jittery parked ship gets none. */
    glm::dvec3 air_vel = glm::dvec3(0.0);
    glm::dvec3 air_dir = glm::dvec3(0.0);
    bool air_dir_valid = false;
    OrbitElements o;
    // Inc/LAN/LPe measured in the plane the orbit map shows (Game::map.plane)
    // so the numbers describe the picture (#171); the 3D overlay draws THIS one.
    PlaneAngles plane;
    RefPlane ref_plane;
    // Transfer target's orbit normal about the same focus, same inertial frame
    // -- the map's "Target orbit" slot measures against it. Zero +
    // target_plane_ok false when no target is picked (or not in orbit), which
    // is also what uiRefPlane expects.
    glm::dvec3 target_h_hat = glm::dvec3(0.0);
    bool target_plane_ok = false;
    double distance = 0;  // |orbit_pos|
    double speed = 0;     // |orbit_vel|
    double mu = 0;        // the parent body's mu (the conic's)
    // attitude readouts (render frame)
    glm::dvec3 up = glm::dvec3(0.0);
    glm::dvec3 facing = glm::dvec3(0.0);
    glm::dvec3 facing_dir = glm::dvec3(0.0);
    glm::dvec3 vel_dir = glm::dvec3(0.0);
    // surface + orientation scalars (the SURFACE window)
    /* The altitude PAIR, computed once for every reader (SURFACE window,
       [surfinfo], flight recorder #674): one name per datum is the #626 lesson.
       alt_asl is above sea level and reads NEGATIVE where air is thickest
       (#245); alt_agl is above the ground actually under the hull. */
    double alt_asl = 0;
    double alt_agl = 0;
    double ver_speed = 0;
    double hor_speed2 = 0;
    /* Flight-path angle, rad, + = climbing (#675): orbit.h's flightPathAngle of
       this snapshot's conic -- what the ascent law steers, not what the ground
       sees. Exception to the "unfilled reads zeros" rule on purpose: a 0 here
       claims level flight, so states with no angle report none ([rec] dashes). */
    double flight_path = 0.0;
    double latitude = 0;
    double longitude = 0;
    double heading = 0;
    double pitch = 0;
    double roll = 0;
    // telemetry, sampled once per drawn frame
    TimeSeries energy_series;
    TimeSeries angmom_series;
};

/* Flight HUD SESSION state (Game::hud), not save state: the render.cpp-written
   ShipView plus the Telemetry window's series and per-cell selections. */
struct HudState {
    ShipView view;

    // Per-frame timing samples for the Telemetry window (wall-clock x-axis).
    TimeSeries perf_events;
    TimeSeries perf_logic;
    TimeSeries perf_jobs;
    TimeSeries perf_refresh;   // the 3D state pass (render.cpp refreshWorld)
    TimeSeries perf_render;    // the paint pass + imgui (GL command issue)
    TimeSeries perf_present;
    // Which series each Telemetry cell shows (0..7, see kSeries in gameui.cpp).
    int telemetry_sel[4] = {0, 1, 2, 3};
    /* Which channels the Recorder window draws (#972), indexed by kRecChans.
       Real state, not a window-body static, so the harness can see a player's
       choice; no reset exists on purpose -- a preference. Defaults come from
       recorder.h's table, seeded on the window's first draw. */
    bool rec_chan[kRecNumCh] = {};
    bool rec_seeded = false;
    /* Whether the Recorder plot still follows the ring (#972). The x range is
       re-asked every frame (implot fits an axis once, ever); stands down when
       the pilot scrolls or drags, and the window's Fit hands it back. */
    bool rec_fit = true;
    /* #990: the sample the Recorder readout is frozen on. A MISSION time
       (RecPoint::sim_t), not a ring index -- the ring wraps and rolls, so an
       index would name a different sample next frame. Unpinned the readout
       follows the mouse; pinned it stays for comparison or screenshots. */
    bool rec_pinned = false;
    double rec_pin = 0.0;
    /* The Docking window's [dockwin] line (#1026) next speaks on the log clock
       (Game::logClockMs), on the 2 Hz cadence #734 set for the part windows: a
       gauge that goes quiet at 100x stops existing exactly when the hulls are
       being flown hardest. */
    double dock_next_read = 0.0;
    /* #1243: same cadence again for the HSI window's [hsi] line. Separate stamp
       because #1253 split Dock/HLS into two windows that can both be open in the
       same frame: one stamp would starve whichever draws second to silence. */
    double hsi_next_read = 0.0;
    /* #1272: the HSI card's off-scale marks, latched -- a mark releases a tenth back
       inside full scale (hsi_offscale.h::kOffScaleReleaseFrac), because a pilot hand-
       flying the localizer sits ON that edge. State here, not a static; hsi_off_nav is whose. */
    hsi::OffScale hsi_off_lat, hsi_off_glide;
    StaticBuilding *hsi_off_nav = nullptr;
};

/* VAB editor SESSION state (Game::vab), not save state: the build tree round-trips
   through the ship-def files. */
struct VabState {
    BuildShip build;                       // physics-free (shipdef.h)
    /* Top bar's save-name buffer, seeded from the build on first entry. Here,
       not a drawVabUI static, so load and clear keep it in step with the tree
       they replace. */
    char saveName[128] = {0};
    glm::dvec3 center = glm::dvec3(0.0);   // bbox center of the parts (S frame)

    // Names, not pointers, so they survive; "" falls back to g.home / "pad" / the
    // default launch site.
    std::string bodyName;
    std::string scenarioName;
    std::string siteName;      // launch building id ("" -> first VAB_LAUNCH_PAD)

    // Build-part indices; -1 = none.
    int hover = -1;
    int selected = -1;
    /* The part a staging-ladder row is under the mouse (#1022): kept separate
       from `hover`, which the 3D pick owns. Draw-only: no editor op reads it. */
    int listHover = -1;
    std::string armed;     // catalog part name armed from the palette ("" = none)
    int hoverNode = -1;    // stack-node index on the hover parent
    int hoverParent = -1;  // the build-part the ghost would attach to

    // --- the placement ghost (the armed part / subassembly's preview) ------
    bool ghostValid = false;
    bool ghostSurface = false;              // surface attach (vs stack node)
    glm::dvec3 ghostPos;                    // ghost pose (S frame) when valid
    glm::dmat3 ghostRot;
    glm::dvec3 ghostPoint, ghostNormal;     // parent-local surface contact
    std::string ghostParentNode, ghostChildNode;   // stack ghost's mated ids
    /* #1151: which of the armed part's stack ends mates the hovered node.
       false = child stands ON the parent; true = ends nose to nose, what two
       docking ports need. ghostFlipArm ties the player's choice to that arm;
       an untouched ghost takes the auto rule (port onto port flips by itself). */
    bool ghostFlip = false;
    std::string ghostFlipArm;   // "" = the player has not spoken this arm
    // Pending roll for the armed part (deg); stored on the placed part then reset.
    double ghostRoll = 0.0;
    double ghostRollUsed = 0.0;  // the effective (snap-rounded) roll the
                                 // current ghost solves + placement stores
    bool ghostRoot = false;      // the ghost is the ROOT of an empty build
    int ghostAssembly = -1;      // subassembly previewed (-1 = the armed part)
    std::vector<SymClone> ghostClones;   // the extra symmetric ghosts

    // --- placement modifiers ---------------------------------------------
    int symmetry = 1;   // radial copies for SURFACE placing (1..8)
    bool snapLen = true;   // distance snap (10 cm grid)
    bool snapAng = true;   // angle snap (10 deg grid)
    // holding Alt bypasses BOTH snaps while pressed

    // Fuel-link authoring: two-click pick (source, then destination).
    bool linkMode = false;
    std::string linkFromId;   // the clicked source ("" = not picked yet)
    int linkSel = -1;         // selected fuel-link index (-1 = none)

    // NOT part of the ship file; they outlive the build they came from. Placing
    // grafts a COPY.
    struct Subassembly {
        std::string name;   // display: "<ship> > <root part id>"
        BuildShip ship;     // its own tree, root at its own frame's identity
    };
    std::vector<Subassembly> subassemblies;
    int armedAsm = -1;       // armed subassembly (exclusive with `armed`)

    /* --- seat assignments (the VAB part window) --- Keyed by BuildPart::id, NOT
       the part index: the tree renumbers. Session-only: ship files hold no people.
       ANY entry means the player chose the crew; profileId 0 is a CHOICE -- "nobody
       in this seat", not an absence (#287). Dropped-and-announced when a part leaves. */
    using SeatAssign = ::SeatAssign;   // seatplan.h: the pure rules live there
    std::vector<SeatAssign> seatAssigns;

    // The VAB part window (dossier + seats): the build part it shows ("" =
    // closed). An ID, not an index -- the tree renumbers under the player's feet.
    std::string partWinId;
    int partWinMx = 0, partWinMy = 0;   // where it was opened (first-draw placement)
    bool partWinPlaced = false;

    /* #1151: the draft for a seam's name (BuildPart::undock_as). A persistent
       buffer because imgui's InputText edits a char array; nameEditId says which
       part it belongs to, so opening the card on another part loads that part's
       name instead of leaving the last one to be typed into it. */
    std::string nameEditId;
    char nameEdit[64] = {0};

    /* The Staging window's table, cached against a content hash of the build
       (#293): the window redraws every frame but the build only changes on
       edit. 0 means "no cache"; a real signature is FNV-1a over the whole build,
       so a stale entry shows at most a table one edit behind. */
    uint64_t stagingSig = 0;
    std::vector<StageRow> stagingRows;
    /* The build grouped by authored label, ascending (#1011): which parts ride
       each label and what they answer to. The Staging ladder draws it
       top-to-bottom, so the first press sits on the bottom rung (#1022). */
    std::vector<StagingLabel> stagingGroups;
    /* Staging edits taken back by Ctrl+Z / the window's Undo (#1013): one entry
       per edit, oldest first, naming the labels that edit moved. Labels only --
       place/delete/detach/clear destroy parts and have no undo by #1013's scope.
       Cleared with the other caches whenever a load or clear replaces the build. */
    StagingUndo stagingUndo;
    /* The Staging window's "Fuel link staging" switch (#1031): Auto-stage ranks
       its cuts by the fuel chain instead of part depth (autoStage's doc). Editor
       state, not ship state -- the ship file carries the answer once the plan runs. */
    bool fuelStaging = false;
    /* The Staging window's "Stage from scratch" switch (#1035): derive the ladder
       from the tree with no authored- or ignition-order protection. Editor state
       for the same reason as above -- replaced numbers live on the Undo stack. */
    bool stageFromScratch = false;
    /* id -> index into vab.build.parts, rebuilt with the rows and keyed by the
       same signature (#527). Indices rather than pointers: the parts vector
       reallocates as the player builds. Rebuilt only when the signature moves,
       i.e. once per edit; see ensureStagingCache's caller in gameui_vab.cpp. */
    std::unordered_map<std::string, int> partIndex;
    /* Bit k: vab.build's part i, def node k, is used by a stack edge. Describes
       vab.build only -- subassembly ports are NOT in here. Filled by
       BuildShip::fillNodeTaken at the top of each reader, so it cannot be read
       stale; both readers share it so the green dot and the click agree (#542). */
    std::vector<uint64_t> buildNodeTaken;
};

/* Orbital map SESSION state (Game::map), not save state: a fresh boot starts
   on the defaults. map.plane is NOT just chrome: ShipView's Inc/LAN/LPe are
   measured in it (see ShipView), so the readouts follow the picture. */
struct MapState {
    // Meters per pixel. A boot seed only: the first draw fits it to the focus.
    float scale = kMapMinScale;
    // RefPlaneMode (frame.h). ImGui::Combo needs an int*.
    int plane = kRefEquator;
    // Pan offset from the window center, in pixels (P4 navigation).
    ImVec2 pan = ImVec2(0.0f, 0.0f);
    // Right-click cycles chrome: 0 = full window, 1 = bare map, 2 = no chrome.
    int mode = 0;
    /* The body and ship this view was last fitted to, which latch the fit: it
       re-runs only on a focus change (SOI crossing, a new ship) or "Reset view",
       so a maneuver does not drag the camera. Both are compared only, never
       dereferenced; clearEphemeralState nulls them with the world they belong to. */
    TerrainBody *fit_body = nullptr;
    Vehicle *fit_ship = nullptr;
    /* The player has wheeled or panned since the last fit. A focus change
       then leaves their framing alone -- the fit is the opening view, and
       "Reset view" asks for it back. */
    bool posed = false;
    /* What the last map draw marked (#872): how many marks, in which imgui frame.
       The FRAME, not sim time: --map-dump runs after the state pass and before the
       next NewFrame, so "count == stamp" means "a window drew these just now".
       Session state, cleared with the world: a load moves g.time BACKWARDS. */
    int station_marks = 0;
    int station_marks_frame = -1;
    /* Which body that count belongs to, compared only (never dereferenced) like
       fit_body above: a frame whose focus changed -- SOI crossing, a Tracking
       "Fly" click -- must not pair Kerbin's count with a Mun row. */
    TerrainBody *station_marks_focus = nullptr;
};

/* Presentation collaborators (#1685 P1 step 4): step WRITES request flags,
   the toast queue and the free-cam pose, and READS cam_speed/hud/map. All
   references into Game -- the adapter acts on the writes (step 3's idiom). */
struct View {
    Camera *&cam;                 // alias of Game::camera: assigned once post-ctor
    int &cam_speed;               // events.cpp changes it; step reads it per free-cam tick
    bool &impactFlashRequested;   // step sets on a player-ship impact; adapter clears it
    const HudState &hud;          // step reads hud.view: ref plane + recSample columns
    const MapState &map;          // map.plane for the [orbitlog] ref plane
    std::vector<ToastMsg> &toasts;   // on-screen queue; pushed via pushToast (cap included)
    RecRing &rec_ring;            // the recorder window's history (#972), ring side
    bool &ring_armed;             // the ring's clock starts at ITS first sample
    Uint32 &ring_t0_ms;           // the ring's own baseline (the trace may never open)
    bool &rec_paused;             // window transport: paused drops the ring copy only

    /* Game::toast's queue rules verbatim: lazy expiry, then overflow off the
       front. The [toast] log line is sim output and rides Sink instead. */
    void pushToast(const char *text, double now) {
        while(!toasts.empty() && now - toasts.front().born >= kToastLife) {
            toasts.erase(toasts.begin());
        }
        toasts.push_back(ToastMsg{text, now});
        if(toasts.size() > (size_t)kToastVisible * 2) {
            toasts.erase(toasts.begin());
        }
    }
};

/* The sim's toast, one format, two destinations (#1685 §6): the [toast] log
   line -- an e2e anchor -- via Sink, and the on-screen queue via pushToast.
   `now` is clock seconds: live = SDL wall, scripted = the scripted clock. */
void simToast(Sink &sink, View &view, double now, const char *fmt, ...);

/* Surface Map SESSION state (Game::surfmap), not save state: pixels re-baked from
   the body on demand; teardown replaces the struct wholesale (resetForNewWorld).
   valid is also the clock-stamped cache's, cleared by invalidateClockStampedCaches
   on a clock jump; in_flight is NOT -- its continuation still runs. */
struct SurfmapState {
    /* null = the active ship's parent, else the system home. A pick of a body
       in THIS system, so it outlives a same-system teardown -- those are the
       same TerrainBody objects -- and dies where the bodies do (installSystem). */
    TerrainBody *body = nullptr;
    bool shade = true;    // bake the terminator (the "Sun shading" box)
    // Which picture the sweep paints, and at what level (#745). Painting the sea
    // is a PICTURE (kMapGroundOcean), not a coat over one; the terminator stays a
    // box because it reads on top of any of them.
    int map_type = kMapGround;
    int level = kLevelGround;
    // Overlay-only, so unlike the two above it needs no re-bake.
    bool site_labels = true;
    // The last computed map (surfmapCompute publishes it atomically). px is the
    // base for whatever type was baked; shade_px is the terminator overlay drawn
    // over it. A TYPE change re-bakes the base; toggling shading is a free show/hide.
    std::vector<unsigned char> px;       // RGBA8, w*h
    std::vector<unsigned char> shade_px; // RGBA8 overlay, w*h
    int w = 0;
    int h = 0;
    std::string body_name;
    // What the published buffers actually ARE, so switching map type (or level)
    // re-bakes instead of showing the previous picture under the new label
    // (#745). The cursor readout checks this pair too: while a re-bake is in
    // flight the pixels on screen belong to the PREVIOUS body (#687).
    int baked_type = kMapGround;
    int baked_level = kLevelGround;
    /* The world stamp when these pixels were REQUESTED (#1637, #1685 P0): colour, cuts and
       spans are measured by the root walk, so when the body's generation OR seed moves the
       window re-bakes. built 0 = unmeasured, shown on screen (#1641). */
    WorldStamp baked_stamp;
    /* The sim instant these pixels were baked at (#746). The map is a snapshot;
       it draws a temperature field now, and a frozen hot spot reads like weather
       that has stopped. The window prints this beside the checkboxes so the
       staleness is at least visible; --surfmap-log carries the same number. */
    double baked_t = 0.0;
    /* What the temperature layer published with these buffers, and NOTHING MORE
       than the two readouts read: the cursor's kelvin needs the anchor, knob and
       star baked under, a refusal needs a reason. The sweep's statistics live in
       --surfmap-log; a second copy is a second place to be wrong (#687). */
    bool temp_ok = false;
    double temp_anchor_K = 0.0;
    double temp_knob = kEvenShareUnauthored;
    /* [phase rad] and the lag these pixels were painted with (#794), same trio
       and same reason: a lagged picture read through the unlagged cosine prints
       a number the picture never painted. The sentinel means the bake tracked
       the light -- what every shipped body does until a file authors a tau. */
    double temp_lag_tau = kLagTauUnauthored;
    /* The star direction these pixels were baked with: the number beside a pixel
       has to be THAT pixel's number, so it is the bake's sun, not the sim's now
       -- the frames move underneath the snapshot (#687). baked_sun_valid=false
       means there is no terminator at all (the body IS the star). */
    glm::dvec3 baked_sun_dir = glm::dvec3(0.0);
    bool baked_sun_valid = false;
    /* Three words naming WHICH absence, for the cursor row (`ground - (no swing)`):
       a bare dash would merge the different absences back into one (#726). */
    std::string temp_block;
    /* One word naming which RUNG priced the anchor these pixels were painted from
       (#858): stated, taken from the air's datum, derived from sunlight and albedo,
       or SOLVED from a range. Set exactly when temp_ok is, so the cursor line
       carries one or the other; on a wind bake neither is set at all. */
    std::string temp_rung;
    /* The wind profile these pixels were coloured from (#769): the cursor's
       "wind 32.0 m/s east" must be the number the picture under it was drawn
       with, so it reads the BAKED body's table, not the body on screen while a
       re-bake is in flight. Empty with ok=false -- what keeps windAt()'s assert honest. */
    bool wind_ok = false;
    std::vector<WindLevel> wind_rows;
    std::string wind_block;
    /* What the BIOME layer decided about these pixels (#1571). The word comes from the body's law
       at the cursor's elevation, so only the verdict travels: a refused bake must not let the
       cursor answer as if it had painted one. */
    bool biome_ok = false;
    std::string biome_block;
    bool valid = false;
    int rev = 0;
    /* #839: the heights the last bake sampled, kept for the next -- terrainHeight()
       is the expensive half of a temp/wind/ground sweep. One slot keyed by NAME,
       not a body pointer (#296's address-reuse trap); another body or size replaces
       it. Read/publish both main-thread: before the job posts and in its continuation. */
    int elev_w = 0;
    int elev_h = 0;
    std::string elev_name;
    /* Shared rather than owned outright: a bake still running keeps its own
       reference while the slot moves on; what it reads is const. */
    /* What terrainHeight() answered -- double since #1567, stored here as float
       metres from the body centre (#841): subtract sea_r for elevation; a stored
       sample makes a hit and a miss the same number. 0.5 m steps on Earth here. */
    std::shared_ptr<const std::vector<float> > elev_grid;   // [elev_w * elev_h]
    /* Already ABOVE DATUM (grid value minus sea_r), which is what the temperature and wind ramps
       are priced from -- do not subtract again. */
    double elev_lo = 0.0, elev_hi = 0.0;
    // Jobs posted but not landed (the window shows "mapping ...").
    int in_flight = 0;
    // M: one-shot compute request (events.cpp sets, the state pass consumes).
    bool compute_requested = false;

    /* The world was replaced -- quit-to-title, new game, load. Build the
       replacement and move the survivors across, so a field added here resets by
       default instead of leaking the dead game's state (#346). Survivors: window
       boxes, body, rev, in_flight. The #839 elevation slot is NOT one. */
    void resetForNewWorld() {
        SurfmapState fresh;
        fresh.body = body;
        fresh.shade = shade;
        fresh.map_type = map_type;
        fresh.level = level;
        fresh.site_labels = site_labels;
        fresh.rev = rev;
        fresh.in_flight = in_flight;
        *this = std::move(fresh);
    }
};

// Biome::None when the body has no classifiable surface or terrain is not ready.
struct PoseSituation {
    Biome biome = Biome::None;
    SciSituation situation = SciSituation::Landed;
};
inline PoseSituation poseSituation(const TerrainBody *body, const glm::vec3 &dir,
                                   double altAsl, bool grounded) {
    const double atmoTop = body->surface.atmosphere.top();
    const SciSituation situation =
        situationFor(grounded, altAsl, atmoTop,
                     orbitCutAlt(body->rot_frame->soi, body->seaLevelRadius()));
    if(!body->hasClassifiableSurface() || !body->ready) {
        return { Biome::None, situation };
    }
    return { biomeAt(dir, body->params()), situation };
}

/* The question card (drawQuestion, gameui.cpp). The pure rules live in
   question.h: answered on a LATER frame, so onAnswer must capture IDENTITY
   (a name, an id), never a pointer -- the subject can be gone by then. */

/* Log gates: each throttled log needs its own "last fired" clock, or only the
   first one fires. Wall-clock unless --sim-steps swaps in the tick clock for a
   scripted run (#472): a SIM-clock gate prints nothing while paused and floods
   at warp (#374). All share --orbit-interval except the fixed-cadence ones. */
enum LogGate { kGateOrbit, kGateDbg, kGateInfo, kGateAtt, kGateShake,
               kGateCam, kGateEva, kGateDrag, kGateTerrain, kGatePlane,
               kGateSkyDim, kGateXfer, kGateDv, kGateCompound, kGateProxSnap,
               kGateSpin, kGateMass, kGateFuel, kGateDrain, kGatePower,
               kGateSteer, kGateSlew, kGateAscent, kGateRec, kGateSolar,
               kGateBldg, kGateRelVel, kGateSurfMark, kGateTgtMark, kGateLeg,
               kGateDockHud, kGateGateHud, kGateFleet, kGateForce, kGateMap,
               kGatePadShadow, kGateProp, kGateWater,
               kGateCount };

/* A headless test hook (cli.h --atlas-dump / --map-dump): fires act() once, at/after
   ms on the schedule clock (Game::schedClockMs()). Registered at boot by
   installHeadlessHooks (main.cpp); registration order within a phase IS the firing
   order. Under --sim-steps hooks at the SAME ms can sample clocks a tick apart. */
struct GameHook {
    int ms;
    bool fired = false;
    std::function<bool(Game &)> gate;   // empty = always eligible
    std::function<void(Game &)> act;
};

/* Where in the frame a phase's hooks are polled. The split is semantic: a
   hook that tears the world down runs before the scene is read; --map-dump
   needs the g.hud.view that sc.refresh fills. */
enum HookPhase { kHookPreScene,    // before the live scene's update
                 kHookPostUpdate,  // after sc.update
                 kHookPostRefresh, // after sc.refresh
                 kHookPhaseCount };

struct Game {
    // --- borrowed subsystems (main creates + deletes) ---------------------
    /* The one log outlet (#1685 P1): supplied by main, and every row the tick
       path writes goes through it -- tick.cpp touches no stdout directly. */
    Sink &sink;
    Renderer &display;
    PostFX *postfx;
    /* The named crew pool (crew.h). Borrowed like the rest: main loads it from
       --kerbals, a save replaces its contents. A minted capsule seat takes its
       name from here. */
    CrewRoster &roster;
    System &sys;
    TerrainBody *sun;
    TerrainBody *home;
    TerrainBody *titleBody = nullptr;   // chosen ONCE per system, built sync at boot
    GameArgs &args;
    Uint32 sim_win_id;
    Uint32 loop_start_ms = 0;   // set once the main loop is about to start

    // A member so the clock hook can invalidate its state.
    TransferPlanner xferPlanner;

    /* The strip this hull is flying at (#1243): the TARGET window's GROUND row.
       ONE selector, because the HSI card (gameui_instruments.cpp) and the
       approach gates
       (render.cpp, #1345) must be about the same airfield -- a gate ladder at
       the wrong strip is a confident lie. */
    StaticBuilding *hsiSite() const {
        const TransferPlanner::XferTarget *xt = xferPlanner.target();
        return (xt != nullptr && xt->kind() == TargetKind::ground) ? xt->site : nullptr;
    }

    // A silent no-op without a device (audio.h).
    Audio audio;

    // --- cameras -----------------------------------------------------------
    Camera *camera = nullptr;   // orbit + free + first person (`camera->mode`)
    int cam_speed = 1;
    // Chase-cam rumble under high proper acceleration (see render.cpp).
    glm::dvec3 shake_off = glm::dvec3(0.0);
    glm::dvec3 shake_ang = glm::dvec3(0.0);
    Uint32 shake_last_ms = 0;
    /* The rumble's own random stream, fixed at boot: what made a scripted run
       irreproducible was the NUMBER of draws and wall-clock dt, not std::rand()'s
       seed. Determinism matters beyond the log: focusPoint += shake_off feeds the
       terrain LOD, which owns the ground's collision bodies (#475). */
    uint32_t shake_rng = 0x9e3779b9u;
    double shakeRand() {   // [-1, 1)
        shake_rng = shake_rng * 1664525u + 1013904223u;   // LCG (numeric recipes)
        return (double)shake_rng * (2.0 / 4294967296.0) - 1.0;
    }

    /* #876: how much the ship-focus turntable leans on the local vertical instead
       of the hull's attitude (-1 = nothing framed yet, so the first ship frame
       snaps). Damped through Game::smoothingDt so --sim-steps replays the ramp.
       The latches belong to cam_ground_ship; a pointer change re-arms them. */
    double cam_ground_w = -1.0;
    Uint32 cam_ground_w_ms = 0;
    double cam_ground_still = 0.0;    // continuous seconds grounded
    bool cam_ground_on = false;       // surface frame latched in
    Vehicle *cam_ground_ship = nullptr;

    /* The scene stack: back() is the live scene, never empty (see scene.h). Each
       frame carries the camera pose to hand back when it is popped. */
    std::vector<SceneFrame> sceneStack;
    VabState vab;

    /* Headless test hooks (cli.h --atlas-dump / --map-dump), registered at boot
       by installHeadlessHooks (main.cpp), fired once each by fireHooks. A SINGLE
       hook's ms is -1 = never; repeatables pass ms >= 0. `fired` latches so each
       hook fires at most once per run. */
    std::array<std::vector<GameHook>, kHookPhaseCount> hooks;
    // Unlatched hooks per phase; lets fireHooks skip a phase with none.
    std::array<int, kHookPhaseCount> hooks_pending = {};
    // Set by the first fireHooks; addHook asserts boot-time registration only.
    bool hooks_polled = false;
    void addHook(HookPhase phase, int ms,
                 std::function<bool(Game &)> gate,
                 std::function<void(Game &)> act);
    void fireHooks(HookPhase phase);

    // What save_game records -- not args.system_file. Updated by switchSystem.
    std::string systemPath;

    std::string gameName = "game1";
    /* The stored form of THIS game: the saves/ dir it writes into, named
       <YYYYMMDD_HHMMSS>-<gameName> (save.h). Empty = never claimed one. */
    std::string gameId;
    /* Extra trees the Load sheet lists games from, beyond the player's saves/
       dir -- which is never in here and never needs to be. Writing a save still
       goes to saves/<gameId>/ only; these are read-only sources for the sheet.
       Game Debug's fixture checkbox toggles kFixtureRoot (save.h) here. */
    std::vector<std::string> extra_save_roots;

    /* Game Debug's dev-vehicles switch, and the only thing that sets it: the VAB
       Load picker lists kFixtureVehicleRoot ("testship": true) defs alongside
       stock and player. Read-only -- the editor still saves to the data dir's ships/. */
    bool dev_vehicles = false;

    // --- the clock ----------------------------------------------------------
    int time_accel = 1;
    double time = 0;   // the analytic sim clock (s), advanced by the tick

    /* Bodies' orbits/spin are a pure function of `time`. Anything moving the clock
       OUTSIDE a tick must call these, or a paused game renders a stale epoch. */
    void syncRails() { sun->frame->UpdateOrbitRails(time); }
    /* A job captures cache_epoch at post time and skips its publish if it changed. */
    void invalidateClockStampedCaches() {
        xferPlanner.invalidateClockState();
        surfmap.valid = false;
        cache_epoch++;
        /* NOT the in_flight counters: a queued or running job still owes its
           continuation, and zeroing here lets a second sweep post on top of the
           first. installSystem zeroes them next to jobs.abort() -- the only place
           the continuations are discarded. */
    }
    /* A clock move OUTSIDE a tick (a load, --start-time); a system swap invalidates
       directly. */
    void setTime(double t) {
        time = t;
        syncRails();
        invalidateClockStampedCaches();
    }

    // --- one-shot on-screen messages (gameui.cpp draws the last N) ----------
    std::vector<ToastMsg> toasts;

    /* #1039: the last mate, held by NAME. updateDocking() writes it the tick the hulls
       join, because the Docking panel draws AFTER the gate has acted (#1040), so
       asking dockSituation() later never gets the verdict. Names not pointers: the
       absorbed hull is retired -- there is nothing left to point at. */
    std::string dock_go_a, dock_go_b;
    double dock_go_at = -1.0;   // log clock (0.001*logClockMs), -1 = never

    // --- the fixed-timestep loop (tick.cpp) ---------------------------------
    /* The per-frame clock product (#1685 P1 step 4): the loop fills frame_now_ms
       each iteration, the tick tail re-stamps scripted when it spends the budget,
       the ctor seeds currentTime. tick reads no SDL clock; scripted never advances it. */
    ClockSource clock;
    /* Control routing (#1685 P1): syncObservation derives these once per frame so
       the tick branches on no scene/camera state. Nothing touches the scene or
       camera mode between that derivation and the tick, so the value holds. */
    bool ctl_pilot = false;
    bool ctl_free_cam = false;
    double accumulator = 0.0;
    const double dt = 1.0 / args.physics_hz;   // --physics-hz (60 default)
    /* How far one logic tick advances AT THE RUNG the game is on right now: dt at
       every off-rails warp (warp buys ticks, not coarser ones -- #1269), the whole
       dt*time_accel hop on rails, 0 while paused. A function, not a frame-armed
       field: the tick loop changes time_accel mid-tick (tick.cpp:308/:328). */
    double tickSim() const {
        return (time_accel > 0 && time_accel < kRailsWarp) ? dt
                                                           : dt * (double)time_accel;
    }
    // Counts TICKS, not the Bullet substeps inside each one.
    long long logic_ticks = 0;

    // jobs.poll() runs the finished jobs' main-thread continuations (job.h).
    JobRunner jobs;

    // --- the wall-clock log gates (--orbit-interval; tick.cpp + xfer-log) --
    // Each log needs its own "last fired" clock, or only the first one fires. Both
    // conversions go through gateIntervalMs (cli.h): the gates count Uint32 ms,
    // so the range is the law and belongs with the flag that fills it (#673).
    const Uint32 orbit_log_interval_ms = gateIntervalMs(args.orbit_interval);
    // The recorder's cadence is its own knob (--record-interval, #662): a trace
    // at the log rate would be a 3 MB file for one ascent, and at the tick rate
    // it is one for a cruise.
    const Uint32 record_interval_ms = gateIntervalMs(args.record_interval);

    /* --- flight recorder (#662) --- A trace's identity sits HERE, not on a
       Vehicle: staging hands control to a different Vehicle and #297 retires the
       dropped half, so a vessel-hung recorder would close its own file mid-flight.
       A row's t= counts the log clock (logClockMs), which never runs backwards (#304). */
    struct Recorder {
        std::FILE *f = nullptr;    // null = not recording
        bool failed = false;       // the open failed: say it once, then stay quiet
        std::string path;
        Uint32 started_ms = 0;     // the log clock when the trace opened
        long rows = 0;
        /* The Recorder window's history (#972). Filled at the same gate and from
           the same sampler as the rows, whether or not --record is on: two samplers
           is how a graph and a trace start disagreeing. ring_t0_ms is the RING's
           own baseline, because the trace may never open. */
        RecRing ring;
        bool ring_armed = false;
        Uint32 ring_t0_ms = 0;
        /* The Recorder window's transport (#972). Only the ring answers to it: the
           trace file keeps writing whether or not a plot is frozen. While paused the
           sampler still runs and the sample is dropped, so resuming picks up the
           CURRENT state. Starts PAUSED: the graph holds the flight the player chose. */
        bool paused = true;
    };
    Recorder rec;
    /* Open the trace (game.cpp): called from the tick, the first time a row is due,
       so the game dir it lands in is whatever the run has claimed by then. now_ms is
       that tick's logClockMs reading -- rows count from it, first reads t=0. False =
       could not open, printed once then left: a broken recorder must not spam. */
    bool openRecorder(Uint32 now_ms);

    /* --sim-steps (cli.cpp) makes a scripted run reproducible (#472): one tick's
       worth of accumulator per frame, and a fixed number of FRAMES. Off rails a frame
       runs --time-accel of those ticks (#1269), so a press of N ms still covers
       N*time_accel ms of SIM. Counts FRAMES, not g.time: g.time can rewind or stop. */
    long long sim_steps_left = -1;     // < 0: off. Else FRAMES still owed.
    double sim_seconds_ran = 0.0;      // sum of tickSim(): what the run simulated
    /* #402: the sim time tick.cpp's 10-frame catch-up cap threw away. Off rails the
       accumulator is already sim seconds; on rails it is wall seconds, converted at
       tickSim(). Non-zero means this run is shorter than --timeout x --time-accel
       asks for -- a "sim seconds" assertion then lies on one box, holds on another. */
    double sim_seconds_dropped = 0.0;

    /* A PNG encode runs on a worker, so its toast lands a frame or two after the
       key; if the frame budget runs out first the run never reports its own shot.
       Hold the exit while one is in flight, bounded so a wedged worker can't hang. */
    bool shot_inflight = false;
    int shot_exit_grace = 0;
    static constexpr int kShotExitGraceFrames = 600;

    /* The clock --sim-press / --sim-mouse / --sim-mode / --ui-* schedules are
       keyed to. Always run-relative ms (t=0 when the main loop starts), so a case
       file's delays keep their meaning; scripted mode just measures that elapsed
       run time by scripted frames instead of the wall clock. (#1685 P1 step 4:
       the body moved to ClockSource::nowMs in clock.cpp -- these forward until
       the callers move on touch.) */
    Uint32 schedClockMs() const { return clock.nowMs(); }
    // The clock the periodic state logs gate on: process-relative ms when the
    // wall clock is in charge (that is what --orbit-interval has always meant).
    Uint32 logClockMs() const { return clock.logNowMs(); }

    /* dt for a low-pass filter a PLAYER must feel in real seconds (camera rumble,
       sky fade) but a SCRIPTED run must replay: under --sim-steps the tick is its
       step. The wall-clock branch is exactly what it always was. #475. */
    double smoothingDt(Uint32 &last_ms) const { return clock.smoothingDt(last_ms); }

    // True once per interval_ms, stamping the gate as it fires.
    bool logDue(LogGate gate, Uint32 now_ms, Uint32 interval_ms) {
        assert(gate >= 0 && gate < kGateCount);
        Uint32 &last = log_last_ms[(size_t)gate];
        if(now_ms - last < interval_ms) { return false; }
        last = now_ms;
        return true;
    }
    std::array<Uint32, kGateCount> log_last_ms = {};

    // --- --pose-jitter (render.cpp) -----------------------------------------
    /* The previous DRAWN sample plus what it was taken against. Re-armed whenever
       the ship, its Frame or the wall-clock gap changes, so a handoff / ship switch
       never reads as a jitter spike. prev_* compare as identities, never
       dereferenced. */
    bool pose_jitter_armed = false;
    Vehicle *pose_jitter_prev_ship = nullptr;
    Frame *pose_jitter_prev_frame = nullptr;
    std::chrono::steady_clock::time_point pose_jitter_prev_t;
    glm::dvec3 pose_jitter_prev = glm::dvec3(0.0);
    glm::dvec3 pose_jitter_prev_nose = glm::dvec3(0.0, 0.0, 1.0);

    // --- input / selection state -------------------------------------------
    bool running = true;
    bool rmbCam = false;            // RMB held over 3D: camera look
    // The in-progress RMB gesture (events.cpp): a short still press is a click.
    int rmbDownX = 0, rmbDownY = 0;
    Uint32 rmbDownMs = 0;
    int rmbMoved = 0;               // |xrel| + |yrel| while held
    /* MMB held over 3D: pans the camera's AIM, which does not move the camera
       (#919). Same click/drag split as RMB -- the same kPickClick thresholds --
       so a tap there means "put the subject back in the middle". */
    bool mmbCam = false;
    Uint32 mmbDownMs = 0;
    int mmbMoved = 0;
    /* Cursor position and the LMB edge, fed by the EVENT queue (events.cpp), not
       polled from SDL_GetMouseState: the poll reads the DEVICE, which pushed events
       never update, so --sim-mouse could move the camera while the VAB sat frozen.
       lmbPressed is a one-frame edge: --sim-mouse's DOWN+UP lands in one poll. */
    int mposX = 0, mposY = 0;
    bool lmbPressed = false;    // one-frame edge; cleared by poll_events
    bool poly_mode = false;         // F11 wireframe
    bool screenshot_requested = false;
    /* Every Vehicle in the world, in spawn order, OWNED here -- the one
       authoritative list the Ship List, F6, tick, saves and planner all read.
       Ordering invariant: these die BEFORE the bodies they reference (resetWorld
       / switchSystem), or the tick follows freed memory. */
    std::vector<Vehicle *> vehicles;

    // The player-controlled ship (every vessel is in `vehicles` above).
    Vehicle *ship = nullptr;
    // `kerbal` is the one most recently EVA'd (the V toggle-back); `lastShip` the
    // ship they came from.
    Kerbal *kerbal = nullptr;
    Vehicle *lastShip = nullptr;

    /* The frame the ONE Bullet world's static content (terrain collision leaves,
       building colliders) is expressed in: the active ship's frame, synced by
       syncWorldFrame() whenever it changes (#850) -- a ship can rest 56 km up in a
       non-rot frame. nullptr = no active ship yet. */
    Frame *worldFrame = nullptr;

    // --- part windows (pickAt opens one per right-clicked part) -----------
    std::vector<PartSel> part_sels;

    // --- render resources (render.cpp draws with them) ---------------------
    // FILE assets are registry-owned (get_*, shared); billboard quads free with them.
    Skybox *skybox = nullptr;
    Shader *skyboxshader = nullptr;
    Shader *lineshader = nullptr;
    Shader *partsshader = nullptr;
    BuildingsCatalog buildings;   // world-building types (res/data/buildings.json)
    /* The part types the world is built from (res/data/parts.json, or
       --parts). main loads it and moves it in; a save records only the file
       name, so a load resolves part names against whatever is live here. */
    PartsCatalog parts;
    Mesh *engine_plume_mesh = nullptr;
    Texture *engine_plume_texture = nullptr;
    Mesh *ref_circle_xz = nullptr;
    Mesh *ref_circle_xy = nullptr;
    // Ring's +/-X ticks: the plane overlay's node markers. +X is the ascending
    // side (the overlay pins its basis to the node line), so the two meshes can
    // carry the orbit map's green/red node colors.
    Mesh *ref_node_an = nullptr;
    Mesh *ref_node_dn = nullptr;
    // Unit segment 0 -> +X. --cam-gizmo draws it once per axis with the axis
    // and its length composed into the MVP (#876).
    Mesh *cam_gizmo_seg = nullptr;
    // 1 m square in its own XY plane (GL_LINE_LOOP). Two ladders share it: the
    // #1146 docking approach ladder and #1345's runway approach gates.
    Mesh *ladder_sq = nullptr;
    Billboard *front_indicator = nullptr;
    Billboard *prograde_indicator = nullptr;
    Billboard *retrograde_indicator = nullptr;
    Billboard *radial_in_indicator = nullptr;
    Billboard *radial_out_indicator = nullptr;
    Billboard *normal_plus_indicator = nullptr;
    Billboard *normal_minus_indicator = nullptr;
    Billboard *burn_indicator = nullptr;
    Billboard *relvel_indicator = nullptr;      // you − target (prograde icon)
    Billboard *relvel_retro_indicator = nullptr; // target − you (retrograde icon)
    /* Air-relative prograde/retrograde (#498): the direction the AIR sees you
       moving. Drawn only while there is air and the air-relative speed clears the
       flow floor, which is why a plane in flight shows a second diamond well off
       the green one -- at these speeds the green one is the ground's direction. */
    Billboard *air_prograde_indicator = nullptr;
    Billboard *air_retrograde_indicator = nullptr;
    /* #1145: the selected transfer target, marked the way the burn markers are
       marked -- a quad at indicator_dist from the eye, along the eye->target
       direction instead of along a burn. */
    Billboard *target_indicator = nullptr;

    // --- the draw toggles (the Settings window writes, render.cpp reads) --
    bool physics_debug_drawing = false;
    bool world_drawing = true;
    bool draw_starfield = true;
    bool draw_haze = true;           // distance fog on terrain, ocean, parts (#1497)
    bool terrain_shadows = true;     // sun-depth-map cast shadows (buildShadowMap)
    bool draw_ref_circles = false;   // the render frame's XZ + XY rings
    bool draw_orbit_plane = false;   // orbital plane + reference plane + node line
    float indicator_dist = 10.0f;    // the marker quads stand this far (m) from the eye
    /* F4: force arrows on the active ship -- engine, RCS and the aero law
       (gameui.cpp drawForceOverlay). Debug-facing, so not a Settings
       checkbox and not saved: it should be off by default for a fresh
       session. */
    bool show_force_overlay = false;

    // render.cpp skyGain: the gain the sky fades to when the sun is in view and the
    // camera is in sunlight. sky_dim = 1 disables the fade.
    float sky_dim = 0.25f;
    float sky_dim_cone = 25.0f;   // deg: half-angle of the "sun in view" cone
    // Low-passed in wall-clock seconds: the inputs are binary, so without this the
    // sky steps instead of ramping.
    double sky_fade = 0.0;
    Uint32 sky_fade_last_ms = 0;

    // One frame duration per painted frame, shared by every drawn disc (#1619). Calling
    // smoothingDt per part would hand the first one the frame and the rest a zero.
    Uint32 prop_spin_last_ms = 0;

    /* #1487: red screen flash on a hard impact. The sim reports it (printImpact
       sets impactFlashRequested); the adapter fades + applies it each frame
       (updateImpactFlash); drawImpactFlash paints it under the windows. */
    float impactFlash = 0.0f;        // 0..1 intensity
    Uint32 impactFlash_last_ms = 0;
    bool impactFlashRequested = false;   // sim set it; adapter clears it each frame

    // --- control-axis flips (the Settings window writes, tick.cpp reads) --
    bool flip_pitch = false;
    bool flip_yaw = false;
    bool flip_roll = false;
    // Gamepad stick dead zone (Settings writes; the main loop feeds the pad).
    float pad_deadzone = 0.15f;

    /* PILOT vs SAS on one axis (#421, #425 D-2): Settings writes it, --sas-policy
       overrides settings.json, tick.cpp mirrors it onto every ship each tick. Here
       rather than on the Vehicle because it is one control preference the player
       owns, not a property of a build (#600 asks whether that is the right scope). */
    SasPolicy sas_policy = SasStickOwnsAxis;

    // --- the key map (keys.h) --------------------------------------------
    KeyBindings binds;
    // Slot the Controls window is rebinding; -1 = not capturing.
    int rebind_capture_slot = -1;
    // What the capture does to the slot's key list: false replaces it (#1154's
    // only affordance), true adds the pressed key beside what is already there.
    bool rebind_capture_append = false;
    // Thrust latch (events.cpp toggles; tick.cpp keeps thrust on while set).
    bool thrust_latched = false;

    /* The gamepad (gamepad.h): polled per frame in the main loop. tick.cpp reads
       the flight sticks; gamepadActions() (events.cpp) takes the camera and the
       one-shot buttons. Held here because the whole Game shares it. */
    Gamepad gamepad;

    /* The ascent autopilot (#400): a law that flies a ship to a circular orbit.
       Empty until the Guidance window's Go (or --ascent) arms it; tick.cpp steps
       it after key input. Held here, not in Vehicle, because it is a mission:
       switching ships used to hand the law to the new one (#610 review). */
    std::optional<AscentLaw> ascent;
    Vehicle *ascent_ship = nullptr;
    /* The Guidance window's fields, kept out of the law on purpose (#612): a
       mission ends and the player wants to see what they had asked for, tweak
       it and re-fly. armAscent() is the one door from these to a flying law, so
       --ascent and a Go click arm the same way. */
    AscentAsk ascent_ask;
    /* Which law the Guidance window is offering to arm next: the index into its
       "type" combo. Game-owned rather than a window-body static, so
       clearEphemeralState can put it back with the world it was chosen against --
       a stale selection reads as a broken window (#612 review). */
    int guidance_type = 0;
    /* Arm the ascent law from ascent_ask on this hull. Nothing may be flying when
       this is called: a second law would steer the same aim setpoint and throttle
       lever. The assert is the contract for the next caller (#612's arbiter); the
       caller has decided the ask is worth flying -- this is the action, not the judgement. */
    void armAscent(Vehicle *v);
    /* Put the hull back in the player's hands: release both channels the law was
       holding (releaseAscent -- SlewFree latch and throttle lever), then drop the
       law. The first half matters: tick.cpp stops calling flyAscent once ascent is
       empty, so a Cancel mid-burn would leave the hull steering at a dead law (#610). */
    void cancelAscent();

    // The Flight Summary window payload, written by either ending of a flight.
    struct FlightSummary {
        std::string shipName;
        FlightLog log;
        double end_t = 0.0;
        int scienceGained = 0;
        int repeatScience = 0;
        std::vector<Experiment> newExperiments;
        /* #1553: this flight ended in an impact, not at the Runway. `lost_speed` is the
           closing speed that ended it; `lostExperiments` counts the findings that went
           down with the hull instead of into the Lab, `lostCrew` the seats that walked
           home from it. */
        bool lost = false;
        double lost_speed = 0.0;
        int lostExperiments = 0;
        int lostCrew = 0;
    };
    FlightSummary flightSummary;

    /* What an ending leaves behind (#1558): the seats that walked home, what their pockets
       held at the moment the hull died, and everything that was aboard -- which a recovery
       banks and a wreck prints. A wreck's crew come home empty-handed. */
    struct EndingTally {
        int crewHome = 0;
        int carried = 0;
        std::vector<Experiment> findings;
    };

    // --- science (career score + the unique experiments recovered) --------
    Career science;

    // Built from science.version; a version mismatch rebuilds, so it self-heals.
    std::vector<LabEntry> labRows;
    std::size_t labRowsVersion = std::size_t(-1);   // no cache built yet

    // Pre-built System Atlas rows (one per body, tree-ordered); same self-heal.
    std::vector<AtlasRow> atlasRows;
    std::size_t atlasRowsVersion = std::size_t(-1);
    /* #1334: what the Atlas list shows. The window's checkboxes write this and the
       rows rebuild on the next frame when it moves (atlasRowsFilter remembers the
       filter the cached rows were built with); --atlas-hide seeds it at boot. */
    AtlasFilter atlasFilter;
    AtlasFilter atlasRowsFilter;

    // --- the active ship's per-frame state + the Telemetry window ---------
    HudState hud;

    // --- orbit camera focus targets (the ship + every body; G cycles) ------
    struct FocusTarget { const char *name; TerrainBody *body; };
    std::vector<FocusTarget> focusTargets;
    int focusBody = 0;             // index into focusTargets

    // TAB hides the chrome for a clean screenshot. Window table: uiwins.h.
    bool ui_visible = true;

    // The big face (2x the UI font), created by main at ImGui init.
    ImFont *bigger = nullptr;

    // The Settings window state (apply_ui_style() rebuilds the style from it).
    int ui_style = 0;              // 0=dark (imgui default) 1=light 2=classic
    float window_rounding = 0.0f;  // imgui default
    float ui_alpha = 1.0f;         // global imgui alpha (window opacity)
    float ui_scale = 1.0f;         // DPI scale: fonts + style sizes

    // Audio master levels in [0,1] (Settings sliders; applied live).
    float sfx_volume = 1.0f;       // one-shots + the engine loop
    float music_volume = 0.5f;     // ambient music (background, not the star)

    // --- Orbital map state (gameui_map.cpp draws with them) ----------------
    MapState map;

    /* Presentation collaborators the kernel touches (#1685 P1 step 4): every
       reference into Game, built here -- the LAST target is map, so the
       declaration order holds. Declared after all ten targets on purpose. */
    View view;

    /* The per-frame input product (#1685 P1 S4.4): fillInputs() snapshots it at
       the loop's fill site; the tick reads CONTROL and log gates from here, never
       live SDL (the sim_steps exit reads leave in S4.7). */
    Inputs inputs;

    // --- world-stamped caches ------------------------------------------------
    // Bumped by invalidateClockStampedCaches(); a job drops its result on landing
    // if it has moved since.
    int cache_epoch = 0;
    /* Bumped when installSystem frees the bodies: a parked build (#1642) names one of
       them, so a mismatch means that TerrainBody no longer exists. */
    int body_generation = 0;

    // --- Surface Map state (gameui.cpp draws it; surfmap.cpp fills it) ---
    SurfmapState surfmap;

    /* --- control transitions (a keypress or a part/crew window button) --- */
    // V: put a seat occupant out, or hand control back to the last ship.
    void toggle_eva();
    /* kerbalEVA MINTS the Kerbal vehicle from a seat's suit Part; kerbalBoard
       deletes it and turns the suit back into a seat. Both refuse as noted. */
    void kerbalEVA(Part *suit);
    void kerbalBoard(Kerbal *k, Vehicle *ship, size_t part);
    // dropItem makes a free 1-part ship; pickUpItem re-parents it into `dest`.
    Vehicle *dropItem(Part *item);
    bool pickUpItem(Vehicle *itemShip, Part *dest);
    // World (ship-frame) position of a focus target.
    glm::dvec3 focusWorldPos(int i) const;
    TerrainBody *pickTitleBody();   // stores it in titleBody
    void parkTitleCamera();         // no-op until focusTargets is seeded
    // TAB: hide / restore the live scene's Persistent windows.
    void toggle_windows();
    void apply_ui_visible();
    // A scene entry always shows the UI (a TAB-hide must not carry over).
    void ensure_ui_visible();
    void apply_ui_style();
    // Settings persistence (settings.json). CLI beats the file field-by-field
    // (args.cli_given). Two load phases: args before the Renderer, Game+PostFX after.
    bool save_settings();
    void load_settings();
    // Takes control of `v` (releases + parks the current one).
    void select_vehicle(Vehicle *v);
    /* Space Center, no ship, paused. Cannot fail: startNewGame is the only
       caller and it refuses a running game first (asserted here). */
    void newGame();
    /* False if a game is running or the system switch failed (world untouched). */
    bool startNewGame(const std::string &name, const std::string &sysPath,
                      float exhaustScale, bool impactDamage, bool impactDestroy);
    std::string ensureGameDir();    // "" on a mint failure (a toast already fired)
    /* Claim a fresh saves/<stamp>-<gameName>/ NAME unconditionally: this STARTS a
       game, so it is not gated on one already being in charge the way ensureGameDir
       is. No directory is created (#1102) -- the first write materializes it. Sets
       gameId. False = unusable name, or 60 same-named EXISTING dirs in one second. */
    bool mintGameDir();
    /* Does NOT make `active` the player's ship -- the caller does. --load skips
       this (a save records live-or-railed state). */
    void settleVehicles(Vehicle *active);
    /* Refusal costs nothing (#302, #305): the whole save is built -- against the
       INCOMING system when it differs -- before installSystem tears anything down.
       Only a failure AFTER the switch costs the career, and that path says so on
       stdout and lands on the title. */
    bool loadFrom(const std::string &dir);
    // Quicksave (F5): the game dir's next quicksave-NN pool slot.
    void quicksave();
    // Quickload (F9): the newest quicksave of this game by mtime.
    void quickload();
    /* True iff the switch ran, so the caller must not run the heavy phase. */
    bool ensureSystemForSave(const std::string &dir, bool *switched = nullptr);
    /* The one list of state that belongs to a game and dies with it (#304). Three
       callers only: resetWorld, a SUCCESSFUL load, and newGame. The bug class is
       OMISSION -- whatever is unlisted survives the reset. The definition carries
       the rule and the two deliberate exceptions. */
    void clearEphemeralState();
    /* The only teardown. resetWorld = clearEphemeralState + the fleet + the warp,
       in the one order that is safe (refs first, then the vehicles they borrow,
       then the bodies' owners get to die). No job drain: no background continuation
       dereferences a Vehicle. */
    void resetWorld();
    /* Queue a world change (load / new game / quit to title) for the top of the NEXT
       frame: a teardown deletes Vehicles immediately where retire() defers, so one
       that runs inside drawUi frees what every LATER widget in the same frame
       borrows -- widget ORDER becomes load-bearing state (#304). */
    void requestWorldOp(std::function<void()> op);
    /* The frame loop only, next to sweepRetired(): run what the UI queued
       before anything reads the world this frame. */
    void runWorldOps();
    // resetWorld + enterTitle: the hub's "Return to title".
    void resetToTitle();
    /* Transactional (see game.cpp). `syncNames` are body NAMES to build
       synchronously; empty = the title backdrop. */
    void switchSystem(const std::string &path,
                      const std::vector<std::string> &syncNames = {});
    /* The install half of switchSystem, on an already-loaded system. Call it
       directly only to validate something against the new world between the load
       and the teardown (Game::ensureSystemForSave, #302). */
    void installSystem(System &&newSys, const std::string &path,
                       const std::vector<std::string> &syncNames);
    // Keeps the "ship" focus entry on the active ship (else a random non-star
    // backdrop).
    void syncShipFocus();
    // False + keeps the accel if any ship is not rail-eligible.
    bool enter_rails_warp();
    /* What one tick knows about each neighbour (#943). Built once by
       updateProximity(), read by that pass's own snapshot and by cullFarDebris(),
       which runs on the same tick right after it (tick.cpp). dist/rate are the
       numbers the engage/release decisions were made on. */
    struct ProxNeighbour {
        Vehicle *v;
        double dist;       // m, hull-to-hull gap (Vehicle::gapTo)
        double rate;       // m/s, > 0 = pulling away
        bool onRails;      // as this pass left it
    };
    /* Rebuilt every proximity tick, so a reader on the same tick can trust it;
       prox_stamp_ is the tick it was built on (asserted by its readers). */
    std::vector<ProxNeighbour> prox_;
    double prox_stamp_ = -1.0;
    void updateProximity();
    /* True when a suit in the fleet is hanging on a ladder of `v`. Both places
       that park a hull ask it first: resolveLadder() refuses a grip on an
       on-rails ship, so parking one under a kerbal drops them (#1162) -- and
       gapTo is centre-to-centre, so a tall stack reads past the release radius. */
    bool anySuitHangsOn(const Vehicle *v) const;
    /* Why canRail() refuses this hull, in the words the player is shown. Two
       refusals share that gate (#1162): flying inside an air, and a suit hanging
       on a ladder -- a kerbal at a pad hatch is NOT "in the atmosphere", so the
       printer has to say which one it is. Both rails-warp sites use it. */
    const char *railRefusalReason(const Vehicle *v) const;
    /* Cut loose a hull the sim can neither park nor keep any reason to run
       (#939): airborne, uncrewed, not docked, not the active ship, and beyond
       --cull-radius. Collects the victims first and retires after the walk,
       because retire() erases from `vehicles`. */
    void cullFarDebris();
    /* Re-express the Bullet world's static content when the active ship's
       frame changes (see worldFrame). Cheap no-op otherwise. */
    void syncWorldFrame();
    /* Drive every driven building's collider pose to the current instant
       (pure f(time)). The tick calls this while paused / at rails warp; boot
       and load-commit call it before the rails check, so a ship parked on a
       deck finds its deck where the clock says it is. */
    void driveBuildingPoses();
    /* The proximity gate: a driven building's collider is in the world only
       while a ship is near. Per tick, and once before the boot/commit rails
       check so isGrounded can see the deck. */
    void gateBuildingColliders();
    /* The active ship's port against every other live ship's port -- close, aligned
       and slow enough, merge. */
    void updateDocking();
    /* Did `a` mate with another hull within the last kDockGoLife wall seconds? If so
       the name it joined comes back in `mate`. The Docking panel's only way to say
       GO (#1039): the verdict lives for one physics tick and the panel draws after
       the gate, so the fact has to be kept by the game rather than re-asked. */
    bool dockedJustNow(const Vehicle *a, std::string &mate) const;
    // Splits the most recent seam off the active ship (the U key).
    void undock();
    /* #1265: cut the seam a given part sits on, whichever hull the player
       right-clicked, and hand controls to the hull that ENDS UP owning that part.
       In a train, U peels the outermost seam; clicking the far port splits that
       joint. False (with a toast) if not on a seam or the cut was refused. */
    bool undockAt(Part *at);
    /* The cut both paths share: wake a railed hull, name the leaver, split the subtree,
       adopt it, and take the held GO verdict back with the seam (#1039). Returns the new
       hull, or nullptr if the extract refused. BY VALUE: extractSubtreeAsShip rebuilds
       a->seams, so a reference into that vector would not survive the call. */
    Vehicle *splitSeam(Vehicle *a, Vehicle::DockSeam seam);
    /* What a stage press did. Game::stage() is the player's key and answers with
       prints and toasts; the autopilot needs the ANSWER rather than the noise --
       a refused press and a press that separated nothing are different facts
       for the law that asked (#928, #545). */
    enum class StageOutcome {
        Staged,            // at least one subtree came off as its own ship
        NothingSeparated,  // the counter stepped; no decoupler had a side to give
        RootRefused,       // a decoupler's side is the whole ship (the root seam)
        CrewRefused,       // a crewed capsule rides the stage (EVA them first)
        NoHull,            // no ship, or an EVA kerbal: nothing to press
    };
    /* Stage `a` (any hull, not just the active one) and say which of the above
       happened. Prints exactly what stage() printed. */
    StageOutcome stageVehicle(Vehicle *a);
    // The outcome in words, for the log line that names who pressed.
    static const char *stageOutcomeName(StageOutcome o);
    // Refuses a stage that still carries a crewed capsule.
    void stage();
    /* The tracking list's "x" and the VAB's occupied-pad refusal (ui_ prefix: a
       player action, not a teardown). Refuses the last ship; hands control off if
       the active one is removed. False = refused (also the null case). */
    bool ui_remove_vehicle(Vehicle *v);
    /* Refuses unless grounded on the home body (--recover-anywhere lifts that).
       Unlike ui_remove_vehicle this allows the last vessel. */
    void recoverActive();
    /* #1553: an impact past the destroy threshold ends the mission: the science aboard
       is NOT banked, the crew still come home, the summary reads as a loss. Called from
       tick.cpp's impact seam, after the substep's victims are collected. */
    void loseVehicleToImpact(Vehicle *v, double speed);
    /* The steps both endings share (#1558): summary header, findings, crew, retirement,
       focus sweep. bankScience=false is a wreck -- findings counted against the flight, not
       banked, pockets emptied. Callers re-observe the hull first and print their own piece. */
    EndingTally endFlight(Vehicle *v, FlightSummary &fs, bool bankScience);
    void takeHubFloor();
    /* #1276: a launch pad or runway tops the hull up: every tank the hull was BUILT
       to carry (Part::capacityOf > 0) refills via Part::fillTanks(), the same top-up
       that seeds a fresh hull (#383); a tank above its catalog ceiling keeps the
       surplus (#389). False + toast unless landed at a service deck within kPadReachBand. */
    bool refuelAtPad(Vehicle *v);
    /* Stores on the walking kerbal's suit; refuses a duplicate already held. */
    void runExperiment(Kerbal *k);
    /* Same, for a SEATED occupant: the suit Part is the storage and the capsule
       is the live pose (there is no Kerbal object for a seated one). */
    void runSeatExperiment(Part *suit);
    /* The half both of those share: `suit` stores the finding, the live pose is
       `poseVehicle`'s (`localPart` = the part the runner sits in, null = the
       vehicle's own COM), and the provenance is `runner` aboard `shipName`. */
    void runSuitExperiment(Part *suit, Vehicle *poseVehicle, Part *localPart,
                           const std::string &runner,
                           const std::string &shipName);
    /* The situation experiment (identity + provenance) for a part riding
       `poseVehicle`, recorded by `runnerName` aboard `shipName` ("" = free
       EVA). Provenance is names, not pointers: a seat has no Kerbal object. */
    bool situationExperiment(TerrainBody *body, Vehicle *poseVehicle,
                             Part *localPart, const std::string &type,
                             const std::string &runnerName,
                             const std::string &shipName, Experiment &out);
    /* Refuses a duplicate the pod already holds. */
    void runPodExperiment(Part *pod, const std::string &runner);
    /* `to` must be a transfer destination with a free slot. */
    void moveExperiment(Part *from, Part *to, size_t which);
    bool kerbalInRange(Kerbal *k, Part *part);
    /* The gates the crew buttons apply, in ONE place. Both are about a WALKING kerbal
       acting as a courier: canMoveExperiment moves a finding to or from the courier's
       OWN suit (parts[0]) and refuses anything else -- a capsule-to-capsule transfer
       needs its own gate. Reach is owed only to the end NOT being carried. */
    bool canMoveExperiment(Part *from, Part *to, Kerbal *courier);
    bool canBoard(Kerbal *courier, Vehicle *ship, size_t part);
    // Push a one-shot on-screen message (printf-style).
    void toast(const char *fmt, ...);
    /* Console line only. Scene transitions use this -- the move is visible, the
       "[toast] ..." line stays an e2e anchor. */
    void toastLog(const char *fmt, ...);
    /* onAnswer runs on a later frame with the chosen index (see Question). */
    void ask(std::string text, std::vector<std::string> labels,
             std::function<void(int choice)> onAnswer);
    /* Closes the card first, so a callback may ask() again. No-op with none up. */
    void answerQuestion(int choice);
    std::unique_ptr<Question> question;   // null = no card up
    // Opens (or focuses) the part window for (ship, part), near (mx,my).
    void openPartWindow(Vehicle *ship, size_t part, int mx, int my);
    // Its entries would dangle after delete.
    void dropPartWindowsFor(Vehicle *ship);
    /* Sync what the sim is asked to OBSERVE onto every ship, and the control
       routing (ctl_pilot/ctl_free_cam) the tick branches on (#1685 P1): the
       adapter calls it before the tick, so tick() reads no UI/scene/camera state. */
    void syncObservation();
    /* The per-frame input product (#1685 P1 S4.4): snapshot the held probe, gamepad,
       settings and log gates once at the fill site so the tick reads one frozen
       product. Adapter-side, like syncObservation. */
    void fillInputs();
    /* Adapter-side impact-flash advance (#1685 P1): fade, THEN apply this frame's
       sim request (order matters, or the impact frame paints a faded flash). Not
       the world step -- a headless replay has no screen to flash. */
    void updateImpactFlash();
    /* The one way a live Vehicle dies: out of Game::vehicles, out of every reference
       the Game and planner hold, and out of the physics world -- then parked in
       `retired` until the next sweep frees it. After this only the caller's own
       surgery may touch `v`; the object stays VALID so captured pointers can't dangle. */
    void retire(Vehicle *v);
    /* Free everything retire() parked since the last sweep. Called once per
       frame at the top of the loop (main.cpp) and before any bulk teardown
       (resetWorld) -- never from a game action, which is what makes the
       deferral worth having. */
    void sweepRetired();
    /* retire()'s deferred half. Nothing walks or reads it: a retired Vehicle is
       out of the world and waiting to be freed, not a container of state. */
    std::vector<Vehicle *> retired;
    /* The same deferral, one level up: world changes the UI asked for while it
       drew, run at the top of the next frame (requestWorldOp). */
    std::vector<std::function<void()>> worldOps;
    /* retire()'s two halves, public only so the bulk teardowns (resetWorld,
       load_game) can read what they are clearing. A game action calls retire(). */
    void removeVehicle(Vehicle *v);
    // Clears every reference the Game and the transfer planner hold to a
    // vehicle that is about to die.
    void dropVehicleRefs(Vehicle *v);
    // Every game teardown calls this (scene transitions close nothing).
    void clearFlightSummary();
    /* The crew pool becomes the world: one suit Part per roster profile,
       standing at the home system's crew pad (crew.h). Called at boot and on
       every new game, once the parts catalog and the pad exist. */
    void mintCrewPool();

    ~Game();

    Game(Sink &sink, Renderer &display, PostFX *postfx, CrewRoster &roster,
         System &sys,
         TerrainBody *sun, TerrainBody *home, GameArgs &args,
         Uint32 sim_win_id);
};

// RMB-click entry point (events.cpp). The [pick] log line is what the e2e cases
// assert.
void pickAt(Game &g, int px, int py);

// settings.json phase 1 (phase 2 is Game::load_settings). No-op if absent.
void load_settings_args(GameArgs &args);

/* Every seat occupant on the vehicle, in part order (part.h: a seat is a Part
   on a capsule). Empty = the vehicle has no crew. */
std::vector<Part *> vehicleSeats(Vehicle *v);
/* The first occupied seat, or nullptr -- the form for a caller that only needs
   to know whether anyone is aboard, so it does not allocate a vector to answer
   a yes/no question. */
Part *firstVehicleSeat(Vehicle *v);
/* Display name for a person: their owned profile, else empty. */
std::string seatName(const Part *suit);
/* Free kerbals are the isEva entries of Game::vehicles; a seated crew member is
   not a vehicle at all (part.h). Walked into a reused buffer (cleared here), for
   per-frame callers. */
void freeKerbalsInto(const std::vector<Vehicle *> &vehicles,
                     std::vector<Kerbal *> &out);

// One constant so the boarding / take-store reach the UI shows and the gate it
// enforces can't drift.
constexpr double kBoardingRange = 10.0;

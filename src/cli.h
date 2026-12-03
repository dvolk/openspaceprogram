#pragma once

#include <cmath>     // NAN, for --sweep-alt's "asked for nothing" sentinel
#include <string>
#include <vector>

#include "display.h"   // WindowMode
#include "siminput.h"  // SimKeyPress, SimMouseAction

/* Everything the CLI flags configure, filled by parse_cli (cli.cpp).
   The sim_* state doubles as the live state for synthetic input; the *_ms
   fields are e2e test hooks. */
struct GameArgs {
    std::string title_body;   // pin the title-screen backdrop
    std::string surfmap_body;  // pin the Surface Map's body at boot
    std::string surfmap_map;   // pin the Surface Map's picture at boot (#745)

    // Settings the command line set explicitly: the CLI beats settings.json
    // field by field. A flag not listed here means the file may apply.
    struct {
        bool window_mode = false;    // --fullscreen / --borderless / --exclusive
        bool width = false;
        bool height = false;
        bool msaa = false;
        bool postfx = false;         // the whole effect set
        bool fov = false;
        bool terrain_px = false;
        bool exhaust_scale = false;
        bool hull_lift_scale = false;
        bool start_time = false;   // an explicit epoch: a new game keeps it
        bool cam_shake = false;
        bool time_accel = false;     // overrides a paused load
        bool sky_dim = false;
        bool sky_dim_cone = false;
        bool frame_cap = false;    // --sim-steps uncaps the frame unless asked
        bool idle_fps = false;     // ...and skips the occluded-window throttle
        bool sas_policy = false;   // --sas-policy beats settings.json
    } cli_given;

    std::string system_file = "res/systems/ksp_system.json";
    std::string parts_file = "res/data/parts.json";
    std::string experiments_file = "res/data/experiments.json";
    std::string kerbals_file = "res/data/kerbals.json";
    /* Start ships: --startship is one inline entry "name,def,body,scenario" plus
       optional named params (site=, lat=, lon=); --startships is the same list as a
       JSON file. main.cpp's splitStartship is the parser; DebugStartShip (shipdef.h)
       is what it fills. */
    std::vector<std::string> startship;
    std::string startships_file;

    // --load replaces the ships at startup. Bare names resolve under saves/.
    std::string load_name;
    std::string data_dir;   // user data directory; empty = per-OS default
    /* --allow-part-geom-drift: load a ship whose recorded part geometry no longer
       matches the parts file instead of refusing it (#456). The poses are what
       the save solved; the parts are today's shapes, so the ship may be reshaped
       in ways the sim will happily fly. */
    bool allow_part_geom_drift = false;

    std::string radial_test;
    std::string autopilot;  // engage a slew mode at startup
    /* Fly the active ship to a circular orbit: "ALT[,INC]", metres and degrees.
       The ascent autopilot -- an aim, a throttle and a cutoff, all through the
       same command door a key uses (#424). No panel for it yet. */
    std::string ascent;
    std::string sas_policy;  // pilot-vs-SAS on one axis: "axis" | "keep" (#421)
    /* #678's dial from the command line, deg/s: the ceiling on how fast an attitude
       LAW may swing the active hull. 0 = unlimited (the default). It sets the same
       field the Systems window's slider writes, so a case and a click cannot disagree. */
    double sas_rate = 0.0;
    /* #1067's dial from the command line: what fraction of this hull's RCS
       translation authority the KEYS may command, 0..1. The referent is
       per-direction (#1119) -- half of what the ring can do the way the key
       asks, not half of one hull-wide newton figure. It sets the same field the
       Systems window's slider writes, so a case and a click cannot disagree. */
    double rcs_frac = 1.0;
    /* #1124's second dial: what fraction of the ring's LEFTOVER this hull may spend
       on POINTING, 0..1. The other door on the same hardware -- #425's switch is
       on/off, this is the dimmer -- and it rides the manual stick as well as SAS,
       because both ask through the same authority rows. */
    double rcs_att_frac = 1.0;
    bool recover_anywhere = false;  // default: home body only
    bool dev_scenarios = false;  // --dev-scenarios: the VAB dropdown's dev beds
    bool fleet_report = false;   // --fleet-report: print the airworthiness table and exit
    std::string dock_test;
    int initial_time_accel = 1;
    double start_time = 0.0;   // the sim clock's t0 (s)
    double timeout_seconds = 0.0;
    /* --sim-steps: run exactly this many logic ticks, then exit (-1 = off). A
       scripted e2e flight's length in TICKS rather than wall seconds, so two runs
       step identically and the clocks the run reads switch to sim time (#472). */
    long long sim_steps = -1;
    float exhaust_scale = 1.0f;  // difficulty: scales ve (thrust + delta-v)
    /* --hull-lift-scale: the multiplier on every part's authored `body_lift`, i.e. on the
       hull's own normal force (#1097) and on the CLa/SM slope it contributes (#1106).
       0 = wings-only, 1 = exactly what the catalogue authors. R1 opts hull families into
       body_lift one family at a time, and that is the most balance-changing change in the
       game, so the revert policy has to exist BEFORE the first family lands: this one
       scalar turns all of it off without reverting anchors, band files or airframes
       (roadmap 3.5). Save-scoped and synced per tick, like exhaust_scale. */
    float hull_lift_scale = 1.0f;
    float cam_shake = 1.0f;   // camera shake at high accel (0 = off)
    double drag_cd = 1.2;       // the drag BILL multiplier: the hull's form drag,
                                // the surfaces' own shape drag (Profile=) and the
                                // induced drag that lift pays -- never the lift
                                // itself (#502, #455). 0 = off
    bool drag_log = false;      // the active ship's drag per tick
    /* --force-log: the same substep's force list the F4 overlay draws (Vehicle::
       lastForceVecs), as text -- one row per force with its arm, its components on
       the hull's own axes and the moment that arm buys, plus a header row that sums
       the aero kinds against the [drag] row's |F| and tau=. Read-only; nothing in
       the physics consumes it. It exists because the questions about forces are sums
       and arrows cannot be added up (#1328). */
    bool force_log = false;
    /* --aero-sweep: a posed wind tunnel over the active ship instead of flying it
       (roadmap R0 item 2, and the tool #1353's coverage questions need). The hull is
       posed level once and the air is what moves: one applyAeroForce() per
       (mach, beta, alpha) grid point, then exit. The grids are comma lists, and a
       list that STARTS with '-' needs the --sweep-alpha=-6,0,... form -- CLI11 reads
       a bare leading-dash token as another option, the same trap e2e/aoa_polar.py
       documents for --trims. */
    bool aero_sweep = false;
    std::string sweep_mach = "0.3";
    std::string sweep_alpha = "-6,0,4,8,12";
    std::string sweep_beta = "0";
    /* Pitch rate grid [rad/s] about the hull's pitch axis. Default "0" is the
       non-rotating polar this tool always wrote; a rate is what makes the w x r sweep
       that every part's flow already carries (drag.h's localFlow, #483) visible to a
       posed row, which is where the game's aerodynamic rate damping lives -- R1 needs
       it measurable before any hull family opts in. */
    std::string sweep_rate = "0";
    /* NAN means "wherever the spawn put the hull", and it has to be NAN rather than a
       sentinel number: --sweep-alt below the datum is a real ask (the model has dense
       air under sea level, #245), so any finite stand-in would eat one of them. */
    double sweep_alt = NAN;    // m above the body's sea-level datum
    std::string sweep_out;     // CSV path; empty prints [asweep] rows only
    /* #687: the star's light per tick -- distance, flux, elevation, and what the
       body underneath asserts (authored albedo / surface temperature, and the
       black-body temperature the flux implies). Read-only: nothing in the physics
       consumes it yet (#553's part heat is the first buyer). */
    bool solar_log = false;

    std::vector<SimKeyPress> sim_presses;
    std::vector<SimMouseAction> sim_mouse_actions;
    int sim_mouse_x = 0;   // simulated cursor; each motion carries the delta from here
    int sim_mouse_y = 0;
    std::vector<UiFocus> ui_focuses;   // park that cursor on a named part
    std::vector<SimModeChange> sim_mode_changes;

    std::vector<UiClick> ui_clicks;  // imgui clicks by "Window/Label"
    std::vector<UiScroll> ui_scrolls;  // imgui wheel scrolls by window
    std::vector<int> ui_list_ms;     // dump the clickable items, at each time given
    /* #748: freeze the job runner's PUBLICATION between two schedule-clock ms -- the
       same clock --ui-click / --sim-press count on, so a case can put a dump inside the
       gap. The worker still runs the sweep; only poll() is skipped, so the window keeps
       drawing the previous result while the state already describes the new request.
       That gap is where the "half-updated readout" bugs live (#745 fixed one), and
       until now the only lever was hoping a bake was still running at the dump.
       -1 = no hold. The span is tested once per frame, so its edges land on frame
       boundaries and a span narrower than a frame silently no-ops; a job's own log
       rows keep printing from the worker while held. e2e/README.md has the details. */
    int hold_jobs_from_ms = -1;
    int hold_jobs_to_ms = -1;
    int atlas_dump_ms = -1;          // print the System Atlas rows + dossiers
    /* #1334: comma-separated row classes to hide from the System Atlas -- moons,
       stations, runways, pads. Words, not a mask, because the checkboxes in the
       window are the same four things; an unknown word is a hard error at boot
       rather than a flag that silently does nothing. */
    std::string atlas_hide;
    int staff_dump_ms = -1;          // print the Staff Lounge roster + locations
    /* #1009: print the staging tree at this loop time in ms -- one [stagetree]
       line per part with its stage label and what a press DOES to it
       (engine / decoupler / chute / nothing), then the label span and the press
       count it implies. The VAB build when the editor holds one, otherwise the
       active hull, so a scripted VAB edit and a shipped hull file are pinned by
       the same lines. Before this nothing printed a per-part label at all, so a
       staging change had no witness. */
    int stage_dump_ms = -1;
    int map_plane = -1;              // the orbit map's plane combo (0 equ, 1 ecl, 2 orb, 3 tgt)
    int map_dump_ms = -1;            // print the map's plane basis per slot

    bool orbit_log = false;
    bool ascent_log = false;   // the ascent law's phase, apsides and cutoff
    bool plane_log = false;      // the drawn orbital/reference plane normals
    double orbit_interval = 1.0;
    /* The flight recorder (#662): one file per run, beside the save slots when
       the game has claimed a game dir and under the data dir's flights/ when it
       has not. Rows land on the recorder's own gate, not --orbit-interval's. */
    bool record = false;
    /* Run-time seconds between recorded rows, like every other periodic log
       (Game::logClockMs), so at warp the rows are further apart in MISSION time.
       A --sim-steps run is the exception the help spells out: there that clock is
       the scripted tick count, so run time IS sim time. #987. */
    double record_interval = 0.25;
    bool dbg_log = false;
    bool info_log = false;       // dump Orbit/Surface Info to stdout
    /* The HSI card's own numbers (#1243/#1253). Off by default: unlike Orbit/Surface
       Info, there is no text on screen this duplicates -- the card is drawn -- so the
       row exists to be read by a case, not by a pilot reading a console. */
    bool hsi_log = false;
    /* The Docking window's [dockwin] row (#1274). Off by default, like --hsi-log: the panel
       keeps words in the refused states, but in the MEASURED state it is a dial -- align
       angles, push/drift, twist, range -- and those figures exist nowhere as text, so the row
       witnesses drawn geometry rather than echoing what a pilot is already reading. */
    bool dock_log = false;
    bool debug_accel = false;   // per-substep thrust/velocity dump
    bool xfer_log = false;
    /* The HUD's target relative-velocity markers (#873). Billboards, so this is
       the only witness that a target reached that code at all. */
    bool relvel_log = false;
    /* The HUD's target mark (#1145): the point it aims at, the eye, and the
       vector the billboard was actually handed. A billboard leaves no other
       face, but a row records a placement, not pixels. */
    bool tgtmark_log = false;
    /* The docking approach ladder (#1146): the face and bore the rungs were placed from,
       how far up it the mating hull stands, and whether the ladder was drawn at all. Ten
       line loops leave no other face. */
    bool dockhud_log = false;
    /* The approach-gate ladder (#1345): the strip its gates were laid at, whether that
       strip's funnel still reaches this hull, the rung of the step ladder it picked, the
       threshold and funnel direction they were placed from, and which gate the hull stands
       level with. Ten line loops leave no other face. */
    bool gatehud_log = false;
    bool porkchop_log = false;   // the launch-window grid min
    int porkchop_n = 256;
    std::vector<int> porkchop_bench; // sweep these sizes off one snapshot
    std::string porkchop_dump;       // write each grid as CSV

    bool eva_log = false;        // the kerbal's mode + pos/vel
    bool leg_log = false;        // each gear/leg contact vs its own drawn mesh (#1158)
    bool ground_log = false;     // each contact's force and moment, per substep (#1260)
    bool surfmap_log = false;    // the map's albedo/shaded means
    int surfmap_n = 512;         // the map width (h = n/2); 256 used to be the default and
                                 // made the wind arrows' heads ~2 px (#780)
    bool surfmap_noshade = false; // skip the terminator
    std::string transfer_target;
    bool spin_log_enabled = false;
    bool slew_log_enabled = false;  // the prograde/retrograde autopilot state
    bool att_log = false;          // the ship's frame axes + angular velocity
    bool shake_log = false;       // the cam-shake state per interval
    bool cam_log = false;         // the live camera pose + who ate the input
    bool cam_gizmo = false;       // draw the frames the camera is built from
    bool audio_log = false;       // the [aud] audio-event trace
    bool terrain_log = false;     // the local body's patch-tree LOD
    bool tq_log = false;           // COM-lag x net-force spurious-torque probe
    bool fuel_log = false;        // per-fuel-group fuel mass + links
    bool drain_log = false;      // per-fuel-group drain rate (kg/s)
    bool dv_log = false;         // the ship's delta-v budget (spent vs delivered)
    bool mass_log = false;       // every vehicle's mass, active or not
    bool power_log = false;      // power balance (gen/draw/pool/gate)
    bool steer_log = false;      // attitude bill: what it may spend, asked, spent
    bool prox_log = false;       // proximity engage/release + distances
    bool fleet_log = false;      // every vehicle's pose on ONE tick, vs the active hull
    double prox_fly_on = 2000.0;    // engage radius while the active ship flies (m)
    double prox_fly_off = 10000.0;  // release radius while flying (m)
    double prox_ground_on = 10.0;   // engage radius while grounded (m; 0 = never auto-wake)
    double prox_ground_off = 20.0;  // release radius while grounded (m)
    double prox_warp = 1.0;         // max time accel while a ship is engaged
    /* The closing speed (m/s) that makes an engaged neighbour an APPROACH worth
       slowing the clock for (#937). Inside the engage radius AND closing faster
       than this. 0 = any closing at all; negative is the sentinel "any
       neighbour inside the radius counts", which is what the proximity e2e
       cases use to pin the cap on a co-orbital pair. */
    double prox_close_v = 50.0;
    /* Distance (m) beyond which a hull the sim can neither park nor anyone fly
       -- airborne, no crew aboard, no seat anywhere in it, not docked, not the
       active ship -- is cut loose rather than simulated forever (#939). 0
       disables. Default 25 km: well outside --prox-fly-off (10 km) and far
       enough that the player has no view of it worth keeping. */
    double cull_radius = 25000.0;
    bool compound_check = false;   // the ship-as-one-rigid-body gate

    std::vector<std::string> postfx_spec;
    bool gl_debug = false;
    // The glGetError drains without the debug callback (gldebug.h). The e2e
    // runner sets it for cases that FORBID GL_.
    bool gl_error_checks = false;
    int msaa_samples = 4;   // the scene target's sample count (0 = none)

    int screen_width = 1920;
    int screen_height = 1080;
    WindowMode window_mode = WindowMode::Windowed;

    // Cloud deck sphere resolution (lat = lon = res rings); the detail lives
    // in the baked coverage map.
    int cloud_mesh = 128;

    // Render toggles (debug knobs for isolating terrain gaps / depth issues).
    bool no_clouds = false;
    bool no_atmosphere = false;
    bool no_ocean = false;
    bool no_rings = false;
    bool no_skirt = false;

    // Star-field exposure (render.cpp skyGain): the gain the sky fades to with
    // the sun in view (1 = off), and the half-angle of that cone in degrees.
    float sky_dim = 0.25f;
    float sky_dim_cone = 25.0f;
    bool sky_dim_log = false;     // the fade's inputs, 1/s

    std::string font_path = "res/fonts/DejaVuSansMono.ttf";
    float font_size = 14.0f;
    int frame_cap = 60;
    /* Skip the 3D paint pass (#212's paint half): the state pass, the logic
       tick and the UI still run, so only pixels go away. For runs that read
       logs, not the window (#666: a scripted frame is ~95% render). */
    bool no_paint = false;
    // Render rate while the window is occluded/minimized (0 = never idle).
    int idle_fps = 10;
    // Pretend the window is hidden from MS on (-1 = off).
    int force_occluded_ms = -1;
    int vsync = 1;           // 0 = off, 1 = one refresh per swap
    double physics_hz = 60.0;  // the fixed logic tick rate
    /* Substep cap for one tick, in sim seconds (0 = kMaxSubStep). Lowering it
       buys accuracy at high --time-accel without changing the tick, i.e. without
       changing when anything that runs per tick runs (#1266). */
    double max_sub_step = 0.0;
    bool perf = false;   // print a per-frame phase timing breakdown
    /* --perf-gpu: pay for the GPU's own completion at the end of the 3D pass, so
       --perf's paint half says what the frame cost to DRAW and not just what it
       cost to submit. Without it every phase is a submission time: the GPU runs
       behind, and on a real window its work hides in the frame cap's sleep, where
       nothing measures it. The stall breaks the CPU/GPU overlap, so the frame rate
       drops -- it is a ruler for A/B-ing a render change, not a mode to fly in. */
    bool perf_gpu = false;
    /* Seconds of run time between [perf] rows (#676). The rolling window was
       prose on a hard-coded 1 s: easy to read, impossible to diff. A tagged row
       per gate is what makes "did this build make the frame cheaper" a question
       with an answer, and unlike the prose line it carries render's halves, which
       until now only the exit summary broke down. */
    double perf_interval = 1.0;
    bool pose_jitter = false;  // the drawn pose per render frame
    float camFovDeg = 60.0f;
    // terrain LOD: a patch subdivides while it projects wider than this [px].
    int terrain_px = 512;
    // Build those patches inline instead of on the job worker (--terrain-sync),
    // so the ground's collision hull lands on the same tick every run.
    bool terrain_sync = false;

    std::vector<double> free_cam_pos;
    std::vector<double> free_cam_fwd;
    std::vector<double> free_cam_up;
    bool use_free_cam = false;
};

/* Fills args from the command line. Returns true on success; false with the
   process exit code in *exit_code for --help / --version or invalid input. */
bool parse_cli(int argc, char **argv, GameArgs &args, int *exit_code);

/* Cadence of the periodic state logs, in WALL-clock ms: 2Hz for the books
   (--spin-log, --mass-log, --fuel-log, --drain-log, --power-log), 10Hz for
   --slew-log, whose error curve is undersampled slower than that. They keep
   their own rate rather than following --orbit-interval. tick.cpp gates on
   these; --help states them; tests/test_cli.cpp fails if the two drift apart. */
inline constexpr int kStateLogMs = 500;
inline constexpr int kSlewLogMs = 100;

/* The longest wait a cadence knob may ask for, in seconds of run time (#673).
   Every periodic log counts its interval in Uint32 MILLISECONDS, so a wait past
   ~49.7 days is UB and lands on an arbitrary rate. Measured on this box with the
   cast the code used to do inline: 4294968 s (49.7 days) became 704 ms, and 1e18 s
   became 0 ms -- every throttled log firing on every poll. An hour between rows is
   already a strange request, so the law sits two orders of magnitude under the
   wrap. parse_cli refuses past it; the clamp below is the belt for a caller that
   did not come through the CLI. */
inline constexpr double kIntervalCeilingS = 3600.0;

/* Seconds of run time -> the ms a log gate waits. One helper for every interval
   knob, so none of them re-derives the cast and its range (#673). A non-positive
   or NaN interval is 0 ms, which is what the gates already treat as "no throttle";
   an infinite one saturates at the ceiling rather than wrapping. */
inline unsigned gateIntervalMs(double seconds) {
    if(!(seconds > 0.0)) { return 0u; }
    if(seconds > kIntervalCeilingS) { seconds = kIntervalCeilingS; }
    return (unsigned)(seconds * 1000.0);
}

/* --surfmap-n's band (#831). One knob sets both of the map's costs and both are
   quadratic in it: a bake sweeps w*h pixels, and a temperature sweep holds four
   w*h-sized grids at once (elevation, the lagged kelvin of #794, the RGBA picture,
   the terminator overlay). Measured on the lag fixture -- AltoFrio, one temperature
   bake, sweep_ms= and peak resident:
     n      512    1024    2048    4096     8192
     ms     110     481    1914    7476    29633
     MB     148     150     158     254      638
   The ceiling is the RESOLUTION law rather than the memory one: 4096 columns is
   already 0.088 deg each, resampling a sphere this picture cannot resolve finer,
   and 8192 spends half a minute of the map thread and 638 MB resident to buy
   nothing new to see. The table is the RELIEF case, and that is deliberate: the
   same bake on the flat control (Meridian, no relief) is 6.4 / 98.9 ms at 512 /
   2048, so a world with mountains costs ~17x what a flat one does per pixel --
   the elevation grid the lapse rate needs is the expensive half, not the kelvin
   solve (#839). Price a ceiling against the body that hurts.
   Since #839 that 17x is paid ONCE per body and size rather than once per bake: the
   sweep keeps the grid it sampled, and the next bake of that body at that size paints
   from it (AltoFrio at 1024: 474.9 ms sampling, then 26.4 and 21.8). #841 brought the
   GROUND picture inside the same slot: it had been sampling the noise once per pixel for
   its palette and -- on ground+ocean -- again for the sea test, while caching nothing.
   AltoFrio at 2048: ground+ocean 2675.6 -> 1945.4 ms and then a 154.5 ms hit; ground
   2124.6 and then 279.5. The table above still prices the ceiling, because every LARGER
   size is a miss by definition -- the knob is what a player moves when they want finer
   ground, and that first bake is what they feel.
   Refuse at the gate like the interval knobs (#673) rather than looking like a
   hang, and refuse whether or not a bake is ever asked for: the Surface Map
   window offers a body, a picture type and a level but NO size box, so
   surfmap.cpp reads this field for every bake a session can do. The max(16, n)
   / max(8, h) clamp in that file stays as the sweep's own invariant. */
inline constexpr int kSurfmapNCeiling = 4096;
inline constexpr int kSurfmapNFloor = 16;

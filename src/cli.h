#pragma once

#include <cmath>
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
        bool impact_damage = false;    // #1553: --impact-damage beats the save
        bool impact_destroy = false;   // ...and --impact-destroy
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
    /* --res-overlay: a directory whose res/ tree wins over the real one for
       every res/ path (files and listings). The e2e frozen world (#1542). */
    std::string res_overlay;
    std::string parts_file = "res/data/parts.json";
    std::string experiments_file = "res/data/experiments.json";
    std::string kerbals_file = "res/data/kerbals.json";
    /* Start ships: --startship is one inline entry "name,def,body,scenario" plus
       optional named params (site=, lat=, lon=); --startships is the same list as
       a JSON file. Parser: main.cpp's splitStartship. */
    std::vector<std::string> startship;
    std::string startships_file;

    // --load replaces the ships at startup. Bare names resolve under saves/.
    std::string load_name;
    std::string data_dir;   // user data directory; empty = per-OS default
    /* --allow-part-geom-drift: load a ship whose recorded part geometry no longer
       matches the parts file instead of refusing it (#456). The poses are what
       the save solved; the parts are today's shapes, so the ship may fly reshaped. */
    bool allow_part_geom_drift = false;

    std::string radial_test;
    /* --ground-line (#1535): SITE,ALONG_M,AZ_DEG,LEN_M,STEP_M. Print the ground a
       wheel would answer along a line across one launch site, then leave. Repeatable:
       each occurrence walks another line off one boot. */
    std::vector<std::string> ground_line;
    /* --terrain-audit: bill every body's geometry budget -- grid cell at leaf depth vs
       its own relief and a heightmap's texel pitch -- then leave. Reading lives in
       utils/terrain_audit.py. */
    bool terrain_audit = false;
    /* --terrain-transect NAME[,CIRCLES][,SAMPLES][,len=][,step=][,k=v]: one body's
       height signal, at full detail and as each depth of a ladder bakes it, for
       utils/terrain_audit.py to spectra. */
    std::string terrain_transect;
    /* --terrain-stats BODY or "*": a body's height distribution on the census grid, so
       the datum a target water share needs is one read of the quantile row (#1720). */
    std::string terrain_stats;
    /* --ground-colour BODY,LON,LAT[,ASL], repeatable: one point's painted colour and the
       two ramps that made it (#1633). */
    std::vector<std::string> ground_colour;
    /* --terrain-hold-body NAME,AFTER_S, repeatable: that body's root terrain build is not
       posted at load but when the sim clock reaches AFTER_S (#1642). */
    std::vector<std::string> terrain_hold_body;
    // --ground-mesh BODY,LON,LAT[,LEVELS]: the mesh's side of #1638's colour probes.

    std::vector<std::string> ground_mesh;
    std::string autopilot;  // engage a slew mode at startup
    /* Fly the active ship to a circular orbit: "ALT[,INC]", metres and degrees.
       The ascent autopilot -- aim, throttle and cutoff through the same command
       door a key uses (#424). No panel for it yet. */
    std::string ascent;
    std::string sas_policy;  // pilot-vs-SAS on one axis: "axis" | "keep" (#421)
    /* #678's dial from the command line, deg/s: the ceiling on how fast an attitude
       LAW may swing the active hull. 0 = unlimited (the default). It sets the same
       field the Systems window's slider writes, so a case and a click cannot disagree. */
    double sas_rate = 0.0;
    /* #1067's dial: what fraction of this hull's RCS translation authority the
       KEYS may command, 0..1. The referent is per-direction (#1119). Same field
       the Systems window's slider writes, so a case and a click cannot disagree. */
    double rcs_frac = 1.0;
    /* #1124's dial: what fraction of the ring's LEFTOVER this hull may spend on
       POINTING, 0..1 -- the dimmer on #425's on/off switch. Rides the manual stick
       as well as SAS; both ask through the same authority rows. */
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
    /* --hull-lift-scale: the multiplier on every part's authored `body_lift`, i.e. on
       the hull's own normal force (#1097) and the CLa/SM slope it contributes (#1106).
       0 = wings-only, 1 = exactly what the catalogue authors. The single-scalar revert
       for opting hull families in. Save-scoped, synced per tick, like exhaust_scale. */
    float hull_lift_scale = 1.0f;
    /* #1553: what an impact costs, chosen at new game, stored in the save; both off is
       today's behaviour. damage zeroes the struck parts' health, destroy ends the
       mission -- thresholds and reasoning in docs/parts.md. */
    bool impact_damage = false;
    bool impact_destroy = false;
    float cam_shake = 1.0f;   // camera shake at high accel (0 = off)
    double drag_cd = 1.2;       // drag BILL multiplier: hull form, surfaces' shape (Profile=),
                                // induced drag lift pays -- never lift itself (#502). 0 = off
    bool drag_log = false;      // the active ship's drag per tick
    /* --force-log: the same substep force list the F4 overlay draws, as text -- one
       row per force (arm, hull-axis components, the moment it buys) plus a header
       summing the aero kinds against the [drag] row's |F| and tau=. Read-only (#1328). */
    bool force_log = false;
    /* --aero-sweep: a posed wind tunnel over the active ship instead of flying it:
       the hull is posed level once and the air moves -- one applyAeroForce() per
       (mach, beta, alpha) grid point, then exit. A grid list that STARTS with '-'
       needs the --sweep-alpha=-6,0,... form: CLI11 reads a bare leading dash as
       another option (same trap e2e/aoa_polar.py documents for --trims). */
    bool aero_sweep = false;
    std::string sweep_mach = "0.3";
    std::string sweep_alpha = "-6,0,4,8,12";
    std::string sweep_beta = "0";
    /* Pitch rate grid [rad/s] about the hull's pitch axis. Default "0" is the
       non-rotating polar; a rate makes the w x r sweep every part's flow carries
       (drag.h's localFlow, #483) visible to a posed row. */
    std::string sweep_rate = "0";
    /* NAN means "wherever the spawn put the hull" -- it must be NAN, not a sentinel
       number: --sweep-alt below the datum is a real ask (dense air under sea level,
       #245), so any finite stand-in would eat one of them. */
    double sweep_alt = NAN;    // m above the body's sea-level datum
    std::string sweep_out;     // CSV path; empty prints [asweep] rows only
    /* #687: the star's light per tick -- distance, flux, elevation, and what the body
       underneath asserts (albedo / surface temperature, black-body T the flux implies).
       Read-only: nothing in the physics consumes it (#553's part heat is first). */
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
    /* #748: freeze the job runner's PUBLICATION between two schedule-clock ms (the
       clock --ui-click / --sim-press count on), so a case can put a dump inside the
       gap. The worker still runs; only poll() is skipped. -1 = no hold. The span is
       tested once per frame, so one narrower than a frame silently no-ops; e2e/README.md
       has the details. */
    int hold_jobs_from_ms = -1;
    int hold_jobs_to_ms = -1;
    int atlas_dump_ms = -1;          // print the System Atlas rows + dossiers
    /* #1334: comma-separated row classes to hide from the System Atlas -- moons,
       stations, runways, pads. An unknown word is a hard error at boot rather
       than a flag that silently does nothing. */
    std::string atlas_hide;
    int staff_dump_ms = -1;          // print the Staff Lounge roster + locations
    int hub_cam_dump_ms = -1;        // print the live cam pose in home's rotating
                                     // frame: paste-ready surface.hub_camera (#1509)
    /* #1009: print the staging tree at this loop time in ms -- one [stagetree] line
       per part with its stage label and what a press DOES to it, then the label
       span and press count it implies. The VAB build when the editor holds one,
       otherwise the active hull. */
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
       --sim-steps runs are the exception: there the clock IS the scripted tick
       count, so run time is sim time (#987). */
    double record_interval = 0.25;
    bool dbg_log = false;
    bool info_log = false;       // dump Orbit/Surface Info to stdout
    /* The HSI card's own numbers (#1243/#1253). Off by default: the card is drawn,
       so the row exists to be read by a case, not by a pilot at a console. */
    bool hsi_log = false;
    /* The Docking window's [dockwin] row (#1274). In the MEASURED state the panel is
       a dial (align angles, push/drift, twist, range) whose figures exist nowhere as
       text, so the row witnesses drawn geometry. */
    bool dock_log = false;
    bool debug_accel = false;   // per-substep thrust/velocity dump
    bool xfer_log = false;
    /* The HUD's target relative-velocity markers (#873). Billboards, so this is
       the only witness that a target reached that code at all. */
    bool relvel_log = false;
    /* The HUD's target mark (#1145): the point it aims at, the eye, and the vector
       the billboard was actually handed -- a billboard leaves no other face. */
    bool tgtmark_log = false;
    /* The docking approach ladder (#1146): the face and bore the rungs were placed
       from, how far up the mating hull stands, whether the ladder drew at all. */
    bool dockhud_log = false;
    /* The approach-gate ladder (#1345): the strip its gates were laid at, whether
       that strip's funnel still reaches this hull, the rung picked, and which gate
       the hull stands level with. */
    bool gatehud_log = false;
    bool porkchop_log = false;   // the launch-window grid min
    int porkchop_n = 256;
    std::vector<int> porkchop_bench; // sweep these sizes off one snapshot
    std::string porkchop_dump;       // write each grid as CSV

    bool eva_log = false;        // the kerbal's mode + pos/vel
    bool leg_log = false;        // each gear/leg contact vs its own drawn mesh (#1158)
    bool ground_log = false;     // each contact's force and moment, per substep (#1260)
    bool water_log = false;      // buoyancy/drag readout for the active ship (#1650)
    bool surfmap_log = false;    // the map's albedo/shaded means
    int surfmap_n = 512;         // the map width (h = n/2); 256 made the wind
                                 // arrows' heads ~2 px (#780)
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
    bool terrain_mesh = false;    // per-depth patch widths of the live tree
    bool tq_log = false;           // COM-lag x net-force spurious-torque probe
    bool fuel_log = false;        // per-fuel-group fuel mass + links
    bool drain_log = false;      // per-fuel-group drain rate (kg/s)
    bool dv_log = false;         // the ship's delta-v budget (spent vs delivered)
    bool mass_log = false;       // every vehicle's mass, active or not
    bool power_log = false;      // power balance (gen/draw/pool/gate)
    bool prop_log = false;       // per-disc shaft bill + the drawn disc's angle (#1619)
    bool steer_log = false;      // attitude bill: what it may spend, asked, spent
    bool prox_log = false;       // proximity engage/release + distances
    bool fleet_log = false;      // every vehicle's pose on ONE tick, vs the active hull
    bool map_log = false;        // the orbit map's rail cache: entries vs live keys
    double prox_fly_on = 2000.0;    // engage radius while the active ship flies (m)
    double prox_fly_off = 10000.0;  // release radius while flying (m)
    double prox_ground_on = 10.0;   // engage radius while grounded (m; 0 = never auto-wake)
    double prox_ground_off = 20.0;  // release radius while grounded (m)
    double prox_warp = 1.0;         // max time accel while a ship is engaged
    /* Closing speed (m/s) that makes an engaged neighbour an APPROACH worth slowing
       the clock for (#937): inside the engage radius AND closing faster than this.
       0 = any closing; negative is the sentinel "any neighbour inside the radius
       counts" (what the proximity e2e cases pin the cap on). */
    double prox_close_v = 50.0;
    /* Distance (m) beyond which a hull the sim can neither park nor anyone fly
       -- airborne, no crew, no seat, not docked, not active -- is cut loose rather
       than simulated forever (#939). 0 disables. */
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
    bool no_sea_veto = false;    // ocean shell stops reading the terrain's land mask
    bool no_ground_hold = false;   // #1682's clamp off, for measuring it
    bool no_haze = false;

    // Star-field exposure (render.cpp skyGain): the gain the sky fades to with
    // the sun in view (1 = off), and the half-angle of that cone in degrees.
    float sky_dim = 0.25f;
    float sky_dim_cone = 25.0f;
    bool sky_dim_log = false;     // the fade's inputs, 1/s
    /* Paint-only, like the rows above it (#666): the verdict comes from the draw path, so
       --no-paint prints nothing rather than a stale one. */
    bool pad_shadow_log = false;  // each drawn pad's lit verdict + cache, 1/s

    std::string font_path = "res/fonts/DejaVuSansMono.ttf";
    float font_size = 14.0f;
    int frame_cap = 60;
    /* Skip the 3D paint pass (#212): the state pass, the logic tick and the UI
       still run, so only pixels go away. For runs that read logs, not the window. */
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
       --perf's paint half says what the frame cost to DRAW, not just to submit.
       The stall breaks the CPU/GPU overlap: a ruler for A/B-ing a render change,
       not a mode to fly in. */
    bool perf_gpu = false;
    /* Seconds of run time between [perf] rows (#676); the rows carry render's
       halves, which only the exit summary broke down. */
    double perf_interval = 1.0;
    bool pose_jitter = false;  // the drawn pose per render frame
    float camFovDeg = 60.0f;
    // terrain LOD: a patch subdivides while it projects wider than this [px].
    int terrain_px = 512;
    // Debug: pin every body's terrain leaf depth, past the radius law's cap
    // ([8,14] since #1568). 0 = the law; the dial that measures #1568's ceiling.
    int terrain_depth = 0;
    // Debug: which depth holds the Bullet collider, separate from the visual cap
    // (0 = follow it). The A/B that keeps --terrain-depth from booby-trapping the
    // ground under a hull (#1576).
    int terrain_collider_depth = 0;
    // Debug: gain on the ground detail texture (its albedo mix and the normal
    // perturbation it drives). 1 = shipped, 0 = no ground texture at all.
    float terrain_texture = 1.0f;
    // Debug: the skylight gain, which the law sets from the air column. <0 = the
    // law. With the star down that gain is the ground's only light (#1498).
    float terrain_skylight = -1.0f;
    // Debug: the share of the dome's after-sunset glow the ground catches too.
    // -1 = the shipped share (#1589).
    float terrain_dusk = -1.0f;
    // Loop frames at which to weigh the painted frame and print [lookhist]
    // (#1506): the coarse scene witness for lighting laws.
    std::vector<long long> look_hist;
    // Debug: AMP[,OCTAVES[,PERSISTENCE]] authoring a mapped body's near-field
    // relief at load, so the band its heightmap texels cannot carry is an A/B.
    std::vector<double> terrain_micro;
    // Debug: metres for surface.detail_amplitude, the long end of the field.
    // -1 = whatever the system authored.
    float terrain_residual = -1.0f;
    // Debug: radius [m] around each authored site inside which the FBM relief
    // vanishes (#1579). -1 = as authored, which is off.
    float terrain_relief_site = -1.0f;
    float terrain_site_floor = -1.0f;
    std::vector<double> terrain_rough;   // REF [FLOOR] [CAP], #1580
    // Debug: depth [m] over which a Flat sea lightens toward the shore (#1584).
    // -1 = as authored, which is off.
    float terrain_sea_shelf = -1.0f;
    std::vector<double> terrain_pal_lat;   // WEIGHT [ALT [POLAR_ALT]], #1599 #1633
    // Debug: [m ASL] floor under that fade line (#1634). -1 = the law's own, which is the
    // body's measured biome cut; 0 = no floor, the pre-#1634 look.
    float terrain_pal_floor = -1.0f;
    // Debug: W in [0..1] -- the share of every land colour's chroma mixed toward that
    // colour's own grey (#1623). -1 = as shipped, which is 0.5.
    float terrain_colour_wash = -1.0f;
    // Debug: GLINT [WAVE] -- override a sea body's surface.sea_glint /
    // sea_waves on either sea path; Earth ships mesh (#1594, #1585).
    std::vector<double> terrain_water;
    // Debug: LON LAT whose star elevation --sun-place prints. A night pose and a
    // shadowed foreground measure the same in pixels; only the frames know.
    std::vector<double> sun_place;
    // Build those patches inline instead of on the job worker (--terrain-sync),
    // so the ground's collision hull lands on the same tick every run.
    bool terrain_sync = false;

    // Run EVERY job body inline rather than on the worker (--jobs-sync): a pinned
    // run spends its sim seconds in ~2 s of wall, so a worker bake never lands (#1538).
    bool jobs_sync = false;

    std::vector<double> free_cam_pos;
    std::vector<double> free_cam_fwd;
    std::vector<double> free_cam_up;
    // The same pose in terrain terms: LON LAT CLEAR [deg deg m above the analytic
    // ground] and AZ EL look [deg, az 0 = north, el 0 = along the horizon]. Needs
    // the body transform, so it resolves in the paint pass, not at parse.
    std::vector<double> free_cam_llh;
    std::vector<double> free_cam_look;
    bool use_free_cam = false;
};

/* Fills args from the command line. Returns true on success; false with the
   process exit code in *exit_code for --help / --version or invalid input. */
bool parse_cli(int argc, char **argv, GameArgs &args, int *exit_code);

/* Cadence of the periodic state logs, in WALL-clock ms: 2Hz for the books
   (--spin-log, --mass-log, --fuel-log, --drain-log, --power-log), 10Hz for
   --slew-log. Their own rate, not --orbit-interval. tick.cpp gates on these;
   tests/test_cli.cpp fails if --help drifts from them. */
inline constexpr int kStateLogMs = 500;
inline constexpr int kSlewLogMs = 100;

/* The longest wait a cadence knob may ask for, in seconds of run time (#673).
   Every periodic log counts its interval in Uint32 MILLISECONDS, so a wait past
   ~49.7 days wraps to an arbitrary rate. parse_cli refuses past this; the clamp
   in gateIntervalMs() below is the belt for non-CLI callers. */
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
   quadratic in it. The ceiling is the RESOLUTION law, not memory: 4096 columns
   cannot resolve the sphere any finer. Refuse at the gate like the interval
   knobs (#673), whether or not a bake is asked for -- the Surface Map window
   offers no size box, so surfmap.cpp reads this for every bake. Its max(16,n)/
   max(8,h) clamp stays as the sweep's own invariant. */
inline constexpr int kSurfmapNCeiling = 4096;
inline constexpr int kSurfmapNFloor = 16;

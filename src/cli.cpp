// cli.cpp -- command-line parsing (CLI11) + the --sim-press / --sim-mouse
// folding. Fills GameArgs (cli.h).
#include "cli.h"
#include "fmt.h"        // lowerCase for the enum-style flags
#include "impact.h"     // kHardImpactSpeed/kDestroyImpactSpeed, quoted in the two helps
#include "settings.h"   // kTerrainPxMin/Max (the --terrain-px range)
#include "sas_policy.h"  // sasPolicyName: the --sas-policy member list
#include "slew_mode.h"   // slewModeWords: the --autopilot member list (#498)
#include "timestep.h"    // kMaxSubSteps: the floor under --max-sub-step
#include "version.h"   // VERSION

#include <cmath>
#include <cstdio>
#include <cstdlib>

#include <algorithm>   // stable_sort on the --ui-* queue

#include <CLI11/CLI11.hpp>

/* Parses the leading "AT_MS," of a --ui-* value, leaving everything after the
   comma in `rest`. Prints the error and returns false; the callers are the
   --ui-click/--ui-type/--ui-scroll loops, which share the time token exactly. */
static bool parse_ui_time(const std::string &spec, const char *flag,
                          Uint32 &at_ms, std::string &rest) {
    const size_t comma = spec.find(',');
    if(comma == std::string::npos) {
        printf("error: %s expects AT_MS,... (e.g. %s 1500,\"Title Menu/"
               "New Game\"); got '%s'\n", flag, flag, spec.c_str());
        return false;
    }
    const std::string ts = spec.substr(0, comma);
    char *end = nullptr;
    const unsigned long t = strtoul(ts.c_str(), &end, 10);
    // The end-pointer test alone would accept "-5" (strtoul wraps); the range
    // test also keeps the Uint32 cast honest.
    if(ts.empty() || end != ts.c_str() + ts.size() || t > 0xFFFFFFFFUL) {
        printf("error: %s time '%s' is not a loop time in ms "
               "(0..4294967295)\n", flag, ts.c_str());
        return false;
    }
    at_ms = (Uint32)t;
    rest = spec.substr(comma + 1);
    return true;
}

bool parse_cli(int argc, char **argv, GameArgs &args, int *exit_code)
{
    CLI::App app{"Open Space Program"};

    // CLI11 throws CallForVersion on parse; the catch below routes it through
    // app.exit().
    app.set_version_flag("--version",
                         std::string("Open Space Program ") + VERSION,
                         "Prints the version and exits");

    app.add_option("--title-body", args.title_body,
        "Pin the title-screen backdrop to this body instead of a random "
        "non-star one (a test / visual-regression hook; default: random)");

    app.add_option("--system", args.system_file,
                   "Star-system JSON file to load (default: "
                   "res/systems/ksp_system.json; try res/systems/old_system.json "
                   "for the Eerbon system)");

    app.add_option("--res-overlay", args.res_overlay,
                   "Resolve res/... against DIR/res/... first, falling back to "
                   "the real tree -- files AND directory listings (the e2e "
                   "world; default: off)")
        ->check(CLI::ExistingDirectory);

    app.add_option("--parts", args.parts_file,
                   "Parts catalog JSON (default: res/data/parts.json)");

    app.add_option("--experiments", args.experiments_file,
                   "Experiment family JSON (default: res/data/experiments.json)");

    app.add_option("--kerbals", args.kerbals_file,
                   "Kerbal roster JSON: the named crew the ships draw from, "
                   "each with id, name and piloting/science/engineering 1..5 "
                   "(default: res/data/kerbals.json)");

    app.add_option("--startship", args.startship,
                   "One start ship: name,def,body,scenario[,site] -- the "
                   "first four required, the fifth an optional pad id (e.g. "
                   "racer,res/ships/racer.json,Kerbin,pad,ksc_runway). Named "
                   "params work too, in any order: site=, lat=/lon= (deg) to "
                   "put an AIR spawn over a map point instead of the bed's "
                   "own place -- lat,lon as on the atlas and as a world pad "
                   "(e.g. racer,res/ships/racer.json,Kerbin,flying-cruise,"
                   "lat=15.432,lon=46.894) -- and alt= (METRES above mean sea "
                   "level, the number --drag-log calls alt_asl) to set a "
                   "circular bed's height instead of the height the scenario "
                   "authors (e.g. racer,res/ships/racer.json,Kerbin,flying-"
                   "high,alt=84000). A pad bed already has a place: its "
                   "site's, and its height is the ground under it; an ellipse "
                   "bed authors two apsides, so alt= is refused on both. A "
                   "height that is accepted sits above the body's peaks -- or, "
                   "on an air bed that named lat=/lon=, above the ground at the "
                   "point it named (#1522) -- and inside the region that body "
                   "places beds in -- inside its "
                   "near-body shell for a bed that reads the air, inside its "
                   "sphere of influence for one that only orbits (past the "
                   "shell the bed rides the body's inertial frame, as "
                   "inertial-orbit and high-orbit do). A bed that flies by "
                   "air load must be asked where there is air. The bed's "
                   "STATE asks too: speed= (m/s -- the speed through the AIR "
                   "on a bed that reads air, the frame speed on one that "
                   "does not), heading=/pitch= (deg: nose AND flight path, "
                   "in the local horizon frame -- heading from north toward "
                   "east, pitch above it), and roll=/yaw=/aoa= (deg: the hull "
                   "about its own nose, up and wing-span axes, AFTER the aim, so "
                   "yaw=+3 points the nose 3 deg off the flow the path is "
                   "holding -- sideslip (Beta) -- while aoa=+4 puts it 4 deg "
                   "ABOVE that flow, which is the angle of attack the --drag-log "
                   "row and the SURFACE readout print, exactly as asked whatever "
                   "bank is asked. (Ask a bank AND a sideslip together and that "
                   "pair leaks atan2(sin yaw x sin bank) of alpha on its own; "
                   "aoa= adds on top of it.) None of the three moves the path, "
                   "and pitch= moves nose and path together, so it cannot "
                   "incidence (#1223). "
                   "A pad bed takes only heading= of these -- it yaws the"
                   " hull off the heading its site authors rather than let"
                   " the hull borrow that scenery azimuth (#1520). An ellipse"
                   " bed refuses every state ask, as both refuse alt=."
                   " Nothing re-solves the orbit: ask 9 km/s "
                   "on a 700 km circle and the bed gives you that state, on "
                   "whatever conic gravity then makes of it. And where to "
                   "STAND the bed: ahead=/side=/up= (METRES, signed -- along "
                   "the velocity the bed carries, along its orbit binormal, "
                   "along local up), so two hulls on one bed can start 10 m "
                   "apart rather than needing spawn, fly over, spawn. side=20 "
                   "on an orbit bed is where that bed's second slot would "
                   "have stood; ahead=/up= give the fore-and-aft and radial "
                   "the slot spread never does, and an up= that would put the "
                   "hull under the body's mean-sea datum is refused. The hull "
                   "keeps the bed's velocity: an offset moves the place, not "
                   "the state. An ellipse bed refuses these (its apsides ARE the"
                   " bed); a pad bed takes them only on a space dock, where they"
                   " move the hull within the dock's bubble -- a surface pad or "
                   "an air platform stands where its deck stands (#1251). "
                   "Repeat the flag "
                   "for more ships; ships sharing a "
                   "body+scenario are spaced apart in orbit but default to "
                   "the same pad. --startships is the same list as a JSON "
                   "file (and overrides it)");

    app.add_option("--startships", args.startships_file,
                   "Start-ship-list JSON: one entry per ship, each naming all "
                   "four of name, ship def, body and scenario (the game "
                   "errors if any is missing), plus an optional \"site\" pad "
                   "id, an optional \"lat_deg\"/\"lon_deg\" pair to put an "
                   "air bed over a map point (same convention as a "
                   "world_buildings entry), or an optional \"alt_m\" to set a "
                   "circular bed's height in metres above mean sea level, or "
                   "an optional \"speed_mps\"/\"heading_deg\"/\"pitch_deg\"/"
                   "\"roll_deg\"/\"yaw_deg\"/\"aoa_deg\" to set the state it starts in "
                   "(same meaning as --startship's speed=/heading=/pitch=/"
                   "roll=/yaw=/aoa=), or an optional \"off_ahead_m\"/"
                   "\"off_side_m\"/\"off_up_m\" to stand the bed a signed "
                   "number of metres along its own axes -- ahead along the "
                   "velocity it carries, side along its binormal, up along its "
                   "radial -- which is how two hulls start 10 m apart on one "
                   "bed instead of needing spawn, fly over, spawn (#1251). "
                   "Ships sharing a body+scenario are "
                   "spaced apart in orbit but default to the same pad. "
                   "Overrides --startship. Try e2e/fixtures/startships.json");

    app.add_option("--load", args.load_name,
                   "Load the game from this saved directory at startup "
                   "instead of building the start ships (--startship/--startships, "
                   "--autopilot and --ascent are then ignored: the save owns the "
                   "ships, their state and the Guidance ask). "
                   "A bare name resolves to the data dir's saves/<name> "
                   "(legacy flat) or the unique saves/<game>/<name>; a path "
                   "is used as-is. In-game saving and loading go through the "
                   "Save/Load window.");
    app.add_option("--data-dir", args.data_dir,
                   "User data directory (saves/ + settings.json). Default: "
                   "the per-OS user data directory (on Linux: "
                   "~/.local/share/openspaceprogram/)");
    app.add_flag("--allow-part-geom-drift", args.allow_part_geom_drift,
                 "Load a ship whose parts have changed shape since the save "
                 "instead of refusing it (#456). A save keeps solved part "
                 "positions, so this rebuilds the saved positions against "
                 "today's meshes: wings can end up buried in a fuselage or "
                 "floating beside a wing it was bolted to. The load prints one "
                 "line per affected ship. For retaking a save you know moved, "
                 "not for ignoring the warning.");

    // Spin-test ship (no JSON def); all parts are passive tanks, so any spin is
    // self-inflicted.
    app.add_option("--radial-test", args.radial_test,
                   "Build the spin-test ship(s) instead of the start ships: "
                   "parallel | stacked | stacks | parstacks")
        ->check(CLI::IsMember({"parallel", "stacked", "stacks",
                               "parstacks"}));
    app.add_option("--ground-line", args.ground_line,
                   "Walk a line across one launch site and print the ground a wheel "
                   "would answer, then leave: SITE,ALONG_M,AZ_DEG,LEN_M,STEP_M. The "
                   "line starts where a hull SPAWNS (10% along a runway since #1533), "
                   "steps ALONG_M more along the deck's long axis, then runs LEN_M at "
                   "a compass AZ (0 = north). Each [gline] row gives the analytic "
                   "surface (ana=), the collision world's answer, the angle its normal "
                   "makes with the local up, and how far that hit stands over the "
                   "ground (ray=, tilt=, over_ground=; ray=none where nothing lay "
                   "within 14 m of ana), plus wheel= -- what wheel::strutGround hands a "
                   "strut there, the higher of the two. The last row counts ray misses "
                   "and the largest step between neighbours, so a collider outline that "
                   "steps under a wheel shows up without driving a suspension over it "
                   "(#1535). STEP_M 0.05..100, LEN_M 0..10000.");
    app.add_option("--sas-policy", args.sas_policy,
                   "Who gets an axis when the pilot's stick and a latched autopilot "
                   "law both ask for it: axis (default: a held key owns its axis and "
                   "the law keeps the others) | keep (the law keeps its full demand "
                   "and the two demands simply sum). A control preference, not "
                   "physics -- in-game this is the Settings window's Controls row")
        /* Built from sasPolicyName so the accepted words and the enum cannot drift
           apart: a rename here would otherwise survive CLI parsing and only trip
           sasPolicyFromName's assert at runtime. */
        ->check(CLI::IsMember({sasPolicyName(SasStickOwnsAxis),
                               sasPolicyName(SasKeepsAsk)}));
    /* One word list for both doors (#498): the help text, the accepted set and
       main.cpp's word->mode parse all come off slewModeWords(), so a mode can no longer
       land in the parser while the CLI still refuses its name (or the reverse). */
    std::vector<std::string> ap_words;
    for(const SlewModeWord *w = slewModeWords(); w->word != nullptr; ++w) {
        ap_words.push_back(w->word);
    }
    std::string ap_help = "Engage a slew mode on the active ship at startup: ";
    for(size_t i = 0; i < ap_words.size(); ++i) {
        ap_help += (i ? " | " : "") + ap_words[i];
    }
    ap_help += ". A test hook -- in-game these are the Autopilot window's toggles "
               "(clickable headless with --ui-click) plus Z/B for the orbital "
               "prograde/retrograde and Y / Shift+Y for the air pair (#498) "
               "(default: none)";
    app.add_option("--autopilot", args.autopilot, ap_help)
        ->check(CLI::IsMember(ap_words));
    app.add_option("--sas-rate", args.sas_rate,
                   "Ceiling on how fast an attitude AUTOPILOT may swing the active "
                   "ship, deg/s (0 = unlimited, as fast as the hardware levers). The "
                   "command-line spelling of the Systems window's SAS turn-rate slider "
                   "(#678): it clamps what the law asks for, never what the actuators "
                   "can deliver, and it does not touch the stick or kill-rot. The "
                   "slider's own floor of 0.5 deg/s is not enforced here -- a smaller "
                   "figure works, it just lags a moving aim")
        ->check(CLI::NonNegativeNumber);
    app.add_option("--rcs-frac", args.rcs_frac,
                   "How much of this hull's RCS translation authority the KEYS may "
                   "command, 0..1 (default 1 = all of it). The command-line spelling "
                   "of the Systems window's RCS translation limit (#1067). The "
                   "referent is per-direction (#1119): a hull's ceiling is the "
                   "newtons its bells can bring to bear along the way being asked, so "
                   "one position buys more on a diagonal than on an axis the ring is "
                   "thin on. The nozzles keep their ratings, only what the keys ask "
                   "for shrinks, so attitude stays honest while a heavy hull stops "
                   "being shoved at full force. 0 turns the keys off; attitude, if "
                   "enabled, still fires the ring to hold heading. The ACTIVE ship "
                   "gets it -- with several --startship specs the others keep the "
                   "default, as they do for --sas-rate")
        ->check(CLI::Range(0.0, 1.0));
    app.add_option("--rcs-att-frac", args.rcs_att_frac,
                   "How much of this hull's RCS ring it may spend on POINTING, 0..1 "
                   "(default 1 = all of it). The command-line spelling of the Systems "
                   "window's RCS attitude limit (#1124), and the other door on the same "
                   "hardware as --rcs-frac: the keys get first claim on the bells, this "
                   "dials down what is left for steering. It dims the manual stick as "
                   "well as SAS, because both ask through the same rows. The nozzles "
                   "keep their ratings -- the Systems window's hardware figure, "
                   "rcs_hw=, stays undimmed. 0 leaves the ring pointed at nothing while "
                   "the keys still push; rcs_attitude_enabled=0 is the switch that "
                   "removes the rows instead. The ACTIVE ship gets it, as with "
                   "--rcs-frac")
        ->check(CLI::Range(0.0, 1.0));
    app.add_option("--ascent", args.ascent,
                   "Fly the active ship to a circular orbit: ALTITUDE[,INCLINATION] "
                   "in metres and degrees. An ascent autopilot -- it pitches over, "
                   "burns to the asked apoapsis, coasts to the node and circularises "
                   "there. Shapes the climb for the air overhead (#960): in an "
                   "atmosphere it delays the flatten; airless bodies get the flat "
                   "schedule. Fills the "
                   "same fields and arms through the same door as the Guidance "
                   "window's Go button (clickable headless with --ui-click); ignored "
                   "with --load, which carries the ask (default: none)");
    app.add_flag("--recover-anywhere", args.recover_anywhere,
                 "Let 'Recover Vessel' recover the active ship anywhere "
                 "(the default requires it grounded on the home body). A "
                 "permission, not a way to act: the orbit cases pair it with a "
                 "click on the same button.");
    /* #1553: the two impact-cost options. This CLI11 keeps flags among its options, so
       the cli_given block below can reach them with get_option() like every other knob.
       The thresholds are impact.h's, quoted -- the seam applies them, the help only repeats. */
    app.add_flag("--impact-damage", args.impact_damage,
                 "A hard contact (>=" + impactSpeedCell(kHardImpactSpeed) +
                 " m/s closing) breaks the parts that took "
                 "it: their health goes to 0, so their functions stop -- the "
                 "struck engine goes cold, its nozzle stops steering, and the "
                 "part window says so. Off by default: the [flash] seam reports "
                 "the hit and nothing bends. A new-game setting stored in the "
                 "save; given here, the command line wins.");
    app.add_flag("--impact-destroy", args.impact_destroy,
                 ("A slam past " + impactSpeedCell(kDestroyImpactSpeed) +
                  " m/s ends the mission instead of "
                  "crediting it: the vessel is gone, its science is NOT banked, "
                  "the flight summary reads as a loss, and the crew come back to "
                  "the roster. Off by default. A new-game setting stored in the "
                  "save; given here, the command line wins."));
    app.add_flag("--dev-scenarios", args.dev_scenarios,
                 "Add the dev-only start beds (orbit, ellipse, escape, "
                 "distance-ladder, heliocentric) to the VAB's scenario "
                 "dropdown. Without it the dropdown offers only the "
                 "player-facing beds (currently just \"pad\"); the dev beds "
                 "still resolve by name here and in --startship, so this "
                 "gates the UI only");
    app.add_flag("--fleet-report", args.fleet_report,
                 "Print the fleet's airworthiness table and exit: every "
                 "res/ships/ hull built and scored with the VAB's own staging "
                 "math -- wet mass, vacuum delta-v, the delta-v the staging "
                 "table books, liftoff TWR and a verdict against the home "
                 "body's surface-orbit floor. Balance and content work: it "
                 "catches a hull that cannot lift off without flying it. "
                 "Respects --exhaust-scale; exits instead of starting the "
                 "game, before the world pre-generates.");

    // Docking pair: probe (active) + station, nose-to-nose (see src/docktest.cpp).
    app.add_option("--dock-test", args.dock_test,
                   "Build the docking pair (probe + station) instead of the "
                   "start ships: near | approach | tilt | corridor | spin | misaligned"
                   " | stale-arm | stale-target")
        ->check(CLI::IsMember({"near", "approach", "tilt", "corridor", "spin",
                               "misaligned", "stale-arm", "stale-target"}));

    app.add_option("-t,--time-accel", args.initial_time_accel,
                   "Initial time acceleration (0 = paused, default 1)")
        ->check(CLI::NonNegativeNumber);

    app.add_option("--start-time", args.start_time,
                   "Initial sim time in seconds: start the clock (and every "
                   "body's orbit and spin, which are functions of it) at a "
                   "later instant, e.g. to put a pad in daylight or line up "
                   "a transfer window (default 0)")
        ->check(CLI::NonNegativeNumber);

    app.add_option("--exhaust-scale", args.exhaust_scale,
                   "Scale the engines' exhaust velocity: thrust and delta-v "
                   "scale by it, the fuel burn does not (0.5-5.0, default 1; "
                   "the New Game sheet sets this per game and it is stored "
                   "in the save)")
        ->check(CLI::Range(0.5f, 5.0f));

    app.add_option("--hull-lift-scale", args.hull_lift_scale,
                   "Scale every part's authored body_lift: the hull's own normal "
                   "force (the [drag] row's BodyCdA=) and the lift slope and static "
                   "margin that force contributes, which are the same law "
                   "differentiated. 0 turns hull lift off entirely -- wings and "
                   "control surfaces only -- and leaves drag, side force, profile, "
                   "induced and the silhouette untouched; it does scale the hull's "
                   "share of aerodynamic rate damping, since that is the same force "
                   "read on each part's own sweep through the air (--sweep-rate, "
                   "#1377). 1 bills exactly what the catalogue authors (0-3.0, "
                   "default 1; stored in the save, like --exhaust-scale, but not on "
                   "the New Game sheet: at full tilt it moves a shipped hull's total "
                   "lift by only ~2%). It exists so a hull family opting "
                   "into body_lift can be switched off without reverting its anchors")
        ->check(CLI::Range(0.0f, 3.0f));

    app.add_option("--cam-shake", args.cam_shake,
                   "Camera shake at high acceleration (the chase cam "
                   "rumbles with the crew's felt g's): 0 disables it, "
                   "higher scales it up (0-3.0, default 1; adjustable in "
                   "the Settings window)")
        ->check(CLI::Range(0.0f, 3.0f));

    app.add_option("--drag-cd", args.drag_cd,
                   "The drag bill multiplier (src/drag.h): scales the hull's "
                   "form drag, F = -v*0.5*rho*Cd*A*v^2, the lifting/steering "
                   "surfaces' own shape drag ([drag] Profile=) and the induced "
                   "drag that lift pays -- but NOT the lift itself and not a "
                   "control surface's force. It is a drag knob, not an 'aero "
                   "weaker' knob: lower it and an airframe glides further on the "
                   "SAME wing, AoA, trim and tail download unchanged (#502). "
                   "Default 1.2; 0 removes all three drag terms "
                   "(a test / A-B knob), leaving lift standing.")
        ->check(CLI::NonNegativeNumber);

    app.add_flag("--drag-log", args.drag_log,
                 "Log the active ship's drag per tick (altitude above the datum, "
                 "density, speed, force, signed lift L_up and attitude Up, the "
                 "air's own T/p/a and the hull's Mach, and Ld= -- the air's force "
                 "split about the flow: its component perpendicular to the air-"
                 "relative flow over its component along it, which is the ratio a "
                 "glide ratio equals (#694), plus that same pair as numbers, "
                 "FlowL=/FlowD=, and tas=, the speed THROUGH THE AIR the forces "
                 "were paid on: |v| on the same row is speed over the ground, and "
                 "on a windy body they differ by more than a factor of two in q "
                 "(#1221, #1222); plus tauR=/tauP=/tauY=, the air's torque split "
                 "onto the hull's own roll/pitch/yaw axes -- |tau| prints one "
                 "number for a vector whose three axes answer different questions, "
                 "and on a hull rolling down a runway the pitch bill is 3-5x the "
                 "yaw bill that is turning it off the strip (#1258); plus Fright=/"
                 "Fup=/Fnose=, the air's FORCE on those same hull axes -- |F| is a "
                 "magnitude and FlowL= splits about the FLOW, so nothing on the row "
                 "said which way across the hull the air pushes, which is what a hull "
                 "the tires are holding asks (#1290); plus one "
                 "[surface] line per lifting "
                 "part: its angle, its q, its Mach and the watts the air is taking "
                 "from it (#730)) -- the "
                 "'is drag acting?' instrument");

    app.add_flag("--force-log", args.force_log,
                 "Log EVERY force the active ship's last substep applied, one row "
                 "each: the kind by name (the same words the F4 overlay's legend "
                 "uses), its arm from the COM, the force on the hull's own "
                 "right/up/nose axes, and the moment that arm buys as tauR/tauP/"
                 "tauY. The overlay has drawn this list for years; arrows cannot be "
                 "added up, and the questions are sums. The header row sums the "
                 "kinds the AERO pass billed and prints the gap against the [drag] "
                 "row's own |F| and tau= as dF= / dTau=, so 'do the parts close on "
                 "the ship?' is a number rather than a guess, and the non-air kinds "
                 "-- thrust, RCS, ground (wheel), water -- are printed beside it as the "
                 "forces the air cannot account for (#1328). Gravity and pure "
                 "torques (reaction wheels, the COM-shift corrections) are not in the "
                 "list, so a parked hull's rows do not sum to zero. Columns follow "
                 "their neighbour log, which means arm='s first term is the pilot's "
                 "LEFT ([grndlog]'s arm=) while F='s is the pilot's RIGHT ([drag]'s "
                 "Fright=). A hull on rails or one nobody is recording prints "
                 "on-rails: / not-recorded: instead of a ledger, because an empty "
                 "list there is an absence, not a zero force. Pairs with --drag-log "
                 "-- the 'where did that force come from?' instrument");

    app.add_flag("--aero-sweep", args.aero_sweep,
                 "Pose the active ship level and blow air at it instead of flying it: "
                 "one aero pass per (mach, beta, alpha) point on the --sweep-* grids, "
                 "printed as [asweep] rows (and as CSV with --sweep-out), then exit. "
                 "POSED, not flown -- the hull is not holding these angles, nothing "
                 "about stability is implied, and the control plates sit where a fresh "
                 "ship leaves them (neutral plus any authored trim). Mach is "
                 "air-relative: the air's own co-rotation and authored wind are "
                 "subtracted before the speed is set, so 0.9 on Kerbin is not 0.9 of "
                 "the ground speed. Every row bills the silhouette at its OWN angle: "
                 "in flight that bill is cached per flow direction at 5 deg nodes and "
                 "blended between them (drag.h, #473) -- the right trade under thrust "
                 "and a wrong one for a polar, where beta=4 would report a blend of 0 "
                 "and 5. Every row prints the law's own aoa=/beta_ "
                 "readback next to what was asked, and the same ledger closure "
                 "--force-log's header reports, so a curve off a hull whose record is "
                 "broken says so. The unit bench (tests/test_aerosweep.cpp, printing "
                 "[sweep]) already sweeps alpha, beta and Mach through a hand-built "
                 "hull in a made-up airmass; what this adds is a SHIPPED hull file, the "
                 "world's real air, and a file to leave behind. For a FLOWN polar (trim "
                 "swept, each row moment-balanced) use e2e/aoa_polar.py");
    app.add_option("--sweep-mach", args.sweep_mach,
                   "--aero-sweep Mach grid, comma list (default 0.3). Above ~0.7 the "
                   "wave bill starts showing up in Profile= and in Cd; the bar itself "
                   "is a shape effect, not a wall");
    app.add_option("--sweep-alpha", args.sweep_alpha,
                   "--aero-sweep angle-of-attack grid in degrees, comma list "
                   "(default -6,0,4,8,12). + = nose above the flow, the same sign "
                   "[drag]'s AoA= prints. Needs --sweep-alpha=-6,... whenever the list "
                   "starts with a minus, or the shell-to-CLI11 step reads it as a flag");
    app.add_option("--sweep-beta", args.sweep_beta,
                   "--aero-sweep sideslip grid in degrees, comma list (default 0). "
                   "+ = flow swung across toward the pilot's right; the hull's fin "
                   "bill and SideCdA= are what moves");
    app.add_option("--sweep-rate", args.sweep_rate,
                   "--aero-sweep pitch-rate grid in rad/s, comma list (default 0). "
                   "+ = nose-up about the hull's pitch axis -- the same axis tauP= is "
                   "quoted on, so the tauP difference between two rows that differ only "
                   "here is that hull's pitch damping derivative: the torque each part's "
                   "own sweep through the air (w x r, localFlow, #483) bills against the "
                   "spin. A posed polar used to clear the spin and could not see this "
                   "term at all. Needs --sweep-rate=-0.1,... whenever the list starts "
                   "with a minus, or CLI11 reads it as another flag");
    app.add_option("--sweep-alt", args.sweep_alt,
                   "--aero-sweep altitude in metres above the body's sea-level datum. "
                   "Default: wherever the ship spawned. Absolute, not a shift: the hull "
                   "moves along the local vertical to that height, the same ruler the "
                   "pass reads for alt_asl and rho, so the ask and the row are one "
                   "number. Under the body's authored relief is still air the model "
                   "bills (#245) -- the pass is terrain-blind, so it says so in a note");
    app.add_option("--sweep-out", args.sweep_out,
                   "--aero-sweep: also write the grid as CSV to this path (the "
                   "[asweep] rows go to stdout either way). A NAME with no slash "
                   "lands under the data dir's sweeps/, because a run's own output "
                   "does not belong in whoever's cwd happens to be the install tree; "
                   "a path with a slash in it is used as written. Columns the pass "
                   "refused to measure write \"-\", never the 0 a real reading also "
                   "prints");

    app.add_flag("--solar-log", args.solar_log,
                 "Log the star's light on the active ship per tick: distance to "
                 "the star, the flux crossing a surface normal to the beam there "
                 "[W/m2], the star's elevation over that hull's local horizon, the "
                 "flux on a horizontal plate there, and the body underneath's "
                 "authored Bond albedo and surface temperature beside the "
                 "black-body temperature the flux and albedo imply (#687). "
                 "#724 adds the field: the ground UNDER the hull at this instant "
                 "(underfoot_T), the rung of the ground law that priced it "
                 "(underfoot_src -- a stated ground temperature, the air's datum, "
                 "or DERIVED: sun + albedo, #801; a file whose mean was SOLVED "
                 "from a stated range brings its own words instead, #636) and the "
                 "knob that prices its swing (swing), plus "
                 "the knob that says how late that ground runs (lag, in radians of "
                 "phase -- #837, because underfoot_T is a lagged answer and a row "
                 "with the number but not the knob asks the reader to already know "
                 "it), then "
                 "the air at the hull as the flight model uses it (air_T), the "
                 "profile it started from (prof_T), the weight the column supplies "
                 "(w) and the authored coupling (follow) -- those four are the "
                 "aero pass's own measured numbers, so the row closes as "
                 "air_T = prof_T + follow*w*(underfoot_T - prof_T). A column dashes "
                 "for what a world does not state; only those four air columns also "
                 "dash for a hull on rails, which stops measuring its air (#744), "
                 "while the authored knobs keep printing through a warp. "
                 "Top-of-atmosphere -- no air dims the sun anywhere in the game.");

    app.add_option("--timeout", args.timeout_seconds,
                   "Auto-exit the main loop after this many wall-clock "
                   "seconds (0 = run until closed; default: 0). A --sim-steps "
                   "run exits on its step budget instead, but this cutoff still "
                   "applies, so don't pair them unless the timeout is a stray "
                   "guard rail. Note that this is a WALL cutoff: at --time-accel "
                   "N the run asks for N x this many seconds of sim time and gets "
                   "less whenever frames run slower than the 10-frame catch-up cap "
                   "allows, by an amount that depends on the machine and on what "
                   "else shares it (#402). The exit line reports what the sim "
                   "actually advanced, and warns when the cap discarded more than "
                   "half a second of it.")
        ->check(CLI::NonNegativeNumber);

    app.add_option("--sim-steps", args.sim_steps,
                   "Run exactly this many frames, then exit. For e2e: a "
                   "flight measured in FRAMES rather than wall seconds, so two "
                   "runs of one case step identically (#472). Off rails one "
                   "frame runs --time-accel logic ticks of 1/--physics-hz of sim "
                   "each -- warp buys ticks, it does not coarsen them (#1269) -- "
                   "so the frame, not the tick, is the unit the scripted clocks "
                   "count. The frame cap is lifted in this mode unless the case "
                   "names --frame-cap (or --idle-fps, to test the "
                   "idle path itself). The --sim-press / --sim-mouse / --ui-click "
                   "delays and the --*-log intervals are then counted from those "
                   "frames rather than the wall "
                   "clock -- same ms, but machine-independent. Note that makes "
                   "them immune to a paused sim: 1000 ms is "
                   "60 frames whatever the accel, which is what a flight case "
                   "assumes. At the default --physics-hz 60, 600 steps = 10 s "
                   "of RUN at any accel, which is 10 s of sim only at "
                   "--time-accel 1 and 100 s at 10. Input is "
                   "polled at the top of a frame, so an event scheduled at or "
                   "after N/hz ms can never fire, and the run prints a NOTE when "
                   "that happens. Prefer it over --timeout for anything you intend "
                   "to pin: a wall-clock cutoff lands on a different tick on a "
                   "slower machine.")
        ->check(CLI::PositiveNumber);

    std::vector<std::string> sim_press;
    app.add_option("--sim-press", sim_press,
                   "Synthetic keypresses for e2e testing: a flat list of "
                   "START_MS,DURATION_MS,KEY triples (e.g. 500,200,SPACE, "
                   "1500,100,I; spaces also separate values). KEY is a name in "
                   "the Controls window's vocabulary (A..Z, 0..9, SPACE, TAB, "
                   "ESCAPE, BACKSPACE, F1-F12, LEFT/RIGHT/UP/DOWN, LSHIFT/"
                   "RSHIFT/LCTRL/RCTRL/LALT/RALT, and the punctuation the "
                   "Controls list shows: - = [ ] \\ ; ' ` / .) or a decimal SDL "
                   "keycode. The key is pressed START_MS after the main loop "
                   "starts and held for DURATION_MS. Repeat the flag to append "
                   "more triples.")
        ->delimiter(',');

    std::vector<std::string> sim_mouse;
    app.add_option("--sim-mouse", sim_mouse,
                   "Synthetic mouse input for e2e testing: a flat list of "
                   "TIME_MS,DURATION_MS,X,Y,BTN quintuples (e.g. "
                   "500,0,400,300,1 = click LMB at (400,300) after 500ms; "
                   "500,600,900,500,RMB = RMB-drag to (900,500) over 600ms "
                   "to orbit the camera; spaces also separate values). X,Y "
                   "are absolute window pixels (the cursor moves there; the "
                   "delta from the previous position drives the camera look: "
                   "yaw = -dx/200 rad, pitch = +dy/200 rad, 200px ~= 1 rad). "
                   "BTN is an SDL button code (1=LEFT, 2=MIDDLE, 3=RIGHT) or "
                   "name (L/LEFT/LMB, M/MIDDLE/MMB, R/RIGHT/RMB); 0/NONE = "
                   "move only; 4/WHEEL_UP and 5/WHEEL_DOWN = one wheel notch "
                   "(zoom in / out in orbit camera; X,Y and DURATION "
                   "ignored, one notch per entry). DURATION_MS>0 with a "
                   "button = a drag (held); 0 = a quick click. An MMB drag "
                   "pans the camera's AIM instead of its position: the subject "
                   "slides with the cursor (the rate is the screen's own px per "
                   "radian at the focus) and stops at the frame edge; a "
                   "0-duration MMB press puts it back in the middle. CAUTION in "
                   "flight: a 0-duration RMB press is a part PICK -- it opens "
                   "that part's window, and a window under the cursor then "
                   "captures the mouse, so the NEXT RMB drag is silently "
                   "truncated mid-gesture. Give a camera drag its own "
                   "DURATION_MS>0 and check it with --cam-log (yaw/pitch for an "
                   "orbit, pan=/aim= for a pan, plus the rmb=/cap= gates). "
                   "Repeat the flag to append more "
                   "quintuples.")
        ->delimiter(',');
    std::vector<std::string> ui_focus;
    app.add_option("--ui-focus", ui_focus,
                   "Park the simulated cursor on a named part: a flat "
                   "list of MS,PART pairs (e.g. 1500,engine_1 = at 1.5s put "
                   "the cursor on the part whose id is engine_1). The test "
                   "names the PART; the game projects it to a pixel with the "
                   "same math the pick uses, so the case carries no pixel that "
                   "only means something in one camera framing. It is a "
                   "teleport, not a drag, and the real raycast pick still runs: "
                   "if another part is in front, that one gets selected and the "
                   "case sees it; if an imgui window owns every pixel that picks "
                   "it, the aim prints [uifocus] ... FAILED rather than parking "
                   "the cursor under the panel (orbit, or TAB hides the windows). "
                   "Click where it lands with X,Y = CUR: a CUR "
                   "action re-aims on its own frame, since the ship has moved "
                   "since this line ran, and an action that carries its own "
                   "pixels retires the aim. A failed re-aim prints [uifocus] "
                   "... re-aim FAILED and clicks where the cursor stands, so "
                   "FORBID FAILED. Prints "
                   "[uifocus] so a case can pin it. A bare PART_ID is a VAB "
                   "build part; SHIP/PART_ID is a part of a ship in the world, "
                   "which is how a Flight case reaches a part's RMB window; "
                   "PART_ID#NODE_ID is one of a build part's stack NODES, which "
                   "is what a stacking click actually aims at -- the part's own "
                   "origin sits further in than its nodes do.")
        ->delimiter(',');

    std::vector<std::string> sim_mode;
    app.add_option("--sim-mode", sim_mode,
                   "Synthetic display-mode change for e2e testing: a flat "
                   "list of TIME_MS,MODE,WIDTH,HEIGHT quadruples (e.g. "
                   "2000,borderless,1024,768,5000,exclusive,640,480; "
                   "spaces also separate values). MODE is "
                   "windowed|borderless|fullscreen|exclusive; WIDTH / "
                   "HEIGHT of 0 keep the launch --width/--height (native "
                   "fullscreen ignores both). Each change is applied "
                   "TIME_MS after the main loop starts, through the same "
                   "Renderer::setWindowMode path the Settings dropdowns "
                   "use. Repeat the flag to append more quadruples.")
        ->delimiter(',');

    /* No ->delimiter: the path may contain commas, so each value stays one
       string and the split at the first comma happens below (src/uiinput.cpp). */
    std::vector<std::string> ui_click;
    app.add_option("--ui-click", ui_click,
                   "Synthetic imgui click for e2e testing: AT_MS,WINDOW/LABEL "
                   "(e.g. 1500,\"Title Menu/New Game\", 3000,\"Game Menu/"
                   "Tracking Station\"). The click lands on the first frame "
                   "from AT_MS on whose previous imgui frame drew a matching "
                   "item, through imgui's own input queue -- so the widget "
                   "must exist and be on screen, unlike the --*-at hooks that "
                   "call the action directly. WINDOW may be omitted to match "
                   "the label in any window; labels match exactly, imgui's ## "
                   "disambiguator included, so --ui-list is the source of "
                   "truth for what to write. Repeat the flag, or "
                   "space-separate the values, for more clicks.")
        ->expected(-1);

    app.add_option("--ui-list", args.ui_list_ms,
                   "Dump every clickable imgui item (window, label, rect) at "
                   "each time given, for writing --ui-click paths and "
                   "--ui-scroll targets (test hook). Repeat the flag for more "
                   "than one dump: a case that toggles a switch needs one "
                   "dump either side of the click. Times may also be "
                   "comma-separated (1000,2000) like the other --*-interval "
                   "lists -- a bare '1000,2000' here used to parse to nothing "
                   "and dump no rows at all.")
        ->expected(-1)
        ->delimiter(',');

    std::vector<int> hold_jobs;
    app.add_option("--hold-jobs", hold_jobs,
                   "FROM_MS,TO_MS: skip the job runner's poll() inside that span "
                   "(test hook, #748). Posted jobs still RUN on the worker; only "
                   "their main-thread continuations are deferred, so the UI keeps "
                   "drawing the previous result while the state already describes "
                   "the new one -- the in-flight state a long job has and a case "
                   "could not reach before, because a bake lands ~100 ms after it "
                   "is posted. Times count on the same schedule clock as --ui-click. "
                   "Prints [holdjobs] at both ends of the span.")
        ->delimiter(',');

    std::vector<std::string> ui_scroll;
    app.add_option("--ui-scroll", ui_scroll,
                   "Synthetic imgui wheel scroll for e2e testing: "
                   "AT_MS,TARGET,NOTCHES. NOTCHES > 0 scrolls up, < 0 down "
                   "(|NOTCHES| <= 100). TARGET is a window name (e.g. "
                   "##Combo_00, the popup --ui-list reports) or a visible "
                   "WINDOW/LABEL item. With no slash, a window that can scroll "
                   "wins over a same-named row, and matching both prints "
                   "ambiguous; a trailing / asks for the window reading even in "
                   "a WINDOW/LABEL path. A row below a popup's fold has no label "
                   "until it is scrolled into view, so target the popup window "
                   "first. TARGET may contain commas -- NOTCHES is the last "
                   "field. Repeat the flag, or space-separate the values.")
        ->expected(-1);

    std::vector<std::string> ui_type;
    app.add_option("--ui-type", ui_type,
                   "Synthetic imgui text entry for e2e testing: "
                   "AT_MS,WINDOW/LABEL,TEXT. Clicks the widget to focus it, "
                   "selects all, then queues TEXT through imgui's own character "
                   "input -- so the widget's filters and length cap run, and a "
                   "pre-filled field (\"game1\", \"save1\") is replaced rather "
                   "than appended to. Fails like --ui-click if the widget is "
                   "not there. TEXT may contain commas; a path that does cannot "
                   "be named here. Repeat the flag, or space-separate the "
                   "values.")
        ->expected(-1);

    app.add_option("--atlas-dump", args.atlas_dump_ms,
                   "Print the System Atlas at this loop time in ms: one "
                   "[atlas] line per body (tree order, research weight, "
                   "approach Δv, science found) plus its dossier -- radius, "
                   "mass, gravity, escape velocity, day length, axial tilt, "
                   "air, and the orbit's semi-major axis / eccentricity / "
                   "apsides / period / plane tilt (ecl, parent, eq.) / node "
                   "(ecl, parent) / periapsis longitude. "
                   "The same strings the "
                   "Research Lab's Atlas draws, so the terminal and the "
                   "window cannot disagree (test hook; -1 = never)");

    app.add_option("--atlas-hide", args.atlas_hide,
                   "Hide System Atlas row classes -- one comma-separated list "
                   "out of moons, stations, runways, pads (e.g. "
                   "\"runways,pads\"). It hides them from BOTH the Atlas "
                   "window's list and --atlas-dump, because both read the one "
                   "pre-built row list; a body row's stations=/sites= counts "
                   "stay the full truth and the dump leads with hidden= for "
                   "whatever is off. Same four things as the window's Show: "
                   "checkboxes (#1334)");

    app.add_option("--staff-dump", args.staff_dump_ms,
                   "Print the Staff Lounge at this loop time in ms: one "
                   "[staff] line per staff member with their skills (P/S/E) "
                   "and where the world has them -- At <building>, Aboard "
                   "<ship> (<body>), On EVA (<body>), or Missing -- plus the "
                   "fully lit shade their suit wears. "
                   "The same strings the Staff Lounge window draws "
                   "(test hook; -1 = never)");

    app.add_option("--stage-dump", args.stage_dump_ms,
                   "Print the staging tree at this loop time in ms: one "
                   "[stagetree] line per part -- index, part id, def name, "
                   "parent id, stage label, and what a stage press DOES to it "
                   "(engine / decoupler / chute / nothing) -- then a summary "
                   "with the label span, the press count that implies, and how "
                   "many parts carry a label that answers to nothing. Reads the "
                   "VAB build when the editor holds one, otherwise the active "
                   "hull; the line names which. The roles are derived from the "
                   "part def, never authored, and are the only readings of a "
                   "label the sim has (#1009; test hook; -1 = never)");

    app.add_option("--map-plane", args.map_plane,
                   "Test hook: start the orbit map in this plane slot "
                   "(0 equatorial, 1 ecliptic, 2 orbital, 3 target orbit -- "
                   "needs --transfer-target, else it measures against the "
                   "ecliptic and says so). The flight "
                   "readout measures Inc/LAN/LPe in the plane the map shows, "
                   "so this pins those branches without driving the combo "
                   "widget (default -1 = leave it alone)")
        ->check(CLI::Range(-1, 3));

    app.add_option("--map-dump", args.map_dump_ms,
                   "Test hook: print the orbit map's in-plane basis (n, e1, "
                   "e2 and the prograde sweep sign) plus the AN/DN crossings "
                   "it marks [m, focus at the origin, in the focus's inertial "
                   "frame; \"-\" where the orbit does not cross that plane], "
                   "for every plane slot it "
                   "can resolve -- the target-orbit slot needs a transfer "
                   "target -- "
                   "at this loop time in ms: one [mapdump] line per slot, "
                   "from the same code the map windows use (test hook; "
                   "-1 = never)");

    app.add_option("--hub-cam-dump", args.hub_cam_dump_ms,
                   "Authoring hook (#1509): print the live camera pose in the "
                   "home body's ROTATING frame at this loop time in ms -- one "
                   "[hubcam] line, paste-ready as surface.hub_camera "
                   "{pos, fwd, up, fov}. Fly the view in free cam, dump, paste "
                   "(-1 = never)");

    app.add_flag("--ascent-log", args.ascent_log,
                 "Print the ascent law's phase, throttle, apsides and cutoff once "
                 "per --orbit-interval (--ascent implies nothing here)");
    app.add_flag("--orbit-log", args.orbit_log,
                 "Periodically print the ship's orbital elements to stdout "
                 "(for measuring orbital stability)");

    app.add_flag("--plane-log", args.plane_log,
                 "Test hook: draw the Orbital plane overlay (the Settings "
                 "checkbox otherwise leaves it off, and the flag would log "
                 "nothing) and periodically print what it drew -- the plane "
                 "normals, the ascending node, the dihedral and the "
                 "prograde/normal flight markers, all render-frame, so a wrong "
                 "frame transform shows up as a number");

    app.add_option("--orbit-interval", args.orbit_interval,
                   "Seconds of the run's clock between --orbit-log / --plane-log "
                   "lines (wall clock, or the scripted frame clock under "
                   "--sim-steps; "
                   "default: 1). Never shorter than one --physics-hz tick: no "
                   "log can sample faster than the sim steps; never longer than "
                   "3600s: past that the gate's millisecond count wraps instead "
                   "of getting quieter. The state logs "
                   "(--mass-log, --fuel-log, --drain-log, --power-log, "
                   "--spin-log, --slew-log) keep their own cadence, stated in "
                   "each flag's help")
        ->check(CLI::PositiveNumber);

    app.add_flag("--record", args.record,
                 "Write a flight recorder trace (#662): one file per run, named "
                 "for the hull it traces, beside the save slots when the game has "
                 "claimed a game dir and under the data dir's flights/ when it "
                 "has not. Each sample is one [rec] line in the flight logs' "
                 "grammar -- t= counts run time since the trace began (the "
                 "header's t0= is the mission clock it started at), then the "
                 "channels the game already publishes for that tick: the physics "
                 "pass's own readings (alt_asl, v, rho, F, L, Cd, A, aoa, beta, "
                 "cpl, ind, chute, T, p, a, mach, mass, thr, stg) and the frame "
                 "readouts the SURFACE and ORBITAL windows show (alt_agl, v_surf, "
                 "v_orb, vs, hs, lat, lon, pitch, roll, hdg, dv, acc). The file's "
                 "first two lines carry the version, the channel names and the "
                 "interval. The recorder computes nothing: it reads the same "
                 "fields --drag-log and --info-log print, so a recorded number "
                 "cannot disagree with a logged one. The trace follows the stack "
                 "through staging because it belongs to the game, not to the "
                 "vessel.");

    app.add_option("--record-interval", args.record_interval,
                   "Run time between recorder samples, in seconds (default 0.25). "
                   "Feeds both the --record trace and the in-game history the "
                   "Recorder window reads (#972), so it has an effect without "
                   "--record. The same clock every periodic log gates on, so it is "
                   "sim time under --sim-steps and wall time live: at warp the "
                   "samples are further apart in mission time. Never shorter than "
                   "one --physics-hz tick: a recorder cannot sample faster than the "
                   "sim steps; never longer than 3600s: past that the gate's "
                   "millisecond count wraps instead of getting quieter")
        ->check(CLI::PositiveNumber);

    app.add_flag("--dbg-log", args.dbg_log,
                 "Periodically print ship position/altitude/velocity "
                 "(surface-level companion to --orbit-log)");

    app.add_flag("--info-log", args.info_log,
                 "Periodically print the Orbit Info + Surface Info window "
                 "values (body, vel, alt, apsides, elements, attitude, "
                 "surface coords) to stdout");

    app.add_flag("--hsi-log", args.hsi_log,
                 "Periodically print the HSI card's numbers to stdout: the "
                 "strip's figures (dist, arc, along, across, above, off course, "
                 "path, glide error, closing, ground closing, sink), the two "
                 "needles as "
                 "fractions of the deviation box, and the PIXELS the card drew "
                 "its marks at (the bars, the bank pointer, the crab dot, the "
                 "off-scale chevrons) with the card's centre and radius. The "
                 "card is DRAWN rather than printed, so this is the only way "
                 "any of it exists outside a screenshot -- and the reason the "
                 "row is opt-in instead of riding on the window being open: a "
                 "pilot reads the instrument, not a console streaming it at "
                 "2 Hz.");

    app.add_flag("--dock-log", args.dock_log,
                 "Periodically print the Docking window's numbers to stdout: the "
                 "two hulls it is judging, why the dock refuses or says go, the "
                 "align angles, the turn/push/drift it is asking for, twist, "
                 "range, face gap, capture range, relative speed and closing, "
                 "and the window's own anchor. Off by default -- the panel "
                 "keeps words in the refused states, but in the measured state "
                 "it is a dial, so the row witnesses drawn geometry rather than "
                 "echoing text. Same rule as --hsi-log (#1274).");

    app.add_flag("--debug-accel", args.debug_accel,
                 "Per-substep dump of every ship's thrust force + velocity "
                 "(diagnosing spurious forces on dropped ships)");

    app.add_flag("--xfer-log", args.xfer_log,
                 "Periodically print the transfer planner's solution to "
                 "stdout (needs a target -- --transfer-target selects one -- "
                 "and the TARGET window's \"Compute transfer\", which asking "
                 "for this log turns on)");

    app.add_flag("--relvel-log", args.relvel_log,
                 "Periodically print what the HUD's two target "
                 "relative-velocity markers were placed from (target, its "
                 "kind, the relative speed and the target's inertial speed). "
                 "The markers are billboards, so this is the only way to see "
                 "that a target reached them at all");

    app.add_flag("--tgtmark-log", args.tgtmark_log,
                 "Periodically print what the HUD's transfer-target mark was "
                 "handed: the target, its kind, its point in the render frame, "
                 "that point's distance from the focus body's centre, the "
                 "camera, the eye-to-target distance, the normalized vector the "
                 "billboard itself received (- when the draw was skipped) and "
                 "whether it drew. The mark is a billboard, so this is its only "
                 "face -- it records the placement, not the pixels");

    app.add_flag("--dockhud-log", args.dockhud_log,
                 "Periodically print what the docking approach ladder (#1146) was "
                 "placed by: the targeted port and its ship, the rung count and "
                 "spacing, the presented face and bore axis in the active ship's "
                 "frame, how far out along that axis the mating hull stands and "
                 "which rung sits at that gap, and whether the ladder drew (with the "
                 "reason when it did not). Ten line loops leave no other face -- this "
                 "records the placement, not the pixels");

    app.add_flag("--gatehud-log", args.gatehud_log,
                 "Periodically print what the approach-gate ladder (#1345) was placed "
                 "by: the landing site picked in the TARGET window, what the card says "
                 "about that strip's funnel, the step the gates are spaced at and the "
                 "size that implies, the threshold and funnel direction they were laid "
                 "from in the render frame, how far out along the funnel the hull stands "
                 "and which gate that lights, and whether the gates drew (with the reason "
                 "when they did not). Ten line loops leave no other face -- this records "
                 "the placement, not the pixels");

    app.add_option("--transfer-target", args.transfer_target,
                   "Transfer planner target: a child body of the ship's "
                   "current body, another ship in the same body, or an "
                   "orbital station around it");

    app.add_flag("--porkchop-log", args.porkchop_log,
                 "Print the porkchop plot's best cell (min dv, its departure "
                 "delay + time of flight) to stdout whenever the plot is "
                 "computed (P key or the window's button)");
    app.add_option("--porkchop-n", args.porkchop_n,
                   "Porkchop plot grid size (porkchop-n x porkchop-n); the "
                   "size knob, a Settings-window hook later. Cost is n^2: "
                   "~25 ms at 40 x 40, ~0.9 s at the default 256 x 256. The "
                   "sweep runs on a worker thread, so the frame rate is "
                   "unaffected and the last grid stays on screen")
        ->check(CLI::Range(1, 2048));
    app.add_option("--porkchop-bench", args.porkchop_bench,
                   "On the plot trigger (P), sweep these grid sizes back to "
                   "back off ONE ship/target snapshot and log each, so the "
                   "grids differ only in resolution. Swept ascending; the live "
                   "plot keeps the largest, e.g. --porkchop-bench 40,128,256")
        // CLI11's number lexer otherwise reads "40,128" as one integer, 40128.
        ->delimiter(',')
        // A sweep is ONE job, so an unbounded list is unbounded worker time the
        // process must wait out before it can exit or switch system.
        ->expected(1, 8)
        // Looser than --porkchop-n's cap: an offline sweep, not the live plot.
        ->check(CLI::Range(1, 4096));
    app.add_option("--porkchop-dump", args.porkchop_dump,
                   "Directory to write each computed porkchop grid into as "
                   "CSV (one row per ToF sample, NaN = no solution); implies "
                   "--porkchop-bench's per-grid logging");

    app.add_flag("--surfmap-log", args.surfmap_log,
                 "Print the surface map's columns to stdout whenever the map is "
                 "computed (M key or the window's button): the map type and level, "
                 "the base picture's RGB means (dashes under a temperature map) "
                 "and, for a temperature map, what the sweep priced");
    app.add_option("--surfmap-n", args.surfmap_n,
                   "Surface map width in pixels (height = surfmap-n / 2); "
                   "default 512. The sweep costs w*h, so each doubling of this "
                   "quadruples it: measured on the map thread on Earth at 512 / "
                   "1024, the ground picture is ~112 / 454 ms, the wind picture "
                   "~91 / 394 ms and a temperature picture ~98 / 390 ms -- wind "
                   "is NOT the cheap one, it samples the same terrain noise and "
                   "then strokes arrows over it. The three pictures now cost "
                   "about the SAME first bake because they share one height grid, "
                   "and re-baking the same body at the same size is 4-13x cheaper "
                   "(ground: ~18 / 69 ms), because the sweep keeps the heights it "
                   "sampled (#839, #841); a body switch or a larger n pays the "
                   "sample again. A world with mountains costs ~17x what a flat "
                   "one does per pixel. All of these move ~15 % with machine "
                   "load, so treat these as the shape rather than the number: "
                   "sweep_ms= says what a bake took and elev_cache= says whether "
                   "it sampled or reused. 512 rather than 256 because the wind "
                   "arrows scale with the grid stride: at 256 their heads are "
                   "~2 px. Refused outside 16..4096 (#831): past 4096 a column is "
                   "0.088 deg of a sphere this picture only resamples, and an "
                   "8192-wide bake costs half a minute and 0.6 GB for nothing "
                   "finer to see");
    app.add_flag("--surfmap-noshade", args.surfmap_noshade,
                 "Skip the terminator (day/night shading) when computing the "
                 "surface map (the window's 'Sun shading' box does the same "
                 "at runtime)");

    app.add_option("--surfmap-body", args.surfmap_body,
                   "Pin the Surface Map's body to NAME at boot (the window's "
                   "combo pick), so M / the Refresh button map it. Unknown "
                   "body names are an error. A test hook (issue #72): lets "
                   "e2e set the map's body without driving the combo click");

    app.add_option("--surfmap-map", args.surfmap_map,
                   "Pin the Surface Map's picture at boot: 'ground', "
                   "'ground+ocean', 'temperature' or 'wind' (the window's 'Map' "
                   "combo). An unknown name is an error, not a silent fallback. "
                   "A test hook in the shape of --surfmap-body: a wind map needs "
                   "no combo click to appear in the log (issue #745, the wind "
                   "half #769)");

    app.add_flag("--spin-log", args.spin_log_enabled,
                 "Print the ship's rotational state to stdout every 0.5s of "
                 "wall time, paused or not: mass, centre of mass, and the "
                 "tidal gravity torque left to spin it, plus velocity and "
                 "angular velocity only while the hull is in the physics world "
                 "-- a ship on rails has none, and railed= says so. Also "
                 "implied by --radial-test");

    app.add_flag("--slew-log", args.slew_log_enabled,
                 "Print the prograde/retrograde autopilot state (slew error "
                 "angle, angular velocity split into the slew/roll/third "
                 "axes, braking-curve rate) to stdout every 0.1s of wall "
                 "time; only while the ship is under control, since a pause "
                 "clears the applied slew. Every row carries stick=[roll "
                 "pitch yaw], the manual keys' own demand (-1..1), so a key "
                 "press of your own is measurable even while a law owns the "
                 "axis. While only the stick is live the row shrinks to "
                 "mode=stick with just the rate and the torque pair. The "
                 "instrument for hunting the "
                 "prograde wobble");

    app.add_flag("--att-log", args.att_log,
                 "Periodically print the ship's own frame (nose, right, up) and the "
                 "hull's angular velocity (world coords) to stdout; the instrument "
                 "for the attitude e2e tests");

    app.add_flag("--shake-log", args.shake_log,
                 "Periodically print the camera shake state (the felt "
                 "acceleration, the amplitude, the offset) to stdout; the "
                 "instrument for the cam-shake e2e test");

    app.add_flag("--cam-log", args.cam_log,
                 "Periodically print the live camera to stdout: mode, the "
                 "orbit turntable (yaw/pitch/dist), the view direction, the "
                 "camera's up and the local vertical it should be measured "
                 "against, roll (how tilted that vertical reads on screen), "
                 "pole (the angle from the turntable's yaw axis to it -- 90 "
                 "means a left/right drag rolls the image instead of orbiting, "
                 "#876), ax1 (that same axis against the hull's own lateral "
                 "axis, so a row says which frame is in charge whatever the "
                 "hull's pose is), gf (the weight blending the turntable between "
                 "hull's attitude and a north-up surface frame while the hull "
                 "is grounded), camh (camera height above the ship's COM "
                 "plane), hi (the turntable's live +side pitch stop -- the deck "
                 "while gf is up, the pole while it is not), pan (the aim "
                 "offset an MMB drag sets: the camera does not move, only where "
                 "it looks) and aim (where that leaves the focus on screen, in "
                 "degrees off the view line, +x right +y up -- 0 0 is dead "
                 "centre) and pin= whether "
                 "the pitch clamp is holding against it, plus the two "
                 "flags that decide what a --sim-mouse gesture actually does "
                 "-- rmb= whether a right-button drag is armed, cap= whether "
                 "imgui ate the mouse (a window under the cursor swallows the "
                 "drag). --sim-mouse is documented to move the camera, yet "
                 "nothing else in stdout proves it moved: without this line a "
                 "mouse case whose drag never reached the camera still passes");

    app.add_flag("--cam-gizmo", args.cam_gizmo,
                 "Draw the frames the orbit camera is built from, at the "
                 "focus: the turntable's yaw axis (ref Z, blue), its other "
                 "two axes, the camera's own up (white) and the local "
                 "vertical (yellow). #876's complaints are orientation, not "
                 "numbers: with blue lying on the horizon, a left/right drag "
                 "is a roll of the whole image, and no --cam-log row says so "
                 "until you know which dot() to look at. Sits alongside the "
                 "reference circles; nothing else draws these");

    app.add_flag("--audio-log", args.audio_log,
                 "Trace every audio event to stdout as [aud] lines: the "
                 "device that opened, each clip loaded (format + length), "
                 "each one-shot played with its gain, and the loop fades -- "
                 "the instrument for 'did that part's sound fire?'. Same "
                 "trace the AUDIO_DEBUG=1 environment variable turns on, "
                 "which nothing in --help used to mention");

    app.add_flag("--terrain-audit", args.terrain_audit,
                 "Bill the geometry budget of every body in the loaded system and "
                 "leave: authored relief vs the grid cell its deepest patch bakes, "
                 "the leaf count the quadtree claims, a heightmap's texel pitch "
                 "against that cell, and the depth-by-depth fade ladder. Facts, not "
                 "judgements -- utils/terrain_audit.py reads the rows. Not what a "
                 "camera builds: that is --terrain-log");

    app.add_option("--ground-colour", args.ground_colour,
                   "Paint one point and say which law coloured it: BODY,LON,LAT[,ASL]."
                   " Rows split the colour into the height ramp, the latitude ramp and"
                   " the weight between them, plus the biome word. Repeatable.");

    app.add_option("--terrain-hold-body", args.terrain_hold_body,
                   "Hold one body's root terrain build: NAME,AFTER_S. The build is not"
                   " posted at load but when the SIM clock reaches AFTER_S, so a scripted"
                   " run can make 'a consumer looked first, the terrain landed later'"
                   " happen the same way at --jobs 12 or under --pin-steps. Repeatable. Not"
                   " for the body you start on: nothing holds the hull up until then.");

    app.add_option("--ground-mesh", args.ground_mesh,
                   "Paint one point the way the MESH does: BODY,LON,LAT[,LEVELS]. Rows"
                   " per detail level say what that patch actually baked, whether that"
                   " bake still matches the params the body publishes now (bake_d, the"
                   " witness that max_height and the biome cut reached the drawn"
                   " surface), and how far the nearest baked vertex sits from the"
                   " colour the law gives the point itself (law_d). Drills the column,"
                   " so run it and leave. LEVELS defaults to 6, capped at the body's"
                   " collider depth.");

    app.add_option("--terrain-transect", args.terrain_transect,
                   "Walk one body's height signal along great circles and leave: "
                   "NAME[,CIRCLES][,SAMPLES][,oct=N|amp=m|freq=f|pers=p|"
                   "det=m|fine=m|fineoct=N|finep=f][,len=m][,step=m][,sites=N]"
                   "[,at=SITE_ID;SITE_ID][,mesh=D][,meshpatch=N]. CIRCLES and "
                   "SAMPLES are positional counts (4 and 16384 by default); an "
                   "'=' on either is refused as an unknown override. "
                   "Prints asl [m] at "
                   "full detail and "
                   "as the deepest patch bakes it, so the gap between them, the "
                   "wavelengths the relief actually carries, and any aliasing are "
                   "readable. The k=v items override the height policy for this dump "
                   "only, to A/B a generator change without editing JSON; the header "
                   "repeats them (fine= prices a fine octave range the generator does "
                   "not have yet, see #1566). mesh=D[,meshpatch=N] adds M rows: N "
                   "baked patches in a row at depth D, i.e. what the DRAWN surface "
                   "carries -- its spacing, its band-limit and the height quantum it "
                   "stores (#1567). Reads with utils/terrain_audit.py, which prints "
                   "what a pilot can see at each altitude, bills drawn against field "
                   "over the SAME ground, and compares dumps of the same body. len= and "
                   "step= cut short fine lines instead of great circles; at= starts one "
                   "at an authored world_buildings id, because the fixed site list can "
                   "miss low coastal land. A mapped body also dumps the map's own height "
                   "per sample, which is how a reader tells sea from land a band has "
                   "pinned down to it");

    app.add_flag("--terrain-log", args.terrain_log,
                 "Periodically print the local body's terrain LOD to stdout: "
                 "the alive patch count, the deepest leaf depth, how many "
                 "leaves carry collision, and how far the nearest deepest "
                 "leaf is from the camera (deep_off) -- the instrument for "
                 "the terrain-LOD e2e cases");

    app.add_flag("--terrain-mesh", args.terrain_mesh,
                 "Print the live patch tree of the local body, per depth: how many "
                 "patches, and their REAL edge-chord widths (min/mean/max) against "
                 "the chord the depth law implies there, with the lat/lon of the "
                 "finest and coarsest. The analytic transect rig sizes a depth from "
                 "one nominal cell; this bills how far the real ones are from it, "
                 "which is the error bar on every 'what the mesh renders' figure in "
                 "docs/terrain-quality.md. One pose samples a neighbourhood, not the "
                 "body. Pair it with --terrain-sync so the tree is the sim's, not "
                 "the frame rate's; --terrain-log adds the counts");

    app.add_option("--terrain-stats", args.terrain_stats,
                   "BODY or *: a body's height distribution on the census grid "
                   "(--surfmap-n wide, cos-lat rows), as elev above the mean radius, "
                   "then leave. The quantile row is the sea_level a target water share "
                   "needs -- 95% water reads the 95% column -- and the share row gives "
                   "the fraction of ground under a datum at that height: the census's "
                   "ocean bucket on a wet world, the drown-fraction on a dry one, so "
                   "tuning a datum is one calculation instead of a boot-walk (#1720).");

    app.add_option("--sun-place", args.sun_place,
                   "Print the star's elevation [deg] over LON LAT (the local "
                   "body) on the --orbit-interval cadence: [sun] with the "
                   "subsolar point beside it. A landscape shot whose elevation "
                   "is negative is a night shot -- pixels cannot say that, "
                   "because a shadowed foreground measures as dark as a body "
                   "turned away from its star");

    std::vector<std::string> look_hist_raw;
    app.add_option("--look-hist", look_hist_raw,
                   "Weigh the painted frame at these LOOP FRAME numbers (1 = the "
                   "first; comma or space separated), one [lookhist] row each: mean "
                   "luma of the top and bottom quarter of the frame's ROWS, the "
                   "lower band's standard deviation, and its share of pixels off "
                   "#000000. Frames, not sim seconds, because --sim-steps frame-"
                   "clocks a scripted run and a frozen clock never reaches a later "
                   "instant. Split by row and never by colour -- a dusk dome is red-"
                   "dominant toward the star and dim away from it, so every colour "
                   "test files it as ground. The automated witness for lighting laws "
                   "(#1506), coarse on purpose so driver and MSAA noise cannot "
                   "redden it. Read it beside --sun-place, which says where the star "
                   "actually was. Each sample forces a paint even under --no-paint");

    app.add_flag("--tq-log", args.tq_log,
                 "Print the spurious-torque probe once per tick: the hull "
                 "origin's COM lag (|dcom|), the net force (|F|), the "
                 "|dcom x F| torque the fix cancels, and |w| -- the "
                 "instrument for the com-torque e2e test");

    app.add_flag("--fuel-log", args.fuel_log,
                 "Print each fuel group's fuel mass (per resource, plus each "
                 "member tank) and the ship's fuel links to stdout every 0.5s "
                 "of wall time, paused or not; the instrument for the fuel-link "
                 "drain-rate bug (symmetric radial groups must stay equal)");

    app.add_flag("--drain-log", args.drain_log,
                 "Print each fuel group's drain rate (kg/s) to stdout every "
                 "0.5s of wall time. The rate is measured over the SIM time "
                 "covered since the previous row -- sampled on every physics "
                 "tick, so it means the same at any warp and dt= says what the "
                 "row covers; a ship that has never stepped (a paused load) "
                 "prints no row. The instrument for how fuel is flowing "
                 "(which groups feed the engines and at what rate)");

    app.add_flag("--dv-log", args.dv_log,
                 "Print the ship's running delta-v budget to stdout: the "
                 "impulse the integrator was handed (|F|/m per substep), the "
                 "part of it along the velocity, the Tsiolkovsky budget for "
                 "the propellant the engines actually drained, and the "
                 "delta-v the HUD still claims -- the instrument for 'did "
                 "the burn buy the velocity it cost?'");

    app.add_flag("--mass-log", args.mass_log,
                 "Print EVERY vehicle's mass to stdout every 0.5s of wall "
                 "time, paused or not, not just the active ship's: the "
                 "analytic part sum and the compound Bullet accelerates. A "
                 "decoupler hands its subtree to a new Vehicle, so a split's "
                 "mass can only be added up if the survivor prints its own");

    app.add_flag("--fleet-log", args.fleet_log,
                 "Print EVERY vehicle's pose to stdout on --orbit-interval: its "
                 "frame, whether it is on rails, and its position and velocity "
                 "in the focus body's inertial node -- plus its offset from the "
                 "ACTIVE hull, which is the distance a player watches. --orbit-log "
                 "prints only the hull under control, so when a ship switch "
                 "re-expresses a NEIGHBOUR the hulls visibly move and no log says "
                 "where the metres came from");

    app.add_flag("--map-log", args.map_log,
                 "Print the orbital map's rail cache to stdout on --orbit-interval: "
                 "how many conics it is holding (rails), how many hulls are alive, how "
                 "many keys the live lists allow (hulls + bodies + pads), and how many "
                 "entries this pass dropped for a hull that is gone. A dead hull's entry "
                 "used to sit there for the rest of the session, and a reused address "
                 "could inherit its rail. pruned= running non-zero on EVERY row means "
                 "something live is not in the key list, so the cache is re-solving "
                 "Kepler every frame -- that is the row this flag exists to catch");

    app.add_flag("--power-log", args.power_log,
                 "Print the ship's electrical balance to stdout every 0.5s of "
                 "wall time, paused or not -- generation (W, solar included, and "
                 "solar= beside it), whether a body hides the star, constant draw "
                 "(W), stored charge (Wh) and the wheel gate -- the instrument "
                 "for 'is the ship losing power?' (life support + the active "
                 "wheels drain the battery; an RTG charges it, solar panels only "
                 "in sunlight and only facing it)");

    app.add_flag("--prop-log", args.prop_log,
                 "Print one row per PROPELLER on the flown ship every 0.5s of "
                 "wall time: what the shaft was billed (W), the thrust, air and "
                 "wake it bought and which ceiling bound it, then omega=, "
                 "step=, spin= and swung= -- the rate, the angle ONE painted "
                 "frame turned the mesh, the angle it stands at, and that angle "
                 "read back off the model matrix the draw was handed. The sim "
                 "has no tachometer (an rpm would need a blade pitch the disc "
                 "model does not carry), so omega= is the drawn cue, not a "
                 "reading; and the last four count PAINTED seconds, so at warp "
                 "they lag the t= column, which counts sim seconds");

    app.add_flag("--steering-log", args.steer_log,
                 "Print the ship's attitude bill to stdout every 0.5s of wall "
                 "time, paused or not -- the N m it may spend about roll/pitch/yaw "
                 "(live, and again with the enable switches ignored so a switch's "
                 "price shows), the same pair for its aero surfaces, the gimbals, "
                 "and what the last actuated substep asked against what it spent. "
                 "The instrument for 'why didn't that turn?': a shut switch, a dead "
                 "battery, a line no drum covers and a dialed-down RCS half all "
                 "answer 0 or less, and the flags say which of the four it was "
                 "(rcs_on=, wheels_on=, fins_on=, att_lim=)");

    app.add_flag("--prox-log", args.prox_log,
                 "Print proximity engage/release events, the active-ship "
                 "wake, the warp cap, and a per-ship distance snapshot "
                 "throttled to --orbit-interval -- the snapshot only runs "
                 "while unpaused, since it rides the proximity pass itself. "
                 "The instrument for the proximity e2e tests");

    app.add_option("--prox-fly-on", args.prox_fly_on,
                   "Engage radius (m) while the active ship is flying: a "
                   "non-active ship within it leaves the rails and gets "
                   "physics (default 2000 = 2 km)");
    app.add_option("--prox-fly-off", args.prox_fly_off,
                   "Release radius (m) while the active ship is flying: a "
                   "proximity-activated ship beyond it returns to the rails "
                   "(default 10000 = 10 km)");
    app.add_option("--prox-ground-on", args.prox_ground_on,
                   "Engage radius (m) while the active ship is grounded: a "
                   "non-active ship within it leaves the rails (default "
                   "10 = 10 m; 0 disables auto-waking grounded neighbors)");
    app.add_option("--prox-ground-off", args.prox_ground_off,
                   "Release radius (m) while the active ship is grounded: a "
                   "proximity-activated ship beyond it returns to the rails "
                   "(default 20 = 20 m)");
    app.add_option("--prox-warp", args.prox_warp,
                   "Max time accel while a non-active ship is engaged AND "
                   "bearing down on the active one (default 1)");
    app.add_option("--prox-close-v", args.prox_close_v,
                   "Closing speed (m/s) that makes an engaged neighbour an "
                   "approach, so the one that trips --prox-warp: inside the "
                   "engage radius and closing faster than this. A stage that "
                   "just left pays the parent's velocity, so it reads ~0 and "
                   "never trips it (default 50; 0 = any closing at all; "
                   "negative = any neighbour inside the radius, which is what "
                   "the proximity e2e cases use)");
    app.add_option("--cull-radius", args.cull_radius,
                   "Cut loose (delete) a hull that is beyond this distance (m) "
                   "from the active ship AND that the sim can neither park nor "
                   "anyone fly: airborne, nobody aboard, no seat anywhere in "
                   "it, not docked, not the active ship. Such a hull is "
                   "simulated forever today -- canRail() refuses anything "
                   "airborne -- and #938 measured it walking through the ground "
                   "at 18 km deep. 0 disables (default 25000). Each cut prints "
                   "one [cull] line and the pass toasts once.");

    app.add_flag("--compound-check", args.compound_check,
                 "Periodically print, for every ship, how far the part poses "
                 "derived from its single compound rigid body are from the "
                 "parts' own live poses (max position + angle error, and the "
                 "centre-of-mass drift) -- the gate on the "
                 "ship-as-one-rigid-body migration; a nonzero error is the "
                 "weld wobble the compound removes");

    app.add_flag("--eva-log", args.eva_log,
                 "Periodically print the EVA kerbal's mode (ground/space), "
                 "grounded state, position and velocity to stdout; the "
                 "instrument for the EVA e2e tests");

    app.add_flag("--leg-log", args.leg_log,
                 "Periodically print, for every ship that has them, each "
                 "landing-gear wheel and landing-leg footpad: gap= is how far "
                 "its DRAWN mesh bottom sits above the ground it is standing on "
                 "(the visible float, #1158) and comp= is the suspension "
                 "compression the ride height comes from; k= is the spring rate "
                 "the ground pass is USING, which past the designed ride is "
                 "sized to the hull rather than the catalogue (#1215), and c= "
                 "is the damper rate it uses with it -- the c/k ratio is how "
                 "the damping rule gets read. slide= is how far the mesh is drawn down "
                 "its strut axis and drawgap= the float that leaves under the wheel "
                 "(#1166); sleeve= is the oleo post the renderer actually hung from the "
                 "mount to cover that slide, read off the draw rather than recomputed, so "
                 "-1 means nothing was drawn -- no sleeve art, no slide, or --no-paint "
                 "(#1302)");

    app.add_flag("--ground-log", args.ground_log,
                 "Print one row per ground contact per SUBSTEP -- the force half of "
                 "--leg-log (#1260). arm= is the contact patch offset from the hull COM "
                 "in the hull's own [port, up, nose] columns, so the STARBOARD wheel "
                 "reads a negative first term (vehicle.cpp:6166); n= is the contact "
                 "normal, "
                 "Fn=/Ft= split the force along that normal and the ground plane, "
                 "roll=/pitch=/yaw= are that contact's torque about the hull's nose, "
                 "lateral (port-pointing) and up axes (the same vocabulary [attlog] "
                 "uses for the rate), "
                 "comp= is the suspension compression and slip= the tangential speed of "
                 "the hull at the patch -- a freely rolling wheel reads its ground speed "
                 "there, only Ft= says whether the tire is gripping. gap=/drawgap= are "
                 "[leglog]'s two faces measured along the ray this force came from: gap= is "
                 "UNCLAMPED, unlike comp=, so a strut solid on its bump stop can still say "
                 "how far past the stop it went, and drawgap= -- that face less the slide "
                 "the mesh is actually drawn with -- says whether the drawn wheel is under "
                 "the deck (#1268). Both run along the strut, so on a splayed mount neither "
                 "is a vertical clearance. It says which law is "
                 "at fault: a wheel carrying nothing, a "
                 "tire scrubbing, or a moment the struts cannot see. Per substep, so it "
                 "is loud -- pair it with --sim-steps and grep.");

    app.add_flag("--water-log", args.water_log,
                 "Log the active ship's water law per interval (#1650): depth= is "
                 "the COM below the sea sphere (+ = underwater), vol=/frac= the "
                 "submerged volume and sum of part volume fractions, Fb=/Fd= the "
                 "buoyancy and drag forces, vrel= the COM speed relative to the "
                 "water, wet= any submerged part.");

    app.add_option("--postfx", args.postfx_spec,
                   "Post-processing effect, in the order given; repeatable "
                   "and/or comma-separated (e.g. --postfx cas,grain). "
                   "Available: crt (retro tube look), grain (animated film "
                   "grain), cas (adaptive-contrast sharpening, 'sharpen' "
                   "also accepted), color (gamma/brightness/black level/"
                   "saturation; 'gamma' also accepted, slider per knob in "
                   "Settings). Omit for direct output (default)");

    app.add_flag("--gl-debug", args.gl_debug,
                 "Enable the OpenGL debug output callback (GL_DEBUG_* "
                 "messages print as they occur) and the glGetError drains");

    app.add_flag("--gl-error-checks", args.gl_error_checks,
                 "Drain glGetError at every check_gl_error() site (printing "
                 "GL_<ENUM> - file:line) without the debug callback. Off by "
                 "default because the drain can flush the command buffer; the "
                 "e2e runner sets it for any case that FORBIDs GL_");

    std::string msaa;
    app.add_option("--msaa", msaa,
                   "Multisample antialiasing on the scene target: none | 2x | "
                   "4x | 8x (default 4x). Applies live -- Settings can change "
                   "it mid-flight")
        ->check(CLI::IsMember({"none", "2x", "4x", "8x"}));

    app.add_option("--width", args.screen_width,
                   "Window width in pixels (used with --borderless and "
                   "--exclusive; ignored with --fullscreen)")
        ->check(CLI::PositiveNumber);
    app.add_option("--height", args.screen_height,
                   "Window height in pixels (used with --borderless and "
                   "--exclusive; ignored with --fullscreen)")
        ->check(CLI::PositiveNumber);
    bool fullscreen = false;
    auto fs_opt = app.add_flag("--fullscreen", fullscreen,
                               "Start in borderless fullscreen at the "
                               "display's native resolution");
    bool borderless = false;
    auto bl_opt = app.add_flag("--borderless", borderless,
                               "Start as a borderless window (no title bar) "
                               "at --width/--height");
    bool exclusive = false;
    auto ex_opt = app.add_flag("--exclusive", exclusive,
                               "Exclusive fullscreen: change the display "
                               "mode to --width/--height (low latency, the "
                               "only way to go non-native on X11). Note: "
                               "the vendored SDL3's X11 driver never "
                               "restores the previous mode on exit "
                               "(X11_QuitModes is a no-op), so restore it "
                               "yourself with xrandr if it matters");
    fs_opt->excludes(bl_opt);
    fs_opt->excludes(ex_opt);
    bl_opt->excludes(ex_opt);

    app.add_option("--font", args.font_path,
                   "TTF font file for all UI text; the normal and big faces "
                   "are the same font (the big one at twice --font-size; "
                   "default res/fonts/DejaVuSansMono.ttf)");

    app.add_option("--font-size", args.font_size,
                   "UI font size in pixels (the big HUD readout font is "
                   "twice this; default 14)")
        ->check(CLI::PositiveNumber);

    app.add_option("--frame-cap", args.frame_cap,
                   "Max render frames per second (0 = uncapped; default 60). "
                   "Without a cap the loop busy-spins between vsyncs, "
                   "idling a CPU core at 100% even while paused")
        ->check(CLI::NonNegativeNumber);

    app.add_flag("--no-paint", args.no_paint,
                 "Skip the 3D paint pass (#212): no skybox, terrain, ocean, "
                 "ships or postfx composite, so the window keeps whatever the "
                 "last painted frame left, under the UI. Everything else runs "
                 "every frame as before -- the logic tick, the 3D state pass "
                 "(camera re-pose, terrain LOD and its collision bodies, "
                 "g.hud.view) and the imgui pass -- so the simulation, the HUD "
                 "and the --ui-* / --pick-at tools are untouched; only pixels "
                 "go away. A frame that asks for a screenshot paints anyway, so "
                 "F12 stays honest. For runs that read logs instead of the "
                 "window: with --sim-steps the 3D pass is most of a frame whose "
                 "logic is ~3% of it (#666), which is the difference between a "
                 "long deterministic flight case costing seconds and costing a "
                 "minute");

    app.add_option("--idle-fps", args.idle_fps,
                   "Render frames per second while the window is occluded or "
                   "minimized (default 10; 0 = never idle). The compositor "
                   "says nobody can see the surface, so the loop idles instead "
                   "of issuing ~1ms of GL commands on the title screen and "
                   "2-3ms in flight, plus a swap that goes nowhere. It is "
                   "throttled, NOT skipped: the 3D state pass also re-poses "
                   "the camera, runs the terrain LOD that owns the ground's "
                   "collision bodies, and refreshes the g.hud.view snapshot the UI "
                   "reads, so skipping a draw would change the simulation and "
                   "not just the image. The logic tick keeps running at "
                   "--physics-hz off the wall clock, so a minimized window "
                   "still warps at full "
                   "rate. The idle rate is never slower than physics_hz/8 (80% "
                   "of tick.cpp's 10-frame catch-up clamp); a slower request is "
                   "raised to it and startup says so. On X11 SDL reports "
                   "occlusion only for an iconified window, so there this "
                   "fires on minimize")
        ->check(CLI::NonNegativeNumber);

    app.add_option("--force-occluded", args.force_occluded_ms,
                   "Pretend the window is occluded from this many ms after the "
                   "main loop starts (-1 = off). Headless cover for --idle-fps: "
                   "a compositor never occludes an offscreen window, so without "
                   "this the idle path has no automated test")
        ->check(CLI::Range(-1, 1000000000));

    app.add_option("--vsync", args.vsync,
                   "Swap interval: 1 = wait one display refresh per swap "
                   "(default), 0 = immediate. The game used to leave this at "
                   "the driver default, so the render clock was whatever the "
                   "driver felt like -- and the fixed physics tick can only "
                   "phase-lock to a render clock that is a known rate. With "
                   "vsync on, SwapBuffers blocks the retrace, so --frame-cap "
                   "only bites when the panel is FASTER than the cap (a cap "
                   "below a faster panel's retrace grid needs an interval > 1, "
                   "not a sleep); with it off the --frame-cap sleep is the "
                   "pacer, at SDL_Delay's accuracy. N > 1 blocks N retraces per "
                   "swap (interval 2 on a 120 Hz panel = 60 fps); -1 asks for "
                   "adaptive. Startup prints what the driver actually granted")
        ->check(CLI::Range(-1, 4));

    app.add_option("--physics-hz", args.physics_hz,
                   "Fixed logic/physics tick rate in Hz (default 60). The "
                   "tick is what quantizes every drawn pose, so a tick rate "
                   "the render clock cannot land on gives a beat: at 50 Hz "
                   "against a 60 Hz panel one render frame in five runs no "
                   "tick at all and redraws an identical ship pose (the "
                   "camera and its shake still move). 60 locks to "
                   "60/120/180/240 Hz panels because display refreshes are "
                   "multiples of 60, not 50. Raising it costs proportional "
                   "logic time and changes every simulated trajectory; the "
                   "10-frame catch-up clamp scales with it. Off rails it is also "
                   "the only thing that sets the substep: one tick is 1/Hz of sim "
                   "at EVERY warp rung, since warp buys ticks rather than coarser "
                   "ones (#1269). 5..1000")
        ->check(CLI::Range(5.0, 1000.0));

    app.add_option("--max-sub-step", args.max_sub_step,
                   std::string("Cap one tick's Bullet substep at this many "
                               "SIMULATED seconds (default: kMaxSubStep 0.1 s, "
                               "and 0 keeps that). The tick loop never drops "
                               "below 3 substeps, so the cap only bites once a "
                               "tick is coarser than 3x it: on rails, where one "
                               "tick is dt*time_accel, or off rails at a slow "
                               "--physics-hz. Off rails at the default 60 Hz the "
                               "tick is 1/60 s at every warp rung -- warp buys "
                               "ticks, not coarser ones (#1269) -- so 0.0055556 "
                               "asks for what the tick already has and changes "
                               "nothing; --physics-hz owns that lever. This flag "
                               "makes the substep FINER and moves no per-tick "
                               "pass, but several "
                               "laws divide by the substep (the wheels' impulse "
                               "budget, the attitude slew cap), so a finer cap "
                               "changes what they ask for as well as how "
                               "accurately they land. 0, or 0.001..0.1: below "
                               "0.001 the ")
                   + std::to_string(kMaxSubSteps)
                   + "-substep-per-tick clamp eats the request, and a measurement "
                     "that silently answers a different question is worse than "
                     "none")
        ->check(CLI::Range(0.0, 0.1));

    app.add_flag("--perf", args.perf,
                 "Print a per-frame phase timing breakdown (events / logic / "
                 "jobs / refresh (the 3D state pass) / render (the paint pass) "
                 "+ fps + logic ticks + draw calls + the window's worst frame "
                 "and its count of over-budget frames): one [perf] row every "
                 "--perf-interval seconds and a summary at exit (#676). Off by "
                 "default; the timing overhead is negligible when off");

    app.add_flag("--perf-gpu", args.perf_gpu,
                 "With --perf: wait for the GPU at the end of the 3D pass, so the "
                 "paint half reports what the frame cost to DRAW rather than only "
                 "what it cost to submit. Every other phase is a submission time, "
                 "and on a real window the GPU's own work hides in the frame cap's "
                 "sleep. The wait breaks the CPU/GPU overlap, so the frame rate "
                 "drops: this is a ruler for A/B-ing a render change, not a mode "
                 "to fly in. Implies --perf");

    app.add_option("--perf-interval", args.perf_interval,
                   "Seconds of RUN time between [perf] rows (default: 1). A perf "
                   "row is a frame reading, so this window is wall clock in every "
                   "mode, --sim-steps included, and it may be shorter than one "
                   "physics tick -- unlike a log that samples the sim. Never "
                   "longer than 3600s: past that the gate's millisecond count "
                   "wraps instead of getting quieter")
        ->check(CLI::NonNegativeNumber);

    app.add_flag("--pose-jitter", args.pose_jitter,
                 "Print one line per RENDER frame: the sim time (t) and wall "
                 "frame time (fdt), the physics ticks that ran, the tick-window "
                 "position (alpha), the ship's distance from the local body's "
                 "centre (r), how far that offset MOVED since the previous drawn "
                 "frame (gap) and the same for attitude in degrees (dang; -1 = "
                 "unmeasurable, no controller part). Separates logic-tick pose "
                 "quantization (gap swings 0..2x while fdt is steady) from "
                 "frame-pacing jitter (fdt varies). Diagnostic only: nothing "
                 "here feeds physics");

    app.add_option("--fov", args.camFovDeg,
                   "Camera vertical field of view in degrees (default 60; "
                   "adjustable in the Settings window)")
        ->check(CLI::Range(10.0f, 120.0f));

    app.add_option("--terrain-px", args.terrain_px,
                   "Terrain LOD: a patch subdivides while it projects "
                   "wider than this [REAL screen px] (512 = default; "
                   "256 = finer, ~2x the patches; 1024 = coarsest). "
                   "The fine end is expensive: the budget is per patch, so "
                   "the low end asks for tens of thousands of them and the "
                   "single async builder never catches up (the tree stays "
                   "shallow under the camera) -- and since the ground's hull "
                   "lives at one patch level, the body's collider_depth, that "
                   "means no ground under the ship. Adjustable in the Settings "
                   "window")
        ->check(CLI::Range(kTerrainPxMin, kTerrainPxMax));

    app.add_option("--terrain-depth", args.terrain_depth,
                   "Debug: pin every body's terrain leaf depth, overriding the "
                   "radius law clamp(14 + log2(R/600km), 8, 14). A leaf is where "
                   "the MESH stops subdividing; where the collision hull stops is "
                   "a separate level -- see --terrain-collider-depth -- so a deeper "
                   "cap only raises the ceiling that level may sit at. 0 = the law "
                   "(#1568)")
        ->check(CLI::Range(0, 16));

    app.add_option("--terrain-collider-depth", args.terrain_collider_depth,
                   "Debug: which patch depth carries the Bullet collision mesh,"
                   " separate from --terrain-depth (#1576). Left alone, the ground a"
                   " hull stands on stays at the body's law depth even when"
                   " --terrain-depth raises the visual cap, so a deeper mesh can be"
                   " judged without the hull falling through the world; name a level"
                   " to move the ground with the mesh. One level only, so a parent and"
                   " its child never both hold a hull. 0 = the law depth")
        ->check(CLI::Range(0, 16));

    app.add_option("--terrain-texture", args.terrain_texture,
                   "Debug: gain on the ground detail texture -- both its albedo "
                   "modulation and the shading-normal perturbation it drives. "
                   "1 = shipped, 0 = the ground texture is out of the frame. "
                   "Pair it with --terrain-depth to price how much of the ground "
                   "read is texture rather than shape")
        ->check(CLI::Range(0.0, 1.0));

    app.add_option("--terrain-skylight", args.terrain_skylight,
                   "Debug: the skylight gain (#1498). The law sets it from the air "
                   "column as 0.35*(1-exp(-tau)), which lands at 0.094 on Earth, and "
                   "once the star is under the horizon that gain is the ground's ONLY "
                   "light -- so this is the dial that prices a dusk look. -1 = the "
                   "law, 0 = no skylight")
        ->check(CLI::Range(-1.0, 1.0));

    app.add_option("--terrain-dusk", args.terrain_dusk,
                   "Debug: GAIN on the sky dome's after-sunset light that the ground"
                   " keeps as well (#1589). The dome draws a glow down to sunAlt -0.25"
                   " (14 deg below the horizon) while the ground's skylight ramp"
                   " closes at surface-dependent skyParams.y (Earth: 7 deg), so"
                   " between those the ground is exactly #000000 under a still-bright"
                   " sky -- a black plane with a hard line. The fill is"
                   " (1 - twi) * gate * GAIN and that gate peaks at 0.41, so GAIN = 1"
                   " lifts a dusk ground 41% of the way to the noon level and no"
                   " further, and a frame with the star above ~13 deg is bit-for-bit"
                   " what it was. -1 = the shipped 1.0, 0 = the black plane back")
        ->check(CLI::Range(-1.0, 1.0));

    app.add_option("--terrain-micro", args.terrain_micro,
                   "Debug: AMP [NOCT] [PERS] -- author a MAPPED body's near-field "
                   "relief at load instead of in JSON. A heightmap is a coarse "
                   "sample (Earth's 5400x2700 is 7.4 km texels, interpolated), so a "
                   "mapped world carries no shape between that texel floor and the "
                   "float radius quantum (#1279) even where its mesh could draw much "
                   "finer. Sets surface.micro_amplitude [m] over NOCT octaves above "
                   "surface.octaves, falling by PERS each octave; the loader prints "
                   "what it applied")
        ->expected(1, 3);

    app.add_option("--terrain-residual", args.terrain_residual,
                   "Debug: metres for surface.detail_amplitude on every body -- the"
                   " residual the generator walks ABOVE its heightmap texels, i.e. the"
                   " long end of the field. Cheap on the siting rule where"
                   " --terrain-micro is not: after the best-fit grade a deck of length"
                   " L keeps only ~(L/lambda)^3 of a bump, so wavelengths of tens of km"
                   " barely move a 2 km runway (-1 = as authored)")
        ->check(CLI::Range(-1.0, 4000.0));

    app.add_option("--terrain-rough", args.terrain_rough,
                   "Debug: REF [FLOOR] [CAP] -- scale a mapped body's near-field"
                   " band by the MAP's own local roughness instead of one constant"
                   " (#1580). REF [m] is the local peak-to-peak of the heightmap"
                   " (a +/-2 texel window) at which the band reaches full size;"
                   " FLOOR and CAP are the band's shares where the map is flatter"
                   " and rougher than that, so 0.2 and 1.0 mean 'never below a"
                   " fifth, never above the authored metres'. Earth's land runs 0"
                   " to 2700 m of roughness at this scale, which is why one"
                   " constant reads as dunes on a plain and nothing on a massif.")
        ->expected(1, 3);

    app.add_option("--terrain-sea-shelf", args.terrain_sea_shelf,
                   "Debug: depth [m] at which the sea's colour ramp bottoms out"
                   " (#1584). The sea level clamp throws the bathymetry away, so"
                   " two thirds of Earth is ONE constant colour; this reads the"
                   " map's floor back and tints only the colour. ONE-SIDED: the"
                   " datum keeps sea_color and it darkens to 55% of it at DEPTH_M,"
                   " so the planet darkens rather than gaining spread at constant"
                   " mean (a ramp centred on its middle put +43% mean luma on a"
                   " whole shoal, where the rms read nothing). The surface height"
                   " is untouched, so physics, spawning and orbits cannot see it."
                   " Earth authors 7000 m; 0 = no tint at all, -1 = each body's"
                   " authored depth (as shipped).")
        ->check(CLI::Range(-1.0, 50000.0));

    app.add_option("--terrain-pal-lat", args.terrain_pal_lat,
                   "Debug: WEIGHT [0..1] of a body's authored surface.palette_lat"
                   " ramp, keyed on |sin(latitude)| and blended over the height"
                   " colour, plus an optional ALT [m ASL] above which the height ramp"
                   " rules again and an optional POLAR_ALT, that line at |lat| 90"
                   " (#1599, #1633). Earth's land sits 58% inside one"
                   " height-palette span, so height alone paints most of it one"
                   " colour, and the latitude is free on a mapped body. 0 = height"
                   " only (as shipped). A body with no authored ramp refuses to load.")
        ->expected(1, 3);

    app.add_option("--terrain-pal-floor", args.terrain_pal_floor,
                   "Debug: [m ASL] -- what stands UNDER that fade line. The law floors"
                   " it at the body's measured biome cut, the height where the biome"
                   " buckets stop naming a climate for this ground, so the word under"
                   " the cursor and the colour under it cannot disagree: Earth held a"
                   " desert at 2 km under a fade line at 1678 m, and called the same"
                   " ground mountains from 2948 m. `polar` has no such ceiling -- the"
                   " buckets call ground ice at any height -- so at a latitude whose"
                   " ramp reads ice the floor is the top of the terrain instead"
                   " (#1634). 0 = no floor, the pre-#1634 look; -1 = the law's own.")
        ->check(CLI::Range(-1.0, 50000.0));

    app.add_option("--terrain-colour-wash", args.terrain_colour_wash,
                   "Debug: W [0..1] -- the share of every land colour that"
                   " terrainSurfaceColorH washes toward that colour's own grey, where"
                   " the shipped value is 0.5 (#1623). Each colour keeps its own"
                   " brightness and loses its chroma, so no mean the rig prints shows"
                   " the cost: Earth's ground map (`--surfmap-body Earth --surfmap-map"
                   " ground --surfmap-n 1024`) goes [0.1185 0.2348 0.3605] at 0.5 to"
                   " [0.1170 0.2467 0.3501] at 0 -- while the colour histogram bills it"
                   " plainly: Earth's land carries 54 colours there and 68 at 0. Colour"
                   " only: height, physics and the biome law cannot see it. -1 ="
                   " the shipped 0.5.")
        ->check(CLI::Range(-1.0, 1.0));

    app.add_option("--terrain-water", args.terrain_water,
                   "Debug: GLINT [WAVE] -- override every sea body's authored"
                   " surface.sea_glint / surface.sea_waves (#1585). GLINT is the"
                   " sun's specular lobe, WAVE the normal field it needs to break"
                   " up: with WAVE at 0 a geometrically flat sea mirrors the whole"
                   " sun as one blaze. Both live in the body's JSON, for either"
                   " renderer; an absent WAVE keeps the authored one, a 0 turns"
                   " that half off.")
        ->expected(1, 2)
        ->check(CLI::Range(0.0, 10.0));   // same cap as the JSON key (#1585)

    app.add_option("--terrain-relief-site", args.terrain_relief_site,
                   "Debug: radius [m] around every authored world_buildings entry"
                   " inside which a mapped body's near-field band vanishes (#1579)."
                   " Unlike the datum ceiling (#1602) this is a place rule, not a"
                   " height rule: it keeps the generator off the ~20 places that"
                   " must stay gradeable and leaves the rest of the world free to"
                   " carry shape. 2 km strips need a radius past their half-length"
                   " (-1 = as authored, which is off)")
        ->check(CLI::Range(-1.0, 100000.0));

    app.add_option("--terrain-site-floor", args.terrain_site_floor,
                   "Debug: metres above the datum that an authored site's ground"
                   " holds inside its core (#1602). On a 7.4 km map a coastal cell"
                   " can read AT the datum where a real airfield stands -- Earth's"
                   " heathrow, schiphol, jfk and changi all do -- and once the"
                   " near-field bands stop crossing the datum the runway is under"
                   " water. 0 = the map decides alone, -1 = each body's authored"
                   " surface.relief_site_floor (as shipped).")
        ->check(CLI::Range(-1.0, 5000.0));

    app.add_flag("--terrain-sync", args.terrain_sync,
                 "Build terrain LOD patches inline rather than on the job "
                 "worker, so the tree is a function of the camera history "
                 "alone. Collision meshes only exist at the collider level (the "
                 "body's law depth, which raising --terrain-depth does not move; "
                 "--terrain-collider-depth names another), so the off mode means "
                 "the ground under a hull changes on a "
                 "tick chosen by frame rate: two identical --sim-steps runs "
                 "diverge there (#1262) and [terrain] patch/collision counts "
                 "cannot be pinned (#475). Inline lands each patch in the "
                 "frame that asked for it, which fixes both -- at the price "
                 "of stalling the early frames while the camera's column "
                 "drills to max depth");

    app.add_flag("--jobs-sync", args.jobs_sync,
                 "Run EVERY background job inline rather than on the job worker -- "
                 "the surface-map bake, the porkchop grid, terrain patches, clouds, "
                 "scene meshes. A --sim-steps run spends 8 s of sim in ~2 s of wall "
                 "clock, so a worker job lands in a wall instant the case does not "
                 "have and its rows never print at all; inline lands each one in the "
                 "frame that asked (#1483, #1538). Same shape as --terrain-sync and "
                 "the same price: the asking frame stalls while the body runs.");
    app.add_option("--cloud-mesh", args.cloud_mesh,
                   "Cloud deck sphere resolution (lat = lon = N rings; "
                   "default 128). The cloud detail lives in the baked "
                   "coverage map, so this only changes the deck's rim "
                   "smoothness and its vertex cost -- try 32..256")
        ->check(CLI::Range(8, 512));

    app.add_flag("--no-clouds", args.no_clouds,
                 "Skip the cloud deck spheres (debug: see the terrain and "
                 "its depth without the opaque cloud layer)");
    app.add_flag("--no-atmosphere", args.no_atmosphere,
                 "Skip the atmosphere rim/haze shells (debug: see the "
                 "terrain and its depth without the transparent limb glow)");
    app.add_flag("--no-ocean", args.no_ocean,
                 "Skip the ocean surface shells (debug: see the sea floor "
                 "terrain without the water layer; only \"ocean\": \"mesh\" "
                 "bodies have a shell)");
    app.add_flag("--no-rings", args.no_rings,
                 "Skip the planetary ring annuli (debug: see the planet and "
                 "its depth without the rings)");
    app.add_flag("--no-skirt", args.no_skirt,
                 "Skip the terrain skirt pass: the second walk of the patch "
                 "tree that fills the LOD cracks between neighbouring patches "
                 "of different depth (debug: A/B what that second walk costs, "
                 "and see the gaps it hides)");
    app.add_flag("--no-sea-veto", args.no_sea_veto,
                 "Let the ocean shell paint wherever its own depth says so, "
                 "skipping the pass where the terrain marks the pixels its "
                 "full-detail height holds above the datum (debug: A/B what "
                 "that mark costs, and see the coarse cells the mark hides)");
    app.add_flag("--no-haze", args.no_haze,
                 "Skip the distance haze on terrain and ocean (debug: A/B "
                 "the aerial perspective; the sky dome and limb rim stay)");
    app.add_flag("--no-ground-hold", args.no_ground_hold,
                 "Let a hull whose terrain column has not built its collider "
                 "yet keep falling through the authored surface instead of having "
                 "eased onto it (debug: A/B what the hold buys; "
                 "[groundhold] rows stop printing)");

    app.add_option("--sky-dim", args.sky_dim,
                   "Star-field exposure prototype: the gain the sky fades to "
                   "while the sun is in view and the camera is in sunlight "
                   "(0..1; 1 = no fade, 0 = the stars vanish)")
        ->check(CLI::Range(0.0f, 1.0f));
    app.add_option("--sky-dim-cone", args.sky_dim_cone,
                   "Half-angle [deg] of the \"sun in view\" cone behind "
                   "--sky-dim; the fade runs out by 2.5x that angle")
        ->check(CLI::Range(1.0f, 179.0f));
    app.add_flag("--sky-dim-log", args.sky_dim_log,
                 "Print the star-field fade's inputs once a second "
                 "(sun angle off the view axis, in-view and lit factors, gain)");
    app.add_flag("--pad-shadow-log", args.pad_shadow_log,
                 "Print each drawn pad's lit verdict, the star's elevation over that "
                 "pad's own horizon, and whether the frame marched or reused the "
                 "cached verdict (needs the paint pass; --no-paint prints nothing)");

    app.add_option("--free-cam-pos", args.free_cam_pos,
                   "Start in the free camera at this world position: X Y Z "
                   "(ship-frame coordinates)")
        ->expected(3);

    app.add_option("--free-cam-fwd", args.free_cam_fwd,
                   "Initial free camera forward direction: X Y Z "
                   "(normalised)")
        ->expected(3);

    app.add_option("--free-cam-up", args.free_cam_up,
                   "Initial free camera up direction: X Y Z (default: 0 1 0)")
        ->expected(3);

    app.add_option("--free-cam-llh", args.free_cam_llh,
                   "Put the free camera over a MAP POINT instead of a world "
                   "coordinate: LON LAT CLEAR [deg, deg, metres above the ground "
                   "the terrain math says is there, not above the mesh]. Same "
                   "lon/lat as the atlas and a world_buildings entry. Resolved "
                   "on the first painted frame, so pair it with --time-accel 0 "
                   "or a short --sim-steps run: the body spins under a camera "
                   "that has been told where it stands")
        ->expected(3);

    app.add_option("--free-cam-look", args.free_cam_look,
                   "Point the free camera by compass instead of a vector: "
                   "AZ EL [deg] -- azimuth clockwise from north (0 = north, "
                   "90 = east), elevation above the local horizon (0 = along "
                   "it, negative = looking down). Needs --free-cam-llh, which "
                   "supplies the local basis")
        ->expected(2);

    // app.parse(), NOT the CLI11_PARSE macro: the macro does `return (app).exit(e)`,
    // an int implicitly converted to bool here (0=false), inverting help vs.
    // error. Our catch sets *exit_code and returns false for main() to act on.
    try {
        app.parse(argc, argv);
    } catch(const CLI::ParseError &e) {
        *exit_code = app.exit(e);
        return false;
    }

    /* Unspecified keeps the 4x default in GameArgs. */
    if(msaa == "none") { args.msaa_samples = 0; }
    else if(msaa == "2x") { args.msaa_samples = 2; }
    else if(msaa == "4x") { args.msaa_samples = 4; }
    else if(msaa == "8x") { args.msaa_samples = 8; }

    /* CLI11's range validators are `val < min || val > max` -- both false for
       NaN, and its float lexer parses "nan". A NaN dt never satisfies the tick
       loop's `accumulator >= dt` (silent freeze) and a NaN --timeout never
       expires (hang), so every numeric knob gets a finiteness check here. */
    {
        const std::pair<const char *, double> numeric[] = {
            {"--physics-hz", args.physics_hz},
            {"--max-sub-step", args.max_sub_step},
            {"--start-time", args.start_time},
            {"--timeout", args.timeout_seconds},
            {"--exhaust-scale", args.exhaust_scale},
            {"--hull-lift-scale", args.hull_lift_scale},
            {"--cam-shake", args.cam_shake},
            {"--drag-cd", args.drag_cd},
            {"--orbit-interval", args.orbit_interval},
            {"--record-interval", args.record_interval},
            {"--perf-interval", args.perf_interval},
            {"--prox-fly-on", args.prox_fly_on},
            {"--prox-fly-off", args.prox_fly_off},
            {"--prox-ground-on", args.prox_ground_on},
            {"--prox-ground-off", args.prox_ground_off},
            {"--prox-close-v", args.prox_close_v},
            {"--cull-radius", args.cull_radius},
            {"--prox-warp", args.prox_warp},
            {"--sky-dim", args.sky_dim},
            {"--sky-dim-cone", args.sky_dim_cone},
            {"--font-size", args.font_size},
            {"--fov", args.camFovDeg},
        };
        for(const auto &[name, value] : numeric) {
            if(!std::isfinite(value)) {
                printf("error: %s must be a finite number (got %g)\n", name, value);
                *exit_code = 1;
                return false;
            }
        }
        /* A substep cap that the per-tick clamp would eat is a measurement that
           answers a different question: below 1 ms the kMaxSubSteps clamp binds at
           every legal tick (step <= 2 s at 5..1000 Hz below rails warp), so the run
           integrates at step/2000 no matter what was asked. Refuse the range. */
        if(args.max_sub_step > 0.0 && args.max_sub_step < 1e-3) {
            printf("error: --max-sub-step %g s needs more than the %d substeps a "
                   "tick may run; ask for >= 0.001 s, or 0 for the shipped cap\n",
                   args.max_sub_step, kMaxSubSteps);
            *exit_code = 1;
            return false;
        }
        const std::pair<const char *, const std::vector<double> &> vectors[] = {
            {"--free-cam-pos", args.free_cam_pos},
            {"--free-cam-fwd", args.free_cam_fwd},
            {"--free-cam-up", args.free_cam_up},
        };
        for(const auto &[name, values] : vectors) {
            for(double v : values) {
                if(!std::isfinite(v)) {
                    printf("error: %s must be finite numbers (got %g)\n", name, v);
                    *exit_code = 1;
                    return false;
                }
            }
        }

        /* An --orbit-interval below one tick cannot be honoured: it truncates
           to 0ms in the log gate, so every throttled log fires on every tick.
           A log cannot sample faster than the thing it samples, so the tick
           period IS the floor -- refuse rather than round. (--physics-hz is
           already range-checked 5..1000, so the floor is 0.001..0.2 s.) */
        const double tick_s = 1.0 / args.physics_hz;
        if(args.orbit_interval < tick_s) {
            printf("error: --orbit-interval %g s is shorter than one physics "
                   "tick (1/%g Hz = %g s); no log can sample faster than the "
                   "sim steps\n", args.orbit_interval, args.physics_hz, tick_s);
            *exit_code = 1;
            return false;
        }
        /* The recorder's cadence answers to the same law (#662): the same gate
           feeds the flight recorder's history buffer the Recorder window reads,
           so a bad interval silently widens or empties that window -- the law
           applies with or without --record (#972). */
        if(args.record_interval < tick_s) {
            printf("error: --record-interval %g s is shorter than one physics "
                   "tick (1/%g Hz = %g s); a recorder cannot sample faster than "
                   "the sim steps\n", args.record_interval, args.physics_hz, tick_s);
            *exit_code = 1;
            return false;
        }
        /* The top end has a law too (#673): gates count in Uint32 MILLISECONDS,
           so a wait past ~49.7 days wraps to an arbitrary rate -- a request for
           silence becomes spam. Refuse at the ceiling gateIntervalMs() saturates
           at, so the player reads the law rather than the wrap. */
        if(args.orbit_interval > kIntervalCeilingS) {
            printf("error: --orbit-interval %g s is longer than the %g s a log gate "
                   "can wait; past that the millisecond count wraps instead of "
                   "getting quieter\n", args.orbit_interval, kIntervalCeilingS);
            *exit_code = 1;
            return false;
        }
        if(args.record_interval > kIntervalCeilingS) {
            printf("error: --record-interval %g s is longer than the %g s a log gate "
                   "can wait; past that the millisecond count wraps instead of "
                   "getting quieter\n", args.record_interval, kIntervalCeilingS);
            *exit_code = 1;
            return false;
        }
        /* A [perf] window is the same kind of wait (#676), so it answers to the
           same ceiling -- but none of the tick-floor law above, because it
           samples frames, not ticks. The ceiling belongs to the rows: without
           --perf the value parses. */
        if(args.perf && args.perf_interval > kIntervalCeilingS) {
            printf("error: --perf-interval %g s is longer than the %g s a periodic "
                   "row can wait; past that the millisecond count wraps instead of "
                   "getting quieter\n", args.perf_interval, kIntervalCeilingS);
            *exit_code = 1;
            return false;
        }
        /* The GPU ruler has nothing to report without the rows it feeds, so
           asking for it asks for them too -- a knob that silently does nothing
           is how you end up A/B-ing two identical runs. */
        if(args.perf_gpu) { args.perf = true; }
    }

    /* The surface map's size (#831): one knob sets two quadratic costs, so an
       absurd value is a bake that looks like a hang. Refuse at the gate like the
       interval knobs (#673); the table and resolution law live in cli.h's
       kSurfmapN*; surfmap.cpp's max(16, n) stays the live map's invariant. */
    if(args.surfmap_n > kSurfmapNCeiling) {
        printf("error: --surfmap-n %d is past the %d columns this map resolves; a bake "
               "costs w*h (sweep_ms= measures 7.5 s at %d and 29.6 s at %d), and finer "
               "than 0.088 deg per column resamples the same sphere\n",
               args.surfmap_n, kSurfmapNCeiling, kSurfmapNCeiling, 2 * kSurfmapNCeiling);
        *exit_code = 1;
        return false;
    }
    if(args.surfmap_n < kSurfmapNFloor) {
        printf("error: --surfmap-n %d is under the map's floor of %d columns; "
               "2:1 equirectangular, so the smallest grid the sweep paints is "
               "%dx%d\n", args.surfmap_n, kSurfmapNFloor,
               kSurfmapNFloor, kSurfmapNFloor / 2);
        *exit_code = 1;
        return false;
    }

    /* #1506: a numeric target makes CLI11 read "120,200" as one number with a
       thousands separator -- frame 120200, i.e. a run that prints nothing -- so the
       list arrives as strings and is split here. */
    std::vector<long long> frames;
    for(const std::string &chunk : look_hist_raw) {
        size_t pos = 0;
        while(true) {
            const size_t comma = chunk.find(',', pos);
            const std::string v = chunk.substr(
                pos, comma == std::string::npos ? std::string::npos : comma - pos);
            char *end = nullptr;
            errno = 0;
            const long long f = strtoll(v.c_str(), &end, 10);
            // Every empty part -- "", ",", "120,", "120,,200" -- lands here.
            const bool bad = v.empty() || end == v.c_str() || *end != '\0'
                          || errno == ERANGE || f < 1;
            if(bad) {
                printf("error: --look-hist wants loop frame numbers counting from 1 "
                       "(--look-hist 120,200); got '%s'\n", v.c_str());
                *exit_code = 1;
                return false;
            }
            frames.push_back(f);
            if(comma == std::string::npos) { break; }
            pos = comma + 1;
        }
    }
    args.look_hist = frames;   // only a whole list is ever committed

    if(!sim_press.empty()) {
        if(sim_press.size() % 3 != 0) {
            printf("error: --sim-press expects START_MS,DURATION_MS,KEY "
                   "triples; got %zu value(s)\n", sim_press.size());
            *exit_code = 1;
            return false;
        }
        for(size_t i = 0; i < sim_press.size(); i += 3) {
            char *end = nullptr;
            const unsigned long t = strtoul(sim_press[i].c_str(), &end, 10);
            if(end == sim_press[i].c_str() || *end != '\0') {
                printf("error: --sim-press start time '%s' is not an "
                       "integer ms\n", sim_press[i].c_str());
                *exit_code = 1;
                return false;
            }
            const unsigned long d =
                strtoul(sim_press[i + 1].c_str(), &end, 10);
            if(end == sim_press[i + 1].c_str() || *end != '\0') {
                printf("error: --sim-press duration '%s' is not an "
                       "integer ms\n", sim_press[i + 1].c_str());
                *exit_code = 1;
                return false;
            }
            const SDL_Keycode k = sim_parse_key(sim_press[i + 2]);
            if(k == 0) {
                printf("error: --sim-press key '%s' is not a known SDL "
                       "keycode or name\n", sim_press[i + 2].c_str());
                *exit_code = 1;
                return false;
            }
            SimKeyPress p;
            p.down_ms = (Uint32)t;
            p.up_ms = (Uint32)t + (Uint32)d;
            p.key = k;
            p.sc = SDL_SCANCODE_UNKNOWN; // resolved in main once the video is up
            p.down_sent = false;
            p.up_sent = false;
            args.sim_presses.push_back(p);
        }
    }

    /* X,Y are signed (the cursor can move up/left from where it was), so they
       parse as strtol, unlike the unsigned times above. */
    if(!sim_mouse.empty()) {
        if(sim_mouse.size() % 5 != 0) {
            printf("error: --sim-mouse expects TIME_MS,DURATION_MS,X,Y,BTN "
                   "quintuples; got %zu value(s)\n", sim_mouse.size());
            *exit_code = 1;
            return false;
        }
        for(size_t i = 0; i < sim_mouse.size(); i += 5) {
            char *end = nullptr;
            unsigned long v;
            v = strtoul(sim_mouse[i].c_str(), &end, 10);
            if(end == sim_mouse[i].c_str() || *end != '\0') {
                printf("error: --sim-mouse time '%s' is not an "
                       "integer ms\n", sim_mouse[i].c_str());
                *exit_code = 1;
                return false;
            }
            const unsigned long t = v;
            v = strtoul(sim_mouse[i + 1].c_str(), &end, 10);
            if(end == sim_mouse[i + 1].c_str() || *end != '\0') {
                printf("error: --sim-mouse duration '%s' is not an "
                       "integer ms\n", sim_mouse[i + 1].c_str());
                *exit_code = 1;
                return false;
            }
            const unsigned long d = v;
            /* X,Y may be "CUR": wherever the simulated cursor already stands.
               That is what lets a case aim with --ui-focus (a part id) and then
               click there, instead of hardcoding a pixel that only means
               something in one camera framing. */
            auto parse_xy = [&](const char *what, const std::string &s,
                                int &out) -> bool {
                if(s == "CUR" || s == "cur" || s == "Cur") {
                    out = kSimCurPos;
                    return true;
                }
                char *e = nullptr;
                const long r = strtol(s.c_str(), &e, 10);
                if(e == s.c_str() || *e != '\0') {
                    printf("error: --sim-mouse %s '%s' is not an integer pixel "
                           "or CUR\n", what, s.c_str());
                    return false;
                }
                out = (int)r;
                return true;
            };
            int x = 0, y = 0;
            if(!parse_xy("X", sim_mouse[i + 2], x)) {
                *exit_code = 1;
                return false;
            }
            if(!parse_xy("Y", sim_mouse[i + 3], y)) {
                *exit_code = 1;
                return false;
            }
            const int b = sim_parse_button(sim_mouse[i + 4]);
            if(b < 0) {
                printf("error: --sim-mouse button '%s' is not a known SDL "
                       "button code or name (0=none, 1=LEFT, 2=MIDDLE, "
                       "3=RIGHT)\n", sim_mouse[i + 4].c_str());
                *exit_code = 1;
                return false;
            }
            SimMouseAction a;
            a.time_ms = (Uint32)t;
            a.up_ms = (Uint32)t + (Uint32)d;
            a.x = x;
            a.y = y;
            a.button = (Uint8)b;
            a.started = false;
            a.released = false;
            args.sim_mouse_actions.push_back(a);
        }
    }

    if(!hold_jobs.empty()) {
        if(hold_jobs.size() != 2) {
            printf("error: --hold-jobs expects FROM_MS,TO_MS; got %zu value(s)\n",
                   hold_jobs.size());
            *exit_code = 1;
            return false;
        }
        if(hold_jobs[0] < 0 || hold_jobs[1] <= hold_jobs[0]) {
            printf("error: --hold-jobs needs 0 <= FROM_MS < TO_MS, got %d,%d\n",
                   hold_jobs[0], hold_jobs[1]);
            *exit_code = 1;
            return false;
        }
        args.hold_jobs_from_ms = hold_jobs[0];
        args.hold_jobs_to_ms = hold_jobs[1];
    }

    if(!ui_focus.empty()) {
        if(ui_focus.size() % 2 != 0) {
            printf("error: --ui-focus expects MS,PART_ID pairs; got %zu "
                   "value(s)\n", ui_focus.size());
            *exit_code = 1;
            return false;
        }
        for(size_t i = 0; i < ui_focus.size(); i += 2) {
            char *end = nullptr;
            const unsigned long t = strtoul(ui_focus[i].c_str(), &end, 10);
            if(end == ui_focus[i].c_str() || *end != '\0') {
                printf("error: --ui-focus time '%s' is not an integer ms\n",
                       ui_focus[i].c_str());
                *exit_code = 1;
                return false;
            }
            if(ui_focus[i + 1].empty()) {
                printf("error: --ui-focus needs a part id\n");
                *exit_code = 1;
                return false;
            }
            UiFocus f;
            f.at_ms = (Uint32)t;
            f.part = ui_focus[i + 1];
            f.done = false;
            args.ui_focuses.push_back(f);
        }
    }

    if(!sim_mode.empty()) {
        if(sim_mode.size() % 4 != 0) {
            printf("error: --sim-mode expects TIME_MS,MODE,WIDTH,HEIGHT "
                   "quadruples; got %zu value(s)\n", sim_mode.size());
            *exit_code = 1;
            return false;
        }
        auto parse_mode = [](const std::string &s, WindowMode &out) -> bool {
            const std::string t = lowerCase(s);
            if(t == "windowed" || t == "window") { out = WindowMode::Windowed; return true; }
            if(t == "borderless") { out = WindowMode::Borderless; return true; }
            if(t == "fullscreen") { out = WindowMode::Fullscreen; return true; }
            if(t == "exclusive") { out = WindowMode::Exclusive; return true; }
            return false;
        };
        for(size_t i = 0; i < sim_mode.size(); i += 4) {
            char *end = nullptr;
            const unsigned long t =
                strtoul(sim_mode[i].c_str(), &end, 10);
            if(end == sim_mode[i].c_str() || *end != '\0') {
                printf("error: --sim-mode time '%s' is not an "
                       "integer ms\n", sim_mode[i].c_str());
                *exit_code = 1;
                return false;
            }
            WindowMode mode;
            if(!parse_mode(sim_mode[i + 1], mode)) {
                printf("error: --sim-mode mode '%s' is not one of "
                       "windowed, borderless, fullscreen, exclusive\n",
                       sim_mode[i + 1].c_str());
                *exit_code = 1;
                return false;
            }
            const unsigned long w =
                strtoul(sim_mode[i + 2].c_str(), &end, 10);
            if(end == sim_mode[i + 2].c_str() || *end != '\0') {
                printf("error: --sim-mode width '%s' is not an "
                       "integer pixel\n", sim_mode[i + 2].c_str());
                *exit_code = 1;
                return false;
            }
            const unsigned long h =
                strtoul(sim_mode[i + 3].c_str(), &end, 10);
            if(end == sim_mode[i + 3].c_str() || *end != '\0') {
                printf("error: --sim-mode height '%s' is not an "
                       "integer pixel\n", sim_mode[i + 3].c_str());
                *exit_code = 1;
                return false;
            }
            SimModeChange m;
            m.at_ms = (Uint32)t;
            m.mode = mode;
            m.width = (w == 0) ? args.screen_width : (int)w;
            m.height = (h == 0) ? args.screen_height : (int)h;
            m.done = false;
            args.sim_mode_changes.push_back(m);
        }
    }

    /* Split each AT_MS,WINDOW/LABEL value at the FIRST comma -- the path itself
       may contain commas. */
    for(const std::string &spec : ui_click) {
        Uint32 at_ms = 0;
        std::string path;
        if(!parse_ui_time(spec, "--ui-click", at_ms, path)) {
            *exit_code = 1;
            return false;
        }
        if(path.empty()) {
            printf("error: --ui-click '%s' has an empty WINDOW/LABEL path\n",
                   spec.c_str());
            *exit_code = 1;
            return false;
        }
        UiClick c;
        c.at_ms = at_ms;
        c.path = path;
        c.down_sent = false;
        c.up_sent = false;
        c.done = false;
        args.ui_clicks.push_back(c);
    }

    /* --ui-scroll splits at the LAST comma: TARGET may carry one of its own,
       while NOTCHES is always the single integer at the end. */
    for(const std::string &spec : ui_scroll) {
        Uint32 at_ms = 0;
        std::string rest;
        if(!parse_ui_time(spec, "--ui-scroll", at_ms, rest)) {
            *exit_code = 1;
            return false;
        }
        const size_t comma = rest.rfind(',');
        if(comma == std::string::npos) {
            printf("error: --ui-scroll expects AT_MS,TARGET,NOTCHES (e.g. "
                   "2000,\"##Combo_00\",-1); got '%s'\n", spec.c_str());
            *exit_code = 1;
            return false;
        }
        const std::string target = rest.substr(0, comma);
        const std::string ns = rest.substr(comma + 1);
        char *end = nullptr;
        const long n = strtol(ns.c_str(), &end, 10);
        if(target.empty() || ns.empty() || end != ns.c_str() + ns.size()
           || n == 0 || n < -100 || n > 100) {
            printf("error: --ui-scroll '%s' needs a non-empty TARGET and "
                   "NOTCHES in -100..100, nonzero\n", spec.c_str());
            *exit_code = 1;
            return false;
        }
        UiScroll s;
        s.at_ms = at_ms;
        s.target = target;
        s.notches = (int)n;
        s.positioned = false;
        s.done = false;
        args.ui_scrolls.push_back(s);
    }

    /* --ui-type is a --ui-click that keeps going, so it lands in the same
       queue. The path ends at the SECOND comma, which means a path containing a
       comma cannot be named here; TEXT may contain anything. */
    for(const std::string &spec : ui_type) {
        Uint32 at_ms = 0;
        std::string rest;
        if(!parse_ui_time(spec, "--ui-type", at_ms, rest)) {
            *exit_code = 1;
            return false;
        }
        const size_t comma = rest.find(',');
        if(comma == std::string::npos) {
            printf("error: --ui-type expects AT_MS,WINDOW/LABEL,TEXT (e.g. "
                   "2000,\"##newgame_name\",mygame); got '%s'\n", spec.c_str());
            *exit_code = 1;
            return false;
        }
        const std::string path = rest.substr(0, comma);
        const std::string text = rest.substr(comma + 1);
        if(path.empty()) {
            printf("error: --ui-type '%s' has an empty WINDOW/LABEL path\n",
                   spec.c_str());
            *exit_code = 1;
            return false;
        }
        if(text.empty()) {
            printf("error: --ui-type '%s' has empty TEXT\n", spec.c_str());
            *exit_code = 1;
            return false;
        }
        UiClick c;
        c.at_ms = at_ms;
        c.path = path;
        c.down_sent = false;
        c.up_sent = false;
        c.done = false;
        c.type_after = text;
        args.ui_clicks.push_back(c);
    }

    /* The harness serves the queue in order, one op per frame, and skips entries
       whose widget is not drawn yet, so a later op could fire before an earlier
       one settles: order by when they are ASKED for. --ui-click and --ui-type
       share one vector; the sort is stable, so equal times keep the author's. */
    std::stable_sort(args.ui_clicks.begin(), args.ui_clicks.end(),
                     [](const UiClick &a, const UiClick &b) {
                         return a.at_ms < b.at_ms;
                     });
    std::stable_sort(args.ui_scrolls.begin(), args.ui_scrolls.end(),
                     [](const UiScroll &a, const UiScroll &b) {
                         return a.at_ms < b.at_ms;
                     });
    /* --ui-list times likewise: the hook walks the list in order, so two times
       that fall in the same frame gap dump in the order asked for. */
    std::stable_sort(args.ui_list_ms.begin(), args.ui_list_ms.end());

    // Any of the --free-cam-* options opts in to starting in free-cam mode.
    args.use_free_cam = !args.free_cam_pos.empty() || !args.free_cam_fwd.empty()
                            || !args.free_cam_up.empty() || !args.free_cam_llh.empty()
                            || !args.free_cam_look.empty();
    /* A compass heading is meaningless without the point it is a heading FROM,
       and silently keeping the orbit camera's direction would be a shot of
       wherever the ship happened to face. */
    if(!args.free_cam_look.empty() && args.free_cam_llh.empty()) {
        printf("error: --free-cam-look needs --free-cam-llh LON LAT CLEAR for the "
               "local north/east/up basis\n");
        *exit_code = 1;
        return false;
    }
    if(!args.free_cam_llh.empty()
       && (args.free_cam_llh[1] < -90.0 || args.free_cam_llh[1] > 90.0)) {
        printf("error: --free-cam-llh latitude must be in [-90, 90]; got %+.5f\n",
               args.free_cam_llh[1]);
        *exit_code = 1;
        return false;
    }
    if(!args.sun_place.empty() && args.sun_place.size() != 2) {
        printf("error: --sun-place wants LON LAT, two numbers; got %zu\n",
               args.sun_place.size());
        *exit_code = 1;
        return false;
    }
    if(!args.sun_place.empty()
       && (args.sun_place[1] < -90.0 || args.sun_place[1] > 90.0)) {
        printf("error: --sun-place latitude must be in [-90, 90]; got %+.5f\n",
               args.sun_place[1]);
        *exit_code = 1;
        return false;
    }
    // Refuse the dial here rather than mid-load, where the message is a system
    // error naming whichever body happened to parse first.
    if(!args.terrain_micro.empty()) {
        const double amp = args.terrain_micro[0];
        const double noct = args.terrain_micro.size() > 1 ? args.terrain_micro[1] : 6.0;
        const double pers = args.terrain_micro.size() > 2 ? args.terrain_micro[2] : 0.6;
        if(amp < 0.0 || amp > 2000.0 || noct < 1 || noct > 8 || pers <= 0.0
           || pers > 1.0) {
            printf("error: --terrain-micro wants AMP [0..2000] [NOCT 1..8] "
                   "[PERS 0..1]; got AMP=%.0f NOCT=%.0f PERS=%.2f\n", amp, noct, pers);
            *exit_code = 1;
            return false;
        }
    }

    args.window_mode =
        exclusive  ? WindowMode::Exclusive
        : fullscreen ? WindowMode::Fullscreen
        : borderless ? WindowMode::Borderless
                     : WindowMode::Windowed;

    /* Which settings the CLI set explicitly (CLI11 ->count()): the settings.json
       load honors this mask -- the command line beats the saved file, field by
       field. */
    args.cli_given.window_mode =
        (fs_opt->count() + bl_opt->count() + ex_opt->count()) > 0;
    args.cli_given.width = app.get_option("--width")->count() > 0;
    args.cli_given.height = app.get_option("--height")->count() > 0;
    args.cli_given.msaa = !msaa.empty();
    args.cli_given.postfx = !args.postfx_spec.empty();
    args.cli_given.fov = app.get_option("--fov")->count() > 0;
    args.cli_given.terrain_px = app.get_option("--terrain-px")->count() > 0;
    args.cli_given.exhaust_scale =
        app.get_option("--exhaust-scale")->count() > 0;
    args.cli_given.hull_lift_scale =
        app.get_option("--hull-lift-scale")->count() > 0;
    args.cli_given.impact_damage =
        app.get_option("--impact-damage")->count() > 0;
    args.cli_given.impact_destroy =
        app.get_option("--impact-destroy")->count() > 0;
    args.cli_given.start_time =
        app.get_option("--start-time")->count() > 0;
    args.cli_given.cam_shake =
        app.get_option("--cam-shake")->count() > 0;
    args.cli_given.time_accel =
        app.get_option("--time-accel")->count() > 0;
    args.cli_given.sky_dim =
        app.get_option("--sky-dim")->count() > 0;
    args.cli_given.sky_dim_cone =
        app.get_option("--sky-dim-cone")->count() > 0;
    args.cli_given.frame_cap =
        app.get_option("--frame-cap")->count() > 0;
    args.cli_given.sas_policy = app.get_option("--sas-policy")->count() > 0;
    args.cli_given.idle_fps =
        app.get_option("--idle-fps")->count() > 0;

    return true;
}

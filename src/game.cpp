// game.cpp -- the control transitions of the running game (declared in game.h).
#include "game.h"

#include <algorithm>
#include <cassert>
#include <cctype>
#include <cstdarg>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <numbers>
#include <random>
#include <string>

#include "angmath.h"  // acosUnit: the residual kink across a mated seam
#include "eva.h"      // Kerbal
#include "inventory.h" // inventoryRemove / inventoryAdd
#include "part.h"     // load_suit_def / make_suit (the crew pool's suits)
#include "physics.h"  // AddPhysicsBody, RemoveBody, setPosRot
#include "pick.h"     // pickShipPart (pickAt)
#include "save.h"     // load_game (Game::loadFrom)
#include "settings.h" // SettingsData
#include "datadir.h"  // settings.json's location
#include "shipdef.h"  // PartDef (crew_capacity)
#include "buildings.h" // place_world_buildings
#include "hsi.h"       // situation: which pad a hull is standing on (#1276)
#include "shader.h"   // get_shader
#include "skybox.h"   // Skybox::load
#include "terragen.h" // biomeAt / biomeName
#include "equirect.h" // equirectLonLat (where a measurement was taken, #665)
#include "uiwins.h"   // setWinOpen (W_FlightSummary)
#include "calendar.h" // fmt_cal_duration

/* Register a headless test hook (see HookPhase). Boot-time only: fireHooks
   walks the table by index, so an act() that added a hook would either fire
   early or never -- refuse it instead. */
void Game::addHook(HookPhase phase, int ms,
                   std::function<bool(Game &)> gate,
                   std::function<void(Game &)> act) {
    assert((int)phase >= 0 && (int)phase < kHookPhaseCount);
    assert(!hooks_polled && "addHook is boot-time only");
    hooks[(size_t)phase].push_back({ms, false, std::move(gate), std::move(act)});
    hooks_pending[(size_t)phase]++;
}

/* Headless test hooks: each fires at most once, at/after its ms from loop
   start, gate permitting. Registration order within a phase IS the firing
   order (see GameHook). Index walk, not range-for: act() must not add hooks
   (addHook asserts), and the index form stays defined if one ever does. */
void Game::fireHooks(HookPhase phase) {
    if(hooks_pending[(size_t)phase] == 0) { return; }
    hooks_polled = true;
    // The same clock the scripted keys/scrolls/dumps use, so under --sim-steps a
    // --map-dump lands on the tick the case means rather than on a wall instant
    // (which differs once the run is no longer 1x real time).
    const long long ms = (long long)schedClockMs();
    std::vector<GameHook> &vec = hooks[(size_t)phase];
    for(size_t i = 0; i < vec.size(); i++) {
        GameHook &h = vec[i];
        if(h.fired || ms < h.ms) { continue; }
        if(h.gate && !h.gate(*this)) { continue; }
        h.fired = true;
        hooks_pending[(size_t)phase]--;
        h.act(*this);
    }
}

glm::dvec3 Game::focusWorldPos(int i) const {
    // Render frame: ship's frame, or home's when there is no ship (orbit view).
    Frame *rf = ship ? ship->frame : home->frame;
    if (focusTargets[i].body == nullptr) {
        // A stale "ship" entry with no ship focuses the origin, not null.
        return ship ? ship->get_center_of_mass() : glm::dvec3(0.0);
    }
    return focusTargets[i].body->frame->GetPositionRelTo(rf);
}

/* What the player had open before TAB hid the chrome (#381): -1 = not
   remembered, 0/1 = closed/open. A TAB cycle is a screenshot toggle, so it has
   to put back what was there -- forcing default_open closed every window the
   player opened by hand (Autopilot, Ship List, Target, Surface Map, Settings,
   Controls) and left the Windows panel ticking boxes that disagreed with the
   screen. File-static rather than a Game member because W_Count lives in
   uiwins.h, which game.h deliberately does not include. Only toggle_windows and
   ensure_ui_visible read it, and both are here. */
static int8_t g_tabOpen[W_Count];

static void clearTabSnapshot() {
    for(int i = 0; i < W_Count; i++) { g_tabOpen[i] = -1; }
}

void Game::apply_ui_visible() {
    const WinSet &set = curScene(*this).wins;
    for(size_t i = 0; i < set.n; i++) {
        const Win w = set.ids[i];
        const WinDef &wd = kWins[w];
        if(wd.role != WinRole::Persistent) { continue; }
        if(!ui_visible) { ui::SetOpen(wd.name, false); continue; }
        ui::SetOpen(wd.name, g_tabOpen[(size_t)w] >= 0
                               ? g_tabOpen[(size_t)w] != 0
                               : wd.opts.default_open);
    }
}

/* TAB: hide the chrome for a clean screenshot. Only the LIVE scene's
   Persistent windows; Root is untouched so TAB cannot blank the title. */
void Game::toggle_windows() {
    if(ui_visible) {
        // Hiding: remember this scene's live open states first.
        clearTabSnapshot();
        const WinSet &set = curScene(*this).wins;
        for(size_t i = 0; i < set.n; i++) {
            const Win w = set.ids[i];
            if(kWins[w].role != WinRole::Persistent) { continue; }
            g_tabOpen[(size_t)w] = winOpen(w) ? 1 : 0;
        }
    }
    ui_visible = !ui_visible;
    apply_ui_visible();
}

void Game::ensure_ui_visible() {
    if(ui_visible) { return; }
    ui_visible = true;
    printf("[ui] TAB-hide dropped at scene entry\n");
    fflush(stdout);
    // A TAB-hide that ends at a scene entry comes back to the table's defaults,
    // not to the windows the player had in the scene they left (#308).
    clearTabSnapshot();
    apply_ui_visible();
}

/* Fresh ImGuiStyle every time: ScaleAllSizes() is lossy, so it must scale the
   unscaled defaults. WindowBg is forced solid or the alpha slider tops out
   translucent. */
void Game::apply_ui_style() {
    ImGuiStyle style;
    if(ui_style == 1) { ImGui::StyleColorsLight(&style); }
    else if(ui_style == 2) { ImGui::StyleColorsClassic(&style); }
    style.Colors[ImGuiCol_WindowBg].w = 1.0f;
    style.Colors[ImGuiCol_PopupBg].w = 1.0f;
    style.ScaleAllSizes(ui_scale);
    style.FontScaleDpi = ui_scale;
    /* The window table's initial_size values are pixels authored at reference DPI, so
       they scale here too -- otherwise a sheet's frame stops growing while its rows
       keep growing, and its last rows (Start, Save, Back) fall outside the frame and
       stop being drawn at all. See ui.h Manager::seed_scale. */
    ui::Manager::Get().seed_scale = ui_scale;
    style.WindowRounding = window_rounding;
    style.Alpha = ui_alpha;
    ImGui::GetStyle() = style;
}

/* Settings persistence (JSON mapping in settings.cpp). A field the file omits
   keeps its value; the CLI mask (args.cli_given) beats the file. */
static SettingsData collect_settings(Game &g) {
    SettingsData s;
    s.window_mode = (int)g.args.window_mode;
    s.screen_width = g.args.screen_width;
    s.screen_height = g.args.screen_height;
    s.msaa_samples = g.args.msaa_samples;
    s.physics_debug_drawing = g.physics_debug_drawing;
    s.world_drawing = g.world_drawing;
    s.draw_starfield = g.draw_starfield;
    s.draw_ref_circles = g.draw_ref_circles;
    s.draw_orbit_plane = g.draw_orbit_plane;
    s.sky_dim = g.sky_dim;
    s.sky_dim_cone = g.sky_dim_cone;
    for(const std::string &fx : PostFX::Available()) {
        if(g.postfx->IsEnabled(fx)) { s.postfx_enabled.push_back(fx); }
        std::vector<FXParam> params = PostFX::Params(fx);
        if(params.empty()) { continue; }
        for(const FXParam &p : params) {
            s.postfx_params[fx][p.name] = g.postfx->GetParam(fx, p.name);
        }
    }
    s.ui_style = g.ui_style;
    s.window_rounding = g.window_rounding;
    s.ui_alpha = g.ui_alpha;
    s.ui_scale = g.ui_scale;
    s.sfx_volume = g.sfx_volume;
    s.music_volume = g.music_volume;
    s.camFovDeg = g.args.camFovDeg;
    s.terrain_px = g.args.terrain_px;
    s.cam_shake = g.args.cam_shake;
    s.sas_policy = (int)g.sas_policy;
    s.flip_pitch = g.flip_pitch;
    s.flip_yaw = g.flip_yaw;
    s.flip_roll = g.flip_roll;
    s.keybinds = g.binds;
    return s;
}

static void apply_settings_args(const SettingsData &s, GameArgs &args) {
    if(!args.cli_given.window_mode) {
        args.window_mode = static_cast<WindowMode>(s.window_mode);
    }
    if(!args.cli_given.width)  { args.screen_width  = s.screen_width; }
    if(!args.cli_given.height) { args.screen_height = s.screen_height; }
    if(!args.cli_given.msaa)   { args.msaa_samples  = s.msaa_samples; }
    if(!args.cli_given.fov)           { args.camFovDeg     = s.camFovDeg; }
    if(!args.cli_given.terrain_px)    { args.terrain_px    = s.terrain_px; }
    if(!args.cli_given.cam_shake)    { args.cam_shake     = s.cam_shake; }
    // Star-field fade lives on the Game but main.cpp seeds it from args.
    if(!args.cli_given.sky_dim)       { args.sky_dim       = s.sky_dim; }
    if(!args.cli_given.sky_dim_cone)  { args.sky_dim_cone  = s.sky_dim_cone; }
}

static void apply_settings_game(Game &g, const SettingsData &s) {
    if(!g.args.cli_given.postfx) {
        // The effect set is one CLI unit (--postfx): apply the file's list.
        for(const std::string &fx : PostFX::Available()) {
            const bool on =
                std::find(s.postfx_enabled.begin(), s.postfx_enabled.end(),
                          fx) != s.postfx_enabled.end();
            g.postfx->SetEnabled(fx, on);
        }
        // SetEnabled creates the effects, so params land; unknown names skip.
        for(const auto &fx : s.postfx_params) {
            for(const auto &p : fx.second) {
                g.postfx->SetParam(fx.first, p.first, p.second);
            }
        }
    }
    g.physics_debug_drawing = s.physics_debug_drawing;
    g.world_drawing = s.world_drawing;
    g.draw_starfield = s.draw_starfield;
    g.draw_ref_circles = s.draw_ref_circles;
    g.draw_orbit_plane = s.draw_orbit_plane;
    g.ui_style = s.ui_style;
    g.window_rounding = s.window_rounding;
    g.ui_alpha = s.ui_alpha;
    g.ui_scale = s.ui_scale;
    g.sfx_volume = s.sfx_volume;
    g.music_volume = s.music_volume;
    // Push to the Audio module (no-op while it is disabled).
    g.audio.setSfxVolume(s.sfx_volume);
    g.audio.setMusicVolume(s.music_volume);
    /* --sas-policy beats settings.json, and the guard lives HERE rather than in
       main.cpp because that is where every other cli_given field is honoured: a
       second load_settings() (a "reload settings" button is the obvious next
       feature) must not silently drop the command line's choice. */
    if(g.args.cli_given.sas_policy) {
        g.sas_policy = sasPolicyFromName(g.args.sas_policy);
    }
    else {
        g.sas_policy = (s.sas_policy == SasKeepsAsk) ? SasKeepsAsk : SasStickOwnsAxis;
    }
    g.flip_pitch = s.flip_pitch;
    g.flip_yaw = s.flip_yaw;
    g.flip_roll = s.flip_roll;
    g.binds = s.keybinds;
}

/* Startup phase 1 (main, before the Renderer): the file's args fields must
   reach window creation. */
void load_settings_args(GameArgs &args) {
    SettingsData s;
    if(!settings_load_file(s)) { return; }
    apply_settings_args(s, args);
}

// Settings window "Save": live state to settings.json in the data dir.
bool Game::save_settings() {
    nlohmann::json j;
    settings_write(collect_settings(*this), j);
    datadir::make_dir(datadir::dir());   // a --data-dir whose parents are missing
    /* Atomic, like every save file (#304). This used to be its own truncating
       ofstream, so a crash or a full disk here left settings.json half-written --
       and settings_read ignores a file it cannot parse, so the player woke up to
       DEFAULT keybinds and display settings with no save involved. The callers
       already say "Could not write settings.json" when this returns false. */
    try {
        datadir::writeJson(datadir::settings_file(), j);
    } catch(const std::exception &) {
        return false;
    }
    return true;
}

/* Startup phase 2 (main, once the Game exists): the Game + PostFX fields. */
void Game::load_settings() {
    SettingsData s = collect_settings(*this);
    /* The apply runs even when there is no file to read. settings_load_file only
       touches s once the whole document has parsed, so a missing or unparseable
       settings.json leaves s exactly as collected -- and applying a snapshot taken
       from this same Game is a no-op for every field except the ones a cli_given
       gate re-asserts, which is the point: --sas-policy is honoured in
       apply_settings_game, and a fresh run has no settings.json to reach it. An
       early return here made the flag do nothing at all, which the 421 e2e pair
       caught the moment the gate moved out of main.cpp. */
    settings_load_file(s);
    apply_settings_game(*this, s);
}

/* One-shot on-screen message. The queue is bounded: expired entries drop
   lazily, overflow falls off the front. */
void Game::toast(const char *fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    // Mirror to stdout: the on-screen toast is transient, the log is not.
    printf("[toast] %s\n", buf);
    fflush(stdout);

    const double now = SDL_GetTicks() * 0.001;
    while(!toasts.empty() && now - toasts.front().born >= kToastLife) {
        toasts.erase(toasts.begin());
    }
    toasts.push_back(ToastMsg{buf, now});
    if(toasts.size() > (size_t)kToastVisible * 2) {
        toasts.erase(toasts.begin());
    }
}

// toast() without the on-screen part: console line only, a log/e2e anchor.
void Game::toastLog(const char *fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    printf("[toast] %s\n", buf);
    fflush(stdout);
}

// "A | B | C" for the [ask] line, so a test can assert the choices.
static std::string joinLabels(const std::vector<std::string> &labels) {
    std::string out;
    for(size_t i = 0; i < labels.size(); i++) {
        if(i) { out += " | "; }
        out += labels[i];
    }
    return out;
}

/* The card is drawn by the UI pass (drawQuestion); this holds the pending one.
   Mirrored to stdout so tests can see it too. */
void Game::ask(std::string text, std::vector<std::string> labels,
               std::function<void(int choice)> onAnswer) {
    /* A card with no buttons can never be answered: drawQuestion draws the text
       and returns, and ESC has no last choice to pick. */
    assert(!labels.empty());
    /* Replacing a live card loses the old one's callback with no trace, so the
       player's next key answers a question they never saw asked. The scrim
       (drawQuestionScrim, #234) means no second WIDGET can ask while a card is
       up, so a replace should be unreachable -- printed rather than asserted
       because the old card is merely lost, not a memory error. */
    if(question != nullptr) {
        printf("[ask] replaced an unanswered card: %s\n",
               questionOneLine(question->text).c_str());
        fflush(stdout);
    }
    question = std::make_unique<Question>();
    question->text = std::move(text);
    question->labels = std::move(labels);
    question->onAnswer = std::move(onAnswer);
    printf("[ask] %s  [%s]\n", questionOneLine(question->text).c_str(),
           joinLabels(question->labels).c_str());
    fflush(stdout);
}

void Game::answerQuestion(int choice) {
    answerPendingQuestion(question, choice);
}

// One window per part: re-picking an already-open part is a no-op.
void Game::openPartWindow(Vehicle *ship, size_t part, int mx, int my) {
    for(auto &sel : part_sels) {
        if(sel.ship == ship && sel.part == part) { return; }
    }
    PartSel sel;
    sel.ship = ship;
    sel.part = part;
    sel.t = time;
    sel.mx = mx;
    sel.my = my;
    part_sels.push_back(sel);
}

void Game::dropPartWindowsFor(Vehicle *ship) {
    part_sels.erase(std::remove_if(part_sels.begin(), part_sels.end(),
                   [ship](const PartSel &p) { return p.ship == ship; }),
                   part_sels.end());
}

void Game::removeVehicle(Vehicle *v) {
    if(std::erase(vehicles, v) == 0) {
        /* retire() only ever gets a vehicle the list holds, and the bulk
           teardowns clear the list wholesale rather than calling this. A miss
           means the list and the world already disagree -- which is the bug,
           not the erase. */
        assert(!"removeVehicle: the vehicle is not in Game::vehicles");
    }
}

/* retire()'s second half: every reference the Game and the transfer planner
   hold to a vehicle that is about to die. A missed one is a use-after-free in a
   later frame -- the planner holds its target list across frames (render.cpp
   rebuilds it, updateShipView reads the previous frame's), so a dangling
   Vehicle* there is read by the map plane and the burn marker long before
   anything notices. List membership is removeVehicle's -- only ui_remove_vehicle
   needs the list intact while it scans for the next ship to hand control to. */
void Game::dropVehicleRefs(Vehicle *v) {
    dropPartWindowsFor(v);
    // Ships that had v targeted for docking now dangle -- drop their intent.
    for(auto *s : vehicles) {
        if(s->dockTargetShip == v) { s->dockTargetShip = nullptr; s->dockTargetPort = nullptr; }
    }
    /* The list holds v's name pointer in its own row, and that row's `ship` IS
       v, so the row cannot outlive it: anything that scans the list before the
       next rebuild would read freed memory. Erase the rows FIRST, then drop the
       selection if it no longer resolves -- with the selection an identity and
       its row looked up on demand, "the row is gone" is exactly what "v was the
       target" means, and no index has to be remembered alongside (#392). */
    eraseShipTargetRows(xferPlanner.xferTargets, v);
    /* v may also have been the hull a plan was solved FROM. The solve's subject
       stamp is an identity only, so leaving it behind lets a Vehicle allocated
       later land on v's block and read back as "same hull, still fresh" -- the
       same reason ascent_ship and map.fit_ship are nulled below. */
    if(xferPlanner.xfer.subject == v) {
        xferPlanner.dropSolve();
    }
    /* The empty check gates the toast: an empty identity resolves to null too,
       and with no target there is nothing lost to report (xfer.valid is only
       ever set where a row resolved, so there is no solve to invalidate). */
    if(!xferPlanner.xfer_sel.empty() && xferPlanner.target() == nullptr) {
        /* Say it: the combo flipping to "none", the map arc vanishing and the
           swept grid going stale all happen with no player action, and docking
           makes it sharp -- the docked vessel dies, so a transfer planned at it
           dies with it. displayName() is still alive here; the hull is only
           freed at the sweep. */
        toast("Transfer target %s is gone", v->displayName().c_str());
        xferPlanner.xfer_sel = TargetRef();
        xferPlanner.dropSolve();
    }
    if(kerbal == v) { kerbal = nullptr; }
    if(lastShip == v) { lastShip = nullptr; }
    /* The active pointer needs the same treatment: a caller that is about to
       hand control to another vessel reads its own saved `wasActive` flag, not
       this, so nulling it here is what keeps select_vehicle from releasing control
       back to a corpse. */
    if(ship == v) { ship = nullptr; }
    /* An armed ascent law flies exactly one hull. With that hull gone the mission
       is over, and leaving the law armed would let a Vehicle allocated later at
       the same address inherit a flight it was never asked for. */
    if(ascent_ship == v) { ascent = std::nullopt; ascent_ship = nullptr; }
    /* The map's fit latch holds v too. It is only ever compared, never read,
       but a Vehicle allocated later can land on v's block and read back as
       "same ship", which silently skips the refit a focus change owes us. */
    if(map.fit_ship == v) { map.fit_ship = nullptr; }
    /* The ship-view snapshot stamps itself with the hull it describes, and that
       stamp is the ONLY test syncShipView makes -- so a stale one skips the re-take
       and the map fits a dead hull's conic. Same aliasing hazard as map.fit_ship
       above, one line to close (#810). */
    if(hud.view.ship == v) { hud.view.ship = nullptr; }
    /* The camera's ground latch and the pose-jitter latch stamp themselves the
       same way, from whichever hull was active when render last ran (render.cpp:530,
       1137). They are only ever compared, never read, so retiring v never
       dereferences them -- but a Vehicle allocated later on v's block reads back as
       "still the same ship", and the camera keeps a dead hull's ground frame and the
       jitter its last pose. game.cpp:1426/1508 clear both at reset; retire() now
       runs from the sim loop (cullFarDebris, #939) as well as from the UI, so the
       per-hull clear belongs here. */
    if(cam_ground_ship == v) { cam_ground_ship = nullptr; }
    if(pose_jitter_prev_ship == v) { pose_jitter_prev_ship = nullptr; }
}

/* The one door from the Guidance window's fields to a flying mission: a Go click
   and --ascent both come through here, so the CLI and the window cannot drift
   into two different arming paths (#612). */
void Game::armAscent(Vehicle *v) {
    assert(v != nullptr);
    /* One mission at a time, and one hull per law: both would write the same aim
       setpoint and the same throttle lever, and the loser would own a hull it is
       no longer driving. The Guidance window enforces this at Go; this is the
       same rule stated for the next caller, and the descent law (#612) is the
       one that will forget it. */
    assert(!(ascent && ascent->active()));
    /* The air is read HERE, once, off the hull this mission starts on (#961): it is a
       fact about the body and the launch point, not a per-tick reading, and the law
       cannot be built without answering it. #962 makes it the air ABOVE this hull, so a
       cloud deck or an orbital dock is not credited with the sky under it. */
    ascent = AscentLaw(ascent_ask.target(), airAboveHull(*v));
    ascent_ship = v;
}

void Game::cancelAscent() {
    /* Let go of the hull first, while it is still here to be told. Clearing the
       law alone is not a Cancel: tick.cpp's gate then stops calling flyAscent,
       so the release pass that hands SAS back and closes the throttle lever
       never runs, and the ship keeps steering with no law behind it. */
    if(ascent && ascent_ship != nullptr) { releaseAscent(*ascent_ship); }
    ascent = std::nullopt;
    ascent_ship = nullptr;
    /* The clock goes back with the hull. A Cancel means "hand-flown from here",
       and a player who was at 10x while the law flew did not ask for 10x while
       they fly it themselves. Never UPWARD: time_accel 0 is the pause, and a
       Cancel must not unpause the game it was clicked in. */
    if(time_accel > 1) { time_accel = 1; }
}

/* The one way a live Vehicle dies (#297).

   This used to be three calls at five sites -- erase, drop refs, delete -- in an
   order each site had to remember. A missed dropVehicleRefs is a use-after-free
   a frame later, and deleting in the middle of an imgui handler frees memory
   that a row of the SAME frame still points at. So the free moves to one sweep
   point and everything else happens here, in one order, once.

   The hull leaves the Bullet world NOW rather than at the sweep: a retired ship
   that stayed registered would still collide on the next substep with the ship
   that just absorbed it or staged it away. ~Vehicle's hullInWorld() guard then
   makes the deferred delete skip the unregister. Nothing else about a retired
   vehicle is reachable -- it is out of Game::vehicles, and every pointer the
   Game and the planner kept across frames was just cleared. */
void Game::retire(Vehicle *v) {
    removeVehicle(v);
    dropVehicleRefs(v);
    // A railed ship is already out of the world; RemoveBody on an unregistered
    // body is UB.
    if(v->hullInWorld()) { RemoveBody(v->hull); }
    /* One line per death, at the moment it stops being a world object rather
       than at the sweep a frame later: this is the point a bug would get wrong,
       and the count is what makes "did every ship actually die?" assertable
       (recover-esc-multi and the dock cases read it). Flushed because a death
       near a crash is exactly the line worth having. */
    printf("[vehicle] retired: '%s' (%zu vehicle(s) left in the world)\n",
           v->displayName().c_str(), vehicles.size());
    fflush(stdout);
    retired.push_back(v);
}

void Game::sweepRetired() {
    for(Vehicle *v : retired) { delete v; }
    retired.clear();
}

void Game::clearFlightSummary() {
    flightSummary = FlightSummary{};
    setWinOpen(W_FlightSummary, false);
}

/* The named crew pool (Game::roster) becomes standing people: one suit Part per
   profile, parked on the home system's crew pad (crew.h). The pad holds the
   pool, so a system switch empties it and a new game refills it. The suit def
   is loaded ONCE for the whole mint: it is the same file for every profile, and
   parsing it per person costs a file read per roster entry at boot and again on
   every New Game (#291). If that one def will not load there are no suits to
   mint at all, so say so and stop rather than skipping each profile in turn. */
void Game::mintCrewPool() {
    StaticBuilding *pad = homeCrewPad(sys);
    if(pad == nullptr) {
        printf("[crew] no VAB_LAUNCH_PAD: nowhere to stand the crew pool\n");
        return;
    }
    ShipDef suitDef;
    try {
        suitDef = load_suit_def(kKerbalShipDef, parts);
    } catch(const std::exception &e) {
        printf("Crew: %s\n", e.what());
        return;
    }
    for(const KerbalProfile &p : roster.profiles) {
        Part *suit = make_suit(suitDef, partsshader);
        suit->kerbal = std::make_unique<KerbalProfile>(p);
        pad->crew.push_back(suit);
    }
    printf("[crew] %zu kerbal(s) standing at '%s'\n",
           pad->crew.size(), pad->id.c_str());
}

/* Situation experiment (identity + provenance) for a science run: localPart's
   COM on poseVehicle (null = the vehicle's own COM) in the body's rotating
   frame. Stars and banded gas giants have no biome. `runnerName` is who ran it
   and `shipName` what they were in ("" = free EVA): a seat occupant has no
   Kerbal object, so provenance travels as names, not pointers.
   A family the table says MEASURES something records what its instrument read
   at that instant (#665): the numbers come from Vehicle::airReadingAt at the
   same part, so the part window's gauge and the finding cannot disagree. */
bool Game::situationExperiment(TerrainBody *body, Vehicle *poseVehicle,
                               Part *localPart, const std::string &type,
                               const std::string &runnerName,
                               const std::string &shipName, Experiment &out) {
    if(body == nullptr) {
        toast("No experiment: nothing to observe here");
        return false;
    }
    /* A seat occupant has no body of its own: read the live capsule it sits in.
       Vehicle::airReadingAt reads poseVehicle's OWN near body, so the body this
       finding is keyed to and the body the gauge is bolted to must be one body. */
    assert(body == poseVehicle->m_parent);
    Vehicle::AirReading read;
    if(!poseVehicle->airReadingAt(localPart, read)) {
        toast("No experiment: bad position");
        return false;
    }
    const glm::vec3 dir = glm::vec3(read.posRot / read.r);
    // ASL: above sea level -- same datum as the aero altitude and atmo top.
    const double altAsl = read.altAsl;
    // Biome + situation: the two halves of the finding's key.
    const PoseSituation ps = poseSituation(body, dir, altAsl, poseVehicle->isGrounded());
    // A surface body's biome needs measured terrain (max_height).
    if(body->hasClassifiableSurface() && !body->ready) {
        toast("No experiment: terrain not ready");
        return false;
    }
    out = Experiment{};
    out.type = type;
    out.body = body->name;
    out.situation = ps.situation;
    out.biome = (ps.biome != Biome::None) ? biomeName(ps.biome) : "";
    // Availability (ExperimentDef.valid_in): refuse with where it DOES work.
    const ExperimentDef *def = defFor(type);
    if(!experimentValidIn(type, out.situation)) {
        std::string where;
        if(def != nullptr) {
            for(SciSituation s : def->valid_in) {
                if(!where.empty()) { where += ", "; }
                where += situationName(s);
            }
        }
        if(where.empty()) { where = "no situation (never)"; }   // broken def
        toast("%s only works in: %s", type.c_str(), where.c_str());
        return false;
    }
    // Provenance (the identity key above is what dedups).
    out.ran_at = time;                                    // when the runner ran it
    out.kerbal = runnerName;
    out.ship = shipName;                                  // "" = free EVA
    /* The reading (#665). Only a family the table says MEASURES something carries
       a number: a kerbal's "observation" happens in the air, but nobody in it read
       a gauge, so it stays numberless rather than inventing one. The place goes
       with the number -- a reading nobody could return to is an anecdote -- and
       lon/lat are equirect.h's azimuth, the same one the surface map plots. */
    if(def != nullptr && !def->measures.empty()) {
        out.meas.has = true;
        out.meas.pressure = read.press;
        out.meas.temperature = read.temp;
        out.meas.alt_asl = read.altAsl;
        equirectLonLat(read.posRot / read.r, out.meas.lon, out.meas.lat);
    }
    return true;
}

/* One person runs an observation and stores it in their suit. The walking and
   seated entries below differ only in where the suit, the pose and the name
   come from -- a seated kerbal has no vehicle, so its capsule is the pose
   (part.h). The toast/printf pair lives here so the two cannot drift. */
void Game::runSuitExperiment(Part *suit, Vehicle *poseVehicle, Part *localPart,
                             const std::string &runner,
                             const std::string &shipName) {
    Experiment e;
    if(!situationExperiment(poseVehicle->m_parent, poseVehicle, localPart,
                            "observation", runner, shipName, e)) {
        return;
    }
    if(!suit->addExperiment(e)) {
        // The cap is per-type, not per-biome: say the type.
        toast("Already holding one %s (the suit holds one of each) -- store it first",
              e.type.c_str());
        printf("[science] t=%.1f '%s' already held '%s'\n", time,
               runner.c_str(), experimentName(e).c_str());
        fflush(stdout);
        return;
    }
    // A key the career already recovered is a repeat (scores less on recovery).
    const bool repeat = holdsExperiment(science.recovered, e);
    toast(repeat ? "Experiment (repeat): %s -- scores less"
                 : "Experiment: %s",
          experimentName(e).c_str());
    printf("[science] t=%.1f '%s' recorded%s '%s'%s\n", time, runner.c_str(),
           repeat ? " REPEAT" : "", experimentName(e).c_str(),
           measured(e).c_str());
    fflush(stdout);
}

void Game::runExperiment(Kerbal *k) {
    if(k == nullptr || k->parts.empty()) {
        toast("No experiment: no staff member");
        return;
    }
    runSuitExperiment(k->parts[0], k, nullptr, k->displayName(), "");
}

/* A SEATED kerbal runs one: the suit Part is the storage, and the live pose is
   the capsule it sits in -- there is no body of its own (part.h). */
void Game::runSeatExperiment(Part *suit) {
    if(suit == nullptr || !suit->isContainedPerson() || suit->container == nullptr) {
        toast("No experiment: no seat occupant");
        return;
    }
    Vehicle *ship = suit->container->owner;
    runSuitExperiment(suit, ship, suit->container, seatName(suit),
                      ship->displayName());
}

/* The pod's runner is whoever sits in the pod's ship: a seat occupant or a
   walking kerbal, so the runner arrives as a name. */
void Game::runPodExperiment(Part *pod, const std::string &runner) {
    if(pod == nullptr || pod->def == nullptr || pod->owner == nullptr) {
        toast("No experiment: no pod on a ship");
        return;
    }
    if(runner.empty()) {
        toast("No experiment: no staff member to run it");
        return;
    }
    Vehicle *ship = pod->owner;
    Experiment e;
    if(!situationExperiment(ship->m_parent, ship, pod,
                            pod->def->experiment_family, runner, ship->displayName(), e)) {
        return;
    }
    if(!pod->addExperiment(e)) {
        // Same per-type cap (the pod holds one of its own family).
        toast("Already holding one %s (the pod holds one) -- take it out first",
              e.type.c_str());
        printf("[science] t=%.1f '%s' already held '%s' (pod)\n", time,
               runner.c_str(), experimentName(e).c_str());
        fflush(stdout);
        return;
    }
    const bool repeat = holdsExperiment(science.recovered, e);
    toast(repeat ? "Experiment (repeat): %s -- scores less"
                 : "Experiment: %s",
          experimentName(e).c_str());
    printf("[science] t=%.1f '%s' recorded%s '%s'%s (pod)\n", time,
           runner.c_str(), repeat ? " REPEAT" : "", experimentName(e).c_str(),
           measured(e).c_str());
    fflush(stdout);
}

void Game::moveExperiment(Part *from, Part *to, size_t which) {
    if(from == nullptr || to == nullptr || from == to) {
        toast("No transfer: invalid parts");
        return;
    }
    if(which >= from->experiments.size()) {
        toast("No data to move");
        return;
    }
    if(!to->canReceive()) {
        toast("Can't store here: %s (not a holder)",
              to->def ? to->def->label().c_str() : "?");
        return;
    }
    // Copy by value: the erase below invalidates references into
    // from->experiments (latent UB when `from` holds a single finding).
    const Experiment e = from->experiments[which];
    if(!to->canHold(e)) {
        toast("Already holding: %s", experimentName(e).c_str());
        return;
    }
    const std::string name = experimentName(e);
    const std::string fromName = from->def ? from->def->label() : "?";
    const std::string toName = to->def ? to->def->label() : "?";
    from->experiments.erase(from->experiments.begin() + (std::ptrdiff_t)which);
    to->experiments.push_back(e);
    toast("Moved: %s  (%s -> %s)", name.c_str(), fromName.c_str(), toName.c_str());
    printf("[science] t=%.1f moved '%s' %s -> %s\n", time,
           name.c_str(), fromName.c_str(), toName.c_str());
    fflush(stdout);
}

// RMB click: pick the part, open its window. The [pick] line is the e2e hook.
void pickAt(Game &g, int px, int py) {
    Vehicle *ship = nullptr;
    size_t part = 0;
    PickBodyHit hit;
    if(pickShipPart(g, px, py, ship, part, hit)) {
        g.openPartWindow(ship, part, px, py);
        printf("[pick] t=%.1f ship=%s part=%zu (%s)\n",
               g.time, ship->displayName().c_str(), part,
               ship->parts[part]->def->name.c_str());
        fflush(stdout);
    } else {
        printf("[pick] t=%.1f miss px=%d py=%d\n", g.time, px, py);
        fflush(stdout);
    }
}

/* Switching the active ship: the left one parks on rails, the taken one
   re-enters physics; rails warp drops to 10. */

// Keeps the "ship" focus entry in sync with the active ship; else the backdrop.
void Game::syncShipFocus() {
    if(ship != nullptr) {
        if(focusTargets.empty() || focusTargets[0].body != nullptr) {
            focusTargets.insert(focusTargets.begin(), { "ship", nullptr });
        }
        focusBody = 0;   // the "ship" focus target
        // camera is null on a --load boot (main.cpp creates it after load_game).
        if(camera != nullptr) {
            /* A different hull is a different subject, so the aim offset that
               framed the old one goes -- in any mode, because in First or Free
               it would otherwise sit there waiting for the next C (#919). */
            camera->setSubject(ship->get_center_of_mass());
            if(camera->mode == CAM_ORBIT) {
                // a kerbal is 0.75 m tall; 50 m would lose it
                camera->distance = ship->isEva() ? 5.0 : 50.0;
            }
        }
    } else {
        if(!focusTargets.empty() && focusTargets[0].body == nullptr) {
            focusTargets.erase(focusTargets.begin());
        }
        // The shipless orbit view (the title backdrop).
        parkTitleCamera();
    }
}

/* The title-screen backdrop body + its camera park. The pick happens BEFORE
   the boot heavy phase, so that body is the synchronous one. Purely the menu
   backdrop -- gameplay anchors to `home`. */
TerrainBody *Game::pickTitleBody() {
    // --title-body pins the pick deterministically (test hook); else random.
    if(!args.title_body.empty()) {
        if(TerrainBody *b = sys.find(args.title_body)) {
            return (titleBody = b);
        }
        printf("[title] backdrop pin '%s' not found; picking randomly\n",
               args.title_body.c_str());
        fflush(stdout);
    }
    std::vector<TerrainBody *> cand;
    for(TerrainBody *b : sys.bodies) {
        if(b != sys.root) { cand.push_back(b); }
    }
    if(cand.empty()) {   // degenerate: no non-star body -- fall back to any
        if(sys.bodies.empty()) { return nullptr; }
        cand.push_back(sys.bodies[0]);
    }
    static std::mt19937 rng(std::random_device{}());
    std::uniform_int_distribution<size_t> pick(0, cand.size() - 1);
    return (titleBody = cand[pick(rng)]);
}

void Game::parkTitleCamera() {
    if(focusTargets.empty()) { return; }
    // A system that never picked a backdrop gets one now.
    if(titleBody == nullptr) { pickTitleBody(); }
    int idx = -1;
    for(int i = 0; i < (int)focusTargets.size(); i++) {
        if(focusTargets[i].body == titleBody) { idx = i; break; }
    }
    if(idx < 0) {
        // focusTargets and sys.bodies disagree: pick fresh, don't park nowhere.
        pickTitleBody();
        for(int i = 0; i < (int)focusTargets.size(); i++) {
            if(focusTargets[i].body == titleBody) { idx = i; break; }
        }
        if(idx < 0) { return; }   // no body at all: nothing to park on
    }
    focusBody = idx;
    TerrainBody *b = focusTargets[idx].body;
    if(camera != nullptr) {
        // The title backdrop is always an orbit view: overrides a free cam.
        camera->mode = CAM_ORBIT;
        // A backdrop is a new subject, so no framing carries over to it (#919).
        camera->setSubject(focusWorldPos(idx));
        /* Nor does any turntable angle: stand over the equator on the epoch
           meridian. The drift render.cpp adds is a function of sim time, so a
           pinned --title-body gives the same framing to the same run -- which is
           what lets an e2e case assert the backdrop is level (#1301). */
        camera->orbitYaw = 0.0;
        camera->orbitPitch = 0.0;
        // 2 radii frames any body size -- don't "scale" it further.
        camera->distance = 2.0 * (double)b->radius;
        camera->ComputeView();
    }
    printf("[title] backdrop: %s%s, %.0f m out\n", b->name.c_str(),
           (b->name == args.title_body) ? " (pinned)" : "",
           2.0 * (double)b->radius);
    fflush(stdout);
}

// Basename compare: robust to "./" or absolute prefixes on either side.
static std::string baseName(const std::string &p) {
    const size_t i = p.find_last_of('/');
    return (i == std::string::npos) ? p : p.substr(i + 1);
}

/* The system file a save records (dir/save.json's "system"), or "" when the
   file is absent or predates the field. `format_ok` (optional)
   says whether its format is readable. Must not throw, and is needed before
   switchSystem: a switch tears the game down and the load may still refuse. */
static std::string saveSystemFile(const std::string &dir, bool *format_ok = nullptr) {
    if(format_ok != nullptr) { *format_ok = true; }
    std::ifstream f(dir + "/save.json");
    if(!f) { return ""; }
    nlohmann::json j;
    // Permissive parse, as in load_game (comments allowed).
    try { j = nlohmann::json::parse(f, nullptr, true); }
    catch(const std::exception &) { return ""; }
    // Peek the keys directly: saveMetaFromJson REFUSES a foreign format.
    if(j.contains("format")) {
        if(format_ok != nullptr) {
            *format_ok = j["format"].is_number_integer()
                         && j["format"].get<int>() == kSaveFormat;
        }
    }
    if(j.contains("system") && j["system"].is_string()) {
        return j["system"].get<std::string>();
    }
    return "";
}

void Game::newGame() {
    /* Invariants, not user-facing checks: startNewGame is the only caller and
       refused a running game before it got here, and a system switch on the way
       collapsed the stack to the Title (installSystem). The predicate for "a
       game is in charge" is the scene floor, not the fleet -- a recovered or
       shipless save is a game with no vehicles (scene.h:gameRunning). */
    assert(!gameRunning(*this) && "a new game starts from the title");
    /* A game with no identity cannot be saved: quicksave() writes into whatever
       gameId names, and after a quit-to-title that is the PREVIOUS game's
       directory (#299). The caller mints first -- startNewGame claims the name
       before calling this, and it is the only caller -- so minting here would be
       dead code that quietly hides a caller who forgot. The claim is a name,
       not a directory (#1102): a refused new game leaves nothing on disk at
       all, and a saved one gets its dir from the save path. */
    assert(!gameId.empty() && "a new game needs its game name claimed first");
    /* A new career starts at t=0. Nothing else writes `time` -- only boot
       --start-time and a load -- so a New Game on a system that had been
       running opened at the old game's epoch, and the science stamps and Flight
       Summary inherited it (#299). setTime also re-derives the rails and drops
       the world-stamped caches, which a fresh world wants anyway. An explicit
       --start-time is a deliberate epoch (daylight, a body alignment), so it
       wins: resetting it would silently neuter the knob. */
    if(!args.cli_given.start_time) { setTime(0.0); }
    // A new game starts in the Space Center with NO ship, paused.
    time_accel = 0;
    /* The world is already empty (the guard above), so this runs only the
       ephemera half -- but it is THE list, which is the point. newGame used to
       clear flightSummary and science and nothing else, so the previous
       career's card, toasts, latch and telemetry ran on behind the new
       one (#304). */
    clearEphemeralState();
    clearFlightSummary();   // a prior recover's summary is not this game's
    science.reset();        // a fresh career: no score, nothing recovered
    /* A fresh career gets the full cast standing again: deaths shrink the pool
       (death does not return a suit) and a system switch empties it (new
       buildings, new pad), and only the boot mint ever restored it. */
    if(StaticBuilding *home = homeCrewPad(sys)) {
        for(Part *p : home->crew) { delete p; }
        home->crew.clear();
    }
    mintCrewPool();
    enterSpaceCenter(*this);
    printf("[game] new game: Space Center, no ship, paused (t=%.1f)\n", time);
    fflush(stdout);
    toastLog("New game -- Space Center");
}

// The "home" body name a system JSON records ("" when absent). The New Game
// path syncs it: the hub frames the new system's home, so it must be solid.
static std::string systemHomeName(const std::string &path) {
    std::ifstream f(path);
    if(!f) { return ""; }
    nlohmann::json j;
    try { j = nlohmann::json::parse(f, nullptr, true); }
    catch(const std::exception &) { return ""; }
    if(j.contains("home") && j["home"].is_string()) {
        return j["home"].get<std::string>();
    }
    return "";
}

bool Game::startNewGame(const std::string &name, const std::string &sysPath,
                        float exhaustScale, float hullLiftScale) {
    /* THE guard, and the only one that can fire: the New Game sheet is drawn
       only by the Title scene (kTitleWins / titleDrawUi), so a player is never
       anywhere else. Checked BEFORE the switch -- switchSystem tears the running
       career down, so a guard after it could only notice a game it already
       destroyed. The predicate is the scene floor, not the fleet: a recovered or
       shipless save is a game with no vehicles (scene.h:gameRunning). */
    if(gameRunning(*this)) {
        toast("A game is already running");
        return false;
    }
    // Switch first (transactional: a bad file throws with the world untouched).
    // Same basename = already on it. Sync set: the new system's home.
    if(!sysPath.empty() && baseName(sysPath) != baseName(systemPath)) {
        std::vector<std::string> syncNames;
        std::string hn = systemHomeName(sysPath);
        if(!hn.empty()) { syncNames.push_back(hn); }
        try {
            switchSystem(sysPath, syncNames);
        } catch(const std::exception &e) {
            printf("[game] new game: cannot load system '%s': %s\n",
                   sysPath.c_str(), e.what());
            fflush(stdout);
            toast("Cannot load system: %s", e.what());
            return false;
        }
    }
    // Difficulty: scales every engine's exhaust velocity (thrust + delta-v).
    if(exhaustScale < 0.5f) { exhaustScale = 0.5f; }
    if(exhaustScale > 5.0f) { exhaustScale = 5.0f; }
    args.exhaust_scale = exhaustScale;
    // And the hull's own lift (roadmap 3.5): 0 = wings-only. Zero is the setting this
    // knob exists to offer, so the low end is a real value here, not a floor to nudge
    // up. A value that is not a number at all falls back to 1.0 -- as authored -- the
    // way the save loader does: handing over garbage must not switch the hull off.
    if(!(hullLiftScale >= 0.0f)) {
        hullLiftScale = (hullLiftScale < 0.0f) ? 0.0f : 1.0f;
    }
    if(hullLiftScale > 3.0f) { hullLiftScale = 3.0f; }
    args.hull_lift_scale = hullLiftScale;
    // The game's identity is minted AFTER the switch, so a failed switch
    // costs nothing. gameName first: mintGameDir names the game after it.
    // The same-second bump in newGameDir checks fs::exists, and no dir exists
    // yet (#1102) -- two unsaved New Games inside one second would alias. That
    // is harmless: the second replaces the first, and an unsaveable game has
    // no state to collide with; once the first HAS saved, the dir exists and
    // the bump works as before.
    gameName = name;
    if(!mintGameDir()) {
        /* Post-#1102 the only realistic cause is a name gameNameUsable
           refuses -- the New Game widget filters those, so this is the
           --game-name CLI guard speaking. */
        toast("Cannot mint a game name from '%s'", gameName.c_str());
        return false;
    }
    const std::string gdir = datadir::saves() + "/" + gameId;
    /* The difficulty rides in the line because it changes every engine's
       thrust for the whole game: a save whose burns look wrong is read
       before the save file is opened. #1378's hull-lift scale joins it for the
       same reason, and because the New Game sheet's band (0-2) is narrower than
       what the CLI and a hand-edited save accept (0-3): this line is the only
       place a run says which one it actually started with. */
    printf("[game] new game '%s' (exhaust %.2fx hull lift %.2fx) -> %s\n",
           name.c_str(), exhaustScale, hullLiftScale, gdir.c_str());
    fflush(stdout);
    newGame();
    return true;
}

bool Game::mintGameDir() {
    /* Only the NAME is claimed (#1102): minting a directory here left a
       dangling empty game dir whenever a career was quit without saving, and
       the games list cannot even show it to delete it. Every writer into the
       dir ensures it first -- save_game (save.cpp), quicksave, Save-As, the
       flight recorder -- so the dir materializes at the first write. */
    const std::string dir = newGameDir(datadir::saves(), gameName);
    if(dir.empty()) { return false; }
    gameId = baseName(dir);
    return true;
}

std::string Game::ensureGameDir() {
    if(!gameId.empty()) { return datadir::saves() + "/" + gameId; }
    /* Minting is for a game that EXISTS. resetToTitle clears the identity with
       the rest of the game, so a save from the title afterwards would invent a
       fresh game dir named after the dead one -- a phantom entry in the games
       list holding an empty game. events.cpp:595 gates F5/F9 on gameRunning;
       the Save window calls ensureGameDir, whose own gate closes the hole
       (#299). */
    if(!gameRunning(*this)) {
        toast("Save failed: no game is running");
        return "";
    }
    if(!mintGameDir()) {
        toast("Save failed: too many same-named games this second");
        return "";
    }
    return datadir::saves() + "/" + gameId;
}

/* The flight recorder's file (#662). Opened from the tick, at the first sample
   that is due, by which time a run that is going to claim a game dir has: a run
   that has claimed a game NAME writes its trace beside its saves, one without
   (--startship, every scripted run) writes under the data dir's flights/ -- so
   the artifact has one obvious home either way, and an e2e case knows where to
   FILE it. A run that never flies opens nothing.
   The gate is gameId, not "has a slot" (#1102): a --record run that minted a
   name but never saved creates the game dir here, with the trace as its only
   content -- litter the games list cannot show. Filed as a follow-up.
   The name carries a UTC stamp: two runs in the same local minute stay distinct,
   and the listing sorts in the order the flights happened. A row's t= counts the
   LOG clock (run time), not g.time: a load moves the mission clock backwards
   (#304), and a trace whose rows land out of order in the middle of a file is not
   a trace. The header's t0= is the mission clock at trace start, which is how a
   reader gets from one to the other. */
bool Game::openRecorder(Uint32 now_ms) {
    assert(rec.f == nullptr && !rec.failed);
    const std::string dir = gameId.empty() ? datadir::flights()
                                           : (datadir::saves() + "/" + gameId);
    datadir::make_dir(dir);

    const std::time_t now = std::time(nullptr);
    std::tm tm {};
#if defined(_WIN32)
    gmtime_s(&tm, &now);  // mingw/MSVC Annex K; args reversed vs gmtime_r
#else
    gmtime_r(&now, &tm);
#endif
    char stamp[32];
    std::strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", &tm);

    /* The vessel's DISPLAY name: a file a player reads should name the ship the
       way the windows do. Staging hands control to another vessel, but the trace
       keeps this name: it is the name of the flight's start, like a flight
       number, not of whatever hull is flying at the end. */
    std::string who = (ship != nullptr) ? ship->displayName() : gameName;
    for(char &c : who) {
        if(!std::isalnum((unsigned char)c) && c != '_' && c != '-' && c != '.') { c = '_'; }
    }
    if(who.empty()) { who = "game"; }

    /* Never clobber: a trace is the only record of a flight, and two runs can
       start in the same second. The save side refuses that collision
       (mintGameDir); a trace has nothing to refuse into, so the name takes a
       suffix. exists() rather than fopen's "x": this tree also cross-builds for
       mingw, where the mode modifier is not something to trust. */
    for(int attempt = 1; attempt <= 20; attempt++) {
        rec.path = dir + "/flight-" + who + "-" + stamp
                 + (attempt == 1 ? std::string() : "-" + std::to_string(attempt))
                 + ".log";
        if(std::filesystem::exists(rec.path)) { continue; }   // taken: next suffix
        rec.f = std::fopen(rec.path.c_str(), "w");
        break;   // opened, or a real failure: no point renaming past it
    }
    if(rec.f == nullptr) {
        printf("record: FAILED to open %s\n", rec.path.c_str());
        fflush(stdout);
        rec.failed = true;   // one line, not one per sample
        return false;
    }
    /* started_ms is the TICK's reading, not a fresh one: the row about to be
       written is timed against it, and in the wall-clock branch a re-read can
       land a millisecond later -- unsigned arithmetic would then print the first
       row at 4,294,967 s. t0= is the mission clock, a different thing entirely. */
    rec.started_ms = now_ms;
    rec.rows = 0;
    fprintf(rec.f, "#rec v%d channels=%s\n", kRecVersion, recChannels());
    fprintf(rec.f, "#ship=\"%s\" interval_ms=%u t0=%.3f\n",
            who.c_str(), record_interval_ms, time);
    fflush(rec.f);
    printf("record: %s (one row per %u ms)\n", rec.path.c_str(), record_interval_ms);
    fflush(stdout);
    return true;
}

/* System owns no destructor -- it is a bag of borrowed-looking pointers -- so
   whoever drops the last reference to a system's bodies frees them: the old
   system mid-switch, and a loaded-but-rejected one. One place to say it, so a
   future ~System cannot quietly double-free. */
static void freeBodies(const std::vector<TerrainBody *> &bodies) {
    for(TerrainBody *b : bodies) { delete b; }
}

/* System owns no destructor, so a loaded system that is never adopted leaks its
   bodies. This frees them on any exit that is not an install: a refused load or
   a rejected switch. installSystem moves the bodies out of the System, so after
   a successful install the guard has nothing left to free. */
struct SystemGuard {
    System &sys;
    ~SystemGuard() { freeBodies(sys.bodies); }
};

/* If the save's system (meta.system) differs from the running one, switch into
   it FIRST so the ships load onto the right bodies. False = the switch failed. */
bool Game::ensureSystemForSave(const std::string &dir, bool *switched) {
    if(switched != nullptr) { *switched = false; }
    bool format_ok = true;
    const std::string sysfile = saveSystemFile(dir, &format_ok);
    if(!format_ok) {
        /* Refuse HERE, not only in load_game: a cross-system load switches
           first, and switchSystem tears the game down -- by the time load_game
           throws, the career is already lost. */
        printf("[load] refused %s: its \"format\" is not this build's format %d\n",
               dir.c_str(), kSaveFormat);
        fflush(stdout);
        toast("Load failed: this save's format is not this build's");
        return false;
    }
    if(sysfile.empty() || baseName(sysfile) == baseName(systemPath)) {
        return true;   // same system (or none recorded) -- nothing to switch
    }
    /* Load the new system, validate the save against it, and only then install.
       installSystem is the half that tears the running game down, so everything
       worth refusing is refused with the career still intact (#302). That
       includes the save's body references, which need the NEW world to resolve:
       a name the new system lacks used to fall back to another body and re-read
       the saved position in the wrong frame -- a ship 540 km underground,
       reported as "flying low" (#303). */
    // Sync the bodies the save's ships sit on, then the new system's home --
    // last, so the cap drops it first.
    std::vector<std::string> syncNames = saveShipBodies(dir);
    if(std::string hn = systemHomeName(sysfile); !hn.empty()) {
        syncNames.push_back(hn);
    }
    try {
        const WorldShaders world = get_world_shaders();
        System newSys = load_system(sysfile.c_str(), world.terrain, world.sun,
                                    nullptr);
        SystemGuard guard{newSys};
        /* Both halves of the refusal happen with the old world still in place.
           The buildings belong to the incoming system, and place_world_buildings
           -- which runs inside installSystem, after the teardown -- is the one
           thing there that can reject a system load_system accepted (#302). */
        std::string why;
        try {
            validate_world_buildings(newSys, buildings);
            why = preflightSave(dir, parts, newSys, roster,
                                args.allow_part_geom_drift);
        } catch(const std::exception &e) {
            why = e.what();
        }
        if(!why.empty()) {
            printf("[load] refused %s: %s (before the system switch)\n",
                   dir.c_str(), why.c_str());
            fflush(stdout);
            toast("Load failed: %s", why.c_str());
            return false;   // the guard frees the rejected system
        }
        installSystem(std::move(newSys), sysfile, syncNames);
    } catch(const std::exception &e) {
        printf("[load] cannot switch to system '%s': %s\n",
               sysfile.c_str(), e.what());
        fflush(stdout);
        toast("Load failed: %s", e.what());
        return false;   // stay on the current system
    }
    if(switched != nullptr) { *switched = true; }
    printf("[load] save is from system '%s'; switched before loading\n",
           sysfile.c_str());
    fflush(stdout);
    return true;
}

bool Game::loadFrom(const std::string &dir) {
    /* Transactional end to end (#305): a cross-system load BUILDS the whole
       save against the incoming system while the running career is still
       alive, and only then installs. Every rule -- including the three that
       used to fire only after the switch (checkPartInvariants, addSeat,
       make_part/build_ship) -- therefore refuses with the fleet, the science
       and the scene intact. A refusal never moves the clock either (#301):
       commitSaveWorld is the only writer, and it runs after the build. */
    bool format_ok = true;
    const std::string sysfile = saveSystemFile(dir, &format_ok);
    if(!format_ok) {
        printf("[load] refused %s: its \"format\" is not this build's format %d\n",
               dir.c_str(), kSaveFormat);
        fflush(stdout);
        toast("Load failed: this save's format is not this build's");
        return false;
    }
    const bool cross = !sysfile.empty()
        && baseName(sysfile) != baseName(systemPath.empty()
                                         ? args.system_file : systemPath);

    if(!cross) {
        try {
            if(std::string why = preflightSave(dir, parts, sys, roster,
                                               args.allow_part_geom_drift);
               !why.empty()) {
                printf("[load] refused %s: %s\n", dir.c_str(), why.c_str());
                printf("[load] running game unchanged (t=%.1f, warp %d, "
                       "science score=%d recovered=%zu)\n",
                       time, time_accel, science.score, science.recovered.size());
                fflush(stdout);
                toast("Load failed: %s", why.c_str());
                return false;
            }
            load_game(*this, dir);
        } catch(const std::exception &e) {
            printf("[load] refused %s: %s\n", dir.c_str(), e.what());
            /* A refusal never moves the clock (commitSaveWorld is the only
               writer, and it runs after the build), so there is nothing to
               restore -- say what is still standing instead (#301). */
            printf("[load] running game unchanged (t=%.1f, warp %d, "
                   "science score=%d recovered=%zu)\n",
                   time, time_accel, science.score, science.recovered.size());
            fflush(stdout);
            toast("Load failed: %s", e.what());
            return false;
        }
        clearEphemeralState();
        enterGameFloor(*this);
        return true;
    }

    /* Cross-system. Load the incoming system, build against it, and only then
       install -- the point of no return. */
    std::vector<std::string> syncNames;
    try {
        syncNames = saveShipBodies(dir);
        if(std::string hn = systemHomeName(sysfile); !hn.empty()) {
            syncNames.push_back(hn);
        }
    } catch(const std::exception &e) {
        toast("Load failed: %s", e.what());
        return false;
    }

    System newSys = System{};
    try {
        const WorldShaders world = get_world_shaders();
        newSys = load_system(sysfile.c_str(), world.terrain, world.sun, nullptr);
    } catch(const std::exception &e) {
        printf("[load] cannot switch to system '%s': %s\n", sysfile.c_str(), e.what());
        fflush(stdout);
        toast("Load failed: %s", e.what());
        return false;
    }
    // Free the incoming system's bodies on any exit that is not the install
    // (after installSystem's move, newSys.bodies is empty and this is a no-op).
    struct Guard {
        std::vector<TerrainBody *> *bodies;
        ~Guard() { for(TerrainBody *b : *bodies) { delete b; } }
    } guard{ &newSys.bodies };

    BuiltSave *built = nullptr;
    try {
        validate_world_buildings(newSys, buildings);
        if(std::string why = preflightSave(dir, parts, newSys, roster,
                                           args.allow_part_geom_drift);
           !why.empty()) {
            printf("[load] refused %s: %s (before the system switch)\n",
                   dir.c_str(), why.c_str());
            fflush(stdout);
            toast("Load failed: %s", why.c_str());
            return false;
        }
        /* Place the incoming buildings BEFORE the build: a ship/kerbal saved
           in a building's bubble resolves its frame against the pads (#850).
           installSystem's placement is idempotent, so the switch does not
           double-place. A refusal below frees them with newSys's bodies. */
        place_world_buildings(newSys, buildings, partsshader, newSys.root);
        // buildSaveWorld reads the save's clock itself; time here is only a hint.
        LoadWorld w{ newSys, newSys.home, newSys.root, 0.0 };
        built = buildSaveWorld(*this, w, dir);
    } catch(const std::exception &e) {
        // Build refused: the old game is intact (discardSaveWorld rolls the
        // roster back and frees anything half-built).
        discardSaveWorld(built);
        printf("[load] refused %s: %s (before the system switch)\n",
               dir.c_str(), e.what());
        fflush(stdout);
        toast("Load failed: %s", e.what());
        return false;
    }

    /* Point of no return. installSystem tears the running fleet down; from
       here a throw is a half-switched world, not a refusal with the career
       intact -- so the message must not claim otherwise. place_world_buildings
       can still throw on a missing mesh/texture that validate_world_buildings
       does not cover (it only checks types/ids). */
    try {
        installSystem(std::move(newSys), sysfile, syncNames);
        printf("[load] save is from system '%s'; switched before loading\n",
               sysfile.c_str());
        fflush(stdout);
        BuiltSave *adopt = built;
        built = nullptr;
        commitSaveWorld(*this, adopt, true);   // resetWorld already emptied the fleet
    } catch(const std::exception &e) {
        discardSaveWorld(built);
        printf("[load] failed AFTER the system switch: %s\n", e.what());
        printf("[load] the previous career is gone; landing on the title\n");
        fflush(stdout);
        toast("Load failed: %s", e.what());
        enterTitle(*this);
        return false;
    }
    clearEphemeralState();
    enterGameFloor(*this);
    return true;
}

void Game::quicksave() {
    const std::string gamedir = ensureGameDir();
    if(gamedir.empty()) { return; }   // ensureGameDir already toasted
    const std::string slot = nextQuicksave(gamedir);
    try {
        save_game(*this, gamedir + "/" + slot);
    } catch(const std::exception &e) {
        toast("Quicksave failed: %s", e.what());
        return;
    }
    toast("Quicksaved %s (game '%s')", slot.c_str(), gameName.c_str());
}

void Game::quickload() {
    if(gameId.empty()) {
        toast("No quicksaves to load (no game yet)");
        return;
    }
    const std::string slot = latestQuicksave(datadir::saves() + "/" + gameId);
    if(slot.empty()) {
        toast("No quicksaves to load");
        return;
    }
    if(loadFrom(datadir::saves() + "/" + gameId + "/" + slot)) {
        toast("Loaded %s", slot.c_str());
    }
}

/* The one list (#304): state that belongs to the game that is ending but is not
   part of the world. Three callers: resetWorld (every teardown), a SUCCESSFUL
   load (load_game replaces the world in place, so it never runs the fleet
   half), and newGame (no world to tear down, same list). The boot --load path
   needs no call: there the list is exactly what a fresh Game already holds.
   World state is NOT here -- part_sels, flightSummary and the vehicle list go
   where the world is replaced (resetWorld, load_game).

   The rule: if the next game can read the value as if it were its own, it goes
   here. The bug class this exists for is OMISSION -- unloadGame, newGame,
   installSystem and loadFrom each cleared its own subset, so whatever was
   unlisted survived a reset. Two deliberate exceptions: gameName and the
   wall-clock perf series, which stay monotonic across a teardown.
   gameName used to have a reason as well as an exception -- case 260 reached
   newGame() through --new-game with the dead game's name still in hand, and the
   directory it minted had to match. That flag is gone and 260 now goes through
   startNewGame, which overwrites gameName before it mints, so the exception
   rests only on the title screen and the save list wanting a name to show.
   Whether it should be cleared after all is open (#314); clearing it is a
   behaviour change, not a cleanup. */
void Game::clearEphemeralState() {
    /* A card up over a teardown asks about a world that is going away. Its
       callbacks hold identity, not pointers (question.h) -- but identity into
       the OLD system resolves to nothing, or worse to a same-named body in the
       new one. Dropping the card is the rule, so no card can outlive the world
       its subject lived in; a1e3236's pad-name fix is the exception that
       should not have needed writing. Printed so a drop is visible on stdout;
       the rule is pinned by tests/test_hooks.cpp, since no click path reaches
       a teardown under a live card (a modal card swallows every key,
       events.cpp:417). */
    dropPendingQuestion(question);
    toasts.clear();
    /* #1039: the Docking window's held GO goes with the toasts. F9 quickload runs this,
       so a save taken BEFORE a dock and reloaded within the hold would otherwise keep
       reporting a mate the player just un-did -- and name a hull of the old world while
       doing it. */
    dock_go_at = -1.0;
    /* Per-active-ship, and a teardown has none. Not the only place this needs
       clearing: ui_remove_vehicle hands control to a successor, which must not
       inherit the latch, so it clears its own (game.cpp). */
    thrust_latched = false;
    /* A mission is a hand on one hull, and this is the route that deletes hulls
       WITHOUT dropVehicleRefs -- the bulk `delete v` in resetWorld below. So the
       law and the hull it was armed on both go here: a stale ascent_ship is the
       landmine the #610 review named, since the next Vehicle can take the freed
       block and tick.cpp's `g.ship == g.ascent_ship` gate would then hand a
       player who never pressed Go their new ship's aim and throttle. No
       releaseAscent(): the hull is leaving the world and needs no commands. The
       ask (ascent_ask) is the player's fields, not the world's, and survives. */
    ascent = std::nullopt;
    ascent_ship = nullptr;
    /* The combo's selection is NOT the player's fields, though: it names which
       law family the window offers to arm NEXT, and every law family it can name
       is a mission that just went away with this world. So it resets where the
       ask above does not -- a new game opening Guidance on "Transfer" shows no
       apsides fields and a greyed Go, which reads as a broken window rather than
       as a choice made in an earlier game. */
    guidance_type = 0;   // kGuideAscent (gameui.cpp): the only type with a section
    /* Both world-stamped caches are REPLACED rather than picked over: nearly
       every field names a body, a Vehicle, or an orbit in the world that is
       going away, so a new field resets by default instead of leaking into the
       next career (#346). What survives is listed in resetForNewWorld. */
    surfmap.resetForNewWorld();
    xferPlanner.resetForNewWorld();
    /* A grid sweep or terrain bake still on the worker was posted against the
       old fleet, so its result is for a world that no longer exists. Only
       installSystem aborts jobs, so bump the epoch and let each continuation
       take its mismatch branch -- the same rule setTime applies on the routes
       that move the clock (game.h). */
    cache_epoch++;
    /* Identity-only readers (#296): nothing dereferences these, so a stale one
       is a wrong comparison rather than a crash -- which is exactly why nobody
       ever bothered nulling them at the sites. Cleared as a group: render.cpp
       gates on pose_jitter_armed, and half-clearing a group is how the next
       one of these bugs gets made. */
    pose_jitter_armed = false;
    pose_jitter_prev_ship = nullptr;
    pose_jitter_prev_frame = nullptr;
    /* What the map was fitted to dies with the world; nulling re-fits on the
       next draw. Both, or a recycled allocation at the same address could read
       as "same focus" and leave the dead framing in place. */
    map.fit_body = nullptr;
    map.fit_ship = nullptr;
    /* The #872 mark stamp for the same reason: it counts marks a window drew in a world
       that is about to die, and a load can run --map-dump in the same frame it lands,
       before any window has drawn the new one. The frame counter is kept by imgui and
       does not go backwards, so the stamp would still look current. */
    map.station_marks = 0;
    map.station_marks_frame = -1;
    map.station_marks_focus = nullptr;
    // The snapshot describes a ship that is about to die; updateShipView
    // re-takes it on the next state pass (render.cpp:78 nulls it for no ship).
    hud.view.ship = nullptr;
    /* Sim-time series: a load moves `time` BACKWARDS, so kept samples leave a
       non-monotonic x-axis spanning the game that just died. The perf series
       are wall-clock, so they stay monotonic across a teardown and are
       deliberately left alone. */
    hud.view.energy_series.clear();
    hud.view.angmom_series.clear();
    /* Same reason for the recorder ring (#972): its x is g.time, so the world
       that is about to die cannot share a plot with the one arriving. The FILE
       deliberately does not close here -- its identity is the run's, not the
       world's (see the Recorder comment in game.h) -- so a trace can span a
       load while the ring starts again. A ring also survives a mission that
       ENDS inside a world (recover, landing): the window is only drawn in the
       Flight scene (kFlightWinIds in uiwins.cpp), so the Space Center shows
       nothing -- but the flight is still there for whoever comes back to Flight
       to look at it.
       What must not happen is a NEW mission appending onto a dead one, and that
       is covered by select_vehicle -- a VAB launch hands control through it
       (vab.cpp) -- rather than by this world hook. */
    rec.ring.clear();
    rec.ring_armed = false;
    /* paused goes with the ring, not with the run: a new mission starts with the
       recorder held, exactly as a cold game does (Recorder::paused), so the ring
       collects only once the player presses Start in this mission's window. */
    rec.paused = true;
    /* rec_fit goes with them too. A view the pilot parked mid-flight belongs to
       the flight that just ended; leaving it parked means a new ring arriving
       outside the retained x range, which draws an empty graph with the toggles
       on and no axis left on screen to hint at the reason. */
    hud.rec_fit = true;
    hud.rec_pinned = false;   // the pinned sample went with the ring it came from (#990)
    // A rebind grab is a live input grab on a UI that is going away.
    rebind_capture_slot = -1;
    /* The VAB is an editor over the world that is going away: its build's
       launch body/pad, its seat plan and its save name all name that world. A
       fresh game starts the editor empty with the defaults (#337). */
    vab = VabState{};
}

void Game::resetWorld() {
    /* Tear the vehicles down to the shipless-boot state. ~Vehicle detaches the
       welds, unregisters physics and deletes its parts -- and a seat occupant
       is OWNED by its capsule Part, so ~Part frees it with the ship (part.h).
       A walking kerbal, by contrast, IS a list entry. Deleting the vehicles is
       therefore the whole teardown, and it must happen BEFORE any body dies:
       a Vehicle holds m_parent and its frame, both owned by the body, so a
       live one outliving its body is a dangling pointer the tick and the
       renderer would follow. switchSystem honours that (resetWorld, then the
       old bodies). part_sels holds Part* into them: it goes first. No job drain
       needed -- no continuation touches a Vehicle. */
    clearEphemeralState();
    part_sels.clear();
    /* A transfer row names a Vehicle and points at it, so the rows must die with
       the vehicles: the bulk `delete v` below never runs dropVehicleRefs, so a
       row left here outlives what it points at. resetForNewWorld above already
       replaced the planner with an empty list, which is why there is no
       dropTargets() call; update() rebuilds the rows each refresh, and every
       reader of the old ones also needs a live ship, which this nulls. */
    clearFlightSummary();   // a summary from THIS game must not leak into the next
    science.reset();        // ...and neither must the career score / archive
    /* Retired vehicles are not in `vehicles`, so this is the other half of the
       teardown -- and it has to come first, because the bodies they still
       reference die below. */
    sweepRetired();
    for(Vehicle *v : vehicles) { delete v; }
    vehicles.clear();
    ship = nullptr;
    kerbal = nullptr;
    lastShip = nullptr;
    worldFrame = nullptr;   // the next world names its own (#850)
    /* The game's identity belongs to the game that just ended. Leaving gameId
       set meant a later quicksave wrote into the PREVIOUS game's saves/<id>/
       directory (#299). A new game claims a fresh one before it starts
       (startNewGame, and newGame asserts it is set); a load sets it from its own
       directory afterwards, so the switch path is unaffected. */
    gameId.clear();
    /* Warp belongs to the flight that ended. The Title runs tick as its update,
       so a warp that survived the teardown kept the menu simulating -- clock
       running on behind the buttons. The clock itself deliberately stays: the
       world and its season are the ones on screen. */
    const int dropped_warp = time_accel;
    time_accel = 0;
    // The title screen is an orbit view: a quitting free-cam pilot keeps no pose.
    if(camera != nullptr) { camera->mode = CAM_ORBIT; }
    /* The ground-frame latch belongs to the hull that just died. groundFrameWeight
       re-arms on a ship-pointer change, but a freed Vehicle can come back at the
       same address in the next world, so the teardown clears it as well (#876). */
    cam_ground_w = -1.0;
    cam_ground_still = 0.0;
    cam_ground_on = false;
    cam_ground_ship = nullptr;
    // An aim offset belongs to the ship that framed it, and panYaw lives on the
    // Camera, which outlives the world (#919).
    if(camera != nullptr) { camera->resetPan(); }
    syncShipFocus();
    /* The prefix is a frozen e2e anchor, so the function rename did not take it
       with it. EXPECTed by 66, 67, 68, 260, 345; FORBIDden by 90, 102, 262,
       264, 268, 305, 315, 318, 319 -- those assert that a REFUSED load never
       tears the career down, so the anchor cuts both ways. The warp suffix is
       what makes the pause above observable at all. */
    printf("[game] unloaded: ships torn down, no active vessel (warp %d -> 0)\n",
           dropped_warp);
    fflush(stdout);
}

/* The UI's deferral (#304). A button in the draw pass queues the change instead
   of running it, so the frame that received the click finishes drawing the world
   it was drawn with, and the teardown happens where a hook's would: before the
   NEXT frame's update, refresh and paint. Capture by VALUE: these sheets keep
   what they show in function-local statics (the New Game name buffer, the save
   and slot lists, the title menu's `last`, which rescans at 1 Hz), so a
   reference would not read a dead local -- it would read whatever the next
   frame's draw pass wrote there before this op ran. */
void Game::requestWorldOp(std::function<void()> op) {
    worldOps.push_back(std::move(op));
}

void Game::runWorldOps() {
    if(worldOps.empty()) { return; }
    /* Swap first, so an op that queues another has it run on the NEXT frame
       rather than inside the loop that is already running -- two world changes
       in one frame would make the second read a world the first replaced. No op
       does that today; the swap is what stops it being an accident waiting to
       happen. */
    std::vector<std::function<void()>> ops;
    ops.swap(worldOps);
    for(std::function<void()> &op : ops) { op(); }
}

void Game::resetToTitle() {
    resetWorld();
    enterTitle(*this);
}

void Game::switchSystem(const std::string &path,
                        const std::vector<std::string> &syncNames) {
    /* Shaders are registry singletons: re-fetch the boot's files (cache hit, not
       a recompile). Both checks below run before installSystem destroys anything,
       which is what makes a switch to a broken system survivable: load_system
       covers the file, validate_world_buildings the definitions it accepts but
       place_world_buildings would refuse (#302). */
    const WorldShaders world = get_world_shaders();
    System newSys = load_system(path.c_str(), world.terrain, world.sun, nullptr);
    SystemGuard guard{newSys};
    validate_world_buildings(newSys, buildings);
    installSystem(std::move(newSys), path, syncNames);
}

/* The install half of a system switch: adopt an already-loaded system and land on
   the title. From here the teardown is NOT recoverable, so anything that can
   reject the new system has to have run already: load_system for the file
   itself, and validate_world_buildings for definitions load_system accepts but
   place_world_buildings (below, after the teardown) refuses -- that one used to
   crash the game, because the caller then rolled the clock onto bodies that no
   longer exist (#302). It re-points sys / home / sun / focusTargets at the new
   system before the old bodies are deleted, so nothing ever points at freed
   memory. jobs.abort waits for the in-flight snapshot read (what makes the
   delete safe) and is terminal, hence jobs.restart. */
void Game::installSystem(System &&newSys, const std::string &path,
                         const std::vector<std::string> &syncNames) {
    const WorldShaders world = get_world_shaders();
    resetWorld();
    std::vector<TerrainBody *> oldBodies = sys.bodies;
    sys = std::move(newSys);
    // The star field belongs to the system, so it swaps with the system.
    assert(skybox != nullptr);   // render.cpp draws with it unguarded
    skybox->load(sys.skybox_faces);
    systemPath = path;   // the running system is now this one
    home = sys.home;
    sun = sys.root;
    titleBody = nullptr;   // the old system's pick dangles with oldBodies;
                           // the sync-set block re-picks it
    /* The Surface Map's body pick is the same kind of pick, but it cannot ride
       along with the rest of the map's state: resetWorld above replaced
       SurfmapState wholesale and deliberately keeps that pick, because on a
       same-system New Game or quickload it names a TerrainBody that is still
       alive. Here the bodies DO die, so it goes. */
    surfmap.body = nullptr;
    /* load_system propagated the new tree at t=0 but the clock did not move:
       bring the bodies to `time` or a paused game renders t=0 and snaps later. */
    syncRails();
    focusTargets.clear();
    for(TerrainBody *b : sys.bodies) {
        focusTargets.push_back({ b->name.c_str(), b });
    }
    focusBody = 0;
    // The planner's plan + grid and the surface map were built for the OLD system.
    invalidateClockStampedCaches();
    // Old bodies are reachable only from oldBodies now: abort the terrain
    // stream (it captures them), then delete.
    jobs.abort();
    freeBodies(oldBodies);
    jobs.restart();
    /* The in-flight counters belong HERE rather than with the cache invalidation
       above: abort() discarded the queued jobs and restart() the landed one, so
       no continuation is left to clear them, and a stale count leaves a window
       saying "sweeping"/"mapping" with its button disabled forever. Everywhere
       else the jobs survive, so their continuations own the counts. */
    xferPlanner.pc_in_flight = 0;
    surfmap.in_flight = 0;
    // The sync set resolves against the NEW system; unknown names drop out. A
    // bare switch lands on the title, so the backdrop must be the solid one.
    std::vector<TerrainBody *> sync;
    for(const std::string &n : syncNames) {
        if(TerrainBody *b = sys.find(n)) { sync.push_back(b); }
    }
    if(sync.empty()) {
        titleBody = pickTitleBody();
        if(titleBody != nullptr) { sync.push_back(titleBody); }
    }
    postHeavyPhase(sys, sync, jobs, world.atmosphere, world.cloud,
                   world.ocean, world.ring, args.cloud_mesh);
    // World buildings travel with the system: re-place the new file's set.
    place_world_buildings(sys, buildings, partsshader, sun);
    // Launch-site ids are per-system; drop a sticky pick.
    vab.siteName.clear();
    vab.bodyName.clear();

    enterTitle(*this);
    parkTitleCamera();
    std::string syncList;
    for(TerrainBody *b : sync) {
        if(!syncList.empty()) { syncList += ", "; }
        syncList += b->name;
    }
    printf("[game] switched system -> %s (home %s, sync %s)\n",
           path.c_str(), home->name.c_str(), syncList.c_str());
    fflush(stdout);
}

void Game::settleVehicles(Vehicle *active) {
    // Ships sharing an orbit scenario are spaced by slot.
    apply_scenarios(*this);
    /* Pose and gate the driven buildings BEFORE anything asks what is under a
       hull. A spawn on a driven building (an air platform, a space dock) is
       standing on its deck only once that deck is in the physics world, and
       gateBuildingColliders() is what puts it there; the tick loop runs the
       ships' own pass first (tick.cpp:235) and gates at :325, so on the first
       tick a bubble is a hole in the world. Measured on venus_cloud_platform:
       the down-ray in isGrounded() missed the deck on tick 0 and hit on tick 1,
       which read as "airborne, then back down" and failed the mission inside a
       second (#977, through #931's return rule). The rails loop below asks the
       same question, so it is affected too: a ship parked on a deck was refused
       the rails as if it were flying. */
    driveBuildingPoses();
    gateBuildingColliders();
    /* Idle ships park on rails: clear of the air they coast on their conic,
       pad ships freeze. A ship in the air stays in physics. */
    for(auto *s : vehicles) {
        if(s != active) { s->goOnRails(); }
    }
}

void Game::select_vehicle(Vehicle *v) {
    if(v == nullptr || v == ship) { return; }
    // Every Vehicle is controllable: a seated kerbal is not one (part.h).
    // The old active ship (null when launching from the orbit-view state).
    Vehicle *was = ship;
    if(ship != nullptr) {
        ship->releaseControl();
        /* A suit left on a ladder hangs there while the player flies another
           ship (eva.h's disarm note), and the hang needs a live hull: parking a
           gripped one here drops the kerbal the same way the proximity pass did
           (#1162). */
        if(!anySuitHangsOn(ship)) { ship->goOnRails(); }
    }
    v->leaveRails(time);
    ship = v;
    /* A hand-off starts a new story for the Recorder window (#972). The samples
       the old hull made are not this hull's ascent, and the four loss channels
       are per-hull sums that restart on the new one (losses.h), so one line
       across the seam would draw a cliff the player never flew. Staging does NOT
       come through here -- stageVehicle never reassigns Game::ship, which
       tick.cpp's autopilot stage press asserts -- so an ascent that presses
       stages keeps its history.
       A VAB launch DOES (vab.cpp), which is what stops a dead flight being
       spliced in front of a new one. An EVA round-trip (V) clears it too, and
       since #972's held-by-default it also RE-ARMS the hold there: V out and back
       mid-mission leaves the window saying "(not recording - press Start)" rather
       than refilling itself. That is the accepted cost of one rule in one place,
       and worth knowing before someone calls the re-pause a bug. */
    rec.ring.clear();
    rec.ring_armed = false;
    rec.paused = true;   // the next hull's flight gets recorded when the player says so
    hud.rec_fit = true;  // and on the new hull's time range, not the old one's window
    hud.rec_pinned = false;   // ... nor a sample from the old hull's ring (#990)
    /* An armed ascent mission follows its HULL, not the camera, and switching ships
       must leave a hull that nobody is flying alone (#616). tick.cpp already stops
       the law from thinking here -- it only calls flyAscent() while
       g.ship == g.ascent_ship, which is #610's review keeping the mission off a ship
       the player never armed -- but the law's last commands are hull STATE: the
       SlewFree latch and the aim under it. releaseControl() above took the lever,
       the stick, the thrust and the RCS; the latch is deliberately not in that set,
       because for a PLAYER a latched mode is a decision that outlives looking away.
       A LAW's latch is not a decision anyone made: it is one tick of a program that
       has just stopped running.

       Measured rather than assumed, while writing this (marsex + tanker, Kerbin pad,
       F6 at t~4 s, 500 s run): the abandoned hull held req=SlewFree with
       aim=(0.02,0.00,1.00) for the rest of the run -- and on Moho the same latch sat
       frozen on a railed hull for 40 s. It did not steer: applySlewRequest() runs for
       the ACTIVE ship only (tick.cpp:188), so a parked hull's engaged copy stays
       SlewNone, and canRail() let the Moho hull rail through the latch. So this
       ticket's "keeps steering at the heading it was last given / never rails" does
       not reproduce today. What does survive is a latch with no owner, which becomes
       steering again on the tick the player switches back -- applySlewRequest engages
       it BEFORE the law has re-aimed -- and which the Autopilot window reports as a
       mode nobody is flying.

       The rule: switching PARKS the mission. The law stays armed with its phase, its
       apex ratchet (#930) and its launch datum (#979) intact, so switching back
       resumes the same mission; only its grip on the hull goes. flyAscent() re-latches
       on its own next tick (guidance.cpp:662 sends Sas/SlewFree only when the mode is
       NOT latched), and releaseAscent() is the same call a verdict and a Cancel make,
       both halves idempotent.

       The edge is the OUTGOING hull, not "any switch that is not the mission's". With
       the mission parked on A, a B->C switch has nothing left to let go of -- A gave it
       up at the first switch -- so re-releasing and re-printing every unrelated switch
       is noise: a three-ship fleet and five F6 presses used to print the line four
       times. */
    if(ascent && ascent->active() && ascent_ship != nullptr) {
        if(ascent_ship == was) {
            releaseAscent(*ascent_ship);
            /* The measured state AFTER the release, not the intention: a build that
               stops letting go prints a different word here, which is what the e2e
               case that holds this rule reads. */
            printf("Autopilot: ascent parked on '%s' -- not the selected ship (latch now %s, mission still armed)\n",
                   ascent_ship->displayName().c_str(),
                   slewModeName(ascent_ship->slewRequestMode()));
        } else if(ascent_ship == v) {
            printf("Autopilot: ascent resumed on '%s'\n", v->displayName().c_str());
        }
    }
    /* A plan belongs to the hull it was solved FROM as much as to its target
       (#809), so it does not survive this line. Clearing it here rather than
       waiting for the planner's next update matters because of frame phase: a
       Ship List click runs inside the imgui pass, and the orbital map is painted
       AFTER the windows, so a plan left standing at this point is drawn from the
       NEW hull's position using the OLD hull's departure velocity for the rest of
       the frame. The map's arc, its arrival label and the TARGET block all read
       that pair. */
    xferPlanner.dropSolve();
    // The thrust latch is per-active-ship: a new ship starts with thrust released.
    thrust_latched = false;
    if(time_accel >= kRailsWarp) {
        time_accel = 10;
        toast("Active ship: %s, warp 10x", ship->displayName().c_str());
    }
    // First person is a cockpit view: drop it on an EVA handoff BEFORE the sync.
    if(camera != nullptr && camera->mode == CAM_FIRST && v->isEva()) {
        camera->mode = CAM_ORBIT;
    }
    syncShipFocus();
    // "N of M" in spawn order.
    int n = 0, i = 0;
    for(auto *x : vehicles) {
        n++;
        if(x == v) { i = n; }
    }
    printf("Active ship %d of %d: %s\n", i, n, ship->displayName().c_str());
}

/* --- crew. A seated kerbal is a seat on its capsule Part (part.h); a walking
   one is a Kerbal vehicle in Game::vehicles. There is no third state. */

std::vector<Part *> vehicleSeats(Vehicle *v) {
    std::vector<Part *> out;
    for(Part *p : v->parts) {
        for(Part *suit : p->seats) {
            if(suit != nullptr) { out.push_back(suit); }
        }
    }
    return out;
}

/* The first occupied seat, or nullptr. The form for a caller that only needs to
   know whether anyone is aboard: vehicleSeats() builds a vector, which the part
   window paid for once a frame and the pick-up/remove guards paid for to answer
   a yes/no question (#291). */
Part *firstVehicleSeat(Vehicle *v) {
    for(Part *p : v->parts) {
        for(Part *suit : p->seats) {
            if(suit != nullptr) { return suit; }
        }
    }
    return nullptr;
}

std::string seatName(const Part *suit) {
    if(suit == nullptr || suit->kerbal == nullptr) { return ""; }
    return suit->kerbal->name;
}

void freeKerbalsInto(const std::vector<Vehicle *> &vehicles,
                     std::vector<Kerbal *> &out) {
    out.clear();
    /* Buffered because this runs twice per part-window frame. Every kerbal the
       list yields is FREE -- a seated one is not a vehicle at all. */
    for(auto *s : vehicles) {
        if(!s->isEva()) { continue; }
        out.push_back(static_cast<Kerbal *>(s));
    }
}

/* Reach check: `k` must be within kBoardingRange of `part`. A raw position
   subtraction is only a distance within one frame. */
bool Game::kerbalInRange(Kerbal *k, Part *part) {
    if(k == nullptr || part == nullptr || part->owner == nullptr) {
        return false;
    }
    const glm::dvec3 partCom =
        part->owner->GetPositionRelTo(part, k->frame);
    const double dist = glm::length(k->get_center_of_mass() - partCom);
    return dist <= kBoardingRange;
}

/* A courier move always has the walker's own suit on one end, so reach is owed
   only to the OTHER end: the suit is the walker's root part (kerbalEVA's
   setRoot), so checking reach against it measures 0 and proves nothing. A
   transfer with the suit on neither end is not a courier move and refuses --
   see the header. */
bool Game::canMoveExperiment(Part *from, Part *to, Kerbal *courier) {
    if(from == nullptr || to == nullptr || from == to
       || courier == nullptr || courier->parts.empty()) {
        return false;
    }
    Part *suit = courier->parts[0];
    if(from != suit && to != suit) { return false; }
    Part *remote = from == suit ? to : from;
    if(!kerbalInRange(courier, remote)) { return false; }
    if(from->experiments.empty()) { return false; }
    return to->canReceive() && to->canHold(from->experiments[0]);
}

bool Game::canBoard(Kerbal *courier, Vehicle *ship, size_t part) {
    if(courier == nullptr || ship == nullptr || part >= ship->parts.size()) {
        return false;
    }
    Part *cap = ship->parts[part];
    if(cap->def == nullptr || cap->def->crew_capacity <= 0) { return false; }
    if((int)cap->seatCount() >= cap->def->crew_capacity) { return false; }
    return kerbalInRange(courier, cap);
}

/* Put the person in `suit`'s seat onto the surface beside its capsule. This
   MINTS the Kerbal vehicle: the suit Part leaves the capsule's seat and becomes
   the vehicle's one part, keeping its uid, fuel and pockets. */
void Game::kerbalEVA(Part *suit) {
    if(suit == nullptr || !suit->isContainedPerson()) {
        toast("EVA: no seat occupant");
        return;
    }
    Part *capPart = suit->container;
    Vehicle *ship = capPart->owner;
    const PartDef *capDef = capPart->def;
    const std::string who = seatName(suit);

    /* The spawn pose (#1073): HOLDING the capsule's hatch ladder at its top
       end -- one rule for landed and space, the ladder holds the suit, no
       more rim-height drop. The side is ship-fixed (the ladder's azimuth),
       not the old world-axis tangent. Computed BEFORE the seat is emptied,
       because it reads the capsule's live pose. A capsule def with no ladder
       (a custom def) falls back to the old beside-the-capsule placement
       below, whose branch is the ship's GROUNDED state, not its frame's
       rotation: zero velocity in a rotating frame is co-rotating free fall. */
    const glm::dvec3 capCom = ship->partPos(capPart);
    const glm::dvec3 capVel = ship->partVel(capPart);
    glm::dvec3 hatchPos(0.0);
    glm::dmat3 hatchRot(1.0);
    const bool onLadder = Kerbal::hatchPose(capPart, suit->def, hatchPos, hatchRot);
    /* In a platform bubble the deck is the ground: local +Z up, deck top at
       z=0 (#850). normalize(capCom) would point from the BUILDING, and the
       terrain radius below would place the walker a planet away. */
    const bool onDeck = ship->frame->building != nullptr
                     && ship->frame->building->air;
    const glm::dvec3 upDir = onDeck ? glm::dvec3(0.0, 0.0, 1.0)
                                    : glm::normalize(capCom);
    const glm::dvec3 refs[3] = { {1,0,0}, {0,1,0}, {0,0,1} };
    int best = 0;
    for(int i = 1; i < 3; i++) {
        if(fabs(glm::dot(refs[i], upDir)) < fabs(glm::dot(refs[best], upDir))) { best = i; }
    }
    const glm::dvec3 tangent =
        glm::normalize(refs[best] - glm::dot(refs[best], upDir) * upDir);
    const glm::dvec3 right = glm::cross(tangent, upDir);
    const glm::dmat3 orient = glm::dmat3(right, tangent, upDir);
    const double offset = capDef->radius + 2.0;

    /* Empty the seat: the suit stops being held, and the capsule loses the
       mass (checkPartInvariants holds on both sides of this). The suit keeps
       its owned KerbalProfile -- identity travels with the person. */
    if(capPart->removeSeat(suit) == nullptr) {
        toast("EVA: seat not on this capsule");
        return;
    }
    ship->rebuildCompound();

    // Mint the walker around the suit it just left. No name copy: the suit's
    // profile owns the spelling (eva.h: Kerbal::displayName).
    Kerbal *k = new Kerbal;
    /* The walker's own def, not the seat's: a crew entry writes defPath (a SHIP
       def) while a seat writes a catalog part name (SavePart::part). Both resolve
       to the same one-part kerbal def, which is what buildKerbalFromSave now
       requires of this path. */
    k->defPath = kKerbalShipDef;
    k->home = ship->home;
    k->scenario = ship->scenario;
    k->m_parent = ship->m_parent;
    k->sun = sun;
    k->frame = ship->frame;
    k->setRoot(suit);      // parts list is the ownership list (part.h)
    /* setRoot re-points the suit only. Its pockets were wired with the SEAT's
       vehicle as their Part::owner, and dropItem / addToContainer both resolve a
       carrier through that pointer -- leave them at the ship and dropping a
       picked-up crate spawns it at the capsule the person just left. */
    inventorySetOwner(suit, k);
    /* finalize, NOT init: init re-seeds tanks, and this suit may be partly
       burned. finalize builds the hull (rebuildCompound) and the fuel groups. */
    k->finalize();

    if(onLadder) {
        k->placeShipAtCom(hatchPos, hatchRot);
        k->setVelocity(capVel);   // co-moving with the hatch (~0 when landed)
        k->restoreLadder(capPart->uid);
    } else if(ship->isGrounded()) {
        if(onDeck) {
            /* Beside the capsule at its own height -- the pad semantics: the
               walker steps out of the hatch, not down to the deck, and falls
               to the deck like any EVA from a tall stack (#850). */
            const double floorZ = capCom.z - capDef->height / 2.0;
            k->placeShipAtCom(glm::dvec3(capCom.x, capCom.y, floorZ + k->restAlt())
                              + tangent * offset, orient);
        } else {
            const double floorR = std::max(glm::length(capCom) - capDef->height / 2.0,
                (double)ship->m_parent->GetTerrainHeight(glm::vec3(upDir)));
            k->placeShipAtCom(upDir * (floorR + k->restAlt()) + tangent * offset, orient);
        }
        k->setVelocity(glm::dvec3(0.0));
    } else {
        k->placeShipAtCom(capCom + tangent * offset, orient);
        k->setVelocity(capVel);   // co-moving beside the ship
    }
    // Re-home and join the list: starts the flight journal.
    k->setSoi(ship->frame, time);
    vehicles.push_back(k);
    k->enterWorld();

    kerbal = k;
    lastShip = ship;
    select_vehicle(k);
    /* select_vehicle PARKS the ship it switches away from, and a grip on a
       railed hull clears on the first resolution -- the kerbal would fall off
       the ladder it just spawned holding (#1073). Wake it back up (the
       proximity pass's own sequence, and leaveRails re-homes it in the same
       breath); from here the pass keeps it live, the kerbal being right beside
       it. A no-ladder fallback EVA parks as before.
       This is the one wake that does NOT bound the warp itself: the
       select_vehicle above already dropped it to 10x, so the hull this wakes
       into is off rails warp before the wake happens. Nothing enforces that
       ordering, so it is stated here rather than left to be rediscovered. */
    if(onLadder) {
        ship->leaveRails(time);
    }
    toast("EVA: %s", who.c_str());
    /* Log the capsule's slot in the ship's part list (e2e pins "part 0"). */
    int capIdx = 0;
    for(size_t i = 0; i < ship->parts.size(); i++) {
        if(ship->parts[i] == capPart) { capIdx = (int)i; break; }
    }
    printf("[crew] t=%.1f EVA: '%s' out of '%s' part %d\n",
           time, who.c_str(), ship->displayName().c_str(), capIdx);
}

/* Put a free kerbal `k` into the capsule (ship, part): the Kerbal vehicle is
   DELETED and its suit Part becomes a seat occupant (part.h). The suit keeps
   its uid, fuel and pockets, so a part selection pointing at it stays valid. */
void Game::kerbalBoard(Kerbal *k, Vehicle *ship, size_t part) {
    if(part >= ship->parts.size()) { return; }
    /* A kerbal cannot board itself. The capsule guard below already refuses it
       (a suit is not a capsule), but the delete further down would otherwise
       leave a capsule containing its own pointer -- effectiveMass recursing
       forever is not a failure mode worth depending on a def never changing. */
    if(ship == k) { return; }
    Part *capPart = ship->parts[part];
    /* Reach is decided by canBoard, which the Board button asks first. It is not
       re-checked here and the refusals below are not a substitute for it:
       boarding something out of reach is the state the gate exists to prevent, so
       say so loudly rather than inventing a teleport. */
    assert(kerbalInRange(k, capPart));
    const PartDef *capDef = capPart->def;
    if(capDef->crew_capacity <= 0) {
        toast("Board: part %zu is not a capsule", part);
        return;
    }
    if(capPart->seatCount() >= capDef->crew_capacity) {
        toast("Board: capsule full (%d)", capDef->crew_capacity);
        return;
    }
    Part *suit = k->parts.empty() ? nullptr : k->parts[0];
    if(suit == nullptr) { return; }
    /* A walker IS its suit: one Part. The delete below clears the parts list
       first so ~Vehicle does not free the suit, so anything else in there would
       leak silently. */
    assert(k->parts.size() == 1);
    const std::string who = k->displayName();
    const bool wasActive = (this->ship == k);
    /* The suit outlives the vehicle. Retire FIRST, while parts[0] still names
       the person: retire's own log and a dropped transfer target both read
       displayName(). The free waits for the next frame's sweep, so taking the
       suit off the parts list afterwards is still early enough to keep
       ~Vehicle from freeing it. */
    retire(k);
    k->parts.clear();

    /* Park the suit as a seat occupant (part.h). `owner` is the vehicle the
       capsule sits on. Identity (Part::kerbal) stays on the suit. */
    // Capacity was checked above; a failure here is a bug, not a recoverable state.
    assert(capPart->addSeat(suit));
    /* The suit AND whatever its pockets hold now ride the ship: a walker picks
       items up with itself as their Part::owner, so leaving that pointer at the
       deleted Kerbal is a dangling Vehicle* in the containment tree -- the same
       edge absorbShip / extractSubtreeAsShip walk recursively. */
    inventorySetOwner(suit, ship);
    // Rebuild so the next physics step sees the heavier ship.
    ship->rebuildCompound();
    toast("Board: %s -> %s", who.c_str(), ship->displayName().c_str());
    printf("[crew] t=%.1f Board: '%s' into '%s' part %zu\n",
           time, who.c_str(), ship->displayName().c_str(), part);

    // The kerbal is no longer controllable: hand control to the ship it entered.
    if(wasActive) {
        lastShip = ship;
        select_vehicle(ship);
    }
}

/* Drop an inventory item -- it becomes a free 1-part ship. */
Vehicle *Game::dropItem(Part *item) {
    if(item == nullptr || item->container == nullptr) { return nullptr; }
    Vehicle *carrier = item->container->owner;
    if(carrier == nullptr) { return nullptr; }
    /* A parked carrier's hull state is stale: the item would spawn in
       collision or with the wrong velocity. Only a live carrier can shed. */
    if(carrier->onRails) {
        toast("Drop: %s is parked", carrier->displayName().c_str());
        return nullptr;
    }

    // Item pose = container pose; rigid velocity v + w x r.
    glm::dvec3 itemPos; glm::dmat3 itemRot;
    carrier->partWorldPose(item->container, itemPos, itemRot);
    const glm::dvec3 com = carrier->comPos();
    const glm::dvec3 v = GetVelocity(carrier->hull)
                       + glm::cross(GetAngVelocity(carrier->hull),
                                   itemPos - com);

    /* The seat guard (inventory.cpp): a person held by a capsule cannot be
       shed as cargo, and spawning it as a 1-part ship while the capsule still
       owns it would free the suit twice. */
    if(!inventoryRemove(item)) { return nullptr; }

    Vehicle *nv = new Vehicle();
    // The part label is the same for every crate of a kind, so two drops of one
    // part type would land in the ship list under one indistinguishable name.
    nv->name = dedupVehicleName(vehicles, item->def->label(), &roster);
    nv->defPath = "";
    nv->setSoi(carrier->frame, time);   // journal starts at the drop
    vehicles.push_back(nv);
    nv->home = carrier->home;
    nv->sun = carrier->sun;
    nv->parts.push_back(item);
    // The whole inventory subtree (a crate in a crate) rides the new ship.
    inventorySetOwner(item, nv);
    nv->finalize();
    nv->placeShip(itemPos, itemRot);
    nv->setVelocity(v);
    SetAngVelocity(nv->hull, GetAngVelocity(carrier->hull));
    nv->enterWorld();
    // The carrier's compound still carries the item's mass + inertia.
    carrier->rebuildCompound();
    toast("Dropped %s", item->def->name.c_str());
    return nv;
}

/* Pick up a dropped item -- re-parent it into the container. */
bool Game::pickUpItem(Vehicle *itemShip, Part *dest) {
    if(itemShip == nullptr || dest == nullptr) { return false; }
    if(itemShip->parts.size() != 1) { return false; }
    /* A walking kerbal is a person, not a crate. Its suit is a kerbal-type
       Part, and addToContainer takes anything with a null container -- so the
       stow would succeed and checkContainmentTree would then refuse the ship
       ("a person is not cargo"), which rebuildCompound asserts on. */
    if(itemShip->isEva()) {
        toast("Pick up: %s is a crew member, not cargo", itemShip->displayName().c_str());
        return false;
    }
    /* A crewed ship is not cargo: the capsule owns its seat occupants, and the
       suit part would dangle in the destination container. */
    if(firstVehicleSeat(itemShip) != nullptr) {
        toast("Pick up: %s has crew aboard -- EVA them out first",
              itemShip->displayName().c_str());
        return false;
    }
    Part *item = itemShip->parts[0];
    if(!dest->isContainer()) { return false; }

    if(!inventoryAdd(item, dest)) {
        toast("Pick up: %s is full", dest->def->name.c_str());
        return false;
    }

    /* Clear itemShip->parts BEFORE the retire: ~Vehicle deletes its parts, and
       the item is already owned by dest -- leaving it in double-frees. */
    if(ship == itemShip) { ship->releaseControl(); }
    itemShip->parts.clear();
    retire(itemShip);
    // The carrier's compound gains the item's mass.
    if(dest->owner != nullptr) { dest->owner->rebuildCompound(); }
    toast("Picked up %s", item->def->name.c_str());
    return true;
}

/* V: toggle EVA. From a ship: put its first seat occupant out and take control;
   from the kerbal: hand control back to the ship the player came from. */
void Game::toggle_eva() {
    if(ship == nullptr) {
        // Orbit-view state: no ship, hence no kerbal, to EVA.
        toast("EVA: no active ship");
        return;
    }
    if(ship->isEva()) {
        if(lastShip != nullptr && !lastShip->isEva()) {
            select_vehicle(lastShip);
        } else {
            toast("EVA: no ship to return to");
        }
        return;
    }
    Part *suit = firstVehicleSeat(ship);
    if(suit == nullptr) {
        toast("EVA: no crew aboard %s", ship->displayName().c_str());
        return;
    }
    kerbalEVA(suit);
}

/* Enter rails warp: park every ship. Refuses -- keeping the current accel --
   if any ship is in the air (drag and the ground need physics). A suborbital
   arc in vacuum is allowed; railsTick stops it where it reaches the air. */
bool Game::enter_rails_warp() {
    for(auto *s : vehicles) {
        if(!s->canRail()) {
            printf("Rails warp refused: '%s' %s (warp stays %d)\n",
                   s->displayName().c_str(), railRefusalReason(s), time_accel);
            toast("Rails warp refused: '%s' %s",
                  s->displayName().c_str(), railRefusalReason(s));
            return false;
        }
    }
    for(auto *s : vehicles) { s->goOnRails(); }
    // On rails the engines are off: clear the latch so it can't re-engage
    // on the way out.
    thrust_latched = false;
    return true;
}

void Game::syncWorldFrame() {
    if(ship == nullptr || ship->frame == nullptr) { return; }
    if(ship->frame == worldFrame) { return; }
    worldFrame = ship->frame;
    /* Every body's static content moves to the new world frame -- including
       bodies far from the ship: their (few, camera-gated) collision leaves
       must sit in the same coordinates as everything else in the one world. */
    for(TerrainBody *b : sys.bodies) {
        b->setWorldFrame(worldFrame);
    }
}

void Game::driveBuildingPoses() {
    for(TerrainBody *b : sys.bodies) {
        for(StaticBuilding *p : b->pads) {
            if(p->driven()) { p->tickPose(time); }
        }
    }
}

void Game::gateBuildingColliders() {
    /* Immovable scenery the rest of the time: this is what keeps a city of
       them affordable. ANY live ship, not just the active one -- a ship
       beside a platform that is not (yet) railed must not lose its deck when
       the player switches away. The active ship counts even on rails (it
       wakes in place); other railed ships need no collider: a frozen park
       rides its building's frame, not the deck (#850). */
    for(TerrainBody *b : sys.bodies) {
        for(StaticBuilding *p : b->pads) {
            if(!p->driven()) { continue; }
            double d = std::numeric_limits<double>::infinity();
            for(Vehicle *s : vehicles) {
                if(s->onRails && s != ship) { continue; }
                glm::dvec3 sp, sv;
                s->comStateIn(p->poseFrame(), sp, sv);
                d = std::min(d, glm::length(sp - p->posePos));
            }
            if(!p->live && d < args.prox_fly_on) {
                /* Pose BEFORE adding: a live deck sits at its bubble origin,
                   and Bullet's broadphase proxy is built from the transform
                   at add time -- a teleport after the add stays invisible to
                   rays until the first sim step (#850). */
                p->live = true;
                p->tickPose(time);
                AddPhysicsBody(p->body);
            } else if(p->live && d > args.prox_fly_off) {
                RemoveBody(p->body);
                p->live = false;
            }
        }
    }
}

bool Game::anySuitHangsOn(const Vehicle *v) const {
    for(Vehicle *x : vehicles) {
        if(x == v || !x->isEva()) { continue; }
        if(static_cast<const Kerbal *>(x)->gripsLadderOf(v)) { return true; }
    }
    return false;
}

const char *Game::railRefusalReason(const Vehicle *v) const {
    /* Phrase, not a sentence: both call sites wrap it in "Rails warp refused:
       '%s' %s". A suit that refuses because of its grip says so; everything else
       that canRail() refuses is airborne inside an air, which is what the line
       has always said. */
    if(v->isEva() && static_cast<const Kerbal *>(v)->ladderGrip() != 0) {
        return "is on a ladder";
    }
    return "is in the atmosphere";
}

/* Proximity: keep the ships near the active one live, park the rest. The
   ground/fly regime comes from inTerrainBand(), not isGrounded(): its speed
   term would flip a still-settling lander to the wide in-air radii. */
void Game::updateProximity() {
    Vehicle *a = ship;
    if(a == nullptr) { return; }

    const bool grounded = a->inTerrainBand();
    const double r_on  = grounded ? args.prox_ground_on  : args.prox_fly_on;
    const double r_off = grounded ? args.prox_ground_off : args.prox_fly_off;

    // Waking a ship re-homes it but never moves it between containers, so the
    // live list is safe to walk here.
    bool any_engaged = false;
    /* #937: engaged is not the same as approaching. An airborne stage can NEVER
       be parked -- canRail() is isGrounded() || !inAtmosphere() -- so a dropped
       booster keeps `any_engaged` true for the rest of the flight at any
       distance, and a warp policy keyed on that is a warp policy that never
       lifts. This flag is the one that means something to the player: a live
       neighbour INSIDE the engage radius and closing faster than
       --prox-close-v. A stage leaves with the parent's rigid velocity
       (extractSubtreeAsShip, vehicle.cpp:5477 -- there is no separation
       impulse), so a press reads ~0 m/s here and never trips the cap. */
    bool bearing_down = false;
    /* One record per neighbour for this tick (#943): the snapshot below and
       cullFarDebris() both read these instead of walking the frame chain again. */
    prox_.clear();
    prox_.reserve(vehicles.size());
    for(auto *s : vehicles) {
        if(s == a) { continue; }
        double d, rate;
        a->gapTo(s, d, rate);
        if(s->onRails && r_on > 0.0 && d < r_on) {
            s->releaseControl();   // no armed commands once it's live
            /* leaveRails re-expresses the woken ship itself, against the
               transforms that are still at last tick's epoch (this runs before
               UpdateOrbitRails); deferring the hop would rotate a stale rail_pos
               (#1250). The hop drops it into the SOI's rotating frame only INSIDE
               the atmosphere shell -- above the shell the rotating frame's SOI
               ends and the ship stays inertial. */
            s->leaveRails(time);
            /* A woken suit also loses its last armed law (#215): releaseControl is a
               Vehicle method and knows nothing about walkDir/mode/grounded, and
               tick.cpp's per-tick disarm pass already walked past this hull while it was
               on rails, so without this the substeps later in THIS tick would run it. */
            if(s->isEva()) { static_cast<Kerbal *>(s)->disarm(vehicles); }
            if(args.prox_log) { printf("[prox] t=%.3f %s ENGAGED at %.1f m (< %.1f m, %s)\n",
                                       time, s->displayName().c_str(), d, r_on,
                                       grounded ? "ground" : "fly"); }
        } else if(!s->onRails && d > r_off && !anySuitHangsOn(s)) {
            /* The distance is centre-to-centre (gapTo), so a hull longer than the
               release radius reads FAR while a suit is on it: heavy_asp on a pad
               measured 20.2 m with a kerbal on its top-hatch ladder, parked, and
               resolveLadder() dropped the grip -- 33.88 m down to 22.19 m, on her
               own stage (#1162). A hung-on hull stays live; the next tick parks it
               once the suit is off. */
            /* Only say RELEASED when it really parked. An airborne hull fails
               canRail() (#937), so this branch used to print a release on every
               tick for a dropped stage that would never park -- hundreds of
               identical lines, and a log that contradicted the state the
               snapshot below prints. Silence is enough: the snapshot lists the
               neighbour, and #939's cull ends the argument at --cull-radius. */
            if(s->goOnRails() && args.prox_log) {
                printf("[prox] t=%.3f %s RELEASED at %.1f m (> %.1f m, %s)\n",
                       time, s->displayName().c_str(), d, r_off,
                       grounded ? "ground" : "fly");
            }
        }
        if(!s->onRails) {
            any_engaged = true;
            /* < 0 is the sentinel ("any neighbour inside the radius"), NOT a
               speed: writing this as rate < -prox_close_v with a negative dial
               turns it into a window that also matches a neighbour RECEDING at
               up to |prox_close_v|. 0 stays "closing at all". */
            if(d < r_on && (args.prox_close_v < 0.0 || rate < -args.prox_close_v)) {
                bearing_down = true;
            }
        }
        /* Recorded after the decisions above, so onRails is the state this pass
           left the neighbour in (it may have just woken or parked). */
        prox_.push_back({s, d, rate, s->onRails});
    }
    prox_stamp_ = time;

    if(any_engaged && a->onRails) {
        a->leaveRails(time);   // the hop rides with it: same epoch as the neighbour wake
        /* As at the neighbour wake above: this happens AFTER tick.cpp's disarm pass and
           AFTER this tick's arm, so the substeps that follow would run whatever law the
           suit wore on the rails (#215). Next tick arms it properly from the live pose. */
        if(a->isEva()) { static_cast<Kerbal *>(a)->disarm(vehicles); }
        if(args.prox_log) { printf("[prox] t=%.3f active %s WOKEN from rails\n",
                                   time, a->displayName().c_str()); }
    }
    /* The cap must land BELOW kRailsWarp. This pass has just taken the engaged
       hulls OFF the rails, and tick.cpp's rails-warp branch steps conics only
       (railAdvance() answers RailEndNone for an off-rails hull), so an off-rails
       hull at rails warp gets no gravity, no forces and no integration at all:
       it freezes wherever it stands while the clock keeps running. Measured on
       two pad ships with --prox-warp 20 --time-accel 20: 40 s of sim, [surfinfo]
       lat/lon unchanged to the last digit. Other leaveRails() callers drop the
       warp past the rails boundary themselves -- select_vehicle, stage, undock;
       the list is not exhaustive and kerbalEVA rides select_vehicle's clamp --
       this one owns the boundary. --prox-warp has no validator, so a negative
       value would also reverse the sim clock; clamp that to a pause. */
    double cap = args.prox_warp;
    if(cap >= (double)kRailsWarp) { cap = (double)(kRailsWarp - 1); }
    if(cap < 0.0) { cap = 0.0; }
    /* Two floors, and only one of them is a policy (#937).
       The rails floor is physics bookkeeping: while any hull is live the clock
       cannot sit at rails warp, whatever the neighbour is doing, because that
       branch integrates conics only -- the measurement above. The --prox-warp
       floor is the player's dial, and it belongs to an APPROACH: a live
       neighbour inside the engage radius and closing faster than
       --prox-close-v. Keying it on mere liveness cost the player their warp for
       the rest of a Kerbin ascent, because an airborne stage cannot be parked
       (canRail) and so holds the pass engaged forever at any distance. It also
       over-reached: rails warp is already refused while any hull is airborne
       (enter_rails_warp), so inside an atmosphere the cap was not defending the
       rails boundary at all -- it was confiscating the 10x physics rung, the
       only warp available there. Docking is not a casualty: capture is gated at
       kDockMaxV = 0.15 m/s inside a capture distance of centimetres (#1152),
       nowhere near this gate. */
    const double rails_floor = (double)(kRailsWarp - 1);
    if(!bearing_down && cap < rails_floor) { cap = rails_floor; }
    if(any_engaged && time_accel > cap) {
        time_accel = cap;
        if(bearing_down) {
            toast("Close approach: time accel limited to %dx", (int)cap);
        } else {
            toast("A hull is live nearby: off the rails (%dx)", (int)cap);
        }
        if(args.prox_log) { printf("[prox] t=%.3f warp CAPPED to %g (%s)\n",
                                   time, cap,
                                   bearing_down ? "bearing down" : "rails floor"); }
    }

    if(args.prox_log) {
        /* Wall clock like every other throttled log: a SIM-clock stamp here
           floods at warp -- one tick crosses the 0.5s gate -- and goes quiet
           for the rest of a run once a load rewinds `time` under the stamp
           (#374). The snapshot still only runs while unpaused, because this is
           the proximity pass: unlike the tick.cpp logs, lifting the print out
           of the time_accel gate would mean lifting the pass with it. */
        if(logDue(kGateProxSnap, logClockMs(), orbit_log_interval_ms)) {
            printf("[prox] t=%.3f regime=%s r_on=%.0f r_off=%.0f close_v=%.1f\n",
                   time, grounded ? "ground" : "fly", r_on, r_off,
                   args.prox_close_v);
            for(const ProxNeighbour &n : prox_) {
                /* rate > 0 = pulling away, so a future report can say WHY the
                   clock moved rather than being asked (#937). alt= is the
                   neighbour's own height over the datum, geometric (not the aero
                   pass's lastDragAlt, which reads 0 with no air and goes stale on
                   a railed hull): #938 asks where a dropped stage ends up, and the
                   answer hinges on being airborne, which is exactly what
                   canRail() refuses to park. Worth one walk per PRINTED line, so it
                   stays here rather than riding on the record for every neighbour
                   every tick (#943). */
                const double alt = n.v->m_parent
                    ? glm::length(n.v->posInBodyRot(n.v->comPos()))
                          - n.v->m_parent->seaLevelRadius()
                    : 0.0;
                printf("[prox]   %s dist=%.1f m rate=%+.1f m/s alt=%.0f m %s\n",
                       n.v->displayName().c_str(), n.dist, n.rate, alt,
                       n.onRails ? "on-rails" : "LIVE");
            }
        }
    }
}

/* A hull in the air is the one thing the proximity pass can never park --
   canRail() is isGrounded() || !inAtmosphere() (vehicle.cpp:7224) -- so today a
   dropped booster stays a live, force-billed, silhouette-caching Vehicle for the
   rest of the session at ANY distance. #938 measured what that becomes: 18 km
   inside Kerbin and still falling, because Bullet's ground exists only where the
   camera asked for leaf patches. Cutting it loose is NOT the answer to that (see
   #938's residency proposal); this is about the other half -- nothing bounds how
   many hulls a session carries.

   The guards are ui_remove_vehicle's (game.cpp:2482, the manual verb) plus one
   the manual verb does not need: a walking kerbal, a hull with anyone aboard, a
   CREW-CAPABLE hull, or a hull tied to another by a seam is never cut loose, and
   neither is the active ship. Crew-capable matters because firstVehicleSeat
   answers "is anyone aboard", not "could anyone fly this": the capsule a player
   evacuated and means to come back for sails through that guard EMPTY. Today
   crew_capacity exists only on capsules (there are no probe cores, and #1211
   deleted the crewed fuselages), so "no seat anywhere in this hull" means pure
   hardware -- booster, tank, decoupler -- which is exactly the population #938
   measured. A GROUNDED
   hulk is kept on purpose: it parks frozen on the rails (cheap) and it is a
   landmark the player can fly back to. So the rule is "airborne, unflyable,
   worthless, and out of sight". */
void Game::cullFarDebris() {
    if(args.cull_radius <= 0.0 || ship == nullptr) { return; }
    /* The distance comes from this tick's proximity walk (#943): one frame walk
       per neighbour instead of a third one, and no more Vehicle::distanceTo --
       which is gapTo, so it used to pay for a range rate this pass throws away.
       tick.cpp runs the two passes back to back; asserted, because a stale record
       would cull on last tick's distance in silence. prox_ never holds the active
       ship, so that guard is gone with the walk. */
    assert(prox_stamp_ == time);
    std::vector<std::pair<Vehicle *, double>> loose;
    for(const ProxNeighbour &n : prox_) {
        Vehicle *v = n.v;
        if(v->isEva()) { continue; }
        if(firstVehicleSeat(v) != nullptr) { continue; }
        bool flyable_by_anyone = false;
        for(Part *p : v->parts) {
            if(p->def != nullptr && p->def->crew_capacity > 0) { flyable_by_anyone = true; break; }
        }
        if(flyable_by_anyone) { continue; }
        if(!v->seams.empty()) { continue; }
        if(v->canRail()) { continue; }   // parkable already: grounded, or vacuum
        /* And a hull a suit is hanging on is not debris either: this is the one
           verb left that can put a hull out of the world under a kerbal (the
           proximity pass and the ship switch ask #1162's guard, and
           ui_remove_vehicle refuses). The suit itself was skipped above. */
        if(anySuitHangsOn(v)) { continue; }
        if(n.dist <= args.cull_radius) { continue; }
        loose.push_back({v, n.dist});
    }
    /* Deleting a hull the player could see is a destructive verb, so it says so
       in the game and not only on stdout -- the same courtesy ui_remove_vehicle
       pays. One toast for the pass, not one per hull: a press can put four
       boosters past the radius on the same tick. And before the retire loop:
       retire() only frees on the frame's sweep, but a name read is not worth
       borrowing that lifetime. */
    if(loose.size() == 1) {
        toast("Cut loose '%s' -- %.0f km away and nothing left to fly it",
              loose[0].first->displayName().c_str(), loose[0].second / 1000.0);
    } else if(loose.size() > 1) {
        toast("Cut loose %d distant stages", (int)loose.size());
    }
    /* Retire AFTER the walk above: retire() erases from `vehicles`, which would
       void the iterators that walk is holding. */
    for(auto &[v, d] : loose) {
        const double alt = v->m_parent
            ? glm::length(v->posInBodyRot(v->comPos())) - v->m_parent->seaLevelRadius()
            : 0.0;
        printf("[cull] t=%.1f '%s' cut loose (d=%.0f m, alt=%.0f m, %zu parts)\n",
               time, v->displayName().c_str(), d, alt, v->parts.size());
        retire(v);
    }
}

/* Docking is INTENT-driven: the active ship mates only when the player has
   armed one of its own ports AND targeted a port on another ship. The intent
   is consumed on success, so an undock cannot immediately re-dock.

   The decision itself lives in Vehicle::dockSituation() (#1026), because the Docking
   window has to say the same thing the gate does; what stays here is what to DO with
   the answer, which is nothing a readout should ever do. */
void Game::updateDocking() {
    Vehicle *a = ship;
    if(a == nullptr || a->isEva()) { return; }
    const Vehicle::DockSit s = a->dockSituation();
    switch(s.why) {
        case Vehicle::DockSit::Go: break;
        /* A stale half of the intent is dropped, not waited out, so that a re-arm
           retries instead of the game holding a part that no longer exists. */
        case Vehicle::DockSit::TargetGone:
            /* #1062 found the route this branch was suspected of not having: it is not a
               hull death (Game::retire() clears the intent first, vehicle.cpp's "belt
               rather than the braces"), it is a STAGE PRESS ON THE OTHER HULL. Control
               over (Ship List), SPACE, and the targeted port leaves on the extracted
               vessel while the pilot's arm stays put -- so both target halves go here and
               the arm does not, pinned end to end by
               e2e/cases/flight/1062-stale-dock-target-leaves-with-the-port-it-aimed-at. */
            a->dockTargetShip = nullptr;
            a->dockTargetPort = nullptr;
            return;
        case Vehicle::DockSit::ArmGone:
            a->dockArmPort = nullptr;    // keep the target: a re-arm retries
            return;
        case Vehicle::DockSit::Mass: {
            /* #583's door. Drop the WHOLE intent, not just the arm: two hulls this
               heavy never fit, so re-arming would only toast once a tick.
               The one policy here with no end-to-end pin, because a running game cannot
               reach it. The door is arithmetic (vehicle.cpp's note on refuseDockWith): the
               sum of two getMass() doubles stops being one at ~1e308 kg EACH. A hull
               cannot get that heavy and stay in the world -- rebuildCompound() and
               refreshMassProps() assert the compound total AND its inertia diagonal and
               principal origin are finite (the #547 doors, vehicle.cpp:1634-1656, :1736),
               and an inertia diagonal weighs mass x r^2, so with metre-scale parts that
               abort bites around 1e306 kg, two orders below the sum this gate would have
               to overflow. btScalar is a DOUBLE here (btcommon.h turns
               BT_USE_DOUBLE_PRECISION on), so this is not a precision ceiling hiding the
               door: it is the same double, reached sooner by the r^2 factor.
               #1062 asked for the pin; tests/test_dock.cpp builds the overflowing pair out
               of hand-made Parts, where no Bullet compound has to hold it, and pins the
               sentence plus both ships intact. That is the only place the door can be
               exercised, and this comment is why -- so the next reader does not spend the
               hour I did. */
            const std::string bName = s.b->displayName();
            a->dockTargetShip = nullptr;
            a->dockTargetPort = nullptr;
            a->dockArmPort = nullptr;
            toast("%s", s.massWhy.c_str());
            printf("[dock] t=%.3f a=\"%s\" b=\"%s\" REFUSED: %s\n",
                   time, a->displayName().c_str(), bName.c_str(), s.massWhy.c_str());
            return;
        }
        /* Everything else is "not yet, and nothing to clean up": warp, frames, and
           the gates themselves. Listed one enumerator at a time rather than as a
           `default:`, because this is the switch that ACTS on the answer: a new Why
           should stop compiling here until someone decides what the gate does about
           it, rather than silently becoming a no-op. The Docking window (#1026) is
           where these get said out loud. */
        case Vehicle::DockSit::MyRails:
        case Vehicle::DockSit::NoArm:
        case Vehicle::DockSit::NoTarget:
        case Vehicle::DockSit::TargetRails:
        case Vehicle::DockSit::OtherFrame:
        case Vehicle::DockSit::Unmeasurable:
        case Vehicle::DockSit::Misaligned:
        case Vehicle::DockSit::TooWide:
        case Vehicle::DockSit::TooFast: return;
    }
    /* The mass door ran inside dockSituation, so the parts surgery below only happens
       on a pair whose totals still fit in one Body. */
    Vehicle *b = s.b;
    const std::string bName = b->displayName();
    Vehicle::DockSnap snap;
    a->absorbShip(b, s.arm, s.target, &snap);
    a->dockTargetShip = nullptr;   // the intent is consumed by the dock
    a->dockTargetPort = nullptr;   // (both halves: re-arm and re-target on
    a->dockArmPort = nullptr;      //  a redock)
    /* #1039: keep the verdict, because it has just stopped being askable. Go is the one
       answer the Docking window can never get by asking -- this is the only tick that
       answers it, the panel draws after the gate (#1040), and the next tick's answer is
       NoArm. Held by NAME: `b` is retired below, so there is nothing left to point at. */
    dock_go_a = a->displayName();
    dock_go_b = bName;
    dock_go_at = currentTime;      // wall clock, like a toast and like dock_next_read
    /* b's parts are already a's, so this frees the empty vessel -- and its hull
       leaves the Bullet world here, not at the sweep, or the ship that just
       swallowed it spends the next substep colliding with a ghost. */
    retire(b);
    toast("Docked with %s", bName.c_str());
    /* cap= is the gate's own capture distance for this pair (#1152), printed beside the
       gap it just let through: a case can then pin "the mate happened inside the distance
       the gate asked for" instead of matching digits of a gap that only stays at 0.0xx
       while the physics tick rate does.
       snap=/turn= are how far #1153's weld pulled the DONOR's mated port, so the correction
       the player sees is a number a case can pin rather than something to squint at in a
       screenshot. Neither is the size of the visible jump: the donor is rigid, so the far
       end of its stack swings by turn times its distance from the seam.
       postgap=/postkink= are a fresh dockRead of the two ports inside the merged hull. They
       are NOT an independent verdict on how good the mate was -- a snapped seam reads
       postgap=dockStandoff (0.000 with the shipped margins) and postkink=0.00 for ANY
       correct merge, because that is what the snap asks for. What they catch is the merge
       failing to deliver the motion it computed: the transform reaching B's parts but not
       all of them, one half of the pair written from a stale pose, the snap never applied.
       Both are needed, and each has a defect only it sees: translating without rotating
       leaves the two face CENTRES together (postgap at the standoff) with the seam still
       crooked; rotating without translating straightens the bores and keeps the air.
       postkink is the sum of each bore's deviation from the joining line, not the angle
       between the bores: a straight seam whose port centres sit off each other sideways
       would read nonzero as well, which is another mate that should not have happened.
       A pair whose port centres coincided has no line to measure either figure against, so
       both read -1. */
    const Vehicle::DockRead post = a->dockRead(s.arm, a, s.target);
    printf("[dock] t=%.3f a=\"%s\" b=\"%s\" d=%.3f m cap=%.3f m v=%.3f m/s "
           "snap=%.3f m turn=%.2f deg postgap=%.3f m postkink=%.2f deg\n",
           time, a->displayName().c_str(), bName.c_str(),
           s.read.faceGap, s.read.captureRange, s.read.relSpeed,
           snap.shift, snap.turn,
           post.measurable ? post.faceGap : -1.0,
           post.measurable ? (acosUnit(post.axisCosA) + acosUnit(post.axisCosB))
                             * 180.0 / std::numbers::pi : -1.0);
}

/* #1039: the Docking panel's question -- is this the hull that just mated, and with
   whom? Identity is the name rather than a pointer or a hull id, because the absorbed
   hull is gone and the survivor is the only half still in the world. dedupVehicleName()
   (vehicle.cpp) keeps live hulls and the roster mutually unique, so a name cannot point at
   two hulls here. Three things end the claim: the age bound below, a name that is not the
   survivor's, and an explicit drop -- undock() takes the pair apart again, and
   clearEphemeralState() tears the world down under it. A stage press does NOT: a dock seam
   is not a decoupler seam, so staging cannot un-mate this pair, and the claim stays true. */
bool Game::dockedJustNow(const Vehicle *a, std::string &mate) const {
    if(a == nullptr || dock_go_at < 0.0) { return false; }
    if(currentTime - dock_go_at > kDockGoLife) { return false; }
    if(a->displayName() != dock_go_a) { return false; }
    mate = dock_go_b;
    return true;
}

/* Undock: split the most recent seam off the active ship into its own vessel. */
void Game::undock() {
    Vehicle *a = ship;
    if(a == nullptr || a->isEva()) { return; }
    if(a->seams.empty()) {
        toast("Nothing docked to undock");
        return;
    }
    splitSeam(a, a->seams.back());
}

/* #1265: the docking port's own button. The player chose a JOINT by choosing a part, so
   the seam comes from the part rather than from seams.back(), and the hull that ends up
   owning the clicked part is the one to fly -- the near port leaves you where you were,
   the far one hands you the hull that just came off. */
bool Game::undockAt(Part *at) {
    Vehicle *a = at != nullptr ? at->owner : nullptr;
    if(a == nullptr || a->isEva()) { return false; }
    /* No toast for "not a seam": the port card only draws the button when seamAt answers,
       and nothing between that draw and this call can change the tree. The refusal is
       here because undockAt is a general entry point, not because a player can reach it. */
    const int k = a->seamAt(at);
    if(k < 0) { return false; }
    if(splitSeam(a, a->seams[size_t(k)]) == nullptr) { return false; }
    /* Part pointers survive the cut -- only their owner changes -- so this answers where
       the clicked port ended up without re-deriving which side of the seam it was on.
       select_vehicle is a no-op when the hull was already the active one. */
    select_vehicle(at->owner);
    return true;
}

/* The cut the key and the button share. */
Vehicle *Game::splitSeam(Vehicle *a, Vehicle::DockSeam seam) {
    // Undock needs the parts in the physics world: wake a railed ship first.
    if(a->onRails) {
        a->leaveRails(time);
        if(time_accel >= kRailsWarp) {
            time_accel = 1;
            toast("Undock: left the rails, warp 1x");
        }
    }
    /* The seam carries the partner's name, which another live vessel may already
       hold -- two ships docked to the same class, or the partner still flying as
       its own vessel. Undocking would then mint a second vehicle under one name,
       and every name-only readout (ship list, toasts, this line) can't tell them
       apart. */
    const std::string nm = dedupVehicleName(vehicles, seam.name, &roster);
    Vehicle *out = a->extractSubtreeAsShip(seam.root, nm, time);
    if(out == nullptr) {
        toast("Cannot undock");
        return nullptr;
    }
    vehicles.push_back(out);   // the split ship joins the list at the cut
    out->enterWorld();   // the split leaves world registration to the caller
    /* No seam pop here: extractSubtreeAsShip already drops a seam split across
       the cut, so popping would drop the WRONG one. */
    // Part windows address parts by index, which just shifted: drop them.
    dropPartWindowsFor(a);
    /* #1039: and the mate goes with the seam. The latch is a claim that these two hulls
       ARE joined, so a player who presses U has taken the claim back -- the review caught
       the window still reading GO (and the arrow naming the station as if it were the
       target) while both hulls sat apart. */
    dock_go_at = -1.0;
    toast("Undocked %s", out->displayName().c_str());

    printf("[undock] t=%.3f a=\"%s\" b=\"%s\"\n", time, a->displayName().c_str(),
           out->displayName().c_str());
    return out;
}

/* #1276: ground services. Two questions, asked in the order a player asks them
   -- are you down, and are you AT somewhere -- and each refusal names the one
   that failed, because a bare "cannot refuel" reads like a broken button. */
bool Game::refuelAtPad(Vehicle *v) {
    if(v == nullptr || v->isEva()) { return false; }
    if(!v->isGrounded()) {
        toast("%s is not landed", v->displayName().c_str());
        return false;
    }
    assert(v->m_parent != nullptr);   // isGrounded() says false with no body, so the gate above buys this
    /* A fill moves mass, so the hull has to be in the physics world: the same wake
       undock and stage ask for. A parked hull at high warp sits on rails, and a
       frozen hull keeps its rail pose -- refreshCompound() would move the Bullet
       body under it (refreshMassProps re-places it at the new solved COM) while
       writeRailPose() is not reached for a railFrozen hull, so it wakes with the
       two disagreeing. */
    if(v->onRails) {
        v->leaveRails(time);
        if(time_accel >= kRailsWarp) {
            time_accel = 1;
            toast("Refuel: left the rails, warp 1x");
        }
    }
    /* Which site, not merely whether the body has one: a hull can be landed on
       Kerbin 40 km from the strip, and the readout has to name the nearest.
       hsi::situation already asks "is that deck on this body, is it a deck with
       a horizon at all, how far to its nearest point" for the instruments, so
       borrow it rather than writing a second distance rule that can drift from
       the one on the HSI. Its why= also drops orbital decks, which are docking
       and have their own refuelling conversation (#1298). Recover asks one more
       question this one does not: Recover wants the HOME body, while a service
       deck services a hull wherever that deck happens to be (duna_pad is a pad). */
    StaticBuilding *best = nullptr;
    double bestD = kPadReachBand;
    for(StaticBuilding *p : v->m_parent->pads) {
        /* pads holds every authored building on the body, so the flags say
           which of them are service decks rather than scenery. */
        if(!p->hasFlag("VAB_LAUNCH_PAD") && !p->isRunway()) { continue; }
        const hsi::Read r = hsi::situation(v, p, time);
        if(r.why != hsi::Read::Measured && r.why != hsi::Read::AtDeck) { continue; }
        if(r.dist < bestD) { bestD = r.dist; best = p; }
    }
    if(best == nullptr) {
        toast("%s is not at a launch pad or runway", v->displayName().c_str());
        return false;
    }
    /* One rule for what "full" means: Part::fillTanks() is how a fresh hull and
       a fresh suit are seeded (#383), so the pad tops up exactly the fluids the
       hull was BUILT to carry -- rocket, mono, jet and EC -- instead of this
       function keeping its own list of which ones count as fuel. Deliberate:
       EC comes back too, since a dead battery on a runway is a hull that cannot
       do anything with the fuel it just got. What is NOT topped up is anything
       that is not the hull's own tank: a seated kerbal's suit, or a cargo
       pocket strapped on, keeps what its kerbal was carrying. */
    /* What the pad would put back, per resource: the sum of what each tank is
       MISSING. Asking before writing does two things. "Nothing to do" can refuse
       without touching the hull at all, and a tank sitting above its catalog
       ceiling -- which save.cpp lets a save keep on purpose, because a rebalanced
       parts file reaches old saves (#389) -- adds nothing to the sum instead of
       being truncated to capacity. A fill can never delete propellant. */
    double gain[(int)ResourceType::Num] = {};
    for(Part *p : v->parts) {
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            const double short_ = p->capacityOf(r) - p->resources.current[r];
            if(short_ > 0.0) { gain[r] += short_; }
        }
    }
    bool any = false;
    for(int r = 0; r < (int)ResourceType::Num; r++) {
        if(gain[r] > 0.0) { any = true; }
    }
    if(!any) {
        toast("Tanks already full at %s", best->display_name.c_str());
        return false;
    }
    for(Part *p : v->parts) {
        p->fillTanks();
    }
    /* Fuel has weight: without this the hull keeps flying on the Bullet mass it
       had before the fill until something else rebuilds the compound. */
    v->refreshCompound();
    std::string what;
    for(int r = 0; r < (int)ResourceType::Num; r++) {
        if(gain[r] <= 0.0) { continue; }
        if(!what.empty()) { what += ", "; }
        char buf[64];
        snprintf(buf, sizeof(buf), "%s +%.1f %s", resourceShort((ResourceType)r),
                 gain[r], resourceUnit((ResourceType)r));
        what += buf;
    }
    toast("Refuelled at %s", best->display_name.c_str());
    printf("[refuel] t=%.3f ship=\"%s\" site=\"%s\" dist=%.0f m %s\n", time,
           v->displayName().c_str(), best->display_name.c_str(), bestD,
           what.c_str());
    return true;
}

/* Stage: fire the active stage's decouplers. Each decoupler's child-side
   subtree comes off as a SEPARATE ship (extractSubtreeAsShip, not a delete)
   and joins the vehicle list. Decouplers fire shallowest-first. */
Game::StageOutcome Game::stageVehicle(Vehicle *a) {
    using Out = StageOutcome;
    if(a == nullptr || a->isEva()) { return Out::NoHull; }
    const int st = a->activeStage();

    // Staging needs the parts in the physics world: wake a railed ship first.
    if(a->onRails) {
        a->leaveRails(time);
        if(time_accel >= kRailsWarp) {
            time_accel = 1;
            toast("Staging: left the rails, warp 1x");
        }
    }

    /* Refuse if any dropped part carries a crewed capsule -- crew are locked
       to the vessel. */
    const std::vector<Part *> dropped = a->droppedPartsAtStage(st);
    bool crewOnStage = false;
    for(Part *p : dropped) {
        if(p->def == nullptr || p->def->crew_capacity <= 0) { continue; }
        if(p->seatCount() > 0) { crewOnStage = true; }
    }
    if(crewOnStage) {
        printf("Stage: refused -- crew aboard the capsule (EVA them first)\n");
        toast("Cannot stage -- EVA the capsule's crew out first");
        return Out::CrewRefused;
    }

    /* Chutes deploy BEFORE the decoupler extractions, while every part is
       still on this ship, so a chute riding a subtree about to drop deploys
       with it. One-shot. */
    const int chutes = a->deployChutes(st);
    if(chutes > 0) {
        printf("[chute] t=%.1fs deployed %d chute(s) on stage %d\n",
               time, chutes, st);
        toast("Chute deployed (%d)", chutes);
    }

    /* The decouplers on this stage (roots of the dropped subtrees), shallowest-first
       and tied depths in build order -- the order they come out of here is the order
       the split ships get named and listed, so it has to be reproducible (#540). */
    const std::vector<Part *> decs = a->stagedDecouplers(st);
    int ships = 0, parts = 0;
    /* A decoupler whose side turned out to be the whole ship, named. A ship has one root
       part, so at most one decoupler per press gets here. Kept as a separate flag rather
       than testing the label for emptiness: the loader lets a part def have no name
       (shipdef.cpp:310), and a nameless def must not erase the refusal. */
    bool refused = false;
    std::string refusedPart;
    if(!decs.empty()) {
        /* De-dup a name against the live vehicles: first keeps the bare name,
           later get #2, #3. One rule for every ship-naming site (this one was
           a verbatim copy of it as a lambda, which is how the others drifted). */

        for(Part *d : decs) {
            // Name: the parent ship's name, qualified by the decoupler part.
            std::string base = a->displayName();
            const std::string qual = d->def->label();
            if(!qual.empty()) { base += " " + qual; }
            // A one-shot "slam" as the part separates; 0.4 sits it with the
            // engine hum (a transient reads louder than a steady loop).
            const std::string nm = dedupVehicleName(vehicles, base, &roster);
            Vehicle *out = a->extractSubtreeAsShip(d, nm, time);
            if(out != nullptr) {
                vehicles.push_back(out);       // the split subtree is its own vessel
                audio.playOnce("res/audio/qubodup-crash.wav", 0.4f);
                out->enterWorld();
                ships++;
                parts += (int)out->parts.size();
                continue;
            }
            /* Read the refusal off the extract instead of answering the same question
               twice. An earlier version of this press asked a splitBlockReason() predicate
               first, which put the whole-ship rule behind two owners -- the extract counts
               the subtree it walked, the predicate guessed from one parent edge -- and the
               guess bought nothing, because dedupVehicleName only reads the roster, so a
               refused split reserves no name.
               Membership is what tells the two refusals apart. Gone from `a`: an earlier
               extract in this same press carried the part off inside an outer decoupler's
               cut -- ordinary, exactly what #540's outer-first order expects, so say
               nothing. Still aboard: the extract counted every part of this ship in this
               part's subtree, so no part of this ship is outside it, which puts this part
               at the root (vehicle.cpp asserts the parent chain is acyclic, and that is
               what makes the step sound). This is the refusal a player can act on. */
            if(std::find(a->parts.begin(), a->parts.end(), d) == a->parts.end()) {
                continue;
            }
            refused = true;
            refusedPart = qual;
        }
    }
    /* Step the counter on every press, even a decoupler-less stage: a stage
       number with no decoupler must not wedge the lower ones out of reach. */
    a->advanceStage();
    /* Not "out of stages": name the part and say what is wrong with it. The log line
       scrolls, so the toast repeats the part -- the toast is the half a player reads. */
    auto refuseNote = [&]() {
        const std::string what = refusedPart.empty() ? std::string("(unnamed part)")
                                                    : refusedPart;
        printf("Stage: %s on stage %d cannot separate -- it is this ship's root part, "
               "so its side is the whole ship; now on stage %d of %d\n",
               what.c_str(), st, a->activeStage(), a->numStages());
        toast("Stage %d cannot separate -- %s is this ship's root part", st,
              what.c_str());
    };
    if(ships > 0) {
        // Part windows index parts, which just shifted: drop them.
        dropPartWindowsFor(a);
        printf("Stage: dropped %d ship(s) / %d part(s); now on stage %d of %d\n",
               ships, parts, a->activeStage(), a->numStages());
        toast("Staged -- dropped %d ship(s)", ships);
        if(refused) { refuseNote(); }   // a partial press still says which
        return Out::Staged;
    }
    if(refused) { refuseNote(); return Out::RootRefused; }
    printf("Stage: nothing left to separate\n");
    /* Not a hang and not a failure: the counter stepped, so the lower stages are
       no further away than they were (#545 is the case where a fired decoupler is
       still listed and this keeps happening). A law that asked has its answer. */
    return Out::NothingSeparated;
}

/* The player's key: the active hull, and the outcome folded back into the
   prints and toasts stageVehicle already makes. */
void Game::stage() { stageVehicle(ship); }

const char *Game::stageOutcomeName(Game::StageOutcome o) {
    switch(o) {
        case StageOutcome::Staged:           return "staged";
        case StageOutcome::NothingSeparated: return "nothing separated";
        case StageOutcome::RootRefused:      return "refused (root seam)";
        case StageOutcome::CrewRefused:      return "refused (crew aboard)";
        case StageOutcome::NoHull:           return "no hull";
    }
    return "?";
}

/* Remove a ship + its bookkeeping. Refuses to remove the last ship. If it was
   active, control hands off to the next ship in spawn order. */
bool Game::ui_remove_vehicle(Vehicle *v) {
    if(v == nullptr) { return false; }
    if(vehicles.size() <= 1) {
        printf("Refusing to remove the last ship\n");
        return false;
    }
    /* Neither a crewed ship nor a person can be removed here: a seat occupant
       is owned by its capsule and would be deleted along with it (part.h), and
       a walking kerbal is not a vessel to discard. */
    if(v->isEva()) {
        // A walking kerbal is a vehicle and passes both tests below.
        toast("Cannot remove %s -- a crew member can't be deleted",
              v->displayName().c_str());
        return false;
    }
    if(firstVehicleSeat(v) != nullptr) {
        toast("Cannot remove %s -- EVA its crew out first", v->displayName().c_str());
        return false;
    }
    /* A hull with a kerbal hanging on its ladder is crewed in every way that
       matters: deleting it leaves her in mid-air with a dead grip (resolveLadder
       #1073), which is #1162's fall reached through the Ship List's x instead of
       through the proximity pass. */
    if(anySuitHangsOn(v)) {
        toast("Cannot remove %s -- a kerbal is hanging on its ladder",
              v->displayName().c_str());
        return false;
    }
    const bool wasActive = (v == ship);
    const std::string removedName = v->displayName();
    if(wasActive) { v->releaseControl(); }

    /* Pick the successor BEFORE the erase, while the order is still intact: the
       next entry, wrapping past the end back to the previous one. */
    Vehicle *next = nullptr;
    if(wasActive) {
        const auto at = std::find(vehicles.begin(), vehicles.end(), v);
        if(at != vehicles.end()) {
            next = (at + 1 != vehicles.end()) ? *(at + 1) : *(at - 1);
        }
    }

    retire(v);

    if(wasActive) {
        if(next != nullptr) {
            next->leaveRails(time);
            ship = next;
            /* The latch is per-active-ship and this handoff does not go through
               select_vehicle (dropVehicleRefs already nulled `ship`), so it has
               to clear its own: a successor inheriting it ignites on the next
               tick with nobody holding thrust. The recorder ring (#972) is the
               same shape for the same reason -- the removed hull's samples are
               not the successor's flight, its four loss channels restart at zero,
               and nothing guarantees the join is also a stg=/seams= change, so
               the graph would draw a cliff nobody flew with no chapter mark on
               it. This is the one active-hull handoff select_vehicle does not
               cover. */
            thrust_latched = false;
            rec.ring.clear();
            rec.ring_armed = false;
            rec.paused = true;
            hud.rec_fit = true;
            hud.rec_pinned = false;   // and a pin into the removed hull's ring (#990)
            if(time_accel >= kRailsWarp) {
                time_accel = 10;
                toast("Active ship: %s, warp 10x", ship->displayName().c_str());
            }
            focusBody = 0;
            if(camera != nullptr && camera->mode == CAM_ORBIT) {
                // The successor is a new subject: it must not inherit the
                // framing the removed ship had (#919).
                camera->setSubject(ship->get_center_of_mass());
                camera->distance = 50.0;
            }
            // N/M in the remaining ships.
            int n = 0, i = 0;
            for(auto *x : vehicles) {
                n++;
                if(x == next) { i = n; }
            }
            printf("Removed '%s'; active ship %d of %d: %s\n",
                   removedName.c_str(), i, n, ship->displayName().c_str());
        } else {
            /* Unreachable with today's model, but without this guard
               `ship` would keep pointing at the deleted vehicle. */
            ship = nullptr;
            syncShipFocus();
            // A shipless game is still a game: the floor is the hub.
            enterSpaceCenter(*this);
            printf("Removed '%s'; nothing left to control -- no active vessel\n",
                   removedName.c_str());
        }
    } else {
        /* A game can hold vessels with NONE of them active: recoverActive()
           detaches the last one without a handoff, and the tracking list still
           lists the rest. Reading `ship` blind here segfaults. */
        printf("Removed '%s' (active unchanged: %s)\n",
               removedName.c_str(), ship ? ship->displayName().c_str() : "(none)");
    }
    return true;
}

/* Recover the active vessel -- the end of a flight. Unlike ui_remove_vehicle this
   allows the last vessel (the hub is a legal shipless floor) and absorbs the
   crew. Lands on the hub with the Flight Summary. */
void Game::recoverActive() {
    Vehicle *v = ship;
    if(v == nullptr) {
        toast("Recover: no active ship");
        return;
    }
    const std::string name = v->displayName();
    if(v->isEva()) {
        // A free kerbal is its own vehicle, not a mission.
        toast("Cannot recover %s -- a crew member can't be recovered",
              name.c_str());
        return;
    }
    // Re-run SoI detection first: switchFrames/railsTick run before the physics
    // substeps, so a crossing in those (or while paused) leaves m_parent stale.
    if(v->onRails) { v->railsTick(time, 0.0); } else { v->switchFrames(time); }
    v->flog.observe(time, v->m_parent ? v->m_parent->name : "");
    // A flight ends only when the ship is HOME: grounded in the home body's
    // SoI. --recover-anywhere skips the check.
    if(!args.recover_anywhere && (v->m_parent != home || !v->isGrounded())) {
        toast("Cannot recover %s -- it must be grounded on the home body",
              name.c_str());
        return;
    }
    flightSummary.shipName = name;
    flightSummary.log = v->flog;
    flightSummary.end_t = time;
    /* Harvest every experiment aboard -- the ship's parts and each seat's suit
       -- BEFORE the delete below frees them. recoverMany de-dups by key, so a
       finding held by N kerbals banks once. */
    std::vector<Experiment> loot;
    for(Part *p : v->parts) {
        loot.insert(loot.end(), p->experiments.begin(), p->experiments.end());
    }
    for(Part *suit : vehicleSeats(v)) {
        loot.insert(loot.end(), suit->experiments.begin(), suit->experiments.end());
    }
    std::map<std::string, double> bodyMult;
    for(TerrainBody *b : sys.bodies) {
        bodyMult[b->name] = b->science_mult;
    }
    const RecoverSummary rec = recoverMany(science, loot, bodyMult, time);
    flightSummary.scienceGained = rec.gained;
    flightSummary.repeatScience = rec.repeat;
    flightSummary.newExperiments = rec.fresh;

    /* The crew come home: suits peel off to the launch pad before the ship
       dies (part.h: a kerbal is a Part at one place). `afoot` rather than
       `home`: this function dereferences Game::home (the home body) a few dozen
       lines up, and a local of the same name reading like a body invites the
       wrong guess (#291). */
    {
        std::vector<Part *> afoot = vehicleSeats(v);
        for(Part *suit : afoot) {
            Part *cap = suit->container;
            if(cap != nullptr) { cap->removeSeat(suit); }
            // returnCrew unowns the suit and whatever its pockets hold.
            returnCrew(sys, suit);
        }
    }

    // Part windows on the ship would dangle with it, and the crew are already
    // home: out of the list, out of every reference, out of the world.
    retire(v);

    // No handoff to a neighbour: the flight is over.
    syncShipFocus();
    enterSpaceCenter(*this);
    setWinOpen(W_FlightSummary, true);

    printf("[recover] t=%.1f '%s' recovered\n", time, name.c_str());
    if(flightSummary.scienceGained > 0) {
        printf("[science] recovered +%d (total %d): %zu new, +%d repeat\n",
               flightSummary.scienceGained, science.score,
               flightSummary.newExperiments.size(),
               flightSummary.repeatScience);
        for(const Experiment &e : flightSummary.newExperiments) {
            // The reading comes back with the finding (#665), the same spelling
            // the run printed and the part window shows.
            printf("[science]   new: %s%s\n", experimentName(e).c_str(),
                   measured(e).c_str());
        }
    }
    {
        char dur[32];
        fmt_cal_duration(sys.home ? sys.home->cal : Calendar{},
                         time - flightSummary.log.start_t, dur, sizeof dur);
        printf("[flight] vessel='%s' duration=%s events=%zu\n",
               flightSummary.shipName.c_str(), dur,
               flightSummary.log.events.size());
        for(const FlightEvent &e : flightSummary.log.events) {
            char ts[48];
            if(!fmt_cal_compact(sys.home ? sys.home->cal : Calendar{},
                                e.t, ts, sizeof ts)) {
                snprintf(ts, sizeof ts, "t=%.0f", e.t);
            }
            printf("[flight] %s %s %s\n", ts,
                   e.enter ? "entered" : "left", e.body.c_str());
        }
    }
    fflush(stdout);
    toast("Recovered %s", name.c_str());
}

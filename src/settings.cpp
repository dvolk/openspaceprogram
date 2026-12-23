// settings.cpp -- SettingsData <-> settings.json (nlohmann). Permissive reader:
// only touches a field when the key is present AND of the expected type.
#include "settings.h"
#include "datadir.h"

#include <cstdio>
#include <fstream>
#include <iterator>

namespace {
const char *mode_name(int m) {
    switch(m) {
        case 1: return "borderless";
        case 2: return "fullscreen";
        case 3: return "exclusive";
        default: return "windowed";
    }
}
}

void settings_write(const SettingsData &s, nlohmann::json &j) {
    j["version"] = 1;
    j["window_mode"] = mode_name(s.window_mode);
    j["screen_width"] = s.screen_width;
    j["screen_height"] = s.screen_height;
    j["msaa"] = s.msaa_samples;
    j["physics_debug_drawing"] = s.physics_debug_drawing;
    j["world_drawing"] = s.world_drawing;
    j["starfield"] = s.draw_starfield;
    j["haze"] = s.draw_haze;
    j["terrain_shadows"] = s.terrain_shadows;
    j["reference_circles"] = s.draw_ref_circles;
    j["orbital_plane"] = s.draw_orbit_plane;
    j["indicator_dist"] = s.indicator_dist;
    j["sky_dim"] = s.sky_dim;
    j["sky_dim_cone"] = s.sky_dim_cone;
    j["postfx"] = s.postfx_enabled;
    nlohmann::json params = nlohmann::json::object();
    for(const auto &fx : s.postfx_params) {
        nlohmann::json inner = nlohmann::json::object();
        for(const auto &p : fx.second) {
            inner[p.first] = p.second;
        }
        params[fx.first] = inner;
    }
    j["postfx_params"] = params;
    j["ui_style"] = s.ui_style;
    j["window_rounding"] = s.window_rounding;
    j["ui_alpha"] = s.ui_alpha;
    j["ui_scale"] = s.ui_scale;
    j["sfx_volume"] = s.sfx_volume;
    j["music_volume"] = s.music_volume;
    j["fov"] = s.camFovDeg;
    j["terrain_px"] = s.terrain_px;
    j["cam_shake"] = s.cam_shake;
    j["flip_pitch"] = s.flip_pitch;
    j["sas_policy"] = s.sas_policy;
    j["flip_yaw"] = s.flip_yaw;
    j["flip_roll"] = s.flip_roll;
    j["pad_deadzone"] = s.pad_deadzone;
    // keybinds: every slot is written (cleared slots as empty lists) so
    // save->load round-trips exactly.
    nlohmann::json kb = nlohmann::json::object();
    for (size_t i = 0; i < (size_t)Slot::SLOT_COUNT; i++) {
        const char *name = slotName((Slot)i);
        if (name == nullptr) { continue; }
        nlohmann::json arr = nlohmann::json::array();
        for (const auto &b : s.keybinds.perSlot[i]) {
            nlohmann::json e = nlohmann::json::object();
            e["sc"] = (int)b.sc;
            e["mods"] = (int)b.mods;
            arr.push_back(e);
        }
        kb[name] = arr;
    }
    j["keybinds"] = kb;
    /* The key map has a version because keys MOVE (see settings_read): a file
       predating a move would be replayed against defaults assuming the new
       layout. 2 = #1148, the brackets to fleet cycling. */
    j["keybinds_version"] = kKeybindsVersionCurrent;
}

void settings_read(const nlohmann::json &j, SettingsData &s) {
    if(!j.is_object()) { return; }

    // window_mode: a name (same words --sim-mode uses); unknown keeps the current value.
    if(j.contains("window_mode") && j["window_mode"].is_string()) {
        const std::string m = j["window_mode"].get<std::string>();
        if(m == "windowed" || m == "window") { s.window_mode = 0; }
        else if(m == "borderless") { s.window_mode = 1; }
        else if(m == "fullscreen") { s.window_mode = 2; }
        else if(m == "exclusive") { s.window_mode = 3; }
    }
    if(j.contains("screen_width") && j["screen_width"].is_number_integer()) {
        s.screen_width = j["screen_width"].get<int>();
    }
    if(j.contains("screen_height") && j["screen_height"].is_number_integer()) {
        s.screen_height = j["screen_height"].get<int>();
    }
    if(j.contains("msaa") && j["msaa"].is_number_integer()) {
        s.msaa_samples = j["msaa"].get<int>();
    }
    if(j.contains("physics_debug_drawing") &&
       j["physics_debug_drawing"].is_boolean()) {
        s.physics_debug_drawing = j["physics_debug_drawing"].get<bool>();
    }
    if(j.contains("world_drawing") && j["world_drawing"].is_boolean()) {
        s.world_drawing = j["world_drawing"].get<bool>();
    }
    if(j.contains("starfield") && j["starfield"].is_boolean()) {
        s.draw_starfield = j["starfield"].get<bool>();
    }
    if(j.contains("haze") && j["haze"].is_boolean()) {
        s.draw_haze = j["haze"].get<bool>();
    }
    if(j.contains("terrain_shadows") && j["terrain_shadows"].is_boolean()) {
        s.terrain_shadows = j["terrain_shadows"].get<bool>();
    }
    if(j.contains("reference_circles") &&
       j["reference_circles"].is_boolean()) {
        s.draw_ref_circles = j["reference_circles"].get<bool>();
    }
    if(j.contains("orbital_plane") && j["orbital_plane"].is_boolean()) {
        s.draw_orbit_plane = j["orbital_plane"].get<bool>();
    }
    if(j.contains("indicator_dist") && j["indicator_dist"].is_number()) {
        /* Clamp: a hand-edited file must not put the marker quads where the 1 m
           world-size quad fills the screen, or so far out they read as specks.
           !(x >= 1) also catches a NaN the same way the fov clamp does. */
        s.indicator_dist = j["indicator_dist"].get<float>();
        if(!(s.indicator_dist >= 1.0f)) { s.indicator_dist = 1.0f; }
        if(s.indicator_dist > 100.0f) { s.indicator_dist = 100.0f; }
    }
    // Clamp to the --sky-dim / --sky-dim-cone ranges: a hand-edited file must
    // not put the fade outside the range the sliders can show.
    if(j.contains("sky_dim") && j["sky_dim"].is_number()) {
        s.sky_dim = j["sky_dim"].get<float>();
        if(s.sky_dim < 0.0f) { s.sky_dim = 0.0f; }
        if(s.sky_dim > 1.0f) { s.sky_dim = 1.0f; }
    }
    if(j.contains("sky_dim_cone") && j["sky_dim_cone"].is_number()) {
        s.sky_dim_cone = j["sky_dim_cone"].get<float>();
        if(s.sky_dim_cone < 1.0f) { s.sky_dim_cone = 1.0f; }
        if(s.sky_dim_cone > 179.0f) { s.sky_dim_cone = 179.0f; }
    }
    // postfx: unknown names are ignored here and at apply time.
    if(j.contains("postfx") && j["postfx"].is_array()) {
        s.postfx_enabled.clear();
        for(const auto &e : j["postfx"]) {
            if(e.is_string()) { s.postfx_enabled.push_back(e.get<std::string>()); }
        }
    }
    if(j.contains("postfx_params") && j["postfx_params"].is_object()) {
        s.postfx_params.clear();
        for(auto it = j["postfx_params"].begin();
            it != j["postfx_params"].end(); ++it) {
            if(!it.value().is_object()) { continue; }
            for(auto pit = it.value().begin(); pit != it.value().end(); ++pit) {
                if(pit.value().is_number()) {
                    s.postfx_params[it.key()][pit.key()] =
                        pit.value().get<float>();
                }
            }
        }
    }
    if(j.contains("ui_style") && j["ui_style"].is_number_integer()) {
        s.ui_style = j["ui_style"].get<int>();
    }
    if(j.contains("window_rounding") && j["window_rounding"].is_number()) {
        s.window_rounding = j["window_rounding"].get<float>();
    }
    if(j.contains("ui_alpha") && j["ui_alpha"].is_number()) {
        s.ui_alpha = j["ui_alpha"].get<float>();
    }
    if(j.contains("ui_scale") && j["ui_scale"].is_number()) {
        s.ui_scale = j["ui_scale"].get<float>();
    }
    if(j.contains("sfx_volume") && j["sfx_volume"].is_number()) {
        s.sfx_volume = j["sfx_volume"].get<float>();
    }
    if(j.contains("music_volume") && j["music_volume"].is_number()) {
        s.music_volume = j["music_volume"].get<float>();
    }
    if(j.contains("fov") && j["fov"].is_number()) {
        // Clamp: hand-edited files bypass the CLI's 10-120 range, and outside
        // (0,180)deg tan(fov/2) empties the projection and terrain cull
        // silently. Clamping HERE keeps args.camFovDeg honest -- the slider
        // label and Debug's --fov line both print that field.
        s.camFovDeg = j["fov"].get<float>();
        if(!(s.camFovDeg >= 10.0f)) { s.camFovDeg = 10.0f; }   // !< also catches NaN
        if(s.camFovDeg > 120.0f) { s.camFovDeg = 120.0f; }
    }
    if(j.contains("terrain_px") && j["terrain_px"].is_number_integer()) {
        // Clamp: hand-edited files (and ones from the old 32/64 ladder) bypass
        // the CLI range; the fine end is not cosmetic -- the ground under the
        // ship disappears (why in settings.h).
        s.terrain_px = j["terrain_px"].get<int>();
        if(s.terrain_px < kTerrainPxMin) { s.terrain_px = kTerrainPxMin; }
        if(s.terrain_px > kTerrainPxMax) { s.terrain_px = kTerrainPxMax; }
    }
    if(j.contains("cam_shake") && j["cam_shake"].is_number()) {
        // Clamp: a hand-edited file bypasses the CLI's 0-3 range.
        s.cam_shake = j["cam_shake"].get<float>();
        if(s.cam_shake < 0.0f) { s.cam_shake = 0.0f; }
        if(s.cam_shake > 3.0f) { s.cam_shake = 3.0f; }
    }
    if(j.contains("sas_policy") && j["sas_policy"].is_number_integer()) {
        const int v = j["sas_policy"].get<int>();
        /* The only two SasPolicy values (sas_policy.h); apply_settings_game
           clamps again, so a hand-edited file cannot invent a third rule. */
        if(v == 0 || v == 1) { s.sas_policy = v; }   // else keep the default
    }
    if(j.contains("flip_pitch") && j["flip_pitch"].is_boolean()) {
        s.flip_pitch = j["flip_pitch"].get<bool>();
    }
    if(j.contains("flip_yaw") && j["flip_yaw"].is_boolean()) {
        s.flip_yaw = j["flip_yaw"].get<bool>();
    }
    if(j.contains("flip_roll") && j["flip_roll"].is_boolean()) {
        s.flip_roll = j["flip_roll"].get<bool>();
    }
    if(j.contains("pad_deadzone") && j["pad_deadzone"].is_number()) {
        // Clamp: past half the throw the dead zone eats half the stick and
        // stretches the rest. !(x >= 0) also catches a NaN.
        s.pad_deadzone = j["pad_deadzone"].get<float>();
        if(!(s.pad_deadzone >= 0.0f)) { s.pad_deadzone = 0.0f; }
        if(s.pad_deadzone > 0.5f) { s.pad_deadzone = 0.5f; }
    }
    // keybinds: per-slot merge; a present-but-empty list clears that slot.
    /* #1148: the four slots it moved (cam speed, next/prev ship) are ignored
       when the file predates the move -- replaying a v1 file would put '[' on
       both the camera ladder and fleet cycling, so one press did both. Those
       slots keep their defaults; everything else survives. */
    int kbv = kKeybindsVersionUnversioned;
    if(j.contains("keybinds_version") && j["keybinds_version"].is_number_integer()) {
        kbv = j["keybinds_version"].get<int>();
    }
    if(kbv > kKeybindsVersionCurrent) {
        /* A file from a newer build. The layout matches far enough to keep what it
           holds, so read it -- but say the map may mean something this build does not. */
        printf("[settings] key map version %d is newer than this build knows (%d):"
               " reading it as far as the layout matches\n", kbv,
               kKeybindsVersionCurrent);
    }
    const bool kb_moved = kbv < kKeybindsVersionKeyMove;
    bool kb_moved_said = false;
    if(j.contains("keybinds") && j["keybinds"].is_object()) {
        const nlohmann::json &kbo = j["keybinds"];
        for(auto it = kbo.begin(); it != kbo.end(); ++it) {
            Slot slot = slotFromName(it.key().c_str());
            if(slot == Slot::SLOT_COUNT) { continue; }
            if(kb_moved && (slot == Slot::CamSpeedUp || slot == Slot::CamSpeedDown
                         || slot == Slot::NextShip   || slot == Slot::PrevShip)) {
                if(!kb_moved_said) {
                    kb_moved_said = true;
                    printf("[settings] key map predates #1148: '[' and ']' now step "
                           "through the fleet and camera speed moved to - / = (those "
                           "four slots retook their defaults)\n");
                }
                continue;
            }
            if(!it.value().is_array()) { continue; }
            const nlohmann::json &arr = it.value();
            if(arr.empty()) {
                // An explicit empty list clears the slot (the user unbound it).
                s.keybinds.perSlot[(size_t)slot].clear();
                continue;
            }
            std::vector<KeyBind> binds;
            for(const auto &e : arr) {
                if(!e.is_object()) { continue; }
                int sc = -1, mods = 0;
                if(e.contains("sc") && e["sc"].is_number_integer()) {
                    sc = e["sc"].get<int>();
                }
                if(e.contains("mods") && e["mods"].is_number_integer()) {
                    mods = e["mods"].get<int>();
                }
                if(sc < 0 || sc >= SDL_SCANCODE_COUNT) { continue; }
                /* #1164: Alt is no longer bindable -- the matcher strips it from the
                   pressed mask, so an Alt chord in the file would replace the
                   slot's plain default with a binding that can never fire. Drop
                   the entry and say so; nothing valid keeps the defaults. */
                if(mods & KMOD_PRECISION) {
                    printf("[settings] %s: dropped an Alt binding -- Alt is the "
                           "precision key now (#1164)\n", slotName(slot));
                    continue;
                }
                binds.push_back(KeyBind{(SDL_Scancode)sc,
                                        (Uint16)(mods & KMOD_RELEVANT)});
            }
            // Non-empty list with no valid entry: a hand-edited mistake, not
            // an unbind -- keep the current bindings.
            if(binds.empty()) { continue; }
            s.keybinds.perSlot[(size_t)slot] = binds;
        }
    }
}

bool settings_load_file(SettingsData &s) {
    const std::string path = datadir::settings_file();
    std::ifstream f(path);
    if(!f) { return false; }   // no settings.json: the caller's values stand
    std::string text((std::istreambuf_iterator<char>(f)),
                     std::istreambuf_iterator<char>());
    nlohmann::json j;
    try {
        j = nlohmann::json::parse(text);
    } catch(const std::exception &e) {
        printf("%s: %s (ignored)\n", path.c_str(), e.what());
        return false;
    }
    settings_read(j, s);
    return true;
}

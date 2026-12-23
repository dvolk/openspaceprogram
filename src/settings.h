// settings.h -- the Settings window state as plain data + its JSON
// serialization. The CLI beats the file field by field (GameArgs::cli_given).
#pragma once

#include <map>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "keys.h"

/* terrain_px range: the per-patch screen-px LOD budget. The fine end is cut
   off deliberately: the hull lives at one level, the body's collider_depth
   (#1576), and an over-asked budget never drills to it on one worker (job.h). */
constexpr int kTerrainPxMin = 128;
constexpr int kTerrainPxMax = 1024;

struct SettingsData {
    // display
    int window_mode = 0;          // WindowMode index (0 = windowed)
    int screen_width = 1920;
    int screen_height = 1080;
    int msaa_samples = 4;
    // draw toggles
    bool physics_debug_drawing = false;
    bool world_drawing = true;
    bool draw_starfield = true;
    bool draw_haze = true;
    bool terrain_shadows = true;
    bool draw_ref_circles = false;
    bool draw_orbit_plane = false;
    // The HUD indicator quads stand this far (m) from the eye (Billboard::Draw).
    // Fixed world size, so this also scales how big the markers read.
    float indicator_dist = 10.0f;
    // star-field exposure (render.cpp skyGain); cone half-angle in degrees,
    // the same units as --sky-dim-cone
    float sky_dim = 0.25f;
    float sky_dim_cone = 25.0f;
    // postfx: enabled effect names (pass order) + params (stored even when the
    // effect is off, so re-enabling restores them).
    std::vector<std::string> postfx_enabled;
    std::map<std::string, std::map<std::string, float>> postfx_params;
    // ui
    int ui_style = 0;             // 0 dark, 1 light, 2 classic
    float window_rounding = 0.0f;
    float ui_alpha = 1.0f;
    float ui_scale = 1.0f;
    // audio: master levels in [0,1]
    float sfx_volume = 1.0f;
    float music_volume = 0.5f;
    // camera / terrain / test knobs
    float camFovDeg = 60.0f;
    int terrain_px = 512;
    float cam_shake = 1.0f;
    // control flips
    bool flip_pitch = false;
    bool flip_yaw = false;
    bool flip_roll = false;
    // Gamepad stick dead zone (0..0.5); a drifty pad's rest sits off centre (#1766).
    float pad_deadzone = 0.15f;
    // pilot-vs-SAS on one axis: the SasPolicy index (vehicle.h). Range-checked:
    // a hand-edited file cannot invent a third rule.
    int sas_policy = 0;
    KeyBindings keybinds;
};

/* Key-map schema version. The writer emits kKeybindsVersionCurrent; #1148's slot move
   landed in kKeybindsVersionKeyMove, so `kbv < that` is the legacy gate; a file with no
   field predates the move -- the reader's default is NOT the current one (#1406). */
inline constexpr int kKeybindsVersionCurrent = 2;
inline constexpr int kKeybindsVersionKeyMove = 2;
inline constexpr int kKeybindsVersionUnversioned = 1;

// Fill j with s; overwrite s's fields from j, skipping absent/mistyped keys.
void settings_write(const SettingsData &s, nlohmann::json &j);
void settings_read(const nlohmann::json &j, SettingsData &s);

// Read settings.json over s if it exists and parses; false when missing or invalid.
bool settings_load_file(SettingsData &s);

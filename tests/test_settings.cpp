// test_settings.cpp -- settings.h/.cpp: the SettingsData <-> settings.json
// mapping. Round-trip stability, absent-key tolerance (a field the file
// does not mention keeps the current value -- the load path starts a
// SettingsData from the live state), mistyped-key tolerance, range clamping
// on the hand-edited path (the CLI's range guards do not reach the file), and
// the window-mode name mapping (unknown words keep the current value).
#include <cassert>
#include <cstdio>
#include <string>

#include "settings.h"

int main() {
    // 1) round trip: every field survives write -> parse -> read.
    SettingsData s;
    s.window_mode = 3;
    s.screen_width = 640;
    s.screen_height = 480;
    s.msaa_samples = 0;
    s.physics_debug_drawing = true;
    s.world_drawing = false;
    s.draw_starfield = true;
    s.draw_ref_circles = true;
    s.draw_orbit_plane = true;
    s.terrain_shadows = false;
    s.indicator_dist = 25.0f;
    s.postfx_enabled.push_back("crt");
    s.postfx_enabled.push_back("color");
    s.postfx_params["color"]["gamma"] = 1.25f;
    s.postfx_params["color"]["brightness"] = 1.5f;
    s.ui_style = 2;
    s.window_rounding = 12.0f;
    s.ui_alpha = 0.5f;
    s.ui_scale = 1.5f;
    s.sfx_volume = 0.75f;
    s.music_volume = 0.33f;
    s.camFovDeg = 77.0f;
    s.terrain_px = 256;
    s.cam_shake = 1.5f;
    s.flip_pitch = true;
    s.flip_yaw = false;
    s.flip_roll = true;
    s.pad_deadzone = 0.3f;

    nlohmann::json j;
    settings_write(s, j);
    const nlohmann::json parsed =
        nlohmann::json::parse(j.dump());   // the text a real file holds

    SettingsData r;   // defaults
    settings_read(parsed, r);

    assert(r.window_mode == 3);
    assert(r.screen_width == 640);
    assert(r.screen_height == 480);
    assert(r.msaa_samples == 0);
    assert(r.physics_debug_drawing == true);
    assert(r.world_drawing == false);
    assert(r.draw_starfield == true);
    assert(r.draw_ref_circles == true);
    assert(r.draw_orbit_plane == true);
    assert(r.terrain_shadows == false);
    assert(r.indicator_dist == 25.0f);
    assert(r.postfx_enabled.size() == 2);
    assert(r.postfx_enabled[0] == "crt");
    assert(r.postfx_enabled[1] == "color");
    assert(r.postfx_params["color"]["gamma"] == 1.25f);
    assert(r.postfx_params["color"]["brightness"] == 1.5f);
    assert(r.ui_style == 2);
    assert(r.window_rounding == 12.0f);
    assert(r.ui_alpha == 0.5f);
    assert(r.ui_scale == 1.5f);
    assert(r.sfx_volume == 0.75f);
    assert(r.music_volume == 0.33f);
    assert(r.camFovDeg == 77.0f);
    assert(r.terrain_px == 256);
    assert(r.cam_shake == 1.5f);
    assert(r.flip_pitch == true);
    assert(r.flip_yaw == false);
    assert(r.flip_roll == true);
    assert(r.pad_deadzone == 0.3f);

    /* The two plane toggles share a neighbourhood in the file, so pin that each
       key feeds its OWN field: with one key present and the field starting
       opposite, a swapped reader trips one of these. */
    {
        SettingsData t;
        t.draw_ref_circles = true;
        settings_read(nlohmann::json::parse(R"({"orbital_plane": true})"), t);
        assert(t.draw_orbit_plane == true);
        assert(t.draw_ref_circles == true);
        SettingsData u;
        u.draw_orbit_plane = true;
        settings_read(nlohmann::json::parse(R"({"reference_circles": true})"), u);
        assert(u.draw_ref_circles == true);
        assert(u.draw_orbit_plane == true);
    }

    // 2) absent keys keep the current value (the load path's starting
    //    state, mimicking collect_settings): only the file's fields move.
    SettingsData cur;
    cur.window_mode = 1;
    cur.postfx_params["color"]["gamma"] = 1.7f;
    cur.camFovDeg = 65.0f;
    cur.postfx_enabled.push_back("grain");
    nlohmann::json partial = nlohmann::json::parse(
        R"({"window_mode": "exclusive", "fov": 90})");
    settings_read(partial, cur);
    assert(cur.window_mode == 3);
    assert(cur.camFovDeg == 90.0f);
    assert(cur.postfx_params["color"]["gamma"] == 1.7f);   // untouched
    assert(cur.postfx_enabled.size() == 1);
    assert(cur.postfx_enabled[0] == "grain");

    // 3) mistyped keys are skipped, not fatal.
    nlohmann::json bad = nlohmann::json::parse(
        R"({"screen_width": "six-hundred", "postfx": 42,
            "postfx_params": [1], "fov": [1, 2]})");
    SettingsData t;
    settings_read(bad, t);
    assert(t.screen_width == 1920);   // the default stands
    assert(t.postfx_enabled.empty());
    assert(t.postfx_params.empty());
    assert(t.camFovDeg == 60.0f);

    // 4) an unknown window-mode word keeps the current value.
    nlohmann::json badmode = nlohmann::json::parse(
        R"({"window_mode": "ultrawide"})");
    SettingsData m;
    m.window_mode = 2;
    settings_read(badmode, m);
    assert(m.window_mode == 2);

    // 5) keybinds: round-trip (incl. a combo binding and a cleared slot),
    //    absent-key tolerance, and mistyped-entry tolerance.
    auto hasBind = [](const KeyBindings &kb, Slot s, SDL_Scancode sc, Uint16 mods) {
        for (const auto &b : kb.perSlot[(size_t)s]) {
            if (b.sc == sc && b.mods == mods) { return true; }
        }
        return false;
    };
    SettingsData k;
    k.keybinds.perSlot[(size_t)Slot::Thrust].clear();
    k.keybinds.perSlot[(size_t)Slot::Thrust].push_back(KeyBind{SDL_SCANCODE_J, 0});
    k.keybinds.perSlot[(size_t)Slot::KillRot].clear();
    k.keybinds.perSlot[(size_t)Slot::KillRot].push_back(KeyBind{SDL_SCANCODE_K, SDL_KMOD_LCTRL});
    k.keybinds.perSlot[(size_t)Slot::WarpUp].clear();   // unbound

    nlohmann::json kj;
    settings_write(k, kj);
    SettingsData kr;
    settings_read(nlohmann::json::parse(kj.dump()), kr);
    assert(hasBind(kr.keybinds, Slot::Thrust, SDL_SCANCODE_J, 0));
    assert(hasBind(kr.keybinds, Slot::KillRot, SDL_SCANCODE_K, SDL_KMOD_LCTRL));
    assert(kr.keybinds.perSlot[(size_t)Slot::WarpUp].empty());   // cleared stays cleared

    // absent "keybinds" keeps the current bindings.
    SettingsData kc;
    kc.keybinds.perSlot[(size_t)Slot::Thrust].clear();
    kc.keybinds.perSlot[(size_t)Slot::Thrust].push_back(KeyBind{SDL_SCANCODE_J, 0});
    settings_read(nlohmann::json::parse(R"({"fov": 70})"), kc);
    assert(hasBind(kc.keybinds, Slot::Thrust, SDL_SCANCODE_J, 0));

    // mistyped entries are skipped (not fatal); a non-empty all-invalid list
    // keeps the current bindings; an unknown slot is ignored.
    nlohmann::json badkb = nlohmann::json::parse(
        R"({"keybinds": {"thrust": 42, "nope": [{"sc": 5}],
             "kill_rot": [{"sc": "x"}, {"sc": 999999}]}})");
    SettingsData tk;
    settings_read(badkb, tk);
    assert(hasBind(tk.keybinds, Slot::Thrust, SDL_SCANCODE_T, 0));   // default kept
    assert(hasBind(tk.keybinds, Slot::KillRot, SDL_SCANCODE_X, 0));  // default kept

    /* 5c) #1164 reserved Alt as the precision key, and the matcher stopped counting it
       among the pressed modifiers. An Alt chord in a settings.json is therefore a DEAD
       binding, and a dead binding here is worse than a typo: the file REPLACES the
       slot's plain default, so the Controls row prints "LAlt+W" while pitch never
       happens. Files like that exist -- the rebind capture used to record exactly them.
       The loader drops such an entry: a slot whose whole list is Alt chords keeps its
       defaults (nothing was written), and a mixed list keeps what can actually fire. */
    SettingsData altAll;
    settings_read(nlohmann::json::parse(
        R"({"keybinds": {"pitch_up": [{"sc": 26, "mods": 256}]}})"), altAll);
    assert(hasBind(altAll.keybinds, Slot::PitchUp, SDL_SCANCODE_W, 0));   // default stands
    for(const KeyBind &b : altAll.keybinds.perSlot[(size_t)Slot::PitchUp]) {
        assert(!(b.mods & KMOD_PRECISION));
    }
    SettingsData altMix;
    settings_read(nlohmann::json::parse(
        R"({"keybinds": {"pitch_up": [{"sc": 26, "mods": 256}, {"sc": 22, "mods": 0}]}})"), altMix);
    assert(altMix.keybinds.perSlot[(size_t)Slot::PitchUp].size() == 1);
    assert(hasBind(altMix.keybinds, Slot::PitchUp, SDL_SCANCODE_S, 0));  // the live one survived

    /* 5b) #1148 moved the brackets -- and a settings.json written BEFORE it is a trap
       if replayed verbatim: cam_speed_up/down would put ']' and '[' back on the camera
       ladder while prev_ship, a slot that file never heard of, keeps the new '['
       default. One press then moves the camera AND jumps the fleet, which is the exact
       collision the swap exists to avoid. So a v1 file's entries for the four touched
       slots are ignored and their defaults stand; what the player bound elsewhere is
       untouched. A v2 file is replayed as written, so a deliberate rebind still wins. */
    nlohmann::json v1;
    v1["keybinds"]["cam_speed_up"]   = nlohmann::json::array({{{"sc", (int)SDL_SCANCODE_RIGHTBRACKET}, {"mods", 0}}});
    v1["keybinds"]["cam_speed_down"] = nlohmann::json::array({{{"sc", (int)SDL_SCANCODE_LEFTBRACKET},  {"mods", 0}}});
    v1["keybinds"]["next_ship"]      = nlohmann::json::array({{{"sc", (int)SDL_SCANCODE_F6},           {"mods", 0}}});
    v1["keybinds"]["thrust"]         = nlohmann::json::array({{{"sc", (int)SDL_SCANCODE_J},            {"mods", 0}}});
    SettingsData old1;
    settings_read(v1, old1);
    assert(hasBind(old1.keybinds, Slot::CamSpeedUp, SDL_SCANCODE_EQUALS, 0));
    assert(hasBind(old1.keybinds, Slot::CamSpeedDown, SDL_SCANCODE_MINUS, 0));
    assert(!hasBind(old1.keybinds, Slot::CamSpeedUp, SDL_SCANCODE_RIGHTBRACKET, 0));
    assert(!hasBind(old1.keybinds, Slot::CamSpeedDown, SDL_SCANCODE_LEFTBRACKET, 0));
    assert(hasBind(old1.keybinds, Slot::NextShip, SDL_SCANCODE_F6, 0));
    assert(hasBind(old1.keybinds, Slot::NextShip, SDL_SCANCODE_RIGHTBRACKET, 0));  // the alias survives
    assert(hasBind(old1.keybinds, Slot::PrevShip, SDL_SCANCODE_LEFTBRACKET, 0));
    // J is not thrust's default (T is), so this says the untouched slots came from the file.
    assert(hasBind(old1.keybinds, Slot::Thrust, SDL_SCANCODE_J, 0));
    assert(!hasBind(old1.keybinds, Slot::Thrust, SDL_SCANCODE_T, 0));

    nlohmann::json v2 = v1;
    v2["keybinds_version"] = kKeybindsVersionCurrent;
    SettingsData now;
    settings_read(v2, now);
    assert(hasBind(now.keybinds, Slot::CamSpeedUp, SDL_SCANCODE_RIGHTBRACKET, 0)); // honoured, not reset
    assert(!hasBind(now.keybinds, Slot::CamSpeedUp, SDL_SCANCODE_EQUALS, 0));
    /* A NEWER file than this build knows (#1406): the #1148 gate must not fire
       backwards, so its slots stay as written while settings_read prints that it is
       reading past what it knows -- pinned in e2e harness/1406-a. */
    nlohmann::json future = v1;
    future["keybinds_version"] = kKeybindsVersionCurrent + 1;
    SettingsData fut;
    settings_read(future, fut);
    assert(hasBind(fut.keybinds, Slot::CamSpeedUp, SDL_SCANCODE_RIGHTBRACKET, 0));
    assert(!hasBind(fut.keybinds, Slot::CamSpeedUp, SDL_SCANCODE_EQUALS, 0));
    // And a file written by this build round-trips its own version forward.
    nlohmann::json wj;
    settings_write(SettingsData(), wj);
    assert(wj.contains("keybinds_version")
           && wj["keybinds_version"].get<int>() == kKeybindsVersionCurrent);

    // 6) a hand-edited cam_shake outside the 0-3 range is clamped (the
    //    CLI range guard does not reach the file path).
    SettingsData cs;
    settings_read(nlohmann::json::parse(R"({"cam_shake": 100})"), cs);
    assert(cs.cam_shake == 3.0f);
    settings_read(nlohmann::json::parse(R"({"cam_shake": -2})"), cs);
    assert(cs.cam_shake == 0.0f);
    settings_read(nlohmann::json::parse(R"({"cam_shake": 2.5})"), cs);
    assert(cs.cam_shake == 2.5f);   // in range: untouched

    // 7) a hand-edited fov outside the CLI's 10-120 range is clamped. This one
    //    is not cosmetic: the projection and the terrain-cull half-angles both
    //    go through tan(fov/2), so a value outside (0,180)deg makes every
    //    terrain patch fail the cull and the world renders empty.
    SettingsData fv;
    settings_read(nlohmann::json::parse(R"({"fov": 200})"), fv);
    assert(fv.camFovDeg == 120.0f);
    settings_read(nlohmann::json::parse(R"({"fov": 0})"), fv);
    assert(fv.camFovDeg == 10.0f);
    settings_read(nlohmann::json::parse(R"({"fov": -30})"), fv);
    assert(fv.camFovDeg == 10.0f);
    settings_read(nlohmann::json::parse(R"({"fov": 60})"), fv);
    assert(fv.camFovDeg == 60.0f);   // in range: untouched

    /* 8) sas_policy: the settings.json int is the SasPolicy value (sas_policy.h),
       and a hand-edited file must not invent a third rule. 7 stays at the default,
       and a word where a number belongs is skipped rather than fatal -- the same
       shape as the toggles above. apply_settings_game clamps again; this is the
       reader's half. */
    {
        SettingsData sp;
        assert(sp.sas_policy == 0);                      // SasStickOwnsAxis
        settings_read(nlohmann::json::parse(R"({"sas_policy": 1})"), sp);
        assert(sp.sas_policy == 1);                      // SasKeepsAsk
        settings_read(nlohmann::json::parse(R"({"sas_policy": 7})"), sp);
        assert(sp.sas_policy == 1);                      // out of range: untouched
        settings_read(nlohmann::json::parse(R"({"sas_policy": "axis"})"), sp);
        assert(sp.sas_policy == 1);                      // wrong type: untouched
        SettingsData one;
        one.sas_policy = 1;
        nlohmann::json sj;
        settings_write(one, sj);
        SettingsData back;
        settings_read(nlohmann::json::parse(sj.dump()), back);
        assert(back.sas_policy == 1);                    // the field survives a write
    }

    // 9) a hand-edited terrain_px outside the CLI's 128-1024 range is clamped.
    //    Also not cosmetic: collision meshes only exist at collider_depth, and an
    //    LOD budget the single async builder cannot reach never drills the
    //    tree that far, so the ship stands on nothing. This is the path a
    //    settings.json saved by the old 32/64 Settings ladder takes.
    SettingsData tp;
    settings_read(nlohmann::json::parse(R"({"terrain_px": 32})"), tp);
    assert(tp.terrain_px == kTerrainPxMin);
    settings_read(nlohmann::json::parse(R"({"terrain_px": 4})"), tp);
    assert(tp.terrain_px == kTerrainPxMin);
    settings_read(nlohmann::json::parse(R"({"terrain_px": 99999})"), tp);
    assert(tp.terrain_px == kTerrainPxMax);
    settings_read(nlohmann::json::parse(R"({"terrain_px": 256})"), tp);
    assert(tp.terrain_px == 256);   // in range: untouched

    // 10) a hand-edited indicator_dist outside the slider's 1-100 m range is
    //     clamped: at the floor the 1 m quads fill the screen, past the top they
    //     read as specks. !(x >= 1) also catches a NaN.
    SettingsData idist;
    settings_read(nlohmann::json::parse(R"({"indicator_dist": 0})"), idist);
    assert(idist.indicator_dist == 1.0f);
    settings_read(nlohmann::json::parse(R"({"indicator_dist": -5})"), idist);
    assert(idist.indicator_dist == 1.0f);
    settings_read(nlohmann::json::parse(R"({"indicator_dist": 9999})"), idist);
    assert(idist.indicator_dist == 100.0f);
    settings_read(nlohmann::json::parse(R"({"indicator_dist": 25})"), idist);
    assert(idist.indicator_dist == 25.0f);   // in range: untouched

    // 11) a hand-edited pad_deadzone outside the 0-0.5 range is clamped: past
    //     half the throw the dead zone eats half the stick and stretches the
    //     rest. !(x >= 0) also catches a NaN.
    SettingsData dz;
    settings_read(nlohmann::json::parse(R"({"pad_deadzone": 0.9})"), dz);
    assert(dz.pad_deadzone == 0.5f);
    settings_read(nlohmann::json::parse(R"({"pad_deadzone": -1})"), dz);
    assert(dz.pad_deadzone == 0.0f);
    settings_read(nlohmann::json::parse(R"({"pad_deadzone": 0.2})"), dz);
    assert(dz.pad_deadzone == 0.2f);   // in range: untouched

    printf("test_settings: all checks passed\n");
    return 0;
}

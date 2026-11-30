// keys.cpp -- the rebindable key map (declared in keys.h).
#include "keys.h"

#include <cstring>   // strcmp (slotFromName)

#include "siminput.h"   // SimKeyPress (SlotProbe ORs the --sim-press windows in)

// Default map (scancodes = physical keys). Cam/Eva up-down on R/F so
// Shift/Ctrl stay free as pure modifiers.
void KeyBindings::resetDefaults() {
    for (auto &v : perSlot) { v.clear(); }
    auto add = [&](Slot s, SDL_Scancode sc) {
        perSlot[(size_t)s].push_back(KeyBind{sc, 0});
    };

    // Game (one-shot, events.cpp)
    add(Slot::WarpUp,        SDL_SCANCODE_PERIOD);
    add(Slot::WarpDown,      SDL_SCANCODE_COMMA);
    /* Camera speed on -/= so it doesn't double-fire with the held RCS keys. It used
       to sit on [/], which #1148 gave to fleet cycling: "back and forth" reads as
       brackets, and one key doing two things at once is what the original comment
       here was avoiding in the first place. */
    add(Slot::CamSpeedUp,    SDL_SCANCODE_EQUALS);
    add(Slot::CamSpeedDown,  SDL_SCANCODE_MINUS);
    add(Slot::ToggleCamMode, SDL_SCANCODE_C);
    // Free-cam is Shift+C (both sides; L/R Shift are distinct keys).
    perSlot[(size_t)Slot::ToggleFreeCam].push_back(KeyBind{SDL_SCANCODE_C, SDL_KMOD_LSHIFT});
    perSlot[(size_t)Slot::ToggleFreeCam].push_back(KeyBind{SDL_SCANCODE_C, SDL_KMOD_RSHIFT});
    add(Slot::ToggleWindows, SDL_SCANCODE_TAB);
    add(Slot::DebugInfo,     SDL_SCANCODE_F1);
    add(Slot::Telemetry,     SDL_SCANCODE_F2);
    /* Two keys step forward: F6 is what the fleet HUD's habit and the old
       one-shot table use, ']' is the forward half of the #1148 bracket pair. A slot
       backs a LIST of keys (ToggleFreeCam has always carried both shift sides), and
       the Controls row prints all of them. */
    add(Slot::NextShip,      SDL_SCANCODE_F6);
    add(Slot::NextShip,      SDL_SCANCODE_RIGHTBRACKET);
    add(Slot::PrevShip,      SDL_SCANCODE_LEFTBRACKET);
    add(Slot::ToggleEva,     SDL_SCANCODE_V);
    add(Slot::Space,         SDL_SCANCODE_SPACE);
    add(Slot::Undock,        SDL_SCANCODE_U);
    add(Slot::Screenshot,    SDL_SCANCODE_F12);
    add(Slot::Quicksave,     SDL_SCANCODE_F5);
    add(Slot::Quickload,     SDL_SCANCODE_F9);
    add(Slot::Porkchop,      SDL_SCANCODE_P);
    add(Slot::SurfaceMap,    SDL_SCANCODE_M);
    add(Slot::Wireframe,     SDL_SCANCODE_F11);
    // F3 is the free function key next to the F1/F2 diagnostics: the overlay is
    // wanted mid-burn, and Settings is three clicks away.
    add(Slot::ToggleOrbitPlane,SDL_SCANCODE_F3);
    // F4 sits beside it: the force arrows are wanted mid-burn too.
    add(Slot::ToggleForceOverlay,SDL_SCANCODE_F4);
    add(Slot::ResetWindows,  SDL_SCANCODE_F10);
    add(Slot::Menu,          SDL_SCANCODE_ESCAPE);
    add(Slot::GoSpaceCenter, SDL_SCANCODE_1);
    add(Slot::GoFlight,      SDL_SCANCODE_2);
    add(Slot::GoTracking,    SDL_SCANCODE_3);
    add(Slot::GoVab,         SDL_SCANCODE_4);
    /* The VAB's undo (#1013). Both ctrl sides, like ToggleFreeCam's shift: a binding names
       one concrete side, so naming only the left one would make the right-hand chord do
       nothing. No Ctrl+Y: autoStage is deterministic, so pressing it again IS the redo. */
    perSlot[(size_t)Slot::UndoStaging].push_back(KeyBind{SDL_SCANCODE_Z, SDL_KMOD_LCTRL});
    perSlot[(size_t)Slot::UndoStaging].push_back(KeyBind{SDL_SCANCODE_Z, SDL_KMOD_RCTRL});
    /* The six fitted editor views (#1229). Plain keys, so --sim-press reaches them
       (slotSimKey ignores a chord): a case can photograph the build without a
       mouse. 5..0 because 1..4 are the scene keys above. */
    add(Slot::VabViewNose,   SDL_SCANCODE_5);
    add(Slot::VabViewTail,   SDL_SCANCODE_6);
    add(Slot::VabViewRight,  SDL_SCANCODE_7);
    add(Slot::VabViewLeft,   SDL_SCANCODE_8);
    add(Slot::VabViewDorsal, SDL_SCANCODE_9);
    add(Slot::VabViewBelly,  SDL_SCANCODE_0);
    /* #1151: flip which stack end mates. Plain Z, which the editor has free (its
       only key handler is vabKeyActions, so SlewPrograde never sees the press) and
       which the issue asked for. */
    add(Slot::VabFlip,       SDL_SCANCODE_Z);

    // Flight (piloting: orbit / first person, tick.cpp)
    add(Slot::PitchUp,       SDL_SCANCODE_W);
    add(Slot::PitchDown,     SDL_SCANCODE_S);
    add(Slot::YawLeft,       SDL_SCANCODE_A);
    add(Slot::YawRight,      SDL_SCANCODE_D);
    add(Slot::RollLeft,      SDL_SCANCODE_Q);
    add(Slot::RollRight,     SDL_SCANCODE_E);
    add(Slot::Thrust,        SDL_SCANCODE_T);
    // Latch is a modifier combo; SDL_KMOD_SHIFT would never match a single
    // press, so name one concrete side.
    perSlot[(size_t)Slot::ThrustLatch].push_back(KeyBind{SDL_SCANCODE_T, SDL_KMOD_LSHIFT});
    add(Slot::KillRot,       SDL_SCANCODE_X);
    add(Slot::ThrottleUp,    SDL_SCANCODE_R);
    add(Slot::ThrottleDown,  SDL_SCANCODE_F);
    // Brakes: B is retrograde slew, so a free plain key. Plain keys are the
    // habit that matters here, not a harness limit -- a chord on a latching
    // slot reaches the suite now (a scripted modifier held across the press
    // puts the bit on the event, events.cpp's held_mods), but a chord on a
    // HELD slot never does, because SlotProbe::held matches only a mods==0
    // binding.
    add(Slot::Brakes,        SDL_SCANCODE_O);
    /* Stow the gear (#1305). Plain G, which the flight group has free -- but the
       kerbal's grab (EvaGrab) is plain G too, and BOTH are handled inside
       flightKeyActions, so the split is not the handler: each side gates on the
       subject (EvaGrab wants isEva(), GearStow wants !isEva()). Without the second
       gate every ladder grab toasts "carries no landing gear". The #498 note above
       counts G as taken for that reason; it is taken by the KERBAL, not by the hull. */
    add(Slot::GearStow,      SDL_SCANCODE_G);
    // A burn should not require opening a window and clicking a button mid-flight.
    add(Slot::SlewPrograde,  SDL_SCANCODE_Z);
    add(Slot::SlewRetrograde,SDL_SCANCODE_B);
    /* Air-relative prograde (#498). Y is the last free plain letter in the flight
       group (C is the camera, V the kerbal, U undock, P the porkchop, M the surface
       map, G the gear latch (#1305) -- which shares plain G with the kerbal's grab and
       splits from it on the isEva() gate, not on the handler -- and 1..0 are scene/editor keys), so air-prograde takes
       it. Air-retrograde goes on Shift+Y the way ThrustLatch goes on Shift+T -- a chord
       -- because there is no plain letter left. The chord is a LATCH (events.cpp's
       toggleSlew), so --sim-press can drive it now: hold LSHIFT over a window that
       covers the Y press and held_mods puts the bit on it. --autopilot
       air-prograde | air-retrograde stays the better hook because it names the mode
       without timing two scripted presses against each other. */
    add(Slot::SlewAirPrograde, SDL_SCANCODE_Y);
    perSlot[(size_t)Slot::SlewAirRetrograde].push_back(KeyBind{SDL_SCANCODE_Y, SDL_KMOD_LSHIFT});
    perSlot[(size_t)Slot::SlewAirRetrograde].push_back(KeyBind{SDL_SCANCODE_Y, SDL_KMOD_RSHIFT});
    // Shares physical keys with other groups; those are one-shot edges, so
    // the held RCS commands never collide in orbit mode.
    add(Slot::RcsForward,    SDL_SCANCODE_N);
    add(Slot::RcsBack,       SDL_SCANCODE_H);
    add(Slot::RcsUp,         SDL_SCANCODE_I);
    add(Slot::RcsDown,       SDL_SCANCODE_K);
    add(Slot::RcsLeft,       SDL_SCANCODE_J);
    add(Slot::RcsRight,      SDL_SCANCODE_L);
    // Precision dim (#1164): Alt is a plain binding, not a modifier chord, so the
    // held flight keys stay armed under it and --sim-press can drive it.
    add(Slot::PrecisionDim,  SDL_SCANCODE_LALT);
    add(Slot::PrecisionDim,  SDL_SCANCODE_RALT);

    // Camera (free mode, tick.cpp)
    add(Slot::CamForward,    SDL_SCANCODE_W);
    add(Slot::CamBack,       SDL_SCANCODE_S);
    add(Slot::CamStrafeLeft, SDL_SCANCODE_A);
    add(Slot::CamStrafeRight,SDL_SCANCODE_D);
    add(Slot::CamRollLeft,   SDL_SCANCODE_Q);
    add(Slot::CamRollRight,  SDL_SCANCODE_E);
    add(Slot::CamUp,         SDL_SCANCODE_R);
    add(Slot::CamDown,       SDL_SCANCODE_F);

    // Eva (the kerbal, eva.cpp)
    add(Slot::EvaForward,    SDL_SCANCODE_W);
    add(Slot::EvaBack,       SDL_SCANCODE_S);
    add(Slot::EvaLeft,       SDL_SCANCODE_A);
    add(Slot::EvaRight,      SDL_SCANCODE_D);
    add(Slot::EvaUp,         SDL_SCANCODE_R);
    add(Slot::EvaDown,       SDL_SCANCODE_F);
    add(Slot::EvaYawLeft,    SDL_SCANCODE_Q);
    add(Slot::EvaYawRight,   SDL_SCANCODE_E);
    // G was the orbit-target cycle (#1073 gated the two, #1079 retired that
    // slot) -- the grab is the only thing bound to G now.
    add(Slot::EvaGrab,       SDL_SCANCODE_G);
}

KeyBindings::KeyBindings() { resetDefaults(); }

/* Exact-modifier rule: relevantMods(pressed) == binding. A plain binding (mods 0)
   therefore fires only with no Shift/Ctrl held. Alt is NOT relevant (#1164): it is
   the precision dim, so WASD/T/N/I stay armed while the pilot holds it. The cost is
   that an Alt chord can never fire -- relevantMods takes Alt out of the value a
   binding is compared against, so nothing can match one -- which is why settings_read
   drops such an entry rather than leaving a slot bound to a key that will never
   answer. */
Uint16 relevantMods(Uint16 mods) {
    return (mods & KMOD_RELEVANT) & ~KMOD_PRECISION;
}

bool bindingMatches(const KeyBind &b, SDL_Scancode sc, Uint16 mods) {
    return b.sc == sc && relevantMods(mods) == b.mods;
}

bool slotFired(Slot s, SDL_Scancode sc, Uint16 mods, const KeyBindings &kb) {
    for (const auto &b : kb.perSlot[(size_t)s]) {
        if (bindingMatches(b, sc, mods)) { return true; }
    }
    return false;
}

bool slotHeld(Slot s, const bool *keyState, Uint16 mods, const KeyBindings &kb) {
    for (const auto &b : kb.perSlot[(size_t)s]) {
        if (keyState[b.sc] && relevantMods(mods) == b.mods) { return true; }
    }
    return false;
}

bool slotSimKey(Slot s, SDL_Scancode sc, const KeyBindings &kb) {
    for (const auto &b : kb.perSlot[(size_t)s]) {
        if (b.sc == sc && b.mods == 0) { return true; }
    }
    return false;
}

/* The tick's held-path probe (keys.h): the same answer slotHeld gives a real player,
   ORed with any --sim-press window still covering this tick. */
bool SlotProbe::held(Slot s) const {
    if(slotHeld(s, keyState, mods, *binds)) { return true; }
    for(size_t i = 0; i < presses->size(); i++) {
        const SimKeyPress &p = (*presses)[i];
        if(p.down_sent && !p.up_sent && slotSimKey(s, p.sc, *binds)) { return true; }
    }
    return false;
}

// Switches (not a parallel table) so a new Slot can't silently misalign.
const char *slotName(Slot s) {
    switch (s) {
        case Slot::WarpUp:         return "warp_up";
        case Slot::WarpDown:       return "warp_down";
        case Slot::CamSpeedUp:     return "cam_speed_up";
        case Slot::CamSpeedDown:   return "cam_speed_down";
        case Slot::ToggleCamMode:  return "toggle_cam_mode";
        case Slot::ToggleFreeCam:  return "toggle_free_cam";
        case Slot::ToggleWindows:  return "toggle_windows";
        case Slot::DebugInfo:      return "debug_info";
        case Slot::Telemetry:      return "telemetry";
        case Slot::NextShip:       return "next_ship";
        case Slot::PrevShip:       return "prev_ship";
        case Slot::ToggleEva:      return "toggle_eva";
        case Slot::Space:          return "space";
        case Slot::Undock:         return "undock";
        case Slot::Screenshot:     return "screenshot";
        case Slot::Quicksave:      return "quicksave";
        case Slot::Quickload:      return "quickload";
        case Slot::Porkchop:       return "porkchop";
        case Slot::SurfaceMap:     return "surface_map";
        case Slot::Wireframe:      return "wireframe";
        // Same word as the Settings checkbox and its settings.json key, so the
        // overlay has one name across the UI, the key map and the save file.
        case Slot::ToggleOrbitPlane: return "orbital_plane";
        case Slot::ToggleForceOverlay: return "force_overlay";
        case Slot::ResetWindows:   return "reset_windows";
        case Slot::Menu:           return "menu";
        case Slot::GoSpaceCenter:  return "go_space_center";
        case Slot::GoFlight:       return "go_flight";
        case Slot::GoTracking:     return "go_tracking";
        case Slot::GoVab:          return "go_vab";
        case Slot::UndoStaging:    return "undo_staging";
        case Slot::VabViewNose:    return "vab_view_nose";
        case Slot::VabViewTail:    return "vab_view_tail";
        case Slot::VabViewRight:   return "vab_view_right";
        case Slot::VabViewLeft:    return "vab_view_left";
        case Slot::VabViewDorsal:  return "vab_view_dorsal";
        case Slot::VabViewBelly:   return "vab_view_belly";
        case Slot::VabFlip:        return "vab_flip";
        case Slot::PitchUp:        return "pitch_up";
        case Slot::PitchDown:      return "pitch_down";
        case Slot::YawLeft:        return "yaw_left";
        case Slot::YawRight:       return "yaw_right";
        case Slot::RollLeft:       return "roll_left";
        case Slot::RollRight:      return "roll_right";
        case Slot::Thrust:         return "thrust";
        case Slot::ThrustLatch:    return "thrust_latch";
        case Slot::Brakes:         return "brakes";
        case Slot::GearStow:       return "gear_stow";
        case Slot::KillRot:        return "kill_rot";
        case Slot::ThrottleUp:     return "throttle_up";
        case Slot::ThrottleDown:   return "throttle_down";
        case Slot::SlewPrograde:   return "slew_prograde";
        case Slot::SlewRetrograde: return "slew_retrograde";
        case Slot::SlewAirPrograde:   return "slew_air_prograde";
        case Slot::SlewAirRetrograde: return "slew_air_retrograde";
        case Slot::RcsForward:     return "rcs_forward";
        case Slot::RcsBack:        return "rcs_back";
        case Slot::RcsUp:          return "rcs_up";
        case Slot::RcsDown:        return "rcs_down";
        case Slot::RcsLeft:        return "rcs_left";
        case Slot::RcsRight:       return "rcs_right";
        case Slot::PrecisionDim:   return "precision_dim";
        case Slot::CamForward:     return "cam_forward";
        case Slot::CamBack:        return "cam_back";
        case Slot::CamStrafeLeft:  return "cam_strafe_left";
        case Slot::CamStrafeRight: return "cam_strafe_right";
        case Slot::CamRollLeft:    return "cam_roll_left";
        case Slot::CamRollRight:   return "cam_roll_right";
        case Slot::CamUp:          return "cam_up";
        case Slot::CamDown:        return "cam_down";
        case Slot::EvaForward:     return "eva_forward";
        case Slot::EvaBack:        return "eva_back";
        case Slot::EvaLeft:        return "eva_left";
        case Slot::EvaRight:       return "eva_right";
        case Slot::EvaUp:          return "eva_up";
        case Slot::EvaDown:        return "eva_down";
        case Slot::EvaYawLeft:     return "eva_yaw_left";
        case Slot::EvaYawRight:    return "eva_yaw_right";
        case Slot::EvaGrab:        return "eva_grab";
        case Slot::SLOT_COUNT:     break;
    }
    return nullptr;
}

Slot slotFromName(const char *name) {
    if (name == nullptr) { return Slot::SLOT_COUNT; }
    for (size_t i = 0; i < (size_t)Slot::SLOT_COUNT; i++) {
        const char *n = slotName((Slot)i);
        if (n != nullptr && std::strcmp(n, name) == 0) { return (Slot)i; }
    }
    return Slot::SLOT_COUNT;
}

const char *slotLabel(Slot s) {
    switch (s) {
        case Slot::WarpUp:         return "Warp up";
        case Slot::WarpDown:       return "Warp down";
        case Slot::CamSpeedUp:     return "Camera speed up";
        case Slot::CamSpeedDown:   return "Camera speed down";
        case Slot::ToggleCamMode:  return "Toggle camera mode";
        case Slot::ToggleFreeCam:  return "Toggle free camera";
        case Slot::ToggleWindows:  return "Toggle windows";
        case Slot::DebugInfo:      return "Game Debug";
        case Slot::Telemetry:      return "Telemetry plots";
        case Slot::NextShip:       return "Next ship";
        case Slot::PrevShip:       return "Previous ship";
        case Slot::ToggleEva:      return "Toggle EVA";
        case Slot::Space:          return "Stage / jump";
        case Slot::Undock:         return "Undock";
        case Slot::Screenshot:     return "Screenshot";
        case Slot::Quicksave:      return "Quicksave";
        case Slot::Quickload:      return "Quickload";
        case Slot::Porkchop:       return "Compute porkchop";
        case Slot::SurfaceMap:     return "Compute surface map";
        case Slot::Wireframe:      return "Toggle wireframe";
        case Slot::ToggleOrbitPlane: return "Toggle orbital plane";
        case Slot::ToggleForceOverlay: return "Toggle force overlay";
        case Slot::ResetWindows:   return "Reset windows";
        case Slot::Menu:           return "Main menu";
        case Slot::GoSpaceCenter:  return "Go to Space Center";
        case Slot::GoFlight:       return "Go to flight";
        case Slot::GoTracking:     return "Go to Tracking Station";
        case Slot::GoVab:          return "Go to VAB";
        case Slot::UndoStaging:    return "Undo staging edit (VAB)";
        case Slot::VabViewNose:    return "VAB view: from the nose";
        case Slot::VabViewTail:    return "VAB view: from the tail";
        case Slot::VabViewRight:   return "VAB view: from the right";
        case Slot::VabViewLeft:    return "VAB view: from the left";
        case Slot::VabViewDorsal:  return "VAB view: from above";
        case Slot::VabViewBelly:   return "VAB view: from below";
        case Slot::VabFlip:        return "VAB: flip which stack end mates";
        case Slot::PitchUp:        return "Pitch up";
        case Slot::PitchDown:      return "Pitch down";
        case Slot::YawLeft:        return "Yaw left";
        case Slot::YawRight:       return "Yaw right";
        case Slot::RollLeft:       return "Roll left";
        case Slot::RollRight:      return "Roll right";
        case Slot::Thrust:         return "Thrust";
        case Slot::ThrustLatch:    return "Thrust latch (hold thrust)";
        case Slot::Brakes:         return "Brakes";
        case Slot::GearStow:       return "Landing gear (stow / drop)";
        case Slot::KillRot:        return "Kill rotation";
        case Slot::ThrottleUp:     return "Throttle up";
        case Slot::ThrottleDown:   return "Throttle down";
        case Slot::SlewPrograde:   return "Autopilot: prograde";
        case Slot::SlewRetrograde: return "Autopilot: retrograde";
        case Slot::SlewAirPrograde:   return "Autopilot: air prograde (into the wind)";
        case Slot::SlewAirRetrograde: return "Autopilot: air retrograde";
        case Slot::RcsForward:     return "RCS forward";
        case Slot::RcsBack:        return "RCS back";
        case Slot::RcsUp:          return "RCS up";
        case Slot::RcsDown:        return "RCS down";
        case Slot::RcsLeft:        return "RCS left";
        case Slot::RcsRight:       return "RCS right";
        case Slot::PrecisionDim:   return "Precision dim (hold)";
        case Slot::CamForward:     return "Camera forward";
        case Slot::CamBack:        return "Camera back";
        case Slot::CamStrafeLeft:  return "Camera strafe left";
        case Slot::CamStrafeRight: return "Camera strafe right";
        case Slot::CamRollLeft:    return "Camera roll left";
        case Slot::CamRollRight:   return "Camera roll right";
        case Slot::CamUp:          return "Camera up";
        case Slot::CamDown:        return "Camera down";
        case Slot::EvaForward:     return "Walk forward";
        case Slot::EvaBack:        return "Walk back";
        case Slot::EvaLeft:        return "Walk left";
        case Slot::EvaRight:       return "Walk right";
        case Slot::EvaUp:          return "EVA up";
        case Slot::EvaDown:        return "EVA down";
        case Slot::EvaYawLeft:     return "EVA yaw left";
        case Slot::EvaYawRight:    return "EVA yaw right";
        case Slot::EvaGrab:        return "Grab / let go of ladder";
        case Slot::SLOT_COUNT:     break;
    }
    return "?";
}

SlotGroup slotGroup(Slot s) {
    switch (s) {
        case Slot::WarpUp: case Slot::WarpDown:
        case Slot::CamSpeedUp: case Slot::CamSpeedDown:
        case Slot::ToggleCamMode: case Slot::ToggleFreeCam: case Slot::ToggleWindows:
        case Slot::DebugInfo: case Slot::Telemetry:
        case Slot::NextShip: case Slot::PrevShip: case Slot::ToggleEva: case Slot::Space: case Slot::Undock:
        case Slot::Screenshot: case Slot::Quicksave: case Slot::Quickload:
        case Slot::Porkchop: case Slot::SurfaceMap:
        case Slot::Wireframe: case Slot::ResetWindows: case Slot::Menu:
        case Slot::ToggleOrbitPlane:
        case Slot::ToggleForceOverlay:
        case Slot::GoSpaceCenter: case Slot::GoFlight:
        case Slot::GoTracking: case Slot::GoVab:
        case Slot::UndoStaging:
        case Slot::VabViewNose: case Slot::VabViewTail:
        case Slot::VabViewRight: case Slot::VabViewLeft:
        case Slot::VabViewDorsal: case Slot::VabViewBelly:
        case Slot::VabFlip:
            return SlotGroup::Game;
        case Slot::PitchUp: case Slot::PitchDown:
        case Slot::YawLeft: case Slot::YawRight:
        case Slot::RollLeft: case Slot::RollRight:
        case Slot::Thrust: case Slot::ThrustLatch: case Slot::Brakes: case Slot::KillRot:
        case Slot::GearStow:
        case Slot::ThrottleUp: case Slot::ThrottleDown:
        case Slot::SlewPrograde: case Slot::SlewRetrograde:
        case Slot::SlewAirPrograde: case Slot::SlewAirRetrograde:
        case Slot::RcsForward: case Slot::RcsBack:
        case Slot::RcsUp: case Slot::RcsDown: case Slot::RcsLeft: case Slot::RcsRight:
        case Slot::PrecisionDim:
            return SlotGroup::Flight;
        case Slot::CamForward: case Slot::CamBack:
        case Slot::CamStrafeLeft: case Slot::CamStrafeRight:
        case Slot::CamRollLeft: case Slot::CamRollRight:
        case Slot::CamUp: case Slot::CamDown:
            return SlotGroup::Camera;
        case Slot::EvaForward: case Slot::EvaBack:
        case Slot::EvaLeft: case Slot::EvaRight:
        case Slot::EvaUp: case Slot::EvaDown:
        case Slot::EvaYawLeft: case Slot::EvaYawRight:
        case Slot::EvaGrab:
            return SlotGroup::Eva;
        case Slot::SLOT_COUNT: break;
    }
    return SlotGroup::GROUP_COUNT;
}

// Display: "Ctrl+Shift+W" (modifiers in fixed order, then the key).
namespace {
std::string keyName(SDL_Scancode sc) {
    switch (sc) {
        case SDL_SCANCODE_A: return "A";
        case SDL_SCANCODE_B: return "B";
        case SDL_SCANCODE_C: return "C";
        case SDL_SCANCODE_D: return "D";
        case SDL_SCANCODE_E: return "E";
        case SDL_SCANCODE_F: return "F";
        case SDL_SCANCODE_G: return "G";
        case SDL_SCANCODE_H: return "H";
        case SDL_SCANCODE_I: return "I";
        case SDL_SCANCODE_J: return "J";
        case SDL_SCANCODE_K: return "K";
        case SDL_SCANCODE_L: return "L";
        case SDL_SCANCODE_M: return "M";
        case SDL_SCANCODE_N: return "N";
        case SDL_SCANCODE_O: return "O";
        case SDL_SCANCODE_P: return "P";
        case SDL_SCANCODE_Q: return "Q";
        case SDL_SCANCODE_R: return "R";
        case SDL_SCANCODE_S: return "S";
        case SDL_SCANCODE_T: return "T";
        case SDL_SCANCODE_U: return "U";
        case SDL_SCANCODE_V: return "V";
        case SDL_SCANCODE_W: return "W";
        case SDL_SCANCODE_X: return "X";
        case SDL_SCANCODE_Y: return "Y";
        case SDL_SCANCODE_Z: return "Z";
        case SDL_SCANCODE_1: return "1";
        case SDL_SCANCODE_2: return "2";
        case SDL_SCANCODE_3: return "3";
        case SDL_SCANCODE_4: return "4";
        case SDL_SCANCODE_5: return "5";
        case SDL_SCANCODE_6: return "6";
        case SDL_SCANCODE_7: return "7";
        case SDL_SCANCODE_8: return "8";
        case SDL_SCANCODE_9: return "9";
        case SDL_SCANCODE_0: return "0";
        case SDL_SCANCODE_SPACE:     return "Space";
        case SDL_SCANCODE_TAB:       return "Tab";
        case SDL_SCANCODE_RETURN:    return "Return";
        case SDL_SCANCODE_ESCAPE:    return "Esc";
        case SDL_SCANCODE_BACKSPACE: return "Backspace";
        case SDL_SCANCODE_MINUS:     return "-";
        case SDL_SCANCODE_EQUALS:    return "=";
        case SDL_SCANCODE_LEFTBRACKET:  return "[";
        case SDL_SCANCODE_RIGHTBRACKET: return "]";
        case SDL_SCANCODE_BACKSLASH:   return "\\";
        case SDL_SCANCODE_SEMICOLON:   return ";";
        case SDL_SCANCODE_APOSTROPHE:  return "'";
        case SDL_SCANCODE_GRAVE:       return "`";
        case SDL_SCANCODE_COMMA:       return ",";
        case SDL_SCANCODE_PERIOD:      return ".";
        case SDL_SCANCODE_SLASH:       return "/";
        case SDL_SCANCODE_LCTRL:  return "LCtrl";
        case SDL_SCANCODE_LSHIFT: return "LShift";
        case SDL_SCANCODE_LALT:   return "LAlt";
        case SDL_SCANCODE_RCTRL:  return "RCtrl";
        case SDL_SCANCODE_RSHIFT: return "RShift";
        case SDL_SCANCODE_RALT:   return "RAlt";
        case SDL_SCANCODE_F1:  return "F1";
        case SDL_SCANCODE_F2:  return "F2";
        case SDL_SCANCODE_F3:  return "F3";
        case SDL_SCANCODE_F4:  return "F4";
        case SDL_SCANCODE_F5:  return "F5";
        case SDL_SCANCODE_F6:  return "F6";
        case SDL_SCANCODE_F7:  return "F7";
        case SDL_SCANCODE_F8:  return "F8";
        case SDL_SCANCODE_F9:  return "F9";
        case SDL_SCANCODE_F10: return "F10";
        case SDL_SCANCODE_F11: return "F11";
        case SDL_SCANCODE_F12: return "F12";
        default: {
            char buf[24];
            std::snprintf(buf, sizeof buf, "key%d", (int)sc);
            return std::string(buf);
        }
    }
}
}

std::string bindLabel(const KeyBind &b) {
    std::string s;
    if (b.mods & SDL_KMOD_LSHIFT) { s += "LShift+"; }
    if (b.mods & SDL_KMOD_RSHIFT) { s += "RShift+"; }
    if (b.mods & SDL_KMOD_LCTRL)  { s += "LCtrl+"; }
    if (b.mods & SDL_KMOD_RCTRL)  { s += "RCtrl+"; }
    if (b.mods & SDL_KMOD_LALT)   { s += "LAlt+"; }
    if (b.mods & SDL_KMOD_RALT)   { s += "RAlt+"; }
    s += keyName(b.sc);
    return s;
}

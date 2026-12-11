// keys.h -- the rebindable key map. A Slot is a logical action; a KeyBind is a
// scancode + modifiers that must be EXACTLY present (Alt is not bindable -- see
// KMOD_PRECISION). One physical key may back several slots (one per mode).
// Pure logic (SDL headers only), headless-testable.
#pragma once

#include <SDL3/SDL_scancode.h>  // SDL_Scancode
#include <SDL3/SDL_keycode.h>   // SDL_KMOD_SHIFT / SDL_KMOD_CTRL / SDL_KMOD_ALT
#include <SDL3/SDL_stdinc.h>    // Uint8, Uint16

#include <array>
#include <cstddef>   // size_t (SlotProbe's press count)
#include <string>
#include <vector>

// LShift/RShift (and L/R Ctrl) are DISTINCT: a binding names the exact side;
// SDL_KMOD_SHIFT is L|R, a value no single press produces.
static const Uint16 KMOD_RELEVANT = SDL_KMOD_SHIFT | SDL_KMOD_CTRL | SDL_KMOD_ALT;

/* Alt (either side) is RESERVED for the precision dim (#1164), so relevantMods()
   strips it before the exact-modifier test -- an Alt chord would otherwise unarm
   every plain flight key. Alt reaches Slot::PrecisionDim as a plain key. */
static const Uint16 KMOD_PRECISION = SDL_KMOD_LALT | SDL_KMOD_RALT;

// One rebindable control. SLOT_COUNT is the array bound.
enum class Slot {
    // --- Game: one-shot actions (events.cpp, SDL_KEYDOWN edges) ----------
    WarpUp,        // '.'  warp one step up (10x)
    WarpDown,      // ','  warp one step down
    CamSpeedUp,    // '='  camera speed x4
    CamSpeedDown,  // '-'  camera speed /4
    ToggleCamMode, // 'c'  ship: orbit <-> first-person; kerbal: orbit <-> free
    ToggleFreeCam, // 'LShift+c' free-cam on/off
    ToggleWindows, // TAB  the info windows
    DebugInfo,     // F1   the GAME DEBUG window (readouts + dev options)
    Telemetry,     // F2   the TELEMETRY plots
    NextShip,      // F6 / ']'  next selectable ship
    PrevShip,      // '['  previous selectable ship (#1148)
    ToggleEva,     // 'v'  EVA out of the ship / back in
    Space,         // SPACE stage (ship) / jump (EVA)
    Undock,        // 'u'  split the most recent docked seam (active ship)
    Screenshot,    // F12
    Quicksave,     // F5   game -> next quicksave-NN pool slot
    Quickload,     // F9   newest quicksave of the running game
    Porkchop,      // 'p'  the porkchop plot
    SurfaceMap,    // 'm'  the surface map
    Wireframe,     // F11  wireframe
    ToggleOrbitPlane, // F3  the orbital plane overlay (Settings checkbox mirror)
    ToggleForceOverlay, // F4 force arrows in flight: thrust/RCS/aero (debug)
    ResetWindows,  // F10  reset the window layout
    Menu,          // ESC  the main menu
    /* Scene jumps, unbound by default: the digits are reserved for action
       groups (#1507). Rebindable from Controls like any other slot. */
    GoSpaceCenter, // Space Center hub
    GoFlight,      // flight (the cockpit)
    GoTracking,    // Tracking Station
    GoVab,         // VAB (the editor)
    UndoStaging,   // 'LCtrl+z' / 'RCtrl+z'  VAB only: take the last staging edit back (#1013)
    /* VAB only (#1229): the six fitted orthographic views on '5'..'0' ('1'..'4'
       stay free for action groups, #1507). Slots, not fixed scancodes, so the
       key map shows them; C (ToggleCamMode) puts the turntable back. */
    VabViewNose,   // '5'
    VabViewTail,   // '6'
    VabViewRight,  // '7'
    VabViewLeft,   // '8'
    VabViewDorsal, // '9'
    VabViewBelly,  // '0'
    /* VAB only (#1151): flip WHICH stack end mates, so a port can face a port.
       A slot, not a fixed scancode: a key nobody can find is a key nobody uses. */
    VabFlip,       // 'z'
    // --- Flight: held commands while piloting (tick.cpp) -------------------
    PitchUp,
    PitchDown,
    YawLeft,
    YawRight,
    RollLeft,
    RollRight,
    Thrust,
    ThrustLatch,   // latch thrust to fire (toggle; a plain thrust release)
    Brakes,        // toggle the gear brakes (latching; B is retrograde slew)
    /* Stow / drop the landing gear (#1305). Latching like Brakes, and plain G --
       a key EvaGrab holds too; flightKeyActions gates each side on its subject
       (EvaGrab asks isEva(), GearStow asks !isEva()). */
    GearStow,
    KillRot,
    ThrottleUp,
    ThrottleDown,
    // One-key attitude-to-velocity (the Autopilot window's toggles, bound).
    SlewPrograde,  // hold the nose along the ORBIT's velocity vector
    SlewRetrograde,// hold the nose against the ORBIT's velocity vector
    /* The same two against the AIR instead (#498): inside an atmosphere on a rotating
       body the conic's velocity is mostly the ground's own motion, so the pair above
       aims a plane off the wind it is actually flying through. */
    SlewAirPrograde,
    SlewAirRetrograde,
    // RCS translation (ship-relative):
    RcsForward,    // along the ship's nose
    RcsBack,       // astern
    RcsUp,         // ship up
    RcsDown,       // ship down
    RcsLeft,       // ship left
    RcsRight,      // ship right
    // Held alongside the flight keys to cut RCS authority (#1164): Alt, either side.
    PrecisionDim,
    // --- Camera: held commands in free mode (tick.cpp) -------------------
    CamForward,
    CamBack,
    CamStrafeLeft,
    CamStrafeRight,
    CamRollLeft,
    CamRollRight,
    CamUp,
    CamDown,
    // --- Eva: held commands on the kerbal (eva.cpp) ----------------------
    EvaForward,
    EvaBack,
    EvaLeft,
    EvaRight,
    EvaUp,
    EvaDown,
    EvaYawLeft,
    EvaYawRight,
    EvaGrab,       // grab / let go of a ladder (#1073)
    SLOT_COUNT
};

struct KeyBind {
    SDL_Scancode sc;
    Uint16 mods;   // masked to KMOD_RELEVANT; 0 = plain
};

// slot -> the keys that back it.
struct KeyBindings {
    std::array<std::vector<KeyBind>, (size_t)Slot::SLOT_COUNT> perSlot;
    KeyBindings();
    void resetDefaults();
};

// A slot's list stays short enough to read in its Controls row (#1154).
inline constexpr size_t kMaxBindsPerSlot = 4;

// The Controls window's "+" path: add a key beside the ones the slot already
// backs, so a multi-key slot can be edited instead of only wiped (#1154).
enum class BindAdd { Added, Duplicate, Full };
BindAdd bindAppend(std::vector<KeyBind> &slot, KeyBind b);

// The modifiers a binding is allowed to see: KMOD_RELEVANT minus the reserved
// precision Alt. Use this wherever pressed modifiers meet a binding, capture included.
Uint16 relevantMods(Uint16 mods);

bool bindingMatches(const KeyBind &b, SDL_Scancode sc, Uint16 mods);

// Edge path (events.cpp): did THIS press fire slot s?
bool slotFired(Slot s, SDL_Scancode sc, Uint16 mods, const KeyBindings &kb);

// Held path (tick.cpp / eva.cpp): is slot s currently armed?
bool slotHeld(Slot s, const bool *keyState, Uint16 mods, const KeyBindings &kb);

/* The held path's --sim-press shim: a scripted press arms a slot here only if
   the binding carries no modifiers, so a chord can never be HELD from the suite
   -- but a chord on a LATCHING slot is reachable via the edge path (slotFired),
   from events.cpp's held_mods. */
bool slotSimKey(Slot s, SDL_Scancode sc, const KeyBindings &kb);

struct SimKeyPress;   // siminput.h; named through a pointer so keys.h never pulls it in

/* The tick's held-path probe: real key state ORed with the --sim-press windows
   that name the slot (SDL_PushEvent does not update SDL_GetKeyboardState). A
   named type, not std::function: type-erasing the closure heap-allocates once
   per tick (#581). */
struct SlotProbe {
    const bool *keyState;
    Uint16 mods;
    const KeyBindings *binds;
    const std::vector<SimKeyPress> *presses;

    bool held(Slot s) const;      // keys.cpp, where SimKeyPress is complete
};

// Stable identifiers for the UI + settings.json.
const char *slotName(Slot s);
Slot        slotFromName(const char *name);   // SLOT_COUNT if unknown
const char *slotLabel(Slot s);
enum class SlotGroup { Game, Flight, Camera, Eva, GROUP_COUNT };
SlotGroup   slotGroup(Slot s);

// A binding as a label: "W", "Shift+W", "Ctrl+Shift+W".
std::string bindLabel(const KeyBind &b);

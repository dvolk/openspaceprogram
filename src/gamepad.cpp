#include "gamepad.h"

#include <cmath>
#include <cstdio>

#include <SDL3/SDL.h>

namespace {
// SDL sticks span +-SDL_JOYSTICK_AXIS_MAX; triggers run 0..SDL_JOYSTICK_AXIS_MAX.
constexpr float kAxisMax = (float)SDL_JOYSTICK_AXIS_MAX;

// Normalize a stick axis and eat its dead zone. |v| below the dead zone reads
// 0; the rest maps linearly onto 0..1 so fine control near centre survives.
float stickAxis(Sint16 raw) {
    float v = (float)raw / kAxisMax;
    if(v < -1.0f) { v = -1.0f; }
    if(v >  1.0f) { v =  1.0f; }
    const float a = std::fabs(v);
    if(a < Gamepad::kDeadzone) { return 0.0f; }
    const float s = (v < 0.0f) ? -1.0f : 1.0f;
    return s * (a - Gamepad::kDeadzone) / (1.0f - Gamepad::kDeadzone);
}
}

Gamepad::~Gamepad() { close(); }

void Gamepad::close() {
    if(pad_ != nullptr) {
        printf("gamepad disconnected: %s\n", SDL_GetGamepadName(pad_));
        SDL_CloseGamepad(pad_);
        pad_ = nullptr;
    }
    pitch_ = roll_ = yaw_ = 0.0f;
    throttle_ = 0.0f;
}

void Gamepad::poll() {
    if(!init_tried_) {
        init_tried_ = true;
        // SDL3 returns bool, true on success. A box with no HID backend simply
        // never connects; do not re-probe it every frame.
        init_ok_ = SDL_InitSubSystem(SDL_INIT_GAMEPAD);
    }
    if(!init_ok_) { return; }

    // Hot-plug: enumerate rather than trust event-queue drain order. v1 drives
    // the first pad only; a second waits for the first to be unplugged.
    if(pad_ != nullptr && !SDL_GamepadConnected(pad_)) { close(); }
    if(pad_ == nullptr) {
        int n = 0;
        SDL_JoystickID *ids = SDL_GetGamepads(&n);
        if(ids != nullptr) {
            if(n > 0) { pad_ = SDL_OpenGamepad(ids[0]); }
            SDL_free(ids);
        }
        if(pad_ == nullptr) { return; }
        printf("gamepad connected: %s\n", SDL_GetGamepadName(pad_));
    }

    // Left stick: pitch (Y) and roll (X); right stick X: yaw. Stick-forward is
    // pitch-down, matching the keyboard's screen-direction baseline.
    pitch_ = stickAxis(SDL_GetGamepadAxis(pad_, SDL_GAMEPAD_AXIS_LEFTY));
    roll_  = stickAxis(SDL_GetGamepadAxis(pad_, SDL_GAMEPAD_AXIS_LEFTX));
    yaw_   = stickAxis(SDL_GetGamepadAxis(pad_, SDL_GAMEPAD_AXIS_RIGHTX));

    // Triggers carry no dead zone (they do not drift like sticks); the throw
    // threshold in thrust() ignores a small resting offset.
    float t = (float)SDL_GetGamepadAxis(pad_, SDL_GAMEPAD_AXIS_RIGHT_TRIGGER) / kAxisMax;
    throttle_ = (t < 0.0f) ? 0.0f : ((t > 1.0f) ? 1.0f : t);
}

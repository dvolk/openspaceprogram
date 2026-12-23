#include "gamepad.h"

#include <cmath>
#include <cstdio>

#include <SDL3/SDL.h>

namespace {
// SDL sticks span +-SDL_JOYSTICK_AXIS_MAX; triggers run 0..SDL_JOYSTICK_AXIS_MAX.
constexpr float kAxisMax = (float)SDL_JOYSTICK_AXIS_MAX;

// Normalize a stick axis and eat its dead zone. |v| below the dead zone reads
// 0; the rest maps linearly onto 0..1 so fine control near centre survives.
float stickAxis(Sint16 raw, float dz) {
    float v = (float)raw / kAxisMax;
    if(v < -1.0f) { v = -1.0f; }
    if(v >  1.0f) { v =  1.0f; }
    const float a = std::fabs(v);
    if(a < dz) { return 0.0f; }
    const float s = (v < 0.0f) ? -1.0f : 1.0f;
    return s * (a - dz) / (1.0f - dz);
}

// A trigger runs 0..1 from rest; eat a small throw so a resting offset reads 0.
float triggerAxis(Sint16 raw) {
    float v = (float)raw / kAxisMax;
    if(v < 0.0f) { v = 0.0f; }
    if(v > 1.0f) { v = 1.0f; }
    if(v < Gamepad::kTriggerDeadzone) { return 0.0f; }
    return (v - Gamepad::kTriggerDeadzone) / (1.0f - Gamepad::kTriggerDeadzone);
}
}

SDL_GamepadButton Gamepad::sdlButton(Button b) {
    switch(b) {
        case Button::Triangle: return SDL_GAMEPAD_BUTTON_NORTH;
        case Button::Cross:    return SDL_GAMEPAD_BUTTON_SOUTH;
        case Button::Square:   return SDL_GAMEPAD_BUTTON_WEST;
        case Button::Circle:   return SDL_GAMEPAD_BUTTON_EAST;
        case Button::RightStick: return SDL_GAMEPAD_BUTTON_RIGHT_STICK;
    }
    return SDL_GAMEPAD_BUTTON_INVALID;
}

void Gamepad::setDeadzone(float d) {
    if(!(d >= 0.0f)) { d = 0.0f; }   // !< catches NaN
    if(d > 0.5f) { d = 0.5f; }
    deadzone_ = d;
}

Gamepad::~Gamepad() { close(); }

void Gamepad::close() {
    if(pad_ != nullptr) {
        printf("gamepad disconnected: %s\n", SDL_GetGamepadName(pad_));
        SDL_CloseGamepad(pad_);
        pad_ = nullptr;
    }
    pitch_ = roll_ = yaw_ = 0.0f;
    cam_x_ = cam_y_ = 0.0f;
    throttle_up_ = throttle_down_ = false;
    for(int i = 0; i < 5; ++i) { btn_pressed_[i] = btn_prev_[i] = false; }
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

    // Left stick: pitch (Y) and roll (X). Stick-forward is pitch-down, matching
    // the keyboard's screen-direction baseline.
    pitch_ = stickAxis(SDL_GetGamepadAxis(pad_, SDL_GAMEPAD_AXIS_LEFTY), deadzone_);
    roll_  = stickAxis(SDL_GetGamepadAxis(pad_, SDL_GAMEPAD_AXIS_LEFTX), deadzone_);

    // Yaw from the triggers: right trigger is yaw right, left trigger yaw left.
    yaw_ = triggerAxis(SDL_GetGamepadAxis(pad_, SDL_GAMEPAD_AXIS_RIGHT_TRIGGER))
         - triggerAxis(SDL_GetGamepadAxis(pad_, SDL_GAMEPAD_AXIS_LEFT_TRIGGER));

    // Shoulders: throttle up / down, held like the R/F keys.
    throttle_up_   = SDL_GetGamepadButton(pad_, SDL_GAMEPAD_BUTTON_LEFT_SHOULDER);
    throttle_down_ = SDL_GetGamepadButton(pad_, SDL_GAMEPAD_BUTTON_RIGHT_SHOULDER);

    // Right stick: the camera turntable.
    cam_x_ = stickAxis(SDL_GetGamepadAxis(pad_, SDL_GAMEPAD_AXIS_RIGHTX), deadzone_);
    cam_y_ = stickAxis(SDL_GetGamepadAxis(pad_, SDL_GAMEPAD_AXIS_RIGHTY), deadzone_);

    // One-shot buttons: latch the press edge (down this frame, was not last frame).
    for(int i = 0; i < 5; ++i) {
        const Button b = static_cast<Button>(i);
        const bool down = SDL_GetGamepadButton(pad_, sdlButton(b));
        btn_pressed_[i] = down && !btn_prev_[i];
        btn_prev_[i] = down;
    }
}

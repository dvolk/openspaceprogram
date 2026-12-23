// gamepad.h -- gamepad input: flight sticks plus camera, warp, brake, latch and UI.

#pragma once

#include <SDL3/SDL.h>

/* A connected gamepad, polled once per frame. Fixed mapping: left stick is
   pitch/roll, triggers yaw, shoulders throttle, right stick turns the camera
   (click latches thrust), face buttons do warp/brake/UI. No pad -> no input. */
class Gamepad {
public:
    // One-shot buttons (press-edge): the face buttons plus the right stick click.
    enum class Button { Triangle, Cross, Square, Circle, RightStick };

    Gamepad() = default;
    ~Gamepad();
    Gamepad(const Gamepad &) = delete;
    Gamepad &operator=(const Gamepad &) = delete;

    // Brings up the SDL gamepad subsystem on the first poll, then reads the
    // pad. Hot-plug is handled by re-enumerating each frame, not by trusting
    // event-queue drain order.
    void poll();
    void close();
    // Stick dead zone for this frame's read; the main loop feeds the setting.
    void setDeadzone(float d);

    bool connected() const { return pad_ != nullptr; }

    // Left stick: pitch (Y) and roll (X), analog -1..1, deadzoned. The sign is
    // the pad's own; flip_* is a keyboard preference and does not apply.
    float pitch() const { return pitch_; }
    float roll()  const { return roll_;  }

    // Yaw from the triggers: right trigger is yaw right, left trigger yaw left.
    float yaw() const { return yaw_; }

    // Shoulders held: throttle up / down, a rate like the R/F keys.
    bool throttleUp()   const { return throttle_up_;   }
    bool throttleDown() const { return throttle_down_; }

    // Right stick: the camera turntable, analog -1..1, deadzoned.
    float camX() const { return cam_x_; }
    float camY() const { return cam_y_; }

    // A one-shot button pressed THIS frame (edge), for the one-shot actions.
    bool pressed(Button b) const { return btn_pressed_[(int)b]; }

    // Any flight control off its neutral -- wakes a railed ship, like a held key.
    bool anyActive() const {
        return pitch_ != 0.0f || roll_ != 0.0f || yaw_ != 0.0f
            || throttle_up_ || throttle_down_;
    }

    // Default stick dead zone; setDeadzone overrides it live. Stick rest can sit
    // well off centre on cheap pads, so a drifting pad may need more (#1766).
    static constexpr float kDeadzone = 0.15f;
    // Triggers do not drift, but a small throw eats a resting offset.
    static constexpr float kTriggerDeadzone = 0.05f;

private:
    static SDL_GamepadButton sdlButton(Button b);

    SDL_Gamepad *pad_ = nullptr;
    bool init_tried_ = false;   // probe the backend once, do not re-probe per frame
    bool init_ok_ = false;      // SDL_InitSubSystem returned true
    float deadzone_ = kDeadzone;  // current stick dead zone (setDeadzone)
    float pitch_ = 0.0f;
    float roll_ = 0.0f;
    float yaw_ = 0.0f;
    float cam_x_ = 0.0f;
    float cam_y_ = 0.0f;
    bool throttle_up_ = false;
    bool throttle_down_ = false;
    bool btn_pressed_[5] = {};  // this frame's edges
    bool btn_prev_[5] = {};     // last frame's state
};

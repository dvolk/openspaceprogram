// gamepad.h -- gamepad input: flight sticks plus camera, warp, brake and UI.

#pragma once

#include <SDL3/SDL.h>

/* A connected gamepad, polled once per frame. Fixed mapping: left stick is
   pitch/roll, triggers are yaw, shoulders are throttle, the right stick turns
   the camera, face buttons do warp/brake/UI. No pad -> nothing is issued. */
class Gamepad {
public:
    // The four face buttons, read as one-shot (press-edge) actions.
    enum class Button { Triangle, Cross, Square, Circle };

    Gamepad() = default;
    ~Gamepad();
    Gamepad(const Gamepad &) = delete;
    Gamepad &operator=(const Gamepad &) = delete;

    // Brings up the SDL gamepad subsystem on the first poll, then reads the
    // pad. Hot-plug is handled by re-enumerating each frame, not by trusting
    // event-queue drain order.
    void poll();
    void close();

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

    // A face button pressed THIS frame (edge), for the one-shot actions.
    bool pressed(Button b) const { return face_pressed_[(int)b]; }

    // Any flight control off its neutral -- wakes a railed ship, like a held key.
    bool anyActive() const {
        return pitch_ != 0.0f || roll_ != 0.0f || yaw_ != 0.0f
            || throttle_up_ || throttle_down_;
    }

    // A fixed stick dead zone. SDL notes stick rest can sit well off centre on
    // cheap pads, so a drifting pad may need a larger value here (#1766).
    static constexpr float kDeadzone = 0.15f;
    // Triggers do not drift, but a small throw eats a resting offset.
    static constexpr float kTriggerDeadzone = 0.05f;

private:
    static SDL_GamepadButton sdlButton(Button b);

    SDL_Gamepad *pad_ = nullptr;
    bool init_tried_ = false;   // probe the backend once, do not re-probe per frame
    bool init_ok_ = false;      // SDL_InitSubSystem returned true
    float pitch_ = 0.0f;
    float roll_ = 0.0f;
    float yaw_ = 0.0f;
    float cam_x_ = 0.0f;
    float cam_y_ = 0.0f;
    bool throttle_up_ = false;
    bool throttle_down_ = false;
    bool face_pressed_[4] = {false, false, false, false};  // this frame's edges
    bool face_prev_[4] = {false, false, false, false};     // last frame's state
};

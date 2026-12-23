// gamepad.h -- gamepad input for flying (fixed airplane-style mapping, v1).

#pragma once

#include <SDL3/SDL.h>

/* A connected gamepad, polled once per frame. v1 is a fixed airplane mapping:
   the sticks feed ShipCmd(Pitch/Yaw/Roll) as analog -1..1, the right trigger is
   the throttle. No pad -> connected() false, so tick.cpp issues nothing. */
class Gamepad {
public:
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

    // Analog attitude demands, -1..1, deadzoned. Left stick is pitch/roll,
    // right stick X is yaw. The sign follows the keyboard's screen-direction
    // baseline; flip_* is keyboard-only and does not touch the pad.
    float pitch() const { return pitch_; }
    float roll()  const { return roll_;  }
    float yaw()   const { return yaw_;   }

    // Right trigger throw, 0..1: the throttle setpoint.
    float throttle() const { return throttle_; }
    // Engines lit this tick: the trigger past its small throw.
    bool thrust() const { return throttle_ > kThrottleThrow; }
    // Any control off its neutral -- wakes a railed ship, like a held key.
    bool anyActive() const {
        return pitch_ != 0.0f || roll_ != 0.0f || yaw_ != 0.0f
            || throttle_ > kThrottleThrow;
    }

    // A fixed dead zone. SDL notes stick rest can sit well off centre on cheap
    // pads, so a drifting pad may need a larger value here (#1766); the rescale
    // keeps the travel above it fine.
    static constexpr float kDeadzone = 0.15f;
    static constexpr float kThrottleThrow = 0.05f;

private:
    SDL_Gamepad *pad_ = nullptr;
    bool init_tried_ = false;   // probe the backend once, do not re-probe per frame
    bool init_ok_ = false;      // SDL_InitSubSystem returned true
    float pitch_ = 0.0f;
    float roll_ = 0.0f;
    float yaw_ = 0.0f;
    float throttle_ = 0.0f;
};

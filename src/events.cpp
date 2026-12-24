// events.cpp -- input-event dispatch (see events.h).
#include "events.h"

#include <cstdio>
#include <cstdlib>   // std::abs

#include <GL/glew.h>   // glPolygonMode + GL constants

#include "eva.h"        // Kerbal
#include "pick.h"       // flightAimAtPart (--ui-focus SHIP/PART)
#include "postfx.h"
#include "question.h"
#include "scene.h"      // SceneId
#include "system.h"
#include "siminput.h"   // SimKeyPress, SimMouseAction
#include "uiinput.h"    // emit_ui_input
#include "gldebug.h"    // check_gl_error()
#include "uiwins.h"     // winOpen / setWinOpen
#include "vab.h"        // vabRotate / vabDeleteSelected

#include "../middleware/imgui/imgui.h"
#include "../middleware/imgui/backends/imgui_impl_sdl3.h"

/* SDL reports modifier bits on every key event and imgui derives io.KeyMods
   from THOSE (imgui_impl_sdl3.cpp:371), not from the keysym -- so a pushed
   LSHIFT with mod 0 leaves KeyMods unmodified (#1047). */
static Uint16 modBitsForKeysym(SDL_Keycode k) {
    switch(k) {
        case SDLK_LSHIFT: return SDL_KMOD_LSHIFT;
        case SDLK_RSHIFT: return SDL_KMOD_RSHIFT;
        case SDLK_LCTRL:  return SDL_KMOD_LCTRL;
        case SDLK_RCTRL:  return SDL_KMOD_RCTRL;
        case SDLK_LALT:   return SDL_KMOD_LALT;
        case SDLK_RALT:   return SDL_KMOD_RALT;
        case SDLK_LGUI:   return SDL_KMOD_LGUI;
        case SDLK_RGUI:   return SDL_KMOD_RGUI;
        default: return 0;
    }
}

void emit_sim_events(Game &g) {
    /* --sim-press: synthetic keys that fell due, down-then-up, polled in the
       same frame so one-shot actions fire on time. */
    if(!g.args.sim_presses.empty()) {
        const Uint32 now = g.schedClockMs();  // sim ms under --sim-steps (#472)
        /* Events carry the modifiers HELD when they go out, not just this
           event's: imgui ASSIGNS io.KeyMods from every event, so an event
           reporting 0 mid-hold wipes the modifier downstream. Built from the
           press state (case order = physical order); a release skips its own
           bit, and ties at one timestamp go by case order. */
        auto held_mods = [&](const SimKeyPress &self, bool self_down) {
            Uint16 m = 0;
            for(const SimKeyPress &q : g.args.sim_presses) {
                const bool down = &q == &self ? self_down : (q.down_sent && !q.up_sent);
                if(down) { m |= modBitsForKeysym(q.key); }
            }
            return m;
        };
        auto push_key = [&](SDL_EventType type, const SimKeyPress &p) {
            SDL_Event kev = {0};
            kev.type = type;
            kev.key.windowID = g.sim_win_id;
            kev.key.down = (type == SDL_EVENT_KEY_DOWN);
            kev.key.repeat = false;
            kev.key.key = p.key;
            kev.key.scancode = p.sc;
            kev.key.mod = held_mods(p, type == SDL_EVENT_KEY_DOWN);
            SDL_PushEvent(&kev);
        };
        for(auto &p : g.args.sim_presses) {
            if(!p.down_sent && now >= p.down_ms) {
                push_key(SDL_EVENT_KEY_DOWN, p);
                p.down_sent = true;
                /* Hold for at least this frame: a short press whose down and up
                   fall due together has an empty held window and never fires. */
                continue;
            }
            if(p.down_sent && !p.up_sent && now >= p.up_ms) {
                push_key(SDL_EVENT_KEY_UP, p);
                p.up_sent = true;
            }
        }
    }

    /* One motion pusher for both synthetic cursors, updating the tracked
       position so the next event's delta is right. */
    auto push_motion = [&](int x, int y) {
        SDL_Event mev = {0};
        mev.type = SDL_EVENT_MOUSE_MOTION;
        mev.motion.windowID = g.sim_win_id;
        mev.motion.which = 0;
        mev.motion.x = x;
        mev.motion.y = y;
        mev.motion.xrel = x - g.args.sim_mouse_x;
        mev.motion.yrel = y - g.args.sim_mouse_y;
        mev.motion.state = 0;
        SDL_PushEvent(&mev);
        g.args.sim_mouse_x = x;
        g.args.sim_mouse_y = y;
    };

    /* --ui-focus: park the simulated cursor on a named part. The case names the
       PART; the aim turns it into pixels and the raycast pick still decides what
       is under it (an occluded part selects its occluder). Bare PART_ID aims at
       the VAB build, SHIP/PART at a ship part, PART#NODE at a build part's stack
       node (#1245); VAB ids never contain '/' or '#'. Emitted BEFORE --sim-mouse
       so a click in the same batch lands on the new cursor, not the stale one. */
    /* One aim computation, shared by the --ui-focus op and the CUR re-aim in
       --sim-mouse below. */
    auto aim_at = [&](const UiFocus &f, double &sx, double &sy) -> std::string {
        /* "PART#NODE" is one of the VAB build's STACK NODES (#1245); "SHIP/PART"
           is a part of a ship in the world. A spec that spells both cannot mean
           either, so it is refused rather than guessed at. */
        if(f.part.find('#') != std::string::npos) {
            if(f.part.find('/') != std::string::npos) {
                return "names a ship path and a node at once (PART#NODE in the"
                       " editor, SHIP/PART in flight)";
            }
            return vabAimAtPart(g, f.part, sx, sy);
        }
        const size_t slash = f.part.rfind('/');
        if(slash == std::string::npos) {
            return vabAimAtPart(g, f.part, sx, sy);
        }
        /* Gate the scene here: these pixels mean ship parts only in Flight;
           from another scene the aim would lie or land on an unrelated pixel. */
        if(!sceneIs(g, SceneId::Flight)) { return "not in the flight scene"; }
        return flightAimAtPart(g, f.part.substr(0, slash),
                               f.part.substr(slash + 1), sx, sy,
                               uiWindowAtPixel);
    };
    if(!g.args.ui_focuses.empty()) {
        const Uint32 now = g.schedClockMs();  // sim ms under --sim-steps (#472)
        for(auto &f : g.args.ui_focuses) {
            if(f.done || now < f.at_ms) { continue; }
            double sx = 0, sy = 0;
            const std::string why = aim_at(f, sx, sy);
            f.done = true;
            if(!why.empty()) {
                printf("[uifocus] '%s' FAILED %s\n", f.part.c_str(), why.c_str());
                fflush(stdout);
                continue;
            }
            push_motion((int)sx, (int)sy);
            f.live = true;   // a later CUR click re-aims on its own frame
            printf("[uifocus] '%s' -> %d,%d\n", f.part.c_str(), (int)sx, (int)sy);
            fflush(stdout);
        }
    }

    /* --sim-mouse: synthetic mouse events in the order each gesture needs.
       Motion carries the delta from the previous simulated position. */
    if(!g.args.sim_mouse_actions.empty()) {
        const Uint32 now = g.schedClockMs();  // sim ms under --sim-steps (#472)
        auto push_btn = [&](SDL_EventType type, int button, int x, int y) {
            SDL_Event bev = {0};
            bev.type = type;
            bev.button.windowID = g.sim_win_id;
            bev.button.which = 0;
            bev.button.button = (Uint8)button;
            bev.button.down = (type == SDL_EVENT_MOUSE_BUTTON_DOWN);
            bev.button.x = x;
            bev.button.y = y;
            SDL_PushEvent(&bev);
        };
        /* X,Y may be CUR: wherever the simulated cursor stands, which is how a
           case clicks where --ui-focus just aimed it. */
        auto at_xy = [&](const SimMouseAction &a, int &x, int &y) {
            x = a.x == kSimCurPos ? g.args.sim_mouse_x : a.x;
            y = a.y == kSimCurPos ? g.args.sim_mouse_y : a.y;
        };
        for(auto &a : g.args.sim_mouse_actions) {
            int ax = 0, ay = 0;
            at_xy(a, ax, ay);
            if(!a.started && now >= a.time_ms) {
                /* A CUR action means "where --ui-focus last aimed", but the ship
                   has moved since: recompute the pixel on THIS frame, in the same
                   batch as the button, so the click lands on the part the case
                   named and not on whatever drifted under the old pixel (#327) --
                   in a tumbling orbit even 30 ms is enough to swap a part for its
                   neighbour. An action that carries its own pixels is the case
                   moving the cursor itself, which retires the aim. */
                /* One CUR action follows one aim, and CUR means "wherever the
                   LAST --ui-focus left the cursor", so the last live aim is the
                   one to recompute. They all get retired either way: an aim is
                   spent once a click has been issued behind it. */
                UiFocus *aim = nullptr;
                for(auto &f : g.args.ui_focuses) {
                    if(!f.live) { continue; }
                    f.live = false;
                    if(a.x == kSimCurPos && a.y == kSimCurPos) { aim = &f; }
                }
                if(aim != nullptr) {
                    double sx = 0, sy = 0;
                    const std::string why = aim_at(*aim, sx, sy);
                    if(why.empty()) {
                        ax = (int)sx; ay = (int)sy;
                        printf("[uifocus] '%s' re-aim -> %d,%d\n",
                               aim->part.c_str(), ax, ay);
                    } else {
                        /* ax/ay stay at where CUR stands (at_xy above), which is
                           what a case without a re-aim would click. Falling back
                           to an EARLIER aim's fresh pixel would click a part this
                           action never asked for. The case still gets its click,
                           and its own EXPECTs show what it landed on. */
                        printf("[uifocus] '%s' re-aim FAILED %s\n",
                               aim->part.c_str(), why.c_str());
                    }
                    fflush(stdout);
                }
                if(a.button == 4 || a.button == 5) {
                    // SDL3 wheel events carry the scroll amount in x/y
                    SDL_Event wev = {0};
                    wev.type = SDL_EVENT_MOUSE_WHEEL;
                    wev.wheel.windowID = g.sim_win_id;
                    wev.wheel.which = 0;
                    wev.wheel.x = 0.0f;
                    wev.wheel.y = (a.button == 4) ? 1 : -1;
                    wev.wheel.mouse_x = ax;
                    wev.wheel.mouse_y = ay;
                    // The imgui backend takes the mouse position from motion
                    // events only -- park the cursor first.
                    push_motion(ax, ay);
                    SDL_PushEvent(&wev);
                    a.started = true;
                    a.released = true;   // complete: skip the release path
                } else if(a.button != 0 && a.up_ms > a.time_ms) {
                    // drag: press, then move
                    push_btn(SDL_EVENT_MOUSE_BUTTON_DOWN, a.button, ax, ay);
                    push_motion(ax, ay);
                } else if(a.button != 0) {
                    // click: move, press, release (same frame)
                    push_motion(ax, ay);
                    push_btn(SDL_EVENT_MOUSE_BUTTON_DOWN, a.button, ax, ay);
                    push_btn(SDL_EVENT_MOUSE_BUTTON_UP, a.button, ax, ay);
                    a.released = true;
                } else {
                    push_motion(ax, ay);
                }
                a.started = true;
            }
            if(a.button != 0 && a.started && !a.released
               && now >= a.up_ms) {
                push_btn(SDL_EVENT_MOUSE_BUTTON_UP, a.button, ax, ay);
                a.released = true;
            }
        }
    }

    /* --sim-mode: scripted display-mode changes; poll_events' SIZE_CHANGED
       finishes the resize. */
    if(!g.args.sim_mode_changes.empty()) {
        const Uint32 now = g.schedClockMs();  // sim ms under --sim-steps (#472)
        for(auto &m : g.args.sim_mode_changes) {
            if(!m.done && now >= m.at_ms) {
                m.done = true;
                g.args.window_mode = m.mode;
                g.args.screen_width = m.width;
                g.args.screen_height = m.height;
                g.display.setWindowMode(m.mode, m.width, m.height);
            }
        }
    }

    /* --ui-click / --ui-list: the uiinput.cpp hook does the work -- it must run
       inside imgui's NewFrame, after the backend queued the live cursor. */
    emit_ui_input(g);
}

/* Engage/disengage an Autopilot mode from a key. The held-until-toggled rule
   lives in Command()'s Sas case, so keys, the window and a law all mean the same
   engage (#424). Gated on isEva(): tick.cpp applies slewRequest only to ships.
   Free cam is NOT a refusal -- the ship still simulates. */
static void toggleSlew(Game &g, SlewMode m, const char *name) {
    Vehicle *ship = simWorld().ship;
    if(ship == nullptr || ship->isEva()) { return; }
    ship->Command(ShipCmd(Sas, m), true);   // latch is state; tick.cpp gates the effect
    const bool engaged = (ship->slewRequestMode() == m);
    printf("Autopilot: %s %s\n", name, engaged ? "engaged" : "off");
    g.toast("Autopilot: %s %s", name, engaged ? "engaged" : "off");
}

// Time-warp ladder, the brake toggle and the thrust latch, shared by the key
// path below and the gamepad's buttons (gamepadActions at the end of this file).
static void warpUp(Game &g) {
    // Crossing into rails warp (>= kRailsWarp) requires every ship
    // to be rail-eligible; otherwise the step is refused.
    const int next = (simWorld().time_accel == 0) ? 1 : simWorld().time_accel * 10;
    if(next > kMaxWarp) {
        g.toast("Max warp reached (%dx)", kMaxWarp);
    } else if(next < kRailsWarp || g.enter_rails_warp()) {
        // enter_rails_warp toasted the refusal reason itself.
        simWorld().time_accel = next;
        if(next >= kRailsWarp) {
            g.toast("Time accel: %dx (rails)", next);
        } else {
            g.toast("Time accel: %dx", next);
        }
    }
}

static void warpDown(Game &g) {
    if(simWorld().time_accel > 1) {
        const bool leaving_rails_warp =
            (simWorld().time_accel >= kRailsWarp) && (simWorld().time_accel / 10 < kRailsWarp);
        simWorld().time_accel /= 10;
        if(leaving_rails_warp && simWorld().ship != nullptr) {
            // Only the active ship re-enters physics; idle ones stay parked.
            simWorld().ship->leaveRails(simWorld().time);
        }
        g.toast("Time accel: %dx", simWorld().time_accel);
    }
    else if(simWorld().time_accel == 1) {
        simWorld().time_accel = 0;
        g.toast("Time accel: paused");
    }
}

static void toggleBrakes(Game &g) {
    if(simWorld().ship == nullptr) { return; }
    simWorld().ship->brakesOn = !simWorld().ship->brakesOn;
    g.toast("Brakes %s", simWorld().ship->brakesOn ? "on" : "off");
}

static void toggleThrustLatch(Game &g) {
    g.thrust_latched = !g.thrust_latched;
    printf("Thrust latch: %s\n", g.thrust_latched ? "engaged" : "off");
    g.toast("Thrust latch %s", g.thrust_latched ? "engaged" : "off");
}

/* Time-warp slots are scene-neutral: dispatched in poll_events. */
void flightKeyActions(Game &g, SDL_Scancode ksc, Uint16 kmod, bool repeat) {
    if(slotFired(Slot::CamSpeedUp, ksc, kmod, g.binds)) {
        if(g.cam_speed < 10000000) {
            g.cam_speed *= 4;
        }
    }
    if(slotFired(Slot::CamSpeedDown, ksc, kmod, g.binds)) {
        if(g.cam_speed > 1) {
            g.cam_speed /= 4;
        }
    }
    if(slotFired(Slot::ToggleCamMode, ksc, kmod, g.binds) && !repeat) {
        // Zero the cam shake first: the transitions sample the live pose.
        g.shake_off = glm::dvec3(0.0);
        g.shake_ang = glm::dvec3(0.0);
        const bool first_ok = simWorld().ship && !simWorld().ship->isEva();
        if(first_ok) {
            // Ship: C is orbit <-> first person. From free, enter first.
            if(g.camera->mode == CAM_FIRST) {
                g.camera->toOrbit(g.focusWorldPos(g.focusBody));
                printf("Camera: orbiting %s (C = first person, Shift-C = free)\n",
                       g.focusTargets[g.focusBody].name);
                g.toast("Camera: orbiting %s", g.focusTargets[g.focusBody].name);
            } else {
                g.camera->toFirst();
                printf("Camera: first person (C = orbit, Shift-C = free)\n");
                g.toast("Camera: first person");
            }
        } else {
            // Kerbal / no ship: C is orbit <-> free (no first person).
            if(g.camera->mode == CAM_ORBIT) {
                g.camera->toFree();
                g.toast("Camera: free");
            } else {
                g.camera->toOrbit(g.focusWorldPos(g.focusBody));
                printf("Camera: orbiting %s (C = free)\n",
                       g.focusTargets[g.focusBody].name);
                g.toast("Camera: orbiting %s", g.focusTargets[g.focusBody].name);
            }
        }
    }
    if(slotFired(Slot::ToggleFreeCam, ksc, kmod, g.binds) && !repeat) {
        g.shake_off = glm::dvec3(0.0);
        g.shake_ang = glm::dvec3(0.0);
        if(g.camera->mode == CAM_FREE) {
            g.camera->toOrbit(g.focusWorldPos(g.focusBody));
            printf("Camera: orbiting %s\n", g.focusTargets[g.focusBody].name);
            g.toast("Camera: orbiting %s", g.focusTargets[g.focusBody].name);
        } else {
            g.camera->toFree();
            printf("Camera: free (Shift-C = orbit)\n");
            g.toast("Camera: free flight (Shift-C to leave)");
        }
    }
    /* Fleet cycling (#1148): ']' / F6 forward, '[' back, both wrap, one-shot.
       The whole fleet is in play: every vehicle the walk returns is flyable. */
    const bool shipFwd = slotFired(Slot::NextShip, ksc, kmod, g.binds);
    const bool shipBack = slotFired(Slot::PrevShip, ksc, kmod, g.binds);
    if((shipFwd || shipBack) && !repeat) {
        const std::vector<Vehicle *> &all = simWorld().vehicles;
        const size_t n = all.size();
        if(n > 1) {
            for(size_t i = 0; i < n; i++) {
                if(all[i] != simWorld().ship) { continue; }
                // Forward wins if a rebind ever puts both slots on one key.
                g.select_vehicle(all[shipFwd ? (i + 1) % n : (i + n - 1) % n]);
                break;
            }
        }
    }
    if(slotFired(Slot::ToggleEva, ksc, kmod, g.binds)) {
        if(!repeat) {
            g.toggle_eva();
        }
    }
    if(slotFired(Slot::Space, ksc, kmod, g.binds)) {
        // EVA: space is the jump key (edge the arm consumes). Not from free cam:
        // the edge would sit in jumpPressed and fire an unasked hop on return
        // (#215). Pause is different: there the press waits for the sim.
        if(!repeat && simWorld().ship && simWorld().ship->isEva() && g.camera->mode != CAM_FREE) {
            static_cast<Kerbal *>(simWorld().ship)->pressJump();
        }
        // No staging from free cam or with time stopped.
        if(!repeat && simWorld().ship && g.camera->mode != CAM_FREE && simWorld().time_accel > 0
           && !simWorld().ship->isEva()) {
            g.stage();
        }
    }
    if(slotFired(Slot::EvaGrab, ksc, kmod, g.binds)) {
        // Ladder grab / let-go (#1073): an edge the arm consumes, like the jump;
        // same doors (not from free cam).
        if(!repeat && simWorld().ship && simWorld().ship->isEva() && g.camera->mode != CAM_FREE) {
            static_cast<Kerbal *>(simWorld().ship)->pressGrab();
        }
    }
    if(slotFired(Slot::Undock, ksc, kmod, g.binds)) {
        if(!repeat && simWorld().ship && g.camera->mode != CAM_FREE && simWorld().time_accel > 0
           && !simWorld().ship->isEva()) {
            g.undock();
        }
    }
    if(slotFired(Slot::Porkchop, ksc, kmod, g.binds)) {
        // The render pass runs the expensive grid.
        if(!repeat) {
            g.xferPlanner.pc_compute_requested = true;
        }
    }
    if(slotFired(Slot::SurfaceMap, ksc, kmod, g.binds)) {
        if(!repeat) {
            g.surfmap.compute_requested = true;
        }
    }
    if(slotFired(Slot::ResetWindows, ksc, kmod, g.binds)) {
        ui::ResetGui();
    }
    if(slotFired(Slot::Menu, ksc, kmod, g.binds) && !repeat) {
        // The title shares this slot but is already at the top: gate on Flight.
        if(sceneIs(g, SceneId::Flight)) {
            pushScene(g, SceneId::SpaceCenter);
        }
    }
    // One-key attitude-to-velocity: Z holds prograde, B holds retrograde --
    // pointing the ship mid-burn without opening a window.
    if(slotFired(Slot::SlewPrograde, ksc, kmod, g.binds) && !repeat) {
        // Same words as the window's buttons, so the toast reads identically.
        toggleSlew(g, SlewPrograde, "Prograde");
    }
    if(slotFired(Slot::SlewRetrograde, ksc, kmod, g.binds) && !repeat) {
        toggleSlew(g, SlewRetrograde, "Retrograde");
    }
    /* The same two against the AIR (#498): inside an atmosphere the conic pair
       aims at the ground's own motion. bindingMatches compares mod masks
       exactly, so Shift+Y cannot also fire plain Y. */
    if(slotFired(Slot::SlewAirPrograde, ksc, kmod, g.binds) && !repeat) {
        toggleSlew(g, SlewAirPrograde, "Air prograde");
    }
    if(slotFired(Slot::SlewAirRetrograde, ksc, kmod, g.binds) && !repeat) {
        toggleSlew(g, SlewAirRetrograde, "Air retrograde");
    }
    // The latch keeps engines lit with the key released; a plain thrust press
    // takes manual control back.
    if(slotFired(Slot::ThrustLatch, ksc, kmod, g.binds)) {
        if(!repeat) { toggleThrustLatch(g); }
    } else if(slotFired(Slot::Thrust, ksc, kmod, g.binds)
              && !repeat && g.thrust_latched) {
        g.thrust_latched = false;
        printf("Thrust latch: off (manual thrust)\n");
        g.toast("Thrust latch off");
    }
    // Gear brakes latch on the active ship (transient, like the thrust latch).
    if(slotFired(Slot::Brakes, ksc, kmod, g.binds) && !repeat) { toggleBrakes(g); }
    /* Stow/drop the landing gear (#1305). Refused while a strut bears the hull:
       the wheel leaves the collision body and ground law, so a parked plane would
       sink onto its fuselage -- asking what the struts do, not where the hull is,
       makes both directions work (#1309). The isEva() door is load-bearing: this
       handles the same G EvaGrab uses. [gear] is the row e2e reads. */
    if(slotFired(Slot::GearStow, ksc, kmod, g.binds) && !repeat && simWorld().ship != nullptr
       && !simWorld().ship->isEva()) {
        Vehicle *v = simWorld().ship;
        const char *refused = nullptr;
        if(v->gearParts.empty() && v->legParts.empty()) {
            refused = "no_gear";
            g.toast("%s carries no landing gear", v->displayName().c_str());
        } else if(v->gearBearing()) {
            /* One test, the honest one: is a strut carrying the hull this instant?
               Folding those would drop the fuselage onto the runway (#1305); the
               old ground-band gate asked where the hull is instead (#1309). */
            refused = "bearing";
            g.toast("%s is standing on its gear", v->displayName().c_str());
        } else if(!v->gearStowed && v->stowStrandsGear()) {
            /* #1310: if every ancestor of some strut is itself stowable, the fold has
               nowhere to put the wheel -- vehicle.cpp's fail-safe would leave an
               invisible collider. Decline the FOLD; releasing a latch is never
               refused, so a hull that arrives folded can always put its gear down. */
            refused = "no_host";
            g.toast("%s has nowhere to fold its gear", v->displayName().c_str());
        } else {
            v->setGearStowed(!v->gearStowed);
            g.toast("Gear %s", v->gearStowed ? "stowed" : "down");
        }
        printf("[gear] t=%.1fs ship=\"%s\" stowed=%d wheels=%zu legs=%zu bearing=%d%s%s\n",
               simWorld().time, v->displayName().c_str(), v->gearStowed ? 1 : 0,
               v->gearParts.size(), v->legParts.size(),
               v->gearBearing() ? 1 : 0,
               refused ? " refused=" : "", refused ? refused : "");
        fflush(stdout);
    }
}

/* Fixed scancodes (editor-local). An imgui text field owns the keyboard. */
void vabKeyActions(Game &g, SDL_Scancode ksc, Uint16 kmod, bool repeat) {
    if(ImGui::GetIO().WantCaptureKeyboard) { return; }
    if(ksc == SDL_SCANCODE_Q) { vabRotate(g, -5.0); }
    if(ksc == SDL_SCANCODE_E) { vabRotate(g, +5.0); }
    /* #1151: which stack end mates. A slot, not a fixed scancode, so the key map
       shows it; plain Z is free here -- the editor runs only vabKeyActions. */
    if(slotFired(Slot::VabFlip, ksc, kmod, g.binds) && !repeat) { vabFlip(g); }
    /* The six fitted orthographic views (#1229), fired only in the editor. Not
       repeat-gated: a held digit is the same view per frame, and the fit is cheap. */
    if(slotFired(Slot::VabViewNose, ksc, kmod, g.binds)) { vabSetView(g, VabView::Nose); }
    if(slotFired(Slot::VabViewTail, ksc, kmod, g.binds)) { vabSetView(g, VabView::Tail); }
    if(slotFired(Slot::VabViewRight, ksc, kmod, g.binds)) { vabSetView(g, VabView::Right); }
    if(slotFired(Slot::VabViewLeft, ksc, kmod, g.binds)) { vabSetView(g, VabView::Left); }
    if(slotFired(Slot::VabViewDorsal, ksc, kmod, g.binds)) { vabSetView(g, VabView::Dorsal); }
    if(slotFired(Slot::VabViewBelly, ksc, kmod, g.binds)) { vabSetView(g, VabView::Belly); }
    /* C in the editor gives the normal camera back: flightKeyActions owns the slot
       in flight, and a free ortho view with no way back would be a trap. */
    if(slotFired(Slot::ToggleCamMode, ksc, kmod, g.binds) && !repeat) { vabResetView(g); }
    /* Ctrl+Z (#1013): a Slot like the other one-shot edges, so the key map shows
       it; it still only fires here, because a staging edit only exists in the
       editor. No Ctrl+Y: autoStage is deterministic, so re-running it IS the redo. */
    if(slotFired(Slot::UndoStaging, ksc, kmod, g.binds) && !repeat) { vabUndoStaging(g); }
    if((ksc == SDL_SCANCODE_DELETE || ksc == SDL_SCANCODE_X) && !repeat) {
        /* Del DETACHES the selected subtree (Shift+Del truly deletes). A
           lone part is not a subassembly, so Del deletes it too. */
        if((kmod & SDL_KMOD_SHIFT) || g.vab.linkSel >= 0) { vabDeleteSelected(g); }
        else { vabDetachSelected(g); }
    }
    if(ksc == SDL_SCANCODE_ESCAPE && !repeat) {
        if(g.vab.linkMode) {
            g.vab.linkMode = false;   // the first Esc leaves link mode ...
            g.vab.linkFromId.clear();
        } else if(!g.vab.armed.empty() || g.vab.armedAsm >= 0) {
            // ... the next disarms whatever is armed ...
            g.vab.armed.clear();
            g.vab.armedAsm = -1;
            g.vab.ghostRoll = 0.0;
        } else {
            // ... then walks up the tree (vabClose logs + toasts like "Back").
            vabClose(g);
        }
    }
}

/* Same Esc slot as flight's, so rebinding moves both. */
void popKeyActions(Game &g, SDL_Scancode ksc, Uint16 kmod, bool repeat) {
    if(slotFired(Slot::Menu, ksc, kmod, g.binds) && !repeat) {
        popScene(g);   // the hub is the frame below
    }
}

/* Esc pops to the flight below, or is a no-op when the hub is the floor: it
   never exits to the title. Esc first dismisses an open Flight Summary. */
void hubKeyActions(Game &g, SDL_Scancode ksc, Uint16 kmod, bool repeat) {
    if(ImGui::GetIO().WantCaptureKeyboard) { return; }
    if(ksc == SDL_SCANCODE_ESCAPE && !repeat) {
        if(winOpen(W_FlightSummary)) {
            setWinOpen(W_FlightSummary, false);
            return;
        }
        if(g.sceneStack.size() > 1) {
            popScene(g);
        }
    }
}

void poll_events(Game &g) {
    SDL_Event ev;

    /* lmbPressed lives exactly one frame: set here, consumed after the imgui
       frame by vabClickAfterUI. Clearing on entry keeps a click made in another
       scene from placing a part when the VAB next opens. */
    g.lmbPressed = false;

    /* Modality is decided ONCE per batch: answerQuestion() runs the card's
       callback synchronously, so re-reading g.question per event would let a
       second event in the batch reach the scene under a card that is still up. */
    const bool modal = (g.question != nullptr);

    while (SDL_PollEvent(&ev)) {
        ImGui_ImplSDL3_ProcessEvent(&ev);
        if (ev.type == SDL_EVENT_QUIT) {
            g.running = false;
        }

        if (ev.type == SDL_EVENT_WINDOW_PIXEL_SIZE_CHANGED) {
            g.display.onResize(ev.window.data1, ev.window.data2);
            check_gl_error();

            g.postfx->Resize(ev.window.data1, ev.window.data2);
            check_gl_error();

            /* A minimized window reports 0x0: the camera must keep its old
               targets too -- w/h == 0 makes the aspect inf/NaN, which poisons
               the frustum angles and silently stops the terrain cull. */
            if(ev.window.data1 > 0 && ev.window.data2 > 0) {
                g.camera->setAspect((float)ev.window.data1 / (float)ev.window.data2);
                // the terrain LOD (screen-px budget) reads the live one
                g.camera->setViewport(ev.window.data1, ev.window.data2);
            }
            check_gl_error();
        }
        /* A pending question card is modal (#234): imgui still receives every
           event (the scrim stops clicks), but the game's OWN key/mouse handling
           stands down -- otherwise ESC popped a scene under a live card and its
           callback ran from a different scene. */
        if(modal) {
            /* Re-read g.question, do not trust the batch latch for the pointer:
               answerQuestion() destroys the card (a callback may open the NEXT
               one), so a second ESC in the batch would deref null. */
            if(ev.type == SDL_EVENT_KEY_DOWN && !ev.key.repeat
               && ev.key.scancode == SDL_SCANCODE_ESCAPE
               && g.question != nullptr) {
                // ESC = the card's last choice, "Cancel" in every card.
                const int n = (int)g.question->labels.size();
                if(n > 0) { g.answerQuestion(n - 1); }
            }
            /* A camera drag armed before the card must not stay armed: its
               release is swallowed here, so the orbit / MMB aim would follow the
               mouse with no button held (#919). */
            g.rmbCam = false;
            g.mmbCam = false;
            continue;
        }
        if(ev.type == SDL_EVENT_KEY_DOWN && g.rebind_capture_slot >= 0) {
            // Bare modifiers keep capturing; a combo binds on its non-modifier key.
            const SDL_Scancode sc = ev.key.scancode;
            const bool modKey = (sc == SDL_SCANCODE_LSHIFT)
                || (sc == SDL_SCANCODE_RSHIFT) || (sc == SDL_SCANCODE_LCTRL)
                || (sc == SDL_SCANCODE_RCTRL)  || (sc == SDL_SCANCODE_LALT)
                || (sc == SDL_SCANCODE_RALT);
            /* ESC cancels the capture instead of binding: it is this game's
               cancel key everywhere else (cards, link mode), and a bound ESC
               would also open the menu. Clicking the armed button cancels too. */
            if(sc == SDL_SCANCODE_ESCAPE) {
                g.rebind_capture_slot = -1;
                g.rebind_capture_append = false;
            } else if(sc != SDL_SCANCODE_UNKNOWN && !modKey) {
                /* Alt is not a bindable modifier (#1164): relevantMods strips it,
                   so no chord that the matching rule can never fire gets recorded. */
                const Uint16 mods = relevantMods(ev.key.mod);
                std::vector<KeyBind> &v =
                    g.binds.perSlot[(size_t)g.rebind_capture_slot];
                /* A slot backs a LIST (#1148); replacing the whole list used to be the
                   only thing a capture could do, so binding a second key cost the rest
                   (#1154). */
                if(!g.rebind_capture_append) { v.clear(); }
                switch(bindAppend(v, KeyBind{sc, mods})) {
                    case BindAdd::Duplicate: g.toast("That slot already has that key"); break;
                    case BindAdd::Full:      g.toast("A slot can back at most 4 keys");  break;
                    case BindAdd::Added: break;
                }
                g.rebind_capture_slot = -1;   // captured: back to idle
                g.rebind_capture_append = false;
            }
        } else if(ev.type == SDL_EVENT_KEY_DOWN
                  && !ImGui::GetIO().WantTextInput) {
        /* An imgui text field owns the keyboard (#114). The gate stands here, not
           per handler, so the scene-neutral one-shots and the key map share one
           rule. WantTextInput, NOT WantCaptureKeyboard -- the latter also covers
           nav focus, swallowing F1/TAB/ESC after a click. The rebind branch above
           is outside the gate on purpose: the pressed key IS the value edited. */
            const SDL_Scancode ksc = ev.key.scancode;
            const Uint16 kmod = ev.key.mod;
            /* Scene-neutral slots: these work in flight AND in the editor. */
            // Not on key repeat: holding F12 would queue a shot per repeat and
            // pile up full-frame buffers behind the (slow) PNG encoder.
            if(!ev.key.repeat && slotFired(Slot::Screenshot, ksc, kmod, g.binds)) {
                g.screenshot_requested = true;
            }
            if(slotFired(Slot::Wireframe, ksc, kmod, g.binds)) {
                if(g.poly_mode == false) {
                    glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
                    g.poly_mode = true;
                } else {
                    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
                    g.poly_mode = false;
                }
            }
            /* Flips the SAME flag the Settings checkbox writes, never a second
               one that could disagree. Scene-neutral: arming it before a plane
               change is the point. */
            if(slotFired(Slot::ToggleOrbitPlane, ksc, kmod, g.binds)) {
                if(!ev.key.repeat) {
                    g.draw_orbit_plane = !g.draw_orbit_plane;
                    g.toast("Orbital plane %s",
                            g.draw_orbit_plane ? "on" : "off");
                }
            }
            // F4: force-overlay arrows for the last substep (debug aid). Recording
            // is gated to piloting scenes in tick.cpp, which clears stale vectors.
            if(slotFired(Slot::ToggleForceOverlay, ksc, kmod, g.binds)) {
                if(!ev.key.repeat) {
                    g.show_force_overlay = !g.show_force_overlay;
                    g.toast("Force overlay %s",
                            g.show_force_overlay ? "on" : "off");
                }
            }
            if(slotFired(Slot::ToggleWindows, ksc, kmod, g.binds)) {
                if(!ev.key.repeat) {
                    g.toggle_windows();
                }
            }
            // Scene-neutral, but still gated on the scene owning the window --
            // which is what keeps F2 (flight-only TELEMETRY) a no-op elsewhere.
            if(slotFired(Slot::DebugInfo, ksc, kmod, g.binds)) {
                if(!ev.key.repeat && winInScene(g, W_Debug)) {
                    setWinOpen(W_Debug, !winOpen(W_Debug));
                }
            }
            if(slotFired(Slot::Telemetry, ksc, kmod, g.binds)) {
                if(!ev.key.repeat && winInScene(g, W_Telemetry)) {
                    setWinOpen(W_Telemetry, !winOpen(W_Telemetry));
                }
            }
            /* F5/F9 are scene-neutral. gameRunning gates the no-game states: a
               title-screen F5 would mint a phantom game dir. */
            if(!ev.key.repeat && gameRunning(g)) {
                if(slotFired(Slot::Quicksave, ksc, kmod, g.binds)) {
                    g.quicksave();
                }
                if(slotFired(Slot::Quickload, ksc, kmod, g.binds)) {
                    g.quickload();
                }
            }
            /* Time warp is a GLOBAL clock, so pause/resume is reachable anywhere. */
            if(slotFired(Slot::WarpUp, ksc, kmod, g.binds)) { warpUp(g); }
            if(slotFired(Slot::WarpDown, ksc, kmod, g.binds)) { warpDown(g); }

            /* Scene-jump slots, unbound by default (#1507). Gated on
               gameRunning; GoFlight needs an active ship. Text-field digits
               never reach here: the WantTextInput gate covers the block. */
            if(!ev.key.repeat && gameRunning(g)) {
                if(slotFired(Slot::GoSpaceCenter, ksc, kmod, g.binds)) {
                    goScene(g, SceneId::SpaceCenter);
                }
                if(simWorld().ship != nullptr && slotFired(Slot::GoFlight, ksc, kmod, g.binds)) {
                    enterFlight(g);
                    g.syncShipFocus();
                }
                if(slotFired(Slot::GoTracking, ksc, kmod, g.binds)) {
                    goScene(g, SceneId::TrackingStation);
                }
                if(slotFired(Slot::GoVab, ksc, kmod, g.binds)) {
                    goScene(g, SceneId::Vab);
                }
            }

            // The live scene owns the key map.
            curScene(g).keys(g, ksc, kmod, ev.key.repeat);
        }
        if(ev.type == SDL_EVENT_MOUSE_BUTTON_DOWN) {
            if(ev.button.button == SDL_BUTTON_LEFT) { g.lmbPressed = true; }
            // RMB over 3D (not over a UI window) moves the camera.
            if(ev.button.button == SDL_BUTTON_RIGHT &&
               !ImGui::GetIO().WantCaptureMouse) {
                g.rmbCam = true;
                g.rmbDownX = ev.button.x;
                g.rmbDownY = ev.button.y;
                g.rmbDownMs = SDL_GetTicks();
                g.rmbMoved = 0;
            }
            // MMB over 3D pans the AIM: the camera keeps its place and the
            // subject slides in the frame (#919).
            if(ev.button.button == SDL_BUTTON_MIDDLE &&
               !ImGui::GetIO().WantCaptureMouse) {
                g.mmbCam = true;
                g.mmbDownMs = SDL_GetTicks();
                g.mmbMoved = 0;
            }
        }
        if(ev.type == SDL_EVENT_MOUSE_BUTTON_UP) {
            if(ev.button.button == SDL_BUTTON_RIGHT) {
                g.rmbCam = false;
                /* A short, still RMB press is a CLICK; a moved one was the
                   camera drag. Flight picks a part, the VAB the build part. */
                if(!ImGui::GetIO().WantCaptureMouse
                   && g.rmbMoved < kPickClickPx
                   && SDL_GetTicks() - g.rmbDownMs < kPickClickMs) {
                    if(sceneIs(g, SceneId::Flight)) {
                        pickAt(g, ev.button.x, ev.button.y);
                    } else if(sceneIs(g, SceneId::Vab)) {
                        vabPickPart(g, ev.button.x, ev.button.y);
                    }
                }
            }
            if(ev.button.button == SDL_BUTTON_MIDDLE) {
                // The same click test as RMB: still and brief is a tap, which
                // recentres the subject. MMB clicks mean nothing otherwise.
                if(g.mmbCam && !ImGui::GetIO().WantCaptureMouse
                   && g.mmbMoved < kPickClickPx
                   && SDL_GetTicks() - g.mmbDownMs < kPickClickMs) {
                    // Toast only if there was something to undo; the reset itself
                    // is unconditional -- it also clears a free-cam excursion's framing.
                    const bool panned = g.camera->mode == CAM_ORBIT
                        && (g.camera->panYaw != 0.0 || g.camera->panPitch != 0.0);
                    g.camera->resetPan();
                    if(panned) {
                        g.toast("Camera: aim centred");
                    }
                }
                g.mmbCam = false;
            }
        }
        if(ev.type == SDL_EVENT_MOUSE_MOTION) {
            // The VAB polls this for hover/place/select (vabUpdate), so it has
            // to be maintained here rather than read from SDL_GetMouseState.
            g.mposX = (int)ev.motion.x;
            g.mposY = (int)ev.motion.y;
            if(g.rmbCam && !ImGui::GetIO().WantCaptureMouse) {
                g.rmbMoved += std::abs(ev.motion.xrel)
                            + std::abs(ev.motion.yrel);
                g.camera->RotateY(-ev.motion.xrel / Camera::kCamOrbitPx);
                g.camera->Pitch(ev.motion.yrel / Camera::kCamOrbitPx);
            }
            if(g.mmbCam && !ImGui::GetIO().WantCaptureMouse) {
                g.mmbMoved += std::abs(ev.motion.xrel)
                            + std::abs(ev.motion.yrel);
                g.camera->PanPx(ev.motion.xrel, ev.motion.yrel);
            }
        }
        if(ev.type == SDL_EVENT_MOUSE_WHEEL) {
            if(!ImGui::GetIO().WantCaptureMouse) {
                /* #1069: in FLIGHT the wheel changes FOV where it has no other
                   job; Orbit's wheel is the distance zoom, so there FOV rides
                   ALT. Transient: leaving Flight restores the configured figure
                   (scene.cpp flightExit). Wheel UP narrows the frustum. */
                const bool flight = (curSceneId(g) == SceneId::Flight);
                bool alt = false;
                const bool *ks = SDL_GetKeyboardState(nullptr);
                if(ks[SDL_SCANCODE_LALT] || ks[SDL_SCANCODE_RALT]) { alt = true; }
                else {
                    /* --sim-press keydowns do NOT update SDL_GetKeyboardState
                       (siminput.h), so the live press windows are consulted too. */
                    for(const SimKeyPress &p : g.args.sim_presses) {
                        if(p.down_sent && !p.up_sent
                           && (p.sc == SDL_SCANCODE_LALT
                               || p.sc == SDL_SCANCODE_RALT)) { alt = true; break; }
                    }
                }
                if(flight && (alt || g.camera->mode != CAM_ORBIT)) {
                    g.camera->setFov(g.camera->fov
                                     - (float)ev.wheel.y * (float)glm::radians(5.0));
                    g.toast("Camera: FOV %.0f deg (this flight only)",
                            glm::degrees(g.camera->fov));
                } else {
                    g.camera->wheel(ev.wheel.y);
                }
            }
        }
    }
}

// Right-stick camera turntable rate, rad/s at full deflection.
constexpr double kPadTurnRate = 2.5;

/* Per-frame gamepad input that is not a flight stick command: the camera
   turntable and the one-shot buttons. The main loop calls this after
   gamepad.poll(); the flight sticks are read per tick in tick.cpp instead. */
void gamepadActions(Game &g) {
    const Gamepad &pad = g.gamepad;
    if(!pad.connected()) { return; }

    // Right stick: the camera turntable. Signs match the mouse drag above, so
    // the stick turns the view the way dragging does. Camera::RotateY/Pitch no-op
    // outside orbit/free cam, so this is safe in every mode.
    const float cx = pad.camX();
    const float cy = pad.camY();
    if(cx != 0.0f || cy != 0.0f) {
        g.camera->RotateY(-cx * kPadTurnRate * simWorld().dt);
        g.camera->Pitch( cy * kPadTurnRate * simWorld().dt);
    }

    // Buttons on the press edge: time warp, brakes, the UI windows, thrust latch.
    if(pad.pressed(Gamepad::Button::Triangle))   { warpUp(g); }
    if(pad.pressed(Gamepad::Button::Cross))      { warpDown(g); }
    if(pad.pressed(Gamepad::Button::Square))     { toggleBrakes(g); }
    if(pad.pressed(Gamepad::Button::Circle))     { g.toggle_windows(); }
    if(pad.pressed(Gamepad::Button::RightStick)) { toggleThrustLatch(g); }
}

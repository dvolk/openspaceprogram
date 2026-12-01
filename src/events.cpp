// events.cpp -- input-event dispatch (see events.h).
#include "events.h"

#include <cstdio>
#include <cstdlib>   // std::abs

#include <GL/glew.h>   // glPolygonMode + GL constants

#include "eva.h"        // Kerbal
#include "pick.h"       // flightAimAtPart (--ui-focus SHIP/PART)
#include "siminput.h"   // SimKeyPress, SimMouseAction
#include "uiinput.h"    // emit_ui_input
#include "gldebug.h"    // check_gl_error()
#include "uiwins.h"     // winOpen / setWinOpen
#include "vab.h"        // vabRotate / vabDeleteSelected

#include "../middleware/imgui/imgui.h"
#include "../middleware/imgui/backends/imgui_impl_sdl3.h"

/* Which modifier bits a keysym stands for. SDL reports the bits on every key
   event and imgui derives io.KeyMods from THOSE (imgui_impl_sdl3.cpp:371), not
   from the keysym -- so a pushed LSHIFT with mod 0 lands in imgui's key array as
   ImGuiKey_LeftShift and KeyMods never sees Shift at all. Anything in the UI that
   reads a modifier (the VAB placement buttons' coarse step, #1047) then reads the
   unmodified value under --sim-press, while it works on a real keyboard. */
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
        /* What is held when this event goes out, not just what this event is. A
           real keyboard carries the live modifier bits on EVERY event, and imgui
           ASSIGNS io.KeyMods from them (imgui_impl_sdl3.cpp:371) -- so an event
           that reports 0 mid-hold wipes the modifier for everything downstream,
           and a case that holds LSHIFT over a click loses it again as soon as any
           other scripted key falls due inside that window. Built from the press
           state rather than from the clock, so the order the case lists its
           presses in is the order they physically went down: a press that has not
           been sent yet is not under the finger. The release event skips itself,
           which is what clears the bit. Ties go by that same order: presses fall
           due as the case lists them and are never sorted, so two presses at one
           identical timestamp need the modifier listed FIRST to count as held
           under the other. Every case spaces them by hundreds of ms, which is the
           honest way to write it. */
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
       PART; projectPixel turns it into the pixel the pick would hit there, so the
       case carries no coordinate that only means something in one framing. It
       pushes a real MOTION, so the cursor moves for imgui and the VAB hover
       alike, and the raycast pick still decides what is under it -- an occluded
       part selects its occluder, and the case sees that.
       Bare PART_ID aims at the VAB build; SHIP/PART_ID aims at a part of a ship
       in the world (the Flight scene's part windows are opened by RMB-picking a
       part, so they need this too); PART_ID#NODE_ID aims at one of the build
       part's STACK NODES, which is where a stacking click actually lands (#1245).
       VAB part ids never contain '/' or '#'.
       Deliberately emitted BEFORE --sim-mouse: a case aims at 1000 and clicks at
       1100, and under a coarse --frame-cap both can fall due in one batch. The
       MOTION has to be in that batch ahead of the click, or the click lands on
       the stale cursor. */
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
        /* Gate the scene here rather than inside the aim: these pixels only
           mean ship parts in Flight, and from another scene they mean something
           else entirely -- the aim would either lie about clickability or land
           on an unrelated pixel. */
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

    /* --ui-click / --ui-list. The hook in uiinput.cpp, not this call, does the
       work: it must run inside imgui's NewFrame, after the SDL3 backend has
       queued the live cursor. */
    emit_ui_input(g);
}

/* Engage/disengage an Autopilot mode from a key. The mutually-exclusive,
   held-until-toggled RULE is not here -- it lives in Command()'s Sas case, so the
   keys, the Autopilot window and an autopilot law all mean the same thing by an
   engage (#424). This site only reads the state back to say what happened.
   Gated on isEva() because tick.cpp applies slewRequest only to ships -- a toast
   there would promise a slew that never happens. Free cam is NOT a reason to
   refuse: the ship still simulates. */
static void toggleSlew(Game &g, SlewMode m, const char *name) {
    Vehicle *ship = g.ship;
    if(ship == nullptr || ship->isEva()) { return; }
    ship->Command(ShipCmd(Sas, m), true);   // latch is state; tick.cpp gates the effect
    const bool engaged = (ship->slewRequestMode() == m);
    printf("Autopilot: %s %s\n", name, engaged ? "engaged" : "off");
    g.toast("Autopilot: %s %s", name, engaged ? "engaged" : "off");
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
        const bool first_ok = g.ship && !g.ship->isEva();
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
    /* Fleet cycling (#1148): ']' -- and still F6 -- steps forward, '[' steps back,
       both wrap. One-shot. The whole fleet is in play: every vehicle the walk
       returns is flyable (a seated kerbal is a seat on its capsule Part, not a
       vehicle -- part.h) and a walking kerbal still cycles. Narrowing the walk to
       one body or to the camera's vicinity is the ticket's stated later. */
    const bool shipFwd = slotFired(Slot::NextShip, ksc, kmod, g.binds);
    const bool shipBack = slotFired(Slot::PrevShip, ksc, kmod, g.binds);
    if((shipFwd || shipBack) && !repeat) {
        const std::vector<Vehicle *> &all = g.vehicles;
        const size_t n = all.size();
        if(n > 1) {
            for(size_t i = 0; i < n; i++) {
                if(all[i] != g.ship) { continue; }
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
        // EVA: space is the jump key (an edge the arm consumes; eva.h pressJump).
        // Not from free cam: nothing arms a suit there, so the edge would sit in
        // jumpPressed until the camera came back and then fire an unasked 2.5 m/s
        // hop (#215, the same class as #578's landing hop). Pause is different on
        // purpose -- there the press waits for the sim, like every held key.
        if(!repeat && g.ship && g.ship->isEva() && g.camera->mode != CAM_FREE) {
            static_cast<Kerbal *>(g.ship)->pressJump();
        }
        // No staging from free cam or with time stopped.
        if(!repeat && g.ship && g.camera->mode != CAM_FREE && g.time_accel > 0
           && !g.ship->isEva()) {
            g.stage();
        }
    }
    if(slotFired(Slot::EvaGrab, ksc, kmod, g.binds)) {
        // Ladder grab / let-go (#1073): an edge the arm consumes, like the
        // jump. Same doors -- not from free cam (nothing arms a suit there).
        if(!repeat && g.ship && g.ship->isEva() && g.camera->mode != CAM_FREE) {
            static_cast<Kerbal *>(g.ship)->pressGrab();
        }
    }
    if(slotFired(Slot::Undock, ksc, kmod, g.binds)) {
        if(!repeat && g.ship && g.camera->mode != CAM_FREE && g.time_accel > 0
           && !g.ship->isEva()) {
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
    /* One-key attitude-to-velocity: Z holds prograde, B holds retrograde. The
       Autopilot window's toggles on keys -- opening a window to point the ship
       mid-burn is the friction that makes transfers unusable. */
    if(slotFired(Slot::SlewPrograde, ksc, kmod, g.binds) && !repeat) {
        // Same words as the window's buttons, so the toast reads identically.
        toggleSlew(g, SlewPrograde, "Prograde");
    }
    if(slotFired(Slot::SlewRetrograde, ksc, kmod, g.binds) && !repeat) {
        toggleSlew(g, SlewRetrograde, "Retrograde");
    }
    /* The same two against the AIR (#498). Inside an atmosphere the conic pair above
       aims at the ground's own motion -- Kerbin carries the sea-level surface ~175 m/s,
       which swamps an 80 m/s airframe and puts a prograde hold 16 deg off a nose the
       aero says is dead on the flow. bindingMatches compares mod masks exactly, so the
       Shift+Y chord cannot also fire plain Y. */
    if(slotFired(Slot::SlewAirPrograde, ksc, kmod, g.binds) && !repeat) {
        toggleSlew(g, SlewAirPrograde, "Air prograde");
    }
    if(slotFired(Slot::SlewAirRetrograde, ksc, kmod, g.binds) && !repeat) {
        toggleSlew(g, SlewAirRetrograde, "Air retrograde");
    }
    // The latch keeps engines lit with the key released; a plain thrust press
    // takes manual control back.
    if(slotFired(Slot::ThrustLatch, ksc, kmod, g.binds)) {
        if(!repeat) {
            g.thrust_latched = !g.thrust_latched;
            printf("Thrust latch: %s\n", g.thrust_latched ? "engaged" : "off");
            g.toast("Thrust latch %s", g.thrust_latched ? "engaged" : "off");
        }
    } else if(slotFired(Slot::Thrust, ksc, kmod, g.binds)
              && !repeat && g.thrust_latched) {
        g.thrust_latched = false;
        printf("Thrust latch: off (manual thrust)\n");
        g.toast("Thrust latch off");
    }
    // Gear brakes latch on the active ship (transient, like the thrust latch).
    if(slotFired(Slot::Brakes, ksc, kmod, g.binds) && !repeat && g.ship != nullptr) {
        g.ship->brakesOn = !g.ship->brakesOn;
        g.toast("Brakes %s", g.ship->brakesOn ? "on" : "off");
    }
    /* Stow or drop the whole hull's landing gear (#1305). The wheel leaves the
       collision body, the drag silhouette and the ground law, so it is refused while
       the hull is standing on it: a plane parked on the runway must not be allowed to
       sink onto its own fuselage. Asking what the struts are doing -- not where the
       hull is -- is what makes both directions work (#1309); the one other refusal is
       a hull that has nowhere to fold to (#1310, below). [gear] is the row e2e reads:
       the latch that landed, or why it did not.
       The isEva() door is load-bearing, not tidiness: EvaGrab is plain G as well and
       is handled in THIS function (not an EVA-only one), so a kerbal wearing no gear
       would answer every ladder grab with "carries no landing gear". */
    if(slotFired(Slot::GearStow, ksc, kmod, g.binds) && !repeat && g.ship != nullptr
       && !g.ship->isEva()) {
        Vehicle *v = g.ship;
        const char *refused = nullptr;
        if(v->gearParts.empty() && v->legParts.empty()) {
            refused = "no_gear";
            g.toast("%s carries no landing gear", v->displayName().c_str());
        } else if(v->gearBearing()) {
            /* One test, and it is the honest one: is a strut carrying the hull this
               instant? Folding those would drop the fuselage onto the runway (#1305).
               The old gate also refused anything inside isGrounded()'s ground band,
               which is 100 m of ALTITUDE and under 3 m/s of speed, so a hull hovering
               20 m up could not stow its gear, and a hull resting on its skin with its
               gear folded inside it -- the one that needs the latch most -- got the
               toast "is standing on its gear" from a latch that had nothing to stand
               on (#1309). Both are the same mistake: asking where the hull is instead
               of what the suspension is doing. The suspension answers for a rolling
               takeoff run (which isGrounded() waves through above 3 m/s) and for a
               belly-resting hull alike. */
            refused = "bearing";
            g.toast("%s is standing on its gear", v->displayName().c_str());
        } else if(!v->gearStowed && v->stowStrandsGear()) {
            /* #1310: every ancestor of some strut is itself stowable, so the fold has
               nowhere to put the wheel's kilograms except the wheel's own compound
               entry. That is the fail-safe in vehicle.cpp: mass stays exact, but the
               part keeps a collision hull while losing its mesh, its silhouette and its
               ground law -- the ship then bumps into things on a collider nobody can
               see. Decline the FOLD. Note the gearStowed test: releasing a latch is
               never refused, so a hull that arrives folded (a save written before this
               rule) can always put its gear down again. */
            refused = "no_host";
            g.toast("%s has nowhere to fold its gear", v->displayName().c_str());
        } else {
            v->setGearStowed(!v->gearStowed);
            g.toast("Gear %s", v->gearStowed ? "stowed" : "down");
        }
        printf("[gear] t=%.1fs ship=\"%s\" stowed=%d wheels=%zu legs=%zu bearing=%d%s%s\n",
               g.time, v->displayName().c_str(), v->gearStowed ? 1 : 0,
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
    /* #1151: which stack end mates. A slot, not a fixed scancode like Q/E, so the
       key map shows it and a player can move it. Plain Z is free in this handler --
       the editor scene runs only vabKeyActions, so SlewPrograde (also plain Z) does
       not see the press. */
    if(slotFired(Slot::VabFlip, ksc, kmod, g.binds) && !repeat) { vabFlip(g); }
    /* The six fitted orthographic views (#1229), slots on 5,6,7,8,9,0 and fired
       only here, in the editor: the same digits a player would reach for, with
       the free-cam C below as the way back out. Not repeat-gated on purpose for
       the views (a held digit is one view per frame, all the same view, and the
       fit is cheap), and the toast says how to leave, because a view that changes
       the whole picture with no visible key is alarming. */
    if(slotFired(Slot::VabViewNose, ksc, kmod, g.binds)) { vabSetView(g, VabView::Nose); }
    if(slotFired(Slot::VabViewTail, ksc, kmod, g.binds)) { vabSetView(g, VabView::Tail); }
    if(slotFired(Slot::VabViewRight, ksc, kmod, g.binds)) { vabSetView(g, VabView::Right); }
    if(slotFired(Slot::VabViewLeft, ksc, kmod, g.binds)) { vabSetView(g, VabView::Left); }
    if(slotFired(Slot::VabViewDorsal, ksc, kmod, g.binds)) { vabSetView(g, VabView::Dorsal); }
    if(slotFired(Slot::VabViewBelly, ksc, kmod, g.binds)) { vabSetView(g, VabView::Belly); }
    /* C in the editor means "give me the normal camera back". flightKeyActions
       owns that slot for a ship in flight; nothing else consumed it, and a free
       orthographic view with no way back would be a trap. */
    if(slotFired(Slot::ToggleCamMode, ksc, kmod, g.binds) && !repeat) { vabResetView(g); }
    /* Ctrl+Z (#1013), a Slot like the game's other one-shot edges rather than one of the
       fixed editor scancodes above: the player has to be able to find it in the key map and
       move it, and an undo is not VAB-scene-only for long. It still only fires here, in
       vabKeyActions, because a staging edit only exists in the editor.

       Reachable from --sim-press as a chord the case builds by hand: hold LCTRL over a
       window that covers the Z press, and held_mods above puts the bit on that event so
       slotFired sees Ctrl+Z. The e2e drives the Staging window's Undo button instead --
       same vabUndoStaging, same reconciliation -- because that path does not depend on
       two scripted presses lining up. No Ctrl+Y: autoStage is deterministic, so pressing
       it again is the redo, and a single retype is still a retype. */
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

    /* lmbPressed lives exactly one frame: set here, consumed later in the same
       loop iteration by vabClickAfterUI -- deliberately after the imgui frame,
       so the gate is this frame's WantCaptureMouse. Clearing on entry is what
       keeps a click made in another scene from placing a part when the VAB
       next opens. */
    g.lmbPressed = false;

    /* Modality is decided ONCE per batch: answerQuestion() runs the card's
       callback synchronously inside this loop, so re-reading g.question per
       event would let a second event in the same batch reach the scene under a
       card that is still up. */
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

            /* A minimized window reports 0x0 and PostFX::Resize keeps its old
               targets for that; the camera must do the same. w/h == 0 makes the
               aspect inf or NaN, which builds a degenerate projection and
               poisons the frustum angles the terrain cull reads -- the cull
               silently stops culling until a real size arrives. */
            if(ev.window.data1 > 0 && ev.window.data2 > 0) {
                g.camera->setAspect((float)ev.window.data1 / (float)ev.window.data2);
                // the terrain LOD (screen-px budget) reads the live one
                g.camera->setViewport(ev.window.data1, ev.window.data2);
            }
            check_gl_error();
        }
        /* A pending question card is modal (#234). imgui still receives every
           event -- the scrim drawn under the card (drawQuestion) is what stops
           clicks reaching the windows behind -- but the game's OWN key and
           mouse handling stands down. Otherwise ESC popped a scene under a live
           card and its callback then ran from a different scene (its [g]
           captures outliving the scene that asked). */
        if(modal) {
            /* Re-read g.question, do not trust the batch latch for the pointer:
               answerQuestion() destroys the card (and a callback may open the
               NEXT one), so a second ESC in the same batch dereferenced a null
               unique_ptr -- two taps of ESC on a confirm card is a segfault. The
               batch stays modal either way: swallowing the press beats letting it
               reach the scene. */
            if(ev.type == SDL_EVENT_KEY_DOWN && !ev.key.repeat
               && ev.key.scancode == SDL_SCANCODE_ESCAPE
               && g.question != nullptr) {
                // ESC = the card's last choice, "Cancel" in every card.
                const int n = (int)g.question->labels.size();
                if(n > 0) { g.answerQuestion(n - 1); }
            }
            /* A camera drag that started before the card must not stay armed:
               its release is swallowed here and neither flag is cleared
               anywhere else, so the orbit would follow the mouse -- or, for
               MMB, the aim would slide across the frame (#919) -- with no
               button held. */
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
            if(sc != SDL_SCANCODE_UNKNOWN && !modKey) {
                /* Alt is not a bindable modifier (#1164): relevantMods strips it, so
                   holding Alt mid-capture changes nothing rather than recording a
                   chord that the matching rule can never fire. */
                const Uint16 mods = relevantMods(ev.key.mod);
                std::vector<KeyBind> &v =
                    g.binds.perSlot[(size_t)g.rebind_capture_slot];
                v.clear();
                v.push_back(KeyBind{sc, mods});
                g.rebind_capture_slot = -1;   // captured: back to idle
            }
        } else if(ev.type == SDL_EVENT_KEY_DOWN
                  && !ImGui::GetIO().WantTextInput) {
        /* An imgui text field owns the keyboard (#114). The gate stands here
           rather than in each handler so the scene-neutral one-shots AND the
           scene's own key map share one rule: '.' and ',' are warp keys, ','
           also pauses, TAB hides the windows and F5/F9 save and load -- all of
           which fired mid-typing, in the same keystroke that put the character
           in the field (ImGui_ImplSDL3_ProcessEvent runs first). Measured on the
           New Game name field: '.' printed "[toast] Time accel: 10x".
           WantTextInput, not WantCaptureKeyboard: the latter is also true while a
           button or a combo holds the nav focus, which would swallow F1/TAB/ESC
           after an ordinary click. The scene handlers keep their own, stricter
           WantCaptureKeyboard bail (vabKeyActions, hubKeyActions) -- that is the
           pre-existing "do not steer while a widget has the nav focus" rule, and
           the gate here is only the floor beneath it. The rebind-capture branch
           above is outside the gate on purpose: while a capture is armed, the
           key the player presses IS the value being edited. */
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
            /* The orbital-plane overlay is a render toggle like wireframe, but
               the moment it is wanted is mid-burn -- so it flips the SAME flag
               the Settings checkbox writes (Game::draw_orbit_plane), never a
               second one that could disagree with the window. Scene-neutral:
               arming it before a plane change is the point, and a flag with no
               ship under it just sits there. */
            if(slotFired(Slot::ToggleOrbitPlane, ksc, kmod, g.binds)) {
                if(!ev.key.repeat) {
                    g.draw_orbit_plane = !g.draw_orbit_plane;
                    g.toast("Orbital plane %s",
                            g.draw_orbit_plane ? "on" : "off");
                }
            }
            /* F4: the force overlay -- arrows for the engine/RCS/aero
               forces the last simulated substep applied to the active ship
               (debug aid, no Settings mirror). Recording is gated to
               piloting scenes in tick.cpp, which also clears stale vectors
               on the off edge. */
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
            /* F1 / F2: diagnostic overlays. Scene-neutral because GAME DEBUG is
               in every scene set -- its dev options (the Load sheet's save
               roots, save.h) are needed before a game exists, and F1 is how you
               reach them. Still gated on the scene owning the window, which is
               what keeps F2 (flight-only TELEMETRY) a no-op outside flight. */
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
            if(slotFired(Slot::WarpUp, ksc, kmod, g.binds)) {
                // Crossing into rails warp (>= kRailsWarp) requires every ship
                // to be rail-eligible; otherwise the step is refused.
                const int next = (g.time_accel == 0) ? 1 : g.time_accel * 10;
                if(next > kMaxWarp) {
                    g.toast("Max warp reached (%dx)", kMaxWarp);
                } else if(next < kRailsWarp || g.enter_rails_warp()) {
                    // enter_rails_warp toasted the refusal reason itself.
                    g.time_accel = next;
                    if(next >= kRailsWarp) {
                        g.toast("Time accel: %dx (rails)", next);
                    } else {
                        g.toast("Time accel: %dx", next);
                    }
                }
            }
            if(slotFired(Slot::WarpDown, ksc, kmod, g.binds)) {
                if(g.time_accel > 1) {
                    const bool leaving_rails_warp =
                        (g.time_accel >= kRailsWarp) && (g.time_accel / 10 < kRailsWarp);
                    g.time_accel /= 10;
                    if(leaving_rails_warp && g.ship != nullptr) {
                        // Only the active ship re-enters physics; idle ones stay parked.
                        g.ship->leaveRails(g.time);
                    }
                    g.toast("Time accel: %dx", g.time_accel);
                }
                else if(g.time_accel == 1) {
                    g.time_accel = 0;
                    g.toast("Time accel: paused");
                }
            }

            /* Scene-switch shortcuts (1/2/3/4). Gated two ways here and one above:
               gameRunning, and GoFlight needs an active ship + syncShipFocus
               (enterFlight skips its enter when the base is already Flight).
               Digits typed in a text field never reach here at all: the
               WantTextInput gate on the branch covers the whole block. */
            if(!ev.key.repeat && gameRunning(g)) {
                if(slotFired(Slot::GoSpaceCenter, ksc, kmod, g.binds)) {
                    goScene(g, SceneId::SpaceCenter);
                }
                if(g.ship != nullptr && slotFired(Slot::GoFlight, ksc, kmod, g.binds)) {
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
                   camera drag (RMB orbits in both scenes). Flight picks a part
                   and opens its window; the VAB opens the same kind of dossier
                   for the build part under the cursor. */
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
                    // Only say something if there was something to undo -- the
                    // gesture is invisible until the subject is off-centre, and
                    // a toast on every accidental click would be noise. (The
                    // zero itself is unconditional: it also clears a framing
                    // that a free-cam excursion is carrying.)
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
                /* #1069: in FLIGHT the scroll wheel changes the FIELD OF VIEW
                   where it has no other job. Orbit mode's wheel is the distance
                   zoom (flight/876 pins it), so there FOV rides ALT; free and
                   first cam had a dead wheel, so plain wheel serves. Transient
                   by design: args.camFovDeg and settings.json never move, and
                   leaving Flight puts the configured figure back on the shared
                   camera (scene.cpp flightExit), so a scrolled flight cannot
                   repaint the VAB, the hub scenes or the title. Zoom-in
                   semantics follow the orbit zoom: wheel UP narrows the
                   frustum; setFov clamps [10,120] deg (camera.cpp). */
                const bool flight = (curSceneId(g) == SceneId::Flight);
                bool alt = false;
                const bool *ks = SDL_GetKeyboardState(nullptr);
                if(ks[SDL_SCANCODE_LALT] || ks[SDL_SCANCODE_RALT]) { alt = true; }
                else {
                    /* --sim-press keydowns go through the queue, which does NOT
                       update SDL_GetKeyboardState (siminput.h), so the live
                       windows are consulted the way SlotProbe::held does. */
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

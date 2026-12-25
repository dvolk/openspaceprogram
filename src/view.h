// view.h -- the presentation surface the sim kernel writes to (#1685 S4.7b).
// Light by design: no SDL, no Game, no GL. The kernel TU reaches View + ToastMsg
// + simToast through this, not the Game TU's heavy header. View's references
// point at types declared elsewhere (ShipView in shipview.h, Camera in
// camera.h, RecRing in recorder.h, Audio in audio.h) -- forward-declared here so
// this stays light; a caller that CONSTRUCTS a View includes those.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "sink.h"   // Sink: simToast's log outlet

class Camera;
class Audio;
struct RecRing;
struct ShipView;

// Toast lifetimes: wall-clock for UI toasts and live runs; sim toasts
// under --sim-steps age on the scripted clock (simToast, #1685 §6).
static const double kToastLife = 3.0;
static const int kToastVisible = 3;

struct ToastMsg {
    std::string text;
    double born;   // seconds: SDL_GetTicks()*0.001 (UI + live); scripted clock under --sim-steps (simToast)
};

/* Presentation collaborators (#1685 P1 step 4): step WRITES request flags,
   the toast queue and the free-cam pose, and READS cam_speed/ship_view/
   map_plane. All references into Game -- the adapter acts on the writes (step
   3's idiom). */
struct View {
    Camera *&cam;                 // alias of Game::camera: assigned once post-ctor
    int &cam_speed;               // events.cpp changes it; step reads it per free-cam tick
    bool &impactFlashRequested;   // step sets on a player-ship impact; adapter clears it
    const ShipView &ship_view;    // the render-frame snapshot: ref plane + recSample columns
    const int &map_plane;         // the orbit map's RefPlaneMode: [orbitlog] ref plane
    std::vector<ToastMsg> &toasts;   // on-screen queue; pushed via pushToast (cap included)
    RecRing &rec_ring;            // the recorder window's history (#972), ring side
    bool &ring_armed;             // the ring's clock starts at ITS first sample
    uint32_t &ring_t0_ms;         // the ring's own baseline (the trace may never open)
    bool &rec_paused;             // window transport: paused drops the ring copy only
    Audio &audio;                 // stageVehicle's crash sound (Band 3b); presentation out

    /* Game::toast's queue rules verbatim: lazy expiry, then overflow off the
       front. The [toast] log line is sim output and rides Sink instead. */
    void pushToast(const char *text, double now) {
        while(!toasts.empty() && now - toasts.front().born >= kToastLife) {
            toasts.erase(toasts.begin());
        }
        toasts.push_back(ToastMsg{text, now});
        if(toasts.size() > (size_t)kToastVisible * 2) {
            toasts.erase(toasts.begin());
        }
    }
};

/* The sim's toast, one format, two destinations (#1685 §6): the [toast] log
   line -- an e2e anchor -- via Sink, and the on-screen queue via pushToast.
   `now` is clock seconds: live = SDL wall, scripted = the scripted clock. */
void simToast(Sink &sink, View &view, double now, const char *fmt, ...);

// The scene stack: transitions + per-scene data (see scene.h).

#include "scene.h"

#include <cstdio>

#include "events.h"    // flightKeyActions / vabKeyActions
#include "game.h"
#include "gameui.h"    // the flight widget set + drawVabUI
#include "render.h"    // refreshWorld / paintWorld / refreshVab / paintVab
#include "tick.h"      // tick
#include "vab.h"       // vabEnter / vabExit / vabUpdate

namespace {

// Neither floor scene has a lifecycle of its own.
void floorEnter(Game &) {}
void floorExit(Game &) {}

/* #1069: the flight FOV scroll belongs to this flight, but the camera is ONE
   object the scenes share. When Flight itself is POPPED (quit to title, a base
   collapse), nothing else resets it -- this does. The push side (pushScene) and
   the snapshot (CameraSnapshot::fov) cover the excursion round trip. Nothing
   is ever written to settings.json; args.camFovDeg IS the configured figure. */
void flightExit(Game &g) {
    floorExit(g);
    if(g.camera != nullptr) {
        g.camera->setFov((float)glm::radians((double)g.args.camFovDeg));
    }
}

// Flight has no enter of its own: re-centering is the caller's (setBaseScene
// skips enter when the base is already Flight).

// The flight widget set, in draw order.
void flightDrawUi(Game &g) {
    drawUIReadouts(g);
    drawUIMap(g);
    // After the map: the recorder window anchors on it (uiwins.cpp).
    drawUIRecorder(g);
    // After the readouts: the docking panel anchors under the resource bars (#1026).
    drawUIDock(g);
    // #1253: the landing instrument split out of that panel into its own window.
    drawUIHsi(g);
    drawPartWindows(g);
    drawSaveLoad(g);
}

// Editor mouse half, then the world tick (time passes while you build). Launch
// is the caller's: the pre-scene hook phase (Game::fireHooks) runs first.
void vabUpdateLive(Game &g) {
    vabUpdate(g);
    tick(g);
}
void vabDrawUi(Game &g) {
    drawVabUI(g);
    drawUIReadouts(g);
    drawSaveLoad(g);
}

// drawUIReadouts goes through drawWin, so only this scene's windows appear.
void titleDrawUi(Game &g) {
    drawUIReadouts(g);
    drawTitleMenu(g);
    drawReadme(g);
    drawNewGame(g);
    drawSaveLoad(g);
}

// Aim the orbit camera at the home planet. pushScene parked the flight camera,
// so "Resume Flight" hands it back exactly.
void spaceCenterEnter(Game &g) {
    if(g.camera != nullptr && g.home != nullptr) {
        g.camera->mode = CAM_ORBIT;
        for(int i = 0; i < (int)g.focusTargets.size(); i++) {
            if(g.focusTargets[i].body == g.home) { g.focusBody = i; break; }
        }
        g.camera->setSubject(g.focusWorldPos(g.focusBody));   // the planet is a new subject (#919)
        /* Park the turntable the way the title does: equator level, on the epoch
           meridian. A snapshot pop hands a flight its own angles back, so this
           only fires when the hub itself is the destination (#1301). */
        g.camera->orbitYaw = 0.0;
        g.camera->orbitPitch = 0.0;
        g.camera->distance = 2.0 * g.home->radius;
        g.camera->ComputeView();   // a sane pose immediately, not next frame
    }
    printf("[spacecenter] entered (live sim)\n");
    fflush(stdout);
    g.toastLog("Space Center");
}

void spaceCenterDrawUi(Game &g) {
    drawSpaceCenterTopBar(g);
    drawSpaceCenterMenu(g);
    drawFlightSummary(g);
    drawUIReadouts(g);
    drawSaveLoad(g);
}

/* A scene that shows no 3D world still runs refreshWorld: the map and the shared
   readouts read the g.hud.view snapshot, and the terrain LOD gives the ground its
   collision bodies -- the state pass is not optional, only the pixels stop (#212). */
void noPaint(Game &) {}

// The map is the scene's identity (force it open); the ship list's "Back"/"Fly"
// are the navigation. The list also switches the active hull, and neither order is
// load-bearing: drawTrackingMap re-takes the ship snapshot before it fits (#810).
void trackingDrawUi(Game &g) {
    setWinOpen(W_TrackingMap, true);
    drawTrackingMap(g);
    drawTrackingShipList(g);
    drawUIReadouts(g);
    drawSaveLoad(g);
}

// The lab is drawn first -- the Atlas docks right of it.
void researchLabDrawUi(Game &g) {
    setWinOpen(W_ResearchLab, true);
    drawResearchLab(g);
    drawResearchAtlas(g);
    drawUIReadouts(g);
    drawSaveLoad(g);
}

void staffLoungeDrawUi(Game &g) {
    setWinOpen(W_StaffLounge, true);
    drawStaffLounge(g);
    drawUIReadouts(g);
    drawSaveLoad(g);
}

}   // namespace

/* Every scene refreshes every frame; only the scenes that show a world paint it.
   Designated initializers because update / refresh / paint share one signature,
   so a swapped pair would compile silently and paint with no state. */
const SceneDef kScenes[(size_t)SceneId::COUNT] = {
    // Title runs the sim + world so the backdrop moves behind the menu: the
    // camera trails the body's spin at render.cpp's backdrop drift, so the
    // surface creeps through the frame and the day/night boundary comes round
    // with it (#1301 -- before that the camera corotated and one meridian
    // stood still). Its key map is the flight one (vessel keys no-op with no
    // vessel).
    { .name = "title", .pilot = false, .backdrop = Backdrop::Sky,
      .wins = kTitleWins, .enter = floorEnter, .exit = floorExit,
      .update = tick, .refresh = refreshWorld, .paint = paintWorld,
      .drawUi = titleDrawUi, .keys = flightKeyActions },
    { .name = "flight", .pilot = true, .backdrop = Backdrop::Sky,
      .wins = kFlightWins, .enter = floorEnter, .exit = flightExit,
      .update = tick, .refresh = refreshWorld, .paint = paintWorld,
      .drawUi = flightDrawUi, .keys = flightKeyActions },
    // The build tree itself is physics-free.
    { .name = "vab", .pilot = false, .backdrop = Backdrop::Studio,
      .wins = kVabWins, .enter = vabEnter, .exit = vabExit,
      .update = vabUpdateLive, .refresh = refreshVab, .paint = paintVab,
      .drawUi = vabDrawUi, .keys = vabKeyActions },
    // The hub: live view of the running sim, not steered (pilot is false).
    { .name = "spacecenter", .pilot = false,
      .backdrop = Backdrop::Sky, .wins = kSpaceCenterWins,
      .enter = spaceCenterEnter, .exit = floorExit,
      .update = tick, .refresh = refreshWorld, .paint = paintWorld,
      .drawUi = spaceCenterDrawUi, .keys = hubKeyActions },
    // Live sim, no world paint (the map covers it).
    { .name = "tracking", .pilot = false,
      .backdrop = Backdrop::Sky, .wins = kTrackingWins,
      .enter = floorEnter, .exit = floorExit,
      .update = tick, .refresh = refreshWorld, .paint = noPaint,
      .drawUi = trackingDrawUi, .keys = popKeyActions },
    { .name = "research", .pilot = false,
      .backdrop = Backdrop::Studio, .wins = kResearchWins,
      .enter = researchLabEnter, .exit = floorExit,
      .update = tick, .refresh = refreshWorld, .paint = noPaint,
      .drawUi = researchLabDrawUi, .keys = popKeyActions },
    // The roster view; like the lab, the sim runs but nothing is painted.
    { .name = "staff", .pilot = false,
      .backdrop = Backdrop::Studio, .wins = kStaffLoungeWins,
      .enter = floorEnter, .exit = floorExit,
      .update = tick, .refresh = refreshWorld, .paint = noPaint,
      .drawUi = staffLoungeDrawUi, .keys = popKeyActions },
};

const char *sceneName(SceneId id) { return kScenes[(size_t)id].name; }

SceneId curSceneId(const Game &g) { return g.sceneStack.back().id; }

const SceneDef &curScene(const Game &g) { return kScenes[(size_t)curSceneId(g)]; }

bool sceneIs(const Game &g, SceneId id) { return curSceneId(g) == id; }

CameraSnapshot captureCamera(const Game &g) {
    CameraSnapshot s;
    if(g.camera == nullptr) { return s; }
    s.mode = g.camera->mode;
    s.pos = g.camera->pos;
    s.fwd = g.camera->forward;
    s.up = g.camera->up;
    s.distance = g.camera->distance;
    s.yaw = g.camera->orbitYaw;
    s.pitch = g.camera->orbitPitch;
    s.panYaw = g.camera->panYaw;
    s.panPitch = g.camera->panPitch;
    s.downLimit = g.camera->downLimit;   // the pose's legal band, #1301
    s.upLimit = g.camera->upLimit;
    s.fov = g.camera->fov;   // #1069: the flight scroll rides home with the pose
    // The focus as a BODY, not an index: focusTargets shifts when the "ship"
    // entry is inserted or dropped.
    s.focusBody =
        (g.focusBody >= 0 && g.focusBody < (int)g.focusTargets.size())
        ? g.focusTargets[g.focusBody].body
        : (g.ship != nullptr ? nullptr : g.home);
    return s;
}

void restoreCamera(Game &g, const CameraSnapshot &s) {
    if(g.camera == nullptr) { return; }
    // The saved body resolves to its CURRENT index (null = the "ship" entry).
    int resolved = -1;
    for(int i = 0; i < (int)g.focusTargets.size(); i++) {
        if(g.focusTargets[i].body == s.focusBody) { resolved = i; break; }
    }
    /* With #1079 retired there is no in-flight writer that could move
       focusBody back, so an unmatched snapshot falls back to the ship entry
       explicitly rather than keeping a stale index. */
    g.focusBody = (resolved >= 0) ? resolved : 0;
    /* #1069: the frustum rides the snapshot with the pose. This is what hands a
       flight its scrolled FOV back on "Resume Flight" -- the push side put the
       configured figure on the shared camera for the excursion scene. */
    g.camera->setFov(s.fov);
    /* The stops come back BEFORE the pose does: every branch below ends in
       ComputeView(), which clamps orbitPitch to whatever the live stops are, and
       the excursion scene just painted with its own (a backdrop band of ±20 deg,
       #1301). Restoring the pose against the hub's band snapped a landed flight's
       deck-parked pitch and kept the snapped value, so Resume Flight moved the
       camera with no word about it. */
    g.camera->downLimit = s.downLimit;
    g.camera->upLimit = s.upLimit;
    if(s.mode == CAM_FREE) {
        g.camera->setFreePose(s.pos, s.fwd, s.up);
    } else if(s.mode == CAM_FIRST) {
        // Pose is re-derived from the ship each frame: seed the stored one so an
        // immediate ComputeView is not garbage. Turntable state comes back too --
        // leaving first must return the pre-push orbit framing.
        g.camera->pos = s.pos;
        g.camera->forward = s.fwd;
        g.camera->up = s.up;
        g.camera->orbitYaw = s.yaw;
        g.camera->orbitPitch = s.pitch;
        g.camera->panYaw = s.panYaw;
        g.camera->panPitch = s.panPitch;
        g.camera->distance = s.distance;
        g.camera->mode = CAM_FIRST;
        g.camera->ComputeView();
    } else {
        g.camera->mode = CAM_ORBIT;
        g.camera->orbitYaw = s.yaw;
        g.camera->orbitPitch = s.pitch;
        g.camera->panYaw = s.panYaw;
        g.camera->panPitch = s.panPitch;
        g.camera->distance = s.distance;
        g.camera->Follow(g.focusWorldPos(g.focusBody));
        g.camera->ComputeView();   // sane pos/forward/up immediately
    }
    printf("[cam] restored: %s focus=%s dist=%.1f m\n",
           s.mode == CAM_FREE ? "free" : (s.mode == CAM_FIRST ? "first" : "orbit"),
           s.focusBody ? s.focusBody->name.c_str() : "ship",
           g.camera->distance);
    fflush(stdout);
}

void pushScene(Game &g, SceneId id) {
    if(g.sceneStack.empty()) { return; }   // main seeds the stack before the loop
    if(curSceneId(g) == id) {
        // A programming-error guard (not reachable from the UI).
        printf("[scene] already in %s -- push refused t=%.1fs\n", sceneName(id),
               g.time);
        fflush(stdout);
        return;
    }
    SceneFrame f;
    f.id = id;
    f.camValid = (g.camera != nullptr);
    const SceneId from = curSceneId(g);
    if(f.camValid) {
        f.cam = captureCamera(g);
        /* #1069: the FOV a flight scrolled with the wheel belongs to the flight.
           The snapshot above carries it; the shared camera gets the configured
           figure back, so the hub/VAB/title never render through a frustum the
           player nudged while flying. Pop restores the flight's own. */
        if(from == SceneId::Flight && g.camera != nullptr) {
            g.camera->setFov((float)glm::radians((double)g.args.camFovDeg));
        }
        // Park/restore pair is an e2e anchor for the camera handback.
        printf("[cam] parked: %s focus=%s dist=%.1f m\n",
               f.cam.mode == CAM_FREE ? "free"
                   : (f.cam.mode == CAM_FIRST ? "first" : "orbit"),
               f.cam.focusBody ? f.cam.focusBody->name.c_str() : "ship",
               f.cam.distance);
        fflush(stdout);
    }
    g.sceneStack.push_back(f);
    kScenes[(size_t)id].enter(g);
    g.ensure_ui_visible();
    printf("[scene] %s -> %s (push) t=%.1fs\n", sceneName(from), sceneName(id),
           g.time);
    fflush(stdout);
}

void popScene(Game &g) {
    if(g.sceneStack.size() <= 1) {
        printf("[scene] %s is the floor -- pop refused t=%.1fs\n",
               sceneName(curSceneId(g)), g.time);
        fflush(stdout);
        return;
    }
    const SceneFrame f = g.sceneStack.back();
    g.sceneStack.pop_back();
    kScenes[(size_t)f.id].exit(g);
    if(f.camValid) { restoreCamera(g, f.cam); }
    g.ensure_ui_visible();
    printf("[scene] %s -> %s (pop) t=%.1fs\n", sceneName(f.id),
           sceneName(curSceneId(g)), g.time);
    fflush(stdout);
}

/* Collapse the stack to a single floor scene ("a different game state is now
   in charge"): every excursion is unwound and its parked camera discarded. */
static void setBaseScene(Game &g, SceneId id, const char *verb) {
    if(g.sceneStack.empty()) { return; }
    const SceneId from = curSceneId(g);
    const size_t depth = g.sceneStack.size();
    // Unwind WITHOUT restoring cameras: the ship being flown now is not the
    // one the excursion started from.
    while(g.sceneStack.size() > 1) {
        const SceneId top = g.sceneStack.back().id;
        g.sceneStack.pop_back();
        kScenes[(size_t)top].exit(g);
    }
    g.sceneStack.back().camValid = false;
    if(curSceneId(g) != id) {
        const SceneId floorId = curSceneId(g);
        kScenes[(size_t)floorId].exit(g);
        g.sceneStack.back().id = id;
        kScenes[(size_t)id].enter(g);
    }
    // Logged only when something actually moved, so a redundant call is quiet.
    if(depth > 1 || from != id) {
        g.ensure_ui_visible();
        printf("[scene] %s -> %s (%s) t=%.1fs\n", sceneName(from), sceneName(id),
               verb, g.time);
        fflush(stdout);
    }
}

void enterFlight(Game &g) { setBaseScene(g, SceneId::Flight, "enterFlight"); }

void enterTitle(Game &g) { setBaseScene(g, SceneId::Title, "enterTitle"); }

void enterSpaceCenter(Game &g) {
    setBaseScene(g, SceneId::SpaceCenter, "enterSpaceCenter");
}

/* The one place that says where a game belongs. A load and a boot --load each
   used to spell the ternary, so changing the rule meant a hunt through
   game.cpp and main.cpp. */
void enterGameFloor(Game &g) {
    if(g.ship != nullptr) { enterFlight(g); } else { enterSpaceCenter(g); }
}

void goScene(Game &g, SceneId id) {
    if(g.sceneStack.empty()) { return; }
    int top = -1;
    for(int i = (int)g.sceneStack.size() - 1; i >= 0; i--) {
        if(g.sceneStack[i].id == id) { top = i; break; }
    }
    if(top < 0) {
        pushScene(g, id);   // not on the stack: jump forward
        return;
    }
    // Pop down to the topmost instance (popScene restores its camera).
    while((int)g.sceneStack.size() - 1 > top) {
        popScene(g);
    }
}

bool gameRunning(const Game &g) {
    return !g.sceneStack.empty() && g.sceneStack.front().id != SceneId::Title;
}

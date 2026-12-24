#pragma once

// Scene stack: only the top updates/draws/inputs, and it is never empty
// (popScene refuses at depth 1). EnterFlight/enterTitle collapse it because the
// flown ship changed.

#include <cstddef>

#include <SDL3/SDL.h>   // SDL_Scancode, Uint16 (the keys hook)

#include <glm/glm.hpp>

#include "camera.h"    // CameraMode
#include "terrain.h"   // TerrainBody
#include "uiwins.h"    // WinSet

struct Game;

enum class SceneId : int {
    // Floor is Title, SpaceCenter (no ship) or Flight; editor/hub are pushed.
    Title,
    Flight,   // the active vessel is the invariant
    Vab,
    SpaceCenter,
    TrackingStation,
    ResearchLab,
    StaffLounge,
    COUNT
};

// "flight" / "vab" -- the transition log lines.
const char *sceneName(SceneId id);

/* The surface-mode hub's focus + tangent ref in the render frame (#1509/#1510).
   refreshWorld's body branch calls it so the LOD pass sees the surface pose. */
void hubSurfaceFrameRf(Game &g, glm::dvec3 &focus, glm::dmat3 &ref);

enum class Backdrop : unsigned char { Sky, Studio };

/* A pose captured so one scene can take the camera and hand it back. focusBody
   is a BODY pointer (focusTargets shifts), null = the "ship" entry. */
struct CameraSnapshot {
    CameraMode mode = CAM_ORBIT;
    glm::dvec3 pos, fwd, up;          // the free-mode pose
    double distance = 10.0;           // orbit radius
    double yaw = 0.0, pitch = 0.0;    // orbit angles
    double panYaw = 0.0, panPitch = 0.0;   // orbit aim offset (#919)
    /* The stops the pose was legal under. The camera is ONE object and
       restoreCamera() clamps, so a hub/lab excursion would otherwise snap a
       landed flight's pitch to its own band and lose it (#1301). */
    double downLimit = Camera::kPitchLimit;
    double upLimit = Camera::kPitchLimit;
    float fov = 1.0471976f;           // RADIANS; 60 deg pre-clamp (#1069)
    TerrainBody *focusBody = nullptr;
};

// One stack entry. cam is the pose handed back on pop (captured at push).
struct SceneFrame {
    SceneId id = SceneId::Flight;
    // = {} is load-bearing: glm::dvec3 default-initializes pos/fwd/up to
    // garbage, and camValid is the only thing keeping them unread.
    CameraSnapshot cam = {};
    bool camValid = false;
};

// A new mode is a row here, not enum branches.
struct SceneDef {
    const char *name;
    bool pilot;           // does the live ship take WASD/T/RCS here
    Backdrop backdrop;
    WinSet wins;             // the windows this scene owns (uiwins.h)
    void (*enter)(Game &);   // pushed on top: the camera is already captured
    void (*exit)(Game &);    // popped, or unwound by enterFlight
    // Only the top scene's run. Every scene advances the clock; nothing pauses
    // per scene -- World::time_accel is the only gate.
    void (*update)(Game &);
    // Every scene runs it, painted or not: the LOD owns the ground's collision
    // bodies and hud.view is the snapshot the UI reads. VAB skips the LOD (#212).
    void (*refresh)(Game &);
    // Unconditional per frame; a scene may opt out (noPaint), never stale (#209).
    void (*paint)(Game &);
    void (*drawUi)(Game &);   // this scene's imgui windows
    void (*keys)(Game &, SDL_Scancode, Uint16 mod, bool repeat);
};

extern const SceneDef kScenes[(size_t)SceneId::COUNT];

const SceneDef &curScene(const Game &g);
SceneId curSceneId(const Game &g);
bool sceneIs(const Game &g, SceneId id);

// Each transition logs one line as an e2e anchor.
void pushScene(Game &g, SceneId id);   // refuses an already-live scene
void popScene(Game &g);                // refuses at depth 1
// Collapse to [Flight], discarding parked cameras: a launch or load established
// a live flight.
void enterFlight(Game &g);
// Collapse to [Title]. A shipless GAME sits on SpaceCenter, not here.
void enterTitle(Game &g);
// Collapse to [SpaceCenter], the floor of a game with no active vessel.
void enterSpaceCenter(Game &g);
// Whichever of [Flight] / [SpaceCenter] this game belongs on.
void enterGameFloor(Game &g);
// "Go to": pop down if on the stack, else push. No collapse.
void goScene(Game &g, SceneId id);
/* THE "may I start/replace a game" predicate: the fleet is not one, so a
   recovered or shipless save still counts. */
bool gameRunning(const Game &g);

// Capture / apply a camera pose.
CameraSnapshot captureCamera(const Game &g);
void restoreCamera(Game &g, const CameraSnapshot &s);

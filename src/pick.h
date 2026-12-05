// pick.h -- screen-space picking: which part did the player point at?
// castRay is the physics-free seam (no rigid body) the VAB build tree picks
// against.

#pragma once

#include <cstddef>
#include <functional>
#include <string>
#include <vector>

#include <glm/glm.hpp>

struct Camera;
struct Body;
struct Game;
class StaticBuilding;
class Vehicle;
class btCollisionObject;
class btCollisionShape;
class btTransform;

// A ray in some frame (the frame the test bodies live in).
struct PickRay {
    glm::dvec3 origin;
    glm::dvec3 dir;     // unit
};

// A hit, in the ray's frame (== the body's frame, by contract).
struct PickBodyHit {
    glm::dvec3 point;
    glm::dvec3 normal;
    double dist;        // from the ray origin
};

// Window pixel (top-left origin) -> ray in the render frame.
PickRay pickRay(const Camera &cam, int W, int H, int px, int py);

// The inverse: a render-frame point -> window pixel. false if behind the camera.
bool projectPixel(const Game &g, const glm::dvec3 &pS, double &px, double &py);

// Ray vs one body's collision shape. ray must be in the body's frame.
bool pickBody(const PickRay &ray, const Body *body, PickBodyHit &hit);

// Ray vs one collision shape at one transform (no rigid body required).
bool castRay(const PickRay &ray, btCollisionObject *obj,
             const btCollisionShape *shape, const btTransform &xform,
             PickBodyHit &hit);

// Nearest ship part under a pixel, across every ship. false = miss.
bool pickShipPart(Game &g, int px, int py,
                  Vehicle *&ship, size_t &part, PickBodyHit &hit);

/* The shared shape of "aim at a part": project pS to a pixel, then spiral
   outward until a real pick confirms the part is reachable there. Empty string
   = (sx,sy) is such a pixel; otherwise the reason, so a case naming the wrong
   part fails loudly instead of clicking empty space. Projecting the centre is
   not enough (the pick keeps the nearest hit, so an interior part sits behind
   whatever is in front), and every candidate pixel must be confirmed by
   verify() -- the same pick a click would run. Nothing confirms -> the part is
   hidden from this angle and the case has to orbit, as a player would. */
/* Who answers "which imgui window, if any, would take a click at this pixel?"
   (uiinput.cpp's uiWindowAtPixel). Required: io.WantCaptureMouse is true
   whenever a window is under the cursor and the game's mouse halves stand
   down, so a pixel that picks the right part UNDER a window is not clickable.
   Injected rather than called so the picking layer stays free of imgui. */
using UiCoverTest = const char *(*)(int, int);

std::string aimAtPoint(Game &g, const glm::dvec3 &pS,
                       const std::function<bool(int, int)> &verify,
                       double &sx, double &sy, UiCoverTest covered);

/* Where <partId> on the ship named <shipName> can be CLICKED, for --ui-focus
   (mirrors the VAB's vabAimAtPart). Precondition: the flight scene is live --
   the caller gates it; from the VAB these pixels mean the build tree, so an
   aim there would lie or hit something else. */
std::string flightAimAtPart(Game &g, const std::string &shipName,
                            const std::string &partId, double &sx, double &sy,
                            UiCoverTest covered);

/* The first vessel standing on a launch pad's deck, null if clear. Rays go up
   the pad's own axis from below the deck, so a ship that LANDED there counts.
   Deliberately narrow: "is something standing on this deck", not "is the pad
   safe". Vehicles are filtered to the pad's own SoI body first. */
Vehicle *findPadOccupant(const StaticBuilding *site,
                         const std::vector<Vehicle *> &vehicles);

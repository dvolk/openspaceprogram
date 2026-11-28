// vab.h -- the VAB editor's interaction layer: physics-free picking of the
// build tree, the ghost preview pose, and placing a part. All in the build
// ship's frame S (Game::vab poses).
#pragma once

#include "game.h"   // Game (vab BuildShip, camera)
#include "pick.h"   // PickRay / PickBodyHit / castRay

class btCollisionObject;
class btCollisionShape;

// Cached convex hull for a catalog part.
btCollisionShape *vabPartHull(const PartDef *def);
btCollisionObject *vabPartObject(const PartDef *def);

// Nearest build part under a pixel. hit is in the build frame S.
bool pickVabPart(Game &g, int px, int py, int &partIdx, PickBodyHit &hit);

glm::dvec3 vabNodePos(const Game &g, int partIdx, int nodeIdx);

// Where a named build part can be CLICKED, for --ui-focus. Returns empty on
// success (and a pixel whose real pick lands on that part), or the reason it
// could not be aimed: wrong scene, no such part, behind the camera, or hidden
// from this angle -- which is the case a test must answer by orbiting. `id` may
// carry "#NODE" to aim at that part's stack node instead of its origin (#1245).
std::string vabAimAtPart(Game &g, const std::string &id, double &sx, double &sy);

/* How close a cursor must come to a stack node's marker for the node to win. One
   constant because the harness aims with it: --ui-focus PART#NODE verifies a pixel
   against pickVabNode at this radius, so an aim can never report a pixel the
   editor would then refuse (#1245). */
constexpr double kVabNodePickPx = 24.0;

// Nearest STACK node to the mouse within `thresholdPx`; -1 if none.
// Occupied ports are skipped (falls through to surface attach).
int pickVabNode(Game &g, int px, int py, int partIdx, double thresholdPx);

// Reset the hover + ghost state.
void vabClearHover(Game &g);

// Per-frame: hover part + node, and the ghost pose at the target.
void vabUpdateHover(Game &g, int px, int py);

// Place the armed palette part at the current hover target. -1 on failure.
int vabPlace(Game &g);

// Q/E: spin the ghost or selected part about its attach axis. No-op if neither.
void vabRotate(Game &g, double deltaDeg);

/* 'z' / the part window's flip button (#1151): choose the OTHER stack end of the
   armed ghost or the selected part as the one that mates, so a docking port can
   face a port (nose to nose, which Vehicle::noteAuthoredDockSeams turns into a
   DockSeam) instead of standing on it. The subtree turns with it because poses are
   derived from the edge. A surface edge or a one-ended part refuses out loud. */
void vabFlip(Game &g);

// The placed-part half of vabFlip, addressed by index (the part window's card
// owns its own part; `selected` is not the card).
void vabFlipPart(Game &g, int idx);

// Link-mode click: first hovered part = SOURCE, second = DESTINATION. Empty
// space is ignored; a self-link, a duplicate direction, a source a delete
// already removed, and a link that would close a fuel loop all refuse.
void vabLinkClick(Game &g);

// Delete/X: remove the selected part and its subtree. Root refuses.
void vabDeleteSelected(Game &g);

// Del/X: detach the selected subtree into Subassemblies. A lone part is
// deleted instead (the palette already has it). Root refuses.
void vabDetachSelected(Game &g);

/* Ctrl+Z / the Staging window's Undo button (#1013): take the newest STAGING edit back --
   the part window's stage box, or an Auto-stage plan. Labels only; place, delete, detach
   and clear destroy parts and are not on this stack. Tolerates the tree having changed
   under the edit: a part that has gone is reported, not invented. */
void vabUndoStaging(Game &g);

/* The Staging window's step buttons (#1022): move one part, or a whole label's group, one
   rung along the ladder. Each call is one undo step -- a held button chains into one entry
   like the part window's number box does, a rung shift is one entry for the group. */
void vabStepStage(Game &g, int part, int delta);
void vabStepStageRung(Game &g, int label, int delta);

// `name` is the ship's identity ("racer"), not a path.
void vabSave(Game &g, const char *name);

// REPLACES the current build; leaves it untouched on failure. Lookup by name
// (data dir's ships/ wins over stock). On success the save name follows.
bool vabLoad(Game &g, const char *name);

// Empty the build tree and everything that names a part in it: selection,
// hover/ghost, fuel-link picks, the armed part or subassembly, the seat plan,
// the part window and the staging table. The launch config and the subassembly
// stash are untouched; the save name resets to "untitled" and the camera
// re-frames on the empty origin.
void vabClearBuild(Game &g);

// LAUNCH: place the tree on the home body's pad, take control, switch to Flight.
void vabLaunch(Game &g);

/* --- seat assignments (the VAB part window) --------------------------------
   Right-click a part in the VAB to open its dossier: what it is, what it holds,
   and -- if it is a capsule -- one dropdown per seat listing the kerbals
   standing on the pad (VabState::seatAssigns, game.h). */

// RMB click in the VAB: open the part window for the part under the cursor.
void vabPickPart(Game &g, int px, int py);

// Open the part window for build part `partIdx`, placed near (px, py).
void vabOpenPartWindow(Game &g, int partIdx, int px, int py);

// Put `profileId` in that seat, or empty it (profileId 0). False if the part or
// slot is not a seat of the current build.
bool vabAssignSeat(Game &g, const std::string &partId, int slot,
                   uint64_t profileId);

// Drop assignments the build no longer has a seat for (part deleted, subtree
// detached, slot out of range). Every frame from vabUpdate.
void vabPruneSeats(Game &g);

// "" if every assignment can be honoured at launch; else why to refuse. Checked
// BEFORE the ship exists: a half-launched ship with an unfillable seat is worse
// than a refusal the player can fix in the window.
std::string vabSeatProblem(const Game &g);

// The window itself (gameui.cpp), drawn while the Vab scene is live.
void drawVabPartWindow(Game &g);

void vabAimCamera(Game &g);
/* The build's enclosing box, in the build frame, measured from the REAL mesh
   extents of every part (PartDef::mesh_min/max), rotated into the build frame --
   not from the part origins, which is what vabAimCamera used and what let a 4 m
   wing hang out of the frame. Out: the box centre and its half-extents. A keyed
   view frames the silhouette the box casts on its own plane; the turntable, which
   can wear any silhouette, frames the box's circumsphere (= |half|). Falls back
   to the authored radius/height for a part with no mesh extents (a missing
   .obj), never to zero. */
void vabFit(const Game &g, glm::dvec3 &center, glm::dvec3 &half);

/* The six fitted orthographic views (keys 5,6,7,8,9,0). The build frame IS the
   flown hull's frame S, so these run along the SHIP's axes: the same six pictures
   of the same airframe whether it stands in the editor or flies. Named by which
   end of the ship faces the camera, because "top" is not the same direction for a
   standing rocket and a lying airframe -- dorsal/belly are. The order below IS
   the key order (5,6,7,8,9,0); kVabViews in vab.cpp follows it row for row.
   vabResetView (key C) puts the editor's perspective turntable back. */
enum class VabView : int { Nose, Tail, Right, Left, Dorsal, Belly, COUNT };
void vabSetView(Game &g, VabView v);
void vabResetView(Game &g);
// Per-frame step while the Vab scene is live. The sim keeps ticking around it
// (scene.cpp vabUpdateLive: vabUpdate then tick).
void vabUpdate(Game &g);

// What a left click DOES in the editor. Separate from vabUpdate because it
// must run after ImGui::Render, where WantCaptureMouse describes THIS frame
// (see the comment at the definition). Only the VAB consumes the LMB edge.
void vabClickAfterUI(Game &g);

// Scene transitions. The Vab is a LIVE scene (sim keeps coasting). Open/Close
// are the player-facing pair (push/pop the scene stack); Enter/Exit are the
// scene table's lifecycle hooks.
void vabOpen(Game &g);
void vabClose(Game &g);
void vabEnter(Game &g);
void vabExit(Game &g);

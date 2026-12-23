# camera.md — the camera, its frames, and the per-frame pass order

Reference map of how the camera actually works today, plus dated decisions and
their reasons. Companion docs: `docs/terrain.md` owns the ground/LOD side
(`surface.hub_camera`'s schema lives in its §9), `docs/aero.md` the air.
Read this before touching `camera.h/.cpp`, the camera section of `refreshWorld`
(render.cpp), or scene camera handoff (scene.cpp). Change a law, update its
sentence here in the same commit.

| Piece | Where |
| --- | --- |
| Modes, orbit math, clamps, pan | `src/camera.h`, `src/camera.cpp` |
| Per-frame framing + state half | `refreshWorld`, `src/render.cpp` (~499-871) |
| Scene stack, snapshots, hub pose | `src/scene.cpp`, `src/scene.h` |
| Focus targets / render frame | `Game::focusWorldPos`, `src/game.cpp` |
| Frame tree (rot / inertial) | `src/frame.h`, `TerrainBody::frame` |
| Mouse/keys into the camera | `src/events.cpp` (RMB/MMB/wheel), `src/tick.cpp` (held) |
| Pose CLI + logs | `--free-cam-*`, `--cam-log`, `--terrain-log`, `--hub-cam-dump` |

## 1 · Frames

- **rf, the render frame**, is `ship->frame` with a ship, else `home->frame`.
  Every camera `pos`/`forward`/`up`, `focusPoint` and `renderOrigin` is in rf.
  `renderOrigin` is the ship's COM; draw sites shift by `-renderOrigin`.
- Each body owns an INERTIAL frame node whose child is the spin frame:
  `getRotFrame()` returns that child (surface buildings' `posePos`, equirect
  `dir()` and `origin()` live here), `getNonRotFrame()` walks back up to the
  inertial node (orbital buildings' Kepler state). A pose parked in rf **drifts
  as the body spins**; anything ground-locked is authored or cached in the
  rotating frame and transformed per frame.
- Transform with `GetOrientRelTo(rf)` / `GetPositionRelTo(rf)`; position adds the
  frame origin, direction does not. These are rotations: inverse = `glm::transpose`
  (the codebase idiom; `glm::inverse` on them is waste).
- A body's spin axis is local **+Y** in its own frame while meshes are authored
  about +Z. Handing the spin orient straight to a turntable puts the backdrop on
  its side (#1301); build the basis from `spinAxisRelTo()` instead.

## 2 · Modes and the orbit turntable

- `CAM_ORBIT`: `pos = focusPoint + ref * orbitOffset(yaw, pitch) * distance`,
  `orbitOffset = (cos p cos y, cos p sin y, -sin p)`. **Positive pitch puts the
  camera BELOW ref's plane**; a view from above is negative pitch. The stop names
  mirror that: `orbitHiStop() = min(kPitchLimit, downLimit)` caps the positive
  (below-plane) side, `orbitLoStop() = -min(kPitchLimit, upLimit)` the negative.
  `clampOrbitPitch()` runs inside `ComputeView()`, so a stop moved mid-frame
  pulls the pose back immediately.
- `ref` columns are `[azimuth-0, 90 deg CCW, up]`. Body focus: equatorial basis
  with a meridian drift (§3). Ship focus: attitude basis blended toward the
  ground frame by `groundFrameWeight`, with `deckPitchLimit` (#876). EVA and the
  surface-mode hub: `tangentRef(up)` (camera.h) — north-up, azimuth anchored to a
  WORLD axis, flipping anchor where `|up.y| > 0.9` (a snapped azimuth beats a
  rolling one, #850's EVA shape).
- **Pan** (#919) rotates the LOOK off the focus line while the position stays:
  `panPitch` about `viewRight`, then `panYaw` about `viewUp`, clamped to the fov
  half-angles (`clampPan`). `setSubject` drops pan (new subject); `Follow` keeps
  it (same subject). MMB drags it; a tap zeros it.
- Wheel zoom clamps so it can never cross the focus. `ortho` + `orthoHalfH` /
  `orthoNear` / `orthoFar` are the VAB's fitted views; distance cannot resize an
  ortho subject (`zoomOrtho`). The box is editor-only and NOT in the scene
  snapshot: `vabExit` drops it on the way out, because a box leaked into a world
  scene aborts `DrawOcean`'s `!ortho` assert (terrain.h) and would render the
  flight inside the hull-sized depth window (bed vab/1229-b).
- `CAM_FREE`: `pos` is primary, `setFreePose(p, fwd, up)` orthogonalises up
  against fwd. `CAM_FIRST`: re-derived each frame from the controller's top
  face; the stored pose only seeds an immediate `ComputeView`.
- `toFree` keeps the live pose; `toOrbit` re-derives distance; `toFirst` leaves
  the pose to the caller. C is a true toggle because `toOrbit` restores the
  parked turntable from First.

## 3 · refreshWorld's pass order (the trap section)

Every scene except the VAB runs `refreshWorld` as its state half each frame (the
VAB runs `refreshVab`: identity ref, its own render origin, no LOD pass, #212);
scenes differ in `.paint`:

1. `rf`/COM; `CAM_FIRST` eye pose.
2. `CAM_ORBIT`: `Follow(g.focusWorldPos(g.focusBody))` — **re-centres on the focus
   target every frame**, so a surface point cannot live in the orbit focus
   without a gate here.
3. ref + stops per focus kind: ship attitude/ground blend; EVA tangent; body
   focus → **the surface-mode hub gate** (`hubSurfaceFrameRf` + stops
   `0 / kPitchLimit`), else the meridian drift basis (`kBackdropDriftRadS`
   0.03 rad/s of SIM time, so a warped backdrop keeps the world's clock) and the
   ±0.35 rad backdrop band (#1301).
4. Camera shake (orbit + ship focus only).
5. `renderOrigin = com`; `ComputeView()` (clamps pitch and pan).
6. Body draw transforms; `planet->Update(camera, …)` — **the terrain LOD and
   collision leaves are built from the pose at this point**.
7. `--terrain-log` prints inside the LOD loop and `--cam-log` at the end of the
   state half, so both report the frame's final pose, stops and LOD counts.

Consequences, both paid for once: anything that re-poses or re-anchors the
camera must happen at step 3, **before** ComputeView and the LOD pass. Anchoring
after `refreshWorld` returned fed the LOD the body-centred `Follow()` pose
(cam_r ≈ 6 km inside Kerbin, collision 0, depth-3 ground) while the picture
looked fine (#1510). And the body band clamps pitch inside step 5, so a scene
that wants other stops must set them at step 3 too — setting them afterwards
leaves the pitch already clamped.

## 4 · Scene stack and camera handoff

- `pushScene` parks a `CameraSnapshot`: mode, free pose, orbit yaw/pitch/distance,
  pan, **the stops**, fov (#1069's flight scroll rides home), and the focus as a
  BODY pointer (focusTargets shifts when the ship entry inserts/drops).
- `popScene` restores stops BEFORE the pose: every restore branch ends in
  `ComputeView()`, which clamps to the live stops — restoring a landed flight's
  deck-parked pitch against the hub's band would snap it and keep the snap.
- `setBaseScene` collapses the stack and discards parked cameras (a launch or
  load established a live flight); enter hooks pose the destination.
- The hub's enter and the title park write orbit yaw/pitch as their framing; the
  VAB is the one that re-poses the ANGLE *after* fitting the subject:
  `kVabEntryYaw`/`kVabEntryPitch` (vab.cpp) in `vabAimCamera(g, true)` (#1519).
  `vabAimCamera(g, false)` — load, clear, C — fits the build and keeps the angle.
- `flightExit`, `hubExit`, and `pushScene` (when pushing out of Flight) reset fov
  to `args.camFovDeg`; the hub's enter sets it to `hub_camera.fov` instead.

## 5 · The hub (spacecenter): two modes

`surface.hub_camera` present on the home body = surface mode; absent = the old
whole-globe turntable parked yaw/pitch 0 at 2×radius (body mode, #1301). Schema
and loader guards: terrain.md §9.

- **Enter** (`spaceCenterEnter`): build the framing in the ROTATING frame —
  default overlook 4 km up, 5 km south of the default launch site, aimed at it;
  authored `pos`/`fwd`/`up` override piecewise. Cache anchor + up in the
  file-statics `g_hubAnchorRot`/`g_hubUpRot` (`origin()` samples terrain, too dear
  per frame; enter always precedes refresh, and a system switch re-enters).
  Convert the free pose to orbit STATE: `yaw = atan2(o·ref[1], o·ref[0])`,
  `pitch = asin(-o·ref[2])` with `o = (pos-anchor)/|pos-anchor|`; authored fwd
  becomes pan (`panPitch = asin(fwd·viewUp)`,
  `panYaw = asin(-fwd·viewRight / cos panPitch)`), authored up becomes the
  tangent basis's up.
- **Every frame**: refreshWorld's body branch calls `hubSurfaceFrameRf`
  (scene.cpp, exported via scene.h) to ride anchor + tangent ref into rf at
  step 3. Only the FRAME moves; yaw/pitch/distance/pan stay the player's, so
  RMB drag / wheel / MMB pan steer and persist (#1510). `downLimit = 0` keeps the
  camera above the anchor's tangent plane on purpose.
- `--hub-cam-dump MS` prints the live camera in rotating-frame coordinates,
  paste-ready as `surface.hub_camera` — the authoring loop for pose tuning.
- e2e: `ui/1510` (drag steers, persists, hub stops, LOD cam_r/collision),
  `render/1301-c` (body-mode park, on solar_system which has no hub_camera),
  `render/1301-a` (title backdrop drift).

## 6 · Dated decisions

- **2026-12-11, #1507** — default 1-4 scene-jump bindings removed; the digits are
  action-group territory. The `Go*` slots stay rebindable; 63 e2e cases that
  opened the VAB with "4" now WRITE-bind `go_vab` explicitly.
- **2026-12-11, #1508** — `main_space_port` re-sited beside `ksc_runway` (survey
  pad_1, deck 161.2 m ASL, 62.6 m deck clearance) so one view frames both.
- **2026-12-11, #1509** — surface mode opt-in per system JSON; params in the
  rotating frame because a render-frame pose drifts on unpause (the planet spins
  under it). First implementation parked a FREE pose per frame, which also
  overwrote all camera input — the hub's mouse inputs are orbit-mode only.
- **2026-12-12, #1510** — surface mode became the re-anchored orbit turntable
  above; the anchor moved inside refreshWorld's body branch after the adversarial
  pass caught the LOD feeding on the body-centred pose. `tangentRef` deduplicated
  into camera.h; loader refuses `hub_camera.pos` inside the base sphere.
- **2026-12-12** — `main_space_port` retreated from `ksc_runway` at the user's eye:
  due south 1.0 km out on the runway's perpendicular (-1.0122/268.8318), deck
  raised to 8.62 m above its ground (180.0 m ASL) because it sat sunk. The #1508
  survey spot and its 62.6 m clearance above are history; the hub view's framing
  of "both decks" has not been re-tuned for the new separation.
- **2026-12-12, #1519** — the editor poses its own entry angle. Inheriting the
  leaving scene's angle made part clicks depend on where the player came from:
  `vab-detach-lone` went green→red across `92b9e6f9`→`95a71165` because #1510
  changed what angle the hub hands over (its ground overlook), and from there
  `aimAtPoint`'s 160 px spiral finds no pixel whose pick lands on a part the stack
  covers. `kVabEntryYaw` 0.785 / `kVabEntryPitch` -0.209 rad: a 45 deg ref
  azimuth, ~12 deg above the midplane. `ref` is identity in the editor
  (refreshVab, render.cpp), which is what makes a ref azimuth a *build* azimuth:
  the long axis stands up on screen and radial parts at 0/180 separate instead of
  stacking. All 53 vab/ cases pass on their existing routes; the entry angle is
  not what keeps low parts clickable — the bottom-centre Staging window covers
  them at any angle (#1248), so those beds TAB the panels away or RMB-orbit.
  `vab-detach-lone` EXPECTs the yaw/pitch the aim line prints, so the pose has a
  bed instead of living only in comments.

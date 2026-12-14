# Who holds up a hull that is standing on the ground

Design note for #1355 ("Ships falling through terrain"). It came out of the
#1568 leaf-depth work, which made the collider set measurable: `--terrain-depth`
plus `--terrain-log` turn "the ground is missing" into a row of numbers. Numbers
below are from 2026-12-14; reproduction commands are inline.

## 1 · What actually supports a hull

Three channels touch the ground and only one of them holds anything up.

| channel | where | answers | needs a terrain collider |
|---|---|---|---|
| strut / leg ground law | `Vehicle::groundContact` (vehicle.cpp:5749), `analyticGroundDist` (5788) | how far down is the ground under this foot | **no** — it falls back to the analytic height field, offset by `terrainMargin()` (physics.cpp:37) |
| Bullet manifolds | post-solve scan, physics.cpp:197 | what hit what, how fast → `[flash]`, `[damage]` | yes |
| contact probe | `PhysicsEngine::BodyInContact` (physics.cpp:410) | EVA only | yes |

`isGrounded()` (vehicle.cpp:9239) is analytic too: COM within `kShipGroundBand`
= 100 m of the analytic surface and slower than `kShipGroundSpeed` = 3 m/s
(constants.h:256). It never asks Bullet.

So **a hull on gear or legs stands on maths, not on the mesh.** The mesh matters
for shape — cliffs, banks, crater rims — for impacts, and for the hull that has
nothing to ray down: `applyGroundForces` returns immediately when the hull has
neither gear nor legs (vehicle.cpp:5862).

## 2 · What the collider set is

`GeoPatch::Update` (terrain.cpp:406-427) subdivides a patch while it projects
wider than the px budget and **deletes its four children at half budget**;
`~GeoPatch` removes the children's Bullet bodies with them. A collider exists
only where `depth >= max_depth` (terrain.cpp:329). The collider set is therefore
a pure function of the camera. Measured with `--terrain-log`:

| pose | md | patches | deepest | collision |
|---|---|---|---|---|
| pad camera, shipped law | 12 | 454 | 12 | 40 |
| pad camera, `--terrain-depth 14` | 14 | 550 | 14 | 48 |
| camera ~100 m up, LOD ask stops short | 14 | 538 | 13 | **0** |
| camera 20 km above a parked ship | 12 | 286 | 8 | **0** |

`collision=0` is not an edge case: it is what any pose gets whose LOD ask is
shallower than `max_depth`, and a hull standing in that pose has nothing under
it but the analytic field.

And it arrives late. At a pad spawn with the default async builder, the first
tick that reports a collider under the ship:

| md | first `collision > 0` |
|---|---|
| 12 (shipped) | 6.0 s |
| 13, 14 | 7.0 s |
| 15, 16 | 8.0 s |

## 3 · Where it breaks

1. **Support authority is undefined.** A resting hull is held by struts
   (analytic), by Bullet (only if the mesh is there), by `railFrozen` (only when
   the player or the proximity manager decides to rail it), or by nothing. The
   game has no state that says "this hull is resting and here is what holds it".
2. **The hulls that do need Bullet are the ones with no springs**: gearless
   hulls (vehicle.cpp:5862) and geared hulls past their bump stops, where the
   strut curve deliberately hands the hull to collision at `kStopMax × travel`
   = 1.25 × travel (wheel.h:50). That handover has no witness row and no check
   that a collider exists — which is the shape of #1216 / #1522, whose beds are
   red today.
3. **`isGrounded()` has no lower bound.** `alt < kShipGroundBand` (vehicle.cpp:9262)
   calls a COM up to 100 m *under* the surface Landed, while
   `reportMissingGround` speaks at 10 m (tick.cpp:121). Science, recovery, rails
   and the camera all read the loose one, so a hull the tripwire calls buried is
   reported as landed.
4. **Raising the leaf cap widens the hole.** With md pinned at 14 at a pose whose
   ask stops at 13, the whole body reports `collision=0`. #1568's visual win
   (the 100 m band going from 0.35 to 0.79 of the field, docs/terrain-quality.md
   finding 4.6) is blocked behind this ticket.
5. **Nothing repairs a missing collider.** `reportMissingGround` (tick.cpp:267)
   prints one `[ground]` row and latches `underGroundReported`. It does not
   re-drill the column, re-seat the hull, or park it. #1561 covers its other
   blind spot: it samples the column straight down, so a hull inside a cliff's
   side stays quiet.

## 4 · The model this suggests

Make the support authority one thing, and stop asking the render tree to be it.

Three states for a hull near a surface, all decided from the analytic field —
which, unlike the collider set, always exists:

- **grounded-pinned**: at rest (`|v|` under a threshold) with the analytic ground
  inside the band and its struts or a deck carrying it. Out of the Bullet world,
  pose held in the body frame. `railFrozen` (vehicle.h:604) is already this
  mechanism; it is just driven by warp and proximity rather than by resting. A
  pinned hull cannot fall, and the park stops costing a `NeverSleep` re-solve
  every substep (vehicle.cpp:2179).
- **strutting**: moving, rolling, landing. The existing strut law carries it,
  analytic fallback included (#1152's margin keeps it agreeing with the deck a
  ray hits).
- **airborne near the ground**: Bullet is in charge — impacts, cliffs, colliding
  with other hulls. This is the *only* state that needs terrain colliders, so
  this is where the collider floor belongs: driven by hull positions, not by
  where the camera happens to look, with hysteresis so a column is not pulled out
  from under a hull that is about to land on it.

One rule follows: **the collider set never decides whether a resting hull is
supported.** Everything else in #1355's list — ESC to the Space Center, the
camera pulling away, `--terrain-px` at its fine end, a deeper leaf cap — is an
attack on that one rule.

What this does *not* fix, and needs its own answer: a pinned hull must be
released by the right events (thrust, gear deploy, a neighbour's impact, crew
boarding), and a parked plane's weathervaning (#1552) is a heading-hold problem
that pinning would paper over rather than solve.

## 5 · Sequence, each step with its own number

0. **Watch the collider world while the game runs.** `--ground-line` today probes
   at load and leaves, so it measured the runway's own deck (a collider within
   ~210 m of the site, `ana` − `ray` = +2.5 m over_ground) and nothing about the
   live tree. Give it a timestamp so it can run after N sim seconds with the
   camera live. Acceptance: rows showing where `ray=` starts and stops during a
   run, and `ana` − `ray` in metres where both answer.
1. **A witness that does not exist yet**: no test asserts a hull's position
   across a scene switch or a camera pull. `flight/107-recover-grounded` and
   `102-recover-esc-multi` press ESC and check recovery, never the hull's
   altitude. Acceptance: a bed that parks a hull on raw terrain, pulls the camera
   away, and asserts it has not moved — red today if the fall really happens,
   which is currently asserted only from play.
2. **Seed the spawn column** (filed separately): the ship's column exists at the
   first tick. Acceptance: `collision > 0` at t ≤ 0.5 s at a pad spawn (6.0 s
   today), and `flight/1262-a` — the ground roll that answers two different runs
   — stops diverging.
3. **Grounded-pinned**, as above, reusing `railFrozen`. Acceptance: the bed from
   step 1 goes green; a pinned hull costs no Bullet island; `isGrounded()`'s
   100 m-under loophole gets split so "landed" and "underground" are different
   words.
4. **Hull-keyed collider floor** for the airborne-near-ground state. Acceptance:
   no pose reports `collision=0` while a hull is within the band; a landing at
   speed still prints its `[flash]`.
5. Only then **#1568's cap**: with the collider off the leaf depth, md 14 buys
   the 100 m band for +48 patches, +32 draw calls and +0.3 ms/frame per level.

## 6 · What is still unmeasured

- The live collision island's radius under a normal chase camera — the load-time
  probe measured the deck, not terrain.
- The geometric disagreement between the analytic surface and a coarse leaf's
  triangles. The transect bills the band-limit *fade* (0.00 m at md), not chord
  sag, so it does not answer this.
- Whether a hull falls today outside a starved run. #1355 reports it from play
  and `1559-a` manufactures it with `--hold-jobs`; nothing reproduces the ESC
  case.
- The cost of a hull-keyed collider floor: patches per hull per level. The
  render side measures +48 per level at one camera; hulls would add their own.

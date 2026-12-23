# Who holds up a hull that is standing on the ground

Design note for #1355 ("Ships falling through terrain"). It came out of the
#1568 leaf-depth work, which made the collider set measurable: `--terrain-depth`
plus `--terrain-log` turn "the ground is missing" into a row of numbers. Numbers
below are from 2026-12-14 (the §2 table re-measured 2026-12-20); line refs
re-synced 2026-12-23; reproduction commands are inline.

## 1 · What actually supports a hull

Three channels touch the ground and only one of them holds anything up.

| channel | where | answers | needs a terrain collider |
|---|---|---|---|
| strut / leg ground law | `Vehicle::groundContact` (vehicle.cpp:5804), `analyticGroundDist` (5843) | how far down is the ground under this foot | **no** — it falls back to the analytic height field, offset by `terrainMargin()` (physics.cpp:38) |
| Bullet manifolds | post-solve scan, physics.cpp:197 | what hit what, how fast → `[flash]`, `[damage]` | yes |
| contact probe | `PhysicsEngine::BodyInContact` (physics.cpp:485) | EVA only | yes |

`isGrounded()` (vehicle.cpp:9650) is analytic for terrain: COM within
`kShipGroundBand` = 100 m of the analytic surface and slower than
`kShipGroundSpeed` = 3 m/s (constants.h:257). It only asks Bullet inside a
building bubble — the air-platform branch at 9654-9666, which must find the deck.

So **a hull on gear or legs stands on maths, not on the mesh.** The mesh matters
for shape — cliffs, banks, crater rims — for impacts, and for the hull that has
nothing to ray down: `applyGroundForces` returns immediately when the hull has
neither gear nor legs (vehicle.cpp:6167).

## 2 · What the collider set is

`GeoPatch::Update` (terrain.cpp:665) subdivides a patch while it projects
wider than the px budget and **deletes its four children at half budget**;
`~GeoPatch` removes the children's Bullet bodies with them. A collider exists
only where `depth == collider_depth` -- the body's one collision level, which is
the body's **collider law** depth clamped to the visual cap, or `min(--terrain-collider-
depth, cap)` when the dial is set. Raising `--terrain-depth` alone draws more
mesh without moving the ground a hull stands on -- that was #1576's rule, and
`e17b6cd7` (#1355/#1694) took it away: the law now returns the leaf depth
unchanged, so the collider level IS the visual cap and a cap raise moves the
ground too. The math is `terrainColliderDepth` over
`terrainColliderDepthLaw` (terragen.h), applied in `TerrainBody::AttachRoot` and
read by `GeoPatch` (terrain.cpp:329); the older rules were `depth >= max_depth`
and, from #1576, the law clamped to 12. The
set is therefore a function of the camera's *distance* — the measure is
camera-to-patch-centroid, so view direction never prunes the tree (`patchCulled`
is a render-side thing) — plus the half-budget hysteresis and whenever the
builder got to it. Measured with `--terrain-log`:

Every row below is `--system res/systems/ksp_system.json --startship racer,
res/ships/racer.json,Kerbin,pad --terrain-sync --terrain-log --time-accel 0 --timeout 20`,
default window, default `--terrain-px 512`, re-measured 2026-12-20 — the pad camera sits over
`main_space_port`, and #1655 moved that pad from -1.0122/268.8318 to -12.85/89.65, so every
figure here is off the moved site. (The command used to end itself with `--sim-steps 400`;
that still works, but at `--terrain-sync` every frame rebuilds the pile synchronously and 400
frames now costs minutes, so the probe runs 20 s of wall clock. `--terrain-sync` is what makes
that honest: the FIRST `[terrain]` row is already the settled set — at `--orbit-interval 0.5`
across 6 s exactly one row prints, because the row tracks changes rather than frames.
Earlier versions of this table predate the LOD fix (#1573),
whose patch counts were off by hundreds, and the 2026-12-17 pass at the [8,12] -> [8,14] leaf
cap (#1568) read 898 / 890 / 974 / 386 with `collision=84`; the 20 km row is the one that did
not move.) The free-camera rows add `--free-cam-llh 89.65 -12.85 <metres> --free-cam-look 90 -6`.

| pose | cap | patches | deepest | collider | collision |
|---|---|---|---|---|---|
| pad camera, shipped | 14 | 878 | 14 | 12 | 64 |
| free camera 100 m over the pad | 14 | 874 | 14 | 12 | 64 |
| free camera 100 m, `--terrain-depth 16` | 16 | 958 | 16 | 12 | 64 |
| free camera 20 km over the pad | 14 | 386 | 8 | 12 | **0** |

Caveat: the table predates `e17b6cd7` (#1355/#1694, 2026-12-21), which put the
collider level at the leaf cap -- the `collider` column's 12 and the
cap-independence claim below are from the #1576 regime. Re-measure (recipe above)
before quoting.

Two things this table now says that the old one could not. A camera 100 m up
does drill to the cap: pre-#1573 the ask stopped at 13 there and the row read
`collision=0`, which was #1573's bug, not a property of the pose. And once the
cap is at or past the collider level, the collision count is **independent of
the cap** -- cap 14 answers the same 64 as cap 16, because the count is patches
*at one level*, and which patches exist there is decided by the splits above it.
Before the split the same pair read 84 and 64, which is why the old table looked
non-monotone and the knob looked unsafe.

`collision=0` is not an edge case: it is what any pose gets whose LOD ask is
shallower than `collider_depth`, and a hull standing in that pose has nothing
under it but the analytic field.

Arrival was a race, and the probe had to name its clock. Sampled finely
(`--terrain-log --orbit-interval 0.05`), the first `[terrain]` row with a collider
under a pad-spawned ship sat at sim t = **0.9 s** in a real-time run, at md 12 and
md 16 alike. Fast-forwarded with `--sim-steps`, the same row read t = 6.0 s (md
12), 6.9 (14), 7.1 (16) — the single worker starves of wall instants, which is
#1559's mechanism rather than a property of the cap. A draft of this note quoted
only the starved numbers as "six seconds of no ground"; that was wrong, and the
distinction is the point: the delay is load-dependent, so it is a race a player
meets on a busy frame, not a fixed grace period.

#1570 took that case off the race, and two rounds of review took three more with it.
`seedGroundUnderHulls` (tick.cpp) drills the one column under a non-railed hull toward
`collider_depth` inline on the sim clock, once per hull per body attach, and bills each
drilling tick as `[groundseed] t= hull= body= depth= levels= reached=`. The harness parses
those rows (`groundseed`), which is what lets a bed pin the drill itself instead of "the
tree got deep somewhere". Its companion for the hull is `[groundhold]` (finding 8): a hull
heading down through a column that has no collider yet, with `for=` how long it has been
held and `depth=` how far its belly got from the support it is eased onto (+ under it,
- above); `--no-ground-hold` turns the hold off. Four things this took to get right, all measured:

- It refused to drill a column a queued job already owned, and the caller latched
  "seeded" anyway. A hull arriving mid-run then flew 40 further sim seconds with
  `collision=0` while the starved worker got around to it, and the #1559 tripwire printed
  `[ground]` at t=62.4. (#1682 later showed that row is a hull under a flat sea's datum, not
  a starved column -- finding 3.6. The latch was still real: `SeedColumnUnder`'s assert fires
  if the takeover bails.) `seedColumnTo` now takes the column over: build inline, and
  `buildKidsNow` clears the flag, so the queued continuation lands, finds it clear and
  discards its grids -- what the collapse path already did. This does burn the worker's
  work: 4 `GridGeom`s built and dropped in the 1570-b run, under gdb. Small, but not
  "work it was going to do anyway".
- It seeded from `b->frame`, the non-rotating one. The tree lives in the axes that spin
  *with* the body (`cameraInBodyFrame` undoes the render rotation; `GetTerrainHeight`
  samples the rotating-frame position), so that seed drilled a column spin then moved away
  from the hull: 44 patches built, `collision=0`, `deep_off` 6200 km.
- Drilling the whole column at once is a hitch, not a free win: 44 patches in one frame,
  and that frame was the worst of the run at **176 ms** against 68 ms everywhere else in
  that same run (1570-b's args plus `--perf --perf-interval 0.05`). Total wall cost is nil
  -- 2.03 s either way, three runs each -- the cost is in the shape. The pass now spends 2
  levels a tick, which measured 84 ms in the seed window and completes an Earth column in
  6 ticks (t=0.017→0.100 at a pad). The budget is
  a patch count, not a deadline: a wall-clock budget would make the collider set depend on
  machine speed, which is #1262's subject. `render/1570-a` pins the budget with
  `max(levels) <= 2`.
- Corners are float32, so deep splits leave hairline gaps inside a parent: a direction can
  be in the parent and in none of its four children, and the drill stopped there. Two
  independent reimplementations over 200k random directions stopped short on ~0.002% of
  them. `seedColumnTo` now follows the nearest child centroid, and `SeedColumnUnder`
  asserts a call either reached the level or built something -- restoring the bail trips
  that assert rather than leaving a hull on the analytic field.

Sampled at 0.2 s of sim at an Earth pad, the first `collision > 0` row is now t = **0.1 s**
in real time and t = **0.2 s** under `--sim-steps` (it was 0.5 and 4.8), and `render/1570-a`
pins the fast-forwarded half; deleting the seed call there moves that row to t = 9.8. For an
arrival rather than a spawn (`flying-slow`) the hull crosses into the relief band around
t = 19-22 -- the exact tick moves run to run, because the worker's arrival order feeds back
into contacts (#1262) -- the column reads `reached=1` about 0.08 s of sim later, and the
next sampled row is `deepest=12 collision=4` with the tripwire silent; `render/1570-b`
pins that. It is still one column under the COM, not a floor: a pose whose px ask stops
above the level still reclaims it, so the 20 km row above is unchanged, and a wide hull's
other feet still ride the LOD. `flight/1262-a` is still red, and the red is smaller than it
was: re-measured 2026-12-17 over 13 boots, every line the harness counts as differing is a
`[terrain]` row (607-1,170 of 31,014 per pair -- e.g. 314 / 322 / 358 patches at t=60 s), while
all 1,200 `[surfinfo]` rows, the `[orbinfo]` rows and the `[grndlog]` rows come back
byte-identical, and `--terrain-sync` makes a pair compare identical outright. The frontier is
still machine-dependent, which is #1262's subject rather than this one; what the seed settled
was the hull's own ground.

## 3 · Where it breaks

1. **Support authority is undefined.** A resting hull is held by struts
   (analytic), by Bullet (only if the mesh is there), by `railFrozen` (only when
   the player or the proximity manager decides to rail it), or by nothing. The
   game has no state that says "this hull is resting and here is what holds it".
2. **The hulls that do need Bullet are the ones with no springs**: gearless
   hulls (vehicle.cpp:6167) and geared hulls past their bump stops, where the
   strut curve deliberately hands the hull to collision at `kStopMax × travel`
   = 1.25 × travel (wheel.h:50). That handover has no witness row and no check
   that a collider exists. The beds that used to witness it — `flight/1216-a/b`,
   `flight/1268-a/b` — are dead: `e2e/INDEX.md` says they now red for a missing
   scripted arrival, not for the struts. So the handover currently has no live
   witness at all.
3. **`isGrounded()` has no lower bound.** `alt < kShipGroundBand` (vehicle.cpp:9678)
   calls a COM up to 100 m *under* the surface Landed, while
   `reportMissingGround` speaks at 10 m (tick.cpp:122). Science, recovery, rails
   and the camera all read the loose one, so a hull the tripwire calls buried is
   reported as landed.
4. **A pose whose ask stops above the level has no ground at all.** At 20 km the
   ask stops at depth 8 while the level is the leaf cap, so the body logs
   `collision=0` with the whole landscape drawn. Raising the cap used to leave
   this alone — #1576 held the level at 12 — but the level now rides the cap
   (`e17b6cd7`), so a cap raise widens it for a shallow ask; what closes it is
   the hull-keyed floor (§5 step 4), not either knob. And #1568's visual win
   (the 100 m band going from 0.35 to 0.79 of the field,
   docs/terrain-quality.md finding 4.6) is now one surface with the collider
   level.
5. **Nothing repairs a collider lost mid-visit.** #1570 drills one column per hull per
   attach, which is why arrival stopped being a race, but a hull that *rolls* across the
   tree after that leaves its column behind: nothing re-drills, and the LOD only catches up
   when the camera follows. And `reportMissingGround` (tick.cpp) still only prints one
   `[ground]` row and latches `underGroundReported`: it does not re-drill the column,
   re-seat the hull, or park it. #1561 covers its other blind spot: it samples the column
   straight down, so a hull inside a cliff's side stays quiet.
6. **The wire can read a sea its own body says isn't there.** It compares the hull against
   `GetTerrainHeight`, and over a Flat sea that height is clamped UP to the datum
   (`terrainHeightFade`): below it the authored "surface" is the clamp, not ground, and the
   air there is sea-level air (`flight/245` is that law). Measured in 1570-b on the e2e
   fixture Earth, which authors `"ocean": "flat"` where shipped authors `"mesh"`: `alt_asl`
   88.6 m at t=61.8, -245.8 at 63.8, -576.6 at 65.8, with `rho=1.225 kg/m3` the whole way and
   `--force-log other=0` -- no buoyancy, no water drag, no splash, because `applyWaterForces`
   (vehicle.cpp) is Mesh-mode only. The wire spoke at its 10 m threshold in 4 boots of 5, and
   the `[terrain] camcol=11 vs 12` correlation that looked like a starved column turned out to
   be a bystander. It now skips a point whose authored surface sits at or below the datum on
   a Flat-sea body, and `[ground]` carries `col=`/`coll=` so what is left names itself:
   `flight/1559-a`'s manufactured starvation reads `col=9 coll=0` (nothing on the path at
   all), where a hull under a mesh that failed to catch it reads `coll=1`. The fixture's drift
   is its own issue -- `utils/fixture_drift.py` counts 64 paths behind `res/systems`, and no
   bed has ever splashed in the sea the game ships.
7. **The surface a hull collides with used to be a different surface from the one it is drawn
   on; now they are one level (#1355).** Bullet terrain hulls existed only at `collider_depth`,
   which #1576 clamped two rungs under the leaf cap (12 while the LOD drew leaves at 14). A 2
   m-step transect along the KSC runway line (`--terrain-transect
   'Kerbin,1,1024,at=ksc_runway,len=2000,step=2'`, 9000 samples) measured that pair disagreeing
   by median 0.11 m, p99 0.46 m, max 0.75 m; signed, 39.1% of samples more than 5 cm BELOW the
   drawn surface and 35.9% more than 5 cm ABOVE it. For a rover that is wheel flex; for a 0.75 m
   suit it is the whole kerbal, which is the player-visible "kerbals are inside terrain"
   (#1688). A suit has no gear path (`applyGroundForces` early-returns for a gearless hull), so
   its support is Bullet's hull plus `kFloorDrop`'s 0.4 m snap.
   The first answer was suit-side: `applyEva` lifted a resting suit onto `sitError()`'s support
   at 0.05 m/substep within a 1 m reach, made **one-way** after the downward branch walked a
   kerbal 1.97 m across ice in 15 s of no input (#1692) -- that travel is Bullet's penetration
   recovery, a position correction, so `[evalog] vel=` read 0.01 m/s straight through it and only
   `pos=` saw it. The law is gone. With the hull on the quads the leaves draw it does nothing
   while walking (identical rows with and without), and at the leaf level it fired every substep
   because mesh and analytic target sit inside its 1 cm band: 83 sign changes of d(alt)/dt in
   18 s against 2 without it (#1694). `terrainColliderDepthLaw` now returns
   `terrainLeafDepthLaw` unchanged -- hull counts, memory and the every-leaf contrast in
   docs/terrain-quality.md.
   `Kerbal::sitError()` stays as a measurement only, printed by `--eva-log` as `sink=`, but it is
   a weak one and was mis-sold for a while: it is hull-vs-**analytic-field**, not hull-vs-picture.
   On a graded site the field is flat by construction (and on a building deck `groundAltAt()`
   returns the deck), and rest rows on nearly-flat ice carry a ~0.14 m constant from the suit's
   own geometry -- measured the same at collider 12 and at 14 (-0.138 / -0.150). The instrument
   that actually prices a split is `--terrain-transect`, whose `S` rows print asl at each depth:
   `mesh@12 vs mesh@14` over 9000 samples at `ksc_runway` reads median 0.109, p99 0.460, max
   0.750 m, 39.1% signed below / 35.9% above. That gap is now zero by construction rather than
   empirically small -- `AddTerrainCollision` builds its shape from the same `GridGeom` the leaf
   draws -- which is why the change is pinned by the law's unit check and by `[terrain]`'s
   `collider=` field, not by a suit sitting still.
   Its ray half still matters, because sites are graded: at `main_space_port` / `polar_pad` the
   deck sits 1.78 m / 5.0 m above the field, so any support rule written against the field alone
   drops every kerbal off the spaceport.
   The witness beds `crew/1688-a` and `crew/1692-a` went with the law -- their bands were
   calibrated to what the law delivered, not to what the surface delivers.
8. **A hull whose column has not built its collider has nothing under it, and it falls
   through the world.** Colliders exist only at `collider_depth`; the drill (§2) needs ticks.
   Manufactured starvation (`--hold-jobs 0,30000`) driving a hull at the authored surface at
   260 m/s: §3's tripwire printed at 10 m under, then the hull splashed on the sea shell a
   kilometre below the mountain it was aimed at. `Vehicle::holdPendingGround()` catches a hull
   that is ARRIVING — seen above the support, moving inward, over a column whose `collider` is
   false — and eases it onto the support: allowed inward speed `min(2, sqrt(2 a d))` in the
   metres of remaining fall, so it eases onto the surface instead of crossing it. Same dive:
   444 `[groundhold]` rows with the belly held within about a metre of the support (dips read
   -0.2 to +1.1 m — `low` comes from the hull's AABB and swings with attitude; one substep of
   travel at 260 m/s is 1.44 m), tripwire silent, no splash. `flight/1682-a-held-where-the-ground-has-not-landed`
   pins it; `flight/1559-a` keeps the uncapped witness with `--no-ground-hold`. A healthy dive
   prints 0 rows, so the gates — and the one ray behind them — cost nothing until a column is
   actually missing.
   The arm latch is what keeps parked craft out. A hull FIRST seen already under the datum is
   not arriving, it is standing on a graded pad: at `site=north_pad` the field sits 5.7 m ABOVE
   the deck the hull really rests on (`[groundhold] depth=5.7 col=3` in the spawn substeps of
   `flight/560-parked-hull-bills-nothing`), and arresting its settling there reddened that bed.
   #1688 met the same disagreement from the suit side — 1.78 m at `main_space_port`, 5.0 m at
   the polar pad, which is where the sites' authored `height_m` (`res/data/ksp_launch_sites.json`
   — 1.75 and 5.0) shows up as a deck rather than as terrain. So `GetTerrainHeight` is a stand-in, never the authority (#1608, #1655), and
   a law that PLACES a body on the field is the extreme version of the mistake: it reddened 13
   beds in a full battery — parked decks, graded pads, four ladder hangs — before it was
   reverted.
   What the hold is still not: a floor with friction or an impact. A hull the drill never
   delivers stands on an analytic surface — no damage, no grounding sound, no friction. It no
   longer sinks through it either: under the support the same curve runs the hull back out at
   `kRiseSpeed` 0.25 m/s, which beats gravity's own step (g·h ≈ 0.05 m/s at h = 1/180 s), so a
   held hull hovers at the surface instead of creeping down at 3 m/min. Nothing tells the player
   that either — `[groundhold]` is the only row that says the ground is missing, because the 10 m
   tripwire is silent here by construction. And a hull that got under a patch some other way
   stays trapped: Bullet reports no contact for a body already inside one (`col=14 coll=1` while
   §3's tripwire printed); this law only refuses to put hulls there.

## 4 · The model this suggests

Make the support authority one thing, and stop asking the render tree to be it.

Three states for a hull near a surface, all decided from the analytic field —
which, unlike the collider set, always exists:

- **grounded-pinned**: at rest (`|v|` under a threshold) with the analytic ground
  inside the band and its struts or a deck carrying it. Out of the Bullet world,
  pose held in the body frame. `railFrozen` (vehicle.h:627) is already this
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
camera pulling away, `--terrain-px` at its fine end — is an attack on that one
rule. A deeper leaf cap used to belong on that list too; #1576 took it off.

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
2. **Take ground arrival off wall-clock luck** (#1570) -- done, §2. A fast-forwarded
   start, a quick load or a busy frame left the column undrilled while physics ran.
   The hull's own column is now drilled on the sim clock: the first `collision > 0`
   row at a pad spawn is t = 0.2 s under `--sim-steps` (was 4.8) and 0.1 s in real
   time, and an arriving hull gets the same treatment (`render/1570-a/b`). The
   `flight/1262-a` half of that acceptance did not land, though it moved: measured
   2026-12-17, the two boots now agree on every physics row and disagree only in
   `[terrain]` rows, so it is the frontier -- not the ground under the hull -- that
   keeps it red as #1262's.
3. **Grounded-pinned**, as above, reusing `railFrozen`. Acceptance: the bed from
   step 1 goes green; a pinned hull costs no Bullet island; `isGrounded()`'s
   100 m-under loophole gets split so "landed" and "underground" are different
   words.
4. **Hull-keyed collider floor** for the airborne-near-ground state. Acceptance:
   no pose reports `collision=0` while a hull is within the band; a landing at
   speed still prints its `[flash]`.
5. **#1568's cap** landed 2026-12-17 (`a271d5d3`): the leaf law is [8,14], and
   at px 512 two levels cost +136 patches / +85 draws / +0.13 ms of work. The
   Bullet clamp of that era (#1576, level held at 12) went with `e17b6cd7`,
   which rides the collider level on the leaf cap (§3.7). It did not close this
   section's point, and at px 128 it made the arrival of colliders *worse*
   (708 -> 564 by t=24 s) because the mesh and the collider frontier share one
   builder.

## 6 · What is still unmeasured

- The live collision island's radius under a normal chase camera — the load-time
  probe measured the deck, not terrain.
- The geometric disagreement between the analytic surface and a coarse leaf's
  triangles. The transect bills the band-limit *fade*, printed in octaves
  (`fade_md=`), not the chord sag of a coarse triangle strip, so it cannot answer
  this.
- Whether a hull falls today outside a starved run. #1355 reports it from play
  and `1559-a` manufactures it with `--hold-jobs`; nothing reproduces the ESC
  case.
- The cost of a hull-keyed collider floor: patches per hull per level. The
  render side measures +48 per level at one camera; hulls would add their own.

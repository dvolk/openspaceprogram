# Ship-anchored bubble frames — design + staged plan

Status: proposal for #1512, written 2026-12-12, reviewed by two adversarial
passes (fact-check + design critique, in `findings/`). **This is a design
document, not a result.** Nothing here is implemented or verified.

**Recommendation: NARROW SCOPE.** The durable fix for the confirmed bug is a
*local-chart differencing discipline* (never difference root-composed
absolutes), plus landing the already-verified #1513 offset + render/pick fix.
The full ship-anchored bubble frame below is a sound **endgame** for
interstellar / multi-cluster AI, but it does not cleanly deliver its headline
promise on its own (§3), and that scope is speculative today. Build the
discipline now; build the bubble only if/when interstellar or distant off-rails
AI ships are actually wanted. The staged plan (§7) is the endgame design, not a
commitment to build it now.

Read alongside: `docs/physics.md` (coordinate spaces + ULP budget),
`docs/camera.md`, `reports/building-frames2026_11_15` (the #850 precedent),
`reports/physics-vs-bullet2026_11_25` (the #1092 split). DESIGN.md lists
interstellar travel as speculative-but-wanted ("would need floating-origin
physics") and distant AI ships as a goal (#1511).

---

## 1. The problem

A ship's frame coordinates are doubles measured from its frame's origin. When
the ship sits directly under Kerbol at the oort (1e15 m) or interstellar
(1e17 m) bed, that origin is astronomically far away, so the position ULP is
0.125 m / 16 m. Bullet's per-substep increment `v*h` rounds to zero below half a
ULP: radial motion sticks until `v* ≈ ULP/(2h)` (11.25 / 1440 m/s at h=1/180),
then jumps a whole ULP. Confirmed bit-exact with `--eva-trace` (#1511). It is a
*coordinate* problem, not a force problem — the acceleration fit was identical
on every bed.

The bug only bites at r ≳ 1e12 m. Normal play (planets, moons, stations) never
gets there: inside a body's SOI, coords are radius-sized (~1e7 m → ULP ~1e-9 m).

## 2. What the offset fix (#1513, branch `wip/1513-visual-pick`) did and didn't do

`PhysicsEngine::origin` rebases the **Bullet world**: poses stored relative to
`origin`, `comPos()`/`partPos()` add it back. That made the integrator smooth,
and (with the render/pick fixes on that branch) the picture and clicking smooth.
**But it did not change what frame coordinates mean.** `comPos()` still returns
~1e17, because the ship's `frame` is still Kerbol's inertial node. Consequences:

- **Cross-hull differencing re-quantizes.** `Kerbal::applyLadder`/`hatchPose`
  (eva.cpp) differ the *ship's* ladder pose against the *kerbal's* pose — two
  independently rounded frame-absolute numbers. Still broken.
- **`gapTo` composites to root.** `Vehicle::gapTo` (vehicle.cpp:9081) walks to
  the tree root and composites BOTH hulls before differencing, so proximity and
  docking distance quantize even for two nearby ships.
- **Torque levers quantize even same-vehicle.** `partPos(p) − com` is
  Sterbenz-exact as a subtraction, but both operands are grid-rounded (`frameS`
  adds origin then subtracts), so RCS/thrust/gravity **torque arms** carry up to
  ULP/2 error (8 m at 1e17). Translation cancels; torque does not. Attitude
  control at distance is affected, not just the ladder.

The pattern: offsetting Bullet is whack-a-mole because the *source* of the big
numbers — the ship's frame, and the habit of compositing to root before
differencing — is untouched.

## 3. The idea, and its honest limit

Make the ship's **frame itself** a small co-moving chart, so frame coordinates
are metres by construction. This is the #850 building bubble generalized from
"anchored to a building's pose law" to "anchored to a ship-cluster's fitted
conic".

| | #1513 offset | bubble frame |
|---|---|---|
| what changes | Bullet world rebased by `origin` | `ship->frame` becomes the bubble |
| `comPos()` returns | still ~1e17 | metres (bubble-local) |
| velocity | frame-absolute (huge) | localized (root_vel subtracted) |
| anchor | follows integrated pose (drift rebase) | a **frozen fitted conic**, propagated analytically |

The anchor must be a conic, **never the ship's integrated pose**: a frame that
chased the ship would make thrust produce zero relative motion (circular). The
conic is fitted once at creation; the ship moves inside it under thrust; the
origin coasts analytically. This is `buildingorbit::stateAt` with
`Mode::SkyFixed`, `spinRate=0` (non-rotating → no Coriolis on EVA/RCS), eccentric
orbits allowed (unlike a body-fixed building).

**Free-fall correctness:** the origin is in free fall, so its acceleration
`A = g(origin)` is subtracted from member gravity via `GetFictitiousAccel`'s `−A`
term (already done for stations: "a ship at rest in an orbital station's frame
is weightless"). What remains is the gravity gradient across the bubble — two
ships at different local positions drift apart at exactly the rate their
different orbits dictate. The tides *are* the "different orbits in one bubble"
expression; no special mechanism. At oort/interstellar range the tidal term is
tiny, so drift is glacial (correct).

**The honest limit (why this is endgame, not the near-term fix):**

1. A bubble makes `comPos()` local, but consumers that **composite to root
   before differencing** (`gapTo`, docking distance, any root-space reader)
   still quantize. Cross-hull smoothness needs a **local-chart differencing
   discipline with or without the bubble**. That discipline is the actual fix
   for the leak class; the bubble is one way to make local coords the default.
2. The accelerating conic anchor **relocates quantization to lifecycle
   transitions**: re-anchoring under a continuous burn composes through the
   parent frame and injects ~ULP(parent) error (16 m at interstellar) every
   ~45 s, where a within-frame `shiftWorld` errors at ~1e-12 m. The anchor buys
   nothing a ship needs (no static deck to land on) and costs lifecycle, churn
   and snaps. If built, prefer **large bubbles + within-bubble `shiftWorld`**,
   re-anchoring only at regime transitions.

**Regime rule:** inside a body's SOI, no bubble — the rotating frame already
gives small coords and stationary terrain/air/pads; a ship bubble there would
see terrain streaming past and pay re-anchoring forever. On SOI entry, reparent
into the body frame and retire the bubble. (The Venus balloon platform is a
*driven building* bubble — it exists for kinematics, a moving deck to land on,
not precision.) Deep space far from any body frame is where a conic-anchored
bubble earns its keep. The trigger is "is my frame origin far enough that ULP
stiction matters", not "space vs atmosphere".

## 4. What already exists (grounded; file:line on `wip/1513-visual-pick`)

- `Frame` (frame.h): `parent/children`, `soi`, `driven_tick`, `SetDrivenState`,
  `root_pos/vel/orient/accel`, `gravity_center`, `omega_total`,
  `GetFictitiousAccel`, `switchFrameState`, `switchFrameSpin`,
  `GetPositionRelTo/GetVelocityRelTo`.
- `Frame::UpdateOrbitRails` (frame.cpp:146): parent-first walk; a `driven_tick`
  node writes its state via the pose law, then clocks children. Pure f(time).
- `buildingorbit::stateAt` (buildingorbit.h): propagateKepler + `a = −mu/r³·p`
  + attitude. The anchor-law template.
- `attach_bubble_frame` (buildings.cpp:474): mints a `Frame`, sets `body=host`,
  `soi=bubble_km*1000`, `driven_tick`, hangs it off the pose frame, pre-clocks at
  t=0. The creation template. `setSoi` (vehicle.cpp:9022) requires
  `newFrame->body != nullptr`, so a ship bubble must carry its host body.
- `Vehicle::moveToFrame` (vehicle.cpp:8889): the full hop — `switchFrameState`,
  `switchFrameSpin`, `placeShip`, continuity tripwires with `continuityTol`
  scaling (#489).
- `Vehicle::soiTarget` / `switchFrames` (vehicle.cpp:9001/9034): descend into the
  nearest child bubble, exit to parent past `soi + soiMargin`; hysteresis
  `soiMargin = min(kSoiMargin, soi/10)` (#850).
- `Vehicle::goOnRails` / `leaveRails` / `railAdvance` (vehicle.cpp:9157/9306/9327):
  park to a conic in `getNonRotFrame()`, frozen-rails for grounded, wake hops via
  `switchFrames`. `railAdvance` asserts only `body != nullptr` +
  `omega_total == 0` (9330/9334) — a ship bubble would satisfy both, so the guard
  does NOT prevent a conic being fit in bubble-local metres; the ground end-test
  (9362+) would then misfire ("lands" at planet radius in local axes). The conic
  frame must be lifted to the body node by `getNonRotFrame`.
- `Game::updateProximity` (game.cpp:2149): wake/park by radius, warp capped below
  `kRailsWarp` while any hull is live; `cullFarDebris` for airborne debris.
- `PhysicsEngine::origin` / `shiftWorld` / `physicsOrigin()` (physics.h): the
  #1513 seam, commented "per-cluster (#1512) swaps the source here".
- `--eva-trace` (tick.cpp, wip branch): the diagnosis instrument; `posl` is the
  origin-relative readout.

## 5. What is genuinely new / hard / uncertain

The places this is most likely to be wrong or cost more than it looks. Each
needs a spike or a pin before the stage that depends on it.

1. **Driven-frame gates key on `building`, not "driven".**
   `isNonInertial()` = `rotating || building != nullptr` (frame.h:118);
   `getNonRotFrame()` walks to parent only for rotating/building (frame.h:124).
   A ship bubble is driven but neither, so today it would get **no `−A` term**
   (members drift at full g) and be returned by `getNonRotFrame()` as itself
   (conic fit about the bubble origin — wrong). *Fix:* generalize to
   `driven_tick != nullptr` (or a `driven` flag) for those two, while keeping
   building-specific readers keyed on `building`. Audit how many readers assume
   "driven ⇒ building".
2. **`building == nullptr` used as a guard misfires for a ship bubble.**
   eva.cpp `onDeck`/`onStation` (54/79) and the ground-alt / ground-contact
   analytic fallbacks key on `building`; a driven non-building frame can read
   **grounded=true in vacuum**, nonsense gear contact, wrong EVA-spawn upDir,
   wrong camera vertical. Audit every `frame->building` reader.
3. **render.cpp:147 / :815 hard-assert** `bodyInertial ==
   ship->frame->getNonRotFrame()`. A ship bubble must hang **directly under the
   body inertial node** AND `getNonRotFrame` must walk it there, or the HUD/marker
   lift asserts fire.
4. **Frame lifecycle.** The tree is load-once at runtime; ship pointers
   (`ship->frame`, `rail_epoch`) rely on node stability. Deletion machinery
   exists but is building-scoped (`~StaticBuilding` detaches-and-deletes its
   bubble, terrain.cpp:52-66). Bubble retirement must reparent/park every member
   first and never free a node a hull points at. Save/load of dynamic nodes has
   **no representation today** — prefer saving anchor elements + local pose and
   re-minting the node on load.
5. **Dynamic creation has no hook.** `soiTarget` only descends into *existing*
   children; a ship waking at 1e15 finds no child bubble and stays in the
   inertial node (huge coords). Creation must hook the wake/unrail path
   (`leaveRails` → `switchFrames`) and the "active ship far from any frame
   origin" condition. Decide ownership (ship? game? cluster manager?).
6. **`goOnRails` reparents OUT of the bubble** (vehicle.cpp:9216, `frame =
   inertial`) and rails never hop back in (`soiTarget(..., skipSameBody=true)`).
   Empty-bubble retirement must compose railed members' poses; a parked member
   is no longer in bubble coords.
7. **One global `PhysicsEngine`.** Distant AI ships off-rails in *different*
   bubbles cannot share one Bullet world (the original bug). Options: (a) one
   world per active bubble — a big lift (`groundRay`, drawer, picking,
   `create_physics` assume a singleton); (b) only the player cluster physical,
   other bubbles propagate members analytically ("bubble rails"). Stage (b)
   first, defer (a). Do not assume multi-world is cheap.
8. **Sibling-bubble hops pass through huge parent coords.** `soiTarget` exits to
   `frame->parent` before descending into another bubble; the intermediate tick
   expresses the ship at ~1e15 → one tick of quantization. `continuityTol`
   scales (#489), but note **`continuityTol` tolerates ~1e5 m at 1e17**, so
   "tripwires silent" is NOT a smoothness witness at distance — measure per-hop
   position jumps directly.
9. **Conic/UI readers inside a bubble.** Orbit map, AP/PA, porkchop, maneuver
   nodes, HUD prograde, `inTerrainBand`, `computeOrbitElements` read a conic
   about a body centre; inside a bubble the ship's state is local. Compose to the
   body node on demand (`comStateIn(getNonRotFrame())`). Element sensitivity to
   the composed quantized position at 1e17 (relative error ~1.6e-16) is probably
   fine but needs a numerical check, not a hand-wave.
10. **`gravity_center` is large for a distant bubble.** `SetDrivenState` sets
    `gravity_center = −pos` ~1e15; `applyGravity` (vehicle.cpp:3782) computes
    `pp − gravity_center` with no catastrophic cancellation (pp is metres), but
    `pp + pos` rounds part positions onto the ULP grid, so **tidal levers
    quantize**. Pin that the tidal difference survives double rounding at 1e17.
11. **Warp.** At `time_accel >= kRailsWarp` only conics step; an off-rails hull
    at rails warp trips a debug **assert**, not a graceful freeze. A bubble under
    warp must park members (composed conic or frozen) and keep its origin
    propagating; wake back on exit. `syncWorldFrame` skips hulls outside
    `worldFrame` on origin re-anchor — handle bubble members explicitly.
12. **Docking / staging / undocking across bubbles.** Docking = join the target
    frame (#848); two hulls in different bubbles must reparent into one before
    the merge, momentum bookkeeping in composed velocities. Staging splits one
    hull into two inheriting the bubble; one may drift out. The merge path was
    written for same-frame hulls — audit its frame assumptions.
13. **N-body future (speculative).** A frozen conic anchor is patched-conic;
    under N-body the anchor needs numerical integration. `driven_tick` is generic
    enough not to preclude it; note it, don't solve it.

## 6. Situations to test against (conceptually)

From DESIGN.md "Have"/"Future" + KSP's typical situations (we aim slightly beyond
KSP: distant AI ships, interstellar). Each becomes an e2e bed / unit pin.

| # | Situation | Stresses |
|---|---|---|
| S1 | EVA kerbal lets go of a ladder at oort/interstellar, drifts, RCS back | the original bug; cross-hull hang law |
| S2 | Kerbal climbs / hangs off a moving ship at distance | `applyLadder`/`hatchPose` differencing |
| S3 | Two ships rendezvous & dock in deep space | `gapTo` root quantization; sibling reparent; merge momentum |
| S4 | Undock / stage in deep space; one fragment drifts away | bubble inheritance, exit + re-anchor / rails |
| S5 | Long continuous burn in a bubble | soi exit churn, re-anchor error vs within-frame shift |
| S6 | Ship coasts into a planet's SOI and lands | bubble retirement, reparent to rotating frame, terrain |
| S7 | Plane takeoff/landing on a runway; rover driving | atmosphere regime — must be UNCHANGED (no bubble) |
| S8 | Land on the Venus balloon platform / an orbital station | driven building bubble interplay; no nesting assert |
| S9 | Time warp in a bubble; warp while landed; quickload mid-burn | warp parking/assert, frozen rails, save/load |
| S10 | Two active ships far apart (player + distant AI) | multi-cluster; single-world limitation |
| S11 | AI ship leaves rails, thrusts, flies an atmosphere, docks, lands | full #1511 requirement; regime transitions |
| S12 | Debris dropped far from player; `cullFarDebris` | policy unchanged (airborne cull only); retirement |
| S13 | Orbit map / porkchop / maneuver node / HUD in a bubble | conic composition to body node; element precision |
| S14 | Science / recovery / tracking station with a bubble member | UI readers, save/load, rails vs bubble display |
| S15 | Interstellar 1e17+ (speculative endgame) | ULP budget at the extreme; anchor precision |
| S16 | Rescue: kerbal stranded alone in deep space | a bubble around a single suit; minimum member |
| S17 | RCS / thrust attitude control at distance | torque-lever quantization (§2), even same-vehicle |

## 7. Staged plan

Two tracks. **Track A (recommended now)** is the narrow fix; **Track B (endgame)**
is the full bubble, built only if interstellar / multi-cluster AI is wanted. Each
stage is independently verifiable and revertible; don't start N+1 until N's
witness is green.

### Track A — close the leak class now
- **A1.** Land the verified #1513 offset + render/pick fix (branch
  `wip/1513-visual-pick`) to master. Witness: S1 smooth by eye on the **real
  display** (offscreen did not reproduce the user's stepping), picking works,
  `make test` green.
- **A2.** Add one shared local-chart differencing helper (`relPose`) and fix the
  cross-hull sites: ladder hang/hatch, `gapTo`, docking distance. Audit every
  root-composed differencing site and adopt the discipline "never difference
  root-composed absolutes; difference in a local chart". Address torque levers
  (S17). Witness: S1/S2/S3/S17 smooth at oort AND interstellar; per-hop position
  jumps measured (not just tripwires).
- Rollback: A2 reverts to A1; A1 reverts to master@4c490b24.

### Track B — the bubble endgame (deferred)
- **B0 Groundwork & pins (no behavior change).** Audit every reader of
  `isNonInertial`/`getNonRotFrame`/`frame->building`/`gravity_center`/`root_accel`
  for "driven ⇒ building" assumptions (frictions 1–3). Pin building-bubble
  behavior + frame-switch continuity (test_frames.cpp). Numerically check
  element sensitivity (9) and tidal survival (10). Decide ownership/lifecycle
  (4/5) and save representation (anchor elements + local pose). Witness: audit
  table + pins + numbers.
- **B1 One bubble, player cluster, single world (core spike).** Generalize the
  driven gates (1); add a ship-bubble factory mirroring `attach_bubble_frame`
  anchored via a `stateAt`-style law; hook creation on wake/unrail far from any
  origin (5); set `physicsOrigin` to the bubble origin. Members: active ship +
  its suit. Exit: SOI entry → reparent + retire; soi exit without a body →
  re-anchor or park. Prefer large soi + within-bubble `shiftWorld`. Test whether
  the #1513 render/pick fixes are still needed once coords are local (don't
  assume). Witness: S1/S2 smooth + ladder + picking; `make test`; per-hop jumps.
- **B2 Lifecycle hardening.** Proximity → reparenting (8); retirement when empty
  (4/6); save/load re-mint (4); warp parking (11); conic/UI composition (9).
  Split this stage — it is overloaded. Witness: S4/S5/S9/S13; save round-trip.
- **B3 Regime transitions & atmosphere boundary.** S6/S7/S8/S11/S12; confirm the
  atmosphere path is behavior-identical (no bubble inside a SOI). Witness: regime
  beds.
- **B4 Multi-cluster (the big one).** Distant AI off-rails in their own bubbles
  (S10/S11); decide per-bubble worlds vs analytic bubble rails (7). Largest cost.
  Witness: two active ships far apart, both thrusting, both smooth.
- **B5 Cleanup & docs.** Remove the offset machinery if superseded (or keep
  `shiftWorld` as the within-bubble rebase); update `docs/physics.md` /
  `docs/camera.md`; close #1512/#1513; #1511 only when S1 is green by eye on the
  real display.
- Rollback: each Bn reverts to B(n−1); B1 reverts to Track A.

## 8. Alternatives considered

- **Keep patching consumers (#1513 style).** Works per-leak but the class is
  open-ended (ladder, gapTo, torque, IVA, docking MFD, AI each add more). The
  `relPose` discipline (A2) is the minimal principled version of this.
- **long double / float128 positions.** Bullet is double-only; software quad is
  slow in hot paths (perf is a project value). Rejected.
- **Per-tick rebase without frames.** That is #1513; rebases Bullet but not the
  frame, so cross-hull laws still quantize. Not the class fix.
- **Velocity-only Krakensbane shift.** Localizes velocity but not position; the
  position ULP is the confirmed bug. Insufficient alone.
- **Cap playable distance / drop interstellar.** Honest fallback if B4 proves too
  costly; DESIGN.md wants interstellar + distant AI, so not the first choice.
- **KSP's own approach** (floating origin + Krakensbane + per-vessel packing) is
  essentially this design — precedent the shape works, not a guarantee it fits
  our load-once frame tree cheaply.

## 9. Open questions for the user

- Approve Track A now (land offset + `relPose` discipline), bubble as endgame?
- Bubble ownership: per-ship, per-cluster, or a game-level manager?
- B4 appetite: per-bubble Bullet worlds in scope ever, or rail distant AI ships
  until interstellar is actually pursued?
- Ship-bubble soi size: buildings default 10 km; larger reduces re-anchor churn
  under burn (S5) — what radius?
- Land the #1513 render/pick fixes to master first (verified, harmless), or hold
  on the branch until B1 decides if they survive?

## 10. Verification habits

- Judge the fix on **frame-local / origin-relative** motion (`--eva-trace posl`),
  not the frame-absolute readout (quantized by design at distance).
- `continuityTol` tolerates ~1e5 m at 1e17, so tripwires are NOT a smoothness
  witness at distance — measure **per-hop position jumps** directly.
- Keep e2e use low (1–5 cases per stage); prefer unit pins for frame laws.
- Visual confirmation on the **real display**: the offscreen container did not
  reproduce the stepping the user saw. Do not trust offscreen alone for S1.
# The EVA kerbal, the roster, and the laws a suit runs

Reference for agents getting oriented in the EVA/crew system. Like
docs/terrain.md and docs/aero.md, this is a map of what the code does TODAY,
not a spec: dated decisions live here with their reasons, and a law that
changes must change its sentence here in the same commit. The tuning
constants quoted below are snapshots from src/eva.cpp's tuning block —
re-derive them, do not trust the text.

Companion docs: docs/save.md owns what the save carries for a walker
(`is_crew` ship file, `ladder_uid`, `view_yaw`, `crew_pool`); docs/vab.md
owns launching one as a multi-def ship. This doc owns the person, the
suit's three regimes, and the control laws.

## 1 · Where everything lives

| Piece | Where | Notes |
|---|---|---|
| The walker's control laws | `src/eva.h`, `src/eva.cpp` | `Kerbal : Vehicle`; one Part (the suit). |
| Pure control math | `src/evamath.h` | glm only, headless-testable: Rodrigues, camera basis, stand/space targets, ladder projections, axis-angle. |
| The roster (the cast) | `src/crew.h`, `src/crew.cpp` | `CrewRoster`/`KerbalProfile`, complexion-from-id, `load_crew_roster`. |
| Identity ownership | `src/part.h` | `Part::kerbal` — the SUIT owns the profile; the walker is the person's location. |
| EVA / board entry | `src/game.cpp` | `Game::kerbalEVA` (1769), `Game::kerbalBoard` (1886), the proximity pass that arms suits woken mid-tick. |
| Keys | `src/events.cpp` | `pressJump()` / `pressGrab()` down-edges. |
| The tick's two passes | `src/tick.cpp` | arm the active suit, disarm every other live off-rails kerbal (#215). |
| Roster data | `res/data/kerbals.json` | parsed by `load_crew_roster`; id 0 refused (#394). |
| Unit tests | `tests/test_eva.cpp`, `tests/test_roster.cpp` | the pure math and the complexion literal. |
| e2e | `e2e/cases/crew/` (43 at writing) | `e2e/INDEX.md` "## crew (43)". |
| Log oracle | `--eva-log` (`src/cli.cpp:1317`) | the `[crew]`/`[evalog]` rows the e2e assertions read (#578's regime rows, #1158's `hangOffLine`). |

There is no `src/crew/` directory and no `src/eva_math.*`: the roster is two
files and the math is one header.

## 2 · Identity: the roster owns the person, the suit wears it

The cast list is `CrewRoster` (crew.h): `KerbalProfile {id, name, skill[3]}`,
skills on a 1..5 scale. The laws:

- **The id is explicit and stable** — saves name these, so inserting or
  reordering roster rows must not re-point a save at another person. Id 0 is
  refused by the file (#394). Names are unique: a kerbal's display name IS its
  roster name (`CrewRoster::byName`).
- **The complexion is derived from the id alone** (crew.cpp): a Kronecker
  sequence (fractional parts of id times phi/sqrt2/sqrt3) picks a hue/sat/val,
  lerped 35% toward the base suit green — consecutive ids spread apart and the
  shade is reproducible with nothing stored. `kKerbalBaseGreen` is `KERBAL_RGB`
  in utils/art/gen_kerbal.py, the base colour gen_part_textures.py bakes the
  cucumber skin around; tests/test_roster.cpp pins it so the mirror cannot
  drift. The tint is complexion / base green.
- **The file is ours, so it is stricter than the save reader**:
  `load_crew_roster` throws on any data bug (duplicate id/name, skill outside
  1..5, non-string name) while save.h CLAMPS an out-of-range skill — a save is
  user-editable input, the roster is not.
- **The suit Part owns the profile** (`Part::kerbal`); the walker keeps no
  copy of anything. `Kerbal::displayName()` reads the profile and `Vehicle::name`
  stays empty, so a stray rename cannot leave walker and seat disagreeing.
  A seated person is a seat Part inside the capsule (save format 3), not a
  vehicle — docs/save.md §2.

## 3 · A walker is a vehicle only while walking

Minting a `Kerbal` vehicle IS going EVA (`Game::kerbalEVA` spawns the suit at
the capsule's hatch hold pose, `Kerbal::hatchPose`); deleting one IS boarding
(`Game::kerbalBoard`). The hull is ONE part, the suit: `restAlt()` asserts
`parts.size() == 1` (a reordered or multi-part walker is wrong there, #1426),
and every build path runs the `Kerbal` ctor, which sets `hullFriction = 0.0` —
**frictionless feet**. That is a load-bearing law, not a flavour choice: the
COM walk force pairs with foot friction into a tipping couple that attitude
authority cannot out-torque, so the feet must not grip. The assert sits at its
consumer (`applyEva`, ground branch): a hull assembled elsewhere would silently
re-add the tip couple (#1426).

## 4 · The three regimes, derived from the pose — never remembered

`EvaMode {EVA_GROUND, EVA_SPACE, EVA_LADDER}`. Both writers (`armInput` and
`disarm`) derive mode/grounded the same way (`updateContact`), and the loader
has its own door (`settleContact`) because a load starts paused and no tick
runs: the ctor's "standing" default would otherwise claim an orbital kerbal is
standing.

- **Contact first, analytic second**: `BodyInContact(hull)` wins; the analytic
  terrain height is the fall-through guard because meshes only exist at
  max-LOD leaves. Grounded band: `alt < restAlt() + kGroundBand` (0.25 m).
- **Platform bubbles** (#850): on an air building's deck the ground is the
  DECK (local +Z up, deck top authored at z=0), not the planet below; off the
  edge the suit keeps falling and the space laws still run. A station bubble
  has no down at all: weightless, `EVA_SPACE`.
- **The jump latch** releases on the outward velocity going non-positive, not
  on contact-clear or altitude: either wrong rule sticks the latch and leaves
  the kerbal in space mode (the code names both failures).
- **The analytic floor guard** snaps a suit `kFloorDrop` (0.4 m) under the
  support back to standing height where meshes are not loaded — but a HANGING
  kerbal must never terrain-snap (the ladder branch returns before it), and a
  station bubble has no floor to snap to.
- `sitError()` (#1688) is the signed gap between the analytic support and where
  Bullet has the suit: nothing acts on it (hull and drawn ground are one level,
  #1694/#1355), but `--eva-log` prints it as `sink=` so a future split shows
  as a number. A structure's collider competes with terrain (a graded pad is
  not the ground under it); terrain hits are told apart by having no Body
  back-pointer.

## 5 · Arming: one tick, two passes (#578, #215)

`tick.cpp` arms the ACTIVE suit once per tick — `armInput(EvaArm)` by
reference so arming allocates nothing (#581) — and disarms every other live
off-rails kerbal (`disarm(vehicles)`). The laws the disarmed suits must not
keep:

- A stale `walkDir` keeps driving; a stale `rcsDir` keeps burning hydrazine; a
  never-armed suit would brake an orbital kerbal to a stop. `disarm` clears the
  demands (`clearRcs`, not `armRcs`: the request and the render puff flag are
  armed state too) and re-derives the regime from the pose.
- **The grip survives disarm** (climbDir goes to 0): the grip is state, not a
  demand.
- **Edges cannot outlive the tick**: `jumpPressed`/`grabPressed` are spent in
  EITHER mode by `armInput` (a habit SPACE tap must not hop a spacewalker, and
  SPACE is the staging key everywhere else — a press that survived the tick
  fired an unasked hop on the next landing, #578), and `disarm` drops them so
  a press raised in the same event batch as a ship switch cannot latch on the
  now-disarmed suit (#215).
- `armRcs` arms in the RENDER frame, not ship axes: EVA thrust follows the
  view, and `rcsWorldDir()` is the identity for that reason.

## 6 · The ground law

`walkDir` is the key vector onto the tangent plane; the law is a capped
acceleration toward `walkDir * kWalkSpeed` (2.5 m/s, cap `kWalkAccel` 10 m/s²)
applied at the COM. Feet frictionless (section 3). Jump is a radial kick of
`kJumpSpeed` (2.5 m/s) spent once (`jumpRequested`). Attitude is
`evaStandTarget(radial, faceHint)` — long axis local vertical, FACE the walk
direction (or the part axis when standing still) — slewed by the braking-curve
PD `slewTo` at `kGroundTorque` (300 N·m).

A suit that stops walking stays put (#1692): the same capped law reads zero
demand as "hold what you have" against the frame-stationary ground.

## 7 · The space law

Translation is **fixed thrust, not fixed acceleration** — there is no speed
cap; propellant is the limiter. `kRcsForce` 194.1 N at `kRcsIsp` 220 s gives
`kRcsFlow` 0.090 kg/s. **Consume-then-arm**: the suit tank is drained first,
then the pocket inventory (`inventoryDrain` — pockets are not in the ship's
fuel groups, phase 4.5). No fuel, no thrust, no puff (`markRcsBurned` gates
the render pass, #435: the suit's jets bypass the recording appliers).

Attitude is camera-facing: `rotAbout(camFwd, viewYaw) * evaSpaceTarget(camBasis)`
— upright on screen, facing the viewer — plus the QE yaw accumulator.
`viewYaw` is accumulated, not re-derivable from the pose, so it is saved and
round-tripped (`viewYawOffset`/`restoreViewYaw`, #241; the save side is
docs/save.md §3). `slewTo` is the house attitude law: axis-angle of the error,
a braking-curve rate `min(sqrt(2*alpha*ang), ang/2h, kMaxRate)` that can still
stop exactly on target (a linear rate law overshoots and oscillates under the
torque cap), torque capped at the regime's authority (100 N·m in space, 300 on
ground/ladder). Aligned and slow: kill residual spin instead of leaving it.

## 8 · The ladder (#1073, #1095, #1158, #1162)

The grip is a **uid** — the durable half, saved with the kerbal — and the
per-tick resolved Part is a cache only. `resolveLadder` re-finds the part by
uid among live nearby vehicles every tick, so staging the ladder away,
undocking it, or parking its ship drops the grip with no pointer lifetime to
manage. Everything else about the hang is re-derived from the pose, never
remembered.

- **Grab**: the grab key's down-edge lets go when gripping, else takes the
  nearest ladder segment within `kLadderGrabRange` (1.5 m COM-to-segment). A
  fresh grip starts its hold target at the CURRENT projection — the servo flies
  the suit in, no teleport — and takes a fresh `climbDir` (a stale -1 from the
  last descent would fire the bottom-end release against the new grip in the
  same tick, #1095).
- **The hang is a force servo**, so imperfectly placed segments compose: one
  position PD toward the hold point (spring `kLadderP` 200, damping `kLadderD`
  28 ≈ critical, accel clamp 30 m/s²), attitude along the ladder facing the
  hull. The damping is on the velocity RELATIVE to the grabbed ship: in a
  rotating frame an orbiting hull carries ~km/s of frame-local velocity and
  damping that brakes the suit out of its orbit.
- **The hold point** sits off the ladder LINE along its `out` normal by
  hull radius + `kLadderClear` (#1158): the suit hugs the rails, and the same
  offset feeds the hatch spawn pose so a spawn is never somewhere the servo
  would drag from.
- **Climb**: W/S move the hold target along the segment at `kClimbSpeed`,
  advanced on `g.tickSim()` — the same clock as the physics, or the climb
  crawls at physics warp.
- **Ends**: two hysteresis gates guard transfers, because a junction is the
  bottom of one segment and the top of the next: the climb demand must push
  PAST the end (a disarmed hang keeps its segment), and the suit must enter
  the NEXT segment at its opposite end (`kLadderTransferEnd`: the takeover
  band, inside the 0.9 m find reach) — overlapping ladders otherwise transfer
  into each other's end bands and ping-pong every tick.
- **The bottom-end ground drop** is a ray, not contact or analytic altitude
  (a capsule rim touches the hull; a raised pad sits metres above the
  analytic terrain), only while climbing DOWN, and never onto a vehicle hull —
  ground is terrain or a building.
- **Rails**: `canRail()` is false while gripping (#1073, #1162). A grip is a
  park the suit does not own — `applyLadder` steers against the hull it hangs
  from and railsTick has no such law, so a parked hull is a frozen mid-air pose
  and a hull parked beside it takes the grip away. `resolveLadder` refuses a
  grip on an on-rails ship; the save-side parks that refuse a hull under a
  hanging suit are in docs/save.md §7 (#1162's doors).
- **SPACE on a ladder** is a let-go with an outward kick (`kJumpSpeed`): the
  space law runs the tick's substeps, the next tick re-derives the regime.

## 9 · Borders

- **The save** carries the counter state a walker needs and nothing else:
  `is_crew` ship file, `ladder_uid`, `view_yaw`, `profile_id`; the roster
  travels in the save; unassigned kerbals are the pad's `crew_pool` (format 4,
  docs/save.md §2-§3). A gone ladder between save and load clears the grip.
- **Boarding and recovery** rules live in vehicle.cpp (a walking kerbal's
  recovery is refused, e2e crew/271); this doc stops at the doors.
- **The VAB** can launch a kerbal as a multi-def ship (e2e crew/225,
  226); the editor side is docs/vab.md.
- **The camera**: armInput takes the camera-basis snapshot through EvaArm
  (computed at the tick.cpp call site); the EVA view is the free-cam handoff,
  docs/camera.md owns the camera side.

## 10 · Asserts — the invariants the code trusts

- `restAlt`: `parts.size() == 1` — one suit, else the height is the wrong
  hull's (#1426).
- `applyEva` ground branch: `hullFriction == 0.0` — the tip couple is gone.
- `settleContact`: `m_parent != nullptr` — a loaded hull always has a body.
- `nearestLadder`/`hatchPose`: ladder segment length > 0 — the parse door
  refuses coincident ends.

## 11 · Re-derive, do not quote

- **Unit**: `tests/test_eva.cpp` (pure math) and `tests/test_roster.cpp`
  (complexion literal + chroma floor), both in `make test`.
- **e2e**: `python3 e2e/run.py crew/26 crew/1073-c` — 43 cases under
  `e2e/cases/crew/`; INDEX.md "## crew (43)" says what each pins. The ladder
  family (1073-b..h, 1095-a, 1158-d, 1162-a..e) is the densest bed.
- **Log**: `--eva-log` prints the regime rows and `hangOffLine`/`sink=`; the
  `[crew]` grab/let-go rows are the arm-time oracle (armInput prints them,
  no toast — the headless test tier has no game.o).
- **Manual**: boot a ship with a capsule and ladder, `--sim-press` the EVA and
  grab keys (events.cpp's slots), watch the `[crew]` rows.
- **History**: `git log --oneline -- src/eva.cpp src/eva.h src/crew.cpp src/crew.h`
  is the dated-decisions quarry; `git log -S'ladderUid'` for the grip's entry.

## 12 · Dated decisions

Harvested from the real history; SHAs are commit abbreviations, dates are
author dates. Revocable on purpose — disagree with the reason, not with the file.

- `94da15a1` 2026-11-02 — the suit arms its own controls through named doors
  (#578): per-tick state sits under a THE CONTROL STATE block; outside uses
  get doors (`pressJump`, `viewYawOffset`/`restoreViewYaw`, `evaMode`).
- `4f08af9c` 2026-11-02 — arming takes a named probe, not a per-tick
  `std::function` (#581): the tick's SlotProbe by reference, no allocation.
- `106fc96f` 2026-11-15 — a kerbal falling off a deck keeps RCS and
  camera-facing (#850); the deck is the ground inside a platform bubble.
- `dadcce2e` 2026-11-18 — a kerbal nobody pilots stops walking: disarm every
  tick (#215), because the laws run per substep for every live hull.
- `3ac1027b` 2026-11-21 — kerbals climb (#1073): the ladder regime, hatch
  spawn, generous end transfers; the grip is a saved uid, remapped at commit.
- `e715a7b1` 2026-11-21 — ladder review fixes: the dead save pass, the blind
  G gate, warp climb (the hold target advances on the physics clock).
- `7b53f345` 2026-11-22 — a fresh grip takes a fresh climb demand (#1095):
  a stale descent demand fired the bottom-end release against the new grip.
- `7a494436` + `fce0058d` 2026-11-24 — #1162: a hull a suit hangs on stays in
  the world (rails/undock/park doors refuse), and so does the suit.
- `2338f228` 2026-11-24 — landed hulls stand on their drawn meshes; a suit
  hugs its ladder (#1158): the hold offset is hull radius + a hand's-width gap.
- `9aaaec9a` 2026-12-07 — assert the walker's one-suit shape and its
  frictionless feet (#1426): the tip couple is the law, not the default.
- `395a39f4` 2026-12-21 — a resting suit stands on the surface it is drawn on
  (#1688): sitError as a printed number, structure colliders competing.
- `cccea2c0` 2026-12-21 — a suit that stops walking stays put (#1692): the
  capped law reads zero demand against stationary ground.

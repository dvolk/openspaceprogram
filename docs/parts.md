# Parts: what a part IS, and what it is allowed to do

Reference, not a spec. Statements are labelled because they carry different weight: **what the
code does** (spot-checked against the tree on 2026-12-14, naming the symbol that enforces it —
change the law, change its sentence in the same commit), and **decisions** (dated, revocable,
kept for the reason rather than the answer).

It exists because #1554 put a per-part switch and a health counter on every part, and the rule
about which code may read them was being restated in four files at once. The order of work is the
tracker's job (`python3 utils/tea.py ls`).

## The two families of predicate

* **`is*` — structural.** `Part::isThruster()`, `isJet()`, `hasGimbals`, `isWheel()`, ... Built
  from catalog data. `PartDef::isThruster()` (shipdef.h) is the one spelling of "this def flows
  propellant AND has an exhaust velocity"; `Part::isThruster()` delegates to it, and `stageRoles`
  and both staging sites call the same thing rather than re-spelling the pair.
* **`can*` — active.** `Part::canThrust()`, `Part::canVector()` (part.h): structural AND switched
  on AND `health > 0`.

**Decision (2026-12-14, #1554): the cards, readouts, part windows and `checkPartInvariants` read
`is*`; the laws read `can*`.** A cold engine is still an engine. It still weighs its tanks, its
part card still prints the rating it would have, and the player can switch it back on without
re-building the hull. What stops is the belief that it pushes. The alternative — making `is*`
answer the switch — quietly deletes mass, telemetry and a whole repair path.

The pair is deliberately asymmetric in one place: `canVector()` does **not** call
`canThrust()`, because it asks "does this nozzle have anything to aim with", and the attitude
fixtures fake `armedThrust` on defs that have no propellant rate at all.

## The switch set and the health

* `Part::funcsOff` (`uint32_t`) and `Part::health` (`int`), part.h. **A SET bit in `funcsOff`
  means the player left that function OFF** — the polarity is the trap, so `funcSwitchedOn()` and
  `funcSwitch()` (shipdef.h) are the only places allowed to spell it.
* `kFuncThrust`, `kFuncVector` (shipdef.h). Two functions today; the set is a bitmask so a third
  costs one enum entry plus the checklist below.
* `kPartHealthFull = 100`, `clampPartHealth()`. Health 0 means broken: the part is carried and
  runs nothing. `Part::setHealth()` is the clamping writer, and `Vehicle::checkPartInvariants`
  asserts the range, so a load path that does not clamp aborts in a debug build rather than
  feeding a law a nonsense number.
* **Health has no writer yet.** #1553 is the impact code that will write it, and the game options
  that decide what an impact costs.

### Every carrier the pair rides

A part's switches survive three journeys, and each journey has its own struct. Dropping the field
at any one of them loses the player's engine config with no error — the same failure that would
have eaten `trim`:

| journey | carrier | reads | writes |
|---|---|---|---|
| ship file ⇄ design | `ShipPart` (shipdef.h) | `loadPartsFromJson`, clamped | `shipDefFromJson`… omits at default |
| VAB ⇄ flight | `BuildPart` (shipdef.h) | `BuildShip::fromShipDef` | `BuildShip::toShipDef` |
| save ⇄ running game | `SavePart` (save.h) | `savePartFromJson`, clamped | `save_ship_def`, omits at default |

Both readers **clamp rather than refuse**: a save is player data, and refusing to load a hull over
one bad field is worse than reading it conservatively. Out of range health reads as whole or dead
by the clamp; a negative switch set reads as "nothing switched off", which is what an absent key
means.

## The laws that answer the switch

vehicle.cpp: `ApplyThrust`, `ceilingSum` (and its aim cone), `producedThrust`, `canBurn`,
`stageIsDue`, `attitudeAuthorityRows`, `applyThrustForce`, `enginePropellantMask`, `getDeltaV`,
`stageSnapshot`/`stagedRows`. staging.cpp: `pushesInTable` feeds both `computeStaging` and
`stagingPropellantMask`, and `stagingSignature` mixes the switch set and the health because the
VAB caches its rows against that hash.

One structural detail: `tvcLat_` is ONE lateral aim shared by every gimballed engine, so a
per-part refusal happens inside `applyThrustForce` — the part that refuses leaves `lat` at 0 and
`gimbalStep` walks its nozzle back to neutral at its own `gimbal_rate`. Filtering in the mixer
would make one cold engine steer every other one.

## Who writes health

Nothing did until #1553. The one writer is the impact seam in tick.cpp, in `applyImpactCost` —
both report walks call it, so the damage half and the destroy half of one contact live in one
function rather than in a printer and its two callers:

* `kHardImpactSpeed = 10 m/s` (normal closing speed, not ground speed) is the seam's report
  floor — the `[flash]` line — and also what breaks a part when the career set
  **`--impact-damage`**: the part named by that contact gets `setHealth(0)`. One hit, all the
  way down. The counter is per part and can carry intermediate values, but nothing scales them
  yet: **the size of a scratch is waiting for a structural model**, and any number invented
  before that is a guess with a decimal point on it.
* The write asks `Part::isBreakable()` first. Only `canThrust`/`canVector` read health, so today
  that is thrusters and gimballed nozzles: a capsule, gear, chute, RCS block or tank hit by the
  same contact stays whole. **A `[damage]` row the sim never acts on is the game promising what
  it will not do** — the part window would read "broken, runs nothing" over a part that goes on
  commanding, steering and flying. #1555 is the list of families that still have no `can*`.
* `kDestroyImpactSpeed = 30 m/s` ends the mission when the career set **`--impact-destroy`**.
  3x the report floor on purpose: 10 m/s is a heavy touchdown players make deliberately, and a
  30 m/s slam is not a landing anyone expects to walk away from.
* Both thresholds live in `impact.h` now, not in tick.cpp, because the New Game sheet and
  `--help` quote them; a header `static_assert` keeps the destroy floor from sinking under the
  report floor, where both walks' `continue` would make it dead code.
* Both are off by default, which is what every pre-#1553 career played as: the seam reports and
  nothing bends. They are career settings — New Game sheet, `--impact-damage` /
  `--impact-destroy`, `SaveMeta.impact_damage` / `impact_destroy` — and a command-line flag
  beats the save (`cli_given`), like the exhaust and hull-lift scales.
* Destruction is collected per substep and applied after both impact walks, because
  `Game::retire()` erases from `Game::vehicles` while those walks are reading it.
* A lost hull is not a dead crew: `Game::loseVehicleToImpact` returns the seats to the roster and
  retires the vessel. Banking nothing is the claim, not a count: a seat's suit keeps whatever its
  pockets hold through `returnCrew`, and the roster keeps that suit — save.cpp's `crew_pool`
  writes its `experiments` — so without an explicit `suit->experiments.clear()` the finding rides
  home and the next flight banks it, which makes crashing on purpose a science farm. The loss
  names every finding it drops (`[science]   lost: …`) and prints what the returning crew
  actually hold (`carrying 0 finding(s)`), which is the row a bed can hold it to.
* Only the hull the player was **flying** ends a mission visibly: the Flight Summary write, the
  hub switch and the warp pull-down (`time_accel`, never upward, the rule `cancelAscent` sets)
  are gated on it. A discarded stage slamming downrange is a `[lost]` line. What a non-active
  loss should cost its crew — today they walk home from another world — is #1557, and what an
  impact should cost a kerbal at all is #1556.
* Both endings print the SoI journal through one `printFlightJournal`; the rest of the
  choreography they still copy from each other is #1558.

## Adding a function bit

1. `PartFunc` entry in shipdef.h (a power of two).
2. `Part::canX()`, and swap the laws that should answer it from `is*` to `can*`.
3. If it needs state beyond the bitmask: `ShipPart` **and** `BuildPart`, plus both copies in
   `BuildShip::fromShipDef`/`toShipDef`.
4. Ship file: read it in `loadPartsFromJson` (clamp), write it at default-omission.
5. Save: `SavePart` field, capture in save.cpp, `savePartToJson`/`savePartFromJson` in save.h.
6. Every law site above, the staging model, and `stagingSignature`.
7. The in-flight part window (gameui.cpp) and the VAB panel (gameui_vab.cpp).
8. Tests: one unit pin per law, and the save-bed shape below for the carriers.

## Habits

Three beds, one per journey, and each names the mutation that reddens it:

* `ui/1554-a` — the click. Picks the part on the PAD (mid-flight the engine's mount stops
  projecting clickable and `[uifocus]` reports `re-aim FAILED`), then off→on so the same engine
  lights, which also proves the switch is not a one-way latch.
* `flight/1554-b` — the authored switch (`e2e/vehicles/engine_cold.json`): no thrust, no drain,
  mass unmoved, and both delta-v columns (`dv_left`, `dv_staged`) read 0.0. Deleting `"funcs_off"`
  from that file reddens all of it.
* `save/1554-c` — the live capture. Switches a lit engine off in flight, quicksaves, quickloads,
  asks for burn again. Delete the capture in save.cpp: the FILE line and the drain rows both
  redden. Delete the apply on load: only the rows redden. Both were run against this tree.

`save/1554-c` also carries two harness facts worth knowing: the harness drops log rows printed
before the last `Loaded game from` line (the sim clock rewinds), and a loaded hull sits at warp 0,
so a case that wants post-load rows has to press PERIOD (`WarpUp`) itself.

For the impact half (#1553), three beds share one fall — a racer thrown at Kerbin at 260 m/s,
pitch −85 deg, from 5200 m ASL (Kerbin's relief is 5000 m, so the loader refuses an air bed any
lower): `flight/1553-a` with `--impact-damage`, `flight/1553-b` with `--impact-destroy`, and
`flight/1553-c` with neither. The three together are each other's mutation: same hull, same
trajectory, different price. `save/1553-d` walks the options from the New Game sheet into
`save.json` and back out of a load, pinned as an ORDER on the output because the new-game line
prints the same words the load line does. `flight/1553-e` runs BOTH options and the one question
the other four cannot: a seat records a finding mid-fall, and `carrying 0 finding(s)` says the
loss dropped it rather than sending it home in the kerbal's pockets.

Two rules those beds keep honest, and one thing they are blind to. `1553-a` EXPECTs the engine's
`[damage]` row and CHECKs that the capsule which took the same contact has none — that pair is
what `isBreakable()` is for, and neither bed pins a `uid=` number, because `Part::uid` comes from
a process counter and would ride the boot's roster. They are blind to the impact INSTANT (the
live and `--pin-steps` clocks differ), and `1553-b` never runs an experiment, so the science
claim belongs to `1553-e` alone.

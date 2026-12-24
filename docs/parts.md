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
* **Health's writer is the impact seam** (`applyImpactCost`, tick.cpp; #1553's destroy half
  landed). What an impact costs is a career option -- see "Who writes health" below; #1553
  stays open on the option brainstorm.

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

## Which parts could answer a switch

#1554 asked for "a list of parts and what toggles they would have". Census of the shipped
catalog (`res/data/parts.json`, 89 entries, counted 2026-12-24), family by family:

| family (count) | what it does in the sim | what a switch or zero health would cost | status |
|---|---|---|---|
| `engine` 3, `orbital_engine` 3, `nuclear_engine` 1 | thrust, and `gimbal_max` on all of them | a cold nozzle: no thrust, no aim | **shipped** |
| `jet` 2 (`jet`, `jet_r0.25h1` — on their own `meshes/jet.obj` nacelles since #1621: a duct with a mouth at +Z and a centrebody, not the engine bell they wore, and none of the engine's shroud) | air-breathing thrust | no thrust, no intake | shipped (same bit) |
| `propeller` 1 (`prop_r1`: 6000 N static, 150 kW at the shaft, 3.14 m² disc, on its own `meshes/propeller.obj` — a 2-blade disc, not the nacelle it borrowed) | a disc's push, bought in shaft watts; not a thruster — it throws no mass, so `staging.cpp pushesInTable` leaves it out the way it leaves a jet out | no push, and no watts billed | shipped (same bit) |
| `reaction_wheel` 3 **and `capsule` 5** | `Part::isWheel()` is `def->torque > 0.0`, so a capsule IS a reaction wheel | a dead wheel stops contributing torque — and takes the capsule's wheel with it | #1555 |
| `wing` 5, `aileron` 2, `elevator` 2, `rudder` 2, `liftbody` 2 | `max_deflection`, `cl_control`, the aero levers | a jammed surface: control authority gone, lift still there | #1555 |
| `gear` 2 (`gear`, `gear_nose` at `wheel_steer` 20 deg), `leg` 1 | the suspension spring/damp, steering, the ground law | a crushed leg: no support on that corner, no steer, no brake | #1555 |
| `rcs` 1 (`rcs_box`, `rcs_thrust` 60 N through `rcs_nozzle_dirs`) | attitude thrust | a dead block: its torque, and only its torque, is gone | #1555 |
| `chute` 2 (`chute_area` 25 m² stacked cap, 10 m² radial pack) | deployment | a torn chute: it never opens | #1555 |
| `rtg` 3, `solar_panel` 1, `battery` 3 | `power_gen`, `solar_area`, stored Wh | a dead generator; a store that will not charge | #1555 |
| `fuel_tank` 11, `jet_tank` 4, `mono_tank` 3 | carry propellant, `fuel_barrier`/`fuel_link` | damage means a LEAK, which is not a switch — a different law | #1555 |
| `capsule` 5 | seats crew, `experiment_storage` | a command law would be "no attitude law while broken"; none exists | #1555 |
| `kerbal` 1 | an EVA suit; its jets are fixed-N in eva.cpp, not a part field | a suit hit is a kerbal question, not a part one | #1556 |
| `adapter` 6, `nose_cap` 3, `nose_cone` 2, `decoupler` 4, `docking_port` 3, `ladder` 3, `cargo` 1, `fuel_link` 1, `barometer` 1, `thermometer` 1, `materials_pod` 1 | structure, berms, access, storage, readings | nothing to switch; breaking one is a shape and mass change, which the compound already pays for | never |

The last row is the one to keep in mind while adding families: most of the catalog has no law to
refuse, so `isBreakable()` answers false for it and the seam writes nothing. #1555 adds the law
first, then the bit — not the other way round.

## What the parts list says a part does

The VAB palette used to print `pd.label()` and nothing else (#1551): 85 rows of names, where
"Engine (2m)" and "Orbital Engine (2m)" differ by a word and a capsule's reaction wheels appear
in no name at all. Each row now carries `PartDef::behaviors`, filled once at catalog load by
`partBehaviors()` (shipdef.cpp) — one tag per field a law reads, so the list cannot claim
something the sim does not. Nothing is authored: a `blurb` written into parts.json would be a
second story about the same fields, and the fields move.

| tag | granted by | what a player learns |
|---|---|---|
| `crew N` | `crew_capacity` | the seats, and that it is a command part |
| `thrust` | `isThruster()` — propellant plus `exhaust_velocity` | it pushes |
| `air-breathing` | `jet` | it starves above the atmosphere |
| `RCS` | `rcs_thrust` | translation thrust; no gimbal involved |
| `attitude` | `torque` — a capsule is a reaction wheel | it turns the hull |
| `lift` | `lift_area` or `body_lift` | the wings, and the lifting bodies |
| `steers pitch/yaw/roll` | `isControlSurface()` plus `control_axis` | which control surface it is |
| `gear`, `steers` | `wheel_radius`, `wheel_steer` | the pair #1550 turned on: only one gear steers |
| `leg`, `chute` | `leg_foot`, `chute_area` | landing and recovery |
| `gimbals` | `gimbal_max` | which engines vector — the nuclear engine does not |
| `genset`, `solar`, `battery` | `power_gen`, `solar_area`, stored Wh | the EC story of the hull |
| `fuel` | capacity of any propellant | a suit carries some, which is why a kerbal def reads it |
| `science` / `carries science` / `holds science` | `experiment_storage` | runs a reading / a suit pocket / banks findings |
| `storage` | `inventory_capacity` | inventory |
| `decouples`, `docks` | `decoupler`, `docking_port` | separation events |
| `ladder` | `has_ladder` | a way down on foot |
| `fuel wall` | `isFuelBarrier()`, when the part is neither a decoupler nor a port | propellant does not flow across it, which is the fuel-group rule |
| `structure` | nothing above | mass, drag and shape. The honest zero |

The order is a UI fact, not alphabetical: the row cuts the run at the window edge, so whatever
comes first is what a player actually reads. Identity first, then how it moves the hull, then
what it carries, then structure. `fitTagRun()` (gameui_vab.cpp) cuts at a tag boundary and adds
" ...", because imgui would otherwise clip mid-word. The palette is 300 px wide to give that
column room and no wider: the beds that click the 3D view at x=960 on a 1280x720 screen stop
reaching what they aim at once the panel's left edge passes that point. The armed part's whole
run prints under the list, wrapped, and the `below` row count includes those rows — the same
bottom-edge trap that #1560 is about. That seed is authored at reference DPI and scaled by hand,
because the Palette is a raw `ImGui::Begin` and `ui::Manager`'s `seed_scale` never reaches it: at
`ui_scale` 1.5 the unscaled frame held 23 of the 85 tag rows and drew the block under the list 95
px past its own bottom edge. `fitTagRun()` keeps the first tag whatever the width, since a blank
column reads "this part does nothing".

Pinned three times: `tests/test_shipload.cpp` pins the string def by def, which is where a field
change surfaces; `e2e/cases/vab/1551-a-the-parts-list-says-what-a-part-does.txt` pins that the
palette prints it, with the fixed main gear and the steerable nose gear reading differently; and
`vab/1551-b` pins the row count and the fit at a scaled DPI. Neither says a part can break —
that is `isBreakable()`, in the section below.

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
* Both thresholds live in `impact.h` now, not in tick.cpp, because `--help` quotes
  them; a header `static_assert` keeps the destroy floor from sinking under the
  report floor, where both walks' `continue` would make it dead code.
* Both are off by default, which is what every pre-#1553 career played as: the seam reports and
  nothing bends. They are career settings — New Game sheet, `--impact-damage` /
  `--impact-destroy`, `SaveMeta.impact_damage` / `impact_destroy` — and a command-line flag
  beats the save (`cli_given`), like the exhaust and hull-lift scales.
* Destruction is collected per substep and applied after both impact walks, because
  `Game::retire()` erases from `World::vehicles` while those walks are reading it.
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
* Both endings print the SoI journal through one `printFlightJournal`, and the rest of the
  shared choreography lives in one `Game::endFlight` (#1558, fixed in `29a508d4`).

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

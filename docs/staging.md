# Staging: the press, the drain, and the book, and how they actually work

Reference for agents getting oriented in the staging system. Like
docs/terrain.md and docs/aero.md, this is a map of what the code does TODAY,
not a spec: dated decisions live here with their reasons, and a law that
changes must change its sentence here in the same commit. Numbers quoted below
(line counts, case counts, timings) are snapshots — re-derive them (the habits
section says how) rather than trusting the text. Spot-checked against the tree
on 2026-12-23.

The system is two halves with one hard seam. `src/staging.h`/`.cpp` is the BOOK
half — what a build's staging costs, what its labels DO, how to number them,
how to take an edit back. `src/vehicle.cpp` + `src/game.cpp` are the FLIGHT
half — the press counter, the separation, the live drain. The halves share
exactly two laws and that is the design: the drain-layer walk
(`src/fuelgraph.h`, #965) and the press question (`Vehicle::stageIsDue`, #928,
which copies `computeStaging`'s criterion "so the autopilot presses by the same
rule the VAB table promises"). Change one half's law and the other's sentence
here must change with it.

Borders (know where they are before editing either side):

- docs/vab.md §5 owns the staging BOOK UI — the ladder window (`W_Staging`),
  the stage box, the editor's CLAMP behaviour, the Auto-stage buttons — and
  §10 owns the BOOK's other two figures, the EC balance (#644, `buildPower`)
  and aero stability (#499, `buildStability`), which are shipdef.cpp functions
  priced in the same window and are NOT staging.cpp's.
- docs/save.md §3 owns the `active_stage`/`total_stages` persistence and §4 owns
  the save's stage-range refusal (#496, `29f5b6bc`).
- docs/architecture.md names `staging.h` twice: §1 as "the exception that
  matters" among the good headers ("Its header is law-shaped; the pair is not,
  and copying the pair is not the point"), and prize P4 as "the closest thing
  we have to this shape — a law header over small structs", with the caveat
  "copy the header's shape, not the pair".
- docs/parts.md owns the #1554 switch pair that `pushesInTable` (staging.cpp)
  and `Part::canThrust` (part.h) both read.

## 1 · Where everything lives

| Piece | Where | Notes |
|---|---|---|
| BOOK math, labels, auto-stage, undo | `src/staging.h` / `src/staging.cpp` | 194 / 1,710 lines at writing. `computeStaging`, `stagingSignature`, `stagingLabels`, `stagingPressNote`, `validateStaging`, `autoStage`, the undo stack. No `Game&`, no GL — unit-testable, which is why architecture.md P4 points at it. |
| The one drain-layer walk | `src/fuelgraph.h` / `.cpp` | `drainLayersFor` (hop-bucketed CSR, furthest first) + `buildBuckets`; shared by the live drain and the preview (#965, `cd47743d`). |
| The one fuel-group partition | `src/shipdef.h` / `.cpp` | `partitionFuelGroups` (#292), `StageRole`/`stageRoles` (#970), `kMaxStage`, `kResources`/`resourceHasMass` (#334). |
| Flight counters + drop walk | `src/vehicle.cpp` | `finalize`, `advanceStage`, `stagesLeft`, `deployChutes`, `droppedPartsAtStage`, `stagedDecouplers`, `extractSubtreeAsShip`, `stageIsDue`, `canBurn`. |
| Live drain | `src/vehicle.cpp` | `buildFuelGroups`, `fuelDrainLayers`, `consumeResourceMass`, `availableResourceMass`, `layerFuelTotals`; the engine loop inside `ApplyThrust`. |
| The press | `src/game.cpp` | `Game::stageVehicle` (game.cpp:2581) + the `StageOutcome` enum (game.h); `Game::cullFarDebris` for the dropped stage's fate. |
| Keys | `src/events.cpp` | Space → `Game::stage()`, gated: not free cam, not EVA, `time_accel > 0`. Ctrl+Z is the editor's undo (`Slot::UndoStaging`, events.cpp:503). |
| Autopilot | `src/guidance.cpp` + `src/tick.cpp` | The law sees `stages_left`/`stage_due` (guidance.cpp:478-479); tick.cpp:617 executes the press and prints it. |
| Staged-plan reader | `src/vehicle.cpp` | `stagedRows()` / `stagedDeltaV()` (#948, `b17d60cf`): Vessel Info and `--dv-log`'s `dv_staged`. |
| Dumps and reports | `src/gameui.cpp` `dumpStageTree` (`--stage-dump`, #1009), `src/main.cpp` `printFleetReport` (`--fleet-report`) | Both run `validateStaging`; the report also runs `autoStage` on a copy. |
| Windows | `src/gameui_vab.cpp` | Border: docs/vab.md §5. `computeStaging` at gameui_vab.cpp:324, cached on `stagingSignature` (:963), `autoStage` at :983. |
| Save | `src/save.h` / `.cpp` | Border: docs/save.md §3. |
| Unit tests | `tests/test_staging.cpp`, `tests/test_staging_dv.cpp`, `tests/test_fuel.cpp` | `make test`. |
| e2e | `e2e/cases/flight/` + `e2e/cases/ui/` | The selector list is §13. |

## 2 · The counter: `activeStage_`, `minStage_`, `totalStages_`

vehicle.h:1637 states the law in the code's own words: "`activeStage_` is a
monotonic COUNTER (the stage about to fire): it starts at the HIGHEST stage and
steps down one per press. An engine lights once the counter reaches its stage
(stage >= activeStage_) and stays lit; a decoupler triggers at its stage."

- `Vehicle::finalize()` (vehicle.cpp:3063) derives all three from the parts:
  `totalStages_` = the HIGHEST label any part carries, `minStage_` = the
  lowest, `activeStage_ = totalStages_`. The scan covers every part — seeding
  the high end at 1 skipped the ROOT part's own label, so a ship whose root
  carries the top label never had it counted (#519). "No clamp to 1 is needed:
  every writer either BOUNDS the number or leaves the default 1."
- `advanceStage()` (vehicle.cpp:3792) decrements, clamped at `minStage_`.
  `stagesLeft()` is `activeStage_ - minStage_` — "what an autopilot has left to
  ask for (#928)". `numStages()` returns `totalStages_`.
- **Why the counter starts HIGH**: stage numbers "count down from launch, so
  they are small" (shipdef.cpp:1460). The consequence of starting at the
  highest label is the whole reason the ceiling exists: an outlier label becomes
  the top of the sequence and fires on the FIRST press while the real stages sit
  far below — save.md §4 quotes #496's version: "its gates fire on the FIRST
  press while real stages sit ~10^6 presses away". Border-cite docs/save.md §4;
  shipdef.h:30 (`kMaxStage`) carries the same sentence for the authoring side.
- **Press arithmetic and its trap** (staging.h, `stagingPressNote`): "an
  advancing press acts at the value the counter already holds and only THEN
  steps, so the presses that stand anywhere are hi..lo+1 and the label at lo
  waits for a press past them." The player CAN press at the floor — events.cpp
  does not gate on `stagesLeft`, and `deployChutes`/`droppedPartsAtStage` act at
  whatever value stands — but the ascent law cannot: guidance.cpp:222 requires
  `stages_left > 0` before it will ever ask. That asymmetry is why a decoupler
  on the lowest label is a warning (§7) while a chute there is normal authoring.
- `numStages()` is the highest LABEL, not the count of labels: a ship numbered
  1 and 9000 reads "of 9000" and spends thousands of dead presses getting there
  (#1015, #1018 — both open; #1018's body is explicit that no altitude gate
  exists and that framing "was invented during a discussion and does not exist
  in the code").

## 3 · What a press does, in order

`Game::stageVehicle` (game.cpp:2581), the one path for the player's key and the
autopilot alike. Outcomes are the `StageOutcome` enum (game.h): `Staged`,
`NothingSeparated`, `RootRefused`, `CrewRefused`, `NoHull` — "a refused press
and a press that separated nothing are different facts for the law that asked
(#928, #545)".

1. **Gates.** No hull or an EVA kerbal → `NoHull`. A railed ship is woken
   first ("Staging needs the parts in the physics world"); if `time_accel >=
   kRailsWarp` it drops to 1x with a toast — #937's symptom was the clock
   never coming back, and flight/937 pins that the press does not put the clock
   at 1x. Crew: if any dropped part carries a crewed capsule with seats filled,
   the press is refused outright — "crew are locked to the vessel", EVA them
   first (`CrewRefused`).
2. **Chutes before cuts.** `deployChutes(st)` runs while every part is still on
   this ship, "so a chute riding a subtree about to drop deploys with it.
   One-shot." It matches `stage == st` exactly.
3. **The decouplers, in order.** `stagedDecouplers(st)`: the stage's OWN
   decouplers (seeds of the drop walk), shallowest-first, depth ties broken on
   build order — "the order they come out of here is the order the split ships
   get named and listed, so it has to be reproducible (#540)". Decouplers of
   OTHER labels that merely rode along in a dropped subtree stay aboard the
   split ship and separate on their own label.
4. **Each cut.** `extractSubtreeAsShip` (vehicle.cpp:7841) takes the
   decoupler's child side off as its own `Vehicle` (name deduped against the
   live fleet), plays `res/audio/qubodup-crash.wav` at 0.4 and enters it in the
   world. **#1740 (open) is the known art gap: the crash sound is the ONLY cue
   — no visual event, no separation impulse. Border-cited here; not re-filed.**
   A decoupler whose side is the whole ship is refused and NAMED ("it is this
   ship's root part" — flight/541 pins the sentence; the #541 shape the
   checker/auto-stager also refuse, §7).
5. **The counter steps on EVERY press**, "even a decoupler-less stage: a stage
   number with no decoupler must not wedge the lower ones out of reach" —
   #545 (open) is the case where a fired decoupler is still listed and the
   "nothing left to separate" row keeps repeating. `NothingSeparated` is
   "not a hang and not a failure".

What crosses the seam (`extractSubtreeAsShip`): the dropped side keeps the
RIGID velocity of its COM (`vOut = hullVel + ω × (comDropped - comPos)` — exact
for a frictionless cut, no kick), rebased into its root's frame, gimbal zeroed
("the old ship's deflection is not this stage's"). The pilot's ORDERS travel:
enable switches (#425/#649), `rcs_attitude_enabled` (#595), `tvc_enabled`
(#768), gear stow (#1305), `sas_turn_rate` (#678), both RCS fractions
(#1067/#1124), the difficulty scalars (#1378 — tick.cpp re-syncs them once per
tick BEFORE the substep loop, and a press creates a hull INSIDE that loop, so
without these lines the survivor runs constructor defaults until the next tick),
`hullFriction`. What does NOT travel: `brakesOn`, throttle, the latched slew —
"a hull that docks -- or stages -- comes back out resting, lever idle, SAS
unlatched. Not decided here, and not this ticket's question" (the journal side
is #49). The SURVIVOR keeps everything it had; attitude and SAS state are not
touched by a press on either side.

**RCS ignores the counter.** `enumerateRcsNozzles` (vehicle.cpp:6606) walks
every `isRcs()` part with no stage test, and the hydrazine draw goes through the
same connection-based `consumeResourceMass` as everything else (#638's shape on
the ring). Across a stage boundary the RCS SETTINGS travel (§3 above); the RCS
capability never needed the counter.

**The dropped stage's fate** (#938, open — "Where does a dropped stage go?"):
it is a `Vehicle` in `World::vehicles` with its own physics. It parks when
`canRail()` admits it (grounded or vacuum); an airborne, uncrewed, seam-less,
unflyable hull beyond `--cull-radius` (default 25 km, cli.h:276) is retired by
`Game::cullFarDebris` (game.cpp:2280) — "airborne, unflyable, worthless, and out
of sight", distance from the same tick's proximity walk (#943). flight/939-b and
flight/939-far pin both halves. impact.h's floors (#1553: 10 m/s report,
30 m/s destroy, permission-gated by `--impact-damage`/the save) are the GENERIC
contact bill tick.cpp applies to any hull — staging has no staging-specific
impact path; a dropped stage is a hull like any other. #1313 (`ceffae3a`): a
hull that stages away its only landing gear lets its stow latch back down.

## 4 · The fuel drain law: connection, not stage

tests/test_fuel.cpp's header states the law the whole system hangs on:

> The fuel model is CONNECTION-based, not stage-based: an engine draws the
> propellant of its FUEL GROUP — the connected component of the part tree it
> sits in, with fuel barriers (`PartDef::fuel_barrier`, e.g. decouplers) as
> walls that split the groups. Stage numbers gate only WHEN an engine ignites;
> they no longer decide WHICH tanks feed it.

- **The one partition**: `partitionFuelGroups` (shipdef.h:806, shipdef.cpp:2271;
  #292, `c3e3cd20` "One flood partitions fuel") — flight (`Vehicle::
  buildFuelGroups`), preview (`Sim::buildFuelGroups`) and the editor's loop
  check all ask it, "so a loop found in the editor is the loop build_ship
  throws on" (docs/vab.md §3). Walls are `PartDef::isFuelBarrier`; the parser
  FORCES `fuel_barrier` on every decoupler (shipdef.cpp:799) and docking port
  (:803), so the preview spelling out `decoupler` too is "a second rule free to
  drift (#292)". A dead part is a wall too in the preview, "belt-and-braces for
  a parser-produced def".
- **Crossfeed / asparagus**: fuel links (`BuildShip::FuelLink` /
  `Vehicle::FuelLink`, resolved by part id) turn groups into a graph; the drain
  layers are hop-bucketed, FURTHEST first (`fuelgraph.cpp::drainLayersFor`,
  #965), so an outer booster tank shared with the core engine empties before
  the core's own — flight/37 and flight/38 pin the drain order and the
  five-stage asparagus ascent. The walk is shared, cached per group per
  renumbering on the flight side (`fuelDrainLayers`) and generation-stamped on
  the preview side (`Sim::layersFor`).
- **The live drain** (`ApplyThrust`, vehicle.cpp:8570, and its engine loop): per
  engine — `canThrust()` (#1554: `isThruster() && funcOn(kFuncThrust)`,
  part.h:247) gates push AND drain together; `stage >= activeStage_` gates
  ignition ("not ignited yet"). Rockets size the whole burn by
  `s = min over propellants of (available/desired)` so the propellants drain in
  lockstep and the scarcest caps the burn (#371), then draw each propellant via
  `consumeResourceMass`: drain-or-nothing, ONE totals pass (#384), layer by
  layer furthest-first, pro-rata within a layer, each layer sized from what is
  still OWED so a clamp remainder belongs to the next layer rather than being
  dropped (#531), with an ULP clamp on the last tick of a burn (#638). Jets are
  one `jetEngine` call answering push and drain together (#1206). Every draw is
  followed by `assert(drew.ok)` — sizing must cover the draw, "no build sets
  NDEBUG".
- **The preview's rate law** (`Sim::computeRates`): each lit engine fills its
  `mdot` from the furthest non-empty bucket, pro-rata by remaining fuel — same
  layers, same accumulation order, so the rows and the flight cannot disagree
  about what a tank is reachable from (#965).
- **Limitation #41 (open)**: `stagingPropellantMask` is a ship-wide UNION over
  one pool per part — "a ship MIXING chemical (H2+LOX) and nuclear-thermal (H2
  only) engines credits every tank's LOX as burnable even where only the H2
  engine can draw it" (staging.cpp). Exact for a homogeneous engine set; the
  flight model is exact per engine (`propellant_rate`). Jets are excluded from
  the mask (they need air, so no vacuum delta-v), and EC is Wh not kg
  (`resourceHasMass`, #334) — `partPropellantMass` never counts it.

## 5 · The BOOK: `computeStaging`

`computeStaging(ship, g, exhaust_scale, seed)` simulates the staged burn and
answers "what does this numbering COST". Rows appear at a label that separates
something PLUS the lowest label, whether or not it separates; flight order
(highest label first). Per `StageRow`: `deltaV` (vacuum Tsiolkovsky),
`minTWR` (pinned to the ignition sample, heaviest), `maxTWR` (the drop,
lightest), `massStart`/`massEnd`, `engines` (the lit set the row opens with,
#529), `drops`.

- `exhaust_scale` scales thrust only, never burn — `ve_eff = F/mdot` scales,
  "so delta-v and TWR track the difficulty knob like flight". `g` is the
  LAUNCH BODY's gravity (docs/vab.md §5: "the min-TWR 'cannot lift off' verdict
  belongs to the launch body"); 0 skips TWR.
- The walk visits the labels the ship CARRIES, not every integer between
  highest and lowest (#517, `d3e14090`): "A ship numbered 1 and 9000 must cost
  what a ship numbered 1 and 2 costs." Per label: light that label's engines,
  `droppedAt` (the decouplers carrying the label plus everything on their child
  side — `Vehicle::droppedPartsAtStage`'s preview sibling; alive-only listing,
  ascending part order "because drainableIn sums fuel in iteration order and
  the rows must stay bit-identical", #533/#537), then burn until the to-be-dropped
  parts hold nothing the lit engines can draw — asparagus — with a `drainAll`
  fallback when the drop set holds nothing drainable, "so an inert drop ... does
  not swallow the survivor's burn" (#529, `a8ba164c`: a decoupler on the LOWEST
  label no longer ends the accounting; the final row folds "separate, then burn
  what is still aboard" into the same row).
- `runBurn` steps to the FIRST tank that empties over every part the plan bills,
  residues included (#526, `de7b8544` — skipping near-empty tanks lets the
  Tsiolkovsky mass run ahead of the fuel that has left the tanks); the boundary
  tanks come out EXACTLY empty; the dv is billed against `drained`, "the drain,
  not the plan" (#531, `93da9402` — "`mdot * dt` is a PLAN and differs from what
  the tanks gave up on most steps ... the Tsiolkovsky cursor is the ledger #531
  found drifting in flight").
- **Seeding a ship that EXISTS** (#948, `b17d60cf`): `StagingSeed{fuelKg,
  dryKg}` is index-aligned with parts; "The split is the caller's: dryKg +
  fuelKg must equal the mass the ship really carries for that part, so weigh it
  with `stagingPropellantMask`." The flight reader is `Vehicle::stagedRows()`
  (vehicle.cpp:3393): a freshness pass over part pointers, parent edges, stage
  labels, switch sets and link endpoints; a per-part split by the same mask
  (non-burnable mass rides `dry` on purpose — "the sim never touches it, so it
  leaves only when the part does"); recompute only when the fuel/mass totals
  move past 0.2% ("a burning pilot sees a staircase, not a needle"); and an
  assert that the first row's `massStart` IS the ship's mass. `stagedDeltaV()`
  sums the rows — Vessel Info and `--dv-log`'s `dv_staged` column; flight/948
  pins that the figure never rises across a stage press.
- **Caching**: `stagingSignature` is an FNV-1a over everything `computeStaging`
  reads — part count, the def POINTER, parent+1, stage, `funcs_off`, `health`,
  the part ids, the link ENDPOINTS, `g`, `exhaust_scale` (#293, `fab18710`;
  #527 made it one signature per frame). The def-pointer identity is sound only
  while the catalog is loaded once and never written after: "a parts hot-reload
  would break that -- a freed catalog's addresses get reused by the next one and
  the cache goes silently stale."
- **Who reads the BOOK**: the VAB's Staging and DeltaV windows (border:
  docs/vab.md §5), `--fleet-report` (main.cpp:467 — "The verdicts are the BOOK,
  not the flight (no drag or gravity loss), so a hull can read solvent here and
  still sit on the pad -- that gap is the useful part"), and the flying hull
  itself through `stagedRows()` (#948).

## 6 · `stageIsDue`: the live press question (#928)

`Vehicle::stageIsDue()` (vehicle.cpp:8454) "copies staging.cpp's computeStaging
criterion (burn until the drop set holds nothing drinkable, else drainAll) so
the autopilot presses by the same rule the VAB table promises."

- NOT per-engine `availableResourceMass`: "engines sharing one pool each see
  the whole pool and over-count (#928 rule 4); here the pool is billed ONCE
  against the parts holding it."
- The target (`drainAll` vs the drop set) is chosen ONCE PER STAGE via
  `stageStamp_` (vehicle.h): "a per-tick re-decision flips to the fallback the
  moment booster tanks empty (the asparagus bug -- the press waits for the whole
  stack)". Re-stamped when the counter moves or THIS STAGE'S DROP SET changes
  size — "never on the whole-hull part count, which would re-derive the target
  from a drop set that has already run dry."
- Gram floor `kStageEmptyKg = 1e-3`: "a planned sim can land exactly on zero,
  while a live drain leaves float residue ... A gram of propellant on a hull
  measured in tonnes is neither a burn nor a reason to hold a stage."
- `canThrust` gates the reachability (#1554): "a switched-off engine never
  drains, so the tanks it would drink from must not hold this stage's press
  waiting for a burn that is not coming."
- Known gap, the code's own words: "two engines in different fuel groups
  billing a common pool can land the press a little late; no shipped hull builds
  it."
- The law's side: guidance.cpp:222 asks when `stages_left > 0` and (`stage_due`
  or `!has_propellant`), one ask per value of `stages_left`; #941's refusal
  feedback — a `CrewRefused` releases the latch (fixable mid-flight), a
  `RootRefused` is remembered (not fixable up here). tick.cpp:617 executes the
  press and prints `[stage] ... autopilot press: <outcome> (<stage drained>
  [<+ dry>])`, "because a refusal the player cannot see is a mission that
  quietly stops staging (#928)". flight/928 pins the whole loop.

## 7 · Labels, validation, auto-stage

- **A label means exactly three things** (`stageRoles`, shipdef.h:819, #970 —
  "derived from the def, deliberately NOT an authored `stageable` flag"):
  Engine / Decoupler / Chute bits, "because these are the only places the sim
  reads it: a thruster lights when the counter REACHES its label and stays lit;
  a decoupler separates and a chute deploys only when the counter EQUALS the
  label." A part with no role fires nothing at a press and the ladder leaves it
  out (#1022) — "though 'fires nothing' is not 'does nothing': the label still
  moves where the counter starts (#1023, open)."
- `stagingLabels` groups the build ascending; parts inside a label keep build
  order (parent before child); reading the groups back-to-front gives the press
  order. `stagingPressNote(lo, hi, stage)` prints where the counter stands:
  "press N of M" / "the floor" / "only label: press 1".
- **`validateStaging`** (#1010, `a2571a89`) is WARN-ONLY: "a refuse would
  mostly punish content". Three warnings, plus one shape said in words:
  1. Dead presses — a gap ("no part carries ...") or a label carried only by
     parts that answer to nothing ("nothing answers at ..."), counted apart,
     runs compressed, four lines each before "...". #517's "a gap costs
     nothing" is only about the PREVIEW's cost; both cost the player a press.
  2. A DECOUPLER on the lowest label of a multi-label ship: "the counter never
     stands there, so it needs a press past the ladder" — which the player can
     make and the ascent law cannot (§2). A CHUTE on the floor is deliberately
     NOT a warning (#1010 follow-up, `3ae2dc89`): `deployChutes` fires at
     whatever label stands, and cutting chutes past the ladder is normal play —
     "an orange verdict on correct work trains the player to ignore the
     window."
  3. A decoupler whose side is the WHOLE ship (#541): "the press is refused and
     the label is spent".
  4. A part on a looping parent chain: "nothing can separate them" — no writer
     produces one today, so it is said in words rather than asserted.
- **`autoStage`** (#1012, `5326d58a`) numbers the labels from the tree; one call
  plans AND applies (`StagingPlan{applied, changes, notes, refusal}`). The order
  rules, with the commits that landed them:
  - Cut order = (the author's label, the part's DEPTH from the root), biggest
    first = earliest press; depth orders WITHIN one press only.
  - Containment: "No cut may ride a press INSIDE the press of a cut that
    contains it" (#1020, `b7b1972a` — an authored cut order cannot outrank
    containment; the `cutAuth` pass clamps).
  - Fuel-chain ranking (#1031, `2eb7660d`): with the switch on AND the ladder
    un-numbered, a cut ranks by the FURTHEST fuel leg its released stage still
    has to supply — "a PROXY for the drain order, not the drain order". A typed
    number outranks the chain (`20c4bece`), and the checkbox says so when it
    ranked nothing.
  - Ignition: "the tree says when a part FALLS, never when an engine STARTS"
    (#1020, `28a813b5`). An engine the build lights FROM THE PAD stays pinned
    at the plan's hi; an un-numbered engine lights when the stack cuts it loose
    (#1033, `f11fdd6f`) — a label L lights when the counter steps ONTO L, at
    the press that fires L+1, hence the `-1`. Neither move may take the last
    part off the floor or re-sequence a pair the player DID number.
  - "Stage from scratch" (#1035, `21ec5b28`) ignores the numbers the build
    carries: the authored cut order, the pad-lit pin and the engine-order
    refusal all stand down together, because they all hang off `authored[]`.
  - Fixed point: the second Auto-stage reads this rule's own inference as
    derived, not intent (#1034, `4d5b8987`) — without that exception the second
    pass hands its own pair-split to the engine-order guard as a reversal.
- **Refusals** (in `notes`, to the LOG and `--fleet-report`, never the toast —
  #1027, `717da8c0`: a note "runs past 160 characters -- twice the screen in
  the toast font"): no parts; a looping parent chain; no decoupler
  (`Refusal::NoDecoupler` — "one label is the answer", a one-stage rocket is
  "not broken"); a whole-ship decoupler; every root a decoupler (the lowest
  label would carry a cut, #1010 rule 2); more cut levels than `kMaxStage`
  ("past which a save would not load"); an engine-order reversal, which names
  the lever to pull ("number the labels by hand, or turn Fuel link staging
  off").

## 8 · Stage numbers: the clamp/refuse split

- `kMaxStage = 10000` (shipdef.h:30): "An authoring bound, not a physics or
  cost limit: a number outside the ship's own sequence rewrites how flight runs
  -- the stage counter starts at the highest stage any part carries, so an
  outlier becomes the top of the sequence and `producedThrust()` cuts every
  engine below the counter until it grinds down to them."
- **The editor CLAMPS** to 1..`kMaxStage` (the stage box and the ladder steps —
  docs/vab.md §5: "#517 removed the cost reason for this ceiling, not the
  reason") so it cannot author what both loaders refuse.
- **The loaders REFUSE**: shipdef.cpp:1471 throws `"<stage" must be <= 10000
  (a stage number outside the ship's sequence becomes its top stage)"` and
  `">= 1 (stages count down from launch)"`; the save refuses the same range
  (#496, `29f5b6bc` — docs/save.md §4, quoted in §2 above). `autoStage` refuses
  more cut levels than `kMaxStage` for the same reason.
- **The open seam is one level up**: #518 (open) — the save's `active_stage`/
  `total_stages` are read straight out of the JSON and copied onto the vehicle
  with no check (save.h:956-957 permissive parser; save.cpp:1030-1031 overwrite
  AFTER `finalize()`): "The door #496 closed for parts is still open one level
  up." A hand-edited save can park the counter above every label (no engine
  lit) or below `minStage_` (`advanceStage` clamps, so presses do nothing while
  `stagesLeft` reads 0).
- #1015 (open) records that the stage box WILL take 10000 — legal under the
  ceiling — and #1018 (open) that the consequence is hundreds of dead presses
  with no altitude gate anywhere.

## 9 · Undo: the `stagingUndo` stack (#1013)

`a41a1659`, with the kind-not-length rule from `e5c18a28`. Scoped to LABELS:
"place, delete, detach and clear destroy parts and have no undo of their own"
(staging.h). The shapes: `StagingChange{part, id, from, to}`,
`StagingEdit{changes, typed}`, `StagingUndo = std::vector<StagingEdit>` oldest
first.

- **Recorded by ID** because the parts vector renumbers under the player:
  "placing, deleting and detaching renumber everything below" (staging.h).
  `undoStagingEdit` tries the recorded index first (exact when it still names
  the same id), else scans for the LAST match — "so this and computeStaging
  cannot point at different parts of the same build."
- **Kind RECORDED, not inferred** (`e5c18a28`): the number box fires once per
  arrow-repeat frame, so a run of typed edits on one part chains onto the typed
  entry below it — "a run of them on one part is ONE decision" — and a merge
  that lands back on the original label DELETES the entry rather than leaving
  "an Undo button that lies". A bulk edit never merges with its neighbour,
  however few parts it moved.
- **Reconciled, not overwritten**: a part deleted since the edit → "'%s' is no
  longer in the build -- its label went with it"; a label something else moved
  since → "now carries label %d ... left as it is", because "forcing `from` over
  it would undo the player's later work rather than this edit." The entry is
  popped either way: "an edit that cannot be applied twice is stale."
- **No redo on purpose**: "No Ctrl+Y: autoStage is deterministic, so re-running
  it IS the redo" (events.cpp:501, beside the `UndoStaging` handler).
- **The stack dies with the build**: load or clear replaces the build and wipes
  it — "an undo of a build that is no longer here is how a load starts putting
  old numbers on new parts" (docs/vab.md §5).
- `partStepStage`/`rungStepStage` (the ladder's buttons, #1022): ±1, clamped to
  the SAVE range [1, `kMaxStage`] "rather than to the rungs the build carries";
  `rungStep` also moves parts with no stage role — "they ride whatever moved and
  must not be stranded"; a click that moves nothing records nothing.

## 10 · Persistence border

- The save carries the counter and the span, per ship: `active_stage` /
  `total_stages` (write: save.cpp:520-521 from `activeStage()`/`numStages()`;
  restore: save.cpp:1030-1031, AFTER `finalize()`; defaults 1/1, save.h:186-187;
  permissive read, save.h:956-957). docs/save.md §3 owns the keys; the ship's
  `stage` field itself is refused outside 1..`kMaxStage` there (#496).
- **The sequence is NOT saved — it is re-derived**: `finalize()` recomputes
  `totalStages_`/`minStage_` from the parts' labels on load, and the saved
  counter then overwrites `activeStage_`. A ship's ladder comes from its parts
  every time; only WHERE the counter stands travels. The unvalidated counter is
  #518 (§8).
- Not persisted anywhere, by design: stage roles (re-derived from defs via
  `stageRoles`), fuel groups (rebuilt by `buildFuelGroups` at finalize/load),
  the undo stack (editor session state — docs/vab.md §3), the staged-plan cache
  (`stagedRows()` freshness-passes instead of saving it).

## 11 · Asserts and invariants the code trusts

staging.cpp:

- `runBurn`: `|drained - mdot*dt| <= 1e-9 * (mdot*dt)` — fp slack only, and it
  is why the dv charge reads `drained`; `m1 > 0` ("a massless fuel_link marker
  cannot become a Part ... a corrupt-state trap, not a report an author would
  see", #530); `step < kMaxSteps` — "Not a safety net ... If this fires, a burn
  is being cut short and its rows silently under-report."
- `computeStaging`: seed vectors are empty or exactly the part count;
  `stageLabels` front/back equal `minStage`/`maxStage`; `rows.size() <= nCuts +
  1` (the reserve is "a hint, not a bound"); `sim.litCount ==
  sim.litRocketCount()` at the end — "the only place that can" catch a
  bookkeeping slip in the last period's kill() (#538).
- `Sim` bookkeeping: `markLitCount == litCount` inside `drainableIn` — the
  marks must describe THIS lit set; the epoch counters (`layersEpoch`,
  `seenTick`, `reachTick`) assert they never wrap, turning a wrap into a crash
  rather than a cache that reads the pre-wrap numbering (#963); `dropStack`
  empty on entry — "asserted, not cleared, so a walk that leaves a seed's
  children standing shows up"; `runBurn` asserts its rate/ratio buffers are not
  the Sim's `fedRate` ("an aliased rate is zeroed mid-burn and the period ends
  early with plausible-looking rows").
- `fuelCutRanks` asserts every decoupler is a wall ("groups are the units this
  question is asked in") and that `autoStage` refused looping chains before it.

vehicle.cpp / game.cpp:

- `droppedPartsAtStage`'s `indexOf`: "every part is in the index".
- `extractSubtreeAsShip`: `assert(root->parent == nullptr)` on the whole-ship
  side — traps the state that would make "this part is the ship's root" a lie.
- `stagedRows()`: the first row's `massStart` equals the hull's mass within
  1e-6 relative — "goes missing if a part drops out of the snapshot or a def
  goes away."
- `buildFuelGroups`: the parent-in-index assert — "A parent outside this ship
  is a bug, not a state -- and since no build config defines NDEBUG, this trips
  in the release binary too."
- `ApplyThrust`: `assert(drew.ok)` after every sized draw (jets and rockets).
- tick.cpp: `assert(World::ship == g.ascent_ship)` after an autopilot press — "if
  that changes, the law flies a husk"; guidance.cpp: `assert(!c.burn || aimed)`.
- shipdef.h: the `kResources` static_asserts (enum order, distinct fileKeys) —
  the table `partPropellantMass`/`partDryMass` index by position.

## 12 · Dated decisions (real history, SHAs verified)

- `c3e3cd20` "One flood partitions fuel" (#292): flight, preview and the
  editor's loop check share ONE partition; three copies disagreed before.
- `fab18710` + `9d04e7bf` (#293): the Staging window caches its rows against a
  signature, and a row is keyed by part ids too.
- `d3e14090` (#517): the preview walks the labels the ship carries, not every
  integer — a dense loop billed the SPAN, not the label count.
- `de7b8544` (#526): the preview's burn spends the fuel it bills.
- `93da9402` (#531): bill the drain, not the plan — the Tsiolkovsky cursor is
  the ledger #531 found drifting in flight.
- `a8ba164c` (#529): a decoupler on the lowest label no longer ends the plan.
- `facf56af` + `b803f804` (#520): one child table built before any kill(), not
  one per label; `7f2116c1` + `ddb453c6` (#533): the drop walk goes flat with
  epoch stamps instead of a tree of sets; `3dd68fc2` (#537): aliveness enforced
  in ONE place — list alive, descend either way; `3fdbf4a5`/`f8e03e85` (#536/
  #538): reachability stamped once per burn, not per step; `463dcaa9` +
  `9746afb1` (#538): the lit counter counted engines it never lit, and got an
  end-of-pass check.
- `cd47743d` (#965): ONE drain-layer walker for flight and preview — "so the
  two cannot disagree about what a tank is reachable from."
- `f4df85fd` + `743365d8` + `4a091670` + `a5ce239d` (#963): one `Sim` rides
  between passes — 46.6k allocs an ascent → 2.4k.
- `b17d60cf` (#948): Vessel Info flies the VAB's staged plan, not one ideal
  burn.
- `a2571a89` + `3ae2dc89` (#1010): the checker says which presses the numbering
  wastes; a correct chute on the floor is not a fault.
- `5326d58a` + `d64bb4ef` (#1012): auto-stage numbers the labels from the
  stack; one graph, and the plan keeps its own invariant.
- `a41a1659` + `e5c18a28` (#1013): an edit takes itself back; the kind is
  recorded, not counted.
- `28a813b5` + `b7b1972a` + `adec0dba` (#1020): the author's cut order is read
  and clamped by containment; a pad-lit engine stays lit; the pin gives up per
  engine, not per plan.
- `717da8c0` (#1027): a one-stage ship is not a failed auto-stage; notes go to
  the log, never the toast.
- `2eb7660d` + `20c4bece` (#1031): the fuel chain orders the cuts; a typed
  number outranks it.
- `f11fdd6f` + `8c43072b` (#1033): engines light as soon as the stack leaves
  them free; a decline is not a floor move.
- `21ec5b28` + `4d5b8987` (#1035): from-scratch stands the protections down
  together; splits are counted on the ship, not the pretend build.
- `33e1a3dc` (#1554): the engine switches reach the table as they reach the
  laws — "a cold engine is carried mass, not a burn" (docs/vab.md §5).
- `f086b604` (#1131): the per-tick walks stop allocating — #928 made
  `stageIsDue` ask `droppedPartsAtStage` every logic tick an ascent law is
  armed ("stageIsDue() measured 34 us/call on a 286-part stack, nearly all of
  it churn", #942), so the walk's four bookkeeping arrays became members.
- `ceffae3a` (#1313): a hull that stages away its last wheel lets its latch
  down.

## 13 · Re-derivation habits

- `make test`: `tests/test_staging.cpp` (the drop walk's tie/nesting/depth
  order, extract refusals, sortedness and cycles, press-due on an asparagus
  stack), `tests/test_staging_dv.cpp` (dv/TWR against a reference g, inert
  resources, asparagus ordering, barrier-without-link, exhaust scale, the
  signature, labels-are-labels, a gap costs nothing, the checker's sentences,
  the press note, the auto-stager's rules), `tests/test_fuel.cpp` (connection-
  based drain, barriers split groups, layers furthest-first, pro-rata within a
  layer).
- e2e (selectors as `e2e/INDEX.md` names them; run a few, not all):
  `flight/02` (mass arithmetic across a split — 7 parts → 4 + 3, the mass sum
  within 0.05 kg), `flight/37` + `flight/38` (asparagus drain order, the
  five-stage ascent), `flight/541` (the root-decoupler refusal names the part),
  `flight/928` (the autopilot presses a drained stage and still makes the
  ask), `flight/937` (the clock), `flight/939-b` + `flight/939-far` (parked vs
  cut loose), `flight/948` (the staged dv plan never rises), `flight/1009-a` +
  `ui/1009-b` (`--stage-dump` on a shipped hull and on the VAB build),
  `flight/1010-a` + `ui/1010-c` (the checker), `flight/1010-b` (the fleet
  report runs checker + auto-stager over every hull), `ui/1012-b`, `ui/1013-a`,
  `ui/1020-a`/`ui/1020-b`, `ui/1022-a`/`ui/1022-b`/`ui/1022-c`, `ui/1031-a`,
  `ui/1035-a`/`ui/1035-b` (auto-stage, undo, the ladder, the fuel chain, from
  scratch), `flight/1313-a` (the gear latch follows).
- CLI: `--stage-dump MS` (`dumpStageTree`, gameui.cpp:4202 — the VAB build
  wins when it holds parts, else the active hull; one `[stagetree]` row per
  part — index, id, def, parent, label, `stageRoleName` — then a summary
  `labels=.. presses=.. inert_parts=..` and the checker's warnings; #1015's
  stray-9 arithmetic lives in that summary). `--fleet-report`
  (`printFleetReport`, main.cpp:467 — every `res/ships/` hull: parts, wet kg,
  dv, liftoff TWR, a verdict against the home body's surface-orbit floor, the
  checker's warnings, and an `autoStage` trial ON A COPY — "it reads res/ships,
  it never rewrites one"). `--exhaust-scale` scales thrust only.
  `--cull-radius` (default 25 km) is the debris-retirement bound.
- Flight probes: `--mass-log` (flight/02's arithmetic), `--dv-log`'s
  `dv_staged` column, the `[stage]`/`[chute]` rows, and `[autostage]` log rows
  (gameui_vab.cpp:989 — the plan's notes go there, not the toast).
- What to re-derive before quoting: the line counts (`wc -l src/staging.*`),
  the e2e case counts, every fleet-report verdict, the 34 us/call figure
  (#1131's heaptrack), and the 46.6k → 2.4k allocation figures (#963).

## 14 · What this doc would have saved

The counter law, the drain law and the press law are each stated once, here,
because each used to be re-derived from a different comment per file. The open
issues this doc names — #41, #518, #938 on the flight side, #1015/#1018/#1023
on the authoring side, #1740 on the art side — are all the same shape: a law
stated in one half of the seam that the other half does not yet honour. The doc's
job is to make that visible before someone edits one side.

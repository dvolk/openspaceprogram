# State classification: which fields are WORLD, DERIVED, or PRESENTATION

Reference for P2 (save/load field ownership moves per module) and P1 (the world
boundary). Like the other docs this is a map of what the code does TODAY, not a
spec: field lists are snapshots to re-derive (field NAMES are the stable anchor --
grep them; game.h and vehicle.h line numbers drift), and a field that changes
bucket must change its row here in the same commit. Companion: `docs/architecture.md`
owns the world-extraction seams (the kernel split, `step(World&, Inputs, dt, Sink&)`)
that this classification is the evidence for.

## 1 · The rule

**Litmus:** would a headless replay of the same scripted segment (no window, no
camera, no scenes, same boot + inputs) have to **invent** a value for X?

- **Yes** (fuel, orbit, contact, stage counters) -> **WORLD**. The tick may read it;
  save/load carries it and the canonical hash mixes it.
- **No** (camera pose, impactFlash, scene stack, toasts) -> **PRESENTATION**. The
  adapter computes it once per frame and passes the answer in; never saved, never hashed.
- **Recomputable from WORLD** (caches, LOD, last-substep readouts, smoothed values,
  job state) -> **DERIVED**. A replay reproduces it by recomputing; not carried, not
  saved, not hashed.

For a new field, ask in order: (1) must a replay carry it? (2) else can the sim
recompute it from carried state? (3) else who owns it -- the screen?

**Hashing corollary:** a field enters the canonical state hash **iff it is WORLD and
not DERIVED**. Presentation is excluded by construction -- that is exactly why camera
pose / impactFlash / scene can live adapter-side without breaking the replay-to-identical-
hash done-when. Derived is excluded because a stale cache would make the hash flaky, and
the recomputed value is identical anyway.

## 2 · Game and Vehicle, classified

`struct Game` (game.h), `class Vehicle` (vehicle.h). Representative fields per group.

### WORLD (the sim owns it; a replay reproduces it)

- Fleet + selection: `vehicles`; `ship`/`kerbal`/`lastShip` (the active ship is persisted, save.md §3).
- Clock: `time` (the persisted epoch); `dt` (const from args).
- Handles/content: `sys`/`sun`/`home`; `buildings`/`parts` -- loaded from `res/`, not per-slot state (the save records provenance filenames, save.h).
- Career/identity: `science` (persisted); `roster`; `systemPath`; `gameName`/`gameId`.
- Mission ask: `ascent_ask` (persisted, #612).
- Tick-read config: `sas_policy`, `flip_pitch/yaw/roll`, `pad_deadzone` (settings.json; deterministic from boot config).
- Vehicle identity/placement: `name`/`defPath`/`parts`, `m_parent`/`frame`/`home`/`scenario`/`slot`, `controller`.
- Vehicle rigid body: `hull`/`principal`/`compoundParts` -- pose+vel live in Bullet, persisted as `SavePose` (save.h).
- Vehicle rails: `onRails`/`railFrozen` + rail state (re-captured at load commit, `goOnRails` -- see AMBIGUOUS 7).
- Vehicle consumables: `Part::resources` (part.h; `ResourceContent`, shipdef.h) -- the pilot slice.
- Vehicle persisted switches/setpoints: `thruster_util`, `activeStage_`/`totalStages_`, `slew`/`slewRequest`, `brakesOn`, the enable masks, `sas_turn_rate`, the rcs fractions (all in `SaveShip`, save.h).
- Vehicle docking: `seams` + dock intent (`SaveDock`); `fuelLinks`; `flog` (persisted).

### DERIVED / EPHEMERAL (recomputed; not saved; not hashed)

- Game loop plumbing: `frame_now_ms`/`currentTime`/`accumulator`; `sim_steps_left`/`sim_frames_run`/`sim_seconds_ran`/`sim_seconds_dropped`; `schedClockMs`/`logClockMs`/`smoothingDt`; `log_last_ms` -- wall-clock/scripted harness (P1 wants these out of `Game`).
- Game per-frame snapshots + caches: `hud` (HudState); `part_sels`; `labRows`/`atlasRows` + versions; `cache_epoch`/`body_generation`; `worldFrame` (synced pointer); `prox_`/`prox_stamp_`; `xferPlanner` (clock-stamped cache).
- Recorder `rec` (Recorder): the per-run OUTPUT trace + window transport; never saved (save.md §10); the ring is UI history (#972).
- Teardown/deferral: `retired`, `worldOps`, `question`, `flightSummary` (UI payload; world facts bank into `science`), `hooks`, `loop_start_ms`.
- Vehicle caches/scratch: aero silhouettes + `aeroSystems`/`gearParts`/`legParts`; drain CSR caches + drain-log accumulators; staging cache `stagedSnap_`/`stagedSeed_`/`stagedRows_`; power records `sunlit_`/`net_power_w_`/`prop_*_w_`/`wheels_brown_out_` (the EC POOL is world; these are last-tick balances); unsaved counters `dvRocket_`/`propSpent_`/`losses_` ("a load builds new Vehicles, so the counters start at zero", #304); last-substep readouts `lastWater*`/`lastAero*`/`lastFlow*`/`lastDrag*`/`lastForm*`/`lastCp*`/`lastSide*`/`lastBody*`; per-substep scratch `suspImpact`/`waterImpact`/`aeroLiftSamples`; `m_thrust` (cleared every tick); `sas_policy`/`dv_log_enabled` (synced per tick, NOT in the ship save).

### PRESENTATION (the adapter/UI owns it; never hashed)

- Game: `camera`/`cam_speed`; shake + `cam_ground_*`; `sceneStack`; `toasts`; `dock_go_a/b/at`; `impactFlash(+_last_ms)`; render resources; draw toggles (incl. `show_force_overlay`); sky fade; `binds`/`rebind`/`gamepad`; UI chrome `ui_visible`/`bigger`/`ui_style`/`volumes`; `focusTargets`/`focusBody`; `guidance_type`; `map` (MapState); `surfmap` (SurfmapState); `vab` (VabState, "not save state"); `audio`; `display`/`postfx`; `titleBody`; `dev_vehicles`/`extra_save_roots`.
- Vehicle: `hflow` (HullFlowPub -- "UI-cadence state on the model ... dies with the hull").

### AMBIGUOUS (the bucket + why)

1. `time_accel` -- persisted, but the load starts PAUSED (commit sets 0, save.md §3). WORLD, but excluded from the save/load hash (it does not round-trip identically); fine for the replay hash (a replay never loads).
2. `ascent` law + `ascent_ship` -- the tick reads it, deliberately NOT saved (#612: restoring a latch without its context steers forever off rails). DERIVED-EPHEMERAL: re-arm deterministically from the persisted `ascent_ask`.
3. `drag_cd` -- tick-read, synced from args every substep, NOT in SaveMeta. Resolved, NOT a gap: nothing mutates it mid-career (boot CLI only -- `args.drag_cd` is never reassigned, no UI/sim setter), so a load cannot revert a dial the player cannot move. The exhaust/hull-lift scales ride the save BECAUSE they are per-career adjustable (new-game picker, game.cpp); `drag_cd` and `sas_policy` (8) are boot config -- settings parity, not career state.
4. `thrust_latched` -- the tick reads it ambiently; input-derived. EPHEMERAL input state (the input stream reproduces it).
5. `map.plane` -- "NOT just chrome: ShipView's Inc/LAN/LPe are measured in it". PRESENTATION bleeding into a sim-side readout struct; harmless for hashing (ShipView is presentation) but a trap for HUD laws (architecture.md §2).
6. `dock_go_a/b/at` -- carries a world fact (two hulls just joined) but lives in wall-clock seconds for the Docking panel (#1039). PRESENTATION, same leak class as impactFlash/toasts.
7. Rail state -- world during a run, but re-captured at the load commit (`goOnRails`, save.md §7 #305), not restored verbatim. WORLD; a future full-world hash must hash the post-commit re-capture (or exclude rails) or save/load equality breaks.
8. `sas_policy` -- tick-read config in settings.json, not the career save. Same class as `drag_cd`: save/load hash equality assumes settings parity.

## 3 · The canonical hash rule

Lives in code. `src/consumables.h` is the fuel slice's instance: FNV-1a (hash.h), a
`kEpoch` mixed first, each double's BIT PATTERN via `fnv::mixDouble`, signed zero
canonicalized, `ResourceType::Num` mixed so a new type reddens, parts composed in
`v->parts` vector order. The durable principles for any slice:

- Mix a slice **epoch** first, so a rule change is a declared invalidation, not silent drift.
- Hash float **bit patterns**, not a tolerance-quantized form -- the done-when is an
  *identical* hash, and quantizing would hide the 1-ULP divergence the hash exists to catch.
- Canonicalize **signed zero** (-0.0 == 0.0 but differs in bits; drain lands on either).
- Compose in a **fixed order** (enum order for resources, vector order for parts).
  **Never key by uid** -- a saved uid is never restored (parts are re-minted, save.md §8).
- **Never** hash pointer values, struct bytes wholesale (padding is indeterminate), or
  `unordered_map` iteration order.

## 4 · The don'ts

- Do **not** hash PRESENTATION -- a replay cannot reproduce camera pose/flash/scene.
- Do **not** hash DERIVED readouts (the `last*` block, caches) -- flaky, and recomputed identically anyway.
- Pose/vel are carried WORLD state, but the bit-pattern rule holds only for the
  **scripted-dt** path: wall-clock `frameOwe` is not reproducible run-to-run, so a hash
  comparison runs two SCRIPTED runs by construction. `time` is an analytic clock (re-derived
  from the epoch), not an integrator output.
- EC has `hasMass=false`: hash the raw `current[]` (EC is Wh, a deterministic accumulator);
  never fold EC into a mass figure.
- **Do not boil the ocean:** one slice at a time, the mechanism proven, then the next slice
  under the same trio. If a second slice needs a different mechanism, the first was wrong --
  fix the mechanism, not the slice.

## 5 · Status

The **fuel/consumables** slice is the pilot: the trio (`consumables.h`
capture/refuse/apply), the hash (`fleetConsumablesHash`), the roundtrip test
(`tests/test_statehash.cpp`), and the e2e beds (`flight/1685-b` the replay leg,
`save/1789-a` the save/load leg). The **pose** slice landed next: `pose.h` owns
`SavePose`, the overflow verdict (`SavedPoseSum`/`refuseSavedPose`, #547's pose
half) and the canonical hash (`poseHash`), with the roundtrip test
(`tests/test_posehash.cpp`). The envelope keeps the JSON writing
(`save.h`'s `savePoseToJson`/`savePoseFromJson`, on the shared vec3/mat3 helpers)
and `save.cpp` keeps the Bullet-coupled capture/restore -- the slice is pure over
`SavePose`, so the hash is a unit. `poseHash` is not yet printed or pinned in an
e2e bed; that wiring is a separate increment.

The **orders** slice landed next: `orders.h` owns `SavedOrders` -- the eight
persisted control-order fields (four enable masks, the SAS ceiling, the two RCS
dials, the gear latch) that previously rode loose on both `SaveShip` and
`SaveDock` -- plus the dial verdicts `main.cpp` reuses for the CLI dials, and
`ordersHash`, with the roundtrip test `tests/test_ordershash.cpp`. One definition
now serves the ship and every seam, so the two cannot drift; the JSON keys and the
absent-reads-default rule are unchanged, so the save format is untouched. Like
`poseHash`, `ordersHash` is not yet printed or pinned in an e2e bed.

The **staging** slice landed next: `stagestate.h` owns `SavedStages` -- the ship's
`active_stage`/`total_stages` counters -- the pair verdict `refuseSavedStages`
(#518: the counter runs 1..total and the ladder's top runs 1..kMaxStage, so a live
ship cannot leave that window) and `stagesHash`, with the roundtrip test
`tests/test_stagestatehash.cpp`. Both counters now read wide in `saveShipFromJson`,
the way `savePartFromJson` reads a part's `stage`: a figure that is not a whole
count an int can hold becomes the shared marker `kStageOutOfRange` -- which moved
to `stagestate.h` with the slice -- and `validateShipParts` refuses the ship out
loud instead of acting on a narrowed or ignored counter. The JSON keys and the
absent-reads-default rule are unchanged, so the save format is untouched. Like the
other two, `stagesHash` is not yet printed or pinned in an e2e bed.

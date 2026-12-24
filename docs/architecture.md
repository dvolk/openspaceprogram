# architecture.md — the shape of the code, and what we are shaping it toward

> **DRAFT — not yet agreed, not yet law. Written 2026-12-20, re-measured 2026-12-24
> at `17a3ce46`.** Treat numbers as a snapshot; re-derive (last section) rather than
> quoting them. Decisions in §2 and §4 are proposals until this banner goes away.
>
> **No prize here is scheduled, and this file is not a work order.** Reading it is not a
> mandate to cut anything: §5 says one active prize at a time and §4's prizes are a menu,
> not a backlog. The open decisions live as **#1685** — answer it there, not by starting
> work from this page. **The banner comes off when §7's six questions are answered and
> one prize carries an issue**; until then this page is a scratch note.

Companion docs: `docs/perf.md` owns where the time and allocations go; `docs/INDEX.md`
is the map of docs; `docs/save.md` owns the format, version gate and load transaction
that P2 must leave in place; `docs/parts.md` owns what a part is (P4); `docs/sites.md`
owns the site roster P0 stamps.

Reference, not a spec. Like `docs/aero.md` and `docs/terrain.md`, statements are
labelled because they carry different weight: **what the code does** (measured at
`17a3ce46`, naming files/symbols), **decisions/proposals** (dated, revocable), and
**habits** (what checking anything here looks like).

This file exists because the project has no one page that says what "good" looks like
here. The parts that *are* good already follow a few patterns; the messy parts are where
those patterns were never applied. The second half lists **prizes** — capabilities the
code shape currently refuses. Those are what to aim at; "make it prettier" is not a
goal an agent can verify.

---

## 1 · What the code does today (measured @ `17a3ce46`)

Every figure here moves with the next commit, so it carries the commit it came from
rather than a date. Re-derive before quoting (recipe in §6). 156 files in `src/`,
84,779 lines, two regimes:

**The good regime — laws in headers.** `orbit.h`, `drag.h`, `atmo.h`, `water.h`,
`groundtemp.h`, `equirect.h`, `rcs.h`, `calendar.h`, `solar.h`, `insolation.h`,
`transfer.h`, `angmath.h`, `inlinevec.h` are header-only with no `.cpp` at all: free
functions over plain structs, no process globals, no SDL/imgui/Bullet/`game.h` (0 code
hits across all thirteen on the list below; `water.h` mentions Bullet only in a
comment). Their laws are pinned by cases in the 73 test TUs in `tests/` — not every test
TU is header-only (`test_authority`/`test_scenarios` include `vehicle.h`, pulling
Bullet), but the law cases don't. **The exception that matters is on the list too:**
`staging.h` has a 1,710-line `staging.cpp`. Its header is law-shaped; the pair is not,
and copying the pair is not the point. This is the template for what people here mean
by "testable".

**A second pattern already works — snapshot → continuation.** `job.h` is a single-worker
background runner whose law is printed at the top: the job BODY runs off-thread as pure
math over a snapshot and RETURNS a main-thread continuation; `poll()` runs that on the
main thread; the worker never touches shared game state. That is the only sanctioned
door to a second thread, and it is why terrain and skin bakes didn't become data races.

**The other regime — a few TUs absorb everything.**
The whole measurement is in `wc -l src/*` and `python3 utils/incgraph.py blast`:

| File / symbol | Size | What's wrong with it |
| --- | --- | --- |
| `vehicle.cpp` / `vehicle.h` | 10,046 / 3,097 lines | Its header comment names three jobs: Vehicle methods + ship building + spawn scenarios. The spawn half already has a boundary — `vehicle.cpp:257-1778` (`spawn_vehicle` 637-1082, `add_vehicle` 1329, `apply_scenarios` 1338, `build_start_vehicles` 1355-1778) (P3 cuts it). |
| `gameui.cpp` / `drawUIReadouts` | 4,287 / 2,610 lines (`gameui.cpp:356-2965`) | One function, every HUD window. First 50 lines alias ~30 `Game` members just to keep names short. |
| `main.cpp` / `main()` | 2,528 / 1,894 lines (`main.cpp:635-2528`) | Boot, CLI validation, fixture setup, loop, teardown. Sections already have banner comments; the seams are drawn, just not cut. |
| `cli.cpp` / `parse_cli` | 2,480 / ~2,435 lines (`cli.cpp:46-2480`) | One function, every flag. |
| `game.h` / `struct Game` | 1,426 / 810-line struct (`game.h:591-1400`) | Dozens of members plus nested structs: sim state, GL handles, UI drafts, input gesture state, recorder, clock hacks for scripted runs. 38 includes. 22 files include it — 18 of them `.cpp` — which is the blast radius `incbudget` records for it. |
| `vehicle.h`/`vehicle.cpp` coupling | 205 `Game &` parameters across `src/*.cpp` | Free functions reach into the whole aggregate. Blast radius of a field is the program. |
| `physics.cpp` | global `PhysicsEngine *physics` (line 22) | The engine is a class, but the process owns exactly one via free functions. |
| `tick.cpp` | 2,027 lines | The sim tick. #1685 P1 closed most of its leaks: no `SDL_GetTicks` (the loop supplies `frame_now_ms`), 0 direct `printf`s (rows go through a `Sink&`), and it reads no scene/camera/overlay state either (`syncObservation` publishes the record gates + `ctl_pilot`/`ctl_free_cam`; the impact flash is adapter-owned). Remaining: `tick(Game&)` still reads `Game` (no `World` type), the `sim_steps_left >= 0` branches still key the dt source and the clock fns (`schedClockMs`/`logClockMs`/`smoothingDt`), and held SDL key state is read as the input seam. |

Other mass: `system.cpp` 3,345, `game.cpp` 3,005, `shipdef.cpp` 2,860, `terragen.h`
2,498, `save.cpp` 1,920, `render.cpp` 1,884, `staging.cpp` 1,710, `save.h` 1,705. Some
of that is legitimate data tables; some is accretion.

**What already works in our favour:**
- `docs/include-budget.json` + `make incbudget` already ratchet header blast radius (#1467):
  152 headers tracked. Blast at `17a3ce46` (58 TUs): `angmath.h` 37, `staging.h` 30,
  `vehicle.h` 29, `game.h` 22 — and 37 is fine for a math header. Blast radius is a cost,
  not a verdict. `water.h` is not tracked at all. Caveat: `make incbudget` is currently
  red — 25 headers are past the committed budget (the include graph grew since the last
  `--update`, which is an explicit decision, not a chore).
- `docs/*.md` already carry design history and "the one spelling of X" laws (`dragAtm` in
  `docs/guidance.md`, `PartDef::isThruster()` in `docs/parts.md`), code comments carry
  the rest (`acosUnit` #622, `formatAlphaDeg` #1058), and `docs/perf.md` carries measured
  profiles (#1684) rather than comments.
- Issue refs in code are abundant (710 distinct `#N` in `src/`), so intent is findable.
- `utils/ci_lint.py`, `utils/incgraph.py`, `utils/headercost.py`, `utils/rowcensus.py`,
  `utils/windowcensus.py`, 73 unit tests, 778 e2e cases: the beach has lifeguards.

---

## 2 · What good looks like here (proposals, revocable)

Five shapes, all already present in the tree; new code picks the one that fits:

1. **Law** — a free function over plain data, in a header, no globals, no I/O, no
   clocks, one `tests/` case, one sentence in `docs/<area>.md`. "The one spelling of X."
   Sim and readout call the same function; nobody re-derives it.
2. **State** — a plain struct that owns its data, next to the code that owns its
   invariants. Fields stay private to the shape that uses them.
3. **Wiring** — thin orchestration: collect input, call laws, update state, hand off.
   Wiring is allowed to be boring; that's the point. It does not have to become a header
   or a free function — `parse_cli`/`main` are wiring, and their fix is fewer jobs per
   function, not a pure header.
4. **Data / tables** — honest tables (part catalogs, terrain tables) may be big; the size
   target does not apply to them. Content that enters the game gets validated at load
   (P4), not hand-parsed in pieces.
5. **Background work** — heavy derived work goes through `JobRunner` (`job.h`): snapshot
   in, pure math on the worker, continuation on the main thread. Never a new `std::thread`
   touching `World`.

Rules for **new** code (existing code is grandfathered; migrate on touch):

- **New code never takes `Game&`.** Take the slices you need (today `Camera&`, the args,
  the recorder; `World&` arrives with P1 and `UiState&` with P5). If it's three things,
  the signature says three things.
- **No ambient time, input, or stdout in sim code.** `dt`, tick index, and inputs
  are arguments; logs go through a sink the caller supplies. (See P1.)
- **No new process-wide mutable globals.** `physics.cpp:22` is the one being paid down;
  pass state in.
- **A new law is a header + a test**, not a method on a big class. If the HUD shows a
  physics number, it calls the law's function — no formula or constant re-derived in
  `gameui*`.
- **Threads only through `JobRunner`**, and only over snapshots.
- **Extract on touch.** When a feature touches a megafunction or a monolith, the
  commit that touches it first moves the region it touches into its own unit —
  pure code motion, behavior-identical, tests not re-pinned. Don't mix motion and
  behavior in one commit.
- **Size as a smell, not a law:** new files aim < ~600 lines, new functions < ~80,
  unless the file is honest data/tables.
- **One naming convention for new code** (`snake_case` free functions for CLI/UI
  entry points vs `camelCase` methods — pick per kind, don't churn old names).
- **Comments at the seam:** ≤3-line local invariant blocks (already enforced by
  pre-commit). History and measured numbers go in `docs/<area>.md` or the issue.

**Where an assertion lives** (the testing tiers; P1 adds the middle one):

- **A law** → a unit case in `tests/`: header-only, no SDL, milliseconds.
- **World construction / simulation** → a headless sim test (once P1 exists): builds a
  minimal world, steps N ticks with no `SDL_Init`. This is where scripted flight logic
  assertions belong once they can move.
- **Integration / visual** → an e2e bed that asserts its own delta, invariant or
  tolerance — not surveyed absolute geometry. A bed that pins an absolute world number
  is a re-pin debt; the fix is boot-time derivations living once (as
  `docs/sites.md` argues) and logic assertions migrating down a tier as P1 lands.
- **A printed `[tag]` row** is part of the observability contract: a commit that lands a
  debug answer lands its `ROW_PARSERS` entry, a `--self-test` plant, and a bed that reads
  it where one is useful. `utils/rowcensus.py --strict` is the gate in miniature (it
  fails today by design).

**Non-goals** (cheap guardrails so the menu isn't read as a rewrite charter):

- No ECS rewrite, no per-module shared libraries, no build-system change.
- No moving laws under `src/laws/` (paths churn `incbudget`; the module map groups them
  conceptually without moving files).
- No second logging system: P1's sink is the one, and tagged rows print through it.
- No new process globals, and no big-bang refactor commits (§5).

---

## 3 · The module map (as it is, not as it should be)

| Layer | Lives in | Depends on | Does not reach (measured unless marked *intent*) |
| --- | --- | --- | --- |
| Laws (pure) | `orbit.h drag.h atmo.h water.h groundtemp.h equirect.h rcs.h calendar.h solar.h insolation.h transfer.h angmath.h inlinevec.h ...` | std + glm — not "glm only": `atmo.h` pulls `<string>/<vector>/<limits>`, `transfer.h` and `inlinevec.h` pull containers too | `game.h`, SDL, imgui, Bullet: 0 code hits across all thirteen named |
| World & sim | `constants.h body.* frame.* terrain.* terragen.h system.* physics.* vehicle.* tick.* staging.*` | laws | No `gameui*` header included by any of them. **Include graph only** — `tick.cpp` still includes `scene.h` (SceneId/SceneFrame rows) and takes `Game&`, but #1685 P1 moved its scene/camera/overlay reads and the `impactFlash` write adapter-side (the `g.toast` writes remain -- a P1 residual noted below); the coupling is by reference, not by presentation field. `body.*`, `physics.*`, `terrain.cpp`, `system.cpp` and `vehicle.cpp` include `mesh.h`/`shader.h`/`game.h`, so the clean sim/render split is *intent*, not shape. |
| Background | `job.*` | std threads | Game state, except through the main-thread continuation. One worker; bodies are pure over snapshots. |
| Gameplay / content | `shipdef.* save.* part.* science.* crew.* vab.* buildings.* eva.* inventory.*` | world, laws | *intent* |
| Presentation | `render.* camera.* shader.* mesh.* gameui*.cpp ui.* uiwins.* pick.* display.* postfx.* audio.*` | world, laws | — |
| Entry & wiring | `main.cpp cli.* scene.* siminput.* gamepad.*` | everything | `tick(g)` is called only from `scene.cpp:55` (`vabUpdateLive`) — the adapter seam is already drawn there. |
| Tools & gates | `utils/`, `e2e/`, `tests/`, `docs/` | repo | `rowcensus`/`windowcensus`/`outputaudit` are the censuses cited in this doc. |

Enforcement today: `make incbudget` (header blast radius ratchet), `make lint`
(hygiene/size/cite), pre-commit comment length gate. The layer rules above are not
machine-checked; that's fine until P1 makes them worth checking.

---

## 4 · Prizes — capabilities to aim at

A prize is **not a refactor**. It is something the game (or its development) should be
able to do cheaply, which today's shape makes expensive or impossible. Each has a
first concrete step and a "done when" that leaves evidence — point an agent at a
prize, not at "beautify".

Suggested spine: **P0** first (small, one class, and a precondition for honest tests);
**P1** is the spine and unlocks P2 and makes the cheap half of P5 possible; **P3** and
**P4** run in parallel or on their own staff; **P2** and **P5** ride extract-on-touch.
Pick at most one or two "active" prizes at a time.

### The shape behind this week's tickets (now P0)

Five tickets from the 2026-12-20 pass are one shape wearing five faces: **a value or a
piece of state describes the world, and nothing records which world.** The consumer
keeps the value; the world moves under it; the disagreement surfaces far from its cause.
Four are still open; #1682 closed the same way.

| ticket | what describes the world | how it drifts |
| --- | --- | --- |
| #1683 | a site's authored `lat_deg/lon_deg/height_m` | authored against one generator, flown on the next: `main_space_port`'s old row sits ~295 m below the datum, so the VAB pad was 287 m under the sea and the same 150 km ask silently billed 5.10 -> 6.22 km/s (#1681; two days in the retained logs) |
| #1658 | the e2e fixture's site table | nothing grades those 15 rows for standing on ground, so a pad there can be underwater indefinitely |
| #1680 | the frozen fixture world | 64 paths (4 system files x 16) disagree with `res/`; 47 Earth beds fly an Earth the game no longer ships |
| #1678 | a deferred body's surfmap | the re-take lands ~9.5 s after the terrain build posts, and the log cannot tell post-build from attach |
| #1682 | the collider column under an arriving hull | `[groundseed]` takes over a built-enough column at t=21.6 s; 41 s later the hull is 10 m under the authored surface with no Bullet contact (closed; same class) |

Not five unrelated tickets: the fix is one class. Stamp world-derived values with the
generation they came from (body seed/epoch + a `built` flag), assert the stamp on read
inside the body that owns it, and print the pair (value, stamp) in the row that reports
it, so a bed can assert the **stamps agree** instead of pinning a value that a generator
change will move. The stamp makes the disagreement loud in one line of the boot log,
which is the part that would have turned #1681 from a two-day hunt into a glance. It is
also a precondition for P1/P2: a headless test over an unstamped world reproduces
#1680's frozen-fixture drift.

### P0 · Stamp the world
- **What:** one small epoch value (body seed/epoch + `built`) defined once as a law-shaped
  header with a test; world-derived structs carry the stamp of the generation they were
  derived from; reads at the owning seam assert it; reporting rows print value+stamp.
- **Unlocks:** the four open tickets above become one-line boot/row reads; a bed can
  assert agreement instead of pinning a number; P1/P2's headless tests stop re-deriving
  a different world than the game.
- **First step (S):** define the epoch value + stamp in a header + test; attach it to
  `TerrainBody`; add `ground_asl=` and `wet=` to `[bedpad]`, register the parser with a
  `--self-test` plant, and add a bed that reddens when a pad moves under the sea.
- **Done when:** a deliberately changed seed/epoch reddens only the beds that assert
  **agreement** (not ones that pin values), and a world-derived value read without a
  matching stamp fails its assertion at the seam that owns it.

### P1 · `step(World, Inputs, dt)` — a headless sim kernel, one clock, replayable input
- **What:** tick math runs over plain world state with no window, no imgui, no renderer,
  no global physics singleton; time advances only via explicit delta; control arrives as
  a timestamped input stream (`SimInput`: tick + key/mouse/UI action — the `--sim-press`/
  `--sim-mouse`/`--sim-mode` schedules are already this idea). The main loop becomes an
  adapter that collects input, calls `step`, renders, drains output through a `Sink&`.
  The `sim_steps_left >= 0` branches in `Game` disappear.
- **Two walls** (measured, not speculation): there is still **no `World` type the tick
  runs over** -- M1's owning `World` (`src/world.h`) holds the engine, but `tick(Game&)`
  still reads `Game`. The other wall -- the tick branching on **presentation state** --
  is largely torn down (#1685 P1): the record gates moved to `Game::syncObservation`, the
  control routing is published as `ctl_pilot`/`ctl_free_cam`, free-cam motion is a pure
  function of explicit inputs, and the impact flash is adapter-owned (a one-frame flag +
  `updateImpactFlash`). Residual leaks: `g.toast` from tick (6 sites) and held SDL key
  state (the accepted input seam). So P1 still defines `World` (the risk is it becomes
  `Game` renamed — keep UI/scene fields out by construction); "what is being observed" is
  already an explicit input. Good news: `tick(g)` is only called from `scene.cpp:55`, so
  the adapter seam is already drawn there.
- **Unlocks:** sim tests running thousands of ticks in milliseconds (instead of 778 e2e
  cases doing integration work); bots/AI iterations; replay/branching; faster debugging
  ("print the state at tick 4213" without booting GL); measuring sim cost without GL
  (feed `docs/perf.md`).
- **M1 (S) — kernel:** make the physics world an owned object instead of
  `PhysicsEngine *physics` (LANDED: `World` owns it, `src/world.h`); make `tick()` stop
  calling `SDL_GetTicks()` (LANDED: the loop supplies `frame_now_ms`) and writing stdout
  directly (LANDED: 80 rows through a `Sink&`, `src/sink.h`; the `[rec]` file row keeps
  its channel) — pass observation flags explicitly (LANDED: `Game::syncObservation`, the
  adapter publishes the record gates before the tick). Then one `tests/` case
  that steps a parked ship N ticks with no `SDL_Init` (LANDED: `test_physics_kernel`).
- **M2 (M) — clock + input:** have the existing scripted path and the live SDL path both
  produce `SimInput` + `dt`. A recorded pad-to-orbit segment replays to an identical
  **world-state hash** — which needs P2's hash slice (below) and a canonical hash rule
  (floats, containers), so M2's done-when follows that slice, not the other way round.
  LANDED (M2a): the dt product is named (`frameOwe`, tick.cpp) and the held-input probe
  is one per-frame read -- the two paths already shared the same substep loop, so they
  now differ only in what feeds it. REMAINING: the `sim_steps_left` branches still key
  the clock fns (`schedClockMs`/`logClockMs`/`smoothingDt`) and the dt source; removal
  needs a boot-injected clock (wide). The record/replay `SimInput` type and the replay
  bed wait on P2's hash slice (M2b).
- **Done when:** M1's unit test steps a minimal world with no video/UI (LANDED); M2
  replays a recorded segment to the same state hash (M2b, needs P2), and `--sim-steps`
  and wall-clock runs call the same `step` body, differing only in who supplies `dt` and
  inputs (LANDED, M2a).

### P2 · World state that can be saved, hashed, and cloned
- **What:** save/load field lists and derived/ephemeral classification are owned **per
  module** (each state struct knows its own serialize + classification), not one bespoke
  serializer spread over `save.cpp` + `save.h` (3,625 lines together) that has to be told
  about every new field. The **envelope stays central**: `docs/save.md`'s format, version
  gate, migrations and atomic load transaction remain one place — modules own their
  fields, not the file format. A canonical state hash is defined once (world state only,
  no presentation/ephemeral; deterministic float/container order).
- **Unlocks:** reliable mid-flight save, quicksave/rewind checkpoints, determinism
  assertions ("two runs, same hash" — P1 M2's done-when), catching "field added, forgot
  to save" at test time rather than in a player report.
- **First step (M):** classify `Game`'s and `Vehicle`'s fields into world state vs
  derived vs presentation; pick one slice (e.g. fuel/consumables or recorder) and
  give it `save/load/hash` + a canonical hash rule; add a roundtrip test for that slice.
- **Done when:** a save mid-flight reloads to the same state hash, and adding a
  persisted field touches **only** its own module's struct and test — the central pair
  stops growing. Careful not to over-claim the rest: today's bespoke serializer *already*
  fails when a persisted field has no save path, so "it fails on a missing field" is not
  the prize. The prize is where that failure surfaces and who has to edit what.

### P3 · `Vehicle` = PartTree + Subsystems + RigidBody
- **What:** parts declare capabilities; subsystems (fuel, power, thermal, crew,
  attitude, staging) are small structs + laws that consume them; `Vehicle` becomes
  wiring. `staging.h` is the closest thing we have to this shape — a law header over
  small structs like `StageRow`/`StagingSeed` — but its logic sits in a 1,710-line
  `staging.cpp`, so copy the header's shape, not the pair.
- **Unlocks:** new resources/systems (batteries, monoprop, heat, life support) without
  editing a 10k-line file; many-vessel simulation at scale; balance via data; headless
  simulation of fleets (performance is a stated project priority).
- **First step (S/M):** lift the spawn half out of `vehicle.cpp:257-1778` (scenario
  tables, named-point floors, deck placement, `spawn_vehicle` at 637-1082,
  `add_vehicle` 1329, `apply_scenarios` 1338, `build_start_vehicles` 1355-1778) into
  `spawn_bed.h` + tests — pure motion, and immediately testable, because a spawn bed is
  geometry over (site, ground sample, deck) and nothing else. Do **not** start at line
  44: `build_ship_structure`/`build_ship` (44-237) own the Bullet compound shape and are
  a different slice with a different test. Then move the fuel/solar/power fields behind
  one subsystem struct.
- **Done when:** a new consumable's state, law and test live in one subsystem unit, and
  adding it touches that unit + `res/data/` + one registration line — not `vehicle.h`'s
  member list. Honest caveat: fuel's drain-layer law already lives once in
  `fuelgraph.h` (shared by flight and the staging preview, #965), so "changing a drain
  law touches one file" is not by itself proof; the
  test is the **new** resource not needing `vehicle.h`.

### P4 · Content is validated data
- **What:** one schema + validator per content kind (parts, systems, ships, sites);
  loaders produce typed structs with precise errors; no hand-rolled partial parsing
  scattered across `shipdef.cpp` / `save.cpp` / loaders.
- **Unlocks:** content iteration and modding; a malformed part cannot reach physics or
  half-load a system; fewer "read here, saved there" drifts.
- **First step (S):** inventory which code reads which part fields; write a single
  validator that loads `res/data/parts.json` and names file + field on failure.
- **Done when:** a deliberately broken part file fails at load with a precise message,
  and adding a part field touches schema + one reader.

### P5 · Presentation contracts: UI windows as units, logged rows as APIs
- **What:** two surfaces, one contract — what the player sees and what the log says is
  an owned unit with a test contract.
  - **UI windows:** each window is its own draw function/TU (the `gameui_map/vab/
    instruments/atlas/menus` files are already this), its placement/visibility/draft
    state in a `UiState` slice, not on `Game`. `drawUIReadouts` (`gameui.cpp:356-2965`)
    dissolves into per-window TUs; `--ui-list`/`--ui-click` stays the test contract.
  - **Rows:** the tagged rows are this project's observability layer — `[ascent] [water]
    [waterpart] [lost] [bedpad] [ground] [groundseed] [dockhud] [crew] [terrain]` … A
    row is an API and needs a named reader. Measured at `17a3ce46`: **127 distinct tags
    are printed from `src/`; `e2e/run.py` registers 63 parsers covering 58 tags, so 69
    printed rows have no reader any bed can assert through.** `utils/rowcensus.py` walks
    `ROW_PARSERS`'s AST for these figures — grepping `run.py` for `\[tag` gives 58 and
    slicing by hand gives 30, wrong in opposite directions.
- **Unlocks:** changing one window is bounded; UI state can be saved/restored; layout
  tweaks don't touch sim state; and a missing number becomes a one-line read instead of
  a two-day hunt — #1681 needed a `--water-log` re-run to land on one site row because
  `[bedpad]` printed `deck_m` but never `ground_asl`; `[mapfit]` printed `fit 600000` for
  two days while read as a heightmap measure (it is the map framing extent — body radius
  or the ship's apoapsis / current radius — not terrain).
- **First step (S):** split `drawUIReadouts` along its existing window seams (top bar,
  porkchop, systems, …) — pure code motion, one window per commit — and replace the
  ~30 member aliases at its top with a `UiState` slice. In parallel for rows: make P0's
  `[bedpad]` change the template — the commit that lands a debug answer also lands its
  `ROW_PARSERS` entry, a `--self-test` plant, and a bed (that is `dce085a3` + `a23f0634`:
  `[waterpart]` rows, `WATERPART_RE`, a plant, and the three beds that read it).
- **Done when:** `gameui.cpp` is wiring, no HUD window reads `Game` directly, a window's
  state lives with its draw unit; and every tag printed during boot or a sim tick has a
  regex in the runner and a plant in `--self-test` (`utils/rowcensus.py --strict` exits
  0). The row gap closes by habit first or by gate — §7 question 5.

---

## 5 · Doing it without a big bang

- **Standing policy:** extract-on-touch (already how much of this repo evolved).
  No dedicated mega-refactor commits; feature commits pay their region's tax.
- **Ratchet, don't admonish:** `incbudget` is the model — a checked file records the
  current ceiling and any growth is an explicit decision. Candidates: `Game&` parameter
  count, largest-file sizes, headless test count, `rowcensus.py --strict` (§7 Q5),
  `windowcensus.py --narrow S` (fails today by design — tightest window is 0.20 s), and a
  **perf ratchet** once P1 exists to measure `step` without GL: a tick/step time budget
  or per-frame allocation ceiling, with the numbers living in `docs/perf.md`.
- **Pure motion commits** first; behavior changes separate; comments move with code;
  a moved law's doc sentence is updated in the same commit.
- **Pick prizes deliberately:** one active spine prize + whatever extract-on-touch
  happens to open. Write a one-line issue per prize when it becomes active — the issue
  is what makes it scheduled; this page only proposes.

---

## 6 · Reflection / habits

- **Re-derive the snapshot:** `git rev-parse --short HEAD`, `wc -l src/* | sort -n |
  tail`, `ls src/*.h src/*.cpp | wc -l`, `cat src/*.h src/*.cpp | wc -l`,
  `python3 utils/incgraph.py blast`, `grep -c 'Game &' src/*.cpp | awk -F: '{s+=$2} END {print s}'`,
  `ls tests/*.cpp | wc -l`, `find e2e/cases -name '*.txt' | wc -l`,
  `grep -rhoE '#[0-9]+' src/ | sort -u | wc -l`.
  The line ranges in §1 and §4 are **anchors at `17a3ce46`** — re-grep for the symbol
  (it's the authoritative handle) and update the number when a file moves; a range is
  the fastest-rotting thing on this page.
- **Row census (P5's figures):** `python3 utils/rowcensus.py` — printed tags in `src/`
  against the registry in `e2e/run.py` (127 / 63 parsers covering 58 / 69 unread at
  `17a3ce46`). Add `--list` for the tag names, `--strict` to turn the gap into an exit
  code.
- **Window census (#1643's figures):** `python3 utils/windowcensus.py` — which CHECKs
  sample a time window (`3880 CHECKs, 214 window aggregates in 82 files; 29 bounded, 185
  open-ended`, at `17a3ce46`) and how narrow each one is. It imports the runner's own
  detector, so the census cannot drift from the rule that reddens. `--narrow S` is the
  gate form and fails today by design: the tightest window in the tree is 0.20 s.
  Bounded windows on unpinned beds (#1483) is 0 of 29 — that gap was paid; keep it
  there rather than re-pinning.
- **A map that lies is worse than no map** (docs tradition): if you move a file or
  kill a symbol named here, update the sentence in the same commit.
- **What this doc would have saved:** surveying the tree for the first time took
  exploratory greps; a module map + prize list makes "what's next" a menu instead of
  a vibe.

## 7 · Open decisions (for us, not an agent)

All six are tracked as **#1685**; answer it there rather than by starting work here.
Each carries a **recommended default** — if nobody argues, take the default and the
banner comes off (answer the six + put one prize on an issue).

1. **Do we adopt "new code never takes `Game&`" as a hard rule now?**
   *Default: adopt as a habit now (it's in §2's rules); gate it only when P1 gives a
   checkable signature to test against.*
2. **Keep laws flat in `src/` or gather under `src/laws/`?**
   *Default: keep flat — moving churns `incbudget` paths and buys nothing the module map
   doesn't already give conceptually.*
3. **Soft size targets: state them in QWEN.md, or leave in this doc only?**
   *Default: leave the numeric targets here; QWEN.md only gets mechanically checked
   rules (like the ≤3-line comment gate already there).*
4. **Which prize first — P0 (stamp), P1 (`step()` kernel), or P5 (UI split pilot)?**
   *Default: P0 first — small, maps to four open tickets, and a precondition for honest
   P1/P2 tests; then P1 as the spine. P5's `drawUIReadouts` split is the low-risk pilot
   if a refactor is wanted immediately; it can also ride extract-on-touch.*
5. **Do we close the printed-vs-parsed row gap by habit or by gate?**
   *Default: habit plus a non-reddening "printed, read by nothing" `#note` in the runner
   so the 69 unread tags shrink on their own; turn `utils/rowcensus.py --strict` into the
   gate once it drops under ~10.*
6. **How wide does the world-generation stamp (P0) go?**
   *Default: broad lazily — one shared epoch value, stamped on the structs that cross a
   build/attach seam (`TerrainBody`, surfmap, site decks, `AirFacts`) first, adding more
   as an unstamped read surfaces, rather than stamping every struct up front.*

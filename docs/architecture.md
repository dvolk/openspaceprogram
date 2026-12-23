# architecture.md — the shape of the code, and what we are shaping it toward

> **DRAFT — not yet agreed, not yet law. Written 2026-12-20.** Treat numbers as a
> snapshot; re-derive (last section) rather than quoting them. Decisions in §2 and §4
> are proposals until this banner goes away.
>
> **No prize here is scheduled, and this file is not a work order.** Reading it is not a
> mandate to cut anything: §5 requires a named human to pick a prize first. The open
> decisions live as **#1685** — answer it there, not by starting work from this page.

Reference, not a spec. Like `docs/aero.md` and `docs/terrain.md`, statements are
labelled because they carry different weight: **what the code does** (measured at
`97f36019`, naming files/symbols), **decisions/proposals** (dated, revocable), and
**habits** (what checking anything here looks like).

This file exists because the project has no one page that says what "good" looks like
here. The parts that *are* good already follow one pattern; the messy parts are where
that pattern was never applied. The second half lists **prizes** — capabilities the
code shape currently refuses. Those are what to aim at; "make it prettier" is not a
goal an agent can verify.

---

## 1 · What the code does today (measured @ `97f36019`)

Every figure here moves with the next commit, so it carries the commit it came from
rather than a date. Re-derive before quoting (recipe in §6). 154 files in `src/`,
83,567 lines, two regimes:

**The good regime — laws in headers.** `orbit.h`, `drag.h`, `atmo.h`, `water.h`,
`groundtemp.h`, `equirect.h`, `rcs.h`, `calendar.h`, `solar.h`, `insolation.h`,
`transfer.h`, `angmath.h`, `inlinevec.h` are header-only with no `.cpp` at all: free
functions over plain structs, no process globals, no SDL/imgui/Bullet/`game.h` (0 hits
across all fourteen on the list), pinned by the 70 test TUs in `tests/`. **The
exception that matters is on the list too:** `staging.h` has a 1,710-line `staging.cpp`.
Its header is law-shaped; the pair is not, and copying the pair is not the point.
This is the template for what people here mean by "testable".

**The other regime — a few TUs absorb everything.**
The whole measurement is in `wc -l src/*` and `python3 utils/incgraph.py blast`:

| File / symbol | Size | What's wrong with it |
| --- | --- | --- |
| `vehicle.cpp` / `vehicle.h` | 10,033 / 3,096 lines | Own header comment names three unrelated jobs: Vehicle methods + ship building + spawn beds. The spawn half already has a boundary — `vehicle.cpp:257-1327`, with `spawn_vehicle` alone at 637-1081 (P4 cuts it). |
| `gameui.cpp` / `drawUIReadouts` | 4,277 / 2,600 lines (`gameui.cpp:356-2955`) | One function, every HUD window. First 50 lines alias ~50 `Game` members just to keep names short. |
| `main.cpp` / `main()` | 2,523 / 1,889 lines (`main.cpp:635-2523`) | Boot, CLI validation, fixture setup, loop, teardown. Sections already have banner comments; the seams are drawn, just not cut. |
| `cli.cpp` / `parse_cli` | 2,480 / ~2,430 lines (`cli.cpp:46-2480`) | One function, every flag. |
| `game.h` / `struct Game` | 1,392 / 779-line struct | ~dozens of members plus nested structs: sim state, GL handles, UI drafts, input gesture state, recorder, clock hacks for scripted runs. 37 includes. 22 files include it — 18 of them `.cpp` — which is the blast radius `incbudget` records for it. |
| `vehicle.h`/`vehicle.cpp` coupling | 200 `Game &` parameters across `src/*.cpp` | Free functions reach into the whole aggregate. Blast radius of a field is the program. |
| `physics.cpp` | global `PhysicsEngine *physics` (line 22) | The engine is a class, but the process owns exactly one via free functions. |
| `tick.cpp` | 2,028 lines, 130 `printf`/`fprintf` calls, `SDL_GetTicks` | Sim tick reads the wall clock and writes stdout mid-step; `Game` carries `sim_steps_left >= 0` branches (`schedClockMs`, `logClockMs`, `smoothingDt`) to make scripted runs reproducible. |

Other mass: `system.cpp` 3,345, `game.cpp` 2,999, `shipdef.cpp` 2,845,
`terragen.h` 2,498, `save.cpp` 1,921, `render.cpp` 1,870, `staging.cpp` 1,710,
`save.h` 1,705. Some of that is legitimate data tables; some is accretion.

**What already works in our favour:**
- `docs/include-budget.json` + `make incbudget` already ratchet header blast radius (#1467):
  152 headers tracked at `97f36019`. Worth knowing what the number is for — `angmath.h` is
  36, wider than `staging.h` at 30 and `vehicle.h` at 29, and that is fine for a math
  header. Blast radius is a cost, not a verdict. `water.h` is not tracked at all.
- `docs/*.md` already carry design history and "the one spelling of X" laws
  (`dragAtm` #552, `formatAlphaDeg` #1058, `acosUnit` #622, `groundTemperature`).
- Issue refs in code are abundant (684 distinct `#NNNN` in `src/`), so intent is findable.
- `utils/ci_lint.py`, `utils/incgraph.py`, `utils/headercost.py`, 70 unit tests,
  778 e2e cases: the beach has lifeguards.

---

## 2 · What good looks like here (proposals, revocable)

One pattern, already proved by the good headers:

1. **Law** — a free function over plain data, in a header, no globals, no I/O, no
   clocks, one `tests/` case, one sentence in `docs/<area>.md`. "The one spelling of X."
   Sim and readout call the same function; nobody re-derives it.
2. **State** — a plain struct that owns its data, next to the code that owns its
   invariants. Fields stay private to the shape that uses them.
3. **Wiring** — thin orchestration: collect input, call laws, update state, hand off.
   Wiring is allowed to be boring; that's the point.

Rules for **new** code (existing code is grandfathered; migrate on touch):

- **New code never takes `Game&`.** Take the slices you need (`UiState&`, `World&`,
  `Camera&`, `Recorder&`). If it's three things, the signature says three things.
- **No ambient time, input, or stdout in sim code.** `dt`, tick index, and inputs
  are arguments; logs go through a sink the caller supplies. (See Prize P1/P2.)
- **A new law is a header + a test**, not a method on a big class.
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

---

## 3 · The module map (as it is, not as it should be)

| Layer | Lives in | Depends on | Does not reach (measured unless marked *intent*) |
| --- | --- | --- | --- |
| Laws (pure) | `orbit.h drag.h atmo.h water.h groundtemp.h equirect.h rcs.h calendar.h solar.h insolation.h transfer.h angmath.h inlinevec.h ...` | std + glm — not "glm only": `atmo.h` pulls `<string>/<vector>/<limits>`, `transfer.h` and `inlinevec.h` pull containers too | `game.h`, SDL, imgui, Bullet: 0 hits across all fourteen |
| World & sim | `constants.h body.* frame.* terrain.* terragen.h system.* physics.* vehicle.* tick.* staging.*` | laws | No `gameui*` in any of them (measured). But `body.*`, `physics.*`, `terrain.cpp` and `system.cpp` include `mesh.h`/`shader.h`, so the clean sim/render split is *intent*, not shape |
| Gameplay / content | `shipdef.* save.* part.* science.* crew.* vab.* buildings.* eva.*` | world, laws | *intent* |
| Presentation | `render.* camera.* shader.* mesh.* gameui*.cpp ui.* uiwins.* events.* pick.* display.* postfx.* audio.*` | world, laws | — |
| Entry & wiring | `main.cpp cli.*` | everything | — |
| Tools & gates | `utils/`, `e2e/`, `tests/`, `docs/` | repo | — |

Enforcement today: `make incbudget` (header blast radius ratchet), `make lint`
(hygiene/size/cite), pre-commit comment length gate. The layer rules above are not
machine-checked; that's fine until P1 makes them worth checking.

---

## 4 · Prizes — capabilities to aim at

A prize is **not a refactor**. It is something the game (or its development) should
be able to do cheaply, which today's shape makes expensive or impossible. Each has a
first concrete step and a "done when" that leaves evidence — point an agent at a
prize, not at "beautify".

Suggested spine: **P1 + P2** unlock P3 and make P8 cheap; **P4** runs in parallel with
its own staff; **P6/P7/P9** are continuous and ride extract-on-touch; **P5** is content
work with a clear boundary. Let's pick at most one or two "active" prizes at a time.

### The shape behind five of this week's tickets

Five tickets from the 2026-12-20 pass are one shape wearing five faces: **a value or a
piece of state describes the world, and nothing records which world.** The consumer keeps
the value; the world moves under it; the disagreement surfaces far from its cause.

| ticket | what describes the world | how it drifts |
| --- | --- | --- |
| #1683 | a site's authored `lat_deg/lon_deg/height_m` | authored against one generator, flown on the next: `main_space_port`'s old row sits ~295 m below the datum, so the VAB pad was 287 m under the sea and the same 150 km ask silently billed 5.13 -> 6.21 km/s (#1681, two days to trace) |
| #1658 | the e2e fixture's site table | nothing loads those 15 rows, so a pad there can be underwater indefinitely |
| #1680 | the frozen fixture world | 64 paths (4 system files x 16) disagree with `res/`; 47 Earth beds fly an Earth the game no longer ships |
| #1678 | a deferred body's surfmap | the re-take lands ~9.5 s after the terrain build posts, and the log cannot tell post-build from attach |
| #1682 | the collider column under an arriving hull | `[groundseed]` takes over a built-enough column at t=21.6 s; 41 s later the hull is 10 m under the authored surface with no Bullet contact |

Not five unrelated tickets: the fix is one class. Stamp
world-derived values with the generation they came from (body seed/epoch + a `built`
flag), assert the stamp on read inside the body that owns it, and print the pair
(value, stamp) in the row that reports it, so a bed can assert the **stamps agree**
instead of pinning a value that a generator change will move. P1 is what makes build
order enforceable; the stamp makes the disagreement loud in the meantime, which is the
part that would have turned #1681 from a two-day hunt into one line of the boot log.

### P1 · `step(World, Inputs, dt)` — a headless sim kernel
- **What:** tick math runs over plain world state with no window, no imgui, no
  renderer, no global physics singleton; the main loop becomes an adapter that
  collects input, calls `step`, renders, drains output.
- **Unlocks:** sim tests running thousands of ticks in milliseconds (instead of
  778 e2e cases doing integration work); bots/AI iterations; replay/branching;
  faster debugging ("print the state at tick 4213" without booting GL).
- **First step (S):** make the physics world an owned object instead of
  `PhysicsEngine *physics` (`physics.cpp:22`) and have `tick()` stop calling
  `SDL_GetTicks()` (`tick.cpp:405`) and writing stdout directly (130 `printf`s).
  Route logs to a `Sink&`. Then write one `tests/` case that steps a parked ship
  N ticks with no `SDL_Init`.
- **Done when:** a unit test boots a minimal world and steps it without video/UI;
  `--sim-steps` and wall-clock runs call the same `step` body, differing only in who
  supplies `dt` and inputs.

### P2 · One clock, explicit input, replayable sessions
- **What:** time advances only via explicit delta; all control arrives as a timestamped
  input stream (the `--sim-press`/`--sim-mouse`/`--sim-mode` schedules are already
  this idea). The `sim_steps_left >= 0` branches in `Game` disappear.
- **Unlocks:** record a session (input stream + seed + dt) and replay it to the
  same state; session-driven bug reports; rewind/branch on top of P1 snapshots;
  e2e without wall-clock flake.
- **First step (M):** define `SimInput` (tick + key/mouse/UI action) and a
  `Clock`; have the existing scripted path and live SDL path both produce it.
- **Done when:** a recorded pad-to-orbit segment replays to an identical state hash
  (ties to P3's hash).

### P3 · World state that can be saved, hashed, and cloned
- **What:** save/load is owned per module (each state struct knows its own
  serialize + derived/ephemeral classification), not one bespoke serializer spread over
  `save.cpp` + `save.h` (3,626 lines together) that has to be told about every new field.
- **Unlocks:** reliable mid-flight save, quicksave/rewind checkpoints, determinism
  assertions ("two runs, same hash"), catching "field added, forgot to save" at test
  time rather than in a player report.
- **First step (M):** classify `Game`'s and `Vehicle`'s fields into world state vs
  derived vs presentation; pick one slice (e.g. fuel/consumables or recorder) and
  give it `save/load/hash`; add a roundtrip test for that slice.
- **Done when:** a save mid-flight reloads to the same state hash, and adding a
  persisted field touches **only** its own module's struct and test — the central pair
  stops growing. Careful not to over-claim the rest: today's bespoke serializer *already*
  fails when a persisted field has no save path, so "it fails on a missing field" is not
  the prize. The prize is where that failure surfaces and who has to edit what.

### P4 · `Vehicle` = PartTree + Subsystems + RigidBody
- **What:** parts declare capabilities; subsystems (fuel, power, thermal, crew,
  attitude, staging) are small structs + laws that consume them; `Vehicle` becomes
  wiring. `staging.h` is the closest thing we have to this shape — a law header over
  small structs like `StageRow`/`StagingSeed` — but its logic sits in a 1,710-line `staging.cpp`,
  so copy the header's shape, not the pair.
- **Unlocks:** new resources/systems (batteries, monoprop, heat, life support) without
  editing a 10k-line file; many-vessel simulation at scale; balance via data;
  headless simulation of fleets (performance is a stated project priority).
- **First step (S/M):** lift the spawn half out of `vehicle.cpp:257-1327` (scenario
  tables, named-point floors, deck placement, `spawn_vehicle` at 637-1081) into
  `spawn_bed.h` + tests — pure motion, and immediately testable, because a spawn bed is
  geometry over (site, ground sample, deck) and nothing else. Do **not** start at line 37:
  `build_ship_structure`/`build_ship` (44-237) own the Bullet compound shape and are a
  different slice with a different test. Then move the fuel/solar/power fields behind one
  subsystem struct.
- **Done when:** a new consumable's state, law and test live in one subsystem unit, and
  adding it touches that unit + `res/data/` + one registration line — not
  `vehicle.h`'s member list. Honest caveat: fuel already works this way (its drain law
  is in `staging.h`), so "changing a drain law touches one file" is not by itself proof;
  the test is the **new** resource not needing `vehicle.h`.

### P5 · Content is validated data
- **What:** one schema + validator per content kind (parts, systems, ships, sites);
  loaders produce typed structs with precise errors; no hand-rolled partial parsing
  scattered across `shipdef.cpp` / `save.cpp` / loaders.
- **Unlocks:** content iteration and modding; a malformed part cannot reach physics
  or half-load a system; fewer "read here, saved there" drifts.
- **First step (S):** inventory which code reads which part fields; write a single
  validator that loads `res/data/parts.json` and names file + field on failure.
- **Done when:** a deliberately broken part file fails at load with a precise
  message, and adding a part field touches schema + one reader.

### P6 · Every law has one spelling, shared by sim and readouts
- **What:** complete the "one spelling of X" idiom into a rule: HUD readouts call the
  same pure function as the sim; no formula or constant re-derived in `gameui*`.
- **Unlocks:** HUD and physics can't disagree; balance/accuracy changes land once;
  `docs/<area>.md` law lists become a 1:1 index; agents can add laws safely.
- **First step (S):** grep `gameui*.cpp` for physics math (gravity, drag, orbital
  elements, units) and replace one instance with the existing header function.
- **Done when:** no physics formula/constant exists in `gameui*` outside shared
  laws; every law named in `docs/*.md` has one header and one test.

### P7 · UI windows as separate units with owned state
- **What:** each window is its own draw function/TU (the `gameui_map/vab/instruments/
  atlas/menus` files are already this), its placement/visibility/draft state in a
  `UiState` slice, not on `Game`. `drawUIReadouts` dissolves into per-window TUs.
- **Unlocks:** changing one window is bounded; UI state can be saved/restored;
  layout tweaks don't touch sim state; `--ui-list`/`--ui-click` stays the test contract.
- **First step (S):** split `drawUIReadouts` along its existing window seams (top bar,
  porkchop, systems, …) — pure code motion, one window per commit — and replace the
  ~50 member aliases at its top with a `Hud`/`UiState` slice.
- **Done when:** `gameui.cpp` is wiring; no HUD window reads `Game` directly; a
  window's state lives with its draw unit.

### P8 · Beds assert invariants, not surveyed ground
- **What:** e2e cases stop pinning absolute world geometry where they mean to pin a
  behavior. Boot-time derivations live once (as `docs/sites.md` already argues);
  each bed asserts its own delta/invariant/tolerance. Logic assertions migrate to
  fast unit tests once P1 makes that possible.
- **Unlocks:** a deliberate terrain/law change reddens a bounded set of beds whose
  failure names the invariant; less re-pin churn. Measured, not vibes: one world change
  cost a full day of bed repair — 641/770 green at the batch tip, 757/772 after the
  pass (`reports/terrainfallout2026_12_20/`); faster review.
- **First step (M):** classify a sample of recently re-pinned beds into "absolute
  fact" vs "behavior" and add a derivation hook (or survey fixture) for one site.
- **Done when:** one deliberate constant change reddens only the beds that assert
  that invariant, and their messages say which.

### P9 · A printed row is an API, and it needs a named reader
- **What:** the tagged rows are this project's observability layer — `[ascent] [water]
  [waterpart] [lost] [bedpad] [ground] [groundseed] [dockhud] [crew] [terrain]` …
  **125 distinct tags are printed from `src/`; `e2e/run.py` registers 61 row parsers
  covering 56 tags, so 69 printed rows have no reader any bed can assert through** (67
  have no regex in the runner at all). Method matters for these three numbers: grepping
  `run.py` for `\[tag` reports 58, because it counts `FORBID`/`EXPECT` patterns as
  readers and misses multi-line parser definitions. The figures above walk `ROW_PARSERS`
  itself (recipe in §6). A row with no registered parser is a number nobody can assert
  on; a row whose meaning lives only in the C++ is a number people misread.
- **Unlocks:** the failure mode we actually hit becomes a one-line read. #1681's
  1.1 km/s swing took two days and a `--water-log` re-run to land on one site row:
  `[bedpad]` prints `deck_m` but never `ground_asl`, so the pad's own ground height
  appeared nowhere in any log. And `[mapfit]` — unparsed — printed `fit 600000` for two
  days while I read it as a heightmap measure; it is `max(body radius, apoapsis_r)`
  (`fitMapView()`), i.e. a spawn-altitude symptom. Only the source knew.
- **First step (S):** `python3 utils/rowcensus.py --list` names the 69. Make the pattern
  that closed #1666 the rule — the commit that lands a debug answer also lands its
  `ROW_PARSERS` entry, a `--self-test` plant, and a bed that reads it (that is `dce085a3`
  + `a23f0634`: `[waterpart]` rows, `WATERPART_RE`, a plant, two beds, same commit).
  Concretely for #1683: `[bedpad]` gains `ground_asl=` and `wet=`, parsed, so a pad that
  moves under the sea reddens at boot.
- **Done when:** every tag printed during boot or a sim tick has a regex in the runner
  and a plant in `--self-test` — i.e. `utils/rowcensus.py --strict` exits 0 — and a new
  law's number without a row is refused in review instead of being discovered by the next
  person to debug it.

---

## 5 · Doing it without a big bang

- **Standing policy:** extract-on-touch (already how much of this repo evolved).
  No dedicated mega-refactor commits; feature commits pay their region's tax.
- **Ratchet, don't admonish:** `incbudget` is the model — a checked file records the
  current ceiling and any growth is an explicit decision. Good candidates later:
  `Game&` parameter count, largest-file sizes, headless test count.
- **Pure motion commits** first; behavior changes separate; comments move with code;
  a moved law's doc sentence is updated in the same commit.
- **Pick prizes deliberately:** one active spine prize + whatever extract-on-touch
  happens to open. Write a one-line issue per prize when it becomes active.

---

## 6 · Reflection / habits

- **Re-derive the snapshot:** `wc -l src/* | sort -n | tail`, `python3
  utils/incgraph.py blast`, `grep -c 'Game &' src/*.cpp`, `ls tests/*.cpp | wc -l`,
  `find e2e/cases -name '*.txt' | wc -l`.
- **Row census (P9's figures):** `python3 utils/rowcensus.py` — printed tags in `src/`
  against the registry in `e2e/run.py` (125 / 61 parsers covering 56 / 69 unread at
  `97f36019`). Add `--list` for the tag names, `--strict` to turn the gap into an exit
  code. Grepping `run.py` for `\[tag` instead gives 58, and slicing the registry by hand
  gives 30 — wrong in opposite directions, which is why the util walks the AST.
- **Window census (#1643's figures):** `python3 utils/windowcensus.py` — which CHECKs
  sample a time window (`3870 CHECKs, 214 window aggregates in 82 files; 29 bounded, 185
  open-ended; 15 of the 29 sit on beds that name no `--sim-steps`) and how narrow each
  one is. It imports the runner's own detector, so the census cannot drift from the rule
  that reddens. `--narrow S` is the gate form and fails today by design: the tightest
  window in the tree is 0.20 s.
- **A map that lies is worse than no map** (docs tradition): if you move a file or
  kill a symbol named here, update the sentence in the same commit.
- **What this doc would have saved:** surveying the tree for the first time took
  exploratory greps; a module map + prize list makes "what's next" a menu instead of
  a vibe.

## 7 · Open decisions (for us, not an agent)

All six are tracked as **#1685**; answer it there rather than by starting work here.

1. Do we adopt "new code never takes `Game&`" as a hard rule now?
2. Keep laws flat in `src/` or gather under `src/laws/`? (incgraph paths churn if moved.)
3. Soft size targets: state them in QWEN.md, or leave in this doc only?
4. Which prize first — P1 (`step()`) or P7 (`drawUIReadouts` split, low-risk proof)?
5. P9's gap by habit or by gate: the runner already reddens a *named* tag whose shape
   it cannot read (#408). Do we also want a battery-wide census — "printed in this run,
   read by nothing" as a `#note` line, non-reddening — so the 69 unread tags shrink on
   their own, or is that noise worth paying for? `utils/rowcensus.py --strict` is the
   gate in miniature; it fails today, by design.
6. Does the world-generation stamp (§4, before P1) live on `TerrainBody` only, or on
   every world-derived struct (`AirFacts`, site decks, surfmap)? The narrow version pins
   the tickets we have; the broad one is the one that stays useful.

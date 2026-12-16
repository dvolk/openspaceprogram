# E2E cases

`e2e/INDEX.md` is the map: one row per case with its claim and kind. Read that
before the case files, and regenerate it after editing a case
(`python3 e2e/index.py`; `--check` fails if it is stale).

## Layout

Cases live under a subject directory: `flight/`, `crew/`, `science/`, `vab/`,
`save/`, `ui/`, `render/`, `harness/`. Selectors match the case name, the
filename and the relative path:

```
python3 e2e/run.py 172              # one case by number
python3 e2e/run.py save/172         # one case by path
python3 e2e/run.py 172 177 262      # several at once
python3 e2e/run.py                  # the whole battery (make e2e-all)
```

A selector that matches no case refuses the run and names it, even when the
others matched (#1061).

The whole battery is slow (a few hundred cases at `--jobs 6` is ~ten minutes),
so it belongs to `make release`, not to a working loop; nothing caps or paces a
run -- how much e2e a change deserves is the caller's judgement.
`--kind` filters a selection (e.g. `172 177 --kind invariant`); it is not a way
to name the whole suite. Prefer the unit tests for anything whose claim is pure
logic.

Worker count is a measurement, not taste. On a 16-core box (full battery,
2026-12-08, #1475): `--jobs 16` gave 650/704, with 41 names red in both of the
jobs-16 runs; those same names re-run at `--jobs 3` gave 67/67; `--jobs 6` gave
692/704. The red families were all wall-clock ones (`refused UI actions`, a
missing `[science]` row), so a wide sweep on a busy box reports failures the
tree does not have.

What the runner does about it: it samples the box while it runs, and after a
parallel sweep it re-runs every red alone at `--jobs 1` (up to 12 of them) and
splits them into `red alone (tree-shaped; chase these)` and
`green alone (box-shaped)`. That split also lands in the sweep's `summary.json`
under `alone` and at the end of its `summary.txt`; a red the 12-cap left
unexamined is named as unexamined, never counted as a pass. Read a red from a
wide sweep as a hypothesis and the `red alone` list as the work.

A case the runner itself could not grade -- the file did not parse, or the runner
raised -- prints `RUNNER ERROR` instead of `FAIL`, and `summary.json` counts it
under `runner_errors` rather than `failed`, so a sweep's red count means "the
game said no that many times". Its diag names the frame that raised and, for an
`OSError`, the path it was denied. Those cases join the serial re-run, and the
cap counts game boots: a re-run that raises before the game starts is free and
eats none of the 12, while one that boots and then raises pays for it. Alone is
the only place that family has ever reproduced (#1539). `history.csv` keeps its
12 columns and its `failed` there does include the drops -- a sweep that lost
cases is not a clean run -- so read the split, and `runner_errors`, from
`summary.json`.

## The e2e world (#1542)

Every case flies the same e2e world -- `e2e/fixtures/world/res/` (systems, data,
ships), a snapshot of the shipped tree -- so tuning `res/` (wind defs, part
stats, hull `body_lift`) cannot redden the bed. There is no per-case mode: the
runner injects `--res-overlay e2e/fixtures/world` into every case. The game's
one asset resolver (`src/resdir.h`) checks the overlay first for every `res/...`
path, files AND directory listings, and falls back to the real tree for
everything the overlay does not carry (meshes, textures, shaders, audio). Cases
keep spelling their paths `res/...`; save defPaths, the VAB picker and
`world_buildings_files` site tables resolve through the same function, so they
fly the e2e world too.

The rule: **edit `res/` freely; if a test needs new content, add it to the e2e
tree.** The tree is a snapshot, not a fork -- never sync it with live content
wholesale, only extend it when a case needs new semantics. A `res/` path that
exists only in the e2e tree passes the case path check.

A snapshot that must not be synced wholesale still goes stale, and staleness is
only safe while it is legible. Every run prints one line -- `world fixture: N
disagreeing path(s) behind res/systems` -- and `python3 utils/fixture_drift.py`
names the bodies and the keys (`Earth.surface.palette_lat`, six ksp_system bodies
missing `surface.atmosphere.wind_gen`, ...). It exits 0 on drift, because drift is
the design; it exits nonzero only on an overlay hole, where a shipped system file
has no fixture counterpart and the case silently flies the live world while its
author believes it flies the frozen one. `--refresh` copies the shipped world in,
which is an act to take on purpose and in its own commit: cases that quote the
frozen figures (the wind rows of `flight/688`, say) will redden behind it and get
re-pinned together with the refresh. Until someone does, a look pin's header names
which planet its numbers came from -- see `render/1506-a`, whose Earth predates
#1584 and #1599.

Content correctness is NOT an e2e concern -- it lives in `make test`, cheaper
and at the source: the generators' `--check` (`gen_parts.py --check --strict`,
`gen_systems.py --check`, `make_solar_system.py --check`, `check_atmo_band.py`,
`ground_model.py`, `sun/suncheck.py`, `sci_dist.py --check`) pin the content
against the rules that author it, and the C++ loader tests prove it loads
(`test_skybox` load_system's every system incl. its site tables; `test_shipload`
loads the live parts catalog and every shipped ship; `test_buildings`,
`test_roster`, `test_science` load their catalogs). An e2e case pins BEHAVIOR on
the e2e world, not the content's figures. A new content feature needs a case
when it lands, or the bed never exercises it.

## Getting somewhere through the UI, not a flag

Where a player route exists, a case takes it. Two routes cover the save and the
editor:

- **A saved game.** Game Debug (F1) ticks the e2e fixture root; the Load sheet
  picks the "fixtures" game; row + Load call the same `load_game()` that
  `--load` did. A load starts PAUSED, so the preamble presses PERIOD (WarpUp)
  once per decade of the warp the case used to pass as `--time-accel`.
  `e2e/convert_load_to_ui.py` writes this preamble.
- **The VAB.** Title Menu -> New Game -> Start, then the `4` key; Game Debug
  turns on dev vehicles, which puts the `e2e/vehicles` defs in the Load picker;
  row + Load call the same `vabLoad()`. `e2e/convert_vab_to_ui.py` writes it.

Both shift the scripted events later (setup lands at 2-6 s, not at boot), grow
`--timeout` to match, and add `FORBID FAILED`: a route is 4-10 clicks, and a
dead click should name itself instead of surfacing as a missing assertion later.

Fixtures live in `e2e/fixtures/` (saves, rosters, start-ship lists) and
`e2e/vehicles/` (ship defs the picker lists). Game Debug's two switches are the
only way those trees reach the game, and both grey out when the tree is absent.

Boot flags that have no player route yet are still here (`--startship`,
`--kerbals`, `--system`, `--dev-scenarios`); see the open issues for which ones
are next.

## What a case asserts

Every case declares both, and `run.py` refuses to load one without them:

```
NAME    dock
CLAIM   Two ports in range mate into one vessel and the absorbed hull leaves the world once.
KIND    invariant
```

`KIND` is the weight of the evidence, not a topic:

- `invariant` -- a behaviour or player route the game must keep
- `golden` -- tuned numbers or a content table; update deliberately when tuning
- `harness` -- CLI/test-engine plumbing, not game spec
- `canary` -- only proves the thing boots

Do not read an `EXPECT` string as a requirement on its own. The claim says what
the case is for; a `golden` case's numbers are the current tuning, not a law.

A path a case names is checked before the run: every `e2e/...` or `res/...`
string in ARGS, SEED, or EXPECT/FORBID/CHECK text has to exist in the repo, so
a moved fixture fails with its own path named. A case pinning a refusal of a
path that must NOT exist opts out with a `# missing-ok: <path>` line (case 89,
the only one). `make test` runs `index.py --check`, so a stale path fails on
the commit that introduces it.

A `CHECK` is ONE expression: `CHECK cond, "why"` parses to a tuple and a
non-empty tuple is always true, so run.py refuses that shape -- and bare
list/set/dict literals and unparseable CHECKs -- at case-parse time, not after
booting the game (#650; `--self-test` pins the rules, `make test` runs it).
Truthiness is unchanged: `CHECK re.search(...)` answers with a Match, not a
bool, and 58 shipped CHECKs rely on that.

GL errors and crash strings (`Segmentation`, `Assertion`, `terminate called`,
shader compile/link failures) are forbidden in every case, so do not repeat
them in `FORBID`. `error:` is not default: a clean boot refusal prints it on
purpose. `NOGLCHECK` turns the GL drains off for a case whose subject is frame
timing.

## Driving the UI in a case

The case format (NAME/ARGS/EXPECT/CHECK/...) is documented in `run.py`'s
docstring; this section covers the easy-to-get-wrong part: clicking the game's
own widgets instead of using a headless hook.

Discover the address first. `--ui-list MS` prints every clickable item as
`window="..." label="..." rect=... [clipped] [cut] [disabled] [text]`, and
`--ui-click MS,"Window/Label"` matches that pair exactly, imgui's `##`
disambiguator included. `clipped` means nothing of the item is visible; `cut` means
it is wider than the window holding it, which is the failure mode a wide row in a
narrow window has (#1394). A path that guesses at a label fails with `not found`; a
path that matches two items fails as `ambiguous`. `--ui-list` is the source of truth,
not the source code. Repeat the flag for a dump at each time given: a case that
toggles something wants one dump on each side of the click, or it is only proving the
after picture (#649).

`--ui-scroll MS,TARGET,NOTCHES` turns the wheel (NOTCHES > 0 scrolls up, < 0 down).
TARGET uses the same address with one twist: a slash-free name reads as the WINDOW of
that name when that window can actually scroll, and as a row otherwise, while `Name/`
demands the window reading even where a row wears the same name (#1422). A slash-free
name that matches BOTH prints `ambiguous` rather than guessing. Scroll the popup
window itself when a combo's list is longer than its fold: rows below the fold have no
label until they are scrolled into view.

A long job's in-between state is reachable: `--hold-jobs FROM_MS,TO_MS` skips
`JobRunner::poll()` inside a span on the same schedule clock `--ui-click` uses.
The worker still runs; only the main-thread continuation waits, so a window
keeps drawing the PREVIOUS result while the state already describes the new
request. The gap is ~100 ms for a 64x32 surface map (150-550 ms at
`--surfmap-n 1024`) -- too short to time a dump into (#748).

Three things the flag does NOT do: the span is evaluated once per frame, so a
span narrower than a frame silently no-ops (make spans wide and CHECK the
`[holdjobs]` lines, which print at both ends with the clock they fired on); a
job's log rows keep printing from the WORKER during the hold (`[surfmap]`
appears mid-span, which 748 depends on); and if the run ends or a system swap
aborts inside the span, pending continuations are dropped and no `released`
line prints.

Readout rows drawn with `uiText()` (src/uiinput.h) print too, marked ` text`:
the label is the line as the player reads it, value included, so a case can
assert what is ON screen, not only what a log printed (#601). A ` text` row is
never a click or scroll target -- aiming at one reports `not found`. Plain
`ImGui::Text` rows reach neither, which is why `--atlas-dump`/`--staff-dump`
still exist.

A click presses in one frame and releases in the next, so a click can never be
same-frame with a hook phase. That is the only reason a hook still exists in a
UI-driven case: 244 needs a detach and a launch in one frame, 243 needs a scan
between two passes, 237 needs a plan the UI refuses to build.

For a 3D pick, `--ui-focus MS,PART_ID` parks the cursor on a pixel whose real
raycast lands on that part, and `--sim-mouse MS,0,CUR,CUR,BTN` clicks there; a
fixed pixel picks whatever is under it. The aim prints `[uifocus] ... -> x,y`
or `FAILED <why>`, so every such case carries `FORBID FAILED`. In the VAB, RMB
there opens the part window, whose title is the catalog label with the build id
as suffix -- `Capsule (3m)##capsule_r1.5h3_1/Seat 1##s0`, not a name you can
invent.

A greyed-out row is an assertion, not a mistake: `--ui-click` refuses a
disabled widget and the refusal line is what the case EXPECTs (236, 237). Pin
WHICH refusal -- there is one at aim time and one at release (`FAILED disabled
at release`, uiinput.cpp:185), and the release wording contains the aim-time
substring, so forbid the other one.

An open combo owns the mouse: a refused row does not close the dropdown, so the
next click hits the popup's scrim and reports `MISMATCH nothing was hovered at
release`. Picking a row is the only way out -- click `##Combo_00/Empty` (236,
237). Nothing else closes it: Escape is bound to a scene action and imgui's
keyboard nav is never enabled.

## A long scripted flight does not need pixels

`--sim-steps` runs one logic tick per frame, so a case asking for 3000 steps
draws 3000 frames. Measured (flight/490): a frame costs 3.08 ms, of which the
logic is 0.097 ms -- the picture nobody looks at is 94% of the work.

`--no-paint` skips the 3D paint pass and nothing else: the tick, the state pass
(camera re-pose, the terrain LOD that owns the ground's collision bodies, the
`g.hud.view` snapshot the UI reads) and the imgui pass still run every frame.
The frame drops to 0.12 ms (3000 steps: 1.9 s vs 9.7 s wall) and the `[drag]`
rows come out byte for byte what a painted run writes. A frame that asks for a
screenshot paints anyway, so F12 still photographs the world.

Add it to a case whose assertions parse logs (`--drag-log`, `--orbit-log`,
`--ascent-log`) or read `--ui-list` rows. Leave it off anything whose subject is
the picture, the frame cadence (`--perf`, `--pose-jitter`) or a shot;
`harness/343-screenshot` and `harness/666-no-paint-costs-pixels-only` are the
two sides of that line.

`--perf` prints one `[perf]` row per window (`--perf-interval`, default 1 s) and
a summary at exit (#676), parsed into `perf`. They are wall-clock readings off
whatever box is free, so a case may assert their SHAPE -- the six phases sum to
`work`, render's five halves sum to `render`, `paint` is 0 under `--no-paint`
-- and never a cost; a timing CHECK would be flaky.

## `--pin-steps` moves a case's presses to the step clock, and four rules follow

`python3 e2e/run.py --pin-steps` sizes every scripted case's `--sim-steps` from its own
`--timeout x --time-accel x 60 Hz`, so a press lands on the same sim tick whatever the box is
doing (#1475, #1483). It is a lever, not a default -- the pinned world is a different run --
but it is worth chasing: the first full census measured 602/725 green in 1340 s against
2190 s unpinned. Three things have to hold for a case to pin cleanly, and each has a line in
the case's `#note pin-steps:` diagnostic when it does not.

* **Its end witness has to be the pinned one.** A case that ends with
  `EXPECT Timeout reached (N.` is saying "my script ran to the end of its budget". A pinned
  run stops at the budget and prints `Sim steps reached (N frames); the sim advanced S s`,
  so the runner accepts that line for that EXPECT -- only for a case it pinned, and only when
  the wall timeout did not fire first.
* **It cannot cap its own frame rate.** `--frame-cap 30` draws at most 30 frames per second
  of wall clock, so a 19 s `--timeout` stops the run near frame 570 -- short of the
  1140-frame budget -- and every scripted event after 9.5 s of sim never fires. The game
  prints it: `568 of 1140 scripted frames never ran: --timeout is wall clock`. `pin_steps()`
  refuses those cases, because frame pacing is exactly what pinning takes away.
* **Its rows have to come from something that lands.** `[hsi]`, `[dockwin]` and the
  part-window publishes ride a 2 Hz cadence gated on `Game::logClockMs()` (wall ms live,
  scripted ticks under `--sim-steps`) rather than `ImGui::GetTime()`, which would release a
  quarter of the rows in a compressed run. And a background job -- the surface-map bake, the
  porkchop grid -- runs on a worker thread, so 8 s of sim in 2 s of wall cuts it off mid-bake
  and the bed reads nothing at all. For a pinned case whose flags imply one (`--surfmap-log`,
  `--porkchop-log`) the runner passes `--jobs-sync`, which runs job bodies on the calling
  thread; `--terrain-sync` has done the same for collision patches since #475, for the same
  reason (#1262).
* **A row window's edges have to sit between both clocks' grids.** A periodic sampler
  inherits the loop's phase, so live rows print at `t = x.1 / x.6` while a pinned run prints
  them at `x.0 / x.5`. `7.5 < t < 8.1` picks 7.6 live and 8.0 pinned; `8.1 < t < 8.6` picks
  nothing at all live, since the next row is 8.7. Put each edge in a gap -- `6.7`, `7.3`,
  `7.8` -- and let the last window run to the end of the script rather than closing it at a
  grid value. `crew/1073-e-ladder-kick` is the reference shape.

## A trace is a file, so the harness reads it

`--record` writes one flight recorder trace per run: `#rec v1 channels=<list>`,
then one `[rec] t=… key=value …` row per `--record-interval` (#662). A CHECK's
`__builtins__` are empty, so a case cannot open that file -- the harness parses
every `flights/*.log` in the case's scratch `--data-dir` into `rec`, one dict per
row with dashed columns as None, and sweeps that directory before each case:
last run's rows are not this run's evidence.

The parse is generic (a row's keys are the header's channel list), so a new
channel needs no harness change. `harness/662-record-trace-agrees-with-the-log`
compares the trace against the `[drag]` rows tick for tick: "the recorder
computes nothing" is a tested claim.

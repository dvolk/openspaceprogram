# Terrain and water fallout: the test repair pass

Snapshot of 2026-12-20, taken at the end of an unattended pass whose job was to repair the tests
and e2e fallout from the 23 terrain + water commits (through `b1930a8d`), and to review what had
gone in without one. Everything below was measured on this box (16 cores, chronically loaded) with
`SDL_VIDEODRIVER=offscreen`.

## Where the battery stands

| run | command | result |
|---|---|---|
| before the repair, at `b1930a8d` | `python3 e2e/run.py` | **642/770** passed, 7 known-red |
| after the fixture-world refresh (`fe79feb3`) | `python3 e2e/run.py` | **631/770**, 7 known-red |
| after this pass | `python3 e2e/run.py --jobs 2` | **757/772** passed, 7 known-red, 8 red |
| those 8, re-run at `--jobs 1` (#1475) | runner's serial pass | 5 green alone (box-shaped), 2 tree-shaped |
| the 2 tree-shaped, later tonight (`fa87e290`) | | `900 sas-normal-with-no-plane-refuses`, `960 atmospheric-ascent-gets-out-of-the-air` pass |

The case count moved 770 -> 772 because two beds were added during the pass (`flight/1666-a`,
`1666-b` for #1666's water claims). So: **121 reds became 8, of which 5 are load flakes and the
2 real ones are now closed.**

Supporting log: `full_sweep_2026_12_20.log` (this directory), copied from `tmp/full_sweep_1825.log`.
Its own header records the box state: `8 failure(s) with 2 worker(s) on 16 core(s), load avg
peaked at 18.6 (peak sample outside e2e: strata-host at ~1370% of a core)`.

`make test` after the pass: the first run reddened on its own hygiene gate -- a trailing space I left
at `e2e/cases/render/1607-a...:21` (`hygiene: 1 ... finding`, `make: *** [Makefile:928: lint] Error
1`). Stripped and re-run clean: **exit 0, 0 FAIL lines** (`tmp/mt_final2.log`; `check_ship_skin: 25
attach rows outside 2 cm -- see #153` is the expected caveat, not a red).

## What the batch actually moved

Five distinct causes, in descending cost. None of them are the tests being sloppy; all of them are
the world changing under a bed that quoted the world.

1. **Authored deck heights.** #1655 re-surveyed every launch site, and a deck's `height_m` is not
   decoration: it enters `deckPitchLimit()` (src/render.cpp:415), so the camera's pitch stop, the
   map-fit floor, the recorder's rest altitude and the legged hop's catch all moved with it.
   `main_space_port` went from `height_m 8.62` to `1.75`, and its COM sits 4.97 m over the ground.
2. **Generated wind belts.** #1546 turned Kerbin's authored `surface.atmosphere.wind` column into
   latitude belts (`wind_gen: rhines`, amplitude `pow(0.10, j/nb)`). A bed that quoted the column
   verbatim now reads a fraction of it: at lat 46.34 the answer is `1/sqrt(10)` = 0.3162278 of the
   5 m/s datum column. Filed as **#1675**.
3. **The fixture world's Kerbin is a different planet.** Under the ridged generator the fixture's
   Kerbin tops out at 2966 m (was 4342) and its biome p95 cut sits at 1806 m (was 2791). The
   `--terrain-pal-lat` / `--terrain-pal-floor` dials are how the colour beds now state what they
   probe.
4. **Datum vs the mesh sea shell.** #1650 published a mesh sea; #1676 records that a hull whose
   collider job never lands falls through the authored ground and is caught by the shell at
   r = 599999.78 m -- 122 m *below* the ground table -- then flashes `kind=splash` at 175 m/s.
5. **Clock phase.** The sim's start epoch, and the fact that a scripted mouse/keypress clock is not
   phase-locked to the log's row clock (row gaps ~0.25 s, up to 0.35 s; the hub's clock sits at t=0
   and its rows are wall-cadenced ~2.6 s apart). Time-windowed CHECKs rot; value-selected windows
   with row-count guards (#653's vacuity trap) do not.

## The anchors that now hold

Every number here came off a run, and each bed's header names the mutation that would redden it.

| family | measured today | bed |
|---|---|---|
| camera pitch stop over the re-surveyed deck | `hi = +0.40779 rad` at a 10 m stop, `+0.24292` at 16.5, `+0.14642` at 27.2; `camh = -4.0` | 08, 176, 876, 1301-d |
| legged hop catch follows the deck | max `\|w\|` 1.01880 at `height_m 1.75` vs 0.69180 at 8.62; max gap 3.602 vs 10.472; a dead damper (`leg_damp 0`) reads 0.85730 -- *under* the shipped tripwire, which inverts the old pin (#1677) | 1266-a, 1266-b |
| generated belt amplitude | 1.000000 at lat -12.85, 0.3162278 at lat 46.4; column 5 m/s at datum -> 40 m/s at 11205.4 m | 395, 560, 693, 718-a, 1321-a |
| recorder readout | pin row `t=22.95 alt_asl=27.3326 q=15.7737 aoa=89.9794` | 990 |
| pad lit verdict through a dusk | `lit=1` at elev +1.70 deg (t=19191.7) -> `lit=0` at +0.05; horizon dip of a high pad: `mountain_pad` lit at -1.32 deg on 2100 m (dip 4.8 deg), `equator_airstrip` at -0.35 on 8.2 m (dip 0.30) | 1479-a |
| temperature picture's ramp | painted min 185.45 K vs ramp floor 180.47 = `temp_ends[0] + relief[3]`; relief `-588, 4725, 0.00, -16.54`; hot end 0.09 K under | 745, and #1679 |
| Earth's peak row | 240.3 to 259.0 K at 6.6 km (was 6.5), still `swing - lapse x peak` | 724 |
| biome census and cursor probes | ocean 47.1 / lowlands 32.0 / midlands 8.2 / mountains 2.0 / desert 7.3 / polar 3.4 %; hover pixels (600,380) -> lat +75 lon 37.1 at 3.0 km polar, (950,450) -> lat +25 lon 287.1 at 565 m desert | 1607-a |
| day-frame ground luma | 26.35 (was 33.82); unoverlaid tree reads 24.07; controls `--terrain-skylight 0` -> 19.80 (ratio 0.1118), `--terrain-texture 0` -> 30.00 with sd 0.00 | 1506-b |
| deferred-body map re-take | held Mars root build posts at t=3.02 s, the corrected bake lands at t=12.6 s (`bake_ms` 1.5), so the wait is the heavy queue | 1637-a, #1678 |
| ascent cost | dv 5126.4 m/s (grav 1135.3, drag 1000.4, steer 742.3, 3 burns); wind column zeroed -> 5169.5; north_airstrip 5204, far_pad 5216 | 960, #1681 |

## Tickets this pass opened or moved

* Opened: **#1675** (generated belts vs beds quoting the column), **#1676** (mesh sea catches
  starred-collider hulls below the authored ground), **#1677** (the pad deck's authored height drives
  the legged hop's catch, with the 8.62/1.75 control table), **#1678** (map re-take ~9.5 s after the
  build posts), **#1679** (the temperature ramp colours a cold end no ground reaches), **#1680**
  (the fixture's Earth is still the pre-batch world: `ocean flat` vs `mesh`, no `octaves` /
  `detail_ridged` / `micro_*`, no `palette_lat`; 47 Earth beds fly it, so Earth's mesh sea has zero
  coverage), **#1681** (a 150 km autopilot ascent now bills over its bed's budget).
  Earlier in the pass: #1666-#1674 from the water/site reviews.
* Closed as duplicates: **#1661** superseded by #1659, **#1662** superseded by #1660.
* Commented with measurements: **#1262** (today's parallel-load split, five beds), **#1331** (the
  parked-stack runaway no longer reproduces at three pads: max `\|w\|` 0.000911 / 0.000866 /
  0.000224 against the old 0.544 ramp), **#1656** (the site hunt as a census of broad flat ground),
  **#1559** (the sea shell as the thing that catches a starved fall).
* Committed src work in the same pass: the surfmap priority fix (#1657), `azimuthFromEast()`'s fold
  widened to 0.5 deg, and two stale survey notes corrected (`docs/survey.md`'s `--size` claim, the
  `moho_pad` docstring that quoted a 125.9 m deck where kWant pins 449.8).

## What is deliberately still open

* **#1680** -- 47 Earth beds against a fixture Earth the game does not ship. Re-syncing it means
  re-measuring that whole set (pad decks, camera, sea) and adding an Earth mesh-sea bed. Estimated
  at a couple of hours of careful work; attempted now it would have left ~40 reds overnight, which
  is worse than the drift warning it silences.
* **#1262 / #1483** -- the wall-clock family. Five beds reddened at `--jobs 2` and came green alone.
  `--sim-steps` is the cure and is already applied where the band was tighter than the jitter
  (1275-b: 8 mm of spawn-settle sampling against a 5 cm band). The rest (a CdA readout, a ladder sink
  rate, a Flight Summary window that appears a frame late) want the same treatment or the click path
  from #790 / #629.
* **Prose rot, not red**: `flight/1133-a`, `288`, `165`, `render/870`, `flight/891` are green but
  their headers quote polar-pad figures from before the re-survey.
* **#1656** (blotchy continents) stays deferred by choice: it is an authored-dial change to the
  generator, and the fixture's 15 sites would have to be re-sited again after it.
* **#1677, #1678, #1679, #1681** need src decisions, not bed edits. None were attempted: the pass
  changed no src after #1657.

## How to reproduce

```
python3 e2e/index.py
python3 e2e/run.py --jobs 2                 # the battery; reds get re-run alone at the end (#1475)
python3 utils/fixture_drift.py              # the 97 -> 64 drifting paths question
python3 utils/outputaudit.py tmp/full_sweep_1825.log --strict
make test                                   # C++ suite
SDL_VIDEODRIVER=offscreen ./osp --res-overlay e2e/fixtures/world --timeout 45 \
  --startship solar_dusk,res/ships/solar_dusk.json,Kerbin,pad --pad-shadow-log --time-accel 500
```

One process-level note for whoever picks this up: the bed format punishes quoting the world
directly. Where a figure had to be pinned, the re-pin is relative (`alt_agl - deck height_m`,
`mass == last(coast rows)`, `pan keyed on the row not on t`) wherever a relative statement was
possible, and absolute only where the authored number *is* the claim.

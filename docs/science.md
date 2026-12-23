# Science: families, keys, storage, recovery, and the Atlas

Reference for agents getting oriented in the science system. Like
docs/terrain.md and docs/aero.md, this is a map of what the code does TODAY,
not a spec: dated decisions live here with their reasons, and a law that
changes must change its sentence here in the same commit. The situation
weights and base values quoted below are snapshots of
res/data/experiments.json and science.h's model — re-derive them, do not
trust the text.

Companion docs: docs/save.md §3 owns the `science_score` + `recovered` save
rows; docs/calendar.md owns the stamps the Lab prints; docs/crew.md-adjacent
material lives in docs/eva.md §2 (the roster owns who ran what). This doc
owns the experiment: its identity, its number, its storage, its score.

## 1 · Where everything lives

| Piece | Where | Notes |
|---|---|---|
| Value model + identity | `src/science.h` | header-only: `Experiment`, `Career`, `RecoverSummary`, `recoverMany`, `scoreOf`, `canHoldFinding`, the classifier. |
| Family table loader | `src/science.cpp` | `loadExperimentDefs` — strict, throws naming file + field. |
| The data | `res/data/experiments.json` | 4 families at writing: observation, materials study, barometer, thermometer. |
| The runners | `src/game.cpp` | `runSuitExperiment` / `runSeatExperiment` / `runPodExperiment`, `situationExperiment`; `endFlight` banks. |
| Storage law | `src/part.h`, `src/shipdef.h` | `ExpStorage`, `Part::experiments`, `experiment_storage` parsed from the def. |
| Lab + Atlas | `src/gameui_atlas.cpp` | `labEntries` rows, Atlas body/station/site rows, `--atlas-dump`. |
| Unit test | `tests/test_science.cpp` | the value model and identity, headless. |
| e2e | `e2e/cases/science/` (32 at writing) | INDEX.md "## science (32)". |

## 2 · Identity is a key; everything else is provenance

`Experiment::operator==` compares ONLY `type`, `body`, `situation`, and — where
the family is biome-specific IN that situation — `biome`. Everything else
(`ran_at`, `recovered_at`, `kerbal`, `ship`, `meas`) is provenance and equality
ignores it. The laws this buys:

- **A repeat of one key is the same finding**: `holdsExperiment`/`addExperiment`
  refuse exact duplicates, and recovery scores the (N+1)th bank of a key less
  (section 5). One observation held by N kerbals must bank ONCE — `recoverMany`
  dedups the loot by key first, or N crew is a farming exploit.
- **Biome is part of identity only where the table says so**:
  `biomeSpecificIn` per family per situation; an UNKNOWN family defaults to
  biome-specific and valid everywhere — "never silently merge findings".
- **The measurement is provenance** (#665): what an instrument read at the run.
  `meas.has` is NOT `pressure == 0`: vacuum IS 0 Pa (a barometer still prints
  0.0 kPa), while a family that measures nothing has no reading at all
  (#667: a vacuum thermometer dashes). Only a family the table says MEASURES
  carries a number — an observation happens in the air but nobody read a gauge.
  One spelling every reader prints (`formatMeasurement`/`measured`), SI only:
  log lines get parsed, and a second unit in a field is a parser's bad day.

The situation is one of five (`SciSituation`): Landed, FlyingLow, FlyingHigh,
LowOrbit, HighOrbit. The classifier is altitude-only (`situationFor`):
grounded wins (isGrounded has a tolerance, so a slow low hover reads Landed);
inside air, `kFlyingLowFrac` of the air top splits low/high; outside,
`orbitCutAlt` = near-body (rotating-frame) SoI edge + `kOrbitCutMargin`
splits orbit bands — the inertial sphere would make high orbit nearly
unreachable. `situationFromId` is PERMISSIVE (an old save's unknown id degrades
to LowOrbit) while the JSON loader's parse is STRICT — a typo in the table must
not silently become a band.

## 3 · The family table (res/data/experiments.json)

Loader rules (science.cpp), all throwing with the file and field named:

- `type` required, non-blank, unique.
- `base_value` required integer in 1..INT32_MAX (get<int> truncates, so the
  range check runs as long long first).
- `valid_in` required non-empty array of situation ids (an instrument that runs
  nowhere is a data bug); `biome_specific_in` optional, and every situation it
  lists must be in `valid_in`.
- `measures` optional, closed set `"" | "pressure" | "temperature"` (#665):
  the reader is a formatter, and a typo would silently print a finding with no
  number beside it.

At writing: observation (base 10, biome-specific landed..low orbit), materials
study (base 25, biome-specific landed..flying high), barometer and thermometer
(base 10, biome-specific landed+flying low, each measures one thing). The
table is data: rebalancing is a JSON edit plus a test re-pin, not a code change.

## 4 · Running and storing: the per-family ceiling

Three runners, one law (`runSuitExperiment` is the shared core; a seated kerbal
has no vehicle so its capsule is the pose; a pod's runner arrives as a name):

- `situationExperiment` builds the `Experiment` from the live pose: body,
  situation, biome, the runner's name, the ship ("": free EVA), and the
  Measurement when the family measures.
- `addExperiment` enforces the ceiling via `canHoldFinding` (pure, testable
  without a Part): **Instrument = its own family, 1; Courier = 1 per family;
  Container = unlimited per family; None = nothing**; and no exact duplicate
  anywhere in the path. The refusal toast names the TYPE ("the suit holds one
  of each -- store it first") because the cap is per-type, not per-biome.
- The run-time toast/printf pair lives in one place so the walking, seated and
  pod entries cannot drift; the `[science]` log line is the e2e oracle.

**The known jam (#1747, open)**: a successful recovery banks the sample but
leaves it aboard (`endFlight` clears the pockets only on the NOT-banked path,
where the wreck is what makes "not banked" true). The held sample is an exact
duplicate, so the next same-family run on ANY body is refused until the player
manually stores or drops it. The law above is today's code; #1747 owns the fix.

## 5 · Recovery and the value model

`Game::endFlight(v, fs, bankScience)` harvests every experiment aboard — hull
parts and each seat's suit — BEFORE the retire frees them, then
`recoverMany(science, findings, bodyMult, time)`:

- Dedup loot by key (section 2), stamp `recovered_at`, and bank through
  `Career::recover`: `(N+1)`th bank of a key scores `scoreOf(e, N, bodyWeight)`.
- `scoreOf` = `baseValue * situationWeight * bodyWeight`, floored at 1, then
  halved per repeat while > 1. `situationWeight`: 1.0 landed, 1.1 flying low,
  1.2 flying high, 1.25 low orbit, 1.5 high orbit. `bodyWeight` = the body's
  `science_mult`, unknown body 1.0 (the home baseline).
- `RecoverSummary` splits `gained` (fresh keys) from `repeat` and carries the
  fresh list for the Flight Summary — points split fresh vs repeat, for the
  window.
- `Career::version` bumps on EVERY mutation (recover/setFrom/reset) so derived
  caches (the Lab rows) can spot staleness; `setFrom` is the Load's single bulk
  entry point so the bump is not forgotten.
- The NOT-banked path empties the suits' pockets: a wreck that kept its samples
  would farm science by crashing on purpose (#1558's comment; the bed is e2e
  science/).

A recovery REUSES `Game::flightSummary` and a loss writes `lost` into the same
struct — the bank path slams `lost`/`lost_speed`/`lostExperiments`/`lostCrew`
back to zero, or slamming a hull and flying the next one home reads "Ship lost!".

## 6 · Storage roles in the ship def

`ExpStorage` is authored per part (`experiment_storage` in shipdef.h, parsed
from the def's storage string: "instrument" / carries science / holds science).
The suit is an Instrument (own family only), courier parts carry any family one
each, containers hold unlimited per family. Pockets (`inventory`) are a
different vector with a different law (docs/eva.md §7's pocket draw is the
fuel side; the science pockets ride along on the save as `suit_experiments`,
save.md §3).

## 7 · The Lab and the System Atlas

- **Lab rows** (`labEntries`): one entry per bank, two lines — a compact
  calendar stamp of `recovered_at` + the experiment name + the measurement,
  then dimmed provenance (`ran` stamp, kerbal, ship or "(EVA)"). A 0 calendar
  degrades to name-only. The Lab reads which dossiers are unlocked off
  `g.science.recovered` (gameui_atlas.cpp rebuilds the rows on version change).
- **Names** (`experimentName`): "Landed observation of Midlands on Mun" —
  "of <Biome>" only where the family is biome-specific in that situation.
- **Atlas rows** (`AtlasRow`): a body row is followed by its station (#886) and
  site (#1294) sub-rows in the SAME list, same dump, so the two faces cannot
  disagree; the tier word (`valueWord`: routine..extraordinary) and the raw
  `science_mult` tooltip come from the body's weight; stations carry
  stationKind ("orbit"/"air" #872, "runway"/"pad" #1282).
- **Filter** (#1334): `AtlasFilter` picks ROWS, not knowledge — a body's
  stations=/sites= counts stay full with rows hidden, and `--atlas-dump` prints
  `hidden=` so a filtered view is not mistaken for an empty system.

## 8 · Re-derive, do not quote

- **Unit**: `tests/test_science.cpp` — identity, dedup, the halving ladder,
  the classifier edges.
- **e2e**: `python3 e2e/run.py science/<n>` — 32 cases; INDEX.md's
  "## science (32)" table says what each pins.
- **Log**: the `[science]` rows (recorded / REPEAT / already held) are the
  run-time oracle; `--atlas-dump` dumps the Atlas rows including `hidden=`.
- **History**: `git log --oneline -- src/science.h src/science.cpp
  res/data/experiments.json` is the dated-decisions quarry; the table's own
  git log is the balance's history.

## 9 · Dated decisions

Harvested from the real history; SHAs are commit abbreviations, dates are
author dates. Revocable on purpose — disagree with the reason, not with the file.

- `d57263d3` + `a3298e59` 2026-10-03 — the System Atlas as a body list +
  detail pane (weight, approach dv, discovered %): research reads as a dossier.
- `ffc35ba6` 2026-10-06 — atlas: a body/orbit dossier per body, plus
  `--atlas-dump` — the rows have a text face a bed can read.
- `2cfc6b1b` 2026-10-24 — every altitude measures from one mean-sea sphere
  (#406): the situations and the navball agree on what "high" means.
- `84cb9542` + `00db0834` 2026-11-06 — an instrument reads the air and its
  finding KEEPS the number (#665, #667): provenance rides the experiment, and
  a vacuum thermometer dashes while a barometer still reads 0 kPa.
- `76280749` 2026-11-16 — the Atlas lists every station and its host body says
  (S) (#886): stations are rows, not footnotes.
- `fa5b5bf9` 2026-12-01 — the Atlas names every ground site; a strip says its
  bearing and wind (#1294): the ground rows join the same list.
- `64ab03cb` 2026-12-01 — the Atlas can hide moons, stations, strips and pads
  (#1334): rows are filterable, knowledge is not; `hidden=` keeps the dump
  honest.

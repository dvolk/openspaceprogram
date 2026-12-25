# Saving and loading a career, and how it actually works

Reference for agents getting oriented in the save/load system. Like
docs/terrain.md and docs/aero.md, this is a map of what the code does TODAY,
not a spec: dated decisions live here with their reasons, and a law that
changes must change its sentence here in the same commit. Counts quoted below
(case counts, the format number) are snapshots — re-derive them (the habits
section says how) rather than trusting the text.

The system is two files with one hard seam. `src/save.h` is the PURE layer:
JSON (de)serialization plus the directory/slot helpers — inline, header-only,
no Game type, unit-testable. `src/save.cpp` is the Game-coupled layer:
capture/restore (`save_game`/`load_game`) and the load transaction. The seam
is load-bearing: `tests/test_save.cpp` round-trips the header's structs
without linking save.cpp, so every refusal verdict a test pins
(`refuseSavedStage`, `refuseSavedShipMass`, `refuseSavedPose`, …) lives in
save.h as a pure function returning the builders' own sentence.

## 1 · Where everything lives

| Piece | Where | Notes |
|---|---|---|
| Pure format + slot helpers | `src/save.h` | `SaveMeta`/`SaveShip`/`SavePart`/`SavePose`/`SaveDock`/`SaveKerbal`, `kSaveFormat`, `slugUsable`/`gameNameUsable`, `list_saves`/`find_slot`/`latestSave`, the quicksave pool, `delete_save`, `saveShipBodies`. |
| Capture/restore + load transaction | `src/save.cpp` | `save_game`, `load_game`, `preflightSave`, `buildSaveWorld`, `commitSaveWorld`, `discardSaveWorld`, `BuiltSave`, `RosterRollback`, the builders (`buildShipFromSaveParts`, `buildKerbalFromSave`, `buildSeatParts`, `buildInventoryItems`) and the validators (`validateShipParts`, `validateSeatArray`, `validateInventoryArray`, `validateKerbalDef`, `validateCrewPool`, `refuseDoubleClaim`). |
| Data dir + the one JSON writer | `src/datadir.h` | `saves/`, `screenshots/`, `ships/`, `flights/`, `sweeps/`, `settings.json`; `writeJson` is write-then-rename (#304) -- every writer except the VAB's ship-def save (#1762). |
| Boot `--load` | `src/main.cpp` | resolves the slot, switches the system, syncs the save's bodies into the heavy phase, calls `load_game`. |
| In-game paths | `src/game.cpp` | `Game::loadFrom`, `Game::ensureSystemForSave`, `quicksave`/`quickload`, `startNewGame`/`mintGameDir`/`ensureGameDir`, `save_settings`, `openRecorder`, `saveSystemFile`. |
| UI | `src/gameui_menus.cpp` | `drawSaveLoad` (Save-as / Load / Delete), `navTitle`'s "Load last save", `drawNewGame`, `safeSlotName`. |
| Keys | `src/events.cpp` | F5 quicksave, F9 quickload, gated on `gameRunning`. |
| Unit tests | `tests/test_save.cpp` | the pure layer only; runs under `make test`. |
| e2e | `e2e/cases/save/` (65 at writing), `e2e/fixtures/<slot>` | seed saves for boot `--load`; `kFixtureRoot = "e2e"` is the Game Debug extra-root toggle (`src/gameui.cpp`). |

## 2 · What a save IS: games, slots, naming

A save is a DIRECTORY: `dir/save.json` (global state + the ordered ship list)
plus `dir/ships/<slug>.json`, one file per VEHICLE — a vessel or a walking
kerbal. A seated person is not a vehicle at all: they are a `seats` element of
their capsule's part entry (format 3, `a2e5bce8`). Only the ships are
authoritative — the world re-derives from the analytic clock, and part mass is
catalog data (#389).

**Games.** Under the data dir's `saves/` sit game dirs named
`<stamp>-<name>`: the stamp is local time `YYYYMMDD_HHMMSS` (`gameStamp`), the
name is any `gameNameUsable` string — a BLOCKLIST (#269, `ebd39658`): names may
hold spaces and accents, only `/ \ : * ? " < > |` and control characters are
refused. `newGameDir` bumps the stamp one second at a time (up to 60) while the
dir exists. `gameDisplayName` strips exactly ONE leading stamp, so a name that
itself starts with stamp-like digits still round-trips; duplicate labels get a
suffix naming their stamp, or their root when hand-named (`stampDuplicateNames`,
run once over the FINAL joined list — per-base labelling double-suffixes).
`scanGames` lists dirs holding at least one slot; a legacy flat save directly
under `saves/` is NOT a game there.

**Slots.** A slot is any subdirectory holding a `save.json` (`list_saves`,
sorted by name). `find_slot` resolves a bare slot name: `base/<slot>` (legacy
flat) first, then the UNIQUE `base/<game>/<slot>` — "" when missing or
ambiguous. A slug that could escape base is refused before either try (#269).

**Named runs vs `--startship` boots.** A named run claims its `gameName` at the
New Game sheet (`startNewGame` is its only caller), and the NAME is minted, not
the directory (#1102): quitting without saving leaves no dangling empty game
dir, and the dir materializes at the first write (every writer `ensure_dir`s).
`ensureGameDir` refuses when no game is running (#299), so a title-screen save
cannot invent a phantom identity. A `--startship` boot claims no name — the
difference is observable in the flight recorder's home (`Game::openRecorder`:
named → `saves/<gameId>/`, unnamed → `flights/`, #662). On load,
`commitSaveWorld` adopts `gameId`/`gameName` from the slot's dir only when the
slot's grandparent is named `saves` — so a Game Debug fixture load
(`e2e/fixtures/<slot>`) never adopts an identity a later Save would write back
into the repo.

**Quick saves.** A rotating pool of `quicksave-00 .. quicksave-99` inside the
game dir (`b503d05b`). F5 writes `quicksave-<max NN + 1>` (`nextQuicksave`),
overwriting the oldest live slot by `save.json` mtime once the pool is full;
F9 loads `latestQuicksave`. Age is mtime, NOT the slot number: after a wrap or
a hand deletion the two orders diverge. The Save window refuses hand-saved
slots named `quicksave-NN` — the pool is reserved for F5 so a wrap cannot
clobber a hand save.

**Recency.** `latestSave(base)` returns the most recently WRITTEN save as
`<game>/<slot>`, by `save.json` mtime with ties broken on the path — never on
directory order. Game layout only: a legacy flat save is not offered. The
title's "Load last save" (`navTitle`, `80a3fa73`) uses it; e2e `save/170` pins
"write time, not newest game dir". `delete_save` refuses a path not strictly
under its base.

## 3 · The file format

`save.json` — the global state. The provenance keys (`system`, `parts`,
`experiments`, `kerbals`) say what tables made the save; nothing reads them
back, with ONE exception: `system` is re-read raw by `saveSystemFile` and DOES
choose the world the save loads into (#302).

| Key | The law |
|---|---|
| `format` | the gate, §4 |
| `saved_at` | UTC wall clock, human-readable, never parsed back (`nowString`; `3034c665`) |
| `time` | the analytic sim clock in seconds — the epoch every builder stamps `setSoi` with; the commit's `setTime` is the only clock writer on load |
| `time_accel` | recorded for the round trip; the load starts PAUSED (commit sets 0), so nothing re-derives orbits from a stale warp |
| `active_ship` | three states (#270, `c9b80e0f`): a slug = fly that vessel (refused if the `ships` list lacks it); `""` WITH the key = a fleet with nothing flown, honoured; NO key = a foreign file, fall back to `ships[0]`. A present wrong type refuses rather than degrading into `""` — that state is reserved for a deliberate "nothing is flown" |
| `exhaust_scale` | clamped 0.5..5 on load (a hand-edited 0 would zero every engine). A save is not portable across scales: the file wins over Settings unless `--exhaust-scale` was given (`cli_given` beats files) |
| `hull_lift_scale` | 0 survives (wings-only is the knob's point), non-finite falls back to 1.0, top 3.0 matching shipdef's anchor bound (#1378). Same portability rule |
| `impact_damage`, `impact_destroy` | #1553: a permission to break things, so anything that is not literally `true` reads as off; absent (an older save) = both off, which is what that save played as |
| `science_score`, `recovered` | the career score + the append-only bank log; an older entry with a `count` field expands to that many entries on load |
| `ascent_ask` | the Guidance window's ask (#612, `dc6ee863`): the player's fields for the NEXT mission — they travel across world changes and into NEW careers. A non-finite ask is never WRITTEN (a typed "nan" rode in as null and came back a different mission, `a9c06167`); `inc_deg` is clamped 0..180 because `--ascent` feeds it straight into `radians` |
| `roster` | the cast as the save knew it (`SaveKerbal`: id, name, `skill[NumSkills]`). Empty = a save predating the roster, which loads the `--kerbals` file instead. Duplicate ids or names refuse — both are worse than a refused load |
| `crew_pool` | unassigned kerbals standing on the home pad (format 4). Empty = a spent cast — a legal state; there is no fallback mint on load |
| `ships` | the ordered slug list in spawn order; every entry must be a usable slug and appear exactly once |

A ship file (`ships/<slug>.json`) carries `name` (a display LABEL only),
`defPath`, `is_crew`, `flog` (written only once started; restored BEFORE
`setSoi` so its observe is a no-op on an unchanged body, `f69672f2`) and a
`pose` — `{body, rotating, building, pos, rot, vel, angvel}` in the ship's
CURRENT SOI frame. `rot` is 9 numbers, column-major. `building` (#850) is the
id of the building whose SoI bubble frame the pose is in; it wins over
`rotating`.

Vessel keys: `home`, `scenario`, `parts`, `fuel_links`, `controller`,
`throttle`, `active_stage`, `total_stages`, `slew_request`, `slew_free_dir`
(#606 — the aim travels WITH the latch), `brakes_on`, `gear_stowed` (#1305),
`wheels_enabled` (#425), `surfaces_enabled` (#649), `rcs_attitude_enabled`
(#595), `tvc_enabled` (#768), `sas_turn_rate` (#678), `rcs_thrust_frac`
(#1067), `rcs_attitude_frac` (#1124), `docks` (each: `port`/`root` uids + the
absorbed ship's display name + the orders frozen at the dock, #657), and the
dock intent: `dock_target_ship` — a SLUG, its own save file — plus
`dock_target_port`/`dock_arm_port` uids.

Kerbal keys: `profile_id` (the roster entry this kerbal IS; 0 refuses),
`suit_fuel`, `suit_inventory`, `suit_experiments`, `view_yaw` (#238 —
accumulated, not re-derivable from the pose; drop it and the suit slews back to
camera-facing on load), `ladder_uid` (#1073 — a saved uid, remapped at commit).

A part entry: `part` (catalog name), `uid` (THIS save's key; 0 = a save
predating part identity, refused), `id` (the def-authored instance id, NOT
unique across a merge), `parent` (uid; 0 = root; the writer emits parents
first), `stage` (1..`kMaxStage` = 10000, `shipdef.h`), `chute`, `trim` (#492),
`funcs_off` + `health` (#1554), `pos`/`rot` (ship-local, frame-S),
`hull_margin` (-1 absent — the save is the only record of the per-ship
choice), `geom` (the def's 16-hex geometry fingerprint as this build saved
it, #456), `fuel` (one entry per ResourceType; the slice's trio in `consumables.h`
refuses anything not exactly Num wide and non-negative, #1782), `experiments`, `inventory`
(serialized depth-first), `seats` (the seated people), `seat_profile` (roster
id, #394), `seat_slot` (-1 = fill free slots in write order).

**The writer's economy.** Every default-absent key is OMITTED — identity
`pos`/`rot`, `parent` 0, `chute` 0, `trim` 0, full health, `sas_turn_rate` 0,
both RCS fractions 1.0, default dock orders, an unstarted `flog`, a partless
crew file's `parts`. Every omitted key has a documented pre-row reading, and
that is how additive changes avoid a format bump: absent means "the save
predates this row, load it as it did".

**Mass is NOT saved** (#389, `42ace913`): nothing mutates a part's mass at
runtime, so a saved mass was a copy of `PartDef::mass` — and on load that copy
WON, so a rebalanced catalog left career ships frozen. Dropping a written key
cannot be misread in either direction, hence no format bump; e2e
`save/380-saved-part-mass-is-ignored` pins that a saved per-part mass cannot
outweigh the catalog.

**Persisted vs re-derived at load.**

- Persisted: the fleet (parts by catalog name, SOLVED poses, fuel, seats,
  pockets, docks, latches, dials), the clock epoch, the career (roster,
  science, score, recovered log, impact permissions, difficulty scales, the
  guidance ask), and what you fly.
- Re-derived: everything about the WORLD — bodies, terrain, orbits and spin
  all come from the system file plus the analytic clock; part geometry comes
  from the running parts catalog; the crew def file is re-read
  (`validateKerbalDef` → `load_ship_def` via `resdir::path`); scenario beds
  are re-resolved by NAME — a dead name is NOT a refusal (the bed table is
  dev-facing and renamed freely, so a rename is not a save-format break; the
  load says so once per ship, `65e59b01`).
- Not persisted: part mass; time acceleration (the load starts paused); an
  armed mission law — the latched `SlewFree` is dropped to `SlewNone` on load
  (#612: `Game::clearEphemeralState` drops the law, and restoring the latch
  would leave the hull steering at a vector with nothing behind it, turning
  forever off rails); the flight recorder trace (§10); scene state (a load
  ends in `enterGameFloor`).

## 4 · Versioning: the gate, and the refusal ladder

`kSaveFormat = 4` (`save.h`), and the history lives in save.h's own comment:
2 = cross-references hold a slug, not a display name; 3 = a seated kerbal is a
`seats` element, not a ship file; 4 = unassigned kerbals are a `crew_pool`.
The law: **bump on any change an older reader could MISREAD** (a renamed or
repurposed key); additive changes need nothing.

The gate is strict equality: `saveMetaFromJson` refuses a present non-integer
with a type sentence, and a different value with "no save backward
compatibility is promised". There is NO migration path — an old save is
refused, not upgraded.
`saveSystemFile` peeks the `format` key BEFORE any system switch (it must not
throw: `switchSystem` tears the game down), so a foreign format dies at the
door, not mid-load (`5177f377`; e2e `save/172-reload-refused-bad-format`).

**Trap:** a `save.json` with NO `format` key passes the gate —
`SaveMeta::format` defaults to `kSaveFormat`, and only a PRESENT wrong value
refuses. Every writer always writes the key, so this only bites a hand-built
file that mimics a pre-`4ca05539` save.

Reads are permissive by default: an absent or unknown key keeps the struct's
default. What still refuses is anything that would DEFAULT A WHOLE COLLECTION
OUT OF EXISTENCE — defaulting a wrong-shaped collection turns a corrupt file
into a legal empty career that still reports success. Those refusals live in
the PARSERS (`arrayField`, `saveMetaFromJson`, `saveShipFromJson`), not in
`preflightSave`, because the boot `--load` same-system path runs no preflight
at all (#306): a non-object `save.json` refuses (every read would keep its
default, and a Save-as afterwards deletes `ships/` as orphans — the whole
career), a non-object ship file refuses in the parser (a partless vessel
segfaults in `buildShipFromSaveParts`), and a junk `parts`/`roster`/
`crew_pool`/`ships` entry refuses rather than skips.

The rest of the ladder is `validateShipParts` / `validateSeatArray` /
`validateInventoryArray` / `validateKerbalDef` / `validateCrewPool` (save.cpp)
plus the verdict helpers in save.h, and `preflightSave` runs the SAME
functions world-free (#302, `3ad5fa27`) — one implementation for both paths,
so they cannot drift. What refuses, in the code's own words:

- a part `uid` of 0 (a save predating part identity), a repeated uid within a
  ship, or one uid claimed by two ships (the map spans every file);
- a part no longer in the catalog; a virtual part (a `fuel_link`) named as a
  body — it has no Body to build, and minting one asserts in `make_part`
  (#389; e2e `save/381`);
- a negative resource amount (#291, `1d9ecb2b`) — it drives effective mass
  below the part's structure and `rebuildCompound` asserts on it;
- a `stage` that is not a whole number an int can hold is marked
  `kStageOutOfRange` (`INT_MIN`, `static_assert`ed below 1) rather than
  coerced, and any stage outside 1..`kMaxStage` is refused out loud by
  `validateShipParts`/`refuseSavedStage` (#496, `29f5b6bc`): `finalize()`
  starts `activeStage_` at the HIGHEST stage, so an outlier becomes the top of
  the sequence — its gates fire on the FIRST press while real stages sit
  ~10^6 presses away;
- a `geom` fingerprint that no longer matches (#456, `16ee66ef`): a save keeps
  SOLVED poses, never the attach spec, so nothing can tell a still-true pose
  from one the parts file has since moved — the ship would rebuild reshaped
  with nobody told. `--allow-part-geom-drift` is the escape hatch (#456,
  `b3be7c08`), and the load toasts what it flew like. An ABSENT fingerprint
  refuses nothing (every pre-check save would die) but earns one note per ship:
  "re-save it to pin its geometry". A mis-typed fingerprint refuses — a
  fingerprint that fails to read is exactly the key whose silent absence turns
  the refusal back into a silent reshape;
- a ship whose parts add up past a double (#547, `38f1feee`): Bullet answers
  an infinite compound mass with a NaN inertia tensor and the ship flies
  unrotatable rather than telling anybody. The sum counts every subtree,
  because that is what the Body is handed (`23ca40e3`);
- a pose spread past what double arithmetic can hold (#582, `f6adcd4c`): the
  tensor SQUARES the offset and `centre += pos * mass` overflows before that,
  so `SavedPoseSum` keeps the walks in long double and the door asks "will the
  double arithmetic Bullet does fit?";
- a controller / fuel-link / dock-seam uid the ship does not have; a dock seam
  whose orders are not a rate or a 0..1 fraction (NaN caught by `!(x >= 0)`);
  a slew mode that is not a mode;
- a roster id the roster has no entry for (#394, `247e8ae5`; e2e
  `save/394-unprofiled-seat-refused`), or two people claiming one id across
  ships AND the pad pool (`refuseDoubleClaim`);
- a `home`/`pose.body`/`pose.building` the target system does not carry
  (#303, `ffded5a5`): substituting another body re-reads the saved position in
  the wrong frame — "a Minmus-parked ship landed 540 km inside Kerbin". An
  EMPTY name is not dangling: the writer emits "" when there is no home/SOI
  parent, and the load keeps its fallback, saying so;
- a `crew_pool` with no `VAB_LAUNCH_PAD` to stand it on (`systemHasCrewPad`
  checks `world_buildings`, not placed pads — it works on a system loaded but
  not installed, #302);
- a `seats` array on a non-capsule, on an inventory item, or at a crew file's
  top level — the format-3 shape law; dropping it silently would lose a person;
- an `active_ship` slug the `ships` list lacks (#270), a duplicate `ships`
  entry, an unusable slug.

Clamped, not refused: `trim` (`clampTrim`), `funcs_off`, `health`
(`clampPartHealth`), the two scales, `science_score`, `inc_deg`. The rule the
code states: a save is PLAYER data — a wild number should cost that part, not
the run. The assert/refusal split is deliberate: `f2714572`, "A hand-edited
save gets a refusal, not an assert".

## 5 · The write discipline (#304)

`datadir::writeJson` is the one way the game writes a career JSON file, and it
is write-then-rename (`4ab8351c`, "A save file is whole or it is absent (#271,
#304)"): an `ofstream` truncates its target the moment it opens, so a crash
mid-write leaves a half-written file. The one writer outside it today is the
VAB's ship-def save (`save_ship_def`, src/shipdef.cpp), a plain truncating
ofstream -- #1762. The sequence, and why each step is
there:

1. serialize BEFORE opening anything — `dump()` throws on invalid UTF-8, and a
   throw with the temp already open would leave it behind;
2. write `<path>.tmp`;
3. `close()` and check `good()` EXPLICITLY — the destructor closes only after
   the rename, so an unchecked failure installs a truncated temp, the exact
   outcome the function exists to prevent; this is where a full disk actually
   surfaces (`4f50bbdd`, "A temp that failed to fill never becomes the file");
4. `rename` — atomic within one filesystem, so a reader sees the whole old or
   the whole new file;
5. every failure path unlinks the temp (best effort: the throw is the answer).

What a crash mid-write CAN and CANNOT corrupt: the reader never sees a
truncation the previous `save.json` still points at. The worst debris is a
stale `<path>.tmp`, which nothing ever reads.

`save_game`'s ordering is deliberate: ship files first, then `save.json`, then
an orphan sweep (#309). A save directory is REUSED (quicksave rotation,
Save-As), so a shrunk ship list would leave orphan `ships/vN.json` that
nothing reads but make the tree lie about its ships; the sweep removes them
plus any `*.tmp` debris under `ships/`. It runs AFTER the writes: a throw
partway leaves the old files alone. One gap it does not cover: a crash mid
`save.json` write leaves `dir/save.json.tmp`, and the sweep only walks
`ships/` — the next write to that slot reuses the same tmp path, so the debris
persists only if the slot is never written again.

`settings.json` got the same atomic write (`cd450f76`): a truncating ofstream
there left settings.json half-written on a crash, and `settings_read` ignores
a file it cannot parse — the player woke up to DEFAULT settings.

e2e `save/266-save-leaves-no-temp-files` pins the rename CONTRACT: a completed
save leaves no `.tmp` anywhere in the slot (NOFILE on the slot root and on
`ships/`). It deliberately does NOT pin torn-write safety itself — nothing in
e2e can kill the process mid-dump; that stays a code-review property of
`writeJson`.

## 6 · When a save happens

There is no autosave and no save-on-quit (quitting discards everything since
the last manual save, `src/gameui_menus.cpp`). The writers into a slot:

- **F5 / F9** → `Game::quicksave` / `Game::quickload` (`src/events.cpp`).
  Scene-neutral, but `gameRunning` gates them: a title-screen F5 would mint a
  phantom game dir. Quicksave mints via `ensureGameDir`, picks
  `nextQuicksave`, writes; quickload loads `latestQuicksave` of the current
  `gameId` through `loadFrom`.
- **The Save/Load window** (`drawSaveLoad`, `src/gameui_menus.cpp`): Save-as
  captures the live game into `<game>/<slot>` via `save_game`. The slot name
  whitelist `safeSlotName` (letters, digits, `- _ .`) is STRICTER than
  `slugUsable` on purpose (#269): the UI refuses bad names before the player
  types them. Load and Delete act on the selected row; the load is deferred to
  the next frame (`requestWorldOp`) — the window is Root, and later widgets
  this frame would read the new world under a click that has not finished
  drawing (e2e `save/304`).
- **Title "Load last save"** (`navTitle`) → `latestSave(datadir::saves())` →
  `loadFrom`, cached as a path, never a pointer (the slot can be deleted
  between frames).
- **Boot `--load <name|path>`** (`src/cli.cpp`, `src/main.cpp`): a bare name
  resolves under the data dir's `saves/` via `find_slot`; a path that exists is
  used verbatim — where the e2e fixtures live. `ensureSystemForSave` switches
  into the save's system first (#302/#305); the boot syncs the save's ship
  bodies (`saveShipBodies`) into the heavy phase; `--startship`/`--startships`,
  `--autopilot` and `--ascent` are then ignored — "the save owns the ships,
  their state and the Guidance ask".
- **New Game** writes NOTHING at start: `mintGameDir` claims the name (#1102)
  and the dir materializes at the first write (e2e `save/1102-a`, `save/260`).

## 7 · The load transaction (#301, #302, #305)

Three stages, ordered by the risk each one removes:

1. **`preflightSave`** — parse `save.json` + every ship file and run every
   check that can run BEFORE the world changes, building nothing. It exists
   because a cross-system load switches systems first and `switchSystem` tears
   the running game down: everything worth refusing must be caught against the
   INCOMING system and against the roster the load will bind to
   (`rosterFromSave` — a save carrying its own roster is checked against its
   own, #302). The boot `--load` same-system path runs NO preflight (#306),
   which is why the document-level refusals live in the parsers.
2. **`buildSaveWorld`** — build the whole save against a
   `LoadWorld{sys, home, sun, time}`. `BuiltSave` owns the vehicles, the pad's
   new pool and the roster swap; its destructor frees them and rolls the
   roster back, so a throw between build and commit costs nothing and leaks
   nothing. The clock does NOT move here.
3. **`commitSaveWorld`** — adopt. The ONLY place the clock moves: `setTime` to
   the save's epoch (#301, `98ad1ab2` — a refused load never moves it), then
   `time_accel = 0` (paused), then park the rails: `goOnRails` captures the
   inertial state from the frame transforms as of that instant, and
   `isGrounded` reads terrain, which a pre-install build cannot (#305).

What a refusal leaves intact, and the e2e that pins it: the clock (`save/261`),
the running career's science (`c9e83e07` — the fleet was transactional and
science was not; `save/133`), the roster (`53f8d556`; `save/232`, `save/319`),
the whole running game (`save/65`, `save/318` — `loadFrom` prints what is
still standing: "[load] running game unchanged (t=…, warp …, science
score=…)").

**Cross-system** (`beceb576`, `05a6f34a`): load the incoming system, run
`validate_world_buildings`, place the buildings BEFORE the build (a bubble
pose resolves its frame against the pads, #850), preflight, `buildSaveWorld`,
and only then `installSystem` — the point of no return, which empties
`World::vehicles` (the commit takes `fleetAlreadyGone = true`). A refusal
before the switch costs nothing; a throw AFTER it says so honestly: "the
previous career is gone; landing on the title".

What the commit adopts beyond the ships: the difficulty scales and impact
permissions (the file wins over Settings unless `cli_given` — cli_given beats
files, field by field); science score + recovered (success path only); the
guidance ask; the pad's standing cast (`crew_pool` replaces the pad's crew —
no fallback mint, an empty pool is a spent cast); the game identity (only when
the slot sits under a `saves/` parent); and the active ship in its three
states (#270 — the assert that the slug resolves rides on
`saveMetaFromJson` having refused the alternative).

Ship order is save order: `World::vehicles` is replaced in `meta.ships` order,
which is what makes a load→resave round trip keep its v0/v1/… put (e2e
`save/181-resave-round-trip` diffs the two trees by hand — a field the writer
drops or the reader misreads shows up in the output instead of as a ship
parked at the body centre).

Phase 2 cross-references: a dock INTENT stays lenient (a target naming a gone
part is dropped — nothing the player cannot re-target), while a dock SEAM is
strict (skipping an unresolvable seam leaves the joint physically docked with
no undock record — permanently un-undockable). Ladder grips remap through the
save-wide uid map (parts are re-minted, so the saved uid is not yet live); a
grip whose host was saved on rails keeps that hull in the world
(`resolveLadder` refuses a grip on an on-rails ship, #1162 — parking it would
clear the grip and freeze her tens of metres up), and a grip on a hull the
phase-2 loop had not adopted yet is re-derived once every hull is in.

Notes reach the player AFTER a successful load, toasted not printed: one
sentence per geometry-drifted or unverifiable ship (#456 — a build that throws
over ship B discards ship A, so a promise printed during the build describes a
load that never happened), plus the parts-file mismatch (#389/#456: an
experimental `--parts-file` + F5 stamps shapes the next default load refuses,
so both catalogs are named before that confusion starts).

## 8 · The three keys a save speaks in

- **uid** (`Part::uid`) — THIS SAVE's key for a part. The rebuilt Part keeps
  the fresh uid its constructor minted: a saved uid is never restored. Every
  cross-part reference (`parent`, `controller`, `fuel_links`, dock `port`/
  `root`, `dock_target_port`, `dock_arm_port`, `ladder_uid`, seat containment)
  resolves through a uid→Part map that SPANS every ship file — a dock target's
  port lives in another ship. uid 0 means two different things: in a
  *reference* it is the legitimate "absent" default; a part's own uid 0 is a
  save predating part identity and refuses. The `id` (def-authored instance id)
  is unique only within one ship def — a docked ship carries two ships' parts
  in one list without renaming either, which is why references are keyed by uid
  and not id (`7b983a24`).
- **slug** — THIS SAVE's key for a vehicle: `v0..vN` in spawn order. It names
  the file (`ships/<slug>.json`) and every cross-vehicle reference
  (`active_ship`, `dock_target_ship`) is a slug; display names are display
  only — two vehicles could share one and a load would still resolve each
  reference (#266, `e5f2305b`; e2e `crew/212-save-name-clash`). `save_game`
  assigns every slug BEFORE writing any file (a ship's dock target can sit
  later in the walk), and `slugUsable` gates a slug because it is interpolated
  into a path AND keys a reference: no separators, no control characters
  (a NUL truncates the path at the C boundary), not "." / "..".
- **roster id** (`CrewRoster::id`) — identity is the roster (`crew.h`): a
  kerbal with no roster entry is refused, not rebuilt unnamed (#394). The save
  names ids and never names — the roster owns spelling/skills/shade, and a
  copy could only drift. The roster itself travels in the save so a save stays
  itself after `--kerbals` is edited; an absent roster keeps the file's.

## 9 · Asserts — the invariants the code trusts

The pattern (`f2714572`): asserts mark what the VALIDATORS guarantee, so a
violation is a code bug; player data refuses with a sentence.

- `static_assert(kStageOutOfRange < 1)` — the stage marker must not be a legal
  stage, so even a hand-typed -2147483648 arrives as the marker.
- `saveSeatPart`: `assert(suit->kerbal != nullptr && suit->kerbal->id != 0)` —
  a kerbal suit always wears a roster entry.
- `saveShipFromVehicle`: `assert(s.profile_id != 0)` ("a walker wears no
  roster entry" — writing 0 would produce a save this file's own loader
  refuses); `assert(v->dockTargetShip == nullptr || slugs.count(...))` — the
  slug map is pointer-keyed, so a recycled address would resolve to a VALID
  slug for the wrong ship.
- `save_game`: `assert(World::ship == nullptr || slugs.count(World::ship))` — the active
  ship is a vehicle the player is flying, so it is in the list the walk took.
- The builders assert what the validators refused: the part def exists, the
  parent uid was seen, the roster entry was found, the active slug resolves.
- `src/game.cpp`: `newGame` asserts `!gameRunning` and `!gameId.empty()`;
  `openRecorder` asserts `rec.f == nullptr && !rec.failed`.

## 10 · Neighbours: what else lives in the data dir

| Dir / file | Owner | Notes |
|---|---|---|
| `saves/` | `save_game`, `Game::quicksave` | game dirs `<stamp>-<name>/`, slots inside |
| `screenshots/` | `src/main.cpp` (F12) | not save-owned |
| `ships/` | VAB (`src/vab.cpp`) | USER ship defs — a different "ships" from a save's `ships/` |
| `flights/` | `Game::openRecorder` (#662) | recorder traces for runs that never claimed a game NAME |
| `sweeps/` | `--aero-sweep --sweep-out` (`src/aerosweep.cpp`) | its own home rather than flights/: a polar measures a hull, a trace records a run, and one directory of both would make every glob ambiguous |
| `settings.json` | `Game::save_settings` | UI settings (scale, volumes, keybinds, sas policy, flip axes) — NOT career state; the save never touches it. Same atomic writer (#304, `cd450f76`) |

The flight recorder (#662) is per-run, NOT part of the save: `--record` opens
the trace at the first sample that is due (`src/tick.cpp`, `logDue`/`kGateRec`),
named runs write beside the game's saves
(`saves/<gameId>/flight-<who>-<stamp>.log`), unnamed runs (`--startship` boots,
scripted runs) under `flights/` — the gate is `gameId`, not "has a slot"
(#1102). It never clobbers: `exists()` is checked with 20 suffix attempts
(mingw does not trust `fopen`'s "x" mode). The header carries `kRecVersion = 8`
(`src/recorder.h`) and the channel list; the row's `t=` counts the LOG clock,
not `g.time`. Loading a save does not restore a trace, and saving does not
write one.

## 11 · Re-derive, do not quote

- **Unit:** `make test` runs `test_save` among the TESTS list (`Makefile`).
  `tests/test_save.cpp` covers the PURE layer only — `SaveMeta`/`SaveShip`
  round-trips, the permissive reads, the format gate, uid keying. The
  Game-coupled path needs Game/Bullet, so it is e2e.
- **e2e:** `python3 e2e/run.py save/53 save/181` — selectors are case numbers
  under `e2e/cases/save/` (65 at writing; `e2e/INDEX.md`'s "## save (65)"
  table says what each pins). The two to know: `save/181-resave-round-trip` is
  the tool that diffs a loaded slot against a re-saved one in one process, and
  `save/266` pins the rename contract. Fixture saves seed boot `--load` under
  `e2e/fixtures/<slot>/save.json`; `kFixtureRoot = "e2e"` (save.h) is the
  Game Debug extra-root toggle, cwd-relative on purpose.
- **Manual:** `SDL_VIDEODRIVER=offscreen ./osp --timeout 8 --data-dir
  tmp/savetest --startship racer,res/ships/racer.json,Kerbin,pad`, then save
  through the window or `--sim-press …,F5`, and read
  `tmp/savetest/saves/`. `--load <slot>` plus `--allow-part-geom-drift` are
  the two dials for poking the refusal ladder; `--record` shows the trace's
  home. Audit any log with `python3 utils/outputaudit.py <log>`.
- **History:** `git log --oneline -- src/save.cpp src/save.h` is the
  dated-decisions quarry (148 commits at writing); `git log -S'<symbol>'` for
  when a key or rule entered; `git log --follow` for files that moved.

## 12 · Dated decisions

Harvested from `git log -- src/save.cpp src/save.h`; SHAs are commit
abbreviations, dates are author dates. Revocable on purpose — disagree with
the reason, not with the file.

- `12a8850f` 2026-09-16 — save/load persists the live fleet (CLI + in-game
  window): the system starts as "save the ships, load the ships".
- `e1d88d41` 2026-09-18 — load becomes transactional: one shared
  settle/new-game/load path; a refused load stops being a half-applied one.
- `7b983a24` 2026-09-20 — part references keyed by uid, not the ambiguous part
  id: `id` is unique only within one ship def, and a docked ship carries two
  ships' parts in one list.
- `2131e0e5` / `1c9ab157` 2026-09-24 — save-load switches into the save's
  system; the New Game sheet mints exhaust scale into the save: a save is a
  career with a world and a difficulty, not a fleet.
- `f69672f2` 2026-09-28 — the flight journal (flog) rides the save, restored
  BEFORE `setSoi` so its observe is a no-op on an unchanged body.
- `85c11df8` 2026-09-29 — named games in `<stamp>-<name>/` dirs, two-tier
  Save/Load UI: a save is a SLOT of a GAME, not a playthrough file.
- `b503d05b` 2026-09-29 — quicksave/quickload on F5/F9, a rotating 100-slot
  pool: age is mtime, not the slot number.
- `80a3fa73` 2026-10-11 — title "Load last save": resume beats starting over
  when a save exists; recency is `save.json` write time.
- `4ca05539` + `5177f377` 2026-10-12 — a save from another format is refused,
  not half-parsed; the gate closes its own holes (non-object, non-integer) and
  refuses before the switch. No migration, ever.
- `e5f2305b` 2026-10-15 — the save keys a vehicle by its slug, not its name
  (#266): display text cannot resolve a reference.
- `a2e5bce8` / `73390636` 2026-10-15 — a seated kerbal is a seat on its
  capsule, not a ship in the fleet (format 3): a seat is data on a Part, not a
  vehicle.
- `01a1adfc` 2026-10-15 — a roster of named kerbals, claimed by the fleet that
  wears them: identity is the roster's.
- `f2714572` 2026-10-15 — a hand-edited save gets a refusal, not an assert.
- `98ad1ab2` 2026-10-18 — a refused load puts the clock back (#301): the clock
  moves only in commit, after the build.
- `ffded5a5` 2026-10-18 — a save naming a body the system lacks refuses, not
  re-parks (#303): substituting another body re-reads the saved position in
  the wrong frame.
- `3ad5fa27` 2026-10-18 — preflight refuses what the builders would, before
  the switch (#302): one implementation for both paths, so they cannot drift.
- `beceb576` 2026-10-18 — a cross-system load builds before it tears anything
  down (#305): `installSystem` is the point of no return, and everything after
  it says so honestly.
- `4ab8351c` / `4f50bbdd` 2026-10-18 — a save file is whole or it is absent
  (#271, #304); a temp that failed to fill never becomes the file:
  write-then-rename with an explicit `close()`+`good()` check.
- `c9b80e0f` 2026-10-18 — a save says what it flies, including that nothing is
  flown (#270): `""` and an absent key are different facts.
- `9bc78921` 2026-10-20 — the Save window replaces `--save` and `--resave`:
  player paths go through the sheet; `--load` survives as the boot door.
- `42ace913` 2026-10-23 — a part's mass is the catalog's, not the save's
  (#389): a saved mass was a copy that WON on load, freezing career ships
  against rebalances; dropping a written key cannot be misread, so no bump.
- `247e8ae5` 2026-10-23 — there is no such thing as an anonymous kerbal
  (#394): a kerbal naming no roster entry is refused, not rebuilt nameless.
- `16ee66ef` / `b3be7c08` 2026-10-28 — a save pins each part's shape (#456):
  solved poses cannot be re-derived from an attach spec, so a moved mesh
  refuses — and `--allow-part-geom-drift` is the escape hatch that says what
  it flies like.
- `29f5b6bc` 2026-10-30 — a save's stage number stops being coerced (#496): an
  outlier stage becomes the top of the staging sequence and fires on the first
  press.
- `38f1feee` / `23ca40e3` 2026-11-02 — a ship whose parts add past a double is
  refused, not flown (#547): Bullet answers a NaN inertia; the sum counts every
  subtree, because that is what the Body is handed.
- `f6adcd4c` 2026-11-02 — mass is not the only total a hull is solved from
  (#582): the tensor squares the offset, so the pose gets its own door, kept in
  long double.
- `a9c06167` 2026-11-04 — a typed "nan" ask rode in the save as null and came
  back a different mission: a dirty ask is not saved at all.
- `dc6ee863` 2026-11-04 — the Guidance ask rides in the save (#612); an armed
  law still does not: the player's fields travel, the mission's law does not.
- `65e59b01` 2026-11-10 — corrupt saves are refused; a dead scenario name is
  not: the bed table is dev-facing and renamed freely, so a rename is not a
  save-format break.
- `cd450f76` 2026-11-10 — settings.json gets the save files' atomic write
  (#304): an unparseable settings file is silently ignored, so a torn write
  woke players to defaults.
- `38059a95` 2026-11-15 — buildings carry their own frame (#850): a pose may
  name a building bubble, and a building id the body no longer carries is
  refused loudly, not dropped at the body centre.
- `ebd39658` 2026-11-15 — a save name is checked where it becomes a path
  (#269): `slugUsable`/`gameNameUsable` live with the path helpers, so no
  caller forgets.
- `0c212661` 2026-11-18 — a docked vessel's switches come back to it on undock
  (#657): the absorbed vessel's orders ride the seam, frozen at the dock,
  waiting for the hull that leaves when the seam is cut.
- `3ac1027b` 2026-11-21 — kerbals climb (#1073): the ladder grip is a saved
  uid, remapped at commit; a grip on a rails-saved host keeps that hull in the
  world (#1162).
- `eced1c17` / `07be4ebd` 2026-11-30 — stowed gear leaves the collision hull
  (#1305): the latch travels and goes through its setter, because assigning
  the bit after `finalize()` would leave a hull that weighs the ship but still
  bumps on wheels nobody draws.
- `81d7eadb` 2026-12-03 — a hull-lift difficulty dial (#1378): 0 is a real
  setting (wings-only), so unlike `exhaust_scale` the clamp admits zero; a save
  is not portable across scales.
- `e992cc6a` 2026-12-14 — per-part thrust/TVC switches and health (#1554):
  `funcs_off`/`health` are absent-key additive, clamped on the way in.
- `dff2ccae` / `fe8505e7` 2026-12-14 — the impact-cost pair (#1553) chosen at
  new game rides the save: anything not literally true reads as off.

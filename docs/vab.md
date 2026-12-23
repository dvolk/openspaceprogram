# The VAB: the editor, and how it actually works

Reference for agents getting oriented in the vehicle assembly building. Like
docs/terrain.md and docs/aero.md, this is a map of what the code does TODAY,
not a spec: dated decisions live here with their reasons, and a law that
changes must change its sentence here in the same commit. Spot-checked against
the tree on 2026-12-23. Counts quoted below (the 57 e2e cases) are snapshots —
re-derive them (the habits section says how) rather than trusting the text.

Borders (know where they are before editing either side): docs/parts.md owns
the palette's behavior-tag vocabulary (#1551) and the thrust/TVC switch set
(#1554) this editor authors; docs/save.md owns the save slot's `ships/`
directory and the geometry fingerprint's load side; docs/camera.md owns the
camera handoff and the entry-angle decision; docs/sites.md owns the launch-site
roster the top bar lists; res/ships/README.md owns per-airframe design points.

## 1 · Where everything lives

| Piece | Where | Notes |
|---|---|---|
| Interaction layer | `src/vab.cpp` | physics-free picking (Bullet convex cast), the ghost, placement, launch, seats. All poses in the build ship's frame S. |
| Windows | `src/gameui_vab.cpp` | split out of gameui.cpp (#1464, `bae008b8`): top bar, the VAB panel, the Palette, the part window, the staging ladder + delta-v table. |
| Editor state | `src/game.h` `VabState` (`Game::vab`) | SESSION state, not save state: "the build tree round-trips through the ship-def files" (game.h). |
| Tree + file format | `src/shipdef.h` / `.cpp` | `BuildShip`/`BuildPart`, `solveEdge`, `save_ship_def`/`load_ship_def`, the fingerprint, `buildStability`/`buildPower`. |
| Staging math | `src/staging.h` / `.cpp` | `computeStaging`, `stagingSignature`, `autoStage`, the ladder steps, the undo stack. |
| Seat rules | `src/seatplan.h` | pure (`pruneSeatPlan`, `seatPlanProblem`) so the rules are unit-reachable, not e2e-only. |
| Scene row | `src/scene.cpp` `kScenes["vab"]` | live scene; state half `refreshVab`, paint half `paintVab` (`src/render.cpp`). |
| Keys | `src/events.cpp` `vabKeyActions`; slots in `src/keys.h` | Q/E rotate, Z flip, 5-0 views, C reset, Ctrl+Z staging undo, Del/X delete-vs-detach, Esc. |
| User ship dir | `src/datadir.h` `datadir::ships()` | `<data-dir>/ships/`; only the VAB touches it (grep, 2026-12-23). |
| Unit tests | `tests/test_shipload.cpp`, `test_staging.cpp`, `test_staging_dv.cpp`, `test_hooks.cpp` | all under `make test`. |
| e2e | `e2e/cases/vab/` (57 at writing) | `e2e/INDEX.md` "## vab (57)" says what each pins. |

## 2 · What the VAB is in the scene system

The Vab is a PUSHED scene (`SceneId::Vab`, scene.h), never a floor. Two doors:
the `GoVab` slot (`go_vab`, unbound by default since #1507 — the old "4"
bindings were removed and 63 beds now WRITE-bind it; events.cpp gates the
scene-jump slots on `gameRunning`), and the Space Center menu's "VAB" button
(`navSpaceCenter`, gameui_menus.cpp → `vabOpen` → `pushScene`). `goScene` pops
back to it when it is already on the stack.

It is a LIVE scene: `vabUpdateLive` runs `vabUpdate` then `tick` — "the sim
keeps running" is the toast, and `time_accel` is the only gate (scene.cpp's
SceneDef comment). Backdrop is `Backdrop::Studio`, windows are `kVabWins`
(uiwins.cpp: `W_VabTopBar`, `W_Staging`, `W_DeltaV`, plus the shared readouts
and Save/Load). TAB is the two raw-`Begin` panels' ("VAB", "Palette") only open
gate — they are not in the window table — and `drawVabUI` returns early
without it, so TAB hides the whole editor UI.

`refreshVab` (render.cpp): ref = identity (screen-up is world +Z),
`renderOrigin` = the build's fitted centre, pitch stops ±`Camera::kPitchLimit`
(a flight frame's `downLimit` would hold the editor's pitch to wherever the
last landed hull's stop was), and NO LOD pass (#212 — "running it here would
build ground collision around the build centre"). `paintVab` tints the selected
part orange and the hover/ladder-row part green, draws the ghost at 0.4 alpha,
and hangs an engine's shroud when a child sits on its exhaust face.

Camera handoff — docs/camera.md §4/§6 owns it, so only the border is stated
here: `pushScene` parks a `CameraSnapshot`; the VAB is the one scene that
re-poses the ANGLE after fitting the subject (#1519: `kVabEntryYaw` 0.785 /
`kVabEntryPitch` -0.209, via `vabAimCamera(g, true)` on entry ONLY);
`vabAimCamera(g, false)` — load, clear, C — fits the build and keeps the
player's angle. The six fitted orthographic views (#1229, keys 5-0) are
editor-only camera state, and `vabExit` drops the ortho box on the way out
because a box leaked into a world scene aborts `DrawOcean`'s assert (bed
vab/1229-b, `48db05e9`). Launch ends in `enterFlight`, which collapses the
stack and DISCARDS parked cameras (scene.cpp `setBaseScene`) — the next
`vabOpen` captures fresh.

## 3 · The node tree

The editor edits a `BuildShip` (shipdef.h), not the flight Vehicle: "The editor
edits THIS, not the flight Vehicle; launch converts it via build_ship. Poses
come from solveEdge, the same solver flight uses."

**What a part owns.** A `BuildPart` is an INSTANCE: a `const PartDef*` into the
shared catalog (the TYPE is referenced by name, never copied), an `id`, the
`parent` index, the EDGE data (`attach` mode, `parentNode`/`childNode` ids,
contact point+normal in the PARENT's local frame for surface edges, `angle`/
`roll`, `offset`, `shift` + the authored baselines), the round-trip fields
(`trim`, `funcs_off`, `health`, `undockAs`, `stage`), and the SOLVED
`localPos`/`localRot`.

**The one law: construction order.** `parts` is in construction order,
`parts[0]` is the root, and every `parent` must point at an EARLIER index.
That single rule is the whole validation — it catches dangling refs AND cycles
(shipDefFromJson's words: "The parent must already be defined: construction
order is the one rule that catches dangling refs AND cycles"), and
`recomputePoses` asserts `parent < i` as a tripwire ("Solving against a later
index would silently use that part's STALE pose"). Exactly one root is
guaranteed: the parser defaults entry 0's parent to -1 and refuses a parent
that is not defined before it, and `graftTree` asserts the same of a
subassembly ("a subassembly has exactly one root, at index 0"). The writer
names `parent` explicitly by id — "the load default (previous part) is a trap
for edited trees" — and emits parts in construction order, so parents precede
children in the file too; fuel-link rows go last.

**Poses are solved, never authored.** `localPos`/`localRot` are re-derived by
`recomputePoses` through `solveEdge` after every add/remove/re-orient.
`solveEdge` takes `shift` with NO default on purpose (#289): the two callers —
the editor's `recomputePoses` and flight's `build_ship` — cannot quietly skip a
field ("one solver for both" only holds that way).

**Nodes.** `Node{id, pos, dir, surface}`: at most one surface node per def; a
def with no authored nodes gets `synthesizeNodes()`'s `top`/`bottom`/`srf`
mints from the authored radius/height. The parse refuses duplicate node ids,
and a def over 64 nodes is refused at parse — `fillNodeTaken`'s assert is the
tripwire behind that rule, not the enforcer.

**Consumption.** A STACK edge consumes one node on the parent AND one on the
child (`nodeOccupied`); surface edges consume no stack port. `fillNodeTaken`
is the one-pass mask (#542) that both the green free-port gizmos and the
picker read, so "a dot cannot promise a port this picker then refuses";
tests/test_shipload.cpp pins the two answers bit-for-bit equal. An OCCUPIED
port is skipped by `pickVabNode`, so hovering one falls through to surface
attach.

**Tree ops keep the law.** `removePart`/`detachSubtree` remap the surviving
parents and re-solve; `detachSubtree` re-roots the subtree and clears its edge,
offset and shift ("a field describing an edge no longer walked only waits to
disagree with the next reader"), moves fuel links whose both endpoints are
inside, drops boundary-crossing ones, and the explicit controller follows its
part. `graftTree` appends a COPY and uniquifies ids (deletes leave holes;
`nextBuildId` skips them). Every editor target that addresses a part stores
the ID, not the index — `partWinId`, `partIndex`, `seatAssigns`, the staging
undo — because "the tree renumbers under the player's feet".

**Fuel links are virtual.** They leave the tree (`fromShipDef` keeps them as
records for the round trip) and nothing may hang off one: the parser refuses a
part parented to a link (e2e vab/256), including via the OMITTED `parent`
default — "real defs interleave link rows". The loop check
(`BuildShip::fuelLinkLoop`) partitions over fuel GROUPS exactly as
`build_ship` does, so a loop found in the editor is the loop build_ship throws
on (#292; §6, §11).

## 4 · Placement and snap

**Picking.** Per-part convex hulls built from the mesh's vertices, with
Bullet's margin explicitly ZEROED (`e1b45ae2`: the default 0.04 m margin
"inflates the convex raycast hit, floating a surface-attached part off the
parent's skin by exactly the margin"). The ray lives in the build frame S;
nearest hit wins; parts with no def are skipped.

**Two kinds of edge** (`AttachMode`): stack (`Down`/`Up`, node mating) and
`Surface`. The ghost resolves one per frame (`vabUpdateHover`): a free stack
node under the cursor → `attachNodes`; otherwise the child's surface node at
the hit point → `attachSurface`.

- **Stack mating** (`attachNodes`): positions coincide (pushed apart by
  `offset`), node dirs ANTI-parallel; the roll about the mating axis is
  resolved by the minimal arc aligning the child dir, then the pending roll
  (Q/E, on the 10° grid when angle snap is on).
- **Surface mating** (`attachSurface`): POSITION mates exactly like a stack
  port — "so stack and surface attach never drift" — but ROLL is pinned to the
  stack axes (child +Z parallel to parent +Z projected into the contact
  plane), not the shortest arc.
- **Snap grids** (shipdef.h): `kSnapLenM` = 0.1 m (contact height along Z) and
  `kSnapAngDeg` = 10° (clock angle + roll). Two independent palette checkboxes;
  holding Alt bypasses BOTH (`snapLen != alt`). `snapSurfaceContact` unifies
  the point's and the normal's azimuths "so a hull facet's quantized normal
  cannot cant the part".
- **Radial symmetry 1..8**: N-1 clones ring the hovered parent's own long axis
  carrying the SAME roll — surface placing only; a stack ghost prints
  "stack port: symmetry n/a".
- **Empty build**: the armed part becomes the ROOT anchored at the S origin
  (`244825ca`; the palette hint reads "LMB: anchor the ROOT at the origin").

**Which end mates (#1151, `147e13ca`).** `bestMatingChildNode` picks the
child's stack end whose dir best answers the parent's. Port-on-port AUTO-flips
("A player arming a port over a port means 'dock these two'"), and the player's
Z / flip-button choice is tied to the armed part (`ghostFlipArm`) and reset
after every placement. Flipping rewrites the edge and re-solves — "Poses derive
from the edge, so the whole subtree turns with it -- no separate state." The
log names the edge in the ids the file will carry: `port.top <-> port.top` is
nose to nose (a dock), `top <-> bottom` is one long adapter — so a case pins
the flip without reading a pose (vab/1151-d auto-flip, vab/1151-c the dock on
launch). Surface-mounted parts and roots refuse flip out loud.

**Placement nudges (#1047, `20be2aed`/`50761bbe`/`a11bc2dd`).** The part
window's buttons move **gap** (`offset`, along the attach axis / contact
normal) and **shift** (metres in the PARENT's frame — its Z is the parent's
stack axis, NOT the contact normal), 0.05 m a click, 0.5 m with Shift. Both
land in the SOLVED pose, so a child's row moves by the same amount as its
parent's. Gap clamps at 0 (the loader refuses a negative `"offset"`); shift is
unchecked BY DESIGN — "Nothing checks it: a floated-off part welds where the
builder left it." Reset returns to the part's AUTHORED baseline
(`authoredOffset`/`authoredShift` ride on `BuildPart`, because "a baseline
captured at card-open is thrown away by the same action it protects"), not to
zero.

**The root has no edge**: rotate, delete, detach and flip all refuse on it.

## 5 · Staging: the box, the ceiling, the undo

`BuildPart::stage` defaults to 1. The panel's number box CLAMPS to
1..`kMaxStage` (10000, shipdef.h): "a label outside the ship's own sequence
becomes the top of its staging order" — flight starts `activeStage_` at the
HIGHEST stage any part carries (vehicle.cpp), so an outlier fires on the FIRST
press. "#517 removed the cost reason for this ceiling, not the reason."

The loaders REFUSE instead of clamping: shipdef.cpp throws outside
1..`kMaxStage` ("a stage number outside the ship's sequence becomes its top
stage"), and the save refuses the same range (#496, docs/save.md §4). The
editor clamps so it cannot author what both loaders refuse — kMaxStage's
comment says exactly that.

A label's meaning is DERIVED, never authored (#970): `stageRoles(def)` =
engine | decoupler | chute bits — "the only places the sim reads it". A part
with no role fires nothing at a press and the ladder leaves it out (#1022),
though the label still moves where the counter starts (#1023).

The Staging window (`W_Staging`) is a LADDER (#1022, `35106fb7`): one rung per
label, ascending, "the FIRST press at the bottom rung"; the ^/v buttons move
one part (a TYPED undo entry) or a whole label (a bulk entry), clamped to the
SAVE range [1, `kMaxStage`]; a rung step also moves parts with no stage role so
they are not stranded. Auto-stage (#1012 numbers from the tree, #1031 ranks
cuts by the fuel chain, #1035 from-scratch ignores authored numbers) refuses
rather than guesses — "no decoupler" is NOT broken ("this ship has no decoupler
to split": a one-stage rocket, #1027); a looped parent chain, a decoupler
whose side is every part (#541) and more cut levels than 1..`kMaxStage` all
refuse with notes in the LOG, never the toast (a plan's note "runs past 160
characters -- twice the screen in the toast font", #1027).

Undo (#1013, `a41a1659`) is LABELS ONLY: "place, delete, detach and clear
destroy parts and are not on this stack." Recorded by part id (the vector
moves), typed-vs-bulk kind recorded not inferred (`e5c18a28`), reconciled not
overwritten (a part deleted or relabelled since the edit stays as it is, named
in its own toast), and no redo on purpose — autoStage is deterministic, so
re-pressing IS the redo. The stack dies with the build: load/clear wipe it
("an undo of a build that is no longer here is how a load starts putting old
numbers on new parts").

The delta-v table (`W_DeltaV`) is the BOOK, not the flight — --fleet-report's
words: "no drag or gravity loss". `computeStaging` is a burn simulation, "the
most expensive thing in the editor" (#293), so rows + label groups + the
id→index map are cached against `stagingSignature(build, gLaunch,
exhaust_scale)` — ONE signature per frame (#527), and a ladder step that edits
after the cache read drops the memo. `gLaunch` is the LAUNCH BODY's gravity
(the top-bar dropdown), not home: "the min-TWR 'cannot lift off' verdict
belongs to the launch body." The engine switches (#1554, `33e1a3dc`) are
authored HERE (panel checkboxes) and reach the table as they reach the laws:
"a cold engine is carried mass, not a burn" (docs/parts.md owns the pair).

## 6 · Launch: what the editor hands over, and what it refuses

`vabLaunch`'s order, with the code's own reasons:

1. empty build → "Nothing to launch";
2. prune the seat plan FIRST — "a detach and a launch in the same frame cannot
   see a stale entry" (seatplan.h, #288);
3. `toShipDef` → an in-memory ShipDef; `defPath` "" — "built in memory -- no
   file to respawn from";
4. `bed_refusal` BEFORE anything is built — "the same question --startship
   asks at its own door" (#291: the alternative is `spawn_vehicle` throwing
   inside an imgui handler, "a SIGABRT and a lost game");
5. pad scenarios pick a site (`find_launch_site`, "" = the body's first
   `VAB_LAUNCH_PAD`; the roster is docs/sites.md). An occupied pad ASKS
   ("Clear the pad?" — one deck, one ship, #231; the Question callback captures
   NAMES, never pointers, and its body/site lookups are asserted as invariants,
   pinned in tests/test_hooks.cpp);
6. a kerbal-rooted build refuses ("a staff member must be a single part");
7. the seat plan validates BEFORE the ship exists (`vabSeatProblem`: someone
   not standing on the pad, or named in two seats);
8. `place_vehicle_def` — a throw becomes "Launch refused: <why>", not an abort
   (#291);
9. non-pad scenarios `spawn_vehicle`; crew fills AFTER the reposition: named
   seats exactly, unassigned seats fly EMPTY (the pad's FIFO line stays), and
   no plan at all → `spawn_crew` auto-fills from the pad;
10. `select_vehicle`, consume the plan, `enterFlight`.

The build is NOT written to disk at launch — Save is a separate button, and
the launch path reads the in-memory tree, never a file.

## 7 · Seats: the crew plan

Right-click a part (a still, brief RMB — events.cpp's `kPickClickPx`/`kPickClickMs`)
opens the dossier window (keyed by `partWinId`, an ID) AND selects it. A
capsule's seats get one combo each, listing the pad's standing crew with shade
dots; a kerbal already in another seat of THIS build is greyed "(seated)".

`seatAssigns` is (partId, slot) → profileId, session-only — "ship files hold no
people" (#288). profileId 0 is a CHOICE, stored not erased: "erasing the last
entry would turn 'nobody in this seat' into 'never asked' and put the pad's
FIFO line aboard" (#287). `pruneSeatPlan` runs every frame (`vabUpdate`) and
before launch reads the plan; a dropped plan says so out loud and names the
part. `vabLoad` drops the whole plan and says so — the loaded design replaced
the seats they name. The window greys double seats; `seatPlanProblem` at
launch is the backstop for a stale plan.

## 8 · User ship files — and the two "ships/" dirs

Save writes `<data-dir>/ships/<name>.json` (`datadir::ships()`; `--data-dir`
overrides; `a7b571ad` "save user ships to the data dir, not the install
tree"). The name is the identity: `shipDefStem` reduces a path or a
`.json`-suffixed string to a stem, and save-as renames the SHIP, not just the
file (`35f4de01`, `0c212661`; e2e vab/132).

**Format** (`save_ship_def`, shipdef.cpp): an `ordered_json` with `name`,
`controller` (by id), `hull_margin`, `attitude`, then `parts[]` in
construction order — `parent` NAMED BY ID, `attach`, node ids, `angle`/`roll`
wrapped to [0,360), and `offset`/`shift`/`undock_as`/`stage`/`trim`/`funcs_off`/
`health` each OMITTED at its default ("a ship that switches nothing off and has
taken no damage stays byte for byte the file it was"); fuel links append last
as `{part, id, from, to}` rows. The round-trip contract is shipdef.h's:
"loading a saved tree reproduces its ids, edges and poses exactly" (pinned by
tests/test_shipload.cpp's round trip and e2e vab/59, vab/132).

**Read back by `vabLoad` ONLY.** Resolution (`shipDefFile`): an explicit path
first; a bare name tries the dev tree (`e2e/vehicles`, Game Debug only —
`221efecd` "the dev tree wins"), then the user `ships/`, then stock
`res/ships/` (the loader's error names the stock path when nothing exists).
Defs marked `"testship": true` hide from the picker unless `dev_vehicles`
(`shipDefIsTestship`; the checkbox "Dev vehicles in the VAB picker" lives in
Game Debug, gameui.cpp). Load REPLACES the build and leaves it untouched on
failure (vab.h) — a loader throw is caught and toasted, not swallowed.

The launch path reads the in-memory tree; `--startship` reads def files by
path; the save system never reads the user `ships/` dir. Nothing outside
src/vab.cpp and the picker roster touches `datadir::ships()` (grep,
2026-12-23).

**Border, the two "ships/"**: docs/save.md §10 — a save slot's `ships/`
(`<game>/<slot>/ships/<slug>.json`, `saveShipToJson`, swept by save_game's
orphan pass) is a DIFFERENT "ships" from the VAB's user dir; `saveShipBodies`
(save.h) peeks SAVE-slot files for the boot system sync, not the user dir. A
VAB-saved design enters a career only by being launched (`--startship` names
it by path) or copied into res/ships/ by hand.

**Trap:** `save_ship_def` writes with a plain `ofstream`, NOT
`datadir::writeJson` — the write-then-rename discipline (#304) that datadir.h
calls "the one way the game writes a JSON file" and docs/save.md §5 repeats
does NOT cover the VAB's writer. A crash mid-save can leave a truncated
`ships/<name>.json`, which `vabLoad` then refuses as a parse failure. (Known
gap, listed as a ticket candidate, not fixed here.)

## 9 · Geometry: what the editor sees, what the save pins

`geom_fingerprint` (#456): FNV-1a over what decides where solved poses sit —
the mesh's VERTEX POSITIONS as a set (#1182: a normals-only edit moved every
fingerprint before this fix), radius, height, and every attach node. It is
computed ONCE at catalog load (`load_parts_catalog`) and nothing writes it
afterwards.

**The editor never reads it.** The save records it per part and the load
refuses a mismatch — docs/save.md §4 owns that side, with
`--allow-part-geom-drift` as the escape hatch. What the editor shares with the
fingerprint is the mesh SCAN: `readMeshGeom` reads each .obj once and feeds
both the fingerprint's corner set and `PartDef::mesh_min/max`. Every editor
picture derives from that same scan: `vabFit` frames the build from
`mesh_min/max` (authored radius/height fallback for a part with no mesh,
"never zero"), the pick hulls come from the mesh vertices, and the hull-lift
row (#1108, `cc9edcbf`) projects `mesh_verts`. A moved mesh therefore moves the
editor's frame, its picks and the save's refusal together.

The editor has NO drift gate: loading a design whose mesh moved is legal —
poses re-solve off the new mesh (`recomputePoses`), and the part window's
"carries" rows re-read the running catalog. Only a SAVE pins a shape.

## 10 · What the editor prices — and what it does not

**There is no funds, no tech tree, no purchase cost**: every catalog part is
free to place. The numbers the editor prints are ESTIMATES re-derived from the
running catalog plus the run's CLI knobs, never prices:

- the staging BOOK (dv/TWR per stage — §5), with `exhaust_scale` scaling thrust
  only, never burn;
- the EC balance (`buildPower`, #644): gen / const / store / solar APERTURE
  (#1050 — the pad has no sky to point a panel at) / wheel rating, with the
  at-rest and full-drums verdicts (#647's 1 W guard, #642/#654's gate);
- aero stability (`buildStability`, #499): the flight law's own `LiftSlopeSum`
  at straight-ahead flow, launch-COM convention, root axes, the ±0.005 SM
  verdict shared with the flight window (#1106), and the hull-lift seen/shown
  split (#1108).

One law keeps the pad honest: `buildStability` takes `dragCd` and
`hullLiftScale` as PARAMETERS with NO defaults — "a pad that guessed them
prints a pair the flight pass does not owe."

## 11 · Refuses vs clamps vs silently allows

**Refuses, in the code's own words** (toast or `[vab]` log line):

- root: "Cannot delete the root part" / "Cannot detach the root part" /
  "%s is the root -- it has no stack end to mate" / "the root has no edge to
  spin";
- flip: "surface-mounted -- it has no stack ends" / "%s: %s names no node on
  %s" (an older file or a hand edit — "Flipping would guess at the axis, so
  leave the edge alone") / "has one stack end -- nothing to flip";
- links: "Source and destination must differ" / "%s already feeds %s" /
  "Fuel links cannot form a loop: %s" / "This design already has a fuel-link
  loop: %s -- delete a link" (a def loaded off disk can arrive ALREADY looping
  — naming that loop would blame the player for a link they did not make) /
  "The link source is gone -- click it again" (link mode outlives a delete) /
  "The catalog has no \"fuel_link\" part";
- launch: "Nothing to launch" / the bed's own refusal sentence / "'%s' is
  kerbal-rooted but has %d parts" / the seat plan's sentence /
  "Launch refused: <place_vehicle_def's what>";
- auto-stage: "Auto-stage: this ship has no decoupler to split" (a one-stage
  rocket, not a failure — #1027) / "Can't auto-stage this ship";
- files: "Save FAILED: empty name" / load failures (empty name, loader throw,
  "no parts").

**Clamps**: the stage box and the ladder steps to [1, `kMaxStage`]; gap- at 0;
the 10 cm / 10° snap grids (Alt bypasses); ship-file `trim`/`health` clamp on
the read side (docs/parts.md, docs/save.md).

**Silently allows — the traps**:

- `shift`: nothing checks it — "a floated-off part welds where the builder left
  it." A LARGE but finite shift (`[1e308,0,0]` passes the parser's finite
  guard) overflows the pose to inf; the tripwire is `Vehicle::rebuildCompound`'s
  finiteness assert at build, not the editor.
- `trim` / `attitude` / `controllerId` / `undockAs`: round-trip, NOT editable —
  "dropping it here would silently delete an authored or in-flight trim the
  moment a ship goes back through the VAB". The VAB "has no way to author a
  pre-docked pair yet; it can only fail to lose one."
- fuel links inside one group move nothing, and a link ending on a barrier
  crosses a wall that never drains — neither is an edge in `fuelLinkLoop`, so
  neither can close a loop it appears to.
- `vabLoad` failure leaves the current build untouched; Clear ASKS first and
  KEEPS subassemblies; detaching a LONE part deletes it instead of stashing
  ("the palette already has it", `122e72cd`).

## 12 · Asserts — the invariants the code trusts

The pattern matches docs/save.md §9: asserts mark what the validators
guarantee, so a violation is a code bug; player-facing errors refuse with a
sentence. The VAB side:

- `recomputePoses`: `parent < i` — "a tripwire, not a fix".
- `fillNodeTaken`: ≤ 64 nodes per def (behind the parse rule).
- `graftTree`: "a subassembly has exactly one root, at index 0".
- `fromShipDef`: a parent index always maps — load_ship_def refused a link
  parent, so an unmapped index means the def never went through it.
- `vabClearBuild`: "clear runs only while the editor is up".
- `vabLaunch`: the pad body and site outlive their Question card ("a Question
  outlived the system it was asked in" — tests/test_hooks.cpp pins both); the
  named seat and the taken suit resolve ("checked above").
- `partitionFuelGroups`: "A parent outside the tree is a bug, not a state."
- gameui_vab.cpp: the launch body exists (the loader refuses a system whose
  home body is missing); the ladder's grouped count == parts.size() and
  `partIndex.size()` == parts.size() (#527 tripwires — "count them BEFORE the
  loop, or the assert is a post-mortem, not a guard"); a pad suit always wears
  a roster entry (id 0 belongs to "Empty", a plan marker, not a person).
- camera: `toOrbit` landed in CAM_ORBIT; every keyed view pose is square.

## 13 · Re-derive, do not quote

- **e2e**: `python3 e2e/run.py vab/52 vab/56` — selectors are case numbers
  under `e2e/cases/vab/` (57 at writing; `e2e/INDEX.md` "## vab (57)" says what
  each pins). The directory is not only the editor: vab/190, vab/191, the
  vab/817-* and vab/818-b and vab/1520-* cases pin the `--startship` door that
  SHARES the editor's launch refusals (`bed_refusal`, site resolution).
- **Reaching the editor offscreen**: there is NO boot flag. `--vab` and the
  `--vab-place`/`--vab-arm`/`--vab-link`/`--vab-load`/`--vab-save` hooks were
  all retired in favour of driving the UI (`f938cb93`, `1b524c51`, `7f9be59e`,
  `bfd46478`, `57353d6f`; `87b870ef` "The suite launches by clicking LAUNCH").
  The e2e route: `WRITE settings.json {"keybinds": {"go_vab": [{"sc": 33,
  "mods": 0}]}}` (sc 33 = the "4" key, unbound by default since #1507), boot
  Title Menu → New Game → Start, then `--sim-press 2600,0,4`; or `--ui-click`
  the Space Center menu's VAB button. `--startship` boots straight into FLIGHT
  — it is the other door, not a way in.
- **Driving**: `--ui-click AT,"VAB TopBar/LAUNCH"` (window/label paths; palette
  rows carry the def's `##` id — "Capsule (2m)##capsule"); `--ui-list MS` dumps
  the live window+label+rect registry (the source of truth for paths);
  `--ui-scroll` for a below-the-fold roster row (vab/308); `--ui-focus
  MS,PART#NODE` parks the cursor on a build part's STACK NODE (#1245 — the
  part's origin sits further in than its nodes do, and the 24 px picker radius
  `kVabNodePickPx` is shared with the aim's verifier); `--sim-mouse` for a bare
  3D click (960,540 at 1280x720 — the Palette's 300 px width exists so that
  pixel stays reachable, #1551); `--ui-type` for the save-name and filter
  fields.
- **Unit**: `make test` — test_shipload (tree laws: parent-before-child,
  `nodeOccupied` ≡ `fillNodeTaken`, the round trip, the fingerprint sweep),
  test_staging + test_staging_dv (the burn math), test_hooks (the
  Question-callback invariants vabLaunch's pad-clear card relies on).
- **CLI dials**: `--stage-dump MS` prints the staging tree of `g.vab.build`
  when the editor holds one, else the active hull (#1009); `--fleet-report`
  scores every res/ships/ hull with the editor's own `computeStaging` and
  exits; `--data-dir tmp/vabtest` puts the user `ships/` where a case can read
  it; `--dev-scenarios` adds the dev beds to the scenario dropdown;
  `--exhaust-scale`/`--drag-cd`/`--hull-lift-scale` feed the pad estimates
  (§10's no-default rule).
- **Manual**: `SDL_VIDEODRIVER=offscreen ./osp --timeout 8 --data-dir
  tmp/vabtest`, bind or press `go_vab`, Save, then read `tmp/vabtest/ships/`.
  Audit any log with `python3 utils/outputaudit.py <log>`.
- **History**: `git log --oneline -- src/vab.cpp src/gameui_vab.cpp` (and
  src/shipdef.cpp for the tree laws). The `[vab]` log lines ARE the e2e
  anchors — place/flip/select/link/save/load/launch/undo/autostage/"camera
  aimed"/"view" — each `fflush`'d because stdout is block-buffered under the
  harness.

## 14 · Dated decisions

Harvested from `git log -- src/vab.cpp src/gameui_vab.cpp src/shipdef.cpp`;
SHAs are commit abbreviations, dates are author dates. Revocable on purpose —
disagree with the reason, not with the file.

- `041c23a8` 2026-09-15 — scene switching with camera parking: the editor is a
  pushed scene, not a mode flag; the flight camera is handed back on pop.
- `b97507be` 2026-09-15 — raycast picking, port snap, ghost preview,
  click-to-place: the pick is Bullet's convex cast against per-part hulls, in
  the build frame.
- `2cc2a84b` 2026-09-15 — occupied stack ports refuse new attachments: a
  consumed port falls through to surface attach instead of double-mating.
- `70b592e1` + `c902d959` 2026-09-15 — radial symmetry and the 10 cm / 10°
  snap grids, with the distance/angle toggles SPLIT and Alt bypassing both:
  one toggle for both would force a player to unsnap everything to nudge one
  thing.
- `dddbfb8f` 2026-09-15 — fuel links are two-click 3D edges with overlay
  lines: a link is a record, not a pose.
- `41ef4320` 2026-09-15 — subassemblies: detach stashes a COPY; placing grafts
  copies, so the stash outlives the build it came from.
- `244825ca` / `5c311495` 2026-09-17 — root placement in an empty build; load
  REPLACES the build (merging would mix two designs' edges).
- `a7b571ad` / `35f4de01` 2026-09-24 — user ships live in the data dir, and a
  ship's identity is a NAME, not a path.
- `e1b45ae2` 2026-10-05 — the pick hulls' Bullet margin is zeroed: the default
  0.04 m floated surface-attached parts off the parent's skin by exactly the
  margin.
- `a65c5d12` 2026-10-10 — world pads from JSON + the VAB launch-site picker:
  the site is a building id, "" = the body's default.
- `69905109` 2026-10-11 — a launch onto an occupied pad ASKS (#231): one deck,
  one ship; nothing silently relocates.
- `e9e3b99c` 2026-10-17 — a fuel-link loop is refused AT THE CLICK, not at
  launch (#291): build_ship throws on a loop, and a throw inside an imgui
  handler is a lost game.
- `57353d6f` + `87b870ef` 2026-10-19 — the top bar is drivable, so
  --vab-load/--vab-save and the action hooks are gone: the suite drives the
  widgets, not backdoors.
- `ec7696de` 2026-10-19 — the click half runs after ImGui::Render
  (`vabClickAfterUI`): WantCaptureMouse must be THIS frame's, or a click aimed
  at the palette places a part through it.
- `221efecd` 2026-10-21 — the dev tree wins in ship-def resolution (#355): a
  dev def can stand in for stock.
- `35106fb7` + `a41a1659` 2026-11-19 — the Staging window is a LADDER (#1022)
  and a staging edit takes ITSELF back (#1013): labels only, recorded by id,
  no redo (autoStage is deterministic).
- `20be2aed` / `50761bbe` / `a11bc2dd` 2026-11-28 — the part window names the
  frame it moves in (#1047): shift is in the PARENT's frame, children ride the
  solved pose, reset returns to the part's baseline, not the card's.
- `147e13ca` + `5d7be1a5` 2026-11-28 — a port can face another port (#1151)
  and the stacking click aims at the NODE (#1245): the auto-flip rule and the
  `PART#NODE` aim syntax.
- `8640cdc3` 2026-11-27 — six fitted orthographic views (#1229): reading an
  airframe's plan without perspective lying about it.
- `bae008b8` 2026-12-08 — the VAB windows split into their own TU (#1464):
  editing ops in vab.cpp, drawing in gameui_vab.cpp.
- `59dc8993` / `0ba12a18` 2026-12-12 — the editor frames the build itself on
  entry (#1519): inheriting the leaving scene's angle made part clicks depend
  on where the player came from.
- `05ab1e1e` / `f5075235` / `de8ae28c` 2026-12-14 — the parts list says what
  each part does (#1551) and the palette's frame grows with its font/DPI: a raw
  `Begin` never sees ui::Manager's seed scale.
- `33e1a3dc` 2026-12-14 — the editor authors per-engine switches (#1554): a
  hull comes with its engine config; a cold engine is carried mass, not a burn.
- `48db05e9` 2026-12-23 — `vabExit` clears the ortho box: a box leaked into a
  world scene aborts DrawOcean's assert (bed vab/1229-b).

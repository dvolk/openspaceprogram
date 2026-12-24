# Buildings: catalog, instances, driven poses, and the bubble

Reference for agents getting oriented in the building system. Like
docs/terrain.md and docs/science.md, this is a map of what the code does TODAY,
not a spec: dated decisions live here with their reasons, and a law that changes
must change its sentence here in the same commit. The Venus platform figures
quoted below are a snapshot of the authored fragment — re-derive them
(section 10), do not trust the text.

Companion docs: docs/sites.md owns the ROSTER (which sites exist, at which
coordinates, how they moved); this doc owns the LAWS that turn a JSON row into a
placed, driven, frame-carrying building. docs/save.md §3 owns the save pose's
`building` id; docs/eva.md §4 owns deck-as-ground inside a bubble;
docs/ground-contact.md §1 owns the deck branch of the wheel's ground law.

## 1 · Where everything lives

| Piece | Where | Notes |
|---|---|---|
| Catalog loader + instance law | `src/buildings.cpp`, `src/buildings.h` | `BuildingDef`, `WorldBuilding`, parse/validate/place, `stripWind`, `find_launch_site`, `groundLineProbe`. |
| Air pose law (pure) | `src/buildingair.h` | glm + equirect only: drift, pose, frame state. Testable without physics. |
| Orbital pose law (pure) | `src/buildingorbit.h` | glm + orbit only: conic propagation, LVLH/sky-fixed attitude, spin. |
| The instance | `src/terrain.h` (`StaticBuilding`) | `tickPose`/`tickFrame` dispatch into the two pure headers; `poseFrame`, `writeColliderPose`, `spawnOrigin`. |
| The data | `res/data/buildings.json`, system JSONs + fragments | 5 catalog types at writing; instances under `world_buildings` / `world_buildings_files`. |
| The clock + gate | `src/tick.cpp` (substeps), `src/game.cpp` (`driveBuildingPoses`, `gateBuildingColliders`) | Driven poses advance on the substep clock; colliders gate on proximity. |
| Consumers | `src/vab.cpp` (site picker), `src/gameui_atlas.cpp` (site rows + ranked strips), `src/gameui_map.cpp` (station rings), `src/vehicle.cpp` (spawn onto a site), `src/save.cpp` (site name + pose `building` id), `src/scene.cpp` (hub overlook, #1509) | All resolve by id or label, never by pointer. |
| Unit tests | `tests/test_buildings.cpp`, `tests/test_buildingair.cpp`, `tests/test_buildingorbit.cpp` | The first also runs the `--survey` site grading. |
| e2e | 18 cases across flight/save/render/ui | Listed in section 10. |

## 2 · Catalog and instances: one type, many names, one id

A `BuildingDef` (catalog, `res/data/buildings.json`) is a TYPE: name, mesh,
texture, and an optional `collision_mesh` — the balloon platform's deck collides
while its balloons are visual only, so the type carries a deck-only collider.
Five types at writing: `space_port`, `runway`, `station`, `spacedock`,
`balloon_platform`. The catalog is global; instances are not.

A `WorldBuilding` (instance, system JSON) references the type by name and adds
everything placed: `id`, `body`, degrees (lat/lon or the orbit/air block),
`height_m` (origin above terrain along local up), `heading_deg` (spin about
that up), `length_m` (deck extent, CENTRED on the origin — a strip's origin is
its MIDDLE, #1246), flags, and `bubble_km` (the driven building's SoI bubble,
#850). Two identity laws, both load-bearing:

- **`id` is unique across the WHOLE SYSTEM** (#890): the VAB picker,
  `find_launch_site`, the pad lists and save.cpp's keys all resolve by id, so a
  second building with the same id silently shadows the first. One check
  (`checkUniqueBuildingIds`) serves both writers — parse of a merged list and
  validate of a hand-built one — so their scopes cannot drift apart.
- **`display_name` is NOT unique**: placement renames a clash with " #2"/" #3"
  (`dedupBuildingName`, the same rule `vehicle.h:dedupVehicleName` uses on
  spawn), and the rename `warning:` names the building that already owns the
  label — the half the file's order hides. Two buildings in one system that
  answer to one label are ONE transfer target: the identity is {label, kind}
  with no body term (transferplanner.h `TargetRef`), #883.

`label()` resolves display_name, else the catalog label, else the type — the
same chain everywhere, so a row cannot disagree with its dossier.

## 3 · The parse law: what throws, and what is kept

`parse_building_array` (buildings.cpp) is strict and every throw names the file
and field. The laws worth knowing:

- `id`, `type`, `body` required; numeric fields must be FINITE (a `NaN
  heading_deg` driving an air pose is a NaN pose).
- **Longitude is bounded, the spelling is kept** (#1315): `lon_deg` must be in
  [-360, 360] but is stored as authored — a pad may write -44 or 316 for the
  same meridian and the dossier echoes whichever it wrote. Past one turn the
  number is not a meridian anyone can read, so the refusal names the wrap.
- **Three mutually exclusive placements**: surface `lat_deg`/`lon_deg`, an
  `orbit` block, or an `air` block — mixing them throws. `attitude`/`spin` are
  orbital-only; an air platform holds its `heading_deg`.
- `orbit`: positive finite `alt_m`; `attitude` is `body-fixed` (default,
  nadir-pointing) or `sky-fixed` (constant inertial); `spin.axis` must be
  nonzero and is normalized.
- `air`: `alt_m`, `lat_deg`, `lon_deg` all required; **|lat| <= 85** — the
  drift rate divides by cos(lat), and a polar platform is a singularity, not a
  place a platform drifts through. The body must carry a wind-bearing
  atmosphere (validate, section 5).
- `length_m` must be non-negative: `hsi::measure()` puts a strip's approach
  threshold at `length_m/2`, so a negative value would move it to the wrong end.
- **Fragments come FIRST** (`parse_world_buildings_all`): a system JSON may
  name site files under `world_buildings_files`; `find_launch_site`'s default
  is the first `VAB_LAUNCH_PAD` in the MERGED list, so an inline pad can never
  pre-empt a site file's chosen default. Fragments may not nest (a typo would
  become an unbounded merge), and an empty fragment list is a typo that would
  silently drop the site list — both throw.

## 4 · Three kinds of placement

**Surface** (the majority): static scenery. `origin()` is the terrain height
under `dir` plus `height_m`; the pose is set ONCE (`setPosRot`) with
`buildingOrient` = `faceAlong(up)` spun by heading about local +Z. No bubble
frame, no driven tick — a parked hull never moves.

**Orbital** (`buildingorbit.h`): the JSON's circular spec (alt, inc, raan,
phase) is authoring sugar — `circularEpochState` turns it into a full (pos,
vel) epoch state, and the engine propagates it as a Kepler conic. The pose is
DRIVEN from the orbit every tick in the body's INERTIAL frame, never by forces.
Attitude is the base mode — `BodyFixed` (LVLH, nadir-pointing; an on-axis dock
port only rolls about its normal, so it stays dockable) or `SkyFixed`
(constant inertial, a telescope) — plus a constant spin about a LOCAL axis.
`stateAt` asserts the orbit circular for body-fixed: LVLH tracks at the mean
motion about +Y in the LVLH axes, constant in local axes ONLY for a circular
orbit (#850).

**Air** (`buildingair.h`): a balloon platform holds its authored latitude and
altitude and drifts east at the zonal wind sampled ONCE at the anchor —
exact only for a steady, purely zonal wind; north/up wind and band-crossing
are not advected in v1 (the placement warns and drops them). The drift rate is
`east / (r cos lat)`; longitude wraps through `equirect.h`'s one wrap law. The
attitude is the CONTINUOUS local-horizontal basis [east | north | up] turned by
heading — NOT `buildingOrient`/`faceAlong(up)`, whose discrete roll-axis pick
snaps ~90 deg when a moving up crosses a pick boundary. Heading 0 puts the
deck's +X east; heading pi puts it west, into the wind (the shipped Venus
platform authors 180).

Everything in both driven headers is a pure function of the sim clock `t` —
never an accumulated phase — so a save/load or warp hop reproduces the pose.

## 5 · Validation and placement: refuse before the teardown

`validate_world_buildings` runs everything `place_world_buildings` can throw
on, WITHOUT instantiating or needing physics. A cross-system load runs it on
the incoming system so a bad definition refuses BEFORE the switch tears the
running game down (#302): a throw from inside the placement loop lands after
the teardown. It checks the type exists in the catalog (naming what IS
available), the body exists, an air platform has a physical wind-bearing
atmosphere below its float altitude, and — for both driven kinds — **the
bubble stays clear of the terrain**: inside it the deck IS the ground, so one
reaching the surface gives two in a frame (checked against `reliefBound`).
`place_world_buildings` validates first, then places in file order, skipping
ids already placed (installSystem places again after the switch, #850).

The two driven branches land the SAME way (`attach_driven_building`, #1418):
out of the world (`RemoveBody`), pose evaluated at t=0, then the bubble node
hung off that pose. The ground branch is deliberately not this — a parked hull
never moves and carries no bubble.

## 6 · The driven clock: substeps, not frames

Driven poses advance on the PHYSICS substep clock (`tick.cpp`): each substep
re-evaluates `tickPose` at `tSub`, and the last substep lands exactly on
`g.time` — no boundary jump. `World::driveBuildingPoses` covers the frame-rate
pass (and a paused game, so a spawn is observable — flight/860). The collider
stays STATIC, never kinematic: a teleported kinematic body did not block the
ship in this Bullet build (#848, still open). `writeColliderPose` writes the
live deck at the ORIGIN of the building's OWN frame — a ship that can touch
the deck is inside the bubble, so the deck is genuinely at rest there and
zero-velocity static bodies grip (#850).

**The proximity gate** (`gateBuildingColliders`): driven buildings are
collider-less scenery until a ship comes near — `prox_fly_on` 2000 m engages,
`prox_fly_off` 10000 m releases (cli.h defaults, `--prox-fly-on/off`). ANY
live ship counts, not just the active one; other railed ships need no collider
(a frozen park rides its building's frame, not the deck). The pose is written
BEFORE `AddPhysicsBody`: Bullet's broadphase proxy is built from the transform
at add time, so a teleport after the add stays invisible to rays until the
first sim step (#850). `groundLineProbe` pays the same tick for the same
reason. The `[bldg]` log row (dbg_log) is the run-time oracle for pose and
`live=`.

## 7 · The bubble: a building's own frame (#850)

A driven building carries a frame node of radius `bubble_km`: a child of
`poseFrame()` (the body's INERTIAL frame for orbital, its ROTATING frame for
air), owned by the building. `attach_bubble_frame` re-clocks the node to the
parent's `rail_time` — a node minted into an already-running tree would
otherwise fail moveToFrame's epoch assert when a wake hops a hull into it —
and installs the `driven_tick` hook so the node clocks at the tree's instant
for every caller. `tickFrame` feeds `stateAt`'s pose + velocity + acceleration
+ own spin through `Frame::SetDrivenState`, which composes the parent spin's
Coriolis and centrifugal terms and sets the gravity centre to the body
(`-pos`): the -A term built from the Kepler acceleration is what makes a ship
at rest in the station's frame weightless.

`isNonInertial()` counts a building node even at zero total omega — a sky-fixed
station is in free fall — so gating fictitious forces on omega alone would be
wrong. Surface pads get no node: on the ground the planet's frame is enough.

What rides the bubble: the save pose (`building` id, save.md §3), moveToFrame
(vehicle.cpp re-expresses a hull into the node), EVA's deck-as-ground law
(eva.md §4), the wheel's deck branch (ground-contact.md §1), the transfer planner's
station rows, and the map's station ring — which propagates with `orbMu`, the
same mu `tickPose` integrates the pose with, so the ring and the pose cannot be
divided between two bodies.

## 8 · Spawn and the launch-site law

`find_launch_site(body, siteId)`: that pad if it carries `VAB_LAUNCH_PAD`,
else the body's FIRST such pad for an empty id. A named site that is missing,
or is a building that is not a pad, is a config error (nullptr), not a request
for the default. Consumers: the VAB picker (`vab.cpp`, `g.vab.siteName`),
`--startship ...,site=` (e70d467c), the save's site name (save.cpp reads the
same data one stage earlier), and the hub's overlook target (scene.cpp, #1509).

Spawning onto a site (vehicle.cpp) is per-kind:

- **Air**: the ship rests on the deck AT REST in the platform's bubble —
  `moveToFrame(site->frame)` re-expresses the hull, then the velocity is zeroed
  IN the bubble (zeroing before would transform a rot-rest velocity, which is
  the wind, not rest). No wind velocity is inherited: the deck is static.
- **Orbital**: 50 m clear of the hull along the dock's local -Z ("above" a
  body-fixed dock, nose toward it), identity attitude — the bubble axes ARE the
  dock's attitude. A ship at rest off the dock drifts on the relative
  (Clohessy-Wiltshire) dynamics; true station-keeping is docking's job (#848).
- **Surface**: `setPosRot` at the pad pose.

`spawnOrigin()` stands a hull on a strip 10% in from the end its long axis
points away from (`kRunwaySpawnFrac` 0.10, #1533/#1246), leaving 90% of the
deck ahead of the nose; a point pad (length_m 0) answers its own origin.

## 9 · Strip facts: bearing, wind, and the dash rule

`stripWind` (buildings.cpp) answers the two facts a pilot picks a runway with,
for the VAB picker and the atlas's site rows + ranked strip list (#1329):

- **The bearing is DERIVED, not `heading_deg`**: `heading_deg` is a spin about
  local up off `faceAlong`'s discrete axis pick, NOT a compass bearing (#1247,
  still open). `poseOrient[0]` IS the deck's long axis — the axis the RUNWAY
  spawn branch points a gear'd hull's nose along — so quoting it makes the row
  the same quantity `[surfinfo]` prints (live at Heathrow: "strip 259.7" beside
  a spawned hull at hdg=259.658). Bearing is clockwise from local north.
- **The wind is the site's own**: the NARROWEST authored band covering the
  place, sampled at the DECK's altitude (wind rows are keyed by altitude, not
  the datum's). `+along` is a TAILWIND, `+across` blows toward a pilot's RIGHT
  — the same side spelling `[grndlog]`'s arm= and Fright= use, so the row and
  the force the hull pays agree.
- **Absences DASH, never 0**: a pad or a driven (air/orbital) pose has no
  takeoff direction (`strip=false`), and a body with no wind rows has no wind
  to ask (`wind_valid=false`). A zero would read as "the strip points north"
  or "a calm day" — exactly wrong next to a body with no atmosphere (#1294;
  the in-code citation used to say #568, which is the skiff-airframe ticket —
  corrected here and in the comments).

## 10 · Re-derive, do not quote

- **Unit**: `tests/test_buildings.cpp` — catalog parse, the instance laws,
  `buildingOrient`, deck boxes not clearing each other (#1275), banks letting
  a wheel off the deck without a kerb (#1261), datum figures (#983), label
  uniqueness, and the `stripWind` block hand-derived at lon 0/lat 0. It also
  runs the `--survey` grading (the number a new airfield is chosen by and the
  number the check enforces are the same walk) and `azimuthFromEast()`, which
  prints what a heading means as an angle from east.
  `tests/test_buildingair.cpp` / `tests/test_buildingorbit.cpp` pin the pure
  laws. All run under `make test`.
- **e2e** (18 at writing): flight/854 (station propagates), flight/858-860
  (platform spawn rests, drifts, paused-present), flight/873-c + 873-transfer
  + ui/873-d (station as transfer target), flight/883 x2 (twin labels),
  flight/1243-b (HSI points at the strip it chose), flight/1533-a (ten-percent
  spawn), flight/1535-a (wheel takes the higher ground), save/264 (bad
  building refuses before the switch), save/867 (cross-system bubble load),
  render/892 (radial pair in a tipping bubble), ui/1294-a (atlas names every
  strip), ui/1329-a/-b (ranked strips; windless dashes).
- **Log**: `[bldg]` rows (dbg_log) give pose + `live=`; `[gline]`/`[glinesum]`
  are the ground-line probe; `--atlas-dump` prints the site rows and
  `hidden=`.
- **The Venus platform**: `res/data/venus_launch_sites.json` — lat 10, 56 km,
  heading 180, riding Venus's ~86 m/s superrotation (a lap in ~5 days); 56 km
  is the shirt-sleeves band just above the 55 km cloud deck. Snapshot:
  re-derive from the fragment and `reports/air-buildings2026_11_14`.
- **History**: `git log --oneline -- src/buildings.cpp src/buildings.h
  src/buildingair.h src/buildingorbit.h` is the dated-decisions quarry.

## 11 · The ground-line probe (--ground-line)

`groundLineProbe` (buildings.cpp, #1535/#1537) walks a line across one site
and prints BOTH ground answers a wheel's law gives — `ray=` the collision
world (a deck's hull, or nothing) and `ana=` the analytic fall-through — then
exits. Spec `SITE,ALONG_M,AZ_DEG,LEN_M,STEP_M`, bounds ALONG in [-10000,
10000], LEN in [0, 10000] and STEP in [0.05, 100]; a driven site is refused
(no deck to walk). `ray=` and `ana=` hand off at a collider outline, and the `wheel=`
column is `wheel::strutGround` — the same call `Vehicle::groundContact` makes
(#1537: one spelling for both). It is a tool, not a law: no e2e bed walks it;
#1535 (the wheel's ground jumps on the runway bank) and #1537 (no test puts a
wheel over the buried bank) are the open work this probe exists to measure.

## 12 · Dated decisions

Harvested from the real history; SHAs are commit abbreviations, dates are
author dates. Revocable on purpose — disagree with the reason, not with the file.

- `a65c5d12` 2026-10-10 — world pads come from JSON, and the VAB gets a
  launch-site picker: places are data, not code.
- `ae9a7e19` 2026-10-11 — `world_buildings_files`: site lists live in their own
  fragments, and the real Earth launch sites arrive.
- `bbd23547` 2026-10-18 — nothing that can refuse a switch may run after the
  teardown (#302): validate before the switch, not inside the placement loop.
- `0c31c658` 2026-11-14 — orbital buildings: space docks and stations you can
  spawn from and fly to; the pose is a driven conic, never forces.
- `c7c4f5d4` 2026-11-15 — air-relative buildings: a balloon launch platform in
  Venus's clouds; the drift rate is sampled once, v1 rides the zonal component.
- `38059a95` 2026-11-15 — buildings carry their own frame (#850): a landed
  ship rests like on a planet; the bubble node, the static-at-origin deck, and
  the pose-before-add rule all land here.
- `9b948c4a` 2026-11-16 — two stations sharing a label are one target: names
  dedup at placement (#883), the spawn-side rule copied rather than invented.
- `283ba12b` 2026-11-20 — one rule for one building id, stated in one place
  (#890): the merged-list check serves parse and validate alike.
- `ca03d33e` 2026-11-28 — a strip says how long it is, and the ruler starts at
  its threshold (#1246): the origin is the deck's middle, the approach measures
  from `length_m/2`.
- `28f285e3` 2026-12-01 — picking a strip says its bearing and where the wind
  blows (#1294): bearing derived from the pose axis, wind at deck altitude,
  absences dash. (The commit's #1279/#568 citations were transpositions/mis-
  hits; the bearing law is #1247 and the dash rule is #1294's own.)
- `92ef6155` 2026-12-01 — a survey row names a meridian; a pad file cannot push
  lon a turn past it (#1315): bounded magnitude, kept spelling.
- `d63eac54` 2026-12-07 — one attach path for the two driven building kinds
  (#1418): the bubble rules live in one sequence, not two branches.
- `631f5138` + `8ddc7681` + `e79303a6` + `c7b4f174` 2026-12-13 — the
  ground-line probe prints both answers a wheel's ground law gives, the wheel
  takes the higher of collider and terrain, every column is named and bounded
  (#1535), and one `strutGround` spelling serves probe and wheel (#1537).

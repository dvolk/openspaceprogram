# Kerbin's launch sites: what is authored, where it moved, what a parked hull reads

Reference for case headers and tests. When a bed quotes a pad's heading, its height, or
the altitude its hull parks at, the derivation lives HERE once; the bed keeps only its own
tolerances and the one figure it pins. Numbers below are snapshots from one boot -- re-derive
(section 5) rather than trusting the text.

## 1 · The roster a bed stands on (`e2e/fixtures/world/res/data/ksp_launch_sites.json`)

Every bed runs against the fixture world (`--res-overlay e2e/fixtures/world`), so this is the
table a bed leans on. The shipped file (`res/data/ksp_launch_sites.json`) carries the seven
unmarked rows at the same coordinates verbatim; the eight *fixture only* rows exist to give
beds ground to stand on, and every one of them moved in #1655 off a spot the generator had put
under its own sea.

| id | lat_deg | lon_deg | height_m | heading_deg | length_m | flags |
|---|---|---|---|---|---|---|
| `main_space_port` | -12.85 | 89.65 | 1.75 | 50.0 | -- | VAB_LAUNCH_PAD |
| `ksc_runway` | -12.7 | 89.5 | 2.82 | 0.0 | 2000 | VAB_LAUNCH_PAD, RUNWAY |
| `polar_pad` | 88.8 | 171.4 | 5.00 | 0.0 | -- | VAB_LAUNCH_PAD |
| `antipodal_airstrip` | 20.8 | 275.2 | 2.99 | 10.0 | 2000 | VAB_LAUNCH_PAD, RUNWAY |
| `moho_pad` (Moho) | -15.0 | 60.0 | 1.90 | 140.0 | -- | VAB_LAUNCH_PAD |
| `north_pad` | 46.4 | 256.8476 | 2.91 | 90.0 | -- | VAB_LAUNCH_PAD *fixture only* |
| `north_airstrip` | 46.4 | 256.8 | 3.58 | 40.0 | 2000 | VAB_LAUNCH_PAD, RUNWAY *fixture only* |
| `south_airstrip` | -31.7 | 282.3 | 3.16 | 120.0 | 2000 | VAB_LAUNCH_PAD, RUNWAY *fixture only* |
| `equator_airstrip` | 7.2 | 249.8 | 1.77 | 109.0 | 2000 | VAB_LAUNCH_PAD, RUNWAY *fixture only* |
| `highland_airstrip` | -34.2 | 154.7 | 2.43 | 110.0 | 2000 | VAB_LAUNCH_PAD, RUNWAY *fixture only* |
| `mountain_pad` | -40.0 | 72.0 | 1.71 | 120.0 | -- | VAB_LAUNCH_PAD *fixture only* |
| `far_pad` | 16.5 | 317.85 | 0.69 | 70.0 | -- | VAB_LAUNCH_PAD *fixture only* |
| `duna_pad` (Duna) | 54.0 | 90.0 | 0.87 | 15.0 | -- | VAB_LAUNCH_PAD *fixture only* |

Two more rows are orbitals, not pads: `kerbin_station` (station, 400 km, inc 51.6, spinning
2 deg/s) and `kerbin_dock` (spacedock, 300 km, inc 0, phase 90). Both are `ORBITAL`, the dock
also `VAB_LAUNCH_PAD`.

`height_m` is the deck above the terrain the #1496 grading found, not altitude above the
datum. `heading_deg` is the authored deck azimuth; the HSI's runway bearing comes from the
pose axis, not this field (#1247). And `heading_deg` is a spin about local up from
`faceAlong`'s discrete axis pick, not a compass bearing -- `azimuthFromEast()` in
`tests/test_buildings.cpp` prints what a heading means as an angle from east, and
`--survey <body> --authored` prints it for every row.

## 2 · The Kerbin pads have moved four times

| Commit | Subject | What moved |
|---|---|---|
| `18fc9a5d` | enbiggen runways | `ksc_runway` 0.34377/270.03819 h 0.5 heading 5 length 900 → -0.9167/268.8318 h 2.38 heading 90 length 2000 |
| `137e6fd5` | world: pad beside the runway; ground-locked hub surface overlook | `main_space_port` 0.286473/270.286477 h 5.0 heading 0.0 → -0.93/268.8 h 0.62 heading 140 |
| `cfec9a83` | world: pad retreats 1 km south of the runway, deck +8 m; site notes split | `main_space_port` → -1.0122/268.8318 h 8.62 (heading held at 140) |
| `2563b369` | sites: re-survey every Kerbin airfield off the new generator (#1655) | all of them. `main_space_port` -1.0122/268.8318 h 8.62 heading 140 → -12.85/89.65 h 1.75 heading 50; `ksc_runway` → -12.7/89.5 h 2.82 heading 0; the eight fixture-only rows moved to §1's coordinates, because the generator had put their old spots under its own sea. `380359c7` moved the north pair again, to lat 46.4, for name decluttering rather than ground |

Two traps that keep recurring in old case headers:

- **0.286 is a latitude, never a heading.** `main_space_port` sat at lat 0.286473; its old
  heading was **0.0**, and `ksc_runway`'s old heading was **5**.
- **A moved pad is a different physics experiment.** The 2026-12-12 retreat (`cfec9a83`)
  re-measured most of the pad beds: the same hop slides ~8-10 m down the deck now, strut
  comp peaks 0.1440 → 0.1360, and the 12.5 m the racer used to sit at over the datum is
  gone. Beds re-quote against the new boot; they do not widen bands to cover the move.

## 3 · What a parked hull reads, pad by pad (20261212T230632Z)

History, not a reference: that stamp predates #1655, so `main_space_port`'s deck here is 8.62 m
when the table above says 1.75, and `north_pad` was at 29.4 N when it is now at 46.4. Re-derive
off your own run (section 6) before quoting a figure from these rows into a bed.

| Bed state | Figure |
|---|---|
| `racer` on `north_pad` | alt_asl 12.5283, alt_agl 3.71579 -- the drawn ground there sits at 8.81 m; wind_east -2.83371 since #1546: the first westward Rhines belt, -(5 + 35 x alt_asl / 11205.4) x 0.1^(1/4). The flat column read +5.03913 here |
| `skiff` on `north_pad` | alt_asl 12.6 at the first row, settling to 9.8 |
| `heavy_two` on `main_space_port` (990) | alt_asl 187.461, q 18.75 Pa |
| `racer` on the hub pad (camera beds) | r = 600183.2 m, `[dbg] alt` 11.8 -- the COM stands 11.84 m over the drawn ground, deeper than the 10 m camera orbit radius, so the deck-clearance stop clamps away and the park rides the 1.52 rad pole clamp (docs/camera.md) |

**The shipped deck plates are level; the 1.47 deg in older notes was a frame read.**
`--ground-line` walks rays across a site and prints `tilt=` -- the angle between the contact
normal it got and the radial at that sample, so it carries no frame convention. Walked 1.5 km
along `ksc_runway` it reads **0.0-0.1 deg** the whole way (2026-12-20; `flight/1526-a`).
The 1.47 deg that #1521 and #1526 quoted came from `[grndlog] n = [-0.020 -0.016 1.000]`,
`|n_xy| = 0.0257`, but `n=` prints in the sim's world frame (body-fixed, permuted x, z, -y),
where a site's own up reads `(cos lat cos lon, sin lat, -cos lat sin lon)`: at the pre-#1655
strip (lat -0.92, lon 268.83) those two terms are 0.0204 and 0.0160, which is all of that
0.0257. At today's -12.7 the same arithmetic reads 12.6 deg with the plate unmoved, which is
what reddened `flight/1260` when #1655 moved the strip. What is NOT level is the ground the
plate sits on: over the same 1.5 km the drawn surface ranges 2.06 m while the plate spans
0.53 m. Use `--ground-line tilt=` (or `tilt` against radial) for any flatness claim, never
`|n_xy|`.

## 4 · #1520: the azimuth some beds borrow

Kerbin authors 5 m/s of east air at the datum, 40 m/s at 11205.4 m (#688). Since #1546
`wind_gen` expands that column into Rhines belts: the equatorial pads keep it, while
`north_pad` -- 46.4 N since `380359c7`, 29.4 N when this was written -- sits in a westward
belt (-2.83 m/s at its old deck; re-measure at the new one). Beds that want
that wind along or across the hull axis get it from the SITE's `heading_deg`, not from the
air law: under the pre-#1546 column the same parked skiff read AoA +4.3 / Beta -27.5 at
`main_space_port` (140), -177.3 / -176.7 at `north_pad` (90), and -177.1 / +179.6 with
`heading_deg` hand-set back to 0 (`tmp/probe/sys_head0.json`) -- same pad, same binary. The
`north_pad` pair no longer reproduces (its wind flipped sign); the mechanism it illustrates
is unchanged. Beds that need a particular wind azimuth now pick the site that authors it,
or ask `heading=` on the pad entry itself -- #1520 closed that question (`25c2a8b9`):
a pad bed pins its own heading without moving the site.

## 5 · Where along a deck a spawn stands (#1533, 2026-12-13)

Same caveat as section 3: these strips have moved since, so the `+198.9` and the over-plane
figures below are the shape of the law, not the shipped site's current numbers.

A RUNWAY site's authored lat/lon is its deck's MIDDLE (`hsi.h`; `length_m` is centred on the
origin), which is the point pads' law, so a spawn placed at the origin started every plane off
the middle of the strip: 1000 m behind the nose and 1000 m ahead. `StaticBuilding::spawnOrigin`
now walks the hull to `kRunwaySpawnFrac` (0.10) of `length_m` in from the end that the deck's
long axis (`poseOrient[0]`) points AWAY from, so the 90% lies ahead of the nose; a point pad
(`length_m` 0) answers its own origin. `[bedpad]` prints the outcome per bed as `spawn_along=`
-- measured off the stood hull from that threshold, dashed where there is no deck to measure --
and `flight/1533-a` pins it. Three beds, four figures: `ksc_runway` +198.9, the same site with
`heading=0` +198.9 (the deck, not the asked azimuth, says where on it you stand), the antipodal
strip +198.9, `main_space_port` dashed. `skiff_gear`'s COM sits ~1.1 m aft of the placement
point; `racer` reads exactly +200.0.

What every bed inherits, once:

- **800 m along a flat deck is 0.533 m higher over the datum than at its middle.** The deck is
  a tangent plane and 800^2 / (2 x 600000) = 0.533. Subtracting the site's authored `height_m`
  does NOT remove that, so `alt_agl - height_m` stopped being comparable between strips: at the
  tenth, `skiff_gear` rides 2.098 m over `ksc_runway`'s plane, 2.598 m over `north_airstrip`'s
  and 2.973 m over `antipodal_airstrip`'s -- the latter two also sit above ground 0.50 m and
  0.88 m lower than their decks' surveyed middles.
- **The stand leans by the same geometry.** A gearless `racer` at the tenth reads pitch 89.924,
  0.076 deg off local vertical = atan(800/600000): the hull is built square to the deck while
  gravity points at the body's centre. Nothing is slipping -- a parked `skiff_gear`'s three
  wheels still agree on one normal to 1e-3 (#1526).
- **Near a threshold the deck stops being a ramp.** The 6 m banks are buried where the terrain
  is ~2.9 m below the deck plane, so a wheel leaving the edge sideways takes a 1.60/1.62/0.72 m
  ground step at three strips' tenths against the 0.055 m #1496 measured mid-deck. That is
  #1535, found because `flight/1496-a`'s drift moved with the spawn; the case is `KNOWN-RED`
  against it rather than re-banded.

## 6 · Re-derive, do not quote

```
git show <commit>:res/data/ksp_launch_sites.json      # authored fields at any point
python3 tmp/probe/sitehist.py                         # the roster across the three moves
```

Every parked-hull figure comes off that bed's own log in `tmp/e2e/runs/<stamp>/`:
`[surfinfo]`/`[drag]` carry `alt_asl`/`alt_agl`/`wind_east`, `[grndlog]` carries `n=`,
`[dbg]` carries `alt`/`r`.

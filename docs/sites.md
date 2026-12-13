# Kerbin's launch sites: what is authored, where it moved, what a parked hull reads

Reference for case headers and tests. When a bed quotes a pad's heading, its height, or
the altitude its hull parks at, the derivation lives HERE once; the bed keeps only its own
tolerances and the one figure it pins. Numbers below are snapshots from one boot -- re-derive
(section 5) rather than trusting the text.

## 1 · The shipped roster (`res/data/ksp_launch_sites.json`)

| id | lat_deg | lon_deg | height_m | heading_deg | length_m | flags |
|---|---|---|---|---|---|---|
| `main_space_port` | -1.0122 | 268.8318 | 8.62 | 140.0 | -- | VAB_LAUNCH_PAD |
| `ksc_runway` | -0.9167 | 268.8318 | 2.38 | 90.0 | 2000 | VAB_LAUNCH_PAD, RUNWAY |
| `north_pad` | 29.3737 | 258.3391 | 0.50 | 90.0 | -- | VAB_LAUNCH_PAD |
| `north_airstrip` | 29.3737 | 258.2915 | 1.81 | 120.0 | 2000 | VAB_LAUNCH_PAD, RUNWAY |
| `south_airstrip` | -30.2139 | 271.6729 | 0.69 | 140.0 | 2000 | VAB_LAUNCH_PAD, RUNWAY |
| `equator_airstrip` | -1.0000 | 230.2865 | 0.75 | 165.0 | 2000 | VAB_LAUNCH_PAD, RUNWAY |
| `highland_airstrip` | -41.0000 | 164.2865 | 1.06 | 105.0 | 2000 | VAB_LAUNCH_PAD, RUNWAY |
| `antipodal_airstrip` | -31.0000 | 90.2865 | 1.95 | 15.0 | 2000 | VAB_LAUNCH_PAD, RUNWAY |
| `mountain_pad` | -40.0000 | 178.1947 | 0.62 | 60.0 | -- | VAB_LAUNCH_PAD |
| `polar_pad` | 88.8000 | 171.4000 | 5.00 | 0.0 | -- | VAB_LAUNCH_PAD |
| `far_pad` | -9.8931 | 89.3175 | 0.62 | 0.0 | -- | VAB_LAUNCH_PAD |

`height_m` is the deck above the terrain the #1496 grading found, not altitude above the
datum. `heading_deg` is the authored deck azimuth; the HSI's runway bearing comes from the
pose axis, not this field (#1279).

## 2 · The Kerbin pads have moved three times

| Commit | Subject | What moved |
|---|---|---|
| `18fc9a5d` | enbiggen runways | `ksc_runway` 0.34377/270.03819 h 0.5 heading 5 length 900 → -0.9167/268.8318 h 2.38 heading 90 length 2000 |
| `137e6fd5` | world: pad beside the runway; ground-locked hub surface overlook | `main_space_port` 0.286473/270.286477 h 5.0 heading 0.0 → -0.93/268.8 h 0.62 heading 140 |
| `cfec9a83` | world: pad retreats 1 km south of the runway, deck +8 m; site notes split | `main_space_port` → -1.0122/268.8318 h 8.62 (heading held at 140) |

Two traps that keep recurring in old case headers:

- **0.286 is a latitude, never a heading.** `main_space_port` sat at lat 0.286473; its old
  heading was **0.0**, and `ksc_runway`'s old heading was **5**.
- **A moved pad is a different physics experiment.** The 2026-12-12 retreat (`cfec9a83`)
  re-measured most of the pad beds: the same hop slides ~8-10 m down the deck now, strut
  comp peaks 0.1440 → 0.1360, and the 12.5 m the racer used to sit at over the datum is
  gone. Beds re-quote against the new boot; they do not widen bands to cover the move.

## 3 · What a parked hull reads, pad by pad (20261212T230632Z)

| Bed state | Figure |
|---|---|
| `racer` on `north_pad` | alt_asl 12.5283, alt_agl 3.71579 -- the drawn ground there sits at 8.81 m; wind_east -2.83371 since #1546: the first westward Rhines belt, -(5 + 35 x alt_asl / 11205.4) x 0.1^(1/4). The flat column read +5.03913 here |
| `skiff` on `north_pad` | alt_asl 12.6 at the first row, settling to 9.8 |
| `heavy_two` on `main_space_port` (990) | alt_asl 187.461, q 18.75 Pa |
| `racer` on the hub pad (camera beds) | r = 600183.2 m, `[dbg] alt` 11.8 -- the COM stands 11.84 m over the drawn ground, deeper than the 10 m camera orbit radius, so the deck-clearance stop clamps away and the park rides the 1.52 rad pole clamp (docs/camera.md) |

`ksc_runway`'s deck normal sits **1.47 deg off local up** where the game puts it (#1521):
measured `n = [-0.020 -0.016 1.000]`, `|n_xy| = 0.0257`, at every substep of a parked
skiff. #1496 builds the deck onto the drawn ground and that ground is not flat; Dec-8's old
site read `n = [0.001 0.006 1.000]`. Any band that assumes a level deck (normal force
sums, pitch moments, `n=` components) inherits that tilt.

## 4 · #1520: the azimuth some beds borrow

Kerbin authors 5 m/s of east air at the datum, 40 m/s at 11205.4 m (#688). Since #1546
`wind_gen` expands that column into Rhines belts: the equatorial pads keep it, while
`north_pad` (29.4 N) sits in the first westward belt (-2.83 m/s at the deck). Beds that want
that wind along or across the hull axis get it from the SITE's `heading_deg`, not from the
air law: under the pre-#1546 column the same parked skiff read AoA +4.3 / Beta -27.5 at
`main_space_port` (140), -177.3 / -176.7 at `north_pad` (90), and -177.1 / +179.6 with
`heading_deg` hand-set back to 0 (`tmp/probe/sys_head0.json`) -- same pad, same binary. The
`north_pad` pair no longer reproduces (its wind flipped sign); the mechanism it illustrates
is unchanged. Beds that need a particular wind azimuth now pick the site that authors it;
#1520 stays open on whether they should instead pin the pose themselves.

## 5 · Where along a deck a spawn stands (#1533, 2026-12-13)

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

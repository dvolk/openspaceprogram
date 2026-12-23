# Water physics

Stage 1 (issue #1650, umbrella #1495): resting and splashing craft on the sea.
Ships are #1651, submarines #1652, kerbal swimming #1653, waves/currents/wakes
#1654.

## The datum

The sea is a perfect sphere in the body's rotating frame. Physics uses
`TerrainBody::waterSurfaceRadius()`, which answers `seaLevelRadius()` — the same
sphere `oceanShader.fs` solves per pixel, since `204eb350` deleted the shell and its
0.1 m z-fight offset, so what paints and what floats cannot drift apart. Mesh-mode seas only (`surface.ocean: "mesh"`, the default);
`OceanMode::Flat` is kept for now and its clamped terrain still acts as ground
with no water forces.

`surface.sea_density` [kg/m³] is loaded/validated by `system.cpp` and defaults to
1000 (fresh water). Earth authors 1025 (seawater). The generators
(`utils/gen_systems.py`, `utils/make_solar_system.py`) are the source of truth.

## The law (`src/water.h`, pure math)

`Vehicle::applyWaterForces(h)` runs per substep in `tick.cpp` after the ground
pass. A radial pre-test (COM depth vs. the hull's largest part extent) makes
space a no-op; a part is skipped unless its hull sphere touches the sea plane.

Per part:

1. The sea sphere is replaced by its tangent plane at the part (`nLocal . x =
   offset` in part-local coordinates) — the curvature error is micrometres at
   vehicle scale.
2. **Volume model seam**: `water::clipBelow(hull, n, offset)` cuts the part's
   convex hull (`Body::waterHull`, built once from the collision hull vertices
   via `btConvexHullComputer`) and returns displaced volume + centroid. Fully
   submerged parts take the stored full-hull volume/centroid without clipping.
   To swap the model (ellipsoid cap, authored displacement, boxes), replace
   `clipBelow` (and `captureWaterHull` if the shape changes); the applier only
   reads `Submerged{volume, centroid}`.
3. **Buoyancy**: `F = -rho * V_sub * aDown` at the submerged centroid, where
   `aDown` is effective gravity at the COM — gravity toward the body centre
   plus the frame's static fictitious terms (`GetFictitiousAccel` with zero
   velocity). Opposing the effective field (not gravity alone) lets a floating
   hull rest in the rotating frame with no residual tangential drift. Applying
   the force at the submerged centroid gives righting moments and roll damping
   for free.
4. **Drag**: `water::dragForce(rho, Cd, A_eff, v_rel)` = quadratic
   `0.5*rho*Cd*A*|v|*v` plus a linear `rho*A*kLinearDrag*v` (wave-making /
   viscous damping so a hull settles instead of bobbing for ages). `A` is the
   part's projected area along the flow (`drag.h:projectedArea`), scaled by
   `frac^(2/3)` (wetted area from volume fraction). `v_rel` is the velocity of
   the wetted centroid relative to water — `Vehicle::waterRelativeVel`, which is
   `airRelativeVel`'s frame handling with no wind: `GetVel()` in the rotating
   frame, co-rotation subtracted in any other frame. No currents yet; the water
   rests in the body's rotating frame. Each part's force is capped by a
   momentum clamp like `wheel.h`'s `stopRate` (`impulseMass / (h * parts)`), so
   a fast splashdown cannot reverse the velocity in one substep.

Tuning constants live at the top of `src/water.h` (`kDefaultDensity`,
`kDragCd`, `kLinearDrag`, `kSplashSafeSpeed`).

## Splashdown

The rising edge of hull wetness (`waterWet`) produces one `Vehicle::WaterImpact`
per entry: the deepest-displaced part witnesses it, speed is that point's
closing rate along the sea normal. `tick.cpp:reportWaterImpacts` consumes it
after each substep: below `kHardImpactSpeed` it is silent; above, it prints
`[flash] kind=splash` (same screen flash as other impacts) and calls
`applyImpactCost` only when `water::splashHurts(speed)` — the forgiving policy:
free below `kSplashSafeSpeed` (20 m/s), then the usual `--impact-damage` /
`--impact-destroy` costs. Retune by editing `kSplashSafeSpeed`/`splashHurts`.

## What the sea is not (stage 1 limits)

Worth knowing before writing a bed, because none of it is visible from `water.h`:

- **Not a collider.** The visible ocean is a per-pixel sphere solve on a screen quad
  (`oceanShader.fs`, #1585); there is no mesh and no Bullet shape at the sea surface.
  A hull in the water is held by `applyWaterForces` alone — the ground pass has
  nothing at the datum.
- **Not sampled continuously.** Wetness is read once per substep (`h <= kMaxSubStep = 0.1 s`).
  A hull that crosses the datum and comes back inside one substep never reads wet: no splash,
  no buoyancy, no drag. Out of reach on Kerbin by falling — the air caps an entry near
  104 m/s (measured 102.98 m/s from 3 km and 104.30 m/s from 3 km with 200 m/s asked
  downward), and the default substep covers ~0.6 m of that speed against a hull several
  metres long: 1/180 s, three Bullet substeps per 60 Hz tick (timestep.h's floor of 3,
  kMaxSubStep 0.1 s never binds at 1x). An airless body with a sea would expose it; the
  shipped system has none.
- **Not an equipotential.** Effective gravity tilts off radial on a rotating body, so a hull
  afloat has no equilibrium ALONG the surface even though buoyancy opposes the effective
  field. Measured: a parked `racer_legs` at lat -0.17 creeps ~0.015 m/s (0.32 m of arc over
  19 s) while holding the datum radius to 4 mm. Wind is the same order, so that reading is
  not evidence either way; a wind-pinned mid-latitude bed is what would grade
  `GetFictitiousAccel` through motion instead of force.
- **Per part, with a floor.** A part under 1e-9 m3 of submerged volume counts as dry, and the
  one-splash-per-entry latch re-arms if every wet part drops under that floor inside one
  substep — a hull riding exactly at the waterline can be billed for the same entry twice
  (#1669). The witness is the largest submerged part, not necessarily the one that met the
  water first (#1668).

## What a splash costs (measured ladder)

`reportWaterImpacts` gates the report on `kHardImpactSpeed` and the cost on
`water::splashHurts`, then `applyImpactCost` adds the `--impact-destroy` gate at
`kDestroyImpactSpeed`:

- Under 10 m/s the entry is not reported at all — no `[flash]` row, so no screen flash.
  Measured from `alt=8`: first wet row 9.27 m/s, silence.
- 10–20 m/s: `[flash] … kind=splash speed=` prints and costs nothing, by design.
- 20–30 m/s: meant to break the witness part, and on every stock hull it breaks nothing.
  `Part::isBreakable()` is `isThruster() || gimbal_max > 0`, while the witness is the biggest
  displaced part (`capsule_1` on racer_legs and nuclear_test, `tank_1` on tvc_test). No
  `[damage]` row prints at 27.94 m/s. #1670.
- Past 30 m/s with `--impact-destroy`: `[lost] t=4.4 vessel='splash' speed=41.47 …` and the
  hull is retired at the entry substep.

## Measured anchors (`racer_legs`, 2270.09 kg, 8 parts, Kerbin, lat −0.17/lon 260)

| entry | what prints | settled state |
|---|---|---|
| `alt=14` | `[flash] kind=splash speed=14.34`, no `[damage]` with `--impact-damage` armed | depth −0.64 m, vol 2.275 m³, Fb 22202 N, Fd 81 N, vrel 0.02 m/s |
| `alt=45` | `speed=27.94`, no `[damage]` (#1670) | same float |
| `alt=100` + `--impact-destroy` | `speed=41.47`, then `[lost]` | no wet row at all |

The settled hull displaces 2275 kg of sea against a 2270.09 kg hull — 0.2% over what
Archimedes wants — and `Fb/m` reads 9.78 where effective gravity is 9.76. `flight/1666-a`
bands that at 2%: honest, and deliberately not tight enough to grade the fictitious term.
Re-derive any of it with

```
./osp --res-overlay e2e/fixtures/world --startship splash,res/ships/racer_legs.json,\
Kerbin,flying-cruise,lat=-0.17,lon=260,alt=14,speed=1,pitch=-90 \
--time-accel 1 --sim-steps 1500 --water-log --mass-log --impact-damage
```

`--ground-colour Kerbin,LON,LAT` finds sea (prints `biome ocean` plus the seafloor's ASL;
the site above has 119 m of water over the floor). `--sim-steps N` rather than `--timeout`
keeps the rows identical on any box.

## What the suite can and cannot see

Can: that the game calls the law on the right datum (`flight/1666-a` reddens six CHECKs when
`ApplyForce(hull, rel, Fb)` is commented out while `make test` stays green — the hole #1666
was filed for), and that the splash reaches the impact policy (`flight/1666-b` reddens when
`splashHurts` is bypassed).

Cannot, yet: the per-part difference the whole of #1650 exists for (two parts of very
different volume in one hull, compared through `frac=`); which part witnesses a splash;
whether a floating hull drifts; and everything about kerbals in water — a `Kerbal` IS a
`Vehicle` (eva.h:16), so stage 1 already gives one buoyancy and water drag, which is either a
nice accident or the premise of #1653. Open: #1663 (the applier missing the COM-offset torque
cancellation), #1665 (a
part with no valid water hull is silently skipped), #1667 (`feltAccel` ignores water drag, so
the HUD and the screen shake never feel a splash), #1668, #1669, #1670.
(#1664's render-side datum float is dead: `204eb350` deleted the shell's offset and
the law now rests on `seaLevelRadius()` in doubles from boot.)

## Diagnostics

- `--water-log` (interval: `--orbit-interval`) prints
  `[water] t= depth= vol= frac= Fb= Fd= vrel= wet=` for the active ship.
  `depth` is the COM below the sea sphere (+ = underwater), `frac` is the sum of
  part submerged volume fractions.
- F4 force overlay / `--force-log` show `buoyancy` and `water drag` arrows (they
  stay out of the aero sum as non-air kinds).
- Unit pins: `tests/test_water.cpp` (`make test_water`) — hull measure, plane
  clipping (cube, octahedron, tilted/symmetric), buoyancy, drag, clamp, splash
  threshold.

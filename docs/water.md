# Water physics

Stage 1 (issue #1650, umbrella #1495): resting and splashing craft on the sea.
Ships are #1651, submarines #1652, kerbal swimming #1653, waves/currents/wakes
#1654.

## The datum

The sea is a perfect sphere in the body's rotating frame. Physics uses
`TerrainBody::waterSurfaceRadius()` — the rendered sea shell's radius
(`ocean_radius`, which carries the 0.1 m z-fight offset) once built, else
`seaLevelRadius()`. Mesh-mode seas only (`surface.ocean: "mesh"`, the default);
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

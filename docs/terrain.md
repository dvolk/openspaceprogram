# The ground and the sea, and how they actually work

Reference for agents getting oriented in the terrain/ocean system. Like
docs/aero.md, this is a map of what the code does TODAY, not a spec: dated
decisions live here with their reasons, and a law that changes must change its
sentence here in the same commit. Numbers quoted below are snapshots — re-derive
them (the habits section says how) rather than trusting the text.

Companion docs: docs/aero.md owns the air half of `surface.atmosphere`
(density, drag, wind). This doc owns the ground: heights, the patch tree,
collision, colour, the sea, and the shells that ride on top of them.
docs/terrain-quality.md owns how to JUDGE the ground — the two probes, the
analyzer, the corpus baseline, and a symptom-to-code-path rubric.

## 1 · Where everything lives

| Piece | Where | Notes |
|---|---|---|
| Terrain math (pure) | `src/terragen.h` | glm + STL only: no GL, no Bullet, no game state. Unit-testable. |
| Game-side terrain | `src/terrain.h`, `src/terrain.cpp` | `GeoPatch`, `TerrainBody`, `StaticBuilding`, shadow march. |
| System loader | `src/system.cpp` | `load_system()` parses `res/systems/*.json` into `Surface`/`TerrainBody`. |
| Heavy phase | `src/main.cpp` (`postHeavyPhase`) | `BuildRootGeoms` on the worker, `Finish` on the main thread. |
| Per-frame driver | `src/render.cpp` | `planet->Update(...)` for LOD, draw order below. |
| Collision | `src/physics.cpp` (`AddTerrainCollision`) | `btBvhTriangleMeshShape`, static, leaf patches only. |
| Shaders | `res/shaders/{terrain,terrainShadow,ocean,cloud,atmosphere,ring}Shader.*` | GLSL 450. |
| Body data | `res/systems/*.json` | `solar_system.json`, `ksp_system.json`, playgrounds. |
| Earth heightmap | `res/heightmaps/earth/earth_hm.i16` | 5400x2700, baked by `utils/heightmaps/gen_earth_hm.py` from the native GEBCO 5400x2700 source (NASA BMNG / GEBCO 2008; HM16 container). |
| Surface map bake | `src/surfmap.h`, `src/surfmap.cpp` | The Surface Map window queries the same `terrainHeight()`. |
| Lon/lat convention | `src/equirect.h` | Shared by heightmap sampling, cloud bake, surfmap. |
| Unit tests | `tests/test_terrain.cpp`, `tests/test_surfmap.cpp` | Relief literals, fade math, bake layout. |
| e2e | `render/95,96,189` (LOD), `render/148,149` (flat/mesh sea), `flight/1262-a` | LOD drill, sea modes, ground-roll reproducibility — 1262-a is intentionally RED until #1262 lands. |

There is no `src/ocean.*`: the sea is two clauses inside the terrain system
(`Surface::ocean_mode` + the on-demand sea draw in `TerrainBody`), not a subsystem.

**Adjacent territory** (deliberately not mapped here — know where the border
is):

- **Ground physics** lives vehicle-side: the strut/spring/brake law is
  `src/wheel.h` + `Vehicle::applyGroundForces`; terrain only supplies the
  analytic height and the leaf colliders. The grounded-state pair matters:
  `Vehicle::inTerrainBand()` is the gate that does NOT cap at 3 m/s (a
  spaceplane at 80 m/s is still "in the band"), while `isGrounded()` caps at
  `kShipGroundSpeed`; a grounded ship freezes on rails (`railFrozen`).
- **Pads, runways, stations**: system JSON `world_buildings` ->
  `place_world_buildings` (src/buildings.cpp) -> `TerrainBody::pads`
  (`StaticBuilding`). Which ground a site may stand on, and the `--survey`
  sweep that sites strips, are docs/survey.md.
- **Spawning and EVA** place hulls and kerbs with `GetTerrainHeight`
  (vehicle.cpp, eva.cpp); the runway spawn-orientation heuristic is a
  known follow-up (#851).
- **The air** above the ground is docs/aero.md.

## 2 · Datums and coordinates — know which number you mean

Every altitude bug in this area is a datum mix-up. The ladder, from src/terrain.h
and src/terragen.h:

- `Surface`/`TerrainBody::radius` — the base sphere, metres. Relief is SIGNED
  about this: a body with `sea_level < 0` has sea beds under it.
- `surface.sea_level` — metres above `radius`. Negative is legal (a basin below
  the datum); the loader refuses only a value that would put the datum at or
  below the body's centre, tested on the floats `seaLevelRadius()` adds. The
  **datum** is `seaLevelRadius() = radius + sea_level`, deliberately a `double`
  (a float add drops the metres you print).
- **Altitude above sea level (asl)** = `r - seaLevelRadius()`. Everything the UI
  and biomes call "altitude" is this. Negative = underwater.
- `surface.max_height` — the highest ground above sea level, MEASURED at load by
  `BuildRootGeoms`: procedural bodies sample 2048 golden-angle directions,
  heightmap bodies price `authoredPeak()`; both take `max(1 m, (peak -
  sea_level) * 1.05)`. It sits at its 1.0 default until `AttachRoot` lands, so
  anything that runs early must not read it.
- `surface.authoredPeak()` — the same figure BEFORE measurement: heightmap peak
  + `detail_amplitude`, or `amplitude` for procedural (conservative), 0 for a
  banded giant.
- `TerrainBody::reliefBound()` — `ready ? max_height : authoredPeak()`. This is
  the one to use when sizing a "could terrain be here" sphere; the shadow march
  got burned by `max_height` alone (#1478).

Frames: a body has a rotating (spin) frame, an inertial frame, and the render
frame. `TerrainBody::transform` is the body-to-world DRAW transform (set each
frame in render.cpp from the body's frame). Height functions take a unit
direction in the body's ROTATING frame. Vertices are baked ANCHOR-RELATIVE
(quad centroid subtracted) and the anchor is folded back in double only — a
body-centred float32 vertex rounds at ULP(radius), which on Earth is metres.

## 3 · The height model (terragen.h)

One analytic function answers "how high is the ground here", everywhere:

```
terrainHeight(p, params)  -- full detail: physics, spawning, shadows, surfmap
terrainHeightFade(p, params, fade)  -- band-limited: what a patch bakes
```

Both go through `terrainRelief`, which has three shapes:

1. **Procedural** (no heightmap): octaves of 3-D simplex on the unit sphere,
   octave i at noise scale 2^(i+1), sampled at a domain-warped point (three
   low-frequency simplex channels shift it by up to 0.35 noise units, so
   coastlines and ridges meander). Continents = octaves `[0, min(octaves,6))`;
   mountains = octaves `[2, octaves)`, gated by `smoothstep(0, 0.6, continents)`
   and an orogenic belt mask. The belt spans octave 0's zero contour
   (`smoothstep(0.15, 0.60, 1 - |nz[0]|)`), modulated along the chain by nz[1]
   (`0.55 + 0.45*smoothstep(-0.35, 0.45, nz[1])`) for saddles and passes.
   Mountains mix the summed-fBm fold (`1 - m*m`, broad massif, unweighted) with
   a ridged multifractal (`(1 - |n|)^2` with weight feedback, sharp crests):
   the ridged term scales the noise sign asymmetrically by a smooth nz[1] field
   (0.72..1.28, steep scarp vs gentle dip slope), and its octaves `i >= 4` are
   weighted by local uplift (`roughW = 0.30 + 0.50*crest + 0.20*altW`, crest
   `= 1 - |nz[2]|`, altW `= smoothstep(-0.05, 0.5, continents)`), so crests
   stay craggy and basins stay smoother. A soft valley-floor remap
   (`m*m*(1+k)/(m+k)`, `k = 0.10`, bounded `<= m`, `f(1) = 1`) flattens
   catchments into broad floors. Hills = plain fBm over octaves `[4, octaves)`
   on a soft land mask (`0.35..1.0`), so lowlands carry rolling detail without
   crags. `relief = amplitude/2.28 * (0.7*continents + 1.4*mask*belt*mountains
   + 0.18*hills_mask*hills)`. The denominator is the sum of the three maxima
   (belt <= 1, mountains <= 1), so the model still normalizes its max to
   `amplitude`. One simplex per octave is computed once and summed three ways
   (ranges overlap on 2..5); tests pin drift-tolerance relief literals.
   `persistence` scales octave amplitudes; `frequency` scales the noise domain;
   `seed` becomes `seed_rot`, a ROTATION — an additive offset tiles the surface
   in lattice stripes (float quantization at high octaves). Default `octaves` is
   15 (the leaf fade on Kerbin is ~16; a mapped body authors 9 because its
   residual is macro-only).
2. **Heightmap body** (Earth): authored metres from the HM16 file (int16,
   metres vs sea level, clamped Catmull-Rom bicubic, lon wraps / lat clamps,
   `seed_rot` NOT applied). Bicubic sampling keeps the texel grid's derivative
   continuous so coarse cells do not light as facets; clamping to the cell's
   2x2 corner range kills overshoot moats along coast steps. Flat-sea colour
   masks read the signed height above sea level (unclamped), so the zero
   contour cuts smoothly across mesh triangles rather than following the
   sea-clamped grid. The bake splits land from sea with Natural Earth 50m land
   polygons: both GEBCO 8-bit layers round low land and shallow sea to 0/255,
   so zero-count land is lifted to +12.5 m and shallow sea is pushed to
   -15.7 m to keep every cell off the datum. Two residual bands sit on
   top: `detail_amplitude` over octaves `[2, octaves)` and `micro_amplitude`
   over octaves `[octaves, octaves + micro_octaves)`; both are scaled by
   `terrainRoughScale` (map roughness vs `relief_rough_ref`, floored/capped by
   `relief_rough_floor`/`relief_rough_cap`), capped by the map's headroom above
   the datum (`terrainBandHead`, so Flat sea cannot be bathtubbed), and masked
   around authored sites. `detail_ridged` [0..1] blends the residual from plain
   fBm toward a zero-mean ridged multifractal, weight
   `smoothstep(0.6*ref, 2.0*ref, rough) * detail_ridged`, so steep rough
   ground gets sharp crests while smooth lowland stays plain. No mountain fold.
   Inside an authored site's core the map height itself is blended to the map
   height at the site direction (ramping out to `relief_site_margin`) so the
   coarse cell cannot tilt a runway; `relief_site_floor` still raises a core
   that reads at or under the datum. A named heightmap that fails to load
   THROWS — no silent fallback to noise.
3. **Banded giant** (`surface.bands`): smooth sphere at `radius`, colour only.

Octaves are capped at `kMaxTerrainOctaves = 24` (the mesh fade at the leaf a
camera actually builds is ~14–16 on Kerbin; the float direction loses the high
octaves' noise coordinates past ~18; past ~90 the noise scale overflows the
float simplex into NaN — the loader refuses more than 24, naming the bound in
the message).

**Band-limiting.** A patch bakes with `terrainDepthFade(depth, ...)`: keep
wavelengths >= 2 grid cells (Nyquist), computed from the NOMINAL cell angle
(root cube-face edge halved per level), so every patch at a depth uses the same
fade and shared-edge heights/normals agree. Heights must be a pure function of
(position, depth) or neighbours disagree — that is the seam invariant. Colour
jitter is band-limited the same way; the palette itself is not.

**Impact craters** (`surface.craters`, airless bodies): an optional authored
block builds a read-only `CraterField` at load from the body seed. `count`
craters get uniform unit-sphere centres and power-law radii between
`min_radius` and `max_radius` (cumulative `N(>r) ~ r^-size_power`, default
2.2); each has bowl depth `depth * R` (default 0.26), rim height `rim * depth`
(default 0.22) decaying out to `rim_width * R` (0.50), and for the largest
craters (`R/max_radius` smoothstepped 0.30..0.75) a central peak
`peak * depth` over `peak_radius * R` (defaults 0.55, 0.32). Profiles are
added in metres in `terrainRelief` and clamped to the field's own
`[-max_depth, +max_lift]`; `Surface::authoredPeak()` adds `max_lift`.
Craters are grouped by radius level (factor 4), each with an open-addressed
3-D spatial hash querying the cell range covering that level's
`max_influence` (cell edge = 4x that). With LOD wavelength
`lambda = 2^-fade / max(frequency, 0.01)`, a level whose largest radius is
<= `lambda/2` is skipped and each crater fades in over
`smoothstep(0.5*lambda, 1.5*lambda, r_chord)` — small sharp rims do not alias
and shared edges resolve the same fade. Shipped on the airless worlds (Moho,
Gilly, Mun, Minmus, Ike, Dres, Vall, Tylo, Bop, Pol, Eeloo), counts tuned to
roughly 8-12% crater-area coverage. The loader accepts whole `count` 1..200000,
requires `min_radius`/`max_radius` with `max_radius <= 0.5 x body radius`, and
refuses unknown keys like every other surface block.

**Drainage proxy** (`surface.valleys`, procedural worlds): an optional authored
block carves a converging valley network with no storage. `levels` independent
simplex octaves at effective octave `2 + log2(scale) + k` (amplitude
`persistence^k`) define channel creases `r = clamp(1 - |n|/width, 0, 1)^2`;
the summed field `v = sum(w * am * r) / sum(am)` is divided by the fixed
amp geometric sum so `v` stays continuous as LOD fade changes. Carve is
`depth * smoothstep(-0.05, 0.20, continents) * v` in relief units
(denominator 2.28, so depth 0.20 tops out ~440 m on Kerbin). On a `has_sea`
body the carve is multiplied by `smoothstep(0, 80 m, relief - (sea_level +
shelf_floor_m))` and clamped to that room, so valley floors taper to the coast
and never dip under the sea surface: when a shelf is present `shelf_floor_m`
is the raw margin that the 0.5 m dry floor maps to after shelf easing.
The block takes `depth` [0..2], `levels` [1..8], `scale` [0.05..16], `width`
[0.05..1]. No weight feedback between levels: with feedback higher octaves
only wiggle the lowest crease and read as one broad swale, without it they
form the branch/confluence network. Authored on the sea worlds (Kerbin,
Laythe, Shay). Height cost at the Kerbin leaf: 2.87 vs 2.68 us/call
(+4 simplex octaves).

**Cliffs and mesas** (`surface.terrace`, procedural worlds): an optional
authored block warps and quantizes the relief after the valley carve. Let
`step_h = step [m] / (amplitude/2.28)`, `W = step_h * warp * (0.7*nz[0] +
0.3*nz[1])`, `u = (h + W)/step_h`, `t = smoothstep(0.40, 0.60, fract(u))`;
terraced `h' = (floor(u) + t)*step_h - W` blends in by `strength`. Warping the
phase bends the benches along low-frequency noise so they are not contour
rings. The blend fades to zero by the patch's own cell size: `res = step_m /
cell_m` with `cell_m = radius / (2*frequency*2^(fade+1))`, full at `res >= 4`,
zero at `res <= 1.5`, so coarse LOD patches stay smooth and never alias. On a
`has_sea` body the terrace is masked to ground at least a step above the sea
and its floor is clamped there (through `shelf_floor_m`, like valleys).
`authoredPeak()` adds `0.404 * step * strength` for the maximum lift. The block
takes `step` (0..20000 m, <= 4 x amplitude; 0 = off), `strength`
(0..1), `warp` (0..2 steps). Authored on Duna with `step 350, strength 0.7,
warp 0.35`. The terrain shader reads `terraceStep` as a uniform and, when
nonzero, uses `period = max(6, terraceStep*0.12)` m for the cliff strata
bands instead of the `max_height*0.0035` default, tying layers to bench
height.

**Coastal shelf** (`surface.shelf`, sea worlds): an optional authored block
eases relief toward the sea line so the coast is a deliberate gentle low-lying
shelf rather than random noise flats. For `r = relief - sea_level`, a =
|r|, `eased = a * (1 - exp(-a / shelf_height))`; `relief' = sea_level + r +
(copysign(eased, r) - r) * strength`. Near the datum the height and slope go to
zero quadratically (gentle beach/shelf), while terrain a few `shelf_height`s
up is nearly unchanged; the same easing raises the shallow seabed toward the
surface. `shelf_height` [1..5000 m, 0 = off via absent block], `strength`
[0..1]; requires a sea. Valley/terrace floors are inverse-eased through the
shelf (`shelf_floor_m`) so the final floor still clears 0.5 m above the sea.
Authored on Kerbin, Laythe and Shay with height 80 m,
strength 1.0. Cost is one exp per height call.

**Dune fields** (`surface.dunes`, dry worlds): an optional authored block adds
wind-aligned asymmetric ridges on low ground. `wind_lon`/`wind_lat` define a
body-fixed axis `W`; with `theta = acos(dot(p, W))`, crests are the circles of
constant theta at `wavelength` [m] spacing along the meridian. The phase is
warped by ±0.8 cycles of octaves 4–5 and the crest height modulated ×0.75..1.0
by octave 6. One period of `f = fract(cycles)` is
`smoothstep(0, 0.72, f) * (1 - smoothstep(0.72, 1, f))` — a gentle 72% rise and
steep 28% lee. It is masked by low ground (`1 - smoothstep(0.22, 0.50, h)`)
and a patch field `smoothstep(-0.35, 0.15, 0.55*nz[1] + 0.45*nz[2])`, with
amplitude `height` [0.5..1000 m]. The blend fades out by
`smoothstep(2, 6, wavelength / cell)` as with terraces, so coarse LOD patches
stay smooth. Authored on Duna: height 40 m, wavelength 350 m, wind 100°, −25°.
No new simplex calls (uses the existing `nz[4..6]`).

**Volcanic cones** (`surface.volcanoes`, dry/airless worlds): an optional
authored block builds a read-only `VolcanoField` at load from the body seed:
`count` cones (1..64) at uniform unit-sphere centres, each with base radius
and height varied ×0.75..×1.25 from the nominal `radius` [m] (must be <= 0.5
× body radius) and `height` [m]. `terrainVolcanoDelta` adds them in metres
after the relief scale (and in the heightmap branch). For
`x = theta / theta_reach`, an outer flank is `(1 - y)^shape`, with `y = x` when
`caldera` = 0 and `y = (x - caldera)/(1 - caldera)` when it is not (the rim
sits at `x = caldera`); inside the caldera, `prof = (1 - caldera_depth) +
caldera_depth * (x/caldera)^2` is a quadratic summit bowl. `shape` > 1 gives
concave stratovolcano flanks (steep near the summit, flaring out at the base),
`shape` < 1 a shield with a basal scarp. In the procedural branch, octaves
`nz[2..3]` bulge the contour radius by up to ±16% (the warp vanishes at the
summit and base, so the outline stays watertight) and `nz[4]` scales the
profile by ±8%. LOD uses the same chord-radius fade as craters
(`smoothstep(0.5λ, 1.5λ, r_chord)`), so a cone fades out once its base is only
a couple of cells wide; `authoredPeak()` adds the field's max cone height.
Keys: `count`, `radius`, `height` required; `caldera` [0..0.8, default 0.14],
`caldera_depth` [0..1, default 0.35], `shape` [0.3..4, default 1.6]. Authored
on Duna (`count 5, radius 18000, height 3500, caldera 0.14, caldera_depth
0.40, shape 2.0`) and Moho (`count 4, radius 8000, height 1000, caldera 0.16,
caldera_depth 0.40, shape 1.8`). Cost is one dot per cone plus one `acos`
inside reach.

**Alpine glacial carving** (`surface.glacial`, high-altitude worlds): an
optional authored block carves U-profile troughs and cirques only above
`snowline`. Like valleys, `levels` simplex creases sit at effective octave
`2 + log2(scale) + k` (amplitude `persistence^k`), but the cross-section is
the parabola `r = 1 - (|n|/width)^2`: a broad flat floor with steep walls
instead of a V. The carve is `depth * gate * g` in relief units, where
`gate = smoothstep(snowline, snowline + max(0.30*snowline, 150 m), h*amplitude
/2.28 - sea_level)` fades it in over the snowline and `g = sum(w*am*r) /
sum(am)` stays continuous as LOD fade changes. On a `has_sea` body the carve
gets the same 80 m coastal room taper and clamp as valleys. It runs after the
valley carve and before terraces, so a body can carry both river and glacial
valleys; it only subtracts, so `authoredPeak()` is unchanged. Keys: `depth`
[0..2, 0 = off], `levels` [1..8, default 3], `scale` [0.05..16, default 2],
`width` [0.05..1, default 0.30], `snowline` [m ASL, 1..50000, default 1200].
Authored on Kerbin (`depth 0.16, levels 2, scale 1.2, width 0.35, snowline
1900`) and the icy worlds Eeloo (`0.22 / 2 / 1.0 / 0.40 / 1100`) and Vall
(`0.18 / 2 / 1.0 / 0.40 / 600`). Cost above the snowline is `levels` simplex
calls.

**Sea clamp.** `OceanMode::Flat` clamps `relief < sea_level` up to `sea_level`
inside `terrainHeightFade` — the clamp IS the sea, so physics, spawning and
rendering agree by construction. `OceanMode::Mesh` keeps true relief everywhere
and paints water with a shell (section 6).

**Colour** (`terrainSurfaceColorH`): palette stops (authored, or a type-based
`colour_func` default) sampled at `(height + jitter + drift)` vs sea level over
`max_height` — `jitter` is the ±50 m band-limited vertex speckle, `drift` two coarse
simplex octaves (wavelengths ~R/64 and ~R/192, ±7% of `max_height` together) fixed in
body space and depth-independent, so a flat lowland breaks into soft patches of
neighbouring palette stops instead of one band and every LOD paints the same ground.
The stops themselves keep the authored art: an earlier pass that re-spaced Kerbin's
stops onto the height histogram read as painted contour bands. Then a second ramp
`surface.palette_lat` keyed on `latk = |sin(lat)|`
blended over that with weight `palette_lat_w`, faded to none by `palette_lat_alt`
metres ASL — a line that rises as |sin(lat)|⁴ to `surface.palette_lat_alt_polar` at |lat| 90
(a flat one ends below an ice sheet and paints it the height ramp's green, #1633) and is
floored by `paletteLatFloorM()`: the measured `biome_high_m` cut, or the top of the terrain
wherever the buckets read `polar`, since that word has no height above which it stops. The
floor exists because the same line sat at 1678 m under a belt the buckets call `desert` up to
2948 m — the cursor named a climate the ground was not painted with (#1634). That law is painted
into the mesh as well, and the mesh has a witness now: each patch keeps a mean-rgb digest
of what it baked, so a bake that missed a measured field shows up as --ground-mesh's
bake_d -- at the root row, where the measured fields are handed over (#1638). Flat-sea bodies paint `sea_color` at FULL-detail height while the
clamp runs at band-limited height (#193 — a coarse patch otherwise gets an
inland palette on a sea-level plain). The `H` spelling's `height` argument MUST
be what `terrainHeight(p, t)` answers: the sea test and the palette both key on
it (#841).

**Material pass** (`terrainMaterialColor`): applied after the palette in the
mesh bake and by the analytic `--ground-colour`/`--ground-mesh` law. Steep ground
(`slope` = 1 - cos tilt, measured from the patch's own band-limited cells; the
probes sample `terrainHeight` at ±2 m) blends toward a desaturated warm rock
colour; concave ground (`(4-neighbour mean - h)/step`) is darkened as AO.
The rock ramp is `smoothstep(0.045, 0.18, slope)`, retuned from `0.12..0.42`
against Kerbin's measured slope distribution (p90 0.0345, p95 0.066, p99 0.16;
the old band put rock on 1.8% of the planet and full rock on 0.1%). The shader
uses the same ramp.

**Per-pixel colour** (`terrainShader.fs`): the palette, latitude ramp, wash,
Flat-sea override and slope/curvature material above are evaluated per fragment
(Mesh-sea floors below the datum are painted sea-toned too, since the camera can go
under the shell and see them, and the murk chord works on that colour),
not interpolated from baked vertex colours — the vertex `aux` attribute carries
`(tt, full height ASL, concavity, sea shelf factor)` and the ramps ride uniform
arrays (`kMaxPaletteStops` = 16, enforced by the loader). Only a body with no
palette and no bands falls back to the vertex-baked colour. The shader's slope
comes from the interpolated normal (`1 - dot(N, up)`), so the material follows
geometry rather than 2–49 m cells, and the 3-channel `terrain_detail.png`
rides on top: R is the hand-made grain (GIMP map in git `4b101b07^`, which
`utils/gen_terrain_detail.py` reads from history) sampled at 512 m landed for
the albedo darken and normal gradient and multiplied
by a 65536 m flying sample for the altitude read; G = soil clumps, B = rock grain
(both stayed on the 512 m tile). `--terrain-texture 0` still removes all carriers.
The tangent-space detail normal is stronger on rock faces, and the bake's `.color`
is kept as the probe/fallback witness.

**Climate and geology** (`terrainShader.fs`, `common/noise.glsl`): per-fragment
material layers between the base colour and lighting; the C++ twins do not
carry them (like the detail map and specular, they are screen-space effects).

- *Moisture*: three seamless 3-D value-noise octaves on the body-space direction
  (~2.2 / 7.3 / 19 on the unit sphere), stretched to full range, biased +0.22
  within 600 m ASL of any sea and ±0.16 by tangent aspect (pole-facing wetter,
  sun-facing drier). `dry = 1 - smoothstep(0.40, 0.56)`, `lush = smoothstep(0.52, 0.72)`;
  only green-ish base colour moves (`g - max(r,b)`), dry toward straw
  `(0.55, 0.47, 0.26)` scaled by luma and lush deeper toward `(0.78, 1.14, 0.76)`.
- *Aspect snow*: the tangent normal projected onto poleward/sunward. When the
  palette's top stop is snow-like, the ramp key shifts ±0.12 over `tt` 0.55..0.85
  so gentle/pole-facing ground holds snow lower and steep sun-facing faces show
  rock.
- *Rock hue + strata*: rock colour varies warm/cool with a 4.7-frequency noise,
  and altitude bands (`period = max(6, max_height * 0.0035)` m, or
  `max(6, terraceStep * 0.12)` when `surface.terrace` is authored; noise-warped,
  ±16% plus dark seams) fade out via `fwidth(alt)` once a pixel spans a few
  periods.
- *Scree*: concave slope toes (`aux.z` 0.012..0.10, slope 0.02..0.08 fading by
  0.30) blend toward a light rock-derived grey with `dl.b` grain, skipping
  snow, water and banded bodies.
- *Coast*: `has_sea` bodies approximate horizontal distance to the sea line as
  `alt / max(sqrt(2*slope), 0.02)` — raw altitude turns flat coastal lowlands
  into beach. Sand blends on `alt >= 0`, gentle slopes, sea-distance 25..70 m
  and altitude below 20..60 m; a wet strip (sea-distance 0.8..6 m) darkens
  albedo ×0.62 and lowers roughness. Flat-sea bodies add a shallow-shelf tint
  toward `(0.30, 0.56, 0.56)` where `aux.w` is 0.74..1, gated by the
  `seaShelfDepth` uniform so a body with no shelf stays flat.

**Ground lighting** (`terrainShader.fs`): terrain cast shadows come from a
per-frame 2048x2048 sun-depth map (`terrainShadow.vs/.fs`, built in
`TerrainBody::buildShadowMap`). The local terrain tree is rendered depth-only
from a body-fixed orthographic light camera centred under the viewer, half-extent
`clamp(alt*3 + 15 km, 15 km, 0.8 R)` with reverse-Z (`orthoRH_ZO` with swapped
near/far to match the scene's zero-to-one clip control and `GL_GEQUAL`). The
fragment projects `bodyPos0` through the same body-frame `shadowVP` and compares
`z + bias` against a 4-tap manual PCF lookup on the GL_LINEAR depth texture
(no compare mode; sampling a compare-mode texture via sampler2D is undefined);
lookups outside `[0, 1]` in x, y or z return lit, since past the far plane
`z + bias` goes negative and the cleared 0 cells would read as casters (a
camera-following shadow wedge across the far ocean on Earth);
bias is `1.5 * texel / (2.1 * depth_half)` scaled by `1 + 2(1 - N.L)` — one
texel left self-shadow speckle on coarse orbit LOD, four erased real shadows.
Only bodies within 4 R of the camera build a map; everything else sets
`shadowParams.x = 0`. The toggle is `terrain_shadows` (Settings window,
settings.json, default on): off short-circuits `buildShadowMap` per frame and
runs the same lit path the distant bodies already run -- the depth pass never
runs, and off from boot its texture is never allocated either.

Cloud shadows intersect the sun ray with the cloud shell and sample the same
baked coverage map (`uv` and drift as `cloudShader`), attenuating direct light
by up to 0.65 of cover. Ground specular is the shared `common/specular.glsl` GGX
lobe (#1772, parts call the same one) whose roughness is soil
0.90 / rock 0.66 / snow 0.46 / wet shore 0.28; it is off for Flat-sea water,
which keeps its own wave-normal glint. Both sea paths read the same cloud shadow
through `common/cloudshadow.glsl`, so a deck crossing a coast darkens both sides
(#1501); the mesh sea does not yet take the terrain shadow map. Mesh mode draws one
screen quad and `oceanShader.fs` intersects the exact `oceanRadius` sphere per
fragment and writes that hit as its depth (#1645, #1585), so the water's horizon is
the datum circle at any altitude and shallow seabed cannot show through it.

**Underwater** (`common/waterfog.glsl`): when the camera is inside a Mesh sea
sphere, that body stops drawing its starfield, cloud deck, sky dome and rings,
and sea, terrain and parts replace air haze with water: over the part of the view
ray inside `seaLevelRadius()`, `exp(-vec3(0.12, 0.028, 0.016) * waterLen)`
against an in-scatter of `sea_color * 0.30 * (0.06 + 0.94 * day)` -- red goes
first, blue carries furthest, one authored vector rather than turbidity data.
Which side of the datum the camera sits on is answered once, in doubles, by
`TerrainBody::cameraSeaAltitude`; the paint pass calls it directly and both
shaders get the number as `camAlt`, because `|camRel|` at 6.4e6 m carries 0.5 m
of ulp and a float32 `length(camRel) < waterRadius` changes its mind with camera
heading. Terrain takes the fog from above the datum only where the ray ENDS
under it, and that is decided by the vertex's true ASL (`aux0.y`, the number the
land veto discards on), never by `up0`'s radius: a coarse leaf's chord dips below
the datum over high ground and a near-tangent chord then buries the whole cell --
that is how #1703's halftone lattice came back through the shading instead of
the depth test (§14). So a wet shore's floor seen across a
bay loses its last metres of red while a dry cliff across a bay keeps air haze;
the surface skips the fog from above (a hit ON the shell is a zero-length water
path) and uses it when submerged; a ray that only CLIPS the shell pays the whole
near-tangent chord, which is the case #1703's sentence above is about. The two
media **nest along the ray**: terrain takes the murk before the air haze, water
being the inner leg and air the outer. Haze first let that chord multiply the
air's own in-scatter down to nothing and leave only the murk constant, so coastal
ground within a metre of the datum read near-black wherever MSAA gave a pixel a
partial sample -- dashes along a far coast, gone at `--msaa none` (#1712). What
the chord should be charged for is still open: it prices water the land veto
already says is not there (#1713). From below, the surface is
Snell's window: the sky within 48.6 deg of the vertical (smoothstep over
`dot(N,V)` 0.62..0.70) and a mirror of the sea outside it.

**Biomes** (`biomeFromAltitude(asl, latk, surface)`): Ocean by asl; then `polar`, `mountains`,
`desert`, `midlands`, `lowlands` — the height buckets cut at the measured percentiles
`biome_mid_m` / `biome_high_m` (p75/p95 of the land a root build walked) and the two climate words
read off the body's own latitude colour ramp at FULL weight — not the painter's height-faded
blend, which is what made a named-but-green ice sheet possible (#1607, #1633). That p95 cut
is also the floor under the painter's fade line, so below `biome_high_m` the word and the
colour are the same claim (#1634). Stars
and banded giants answer `None`. Classify only a `ready` body (#54).

## 4 · The patch tree and LOD (GeoPatch)

- **Root**: 6 cube-face patches at depth 1 (corners of a +/-1 cube, normalized).
- **Depth cap**: `max_depth = clamp(14 + log2(radius/600km), 8, 14)`, set by
  `AttachRoot` from `BuildRootGeoms`. The cap used to be numerical. The skirt's wall
  was sized from `acos(dot(p1,p2))` on the patch's own corners, and deep in a midpoint
  tree those float32 corners stop being distinct: on the corner branch the dot reads
  exactly 1.0 from depth 13 on, so `acos` handed back 0 and the wall measured
  **0.000 m** at 13, 14 and 15 — 99.5% of a cell at 12. A wall that size hides no LOD
  crack, which is what the old "breaks numerically at depth >= 13" meant. The wall is
  now sized from `patchWidthUnit(p1..p4)` — the mean of the four edge chords, the same
  measure the LOD bills as `GeoPatch::width_m` — and test 11c walks the real tree:
  98.8% of a cell at the root, 100.0% from depth 6 through 16. The corners are still
  float32, so `assert(patch_w > 0.0)` guards the degeneracy rather than re-deriving it.
  One chord serves all four edges, so on a patch with unequal edges (a corner kid at
  depth 2 has 0.61 / 0.77 / 0.77 / 0.61 of its parent's) the wall is ~11% short on the
  long edge and ~13% long on the short one; the old `p1->p2` spelling was worse, up to
  21% short. What the cap prices now is cost, and it is not 4x: the px budget bounds
  how many patches want to be deep, so at a fixed camera a level costs +48 patches,
  +32 draw calls and ~0.2 ms/frame (docs/terrain-quality.md 4.6). Collision still only
  exists at the leaf, which is why the cap cannot move before #1355 does.
- **Grid**: 49x49 terrain vertices per patch (+1 ring of skirt = 51x51). The
  skirt is a 45-degree wall one cell outside the boundary; it hides LOD cracks
  and only rasterizes at the limb under backface culling. Its triangles are the
  index tail (`num_inner` marks the boundary) and are EXCLUDED from collision.
- **Chord sag and the sea mask veto**: a flat grid cell's triangle sags below the
  true sphere by `R(1 - cos(diag/2))`; on Earth at depth 2-3 that is 170-700 m,
  larger than lowland elevation, so the exact sea sphere won the depth test and
  left blue holes inside continents from orbit (FOV-dependent because it changes
  LOD depth, view-angle stable). `buildGridGeom` used to lift LAND vertices by that
  sag. It no longer does, and no vertex of a mesh-sea grid carries a lift: keyed on
  the vertex's OWN height, land below `2 * sag` ASL got only a partial lift, so the
  shell still beat it inland of every coast -- a halftone of water over the
  lowlands, worst at `--terrain-px 1024` (#1703). Keyed on the CELL's verdict
  instead, the two same-depth patches meeting at a seam sample that cell
  differently (one extrapolates its uv map, the other has a real cell), reach
  different verdicts, and open a crack the size of the sag -- 67.7 m measured across
  the +z/+x root faces, while siblings (mirror-symmetric uv maps) stay clean.
  tests/test_terrain.cpp 11c2 walks both kinds of seam and fails if any vertex is
  off the measured height, so no topological lift rule comes back quietly.
  What decides the coast now is the terrain's own height detail: after the terrain
  pass, `TerrainBody::DrawLandMask` walks the patch tree again with colour and depth
  WRITES off, and `terrainShader.fs`'s `seaMask` branch discards where `aux.y <= 0`,
  so every pixel of above-datum ground -- skirt cracks included -- stamps the
  stencil. `DrawOcean` then draws with `glStencilFunc(GL_EQUAL, 0)`: water
  only where no land claimed the pixel. The coastline is `aux.y`'s zero contour at
  FULL height detail, so it does not step by a cell when the budget changes, and it
  costs no slope amplification. The mark is per body (the stencil is cleared at each
  `DrawOcean`), so a moon's land cannot punch a hole in a planet's sea; `--no-sea-veto`
  skips the walk to A/B it. The scene target's depth buffer is `DEPTH32F_STENCIL8`
  for this -- one renderbuffer means one sample count, which a separate
  `STENCIL_INDEX8` attachment cannot promise (radeonsi answered that pairing with
  `GL_FRAMEBUFFER_INCOMPLETE_MULTISAMPLE` at both 4x and 0x). The walk is not free:
  Earth orbit camera at `--terrain-px 1024`, 1080p MSAA4x, it is 314 draws and
  3.20 ms paint against 302 and 3.02 ms with `--no-sea-veto`; low over a coast, where
  the leaf set is deep, the walk cost 477 of 1271 draws and 1.04 of 11.12 ms paint
  (75.2 fps), against 794 draws / 10.08 ms / 82.0 fps with `--no-sea-veto`.
  Historical: both figures predate the `landMaskMatters` cull below, which cut the
  coast walk to 174 draws (#1714); re-measure before quoting any of them.
  `GeoPatch::Draw` now rejects the leaves the veto cannot change
  (`landMaskMatters`), on two brackets `buildGridGeom` publishes. `aux_asl_hi` is the
  vertex max of the exact value the `seaMask` discard reads -- the FULL-detail ASL, not
  the band-limited mesh height, so a mesh sunk under the datum can still carry
  coastline; linear interpolation makes that max the fragment max. `height_lo` is the
  mesh radius floor, and that reject is vantage-sided, so `landMaskMatters` is asked
  whether the camera is outside the sea sphere. From outside, a patch whose whole mesh
  clears the datum by a patch width means the sea's ray either misses the sphere or
  meets it behind the terrain, so the sea loses its own `GL_GEQUAL` there and the
  stamp changes nothing; the slack is exactly one `width_m` because the skirt is the
  only thing beyond the inner grid and it falls exactly one cell
  (`patch_w * h_edge/(size-1)`, never more than a patch), and a mesh-sea bake carries
  no chord-sag lift at all -- vertices sit at their analytic height. From INSIDE the
  sphere -- swimming -- the ray has to leave the water before it reaches emergent
  ground, so the sea fragment is the nearer one and wins, and the veto is the only
  thing between an underwater camera and a cliff painted over with water; there the
  floor test is off. Re-measured over the same coast: 968 draws, 10.33 ms paint,
  81.4 fps, against 1271 / 11.12 ms / 75.2 fps with the reject off and 794 / 10.08 ms
  / 82.0 fps with `--no-sea-veto` -- the veto's bill
  is 174 draws and 0.25 ms instead of 477 and 1.04. Which reject fires is all vantage:
  open ocean 83% floor / 0% high-and-dry, coast 59% / 0%, 3 km over Everest 0.3% / 16%.
  Nothing moves on screen: 1920x1080 before-vs-after at the coast pose has no pixel off
  by more than 3/255, which is that pair's own run-to-run floor. Underwater the camera
  gate is likewise worth 0 pixels on Earth -- the high-and-dry reject never fires for a
  leaf a swimming camera can see, because Earth's leaf is 958 m and no coastal leaf sits
  entirely above the datum by that much. It is a small-body guard: at radius 400 km the
  leaf is ~120 m and a coastal cliff clears it easily.
  A veto A/B needs `--terrain-sync --sim-steps`: unpinned, the async patch build and the
  wave's phase move 11362 pixels between two runs of the SAME binary at Milford Sound,
  which buries any veto effect (pinned, both controls read 0).
  `DrawLandMask` leaves the terrain program bound, and the sea drawn through the
  `seaMask` branch discards every fragment -- a screen quad's `aux` is all zero -- so
  the whole ocean vanishes with no error and a dry-looking globe still looks right
  from orbit. `DrawOcean` rebinds and asserts the sea's program for exactly that
  trap: the first "the flood is gone" screenshot of this fix was the ocean not
  rendering at all.
- **LOD measure** (pure math, pinned by tests): `px_per_rad = 0.5*viewport_h /
  tan(fov/2)` (vertical fov; aspect cancels and must not appear), and a patch
  subdivides while its projected width `lodPxWidth(width_m, dist, px_per_rad)`
  exceeds `--terrain-px` (default budget, range in settings.h), collapses below
  half. `lodPxWidth` is an approximation — terragen.h's own comment records the
  residual bias (curvature/tilt errs toward subdividing, slant range against
  it); tune `--terrain-px` by eye, not by exactness. The camera is measured in
  BODY-FIXED axes (`cameraInBodyFrame`) or the spin puts a phantom camera
  between the tree and the view.
- **Async**: `requestSubdivide` posts a worker job (priority = px_width) that
  builds the 4 children's `GridGeom`s; a main-thread continuation does GL upload
  + Bullet collision, or discards if a collapse freed the subtree meanwhile. The
  `patchAlive` pointer check holds only because every continuation lands inside
  one `poll()` with parents before children — break that ordering and it needs
  per-patch ids.
- **`--terrain-sync`** builds and attaches children in the requesting frame, so
  the tree (and the collision under a hull) is a pure function of camera
  history — two scripted runs match (#1262, #1322). Without it, async LOD makes
  runs non-reproducible: the same ground roll gives different answers.
- **Culling** (#120): conservative bounding-sphere test (centroid + 2x mean edge
  chord, side/near planes only); "true" means provably no pixel. Dropping a
  whole subtree wants relief <= ~0.65*width — the band-limiting is meant to
  supply that, but the code itself labels the argument UNPROVEN. #1687 measured it
  instead of trusting it (`[terrain] relief_over=/relief_ratio=`, worst span/width
  over live patches, any body): **0.16 at a Kerbin pad where the tree is at
  max_depth=14**, **0.31 over the Himalayas from 8 km (deepest=13)**, 0 patches over
  the bound in every sampled frame of all three poses. Bounding a patch's own verts
  (half-diagonal 0.71w) only needs span <= 1.87w, so the cull sphere has 2x+ headroom
  and is not what makes holes.
- **Upload** (mesh.cpp): a patch's grid reaches the GPU through
  `Mesh::InitMesh(PosNorIndColInterface)` — which drained no GL error at all until #1687, while
  its `PosInterface` sibling checks every call. A failed upload leaves an empty VBO: the patch
  draws nothing, the game carries on, and the Bullet hull underneath still holds. It now drains
  UNGATED (`check_gl_upload`, one `glGetError` per patch build, not per frame) and names the
  size. Proven by poisoning one call: `GL_INVALID_ENUM - src/mesh.cpp:237 after posnorcol grid
  195252 B` printed 94 times in a 6 s Kerbin-pad run and reddened every case
  (`GL_` is in DEFAULT_FORBID). An ungated drain is shared, so an older undrained error can
  surface on this line too — it names where the error was found, not what caused it.
- **Draw** is two walks per body: terrain pass, then skirt pass (skirt
  depth-tests against terrain already written). `--no-skirt` prices the second.

Telemetry: `--terrain-log` prints `[terrain] t=... body="..." patches= deepest=
max_depth= collider= collision= deep_off= cam_r= camcol= inflight= relief_over=
relief_ratio=` for the local body; e2e reads
these lines. `deepest=` only says the tree got deep *somewhere*; `camcol=` is the depth of
the leaf the drill would follow for the CAMERA's own direction, so `camcol < collider=`
means that point rides the analytic field with no Bullet hull under it. It is a render-side
probe: what physics needs is the column under the hull, and `[ground] col=/coll=` answers
that (#1682, docs/ground-contact.md finding 3.6). `inflight=` counts patches whose subdivision
job has not landed; it climbs when the worker cannot keep up with a fast-forwarded run.
`relief_over`/`relief_ratio` are the cull bullet's bound measured rather than assumed (#1687).
Under `--sim-steps` the tree REQUESTS the same patches but hand-back timing is machine-dependent, so
counts are only pinnable with `--terrain-sync`.

## 5 · Collision — and why ships fall through it

- Only LEAF patches (`depth >= max_depth`) get a Bullet body: static
  `btBvhTriangleMeshShape` over the inner (terrain-only) triangles, placed at
  the patch anchor. The margin is `terrainMargin()`: `OSP_TERRAIN_MARGIN` from
  the environment, else 0.0 (#1160 prices what margins change).
- Leaves are born and destroyed by the camera's LOD walk — collision detail is
  COUPLED to render distance. This is the root of #1355 ("ships falling through
  terrain"): zoom out, the tree merges, collision meshes vanish under a landed
  ship, and the ship falls. Pads/runways are unaffected (buildings own static
  colliders, #850).
- The mirror image (#1322): a collision leaf can be born UNDER a resting hull
  on a wall-clock tick, and the resting-contact solve twitches. `--terrain-sync`
  makes the birth deterministic. A hull parked on a deck is immune because a
  surface pad's collider is never gated out; a hull on raw terrain with neither
  gear nor legs has no support law at all (`applyGroundForces` returns at
  vehicle.cpp:6167), so for it the leaf mesh IS the ground. docs/ground-contact.md
  is the design note for who holds up a resting hull.
- **The analytic height is always there.** `TerrainBody::GetTerrainHeight` (the
  full-detail `terrainHeight`) needs no collision and no `ready` tree. Spawning
  (vehicle.cpp), EVA, the shadow march, the surfmap bake and altitude readouts
  call it directly; the autopilots reach it through `isGrounded` (guidance.cpp).
  When terrain collision is missing, these
  answers are still right — which is why "grounded" logic and physics must not
  assume a collider exists (see `Vehicle::inTerrainBand`, game.cpp's
  ground/fly regime gate).
- **World-frame placement** (#850): the ONE Bullet world rides the active
  ship's frame (`World::worldFrame`), but leaves are baked at rot-frame anchors.
  `setWorldFrame` / `collisionPlace` re-place every leaf when the world changes
  frames (bubble, inertial coast). A leaf born inside a bubble gets that frame's
  transform at birth.

### A leaf whose collider job never ran (#1559, 2026-12-14)

The same hole one channel over from #1355: a leaf that SHOULD exist is built by a job, and a
run that spends 34 s of sim in 3 s of wall can finish before the worker gets its wall
instant. Nothing said so — the hull flew through the mountain, took no damage, and the save
file parked it ~1 km inside the body. It is a race, not a certainty: the same pinned fall
went through the ground 5 runs in a row and hit it the next minute.

`reportMissingGround()` (tick.cpp) is the tripwire. Once per physics tick, after the substeps,
for every live hull it compares the hull's radius against `GetTerrainHeight` along the nadir
and prints one `[ground]` row per excursion once the hull is `kUnderGroundReport` (10 m) under
the authored surface with nothing holding it up. The branch that keeps it quiet is
`seaLevelRadius() + reliefBound()`, and that bound is authored rather than sampled. An A/B on
40 off-rails hulls (`--no-paint --time-accel 4`, 40 s of sim) measured 12.8 s user at the
substep rate against 12.9 s once per tick -- below the noise floor; it runs once per tick
because an excursion lasts seconds and the substep rate buys nothing.

Two blind spots. The sample is the authored column under the hull, so a hull inside a cliff's
side reads that column, not the peak over it. And a hull resting on a slope reads a few metres
of depth, which is why the threshold is 10 m and not 1. The false-positive side has data: of
125 pinned flight cases that start on the ground (`pad`, `splash`, `site=`), none printed a
row. The false-negative side has none -- nobody has caught a hull under an overhang yet.

`flight/1559-a` manufactures the missing collider with `--hold-jobs 0,30000` instead of
waiting for a slow machine, and `flight/1553-a` forbids the row on its `--jobs-sync` fall so
the healthy path is known to stay quiet. Making `--pin-steps` pass `--jobs-sync` everywhere
was measured and refused: the pinned fall costs 3.1 s async and 5.7 s synced, so the whole
sweep pays ~1.8x to fix one channel of one race. What is still open is whether a player on a
box that cannot hold frames sees this; the `[ground]` row is the first thing that can answer
that with data instead of a guess.

### A collider built into the ground is not a floor (#1535, 2026-12-13)

`res/meshes/runway.obj` is a 2020 x 80 m frustum: a 60 m deck with 30 deg banks
6 m deep, authored at `height_m` 2.38. The deck stands only ~2.5 m over the
terrain it is placed on, so most of each bank is BURIED and the collider outline
ends ~41 m off the centreline. `--ground-line SITE,ALONG_M,AZ_DEG,LEN_M,STEP_M`
(`buildings.cpp::groundLineProbe`) walks a line and prints both answers a wheel's
ground law has. At the #1533 spawn tenth of `ksc_runway`, azimuth 0, 1 m steps:

| m off the centreline | collider over ground | the wheel gets |
|---|---|---|
| +30 (deck edge, then the bank) | +2.47 | the collider |
| +34 | +0.10 | the collider |
| +35 | -0.47 | the terrain |
| +40 | -3.48 | the terrain |
| +41 (collider outline) | no hit | the terrain |

Before #1535 the wheel took the collider all the way to its outline, so it rode a
trench to -3.48 m and stepped up 3.5 m in one step at d=41 — `flight/1496-a`
saw 1.6 m of it under one wheel while the hull rolled off a deck edge. The law is
`wheel::groundDist`: a ray may only RAISE the analytic surface. Worst neighbour
step on both walked stations is now -0.577 m = tan(30 deg) x 1 m, the bank's own
slope; the same shape mid-deck (`along=+800`) says the hazard is the bank's toe
wherever it runs, not near a threshold. Witness: `flight/1535-a`, whose probe
calls `wheel::strutGround` (that law plus the lean projection) rather than restating it.

## 6 · The sea

Authored per body in the system JSON: `has_sea` (body key), `surface.sea_level`,
`surface.sea_color`, `surface.sea_shelf_depth` (#1584), `surface.sea_glint` /
`surface.sea_waves` (#1585, the shimmer: wave 1.0 = 0.035 m/m of slope, glint 1.0 =
each path's own authored peak — they are NOT the same peak, #1594), `surface.ocean`
("mesh" | "flat", default "mesh"), and optional `sea_density` [kg/m³] for
buoyancy/water drag (`docs/water.md`; default 1000, Earth 1025).
`sea_level` present implies `has_sea`; `"ocean"` with no sea REFUSES (a
renderer named with no sea does nothing). A sea on a banded world is REFUSED at
load (#843): a giant has no surface to stand on. A datum standing at or above
the body's highest ground only WARNs at load — the relief is an estimate, so
the loader prints rather than refuses.

**OceanMode::Mesh** — true relief everywhere; the sea carries no geometry of its
own. `TerrainBody::BuildOcean` attaches one screen quad (`create_screen_quad`, NDC xy
passed through by `oceanShader.vs`); its radius is the datum `seaLevelRadius()`, the
same sphere `waterSurfaceRadius()` floats physics on, so what paints and what floats
cannot drift apart. Drawn after opaque terrain, NOT blended (the surface writes alpha 1
on both sides, §14 #1716), with the depth test AND
depth WRITE on: the cloud deck and sky dome draw later with writes off, so a sea that
wrote nothing let the dome's coarse-mesh horizon lay a wavy veil over far water
(#1494). Coverage is all the geometry owes, because the surface is solved per
fragment: an inscribed 128-grid UV sphere has chords `R(1 - cos(diag/2))` inside the
true sphere -- 2.4 km on Earth at its 351 km cell -- so below ~5 km the camera stood
outside its own ocean and the whole sea vanished (#1585); inflating the mesh only
moves the failure, since the camera then sits inside a back-facing sphere.
`oceanShader.fs` intersects the view ray with the exact `oceanRadius` sphere in body
space, writes that hit's depth (`gl_FragDepth = zNear / fwd`, zero-to-one reverse-Z,
the same value the projection would give), and shades/waves from the exact hit point
(#1645). The ray is rebuilt per MSAA sample from `gl_SamplePosition` and the camera
basis in body space, the quadratic solved in the sub-camera frame with the Vieta
small root: body-scale float at 600 km loses ~0.1 m to cancellation, and a per-pixel
`gl_FragDepth` mixed coast samples (per-sample depth test, per-fragment depth) into a
green halo that moved with view (#1494). The shader (`oceanShader.fs`) does body-space
sine wave normals from `common/water.glsl` — four bands (swell ~153 m, roll ~54 m,
chop ~37 m, ripple ~5.5 m), each a product of two sinusoids whose factors stay
PERPENDICULAR: that is what gives a band ONE spectrum line at `2pi/sqrt(ku^2+kv^2)` and
makes "its" wavelength well defined — tilt the factors and the band splits in two, and
the SHORTER line then sets the limit. Each band lives only in the octave `[lambda/4,
lambda/2]` of its own metres-of-surface-per-pixel window — solved
from the hit distance and the camera's angular pixel size, since a screen quad has no
interpolant to take a derivative of — the old windows OPENED at the half (Nyquist) and
ran to 2x the wavelength, so every band spent most of its life folded, and an
axis-crossed set folded into a woven grid over the whole water band (#1590, #1706). The
factors also stay off the special directions: one ON a body axis draws rings centred on
the pole, a pair in the equatorial plane nodes out at it, and either pins the sea to the
map's frame — two bands carried exactly `(0,0,1)` until that was read as a rule and not
a caption, and `test_wavesource` parses them back out of the source so they stay so —
plus a Schlick Fresnel (F0 2%) gating the mirror — it used to drive alpha 0.82..0.98 as
well, which made the sea a window onto whatever lay behind it (§14 #1716), a sun glint whose
lobe widens from `swellPx` — the wave field's own cutoff, one constant shared with
`waveNormal` — once a pixel spans past the swell (with the `1/(p+2)` energy factor, so
the widening is a glitter band and not a wash). It used to start at a hand-written 100,
which left px 76..100 as flat sea under a `pow 512` pinprick; closing that measures as
nothing on screen (1/255, the run's own floor) — the value is that the two ends of the
law cannot drift apart again. The sky the sea mirrors rides the `atmos` uniform (does
this body have air light passes through), NOT `hazeParams.w`: `--no-haze` takes the fog
away, not the dome the sea would be reflecting (§14 prices what gating on the fog flag
did). The mirror earns its place because a low flight otherwise sees painted glass:
only the sun lobe moved with the wave normals (#1707; its §14 entry holds the std
numbers). What it mirrors is the dome's own surface-view law, `common/skylaw.glsl`,
through `skyReflect(refl, surfUp, sunDir, hazeColor, atmos)` (sea and parts share
it, #1772), which calls `domeSky(surfUp, sunDir, hazeColor, 1.0 - reflUp,
glowRef * skyLit)`: the patch's UN-WAVED zenith as `up`, the horizon ramp read off
the mirrored direction's elevation, and the dome's warm star glow mirrored along refl.
So the pale horizon ramp
and the glow follow the waved normal while the sun-side ramp does not, and Fresnel
gates the sum. The pow-12 term is the star's disc, `glowRef` (cos^2 of refl to the
star) its air glow; a mirror without the glow keeps a dark cliff along the waterline on
the sunward half (#1715). `skyLit` is the shell's own alpha floor for that glow,
`max(dayUp, 0.35 * glowRef * domeGlow)`: the glow is only painted where there is still
air with alpha in it, and a mirror that skips the gate lights a night sea toward a star
under its own horizon. Nothing scales the mirror by `reflUp` -- Fresnel already gates
that angle, and a gain that did bottomed out exactly where the dome is brightest. Under
the surface the ceiling is NOT this law: Snell's window looks up at the zenith's sky,
not the horizon's. What the mirror still does not mirror is the cloud deck, and the
brightening exposes broad grazing streaks -- that is where #1707 goes next.
Gains come from `seaParams` = the body's `sea_glint` / `sea_waves`.

The visible coast is still the mesh's: `DrawLandMask`'s stencil (section 4) marks
above-datum ground at full height detail, and the sea loses the depth test wherever
that ground is nearer than its own sphere hit. So near land the shore follows the
drawn terrain, and the analytic datum circle fills only water nothing claimed.

Known problems (#1494): the underwater view (above) has no sun disc or glitter in
its window yet, and the mirror outside the window reflects a murk constant rather
than the actual floor. An analytic ray-sphere
sea with no shell at all was attempted and PARKED once: its coastline degenerated to
terrain error measured at the datum (exported to
`reports/ocean-analytic-experiment2026_12_10/analytic-ocean.patch` — the stash it
came from no longer lists; the export is the durable copy, read it before
re-attempting). What ships keeps that
coast anchored by the veto instead of by the solve. Earth moved from Flat to Mesh
once the exact-sphere depth, per-sample ray and the sea mask veto (section 4) made
the shell hold up at 6371 km; the screen quad is what made it hold up near the coast.
The Flat clamp and its bathymetry tint are retired on Earth.

**OceanMode::Flat** — the terrain itself is clamped to `sea_level` (section 3),
sea areas are painted `sea_color` as vertex colour, and there is no shell.
Scale-proof: a body whose flat faces would otherwise sit below the sea-level
sphere still gets a walkable sea. No shipped body uses Flat today.

**Water physics, stage 1 (#1650, docs/water.md).** Mesh-mode seas apply
per-part buoyancy and water drag (`Vehicle::applyWaterForces` / `src/water.h`)
on the rendered sea sphere (`waterSurfaceRadius()`), with a forgiving splash
event. Flat-mode bodies keep their terrain clamp and get no water forces.
Ships/subs/swimming are #1651/#1652/#1653; #1495 is the umbrella.

Sea-adjacent readouts: `Biome::Ocean` (needs `has_sea` AND asl <= 0 — a dry
body's basin is Lowland), the surfmap's "ground+ocean" type (paints sea over
the floor sweep), `--no-ocean` (debug: see the sea floor without the water
layer; Mesh-mode bodies only) and `--no-sea-veto` (debug: leave the land
stencil unwritten, so the sea's own depth draws the coast and the coarse-cell
holes it hides come back).

## 7 · The shells that ride along

Built on demand in `TerrainBody::Finish`, all drawn after opaque terrain with
blend on, in this order (render.cpp): **ocean, clouds, atmosphere rim, rings**.
The sea writes depth, so whatever sits behind it is occluded; clouds, atmosphere
and rings test depth but write none. Clouds/atmosphere share the inside/outside
camera flip (cull FRONT when inside so the inner surface reads as a dome);
rings instead flip on the camera's side of the equatorial plane, so the
underside shows without both faces double-blending.

- **Atmosphere rim** (`BuildAtmosphere`): Fresnel limb shell at
  `seaLevelRadius + max(peaks, cloud deck) + atmosphere.thickness`. `thickness`
  is RENDER ONLY; the physical air column lives in docs/aero.md, and `atm_radius`
  is what flips the sky shader on. A rim-only body (Io, Triton) has no physical
  air — `AtmosphereParams::physical()` is the one gate.
- **Distance haze** (#1497): aerial perspective on the opaque terrain and the
  mesh ocean, so distant ground melts into the sky dome instead of ending in a
  crisp cutout. The law lives in `res/shaders/common/haze.glsl` (`applyHaze`),
  `#include`d by `terrainShader.fs`, `oceanShader.fs` (#1503) and `partsShader.fs` (#1770):
  `fog = 1 - exp(-dist * beta0 * exp(-zMid/H))`,
  `beta0 = sea_level_density * kHazeExtinction` (constants.h; 3e-5 m²/kg puts an
  Earth-density column's 1/e fold at ~27 km), `zMid` the view path's MIDPOINT
  altitude above the sea-level datum clamped at 0 (the air is flat below the
  datum, #245), `H` the scale height — a layered body uses
  `height / kAtmoScaleHeights`, its mean e-fold. Tint is `atmosphere.color`
  mixed 0.45 toward the dome's horizon white `(0.85, 0.90, 1.0)`, gated by the
  dome's own `skyDay()` of the sun's altitude AT THE FRAGMENT
  (like the dome's orbital branch — a sunlit camera can look at a night limb),
  so the night side keeps crisp dark terrain. `skyDay()`/`domeGlow()` live in
  `res/shaders/common/daylight.glsl` (#1624): the dome, this haze and the
  terrain's dusk fill all call it, and a program that tunes its own window — the
  cloud deck, whose top clears the horizon before the ground under it does —
  passes its numbers to `skyRamp()` instead of spelling the ramp again. Derived from the PHYSICAL half only:
  rim-only bodies get none, no new JSON keys. The midpoint is an approximation
  — a chord's true altitude dips below its endpoints' mean, so the orbital limb
  is under-fogged; the rim shell owns that look anyway. Settings checkbox
  "Atmospheric haze" (settings.json `haze`), `--no-haze` for A/B. Ships and pads
  read the same haze through `PartEnv` (#1770); cloud decks are still unfogged (#1502).
- **Skylight** (#1498): the terrain's ambient is the air column scattering sun
  onto the ground from the whole dome, not a fixed cool fill. In
  `common/skylight.glsl` (terrain and parts, #1770): `gain = kSkyIrradiance * (1 - exp(-beta0*H))` (constants.h;
  0.35 puts Earth at ~0.094, the old fixed ambient, so Kerbin's day survives),
  tint `mix(white, atmosphere.color, 0.5)`, hemisphere-weighted as before, plus
  a warm ground bounce `0.02 * smoothstep(-0.02, 0.15, sunAlt)` that is ALL an
  airless body gets — its night is honestly dark. Twilight: the skylight ramp
  is `smoothstep(-(0.05 + 0.25*min(tau,1)), 0.3, sunAlt)` with `tau = beta0*H`
  the column's vertical optical depth — depth rides tau, NOT the scattered
  fraction (which saturates near 0.28 for every KSP-system column). Venus
  (tau ~ 31) keeps the ground lit ~17° of sun below the horizon (the upper air
  is still sunlit), Eve (tau ~ 0.33) ~7°, thin air barely past the terminator.
  NOT gated by the haze toggle:
  fog is a view effect, this is lighting. Parts read the same law through
  `common/skylight.glsl` (#1770); the ocean still uses a body-blind floor (#1499);
  the direct beam does not redden at low sun (#1500).
  Direct sun is gated by the local geometric horizon (`sunAlt` vs
  `-sin(dip)` where `dip = acos(R / (R + alt))` is the altitude horizon dip,
  0.005 soft edge): the shadow map only holds local terrain, so without it
  slopes facing a sun 7 degrees below the horizon caught full direct light.
  Terrain, Flat-sea and Mesh-sea cloud shadows now sample the baked deck
  directly (see Ground lighting above; #1501).
- **Clouds** (`BuildClouds`): deck at `clouds.height` metres above the SEA-LEVEL
  DATUM, not above the peaks (#719 — the air profile, winds and air top are all
  authored off the datum). Coverage is a seeded FBM (`cloudCover`, a port of the
  deck shader) baked at load into a 2048x1024 equirectangular map
  (`kCloudBakeW/H`); the bake layout MUST match `cloudShader.vs` and equirect.h
  (u = lon/2pi, lon 0 at the LEFT edge, v north to south) — a half-pixel slide
  is a deck that no longer matches (pinned by tests/test_surfmap.cpp).
  `clouds.drift` is pattern-units/s creep, NOT the wind table (#714). A deck
  authored under the body's relief only WARNS at build (#719's precedent).
- **Rings** (`BuildRings`): flat annuli in the equatorial plane; far face
  culled so the underside shows and both faces don't double-blend.

## 8 · Shadows

Two separate laws, on purpose: `ComputeTerrainShadow` (terrain.cpp) is the
CPU hard lit/shadow march for hulls and pads, while the terrain fragment shader
reads the per-frame sun-depth map for the ground's own cast shadows (section 7,
Ground lighting). `ComputeTerrainShadow` is a ray from
the object toward the star against a sphere of radius `seaLevelRadius +
reliefBound()` (cheap reject, `shadowChord` in terragen.h), then up to 128
samples of the ANALYTIC height in the planet's rotating frame. It works where no
collision leaves exist, and only the planet is tested — a third body crossing
the sun never shadows the ship. `StaticBuilding::sunShadow` caches the march
keyed on quantised body-fixed pose + sun direction (~60 us per bare march; a
parked pad re-marches a few times a second, #1457), with `shadowSeen` /
`shadowMarched` / `shadowElevDeg` as witnesses (#1479).

## 9 · Loading a body (system.cpp)

The loader is deliberately hostile to typos:

- **Key whitelist per level** (`kSurfaceKeys`, `kAtmoLevel`, ...): a key the
  loader never reads refuses the load, naming the level where it IS legal
  (Levenshtein within two keystrokes). `_`-prefixed comment keys are free.
  Adding a key means adding it to the table AND reading it — both, on purpose.
- **Shape guards** (#762): `"surface": "Mun"` used to load as a bare rock with
  no line anywhere; present-and-wrong-shape now throws.
- **Retired keys are refused, not ignored**, with longer model-history messages
  ("power_scaler" and surface "power", #723) — a reader trusts a stale key.
- `has_sea` must be a real bool (`"true"` as a string refuses); `ocean` mode
  throws on an unknown string, and `"ocean"` with no sea refuses; `octaves`
  must be a whole number <= 24; `sea_level` refuses a datum at/below the body
  centre; bands + sea refuses (#843).
- Thermal/provenance fields (`temperature`, `albedo`, `even_share`, `lag_tau`
  and their `*_src` strings) belong to docs/aero.md's territory; the loader
  enforces their bounds and buffer-friendly spellings here.
- `surface.hub_camera` (#1509) is an object whose PRESENCE is a mode switch for
  the space-center scene: absent = the old whole-globe turntable ("body mode"),
  present = a ground-locked overlook ("surface mode"). `pos`/`fwd`/`up` are
  optional 3-number arrays in the body's ROTATING frame (metres / directions),
  `fov` an optional degree figure in [10, 120]; each absent piece falls back to
  the default launch-site overlook (4 km up, 5 km south, aimed at the default
  pad). The authored pose becomes orbit STATE on enter (yaw/pitch/distance, fwd
  as pan, up as the tangent basis's up); refreshWorld's body branch then
  re-anchors focus + ref from the rotating frame EVERY hub frame, BEFORE its
  ComputeView and the terrain LOD pass — so the view stays put through spin and
  warp while RMB drag / wheel / MMB pan steer and persist (#1510), and the LOD
  sees the surface pose rather than the body-centred Follow() pose. Anchoring
  after the LOD pass, or parking a pose once in the render frame, are the two
  traps here. `pos` inside the base sphere refuses at load. `--hub-cam-dump MS`
  prints the live camera in exactly these coordinates, paste-ready. Zero
  vectors for fwd/up refuse; the keys live in `kHubCamKeys`.

**Heavy phase** (`postHeavyPhase`, main.cpp): per body, `BuildRootGeoms`
(measures max_height, bakes the 6 root `GridGeom`s — pure math, safe on the
worker) then `Finish` on the main thread (AttachRoot + Build atmosphere/clouds/
ocean/rings). The star is always sync; up to two more bodies are sync (solid
from frame one — the `[heavy] sync:` line is an e2e anchor). Everyone else
defers to the job runner. `surface.max_height` stays at its default until
`AttachRoot` applies the measurement, and `refreshParamsCache` must follow —
the palette ramp reads it.

## 10 · CLI knobs for this system

- `--terrain-px N` — the LOD budget: a patch subdivides above N projected px,
  collapses below N/2. Default 512, range 128..1024 (settings.h). The fine end
  is a trap: the budget is per patch, so very low values ask for tens of
  thousands of patches the single async builder never delivers — and collision
  only exists at `collider_depth`, so the ship gets no ground. It cuts both
  ways: a deeper *mesh* competes for that same builder, and at px 128 the
  [8,14] cap leaves 564 collider patches where cap 12 left 708 (#1568).
- `--terrain-depth N` — debug: pin every body's leaf depth, past the radius law's
  `[8,14]` cap; 0 = the law. Colliders stay at `terrainColliderDepthLaw` -- the
  same law since e17b6cd7, where it used to hold at 12 -- unless
  `--terrain-collider-depth` says otherwise. The dial for measuring a deeper leaf (#1568), and the
  reason `collision=0` poses are now visible (docs/ground-contact.md §2).
- `--terrain-transect 'NAME,CIRCLES,SAMPLES[,at=SITE][,len=][,step=]'` — asl along a line at
  each depth, so the collider level and the drawn level can be compared directly. How far
  apart they actually sit is measured once, in docs/ground-contact.md finding 7 (#1688).
- `--terrain-sync` — build LOD inline; deterministic tree + collision. Use it
  for anything reproducibility-pinned.
- `--terrain-log` — periodic `[terrain]` LOD stats for the local body.
- `--no-skirt` — skip the skirt pass (A/B the crack filler).
- `--no-ocean`, `--no-clouds`, `--no-atmosphere`, `--no-rings` — drop shells
  individually (debug: see the ground without the layers over it).
- `--no-haze` — drop the distance fog on terrain/ocean only; the sky dome and
  limb rim stay (A/B the aerial perspective, #1497).
- `--cloud-mesh N` — cloud shell tessellation only; the baked detail texture is
  fixed at 2048x1024.
- `--no-paint` — skip the 3D PAINT pass only (pixels): no skybox, terrain,
  ocean, ships or postfx. The 3D STATE pass still runs every frame — camera
  re-pose, terrain LOD and its collision bodies — so the simulation is
  untouched; that is what makes it the tool for log-reading rigs (#666).
- `--ground-line SITE,ALONG_M,AZ_DEG,LEN_M,STEP_M` — walk a line across one
  launch site and print both answers a wheel's ground law has: `ray=` (the
  collision world), `ana=` (the analytic surface) and `wheel=` what
  `wheel::strutGround` hands a wheel there. Repeatable; see 5's buried-bank table.
- `--terrain-audit` — bill every body's geometry budget and leave: leaf depth,
  the cell that depth bakes, authored relief against it, a heightmap's texel
  pitch against that cell, the depth-by-depth fade ladder. Corpus-level; read
  with docs/terrain-quality.md.
- `--terrain-transect "NAME[,CIRCLES][,SAMPLES]"`, or
  `"NAME,len=SPAN,step=STEP,sites=N"` for short fine cuts at fixed sites — one
  body's height signal at full detail and as each depth of a ladder bakes it.
  Takes `,oct=|amp=|freq=|pers=|det=m` to override the height policy for that
  dump only, which makes a generator A/B one run. Read with
  `utils/terrain_audit.py`.
- `--terrain-stats BODY|*` — a body's height distribution on the census grid
  (`--surfmap-n` wide, cos-lat rows), as elev above the mean radius: min/max/mean,
  then a quantile row that IS the `sea_level` a target water share needs (95 % water
  reads the 95 % column), then a share row: the fraction of ground under a datum at
  that height -- on a wet world exactly the census's ocean bucket, on a dry world the
  fraction that would drown. Datum tuning is one calculation instead of a census
  boot-walk (#1720). Quantiles are grid-quantised and share-weighted reads hide peaks:
  Shay's 95 % column reads ~971 m, but its tallest ground -- 2153 m at 1024, and it can
  sit on a near-zero-weight row -- is what a fully ocean datum must clear, so run fine
  for the datum you ship.

## 11 · Tickets that define the frontier

- **#1488** Improve terrain generation (XXL): the current gen is "get something
  on screen"; Earth's heightmap is low-res (the ticket says ~11 km texels; the
  bake has since gone native -- `c8d16fac` 2026-12-19 shipped 5400x2700, ~7.4 km
  texels at the equator, finer than the ticket's figure) and the gen doesn't
  really work with it. Wants measurements and a plan, not a rewrite first.
- **#1494** Ocean rendering umbrella (XL): its two shell symptoms -- disappears
  near the camera, terrain pokes through -- are solved (`204eb350`'s per-pixel
  quad, `704e8326`'s land veto); the ticket stays open on the underwater-view
  gaps section 6 lists (no sun disc or glitter in the window, the mirror
  reflecting a murk constant). The analytic-sea attempt is parked in
  `reports/ocean-analytic-experiment2026_12_10/` (section 6; the stash it was
  exported from no longer lists).
- **#1495** Water physics umbrella (XL): stage 1 floating/sinking landed as
  #1650 (`docs/water.md`); Flat clamp kept for now by decision; ships/subs/
  swimming/polish are #1651–#1654.
- **#1355** Ships falling through terrain (XL, design): collision coupled to
  render LOD; the tracking ticket for the real fix. Read with #1322 (the
  twitch) and #1262 (determinism, mitigated by `--terrain-sync`).
- **#1279 / #1280** Earth's ground is flat at airfield scale; some real
  airfields are underwater — the heightmap-resolution pain, player-visible.
- Older but load-bearing: #404/#406 (apsides are centre radii; one mean-sea
  sphere every altitude measures from), #719 (shells off the datum),
  #841 (height/palette agreement), #850 (building frames + collision placement),
  #1478/#1479 (reliefBound in the shadow sphere + its witness).

Ticket FAMILIES — symptoms that look unrelated but share a root; read them
together, don't fix one in isolation:

- **Losing the ground** (#1355's family): #24 (zooming out removes ground
  under landed ships), #944 (ships fly below the ground), #488 (10x warp),
  #340 (rails ticks step over the ground at high warp), #957 (grounded
  flicker after pad spawn), #1252 (ground catches up a frame late). All are
  collision-coupled-to-LOD or warp-vs-ground symptoms.
- **Shadows**: #1454 (only the ground of the body you ride casts shadows —
  your own structure, the Mun, another ship occlude nothing), #1477 (shadow
  rays are slow: ~60-70 us per answer). The march itself is §8.
- **Margins**: #865 (what breaks without collision margins), #1160 (margins
  change hull handling). `terrainMargin()` is the knob; default 0.
- **Camera vs ground**: #916 (nothing keeps the orbit camera out of the
  ground), #917 (camera re-measures ground height every frame).
- **Runway grading**: #1496 banked the deck (2000 x 60 m on a 6 m slab, 30 deg
  shoulders reaching 10.4 m past the deck) so a wheel leaves onto a buried
  ramp, not the invisible kerb #1261 measured (a 0.777 m ground step in one
  0.05 s tick); `wheel::kGroundRaySlop` (1.0 m) keeps the ground ray on the
  falling-away bank at speed, where the old 0.2 m slop missed it and the
  analytic fall-through dropped the wheel ~1.7 m. The siting rule is now the
  slab band over deck+bank, not a flatness guess (#1278). #1262's
  scheduling-dependent surface answer at the edge remains, but the step is
  gone (e2e flight/1496-a). Survey side: docs/survey.md.
- **Terrain-aware flight**: #614 (the ascent autopilot accepts and flies an
  ask that is inside the body's terrain).

## 12 · Habits that generalize

- **Pure math stays pure.** Height/colour/grid/LOD-measure math lives in
  terragen.h with no GL/Bullet/state so tests pin literals. The game half
  (terrain.h/.cpp) does uploads, Bullet, draws. Keep the split when adding
  features; a height rule you can't unit-test will drift.
- **Worker jobs snapshot values.** `TerrainParams` is copied by value into the
  job; the worker never touches the body, GL or imgui, and hands back a
  main-thread continuation. Same rule as everywhere in job.h.
- **Heights are a pure function of (position, depth).** Any new octave, clamp or
  jitter must respect the fade argument or seams appear between patches.
- **Ask which datum** before writing an altitude: radius, seaLevelRadius, asl,
  max_height (measured, late), authoredPeak (early), reliefBound (the safe
  one). Clouds, air and shells are datum-authored (#719); relief is radius-signed.
- **Anchor-relative baking + double composition** is the precision story: never
  bake body-centred float32 positions, never compose a patch MVP in float.
- **Provenance travels with figures.** Authored numbers carry `*_src` strings or
  an "unauthored" sentinel from authored.h — 0 and -1 both mean something.
- **Loader policy: refuse, don't fallback.** A named heightmap, a sea on a
  giant, an unknown ocean mode, a retired key: all throw with the body named.
  Silent degradation is how `"surace"` once deleted a planet's sea.
- **Equirect layout is one convention** (lon 0 at the LEFT edge, north up, row 0
  = north) shared by the HM16 loader, the cloud bake and the surfmap. Change it
  in equirect.h and three consumers move together — that's the point.

## 13 · Re-derive, do not quote

The numbers in this doc (depths, budgets, thresholds, res) came from the code
as of writing and will drift. To re-derive: run
`SDL_VIDEODRIVER=offscreen ./osp --timeout 30 --terrain-log --terrain-sync` on
the body of interest, read the `[terrain]` lines; `--terrain-audit` for the
whole corpus's budget in one leave; `make test` for the pinned
math literals; the loader's refusal messages for the authored bounds. Where
this doc and the code disagree, the code wins — and fix the sentence here in
the same commit that changed it.

## 14 · History: what was added when

The repo predates the current game: the 2016 prototype already carried a
GeoPatch, and today's system is its direct descendant — the 2026 rewrite
commit calls the old noise "a 10-year-old elaboration". Dates are commit
author dates. To re-derive any entry: `git log -S'<symbol>' --reverse -- src/`
for a symbol, `git log --follow -- <path>` for a file that moved.

### 2016–2019 · the ancestor prototype

- `91d58ec9` 2016-05-03 — initial: a 780-line main.cpp with `struct GeoPatch`
  (depth/max_depth/Update, cube-face corners); the leaf-collision hookup is
  present but commented out.
- `4b786e00` 2016-09-18 — "cleanup": code moves into src/; terrain-leaf
  collision goes live (`addTerrainCollision` uncommented).
- 2017–2019 — GL 3.3 core conversion, imgui + fonts, submodules; then the
  repo sleeps.

### 2025 · a brief stir

- Four commits (May–June 2025): orbit-camera rotation fix, a source
  reformat, a COM-vector-return fix, one merge. No terrain work.

### Aug–Sep 2026 · the current system

- `31f04a2c` 08-19 — first commit of the revival: camera and frame-switch work
  opens the day (`3e54dc2c` is the fifth of it); the terrain work starts 08-21.
- `09e94eb4` 08-21 — system loaded from JSON (bodies + frames);
  `28a8dd84` 08-21 — per-body terrain and colors; the `sea_level` key.
- `de50562e` 08-22 — terrain shadows: a per-part ray test darkens what the
  ground occludes.
- `03d7fa62` 08-23 — convex-hull ship parts; terrain-collision off-by-one fix.
- `650d12a0` 08-24 — skirts mask LOD cracks (the crack-filler arrives).
- `8b77c16c`..`c48b9d01` 08-28 — terrain split out of main.cpp into
  terrain.h/.cpp.
- `301c64b4` 08-29 — the LOD screen-px budget (`--terrain-px`) + centroid
  height fix.
- `a9691637` 09-01 — child-patch generation goes async; `buildGridGeom` /
  `terrainHeight` extracted as the pure-math half.
- `dd2f5c65` 09-04 — **the height model, rewritten from scratch**: today's
  FBM continents + masked mountains, band-limited grids
  (`terrainDepthFade`), numerically MEASURED `max_height`, `seed_rot`,
  radius-scaled LOD. It replaces the 2016 noise, which aliased into stepped
  terrain at coarse LOD.
- `47fd427c` + `0a8616db` 09-08 — cloud decks; coverage baked to a texture.
- `930cb314` 09-13 — reverse-Z infinite-far depth; the skirt's stencil gate
  goes away.
- `888e0611` 09-14 — anchor-relative patch meshes (float32 camera jitter
  dies); `f1a33baa` 09-14 — **the ocean shell**: a separate water surface
  with waves and specular (Mesh mode's origin).
- `dd703026` 09-23 — heavy per-body terrain streamed (the heavy phase /
  `postHeavyPhase` ancestor).
- `58ceda25` 09-25 — planetary rings.
- `19f97d76` 09-26 — render-only skirts excluded from the collision BVH;
  `b5e2e634` 09-26 — three errors fixed in the LOD projected-size measure
  (`lodPxPerRad`).
- `7df20655` 09-28 — biome classification (ocean/lowlands/midlands/mountains).

### Oct 2026 · the sea becomes data

- `534d06f7` 10-07 — **OceanMode mesh/flat** (#192): the shell is a 128-ring
  UV sphere whose flat faces sit ~radius/13300 below the sea-level sphere —
  45 m on Kerbin, lost in the relief, but ~480 m on Earth, where the sea floor
  stuck out above the water. Earth opts out of the shell: the Flat clamp and
  the `sea_color` paint come back. This is Earth's clamp's origin; the
  tessellation problem it dodged was #192, and the fixed 128-ring shell is
  still what #1494 fights (shell vanishes near the camera, terrain pokes
  through on Earth).
- `b4770507` 10-08 — the Earth heightmap, composed with a fine noise
  residual; `6c171b2f` 10-08 — its `max_height` fix; `5ed5530f` 10-08 — one
  lon/lat convention in equirect.h (#203/#200).
- `9c96dba0` + `2cfc6b1b` 10-24 — the mean-sea sphere: every altitude in the
  game measures from ONE datum (#404/#405/#406).

### Nov 2026 · datums and loader discipline

- `1c873592` 11-04 — the sea-level datum is the air's base: below it, rho is
  rho0 (#245); `64feed11` 11-04 — the datum gets a fixture (#412).
- `2560fd31` 11-10 — a heightmap world's highest ground is its map, not its
  `amplitude`; `7c9b6294` 11-10 — the new loader guards had holes (bands,
  floats, signs, ranges); `b034c66b` 11-11 — absent is legal at all six
  gates (#762); `35759b19` 11-11 — `power_scaler` refused in both spellings
  (#723).
- `349bad6c` + `240a0e4c` 11-15 — a misspelled body/leaf key refuses instead
  of deleting a world (#771).
- `ec7bfde6` 11-14 — the height-grid review (#841); `82348c2f` 11-15 — a gas
  giant can no longer author a sea (#843).

### Dec 2026 · determinism and shadows

- `e7d522da` 12-01 — `--terrain-sync`: the tree builds inline, so the ground
  lands on a sim tick and runs reproduce (#1262, #1322).
- `7d023bc5`..`1866467d` 12-08 — the shadow campaign: a parked pad stops
  re-marching the sun every frame (#1457), a pad stops banking a verdict from
  unbuilt ground, a NaN sun can't reach the march's int cast (#1480), the
  march's sphere uses `reliefBound()` (#1478), and the verdict gets a witness
  (#1479).
- Never committed: the analytic-sea experiment — `stash@{0}`, exported to
  `reports/ocean-analytic-experiment2026_12_10/` (section 6). Its ray-sphere
  solve is what `204eb350` shipped; what it never solved was the coastline,
  which is why the shore here is still the veto's, not the solve's.
- `2fef750b` + `221bd579` 12-22 — the sea reads its own numbers, then goes under
  it: `oceanShader.fs`'s view vector, inside root and wave-fade width were float32
  accidents at body scale (a 0.5 m staircase in every angle taken off `V`, a root
  whose sign flips within 0.15 m of the surface, a derivative of a value built from
  `gl_FragCoord`), and `common/waterfog.glsl` brings the underwater law — absorption
  and murk on sea and terrain, no sky/deck/dome/rings for a body you are inside, and
  Snell's window from below (#1494, #1652; the parked `underwater-rendering` branch,
  minus the coverage proxy the quad made pointless).
- `204eb350` 12-22 — **the sea loses its mesh** (#1585, #1494): `BuildOcean`
  attaches one screen quad instead of the 128-ring shell, since
  `oceanShader.fs` already solved the exact sphere per fragment (#1645) and an
  inscribed sphere's chords sit 2.4 km inside Earth — below ~5 km the camera
  was outside its own ocean. `DrawOcean` writes depth, so the sky dome's
  coarse horizon can no longer veil far water, and `waterSurfaceRadius()`
  answers the datum rather than the shell's 0.1 m render offset. The atlas row
  reads "sea surface"; render/148 and render/149 followed the label.
- 12-22 — the sea-mask walk pays for the coastline, not the globe (#1704): the
  veto stamped every visible leaf, so `GeoPatch::Draw` now rejects leaves whose
  bake brackets cannot change a pixel. The brackets (`aux_asl_hi`, `height_lo`)
  are the vertices' own aux.y max and mesh radius floor — the first is full-detail
  ASL, which is why the mesh height is no substitute; the reject split and the
  477→174 draw / 1.04→0.25 ms bill are in section 4.
- 12-22 — and the `height_lo` reject learns where the camera is (#1704): the
  "a clear patch loses its own depth test" reading only holds OUTSIDE the sea
  sphere. Under it the sea takes the far root at alpha 1, is nearer than any
  emergent ground, and the veto is all that keeps a cliff from being painted
  over. `landMaskMatters` now asks; Earth pixels do not move (measured pinned),
  a 400 km body's 120 m leaf is where it bites.
- 12-22 — the sea gets a surface to show (#1706, #1707): `common/water.glsl` rotated
  its band wavevectors off the body axes and cut every band to the octave
  `[lambda/4, lambda/2]` of metres-per-pixel, because a band opened at its own Nyquist
  half folds into a woven grid no matter how it is faded; `oceanShader.fs` mirrors the
  sky (Schlick, the same `mix(hazeColor, white, 0.35) * (0.10 + 0.90 * skyDay)` spelling
  the underwater ceiling uses) and widens its sun lobe with distance. Close water's
  std across a crop went 2.9/7.8 → 5.4/17.3 levels, and at 600 m 3.4/9.0 → 9.5/26.2
  (a downward aim over deep open ocean at `--no-haze`, 200x200 crop). The horizon's
  own step under that first mirror: 85.8 → 58.2 levels at the #1703 coast, 157 → 141
  over open ocean in daylight -- the line stayed, because what it mirrored was a
  painted sky constant, not the rendered dome. The flat-sea path
  (`terrainShader.fs`) still reads waves only through the ground specular — the two
  paths' shading units are #1594's to reconcile.
- 12-22 — the wavevectors obey their own caption (#1706): two bands ran on exactly
  `(0,0,1)`, which draws rings centred on the pole and pins the sea to the map's frame,
  and two bands shared it. Their factors now straddle mid-latitudes, perpendicular so
  each band keeps ONE spectrum line for its px window to be keyed to. rms held at 0.863,
  so the `1.157` normalization did not move; `test_wavesource` reads the rules back off
  the source and reads them red against the old literals.
- 12-22 — the sea's mirror knows whether there is a sky, and its glint knows where
  the waves end (#1707): `skyMirror` read `hazeColor` whatever the body had, so an
  airless ocean mirrored a grey wash; gating it on `hazeParams.w` then took the
  reflection away under `--no-haze`, which turns the fog off and leaves the dome up
  (58 levels off the whole sea). It rides a new `atmos` uniform instead. The glint's
  widening ramp started at a hand-written 100 px while `waveNormal` cut the field at
  76, leaving a band of flat sea under a `pow 512` pinprick; both ends read `swellPx`.
  Shipped pixels do not move (1/255) — these are laws that had come apart, not looks.
- 12-22 — #1703's lattice is back, and it is the murk's doing: `221bd579` handed
  `terrainShader.fs` an unconditional `applyWaterFog`, so any fragment whose *mesh*
  position sat inside the sea sphere paid for the whole near-tangent chord to it.
  Chord sag is zero at a leaf's vertices and worst at its centre, so Earth's coast
  at `--terrain-px 1024` painted as a halftone lattice of murk cells with the
  corners left green — the #1703 picture, through the shading rather than the
  depth test. Bisected on a green-pixel count at the ticket's own repro pose
  (68190 clean, 5948 latticed; `2fef750b` clean, `221bd579` bad), and the fix is
  to ask the same question the veto asks: `aux0.y`, plus which side of the datum
  the camera sits on. Divers are untouched (0 px off at two fjord and bay poses);
  the cost is that dry ground across a bay no longer pays for water it does not
  pass through, which was never a real water path anyway. The camera's side of
  that question moved to the CPU with it — `TerrainU::CamAlt`, doubles set beside
  `WaterRadius` — because `|camRel|` at 6.4e6 m carries 0.5 m of ulp: the float32
  test that used to decide it put a camera 0.25 m under the datum on the air side
  77% of the time, and its answer turned with heading. `cameraUnderwater()`, which
  hides the sky and rings of the world you are inside, reads the same number.
- 12-22 — #1712: the same chord, the other leg of it. A far coast grew dark dashes
  that `--msaa none` erased. Every suspect looked guilty in a per-pixel average, so
  each had to be killed by variant or reject: the land veto and the skirt left the
  count untouched, inflating the sea's ray solve by up to 20 km moved 986 px and not
  one dash, while the sea's own reject showed its ray clearing the datum by 5-20 m
  at exactly those samples. The producer was `applyWaterFog` running AFTER
  `applyHaze`: coastal ground within a metre of the datum pays for a grazing chord
  of tens of km, so `trans` goes to zero and multiplies away the light the air had
  already put there, leaving only the murk constant; MSAA then showed a pixel a
  fraction of such samples against bright sea. Swapping them is the nesting the ray
  really has (water innermost, air outermost): 192 dashes to 0 at the reported pose,
  and 4x / 8x / none now resolve the same frame there. Cheap elsewhere -- mean
  |diff| 1.97/255 over the coast frame, 2 px at the #1703 orbit pose. Two traps
  worth remembering: an A/B across different `--msaa` modes is not a control (4x and
  8x differ by more than the fix did), and a patch whose anchor text has drifted
  reports maxdiff 0 for a fix that never landed -- assert a patch moved pixels.
  Two guards re-checked afterwards because the reorder could have weakened either:
  under `--no-haze` the swap is inert (`haze.glsl` early-returns) and the whole band
  is murk-dark, so there is no contrast left to measure; and the #1703 mutation
  (`aux0.y` -> the mesh radius) still collapses the green oracle through the new
  order, 30834 to 11136. The chord is still charged for water the land veto denies
  -- that modelling half is #1713.
- 12-22 — #1715: from 7 m above open ocean the sea drew a dark cliff along its own
  waterline, and it read as a shelf of seabed. It was not terrain: the rows above the
  edge are flat sky (199 luma, p5 = p95) and the sea under it read 88. `skyMirror`
  carried a gain of `0.35 + 0.65 * reflUp`, and at grazing `reflUp ~ 0` -- the mirror
  at its floor exactly where Fresnel asks it to dominate, mirroring a painted sky
  constant instead of the dome that is brightest at the horizon. The law moved to
  `common/skylaw.glsl` and both `atmosphereShader.fs` and `oceanShader.fs` call it, so
  the sea mirrors the dome's own horizon-haze ramp along refl: step 111 -> 14 on the
  hand-picked row bands then in use (the pose-derived rig below restates it as
  103 -> -1.2), orbit sea rgb +5%, #1712's dash count still 0, and the dome's pixels unmoved (the extraction is a no-op there). Priced and dropped:
  mirroring off the un-waved normal, to keep the broad grazing streaks the brightening
  brings -- step 14.1 vs 14.3, so those streaks are not that term's doing.
- 12-22 — the rig said #1715 closed the step, and the rig was wrong. Per column it took
  `argmax |dI/dy|` over rows 200..460, which finds the waterline only while the
  waterline IS the frame's steepest edge: once the mirror brightened the sea the argmax
  slid 11-20 rows INTO a grazing crest, so "step 16 / 11" at 0/90 deg of camera azimuth
  was within-sea band contrast. Derive the edge from the pose instead -- the ray stops
  meeting the datum sphere at `dot(rayDir, zenith) = -sin(dip)`, row 318 +-1 at 7 m,
  identical for every arm -- and sample 3 rows each side. Then the ring at the #1715
  vantage is 103 / 102 / 112 / 141 levels before #1715, and `b9a1bb01` leaves
  -1.2 / -1.9 / 8.4 / 40.7 at 0/90/180/270 deg: closed cross-sun, still a cliff
  sunward, with the star +27.6 deg up and 38 deg off the 270 axis.
- 12-22 — that cliff was the glow term. The dome paints a wide warm glow toward the
  star (`cos^2` in the view direction, worth +53 levels at 38 deg off it) while the sea
  mirrored only its pow-12 disc, so the glow became the law's fifth term with the sea
  feeding it `pow(dot(refl, sunDir), 2.0)`: the ring closes to -1.3 / -1.9 / 0.2 / 1.8
  levels -- no waterline step left to measure at that pose. Cost: sunward sea +33
  levels and 2.2% of the band pins at 255, a clip worth a soft knee. `pow 4` priced at
  step 22 / sea +22; the author chose the dome's own window -- one law, no second
  constant. `tests/test_skylaw.cpp` pins the sharing off the sources (both programs
  include `skylaw.glsl`, both call `domeSky`, its glow argument is `refl`-fed not
  `V`-fed, and the retired `reflUp` gain and flat mirrored sky constant stay dead).
- 12-22 — the mirrored glow needs the shell's ALPHA gate, not just its colour. With the
  star 3.46 deg UNDER this vantage's horizon the sea read 24 levels and the glow term
  was worth +6.7 of them, warm, toward the azimuth where the star sets, over a dome
  whose alpha is 0. (That vantage is lat -63.5 with the star's declination -23, so the
  star is circumpolar there and never sinks past -3.5 deg -- a deep-night sea has to be
  shot from mid-latitudes.) Gating the mirrored glow by `max(dayUp, 0.35 * glowRef *
  domeGlow)` -- the same floor the dome adds to its own alpha -- takes the excess to
  +0.7, and is inert whenever `dayUp` is 1 (day az0: 0 px changed, az270: 226 px by 1
  level).
  Still open on #1707: the mirror's day gate sits at the wave patch while the dome
  gates at the camera (from 2 km up the sea horizon is ~160 km out, ~1.4 deg of star
  altitude, against a `skyDay` ramp ~17 deg wide); below the day ramp the sea still
  paints 10% of a DAY sky over a transparent dome, so the step goes NEGATIVE -- 19
  levels of sea brighter than sky at -3.5 deg; the dome's horizonMix is a slant path
  that caps at 0.84 for a grazing fragment while the sea passes `1 - reflUp` up to 1.0,
  so the mirror runs a few levels paler than the sky it mirrors; `haze.glsl`'s tint is
  a third horizon colour and `cloudShader.fs` a second warm glow; the cloud deck is
  still unmirrored.
- 12-23 — the sea stops being a window (#1716). The shell blended `mix(0.82, 0.98, Fresnel)`
  over whatever an earlier pass left in the pixel, and no term asked how much water the ray
  crosses. Frame-clocked pairs (`--sim-steps 4000`; two identical runs differ by 0 px) against
  the same frames with the sea forced `alpha = 1`:
  - Earth, 222 m up, day: with haze on, 283,383 px change by more than 2 (band means 0.2-3.7,
    max 9); with `--no-haze` -- the comparison that showed the floor plainly -- 460,075 px
    change by >2 and 187,460 by >8, means 8.6-10.5 over rows 332-520. What leaks through is
    the floor's MURK, not floor detail: `terrainShader.fs` already absorbs a submerged
    fragment through the water chord before the blend ever runs.
  - Kerbin, 0.46 m up, night, sea edge at row ~505 of 1080: in rows 515-560 the starfield
    behind survives onto the surface at 23% (600 px, 105.9 -> 24.8 luma; forced opaque 20.6,
    the water's own level). That band is ~55 px wide because the floor there is ~170 m down
    and a 0.5 deg ray never descends that far: the ray crosses ~10.5 km of water and leaves
    the shell into empty space, so the pixel behind the water holds only the skybox.
  `alpha = 1.0` is written literally at the single `fragColor` write, which is what
  `test_skylaw` pins. The `GL_BLEND` pair around the quad draw left with it, and the draw now
  asserts blend is off -- an inherited additive blend would composite the sea even at alpha 1.
  Tracked as #1717, not fixed here: showing a bottom, or an object under the surface, wants the
  water column per fragment -- which is also #1713's chord bound, so it should be one
  mechanism, not two. The pale near-horizon band (#1715) is mirrored dome plus haze and does
  not move with alpha.

## 15 · Reports and measurement records

`reports/` holds 68 immutable snapshots (QWEN.md: never edit one after work
starts). Most are other systems'; these touch the ground. Each is a
dated picture of the tree at its commit — when a report and the code disagree,
the code wins, and the report only tells you what was true then.

- **terrain-gen2026_09_03/** — the last snapshot of the OLD noise model (12
  octaves, persistence 0.6, additive `seed_offset`, no heightmap support),
  superseded the next day by `dd2f5c65`. Historical only: do NOT cite it as
  the current model — it is deliberately stale.
- **pioneer-distant2026_08_19/** — the research behind the reverse-Z
  far-plane and float64 techniques the code uses, and behind LOD-as-a-
  subdivision-setting: infinite-far rendering, float64 until per-body views.
  Why the skirt and the reverse-Z depth exist at all. The "Pioneer technique"
  name itself survives only in 2026 commit messages, not in the code.
- **floating-origin2026_08_25/** — why physics needs NO floating origin
  (Bullet runs `USE_DOUBLE_PRECISION`) but rendering does (float32 ships swim
  at ULP(distance) from the origin). The origin of renderOrigin — the report
  covers frame re-anchoring on SOI crossings; anchor-relative baking (§12) is
  a later step (`888e0611`, §14).
- **precision-scaling2026_09_22/** — the render-path half of that story,
  IMPLEMENTED (`partPoseRelCom`, camera view built from the anchor); the
  physics-side floating origin is still future work.
- **physics-vs-bullet2026_11_25.md** — the #1092 audit: Bullet does
  integration and collision bookkeeping only; the terrain BVH is one of its
  static-world roles. Read with §5.
- **runway-wheels2026_11_14/**, **landing-legs2026_11_21/**,
  **ladders2026_11_21/** — the ground-law campaign plans (wheel.h springs,
  surface-attached legs, EVA ladders). Adjacent territory (§1): their terrain
  side is datum questions, not the patch tree.
- **surface-temp2026_11_12/** + **surface-temp-lag2026_11_12/** — what
  `groundtemp.h` does and the effects it doesn't (the lag gap). Aero
  territory (docs/aero.md), but the temperature hangs off the ground datum.
- **ocean-analytic-experiment2026_12_10/** — the parked analytic-sea attempt,
  exported from `stash@{0}` (§6). The only report here that carries code (a
  patch) rather than prose; it is also the only durable copy of that work.

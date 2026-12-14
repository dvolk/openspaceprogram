# How good is the ground, in numbers

Terrain has been re-done several times and usually dropped, because the only
feedback was a visual description ("too smooth", "potato-ish", "flat at airfield
scale") and the agent had to one-shot a fix for it. This doc is the measurement
layer: two probes in the game that bill facts, an analyzer that does the
arguing, and the corpus baseline as of 2026-12-14. A terrain change now answers
with a table, not a vibe.

Companion: docs/terrain.md owns what the system *is* (patch tree, datums,
collision, sea). This doc owns how to *judge* it. Neither is a spec.

## 1 · The instruments

| Instrument | Answers | Never answers |
|---|---|---|
| `./osp --no-paint --terrain-audit` | every body's geometry budget: leaf depth, the cell that depth bakes, authored relief vs that cell, a heightmap's texel pitch vs that cell, the leaf count the quadtree claims, the depth-by-depth fade ladder | what a given camera actually builds (`--terrain-log`), whether the async builder keeps up |
| `./osp --no-paint --terrain-transect "NAME[,CIRCLES][,SAMPLES]"` | the height signal along great circles: what a world carries at all | the metre scale on a big body — a 16384-sample circle steps ~230 m on Kerbin, so the sub-460 m bands dash |
| `--terrain-transect "NAME,len=SPAN,step=STEP,sites=N"` | the same field along short fine cuts at fixed sites: what a pilot's eye reads | the whole-body picture (a 20 km cut cannot hold a 100 km wavelength) |
| `utils/terrain_audit.py DUMP...` | the reading: bands by wavelength (share and rms), 30 dB knee, spectral slope H, what a pilot sees at 1 m..100 km with field vs mesh side by side, the depth the LOD law asks for, land-only spectra for Flat-sea bodies, A/B tables when the same body appears twice | anything about shading, colour, skirts |

The transect takes policy overrides for one dump only —
`,oct=N|amp=m|freq=f|pers=p|det=m` — so a generator A/B costs one run instead of
a JSON edit, and the header prints what it applied. A dump that hides its own
policy is worse than no dump.

```
SDL_VIDEODRIVER=offscreen ./osp --no-paint --terrain-transect "Kerbin,len=20000,step=0.5,sites=6" > tmp/taudit/span_Kerbin.txt
SDL_VIDEODRIVER=offscreen ./osp --no-paint --terrain-transect "Kerbin,len=2000,step=0.2,sites=6,pers=0.9" > tmp/taudit/pers_Kerbin.txt
python3 utils/terrain_audit.py tmp/taudit/span_Kerbin.txt tmp/taudit/pers_Kerbin.txt
```

## 2 · What the numbers mean, and how they were pinned

`band rms = sqrt(2 · band energy / samples)`. Pinned by test, not by algebra:
white noise of std 3.0 and a 10 m sine both answer exactly right (the factor 2
is the one-sided rfft; `samples` is cuts × samples-per-cut because the analyzer
SUMS periodograms across cuts), and a real Kerbin span agrees with an FFT
band-pass filter to the last digit — 2.156 / 6.717 / 21.339 / 68.374 m for the
1.7-17.6 / 17.5-176 / 175-1763 / 1763-17633 m bands.

A band only **partly** inside a dump's window dashes instead of reporting a
small number. Both ends: below the dump's Nyquist, and above its own cut
length. The analyzer's first version summed the partial bands and printed
`0.00%`, which read as "the generator puts nothing at 100 m-1 km" when the
truth was "we did not look there". That wrong reading is why this sentence
exists.

`H`, the spectral slope, is `rms(λ) ∝ λ^H`, fitted on the PSD over the decades
the dump can hold (≥1 decade required, log-binned so one dense decade cannot
outvote another). It is the one figure that compares a 13 km asteroid with a
6371 km world, because it says how relief *splits between scales*, which is
what survives a radius change. H=1 is power ∝ f^-2. The octave policy bills
`log2(1/persistence)`; real relief is self-affine nearer 0.6-0.8.

## 3 · Baseline, shipped corpus, 2026-12-14

Budget (from `--terrain-audit`, both systems: 92 bodies in
`res/systems/solar_system.json`, 19 in the default KSP-style one):

| body | r [m] | amp | md | cell at md [m] | amp/cell | fade at md | octaves |
|---|---|---|---|---|---|---|---|
| 2008 WA14 | 38 | 6 | 8 | 0.008 | 749 | 10.3 | 9 |
| Gilly | 13 000 | 400 | 8 | 2.60 | 154 | 10.3 | 9 |
| Mun | 200 000 | 2500 | 12 | 2.50 | 998 | 14.0 | 9 |
| Kerbin | 600 000 | 5000 | 12 | 7.51 | 666 | 14.2 | 9 |
| Eve | 700 000 | 5000 | 12 | 8.77 | 570 | 14.2 | 9 |
| Earth (heightmap) | 6 371 000 | 8000 | 12 | 79.78 | 100 | 14.3 | 9 |

`md = 14 + round(log2(R / 600 km))` clamped to [8,12] (the skirt breaks
numerically at depth ≥13), so leaf depth tracks radius and nothing else. The
fade at leaf depth is 14-16 against 9 authored octaves: **the band-limit law
never engages at the depth the tree actually reaches.** Potential leaves are
2.517e7 at md=12 (6.04e10 vertices) and 9.83e4 at md=8.

What a pilot can see — rms height in the band spanning 1..10 degrees of view,
20 km cuts at fixed sites, `field` vs `what the mesh at that altitude renders`:

| body | relief rms | at 10 m | at 100 m | at 1 km | at 10 km | at 100 km | H (billed) |
|---|---|---|---|---|---|---|---|
| Kerbin | 818 m | 1.37 | 4.91 | 15.3 | 48.0 | 124 | 0.99 (0.74) |
| Mun | 337 m | 0.89 | 3.20 | 9.98 | 32.6 | 123 | 1.01 (0.51) |
| Moho | 120 m | 0.36 | 1.31 | 4.07 | 12.8 | 35.9 | 0.99 (1.00) |
| Duna | 150 m | 0.36 | 1.29 | 4.01 | 12.6 | 33.5 | 0.99 (1.00) |
| Eve | 1118 m | 0.31 | 1.11 | 3.45 | 10.8 | 43.2 | 0.99 (0.74) |
| Pol | 142 m | 0.67 | 2.04 | 6.39 | 20.8 | — | 0.99 (1.00) |
| Bop | 108 m | 0.75 | 2.31 | 7.28 | 23.5 | — | 0.99 (1.00) |
| Gilly | 91 m | 0.17 | 0.62 | 2.01 | 12.9 | 72.7 | 1.13 (1.00) |
| Earth | 123 m | 0.02 | 0.07 | 0.23 | 0.73 | 1.90 | 0.99 (1.00) |

`field` and `mesh renders` agree to within a percent everywhere the camera is
capped (`md`), because the mesh at that depth carries everything the field has
above it; the loss column against full detail is 0.00 m at md, 0.4% at d=6,
2% at d=4.

## 4 · What the measurements say

1. **The LOD is not what makes the ground look the way it does.** Every shipped
   body resolves ~100% of its own variance at every depth a camera picks, and
   the band-limit fade never engages at leaf depth. So `--terrain-px` cannot
   change how terrain looks on these bodies; it only changes cost. Any future
   claim of the form "the mesh is too coarse" has to name the wavelength, and
   check it against the cell table above first.
2. **The spectral slope is the noise basis's, not the authored policy's.** H
   measures 0.99-1.13 on every procedural body, from a 13 km asteroid to a
   6.4e6 m world, and it does not move with the knob the comments attribute it
   to: Mun with persistence 0.25/0.5/0.7/0.9 (billed H 2.00/1.00/0.51/0.15)
   measures 0.99/0.99/1.01/1.05 while its total relief moves 692→267 m. Even
   `oct=1` — one simplex octave, mountains fold off entirely — measures
   H=0.99. So `persistence` scales the macro relief; `octaves` adds macro
   content; neither shapes the spectrum. The fine end is `glm::simplex`'s own
   decay. Wanting a different *feel* means wanting spectral shaping the model
   cannot currently express, not more octaves.
3. **Earth is the flat one, and the reason is arithmetic.** Its heightmap's
   texel pitch is 14 826 m while its leaf cell is 79.78 m: the mesh samples a
   bilinear map 186× finer than the data exists, and the fade never band-limits
   the authored part, so 79 m vertices interpolate a 15 km map. At eye scale a
   pilot gets 0.07 m of bumpiness at 100 m altitude — nothing. This is the
   mechanism behind the old "flat at airfield scale" reports, and it is the
   same number the load-time warning should be quoting.
4. **Small bodies spend budget on nothing.** "2008 WA14" (r=38 m) gets md=8 and
   an 8 mm cell; Gilly gets a 2.6 m cell. Their authored relief is metres to
   hundreds of metres. Cells 100-1000× finer than the signal is what the radius
   law, not the signal, asks for.
5. **Flat-sea worlds have a literally plane sea floor**, which dominates any
   slice statistic: an Earth great-circle cut is 70% exactly-at-datum. Slice
   statistics on those bodies must be land-only (the analyzer does this) or they
   report the shore steps.

## 5 · From symptom to code path

The rubric for a future "the terrain looks wrong" report. Each row names the
measurement that decides it, so the argument stops being about impressions.

| Symptom | Measure | If the number says this | Code path |
|---|---|---|---|
| "too smooth / no texture" | pilot table at the altitude the player is at | `field` is small (≲0.5 m) | generator: the octave amplitudes and the fold in `terrainRelief`, not the mesh |
| "too smooth" but `field` is fine and `mesh renders` is small | same table | the gap is the limiter | leaf depth law `TerrainBody::depthForRadius`, `--terrain-px` |
| "potato / crinkled" | H, and the pilot rows against the relief rms | H far below the relief scale needs | the noise basis: octave count at fixed amplitude, the `(1-m²)` mountain fold |
| "hills in the wrong place / wrong size" | band table share per decade | the meso decade (100 m-10 km) carries ≲2% | generator's octave scale spread: `surface.frequency`, per-scale bands (does not exist yet) |
| "different worlds feel the same" | H plus relief_pct across the corpus | H identical everywhere | it is: see finding 2 |
| "shimmer/fighting at grazing angles" | `--terrain-log`, `--terrain-sync` | skirt/LOD crack | §4 of docs/terrain.md, not this doc |
| "ground flat near a landing site" | audit `hm_oversample` and `cell_m` | oversample ≫1 | heightmap path: `system.cpp` load, `terrainRelief`'s heightmap branch |
| "the sea edge is a cliff" | transect across the shore with sea=1 | step at the datum | the Flat-sea clamp in `terrainHeight` (§6) |

## 6 · What this makes cheap that was expensive

- A generator change is now a `k=v` on the command line, not a JSON edit, and
  two dumps of one body print an A/B table with the pilot columns side by side.
- A perf claim can be argued before touching code: the fade at leaf depth is
  inert, so the depth ceiling is not carrying its budget. But collision lives
  only at leaf depth (docs/terrain.md §5, #1355), so *cutting render depth is
  gated on decoupling collision depth from it* — measure that first.
- The corpus is one `--terrain-audit` run, so a new body type is comparable to
  the rest of it for free.

## 7 · Blind spots of this rig, stated

- 1-D cuts of a 2-D field: a wavelength crosses a cut at an angle, so the
  projected spectrum is a slice, not the radial one. Fine for slopes and band
  shares, wrong for anisotropic features (ridges, craters) — which the model
  does not author anyway.
- Heights come out of `terrainHeight` as float metres and are printed at 3 dp;
  at 6e5 m radius the float quantum is ~0.03 m. Anything claimed below that is
  the print, not the ground.
- The probes read the *analytic* field. They do not walk the built mesh, so
  they cannot see skirt seams, vertex baking error, or what the job system
  actually managed to build (`--terrain-log` does).
- Nothing here measures *appearance*: shading, palette, ambient occlusion, haze.
  A screenshot-diff rig is the missing half and is not built yet.
- `H` needs at least a resolvable decade; a short span on a tiny body will
  report nothing rather than a weak slope. That refusal is deliberate.

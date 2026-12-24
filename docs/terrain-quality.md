# How good is the ground, in numbers

Terrain has been re-done several times and usually dropped, because the only
feedback was a visual description ("too smooth", "potato-ish", "flat at airfield
scale") and the agent had to one-shot a fix for it. This doc is the measurement
layer: two probes in the game that bill facts, an analyzer that does the
arguing, and the corpus baseline as of 2026-12-14. A terrain change now answers
with a table, not a vibe.

Companion: docs/terrain.md owns what the system *is* (patch tree, datums,
collision, sea). This doc owns how to *judge* it. Neither is a spec.

Every number below is re-derivable from the commit it cites. When a number is
retracted, the retraction stays here — a doc that silently rewrites itself is
how the same wrong theory gets re-proposed a month later.

caveat: the Earth heightmap re-baked to native res on 2026-12-19 (`c8d16fac`:
5400x2700, ~7.4 km texels; the full-res default landed in `d423ed6f`). Every
"14.8 km texel" / "2700x1350" figure in the Earth sections is the pre-re-bake
baseline and needs re-derivation before it is quoted; the "re-bake at native
5400x2700 is the cheap next step" proposal (§4) has since landed. docs/survey.md
carries the re-measured ground bill.

## 1 · The instruments

| Instrument | Answers | Never answers |
|---|---|---|
| `./osp --no-paint --terrain-audit` | every body's geometry budget: leaf depth, the cell that depth bakes, authored relief vs that cell, a heightmap's texel pitch vs that cell, the depth-by-depth fade ladder | what a given camera actually builds (`--terrain-log`), whether the async builder keeps up |
| `./osp --no-paint --terrain-transect "NAME[,CIRCLES][,SAMPLES]"` | the height signal along great circles: what a world carries at all | the metre scale on a big body — a 16384-sample circle steps ~230 m on Kerbin, so the sub-460 m bands dash |
| `--terrain-transect "NAME,len=SPAN,step=STEP,sites=N"` | the same field along short fine cuts at fixed sites: what a pilot's eye reads | the whole-body picture (a 20 km cut cannot hold a 100 km wavelength) |
| `--terrain-transect "NAME,…,mesh=D,meshpatch=N"` | the **drawn** surface: N baked patches laid along the cut, read from `buildGridGeom`, so the mesh's spacing, its band-limit and the anchor-relative float it stores are all in it. The reader bills drawn against field over the same ground | anything the tree decides at runtime — it is not a walk of the live quadtree, so it cannot see where the builder stopped (#1568), and one patch (49 samples) leaks so badly a band-limited copy reads 2.9× (#1567) |
| `--terrain-transect "NAME,…,at=SITE;SITE"` | puts a cut through **named** `world_buildings` places rather than only the fixed golden-angle list, which is blind to low coastal land — the land where a near-field band runs into base level. A mapped dump also carries the map's own height per sample, in metres above the datum the header prints as `sea_m=`, so the reader bills land / pinned / sea / domed / at-datum separately (#1566) | the two bills read 0 on the fixed 16 cuts even with the band's base-level cap **removed**; aimed at three airfields the same removal reads 11 of 1280 land samples pinned and the slice's flat-sea share moving 54.5% → 54.9%. An aim is part of the measurement |
| `utils/terrain_audit.py DUMP...` | the reading of a **transect** dump: bands by wavelength (share and rms), 30 dB knee, spectral slope H, what a pilot sees at 1 m..100 km with field vs mesh side by side, the depth the LOD law asks for, land-only spectra for Flat-sea bodies, A/B tables when the same body appears twice | anything about shading, colour, skirts. It does not parse `--terrain-audit` rows — read those with grep/awk |
| `python3 utils/test_terrain_audit.py` | whether the analyzer's own estimators still mean what §2 says: the band-rms convention, cuts not scaling the figure, the slope→H law on synthetic fBm, a partial band dashing | anything about the game — it feeds the estimators signals with known answers |
| `./osp --terrain-mesh --terrain-sync` | the tree a live camera actually left standing: per depth, the patch count and the real min/mean/max patch width against the chord the depth law implies there | which patch a pixel belongs to, seams, frame-rate behaviour of the async builder (`--terrain-log` counts, `--terrain-mesh` geometry) |
| `python3 e2e/run.py 1569-a` (`terrain-mesh-cell-law`) | whether that bracket still holds on the tree the game builds: the root row at 1.0000, every ratio inside 1.0007..1.2810, the pad's md row at 1.278 with <1% spread. Its teeth are proven — a 5% bias on the printed widths turns it red | anything about appearance; a pose away from the pad; any body but Kerbin at its cap |
| `./osp --ground-line "SITE,ALONG,AZ,LEN,STEP"` | the ground a **wheel** answers along a line through an authored site: `ana=` (the scalar `terrainHeight`) and `ray=` (the collision world) side by side, so a generator change can be priced against #1496's deck grading and #1535's higher-of-two law. Sweep `AZ` to find the flattest heading, which is what siting picks | anything off-site; the deck's whole 2 km x 60 m footprint (a line through it is not the footprint); what the mesh draws, which is anchor-relative and can be right while `ana=` is unusable |
| `./osp --terrain-depth N` | pins every body's leaf depth past the radius law's cap, so the ceiling is an A/B instead of an argument: the transect's baked depths, `--terrain-mesh`'s rows and `--terrain-log`'s `deepest`/`collision` all follow it (the law's own cap is [8,14] since #1568) | the cap's own law (0 = leave it alone); nothing stops a deep cap from outrunning the builder, which is the point of measuring (#1568) — and until #1576 it also moved the ground a hull stands on, which `--terrain-collider-depth` now separates |
| `./osp --terrain-collider-depth L` | which patch depth holds the Bullet ground, apart from the visual cap: at `cap 16 + collider 12` Earth draws at 16 and keeps the collider coverage it ships with at 12, for the same wall cost. That is now also the **default** -- unset means the body's law depth clamped to the cap, so a deeper cap needs no second flag (#1576) | a tree that stopped above `L` (a 20 km camera asks only depth 10, so any deeper level logs `collision=0`); and whether the ground level should track the camera at all, which is #1355's question, not the dial's |
| `./osp --sun-place LON LAT` | the star's elevation over one place, and the subsolar meridian beside it: `[sun] ... elev=-40.86 deg subsolar=+15.88,-23.03`. This is what says whether an appearance shot is lit at all — mean luma cannot, because a shadowed foreground measures as dark as a body turned away (a night ocean frame averaged 37.6 luma with a ground of 2.6) | the geometric horizon only: a hill shadows a frame this calls day, and the hull's own shadow test is `--sky-dim-log`'s `lit=`, taken at the ship (#1583) |
| `./osp --terrain-site-floor M` | the metres an authored site's **core** stands above the datum, without re-authoring: `surface.relief_site_floor` holds the ground up under a deck whose map cell reads at or under the waterline — on the re-baked native map changi, wenchang, sriharikota and pameungpeuk do (#1602; the pre-rebake list was heathrow, schiphol, jfk, changi) | a floor is not a coastline: it rides the site's own `terrainSiteMask` core, so it cannot make the land around it dry. An *authored* floor on a body with no sites refuses the boot; the dial on such a body is zeroed out and the load summary says it landed on none (#1602) |
| `./osp --terrain-pal-lat W [ALT] [POLAR_ALT]` | how much of a body's land colour comes from **latitude**: `surface.palette_lat` is a second ramp keyed on \|sin(lat)\|, blended over the height colour and faded out above `ALT` metres (`surface.palette_lat_alt`), that line rising to `POLAR_ALT` at \|lat\| 90 (`surface.palette_lat_alt_polar`, #1633), so rock and snow stay the height ramp's. Earth puts 58% of its land inside one span of its height ramp, so height alone paints every lowland one colour (#1599) | which colour *should* go there — the stops are authored, and a latitude-only key draws belts, not biomes: it cannot tell a west coast from an east coast. `0` removes the ramp and `0.8 1500 0` flattens its line, which is how the look arms below were shot |
| `./osp --ground-colour BODY,LON,LAT[,ASL]` | what the painter puts on one point and **which law put it there**: `painted / height / lat` rgb, `latw` (the latitude ramp's blend weight), `fade` (the metres where `latw` hits zero *at that latitude* — the number #1633 was missing), the ramp line's `cut`/`pin` (the measured p95 under the line and the dial over it, #1634), `tt`, the biome word, and `sea` / `sat` markers. Given ASL the point is painted there rather than read from the ground, so an ice sheet can be asked about without a hill. Repeatable; it exits before the window opens | whether the colour is *right*, and it reads the analytic painter, so no texture, lighting, atmosphere or sea shader is in the frame. A body whose root geometry was never built answers `max_height` 1 and says so: that is what a load-only unit test sees, which is why the colour bill lives in `1633-a` and not in `make test` |
| `./osp --ground-mesh BODY,LON,LAT[,LEVELS]` | **what the mesh under one point carries**, per detail level: each patch's mean baked vertex rgb (`bake`) against that bake re-run from the params the body publishes now (`now`) — `bake_d` is zero only if the bake saw what the analytic probes see — then the colour of the baked vertex nearest the point (`near`, and how far off it is) against what the colour law says at the point (`law`, which is `--ground-colour`'s `painted`), so `law_d` is what the mesh's coarseness costs | the shaded colour *between* vertices — it compares a vertex to the law, not a pixel; and no texture, lighting, atmosphere or sea shader. Deep rows are real bakes drilled with #1570's `seedColumnTo`, so the probe mutates the tree: run it and leave |
| `./osp --terrain-pal-floor M` | what stands **under** that fade line: the law floors it at `biome_high_m`, the p95 cut the biome buckets use to stop naming a climate for this ground, so below it the word under the cursor and the colour under it cannot disagree — Earth held a `desert` at 2 km under a line at 1678 m and called the same ground `mountains` from 2948 m (#1634); where the buckets say `polar` the climate has no ceiling, so the floor there is the top of the terrain. `0` = no floor, the pre-#1634 look; `M` pins one, which is how an arm prices a cut the census puts somewhere odd | how tall the body's land actually is: one number floors the line at every latitude, so a body whose p95 sits above its real uplands colours those uplands by climate too |
| `./osp --terrain-rough REF [FLOOR] [CAP]` | scales a mapped body's near-field band by the **map's own local roughness** rather than one constant: the band is `clamp(rough/REF, FLOOR, CAP)` of its authored metres, `rough` being the heightmap's ±2 texel peak-to-peak, and the loader prints the field's land p50/p90/max so REF is chosen against them | the residual (it scales the band only), and every siting question — a 4 m deck fails under any band, so that is `--terrain-relief-site`'s job (#1580 vs #1579) |
| `python3 utils/terrain_strips.py --variant "..."` | how many authored strips a terrain change puts past the deck-step budget, one boot per arm: every runway of a body walked along four headings, `ana=` spread against the 4.00 m `make test` enforces | the collision world, a strip's real 60 m footprint with its banks, and how the ground reads. Counts are looser than the suite's, so only the comparison between arms means anything |
| `./osp --terrain-relief-site M` | whether a near-field band can be made legal on an *authored* world: each `world_buildings` row keeps its ground flat out to its deck (`kSiteCoreApronM` past the half-length, clamped to `kSiteCoreMarginFrac × M`), ramping to full relief at M. Graded by `make test` — Earth's 20 strips at the **authored** band and margin, not a dialled 45 m — and by `--ground-line` through a site | `--terrain-transect` at all: its `fine=` bench adds its own term instead of calling `terrainRelief`, so it never consults `terrainSiteMask` and reads the dial as dead (#1579). Also nothing off-site, and nothing on a body with no heightmap — the loader says so now rather than silently dropping the ask |
| `python3 utils/terrain_look.py run --poses P.json` | whether a ground change moved the **picture**: for each pose it shoots the frame twice (base + variant) and bills % pixels changed, luma rms, max delta, ground share, horizon row and mean \|grad\| at 1/5/17 px. A pose is a *place* (`--free-cam-llh LON LAT CLEAR` above the analytic ground) steered by compass (`--free-cam-look AZ EL`), and `--terrain-texture 0` takes the ground texture out of the frame, so a pair prices texture vs shape. `split --poses P --base B --vs V` reads sky vs ground luma by **frame row** — plus the ground band's sd and its share above pure black — which is the only reading a dusk frame allows, because the sky COLOUR test files a dusk dome as ground either way: it is not blue-dominant toward the sun, and it is under 90 away from it (#1589) | whether the change is **better** — that verdict is the PNG pair, not the table. Also not: motion (popping, the async builder, a moving sun), and a frame whose tree stalled, which it flags rather than scores |
| `./osp --terrain-micro AMP [NOCT] [PERS]` | what a **mapped** body looks like with the band its heightmap texels cannot carry put back: authors `surface.micro_amplitude` over NOCT octaves above `surface.octaves`, and the loader prints the policy it applied. Pairs with the rig (pixels); the field half is `--terrain-transect` ONLY while no exemption is dialled — see the `--terrain-relief-site` row | anything on a procedural body — the loader refuses `micro_amplitude` with no heightmap, on purpose (#1566 wants its own term, not this one) |
| `python3 utils/terrain_rough.py relief\|probes\|sites\|octaves [--body B]` | the **heightmap's own** content, with no game involved: rms height difference against lag (the world's exponent H), peak-to-peak roughness at named places and at every authored `world_buildings` row, and each FBM octave's ground wavelength against the map's texel and ~2-texel Nyquist, with the share of a band's dial value landing there | the mesh or the camera — it reads the `.i16` and the system JSON, not the tree. And it cannot say whether a band scaled by roughness reads as a place: that is still the PNG pair |
| `python3 utils/terrain_hypsometry.py [HM] [SYSTEM] [BODY] [--check]` | the **palette** against the land it paints: the engine's `max_height` divisor, the share of land inside each stop span, then a colour bill — colours (at 4 bits a channel), the share of the single biggest one, entropy and rms spread, for the height ramp alone and again with the #1599 latitude blend at several weights, all area-weighted by cos lat like the biome census; `--wash F` / `--no-wash` bills the same pipeline with the colour wash set to F (the engine paints 0.5), which is how #1623 was priced; `--shelf D` bills `seaColorAt()`'s depth ramp as if the body authored that shelf, and an authored value is picked up on its own (#1584); it also prints the whole-map colour mean of whatever it is billing, sea included, so the model can be checked against `[surfmap] map=ground albedo=[...]`. `--check` gates the two figures that move monotonically and runs in `make test-py` | the frame. It bills the ramp with no jitter, no residual or near-field band, no texture, no lighting and no camera, so its counts are a FLOOR on what the player sees; a green bill says the palette has room to say something about the low country, not that the place reads right — that pair is still `terrain_look.py`'s |
| `./osp --surfmap-map biome --surfmap-log` | what the **region law** does to the ground, as an area: one flat colour per named region and a census of the share each claims — `[surfmap] ... map=biome ... biome=ocean=71.1,lowlands=16.7,midlands=3.8,mountains=0.8,desert=4.1,polar=3.6` (#1571, and #1607 put the last two words on the latitude ramp). The cursor beside it says the word for its own pixel, from the same law that painted it | whether the regions are the right ones, or where they are: a still picture has no face for which pixels moved, and the census rounds to 0.1 of area. A law picture carries no albedo — averaging category colours gives a number nobody can check (#727), a banded world refuses the whole bake with a sentence naming which absence, and the climate words appear only on a body that authors a latitude colour ramp, which under e2e means a fixture (#1607) |
| `./osp --terrain-hold-body NAME,AFTER_S` | a **lever on load order**, not a measurement: that body's root terrain build is not posted at load but when the SIM clock reaches `AFTER_S`, so "a consumer looked first, the terrain landed later" happens the same way however wide the job runner is (#1642) | whether the consumer was right to look first; and in a worker run it scripts the *posting*, not the *landing* -- that needs the harness's `--jobs-sync`, which `--pin-steps` appends |
| `./osp --look-hist 120[,240]` | the **painted frame as one log row**, so a lighting law can be gated without an eye on it: mean luma of the top and bottom quarter of the frame's ROWS, the lower band's sd, and its share of pixels off `#000000`, printed at each loop frame named (#1506). Bands are rows and never colour, because a dusk dome is red-dominant toward the star and under 90 luma away from it, so every colour split files it as ground and a black plane hides inside a single mean. Read before imgui draws, so the windows cannot pollute it; `--no-paint` still paints a sampled frame. A frame the run never reached is named at exit (`NOTE --look-hist never reached 999: the run stopped at frame 8`), because a missing row otherwise reads as a law that passed. This is what `render/1506-a`/`1506-b` are built on | how much light there *should* be, which is why the row is paired with `[sun]` from `--sun-place` (its own law, not re-derived here) and graded in ranges. One mean per band sees no structure above the horizon, nothing at sea, in cloud, or on a hull. And **sd is not structure at a dusk band** -- measured there it is quantization, and the pre-#1589 law scores *higher* (0.32 vs 0.16), which is why 1506-a has no sd floor. Under e2e it weighs the **fixture** Earth, not `res/systems` (#1625): the same dusk pose reads ground 3.00 there against 2.57 on the tree, so every number has to say which world it came from. Every e2e run prints how far apart those worlds are (`world fixture: N disagreeing path(s) behind res/systems`, from `utils/fixture_drift.py`) |

The rig's determinism recipe, because a rig that cannot repeat a frame cannot
attribute a change to the mesh: `--time-accel 0` (clock and sun pinned) +
`--sim-steps N` (the shot is frame-clocked, so budget F12 from `N/60` ms) +
`--terrain-sync` (the tree is a function of camera history, not of worker
timing). Those three gave byte-identical PNGs across runs. Any window works:
until #1573 was fixed the LOD measured a patch's centroid, so a pose below
~432 px of viewport height never subdivided the face under the camera and every
short-window pose was the same 6-patch planet.

`leaves=` and `verts_md=` in an audit row are closed forms (`6·4^(md-1)` and
that times 49²), not a count the quadtree kept — they ignore skirts, which make
a real patch 51², and they bill *potential* leaves, not the handful a camera
builds. `--terrain-log` bills what actually exists.

The transect takes policy overrides for one dump only —
`,oct=N|amp=m|freq=f|pers=p|det=m|fine=m|fineoct=N|finep=f` — so a generator
A/B costs one run instead of a JSON edit, and the header prints what it applied.
A dump that hides its own policy is worse than no dump. Junk in a count or an
override is refused, not `atoi`'d: `oct=12abc` used to apply 12 while the header
claimed otherwise. Note `det=` (detail_amplitude) is read only in the heightmap
branch — on a procedural body it is a no-op, and a dump proves it (byte-identical
rows with `det=800` on Mun). `fine=` is bench-only: it prices a fine octave
range the generator does not have yet (#1566). It adds its own term OUTSIDE
`terrainRelief()`, so it carries neither the site exemption nor the base-level cap:
the same cuts that read clean for what ships bill `fine=400` at 57 of 871 land samples
pinned at the datum and 812 of 1689 sea-floor samples domed up through the water. Any
`fine=` sweep in this file priced a field the generator cannot currently produce, and
its numbers should be read as a question, not a cost.

```
SDL_VIDEODRIVER=offscreen ./osp --no-paint --terrain-transect "Kerbin,len=20000,step=0.5,sites=6" > tmp/taudit/span_Kerbin.txt
SDL_VIDEODRIVER=offscreen ./osp --no-paint --terrain-transect "Kerbin,len=2000,step=0.2,sites=6,pers=0.9" > tmp/taudit/pers_Kerbin.txt
python3 utils/terrain_audit.py tmp/taudit/span_Kerbin.txt tmp/taudit/pers_Kerbin.txt
```

## 2 · What the numbers mean, and how they were pinned

Four of these were wrong in the first version of this doc. Each entry says what
the wrong version claimed, because that is the part that is easy to re-introduce.

**band rms** = `sqrt(2 · band energy / samples)`, and it is **variance-additive**:
the squares of the band rms values sum to the total variance, so a pure tone of
amplitude A reads `A/√2`, not A. Pinned by test — `python3
utils/test_terrain_audit.py` — not by algebra: white noise of std 3.0 answers its
own σ, a bin-centred 16 m tone of A=4 answers 2.83, and duplicating the cuts
leaves the figure unchanged (the factor 2 is the one-sided rfft; `samples` is
cuts × samples-per-cut because the analyzer SUMS periodograms across cuts). A
real Kerbin span agrees with an FFT band-pass filter to the last digit — 2.156 /
6.717 / 21.339 / 68.374 m for the 1.7-17.6 / 17.5-176 / 175-1763 / 1763-17633 m
bands.

**A partly-covered band dashes; it never prints a small number.** Both ends:
below the dump's Nyquist, and longer than the dump's own cut. The first version
summed the partial bands and printed `0.00%`, which read as "the generator puts
nothing at 100 m-1 km" when the truth was "we did not look there".

**H, the spectral slope**, is `rms(λ) ∝ λ^H`, log-binned so one dense decade
cannot outvote another. *For a 1-D profile of a self-affine surface the PSD per
linear bin goes as f^-(2H+1), so `H = (slope - 1) / 2`.* The first version
divided the slope by 2, which put **+0.5 on every H ever quoted from it** —
including the corpus table below as it stood in `4fb05279`. Recovered exactly on
synthetic fBm: true 0.2 / 0.5 / 0.8 answer 0.20 / 0.50 / 0.78, and an exact
power-law spectrum answers 0.201 / 0.501 / 0.802 (same test file). Read H as
**±0.02**: one realization of a 4-decade fit scatters by that much, so the
corpus's 0.49-vs-0.50 differences are not signal, and the 0.78 above is inside
noise of 0.8.

H **is only defined for the window it was fitted over**, and the window is
printed with it. Same body, same step, wider cut (Mun, 0.5 m steps):

| cut length | decades | H |
|---|---|---|
| 500 m | 2.4 | 0.45 |
| 2 km | 3.0 | 0.48 |
| 20 km | 4.0 | 0.50 |
| 200 km | 5.0 | 0.75 |

0.45-0.50 is the stable reading; 0.75 is the fit reaching the spectrum's own
turnover. A great-circle dump is worse still: its step is hundreds of metres, so
it spans 153 m..1257 km on Mun and straddles the 3.9 km knee, answering
**H = 0.92** where the fine span says 0.50 (Kerbin: 1.06 vs 0.49). Those two
numbers are not comparable, and the wide one is not the body's slope. **In an
A/B, hold `len=`, `step=` and `sites=` identical or the table is measuring the
window.**

The `step=` end of the window bites hardest on a mapped body. Earth at
`len=2000` answers **H 0.41 → 0.77** when the micro band is added at
`step=0.5` (it resolves 10..2000 m), but **0.48 with or without it at
`step=0.05`** (0.1..2000 m): the two extra decades are #1567's 0.5 m ladder —
this dump holds 5 distinct heights — and a ladder is flat, so it drags the fit
down. Quote `step=` beside H. On a body whose fine end is the quantum, the knee
and the pilot column carry the argument, not H.

**q, the height quantum.** Until #1567 `terrainHeight()` returned `radius +
relief` as a float, so a body's ground could only sit on ULP(radius) steps —
0.0625 m on Kerbin, **0.5 m on Earth**: Earth's whole 240 000-sample corpus was
**67 distinct heights**, every one a multiple of 0.5 m. The dump header still
prints that radius figure, now labelled a PREDICTION, and the analyzer answers
with the gap the dump's own distinct heights actually take, because the two
disagreeing is the signal: the same corpus at 6 sites x 1000 @ 5 m read 8
distinct at 0.5 m before #1567 and 924 distinct at 0.002 m after it, and 0.002
m is that dump's `%.6g` print floor, not a ladder. A band rms under the
measured quantum is a ladder, not ground, and the pilot table tags it
`[under the dump's quantum: no signal]`. The modal gap only sees a COMMON
lattice — #1567's mesh error was per-vertex scatter, invisible to it — so the
drawn side is billed by `iid_noise` instead, in the `[drawn]` block.

**per-cut rms.** Cuts land where `siteDirs` puts them, so one body does not have
one relief: Kerbin reads 310 / 353 / 737 / 568 m across 4 / 6 / 8 / 16 site
counts, and its "bumps at 100 m" swings 1.35..2.97 m, while **H stays 0.49 in
every one**. Trust H, the band *shares*, and the field-vs-mesh agreement between
runs. Read relief and the pilot columns as sample-local, and quote the site
count next to them.

**a mesh number is only as hard as the cell it came from.** The `mesh` column
credits the depth the LOD law reaches with the band that depth can carry. The
cell that depth really has runs from the law's own value up to **1.281x** it,
depending on where on the body the patch sits: the tree roots in 6 cube faces
and midpoint subdivision over a face leaves corner patches at the law's size and
face-centre patches 28% wider. Enumerated over every patch of one face (the
`cell law` case in `tests/test_terrain.cpp`, exhaustive, not sampled):

| depth | min | mean | max | below 1.13 |
|---|---|---|---|---|
| 4 | 1.048 | 1.178 | 1.274 | 19% |
| 6 | 1.012 | 1.180 | 1.280 | 24% |
| 8 | 1.003 | 1.181 | 1.281 | 24% |
| 10 | 1.0007 | 1.1806 | 1.2810 | 24% |

so at leaf depth the mean cell is **1.18x** the billed one and a quarter of the
face sits below 1.13x. `--terrain-mesh` bills the same ratio for a live pose and
names the lat/lon of its finest and coarsest patch — Kerbin's pad reads 1.278,
lat 45 / lon 270 reads 1.138, a cube corner (lat 35.26, lon 315) reads 1.001 —
which is exactly why the range is pinned by enumeration: one pose samples a
neighbourhood, and its patches agree to well under 1%. The unequal-siblings
effect `GeoPatch`'s ctor warns about is real but does not survive that far down:
13-19% spread at d=3-4, 0.3% by d=6.

Kerbin's leaf grid therefore pitches **7.5-9.6 m** (mean 8.9) and its md grid
carries lambda >= **15.0-19.2 m**, not the single 15.0 m that
`--terrain-audit`'s 7.51 m cell implies.

The analyzer credits the **fine** end — the most the mesh could render anywhere
on the body — so a field/mesh gap that survives it is not a pose accident; when
the coarse end answers more than 30% less, the row prints verdict `soft` with
the bracket. A `soft` row cannot tell "nothing renders there" from "some of it
does"; a hard row can. What the whole spread *cannot* do is soften the ceiling:
the law's cell is the best case, so every field/mesh gap here is a floor.

The same factor sizes the **asked** depth, not just the credited band:
`GeoPatch::Update` tests a patch's real `width_m`, so the ask is a range by pose
(10..11 at 1 km on Mun) and the analyzer credits the deepest end. That moved the
far rows of the pilot table by 1-2% — the small mesh shortfall above 1 km was
this nominal-cell artifact, not a rendering loss. The pin for it is
`test_lod_ask_uses_real_width` in `utils/test_terrain_audit.py`, since the ask
mirrors a game law rather than a statistic.

The ladder is a **steady state**, and the live tree lags it: Kerbin at 5 km asks
depth 10 (1443-1847 m real) and a `--sim-steps 600` run builds exactly that —
1643 m patches at 1.138x, `deep_off` 5.5 km. A wall-clock run that loses frames
to the catch-up cap reports a shallower tree because streaming has not caught up,
which is what an earlier reading mistook for the ladder disagreeing with the game.
When a live depth reading and the ladder disagree, pin the frames before
believing either.

Three retractions sit in this paragraph on purpose. The rig's first pass
credited the nominal cell as if it were exact. Its second said patch widths
"average 1.08-1.22x the nominal cell and span a 238% spread by depth 10", read
off a one-off replica of `subdivideCorners` — the replica was wrong. Its third
claimed a 1.13 lower bound off four sampled poses, which all happened to sit far
from a cube corner. Only the enumeration is trustworthy, and it is a unit test
now, so a subdivision change reddens something. The live tree is held to the same
bracket by `e2e/cases/render/1569-a-...`: at the pad the root row reads exactly
1.0000 — that is the `root_angle = acos(1/3)` pin — and the md row reads 1.278.

## 3 · Baseline, shipped corpus, 2026-12-14

Budget (from `--terrain-audit`; 19 bodies in the default KSP-style system, 92 in
`res/systems/solar_system.json`):

<!-- The md / "cell at md" columns below predate #1568: the clamp was [8,12]. Since 2026-12-17
Moho and Duna read 13 and Kerbin/Eve/Earth sit on 14 (Earth's formula value is 17), so Kerbin's
leaf cell is 1.88 m and Earth's 19.9 m; `--terrain-audit` prints the live numbers. -->
| body | r [m] | amp | md | cell at md [m] | amp/cell | fade at md | octaves |
|---|---|---|---|---|---|---|---|
| 2008 WA14 | 38 | 6 | 8 | 0.008 | 749 | 10.29 | 9 |
| Gilly | 13 000 | 400 | 8 | 2.60 | 154 | 10.29 | 9 |
| Pol | 44 000 | 600 | 10 | 2.20 | 272 | 12.29 | 9 |
| Bop | 65 000 | 800 | 11 | 1.63 | 491 | 13.29 | 9 |
| Mun | 200 000 | 2500 | 12 | 2.50 | 998 | 14.02 | 9 |
| Moho | 250 000 | 800 | 12 | 3.13 | 256 | 14.29 | 9 |
| Duna | 320 000 | 2500 | 12 | 4.01 | 624 | 14.29 | 9 |
| Kerbin | 600 000 | 5000 | 12 | 7.51 | 666 | 14.15 | 9 |
| Eve | 700 000 | 5000 | 12 | 8.77 | 570 | 14.15 | 9 |
| Earth (heightmap) | 6 371 000 | 8000 | 12 | 79.78 | 100 | 14.29 | 9 |

`md = 14 + round(log2(R / 600 km))` clamped to [8,12] — a cost cap, [8,14] since 2026-12-17
(#1568, below); the cap used to
be the skirt's float32 wall, which measured nothing from depth 14 on (fixed, and the
ladder is pinned: docs/terrain.md §4), so leaf depth tracks radius and nothing else. **The
fade at leaf depth reads 10.3-14.3 octaves against 9 authored: the band-limit
law never engages at the depth the tree actually reaches.** (An earlier draft of
this table said "14-16", which was true of nothing measured.)

`cell at md` and `amp/cell` are the **law's** cell — which is the *finest* cell
the tree ever builds. Real patches run 1.0007-1.281x that with position, mean
1.18x, so Kerbin's leaf grid pitches 7.5-9.6 m and its true `amp/cell` is
520-666 (§2).

Measured signal — 6 cuts × 20 km at 0.5 m steps (`len=20000,step=0.5,sites=6`)
at fixed sites, so one window and one step for every row:

| body | relief rms [m] | per-cut range [m] | knee [m] | H (billed) | q [m] | distinct heights |
|---|---|---|---|---|---|---|
| Kerbin | 353 | 17..165 | 1053 | **0.49** (0.74) | 0.063 | 18 176 |
| Mun | 447 | 51..384 | 1053 | **0.50** (0.51) | 0.016 | 78 174 |
| Moho | 88 | 3.2..74 | 952 | **0.49** (1.00) | 0.016 | 19 547 |
| Duna | 345 | 15..302 | 833 | **0.49** (1.00) | 0.031 | 42 058 |
| Eve | 1473 | 31..252 | 1176 | **0.49** (0.74) | 0.063 | 26 082 |
| Gilly | 84 | 42..125 | 952 | **0.74** (1.00) | 0.001 | 132 492 |
| Pol | 142 | 17..179 | 1250 | **0.50** (1.00) | 0.004 | 78 373 |
| Bop | 195 | 24..252 | 1333 | **0.49** (1.00) | 0.004 | 93 991 |
| Earth | 107 | 0..9.5 | 645 | **0.48** (1.00) | **0.5** | **67** |
| 2008 WA14 | 1.1 | 1.0..1.3 | 2 | 0.75 (1.00) | 4e-6 | 5 692 |

The (H) pair is measured then policy-billed. Note the columns that *do* separate
the bodies: relief, knee, and the small-body rows (Gilly 0.74, WA14's 2 m knee
against a 200 m cut).

What a pilot can see — rms height in the band spanning 1..10 degrees of view at
that altitude. `field / mesh` = what the generator puts there / what the patch
depth that altitude actually reaches can carry. The mesh figure is the **best
case** anywhere on the body (the finest real cell, §2); a `†` row also gives the
bracket down to the coarse end, which is where most of the body actually sits.
Same dumps as above; `—` = the dump cannot resolve that band, not "nothing
there".

| body | at 100 m | at 1 km | at 10 km | at 100 km |
|---|---|---|---|---|
| Mun | 3.62 / 3.20 | 11.29 / 11.29 | 37.00 / 37.00 | 129.14 / 129.14 |
| Duna | 3.27 / 2.51 | 10.19 / 10.19 | 31.98 / 31.98 | 96.79 / 96.79 |
| Bop | 1.50 / 1.42 | 4.70 / 4.70 | 15.45 / 15.45 | 50.43 / 50.43 |
| Eve | 1.62 / **0 .. 0.11** † | 5.04 / 5.04 | 16.15 / 16.15 | 53.53 / 53.53 |
| Kerbin | 1.35 / **0 .. 0.54** † | 4.20 / 4.20 | 13.26 / 13.26 | 49.13 / 49.13 |
| Pol | 1.35 / 1.22 | 4.20 / 4.19 | 13.85 / 13.85 | 51.38 / 51.38 |
| Moho | 0.61 / 0.51 | 1.90 / 1.90 | 5.98 / 5.98 | 17.36 / 17.36 |
| Gilly | 0.27 / 0.23 | 1.02 / 1.02 | 10.63 / 10.63 | 65.09 / 65.09 |
| Earth | 0.09 * / 0.00 | 0.27 * / **0 .. 0.09** † | 0.83 / 0.83 | 2.16 / 2.16 |
| 2008 WA14 | 0.53 / 0.53 | 0.93 / 0.93 | — | — |

\* under that body's float quantum (0.5 m), so it is the ladder, not ground.
† verdict `soft`: the credited band is a sliver at the edge of the real cell, so
the answer is a bracket — at the coarse end *none* of it renders, and that coarse
end describes most of the body (the mean cell is 1.18x). Every `soft` row still
says the field exceeds what the mesh can carry.

So read Kerbin at 100 m as "the mesh renders between nothing and 0.54 of 1.35 m":
**60-100% of the eye band is lost**, and Eve's is 93-100%. That is the range the
measurements support. This column has been wrong three times, each error in the
direction that flattered the mesh: a single 0.54 (one cell for the whole body),
then 0.00..0.79 (a ±1.25 spread guessed from a replica of the subdivision rules),
then a fine end of 1.13x sampled from four poses that all sat away from a cube
corner, which made Eve's row read as a hard `nothing`. The pinned enumeration in
`tests/test_terrain.cpp` is what the numbers now come from.

There is no "at 10 m" column: at a 0.5 m dump step that band is partly below
Nyquist and dashes. The draft table here claimed Kerbin 1.37 m at 10 m; that
reading was the partial band and is retracted.

**Above ~1 km the two columns agree to a percent; at 100 m they do not**, and
that gap is the leaf-cell ceiling, not the band-limit (§4 finding 1, #1568). On
a fine dump (`len=2000,step=0.02,sites=4`) Kerbin at 10 m altitude reads field
0.91 m / **mesh 0.00 m**, and that row is hard, not soft even across the cell
spread: the tree stops at md=12, whose 7.5-9.6 m cells carry lambda >= 15-19 m,
so the whole 0.2-1.8 m eye band renders as nothing. An earlier version of this
table printed
`field` in the mesh column at those altitudes, because it used the depth the LOD
*asks* for instead of the one that exists. That is how "the mesh carries
everything" got published here and on #1488.

The at-100 m figures also sit ~3.6x below the first draft's (Kerbin 4.91 ->
1.35): the old dump used the pre-fix site set, which happened to be mountainous.
Same body, different luck — see per-cut rms in §2.

## 4 · What the measurements say

1. **Two LOD questions, and only one of them is innocent.** The band-limit
   *fade* is inert: it reads 10.3-14.3 octaves at leaf depth against 9 authored,
   so it throws away 0.00 m at md, ~0.4% at d=6, ~2% at d=4 — which means
   `--terrain-px` changes cost, not looks. (The depth ladder's `loss vs full`
   column dashes above 100% now, because `terrainFbmOctaves` normalizes by the
   octaves that SURVIVE the fade: a band-limited column is re-loudened, not
   attenuated. It printed 135.60% on a synthetic case; nothing in the shipped
   corpus reaches that, since the fade is inert at md. Anyone shaping the
   spectrum needs to know the weights are renormalized.)
   The leaf-*cell ceiling* is not inert:
   the tree stops at `md`, and below roughly 100-150 m the eye band is finer
   than `2 x cell` — 15-19 m on Kerbin across the real cell spread — so the mesh
   renders a fraction of what the field has (Kerbin at 100 m: **0 .. 0.54 of
   1.35 m**, i.e. 60-100% lost; at 10 m: **0.00 of
   0.91 m** — hard at both ends of the cell spread; Eve at
   100 m: **0 .. 0.11 of 1.62 m**, 93-100% lost). That is
   #1568. An earlier version of this doc collapsed the two and
   claimed "the LOD is not what makes the ground look the way it does" — true of
   the fade, false of the ceiling, and the difference decides whether a
   generator fix is even visible.
2. **The noise basis sets the slope; no authored knob touches it.** Measured H
   over a 4-decade window is 0.49-0.50 on every big procedural body, while the
   policy bills 0.51-1.00 — the model is *flatter* than its own octave policy
   claims, and the gap is `persistence`'s arithmetic, not the noise. Holding the
   window fixed (2 km cuts, 0.5 m steps, 6 sites on Mun): persistence
   0.25 / 0.5 / 0.7 / 0.9 measures H = 0.47 / 0.47 / 0.48 / 0.48 while relief
   moves 493 → 363 m and the bumps at 100 m move 0.69 → 2.17 m. `oct=1` — one
   simplex octave, mountain fold off entirely — also measures 0.47. So
   `persistence` rescales the whole spectrum and `octaves` adds macro content;
   neither sets the split between scales. Wanting a different *feel* means
   wanting spectral shaping the model cannot currently express (#1566).
3. **Earth is the flat one, and the reason is arithmetic.** Its heightmap's
   texel pitch is 14 826 m while its leaf cell is 79.78 m: the mesh samples a
   bilinear map 186× finer than the data exists, the fade never band-limits the
   authored part, and the residual FBM's finest octave is a ~78 km wavelength.
   Everything the probe could measure on Earth below ~1 km then sat at or under its
   0.5 m float quantum, so the honest statement at the time was: *Earth has no authored
   relief at eye scale* (#1567 was blocking the measurement, not causing the flatness).
   With the quantum gone the same probe reads a 0.001 m floor, so the claim now rests on
   the band numbers alone — and they say the band is empty until someone authors it.
   That is the mechanism behind the old "flat at airfield scale" reports, and
   the load-time warning should quote `hm_oversample`.
4. **Small bodies spend budget on nothing.** "2008 WA14" (r=38 m) gets md=8 and
   an 8 mm cell; Gilly a 2.6 m cell. Their authored relief is metres to hundreds
   of metres, and WA14's spectrum knees at 2 m. Cells 100-1000× finer than the
   signal is what the radius law asks for, not the signal (#1565).
5. **Flat-sea worlds have a literally plane sea floor**: 83% of an Earth span
   and 70% of a great circle sit exactly at the datum. Slice statistics on those
   bodies must be land-only (the analyzer does this) or they report the shore
   steps.

6. **Lifting the leaf ceiling is cheap; the collider gate is what stops it.**
   `--terrain-depth` pins the cap and every probe follows it, so finding 1's
   ceiling is an A/B instead of a model. Measured on four fixed sites, 2 km cuts
   at 0.05 m steps — the mesh renders X of what the field has, in the 1..10 deg
   band:

   | md | Kerbin at 10 m | Kerbin at 100 m | Eve at 100 m |
   |----|----------------|-----------------|--------------|
   | 12 (shipped) | 0.00 / 0.27 | 0.35 / 0.85 | 0.08 / 0.79 |
   | 13 | 0.00 / 0.27 | 0.68 / 0.85 | 0.59 / 0.79 |
   | 14 | 0.00 / 0.27 | 0.79 / 0.85 | 0.72 / 0.79 |
   | 16 | 0.19 / 0.27 | 0.85 / 0.85 | — |

   One level buys most of the 100 m band; the 10 m band wants ~md 16. Nothing
   moves above 1 km, and the camera's ask (a 1.1 m cell at 100 m) caps the
   payoff, so the ladder saturates around md 16 instead of paying forever.

   Cost at one camera — pad, 1920×1080, 512 px budget, `--terrain-sync`:

   | md | patches | draw calls | render ms/frame | first-frame drill (`--terrain-sync`) |
   |----|---------|------------|-----------------|--------------------------------------|
   | 12 | 454 | 418 | 2.03 | 2.10 s |
   | 13 | 502 | 450 | 2.32 | 2.31 s |
   | 14 | 550 | 482 | 2.56 | 2.42 s |
   | 16 | 646 | 546 | 2.80 | 2.96 s |

   +48 patches and +32 draw calls per level, and ~0.2 ms/frame (0.29 for the first
   level, 0.12 for the last two) — not 4x, because the px budget bounds how many
   patches want to be deep, so a fixed camera pays linearly.

   Ground *arrival* depends on which clock the run gives the builder, so the probe
   has to name it. Sampled at `--orbit-interval 0.05`, the first `[terrain]` row with
   `collision > 0` at a pad spawn sits at sim t = **0.9 s** in a real-time run, at md
   12 and md 16 alike. Under `--sim-steps`, which spends the sim in a fraction of the
   wall time, the same row moves to t = 6.0 s (md 12), 6.9 (14), 7.1 (16): the single
   worker is starved of wall instants — #1559's mechanism, not a property of the cap.
   An earlier draft of this table quoted only the starved numbers as if they were the
   player's.

   And the blocker, measured rather than asserted: `has_collision = depth >=
   body->max_depth` (terrain.cpp:329 before `902a0edf`; the line now holds the
   fixed gate). With md pinned at 14 at a pose whose ask
   stops at 13, Kerbin logged `collision=0` — no collider anywhere in the tree. A
   deeper cap raises the depth a column must reach before the ground exists, so
   #1568 could not ship while the collider rode the leaf cap (#1355). The hole
   predates the cap question: at md 12, with the camera 20 km above a parked
   ship, the tree already reads `deepest=8 collision=0`. *(Settled as filed:
   76f93937 pinned the level to the body's law depth, so a raised cap leaves the
   ground at 12 and the Kerbin rows above read 84 instead of 0/64. The far-camera
   half — `deepest=8 collision=0` at 20 km — is still the game today, and it is
   #1576-b's dial or #1355's hull-keyed floor, not the cap.)*

### What carries the near-field ground read: texture, not shape (#1572, 2026-12-15)

The appearance rig shoots one pose corpus twice and diffs the PNGs. Over Kerbin
at 15-6000 m AGL (`tmp/appear/poses.json`: skim, cliff, coast, peak, far),
800x450, bands per #1577 — energy after 0 / 2 / 8 px blur, differenced, so fine
is detail sharper than ~4 screen px and coarse is shape and the horizon:

| variant | px changed | luma rms | fine | mid | coarse |
|---|---|---|---|---|---|
| `--terrain-texture 0` — ground texture out of frame | 45-62% | 4.1-18.5 | **0.04-0.36x** | 0.04-0.79x | 0.84-1.05x |
| `--terrain-px 128` — 4x finer LOD ask | 0.9-38.5% | 0.13-1.54 | 1.01-1.08x | 1.00-1.27x | 1.00-1.02x |
| `--terrain-px 128 --terrain-depth 16` — leaf triangles | 18-36% at the three near poses | 0.5-1.1 | **1.45-2.08x** | **1.16-1.73x** | 1.00-1.03x |

Take the texture out and the fine band falls to 4-36% of shipped: on the near
poses the paint is 3-23x the crispness of the same ground without it, and the
coarse band barely moves because coarse was never the paint. A 4x finer LOD ask
alone buys almost nothing once #1573 let the tree drill anyway (it used to be
byte-identical at md 12; now it moves 0.9-38.5% of pixels and takes `peak` from
deepest 10 to 12). Fine triangles plus a deeper leaf cap are where geometry
shows up — and at `peak`/`far` that pair changes nothing, because the px law
never asks past depth 12 out there.

`res/textures/terrain_detail.png` is 2048² at mean 181 ± 23 (of 255),
triplanar at 0.25 m texel pitch landed and 32 m flying, mixed as
`mix(1.0, detail, 0.4)` on albedo, and at the landed scale it also perturbs the
shading normal by `0.15 * grad`. Its own spectrum is blue: ~14.7% of variance in
the finest band (~0.55 m wavelength), ~35% across 0.5-2 m, <0.2% above 100 m. So
"the polys are big" is not by itself an appearance claim — the lo-fi read is
mostly this texture, and any geometry change at eye scale has to beat it, not
just move pixels.

The same corpus bills the other dial: at shipped `--terrain-px 512` the LOD never
asks past depth 12 (`--terrain-log` reads `max_depth=14 deepest=12`), so raising
the leaf cap alone changed 3 of 5 frames by exactly nothing. The px budget, not
the cap, is what binds at shipped settings — and the md raise is the one that
also drops the collider (`collision=0`, above).

### Earth's empty band, and what fills it (#1574, 2026-12-15)

Earth's map is 2700x1350 = **14.8 km texels**, bilinear between them, and its
residual (`detail_amplitude 250`) walks octaves 2..8 = wavelengths ~1600 km down
to ~25 km. So between ~25 km and the quantum the field then had (0.5 m, #1567) the
field is flat by construction. Measured, 6 land sites, 2 km cuts at 5 m step — bumps a
pilot sees, field / what the md-12 mesh renders:

| policy | knee | at 1 km | at 10 km | H |
|---|---|---|---|---|
| shipped | 33 m | 0.05 / 0.01 m | 0.12 / 0.12 m | 0.41 |
| `--terrain-micro 120 8 0.6` | 105 m | 0.32 / 0.05 m | 1.58 / 1.58 m | **0.77** |

The shipped 0.05 m was under that dump's quantum, so the analyzer tagged it
`[under float quantum: no signal]`: that reading was the ladder, not the ground. The tag
is now `[under the dump's quantum: no signal]`, measured off the dump's own distinct
heights, and after #1567 it no longer fires on Earth — the flatness survives on the band
numbers, which is where it should have rested anyway.
H landing at 0.77 against the analyzer's "Earth-like ~0.8" says the octave
amplitude law was never the problem — the band's existence was.

Through the rig (Earth poses live in `solar_system.json`, so pass
`--system`; a `day` field on a pose sets the night-retry step, since 5400 s is a
quarter of *Kerbin's* day): 4 poses at 25-300 m AGL, `micro 120 8 0.6` moves
41-58% of pixels at luma rms 3.3-10.1 (max 192, biggest at the 25 m skim) while
its **bands** barely move — fine 1.02-1.20x, mid 0.96-1.37x, coarse 1.01-1.07x.
That is the honest version of "it changes the look": the silhouette and the
shading shift, the frame does not get any shape in it. The same policy at
md 16 reads fine 1.34-2.24x, mid **1.77-5.30x**, coarse 1.12-1.46x. Those figures
predate #1567, so every denominator there already carried 0.25 m of mesh shimmer; the
re-run below is the one to quote.

Two ceilings sit in front of any Earth fix, and neither is the generator: the
mesh's md-12 cell is **79.8 m** while the px law asks depth **22 at 10 m AGL**
(19 at 100 m, 13 at 5 km) — #1568 bites an order of magnitude harder on a big
body than on Kerbin — and #1573 decided whether the column drilled at all. The
term is implemented and dialable but **unauthored** (default 0, and 10 Earth
beds quote ground numbers that would have to be re-pinned in the same commit).

**The same A/B, re-read after #1567 (2026-12-15, later).** With the mesh's 0.25 m
shimmer gone, the three policies separate cleanly on 6 lit Earth poses at 120-250 m AGL
(`tmp/appear/poses_earth_lit.json`, ground gradient energy, best/worst over the 6):

| change | grad fine | grad mid | grad coarse |
|---|---|---|---|
| cap 12 → cap 16, field as shipped | −1.3% .. +7.1% | −1.3% .. +15.5% | +0.1% .. +2.4% |
| cap 12, add `micro 120 8 0.6` | +8.2% .. +82% | +3.9% .. +166% | +0.4% .. +14% |
| micro at cap 12 → micro at cap 16 | +12.6% .. +70% | +52% .. +270% | +16% .. +53% |

So the two are multiplicative, and neither alone is the lever:

- Raising the leaf cap on the shipped field buys nothing, because the shipped field has
  nothing in the band to draw. This is the number that makes #1568 a follower ticket.
- The micro term at the shipped cap 12 does land (+8-82% fine) but the 79.8 m cell caps
  how much of it reaches a screen pixel.
- Together the mid band goes up 1.5-3.7×. That is the first combination in this project
  that puts *shape*, not just luma movement, into Earth's near field.

Cost: `--terrain-depth 16` adds four subdivision levels, ~72-80 patches per level at the
pad pose against the ~300 the shipped cap reaches, so about 2× the alive patches. The micro
term is a per-vertex noise evaluation, the same count as the existing octaves.

Whether it looks *better* is still an eye call — `micro` is unauthored (default 0) and
authoring it re-pins 10 Earth beds. Shots: `tmp/appear/Earth_*_q12b/_q12m/_q16b/_q16m.png`.

**What each amplitude buys, per cap** (`micro AMP 8 0.6` swept, band rms [m] field→drawn,
`tmp/quantum/sweep.py`):

| cap | amp | cell | 100 m..1 km field→drawn | 1..10 km field→drawn | iid floor drawn / field |
|---|---|---|---|---|---|
| 12 | 0 | 79.8 m | 0.12 → 0.10 (0.83) | 0.18 → 0.18 (1.04) | 0.001 / 0.001 |
| 12 | 40 | 79.8 m | 0.60 → 0.57 (0.94) | 1.41 → 1.42 (1.01) | 0.152 / 0.227 |
| 12 | 120 | 79.8 m | 1.92 → 1.82 (0.95) | 4.46 → 4.49 (1.01) | 0.458 / 0.682 |
| 12 | 200 | 79.8 m | 3.25 → 3.08 (0.95) | 7.52 → 7.57 (1.01) | 0.767 / 1.139 |
| 16 | 0 | 5.0 m | 0.10 → 0.10 (1.00) | 0.09 → 0.09 (1.00) | 0.001 / 0.001 |
| 16 | 120 | 5.0 m | 1.96 → 1.96 (1.00) | 1.97 → 1.98 (1.01) | 0.084 / 0.085 |
| 16 | 200 | 5.0 m | 3.31 → 3.32 (1.00) | 3.34 → 3.36 (1.00) | 0.141 / 0.141 |

- The shipped cap already carries 94-95% of the 100 m..1 km band, so authoring `micro`
  is NOT gated on #1568 for that band. The cap only decides how far below the cell's
  Nyquist the term reaches: 160 m at cap 12, 10 m at cap 16.
- The last column is each probe's own per-sample floor at the common pitch, NOT a
  difference, and the sign is the whole story. Cap 16 is the sensitive row: the common
  pitch equals the field step, so nothing is aliased on the field side, and drawn matches
  field to 0.001 m at every amplitude — the bake stores no jitter a probe can see. At
  cap 12 the drawn floor sits BELOW the field's (0.458 against 0.682 at amp 120) because
  the 79.8 m cell band-limits micro content the 10 m field still carries; that row cannot
  resolve the ask either way. Reading "no added noise" off it would be inventing a result,
  which is what an earlier draft of this table did.
- Both rigs, if this table ever needs re-deriving (`mesh=D` is clamped to the LIVE cap,
  so the cap-16 rows need `--terrain-depth 16` as well as `mesh=16`):

  ```
  SDL_VIDEODRIVER=offscreen ./osp --system res/systems/solar_system.json \
    --terrain-transect "Earth,len=5000,step=10,sites=6,mesh=12,meshpatch=12" \
    --terrain-micro 120 8 0.6 > tmp/sw_12_120.txt
  SDL_VIDEODRIVER=offscreen ./osp --system res/systems/solar_system.json \
    --terrain-depth 16 --terrain-transect "Earth,len=5000,step=10,sites=6,mesh=16,meshpatch=12" \
    --terrain-micro 120 8 0.6 > tmp/sw_16_120.txt
  python3 utils/terrain_audit.py tmp/sw_12_120.txt tmp/sw_16_120.txt
  ```

**The LOD asked how far a patch's CENTRE was, not how near its ground is (#1573).**

`GeoPatch::Update` measured camera→centroid slant range, which for the root face
under a 400 m camera is 507 km, not 400 m. Subdivision began when
`0.5*H/tan(fov/2) * (width_m / dist_centroid) > terrain_px`, so with shipped
defaults (fov 60°, px 512) on Kerbin's 693 km root face it needed **H > 432 px**
— scale-free, so every body, and the reason a 480x270 bed saw `deepest=2`.
Measured at the pad with the ship camera (patches / deepest / colliders):

```
480x270     10 / 2 / 0      →    154 / 12 / 8
800x450     14 / 3 / 0      →    202 / 12 / 16
1920x1080   454 / 12 / 40   →    754 / 12 / 84
```

The fix measures the nearest point of the patch's FOOTPRINT (`footprintDist`:
nadir inside the quad → altitude above that patch; otherwise the distance to the
corner segments, all on the patch's mean surface radius). The tree now builds
what the px law asks, which makes `--terrain-px` the honest size dial (px 640 →
558/48, px 768 → 450/36 at 1080p). Cost, as wall time of a 400-frame
`--terrain-sync` run: 3.31/3.32 s before, 4.79/4.92 s after — about +45%, and it
is the cost of the tree that was always supposed to be there, not of the maths.
Pixels barely move where the tree had already drilled (`skim` 0.18% / rms 0.10,
`coast` 0.17% / rms 0.14); the short poses move a lot (`peak` 18.7% / rms 1.77
at deepest 9→10, `high` 34.3% / rms 2.21 at 7→8). Two blind spots: a
`--timeout` probe cannot see this at all (osp paces to real time, so 10 s reads
10.4 s either way), and the rig is frame-clocked, so it prices neither the async
build nor the collider churn implied by 40→84 colliders (#1355 owns that).

**Earth's near field is one decision, not two: the map term and the mesh cap
(#1574 + #1568).** The `micro` term authors relief the map's texels cannot carry;
the leaf cap decides how much of it the mesh can actually draw. Earth, 6 land
sites, `len=2000,step=0.05` (resolves 0.1..2000 m), bumps a pilot sees:

```
policy             knee    field@1km   mesh@1km    field@10km  mesh@10km
shipped            33 m    0.05 m      0.01 m      0.12 m      0.12 m
micro 120, md 12   105 m   0.32 m      0.05 m      1.58 m      1.58 m
micro 120, md 16   105 m   0.32 m      0.32 m      1.58 m      1.58 m
micro 45,  md 16    83 m   0.13 m      0.13 m
```

At md 12 the cell is 79.8 m, so the mesh renders **0.05 of the 0.32 m** the field
carries at 1 km; md 16 (cell 4.99 m) renders 0.32 at the same sample points.
Those two columns are single-point probe samples, not a band energy — a per-level
mesh spectrum is #1571's unfinished work — but the pixel side agrees with them,
and sharper (rig, 4 Earth poses at 25-300 m AGL, 800x450, bands per #1577):

| variant | px changed | luma rms | fine | mid | coarse |
|---|---|---|---|---|---|
| md 16 alone | 32-42% | 0.9-1.5 | 1.18-1.41x | 1.43-2.51x | 1.04-1.07x |
| micro 120, md 12 | 42-58% | 3.3-10.1 | 1.02-1.20x | 0.96-1.37x | 1.01-1.07x |
| micro 120, md 16 | 47-58% | 3.9-10.8 | 1.34-2.24x | **1.77-5.30x** | 1.12-1.46x |

Deeper mesh on its own moves little — refining a plane buys nothing — but it is
what lets the authored band put energy into the mid band at all, where the eye
reads shape. Cost, at the rig's 120 m Tibet pose (`800x450`, `--terrain-px 512`,
`--time-accel 0 --sim-steps 400 --terrain-sync`, `SDL_VIDEODRIVER=offscreen`),
median of three reps of whole-run wall, of which about 1.8 s is load:

```
policy            wall s   patches
shipped           2.01      230
md 16             2.38      294    +18%
micro 120 8 0.6   2.59      230    +29%
both              3.11      294    +55%
```

Two protocol traps, both hit for real while writing this: a `--timeout` probe
cannot see cost at all (osp paces to real time), and the same command WITHOUT
`SDL_VIDEODRIVER=offscreen` does not finish 400 steps in 90 s at either cap, which
looks like the cap being slow when it is the display path.

**What the MESH carries, band by band, and it is not the cap (#1567 outranks #1568).**
`--terrain-transect "Earth,…,mesh=D,meshpatch=N"` adds M rows: N baked patches laid in
a row along the cut, read out of `buildGridGeom` itself, so the mesh's own spacing, its
band-limit and the float height it actually stores are all in the signal. The reader
bills drawn against field over the **same ground**. Earth, 6 spans, drawn/field:

| policy | cap | 160 m..1 km | 1..10 km | below 160 m |
|---|---|---|---|---|
| micro 120 | 12 | 0.98 | **0.97** | not drawable (Nyquist 160 m) |
| micro 120 | 16 | 1.12 | 0.98 | sees 10 m |
| shipped | 12 | 1.14 | 0.95 | not drawable |
| shipped | 16 | 1.20 | 0.92 | sees 10 m |

Read the two consequences in order:

1. **The cap is not what loses the micro band.** At the shipped cap 12 the drawn mesh
   carries 97% of the field's 1..10 km power and 98% of 160 m..1 km. A cap of 12 blocks
   only wavelengths under 2×cell = 160 m. The `mesh@1km 0.05 m` column three tables up
   is a single-point probe and it is wrong as a band statement — it was always labelled
   "probe samples, not a band energy", and here the band energy disagrees with it.
2. **What the cap does block was worth less than the noise refining it added.** Under
   the cap the field's own per-sample floor is 0.234 m at a 1276 m mesh cell and
   **0.009 m** at a 5 m cell, but the drawn surface's floor stayed **0.20..0.36 m right
   across that 256× range of cell**. A floor that ignores the mesh's own spacing is not
   terrain. That was #1567, now fixed; the next section is the story.

**The mechanism: the float32 DIRECTION, not the stored height (#1567, fixed).** The
radius's float32 spacing is the right ORDER of magnitude (0.5 m at 6.371e6 m) but it was
the wrong VALUE. `terrainSpherePoint()` did the patch bilinear and the normalize in
float32; a unit direction's ULP times the radius is 0.3-0.6 m, and the vertex position IS
that direction times the height, so the error comes out radial. `buildGridGeom`'s anchor
arithmetic was already double-clean, which is why reading only the anchor story went
nowhere. Added noise (drawn² − field@mesh-pitch²) scales with RADIUS, not with cell:

| body | radius | ULP at radius | ULP/√12 | added, measured |
|---|---|---|---|---|
| Earth | 6.371e6 | 0.5 m | 0.144 m | 0.207 m (cell 80 m) |
| Kerbin | 6.0e5 | 0.0625 m | 0.018 m | 0.015 m (cell 7.5 m) |
| Mun | 2.0e5 | 0.0156 m | 0.005 m | 0.011 m (cell 20 m) |

A 32× span of ULP against a 19× span of measurement: log-log slope ~1. And it is FLAT in
cell, which interpolation error is not (Earth, cap swept 8..16):

| Earth, drawn floor / field floor [m], each at its own pitch | 1276 m | 319 m | 80 m | 20 m | 5 m |
|---|---|---|---|---|---|
| before | 0.359 / 0.234 | 0.242 / 0.056 | 0.197 / 0.046 | 0.255 / 0.018 | 0.255 / 0.009 |
| after | 0.232 / 0.228 | 0.009 / 0.010 | 0.001 / 0.001 | 0.001 / 0.001 | 0.001 / 0.001 |

One rig per cap, before and after from the same spans (`step=5`, 6 spans,
`meshpatch=24`, `len` ~140 cells so the field can be decimated to the mesh pitch;
`--terrain-depth D` goes with `mesh=D`, because `mesh=D` alone is clamped to the live
cap): `tmp/quantum/celltable.py` then `tmp/quantum/floors.py`. After the fix the drawn
floor equals the field floor at every cap, which is the statement the earlier draft could
only make at two. At cap 8 the ground's own curvature at a 1276 m pitch is 0.23 m, so the
quantum hides in it: the caps that show it are the ones where the field floor drops under
the drawn floor.

Fix: `terrainSpherePointD()` does the bilinear and the normalize in double, and the bake
uses it. `terrainHeightFade()` returns double too — `float(radius + relief)` rounds the
relief at 0.5 m on Earth, and that one did show up, in the FIELD rows (0.0091 → 0.0005 m).
On land at the shipped cap the same probe reads 0.480 m → 0.001 m.

What it buys and what it does not. 0.25 m of bump on an 80 m cell perturbs normals ~0.2°,
so at cap 12 the pixels barely move (ground gradient energy −0.3%). On a 5 m cell it was
~5°, and there the fix takes **29.6% of fine and 42.4% of mid-band gradient energy** out
of a 120 m eye over mountains (`tmp/appear/Earth_mtn120_base16.png` vs `_dq16.png`). The
payoff is sequencing: the leaf cap (#1568) can be raised without buying a shimmer 6× the
real signal — the likeliest reason earlier attempts at finer geopatch detail read as worse
instead of better.

Three method traps, all hit for real while writing this, all now pinned in
`utils/test_terrain_audit.py` (`test_mesh_copy_bills_one`,
`test_mesh_trims_to_the_field_span`, `test_mesh_quantum_reads_as_a_floor`,
`test_mesh_noise_needs_the_same_pitch`):

- One patch is 49 samples, and a 49-point periodogram leaks badly: a band-limited copy
  measured 2.9× the field it was band-limited FROM. Bill a row of patches (4 at md 12,
  24 at md 16 for these tables).
- The M row is centred on the cut's midpoint and is usually longer than the field span,
  so untrimmed it samples ground the field never visited: 1.7× from the same copy.
  Both columns get trimmed to the shared segment before any rms.
- A second difference is NOT scale-free: on real ground it reads the ground's curvature
  at its own pitch. Billing a mesh row at an 80 m cell against a field cut stepped at 5 m
  once priced 0.21 m of quantum out of a floor that was really 0.04 m of the same
  terrain, and it flattered every quantum number in the first draft of this section.
  `mesh_noise()` decimates the field to the MESH pitch first; the estimator itself is
  placement-robust, which is the property that makes it usable at all.

**The trap in the same number: md used to be the collider rule too (#1576).**
A Bullet body used to go to any `depth >= max_depth`; now it goes to
`depth == collider_depth`, one level per body, which `--terrain-collider-depth`
moves and the cap only ceilings. These counts moved once between doc revisions,
so each is quoted with the window that produced it: at Earth's pad under
`--terrain-sync` with `--width 960 --height 540 --terrain-px 512`, cap 12 is 314
patches / 24 colliders and cap 16 is 434 / 32; the same pose at the default
window is **786 / 72**, which is what a reader gets who types the documented
command without the rig's window. At a Kerbin pad the dial used to go the other
way — shipped cap 12 is 754 / 84, `--terrain-depth 14` was 898 / 64 — and the
reason was the old rule: the count is patches *at one level*, so a deeper cap
spread the ground under the camera over smaller patches one level down. Since
76f93937 that non-monotonicity is gone by construction: with the level pinned to
the law, the same Kerbin rows read 754 / 84 and 898 / **84** (docs/ground-
contact.md §2), and a raised cap cannot move the ground at all. What the rule fixes is
which level carries ground — if the px ask never reaches it, nothing does. What bites
is the arrival: asynchronously the cap-16 run still reads `collision=0` at
t=1.9 s where cap 12 arrived at ~1.6 s, and a 5 s run at a 300 m camera never
reached 16 at all (`deepest=11`, `collision=0` in every sample) while the mesh
drew ground the whole time. Kerbin showed the same rule from the other side: md
pinned to 14 or 20 with the ask stopping at 13 logged `collision=0` tree-wide —
under the split that row is `collision=84`, and only a pose whose ask stops above
the *law* (the 20 km camera, ask 10) still reports no ground. So a deeper Earth
mesh and #1355's contact fix are one design, not two. What is settled
is the confound: since #1576 the collider defaults to the body's **law** depth, so
`--terrain-depth 16` alone reads `collider=12 collision=24` at the pad -- shipped's
ground with 434 patches of mesh instead of 314 -- where it used to read 32. The
arrival half has since come off the machine too: tick.cpp drills the column under a
non-railed hull on the sim clock at a patch budget a tick, so a fast-forwarded start
reports ground at t=0.2 s rather than 4.8, and a hull that arrives mid-run gets the same
(`render/1570-a` and `1570-b`; docs/ground-contact.md §2 carries the measurements and the
four things it took to get right, including the 176 ms frame an unbudgeted drill cost).
One column under the COM, not a floor. What is not settled
is whether ground should track the camera at all: a pose whose ask stops above the
level still has no collider until the dial or #1355's hull-keyed floor puts one there.

**The decoupling is one comparison, and at that pose it is free (#1576).**
`--terrain-collider-depth L` grants the Bullet body at `depth == L`, one level so
a parent and its child never both hold a hull; 0 = the body's law depth clamped
to the cap, so `--terrain-depth 16` alone keeps the ground at 12 while a cap
*below* the law still pulls the ground down with it -- nothing is ever built
past the cap. At
the same 120 m Tibet cost pose as the table above (`800x450`, `--terrain-px 512`),
`--terrain-sync`, median of 3:

```
build                    patches  colliders  wall
cap 12 (shipped)            230        24     2.02 s
cap 16 + collider 16        294        16     2.38 s
cap 16, collider 12         294        24     2.38 s
```

The middle row is what `--terrain-depth 16` used to buy on its own, before the
collider stopped riding the cap; today that same single flag answers the bottom
row. So the deeper mesh costs the tree and not the ground under the hull: cap 12's
collider coverage comes back while the mesh still draws at 16. What a level rule
cannot do is cover a tree that stopped above it. At a 20 km camera the ask stops
at depth 10, so shipped logs `collision=0` with ground drawn -- that hole is in
the game today, not only in the A/B -- and only a level at or shallower than the
reached depth puts anything back (collider 10 -> 16, collider 8 -> 24). Each
collider keeps about 0.2 MB of CPU geometry (maxRSS +2.5 MB for +12 of them),
which is what "every leaf carries one" would cost at a few hundred leaves a body.
`--terrain-log`'s `collision` field had to move up past the leaf skip to show any
of this: it counted only leaves, so a collider held by a patch that has kids read
as a hull standing on nothing.

**That band moved once more: the hull level is now the leaf level (#1355, measured).**
`terrainColliderDepthLaw` used to clamp to 12; it now returns the leaf law, so what a
hull rests on is the level the mesh caps at. At a Kerbin pad, 1920x1080, `--terrain-px
512`, settled tree (878 patches / 660 leaves): shipped-then was 64 colliders, of which
**20 sat on patches that have kids**; now 84 colliders and **every one on a leaf**.
maxRSS 214.4 -> 219.6 MB, so the whole change costs ~5 MB. The reason to pay it: those
64 were 459 m chords (9.6 m posts) while the quads under the camera are 115 m (2.4 m
posts), and the analytic ground laws existed to reconcile a 0.11 m median / 0.46 m p99
/ 0.75 m max disagreement between the two surfaces (#1688 #1692 #1693 #1694; docs/
ground-contact.md finding 7). The reconciling law was itself one of the symptoms - with
colliders at 14 it fires every substep and a standing suit oscillates at ~6 Hz (83 sign
changes of d(alt)/dt in 18 s with it, 2 without). Going one step further than a level is
not affordable and was tried: colliders on EVERY leaf at any depth is 660 hulls, 423 MB,
3.6 ms/frame of attach, because the leaf set is the whole visible planet - 425 of its
leaves are >=1.8 km across. What a level rule still cannot do is cover a tree that
stopped above it; that half of #1355 is untouched here.

**The runways set the ceiling on that band, and it is ~10x below the visible
one (#1574 × #1496).** Earth's twenty shipped strips grade 0.00-1.00 m of ground
today, and `--survey Earth --authored` re-grades exactly those rows:

```
micro amp    own heading    any heading    what the pixels say (4 Earth poses)
0 shipped    20 / 20        20 / 20        -
5            19 / 20        19 / 20        Beijing only: its ground goes under sea
10           16 / 20        18 / 20        rms 0.5-1.2 at md 12, 1.0-1.7 at md 16
20            0 / 20        12 / 20        -
45            0 / 20         0 / 20        rms 3.3-10.1 at md 12, 3.9-10.8 at md 16
```

The cause is one fact the siting rule leans on: inside a 14.8 km texel the ground
is ONE bilinear plane, so a 2 km strip laid along the contour holds. A band with a
~100 m knee has no contour to lay anything along. Authoring `micro_amplitude: 10`
in res/systems is already enough to turn `make test` red with 27 failures: four
strips over the 4 m step budget, banks that cannot bury that much relief inside
the 6 m slab, and pads standing below the ground (Beijing's goes under sea).
Dubai and Los Angeles survive at some heading; Cairo survives at none.

So the shippable amplitude and the one that changes how Earth looks are about
10x apart, and the gap is not an amplitude choice: it is the grading rule. An
airfield is an engineered pad in reality — budget it on slope, let the deck's own
fill meet whatever ground is there — and then the band has room. Until then
Earth's near field is priced in fields lost, and `--authored` says how many.

**The second ceiling is the sea, and it bites before the grading rule (#1578).**
`--terrain-audit` bills Earth `amp=8000 peak=6531`: the map carries 6.5 km of
relief. The ground the player stands on does not — `--ground-line heathrow` reads
`ana= +11.500` at the deck, and inside one 14.8 km texel the mesh draws a plane.
"Earth is flat" is a statement about its sites, not about its corpus. The long end
of the field has a dial now (`--terrain-residual AMP`, priced against siting by
`--survey Earth --authored --residual AMP`), and it fails on the datum rather
than on the deck:

```
detail_amplitude   own heading   any heading   how they fail
250 shipped            20/20         20/20
400                    14/20         15/20     6 under water
700                    11/20         12/20     8 water, 4 banks, 1 budget
1000                    8/20         11/20     9 water, 3 budget
4000                    1/20          8/20
```

Nine of the twelve failures at 1000 m are the site standing under sea: the
survey's dry floor is 5 m and these decks clear the datum by single digits to low
double digits. So two ceilings, independent of each other and of the octave law —
the **datum** (any dial measured in tens of metres floods the anchor points) and
the **mesh cap** (#1576). The escapes are priced in #1578: engineered pads;
re-siting inland, where relief is affordable; coast-masked relief, measured below;
or paint — with the detail texture out of frame the fine band falls to 0.02-0.20x,
so the texture is already carrying most of this world's crispness.

**Coast-masked relief buys siting and spends exactly the appearance (#1578).**
*The knob this section measured — `surface.relief_land_margin`, dial
`--terrain-relief-margin` — is gone (#1598): the band's own datum ceiling (#1602)
answers the shelf case the gate was built for, the key was authored 0 on every
body, and the survey below is why the softer taper was not worth its second job.*
`relief_land_margin` ramped both FBM terms in from the datum over the first M
metres of *map* height, so a site at the coast felt none of a dial raised for
the interior. Siting on Earth's 20 rows, graded at their own heading:

```
margin m   residual 1000   residual 4000   micro 20   micro 45   micro 120
   0            8/20           1/20          2/20       0/20        0/20
 200           11/20           5/20
 300                                       14/20      10/20        7/20
1000           17/20          15/20         16/20      15/20       14/20
```

Four kilometres of relief goes from unauthorable (1/20) to nearly free (15/20),
which is the unlock #1578 asked for. The cost is visible in the rig (800x450,
`--terrain-sync`, band ratios against the same pose):

```
pose      map m     micro 45        micro 45 + margin 1000
tib        ~4500    .99 .98 1.00     .99 .98 1.00     (mask fully open)
utah       ~1800   1.01 1.04 1.01    1.01 1.04 1.01
jinx        ~120   1.02 1.01 1.01     .96 .95 1.00
neth         ~0    1.11 1.13 0.97     .42 .49 1.05     (shape removed)
```

At 4-5 km the mask changes nothing; at the sea datum it removes the shipped
residual too, so the near field goes *flatter than shipped*. A key measured in
map height therefore protects the anchor points by flattening the lowlands, and
Earth's sites are lowlands: `--residual 0`, the bare bilinear map, already leaves
schiphol, changi and jfk **under water** -- those three decks are dry today only
because the +250 m residual happens to lift them, not because the map says so.
The right key is proximity to the authored sites, not height above the datum:
mask the relief inside a radius of each `world_buildings` entry and leave the
rest of the world alone. That is #1578's "engineered pads" idea, inverted --
instead of building the site up, keep the generator off it.

**Since #1581 this mask rides the near-field band only, and it is a sea gate
there.** A band added under the sea clamp lifts a shallow shelf clean through the
flat sea: 120 m over the Dogger Bank (map floor 0 to -31 m), `--terrain-micro 400`
changes 57.5% of the frame and lifts the horizon row 0.422 -> 0.413, while the
same dial over a 4.4 km Atlantic floor changes nothing at all. Masking the
residual to fix that is worse than the bug: at any margin >= 50,
`--ground-line schiphol,0,300,6000,100` answers `ana= +0.000` at all 61 points
against `+54.5 .. +55.5` shipped, because the whole Dutch lowland is a map texel
of exactly 0 and its ground IS the residual. Gating the band only (margin 100)
returns that line to `+54.5 .. +55.5` and drops the Dogger frame to 5.75% of
pixels with max delta 1 m; at the Himalaya, Andes, Rockies and Alps poses the
gated and ungated frames are row-for-row identical, since the map there stands
kilometres above the datum. A datum gate is not a siting key either: at
`--micro 400 --relief-margin 100`, 68 of Earth's 80 surveyed strip headings are
still over the 4 m budget, which is what #1579's disc is for.

**Proximity is the key that works, and it makes the near-field band legal (#1579).**
`relief_site_margin` (dial `--terrain-relief-site M`) exempts the authored
`world_buildings` entries: each holds its ground flat out to its own deck
(`length_m/2 + kSiteCoreApronM`, i.e. +300 m), then ramps back to full relief at
M metres. The core is clamped to `kSiteCoreMarginFrac × M` (0.9), so a dial under
~1.4 km cannot cover a 2 km strip at all — `--terrain-relief-site 1200` and `3000`
behave identically out to 1 km because the flat radius is 1080 m in both. Orbital
and air rows are not sites: an air platform anchors on its own drifting lat/lon,
so treating one as ground would flatten a disc at lat 0/lon 0. Distances are
chords, not `acos(1-dot)` — at 3 km the angle is 5e-4 rad and `1-dot` keeps no
digits in float32. Two scoping choices, both forced by measurement:

- **Exempt the micro term only.** Exempting the shipped residual as well flattened
  the apron *below* shipped (mid band 0.76x at Schiphol) and put schiphol, changi
  and jfk under sea, because their dryness IS that residual (#1578).
- **Size the ramp in relief, not in metres.** A 45 m band at half strength still
  puts 20 m across a 2 km deck, so a margin sized to the deck leaves the deck
  inside the slope; with no flat core, 45 m only reached 16/20 at 8 km.

**What is per-site and what is per body, before the list grows.** `core` comes
from the row's own `length_m`; the ramp's outer edge is one `relief_site_margin`
shared by the body. So a point pad and a 2 km strip both return to full relief at
the same radius from their own centres, and the ramp's steepness — relief metres
per ground metre — differs per site by whatever its core took off. And because the
mask is a minimum over sites, two airfields 4 km apart under a 3 km margin leave
nothing between them at full relief. Both are fine at Earth's 34 rows, and no
shipped pair exercises the overlap; if the list grows toward harbours and road
junctions, the knob to revisit is whether the outer radius rides the row as well,
and that change wants a graded overlapping pair in the suite with it.

Earth's 20 rows, graded at their own heading:

```
exemption                    micro 45  micro 120  micro 200  micro 400
none (as authored)             0/20      0/20       --         --
3 km, both FBM terms          17/20     17/20      17/20       --
3 km + deck core, micro only  20/20      --        20/20      20/20
```

The 17/20 rows fail on the datum airports above, not on grading. Pixels,
`--terrain-sync`, 800x450, band ratios against the same pose (fine/mid/coarse):

```
pose   what it is                       micro 200        micro 400 + exemption
nebr   150 m, no site in the frame      1.17 1.53 1.05   1.31 2.30 1.16
neth   120 m over Schiphol               --              1.13 1.67 1.03  (10% of px)
edge   3 km off, looking back across it  --              1.16 1.45 1.12
tib    120 m over Tibet                  --              1.20 1.15 1.07
tanz   150 m over the Pacific            --              1.00 1.00 1.00  (sea clamp)
```

Cost at the 120 m Tibet cost pose (`800x450`, `--terrain-px 512`), median of 3:
shipped 2.02 s, micro 200 2.31 (+14%), micro 200 + margin 2.38 — so the site scan
itself is ~+3% of wall — micro 400 + margin 2.45. Wall is the wrong unit for that
last figure though, and it undersells what the mask actually does: `terrainSiteMask`
is called twice per grid vertex (the colour path re-samples `terrainHeight`,
terragen.h's "Same picture, measuring its own height"), so a patch pays ≈2·49² plus
an anchor and ~200 skirt stencils ≈ **5.1k mask calls**, each a linear scan over
`relief_sites` with no spatial index. 34 sites is a shipped count, not a ceiling;
at a few hundred the scan stops being free, and `Surface` now holds that vector, so
every `TerrainParams` copy heap-allocates — once per subdivision job
(`terrain.cpp:248`) and twice per body in `BuildRootGeoms`. Neither is worth fixing
today; both are why the next number here should be calls per patch, not seconds. Patches and colliders are untouched (230/24): the band
moves heights, not the tree. What the numbers cannot decide is whether 200-400 m
of near-field relief reads as Earth or as noise, and whether a 3 km flat disc
around every airfield is acceptable from the air. That is the PNG pair, and the
ramp at the disc's edge is where it will fail first.

**The band is aimed correctly; the prefactor is the defect (#1580).** Octave `i`
carries wavelength `r / (frequency * 2^(i+1))` — `terrainGridFade`'s keep-2-cells
law inverted, and `terrainaudit.cpp`'s `fine=` refusal spells the same expression.
No `2*pi`: one radian on a unit sphere is one unit of the noise argument. (I got
this wrong first and re-derived it from the fade law, which is why it is spelled
out here.) For Earth, with a 14.84 km map texel and a ~30 km Nyquist:

```
 oct        km   band   share  against the map
   2     796.4 residual  50.4% map already draws it
   5      99.5 residual    6.3% map already draws it
   8      12.4 residual    0.8% invented
   9       6.2   micro   42.0% invented
  10       3.1   micro   25.2% invented
  11       1.6   micro   15.1% invented
  14       0.2   micro    3.3% invented
```

Two things fall out. `micro_amplitude` is already aimed inside the gap (6.2 km
down to 0.2 km), so it needs no re-aiming. And the 250 m `detail_amplitude`
residual is a **macro** field on a mapped body: octaves 2..8 are 796 km to 12.4
km, half of the term at 796 km, laid over a map that already draws every one of
those wavelengths — which is also the term three airports stand on, so it cannot
simply be zeroed (#1578's datum finding).

The world's own law, measured off the map (rms height difference between land
texels `lag` apart): 122 m at 14.8 km, 186 m at 29.7, 266 at 59.4, 370 at 118.7,
509 at 237.5, 696 at 475. Consecutive ratios give H = 0.61, 0.52, 0.48, 0.46,
0.45 before flattening at basin size. An fBm with persistence `p` has amplitude
~ `lambda^log2(1/p)`, so the authored `micro_persistence: 0.6` (H = 0.585) already
has Earth's shape.

What one number cannot do is serve the spread. Peak-to-peak over a ±2 texel
(~30 km) window: 0 m at Schiphol, 25 m in the Amazon, 150 m at Kansas, 490 m in
the Appalachians, 1562 m in the Alps, 2666 m in the Himalaya; land percentiles p10
50, p50 276, p90 1281, p99 2945 m. At the same `--terrain-micro 400` the frames
argue opposite ways — over Nebraska the mid band goes to 2.30x and the pose
becomes dune country the map never had, while at the Himalaya the same 400 m
reads as too little for a slope carrying 2666 m at that scale.

And the sites are not the flat places: of Earth's 34 `world_buildings` rows, 16
sit on 300 m or more of 30 km roughness (pameungpeuk 3379, los_angeles 1578,
xichang 1506). So #1579's proximity disc and local roughness are orthogonal keys
that compose — the disc keeps a deck gradeable, roughness decides how much shape
the ground around it should have. Height above the datum (#1578) does neither.

**The prefactor now has a key, and it is the map itself (#1580).**
`Heightmap::buildRoughness()` fills, once per map at load, the peak-to-peak of the
map's own height over a ±2 texel window — 10 reads per texel by a separable min/max
over a rolling row ring, longitude wrapping and latitude clamping exactly like
`sample()` — stored as `uint16` metres (29.2 MB for 5400x2700, 300 ms to fill; the
pre-rebake 2700x1350 map was 7.3 MB / 75 ms).
`terrainRelief` multiplies the band by `terrainRoughScale(rough, surface)` =
`clamp(rough / relief_rough_ref, floor, cap)`, and `--terrain-rough REF [FLOOR]
[CAP]` dials it from the command line. `ref 0` (the default, and every authored
body) keeps the old constant and builds no field. The loader prints the field's
land p50/p90/max so REF is picked against numbers.

The field agrees with an independent numpy pass over the same file: land p50 169 m,
p90 923/928, max 7537 m — "land" being the file's own sea datum, not the shader's
coast mask. The percentiles differ from the ±2 texel figures quoted above (p50 276)
because those were cos-lat corrected to metres; the field's window is in texels,
which is what a per-sample fetch can afford.

Measured with `--ground-line` over 6 km, as the spread of `ana=`:

| site (its own map roughness) | no band | `--terrain-micro 400` | + `--terrain-rough 300` |
|---|---|---|---|
| schiphol (0 m) | 1.00 m, mean +54.75 | 90.50 m, clipped to the datum at +0.00 | **1.00 m, mean +54.75 — the shipped line again** |
| charles_de_gaulle (63 m) | 4.00 m | 123.50 m | 29.50 m |
| pameungpeuk (3379 m) | 51.00 m | 201.00 m | unchanged — the ratio is capped at 1 |

So the shelf #1581 measured lifting through a flat sea needs no datum gate where
the map is flat: the band has nowhere to stand. That covers the *band*. The
residual's sea poke still wants the land/water mask this asset cannot supply
(#757, #755).

What it is not: a siting tool. `utils/terrain_strips.py` walks 20 authored Earth
strips x 4 headings against the 4.00 m deck budget that `make test` enforces —
shipped 21/80 over, micro 400 72/80, + `--terrain-relief-site 3000` 61/80, +
`--terrain-rough 1000 0.15` 77/80, + both 55/80. Any near-field band at all breaks
a 4 m deck; only proximity exempts one (#1579). Roughness changes how bad, not
whether.

What it buys is spatial honesty in the amplitude, and with `cap > 1` the freedom to
put shape where the map already has shape. Mid screen band, variant/base ratio, at
the hour `--sun-place` settled for each pose:

| pose (sun elevation) | `--terrain-micro 400` | + `--terrain-rough 1000 0.15 3` |
|---|---|---|
| himalaya (+4.6°) | 2.187 | 2.794 |
| alps (+13.4°) | 2.659 | 3.035 |
| tibet (+37.4°) | 1.157 | 1.397 |
| netherlands (+6.5°) | 1.766 | 1.144 |
| nebraska (+23.6°) | 1.944 | 1.099 |
| us20, 20 km up (+13.0°) | 13.697 | 2.343 |

The ranges gain and the plains come back toward base, because there the map's own
roughness floors the band at 0.15x. The 20 km row is the band appearing at an
altitude where the map's texels never reach.

The hour is part of the number, not a nicety. This table was first taken at 2.5°–6.6°
with Nebraska at −1.7° — night — and Tibet read 1.640 → 2.098 there against 1.157 →
1.397 at +37°. A raking sun is a legitimate look; what it is not is comparable, so a
pose names its `elev` or its pair means nothing (#1583). Whether 1200 m of added
near-field relief reads as the Himalaya or as over-relief is still a PNG pair.

### Earth's band is authored, and it needs a base level (#1566, 2026-12-16)

Earth now ships `micro_amplitude 400`, `micro_octaves 6`, `relief_rough_ref 300`,
`relief_site_margin 3000` (all four `solar_system*.json`, from
`utils/make_solar_system.py`). The loader prints what it applied, every boot:

```
[terrain] Earth: near-field band scaled by the map's own roughness: full at 300 m, floored at 0.00x, capped at 1.00x (field 2700x1350 uint16 = 7.3 MB in 75 ms; land roughness p50=169 p90=928 max=7537 m, all texels p50=392 -- pick REF against those, #1580)
[terrain] Earth: near-field band flat within 3000 m of 34 authored sites (#1579)
[terrain] Earth: near-field relief +400 m over octaves 9..14, pers 0.60, rough ref 300 m
```

Octave `i` carries wavelength `r / (frequency * 2^(i+1))` (#1580), so the term runs
indices 9..14 -- 6.2 km down to 195 m. The loader names the last index that RUNS; it
used to print the half-open end, an index the generator never reaches. That range sits
inside the gap the 14.8 km texels leave. The margin against the cap-12 mesh's 160 m
Nyquist is 1.22x, so the finest octave is only just drawable: going finer (8 octaves,
97 m) was below the mesh and bought nothing -- at the 6 lit poses 6 against 8 moved
fine/mid within 1% (alps mid 3.081 vs 3.064) and the Tibet cost pose read 2.53 s
against 2.68 s.

Field, `--terrain-transect "Earth,len=5000,step=10,sites=16"` + `utils/terrain_audit.py`:

| policy | knee | 100 m..1 km | land only | H | bumps a pilot sees at 10 km |
|---|---|---|---|---|---|
| before | 161 m | 1.32 m | 2.36 m | 0.42 | 1.97 m (visible) |
| shipped now | 263 m | 5.19 m | 9.28 m | 0.50 | 9.45 m (strong) |

Flat sea stays 68.8% of the slice in both rows: the band puts nothing under the water.

Pixels — the 6 lit Earth poses, 800x450, grad ratios against the same pose before:

| pose | px% | ground luma | fine | mid | coarse |
|---|---|---|---|---|---|
| himalaya, 250 m | 53.1 | 23.3 -> 29.7 | 1.54 | 2.49 | 1.33 |
| alps, 250 m | 52.6 | 71.0 -> 71.1 | 1.47 | 3.08 | 1.15 |
| nebraska, 150 m | 53.3 | 31.9 -> 36.0 | 1.34 | 1.70 | 1.06 |
| schiphol, 120 m | 1.7 | 70.1 -> 70.2 | 1.01 | 1.01 | 1.00 |
| tibet, 120 m | 57.8 | 62.6 -> 61.9 | 1.19 | 1.15 | 1.07 |
| us20, 20 km up | 15.1 | 141.5 -> 141.5 | 1.21 | 2.08 | 1.00 |

Schiphol's 1.7% is the roughness key doing its job: that texel's own peak-to-peak is
0 m, so the prefactor there is 0 and the airfield's ground stays the shipped plane.
The prefactor's spread is printed on every boot (land p50 169 m, p90 928 m, max 7537 m
of ±2-texel roughness), which is where the REF of 300 was placed. Earth's 20 airfield
texels run 0 m (Schiphol) to 1578 m (Los Angeles) of the same measure.

**The band needed a base level, and a number did not show it.** At 400 m with no base
law, Los Angeles fills with sea: its texel stands 19 m ASL while its roughness field
says 1578 m, so troughs of up to 400 m hit `terrainHeightFade()`'s flat-sea clamp and
bake as bathtub flats over the basin. `--ground-line los_angeles,0,90,6000,50` reads
`ana= +65.3` as shipped and `ana= +0.000` through the basin with that band — the audit
never saw it, because its 16 fixed cuts don't cross Los Angeles and its flat-sea share
stayed 68.8% either way. The term is now capped by the land's own height above the sea,
`amp = min(amp, map_h - sea_level)`: the same line reads 59..62 m, zero of 2500 land
samples sits at the datum, and under the sea the cap is 0, which is #1581's datum
gate done without deleting the lowlands (#1578). The second datum gate that used to
sit beside it — `relief_land_margin`, authored 0 on every body and worth 11% less
near-field when dialled — is deleted (#1598), so the band's amplitude is one spelling:

```
amp = min( min(micro_amplitude, map_h - sea_level), head )  # datum ceiling, shared budget
    * clamp(map_rough / relief_rough_ref, floor, cap)       # the map's own shape (#1580)
    * site_mask(p)                                          # the authored places (#1579)
```

`head` is `terrainBandHead()`: `map_h - sea_level` on a sea body and unbounded on a
dry one, because #1601 budgets that ceiling ACROSS the residual and the band rather
than per term. Nothing else multiplies the band, and deleting the margin moved no
sample: 7044 `[ttrn]` rows across three aimed Earth cuts are byte-identical before
and after.

**What it does not fix.** That cap reads the coarse map, so a coastal basin whose texel
stands 19 m up gets a 19 m band even where its neighbourhood carries 1578 m of
roughness — Los Angeles and the Netherlands stay flat. That was the 14.8 km texel, not
the generator: the bake decimated the 5400x2700 (7.4 km) source 2x, and the re-bake at
native 5400x2700 has since landed (`c8d16fac`, 2026-12-19), so a land-only 30 m DEM is
the remaining real one.

**Cost.** At the 120 m Tibet cost pose (800x450, `--terrain-px 512`, `--terrain-sync`,
400 steps, offscreen, median of 3 whole-run wall): 2.02 s before, 2.54 s now, +25%.
Patches and colliders are untouched (230/24) — the band moves heights, not the tree.

**What holds it.** `terrainMicroAmp()` is pinned directly in `tests/test_terrain.cpp`:
tall land gets the band whole, an 19 m texel gets 19 m, the datum and below get nothing,
and the ceiling is measured from the datum, not from zero; a field case over an 18 m
map checks the ground stands 5..40 m, which the clamp alone would fail (it pins at 0)
and the uncapped band would fail (it reaches ~78 m). `tests/test_buildings.cpp` grades
Earth's 20 strips at the AUTHORED band and margin instead of a dialled 45 m: deck steps
0.21..1.25 m against the 4 m budget, ground 0.12..1.17 m, plus `CHECK`s that the
authored amplitude and margin are non-zero. That last pair is the load-bearing part:
the site core is 1300 m, wider than a 2000 m runway's farthest corner, so the deck sits
at mask 0 either way and its step count is bit-identical for micro 0, 400 or 2000.
`utils/terrain_strips.py` prices the same rule across all 20 airfields: 43 of 80 surveyed
headings past the 4 m budget as shipped, 24 with the band deleted, 63 with the exemption
deleted. No
e2e bed measures this change: every flight case flies
`e2e/fixtures/world/res/systems/solar_system*.json`, which carries no `micro_*` keys.
The analyzer dump and the strip pin are the bed.

**The audit could not see it, so now the audit can aim.** With the cap removed, the fixed
16-cut dump still reads `land pinned AT the datum 0` — those cuts cross high land, where a
400 m trough never reaches the datum. Aimed at three airfields,

```
./osp --system res/systems/solar_system.json \
  --terrain-transect "Earth,len=8000,step=25,at=los_angeles;schiphol;frankfurt"
```

the cap removed reads 11 of 1280 land samples pinned at the datum and the slice's flat-sea
share 54.9%, against 0 pinned and 54.5% with it. So `--terrain-transect` takes
`at=SITE;SITE` (a cut start at an authored `world_buildings` id; ids inside `at=` are
`;`-separated because a comma list is eaten by the spec's own commas, and the header's
`circles=` counts what was cut, not what was asked), a mapped dump carries
`[ttrn] H circle i map_m` rows -- the map alone, no bands and no sea clamp, in metres
above the datum the header now prints as `sea_m=` -- and `utils/terrain_audit.py` bills
pin, dome, at-datum and unknown through `base_level()`, pinned by three cases in
`utils/test_terrain_audit.py`. The bill is only as good as its aim: the analyzer's fixed
cuts and a `--ground-line` that stops short of the datum both read clean while the
ground reads as a sea to the player.

### Earth's colour is keyed to height, and its stops were guessed (#1599, 2026-12-15)

`terrainSurfaceColorH()` answers `paletteAt((h - sea) / max_height)`. The divisor is
the ENGINE's, not the map's: `max_height = (authoredPeak - sea_level) * 1.05`, where
`authoredPeak` is the map's tallest texel plus the relief amplitudes the body
authorizes (`Surface::authoredPeak()`, terrain.h). For Earth that is
6281 + 250 residual + 400 micro = 6931 -> **7278 m**, and the six stops land at
0, 873, 2547, 4367, 5968, 7278 m ASL. Confirm the divisor before quoting a span:
`./osp --system S --terrain-audit | grep 'BODY "Earth"'` prints `peak=6931`.
`utils/terrain_hypsometry.py <hm> <system> <body>` reads the same law off the system
file; against the map's own hypsometry the stops are badly placed:

```
   0..  873 m  58.15% of Earth's land   #######################
 873.. 2547 m  24.18%                   ##########
2547.. 4367 m  16.80%                   #######
4367.. 5968 m   0.87%
5968.. 7278 m   0.00%
```

Land percentiles [m ASL, with their `tt`]: p10 75 (0.0103), p50 590 (0.0811), p70
1487 (0.2043), p90 2987 (0.4104). So the Los Angeles basin (texel 27 m ASL) spans
`tt` 0..0.0037 — a third of one stop, one colour across the whole basin, as is
every coastal plain on the planet.

Two ways out, both measured on the six lit poses (`reports/terrain_earth2026_12_15/`
has the frames):

- **Stops at the land percentiles** (data only, `tmp/earthband/sys_pal.json`):
  44-62% of pixels move, himalaya fine 1.185 / mid 1.219, but the plains barely
  change (nebr 1.009, neth 0.932). It buys mountain country, not low country.
- **A latitude ramp** — `surface.palette_lat` keyed on |sin(lat)|, blended over the
  height colour and faded out above `surface.palette_lat_alt`, weight
  `surface.palette_lat_w` or `--terrain-pal-lat W`. Latitude is free: the heightmap
  already lives in geographic latitude. Above the fade line the height ramp rules
  bit-identically above fade(|lat|). Re-shot on the raised line (#1635): himalaya
  0.00%, neth 0.05%, alps 10.93% — the Alps' 1.5-3.1 km band is exactly what the
  raise reached for. At low altitude the ramp itself moves 26-60% of pixels. Nothing was authored when this was
  measured (weight 0 = shipped look); what shipped, and its bill, is below.

Two traps. The ramp's colour jitter is ±50 m of height, i.e. ±0.0069 of `tt`, so
stops closer than ~0.02 smear into speckle rather than reading as bands. And on
flat ground near the datum the height jitter is itself carrying high-frequency
*colour*: the latitude ramp smoothed it away (neth fine 0.718). A palette claim must
say whether it added colour variation or replaced the jitter's.

Earth authors it now: `surface.palette_lat`, eight stops on |sin(lat)| at the
climatology belts (equatorial forest, the Hadley desert at ~25 deg,
mediterranean, temperate, boreal ~59, tundra ~74, ice), `palette_lat_w` 0.8,
`palette_lat_alt` 1500 m. The bill that states the complaint moves:

```
   weight   colours   biggest colour   entropy   rms spread
     0.00        24          21.73%     3.27      0.1355
     0.25        34          18.47%     3.51      0.1200
     0.50        46          21.54%     3.98      0.1314
     0.75        52          18.44%     4.18      0.1643
     0.80        53          15.87%     4.30      0.1725   <- authored

Measured before #1634 floored the fade line at the biome cut; the shipped arm is now 54 colours / 15.92% / 4.39 bits.
```

Quantized to 4 bits a channel — a one-count difference is not a colour — and
weighted by cos lat like the biome census, which is what makes 24 a sane number
where a raw `bincount` length reads 2184 and a walk that forgets to mask the sea
reads a 67% biggest colour (the sea is one colour and 71% of the planet). The
sharpest form of the complaint is the top of that histogram: with the height ramp
alone, TWO colours — (7,7,6) and (3,5,3) — own 42.2% of Earth's land. At the
authored weight they break up into (5,6,4) 19.7%, (3,5,3) 13.4%, (4,6,3) 12.3%.

A bound on the biggest colour is NOT the law, though: the blend can merge two
belts into one bucket, so that share is not monotone in weight — 0.5 reads WORSE
than no ramp at all. `--check` gates the two figures that do move monotonically:
the ramp must add colours, must add at least 0.3 bits of entropy, and must not
leave one colour owning more of the land than the height ramp alone. It runs in
`make test-py`, and the pre-#1599 palette is its own red case: pointed at the
system file before this commit it exits 1 for want of `palette_lat`.
The rig said the flat fade did its job: alps and himalaya were bit-identical at every
weight. #1633 re-shot that set (`poses_earth_lit.json`, 960x540, `--terrain-pal-lat`
as the only difference) and the parity holds where the raise cannot reach: against the
flat line, himalaya 0.00% and neth 0.05% of pixels, while alps moves 10.93% — the
ground between 1.5 km and fade(45 deg) = 3125 m, which is the part the raise was for.
Against no ramp at all: himalaya 0.00%, alps 10.93%, neth 26.37%, nebr 55.31%, tib
60.27%. The two high-plateau poses read the same in both columns because their ground
sits above both fade lines: what moves them is the ramp, not the raise. What 0.8 costs is the plains' speckle, which is the trap above:
`grad fine` 0.343 → 0.304 at weight 0.5 and → 0.283 at 0.8, so the ramp is
replacing the jitter's colour variation with its own. 0.5 → 0.8 buys 0.41 bits of
entropy for 6.4 points of that speckle; `--terrain-pal-lat W` re-asks the question
in one boot, so the last word is a pair of eyes and not the table. The
percentile-stop idea was measured and NOT taken: it moves the mountain country
(himalaya 1.19) and leaves the plains at 1.009.

### The wash, not the stops, owns a fifth of the land (#1623, 2026-12-16)

Fixing the colour bill turned up something bigger than the palette it was billing.
Every land colour passes through this before the latitude ramp, the texture, the
light or the camera:

```cpp
float brightness = (c.r + c.g + c.b) / 6;
return (1 - W) * glm::vec3(c.r, c.g, c.b)
     + (2 * W) * glm::vec3(brightness, brightness, brightness);   // W = 0.5
```

`sum/6` is the colour's own mean halved, so at the shipped `W = 0.5` the line is
exactly `mix(color, grey(color), 0.5)`: brightness preserved, chroma cut in half. It
is the only desaturation in the chain -- texture, light and camera all run after it
and nothing undoes it -- and `colourWash` now sits behind both colour paths, so every
land pixel of every body gets it, banded giants included, and the no-palette default
colour too. Nothing authored it and nothing measured it until `--no-wash` billed the
same pipeline without it:

| latitude weight | engine | `--no-wash` | cost |
|---|---|---|---|
| 0.00 | 24 colours, biggest 21.73%, 3.27 bits | 28, 14.87%, 3.53 | 4 colours, **+6.9 points** into one colour |
| 0.80 | 53, 15.87%, 4.30 (#1634: 54, 15.92%, 4.39) | 70, 15.92%, 4.61 | **17 colours (24%)**, −0.05 points, −0.31 bits |

Where the authored stops land, 4-bit buckets, and the widest channel gap each one
could show:

```
  tt   authored   washed     spread
  0.00 (8,8,5)    (8,7,6)    3 -> 2
  0.12 (2,6,2)    (3,5,3)    4 -> 2
  0.35 (4,6,3)    (4,5,4)    3 -> 1
  0.60 (7,6,4)    (6,6,5)    3 -> 1
  0.82 (9,9,8)    (9,9,8)    1 -> 1
  1.00 (14,14,15) (14,14,14) 1 -> 0
```

The ice stop loses its blue outright and the forest stop halves its green. The
latitude blend runs *after* the wash, so its belt colours keep their hue -- which is
most of why #1599 reads as an improvement while the height ramp's own contribution
stays greyed. No system file authors this mix: it is one line that applies to every
body, so it is a cheaper lever than any further stop tuning, and the two bills above
are the before/after already in hand.

**The bill is checkable, not taken on faith.** The tool now prints the same
pipeline's whole-map mean, and that mean tracks the engine's own published
`[surfmap] ... map=ground albedo=[...]` (1024 px, shade off) count for count as the
mix is dialed, offset only by the map's jitter and that sampling:

| wash | `--surfmap-map ground` | `terrain_hypsometry.py` |
|---|---|---|
| 0.50 (shipped) | [0.1185 0.2348 0.3605] | [0.1167 0.2336 0.3608] |
| 0.25 | [0.1178 0.2407 0.3553] | [0.1160 0.2395 0.3557] |
| 0.00 | [0.1170 0.2467 0.3501] | [0.1152 0.2454 0.3505] |

Green moves +0.0119 in the engine and +0.0118 in the bill; blue −0.0104 and −0.0103.
That is what licenses the histogram two tables above: the model is not being trusted
for its colour counts on the strength of its colour counts.

`--terrain-colour-wash W` (0..1, or -1 = the shipped 0.5) puts the same dial in the
game, so the call is a pair of eyes with a number beside it and not a table read in a terminal:

```
./osp --startship test,res/ships/racer.json,Kerbin,pad        # or Earth, any pose
./osp ... --terrain-colour-wash 0                             # the same pose unwashed
./osp ... --surfmap-log --surfmap-body Earth --surfmap-map ground --sim-press 3000,0,M
```

### The two near-field bands shared no ceiling, so low land crossed the datum (#1601, #1602, 2026-12-16)


`terrainHeightFade()` clamps a Flat sea by asking the **summed** field: map + residual
+ band. Neither near-field term was gated by the map, so with Earth's authored 250 m
residual and 400 m band both directions of the datum were open, and the clamp turned
every crossing into a sheet flat AT the waterline. Measured on 20 airfield cuts, 7168
samples (`--terrain-transect Earth,...,at=SITE`, read by `utils/terrain_audit.py`):

- 716 of 4911 land samples sat exactly at the datum — heathrow 228 of 256 (map 9..41 m,
  field 0..11.5), narita 188, beijing 149, istanbul 139 (#1602). The Flat-sea paint
  then drew them the sea's own hue: heathrow's ground band read (0.6,13.4,38.1) at an
  airport, and 14.58% of the land on those cuts was pinned.
- 96 of the 1864 samples the map puts below the datum stood above it, worst +77.5 m,
  and all 393 at-datum texels stood 30..79 m up: dry ground painted through the North
  Sea and the Baltic (#1601).

The law is one shared budget, `terrainBandHead(s, map_h) = max(0, map_h − sea_level)`,
spent in the order the terms are added. Capping each amplitude separately does not
work — two terms each at the headroom still cross — and clamping the sum manufactures
samples exactly AT the datum, which is the pin under another name. A 9 m texel owns 9 m
of band however loud the generator is; the sea floor owns nothing to lift it through
the sea.

After: 0 pinned of 4911, 0 lifted of 1864, and the inland frames are bit-identical
(nebr, alps, himalaya, tib: 0.00% of pixels — that parity is a *baseline*, and #1633's
palette raise broke it for colour while leaving the geometry claim standing: those frames
now move 0.05-60% of pixels against a pre-#1633 shot, so the number is only ever valid
against a same-palette reference). The cost is that near-field texture now
tapers to nothing on a coastal plain, which is where the low country actually is, and
Earth's strip grading moved with it. `--survey Earth --authored` re-measured the
twenty rows: four went perfectly flat (their texels sit at the datum — schiphol,
narita, changi, jfk), four calmed (heathrow 1.10 → 0.55 m of deck step), six
roughened (dubai 0.65 → 1.35, sydney 0.70 → 1.65), mean step 0.58 → 0.70 m. All still
grade inside the 4 m budget; **dubai's 0.5 m deck lost its clearance** and re-graded
to 1.0 m, the #1496 remedy. The deck plane is tangent to the single point a site's
`dir` samples, so `height_m` has to exceed the rise across the whole footprint — at
HEAD dubai's flatness was an accident of a 250 m residual slope cancelling the map's.

The ceiling also removes the accident that used to stand sea-level decks up: 8 of
Earth's 34 authored decks sit at or below the datum (heathrow, schiphol, jfk and
changi read exactly 0 m; pameungpeuk −160 m), and the uncapped residual used to raise
them 55..79 m by luck. So an authored place now says so out loud:
`surface.relief_site_floor` (Earth: 15 m) floors a site's core above the datum, ramped
by the same `terrainSiteMask` core so the pad lies flat under the deck and blends out
over the apron; `--terrain-site-floor M` dials it without re-authoring. The dead
combinations refuse the boot — a floor with no authored sites to stand on, and a
negative one. That leaves 28 samples standing above the datum on cuts the map puts
below it, and those are the authored pads, on purpose.

Corrected 2026-12-16 (#1608: `--survey Earth --authored` now prints a `--ground` row per
site, docs/survey.md). The pin readings behind "exactly 0 m / −160 m" were cuts taken
hundreds of metres OFF the pin. At the pins, Earth's 34 authored rows sample the map between
−18.1 m (wenchang) and 2103 m, with 5 at or below the datum; `pameungpeuk` reads +14.6 m
(texel 11) while the map falls to −68.0 m inside its own 3 km margin, that texel straddling a
4.4 km ocean floor. The floor's harm is smaller than this paragraph implies, and shaped
differently: its ask is absolute, so no floor stands more than 15 m above the datum anywhere,
and a deep map error buys WIDTH not height — 7 of 34 rows outcrop over half their apron ring
as a 15 m shelf (wenchang, schiphol, sriharikota, changi and jfk dry every ring sample).
Zeroing the floor takes that to 0 and puts schiphol and changi under water.

### The region law is four buckets of height, and the census says so (#1571, 2026-12-16)

Asked directly — "is the biome picture just a quantized heightmap?" — the answer is now a number
instead of an opinion. Earth, `res/systems/solar_system.json`, area-weighted share of the whole
bake (`--surfmap-map biome`, the row above):

| grid | ocean | lowlands | midlands | mountains |
|---|---|---|---|---|
| 64 | 71.5 | 27.7 | 0.7 | no column |
| 128 | 71.1 | 28.2 | 0.6 | no column |
| 256 | 71.2 | 28.0 | 0.7 | no column |
| 512 | 71.3 | 28.0 | 0.7 | 0.0 |

Two readings, neither of them about the picture:

- **The top two buckets are priced off a number the ground is not allowed to reach.**
  `biomeFromAltitude` cuts at 0.5 and 0.8 of `surface.max_height`, and that divisor is the engine's,
  not the map's — `(authoredPeak − sea_level) × 1.05`, which for Earth is 7278 m (see the #1599
  section above for how it is built). So `midlands` starts at 3639 m ASL and `mountains` at 5822 m,
  while the tallest texel the map holds is 6281 m and the peak the body can authorize is 6931 m.
  The cursor says what that costs: over Tibet (lat +28.6 lon +87.9) it reads
  `elev 4.7 km  biome midlands`, over the altiplano (lat −30.0 lon 290.0) `elev 4.4 km  biome
  midlands`. The mountain bucket holds no pixels at all at 64..256 and rounds to `0.0` at 512, so
  the tallest range a player can find sits one word below the top one. Pricing the cuts off a
  percentile of the actual elevations, or off `authoredPeak` rather than a number 5% above it, is
  what would make the words mean what players assume.
- **A height-only law now openly disagrees with the map under it.** #1599 gave land a latitude ramp,
  so a polar frame can be white while the cursor beside it says `lowlands`. That is not cosmetic:
  `SciDef::biome_specific_in` gates science payouts on the word and saves store it per experiment,
  so re-spacing the buckets moves payouts and old saves. Filed as #1607.

**The first half is fixed; the second is not.** `biomeFromAltitude` no longer reads `max_height`:
`BuildRootGeoms` walks the same golden spiral it already walked for the ceiling — now for every
solid body, mapped ones included — and cuts at p75 and p95 of the land that walk found
(`Surface::biome_mid_m` / `biome_high_m`). The spiral is area-uniform, so the cuts mean what the
area-weighted census reads, which the map's per-texel percentiles do not: an equirect texel is
`cos(lat)` of the ground. Earth at 128, before → after:

| bucket | before | after | share of the LAND after |
|---|---|---|---|
| ocean | 71.1 | 71.1 | — |
| lowlands | 28.2 | 21.5 | 74.4% |
| midlands | 0.6 | 5.9 | 20.4% |
| mountains | 0.0 | 1.5 | 5.2% |

Kerbin — procedural, so this is the sampled path rather than a map — reads 47.0 / 39.1 / 10.7 / 3.2,
the same thirds of its land. The census print stayed at 0.1 of area: the new buckets are 15x its
resolution, so the widening the paragraph above asked for was not needed to see this change, and
`1571-a` holds the row's grammar without pinning the shares. `max_height` is untouched — the
palette still wants the true ceiling, which is the whole point of the two numbers being different.
Unmeasured is now all-lowland instead of the 1.0f default's mountain; nothing classifies a body
before `AttachRoot` (#54), which until this commit the Surface Map did. Same command, both
builds, `--system res/systems/solar_system_full.json --surfmap-map biome --surfmap-body Titan`:

```
before  [surfmap] t=2.1s body="Titan" 64x32 map=biome ... biome=lowlands=100.0
after   [surfmap] t=5.7s body="Titan" 64x32 map=biome ... biome=lowlands=75.3,midlands=20.0,mountains=4.7
```

One bucket at 100% for a world whose ground had never been walked, against the thirds a p75/p95
cut of a procedural body's own land should give. `biomeLayerFor` now takes the body's `ready`
flag and refuses with `not built`, the vocabulary the banded refusal already uses, and the window
re-bakes when the root lands; `test_surfmap` pins both halves. The `before` line above was
captured by rebuilding without the fix; the refusal sentence itself has not been seen in a live
run, because with 667 deferred bodies the map sweep queues behind the root builds and by the time
it runs the body has usually attached -- which is also why the lie went unnoticed for so long. It
is the classifier that is guarded, not the timing. The latitude half of #1607 is answered below.

The census's own resolution is part of the reading: it prints 0.1 of area, so a bucket that is
genuinely almost empty and a bucket that is exactly empty look alike until the print is widened.
Any bucket change should come with that widening, or the change cannot be seen.

### The name reads the latitude the colour already paints (#1607, 2026-12-17)

`climateFromLatk()` samples the same `surface.palette_lat` ramp #1599 authored, at the ramp's own
key `latk = |sin(geographic lat)|`, and calls two of its ends by name: bright and near-colourless
is `polar`, red over green over blue is `desert`. Earth, `res/systems/solar_system.json`, the same
128 bake as the tables above — `before` is the height-only law:

| bucket | before | after |
|---|---|---|
| ocean | 71.1 | 71.1 |
| lowlands | 21.5 | 16.7 |
| midlands | 5.9 | 3.8 |
| mountains | 1.5 | 0.8 |
| desert | — | 4.1 |
| polar | — | 3.6 |

The cursor on the shipped world says what the words are for:

- `lat +75.0 lon 317.9 elev 3.0 km biome polar` — the Greenland plateau. It stands above Earth's
  p95 cut, so height alone filed it as mountains; that 0.7 of area is the whole of what the
  mountain bucket lost.
- `lat +25.0 lon 10.0 elev 670.9 m biome desert` — the Sahara, which read `lowlands`, one word with
  a beach, until this commit.
- `lat +49.3 lon 20.0 elev 1.3 km biome midlands`, and the KSC pad still reads `lowlands`: the pad
  sits at lat 28.57, just outside its own desert belt, because the ramp's tan stop has faded back to
  green by then.

The band edges are a property of the authored stops, not of degrees chosen here. Walking the ramp
with the engine's own interpolation puts `desert` at |lat| 21.2..28.3 and `polar` at |lat| ≥ 69.8.

Why the name reads the ramp rather than a second list of authored cuts, which is what #1607
suggested: a separate table of latitudes is a law that updates in one place and drifts in the
other, and `utils/terrain_hypsometry.py` already bills this same ramp for the colour. It also keeps
the words honest. A latitude-only desert band (say latk 0.30..0.52) names the Yangtze delta,
southern China and Florida `desert` for sitting at the right degrees; reading the ramp calls the
ground desert when the ramp that colours its low ground is tan, which is the disagreement #1599
created. Read that last clause closely: the law samples the ramp at full weight, while the painter
fades it out by altitude (`palette_lat_alt`, 1500 m on Earth). So the word belongs to the belt at
any height, and above that fade line a belt's word can outrun its own paint. The trade is reach: this law misses cold deserts the palette paints green (Mojave,
Patagonia), and its dry word is 7 degrees wide because the tan stop is flanked by greens. Widening
the authored stop widens the word, with no second number to touch — which is the point.

Order is a law, not a coin flip, and `test_terrain` holds it: `polar` outranks the p95 mountain cut
(an ice sheet stands above the cut and is still ice), while the rock ceiling outranks `desert` (at
5 km under a dry latitude the colour is the height ramp's, so the word is mountains). The hue cuts
themselves — 0.55 brightness with a 0.08 channel spread for ice; 0.45 red, red over green, and
0.18 red-minus-blue for dry — are pinned against hand-built stops, because they are exactly the
kind of number a palette revision breaks without anyone noticing.

A body with no ramp says nothing climatic: the law returns early when `palette_lat` is empty or its
weight is 0, so Kerbin, the Mun and every body in the frozen e2e world keep the four height words.
That constraint reaches the battery. `--res-overlay` takes one directory, so a case cannot keep the
frozen world (#1542) *and* add a ramp to it, and `utils/fixture_drift.py` bills that gap already
(`Earth: surface.palette_lat` behind the overlay). So
`e2e/fixtures/systems/1607-lat-ramp.json` is the shipped `ksp_system.json` copied verbatim with
Earth's three `palette_lat` fields moved onto Kerbin; `1607-a` pins the words appearing there — the
census gains `desert=6.3,polar=3.8`, the cursor over lat +75 reads `polar` and over lat +25 lon 300
reads `desert` — while `1571-a` pins them absent on the ramp-free Earth, which is the arm that
catches a law naming climate everywhere. Deleting the law by hand reddens `1607-a` and leaves
`1571-a` green, which is what was measured rather than assumed here.

That gap is where **#1633** lived: Earth's ice sheets stand 2-3 km, past the fade line, and the
height ramp that replaces the latitude ramp stays green until about 4.8 km, so the cursor over the
Greenland plateau read `polar` over ground the painter had coloured green. The word was the truer
of the two, so the palette got fixed rather than the law; see the next section but one.

Not decided here, and worth a look: `SciDef::biome_specific_in` gates science payouts on the word
and saves store it per experiment, so a ramped Earth now offers its four experiment families six
biome buckets instead of four. Re-spacing those payouts is a design call, not a law fix.

### Earth's sea: two thirds of the planet is one colour (#1584, 2026-12-15)

Every number here is the map's own, from `res/heightmaps/earth/earth_hm.i16`
(2700x1350 int16, -8000..6281 m), not a frame. Earth was `"ocean": "flat"` when
this was measured -- it shipped as `"mesh"` in `48c9d64c` (2026-12-19) -- so
`terrainHeightFade()` clamped relief to `sea_level`, "the clamp IS the sea", and
`terrainSurfaceColorH()` painted the result with one constant, `sea_color`. The
detail texture can only darken (`terrainShader.fs`: map at 181±23 of 255, product
0.28..0.85), so it adds mottling and no depth cue.

66.6% of Earth's texels are below the datum. `utils/sea_depths.py` prints their
distribution and prices a ramp against it:

| depth [m] | share of sea |
|---|---|
| 0..50 | 5.64% |
| 50..200 | 4.33% |
| 200..500 | 3.68% |
| 500..1000 | 2.59% |
| 1000..2000 | 5.17% |
| 2000..4000 | 32.04% |
| 4000+ | 46.55% |

Mean depth **3403 m**, median 3875 m. That distribution is why the obvious fix
fails: a band that lightens water "near the shore" touches a sliver of the world.
The first attempt
was a one-sided exponential, `sea_color * (1 + 0.6*(1-exp(-depth/shelf)))`; at
`shelf 6000` it brightened the ocean enough that the rig's sky test reclassified
the whole sea as sky (ground share 53% → 0.1%), and at `shelf 300` it moved the
frame by 0.046 luma rms — nothing.

What ships is a ramp keyed on the MAP's floor, not on `terrainRelief`, whose
procedural term is 250 m of noise on Earth. `--terrain-sea-shelf DEPTH_M`
(`surface.sea_shelf_depth`) is **one-sided** — `sea_color` at the datum, darkening
to 55% of it at `DEPTH_M` — and it is the whole look of one place, `seaColorAt()` in
`terragen.h`, which the atlas picture (`surfmap.cpp`) calls too so the two views
cannot disagree:

```cpp
const float depth = std::max(0.0f, s.sea_level - s.heightmap->sample(p));
return s.sea_color * (1.0f - 0.45f * std::clamp(depth / s.sea_shelf_depth, 0.0f, 1.0f));
```

**Why one-sided: the map's shallow end is a mask, not a bathymetry.** 70 304 texels
— 1.93% of the planet, 2.90% of its sea — sit EXACTLY at the datum. Not rounding:
3 454 connected blobs, the biggest 13 304 texels (~1 700 km across), centred on the
Kara Sea, the Barents Sea, the Yellow Sea, the Arafura Bank and the Caspian. The
source DEM floors shallow water at 0, so the file knows *that* a sea is shallow but
not how shallow. A cue bright at the datum therefore paints plateaus with hard
edges, and where a whole view falls inside one blob the frame shifts uniformly. The
shape before this one (a ramp centred on its own middle, adding spread at constant
mean) did exactly that at lon 44.05 / lat −18.48, a shoal off Madagascar: at
`shelf 7000` it moved **mean ground luma 32.9 → 47.2, +43%**, while its rms read only
0.49. The rms metric is blind to a near-uniform shift, which is how that shape
survived its own first table. Under the shipped law the same pose is a pixel-perfect
no-op.

Over all 2.43M sea texels, and `sea_color = [0, 0.18, 0.5]` (luma 0.1627):

| shelf | mean darkening | sea luma | sd | pinned at the deep end |
|---|---|---|---|---|
| 3500 | 0.79 | 0.1051 | 0.0256 | 59.7% |
| 7000 | 0.49 | 0.1271 | 0.0181 | 0.1% |
| 14000 | 0.24 | 0.1449 | 0.0091 | 0.0% |

So the cue is: open ocean darkens, shallow seas stay exactly as authored. Under the
sea's mean depth the ramp saturates and the planet just darkens; far above it the
spread collapses.

**An orbital cue, not a beach cue — and the low number is a tint, not a texture.**
The map's texel pitch is 14.8 km and a camera 120 m up sees ~40 km of water, two or
three texels. One place (lon 168.93 / lat 38.09, deep North Pacific), one hour (sun
+26.6°), one rig, `shelf 7000` against base:

| camera | rms luma | max pixel | ground luma | coarse grad |
|---|---|---|---|---|
| 120 m | 4.58 | **7** | 21.7 → 16.1 | 1.03 |
| 200 km, ocean | 5.76 | 8 | 20.7 → 16.0 | **1.17** |
| 200 km, Yellow Sea | 0.07 | 1 | 43.3 → 43.3 | 1.00 |

At 120 m the change is a darkening you cannot localize — `max pixel 7` against an rms
of 4.6, coarse-band ratio 1.03. At 200 km the coarse band gains 17%: ocean-basin
geography appearing. The third row is the mask talking: over the Yellow Sea the cue
does nothing at all, because the file has no depth to read there.

Anything wanted at the waterline needs a scale finer than the map: wave normals,
sun glitter, foam at the coast, or a water shader path of its own (#1585). Colour is
baked **per vertex**, so the cue's resolution is also the patch vertex spacing — at
200 km the tree sat at `deepest 7`.

**The cue was written and unbuilt; the key is in now.** Up to `eb508831` none of
`solar_system*.json` gave Earth a `sea_shelf_depth`, so all that measurement described
a law the game never ran, and two thirds of Earth was one swatch. Earth's ground
picture at 1024 px, dial rather than key:

| shelf | `[surfmap] map=ground albedo=` |
|---|---|
| off (what shipped for a day) | [0.1185 0.2610 0.4333] |
| 7000 (authored now) | [0.1185 0.2348 0.3605] |
| 3500 | [0.1185 0.2185 0.3153] |

Authoring 7000 takes 17% of the planet's blue, which is a look decision and not
mine to make by default. What is mine is that it be priced exactly, so
`terrain_hypsometry.py` now carries `seaColorAt()`'s ramp in its sea term
(`--shelf D`, and it picks up an authored `sea_shelf_depth` by itself). The sea
term has no jitter and reads the same map, so the agreement is not statistical:
at 7000 the bill moves green −0.0262 and blue −0.0728, the engine moves −0.0262
and −0.0728. The same change closes the hole where the bill would have kept
pricing a flat `sea_color` after anyone authored a shelf.

Two things this is NOT: it is not the height path (the clamp stays, so physics,
spawning and orbits cannot see it), and it is not a fix for the sea-floor datum being
wrong — "depth" here is map metres below 0, so the Dead Sea reads as sea (#757, #755).
The height-side twin, where an ungated near-field band lifts seabeds *through* the
plane, was #1581 — closed 2026-12-16 as superseded by #1601: `58c8c710` shares one
`mapHeadroom` ceiling across the near-field bands, which zeroes them at or below the
datum, and #1598 (`b6774b4b`) then deleted the redundant second gate.

### What the sea's texture actually is, and the glint dial (#1585, 2026-12-15)

caveat: 2026-12-23 audit -- this section measures the 2026-12-15 two-path regime.
`204eb350` (2026-12-22, #1585's own fix) deleted the 128x128 ocean shell mesh: the
sea is now solved per-pixel on one screen quad (`oceanShader.fs`), and Earth has
shipped `"mesh"` since `48c9d64c` (2026-12-19)). Every "shell" claim and the "flip Earth to mesh" breakage
below are historical. What remains: the quad path and the Flat path in
`terrainShader.fs`, both including `common/water.glsl`; the glint-lobe split (#1594,
the quad's `mix(512, 24, unres)` against the Flat path's pow-256) and the float
precision limits (#1596) survive the switch.

Flip Earth to `"ocean": "mesh"` and two things break at once, so it is not a data
edit: the shell is not drawn below ~5 km (rms against `--no-ocean`: 0.0014 at 40 m,
**exactly 0.0000** at 100 m, then 39.3 at 5 km), and the flat-sea clamp that makes
the datum real goes away, so 4 km of seabed becomes terrain and the palette paints it
dry-land tan — blue-dominant pixels in the lower frame fall from 100% to 0.1%. Kerbin
(600 km, also a mesh sea) shows the shell fine at 40 m, so the shell fault is
scale-dependent. `#1585` carries the measurements.

What the flat path has instead, measured with `--terrain-texture 0` (both carriers
off) against shipped, at mid-Pacific, camera 3° below horizontal:

| camera | fine band shipped | fine band, texture off | ratio |
|---|---|---|---|
| 2 m | 0.078 | 0.010 | 8.1x |
| 40 m | 0.301 | 0.006 | 47.8x |
| 400 m | 0.219 | 0.009 | 24.5x |
| 2000 m | 0.116 | 0.020 | 5.9x |

So **Earth's ocean is painted with the dirt texture**: the shared `terrain_detail.png`
triplanar layer at a soil scale (512 m tile, 4-256 m mottling) is the only thing
between it and a flat fill. The luma sd barely moves (3.83 vs 3.58 at 40 m), which
says the albedo darkening contributes little and the *detail normal* is what the eye
reads.

`--terrain-water GLINT [WAVE]` (d3b879bf) puts oceanShader.fs's look on the path
Earth uses, per fragment, both then defaulting to 0 — an authored pair now, see
below. The mask is a radius test on `bodyPos0` against `seaLevelRadius()`: a Flat
sea sits exactly on the datum. The wave law itself is now shared —
`res/shaders/common/water.glsl`, included by the shell and the flat path alike —
because two copies of three sines drift.

The mask's cost was first priced off the wrong quantity. The map says 0.004% of
Earth's land sits within 2 m of the datum, but the mask runs on the **rendered**
surface, which carries `detail_amplitude` (250 m on Earth), and the game's own
`--terrain-transect Earth,2,20000` puts **0.083% of samples** in 0 < asl ≤ 2 m — 20×
more, which is ~423 000 km², a ~2 km band along every coastline. There, dry sand
gets animated wave normals and a glint. A mask with no false positives needs a bit
baked per vertex (4 bytes per terrain vertex, forever) or a per-patch flag. 2 m is
not sloppiness: `up0` is a float32 position and Earth's radius rounds at 0.5 m ULP,
so a tighter test loses real sea. The band became live when the shimmer shipped
(below), and is now `#1592`.

The glint nearly produced a false negative. On the whole existing sea corpus (sun
+39.5°, camera −3°) GLINT 0, 0.6 and 2.0 are **pixel-identical**: a flat sea mirrors
a sun at elevation *e* only to a camera at −*e*. At the geometry where it must appear
(sun +8.3°, camera −8.3°, azimuth 238.8° = the sun's bearing from the place):

| variant | mean | sd | p99 | px > 150 | clipped |
|---|---|---|---|---|---|
| base | 7.8 | 2.10 | 9.2 | 0.000% | 0 |
| wave 0.1 only | 10.5 | 2.92 | 13.7 | 0.000% | 0 |
| glint 0.3 + wave | 11.4 | 8.93 | 64.5 | 0.000% | 0 |
| glint 0.6 + wave | 13.2 | 17.12 | 118.2 | 0.219% | 0 |
| glint 1.0 + wave | 15.6 | 28.18 | 187.9 | 1.597% | 0.001% |
| glint 1.5 + wave | 21.4 | 43.07 | 255.0 | 3.541% | 1.693% |

Usable band 0.3–1.0; 1.5 blows the sun path out. Waves alone are scale-independent:
fine band ×1.30 at 40 m, ×2.04 at 400 m. (Those wave rows quote a dial that had no
unit — see below.)

**The wave dial had no unit, and the two sea paths had drifted anyway (#1590).** The
flat path multiplied the shared field by the raw dial; the ocean shell multiplied it
by 0.040. The field's own |wn| rms is 0.865, so one dial value meant two different
seas, and `wave 0.8` — a value this section used — was a **34 degree** normal field.
That is not weather, it is the sea going dark: ground luma 216.5 → 153.6 at 2 km over
the Atlantic, 21.7 → 16.6 at 120 m, while the fine band went up 4-42×. `waveField` is
now normalized to unit slope rms and the flat dial reads **slope, with 1.0 = the
shell's authored 0.035**, so one number drives both paths. Old dial X is new X × 24.7;
re-measured at mid-Pacific, new dial 2.47 reproduces this section's `wave 0.1` rows to
8% (fine ×1.305 at 40 m against ×1.30, ×2.173 at 400 m against ×2.04) with ground luma
moved by 0.5 rather than 24.

`waveFade` had the same class of shortcut: it took a **camera distance** (fade across
20..80 km) because that was the handy quantity, while the aliasing rule it stands for
is about a **pixel** — at 2 km a pixel is 4 m straight down and 300 m at the horizon,
so one distance window flattened sea the camera could still resolve and kept waves
where a pixel already averages them. That is the "no dial value fits both" report. It
now takes `length(fwidth(bodyPos0))` and fades across 100..300 m against the 203 m
shortest swell. At a matched slope that removes 22-27% of the fine band at 120 m and
2 km — the aliased far field — and leaves the near field alone.

**The rig lesson, and it generalises past water:** an appearance claim must name the
star's elevation *and* the camera's elevation. `--sun-place` only REPORTS the first —
it does not place the star, and the lever is the clock, which the rig advances by a
quarter of the body's rotation (read from the system JSON, since an authored guess put
every Kerbin sea shot at night). The second decides whether the effect under test can
exist in the frame at all. A pair that is pixel-identical is not always evidence that a
dial does nothing — check what geometry the dial needs.

**The sea's shimmer is authored data now, and it has three bands (#1585, 2026-12-15).**
`surface.sea_glint` and `surface.sea_waves` sit beside `sea_color` in the body JSON,
validated to `[0, 10]` (10 is ~0.35 m/m, past a storm sea), refused on a body with no
sea, and read by **both** renderers: the flat path as `waterParams`, and the shell,
which until now hardcoded its own 0.035 and 3.0 and now takes a `seaParams` uniform.
`--terrain-water GLINT [WAVE]` overrides every body; absent WAVE keeps the authored
one, and a 0 turns that half off. Earth authors `0.3 / 1.0`.

Why 0.3 and not 1.0: the mirror band only exists at the sun's **azimuth** as well as
its elevation. Sweeping az 0/90/180/270 at a fixed sun (+26.6 deg) and camera (−26 deg,
400 m), az 0, 90 and 270 are pixel-identical to glint 0; az 180 is the sun's bearing and
there glint 1.0 moves a pixel by 232 of 255 — clipping — while 0.3 peaks at 73 with the
fine band still ×1.66. A corpus that does not aim at the bearing reports every glint
value as 1.000.

`waveField` alone stops at 153 m — a band is a product of two sinusoids, so its
spectrum sits on the **diagonal** wavevector, and `sqrt(0.031²+0.027²)` gives 153 m,
not the 203 m its axis constants read as. Either way a camera tens of metres up has
nothing shorter than a long slow undulation. `waveChop` (~34-37 m, half the swell's
slope) and `waveRipple` (~4.6-5.5 m, half the chop's) fill it. Each band fades on its
own `length(fwidth(bodyPos0))` window that **opens at half its diagonal wavelength** —
the pixel where it would alias — and closes near 2×: 76-300 m, 17-60 m, 2.3-8 m. That
anchoring is the fix for the windows #1590 first shipped (100/21/3), which each started
~1.3-1.5× past their own Nyquist and so let a little aliased texture through; re-run
after tightening, the fine band at 400 m fell ×1.98 → ×1.91. All three are unit-rms, so
the dial is still the slope; a close camera, where all three are live, gets up to
1.15× the asked slope in total (`sqrt(1+0.25+0.0625)`, not 1.75).

Shipped look against the previous shipped look, mid-Pacific, camera −3 deg, dial at
the authored 0.3/1.0, `utils/terrain_look.py`:

| camera | fine | mid | coarse | ground luma | ground share |
|---|---|---|---|---|---|
| 2 m | ×1.14 | ×1.07 | ×1.01 | 18.1 → 17.8 | 54.3 → 54.3 |
| 40 m | ×1.28 | ×1.22 | ×1.03 | 19.8 → 19.6 | 53.6 → 53.6 |
| 400 m | ×1.91 | ×1.80 | ×1.02 | 26.9 → 26.9 | 46.4 → 46.3 |

More texture at every altitude, brightness and framing unmoved — which is the shape
the #1590 unit bug made impossible to reach, since every earlier attempt to raise the
wave gain read as the sea going dark instead.

The gate that would have made it read as dirt: gating `terrain_detail.png` off water
(`mix(... * (1.0 - water))`) was tried and measured, and **reverted**: with all three
wave bands live it still takes the fine band to ×0.42 at 2 m and ×0.54 at 40 m,
because 6 m is coarser than a 0.25 m dirt texel. See `#1593` for what a close sea
needs instead. And with the dial shipping, the mask's 2 m band is no longer a debug
cost: `#1592`.

**Two things the shared pair does NOT unify.** The glint: the shell multiplies its
`pow(dot(N,H), 512)` lobe by 3.0, the flat path its `pow(dot(Nd,Hs), 256)` by 1.0, so
`sea_glint = 1` is ~3× brighter and about twice as wide on the shell — and Earth's 0.3
was measured on the flat path. The waves agree at 1.0; the glint is a per-path number
until someone picks one lobe (`#1594`). And the shell's look moved with these bands —
Kerbin authors neither key, so it keeps 0.035/3.0 but gained chop and ripple — while
**no rig here can frame the shell at all**: at every Kerbin ocean pose the rig can find,
`--no-ocean` leaves the frame pixel-identical (0.00% of pixels), and case 149 only reads
the atlas fact that a shell was built. So the mesh-sea path's appearance is unverified,
now and in principle (`#1595`).

**The shell does draw; the rig could not point at it (#1595, resolved same day).**
At Kerbin — the one shipped body with a Mesh sea — `--no-ocean` moves **39-48% of the
frame at 20 m, 100 m, 400 m and 2 km above the datum**, so #1494's "the shell disappears
when the camera is near it" is Earth's tessellation sag, not a draw gate that also
afflicts a 600 km body. Two rig traps made that invisible, and both are now fixed in
`utils/terrain_look.py`:

* `--free-cam-llh LON LAT CLEAR` measures CLEAR above the **terrain**, so every coast
  pose the `sites` command offers (samples a few metres off the datum) parks the camera
  *inside* the water with the shell behind it: `--no-ocean` then reads 0.00% and the
  path looks dead. A shell pose needs `clear = target_asl − bed_asl`, with `bed_asl`
  from the transect. Kerbin's deep water — −1049 m at lon 85.14, lat 0, found by
  `--terrain-transect Kerbin,4000000,8000` — is at a longitude no transect pick offered.
* The night retry stepped a quarter of the pose's authored `day`; an authored 10800
  against Kerbin's real 21555 s rotation spanned 135°, so every Kerbin sea frame came
  back at sun −35.9°…−5.9° and was **still scored**. The period is now read from the
  system JSON, and a pose that stays dark prints `NIGHT -- measures nothing` in the
  table instead of a plausible-looking row (`clock_*.json` beside each PNG).

Measured once the pose was lit (sun +35.5°, Kerbin, 20/100/400 m above the datum), the
three bands moved the shell's shipped look too, which the commit only claimed for Earth:
fine band **×1.66 at all three heights**, mid ×1.47 / ×1.38 / ×1.08, ground luma
162.2 → 162.3. Kerbin's sea gained texture; nobody had to look, because no bed scores it.

**Where the wave phase itself runs out of precision.** `bodyPos0` is float32 absolute
body metres, so on Earth its ULP is 0.5 m: `waveRipple`'s `k = 1.1` quantizes its phase
at ~0.55 m, ~8 steps per 4.6 m wavelength — fine at the 2.3-8 m window, one body-radius
of scale from being an artifact. `waterTime` is `(float)time`, and at t ≈ 8.4e6 s (97
days of sim, routine with `--time-accel`) its ULP is 1 s, which is 4.5 rad of ripple
phase: the sea stops flowing and teleports. Both predate this change; the bands make
them load-bearing (`#1596`).

### The ground goes black before the sky does (dusk, #1589)

One flat site on Earth (lon 70.40 / lat 44.10, 30 m AGL, looking at the horizon),
swept across sunrise with the rig at `--min-sun -40 --min-lit 0`. **This table is the
law before #1589**; the current binary reproduces it with `--terrain-dusk 0`, and its
own numbers are the `split` table further down. Ground luma is the lower band; the
gain columns are `--terrain-skylight`:

| sun elev | sky above horizon | ground, the law | ground 0.2 | ground 0.5 |
|---|---|---|---|---|
| −7.8° | 45.5 | **0.00** | 0.00 | 0.00 |
| −4.5° | 53.1 | **0.00** | 0.00 | 1.00 |
| −3.0° | 57.8 | 0.93 | 1.01 | 3.01 |
| +0.1° | 88.6 | 2.20 | 3.67 | 7.28 |
| +4.5° | 186.7 | 10.00 | 12.89 | 21.61 |
| +9.8° | 216.9 | 20.10 | 24.43 | 38.72 |

Two facts, and the second is the one that bites. Once the star is down, skylight is
the ground's only light, and Earth's gain is `0.35*(1-exp(-tau))` = **0.094**, so
with `diffuse` at zero the surface sits at a few tenths of a percent. And below about
**−4.5° that is under 1/255**: the ground is exactly `#000000` with sd 0, every
feature quantized away, leaving a black plane under a bright blue dome with a hard
line between them. That is the "ground renders black" frame, and it is not a missing
draw — the terrain is there, it just has nothing to show.

The dial prices a fix and argues against itself: at gain 0.5 the dusk ground reads
3.0 at −3°, but the day ground goes 20.1 → 38.7 and ground/sky at +9.8° goes 9.3% →
17.9%. Buying dusk with daylight is the wrong trade, which points at **camera
exposure** rather than the light budget: the dome and the ground sit two orders of
magnitude apart at −3° and an 8-bit sink cannot carry that at either end.

The rig is blind to this band by default. `--min-sun 3` and `--min-lit 40` reject
every pose in it, so no appearance measurement this project has taken has looked at
dusk at all. It is blind in a second way too, which is worse because it is silent:
the sky test is `(b <= r+20) | (b < 90)`, and a dusk frame fails it either way —
toward the sun the dome measures RGB 53.5/42.9/39.5, so the first clause files it as
ground, and away from the sun it is dark enough for `b < 90` to do it. So `gnd%` and
`luma` in `table` count the dusk SKY as ground, and that band cannot be measured
through the colour test at all.

**The law was the gap, not the gain (#1589, 2026-12-16).** The two shaders gate
daylight differently. `atmosphereShader.fs` carries a glow term down to
`sunAlt` −0.25 (14° under the horizon) — that is the dusk sky the eye reads — while
the ground's `twi` ramp closes at `skyParams.y`, and Earth's is 0.128, i.e. 7°. So
the dome still had light and the ground had been switched off. `skyParams.z`
(`kDuskGain` = 1.0, `--terrain-dusk`) now mixes the ground's skylight toward the day
level across that window:

```glsl
float duskGate = domeGlow(sunAlt) * (1.0 - skyDay(sunAlt));
twi = mix(twi, 1.0, duskGate * skyParams.z);
```

Both factors are the dome's: the second is the complement of its `skyDay` ramp and
the first is its glow ramp — minus the dome's view term (`glow = dot(sunDir,V)²`,
squared), because this is an ambient and not a reflection. That asymmetry is real
and the west-facing row below is where it shows. Writing them as literals was the
follow-up bug: four programs spelled the day gate four ways, and the fill copied
two of them by hand, so any retune of the dome would drift the ground again — which
is how #1589 arrived in the first place. They are `res/shaders/common/daylight.glsl`
now (#1624), called by the dome, the haze and this fill; the cloud deck passes its
own wider window `(0.1, 0.25)` to `skyRamp()` because a cloud top clears the horizon
before the ground beneath it does. Verified as a pure refactor: the four
`--look-hist` poses (dusk, two day, and one at 9 km where the deck fills the lower
band) print byte-identical rows before and after. `mix` toward 1 is also the cap: the
gate's own peak is 0.4138 (at 0.6° *below* the horizon), so `GAIN` = 1 lifts a dusk
ground 41% of the way to the noon level and no further, and the window is shut past
+12.7°, where the term is a no-op. That 0.4138 is why the dial's range is (-1, 1]:
the previous `twi + (1 - twi)*gate*gain` spelling only broke past `gain` 2.42 —
1/0.4138 — where a dusk ground started carrying more skylight than a noon one, and
went non-monotone before that, darkening as the sun rose.

Measured with the new `split` arm, which splits sky from ground by FRAME ROW instead
of by colour (one site, 30 m AGL, `dk*_E` facing east and `dk*_W` west, corpus
`tmp/appear/poses_dusk19.json`; every column is off → shipped):

| sun elev | sky | ground | ground sd | ground >0 | ground/sky |
|---|---|---|---|---|---|
| −12.7° | 29.5 | 0.00 → **0.00** | 0.00 | 0.0% → 0.0% | 0.0% |
| −6.1° E | 45.7 | 0.00 → 2.00 | 0.00 | 0.0% → 100% | 0.0% → 4.4% |
| −6.1° W | 9.6 | 0.00 → 2.00 | 0.00 | 0.0% → 100% | 0.0% → 20.8% |
| −3.0° | 55.0 | 0.27 → 2.57 | 0.47 → 0.51 | 26.5% → 100% | 0.5% → 4.7% |
| +0.1° | 86.0 | 2.09 → 3.74 | 1.18 → 0.98 | 100% | 2.4% → 4.4% |
| +3.1° | 149.9 | 6.68 → 7.82 | 1.51 → 1.57 | 100% | 4.5% → 5.2% |
| +5.9° | 208.7 | 11.74 → 12.17 | 1.33 → 1.35 | 100% | 5.6% → 5.8% |
| +8.5° | 215.1 | 16.18 → 16.35 | 1.42 → 1.40 | 100% | 7.5% → 7.6% |
| **+15.4°** | 209.1 | 25.78 → 25.78 | 1.10 | 100% | 12.3% (identical) |
| **+19.3°** | 177.2 | 30.98 → 30.98 | 1.22 | 100% | 17.5% (identical) |

What that buys, and what it does not. The black plane is gone from about −7° up: at
−6.1° the ground band goes from 0.0% of pixels above `#000000` to 100%, and
ground/sky at −3° goes 0.5% → 4.7% against 12.3% at +15.4°, so the ratio is at least
the same order of magnitude as day. It is not structure: at −6.1° the whole band is
the single value 2, sd 0.00, because the fill is a level and not a light with a
direction — the detail texture's 0.28..0.85 spread lands across ~0.003 of radiance,
inside one 1/255 step. And at −12.7° the ground is still exactly zero: a mix capped
at the day level cannot lift that far in 8 bits, which is the exposure half of #1589
and is untouched. Past +12.7° the two day controls are identical to the byte; in the
+3°..+9° band, where the fill's *relative* effect is largest and which the first
corpus never shot, the ground lifts 1-17%.

Only Earth was shot, and the law is body-dependent through
`skyParams.y = 0.05 + 0.25·min(tau,1)`. `tmp/dusk_law.py` mirrors the two shaders so
the unshot bodies can still be bounded: on a thin-air world (Mars, tau ≈ 0.003,
y ≈ 0.05) the multiplier on `twi` is enormous but the ambient is
`skyParams.x · twi` with `skyParams.x` = 0.001, so nothing visible moves; on a body
with tau ≥ 1 (Venus, y = 0.30) the ground's ramp was never closed at −6° (`twi`
0.245) and the fill takes it to 0.462 — a 1.9× brighter dusk ground, unmeasured. A
rim-only body (`atmosphere.physical()` false) gets `skyParams = 0` and keeps the
black plane whole.

```
python3 utils/terrain_look.py run --poses tmp/appear/poses_dusk19.json \
    --system res/systems/solar_system.json --variant off --frames 240 \
    --min-sun=-40 --min-lit 0 --flag terrain-dusk=0
python3 utils/terrain_look.py run --poses tmp/appear/poses_dusk19.json \
    --system res/systems/solar_system.json --variant law --frames 240 \
    --min-sun=-40 --min-lit 0
python3 utils/terrain_look.py split --poses tmp/appear/poses_dusk19.json \
    --base off --vs law
```

### The leaf cap was a cost argument, and the cost turned out small (#1568, 2026-12-17)

The shipped leaf depth went from `[8,12]` to `[8,14]` — the value the law's own formula gives a
600 km body. Bullet did not follow: `terrainColliderDepthLaw` holds the collision level at 12
by name, so this is a mesh change only. At a Kerbin pad the row reads `patches=898 deepest=14
max_depth=14 collider=12 collision=84`, against `754 … collider=12 collision=84` before.

The scoreboard is the audit's pilot table (`--terrain-transect Kerbin,4,len=2000,step=0.02,
sites=4` + `utils/terrain_audit.py`), which bills mesh against the field the ground actually has:

| camera | field | mesh renders at cap 12 | at 14 | at 16 |
|---|---|---|---|---|
| 100 m | 2.46 m | 1.16 m (soft) | 2.67 m (visible) | 2.86 m |
| 10 m | 0.91 m | 0.00 m (nothing) | 0.00 m | 0.65 m |

Cost at a camera parked over the KSC pad — `--width 1920 --height 1080 --terrain-px 512 --perf
--perf-interval 0.5 --time-accel 1 --timeout 12`, windows at t ≥ 3 s only (the startup window is
190-220 ms at every cap and says nothing). The flags are part of the number: draws scale with the
px budget, and a default-size window printed 394/475 for the same pair of caps.

| camera | cap | patches | draws/frame | work ms | paint ms | worst frame ms |
|---|---|---|---|---|---|---|
| 100 m | 12 / 14 / 16 | 754 / 890 / 974 | 649 / 734 / 775 | 1.82 / 1.95 / 2.04 | 0.54 / 0.57 / 0.62 | 10.8 / 14.0 / 11.4 |
| 20 m | 12 / 14 / 16 | 754 / 890 / 1026 | 646 / 733 / 826 | 1.87 / 1.99 / 2.10 | 0.55 / 0.56 / 0.57 | 9.9 / 17.0 / 10.8 |

Two levels costs +136 patches, +85 draws and +0.13 ms of work at a 100 m camera. The worst-frame
column is not a cap signal: at the 20 m camera, three runs each read 16.9 / 10.5 / 19.0 ms at cap
12 and 10.3 / 17.2 / 10.7 ms at cap 14, every one of them a window in the first ~2.5 s while the
tree is still building. Steady windows never went over budget at either cap.

**The deeper mesh and the ground share one builder.** At `--terrain-px 128` (the fine end, async,
24 s): cap 12 leaves `patches=5998 collision=708`; cap 14 leaves `5970 … collision=564`. Same
tree size, 20% fewer collider patches built by the same sim instant — the near leaves outrank the
collider frontier on the single worker. The collider *level* is frozen; the collider *frontier*
is not.

What it does **not** buy: Earth's near band. At cap 16 Earth's mesh renders 0.03 m of a 0.05 m
field at 100 m — the cell stopped being the limit, the *field* is, which is what #1566/#1574
author. Deepening Earth is cost without payoff. And Kerbin at 10 m still wants 16: its 0.2-1.8 m
field sits under cap 14's 1.88-2.41 m cell.

Blast radius measured rather than guessed: 19 cases that quote a depth or a patch count, run
against the new law and, as a control, against the old. Three moved, all depth literals
(`render/1569-a`, `render/1573-a`, `render/1576-b`); `render/1576-a` — a deeper visual mesh does
not move the ground — stayed green at the new cap, which is the check that the collider level
genuinely did not follow (that bed pinned the 12 clamp, and went away with it). The cap raise also left the frontier disagreement of `flight/1262-a`
untouched, which is what "only the mesh got finer" should mean for physics.

### The latitude colour faded out before the ice it describes (#1633, 2026-12-17)

`--ground-colour Earth,-42,73` is the sentence the bug is written in. The Greenland plateau
stands **3031 m** ASL there, the cursor has called it `polar` since #1607, and the painter
answered:

```
[gcol] Earth lon -42 lat 73 asl 3030.9 ground latk 0.956 painted 0.330,0.368,0.266
       height 0.330,0.368,0.266 lat 0.608,0.630,0.608 latw 0.000 fade 1500 tt 0.415
```

`latw 0.000`: the latitude ramp contributes nothing at that height, because its fade line was a
flat 1500 m (authored in #1599 to keep rock and snow the height ramp's). Above the line the
height ramp rules, and Earth's stays green to roughly the 3.7 km its 0.60 stop sits at. So every
polar upland — the ice sheets above all — was named by latitude and coloured by height. #1607 read
the same ramp at full weight when it named the ground, which is what made the disagreement a fact
rather than merely ugly.

The fix is a third authored number, not a new law. `surface.palette_lat_alt_polar` says where the
fade line stands at \|lat\| 90:

```
fade(latk) = palette_lat_alt + (palette_lat_alt_polar - palette_lat_alt) * latk^4
```

Earth authors 1500 and 8000. Measured `max_height` there is 7278 m, so at the poles the line stands
above the tallest ground the noise produces: an ice sheet cannot outrun the colour that describes
it. The exponent is the argument. A square put the line at 4750 m for \|lat\| 45, which let a
3.4 km Alpine slope take the latitude ramp's temperate green at `latw` 0.227 — that is not what
lives at 3.4 km in the Alps, and #1599's whole promise was that mountains keep their own paint.
The fourth power keeps both ends: the polar line reaches 6936 m while the temperate one only gets
to 3125 m. Measured with the probe, authored values:

| point | fade | latw | painted |
| --- | --- | --- | --- |
| Greenland, \|lat\| 73, ground (3031 m) | 1500 → **6936** | 0.000 → **0.450** | 0.330,0.368,0.266 → **0.456,0.486,0.420** |
| Patagonia, \|lat\| 50, 2 km | 1500 → 3738 | 0.000 → 0.372 | green → the ramp's grey-green |
| Alps, \|lat\| 45, 3.4 km | 1500 → 3125 | 0.000 → 0.000 | untouched |
| Himalaya test, \|lat\| 27.9, 5 km | 1500 → 1812 | 0.000 → 0.000 | untouched |
| Sahara plateau, \|lat\| 24, 2 km | 1500 → 1678 | 0.000 → 0.000 | **still the height ramp's green** (until #1634 floored the line: 0.257, below) |

That last row is the half of #1633 this does not fix, and it is a shape limit rather than an
oversight: one fade line per body cannot be high where the latitude says *ice* and low where it
says *rock*, so a dry plateau at 2 km keeps the height ramp's colour. How pale a pole should look
is a call on the stops — the authored ramp goes grey at stop 0.96 (\|lat\| 73.7) and white only at
90 — and `--terrain-pal-lat 0.8 1500 0` puts the shipped world back exactly as it was, one keypress
away.

The colour bill (`utils/terrain_hypsometry.py`, which had to gain the same law or start describing
a world the engine does not paint) sizes the look change on Earth's own heightmap:

| fade line | land colours | biggest | entropy | rms | land mean rgb |
| --- | --- | --- | --- | --- | --- |
| flat 1500 | 54 | 19.72% | 4.07 | 0.1462 | 0.349, 0.419, 0.301 |
| raised to 8000 | 53 | 15.87% | 4.30 | 0.1725 | 0.421, 0.483, 0.384 |
One fewer colour, and the biggest lets go of 3.9 points of the land; entropy up 0.23 bits and every
channel up about 0.07. That is not a small repaint, and it is why #1599's quoted parity — alps and
himalaya bit-identical, 0.00% of pixels — is now labelled as measured on the flat line: the raised
line moves ground between 1.5 km and fade(\|lat\|) in the temperate band, deliberately.

#1634 has since floored that line at the body's biome cut, which lifts every latitude below |lat| 43: the shipped arm now bills 54 colours / 15.92% / 4.39 bits, and the Sahara row of the table above is no longer green (`latw` 0.000 → 0.257). The flat-line and no-ramp arms move too, so the look numbers quoted for them are baselines against their own day.

Three refusals guard the field, and all three run on the **resolved** numbers, after
`--terrain-pal-lat` lands, so the dial cannot create what a body file is refused for: a polar line
with no stops, a polar line where `palette_lat_alt` left the line undrawn, and a polar value *below*
`palette_lat_alt`, which would make the line fall while every word about it says it rises.

### The biome word and the ground colour were allowed to disagree (#1634, 2026-12-17)

`--ground-colour Earth,15,24,2000` — a point in the Sahara belt at 2 km — answered:

```
latk 0.407 painted 0.260,0.349,0.224 height 0.260,0.349,0.224 lat 0.593,0.539,0.347
latw 0.000 fade 1678 tt 0.276 biome desert
```

The cursor over that ground says **desert** and the ground is painted the height ramp's
grass. Not a look argument: two laws of the same body naming the same ground. The fade line
under the latitude ramp was authored at 1500 m and rose with |lat| for #1633, so it stood
1678 m in the Hadley belt, while `biomeFromAltitude` keeps calling a point desert until
`biome_high_m` — measured 2948 m on Earth, the p95 of the land the root walk samples.

The fix is not a fourth authored number. The biome law already owns the height at which it
stops naming a climate for this ground, so the painter floors its fade line there:

```cpp
// paletteLatWeight(): the line climbs as latk^4, then takes the floor
const float top = std::max(rise, paletteLatFloorM(s, latk));

// paletteLatFloorM(), defined beside the biome law it reads
if(s.palette_lat_floor >= 0.0f) { return s.palette_lat_floor; }   // pinned; 0 = none
if(climateFromLatk(latk, s) == Biome::Polar) { return s.max_height; }
return s.biome_high_m;
```

Below the floor the word and the colour are the same claim; above it the buckets say
`mountains` and the height ramp keeps its hands off — with one exception the pairing itself
exposed. `polar` is the bucket with **no ceiling**: the buckets call ground ice at any height,
so a cut is not enough there. A body whose author leaves the pole flat
(`--terrain-pal-lat 0.8 1500 1500`, no rise toward the pole) printed `polar` over the height
ramp's rock at 3 km — `latw 0.000 fade 2948` — until the floor was made to read the climate
law too: at an ice latitude it is `max_height`, not the cut. Measured on the shipped world
(the |lat| 73 row moves because the ice floor, 7278 m, stands over that rise's 6936 m):

| point | fade before → after | `latw` before → after | word |
|-------|--------------------:|----------------------:|------|
| Sahara belt, lon 15 lat 24, 2 km | 1678 → 2948 | 0.000 → **0.257** | desert |
| Ethiopian highlands, lat 9, 2.2 km | 1504 → 2948 | 0.000 → **0.203** | midlands |
| Himalaya, lon 88 lat 28, 5 km | 1816 → 2948 | 0.000 → 0.000 | mountains |
| Greenland plateau, lat 73, 3 km | 6936 → **7278** | 0.454 → **0.470** | polar |

The mountain promise is untouched because the cut is 2948 m: the 5 km row and the Alps'
3.4 km slopes (`rise` 3125 m there) stay above it, and neither latitude reads ice.

`utils/terrain_hypsometry.py` prints the census now, cos-weighted over the heightmap, under
its colour bill (`--check` runs it in `make test`):

> painter / biome agreement: under the shipped floor the height ramp paints 2.74% of the land
> alone and 0.00% of that under a climate word — that second figure is 0 because the floor
> makes it so. Dial the floor out and it is 5.13% and 1.01%, which is the price of the rule;
> dialling it in recolours 5.56% of the land by a mean 0.084 rgb (median 0.080, worst 0.161).

The 0.00% is a theorem of the law, not a measurement; what is measured is the 1.01% that comes
back when the floor goes, and that is the number to watch. The lie was land a climate word
covers where the two ramps sit more than 0.15 rgb apart, and half of it was the dry belt.
Colour variety goes slightly *up*: 53 colours / biggest 15.87% / 4.30 bits → 54 / 15.92% /
4.39 bits.

Two honest caveats. The heightmap census puts the p95 at 3037 m and the engine's root walk
at 2948 m — different samplers of the same law, and the bill above uses the census. A body
whose root walk finds fewer than 32 land samples has no cut at all, and the buckets then call
everything `lowlands` at every height while the painter's floor is a no-op: a near-all-sea
body with a latitude ramp still labels a 3 km islet by a climate it is not painted with. And
whether a tinted desert *looks* right is unjudged: all 19 Earth-facing render beds — the
nine golden ones and ten more — pass, and `--terrain-pal-floor 0` is the one-dial arm back:

```
./osp --system res/systems/solar_system.json \
      --startship test,res/ships/racer.json,Earth,flying-cruise,lat=24,lon=15,alt=2000
# and the same line with --terrain-pal-floor 0
```

cruises 2 km over the Sahara belt the row above names — grass on one arm, tan on the
other.

Why the obvious alternative was not taken: drive the rise off what the ramp *says* (polar or
dry) instead of off the cut, and the rise follows latitude, so it cannot separate a dry
plateau from a dry latitude. At |lat| 28 the ramp itself passes the biome law's dry test —
0.513,0.508,0.307 — and |lat| 28 is where the Himalaya stands: that arm puts the ramp's tan
0.30 of the way into a 5 km peak, which is the promise #1599 pinned and the row above keeps
at 0.000. The cut is the number that splits the two cases, because it is a height.



### The drawn mesh had no colour witness (#1638, 2026-12-17)

Every colour probe in this file reads the analytic painter: `terrainSurfaceColorH()` at a
direction you name. None of them read the mesh. A patch's vertex colours are uploaded to the
GPU inside `GeoPatch`'s constructor and gone, so when #1634 handed the root bake the measured
biome cut (`tp.surface.biome_high_m = bhigh`, terrain.h) the only evidence that the line
mattered was an eyeball: delete it and every analytic probe, the colour bill and all 19
Earth-facing render beds stay green while the six root patches are painted with a cut of 0.

What closes it is 12 bytes per patch. `gridColourMean()` (terragen.h) is the mean vertex rgb of
a `GridGeom`; `GeoPatch` keeps it as `baked_mean` while it bakes, and `rebuildGeom()` runs the
same pure math again from the body's params as they stand today, with no GL. Same order, same
accumulation, so the two digests agree to the last bit *unless* a bake saw params the body no
longer publishes. `--ground-mesh BODY,LON,LAT[,LEVELS]` walks the column under one point and
prints both, plus the nearest vertex against the law at the point (Earth, live `res/`, lon 15
lat 24):

| depth | patch width | nearest vertex | `law_d` [rgb] |
|------:|------------:|---------------:|--------------:|
| 1 | 7357 km | 98.0 km | 0.011 |
| 2 | 4368 km | 39.7 km | 0.003 |
| 4 | 1169 km | 12.0 km | 0.016 |
| 7 | 149.3 km | 1.85 km | 0.000 |

The offset shrinks with depth; `law_d` does not, and that is not a bug. A vertex keeps its
**full-height** colour while its relief is band-limited -- `buildGridGeom` paints from
`terrainHeight()` and displaces by `terrainHeightFade()` -- and its colour jitter uses the
depth's `jitter_scale`, while the probe's `law` uses the full radius. So `law_d` bills
sampling *plus* that jitter mismatch: at d=4 the sampled vertex happens to stand on ground
whose colour differs from the point's more than d=1's does. Read it as "how far the drawn
colour can be from the law here at this detail", not as something that converges.

The witness bites (`render/1638-a`, fixture `1607-lat-ramp.json`, lon 0 lat 25):

- delete `tp.surface.biome_high_m = bhigh;` from `BuildRootGeoms` and the d=1 row prints
  `bake_d 0.002387` while d=2..7 print 0.000000 -- an unbaked root under correctly painted
  children, which is the shape of the bug. The same deletion on the live Earth world reads
  `bake_d 0.004125` at d=1.
- read a vertex's sphere direction off `GridGeom` without adding `geom.anchor` back and the
  "nearest" vertex is anywhere on the patch: 3.9 km -> 694.7 km, `law_d` 0.000 -> 0.316 at d=1.

Two honesty notes on what the digest covers. It digests the **bake**: children copy
`body->params()` at bake time and nothing mutates `surface` after load, so the row that can
move today is the root's, and a bug that put the right colours on the wrong vertices is
invisible to a mean. And `biome_high_m` reaches a colour only through `paletteLatWeight`, so a
body with no latitude ramp makes the headline arm inert -- the pinned e2e world's Earth authors
no `palette_lat` at all, which is the drift `utils/fixture_drift.py` lists, and why this bed
rides a ramped fixture instead.

The cost is one pass over `geom.verts` in the constructor -- 2601 verts, the 49x49 inner grid
plus its skirt ring, whose colours duplicate the edge they hang off -- and 12 bytes beside the
`pv`/`pn` it sits next to. Still uncovered: the shaded pixel *between* vertices, and #1637's
Surface Map colour snapshot, which is the same class of stale input on the other producer of
ground colour.



### The colour picture could keep pixels from before the terrain (#1637, 2026-12-17)

`--surfmap-log` has billed a bake as `albedo=[r g b]` for a while, so the Surface Map had a
colour number. What it lacked was a rule for when its picture stops being the body's. The
window re-baked on a body change, a picture-type change or a level change; when a biome map
refused because a body had no region cuts, #1607 let that refusal expire by watching for the
WORDS `not built` and re-baking once the body reported itself ready. Colour never refused
anything. `ground`/`ground+ocean` paint with the analytic law, whose `tt` divides by
`max_height` -- a default of 1 -- and whose fade line is floored at `biome_high_m` (#1634).
Both are measured by the root walk, and on a 92-body world only the body you start on and the
star build synchronously, so another planet's map can be baked from defaults and then never
corrected -- while the window prints `baked t=5.8s` over it, which reads like an assurance.

Open Mars on a fresh world (live `res/`, 64x32, `--surfmap-log`):

| bake | `albedo` | what it is |
|---|---|---|
| t=1.5 s | 0.5599,0.4349,0.3712 | the unbaked body: max_height 1 puts every sample at the top of the height ramp |
| t=5.8 s | 0.4386,0.3074,0.2531 | Mars |

The fix is a stamp, not another block of words: `surfmapCompute` records the body's
`attach_seq` next to the request instant, the publish keeps it, and the window's re-bake
condition is "the stamp moved". It fires exactly once per attach. Scope, honestly: the
pictures that actually change are `ground`, `ground+ocean` and the biome labels. Temperature
and wind read only authored layers plus `terrainHeight()`, whose ceiling is the authored
octaves, so for them the clause buys nothing and costs one sweep -- taken anyway, because "a
picture must answer to the build it was baked from" is the law worth stating once, and the
next measurement that moves (sea level, a relief law) would otherwise need its own clause.
What the words clause really got wrong is not spinning (it fired once, then republished
`biome_block` empty) but witness: only a biome bake ever sets that string.

`render/1637-a` pins the pair on Mars: two `map=ground` bakes, the second's red channel more
than 0.05 under the first's (measured gap 0.121), and the height cache going `miss` then `hit`
-- which is only safe because heights read no attach-moved field; `surfmap.cpp` says so at the
cache. Red arm measured under the harness: with #1607's words back there is exactly one bake.
The bed runs the pinned world (#1625). It originally declared a blind spot: under `--pin-steps`
the job runner runs inline, every body has terrain at frame 1, and the pair cannot exist. #1642
closed that -- the bed now holds Mars's build until `t=3 s`, so the ordering is scripted rather
than raced, and the case is green and red in both modes.

### A lever on which bodies have terrain yet (#1642, 2026-12-17)

`render/1637-a` needed the world in a state no flag could name: a body whose surface map was
baked while its terrain was still unbuilt. It got there by hoping. The load defers every body
but the star and the one you spawn on to the job runner (#1536), so which of them still had no
root geometry at the scripted click at `t=1.5 s` was whatever that machine happened to be doing.
Under `--pin-steps` (every deferred job inline at load, for the deterministic-sequence beds) the
pair could not exist at all, so the case had to declare that blind spot instead of covering it.
A bed whose subject is an ordering cannot borrow that ordering from the scheduler.

`--terrain-hold-body NAME,AFTER_S` is the lever: the body's root build is not posted at load,
and the main loop posts it when the SIM clock reaches `AFTER_S`. The build path is unchanged --
`postBodyBuild` is the same function a deferred body takes at load -- so the held build is not
a special mode, only a delayed posting. Measured (the `[surfmap]` pair is the one #1637 already
bills, unchanged: holding the build reproduces the unbaked sheet):

```
[heavy] Mars: root build held until t=3.00s
[heavy] sync: Sun, Earth (89 deferred, 1 held)
[surfmap] t=1.5s body="Mars" 64x32 map=ground level=ground albedo=[0.5599 0.4349 0.3712] shaded=[0.3544 0.2751 0.2348] shade=on ocean=off sites=0 elev_cache=miss sweep_ms=1.8
[heavy] Mars: held root build posts at t=3.02s
[surfmap] t=5.7s body="Mars" 64x32 map=ground level=ground albedo=[0.4386 0.3074 0.2531] shaded=[0.2773 0.1942 0.1599] shade=on ocean=off sites=0 elev_cache=hit sweep_ms=0.3
```

`render/1637-a` scripts that ordering, and its red arm (#1607's words clause restored) is red at
both widths: FAIL plain, FAIL `--pin-steps`. Refusals name why: a missing comma, an `AFTER_S`
that is not a non-negative number, a body the system does not have, one body named twice, the
star, and the body you start on -- its ground is built at load because the hull stands on it. A
hold that never fires says so at exit (`NOTE Mars's held root build never posted: the run ended
at t=3.03s`), because otherwise the only evidence is a line saying it was armed.

Two hard edges. It holds the ROOT build, so the sim is genuinely on an unbuilt planet between
load and `AFTER_S`: fine for a scripted bed, not a game mode. And a parked build names a
`TerrainBody` of one system, while `installSystem` frees those bodies when a save switches
systems mid-run -- which made the parked pointer a use-after-free (segfault under
`MALLOC_PERTURB_=42`, quiet corruption without it). An entry carries the system generation it was
resolved against; a mismatch prints `NAME: hold dropped -- the run switched systems` and retires
it (`save/1642-a`). A `--load` that switches systems at boot says `note: --terrain-hold-body
ignored` rather than doing nothing silently.

### The pre-build colour sheet wore no warning (#1641, 2026-12-17)

#1637 made a picture answer to the build it was baked from, but while the pixels were still the
wrong ones -- a deferred world, its palette span still the default 1 m -- the window showed a
flat one-band sheet and said nothing about why. (Only the colours lie in that state: the cursor's
elevation is live and correct pre-build, `-466.1 m` on an unbaked Mars.) The one place the fact
was written down is a `--surfmap-log` line, which nobody playing reads.

So the picture-type table answers the question outright (`needs_build`): do pixels of this kind
move when the root terrain walk lands? Ground, ground+ocean and the biome labels do -- the
palette's height span and the band cuts are what that walk measures. Temperature and wind do not,
which was measured, not assumed: lifting the gate and running the bed's command gives two sweeps
that agree on every pixel field, with only the sun advanced between them --

```
[surfmap] t=1.5s body="Mars" 64x32 peak_deg=6.29 temp=[179.02 209.37 250.30] relief=[-910 4311] sun_lon=134.33
[surfmap] t=5.4s body="Mars" 64x32 peak_deg=6.31 temp=[179.02 209.37 250.30] relief=[-910 4311] sun_lon=134.32
```

The auditable form of that claim: the only three readers of the walk-measured fields in the tree
are `tt = (h - sea_r)/s.max_height`, `paletteLatFloorM` and `biomeFromAltitude` (all in
`terrainSurfaceColorH`), and `tempLayerFor`/`windLayerFor` never reach them.

But the answer is a property of the kind AND the body. A banded world's colour returns on the
authored bands before any height is consulted, so keying the re-take on the table alone gave
Jupiter two sweeps with an identical picture -- and, worse, printed the new warning about pixels
that never needed the measurements:

```
[surfmap] t=1.5s  body="Jupiter" albedo=[0.6065 0.5630 0.5121] sweep_ms=0.1
[surfmap] t=10.0s body="Jupiter" albedo=[0.6065 0.5630 0.5121] sweep_ms=0.1
```

Hence `surfmapReadsBuild(kind, body)`, one helper for both the re-take and the on-screen line:
`this sheet predates the terrain measurements`. Both halves compare the body's `WorldStamp`
(#1685 P0 -- seed + built generation, which replaced the bare attach int) -- the stamp at the
request instant, or built=0 when there was nothing measured to answer to yet -- and the label
additionally requires that the sheet on screen is this body's (a body pick keeps drawing the old
pixels, #1226) and is not a biome bake that already refused in its own words.

That 0 is a trap worth keeping. Stamping unbaked pixels as 0 while the re-take still compared
`baked_attach != body->attach_seq` left the condition permanently true for a deferred body: the
window re-baked every frame -- **384 sweeps** in a 20 s held-Mars run on this box, the count
scaling with frame rate. Comparing the stamp on both sides gives built 0 == 0 pre-build (no
spin) and 0 against a real stamp once the walk lands (exactly one re-take).

Beds: `render/1641-a` holds Mars's build to `t=20 s`, dumps the live UI registry at 11.0 s (label
present, `baked t=1.5s`) and 26.0 s (label gone, `baked t=20.0s`), and requires exactly two
sweeps -- the count is what would catch the spin. `render/1641-b` asks the same held world for a
temperature sheet and requires exactly one, with the `[heavy]` post line expected so the absence
cannot be an accident of ordering. `render/1641-c` does the banded half on Jupiter. All three
also pass under `--pin-steps`. Red arms measured: delete the label clause -> 1641-a red; revert
the re-take to raw `attach_seq` -> 1641-a red on the sweep count; `needs_build = true` on the
temperature row -> 1641-b counts 2; drop `&& !s.bands` from the helper -> 1641-c red.

The rubric for a future "the terrain looks wrong" report. Each row names the
measurement that decides it, so the argument stops being about impressions.

| Symptom | Measure | If the number says this | Code path |
|---|---|---|---|
| "too smooth / no texture" | pilot table at the altitude the player is at | `field` small and `mesh renders` ≈ `field` | generator. Not `octaves`/`persistence` — those do not move the slope (finding 2); it needs per-scale bands or a filter, #1566 |
| "too smooth" but `field` is fine and `mesh renders` is small | same table | the gap is the ceiling, not the generator | the `[8,14]` leaf law (raised for #1568: Kerbin's 100 m band is served, its 10 m band still asks 16) and `--terrain-px`. Earth's near band is authored, not capped (#1566/#1574) |
| "flat where I fly" while the body's `peak` is kilometres | `--ground-line SITE` `ana=` at the deck, then `--survey BODY --authored --residual AMP` | the site clears sea by ~10 m, and any dial in tens of metres puts it under | the datum, not the generator: #1578 (engineered pads, re-siting inland, a coast mask, or the detail texture) |
| reading sits under the dump's own quantum | audit's quantum line + `[under the dump's quantum]` tag | it is a lattice | #1567: the float-radius scalar, not the generator |
| "potato / crinkled" | H and the pilot rows against relief | H above ~0.7 at the altitudes in play (Gilly 0.74) | the noise basis: octave count at fixed amplitude, the `(1-m²)` fold |
| "hills in the wrong place / wrong size" | band table share per decade | the meso decade (100 m-10 km) carries ≲2% | generator's octave scale spread: `surface.frequency`; per-scale bands (do not exist yet) |
| "different worlds feel the same" | H across the corpus | H identical (it is: 0.49-0.50) | finding 2, #1566 |
| "shimmer/fighting at grazing angles" | `--terrain-log`, `--terrain-sync` | skirt/LOD crack | docs/terrain.md §4, not this doc |
| "ground flat near a landing site" | audit `hm_oversample` and `cell_m` | oversample ≫1 | heightmap path: `system.cpp` load, `terrainRelief`'s heightmap branch |
| "a mapped world has no shape at eye scale" | pilot rows at the altitude in play, against `q` and `texel_m` | field rms lands at or under `q` | the band between the texel pitch and `q` does not exist: `--terrain-micro` (#1574). Then check the mesh can draw it at all — Earth's md-12 cell is 79.8 m against a depth-22 ask at 10 m (#1568) |
| "the band fixes the ranges and ruins the plains" | `utils/terrain_rough.py probes`/`sites` at the poses in question | 30 km roughness spans tens of metres to kilometres (Earth: 0 at Schiphol, 3379 m at Pameungpeuk) | the prefactor is `surface.relief_rough_ref` / `--terrain-rough` (#1580) — and the decks still need #1579's disc, which roughness does not replace |
| "authoring eye-scale relief put the runways in a hillside" | `--ground-line` along 12 azimuths, flattest range | flattest over 4 m | #1496's grading rides one fact: inside a 14.8 km texel the ground is one bilinear plane, so a strip laid along the contour holds. A near-field band has no contour to follow, so every deck fails (#1574 × #1496) |
| "the ground is a smooth ball, everywhere, at any altitude" | `--terrain-log` at the player's own window height | `deepest` 1-2 and `collision=0` while `cam_r` sits on the surface | that WAS the centroid-distance law (#1573, now `footprintDist`); if it still reads so, it is the ask itself — check `--terrain-px` against the window, and `--terrain-depth` against the body's radius |
| "the sea edge is a cliff" | transect across the shore with sea=1 | step at the datum | the Flat-sea clamp in `terrainHeight` (docs/terrain.md §6) |
| "the sea shows dry ground" (the North Sea, the Baltic, any shelf) | `--terrain-transect` with `at=SITE`, then `utils/terrain_audit.py`'s base-level row | Earth, 20 airfield cuts (7168 samples): 96 of the 1864 the map puts below the datum stand above it, worst +77.5 m; all 393 at-datum texels stand 30..79 m up | the Flat-sea clamp asks the **summed** field, and neither near-field band was gated by the map (#1601). Fixed: both share one ceiling, `terrainBandHead` = `max(0, map − datum)` — the lift is 0 of 1864 and no at-datum texel stands. The bake still cannot tell 0 m land from 0 m sea (1.93% of texels), which is why a deck authors `relief_site_floor` rather than trusting a band |
| "the airfield is a flat plain", or a low coast reads as open water | same rows: `map_m` against the field, and the audit's `pinned AT the datum` count | Earth, same cuts: 716 of 4911 land samples sit exactly at the datum; heathrow 228 of 256 (map 9..41 m, field 0..11.5), narita 188, beijing 149, istanbul 139 | the same law, mirror image: the bands pushed low land under the datum, where the clamp flattened it and the Flat-sea paint covered it (#1602). Fixed by the shared ceiling: pinned 0, and heathrow's ground reads land again (0.6,13.4,38.1 → 36.3,36.0,33.8). A deck the map puts AT the datum needs `surface.relief_site_floor` / `--terrain-site-floor`, not a louder band |
| "the low country is one colour" | `python3 utils/terrain_hypsometry.py res/heightmaps/earth/earth_hm.i16 res/systems/solar_system.json Earth [--check]` | 58.15% of Earth's land lies inside the first stop span (0..873 m ASL at `max_height` 7278); the LA basin spans `tt` 0..0.0037. Its colour bill: 24 colours, two of them owning 42.2% of the land, 3.27 bits of entropy | the latitude ramp is authored now (`surface.palette_lat`, weight 0.8, height ramp rules above 1500 m ASL, that line rising to 8000 at \|lat\| 90 — #1599 then #1633): 54 colours, 4.39 bits, no colour above 15.9%. `--check` fails a palette whose ramp adds no colours or under 0.3 bits |
| "the ocean is one flat colour" | `utils/sea_depths.py` on the map, then the rig at 120 m **and** 200 km | sea is 67% of the planet at one `sea_color`, and the map's 14.8 km texel pitch is coarser than the 40 km a low camera sees | colour-only ramp: `surface.sea_shelf_depth` / `--terrain-sea-shelf` (#1584). A deck-level cue cannot come from a map-keyed colour at all — it needs wave normals, glitter, foam, or a water path |
| "the ocean looks flat up close" | `--terrain-texture 0` pair at the altitude in play | the sea's fine band is the ground detail texture (×8 to ×48 above the no-texture floor) | the carrier exists and is authored: `surface.sea_glint` / `surface.sea_waves`, three wave bands in `common/water.glsl` (#1585, #1590). Below ~100 m the fine band is still the soil map, not water (#1593). A glint claim must name sun elev, camera elev AND sun azimuth, or it measures nothing |
| "the ground renders black while the sky is still blue" | the rig across sunrise at `--min-sun -40 --min-lit 0`, read with `split` (the colour test files a dusk dome as ground): sky luma vs the lower band | ground reads **0.00 with sd 0 and 0.0% of the band above #000000** while the dome reads 30-60 | the dome and the ground gated daylight differently: the dome's glow reaches sunAlt −0.25, the ground's skylight ramp 7° down on Earth. `skyParams.z` / `--terrain-dusk` mixes the ground toward the day level across that window (1.0 ships; frames past +12.7° are byte-identical). At −3° the spread goes 204:1 → 21:1 and the band leaves zero, but −12.7° is still exactly black and the band at −6.1° is one value: level, not structure. Carrying the rest is exposure (#1589). The look is now gated, not just measured: `--look-hist` prints the two row bands as a log row and `render/1506-a` (dusk) + `render/1506-b` (day) hold the ranges, reddened by `--terrain-dusk 0` and by `--terrain-texture 0` respectively (#1506) |

## 6 · What this makes cheap that was expensive

- A generator change is a `k=v` on the command line, not a JSON edit, and two
  dumps of one body print an A/B table with the pilot columns side by side.
  Compare only dumps with the same `len=`/`step=`/`sites=` (§2).
- A term the game does not have yet is still priceable: `fine=30,fineoct=8,
  finep=1` on Kerbin lifts the at-100 m field 2.86 → 3.38 m but only what
  the mesh can render moves: 0 .. 1.16 m → 0 .. 1.32 m across the real-cell
  spread, because of the ceiling in finding 1 — the new content is nearly all
  in wavelengths the md grid cannot carry. That answer cost two
  dumps and no generator edit. (Both mesh figures are `soft` rows, and at the
  fine end of the cell spread the base mesh already renders 1.16 of the 2.86;
  the useful part is that the *gain* is 0.16 m against a field gain of 0.52 m.)
- Through the existing octave weights the same term does nothing useful — it
  parks its energy at the coarse end of its own range (isolated `fine=10`:
  knee 52 m, 76% of variance at 100-1000 m). Another read of #1566: the weights
  decide where energy lands and they are not authorable per scale.
- A perf claim can be argued before touching code: the fade at leaf depth is
  inert, so the depth ceiling is not carrying its budget. But collision lives
  only at leaf depth (docs/terrain.md §5, #1355), so **cutting render depth is
  gated on decoupling collision depth from it** — measure that first.
- The corpus is one `--terrain-audit` run, so a new body type is comparable to
  the rest of it for free.

## 7 · Blind spots of this rig, stated

- **Sampling.** A span is a few fixed lines, not a body. Relief and the pilot
  columns move ~2× with the site count; H, band shares and the field/mesh
  agreement do not. Quote `sites=`.
- **Representation.** Until #1567 heights were float metres of radius, so on Earth
  neither the rig nor the game's scalar queries could see below 0.5 m. §2's quantum line
  measures the ladder off the dump instead of asserting it from the radius. What the rig
  still cannot do: price a PER-VERTEX error with the modal-gap quantum — #1567's drawn
  scatter read 7e-5 m there against 0.255 m through `iid_noise` — and see under the
  dump's `%.6g` print floor, which scales with the value (~0.002 m at 100 m asl).
- 1-D cuts of a 2-D field: a wavelength crosses a cut at an angle, so the
  projected spectrum is a slice, not the radial one. Fine for slopes and shares,
  wrong for anisotropic features (ridges, craters) — which the model does not
  author anyway.
- The transect probes read the *analytic* field. They do not walk the built
  mesh, so they cannot see skirt seams, vertex baking error, or what the job
  system managed to build (`--terrain-log` counts, `--terrain-mesh` widths).
  `mesh=D` is clamped to the LIVE cap, so a cap-16 row needs `--terrain-depth 16`
  as well; without it the probe bakes at 12 and reports 79.8 m cells as if asked.
  `--terrain-mesh` bills the **local** body only, and that is the tree's nature
  rather than the probe's: a body you are not standing on has no patch tree yet,
  so a cross-body mesh survey costs one run per body.
  `REAL_CELL` in the analyzer is pinned by the `cell law` case in
  `tests/test_terrain.cpp`, which streams one cube face of the subdivision rules
  to depth 10 (262 144 patches) and asserts the ratio bounds — 1.0007 .. 1.2810
  at md today — so a subdivision change reddens a test before the docs drift.
  A live `--terrain-mesh` run is still what says *which end of that bracket this
  pose sits at* (`at_min=`/`at_max=` name lat/lon), but one pose samples a
  neighbourhood, not a body: four sampled sites missed the corner end entirely
  and under-billed the loss on Eve.
- **Appearance is measured, not judged** (since #1572). `utils/terrain_look.py`
  says how far a frame moved and at what image scale; the PNG pair is the verdict,
  and a diff of 0.000 over a mesh change is a finding, not a broken rig. What
  stays blind: the sim is pinned (`--time-accel 0`, fixed frames), so it cannot
  see collider arrival, async build cost or the sun moving; a still landscape is
  blind to popping during a flight and to anything off-axis; and a shading,
  palette or haze change only reaches the table through the pixels it moves, so
  the pose corpus, not the metric, is what has to be aimed at it.
- `H` refuses rather than guessing when the window cannot hold a decade. A short
  span on a tiny body reports nothing. That refusal is deliberate.

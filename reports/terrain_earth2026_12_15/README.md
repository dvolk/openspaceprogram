# Earth, as it looks and as the data says — 2026-12-15

Snapshot of the measurements taken while looking at Earth's appearance after the
near-field band was authored (#1566, commits 8a4d7906 / df524057 / f285b7f5).
Nothing here was changed in the game by this report; the frames are evidence.

All frames: `utils/terrain_look.py`, 800x450, `SDL_VIDEODRIVER=offscreen`, UI
hidden by the rig. Reproduce with the command lines at the bottom.

## 1. The shallow sea paints as dry land

A Flat-sea body clamps the field at the datum, but the clamp asks the **summed**
field (map + residual + band), not the map. Earth's residual is
`detail_amplitude 250` m of noise and is not gated by the map, so anywhere the
seabed lies within ~250 m of the datum the noise can lift it above the sea and
the palette then paints ground there.

Measured from a mapped transect (`[ttrn] H` = the map alone, `S` = the field),
20 airfield cuts, `len=8000 step=100`, 784 samples:

```
map below the datum (sea):   196   standing above it: 28 (14.3%)   worst +73.7 m
map exactly 0:                42   standing above it: 42 (100.0%)
   Schiphol's cut: map 0.0 everywhere, field 55.0 .. 62.3 m
```

The map's own histogram (2700x1350, 14.8 km pitch):

```
  59.45%  deeper than 250 m
   5.21%  -250 m .. just below 0      <- within reach of the residual
   1.93%  EXACTLY 0                   <- the bake cannot tell 0 m land from 0 m sea
   9.51%  0 .. 250 m ASL
  23.90%  above 250 m ASL
   8.06% of the ocean lies within 250 m of the datum
```

Two frames at the same camera height, 40 m, over seabed the map puts near the
datum — and the player cannot tell which is water:

| frame | map depth | ground RGB | reading |
|---|---|---|---|
| `Earth_dogger_shelf0.png` | -31 m | (29.3, 29.2, 26.4) | grey-brown plain: **land** |
| `Earth_bristol_shelf0.png` | -24 m | (0.8, 14.0, 39.9) | blue: sea |
| `Earth_banks_shelf0.png` | -125 m | (0.9, 6.2, 16.6) | blue: sea (too deep to lift) |

The Dogger Bank — 3.0E 54.5N, real depth ~20 m — shows no water at all.

## 2. The land palette's stops sit at even fractions of the tallest mountain

`tt = (h - sea) / max_height`, `max_height` 6281 m for Earth. Land percentiles
against the stop spans:

```
   0..  754 m  55.22% of Earth's land   ######################
 754.. 2198 m  22.87%                   #########
2198.. 3769 m  20.05%                   ########
3769.. 5150 m   1.68%                   #
5150.. 6281 m   0.18%
```

The Los Angeles basin (texel 27 m ASL) spans `tt` 0..0.0043: it sits within 0.4%
of the first stop, so the whole basin is one colour. Frames below compare the
shipped ramp with stops placed at the land percentiles, and with a second ramp
keyed on `|sin(latitude)|` (the mechanism now in `src/terragen.h` as
`surface.palette_lat` / `palette_lat_w` / `palette_lat_alt`, dialled by
`--terrain-pal-lat W`; nothing is authored yet, so the shipped look is unchanged).

| frame | what | pixels changed vs shipped | fine / mid gradient ratio |
|---|---|---|---|
| `Earth_nebr_pal_dense.png` | stops at the land percentiles | 45.3% | 1.009 / 1.009 |
| `Earth_nebr_plat2.png` | latitude ramp, w 0.8, fade 1500 m | 55.3% | 1.080 / 1.068 |
| `Earth_alps_plat2.png` | same | 0.0% | above the 1500 m fade: untouched |
| `Earth_neth_plat2.png` | same | 55.5% | 0.718 / 0.719 |

The latitude ramp moves the low country's hue (`Earth_la250_ship1590.png` →
`Earth_la250_plat2.png`) but not its flatness: colour and shape are separate
problems. On the flat ground at neth the latitude ramp *removes* fine colour
energy — the height ramp's ±50 m key jitter was itself carrying high-frequency
colour there.

## 3. What carries the near picture

At the Los Angeles pose, taking the ground detail texture out
(`--terrain-texture 0`) leaves only this much band-passed gradient energy:

```
la250   fine 0.234   mid 0.255   coarse 0.905      luma 62 -> 76
```

so ~77% of the fine detail and ~74% of the mid detail in that frame is the
texture, not the geometry. The texture can only darken (map at 181±23 of 255,
product 0.28..0.85), which is why every Earth ground luma above reads low.

## Reproduce

```
./osp --system res/systems/solar_system.json \
  --terrain-transect "Earth,len=8000,step=100,at=heathrow;charles_de_gaulle;frankfurt;schiphol;sheremetyevo;istanbul;dubai;cairo;or_tambo;delhi;mumbai;beijing;narita;changi;sydney;melbourne;jfk;ohare;los_angeles;guarulhos"

python3 tmp/earthband/hypsometry.py            # land percentiles vs palette spans

python3 utils/terrain_look.py run --poses tmp/appear/poses_shelf.json \
  --system res/systems/solar_system.json --variant shelf0 --width 800 --height 450
python3 utils/terrain_look.py run --poses tmp/appear/poses_eb_m400r300.json \
  --system tmp/earthband/sys_pal_lat.json --variant plat2 --width 800 --height 450
```

The variant system files live in `tmp/earthband/` (gitignored): `sys_pal.json`
(dense stops), `sys_pal_lat.json` (latitude ramp, w 0.8, fade 1500 m).

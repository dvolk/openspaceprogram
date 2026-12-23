# The `--survey` site-sweep mode (tests/test_buildings)

A test-CLI mode, not shipped gameplay: it screens a body for where a runway
strip can go, using the same rule `check_pad_grounding` asks of a shipped
site. It replaced the throwaway `tmp/runway_probe.cpp` that sited the original
ksc_runway; #1496 re-sited ksc under the banked rule (1.88 m of ground, which
is what it grades since #1567 took the height query to double).

## Usage

```
build/<arch>/tests/test_buildings --survey BODY
    [--size LEN,WID] [--near LAT,LON,RADIUS_KM] [--budget M] [--grade M]
    [--az-step DEG] [--grid DEG] [--jobs N] [--limit N]
    or --at LAT,LON[,HEADING] (repeatable) to grade asked points instead
    of sweeping a lattice (#1281),
    or --authored to grade every strip the shipped table carries.
    --micro AMP,NOCT,PERS puts a candidate near-field band into a mapped body's
    terrain first, so a generator policy can be priced against this rule before
    anyone edits res/systems.
```

- `--grid` pins the lattice so widening `--near` searches more ground at the
  same phase instead of moving every point off the places already measured
  (#1340) -- though the printed SITES still change, since the spacing filter
  is a fraction of the radius and flattest-first then has a bigger pool:
  300/600/1300 km around KSC at `--grid 0.2292` share one lattice
  (49627 of 206570 of 968226 points) and print 12 sites each, 15/30/65 km
  apart. Follow one site across widening sweeps by its lat/lon, not its rank.
- `--jobs` splits the lattice rows and then the candidate list over cores,
  and costs nothing but cores, so it stays off unless asked for (#1339, #1344).

## The rule it screens with

The footprint is the deck PLUS its banks (#1496: runway.obj is a 2000 x 60 m
deck on a 6 m slab banked out at 30 deg, so the banks reach 10.4 m past the
deck on every side; `--size` names the flat deck and the reach is added).
The deck plane must clear the highest ground in that footprint, the bank
bottom must reach the lowest within the 6 m slab, and the ground's share of
the deck-to-ground step must stay inside the budget (4 m) once the flat-deck
floor is charged. The banks bury the relief a wheel would otherwise meet as
a kerb at the deck edge (#1261), so the budget bounds how tall a causeway the
deck stands on -- not a step. Standing dry (5 m above sea). So this screens
with that rule rather than a copy of it, and reads the terrain through the
loaded body -- procedural noise or a mapped body's heightmap, straight from
res/systems.

`--authored` answers the question a **generator** change asks. Not "find me flat
ground" but "did the world I ship keep its runways": every shipped RUNWAY row is
graded at the heading it carries (what a player gets) and again with the azimuth
search, which separates a hopeless place from a wrong heading. The shipped test
already refuses a strip that fails this rule (`CHECK(earthStrips == 20)`), so the
mode exists to say WHICH field, by how much, and whether re-heading would save
it -- rather than leaving an author to read that out of 27 red FAIL lines after
an edit. `--micro 10,8,0.6` on Earth costs 4 of the 20 fields their heading;
`--micro 45` leaves none anywhere. The ladder, and why the look dies at the same
amplitude the runways do, is in docs/terrain-quality.md §4.

## The ground bill (`--authored` on a mapped body, #1608)

`--authored` on a body that carries a heightmap prints one `--ground` row per surface
site — strips *and* pads, since the site exemption stands on all of them — plus a summary:

```
[survey] res/systems/solar_system_full.json ground: site floor 15 m above the datum over a 3000 m margin -- map=/tex= heightmap, floor= the law's ask, ana= drawn, gen= ana-map, deep= lowest map in the margin, dry= ring samples it outcrops, m asl
[survey] --ground schiphol             52.2932/   4.7536 strip map=    13.0 tex=    13 floor=   15.0 ana=   15.0 gen=    2.0 deep=    13.0 dry=16/32
[survey] --authored Earth ground: 4 of 34 rows lie at or under the datum ON THE MAP; 4 stand where the floor outcrops most of its own apron (worst changi, 100% of the ring); the generator stands up to 94.9 m above the map (#1608)
```

The columns separate three things that used to be argued about with one number:

- `map=` is the bilinear sample at the row's pin, `tex=` the nearest texel. Earth's map is
  5400x2700 -- native res since `c8d16fac` (2026-12-19) -- a ~7.4 km cell, so a pin near a
  coastline still parts by metres from its texel neighbour. On the pre-rebake 2700x1350 map
  (~14.8 km cells) the parts ran to hundreds: a pin read +14.6 while its texel neighbour was
  a 4.4 km ocean floor, and `pameungpeuk` was the case (docs/terrain-quality.md §4 tells
  that story against the old map; its −160 m figure is a reading a few hundred metres off
  the pin, not the pin's -- the pin now reads −79.9).
- `floor=` is what `surface.relief_site_floor` asks at that pin and `ana=` what the engine
  draws. The ask is ABSOLUTE (`sea_level + floor x the site mask`), so a deep map error
  makes the flat patch WIDER, never taller: the floor cannot stand more than `floor` metres
  above the datum anywhere. `gen= ana-map` is every generator term together, floor included
  (negative would mean the bands cut the ground down -- none does on the re-baked map; the
  2026-12-16 bill had 14 rows there).
- `dry=n/32` is the one that shows the artifact a player actually sees: 32 samples ringing
  the site at the CENTRES of a quartered margin (750/1500/2250/3000 m would put a ring ON
  `relief_site_margin`, where `terrainSiteMask` answers 0 and, a hair inside it, answers a
  float epsilon — an ask of 1e-4 m would then count as an outcrop), 8 azimuths, counting
  where the floor's ask beats `max(map, datum)` by more than 0.5 m: ground the law raises out
  of what the map calls sea. `deep=` is the lowest map reading inside the margin, which says
  how much of that is the map's coastline rather than the law's shelf. The ring arithmetic,
  the 0.5 m threshold and `tex=` are pinned by unit checks in tests/test_buildings.cpp on a
  constant-valued 8x8 map, where every ring's answer is hand-computable.

Re-measured on the shipped Earth tables 2026-12-23, after the native-res re-bake (the survey
prints the first system file it grades; Earth's four `solar_system*` variants share a terrain
signature, so one pass answers for all four): 4 of 34 rows outcrop over half their own ring —
changi 32/32, pameungpeuk 27/32, sriharikota 26/32, wenchang 25/32 — five more do it partly
(schiphol 16/32, jfk 16/32, mumbai 14/32, barreira_do_inferior 11/32, sydney 2/32), and the
other 25 read 0. The 2026-12-16 bill this replaced (7 rows over half, alcantara 27/32 among
them) measured the pre-re-bake 2700x1350 map. Zeroing the floor (`relief_site_floor: 0`)
takes `dry` to 0/32 at every row by arithmetic; on the new map four pins read at or under
the datum (wenchang −0.7, sriharikota −1.0, pameungpeuk −79.9, changi −16.0), so those are
the decks the shelf stands dry -- schiphol's cell now reads 13 m and no longer needs it.
Which CHECKs redden without the floor is unverified since the re-bake. The bill exists to
put that price on a table rather than under a low pass.

## Re-siting after a generator change (the #1655 recipe, 2026-12-20)

A terrain pass moves the ground under the site table. Kerbin lost eight of its
fifteen rows that way -- the space port's deck ended up -352.6 m ASL -- and the
battery had no way to say so until the beds that stand a hull on them went red.
What worked, in order:

1. `--survey Kerbin --authored` first. It grades the rows the table SHIPS, at
   their own heading and again with the azimuth search, and now prints what each
   `heading_deg` means on the ground (pads included, since a pad that has to move
   needs its azimuth preserved, not guessed). This is the "did the world I ship
   keep its sites" answer, and it takes seconds.
2. `--survey Kerbin --near <old lat>,<old lon>,<km> --grid <deg>` for candidates
   near the old spot. `--near` is KILOMETRES, `--grid` is DEGREES (1 deg = 10.47
   km on Kerbin at R = 600 km). Mixing them up looks like a bounding bug.
   `--near` refuses within 15 deg of a pole -- degrees of longitude are not
   distance there -- so polar sites use repeated `--at`.
3. Widen only if needed, and expect the candidate COUNT to move the wrong way:
   the default step is derived from the radius (#1340), so
   `--near 2.5,85.1,60` offers 9 strips and `--near 2.5,85.1,200` offers 2.
   Wider is not more. Hold `--grid` to follow one site across widening sweeps.
4. Fix the winner with `--at lat,lon,heading` and read `uneven`, the low ground
   ASL and the azimuth. Batch the asks: `--at` is capped at 256 per call, and
   over the cap it prints `bad --survey arguments` and grades NOTHING -- a 408
   ask sweep looks like a clean empty result. Batch at 255.
5. Write the row, then read the loader's answer: `[padalt] ... deck_asl=`,
   `[stripfit]` for strip ground, `[deckpair]` for paired clearances. A survey
   figure is not the deck the game draws. Pads are screened as a 56 x 26 box
   (`--size` asks LEN for at least 3 x its 10 m screen lattice but only WID for
   1 x, and caps them at 20000 x 2000 m) while
   `check_pad_grounding` grades `space_port.obj`, which is x +-13, y -41..15,
   turned 90 deg and off-centre in y by 13 m. Every sweep-sited pad needed about
   +0.1 m of `height_m` over the survey's figure: `moho_pad` sat 0.062 m inside
   its own terrain at the surveyed height, which spawns a hull under the ground.
6. Re-pin `tests/test_buildings` (row count, `kWant` deck altitudes,
   `kStripWant` ground figures, the default-site degrees) off those loader lines,
   never from the survey output, and re-run the beds that name a site.

Two things this surfaced that are worth remembering when picking a spot:

- Scarcity is a property of the rule, not of the planet. Kerbin's whole-body
  2000 x 60 sweeps now top out at 14.4 m ASL, and the runway's plot is the ONLY
  clearing in a 2 km circle (35 asks around it, 1 cleared). Of 34 strips clearing
  in a 200 km equatorial band, 2 have an east-west axis.
- An east-west deck is a wind decision on a zonal-atmosphere body. The two
  #1225 Beta beds park a hull nose-along-deck, and for that pose
  `beta = the deck's signed tilt` (azimuth folded into (-90, 90]) and
  `hdg = 270 - beta`, which is why those beds pick their SITE by azimuth rather
  than by flatness. Move a strip those beds use and re-measure both numbers.

## Lattices and measured timings (2026-12)

Candidates are screened on a 10 m lattice, and a candidate only takes a
`--limit` slot once the 2 m lattice the shipped check uses has graded it
through the same call, so what is printed is what the check would measure.
`--near` is the mode that picks a site; without it the whole body is swept
at 2 deg over 85 rows -- 15300 lattice points, 183600 placements (az 15 deg):

Measured under the #1496 banked box (2000 x 60 m deck + 10.4 m of bank):

| Body  | Sweep (1 core) | Sweep (8) | Re-grade (1 core) | Re-grade (8) |
|-------|----------------|-----------|-------------------|--------------|
| Kerbin| 13.3 s         | 2.6 s     | 9.1 s             | 1.4 s        |
| Duna  | --             | 25.6 s    | --                | 120.6 s      |

Duna ships no strips; it is the mapped-body pricing example, and its 1-core
cells were not re-measured under the banked box (scale from the 8-job pass).
The banked footprint asks ~4.5x the samples of the old 900 x 30 plot (2030 vs
455 on the 10 m screen, 41451 vs 7212 on the 2 m re-grade), but the relaxed
budget lets far more candidates through to re-grade: a whole-body Kerbin sweep
offers 166 where the old 0.4 m rule offered 15. On a mapped body the 2 m
re-grade is the bigger half. A body carried by several shipped files is a
separate world each time, but `terrainSignature()` skips the resweep when its
terrain is byte-identical.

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

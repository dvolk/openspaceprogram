# The `--survey` site-sweep mode (tests/test_buildings)

A test-CLI mode, not shipped gameplay: it screens a body for where a runway
strip can go, using the same rule `check_pad_grounding` asks of a shipped
site. It replaced the throwaway `tmp/runway_probe.cpp` that sited ksc_runway
(#1261 quotes its 0.56 m).

## Usage

```
build/<arch>/tests/test_buildings --survey BODY
    [--size LEN,WID] [--near LAT,LON,RADIUS_KM] [--budget M] [--grade M]
    [--az-step DEG] [--grid DEG] [--jobs N] [--limit N]
    or --at LAT,LON[,HEADING] (repeatable) to grade asked points instead
    of sweeping a lattice (#1281).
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

The deck must not step more than the strip budget from one end of its
footprint to the other, standing dry, on a cross-slope a wheel can roll. So
this screens with that rule rather than a copy of it, and reads the terrain
through the loaded body -- procedural noise or a mapped body's heightmap,
straight from res/systems.

## Lattices and measured timings (2026-12)

Candidates are screened on a 10 m lattice, and a candidate only takes a
`--limit` slot once the 2 m lattice the shipped check uses has graded it
through the same call, so what is printed is what the check would measure.
`--near` is the mode that picks a site; without it the whole body is swept
at 2 deg over 85 rows -- 15300 lattice points, 183600 placements (az 15 deg):

| Body  | Sweep (1 core) | Sweep (8) | Re-grade (1 core) | Re-grade (8) |
|-------|----------------|-----------|-------------------|--------------|
| Kerbin| 1.87 s         | 0.28 s (#1339) | 1.10 s       | 0.14 s (#1344) |
| Duna  | 16.7 s         | 2.8 s     | 70.3 s            | 10.5 s       |

On a mapped body the 2 m re-grade is the bigger half. A body carried by
several shipped files is a separate world each time, but `terrainSignature()`
skips the resweep when its terrain is byte-identical.

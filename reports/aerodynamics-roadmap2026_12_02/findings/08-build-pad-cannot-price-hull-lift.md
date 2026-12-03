# 08 — Why the VAB cannot price hull lift, measured

> **Resolved the same day (2026-12-03).** Everything below stayed true — it is what made the
> step expensive to *diagnose* — but the step landed: `buildStability` now runs the flight
> pass's own `flowPlane`/`projectPartHull`/`silhouetteBill`/`bodyLiftSlopePerQ` chain on the
> solved poses and answers `CLa 1.544399550, SM -0.183333333` for `two_hulls` against flight's
> `1.54436296 / -0.183333333`. So "cannot price hull lift" is true of the **box recipe**, not
> of the pad; and the last repro line below (`make test_stability` printing `valid=0`) is now
> four hull cases printing the agreement. See §5 step 6 of the README for what the mutants
> settled. The rest of this file is left as written.

Measured 2026-12-03. This is the #1108 attempt: the roadmap's §5 R1 step 6 says the VAB must
price hull lift alongside the family coverage, and #1108's body gives a recipe for it. The
recipe was implemented and reverted, because it produces the **wrong sign** on the one stack
#1380 cares about. Recorded here so the next attempt starts from the geometry rather than
from a coefficient.

## The recipe, implemented literally

`buildStability()` (src/shipdef.cpp) walks `def->lift_area`; `body_lift` is not in it. The
proposed patch: for each hull def with `body_lift != 0`, bill `drag.h::bodyLiftSlopePerQ` —
the same kernel the flight pass bills — at unit flow along the nose, with `visible` from the
def's mesh box facing that flow and the lever at `(mesh_min + mesh_max) / 2`, then
`LiftSlopeSum::add(...)` exactly as `vehicle.cpp`'s `hullSlope` fold does.

On `res/ships/two_hulls.json` (two shipped hulls, 196.02 kg, e2e `flight/1380-a` pins the
stack as diverging):

```
two_hulls buildStability: valid=1 slope=2.3400 margin=+0.1467 mass=196.02 kg
```

against the posed flight sweep of the same stack:

```
alpha 0   A= 1.97995309   CLa 1.54436296   SM -0.183333333   CpL +0.183333333
```

Stable on the pad, diverging in the air. The mutant's slope is exact arithmetic, not noise:

```
drag_cd 1.2 x body_lift 0.65 x (2.40 + 0.60) box m2 = 2.3400
```

so the pad books **3.00 m²** where the air bills **1.97995309 m²** — 51% high on the lift,
and the margin sign is not even the same. A readout like that is worse than the `-` it
replaced, because a builder would design to it.

## Why the area cannot come from a def

The decisive measurement is a pair of sweeps, not a square-metre count:

```
liftbody.json  (one hull)   A= 1.97995309   CLa= 1.54436296
two_hulls.json (two hulls)  A= 1.97995309   CLa= 1.54436296
```

Identical to eight digits. From the loader:

```
big    local (+0.0000, +0.0000, +0.0000)  box x -2.00..+2.00  y -0.30..+0.30  z -1.10..+1.10   174.24 kg
small  local (+0.0000, +0.0000, -1.6500)  box x -1.00..+1.00  y -0.15..+0.15  z -0.55..+0.55    21.78 kg
com    (+0.0000, +0.0000, -0.1833)                                                         196.02 kg
```

The 2 m hull is stacked **aft on the long axis**, at touching distance (1.10 + 0.55 = 1.65 m),
so its silhouette lies entirely inside the 4 m hull's. Its `aeroSilPartVis` is 0 and its whole
lift term is zero. Turn the stack broadside and both are seen, which is the same fact from the
other side:

```
beta 90   A= 1.32000008 (one hull)   ->   1.65000009 (stack)     # 1.32 + 0.33, no overlap
```

So the area a part contributes is a property of the **arrangement**, not of the part. Any
per-def table is wrong, in whichever direction it guesses:

| source | area for `two_hulls` | vs flight's 1.97995309 |
|---|---|---|
| mesh box, head-on (`2.40 + 0.60`) | 3.0000 | +51% |
| face probe, per-def silhouette (`1.9800 + 0.4950`) | 2.4750 | +25% |
| flight, #945 union partition | 1.97995309 | — |

## Why the margin is mass, and why the lever has to be right

For the single hull `SM` is `-9.8e-13 m` (neutral, as `test_aerosweep`'s hull-only bench
pins). For the stack it is `-0.183333 m`, and since `CLa` and `A` did not move at all, the
whole reading is where the mass went:

```
21.78 kg is exactly 1/9 of the 196.02 kg stack, 1.65 m down the axis
21.78 x 1.65 / 196.02 = 0.183333 m   ->   SM = -0.183333 m
```

A part with **zero lift** moves the pivot and flips the verdict. A pad that puts the lifting
parts at the wrong points will get this sign wrong for a reason the player cannot see, and
`body_lift` tuning cannot fix it because the lifting part is not the one that moved.

The lever flight uses is the **projected silhouette centroid** of the union
(`aeroSilPartCp`, folded at `vehicle.cpp` ~5356 as `rCp = sPos + sRot*(aeroSilPartCp[i]/vis) - com`).
Two candidate shortcuts the pad owns, and why neither is it:

- `(mesh_min + mesh_max) / 2` — the box centre. Not the same point for a chined section, and
  the difference is the whole margin here.
- `utils/aero_faceprobe`'s `struck centroid` column — looks like the answer, is not. It
  averages the **first vertex** of each struck face, which is a normal-orientation sanity
  check, not an area centroid: it prints `(-2.00,-0.05,+1.10)` for `liftbody_4m`, i.e. a
  corner of the box.

## What this changes in the plan

#1108's real dependency is **the flight pass's union partition, evaluated at build time** —
#945's silhouette machinery run on a posed airframe with no atmosphere — not a coefficient or
a cp approximation. That is the same missing term family as #1109 (`d(visible)/dα` and
`d(cp)/dα`, which the hull slope fold currently freezes at zero), and it is bigger than the
Size/M the ticket carried; #1108 is relabelled Size/L.

Until it lands, #1106's bridge row (`Aero: N hull lift part(s) -- flight adds their slope`) is
the honest readout, and `tests/test_stability.cpp::test_a_lifting_hull_is_outside_the_build_readout`
pins the absence and carries both mutants (surface-path, and hull-kernel-with-box-geometry)
plus the recipe below.

## Repro

```
./osp --startship two_hulls,res/ships/two_hulls.json,Kerbin,flying-cruise --aero-sweep \
  --sweep-alt=8500 --sweep-mach=0.3 --sweep-alpha=-4,0,4 --sweep-out tmp/th.csv --no-paint
./osp --startship liftbody,res/ships/liftbody.json,Kerbin,flying-cruise --aero-sweep \
  --sweep-alt=8500 --sweep-mach=0.3 --sweep-alpha=-4,0,4 --sweep-out tmp/lb.csv --no-paint
./osp --startship two_hulls,res/ships/two_hulls.json,Kerbin,flying-cruise --aero-sweep \
  --sweep-alt=8500 --sweep-mach=0.3 --sweep-alpha=0 --sweep-beta=0,90 --sweep-out tmp/th_beta.csv --no-paint
make aero-faceprobe
build/<arch>/tools/aero_faceprobe --part liftbody_4m
make test_stability      # prints the pad's answer for the same stack: valid=0 (the dash)
```

# 09 — Who actually pays the axial bill, and what a fineness law would be worth

#1383 asked for one instrument — a subsonic law of fineness `l/d` — on the theory that it
answers both missing halves at once: the `body_lift` a family may opt in with, and the
subsonic `drag_forward`/`drag_side` re-fit (roadmap §5 R1 steps 4 and 5, "worth 50–500%").
Two measurements, both now in `utils/`, say the prize is somewhere else than the ticket assumed.

## The shape end is now printed (`utils/aero_faceprobe.cpp`, `utils/aero_fineness.py`)

The probe gained `shape lr  (ax × wide × thin m; wide/thin)` next to the silhouette and Newtonian
columns it already carried, and `utils/aero_fineness.py` lays 74 meshed hull defs against the two
bounds the repo already owns — the pair ceiling `1.05 × 2√(cdS × cdF)` (pinned by
`test_aerosweep.cpp::test_the_lifting_body_pair_is_fitted`) and slender-body theory's 2 per radian
per maximum frontal area.

```
74 hull defs with a mesh
  flat front (NcdF > 1.9):        57
  pointed   (NcdF < 0.5):          9
  gate-bound (pointed, slope over ceiling): 6
  lr range: 0.12 .. 5.00
  shape KIND: section n=7 (gear, ladder, liftbody)  body n=67
```

Verbatim: `findings/09-fineness-output.txt`. Three things follow.

1. **Six of the nine defs whose mesh reads as lifting are GATE-bound.** `nose_cone_r1h3` proves
   +1.576 per rad against a ceiling of 0.772; the capsules +1.268 against 1.111. A derived
   `body_lift` for the families whose own meshes argue they lift would be set by the gate, not by
   the derivation — which is the pair rule's whole point (#1107) and also the reason "derive the
   lift first" cannot start the opt-ins.
2. **The in-repo integral's drag column cannot supply the drag half.** Head-on `Newtonian Cd` is
   exactly 2.000 for all 57 flat-fronted defs whatever their length — the bluntness tell saturates.
   Its *lift* slope does move with fineness (`fuel_tank` runs −1.865 at lr 0.22 to −0.983 at lr 2.50,
   monotone across all 11 defs), so the shape of an lr dependence is measurable in-tree; its subsonic
   magnitude and sign are not, because Newtonian impact theory has no base suction to get wrong.
3. **One `lr` cannot price the bucket.** 7 of the 74 are slabs (`wide/thin ≥ 3`, chord along the
   part's own +Z): `gear`, `ladder`, `liftbody`. `liftbody_4m` reads lr 0.55 while its section is
   t/c 0.27 at AR 1.82. A law of lr is silent about those and vice versa.

## The prize was assumed, so it got measured (`utils/aero_who_pays.py`)

The pass does not bill every hull part: #945's union credits each strip of the silhouette to the
upwind-most part that reaches it. So hammer one family's authored `drag_*` at a time (×20),
difference the sweep's `CdA`, and the family's share is `pct / (100 × 19)`. The hull rows sum to
the `ALL hull defs` row exactly on all four beds — the instrument's own falsification, and the
union splitting the silhouette with no overlap.

```
heavy_asp  (51 parts)     a-8    a-4    a+0    a+4    a+8
  H decoupler      lr 0.12..0.12  flat   53.9   64.9   78.8   64.9   53.9
  H fuel_tank      lr 0.50..1.11  spans  31.8   19.1    0.0   19.1   31.8
  H adapter        lr 0.25..0.25  flat   10.0   13.3   19.4   13.3   10.0
  H capsule        lr 1.00        flat    1.3    1.5    1.9    1.5    1.3
  H engine / reaction_wheel / fuel_link  ..  2.2 .. 0.0 head-on (fuel_link has no drag_* at all)
  ALL hull defs                       100.0  100.0  100.0  100.0  100.0

xr2        (27 parts)     a-8    a-4    a+0    a+4    a+8
  H gear           lr 1.43        flat   11.2   17.5   33.6   17.3   10.2
  H nose_cone      lr 1.50        flat    8.0   13.4   28.4   14.1    8.5
  H rcs            lr 1.00        flat    6.9   12.4   20.6   10.1    6.5
  H jet_tank       lr 0.50..2.50  spans  27.6   22.3    0.0   22.2   26.7
  H capsule / mono_tank / jet      ..    9.7 .. 0.0 head-on
  ALL hull defs                        65.8   75.4   82.6   74.2   63.9   (surfaces add 11-16%)

tanker     (7 parts)      fuel_tank 96.7 at a0, capsule 3.3   |  skiff_trim: hull 28%, surfaces 37%
```

Verbatim: `findings/09-who-pays-output.txt` (`python3 utils/aero_who_pays.py`, posed sweep at
8500 m, Mach 0.3, α ∈ {−8,−4,0,4,8}).

## The two facts, against each other

- **The families that own the head-on bill do not span fineness.** On the stack the bill is
  decouplers (78.8%) plus adapters (19.4%) plus the capsule (1.9%) — lr 0.12, 0.25, 1.0, one value
  each. A law of lr applied there is only a way of re-picking a constant that is already picked,
  and the picked constants (decoupler 1.10 fwd / 0.90 side on a thin disc) are already at the
  face-on disc value the bluff-body literature would give.
- **The families that DO span fineness own 0% of the head-on bill.** `fuel_tank` (lr 0.22..2.50)
  and `jet_tank` (0.50..2.50) are shadowed behind the widest upwind ring; they come into the bill
  only out at ±4–8° (19–32%), where the bill is side-dominated and the silhouette area already
  grows with length — the geometric part of the fineness effect is #945's, and it is already billed.

So for a shipped hull, a subsonic fineness law is a **second-order correction**: single-digit
percent of `CdA` at cruise α, up to a third of it at high α on tank-heavy stacks — and only if the
law's own magnitude is large, which is exactly the part no in-tree tool can establish. The axial
bill that dominates is a bluff-body/base-suction question about the pucks and shallow cones that
lead the silhouette, and that is an authoring question with a witness (descent rate, terminal
velocity), not a law to derive.

The lift half is smaller still: the pair ceiling caps the six pointed defs that own real spaceplane
drag (`nose_cone` 28.4% of xr2's hull bill head-on) at numbers below their own measured slope, and
#1383 already carries the measured cost of opting boxy defs in at 0.83 — `CLa` +0.23%, SM 0.6784 →
0.6717, L/D +0.2%.

## What this changes about the roadmap

§5 R1 step 4 ("derived values first, then the family opt-ins") cannot start with a derived
`body_lift` (gate-bound) and does not want a derived `cd` either (the families that pay do not
vary; the families that vary do not pay head-on). The step that moves the game is the one the
measurement points at instead: make the **leading ring's** cd right, family by family, with a
witness on a stack — and that needs no new law, only a number the terminal-velocity readout can
check.

A ceiling A/B was run this session (opt the 9 pointed defs in at `1.05 × 2√(cdS × cdF)` and diff
three beds); its script stayed in gitignored `tmp/`, so its figures are deliberately **not** quoted
here. If that number is wanted on the record, the tool lands in `utils/` first.

```
re-derive:  make aero-faceprobe
            python3 utils/aero_fineness.py
            python3 utils/aero_who_pays.py
```

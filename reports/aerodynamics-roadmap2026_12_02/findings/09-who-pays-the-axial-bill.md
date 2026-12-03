# 09 — Who actually pays the axial bill, and what a fineness law would be worth

#1383 asked for one instrument — a subsonic law of fineness `l/d` — on the theory that it
answers both missing halves at once: the `body_lift` a family may opt in with, and the
subsonic `drag_forward`/`drag_side` re-fit (roadmap §5 R1 steps 4 and 5, "worth 50–500%").
Two measurements, both now in `utils/`, narrow what that law is worth.

> **Corrected the same day (2026-12-03), after an adversarial pass over this finding.** The first
> version concluded "a subsonic fineness law is a second-order correction", from four beds. That
> conclusion was a sampling artifact and is withdrawn below: on `ranger`, `central_radial` and
> `heavy_two` the fineness-spanning tank families own 53–92% of the head-on bill, and they own
> **43–75% of the crossflow bill** — a line of action the first version never differenced. The lift
> half's gate-bound result stands unchanged. Also corrected below: the depth-vs-width shadowing story,
> the "instrument checks itself" claim, the pre-multiplier cd quoted as physical, and `fuel_link`,
> which has no mesh at all.
>
> **Second correction to the same table, also 2026-12-03, from a pass over my own numbers.** The
> crossflow column below had been hand-typed from the axial column: `ranger 87.1` and
> `central_radial 69.7` are those hulls' *axial* a+8 shares. Re-running the tool gives ranger 48.1
> and central_radial 43.2, each beside a large `engine` share — 47.2 and 56.8 — and on
> `central_radial` the engine leads the side bill outright. Hence 43–75% above. The verbatim file now
> carries the `central_radial` block the table quotes; the rule that the numbers came from is the rule
> that caught the error: read them out of the tool's output, never out of a summary of it.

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
  shape KIND: slab-shaped bbox n=7 (gear, ladder, liftbody)  body n=67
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
3. **One `lr` cannot price the bucket.** 7 of the 74 have a slab-shaped bounding box
   (`wide/thin ≥ 3`, chord along the part's own +Z): `gear`, `ladder`, `liftbody`. `liftbody_4m`
   reads lr 0.55 while its section is t/c 0.27 at AR 1.82. A law of lr is silent about those and
   vice versa. The label is a bbox statement, not a claim of lifting-section behaviour: `gear` is a
   wheel and passes it as a 0.70 × 0.22 slab.

## The prize was assumed, so it got measured (`utils/aero_who_pays.py`)

The pass does not bill every hull part: #945's union credits each strip of the silhouette to the
part with the greatest `depth = mount + max extent along the flow` covering it. So hammer one
family's authored `drag_*` at a time (×20) and difference what the sweep reports; the family's share
of that column is `pct / 1900`. Both lines of action are reported:

```
                 axial CdA a0                        | crossflow SideCdA a+8
heavy_asp        decoupler 78.8  adapter 19.4        | fuel_tank 69.6  engine 27.8
xr2              gear 33.6  nose_cone 28.4  rcs 20.6 | jet_tank 54.7  jet 21.7  capsule 16.7
tanker           fuel_tank 96.7                      | fuel_tank 54.2  engine 45.8
ranger           fuel_tank 92.0                      | fuel_tank 48.1  engine 47.2
heavy_two        fuel_tank 52.9  adapter 42.9        | fuel_tank 58.3  engine 35.4
central_radial   fuel_tank 64.2  capsule 35.4        | engine 56.8  fuel_tank 43.2
skiff_trim       capsule 28.5  wing 33.8 (surface)   | jet_tank 74.5  jet 25.5
```

Verbatim: `findings/09-who-pays-output.txt` (`python3 utils/aero_who_pays.py`, posed sweep at
8500 m, Mach 0.3, α ∈ {−8,−4,0,4,8}). The `SideCdA` column is the #947 crossflow normal force,
`sideStripCdA = 4 hz (hy|dx| + hx|dy|)` — on `heavy_asp` at α 8 it is 58% the size of the axial
bill, and it is the one place in the shipped law where a part's length already enters linearly.

## What it supports

- **Who pays is a property of the arrangement and of the force asked about, not of the family.**
  The fineness-spanning families (`fuel_tank` 0.22..2.50, `jet_tank` 0.50..2.50) own the head-on
  bill outright on tanker (96.7%), ranger (92.0%), central_radial (64.2%) and heavy_two (52.9%).
  They bill nothing head-on on `heavy_asp` (an equal-radius `decoupler` heads every stage, giving
  the tanks a full πr² shadow) and on `xr2` (they are inside the fuselage) — and even there they
  own 69.6% and 54.7% of the crossflow force. They never own it alone: the `engine` family carries
  22–47% of that column on the stacked hulls and 56.8% of `central_radial`'s, where it leads.
- **Where a puck does lead, an lr law buys almost nothing head-on.** `heavy_asp` head-on is
  decoupler 78.8% + adapter 19.4%; those two families hold 0.4% and 1.2% of the same stack's
  crossflow bill. For that hull the axial question is a bluff-body question about face-on discs and
  shallow cones.
- **Careful with "one lr per family".** `decoupler` spans lr 0.12..5.00 across the catalogue
  (`decoupler_radial` at 5.00 against the pucks' 0.12), all four defs sharing one 1.10/0.90 pair.
  The ship-scoped and catalogue-scoped ranges are different questions, so the tool now prints both
  and drops the `spans`/`flat` tag — a ratio threshold called lr 0.50→0.74 "flat".

So the drag half of #1383 is **not** second-order. It is second-order only for a hull whose leading
ring is a fixed-lr puck; for a tank-led hull most of the bill is one family whose fineness varies
eleven-fold and whose cd is a single constant, which is exactly the ticket's complaint. The honest
caveat is on the other side: the crossflow law already bills that length geometrically, so a law of
lr applied there must not charge length twice.

The lift half stays small: the pair ceiling caps the pointed defs that own real spaceplane drag
(`nose_cone` 28.4% of xr2's hull bill head-on) below their own measured slope, and #1383 carries the
measured cost of opting boxy defs in at 0.83 — `CLa` +0.23%, SM 0.6784 → 0.6717, L/D +0.2%.

## What this finding overclaimed the first time

Recording these because each one is a trap the next reader will fall into:

- **"the hull rows sum to the ALL row, which is the instrument's own falsification"** — no. It pins
  that the axial bill is affine in the anchors (`partCd` blends convexly, `regimeMix` joins linearly,
  the strip winner depends only on geometry, `waveCd` is surface-only and zero below
  `kTransonicMach` 0.75). Verified to 3 decimals at K = 2 and K = 20 (78.754% both), and
  superposition is exact. The partition is disjoint by construction — `drag.h` already says so — so
  no physics could ever trip that row. It catches tool bugs and nothing else.
- **Quoting the anchor as the physical cd.** `decoupler` authors 1.10 fwd; the ship bills
  `1.10 × drag_cd 1.2 = 1.32`, which is above the classic face-on disc figure. That is the #635
  error, and it appeared in a sentence arguing the constant was already right.
- **`fuel_link` is not an un-authored family, it is an invisible one.** It is the only hull def in
  the catalogue with no `mesh`, so `vehicle.cpp` skips it (`hullVerts` empty): it neither bills nor
  shadows, and authoring `drag_*` for it would do nothing. The tool now prints why a family reads
  0.0 — no mesh, no anchors, or shadowed — because those three facts look identical in a zero.
- **The shares do not close on the whole bill.** Induced drag has no cd at all (on `skiff_trim` at
  α 0, `CdA 1.15` with `Induced 0.40` — 35%), and above M 0.75 the `*_sup` anchors and the surface
  `waveCd` join in. The tool prints the non-cd terms instead of leaving an unexplained remainder.
- **Regime.** Everything here is Mach 0.3, subsonic. The hammer touches only the subsonic anchors,
  so at transonic and above every share would read ~0 while the game bills those families.

A ceiling A/B was also run (opt the 9 pointed defs in at `1.05 × 2√(cdS × cdF)`, diff three beds);
its script stayed in gitignored `tmp/`, so its figures are deliberately **not** quoted here. If that
number is wanted on the record, the tool lands in `utils/` first.

```
re-derive:  make aero-faceprobe
            python3 utils/aero_fineness.py
            python3 utils/aero_who_pays.py
```
